// SPDX-License-Identifier: GPL-2.0-only
/*
 * aqm.c: two-level DRR (hosts, then flows with fq_codel's new/old lists), CoDel per flow (RFC 8289), L4S step marking
 * (RFC 9331), a conservative ACK filter and longest-queue drop on overflow. See README.md. No libc, no 64-bit
 * arithmetic, no floating point (the TOPS cores are built without libgcc).
 */
#include "aqm.h"

#define NONE	AQM_NONE

static inline s32 after_eq(u32 a, u32 b)
{
	return (s32)(a - b) >= 0;
}

static u32 isqrt(u32 x)
{
	u32 r = 0, b = 1u << 30;

	while (b > x)
		b >>= 2;
	while (b) {
		if (x >= r + b) {
			x -= r + b;
			r = (r >> 1) + b;
		} else {
			r >>= 1;
		}
		b >>= 2;
	}
	return r;
}

/* law[n] = interval / sqrt(n): interval * 1024 / isqrt(n << 20), done in two steps to stay in 32 bits */
void aqm_cfg_law(struct aqm_cfg *c)
{
	u32 n;

	c->law[0] = c->interval;
	for (n = 1; n < AQM_CTAB; n++) {
		u32 s = isqrt(n << 20);		/* sqrt(n) * 1024 */

		c->law[n] = (c->interval / s) * 1024u + ((c->interval % s) * 1024u) / s;
	}
}

void aqm_init(struct aqm *q, const struct aqm_cfg *c, u32 ackf, void (*drop)(void *, u32, u32), void *ctx)
{
	u32 i;

	q->pbase = (unsigned char *)&q->link[AQM_NPKT];
	q->pshift = 4;
	q->npkt = AQM_NPKT;
	for (i = 0; i < AQM_NFLOW; i++) {
		struct aqm_flow *f = &q->flow[i];

		f->head = f->tail = f->tail_prev = f->nextf = NONE;
		f->qlen = 0;
		f->list = 0;
		f->dropping = 0;
		f->deficit = 0;
		f->bytes = 0;
		f->first_above = 0;
		f->drop_next = 0;
		f->count = f->lastcount = 0;
		f->host = 0;
		f->sta = 0;
		f->ovl = NONE;
	}
	for (i = 0; i < AQM_NFLOW + AQM_WAYS - 1; i++)
		q->tag[i] = i % AQM_WAYS;
	for (i = 0; i < AQM_NFLOW / 32; i++) {
		q->guests[i] = 0;
		q->idle[i] = ~0u;
	}
	for (i = 0; i < AQM_NHOST; i++) {
		struct aqm_host *h = &q->host[i];

		h->new_head = h->new_tail = h->old_head = h->old_tail = h->nexth = NONE;
		h->active = 0;
		h->deficit = 0;
	}
	q->hhead = q->htail = NONE;
	q->clk = q->clk_last = q->clk_rem = 0;
	q->kept = q->kept_tail = NONE;
	q->kept_qlen = 0;
	q->hold = 0;
	q->hfat = NONE;
	q->hfat_max = 0;
	q->ackf = ackf;
	q->cfg = c;
	q->drop = drop;
	q->ctx = ctx;
	q->st.enq = q->st.deq = q->st.deq_bytes = 0;
	q->st.drop_codel = q->st.drop_over = q->st.drop_ack = 0;
	q->st.mark_codel = q->st.mark_l4s = 0;
	q->st.backlog = q->st.max_backlog = 0;
	q->st.sojourn_max = q->st.sojourn_sum = 0;
	q->st.mark_over = 0;
	q->st.moved = q->st.shared = 0;
	q->nflows = 0;
	q->fat = NONE;
	q->fat_max = 0;
}

/*
 * the records of packets 0..n-1 (n up to AQM_NLINK) at base + (id << shift) instead of behind link[] (D3: in the packet
 * SRAM, shared by both schedulers). Nothing is cleared: aqm_enqueue() writes every field it reads later, and a clear
 * here could wipe records the other scheduler already uses.
 */
void aqm_pool(struct aqm *q, void *base, u32 shift, u32 n)
{
	q->pbase = base;
	q->pshift = shift;
	q->npkt = n;
}

/* --- per-flow packet list ------------------------------------------------------------------------------------- */

/* @next follows @id in the queue of a flow */
static inline void link_to(struct aqm *q, u32 id, u32 next)
{
	q->link[id] = (q->link[id] & ~LINK_NEXT) | next;
}

/* take the head frame off; its length and flags are in q->cur then, load() fetches the rest */
static u32 pop(struct aqm *q, struct aqm_flow *f)
{
	u32 id = f->head, l;

	if (id == NONE)
		return NONE;
	l = q->link[id];
	q->cur.len = l >> 12 & 0xfff;
	q->cur.flags = l >> 24;
	if (id == f->tail)
		f->head = f->tail = NONE;
	else
		f->head = l & LINK_NEXT;
	if (f->tail_prev == id)
		f->tail_prev = NONE;	/* the queue is down to one frame: head == tail */
	f->qlen--;
	if (f->list > 2)
		q->kept_qlen--;
	if (!f->qlen) {
		q->nflows--;
		f->ovl = NONE;		/* an empty flow has no head to guard; ids are reused */
		f->first_above = 0;	/* whoever emptied it: the next frames start a new interval */
	}
	f->bytes -= q->cur.len;
	return id;
}

static inline void load(struct aqm *q, u32 id)
{
	u32 when = QP(q, id)->when;

	q->cur.ts = when & ~0xffu;
	q->cur.tx = when;
}

static void drop(struct aqm *q, u32 id, u32 reason)
{
	q->st.backlog--;
	if (reason == DR_CODEL)
		q->st.drop_codel++;
	else if (reason == DR_OVER)
		q->st.drop_over++;
	else if (reason == DR_ACK)
		q->st.drop_ack++;	/* DR_OVLD is counted in mark_over by overload_signal() */
	q->drop(q->ctx, id, reason);
}

/* --- flow and host lists --------------------------------------------------------------------------------------- */

static void flow_append(struct aqm *q, struct aqm_host *h, u32 fi, u32 list)
{
	struct aqm_flow *f = &q->flow[fi];
	u16 *head = list == 1 ? &h->new_head : &h->old_head;
	u16 *tail = list == 1 ? &h->new_tail : &h->old_tail;

	f->nextf = NONE;
	f->list = list;
	if (*tail == NONE)
		*head = fi;
	else
		q->flow[*tail].nextf = fi;
	*tail = fi;
}

/* remove the head of a host's flow list */
static void flow_pop_head(struct aqm *q, struct aqm_host *h, u32 list)
{
	u16 *head = list == 1 ? &h->new_head : &h->old_head;
	u16 *tail = list == 1 ? &h->new_tail : &h->old_tail;
	u32 fi = *head;

	*head = q->flow[fi].nextf;
	if (*head == NONE)
		*tail = NONE;
	q->flow[fi].nextf = NONE;
}

static void host_append(struct aqm *q, u32 hi)
{
	q->host[hi].nexth = NONE;
	if (q->htail == NONE)
		q->hhead = hi;
	else
		q->host[q->htail].nexth = hi;
	q->htail = hi;
}

static void host_pop_head(struct aqm *q)
{
	u32 hi = q->hhead;

	q->hhead = q->host[hi].nexth;
	if (q->hhead == NONE)
		q->htail = NONE;
	q->host[hi].nexth = NONE;
}

/* a flow goes on list 1 (new) or 2 (old) of its host, and the host among the active ones */
static void flow_start(struct aqm *q, u32 fi, u32 list)
{
	u32 hi = q->flow[fi].host;
	struct aqm_host *h = &q->host[hi];

	flow_append(q, h, fi, list);
	if (!h->active) {
		h->active = 1;
		h->deficit = q->cfg->quantum;
		host_append(q, hi);
	}
}

/* a flow whose station is held: list 3 or 4 for one that was on list 1 or 2 of its host */
static void flow_keep(struct aqm *q, u32 fi, u32 list)
{
	q->flow[fi].nextf = NONE;
	q->flow[fi].list = list;
	q->kept_qlen += q->flow[fi].qlen;
	if (q->kept_tail == NONE)
		q->kept = fi;
	else
		q->flow[q->kept_tail].nextf = fi;
	q->kept_tail = fi;
}

/* aqm_dequeue() takes a flow off its host when it gets to it, so this looks only at the flows that waited */
void aqm_hold(struct aqm *q, u32 stas)
{
	u32 fi = q->kept, next;

	q->hold = stas;
	q->kept = q->kept_tail = NONE;
	q->kept_qlen = 0;
	for (; fi != NONE; fi = next) {
		struct aqm_flow *f = &q->flow[fi];

		next = f->nextf;
		if (stas >> f->sta & 1)
			flow_keep(q, fi, f->list);
		else
			flow_start(q, fi, f->list - 2);	/* an empty one (overflow()) leaves in aqm_dequeue() */
	}
}

/* --- the place of a flow ----------------------------------------------------------------------------------------- */

/*
 * With one fixed place per hash, a small flow has the queue of a large one with a probability of 1/256 for each of
 * these, and then its latency and its drops. CAKE looks for a free place in the set of 8 that the hash falls into. Here
 * the places from the hash on are the set, so that a crowd in one set can use the room in the next.
 *
 * A place is free when its flow is on no list: then no frame of it waits, and it may go. When it comes back it gets a
 * place as a new one. So frames cannot overtake others of their flow, with one exception to care for: a flow that
 * found no free place shares the one at its hash and has no tag there. It must stay as long as its frames may wait
 * there, also when another place is free by now. guests says so, for all flows with this hash that have no place.
 *
 * aqm_dequeue() takes an empty flow off its list only when its turn comes, so on an idle line many places are in use
 * without a frame. The counters leave these out: nobody waits for anybody there.
 */
u32 aqm_place(struct aqm *q, u32 hash, u32 tag)
{
	u32 w = hash / 32, b = hash % 32, k, idle;

	if (q->cfg->feat & F_SHARE_QUEUE)	/* no tag is ever written then */
		return hash;
	for (k = hash + 1; k < hash + AQM_WAYS; k++)
		if (q->tag[k] == tag)
			return k % AQM_NFLOW;
	/* bit k: nothing waits at hash + k */
	idle = q->idle[w] >> b;
	if (b)
		idle |= q->idle[(w + 1) % (AQM_NFLOW / 32)] << (32 - b);
	idle &= ~0u >> (32 - AQM_WAYS);
	if (!idle || q->guests[w] >> b & 1) {
		q->guests[w] |= 1u << b;
		if (q->flow[hash].qlen)
			q->st.shared++;
		return hash;
	}
	k = __builtin_ctz(idle);
	if (k && q->flow[hash].qlen)
		q->st.moved++;
	hash = (hash + k) % AQM_NFLOW;
	q->tag[hash] = tag;
	if (hash < AQM_WAYS - 1)
		q->tag[AQM_NFLOW + hash] = tag;
	q->flow[hash].count = q->flow[hash].lastcount = 0;	/* CoDel starts anew with another flow */
	return hash;
}

/* --- enqueue ---------------------------------------------------------------------------------------------------- */

/* a flow has grown: it is the one to drop from if it is longer now than the one overflow() keeps */
static void note_fat(struct aqm *q, u32 fi)
{
	u32 bytes = q->flow[fi].bytes;

	if (bytes > q->fat_max)
		q->fat_max = bytes;
	if (q->fat != NONE && bytes > q->flow[q->fat].bytes)
		q->fat = fi;
	if (q->hfat != NONE && q->flow[fi].list > 2 && bytes > q->flow[q->hfat].bytes) {
		q->hfat = fi;
		q->hfat_max = bytes;
	}
}

/*
 * What waits for a held station may be many flows, and none of them the longest. When it is more than half of all frames,
 * it pays, and otherwise the longest flow does, held or not: neither side can push the other out
 */
static int kept_most(const struct aqm *q)
{
	return 2 * q->kept_qlen > q->st.backlog;
}

static void overflow(struct aqm *q)
{
	u32 i, id, fi;

	if (q->fat == NONE || q->flow[q->fat].bytes < q->fat_max - (q->fat_max >> 2)) {
		q->fat = NONE;
		q->fat_max = 0;
		for (i = 0; i < AQM_NFLOW; i++)
			if (q->flow[i].bytes > q->fat_max) {
				q->fat_max = q->flow[i].bytes;
				q->fat = i;
			}
		if (q->fat == NONE)
			return;
	}
	fi = q->fat;
	if (q->flow[fi].list < 3 && kept_most(q)) {
		if (q->hfat == NONE || q->flow[q->hfat].list < 3 ||
		    q->flow[q->hfat].bytes < q->hfat_max - (q->hfat_max >> 2)) {
			q->hfat = NONE;
			q->hfat_max = 0;
			for (i = q->kept; i != NONE; i = q->flow[i].nextf)
				if (q->flow[i].bytes > q->hfat_max) {
					q->hfat_max = q->flow[i].bytes;
					q->hfat = i;
				}
		}
		if (q->hfat != NONE)
			fi = q->hfat;
	}
	id = pop(q, &q->flow[fi]);
	if (id != NONE)
		drop(q, id, DR_OVER);
}

/*
 * Above three quarters of the cap, a flow that holds at least its share of the queue gets its head frame marked CE
 * when that frame is ECN-capable (classic ECN; L4S frames have their own step). CoDel waits an interval (100 ms) of
 * standing queue before its first signal, longer than this buffer can hold one, so without this the only signal an
 * ECN flow gets before the queue overflows is the overflow drop. A head that is already marked is left as it is.
 * On a line that clears ECN a mark never reaches the sender, so with F_OVLD_DROP the head is dropped instead, whatever
 * its codepoint. The next drop in that flow waits until the frame behind it has left, one signal per head as the marks.
 */
static void overload_signal(struct aqm *q, struct aqm_flow *f)
{
	u32 e, id, flags;

	if (f->head == NONE || (u32)f->qlen * q->nflows < q->st.backlog)
		return;
	if (q->cfg->feat & F_OVLD_DROP) {
		if (f->head == f->ovl)
			return;
		id = pop(q, f);
		f->ovl = f->head;
		q->st.mark_over++;
		drop(q, id, DR_OVLD);
		return;
	}
	flags = q->link[f->head] >> 24;
	e = flags & PF_ECN;
	if (e == 0 || e == 3 || (flags & PF_MARK) || ((q->cfg->feat & F_L4S) && (flags & PF_L4S)))
		return;
	q->link[f->head] |= PF_MARK << 24;
	q->st.mark_over++;
}

void aqm_enqueue(struct aqm *q, u32 id, struct aqm_pkt *p, u32 fi, u32 hi, u32 now)
{
	struct aqm_flow *f = &q->flow[fi % AQM_NFLOW];
	struct aqm_rec *r = QP(q, id);

	if (!(q->cfg->feat & F_HOSTS))
		hi = 0;
	hi %= AQM_NHOST;
	p->flags &= ~PF_MARK;
	if ((p->flags & PF_ECN) == 1 || (p->flags & PF_ECN) == 3)
		p->flags |= PF_L4S;
	else
		p->flags &= ~PF_L4S;
	q->link[id] = (u32)p->flags << 24 | (p->len & 0xfffu) << 12;
	r->when = (now & ~0xffu) | p->tx;
	q->st.enq++;

	/* ACK filter: an older pure ACK of the same flow at the tail is replaced by this one */
	if (q->ackf && (p->flags & PF_PACK)) {
		u32 t = f->tail, l = t != NONE ? q->link[t] : 0;

		r->ack = p->ack;
		r->sig = p->sig;
		if ((l & PF_PACK << 24) && QP(q, t)->sig == p->sig && (s32)(p->ack - QP(q, t)->ack) > 0) {
			if (f->tail_prev == NONE)
				f->head = id;
			else
				link_to(q, f->tail_prev, id);
			f->tail = id;
			f->bytes += p->len;
			f->bytes -= l >> 12 & 0xfff;
			note_fat(q, fi % AQM_NFLOW);
			q->st.backlog++;	/* drop() takes the replaced one off again */
			drop(q, t, DR_ACK);
			return;
		}
	}

	if (f->tail == NONE) {
		f->head = id;
	} else {
		link_to(q, f->tail, id);
	}
	f->tail_prev = f->tail;
	f->tail = id;
	if (!f->qlen)
		q->nflows++;
	f->qlen++;
	if (f->list > 2)
		q->kept_qlen++;
	f->bytes += p->len;
	q->st.backlog++;
	if (q->st.backlog > q->st.max_backlog)
		q->st.max_backlog = q->st.backlog;
	note_fat(q, fi % AQM_NFLOW);

	if (!f->list) {
		q->idle[fi % AQM_NFLOW / 32] &= ~(1u << fi % 32);
		f->host = hi;
		f->deficit = q->cfg->quantum;
		flow_start(q, fi % AQM_NFLOW, 1);
	}
	if (q->st.backlog > q->cfg->cap) {
		overflow(q);
		/* the cap is lower while a station is held: get there, not only stay where it was */
		if (q->hold && q->st.backlog > q->cfg->cap)
			overflow(q);
	} else if ((q->cfg->feat & (F_ECN | F_OVLD_DROP)) && (f->list > 2 || !kept_most(q)) &&
		 q->st.backlog > q->cfg->cap - (q->cfg->cap >> 2)) {
		overload_signal(q, f);
	}
}

/* --- dequeue ---------------------------------------------------------------------------------------------------- */

/*
 * CoDel compares times that can lie seconds apart. The cycle counter turns negative after 2.7 s, so CoDel has a clock
 * of its own in units of 1024 cycles (1.28 us), as Linux has with codel_time_t.
 */
#define CLK_SHIFT	10

void aqm_tick(struct aqm *q, u32 now)
{
	u32 dt = now - q->clk_last;

	q->clk_last = now;
	q->clk += dt >> CLK_SHIFT;
	q->clk_rem += dt & ((1u << CLK_SHIFT) - 1);
	q->clk += q->clk_rem >> CLK_SHIFT;
	q->clk_rem &= (1u << CLK_SHIFT) - 1;
}

static u32 control_law(const struct aqm_cfg *c, u32 t, u32 count)
{
	return t + (c->law[count < AQM_CTAB ? count : AQM_CTAB - 1] >> CLK_SHIFT);
}

static s32 should_drop(struct aqm *q, struct aqm_flow *f, u32 now)
{
	const struct aqm_cfg *c = q->cfg;
	u32 sojourn = now - q->cur.ts;

	if (sojourn < c->target || f->bytes <= c->mtu) {	/* f->bytes: what is left behind it, as Linux */
		f->first_above = 0;
		return 0;
	}
	if (!f->first_above) {
		f->first_above = q->clk + (c->interval >> CLK_SHIFT);
		if (!f->first_above)
			f->first_above = 1;	/* 0 means "not above" */
		return 0;
	}
	if (!after_eq(q->clk, f->first_above))
		return 0;
	/* close behind the clock, so that it never comes to lie in the future, however long the queue stands */
	f->first_above = q->clk ? q->clk : ~0u;
	return 1;
}

static s32 ecn_capable(struct aqm *q)
{
	return (q->cfg->feat & F_ECN) && (q->cur.flags & PF_ECN);
}

/* CoDel on one flow (RFC 8289 section 5.6, as Linux codel_dequeue()); NONE when the flow ran empty */
static u32 codel_dequeue(struct aqm *q, struct aqm_flow *f, u32 now)
{
	const struct aqm_cfg *c = q->cfg;
	u32 id = pop(q, f);
	s32 d;

	if (id == NONE) {
		f->dropping = 0;
		return NONE;
	}
	load(q, id);
	/* L4S: step marking on the sojourn time, never a CoDel drop */
	if ((c->feat & F_L4S) && (q->cur.flags & PF_L4S)) {
		if (now - q->cur.ts > c->l4s_step && (q->cur.flags & PF_ECN) != 3) {
			q->cur.flags |= PF_MARK;
			q->st.mark_l4s++;
		}
		return id;
	}
	d = should_drop(q, f, now);
	if (f->dropping) {
		if (!d) {
			f->dropping = 0;
		} else {
			while (f->dropping && after_eq(q->clk, f->drop_next)) {
				if (f->count < 0xffffu)
					f->count++;
				if (ecn_capable(q)) {
					q->cur.flags |= PF_MARK;
					q->st.mark_codel++;
					f->drop_next = control_law(c, f->drop_next, f->count);
					return id;
				}
				drop(q, id, DR_CODEL);
				id = pop(q, f);
				if (id == NONE) {
					f->dropping = 0;
					return NONE;
				}
				load(q, id);
				if (!should_drop(q, f, now))
					f->dropping = 0;
				else
					f->drop_next = control_law(c, f->drop_next, f->count);
			}
		}
	} else if (d) {
		u32 delta;

		if (ecn_capable(q)) {
			q->cur.flags |= PF_MARK;
			q->st.mark_codel++;
		} else {
			drop(q, id, DR_CODEL);
			id = pop(q, f);
			if (id == NONE)
				return NONE;
			load(q, id);
			should_drop(q, f, now);	/* as Linux: clears first_above if the queue is short now */
		}
		f->dropping = 1;
		delta = (u32)f->count - f->lastcount;
		if (delta > 1 && q->clk - f->drop_next < 16u * (c->interval >> CLK_SHIFT))
			f->count = delta;
		else
			f->count = 1;
		f->lastcount = f->count;
		f->drop_next = control_law(c, q->clk, f->count);
	}
	return id;
}

u32 aqm_dequeue(struct aqm *q, u32 now)
{
	const struct aqm_cfg *c = q->cfg;
	u32 guard = 4 * (AQM_NHOST + AQM_NFLOW) + 16;

	aqm_tick(q, now);

	while (guard--) {
		u32 hi = q->hhead, fi, list, id, soj;
		struct aqm_host *h;
		struct aqm_flow *f;

		if (hi == NONE)
			return NONE;
		h = &q->host[hi];
		if (h->new_head == NONE && h->old_head == NONE) {
			h->active = 0;
			host_pop_head(q);
			continue;
		}
		if (h->deficit <= 0) {
			h->deficit += c->quantum;
			host_pop_head(q);
			host_append(q, hi);
			continue;
		}
		list = h->new_head != NONE ? 1 : 2;
		fi = list == 1 ? h->new_head : h->old_head;
		f = &q->flow[fi];
		if (q->hold >> f->sta & 1) {
			flow_pop_head(q, h, list);
			flow_keep(q, fi, list + 2);
			continue;
		}
		if (f->deficit <= 0) {
			f->deficit += c->quantum;
			flow_pop_head(q, h, list);
			flow_append(q, h, fi, 2);
			continue;
		}
		id = codel_dequeue(q, f, now);
		if (id == NONE) {
			flow_pop_head(q, h, list);
			if (list == 1 && h->old_head != NONE) {
				flow_append(q, h, fi, 2);	/* fq_codel: an emptied new flow goes to the old list once */
			} else {
				f->list = 0;
				q->guests[fi / 32] &= ~(1u << fi % 32);
				q->idle[fi / 32] |= 1u << fi % 32;
			}
			continue;
		}
		f->deficit -= q->cur.len;
		h->deficit -= q->cur.len;
		q->st.backlog--;
		q->st.deq++;
		q->st.deq_bytes += q->cur.len;
		soj = now - q->cur.ts;
		if (soj > q->st.sojourn_max)
			q->st.sojourn_max = soj;
		q->st.sojourn_sum += soj >> 8;
		return id;
	}
	return NONE;
}

u32 aqm_flush_one(struct aqm *q)
{
	u32 i, id;

	for (i = 0; i < AQM_NFLOW; i++) {
		id = pop(q, &q->flow[i]);
		if (id != NONE) {
			load(q, id);
			q->st.backlog--;
			return id;
		}
	}
	return NONE;
}
