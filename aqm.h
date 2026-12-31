// SPDX-License-Identifier: GPL-2.0-only
/*
 * aqm.h: the queueing engine of tops-aqm (README.md), one instance per direction. Portable C without libc: the same
 * source runs on a TOPS core and in the x86 unit tests (test/). Time is a free-running 32-bit cycle counter; all
 * comparisons are wrap-safe.
 */
#ifndef AQM_H
#define AQM_H

typedef unsigned int u32;
typedef int s32;
typedef unsigned short u16;
typedef unsigned char u8;

#define AQM_NPKT	704	/* packet ids 0..703 (682 buffers used) */
#define AQM_NLINK	4096	/* and with the frames in DRAM: aqm_pool() */
#define AQM_NFLOW	256
#define AQM_WAYS	32	/* places where a flow may lie, from its hash on: aqm_place() */
#define AQM_NHOST	64
#define AQM_NONE	0xffffu
#define AQM_CTAB	64	/* control law table: interval / sqrt(count), count 1..63 */

/* aqm_pkt.flags */
#define PF_ECN		0x03u	/* ECN codepoint of the frame: 0 not-ECT, 1 ECT(1), 2 ECT(0), 3 CE */
#define PF_V6		0x04u
#define PF_PACK		0x08u	/* pure ACK that the ACK filter may drop */
#define PF_MARK		0x10u	/* set by aqm_dequeue(): rewrite the ECN field to CE before sending */
#define PF_L4S		0x20u	/* ECT(1) or CE: L4S treatment */

/* feature bits (aqm_cfg.feat, host command 0x16) */
#define F_ECN		1u	/* CoDel marks ECT frames instead of dropping them */
#define F_L4S		2u	/* ECT(1)/CE frames: step marking, no CoDel */
#define F_ACKF_UP	4u
#define F_ACKF_DOWN	8u
#define F_HOSTS		16u	/* two-level DRR: hosts, then flows (else hosts are ignored) */
#define F_DROP_UP	32u	/* upload drops where it would mark (the ISP clears ECN); tops.c turns it into the bits below */
#define F_OVLD_DROP	64u	/* the overload signal drops the flow's head instead of marking it (with F_ECN off) */
#define F_SHARE_QUEUE	128u	/* a flow stays in the queue at its hash, even if another one is there */
#define F_SHARE_POOL	256u	/* no part of the pool is promised to a direction: tops.c */
#define F_INPLACE	512u	/* command 0x16 sets what command 0x1f 1 sets: tops.c */

/* drop reasons (aqm.drop callback) */
#define DR_CODEL	0
#define DR_OVER		1
#define DR_ACK		2
#define DR_OVLD		3	/* overload signal as a drop (F_OVLD_DROP), counted in mark_over */

/* a frame on its way in and out of the queue */
struct aqm_pkt {
	union {
		struct {
			u16 id;
			u16 len;	/* below 4096 */
		};
		u32 w0;
	};
	u32 ts;		/* enqueue time, in steps of 256 cycles */
	u32 ack;	/* TCP ack number of a pure ACK; not valid without PF_PACK */
	union {
		struct {
			u16 sig;	/* flow signature (FOE hash ^ ports), ACK filter only */
			u8 flags;
			u8 tx;		/* opaque for the caller (final port, QID) */
		};
		u32 w3;
	};
};

/*
 * While it waits, what the lists need is in link[], one word per id in the core's own memory: the next id 11:0, the
 * length 23:12, the flags 31:24. The rest is here. With DRAM buffers these records lie in the packet SRAM, where an
 * access costs a core about 33 cycles whatever its size: one word is written and read once per frame, and the other two
 * are for the ACK filter only.
 */
struct aqm_rec {
	u32 when;	/* enqueue time 31:8, tx 7:0 */
	u32 ack;
	u32 sig;
	u32 pad;
};
#define LINK_NEXT	0xfffu

struct aqm_flow {
	u16 head, tail, tail_prev, nextf;
	u16 qlen;
	u8 list;	/* 0 none, 1 new, 2 old, 3/4: held, was new/old (aqm_hold()) */
	u8 dropping;
	s32 deficit;
	u32 bytes;
	u32 first_above;	/* CoDel clock; 0 = not above target */
	u32 drop_next;		/* CoDel clock */
	u16 count, lastcount;
	u8 host;
	u8 sta;		/* station of the frame that came last, 0: none (aqm_station()) */
	u16 ovl;	/* F_OVLD_DROP: no new overload drop as long as this frame (behind the last dropped head) is the head */
};

struct aqm_host {
	u16 new_head, new_tail, old_head, old_tail;
	u16 nexth;
	u8 active;
	u8 pad;
	s32 deficit;
};

struct aqm_cfg {
	u32 target;	/* cycles */
	u32 interval;	/* cycles */
	u32 l4s_step;	/* cycles */
	u32 feat;
	u32 cap;	/* frames */
	u32 mtu;	/* bytes: CoDel does not drop when the flow holds no more than this */
	u32 quantum;	/* bytes */
	u32 law[AQM_CTAB];	/* interval / sqrt(count) in cycles, from aqm_cfg_law() */
};

struct aqm_stats {
	u32 enq, deq, deq_bytes;
	u32 drop_codel, drop_over, drop_ack;
	u32 mark_codel, mark_l4s;
	u32 backlog, max_backlog;
	u32 sojourn_max;	/* cycles, since the last read */
	u32 sojourn_sum;	/* cycles >> 8, since the last read */
	u32 mark_over;		/* overload signals above three quarters of the cap: CE marks, or drops (F_OVLD_DROP) */
	u32 moved;		/* aqm_place(): a flow got another place than its hash, because frames waited there */
	u32 shared;		/* and frames that had to go behind others there, because no place was free */
};

typedef char aqm_rec_is_16_bytes[sizeof(struct aqm_rec) == 16 ? 1 : -1];
typedef char aqm_recs_fit[AQM_NPKT * 20 <= AQM_NLINK * 4 && AQM_NLINK == LINK_NEXT + 1 ? 1 : -1];
/* the masks in aqm_flow() and aqm_place() */
typedef char aqm_ways_fit[AQM_WAYS <= 32 && !(AQM_WAYS & (AQM_WAYS - 1)) && !(AQM_NFLOW % 32) ? 1 : -1];
struct aqm {
	u32 link[AQM_NLINK];		/* by packet id; the records behind the first AQM_NPKT, or see aqm_pool() */
	unsigned char *pbase;		/* record of packet id at pbase + (id << pshift) */
	u32 pshift, npkt;
	struct aqm_pkt cur;		/* the frame aqm_dequeue() returned last */
	struct aqm_flow flow[AQM_NFLOW];
	/* of the flow that has this place, or had it last: aqm_flow(). The first ones again at the end, for aqm_place() */
	u16 tag[AQM_NFLOW + AQM_WAYS - 1];
	u32 guests[AQM_NFLOW / 32];	/* one bit per place: other flows share it until it is empty */
	u32 idle[AQM_NFLOW / 32];	/* one bit per place: its flow is on no list, so another may have it */
	struct aqm_host host[AQM_NHOST];
	u16 hhead, htail;
	u16 kept, kept_tail;	/* flows taken off their host, because their station is held */
	u32 hold;		/* stations that get no frame now: aqm_hold() */
	u32 kept_qlen;		/* frames in the kept flows */
	u32 hfat, hfat_max;	/* overflow(): the same as fat among the kept flows, and its bytes when it was chosen */
	u32 nflows;	/* flows holding at least one frame */
	u32 fat, fat_max;	/* overflow(): the flow to drop from, and no other flow held more bytes than this */
	u32 ackf;	/* ACK filter on for this direction */
	const struct aqm_cfg *cfg;
	u32 clk, clk_last, clk_rem;	/* CoDel clock: units of 1024 cycles, wraps after 91 minutes; aqm_tick() */
	struct aqm_stats st;
	void (*drop)(void *ctx, u32 id, u32 reason);
	void *ctx;
};

/* the record of packet id */
#define QP(q, id)	((struct aqm_rec *)((q)->pbase + ((u32)(id) << (q)->pshift)))

/*
 * Both schedulers queue from one pool of pool frames. Half of it is promised to the directions in the ratio of their
 * rates, the other half goes to whoever needs it. If one of them has no rate or less than 4096 kbit/s, the parts are
 * equal. aqm_promise(): frames promised to the direction with rate a (kbit/s) when the other one has rate b
 */
static inline u32 aqm_promise(u32 pool, u32 a, u32 b)
{
	a >>= 12;	/* no overflow below, with a pool of up to 4096 frames */
	b >>= 12;
	if (!a || !b)
		a = b = 1;
	return pool / 2 * a / (a + b);
}

/* the cap of one direction, when the other holds queued frames and has been promised others (at least 64) */
static inline u32 aqm_room(u32 pool, u32 queued, u32 others)
{
	if (queued < others)
		queued = others;
	return pool > queued + 64 ? pool - queued : 64;
}

void aqm_cfg_law(struct aqm_cfg *c);
void aqm_init(struct aqm *q, const struct aqm_cfg *c, u32 ackf, void (*drop)(void *, u32, u32), void *ctx);
void aqm_pool(struct aqm *q, void *base, u32 shift, u32 n);
/* aqm_flow() when the flow does not lie at its hash */
u32 aqm_place(struct aqm *q, u32 hash, u32 tag);
/*
 * the place of the flow with this hash and signature (both from parse.h), for aqm_station() and aqm_enqueue() of its
 * next frame. No other flow has it as long as frames of this one wait, unless AQM_WAYS places in a row are in use.
 *
 * The tag of a place holds the upper bits of the signature and the lower ones of the hash. No two hashes that differ by
 * less than AQM_WAYS have these in common, so two flows are only taken for one if their hash is the same, too, and then
 * all their frames go the same way.
 */
static inline u32 aqm_flow(struct aqm *q, u32 hash, u32 sig)
{
	hash %= AQM_NFLOW;
	sig = (sig & (0x10000 - AQM_WAYS)) | hash % AQM_WAYS;
	return q->tag[hash] == sig ? hash : aqm_place(q, hash, sig);
}
/* the caller fills p->len, .flags, .ack (with PF_PACK), .sig and .tx; the rest of *p is overwritten */
void aqm_enqueue(struct aqm *q, u32 id, struct aqm_pkt *p, u32 flow, u32 host, u32 now);
/* moves the CoDel clock on; every aqm_dequeue() does, and the caller at least every 5 s while the queue is empty */
void aqm_tick(struct aqm *q, u32 now);
/*
 * next frame to send, or AQM_NONE; its len, flags, ts and tx are in q->cur until the next call of one of these
 * functions, PF_MARK set in the flags when it must leave with CE
 */
u32 aqm_dequeue(struct aqm *q, u32 now);
/* the station (1-31) behind which flow @fi ends, for the frame that aqm_enqueue() gets next; 0: none, never held */
static inline void aqm_station(struct aqm *q, u32 fi, u32 sta)
{
	q->flow[fi % AQM_NFLOW].sta = sta;
}
/*
 * hold the flows to the stations in the mask @stas, and let go of the others: their frames stay queued, and age for
 * CoDel, while aqm_dequeue() serves the rest. A bit may also be set in q->hold directly. Call it from time to time with
 * the same mask, too: a flow that waits may go to another station by now
 */
void aqm_hold(struct aqm *q, u32 stas);
/* as long as flows wait it is, also with an equal mask: that may have changed in q->hold without a look at the flows */
static inline int aqm_hold_due(const struct aqm *q, u32 stas)
{
	return stas != q->hold || q->kept != AQM_NONE;
}
/* everything still queued, held or not, without AQM (stop); q->cur as above, but without the time */
u32 aqm_flush_one(struct aqm *q);

/*
 * Pacer: a token bucket in bytes << 16. It fills by rate_kbps * 256 / 25000 per cycle, i.e. rate_kbps * 1000 / 8
 * bytes per second over 800e6 cycles per second, times 65536. Each cycle adds the integer part rq, and the remainder
 * rem accumulates in acc until it makes a whole token (per 25000), so the long-run rate is exact. Time is added in
 * chunks for which no product leaves 32 bits (chunk * rq < 2^30, chunk * rem < 2^31), and only until the bucket is
 * full, so a long idle gap costs at most a few hundred chunks. The bucket holds PACER_US of the rate, and at least two
 * frames of 1538 bytes on the wire: time beyond a full bucket is lost, and at 10 Gbit/s two frames are only 1970
 * cycles, less than a scheduler round that takes in a few frames. A full bucket plus one chunk (2^30 tokens and a few)
 * has to fit in an s32; 10 us at 10 Gbit/s are 12500 bytes.
 */
#define PACER_US	10u
#define PACER_MIN	(2u * 1538u)
#define PACER_MAX	16381u
#define RATE_MAX	10000000u	/* kbit/s */

struct pacer {
	u32 rate;	/* kbit/s, 0 = no pacing */
	u32 rq, rem, acc, chunk;
	s32 tokens, burst;
	u32 last;
};

/*
 * A new rate, also while frames flow. What is in the bucket stays, a debt too: with an empty one every change would
 * cost a short pause. acc counts parts of a token, whatever the rate. Without pacing nobody keeps the bucket: from and
 * to rate 0 it starts empty.
 */
static inline void pacer_rate(struct pacer *p, u32 rate_kbps)
{
	u32 burst = rate_kbps / 8000u * PACER_US;	/* bytes */

	if (!p->rate || !rate_kbps)
		p->tokens = p->acc = 0;
	p->rate = rate_kbps;
	p->rq = (rate_kbps * 256u) / 25000u;	/* rate_kbps <= RATE_MAX: the product stays below 2^32 */
	p->rem = (rate_kbps * 256u) % 25000u;
	p->chunk = 85899;			/* 85899 * 24999 < 2^31 */
	if (p->rq && 0x40000000u / p->rq < p->chunk)
		p->chunk = 0x40000000u / p->rq;
	if (burst < PACER_MIN)
		burst = PACER_MIN;
	if (burst > PACER_MAX)
		burst = PACER_MAX;
	p->burst = (s32)(burst << 16);
	if (p->tokens > p->burst)
		p->tokens = p->burst;
}

static inline void pacer_init(struct pacer *p, u32 rate_kbps, u32 now)
{
	p->rate = 0;
	p->last = now;
	pacer_rate(p, rate_kbps);
}

static inline void pacer_tick(struct pacer *p, u32 now)
{
	u32 dt = now - p->last;

	p->last = now;
	if (!p->rate)
		return;
	while (dt && p->tokens < p->burst) {
		u32 c = dt < p->chunk ? dt : p->chunk;

		p->tokens += (s32)(c * p->rq);
		p->acc += c * p->rem;
		if (p->acc >= 25000u) {
			p->tokens += (s32)(p->acc / 25000u);
			p->acc %= 25000u;
		}
		dt -= c;
	}
	if (p->tokens > p->burst)
		p->tokens = p->burst;
}

static inline s32 pacer_may_send(const struct pacer *p)
{
	return !p->rate || p->tokens > 0;
}

static inline void pacer_sent(struct pacer *p, u32 wire_bytes)
{
	if (p->rate)
		p->tokens -= (s32)(wire_bytes << 16);
}

#endif
