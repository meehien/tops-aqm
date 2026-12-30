// SPDX-License-Identifier: GPL-2.0-only
/* sta.c: see sta.h */
#include "sta.h"

void sta_target(struct stas *l, u32 target)
{
	u32 k;

	l->target = (target & 0xffff) > STA_TARGET_MAX ? STA_TARGET_MAX : target & 0xffff;
	l->bursts = target >> 16 & 7 ? target >> 16 & 7 : STA_BURSTS;
	l->share = !!(target & STA_SHARE);
	if (l->doze && !(target & STA_DOZE))
		for (k = 1; k < STA_N; k++)
			l->s[k].doze = 0;
	l->doze = !!(target & STA_DOZE);
}

void sta_init(struct stas *l, u32 mhz, u32 target, u32 now)
{
	u32 i;

	for (i = 0; i < sizeof(*l) / 4; i++)
		((u32 *)l)[i] = 0;
	l->mhz = mhz;
	sta_target(l, target);
	l->t_look = l->t_window = now;
	l->t_held = now - STA_BLIND * mhz;
	l->port[0].over = l->port[1].over = ~0u;
	l->port[0].drain = l->port[1].drain = 1;
	l->t_start = now;
}

/* nothing in the chip, and what came back so far does not count */
static void sta_clear(struct stas *l, u32 k)
{
	struct sta *s = &l->s[k];

	s->est = 0;
	s->probe = 0;
	s->quiet = 0;
	l->hold &= ~(1u << k);
}

/* wcids come from the bottom, so up to STA_N - 1 stations have a slot each */
u32 sta_get(struct stas *l, u32 wcid, u32 port)
{
	u32 k = 1 + wcid % (STA_N - 1);
	struct sta *s = &l->s[k];

	if (wcid >= STA_WCIDS)
		return 0;
	if (s->used && s->wcid == wcid && s->port == port)
		return k;
	if (s->used && s->wcid != wcid) {
		l->st.noslot++;
		return 0;
	}
	/* a new one, or it went to the other port */
	sta_clear(l, k);
	s->used = 1;
	s->wcid = wcid;
	s->port = port;
	s->fresh = 1;
	s->idle = 0;
	s->lim = 0;
	s->doze = 0;
	s->in = s->fixed = 0;
	s->bad = s->off = 0;
	s->cnt = s->peak[0] = s->peak[1] = 0;
	s->last = s->burst[0] = s->burst[1] = 0;
	s->sum[0] = s->sum[1] = 0;
	s->wait = 1;		/* no try while the first frames of a download come back */
	s->gap = 0;
	l->full &= ~(1u << k);
	if (l->ring[port].full && !l->count)
		l->full |= 1u << k;
	if (wcid >= l->top)
		l->top = wcid + 1;
	return k;
}

static void sta_fix(struct stas *l, struct sta *s, u32 n)
{
	s->est -= n;
	s->fixed += n;
	l->st.fixed += n;
}

static void sta_hold(struct stas *l, u32 k, u32 now)
{
	l->hold |= 1u << k;
	l->s[k].t_out = l->t_held = now;
	l->st.holds++;
}

void sta_sent(struct stas *l, u32 k, u32 now)
{
	struct sta *s = &l->s[k];

	s->idle = 0;
	s->in++;
	if (s->est < STA_EST_MAX)
		s->est++;
	if (s->probe) {
		s->sent++;
		if (s->allow && !--s->allow)
			sta_hold(l, k, now);
	} else if (s->lim && s->est >= s->lim && !(l->hold >> k & 1)) {
		sta_hold(l, k, now);
	}
}

/*
 * The A-MPDUs that the chip must have of a station: l->bursts times what comes back at once. With l->share the last of
 * them is what came back in STA_REFILL, over the last 1 to 2 s: less than one when other stations had the radio for most
 * of that time, as these give the scheduler the time to send more. Never less than one and a half.
 */
static u32 sta_floor(const struct stas *l, const struct sta *s, u32 burst)
{
	u32 sum = s->sum[0] > s->sum[1] ? s->sum[0] : s->sum[1], more;

	if (!l->share)
		return l->bursts * burst;
	if (sum > 0x7ffff)
		sum = 0x7ffff;		/* sum * STA_REFILL in 32 bits */
	more = sum * STA_REFILL / 1000000;
	if (more > burst)
		more = burst;
	more += (l->bursts - 1) * burst;
	return more > burst + burst / 2 ? more : burst + burst / 2;
}

/* a station that dozed a short time ago may do so at any time */
static u32 sta_doze_limit(const struct sta *s, u32 lim)
{
	return s->doze && !s->off && (!lim || lim > STA_DOZE_LIM) ? STA_DOZE_LIM : lim;
}

/*
 * what the chip sends in the target time, at the highest rate of the last 1 to 2 s, but not less than sta_floor() of
 * what comes back at once, and of twice that during a try (sta_try())
 */
static void sta_limit(struct stas *l, struct sta *s)
{
	u32 peak = s->peak[0] > s->peak[1] ? s->peak[0] : s->peak[1], burst, floor;

	if (s->cnt > peak)
		peak = s->cnt;
	burst = s->burst[0] > s->burst[1] ? s->burst[0] : s->burst[1];
	if (!s->wait && l->windows % STA_WINDOWS < STA_TRY)
		burst *= 2;
	if (!peak || !l->target || s->off) {
		s->lim = sta_doze_limit(s, 0);
		return;
	}
	if (peak > 0xffff)
		peak = 0xffff;
	s->lim = peak * l->target / STA_WINDOW;
	floor = sta_floor(l, s, burst);
	if (s->lim < floor)
		s->lim = floor;
	if (s->lim < STA_LIM_MIN)
		s->lim = STA_LIM_MIN;
	if (s->lim > STA_LIM_MAX)
		s->lim = STA_LIM_MAX;
	s->lim = sta_doze_limit(s, s->lim);
}

/* a look at a station from which @n frames came back: does it doze? */
static void sta_quiet(struct stas *l, struct sta *s, u32 n)
{
	if (n || s->est < STA_DOZE_MIN) {
		s->quiet = 0;
		return;
	}
	if (s->quiet < STA_DOZE_LOOKS) {
		if (++s->quiet < STA_DOZE_LOOKS)
			return;
		l->st.dozes++;
	}
	if (!l->doze)
		return;
	s->doze = STA_DOZE_TIME;
	sta_limit(l, s);
}

/* a doze is no stall. But once something came back after a probe it is over, or the count is wrong: see sta_stall() */
static u32 sta_patience(const struct sta *s)
{
	return s->doze && !(s->probe && s->back) ? STA_DOZE_STALL : STA_STALL;
}

/*
 * Held, and nothing came back for STA_STALL: the station sleeps, or the count is wrong. Let a few frames through. If
 * more than these come back, there were others in the chip. If they all come back and then nothing again, there were
 * none.
 */
static void sta_stall(struct stas *l, u32 k, u32 now)
{
	struct sta *s = &l->s[k];

	if (s->probe && s->back) {
		if (s->est > s->sent - s->back)
			sta_fix(l, s, s->est - (s->sent - s->back));
		s->probe = 0;
		l->hold &= ~(1u << k);
		l->st.cleared++;
		return;
	}
	if (!s->probe) {
		s->probe = 1;
		s->sent = s->back = 0;
	}
	s->allow = STA_PROBE;
	l->hold &= ~(1u << k);
	l->st.probes++;
}

/*
 * A second is over. If it began with a try and more came back at once than in the one before, the limit was too low: try
 * again. Else wait longer from time to time, as a try costs latency.
 */
static void sta_try(struct sta *s)
{
	if (s->wait) {
		s->wait--;
		return;
	}
	if (s->burst[0] > s->burst[1] + s->burst[1] / 8)
		s->gap = 0;
	else if (s->gap < STA_TRY_GAP)
		s->gap = 2 * s->gap + 1;
	s->wait = s->gap;
}

static void sta_window(struct stas *l)
{
	u32 k, p, sum[2] = { 0, 0 }, over[2] = { 0, 0 };

	for (k = 1; k < STA_N; k++)
		if (l->s[k].used)
			sum[l->s[k].port] += l->s[k].est;
	for (p = 0; p < 2; p++) {
		if (l->port[p].looks < 4)	/* too few to tell what is on its way to the chip from an error */
			continue;
		over[p] = l->port[p].over;
		if (over[p] > sum[p])
			over[p] = sum[p];
		l->port[p].looks = 0;
		l->port[p].over = ~0u;
		while (over[p] > 0xffff) {	/* est * over in 32 bits */
			over[p] >>= 1;
			sum[p] >>= 1;
		}
	}
	l->windows++;
	for (k = 1; k < STA_N; k++) {
		struct sta *s = &l->s[k];

		if (!s->used)
			continue;
		p = s->port;
		if (over[p]) {
			u32 n = (s->est * over[p] + sum[p] - 1) / sum[p];

			sta_fix(l, s, n < s->est ? n : s->est);
		}
		if (s->cnt > s->peak[0])
			s->peak[0] = s->cnt;
		s->cnt = 0;
		if (!(l->windows % STA_WINDOWS)) {
			sta_try(s);
			s->peak[1] = s->peak[0];
			s->peak[0] = 0;
			s->burst[1] = s->burst[0];
			s->burst[0] = 0;
			s->sum[1] = s->sum[0];
			s->sum[0] = 0;
			if (s->off)
				s->off--;
			s->bad = s->fixed > s->in / 16 + STA_LIM_MIN ? s->bad + 1 : 0;
			s->in = s->fixed = 0;
			if (s->bad == 2) {
				s->bad = 0;
				if (!s->off)
					l->st.off++;
				s->off = STA_OFF;
			}
		}
		if (s->doze)
			s->doze--;
		sta_limit(l, s);
		if (!s->lim)
			s->probe = 0;
		if (++s->idle > 2 * STA_WINDOWS) {
			s->used = 0;
			sta_clear(l, k);
		}
	}
}

/*
 * @n frames came back to a station that is held, and less than a quarter of the limit is left: the chip may have had
 * none before we heard of it. But it must be this limit that held the station: after a higher one for a try, or for a
 * larger A-MPDU, there is little left in any case.
 * With l->share the limit may be little more than one A-MPDU, and one that comes back leaves less than a quarter every
 * time. So there it is a quarter of what the limit has beyond one A-MPDU, @burst, as it was before these frames.
 */
static u32 sta_starved(const struct stas *l, const struct sta *s, u32 n, u32 burst)
{
	if (s->est + n <= s->lim - s->lim / 8)
		return 0;
	if (!l->share)
		return s->est < s->lim / 4;
	return s->lim > burst && s->est < (s->lim - burst) / 4;
}

/* t_held is not to be older than it has to be for STA_BLIND to be over */
static void sta_held(struct stas *l, u32 now)
{
	if (l->hold | l->full)
		l->t_held = now;
	else if (now - l->t_held > STA_BLIND * l->mhz)
		l->t_held = now - STA_BLIND * l->mhz;	/* or it would look recent when the time has wrapped */
}

void sta_look(struct stas *l, const u32 *page, u32 now)
{
	u32 k, p, sum[2] = { 0, 0 }, news[2];

	if (!page) {
		if (now - l->t_look > STA_BLIND * l->mhz) {
			l->t_look = now;
			l->st.blind += !l->blind;
			l->blind = 1;
			l->hold = 0;
			for (k = 1; k < STA_N; k++)
				l->s[k].lim = l->s[k].probe = l->s[k].doze = 0;
		}
		sta_held(l, now);
		return;
	}
	l->t_look = now;
	if (l->blind) {
		/* too much went in uncounted: as after a start */
		l->blind = 0;
		l->port[0].drain = l->port[1].drain = 1;
		l->t_start = now;
		for (k = 1; k < STA_N; k++) {
			sta_clear(l, k);
			l->s[k].fresh = 1;
		}
	}

	for (p = 0; p < 2; p++) {
		const u32 *w = page + 4 * p;
		u32 up = !!w[STA_TOKENS];

		news[p] = w[STA_EVENTS] != l->port[p].events;
		if (up != l->port[p].up || w[STA_STARTS] != l->port[p].starts) {
			for (k = 1; k < STA_N; k++)
				if (l->s[k].used && l->s[k].port == p)
					sta_clear(l, k);
			l->st.restarts++;
			l->port[p].looks = 0;
			l->port[p].over = ~0u;
			news[p] = 0;
			if (w[STA_STARTS] != l->port[p].starts)
				l->ring[p].used = 0;	/* equal indices: empty, see sta_ring() */
		}
		l->port[p].up = up;
		l->port[p].starts = w[STA_STARTS];
		l->port[p].events = w[STA_EVENTS];
		if (l->port[p].drain && (!l->target || !up || w[STA_USED] < STA_LIM_MIN ||
					 now - l->t_start > STA_DRAIN * l->mhz)) {
			l->port[p].drain = 0;
			for (k = 1; k < STA_N; k++)
				if (l->s[k].used && l->s[k].port == p)
					l->hold &= ~(1u << k);
		}
	}

	for (k = 1; k < STA_N; k++) {
		struct sta *s = &l->s[k];
		u32 n, burst;

		if (!s->used)
			continue;
		burst = s->burst[0] > s->burst[1] ? s->burst[0] : s->burst[1];
		n = page[STA_PAGE_CNT + s->wcid] - s->done;
		s->done += n;
		if (s->fresh || n > 0xffff) {
			s->fresh = 0;
			n = 0;
		}
		if (n + s->last > s->burst[0])		/* the look may fall into the middle of it */
			s->burst[0] = n + s->last;
		s->last = n;
		if (n) {
			s->est = n < s->est ? s->est - n : 0;
			s->cnt += n;
			s->sum[0] += n;
			s->t_out = now;
			s->back += n;
			if (s->probe && s->back > s->sent)
				s->probe = 0;		/* it slept: the count was right */
			if (!s->lim)
				sta_limit(l, s);	/* the first frames of a download: do not wait for the window */
		}
		sta_quiet(l, s, n);
		if (l->port[s->port].drain) {
			l->hold |= 1u << k;
			s->t_out = now;
		} else if (l->hold >> k & 1) {
			if (!s->lim) {
				l->hold &= ~(1u << k);
			} else if (!s->probe && s->est <= s->lim - s->lim / 8) {
				if (n && l->target && !s->doze && sta_starved(l, s, n, burst) &&
				    s->lim < STA_LIM_MAX) {
					/* the chip may have run out of frames before we heard of it */
					s->peak[0] = 2 * (s->lim * STA_WINDOW / l->target);
					sta_limit(l, s);
					l->st.starved++;
				}
				l->hold &= ~(1u << k);
			} else if (now - s->t_out > sta_patience(s) * l->mhz) {
				sta_stall(l, k, now);
			}
		} else if (!s->probe && s->lim && s->est >= s->lim) {
			sta_hold(l, k, now);
		}
		sum[s->port] += s->est;
	}
	sta_held(l, now);

	for (p = 0; p < 2; p++) {
		u32 used = page[4 * p + STA_USED], over = sum[p] > used ? sum[p] - used : 0;

		if (!news[p])
			continue;
		l->port[p].looks++;
		if (over < l->port[p].over)
			l->port[p].over = over;
	}

	if (now - l->t_window >= STA_WINDOW * l->mhz) {
		l->t_window = now;
		sta_window(l);
	}
}

static void ring_set(struct stas *l, u32 port, u32 full)
{
	u32 k;

	l->ring[port].full = full;
	for (k = 1; k < STA_N; k++) {
		if (l->s[k].port != port)
			continue;
		if (full && !l->count)
			l->full |= 1u << k;
		else
			l->full &= ~(1u << k);
	}
}

void sta_rings(struct stas *l, u32 on, u32 count)
{
	u32 i;

	l->count = count;
	l->full = 0;
	l->ring[0].full = l->ring[1].full = 0;
	if (on)		/* else the counters stay for the host */
		for (i = 0; i < sizeof(l->ring) / 4; i++)
			((u32 *)l->ring)[i] = 0;
}

/*
 * The frames for a port wait in the ring of its WDMA until WED has a token for them and the chip takes them. When it is
 * full, the PSE stops who sends to the port. An empty ring has its DMA index one ahead of the CPU index (measured), and
 * a full one has both the same. An empty one has that, too, after a reset, until the driver gives it buffers, and all
 * that goes there would wait for good. So it only counts as full when it was filling up before and the port is up.
 */
void sta_ring(struct stas *l, u32 port, u32 crx, u32 drx, u32 now)
{
	struct ring *r = &l->ring[port];
	u32 used = (drx - crx - 1) & (RING_N - 1);

	if (used == RING_N - 1 && (r->used < RING_N / 2 || !l->port[port].up))
		used = 0;
	r->used = used;
	if (used > r->max)
		r->max = used;
	if (r->full) {
		r->time += (now - r->t_look) >> 8;
		if (used <= RING_FULL / 2)
			ring_set(l, port, 0);
	} else if (used >= RING_FULL) {
		r->times++;
		ring_set(l, port, 1);
	}
	r->t_look = now;
}
