// SPDX-License-Identifier: GPL-2.0-only
/*
 * test.c: host unit tests of the tops-aqm engine (aqm.c) and frame parser (parse.h). Build and run: make -C test.
 * Each test checks a property the design states (README.md), with exact expected values.
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "../aqm.h"
#include "../sta.h"
#include "../parse.h"

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); \
	printf(__VA_ARGS__); printf("\n"); } } while (0)

#define CHECK_QUIET(c, ...) do { if (!(c)) CHECK(0, __VA_ARGS__); } while (0)	/* in long loops: count failures only */

/* --- memory for parse.h ---------------------------------------------------------------------------------------- */
static unsigned char mem[1 << 16];
static inline u32 rdw(u32 a) { u32 v; memcpy(&v, mem + a, 4); return v; }
static inline void wrw(u32 a, u32 v) { memcpy(mem + a, &v, 4); }

/* --- engine harness -------------------------------------------------------------------------------------------- */
static struct aqm Q;
static struct aqm_cfg C;
static u32 dropped[AQM_NPKT], ndropped, dropreason[4];
static void on_drop(void *ctx, u32 id, u32 r) { (void)ctx; dropped[ndropped++ % AQM_NPKT] = id; dropreason[r]++; }

#define MHZ 800u
static int slots;
static unsigned char slot[AQM_NLINK << 7];
static void setup(u32 feat, u32 cap, u32 ackf)
{
	memset(&C, 0, sizeof(C));
	C.target = 5000 * MHZ;
	C.interval = 100000 * MHZ;
	C.l4s_step = 1000 * MHZ;
	C.feat = feat;
	C.cap = cap;
	C.mtu = 1514;
	C.quantum = 1514;
	aqm_cfg_law(&C);
	aqm_init(&Q, &C, ackf, on_drop, 0);
	if (slots)	/* the records in 128-byte slots, as in the packet SRAM with DRAM buffers (D3) */
		aqm_pool(&Q, slot, 7, AQM_NLINK);
	ndropped = 0;
	dropreason[0] = dropreason[1] = dropreason[2] = dropreason[3] = 0;
}

/* length and flags of a waiting frame */
static u32 qlen(u32 id) { return Q.link[id] >> 12 & 0xfff; }
static u32 qflags(u32 id) { return Q.link[id] >> 24; }

static void put(u32 id, u32 flow, u32 host, u32 len, u32 flags, u32 now)
{
	struct aqm_pkt p = { .len = len, .sig = flow, .flags = flags };

	aqm_enqueue(&Q, id, &p, flow, host, now);
}

static void t_law(void)
{
	setup(31, 240, 0);
	CHECK(C.law[1] == C.interval, "law[1] %u", C.law[1]);
	CHECK(C.law[4] == C.interval / 2, "law[4] %u want %u", C.law[4], C.interval / 2);
	CHECK(C.law[16] == C.interval / 4, "law[16] %u", C.law[16]);
	/* law[2] = interval / 1.41421 */
	CHECK(abs((int)C.law[2] - 56568542) < 30000, "law[2] %u", C.law[2]);
}

static void t_fifo(void)
{
	u32 i;

	setup(31, 240, 0);
	for (i = 0; i < 5; i++)
		put(i, 7, 1, 1000, 0, 0);
	for (i = 0; i < 5; i++)
		CHECK(aqm_dequeue(&Q, 10) == i, "fifo order at %u", i);
	CHECK(aqm_dequeue(&Q, 10) == AQM_NONE, "empty");
	CHECK(Q.st.backlog == 0, "backlog %u", Q.st.backlog);
}

/* two backlogged flows of one host, equal sizes: they alternate after the first quantum */
static void t_flows(void)
{
	u32 i, n[2] = { 0, 0 };

	setup(31, 240, 0);
	for (i = 0; i < 20; i++)
		put(i, i & 1, 3, 1514, 0, 0);
	for (i = 0; i < 20; i++) {
		u32 id = aqm_dequeue(&Q, 1);

		n[id & 1]++;
		if (i >= 2)
			CHECK(abs((int)n[0] - (int)n[1]) <= 1, "flows at %u: %u/%u", i, n[0], n[1]);
	}
}

/* host fairness: host 1 has 4 flows, host 2 one flow; both get half the bytes */
static void t_hosts(void)
{
	u32 i, id = 0, b[3] = { 0, 0, 0 };

	setup(31, 600, 0);
	for (i = 0; i < 100; i++)
		put(id++, 10 + (i % 4), 1, 1514, 0, 0);
	for (i = 0; i < 100; i++)
		put(id++, 20, 2, 1514, 0, 0);
	for (i = 0; i < 100; i++) {
		u32 x = aqm_dequeue(&Q, 1);

		b[x < 100 ? 1 : 2] += 1514;
	}
	CHECK(abs((int)b[1] - (int)b[2]) <= 2 * 1514, "host bytes %u vs %u", b[1], b[2]);
	/* without host fairness the 4 flows of host 1 get 4/5 */
	setup(31 & ~F_HOSTS, 600, 0);
	id = 0;
	b[1] = b[2] = 0;
	for (i = 0; i < 100; i++)
		put(id++, 10 + (i % 4), 1, 1514, 0, 0);
	for (i = 0; i < 100; i++)
		put(id++, 20, 2, 1514, 0, 0);
	for (i = 0; i < 100; i++) {
		u32 x = aqm_dequeue(&Q, 1);

		b[x < 100 ? 1 : 2] += 1514;
	}
	CHECK(b[1] == 80 * 1514 && b[2] == 20 * 1514, "flow-only shares %u %u", b[1] / 1514, b[2] / 1514);
}

/*
 * CoDel on one flow: arrivals every 0.5 ms from t = 0, one departure per 1 ms from t = 1 ms, FIFO. Departure k
 * (t = k ms) carries frame k - 1, which arrived at (k - 1) / 2 ms: sojourn (k + 1) / 2 ms, not below the 5 ms
 * target from k = 9. first_above = 9 + 100 ms, so the first drop (or mark) is at the departure at t = 109 ms. Then
 * the control law: next = 109 + 100 / sqrt(1) = 209 ms, then 209 + 100 / sqrt(2) = 279.7 -> departure 280 ms, then
 * 279.7 + 100 / sqrt(3) = 337.4 (after the end at 300 ms): exactly three signals.
 */
/*
 * ecn 0: not-ECT frames, ECN off: dropped. 1: ECT(0), ECN on: marked. 2: ECT(1) on a direction with F_DROP_UP as
 * tops.c sets it up (F_ECN and F_L4S off, F_OVLD_DROP on): classic CoDel, dropped at the same times.
 */
static void t_codel(int ecn)
{
	u32 t, id = 0, first = 0, ndrop = 0, nmark = 0, out, sig[8], ns = 0;
	u32 feat = ecn == 1 ? 31 : ecn == 2 ? ((31 & ~(F_ECN | F_L4S)) | F_OVLD_DROP) : 31 & ~F_ECN;

	setup(feat, 680, 0);
	for (t = 0; t < 300 * 1000; t += 500) {
		u32 now = t * MHZ;

		put(id % AQM_NPKT, 5, 1, 1514, ecn == 1 ? 2 : ecn == 2 ? 1 : 0, now);
		id++;
		if (t % 1000 == 0 && t) {
			u32 before = ndropped;

			out = aqm_dequeue(&Q, now);
			if (out != AQM_NONE && (Q.cur.flags & PF_MARK)) {
				nmark++;
				if (!first)
					first = t;
				if (ns < 8)
					sig[ns++] = t;
			}
			if (ndropped > before) {
				ndrop += ndropped - before;
				if (!first)
					first = t;
				if (ns < 8)
					sig[ns++] = t;
			}
		}
		if (Q.st.backlog > 600)
			break;
	}
	CHECK(first == 109000, "%s: first signal at %u us, want 109000", ecn ? "ecn" : "drop", first);
	CHECK(ns == 3 && sig[0] == 109000 && sig[1] == 209000 && sig[2] == 280000, "%s: %u signals at %u %u %u",
	      ecn ? "ecn" : "drop", ns, sig[0], ns > 1 ? sig[1] : 0, ns > 2 ? sig[2] : 0);
	if (ecn == 1)
		CHECK(nmark == 3 && dropreason[0] == 0 && ndrop == 0, "ecn: marks %u, drops %u", nmark, dropreason[0]);
	else
		CHECK(dropreason[0] == 3 && nmark == 0, "drop (%d): codel drops %u marks %u", ecn, dropreason[0], nmark);
}

/*
 * a queue that never drains for 16 s (three wraps of the cycle counter): 200 frames of one flow stand, one leaves
 * every 100 us, so every frame waits 20 ms. After the first second CoDel must act in every half second.
 */
static void t_codel_wrap(u32 start)
{
	u32 id, i, us, last = 0, quiet = 0;

	setup(F_HOSTS, 240, 0);
	for (i = 0; i < 200; i++)
		put(i, 5, 1, 1514, 0, start);
	for (us = 100; us <= 16000000; us += 100) {
		u32 now = start + us * MHZ;

		ndropped = 0;
		id = aqm_dequeue(&Q, now);
		CHECK_QUIET(id != AQM_NONE, "empty at %u us", us);
		put(id, 5, 1, 1514, 0, now);
		for (i = 0; i < ndropped; i++)
			put(dropped[i], 5, 1, 1514, 0, now);
		if (!(us % 500000)) {
			if (us > 1000000 && Q.st.drop_codel == last)
				quiet++;
			last = Q.st.drop_codel;
		}
	}
	CHECK(!quiet, "CoDel idle in %u of 30 half seconds of standing queue (start %u)", quiet, start);
}

/* one ECN flow that leaves slower than CoDel wants to mark (a frame every 25 ms): marks go on for 16 s all the same */
static void t_codel_ecn_slow(void)
{
	u32 id, i, ms, last = 0, quiet = 0;

	setup(F_ECN | F_HOSTS, 240, 0);
	for (i = 0; i < 100; i++)
		put(i, 5, 1, 1514, 2, 0);
	for (ms = 25; ms <= 16000; ms += 25) {
		u32 now = ms * 1000 * MHZ;

		id = aqm_dequeue(&Q, now);
		CHECK_QUIET(id != AQM_NONE, "empty at %u ms", ms);
		put(id, 5, 1, 1514, 2, now);
		if (!(ms % 500)) {
			if (ms > 1000 && Q.st.mark_codel == last)
				quiet++;
			last = Q.st.mark_codel;
		}
	}
	CHECK(!quiet, "no marks in %u of 30 half seconds", quiet);
}

/* keeps 200 frames of flow 5 standing from *us on, for ms milliseconds, one leaving every 100 us */
static void stand(u32 *us, u32 ms)
{
	u32 id, i, end = *us + ms * 1000;

	for (; *us != end; *us += 100) {
		ndropped = 0;
		id = aqm_dequeue(&Q, *us * MHZ);
		if (id != AQM_NONE)
			put(id, 5, 1, 1514, 0, *us * MHZ);
		for (i = 0; i < ndropped; i++)
			put(dropped[i], 5, 1, 1514, 0, *us * MHZ);
	}
}

/*
 * a flow that comes back after a pause of ms: a full interval without drops, then one drop first (count 1) if the pause
 * was longer than 16 intervals. The pause itself is only seen through aqm_tick(), as in sched_core().
 */
static void t_codel_pause(u32 ms)
{
	u32 us = 100, i, before;

	setup(F_HOSTS, 240, 0);
	for (i = 0; i < 200; i++)
		put(i, 5, 1, 1514, 0, 0);
	stand(&us, 2000);
	CHECK(Q.flow[5].dropping && Q.flow[5].count > 4, "not dropping before the pause (count %u)", Q.flow[5].count);
	while (aqm_dequeue(&Q, us * MHZ) != AQM_NONE)
		;
	CHECK(!Q.flow[5].first_above, "first_above left in an empty flow");
	for (i = 0; i < ms; i++, us += 1000)
		aqm_tick(&Q, us * MHZ);
	before = Q.st.drop_codel;
	for (i = 0; i < 200; i++)
		put(i, 5, 1, 1514, 0, us * MHZ);
	stand(&us, 95);
	CHECK(Q.st.drop_codel == before, "%u drops in the first interval after %u ms", Q.st.drop_codel - before, ms);
	stand(&us, 20);
	CHECK(Q.flow[5].dropping && Q.flow[5].count == 1, "count %u after a pause of %u ms", Q.flow[5].count, ms);
}

/* the overflow drop empties a flow too: nothing of the old interval may be left */
static void t_codel_overflow_empty(void)
{
	setup(F_HOSTS, 240, 0);
	C.cap = 2;
	put(0, 5, 1, 1514, 0, 0);
	Q.flow[5].first_above = 1234;
	put(1, 6, 1, 100, 0, 0);
	put(2, 7, 1, 100, 0, 0);		/* over the cap: the longest flow, 5, loses its only frame */
	CHECK(Q.flow[5].qlen == 0 && !Q.flow[5].first_above, "first_above %u with %u frames", Q.flow[5].first_above,
	      Q.flow[5].qlen);
}

/* the clock at 0 while dropping: the time kept is behind it, not ahead */
static void t_codel_clock_zero(void)
{
	u32 i;

	setup(F_HOSTS, 240, 0);
	for (i = 0; i < 20; i++)
		put(i, 5, 1, 1514, 0, 0u - 50000 * MHZ);
	aqm_tick(&Q, 0);
	Q.clk = 0;
	Q.flow[5].first_above = ~0u - 5;
	Q.flow[5].dropping = 1;
	Q.flow[5].count = 1;
	Q.flow[5].drop_next = ~0u - 5;
	aqm_dequeue(&Q, 0);
	CHECK(Q.flow[5].dropping, "left the drop phase at clock 0");
	aqm_dequeue(&Q, 0);
	CHECK(Q.flow[5].dropping, "left the drop phase at clock 0, second call");
}

/* the clock over 60 s in uneven steps, against 64-bit arithmetic */
static void t_clock(void)
{
	unsigned long long t = 0;
	u32 k;

	setup(F_HOSTS, 240, 0);
	for (k = 0; t < 60ull * 1000000 * MHZ; k++) {
		t += 1 + (k * 7919ull) % 3000017;
		aqm_tick(&Q, (u32)t);
	}
	CHECK(Q.clk == (u32)(t >> 10), "clock %u, want %u", Q.clk, (u32)(t >> 10));
}

/* L4S: ECT(1) frames are marked when their sojourn is above 1 ms, never dropped by CoDel */
static void t_l4s(void)
{
	u32 out;

	setup(31, 240, 0);
	put(1, 9, 1, 1514, 1, 0);
	put(2, 9, 1, 1514, 1, 0);
	put(3, 9, 1, 1514, 3, 0);
	out = aqm_dequeue(&Q, 500 * MHZ);
	CHECK(out == 1 && !(Q.cur.flags & PF_MARK), "below step: no mark");
	out = aqm_dequeue(&Q, 1500 * MHZ);
	CHECK(out == 2 && (Q.cur.flags & PF_MARK), "above step: mark");
	out = aqm_dequeue(&Q, 200000 * MHZ);
	CHECK(out == 3 && !(Q.cur.flags & PF_MARK) && Q.st.drop_codel == 0, "CE stays, no drop");
	CHECK(Q.st.mark_l4s == 1, "l4s marks %u", Q.st.mark_l4s);
}

static void putack(u32 id, u32 flow, u32 sig, u32 ack, u32 pack)
{
	struct aqm_pkt p = { .len = 66, .ack = ack, .sig = sig, .flags = pack ? PF_PACK : 0 };

	aqm_enqueue(&Q, id, &p, flow, 1, 0);
}

static void t_ackf(void)
{
	u32 i;

	setup(31, 240, 1);
	for (i = 0; i < 5; i++)
		putack(i, 4, 0x1234, 1000 + i * 100, 1);
	CHECK(Q.st.backlog == 1 && Q.st.drop_ack == 4, "5 acks -> 1 (backlog %u drops %u)", Q.st.backlog,
	      Q.st.drop_ack);
	CHECK(aqm_dequeue(&Q, 1) == 4 && QP(&Q, 4)->ack == 1400, "the newest ACK is kept");
	/* duplicate ACK (same number) is never filtered; another signature neither; a data frame stops it */
	setup(31, 240, 1);
	putack(0, 4, 0x1234, 1000, 1);
	putack(1, 4, 0x1234, 1000, 1);
	putack(2, 4, 0x9999, 1100, 1);
	putack(3, 4, 0x9999, 1200, 0);
	putack(4, 4, 0x9999, 1300, 1);
	CHECK(Q.st.backlog == 5 && Q.st.drop_ack == 0, "no filtering: backlog %u drops %u", Q.st.backlog,
	      Q.st.drop_ack);
	for (i = 0; i < 5; i++)
		CHECK(aqm_dequeue(&Q, 1) == i, "order kept at %u", i);
	/* off for this direction */
	setup(31, 240, 0);
	for (i = 0; i < 3; i++)
		putack(i, 4, 0x1234, 1000 + i, 1);
	CHECK(Q.st.backlog == 3, "filter off: backlog %u", Q.st.backlog);
	/* tail replacement in the middle of a longer queue keeps the list consistent */
	setup(31, 240, 1);
	putack(0, 4, 0x1, 1, 0);
	putack(1, 4, 0x1, 2, 0);
	putack(2, 4, 0x1, 3, 1);
	putack(3, 4, 0x1, 4, 1);
	putack(4, 4, 0x1, 5, 1);
	CHECK(aqm_dequeue(&Q, 1) == 0 && aqm_dequeue(&Q, 1) == 1 && aqm_dequeue(&Q, 1) == 4 &&
	      aqm_dequeue(&Q, 1) == AQM_NONE, "list after replacements");
}

/* overflow: the fat flow loses its head, the thin flow keeps its frame */
static void t_overflow(void)
{
	u32 i, seen1 = 0;

	setup(31, 10, 0);
	put(100, 2, 1, 1514, 0, 0);
	for (i = 0; i < 15; i++)
		put(i, 1, 1, 1514, 0, 0);
	CHECK(Q.st.backlog == 10 && Q.st.drop_over == 6, "backlog %u drops %u", Q.st.backlog, Q.st.drop_over);
	for (i = 0; i < 6; i++)
		CHECK(dropped[i] == i, "dropped head %u = %u", i, dropped[i]);
	for (i = 0; i < 10; i++)
		if (aqm_dequeue(&Q, 1) == 100)
			seen1 = 1;
	CHECK(seen1, "thin flow kept");
}

/* overflow with many flows that grow and shrink: every frame dropped comes from a flow with 3/4 of the longest */
static void t_overfat(void)
{
	u32 rnd = 1, i, k, id, bytes[AQM_NFLOW] = { 0 }, drops = 0, bad = 0, freel[AQM_NPKT], nf = 0;
	static u32 of[AQM_NPKT];

	setup(31, 300, 0);
	for (i = 0; i < AQM_NPKT; i++)
		freel[nf++] = i;
	for (i = 0; i < 200000; i++) {
		u32 fl, len, most = 0;

		rnd = rnd * 1103515245u + 12345u;
		/* some flows send more than others, which ones changes with time */
		fl = (rnd >> 16) % 3 ? ((rnd >> 18) % 7 + i / 5000) % AQM_NFLOW : (rnd >> 18) % AQM_NFLOW;
		len = (rnd >> 28) < 4 ? 66 : 1514;
		if ((rnd >> 8) % 8) {
			id = freel[--nf];
			ndropped = 0;
			of[id] = fl;
			put(id, fl, fl % 5, len, 0, i);
			bytes[fl] += len;
			for (k = 0; k < AQM_NFLOW; k++)
				if (bytes[k] > most)
					most = bytes[k];
			for (k = 0; k < ndropped; k++) {
				u32 d = of[dropped[k]];

				if (bytes[d] < most - most / 4)
					bad++;
				bytes[d] -= qlen(dropped[k]);
				freel[nf++] = dropped[k];
				drops++;
			}
		} else {
			id = aqm_dequeue(&Q, i);
			if (id != AQM_NONE) {
				bytes[of[id]] -= Q.cur.len;
				freel[nf++] = id;
			}
		}
	}
	CHECK(drops > 100000 && !bad, "%u drops, %u from a flow that is not among the longest", drops, bad);
	CHECK(Q.st.backlog <= 300, "backlog %u", Q.st.backlog);
}

/* any id, length, flags and port, ACK filter on: what comes out is what went in, in the order of its flow */
static void t_records(void)
{
	static struct { u32 len, ack, now, seq; u8 flags, tx, fl; } in[AQM_NLINK];
	static u32 freel[AQM_NLINK];
	u32 rnd = 7, i, k, id, n = slots ? AQM_NLINK : AQM_NPKT, nf = 0, seq = 0, out = 0, bad = 0, gone[8], lost = 0;
	u32 now = 0xfff00000u, top = 0;

	setup(F_ECN | F_HOSTS, n - 8, 1);
	C.target = ~0u;			/* no CoDel, no marks: only the ACK filter and the overflow drop */
	C.feat &= ~F_ECN;
	for (i = 0; i < n; i++)
		freel[nf++] = i;
	memset(gone, 0, sizeof(gone));
	for (i = 0; i < 400000; i++) {
		rnd = rnd * 1103515245u + 12345u;
		now += rnd >> 20;
		if (nf && (rnd >> 8) % 16 < (i / 20000 % 2 ? 6 : 11)) {
			u32 r = rnd >> 12, at = r % nf;
			struct aqm_pkt p = { .len = 54 + r % 1995, .ack = i, .tx = r >> 3, .flags = r >> 5 };

			id = freel[at];
			freel[at] = freel[--nf];
			p.flags &= ~PF_MARK;
			in[id].fl = r >> 7 & 7;
			p.sig = 0x100 * in[id].fl;
			in[id].len = p.len;
			in[id].tx = p.tx;
			in[id].flags = p.flags & ~PF_L4S;
			in[id].now = now;
			in[id].seq = ++seq;
			ndropped = 0;
			aqm_enqueue(&Q, id, &p, in[id].fl, in[id].fl % 3, now);
			for (k = 0; k < ndropped; k++)
				freel[nf++] = dropped[k];
			lost += ndropped;
			if (id > top)
				top = id;
		} else {
			id = aqm_dequeue(&Q, now);
			if (id == AQM_NONE)
				continue;
			out++;
			bad += Q.cur.len != in[id].len || Q.cur.tx != in[id].tx;
			bad += (Q.cur.flags & ~PF_L4S) != in[id].flags;
			bad += in[id].now - Q.cur.ts > 255 || in[id].seq <= gone[in[id].fl];
			gone[in[id].fl] = in[id].seq;
			freel[nf++] = id;
		}
	}
	CHECK(!bad && out > 100000 && lost > 1000 && top == n - 1, "%u of %u wrong, %u dropped, ids to %u", bad, out,
	      lost, top);
	CHECK(nf + Q.st.backlog == n, "%u free and %u waiting of %u", nf, Q.st.backlog, n);
}

/* a longer ACK that replaces one makes its flow longer too: the overflow has to see it */
static void t_overack(void)
{
	struct aqm_pkt p = { .len = 114, .ack = 2, .flags = PF_PACK };
	u32 i;

	setup(31, 7, 1);
	for (i = 0; i < 3; i++)
		put(10 + i, 2, 1, 1300, 0, 0);
	putack(13, 2, 0x1, 1, 1);
	Q.link[13] = (Q.link[13] & ~(0xfffu << 12)) | 54 << 12;
	Q.flow[2].bytes = 3 * 1300 + 54;
	for (i = 0; i < 4; i++)
		put(i, 1, 1, 1000, 0, 0);
	CHECK(ndropped == 1 && dropped[0] == 0, "first overflow drops the head of the longest flow");
	p.sig = QP(&Q, 13)->sig;
	aqm_enqueue(&Q, 14, &p, 2, 1, 0);
	put(20, 3, 1, 66, 0, 0);
	CHECK(dropped[ndropped - 1] == 10, "the flow that grew by an ACK loses the frame, not %u", dropped[ndropped - 1]);
}

/* above 3/4 of the cap: the ECN flow with at least its share gets its head marked once; others, non-ECT, L4S not */
static void t_overmark(void)
{
	u32 i, out, marked = 0;

	setup(31, 40, 0);
	for (i = 0; i < 6; i++)
		put(100 + i, 2, 1, 1514, 2, 0);
	for (i = 0; i < 30; i++)
		put(i, 1, 1, 1514, 2, 0);
	CHECK(Q.nflows == 2 && Q.st.backlog == 36, "flows %u backlog %u", Q.nflows, Q.st.backlog);
	CHECK(Q.st.mark_over == 1 && (qflags(0) & PF_MARK) && Q.st.drop_over == 0, "big flow: marks %u head %u drops %u",
	      Q.st.mark_over, qflags(0) & PF_MARK, Q.st.drop_over);
	put(106, 2, 1, 1514, 2, 0);
	CHECK(Q.st.mark_over == 1 && !(qflags(100) & PF_MARK), "thin flow marked: %u", Q.st.mark_over);
	for (i = 0; i < 37; i++) {
		out = aqm_dequeue(&Q, 1);
		if (out != AQM_NONE && (Q.cur.flags & PF_MARK))
			marked++;
	}
	CHECK(marked == 1 && Q.nflows == 0 && Q.st.backlog == 0, "dequeued marks %u flows %u", marked, Q.nflows);
	/* past the cap it still drops (longest flow's head) */
	for (i = 0; i < 45; i++)
		put(i, 1, 1, 1514, 2, 0);
	CHECK(Q.st.drop_over == 5 && Q.st.backlog == 40, "cap: drops %u backlog %u", Q.st.drop_over, Q.st.backlog);

	setup(31, 40, 0);	/* not ECN-capable */
	for (i = 0; i < 36; i++)
		put(i, 1, 1, 1514, 0, 0);
	CHECK(Q.st.mark_over == 0, "not-ECT marked %u", Q.st.mark_over);
	setup(31 & ~F_ECN, 40, 0);	/* ECN off */
	for (i = 0; i < 36; i++)
		put(i, 1, 1, 1514, 2, 0);
	CHECK(Q.st.mark_over == 0, "ECN off marked %u", Q.st.mark_over);
	setup(31, 40, 0);	/* ECT(1) with L4S on: its own step, not this */
	for (i = 0; i < 36; i++)
		put(i, 1, 1, 1514, 1, 0);
	CHECK(Q.st.mark_over == 0, "L4S marked %u", Q.st.mark_over);
	setup(31 & ~F_L4S, 40, 0);	/* ECT(1) with L4S off is classic ECN */
	for (i = 0; i < 36; i++)
		put(i, 1, 1, 1514, 1, 0);
	CHECK(Q.st.mark_over == 1, "ECT(1) without L4S marked %u", Q.st.mark_over);
}

/*
 * F_OVLD_DROP (upload with F_DROP_UP): above 3/4 of the cap the flow with at least its share loses its head, any
 * ECN codepoint, once per head: the next drop only after the frame behind the dropped one has left. Nothing is marked.
 */
static void t_overdrop(void)
{
	u32 i, out, marked = 0, feat = (31 & ~(F_ECN | F_L4S)) | F_OVLD_DROP;

	setup(feat, 40, 0);
	for (i = 0; i < 6; i++)
		put(100 + i, 2, 1, 1514, 0, 0);
	for (i = 0; i < 30; i++)
		put(i, 1, 1, 1514, i & 3, 0);
	/* the 31st frame (backlog 31 > 30) drops flow 1's head (id 0); the next ones wait: head 1 is guarded */
	CHECK(Q.st.mark_over == 1 && dropreason[DR_OVLD] == 1 && dropped[0] == 0 && Q.st.backlog == 35,
	      "first: signals %u ovld drops %u dropped %u backlog %u", Q.st.mark_over, dropreason[DR_OVLD], dropped[0],
	      Q.st.backlog);
	CHECK(Q.st.drop_over == 0 && Q.st.drop_codel == 0 && Q.st.drop_ack == 0, "other drop counters %u %u %u",
	      Q.st.drop_over, Q.st.drop_codel, Q.st.drop_ack);
	put(30, 1, 1, 1514, 2, 0);
	CHECK(Q.st.mark_over == 1, "guarded head dropped again: %u", Q.st.mark_over);
	put(106, 2, 1, 1514, 2, 0);
	CHECK(Q.st.mark_over == 1, "thin flow signalled: %u", Q.st.mark_over);
	/* serve until frame 1 (the guarded head of flow 1) has left; the next frame of flow 1 drops its new head */
	for (i = 0; i < 4; i++) {
		out = aqm_dequeue(&Q, 1);
		if (out != AQM_NONE && (Q.cur.flags & PF_MARK))
			marked++;
	}
	CHECK(Q.flow[1].head != 1, "frame 1 still the head of flow 1");
	put(31, 1, 1, 1514, 0, 0);
	CHECK(Q.st.mark_over == 2 && dropreason[DR_OVLD] == 2, "after the head left: signals %u drops %u", Q.st.mark_over,
	      dropreason[DR_OVLD]);
	while ((out = aqm_dequeue(&Q, 1)) != AQM_NONE)
		if (Q.cur.flags & PF_MARK)
			marked++;
	CHECK(marked == 0 && Q.st.backlog == 0 && Q.nflows == 0, "marks %u backlog %u flows %u", marked, Q.st.backlog,
	      Q.nflows);
	CHECK(Q.flow[1].ovl == AQM_NONE && Q.flow[2].ovl == AQM_NONE, "guards cleared on empty flows: %u %u",
	      Q.flow[1].ovl, Q.flow[2].ovl);
	/* without F_OVLD_DROP and with F_ECN off nothing happens below the cap (as before) */
	setup(31 & ~F_ECN, 40, 0);
	for (i = 0; i < 36; i++)
		put(i, 1, 1, 1514, 2, 0);
	CHECK(Q.st.mark_over == 0 && ndropped == 0, "ECN off, no OVLD: signals %u drops %u", Q.st.mark_over, ndropped);
}

/* --- parser ---------------------------------------------------------------------------------------------------- */

static u32 csum(const unsigned char *p, u32 n)
{
	u32 s = 0, i;

	for (i = 0; i < n; i += 2)
		s += (p[i] << 8) | p[i + 1];
	while (s >> 16)
		s = (s & 0xffff) + (s >> 16);
	return ~s & 0xffff;
}

/* build an Ethernet frame at mem[base]; returns its length */
static u32 build(u32 base, u32 vlans, u32 v6, u32 tos, u32 proto, u32 tcpflags, u32 payload, const unsigned char *opt,
		 u32 optlen)
{
	unsigned char *p = mem + base;
	u32 off = 12, l3, l4, i, doff = 20 + optlen;

	memset(p, 0, 200);
	for (i = 0; i < 6; i++) {
		p[i] = 0x02;
		p[6 + i] = 0x04;
	}
	for (i = 0; i < vlans; i++) {
		p[off] = 0x81;
		p[off + 1] = 0x00;
		p[off + 3] = 5;
		off += 4;
	}
	p[off] = v6 ? 0x86 : 0x08;
	p[off + 1] = v6 ? 0xdd : 0x00;
	l3 = off + 2;
	if (v6) {
		u32 plen = (proto == 6 ? doff : 8) + payload;

		p[l3] = 0x60 | (tos >> 4);
		p[l3 + 1] = (tos & 0xf) << 4;
		p[l3 + 4] = plen >> 8;
		p[l3 + 5] = plen & 0xff;
		p[l3 + 6] = proto;
		p[l3 + 7] = 64;
		for (i = 0; i < 16; i++) {
			p[l3 + 8 + i] = 0x20 + i;	/* source */
			p[l3 + 24 + i] = 0x40 + i;	/* destination */
		}
		l4 = l3 + 40;
	} else {
		u32 tot = 20 + (proto == 6 ? doff : 8) + payload, c;

		p[l3] = 0x45;
		p[l3 + 1] = tos;
		p[l3 + 2] = tot >> 8;
		p[l3 + 3] = tot & 0xff;
		p[l3 + 8] = 64;
		p[l3 + 9] = proto;
		p[l3 + 12] = 10; p[l3 + 13] = 0; p[l3 + 14] = 0; p[l3 + 15] = 7;	/* source 10.0.0.7 */
		p[l3 + 16] = 1; p[l3 + 17] = 1; p[l3 + 18] = 1; p[l3 + 19] = 1;	/* destination 1.1.1.1 */
		c = csum(p + l3, 20);
		p[l3 + 10] = c >> 8;
		p[l3 + 11] = c & 0xff;
		l4 = l3 + 20;
	}
	p[l4] = 0x12; p[l4 + 1] = 0x34; p[l4 + 2] = 0x01; p[l4 + 3] = 0xbb;
	if (proto == 6) {
		p[l4 + 8] = 0xde; p[l4 + 9] = 0xad; p[l4 + 10] = 0xbe; p[l4 + 11] = 0xef;	/* ack */
		p[l4 + 12] = (doff / 4) << 4;
		p[l4 + 13] = tcpflags;
		if (optlen)
			memcpy(p + l4 + 20, opt, optlen);
		return l4 + doff + payload;
	}
	return l4 + 8 + payload;
}

static void parse_one(u32 base, u32 len, u32 up, u32 te, struct meta *m)
{
	struct frame f;

	f.base = base;
	f.len = len;
	f.have = 0;
	classify(&f, up, te, 0x1abc, m);
}

/* fields read by words give the same as by bytes, at every offset */
static void t_fields(void)
{
	struct frame f = { 1024, 96, 0, { 0 } };
	u32 i, bad = 0;

	for (i = 0; i < 100; i++)
		mem[1024 + i] = i * 167 + 13;
	for (i = 0; i + 4 <= 96; i++) {
		const unsigned char *b = mem + 1024 + i;

		f.have = 0;
		bad += fbe16(&f, i) != ((u32)b[0] << 8 | b[1]);
		f.have = 0;
		bad += fbe32(&f, i) != ((u32)b[0] << 24 | b[1] << 16 | b[2] << 8 | b[3]);
	}
	CHECK(!bad, "%u fields wrong", bad);
}

static void t_parse(void)
{
	static const unsigned char ts[12] = { 1, 1, 8, 10, 0, 0, 0, 1, 0, 0, 0, 2 };
	static const unsigned char sack[12] = { 1, 1, 5, 10, 0, 0, 0, 1, 0, 0, 0, 2 };
	struct meta m, m2;
	static u32 who[512];
	u32 len, i, k, same;

	len = build(0, 0, 0, 0x02, 6, 0x10, 0, ts, 12);
	parse_one(0, len, 1, 0, &m);
	CHECK(m.ip == 4 && m.l3 == 14 && (m.flags & PF_PACK) && m.ack == 0xdeadbeef && (m.flags & PF_ECN) == 2,
	      "v4 pure ack: ip %u l3 %u flags %x ack %x", m.ip, m.l3, m.flags, m.ack);
	len = build(0, 0, 0, 0, 6, 0x10, 100, ts, 12);
	parse_one(0, len, 1, 0, &m);
	CHECK(!(m.flags & PF_PACK), "data is not a pure ack");
	/* a frame that ends before its headers is not parsed from what the buffer held before it */
	len = build(0, 0, 0, 0, 6, 0x10, 0, 0, 0);
	parse_one(0, len, 1, 0, &m);
	CHECK(len == 54 && (m.flags & PF_PACK) && m.ack == 0xdeadbeef, "v4 ack of 54 bytes: len %u flags %x", len, m.flags);
	parse_one(0, 53, 1, 0, &m2);
	CHECK(m2.ip == 4 && !(m2.flags & PF_PACK) && m2.flow == m.flow, "cut in the TCP header: ip %u flags %x", m2.ip, m2.flags);
	parse_one(0, 37, 1, 0, &m2);
	CHECK(m2.ip == 4 && !(m2.flags & PF_PACK) && m2.host == m.host, "cut in the ports: ip %u flags %x", m2.ip, m2.flags);
	parse_one(0, 33, 1, 0, &m2);
	CHECK(m2.ip == 0 && m2.flags == 0, "cut in the IPv4 header: ip %u flags %x", m2.ip, m2.flags);
	len = build(0, 0, 1, 0, 6, 0x10, 0, 0, 0);
	parse_one(0, len, 1, 0, &m);
	CHECK(len == 74 && m.ip == 6 && (m.flags & PF_PACK), "v6 ack of 74 bytes: len %u ip %u flags %x", len, m.ip, m.flags);
	parse_one(0, 73, 1, 0, &m2);
	CHECK(m2.ip == 6 && !(m2.flags & PF_PACK), "v6 cut in the TCP header: ip %u flags %x", m2.ip, m2.flags);
	parse_one(0, 53, 1, 0, &m2);
	CHECK(m2.ip == 0 && m2.flags == 0, "cut in the IPv6 header: ip %u flags %x", m2.ip, m2.flags);
	len = build(0, 0, 0, 0, 6, 0x18, 0, ts, 12);
	parse_one(0, len, 1, 0, &m);
	CHECK(!(m.flags & PF_PACK), "PSH|ACK is not filterable");
	/* timestamps that do not fit into the header: never filterable, whatever stands behind the frame */
	for (i = 0; i < 8; i++) {
		static const unsigned char cut[2][4] = { { 1, 1, 1, 8 }, { 8, 10, 0, 0 } };

		len = build(0, 0, i & 1, 0, 6, 0x10, 0, cut[i >> 1 & 1], 4);
		mem[len] = i & 4 ? 10 : 0;
		parse_one(0, len, 1, 0, &m);
		CHECK(!(m.flags & PF_PACK), "cut timestamps %u: flags %x", i, m.flags);
	}
	/* a short frame gets zeros up to 60 or 64 bytes, and nothing else changes */
	for (len = 14; len < 60; len++) {
		struct frame f = { 1024, len, 0, { 0 } };
		u32 to = len & 1 ? 60 : 64, bad = 0, k;

		for (i = 0; i < 128; i++)
			mem[1024 + i] = i + 1;
		for (k = 0; k < PW; k++)
			fw(&f, k);
		pad_head(&f, to);
		for (i = 0; i < 128; i++)
			bad += mem[1024 + i] != (i >= len && i < to ? 0 : i + 1);
		for (k = 0; k < to; k++)
			bad += fb(&f, k) != (k < len ? k + 1 : 0);
		CHECK(!bad && f.len == len, "pad %u to %u: %u bytes wrong", len, to, bad);
	}
	len = build(0, 0, 0, 0, 6, 0x10, 0, sack, 12);
	parse_one(0, len, 1, 0, &m);
	CHECK(!(m.flags & PF_PACK), "SACK is not filterable");
	len = build(0, 2, 1, 0x01, 6, 0x10, 0, ts, 12);
	parse_one(0, len, 0, 0, &m);
	CHECK(m.ip == 6 && m.l3 == 22 && (m.flags & PF_PACK) && (m.flags & PF_V6) && (m.flags & PF_ECN) == 1,
	      "v6 two vlans: ip %u l3 %u flags %x", m.ip, m.l3, m.flags);
	/* hosts: upload by source, download by destination; IPv4 upload by tops_entry when stamped */
	len = build(0, 0, 0, 0, 17, 0, 50, 0, 0);
	parse_one(0, len, 1, 0, &m);
	parse_one(0, len, 0, 0, &m2);
	CHECK(m.host != m2.host, "v4 up/down hosts differ (%u %u)", m.host, m2.host);
	parse_one(0, len, 1, 5, &m2);
	parse_one(0, len, 1, 6, &m);
	CHECK(m.host != m2.host, "tops_entry decides the v4 upload host");
	parse_one(0, len, 0, 5, &m2);
	parse_one(0, len, 0, 6, &m);
	CHECK(m.host == m2.host, "tops_entry not used for download");
	/* flows: the same tuple maps to the same flow; the up/down view of one packet too (same tuple) */
	len = build(0, 0, 0, 0, 6, 0x18, 100, 0, 0);
	parse_one(0, len, 1, 0, &m);
	parse_one(0, len, 0, 0, &m2);
	CHECK(m.flow == m2.flow && m.flow < AQM_NFLOW, "flow %u %u", m.flow, m2.flow);
	mem[14 + 20 + 1] ^= 1;	/* other source port */
	parse_one(0, len, 1, 0, &m2);
	CHECK(m.flow != m2.flow || m.sig != m2.sig, "another port, another flow or signature");
	/* ports that go up together: flow and the upper bits of the signature still tell nearly all flows apart */
	for (i = same = 0; i < 512; i++) {
		mem[14 + 20] = mem[14 + 22] = (4096 + i) >> 8;
		mem[14 + 21] = mem[14 + 23] = i;
		parse_one(0, len, 1, 0, &m);
		who[i] = m.flow << 16 | (m.sig & (0x10000 - AQM_WAYS));
		for (k = 0; k < i; k++)
			same += who[k] == who[i];
	}
	CHECK(same < 3, "%u pairs of 512 flows look the same", same);
	/* not IP */
	memset(mem, 0, 64);
	mem[12] = 0x88;
	mem[13] = 0xb5;
	parse_one(0, 64, 1, 0, &m);
	CHECK(m.ip == 0 && m.flags == 0, "non-IP");
}

/* classify() without its short way for IPv4, as it was */
static void classify_long(struct frame *f, u32 dir_up, u32 tops_entry, u32 foe, struct meta *m)
{
	u32 off = 12, et, n;

	m->ack = 0;
	m->flags = 0;
	m->l3 = 0;
	m->ip = 0;
	m->host = 0;
	m->sig = foe & 0xffff;
	m->flow = (foe ^ (foe >> 8)) % AQM_NFLOW;
	et = fbe16(f, off);
	for (n = 0; n < 2 && (et == 0x8100 || et == 0x88a8); n++) {
		off += 4;
		et = fbe16(f, off);
	}
	classify_l3(f, et, n ? off + 2 : 14, dir_up, tops_entry, m);
}

static u32 rnd(void)
{
	static u32 x = 2463534242u;

	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	return x;
}

/* what classify() and classify_long() make of the frame at mem[0]; 1: they differ */
static u32 short_differs(u32 len, u32 up, u32 te, u32 *trailer, u32 *pack)
{
	struct frame f = { 0, len, 0, { 0 } }, g = f;
	u32 shortway = (rdw(12) & 0x00ffffff) == 0x00450008;
	struct meta m, m2;

	memset(&m, 0xa5, sizeof(m));
	memset(&m2, 0xa5, sizeof(m2));
	classify(&f, up, te, 0x1abc, &m);
	classify_long(&g, up, te, 0x1abc, &m2);
	/* the one difference: a frame with a trailer is no pure ACK the short way */
	if (shortway && len > 14 + 20 + 60 && (m2.flags & PF_PACK) && !(m.flags & PF_PACK)) {
		m2.flags &= ~PF_PACK;
		m2.ack = 0;
		(*trailer)++;
	}
	*pack += !!(m.flags & PF_PACK);
	return m.ack != m2.ack || m.sig != m2.sig || m.host != m2.host || m.flow != m2.flow || m.flags != m2.flags ||
	       m.l3 != m2.l3 || m.ip != m2.ip;
}

/*
 * The short way for IPv4 gives what the long one gives: frames as build() makes them, with random addresses, ports,
 * ECN field and TCP flags, some of them broken in one byte of the headers, some fragments, some with a trailer.
 */
static void t_short(void)
{
	static const unsigned char opts[6][12] = {
		{ 1, 1, 8, 10, 0, 0, 0, 1, 0, 0, 0, 2 },	/* NOP NOP timestamps */
		{ 8, 10, 0, 0, 0, 1, 0, 0, 0, 2, 1, 1 },	/* timestamps NOP NOP */
		{ 1, 1, 5, 10, 0, 0, 0, 1, 0, 0, 0, 2 },	/* SACK */
		{ 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0 },		/* NOPs, end of list */
		{ 1, 1, 8, 10, 1, 1, 8, 10, 1, 1, 1, 1 },
		{ 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
	};
	u32 i, k, bad = 0, packs = 0, short_way = 0, trailer = 0;

	for (i = 0; i < 200000; i++) {
		u32 r = rnd(), proto = r & 3 ? 6 : (r & 4 ? 17 : 1), olen = r >> 4 & 1 ? 12 : (r >> 5 & 1 ? 4 : 0);
		u32 payload = r >> 6 & 3 ? 0 : rnd() % 70, tcpflags = r >> 8 & 3 ? 0x10 : rnd() & 0xff;
		u32 up = r >> 14 & 1, te = r >> 15 & 1 ? 2 + rnd() % 62 : 0, v6 = r >> 10 & 15 ? 0 : 1;
		u32 len = build(0, 0, v6, rnd() & 0xff, proto, tcpflags, payload, opts[rnd() % 6], olen);

		for (k = 26; k < 38; k++)	/* addresses and ports */
			mem[k] = rnd();
		if (!(r >> 16 & 15))		/* a fragment */
			mem[20 + (rnd() & 1)] |= 1 << (rnd() & 7);
		if (!(r >> 20 & 7))		/* one header byte broken */
			mem[14 + rnd() % 52] = rnd();
		if (len < 60)
			len = 60;
		if (!(r >> 23 & 15))		/* a trailer */
			len += rnd() % 48;
		short_way += (rdw(12) & 0x00ffffff) == 0x00450008;
		bad += short_differs(len, up, te, &trailer, &packs);
	}
	CHECK(!bad, "short and long way differ for %u frames", bad);
	CHECK(packs > 20000 && short_way > 150000 && trailer > 100,
	      "%u pure ACKs, %u frames the short way, %u trailers", packs, short_way, trailer);
}

/*
 * The same at the edges, each case once: frame lengths around 94 bytes, with and without a VLAN tag, IP header lengths
 * 5 and 6, every TCP data offset with NOPs and with timestamps in front, an IP length that says more or less than
 * the headers, fragments, other TCP flags, both directions.
 */
static void t_short_edges(void)
{
	static const u32 lens[] = { 60, 61, 65, 66, 93, 94, 95, 96 };
	unsigned char opt[40];
	u32 vl, ihl, doff, o, fr, fl, up, li, dt, bad = 0, n = 0, trailer = 0, packs = 0, late = 0, cut = 0;

	for (vl = 0; vl < 2; vl++)
	for (ihl = 5; ihl < 7; ihl++)
	for (doff = 5; doff < 16; doff++)
	for (o = 0; o < 2; o++)
	for (fr = 0; fr < 4; fr++)
	for (fl = 0; fl < 2; fl++)
	for (up = 0; up < 2; up++)
	for (dt = 0; dt < 3; dt++)
	for (li = 0; li < 8; li++) {
		u32 l3 = 14 + 4 * vl, len, tot;

		memset(opt, 1, sizeof(opt));
		if (o && doff >= 8) {
			opt[2] = 8;
			opt[3] = 10;
			memset(opt + 4, 0, 8);
		}
		len = build(0, vl, 0, 2, 6, fl ? 0x18 : 0x10, 0, opt, doff * 4 - 20);
		mem[l3] = 0x40 | ihl;
		tot = 20 + doff * 4 + 4 * dt - 4;	/* the IP length: 4 short, right, 4 over */
		mem[l3 + 2] = tot >> 8;
		mem[l3 + 3] = tot & 0xff;
		if (fr)				/* DF, MF, an offset */
			mem[l3 + 6 + (fr == 3)] |= fr == 1 ? 0x40 : fr == 2 ? 0x20 : 1;
		cut += lens[li] < len;		/* also frames that end inside the headers they announce */
		n++;
		late += (!vl && ihl == 5 && lens[li] > 94);
		bad += short_differs(lens[li], up, 0, &trailer, &packs);
	}
	CHECK(!bad, "short and long way differ for %u of %u frames at the edges", bad, n);
	CHECK(n > 5000 && packs > 100 && trailer > 20 && trailer < late && cut > 1000,
	      "%u frames, %u pure ACKs, %u trailers of %u, %u cut short", n, packs, trailer, late, cut);
}

/*
 * A frame that ends inside the TCP header it announces: 60 to 65 bytes with a header of 32 bytes (NOP, NOP,
 * timestamp), a pure ACK by its IP length. The short way leaves these to the long one.
 */
static void t_short_cut(void)
{
	unsigned char opt[12] = { 1, 1, 8, 10 };
	u32 len, up, trailer = 0, packs = 0;

	for (len = 60; len <= 66; len++)
	for (up = 0; up < 2; up++) {
		u32 full = build(0, 0, 0, 2, 6, 0x10, 0, opt, 12);

		CHECK(full == 66, "the pure ACK with a timestamp has %u bytes", full);
		memset(mem + len, 0x5a, 66 - len);	/* what lies behind the frame is not the frame */
		CHECK(!short_differs(len, up, 0, &trailer, &packs), "short and long way differ at %u of 66 bytes", len);
	}
	CHECK(packs == 2 && !trailer, "%u pure ACKs (only the whole frames), %u trailers", packs, trailer);
}

static void t_ce(void)
{
	u32 tos, len, l3 = 14;

	for (tos = 0; tos < 256; tos++) {
		len = build(256, 0, 0, tos, 17, 0, 10, 0, 0);
		(void)len;
		set_ce(256, l3, 0);
		CHECK((mem[256 + l3 + 1] & 3) == 3, "CE, tos %u", tos);
		CHECK((mem[256 + l3 + 1] & 0xfc) == (tos & 0xfc), "dscp kept, tos %u", tos);
		CHECK(csum(mem + 256 + l3, 20) == 0, "v4 checksum after CE, tos %u", tos);
	}
	len = build(512, 1, 1, 0xa1, 6, 0x10, 0, 0, 0);
	set_ce(512, 18, 1);
	CHECK(((mem[512 + 18] & 0xf) << 4 | mem[512 + 19] >> 4) == 0xa3, "v6 traffic class %02x",
	      (mem[512 + 18] & 0xf) << 4 | mem[512 + 19] >> 4);
}

/*
 * pacer: a sender that always has a 1514-byte frame waiting and checks every step cycles sends exactly
 * rate * time / (1538 * 8) frames, give or take the burst (up to 9 frames) and one check interval.
 */
static void t_pacer(u32 kbps, u32 step)
{
	struct pacer p;
	u32 now = 123456789u, end = now + 800u * 1000u * 1000u, frames = 0, slack;	/* one second */
	double want = kbps * 1000.0 / (1538 * 8);

	pacer_init(&p, kbps, now);
	for (; (s32)(end - now) > 0; now += step) {
		pacer_tick(&p, now);
		while (pacer_may_send(&p)) {
			pacer_sent(&p, 1538);
			frames++;
		}
	}
	slack = 1 + (p.burst >> 16) / 1538;
	CHECK(frames >= want - 1 - want * step / 800e6 && frames <= want + slack,
	      "pacer %u kbit/s, every %u cycles: %u frames in 1 s, want %.1f", kbps, step, frames, want);
}

/*
 * pacer_rate(): the rate changes every ms, up and down. What went out is the sum of what each ms allowed, give or take
 * the burst: no change may cost a pause or give frames away.
 */
static void t_pacer_rate(u32 lo, u32 hi)
{
	struct pacer p;
	u32 now = 0xfff00000u, ms, end, most;
	double want = 0, sent = 0;

	pacer_init(&p, hi, now);
	most = p.burst >> 16;
	for (ms = 0; ms < 1000; ms++) {
		u32 r = ms & 1 ? lo : hi;

		pacer_rate(&p, r);
		CHECK(p.rate == r && p.tokens <= p.burst, "pacer_rate %u: %d tokens, burst %d", r, p.tokens, p.burst);
		want += r / 8.0;
		for (end = now + 800000; now != end; now += 1000) {
			pacer_tick(&p, now + 1000);
			while (pacer_may_send(&p)) {
				pacer_sent(&p, 1538);
				sent += 1538;
			}
		}
	}
	CHECK(sent >= want - 1538 && sent <= want + most + 1538, "pacer %u/%u kbit/s: %.0f bytes in 1 s, want %.0f",
	      lo, hi, sent, want);
	/* a full bucket of a high rate does not become a burst at a low one, and a debt is not forgiven */
	pacer_rate(&p, hi);
	pacer_tick(&p, now += 8000000);
	pacer_rate(&p, lo);
	CHECK(p.tokens <= p.burst, "pacer %u to %u kbit/s: %d tokens, burst %d", hi, lo, p.tokens, p.burst);
	pacer_sent(&p, 9000);
	most = p.tokens;
	pacer_rate(&p, hi);
	CHECK((s32)most < 0 && p.tokens == (s32)most, "pacer: a debt of %d became %d", (s32)most, p.tokens);
	/* no pacing and back */
	pacer_rate(&p, 0);
	pacer_tick(&p, now += 1000);
	CHECK(pacer_may_send(&p), "pacer: rate 0 does not send");
	pacer_rate(&p, lo);
	CHECK(p.last == now && !p.tokens && !p.acc, "pacer: back from rate 0 with %d old tokens", p.tokens);
	pacer_tick(&p, now += 8000000);
	pacer_rate(&p, 0);
	pacer_rate(&p, lo);
	CHECK(!p.tokens, "pacer: a full bucket from before rate 0, %d tokens", p.tokens);
}

/* --- aqm_flow(): a place for each flow --------------------------------------------------------------------------- */

static u32 flow_at(u32 hash, u32 f)
{
	return aqm_flow(&Q, hash, f * AQM_WAYS);	/* the lower bits of a signature do not count */
}

/* a small flow with the hash of a large one that offers twice the rate: no wait and no loss, as with another hash */
static void t_flow_small(void)
{
	static u32 pool[AQM_NPKT], of[AQM_NPKT], at[AQM_NPKT];
	u32 i, k, n = 0, id, fi, drops = 0, got = 0, lost = 0, worst = 0, now = 0;

	setup(F_HOSTS, 300, 0);
	for (i = 0; i < AQM_NPKT; i++)
		pool[n++] = i;
	for (i = 0; i < 40000; i++) {
		now += 100 * MHZ;
		for (k = 0; k < 2; k++) {
			struct aqm_pkt p = { .len = k ? 200 : 1514, .sig = 0x100 + k };

			if (k && i % 50)
				continue;
			id = pool[--n];
			of[id] = k;
			at[id] = now;
			fi = flow_at(7, 1 + k);
			CHECK_QUIET(fi == 7 + k, "flow %u at %u", k, fi);
			aqm_enqueue(&Q, id, &p, fi, k, now);
			while (drops != ndropped) {
				id = dropped[drops++ % AQM_NPKT];
				lost += of[id];
				pool[n++] = id;
			}
		}
		if (i & 1)
			continue;
		id = aqm_dequeue(&Q, now);
		if (id == AQM_NONE)
			continue;
		if (of[id]) {
			got++;
			if (now - at[id] > worst)
				worst = now - at[id];
		}
		pool[n++] = id;
	}
	CHECK(got == 800 && !lost && worst <= 200 * MHZ, "the small flow: %u of 800, %u lost, up to %u us", got, lost,
	      worst / MHZ);
	CHECK(ndropped > 18000 && Q.st.moved == 1 && !Q.st.shared, "%u dropped, %u moved, %u shared", ndropped, Q.st.moved,
	      Q.st.shared);
}

/* a place goes to another flow only when nothing waits there, and CoDel's state only stays with the same flow */
static void t_flow_place(void)
{
	struct aqm_pkt p = { .len = 1000, .sig = 1 };
	u32 i;

	setup(F_HOSTS, 300, 0);
	CHECK(flow_at(254, 1) == 254, "the first flow is not at its hash");
	aqm_enqueue(&Q, 0, &p, 254, 0, 0);
	Q.flow[254].count = Q.flow[254].lastcount = 9;
	/* the places go on at 0 behind the last one */
	for (i = 1; i < 4; i++) {
		p.sig = i + 1;
		CHECK(flow_at(254, i + 1) == (254 + i) % AQM_NFLOW, "flow %u at %u", i, flow_at(254, i + 1));
		aqm_enqueue(&Q, i, &p, (254 + i) % AQM_NFLOW, 0, 0);
	}
	CHECK(aqm_dequeue(&Q, 0) == 0, "frame 0");
	/* sent, but the flow is still on a list: aqm_dequeue() has not seen that it is empty */
	CHECK(!Q.flow[254].qlen && Q.flow[254].list && flow_at(254, 99) == 2, "the place of a flow on a list");
	CHECK(Q.st.moved == 3, "%u moved, but nothing waited for the last one", Q.st.moved);
	for (i = 1; i < 4; i++)
		CHECK(aqm_dequeue(&Q, 0) == i, "frame %u", i);
	CHECK(aqm_dequeue(&Q, 0) == AQM_NONE && !Q.flow[254].list, "not empty");
	CHECK(flow_at(254, 1) == 254 && Q.flow[254].count == 9, "the flow does not find its state again");
	CHECK(flow_at(254, 4) == 1, "a flow away from its hash does not find its place again");
	CHECK(flow_at(254, 5) == 254 && !Q.flow[254].count && !Q.flow[254].lastcount, "state of another flow");
	/* neighbours with the same signature */
	CHECK(flow_at(100, 7) == 100 && flow_at(101, 7) == 101 && flow_at(100, 7) == 100, "one signature");
	p.sig = 7;
	aqm_enqueue(&Q, 1, &p, 100, 0, 0);
	p.sig = 8;
	aqm_enqueue(&Q, 2, &p, flow_at(100, 8), 0, 0);
	CHECK(Q.flow[101].qlen == 1 && flow_at(101, 8) == 102, "one signature, away from the hash");
	CHECK(aqm_dequeue(&Q, 0) == 1 && aqm_dequeue(&Q, 0) == 2 && aqm_dequeue(&Q, 0) == AQM_NONE, "not empty");
	/* held: on no list of a host, but its frames wait */
	p.sig = 5;
	p.tx = 8;
	aqm_station(&Q, 254, 8);
	aqm_enqueue(&Q, 0, &p, 254, 0, 0);
	aqm_hold(&Q, 1u << 8);
	CHECK(aqm_dequeue(&Q, 0) == AQM_NONE, "a frame for a held station");
	CHECK(flow_at(254, 6) == 255, "the place of a held flow");
}

/* more flows with one hash than places: the rest share the first one, and stay until it is empty */
static void t_flow_guests(void)
{
	struct aqm_pkt p = { .len = 100 };
	u32 i, id;

	setup(F_HOSTS, 300, 0);
	for (i = 0; i < AQM_WAYS + 2; i++) {
		u32 fi = flow_at(40, i + 1);

		CHECK(fi == 40 + (i < AQM_WAYS ? i : 0), "flow %u of %u at %u", i, AQM_WAYS, fi);
		p.sig = i + 1;
		aqm_enqueue(&Q, i, &p, fi, 0, 0);
	}
	CHECK(Q.st.shared == 2 && Q.st.moved == AQM_WAYS - 1, "%u shared, %u moved", Q.st.shared, Q.st.moved);
	/* two rounds of single frames: all but the first place are empty */
	for (i = 0; i < AQM_WAYS - 1; i++) {
		p.sig = 1;	/* and that one does not run empty */
		aqm_enqueue(&Q, 100 + i, &p, flow_at(40, 1), 0, 0);
	}
	while (Q.flow[41].list || Q.flow[40 + AQM_WAYS - 1].list) {
		id = aqm_dequeue(&Q, 0);
		CHECK_QUIET(id != AQM_NONE, "empty too early");
		if (id == AQM_NONE)
			return;
	}
	CHECK(Q.flow[40].qlen, "the first place ran empty");
	CHECK(flow_at(40, AQM_WAYS + 1) == 40, "a guest left while its frames may wait");
	CHECK(flow_at(40, 2) == 41, "a flow with a place is no guest");
	CHECK(flow_at(39, 77) == 39, "another hash is no guest");
	while (aqm_dequeue(&Q, 0) != AQM_NONE)
		;
	/* the first flow is back before the guest, and has the place for itself */
	p.sig = 1;
	aqm_enqueue(&Q, 0, &p, flow_at(40, 1), 0, 0);
	id = flow_at(40, AQM_WAYS + 1);
	CHECK(id != 40 && !Q.flow[id].qlen, "still a guest, at %u", id);
}

/* the places of a flow from every hash on, the last one too, and one signature with all hashes that use a place */
static void t_flow_tags(void)
{
	struct aqm_pkt p = { .len = 100 };
	u32 h, i;

	for (h = 0; h < AQM_NFLOW; h++) {
		setup(F_HOSTS, 300, 0);
		for (i = 0; i < AQM_WAYS; i++) {
			p.sig = i;
			aqm_enqueue(&Q, i, &p, flow_at(h, i), 0, 0);
		}
		for (i = 0; i < AQM_WAYS; i++)
			CHECK_QUIET(flow_at(h, i) == (h + i) % AQM_NFLOW, "hash %u, flow %u is at %u", h, i, flow_at(h, i));
		CHECK(!Q.st.shared, "hash %u: %u shared", h, Q.st.shared);
	}
	for (i = 1; i < AQM_WAYS; i++) {
		setup(F_HOSTS, 300, 0);
		p.sig = 1;
		aqm_enqueue(&Q, 0, &p, flow_at(240, 1), 0, 0);
		p.sig = 2;
		aqm_enqueue(&Q, 1, &p, flow_at(240 + i, 2), 0, 0);
		CHECK(flow_at(240, 2) != (240 + i) % AQM_NFLOW, "one place for the hashes 240 and %u", 240 + i);
	}
}

/* F_SHARE_QUEUE: whatever waits, a flow has the queue at its hash, and none of its frames changes the CoDel state */
static void t_share_queue(void)
{
	struct aqm_pkt p = { .len = 100 };
	u32 h, i;

	setup(F_HOSTS | F_SHARE_QUEUE, 300, 0);
	Q.flow[7].count = 5;
	for (i = 0; i < 2; i++)
		for (h = 0; h < AQM_NFLOW; h++) {
			p.sig = h * 77 + i;
			CHECK_QUIET(flow_at(h, p.sig) == h, "hash %u: at %u", h, flow_at(h, p.sig));
			aqm_enqueue(&Q, 2 * h + i, &p, h, 0, 0);
		}
	CHECK(Q.flow[7].count == 5 && !Q.st.moved && !Q.st.shared, "count %u, %u moved, %u shared", Q.flow[7].count,
	      Q.st.moved, Q.st.shared);
}

/* all places are in use, but no frame waits in any of them: shared, and not counted */
static void t_flow_idle(void)
{
	struct aqm_pkt p = { .len = 1514, .sig = 500 };
	u32 i;

	/* emptied new flows only stay on a list behind an old one */
	setup(F_HOSTS, 300, 0);
	for (i = 0; i < 4; i++)
		aqm_enqueue(&Q, i, &p, flow_at(200, 500), 0, 0);
	CHECK(aqm_dequeue(&Q, 0) == 0 && aqm_dequeue(&Q, 0) == 1 && Q.flow[200].list == 2, "no old flow");
	p.len = 100;
	for (i = 0; i < AQM_WAYS; i++) {
		p.sig = i + 1;
		aqm_enqueue(&Q, 10 + i, &p, flow_at(40, i + 1), 0, 0);
	}
	CHECK(Q.st.moved == AQM_WAYS - 1, "%u moved", Q.st.moved);
	for (i = 0; i < AQM_WAYS; i++)
		CHECK_QUIET(aqm_dequeue(&Q, 0) == 10 + i, "frame %u", i);
	for (i = 0; i < AQM_WAYS; i++)
		CHECK_QUIET(Q.flow[40 + i].list && !Q.flow[40 + i].qlen, "place %u is not in use and empty", 40 + i);
	CHECK(flow_at(40, 99) == 40 && !Q.st.shared, "%u shared with empty queues", Q.st.shared);
	p.sig = 99;
	aqm_enqueue(&Q, 100, &p, 40, 0, 0);
	CHECK(flow_at(40, 98) == 40 && Q.st.shared == 1, "%u shared, one frame waits", Q.st.shared);
}

/*
 * random flows, many of them with few hashes: each flow stays where its frames wait, leaves in order, and has the place
 * for itself unless all are in use. With fewer signatures than flows some cannot be told apart: these may share, but not
 * overtake their own frames either
 */
static void t_flow(u32 seed, u32 flows, u32 hashes, u32 sigs)
{
	static u32 pool[AQM_NPKT], of[AQM_NPKT], num[AQM_NPKT], sent[600], got[600], wait[600], at[600], here[AQM_NFLOW];
	u32 i, k, id, n = 0, drops = 0, now = 0, bad_order = 0, bad_move = 0, bad_share = 0, bad_reason = 0, bad_host = 0;
	u32 bad_idle = 0;

	setup(seed & 1 ? F_HOSTS : F_HOSTS | F_OVLD_DROP, 500, seed >> 1 & 1);
	srand(seed);
	for (i = 0; i < AQM_NPKT; i++)
		pool[n++] = i;
	memset(sent, 0, sizeof(sent));
	memset(got, 0, sizeof(got));
	memset(wait, 0, sizeof(wait));
	memset(here, 0, sizeof(here));
	for (i = 0; i < 60000; i++) {
		now += 10 * MHZ;
		if (i % 5000 < 4000 ? rand() % 100 < 52 : rand() % 100 < 30) {
			u32 f = rand() % flows, hash = (f * 2654435761u % hashes * 3 + seed * 83) % AQM_NFLOW, busy = 0, guest, fi, was;
			struct aqm_pkt p = { .len = 60 + rand() % 1400, .sig = f + 1, .tx = f % 3 };

			if (!(rand() % 3)) {
				p.flags = PF_PACK;
				p.ack = sent[f];
			}
			for (k = 0; k < AQM_WAYS; k++)
				busy += !!Q.flow[(hash + k) % AQM_NFLOW].list;
			guest = Q.guests[hash / 32] >> hash % 32 & 1;
			was = Q.st.shared;
			fi = flow_at(hash, sigs < flows ? f % sigs : f + 1);
			if (wait[f] && fi != at[f])
				bad_move++;
			if (Q.st.shared != was)
				bad_reason += busy != AQM_WAYS && !guest;
			else if (here[fi] != wait[f] && !(Q.guests[fi / 32] >> fi % 32 & 1))
				bad_share++;
			id = pool[--n];
			of[id] = f;
			num[id] = ++sent[f];
			at[f] = fi;
			wait[f]++;
			here[fi]++;
			aqm_station(&Q, fi, 8 + p.tx);
			aqm_enqueue(&Q, id, &p, fi, f % 7, now);
			/* only the owner's frames were there since it was free: it is at the owner's host */
			bad_host += !(Q.guests[fi / 32] >> fi % 32 & 1) && Q.flow[fi].host != f % 7;
			while (drops != ndropped) {
				id = dropped[drops++ % AQM_NPKT];
				wait[of[id]]--;
				here[at[of[id]]]--;
				pool[n++] = id;
			}
		} else {
			id = aqm_dequeue(&Q, now);
			if (id != AQM_NONE) {
				bad_order += num[id] <= got[of[id]];
				got[of[id]] = num[id];
				wait[of[id]]--;
				here[at[of[id]]]--;
				pool[n++] = id;
			}
		}
		if (!(rand() % 200))
			aqm_hold(&Q, (rand() % 8) << 8);
		k = rand() % AQM_NFLOW;
		bad_idle += (Q.idle[k / 32] >> k % 32 & 1) != !Q.flow[k].list;
	}
	CHECK(!bad_idle, "%u places not marked right", bad_idle);
	if (sigs < flows)
		bad_share = bad_host = 0;
	CHECK(!bad_order && !bad_move && !bad_share && !bad_reason && !bad_host,
	      "%u flows, %u hashes: %u overtaken, %u moved with frames, %u shared, %u without need, %u at another host", flows,
	      hashes, bad_order, bad_move, bad_share, bad_reason, bad_host);
	CHECK(flows > AQM_WAYS || !Q.st.shared, "%u flows, %u hashes: %u frames shared", flows, hashes, Q.st.shared);
	CHECK(flows <= 2 * AQM_WAYS || hashes > 1 || Q.st.shared, "%u flows with one hash and none shared", flows);
}

/* --- aqm_hold(): the station of a frame is in the lower half of tx here ------------------------------------------ */
static void put_sta(u32 id, struct aqm_pkt *p, u32 flow, u32 host, u32 now)
{
	aqm_station(&Q, flow, p->tx & 0xf);
	aqm_enqueue(&Q, id, p, flow, host, now);
}

/* a flow that waits for a held station and then goes to another one, as after a client got another address */
static void t_hold_moves(void)
{
	struct aqm_pkt p = { .len = 1000, .sig = 1, .tx = 0x58 };
	u32 i;

	setup(F_HOSTS, 300, 0);
	aqm_hold(&Q, 1u << 8);
	for (i = 0; i < 4; i++)
		put_sta(i, &p, 1, 0, 0);
	CHECK(aqm_dequeue(&Q, 0) == AQM_NONE, "a frame for a held station");
	p.tx = 0x59;
	put_sta(4, &p, 1, 0, 0);
	aqm_hold(&Q, 1u << 8);
	for (i = 0; i < 5; i++)
		CHECK(aqm_dequeue(&Q, 0) == i, "frame %u of the flow that moved", i);
	CHECK(aqm_dequeue(&Q, 0) == AQM_NONE && !Q.st.backlog, "%u left", Q.st.backlog);
}

/* 200 flows wait for station 8 and fill the queues, one flow to station 9 gets its frames through: the 200 pay */
static void t_hold_pays(u32 feat)
{
	static u32 pool[AQM_NPKT], of[AQM_NPKT];
	u32 i, k, n = 0, drops = 0, lost[2] = { 0, 0 }, marks = 0, got = 0, now = 0, out;

	setup(feat, 300, 0);
	for (i = 0; i < AQM_NPKT; i++)
		pool[n++] = i;
	aqm_hold(&Q, 1u << 8);
	for (i = 0; i < 20000; i++) {
		now += 20 * MHZ;
		for (k = 0; k < 2; k++) {
			u32 f = k ? 201 : i % 200, id = pool[--n];
			struct aqm_pkt p = { .len = 1514, .sig = f, .flags = 2, .tx = k ? 0x59 : 0x58 };

			of[id] = k;
			/* the free flow has a small burst waiting most of the time */
			put_sta(id, &p, f, k, now);
			while (drops != ndropped) {
				id = dropped[drops++ % AQM_NPKT];
				lost[of[id]]++;
				pool[n++] = id;
			}
		}
		if (i % 8 != 7)
			continue;
		while ((out = aqm_dequeue(&Q, now)) != AQM_NONE) {
			CHECK(of[out] == 1, "a frame for a held station");
			marks += !!(Q.cur.flags & PF_MARK);
			got++;
			pool[n++] = out;
		}
	}
	CHECK(!lost[1] && !marks && got == 20000, "the free flow: %u lost, %u marked, %u of 20000 sent", lost[1],
	      marks, got);
	CHECK(lost[0] && Q.st.backlog <= 300, "the held ones: %u lost, %u wait", lost[0], Q.st.backlog);
}

/* the other way round: a flow that can send fills the queues, and the few frames that wait for station 8 stay */
static void t_hold_keeps(void)
{
	u32 i;

	setup(F_HOSTS, 300, 0);
	aqm_hold(&Q, 1u << 8);
	for (i = 0; i < 600; i++) {
		struct aqm_pkt p = { .len = 1514, .sig = i < 50 ? i % 10 : 10, .tx = i < 50 ? 0x58 : 0x59 };

		put_sta(i, &p, p.sig, i >= 50, 0);
		if (i == 49)
			CHECK(aqm_dequeue(&Q, 0) == AQM_NONE, "a frame for a held station");
	}
	for (i = 0; i < 10; i++)
		CHECK(Q.flow[i].qlen == 5, "held flow %u has %u of 5 frames", i, Q.flow[i].qlen);
	CHECK(Q.flow[10].qlen == 250 && ndropped == 300, "%u wait, %u dropped", Q.flow[10].qlen, ndropped);
}

/* two flows that can send are more than half together, but not each: they pay, and get their marks */
static void t_hold_two(void)
{
	u32 i, k, n = 0, drops = 0, marks;
	static u32 pool[AQM_NPKT];

	setup(F_HOSTS | F_ECN, 300, 0);
	for (i = 0; i < AQM_NPKT; i++)
		pool[n++] = i;
	aqm_hold(&Q, 1u << 8);
	for (i = 0; i < 3000; i++) {
		for (k = 0; k < 3; k++) {
			struct aqm_pkt p = { .len = 1514, .sig = k, .flags = 2, .tx = k ? 0x59 : 0x58 };

			if (!k && i >= 50)	/* the held one has 50 frames and no more */
				continue;
			put_sta(pool[--n], &p, k, k, 0);
			while (drops != ndropped)
				pool[n++] = dropped[drops++ % AQM_NPKT];
		}
		if (i == 49)
			while ((k = aqm_dequeue(&Q, 0)) != AQM_NONE)
				pool[n++] = k;
	}
	marks = Q.st.mark_over;
	CHECK(Q.flow[0].qlen == 50 && Q.kept_qlen == 50, "%u of 50 held frames left", Q.flow[0].qlen);
	CHECK(marks, "no mark although the queues are full");
	aqm_hold(&Q, 0);
	CHECK(!Q.kept_qlen, "%u kept with no station held", Q.kept_qlen);
}

/* random traffic for three stations, any of which may be held */
static void t_hold(u32 seed)
{
	static u32 sent[32], got[32], num[AQM_NPKT], of[AQM_NPKT];
	static u32 pool[AQM_NPKT];
	static const u32 sta[3] = { 8, 9, 1 };
	u32 i, k, n = 0, out, drops = 0, now = 0, hold = 0, bad_sta = 0, bad_order = 0, idle = 0, total = 0, back = 0;
	u32 kept, bad_kept = 0;

	setup(F_HOSTS, 300, 0);
	srand(seed);
	memset(sent, 0, sizeof(sent));
	memset(got, 0, sizeof(got));
	for (i = 0; i < AQM_NPKT; i++)
		pool[n++] = i;
	for (i = 0; i < 40000; i++) {
		now += 100 * MHZ;
		if (!(rand() % 50)) {
			hold = 0;
			for (k = 0; k < 3; k++)
				if (rand() & 1)
					hold |= 1u << sta[k];
			aqm_hold(&Q, hold);
		}
		for (k = rand() % 3; k && n; k--) {	/* flow f: host f / 3, station f % 3 */
			u32 f = rand() % 32, id = pool[--n];
			struct aqm_pkt p = { .len = 60 + rand() % 1455, .sig = f, .tx = 0x50 | sta[f % 3] };

			num[id] = ++sent[f];
			of[id] = f;
			total++;
			put_sta(id, &p, f, f / 3, now);
		}
		out = aqm_dequeue(&Q, now);
		for (k = 0, kept = 0; k < 32; k++)
			kept += Q.flow[k].list > 2 ? Q.flow[k].qlen : 0;
		bad_kept += kept != Q.kept_qlen;
		while (drops != ndropped)
			pool[n++] = dropped[drops++ % AQM_NPKT];
		if (out == AQM_NONE) {
			u32 may = 0;

			for (k = 0; k < 32; k++)
				may += !(hold >> sta[k % 3] & 1) ? Q.flow[k].qlen : 0;
			idle += !!may;
			continue;
		}
		bad_sta += hold >> (Q.cur.tx & 0xf) & 1;
		bad_order += num[out] <= got[of[out]];
		got[of[out]] = num[out];
		pool[n++] = out;
		back++;
	}
	CHECK(!bad_sta, "%u frames for a held station", bad_sta);
	CHECK(!bad_kept, "%u times the wrong number of kept frames", bad_kept);
	CHECK(!bad_order, "%u frames out of order", bad_order);
	CHECK(!idle, "%u times nothing although a flow could send", idle);
	if (seed & 1)
		aqm_hold(&Q, 0);
	while ((out = seed & 1 ? aqm_dequeue(&Q, now) : aqm_flush_one(&Q)) != AQM_NONE)
		back++;
	CHECK(back + ndropped == total && !Q.st.backlog, "%u in, %u out, %u dropped, %u left", total, back, ndropped,
	      Q.st.backlog);
}

/* --- sta.c against a model of the Wi-Fi chip ---------------------------------------------------------------------- */
#define SIM_N	4		/* stations 0..3 with wcid 1 + n, on port n / 2 */
#define SIM_STEP 50u		/* us */
#define SIM_LOOK 500u
static struct stas SL;
static struct simsta {
	double rate;		/* frames in a ms that the radio sends, 0: it sleeps */
	double load;		/* frames in a ms offered, at most; the queue before the limit is not modelled */
	double lost;		/* of its frames so many never get into the chip */
	double unseen;		/* of its events so many Linux does not see */
	u32 merge;		/* so many frames share a token and an event */
	u32 ahead;		/* A-MPDUs that the chip has ready besides the one in the air */
	u32 share;		/* stations that take turns in the channel */
	u32 away, every;	/* it dozes for so many of so many us, and the chip only keeps STA_DOZE_KEEP frames */
	u32 slows;		/* so many us after a loss the sender stops until frames are sent again, 0: never */
	u32 t_loss;		/* since the first of them */
	double drop;		/* the others */
	u32 in_chip, air, t_air;	/* us left */
	u32 ready[2];
	double credit;
	u32 late[64];		/* frames whose event is on its way to Linux, by 1 ms */
	double got, wait, waitn;	/* sent over the air; in_chip summed up */
} sim[SIM_N];
static u32 page[1024], sim_now, sim_t, sim_lag;	/* us */
static int sim_blind;
static u32 sim_other;	/* tokens of frames that are not counted, from the CPU */

static void sim_init(u32 target, u32 lag)
{
	memset(sim, 0, sizeof(sim));
	memset(page, 0, sizeof(page));
	page[STA_TOKENS] = page[4 + STA_TOKENS] = 8192;
	page[STA_STARTS] = page[4 + STA_STARTS] = 1;
	page[STA_PAGE_CNT + 1] = 0xfffffff0;	/* the counters wrap */
	sim_t = 0;
	sim_now = 0xfff00000;			/* and so does the time */
	sim_lag = lag;
	sim_other = 0;
	sim_blind = 0;
	for (u32 i = 0; i < SIM_N; i++)
		sim[i].merge = sim[i].share = 1;
	sta_init(&SL, MHZ, target, sim_now);
}

static u32 sim_used(u32 port)
{
	u32 i, n = sim_other;

	for (i = 2 * port; i < 2 * port + 2; i++)
		n += (sim[i].in_chip + sim[i].merge - 1) / sim[i].merge;
	return n;
}

static double rnd01(void) { return rand() / (RAND_MAX + 1.0); }

static void sim_run(u32 ms)
{
	u32 end = sim_t + ms * 1000, i, k;

	for (i = 0; i < SIM_N; i++)
		sim[i].got = sim[i].drop = sim[i].wait = sim[i].waitn = 0;
	for (; sim_t < end; sim_t += SIM_STEP, sim_now += SIM_STEP * MHZ) {
		for (i = 0; i < SIM_N; i++) {
			struct simsta *s = &sim[i];
			u32 dozes = s->every && sim_t % s->every < s->away, keep = dozes ? STA_DOZE_KEEP : 2263;

			/* the scheduler: as much as is offered and the limit allows */
			if (s->t_loss)
				s->t_loss += SIM_STEP;
			if (!s->slows || s->t_loss <= s->slows)
				s->credit += s->load * SIM_STEP / 1000;
			while (s->credit >= 1) {
				s->credit--;
				k = sta_get(&SL, 1 + i, i / 2);
				CHECK(k, "no slot for station %u", i);
				if (SL.hold >> k & 1)
					continue;
				sta_sent(&SL, k, sim_now);
				if (rnd01() < s->lost)
					continue;
				s->in_chip++;
			}
			if (s->in_chip > keep) {	/* 2263: the most seen on an R4 Pro. More is dropped, with an event */
				s->late[(sim_t / 1000 + sim_lag) % 64] += s->in_chip - keep;
				s->drop += s->in_chip - keep;
				s->in_chip = keep;
				if (!s->t_loss)
					s->t_loss = 1;
			}
			/* the radio: A-MPDUs of up to 5.4 ms and 256 frames, 0.4 ms between them */
			if (s->t_air) {
				s->t_air = s->t_air > SIM_STEP ? s->t_air - SIM_STEP : 0;
				if (!s->t_air) {
					u32 n = s->air < s->in_chip ? s->air : s->in_chip;

					s->in_chip -= n;
					s->got += n;
					s->t_loss = 0;
					s->late[(sim_t / 1000 + sim_lag) % 64] += n;
					s->air = 0;
				}
			}
			if (!s->t_air && s->rate && s->in_chip && !dozes) {
				u32 max = s->rate * 5.4 < 256 ? s->rate * 5.4 + 1 : 256, left = s->in_chip, turn;

				if (s->ahead) {
					s->air = s->ready[0] < left ? s->ready[0] : left;
					left -= s->air;
					for (k = 0; k + 1 < s->ahead; k++) {
						s->ready[k] = s->ready[k + 1] < left ? s->ready[k + 1] : left;
						left -= s->ready[k];
					}
					s->ready[k] = left < max ? left : max;
				} else {
					s->air = left < max ? left : max;
				}
				turn = 1000 * max / s->rate + 400;
				s->t_air = 1000 * s->air / s->rate + 400 + (s->share - 1) * turn;
			}
			s->wait += s->in_chip;
			s->waitn++;
			/* Linux */
			k = s->late[sim_t / 1000 % 64];
			if (k && !(sim_t % 1000)) {
				s->late[sim_t / 1000 % 64] = 0;
				if (rnd01() >= s->unseen) {
					page[STA_PAGE_CNT + 1 + i] += (k + s->merge - 1) / s->merge;
					page[4 * (i / 2) + STA_USED] = sim_used(i / 2);
					page[4 * (i / 2) + STA_EVENTS]++;
				}
			}
		}
		if (!(sim_t % SIM_LOOK))
			sta_look(&SL, sim_blind ? 0 : page, sim_now);
	}
}

/* the time a frame waits in the chip, ms, and what the radio sent of what it could */
static double sim_wait(u32 i) { return sim[i].wait / sim[i].waitn / (sim[i].rate ? sim[i].rate : 1); }
static double sim_part(u32 i, u32 ms)
{
	double air = sim[i].rate * 5.4 < 256 ? 5.4 : 256 / sim[i].rate;

	return sim[i].got / (sim[i].rate * ms * air / (air + 0.4));
}

/* a full channel: the wait is near the target and nothing is lost, for slow and fast stations and late events */
static void t_sta_target(void)
{
	static const double rate[] = { 2, 16, 60, 150 };
	u32 r, lag;

	for (r = 0; r < 4; r++)
		for (lag = 0; lag <= 4; lag += 2) {
			sim_init(16000, lag);
			sim[0].rate = rate[r];
			sim[0].load = rate[r] * 2;
			sim_run(3000);
			sim_run(5000);
			printf("  %3.0f frames/ms, events %u ms late: %5.1f ms in the chip, %5.1f %%, limit %u\n", rate[r], lag,
			       sim_wait(0), 100 * sim_part(0, 5000), SL.s[2].lim);
			CHECK(sim_part(0, 5000) > 0.95, "rate %.0f lag %u: only %.1f %%", rate[r], lag,
			      100 * sim_part(0, 5000));
			CHECK(sim_wait(0) < (rate[r] < 4 ? 40 : 30), "rate %.0f lag %u: %.1f ms in the chip", rate[r],
			      lag, sim_wait(0));
		}
}

/*
 * STA_SHARE: a station that has the radio one time in five needs less than three A-MPDUs in the chip, as the others give
 * the scheduler the time to send more. One that is alone gets what it got before. An A-MPDU has 87 frames here and takes
 * @turn ms. @load: frames in a ms that the scheduler has for the station.
 */
static void t_sta_share_one(u32 target, u32 turn, u32 load, u32 lo, u32 hi, int starve)
{
	u32 i, k = 0, n, chip = 0, low = 87, least = ~0u, most = 0, credit = 0;

	sim_init(target, 0);
	for (i = 0; i < 20 * 1000; i++) {	/* 10 s */
		sta_look(&SL, page, sim_now += SIM_LOOK * MHZ);
		k = sta_get(&SL, 1, 0);
		credit += load;
		for (; credit >= 2 && !(SL.hold >> k & 1); credit -= 2) {
			sta_sent(&SL, k, sim_now);
			chip++;
		}
		if (credit > 2 * 87)
			credit = 2 * 87;
		if (i % (2 * turn) == 2 * turn - 1) {
			n = chip < 87 ? chip : 87;
			if (i >= 10 * 1000 && n < low)
				low = n;
			chip -= n;
			page[STA_PAGE_CNT + 1] += n;
			page[STA_EVENTS]++;
		}
		page[STA_USED] = chip;
		/* not in a try, and not in the window after it */
		if (i >= 10 * 1000 && SL.windows % STA_WINDOWS > STA_TRY) {
			if (SL.s[k].lim < least)
				least = SL.s[k].lim;
			if (SL.s[k].lim > most)
				most = SL.s[k].lim;
		}
	}
	printf("  target %#x, the radio every %2u ms, %2u frames/ms: limit %u to %u, at least %u at once, starved %u\n",
	       target, turn, load, least, most, low, SL.st.starved);
	CHECK(least >= lo && most <= hi, "target %#x turn %u: limit %u to %u, not %u to %u", target, turn, least, most, lo,
	      hi);
	CHECK(starve || low == 87, "target %#x turn %u: only %u frames at once", target, turn, low);
	CHECK(!starve == !SL.st.starved, "target %#x turn %u: starved %u times", target, turn, SL.st.starved);
}

static void t_sta_share(void)
{
	/* alone: three A-MPDUs or 16 ms, with and without */
	t_sta_share_one(16000, 6, 80, 261, 280, 0);
	t_sta_share_one(16000 | STA_SHARE, 6, 80, 261, 280, 0);
	/* alone with a low target, so that the A-MPDUs count: all three, or both. Also at twice the rate */
	t_sta_share_one(4000 | STA_SHARE, 6, 80, 261, 261, 0);
	t_sta_share_one(4000 | 2 << 16 | STA_SHARE, 6, 80, 174, 174, 0);
	t_sta_share_one(4000 | STA_SHARE, 3, 80, 261, 261, 0);
	/* one of five: three, then two and a quarter, then one and a half */
	t_sta_share_one(16000, 30, 80, 261, 261, 0);
	t_sta_share_one(16000 | STA_SHARE, 30, 80, 2 * 87 + 22, 2 * 87 + 24, 0);
	t_sta_share_one(16000 | 2 << 16 | STA_SHARE, 30, 80, 87 + 43, 87 + 44, 0);
	/* little more offered than the radio takes: an A-MPDU that comes back leaves few frames, and that is no reason
	 * for a higher limit */
	t_sta_share_one(16000 | 2 << 16 | STA_SHARE, 30, 3, 87 + 43, 87 + 44, 0);
	t_sta_share_one(16000 | 2 << 16, 30, 3, 2 * 87, 2 * 87, 0);
	/* one A-MPDU: without STA_SHARE each that comes back leaves less than a quarter, as it always did */
	t_sta_share_one(16000 | 1 << 16, 30, 80, 87, 4 * 87, 1);
	t_sta_share_one(16000 | 1 << 16 | STA_SHARE, 30, 80, 87 + 43, 87 + 44, 0);
}

/*
 * One of five. A try has just doubled the limit to @twice, and an A-MPDU of @more frames comes back, more than before:
 * what is left is little for the new limit, but that was not what held the station. Later all that the chip has comes
 * back at once: then the limit was too low.
 */
static void t_sta_starved_one(u32 target, u32 twice, u32 more, u32 limit)
{
	u32 i, k = 0, n, chip = 0, w = 0, tries = 0, most = 0, all = 0;

	sim_init(target, 0);
	for (i = 0; i < 20 * 1000; i++) {	/* 10 s */
		sta_look(&SL, page, sim_now += SIM_LOOK * MHZ);
		k = sta_get(&SL, 1, 0);
		for (n = 0; n < 40 && !(SL.hold >> k & 1); n++) {
			sta_sent(&SL, k, sim_now);
			chip++;
		}
		n = 0;
		if (i % 60 == 59)
			n = 87;
		if (i >= 10 * 1000 && SL.windows != w && SL.s[k].lim >= twice && chip >= more) {
			n = more;		/* the first look after the limit went up */
			tries++;
		}
		if (i == 19 * 1000) {
			n = chip;
			all = SL.st.starved;
		}
		w = SL.windows;
		chip -= n;
		page[STA_PAGE_CNT + 1] += n;
		page[STA_EVENTS] += !!n;
		page[STA_USED] = chip;
		if (i >= 10 * 1000 && i < 19 * 1000 && SL.s[k].lim > most)
			most = SL.s[k].lim;
	}
	printf("  target 0x%x, %u tries with %u frames at once: limit up to %u, starved %u; then all at once: starved %u\n",
	       target, tries, more, most, all, SL.st.starved);
	CHECK(tries, "no try");
	CHECK(!all && most <= limit, "after a try: starved %u, limit %u", all, most);
	CHECK(SL.st.starved == all + 1, "all came back: starved %u", SL.st.starved - all);
}

/* @n frames come back to a station that is held with @est in the chip and the limit @lim: is it too low? */
static void t_sta_starved_at(u32 share, u32 lim, u32 est, u32 n, u32 starved)
{
	struct sta *s;
	u32 i, k;

	sim_init(16000 | share, 0);
	for (i = 0; i < 10; i++) {
		sta_look(&SL, page, sim_now += SIM_LOOK * MHZ);
		k = sta_get(&SL, 1, 0);
	}
	s = &SL.s[k];
	s->lim = lim;
	s->est = est;
	s->burst[0] = s->burst[1] = 100;
	SL.hold |= 1u << k;
	SL.t_window = sim_now;
	page[STA_PAGE_CNT + 1] += n;
	page[STA_EVENTS]++;
	page[STA_USED] = est > n ? est - n : 0;
	sta_look(&SL, page, sim_now += SIM_LOOK * MHZ);
	CHECK(SL.st.starved == starved, "limit %u, %u of %u came back, share %u: starved %u", lim, n, est, !!share,
	      SL.st.starved);
	CHECK(!(SL.hold >> k & 1), "limit %u, %u of %u came back: still held", lim, n, est);
}

static void t_sta_starved(void)
{
	/* less than a quarter is left, of a limit that held the station */
	t_sta_starved_at(0, 400, 400, 300, 0);
	t_sta_starved_at(0, 400, 400, 301, 1);
	t_sta_starved_at(0, 400, 351, 300, 1);
	t_sta_starved_at(0, 400, 350, 300, 0);
	t_sta_starved_at(0, 64, 64, 49, 1);
	t_sta_starved_at(0, 64, 56, 56, 0);
	/* more than we knew of */
	t_sta_starved_at(0, 400, 10, 380, 1);
	t_sta_starved_at(0, 400, 10, 350, 0);
	/* a quarter of what the limit has beyond one A-MPDU */
	t_sta_starved_at(STA_SHARE, 400, 400, 325, 0);
	t_sta_starved_at(STA_SHARE, 400, 400, 326, 1);
	t_sta_starved_at(STA_SHARE, 400, 351, 300, 1);
	t_sta_starved_at(STA_SHARE, 400, 350, 300, 0);
	/* one and a half A-MPDUs, twice that during a try */
	t_sta_starved_one(16000 | 2 << 16 | STA_SHARE, 3 * 87, 88, 3 * 88 + 2);
	/* two and three of them, without STA_SHARE */
	t_sta_starved_one(16000 | 2 << 16, 4 * 87, 88, 4 * 88);
	t_sta_starved_one(16000, 6 * 87, 132, 6 * 132);
}

/*
 * STA_SHARE and more frames in a second than any radio sends: the share of the radio is all of it, and three times what
 * comes back at once is the limit, as without. No sum of a second may wrap on the way.
 */
static void t_sta_share_much(void)
{
	u32 i, k, n, chip = 0, least = ~0u, most = 0;

	sim_init(1000 | STA_SHARE, 0);
	for (i = 0; i < 20 * 1000; i++) {	/* 10 s, 600000 frames in each */
		sta_look(&SL, page, sim_now += SIM_LOOK * MHZ);
		k = sta_get(&SL, 1, 0);
		for (n = 0; n < 300 && !(SL.hold >> k & 1); n++) {
			sta_sent(&SL, k, sim_now);
			chip++;
		}
		n = chip < 300 ? chip : 300;
		chip -= n;
		page[STA_PAGE_CNT + 1] += n;
		page[STA_EVENTS] += !!n;
		page[STA_USED] = chip;
		if (i >= 10 * 1000 && SL.windows % STA_WINDOWS > STA_TRY) {
			if (SL.s[k].lim < least)
				least = SL.s[k].lim;
			if (SL.s[k].lim > most)
				most = SL.s[k].lim;
		}
	}
	printf("  300 frames in every look: limit %u to %u, starved %u\n", least, most, SL.st.starved);
	CHECK(least == 1800 && most == 1800, "300 frames in every look: limit %u to %u", least, most);
	CHECK(!SL.st.starved, "300 frames in every look: starved %u times", SL.st.starved);
}

/*
 * Stations that take turns, and a chip that has some A-MPDUs ready before they are sent. The limit must not make them
 * smaller: fewer frames would come back, and the limit would follow them down
 */
static void t_sta_turns(void)
{
	static const u32 target[] = { 8000, 16000 };
	u32 i, k, n;

	for (i = 0; i < 2; i++)
		for (k = 1; k < 5; k *= 2)
			for (n = 0; n < 3; n++) {
				double w, g;

				sim_init(target[i], 2);
				sim[0].rate = 16;
				sim[0].load = 40;
				sim[0].share = k;
				sim[0].ahead = n;
				sim_run(5000);
				sim_run(3000);
				w = sim_wait(0) * k;
				g = sim_part(0, 3000) * k;
				printf("  1 of %u stations, %u A-MPDUs ahead, target %5u: %5.1f ms, %5.1f %%, limit %u\n",
				       k, n, target[i], w, 100 * g, SL.s[sta_get(&SL, 1, 0)].lim);
				CHECK(g > (n < 2 ? 0.93 : 0.75), "%u %u %u: %f", k, n, target[i], g);
				CHECK(w < 32 * k, "%u %u %u: %f ms", k, n, target[i], w);
			}
}

/*
 * The chip splits what it has of a station in three A-MPDUs of up to 87 frames at once, and sends one every 20 ms. Each
 * is a third of the limit, so a low one stays, unless there is a try. When there is nothing to gain, tries are rare
 */
static void t_sta_grows(void)
{
	u32 i, k, n, high = 0, back[3] = { 22, 22, 22 };

	sim_init(16000, 0);
	for (i = 0; i < 40 * 1000; i++) {	/* 20 s */
		sta_look(&SL, page, sim_now += SIM_LOOK * MHZ);
		k = sta_get(&SL, 1, 0);
		if (i < 2)
			continue;
		if (i == 2)
			for (n = 0; n < 66; n++)
				sta_sent(&SL, k, sim_now);
		if (i % 40 == 39) {
			page[STA_PAGE_CNT + 1] += back[0];
			page[STA_EVENTS]++;
			back[0] = back[1];
			back[1] = back[2];
			back[2] = 0;
			sta_look(&SL, page, sim_now += SIM_LOOK * MHZ);
			for (n = 0; !(SL.hold >> k & 1) && n < 1000; n++)
				sta_sent(&SL, k, sim_now);
			n = SL.s[k].est > back[0] + back[1] ? SL.s[k].est - back[0] - back[1] : 0;
			back[2] = n < 87 ? n : 87;
		}
		page[STA_USED] = SL.s[k].est;
		high += i >= 20 * 1000 && SL.s[k].lim > 3 * 87;
	}
	printf("  a limit of 66 that has to grow: %u, at once %u, high for %.1f %% of the time\n", SL.s[k].lim, back[2],
	       high / 200.);
	CHECK(back[2] == 87 && SL.s[k].lim >= 3 * 87, "%u at once, limit %u", back[2], SL.s[k].lim);
	CHECK(high < 20 * 1000 / 25, "high for %u of 20000 looks", high);
}

/* a slow and a fast station at one port, and one that sends little: each has its own limit */
static void t_sta_each(void)
{
	sim_init(16000, 1);
	sim[0].rate = 60;
	sim[0].load = 100;
	sim[1].rate = 3;
	sim[1].load = 100;
	sim[2].rate = 100;
	sim[2].load = 5;
	sim_run(3000);
	sim_run(5000);
	CHECK(sim_part(0, 5000) > 0.95 && sim_wait(0) < 30, "fast: %.2f, %.1f ms", sim_part(0, 5000), sim_wait(0));
	CHECK(sim_part(1, 5000) > 0.95 && sim_wait(1) < 40, "slow: %.2f, %.1f ms", sim_part(1, 5000), sim_wait(1));
	CHECK(sim[2].got > 24900, "light: %.0f of 25000", sim[2].got);
}

/* the radio gets faster, a quiet station starts a download, and the radio gets slower */
static void t_sta_jump(void)
{
	double a;

	sim_init(16000, 1);
	sim[0].rate = 6;
	sim[0].load = 200;
	sim_run(3000);
	sim[0].rate = 60;
	sim_run(100);
	a = sim_part(0, 100);
	sim_run(100);
	printf("  6 to 60 frames/ms: %.0f %% in the first 100 ms, %.0f %% in the next\n", 100 * a, 100 * sim_part(0, 100));
	CHECK(a > 0.8 && sim_part(0, 100) > 0.9, "%.2f, then %.2f", a, sim_part(0, 100));

	sim_init(16000, 1);
	sim[0].rate = 60;
	sim[0].load = 0.5;
	sim_run(3000);
	sim[0].load = 200;
	sim_run(50);
	a = sim_part(0, 50);
	sim_run(50);
	printf("  0.5 to 60 frames/ms offered: %.0f %% in the first 50 ms, %.0f %% in the next\n", 100 * a,
	       100 * sim_part(0, 50));
	CHECK(a > 0.6 && sim_part(0, 50) > 0.9, "%.2f, then %.2f", a, sim_part(0, 50));

	sim_run(3000);
	sim[0].rate = 6;
	sim_run(2000);
	a = sim_wait(0);
	sim_run(1000);
	printf("  60 to 6 frames/ms: %.0f ms in the chip for 2 s, then %.1f ms\n", a, sim_wait(0));
	CHECK(sim_wait(0) < 30 && sim_part(0, 1000) > 0.95, "%.1f ms", sim_wait(0));
}

/* the count goes wrong in every way: the radio still gets its frames, and there is still a limit */
static void t_sta_wrong(void)
{
	static const struct { double lost, unseen; u32 merge; } c[] = {
		{ 0.001, 0, 1 }, { 0.01, 0, 1 }, { 0.1, 0, 1 }, { 0, 0.001, 1 }, { 0, 0.02, 1 }, { 0, 0.1, 1 }, { 0, 0.2, 1 },
		{ 0, 0, 2 },
		{ 0, 0, 8 }, { 0.01, 0.02, 4 },
	};
	u32 i, r;

	for (r = 16; r <= 60; r += 44)
		for (i = 0; i < sizeof(c) / sizeof(c[0]); i++) {
			sim_init(16000, 1);
			sim[0].rate = r;
			sim[0].load = 3 * r;
			sim[0].lost = c[i].lost;
			sim[0].unseen = c[i].unseen;
			sim[0].merge = c[i].merge;
			sim_run(3000);
			sim_run(10000);
			printf("  %u frames/ms, %4.1f %% lost, %4.1f %% of the events unseen, %u in a token: %5.1f ms, %5.1f %%, probes %u, off %u\n",
			       r, 100 * c[i].lost, 100 * c[i].unseen, c[i].merge, sim_wait(0), 100 * sim_part(0, 10000),
			       SL.st.probes, SL.st.off);
			CHECK(sim_part(0, 10000) > 0.9, "only %.1f %%", 100 * sim_part(0, 10000));
		}
}

/* things that happen once. Afterwards all is as before, within half a second */
static void t_sta_once(u32 what)
{
	static const char *const name[] = { "events lost for 20 ms", "all events of 300 ms lost", "a reset of the card",
		"1000 tokens leaked with their events", "the station leaves, and another gets its wcid",
		"a second of sleep", "no copy of the page for 1 s", "a scan of 100 ms, again and again" };
	u32 k = 2, i;

	sim_init(16000, 1);
	sim[0].rate = 16;
	sim[0].load = 50;
	sim_run(3000);
	switch (what) {
	case 0: case 1:
		sim[0].unseen = 1;
		sim_run(what ? 300 : 20);
		sim[0].unseen = 0;
		break;
	case 2:
		page[STA_TOKENS] = 0;
		sim_run(200);
		sim[0].in_chip = 0;
		memset(sim[0].late, 0, sizeof(sim[0].late));
		page[STA_TOKENS] = 8192;
		page[STA_USED] = 0;
		page[STA_STARTS]++;
		break;
	case 3:		/* the page says from now on that so many are in use for good: a station that never sends has them */
		SL.s[k].est += 1000;
		sim[1].in_chip = 1000;
		break;
	case 4:		/* its frames went without an event, the new one is on the other radio */
		sim[0].in_chip = 0;
		memset(sim[0].late, 0, sizeof(sim[0].late));
		sim[0].load = 0;
		sim_run(100);
		sim[0].load = 100;
		sim[0].rate = 60;
		break;
	case 5:
		sim[0].rate = 0;
		sim_run(1000);
		sim[0].rate = 16;
		break;
	case 6:
		sim_blind = 1;
		sim_run(1000);
		CHECK(!SL.hold, "held without a look");
		sim_blind = 0;
		break;
	case 7:
		for (i = 0; i < 20; i++) {
			sim[0].rate = 0;
			sim_run(100);
			sim[0].rate = 16;
			sim_run(400);
		}
		break;
	}
	sim_run(500);
	sim_run(1000);
	printf("  %s: then %.1f ms, %.1f %%, limit %u, in the chip %u, counted %u\n", name[what], sim_wait(0),
	       100 * sim_part(0, 1000), SL.s[k].lim, sim[0].in_chip, SL.s[k].est);
	CHECK(sim_part(0, 1000) > (what == 3 ? 0.8 : 0.93), "%s: %.1f %%", name[what], 100 * sim_part(0, 1000));
	sim_run(3000);
	CHECK(sim_part(0, 3000) > 0.95 && sim_wait(0) < 45, "%s, later: %.1f %%, %.1f ms", name[what],
	      100 * sim_part(0, 3000), sim_wait(0));
}

/* the program starts again while the chip is full: only the first moment differs */
static void t_sta_restart(void)
{
	sim_init(0, 1);
	sim[0].rate = 16;
	sim[0].load = 50;
	sim_run(3000);
	CHECK(sim[0].in_chip > 2000, "%u in the chip without a limit", sim[0].in_chip);
	sta_init(&SL, MHZ, 16000, sim_now);
	sim_run(500);
	sim_run(2000);
	printf("  a start with a full chip: then %.1f ms, %.1f %%\n", sim_wait(0), 100 * sim_part(0, 2000));
	CHECK(sim_wait(0) < 30 && sim_part(0, 2000) > 0.95, "%.1f ms, %.2f", sim_wait(0), sim_part(0, 2000));
	/* others have the tokens, for good: a delay of STA_DRAIN and no more */
	sim[1].in_chip = 1000;
	sta_init(&SL, MHZ, 16000, sim_now);
	sim_run(210);
	sim_run(2000);
	CHECK(sim_part(0, 2000) > 0.95, "%.2f", sim_part(0, 2000));
}

/* Linux sees no event at all: no limit, ever */
static void t_sta_unseen(void)
{
	sim_init(16000, 1);
	sim[0].rate = 16;
	sim[0].load = 20;
	sim[0].unseen = 1;
	sim_run(20000);
	CHECK(!SL.st.holds && !SL.hold, "%u times held", SL.st.holds);
	sim_init(0, 1);		/* and none when it is off */
	sim[0].rate = 16;
	sim[0].load = 20;
	sim_run(5000);
	CHECK(!SL.st.holds && !SL.hold, "%u times held", SL.st.holds);
}

/* the longest time that a station with frames waiting gets none, whatever the page says */
static void t_sta_noise(u32 seed)
{
	u32 i, k, n = 0, last, worst = 0;

	sim_init(16000, 0);
	srand(seed);
	last = sim_now;
	for (i = 0; i < 40000; i++) {
		sim_now += SIM_LOOK * MHZ;
		if (rand() % 3)
			page[rand() % 24] = rand() % 3 ? (u32)rand() % 9000 : rand() * 2u;
		page[STA_PAGE_CNT + 1] += rand() % 40 ? 0 : rand() % 50;
		k = sta_get(&SL, 1, 0);
		if (!(SL.hold >> k & 1)) {
			for (n = rand() % 60; n && !(SL.hold >> k & 1); n--)
				sta_sent(&SL, k, sim_now);
			last = sim_now;
		}
		if (sim_now - last > worst)
			worst = sim_now - last;
		sta_look(&SL, rand() % 10 ? page : 0, sim_now);
	}
	CHECK(worst <= (STA_DRAIN + STA_BLIND) * MHZ, "%u us without a frame", worst / MHZ);
}

/* wcids: a slot for each, none for one that is taken, and free again after a while */
static void t_sta_slots(void)
{
	u32 i;

	sim_init(16000, 1);
	for (i = 0; i < 31; i++)
		CHECK(sta_get(&SL, i, 0) == i + 1, "wcid %u", i);
	CHECK(!sta_get(&SL, 31, 0) && !sta_get(&SL, 943, 1) && !sta_get(&SL, 1008, 0) && !sta_get(&SL, 0xffff, 0), "slot taken");
	CHECK(SL.top == 31, "top %u", SL.top);
	sim_run(3000);
	CHECK(sta_get(&SL, 31, 0) == 1 && sta_get(&SL, 1007, 1) == 16, "slot free again");
}

/* command 0x28 with 0 while a station is held, and nearly all of its frames come back before the window is over */
static void t_sta_off(void)
{
	u32 i, k;

	sim_init(16000, 0);
	sta_look(&SL, page, sim_now += SIM_LOOK * MHZ);
	k = sta_get(&SL, 1, 0);
	for (i = 0; i < 20; i++)
		sta_sent(&SL, k, sim_now);
	sta_look(&SL, page, sim_now += SIM_LOOK * MHZ);
	page[STA_PAGE_CNT + 1] += 20;
	sta_look(&SL, page, sim_now += SIM_LOOK * MHZ);
	for (i = 0; i < 2048 && !(SL.hold >> k & 1); i++)
		sta_sent(&SL, k, sim_now);
	CHECK(SL.hold >> k & 1, "not held: %u of %u", SL.s[k].est, SL.s[k].lim);
	sta_target(&SL, 0);
	page[STA_PAGE_CNT + 1] += SL.s[k].est - 4;
	sta_look(&SL, page, sim_now += SIM_LOOK * MHZ);
	CHECK(!SL.hold, "still held");
}

/* no copy of the page for longer than the time takes to wrap: held was long ago all the same */
static void t_sta_wrap(void)
{
	u32 i;

	sim_init(16000, 1);
	sim[0].rate = 16;
	sim[0].load = 50;
	sim_run(1000);
	CHECK(SL.st.holds, "never held");
	for (i = 0; i < 12000; i++) {
		sta_look(&SL, 0, sim_now += SIM_LOOK * MHZ);
		CHECK(i < 401 || sim_now - SL.t_held >= STA_BLIND * MHZ, "%u ms: held %u us ago", i / 2,
		      (sim_now - SL.t_held) / MHZ);
	}
}

/*
 * As sched_core() does it: a held station is seen at the other port, and a frame to another one leaves before the next
 * look. Nothing is held then, and what waited has to go
 */
static void t_sta_moves(void)
{
	struct aqm_pkt p = { .len = 1514 };
	u32 i, k;

	setup(F_HOSTS, 240, 0);
	sim_init(16000, 0);
	sta_look(&SL, page, sim_now += SIM_LOOK * MHZ);
	k = sta_get(&SL, 1, 0);
	SL.hold = Q.hold = 1u << k;
	for (i = 0; i < 5; i++) {
		aqm_station(&Q, 1, k);
		aqm_enqueue(&Q, i, &p, 1, 1, sim_now);
	}
	CHECK(aqm_dequeue(&Q, sim_now) == AQM_NONE && Q.kept_qlen == 5, "%u kept", Q.kept_qlen);
	sta_get(&SL, 1, 1);
	sta_sent(&SL, sta_get(&SL, 2, 1), sim_now);
	Q.hold = SL.hold;
	sta_look(&SL, page, sim_now += SIM_LOOK * MHZ);
	CHECK(aqm_hold_due(&Q, SL.hold), "the kept flows stay");
	aqm_hold(&Q, SL.hold);
	for (i = 0; aqm_dequeue(&Q, sim_now) != AQM_NONE; i++)
		;
	CHECK(i == 5, "%u of 5 frames", i);
}

/* the pool of both directions: what each is promised, and how much each may take */
static void t_promise(void)
{
	static const u32 rates[] = { 0, 1, 4095, 4096, 50000, 850000, 2200000, 10000000, 0xffffffffu };
	u32 pool, i, k, n, bad = 0;

	CHECK(aqm_promise(3072, 850000, 50000) == 1451 && aqm_promise(3072, 50000, 850000) == 84, "%u and %u",
	      aqm_promise(3072, 850000, 50000), aqm_promise(3072, 50000, 850000));
	CHECK(aqm_promise(3072, 0, 0) == 768 && aqm_promise(3072, 0, 50000) == 768 && aqm_promise(3072, 50000, 0) == 768,
	      "a direction without a rate");
	for (pool = 64; pool <= 3200; pool++)
		for (i = 0; i < 9; i++)
			for (k = 0; k < 9; k++) {
				u32 a = aqm_promise(pool, rates[i], rates[k]), b = aqm_promise(pool, rates[k], rates[i]);

				bad += a + b > pool / 2 || a + b + 1 < pool / 2 - (pool & 1);
				bad += rates[i] > rates[k] && rates[k] >= 4096 && a < b;
			}
	CHECK(!bad, "%u of the promises", bad);

	CHECK(aqm_room(3072, 3000, 0) == 72 && aqm_room(3072, 3050, 0) == 64 && aqm_room(3072, 10, 0) == 3062,
	      "nothing promised: what the other does not hold, at least 64");

	/* two directions that take and give at random: together never above the pool, and the promise is always there */
	for (n = 0; n < 200; n++) {
		u32 ra = rnd() % 10000000, rb = rnd() % 10000000, q[2] = { 0, 0 }, pr[2];

		pool = 400 + rnd() % 2801;
		pr[0] = aqm_promise(pool, ra, rb);
		pr[1] = aqm_promise(pool, rb, ra);
		for (i = 0; i < 20000; i++) {
			u32 r = rnd(), d = r & 1, room = aqm_room(pool, q[d ^ 1], pr[d ^ 1]);

			bad += room < pr[d] || room < 64;
			if (r >> 1 & 1)
				q[d] = r >> 2 & 1 ? room : q[d] < room ? q[d] + 1 : q[d];
			else
				q[d] -= q[d] ? (r >> 3) % q[d] >> 4 : 0;
			bad += q[0] + q[1] > pool + 64;
		}
	}
	CHECK(!bad, "%u times too much or too little room", bad);
}

/* a look at port @p, whose ring has @used frames: the stations that are held then */
static u32 ring_at(u32 p, u32 crx, u32 used)
{
	sta_ring(&SL, p, crx & (RING_N - 1), (crx + 1 + used) & (RING_N - 1), sim_now += 20 * MHZ);
	return SL.full;
}

/*
 * A station looks for other networks for 7 s, away for 100 ms of each 218 ms, as measured on an R4 Pro. Frames are lost
 * the first time and then one a doze at most, and it still gets many while it is there. Without STA_DOZE it is only
 * counted. A sender that does not slow down hides it.
 */
static void t_sta_doze_one(u32 target, u32 lag, u32 slows)
{
	u32 dozes, on = target & STA_DOZE && slows;
	double first, got;

	sim_init(target, lag);
	sim[0].rate = 200;
	sim[0].load = 70;
	sim[0].slows = slows;
	sim_run(2180);
	CHECK(!SL.st.dozes && !sim[0].drop, "target %#x lag %u: %u dozes too early", target, lag, SL.st.dozes);
	sim[0].away = 100000;
	sim[0].every = 218000;
	sim_run(218);
	first = sim[0].drop;
	sim_run(31 * 218);
	dozes = SL.st.dozes;
	got = sim[0].got / (31 * 218);
	printf("  target %#8x, events %u ms late%s: dozed %2u times, %4.0f frames lost, then %6.0f, %2.0f frames/ms\n",
	       target, lag, slows ? "" : ", UDP", dozes, first, sim[0].drop, got);
	CHECK(dozes == (slows ? 32 : 0), "target %#x lag %u: %u dozes", target, lag, dozes);
	CHECK(first > 100, "target %#x lag %u: the first one was free", target, lag);
	CHECK(on == (sim[0].drop < 32), "target %#x lag %u: %.0f frames lost later", target, lag, sim[0].drop);
	CHECK(got > 15, "target %#x lag %u: only %.0f frames/ms", target, lag, got);
	sim[0].every = 0;
	sim_run(700);
	CHECK(!on || SL.s[2].lim == STA_DOZE_LIM, "target %#x: limit %u just after", target, SL.s[2].lim);
	sim_run(600);
	CHECK(!SL.s[2].doze && (target & 0xffff ? SL.s[2].lim > STA_DOZE_LIM : !SL.s[2].lim), "target %#x: limit %u later",
	      target, SL.s[2].lim);
	CHECK(SL.st.dozes == dozes, "target %#x: %u dozes when it was back", target, SL.st.dozes - dozes);
}

static void t_sta_doze(void)
{
	u32 lag, i;

	for (lag = 1; lag <= 2; lag++) {
		t_sta_doze_one(0, lag, 5000);
		t_sta_doze_one(STA_DOZE, lag, 5000);
		t_sta_doze_one(STA_DOZE | 16000, lag, 5000);
	}
	t_sta_doze_one(STA_DOZE, 1, 0);
	/* it sleeps for good: a few frames from time to time, in case the count is wrong, and all when it is back */
	sim_init(STA_DOZE, 1);
	sim[0].rate = 200;
	sim[0].load = 70;
	sim[0].slows = 5000;
	sim_run(1000);
	sim[0].away = sim[0].every = 1u << 31;
	sim_run(500);
	sim_run(10000);
	printf("  asleep for 10 s: %.0f frames lost\n", sim[0].drop);
	CHECK(sim[0].drop <= 41 * STA_PROBE, "%.0f frames for a station that sleeps", sim[0].drop);
	sim[0].every = 0;
	sim_run(100);
	CHECK(sim[0].got > 40 * 25, "only %.0f frames after it woke up", sim[0].got);
	/* the count is far too high, and the tokens in use do not show it: a probe has to, with one station and with two */
	for (i = 1; i <= 2; i++) {
		sim_init(STA_DOZE, 1);
		sim[0].rate = sim[1].rate = 200;
		sim[0].load = 30;
		sim[1].load = i == 2 ? 30 : 0;
		sim_run(1000);
		sim_other = 4000;
		SL.s[2].est += 1500;
		sim[0].load = 0;		/* a pause of the sender looks like a doze then */
		sim_run(50);
		CHECK(SL.s[2].doze, "%u stations: no doze", i);
		sim[0].load = 30;
		sim_run(500);
		sim_run(1000);
		printf("  1500 frames too many in the count, %u stations: then %.0f frames/ms\n", i, sim[0].got / 1000);
		CHECK(sim[0].got > 25 * 1000, "%u stations: only %.0f frames in 1 s", i, sim[0].got);
	}
	/* turned off, while it is held: no limit is left after a window */
	sim_init(STA_DOZE, 1);
	sim[0].rate = 200;
	sim[0].load = 70;
	sim[0].slows = 5000;
	sim_run(1000);
	sim[0].away = sim[0].every = 1u << 31;
	sim_run(100);
	CHECK(SL.s[2].lim == STA_DOZE_LIM, "limit %u", SL.s[2].lim);
	sta_target(&SL, 0);
	sim_run(21);
	CHECK(!SL.s[2].lim && !SL.s[2].doze && !SL.hold, "turned off: limit %u", SL.s[2].lim);
	/* five slow stations take turns of 29 ms: none of them dozes */
	sim_init(STA_DOZE, 2);
	for (i = 0; i < SIM_N; i++) {
		sim[i].rate = 16;
		sim[i].load = 10;
		sim[i].share = 5;
	}
	sim_run(10000);
	CHECK(!SL.st.dozes, "%u dozes in a full channel", SL.st.dozes);
}

/* sta_ring(): a full ring holds the stations at its port, and only these */
static void t_ring(void)
{
	u32 a, b, c, i, bad = 0, full = 0, used = 0, tokens;

	sim_init(0, 0);
	sta_look(&SL, page, sim_now += SIM_LOOK * MHZ);
	a = 1u << sta_get(&SL, 1, 0);
	b = 1u << sta_get(&SL, 2, 1);
	sta_rings(&SL, 1, 0);
	CHECK(!ring_at(0, 0, 0) && !ring_at(1, 7, 0), "empty rings hold %x", SL.full);
	CHECK(!ring_at(0, 1000, RING_FULL - 1), "%u frames hold", RING_FULL - 1);
	CHECK(ring_at(0, 1000, RING_FULL) & a && !(SL.full & b), "%u frames: held %x", RING_FULL, SL.full);
	c = 1u << sta_get(&SL, 3, 0);
	CHECK(SL.full & c, "a new station at a full port goes on");
	sta_get(&SL, 1, 1);
	CHECK(!(SL.full & a), "held for the port it left");
	sta_get(&SL, 2, 0);
	CHECK(SL.full & b, "it came to a full port and goes on");
	SL.t_held = sim_now - STA_BLIND * MHZ;
	sta_look(&SL, page, sim_now += SIM_LOOK * MHZ);
	CHECK(SL.full & b && !SL.hold && SL.t_held == sim_now, "a look at the page: %x %x", SL.full, SL.hold);
	CHECK(ring_at(1, 5, 0) & b, "the empty ring of the other port lets go");
	CHECK(ring_at(0, 1020, RING_FULL / 2 + 1) & b, "%u frames let go", RING_FULL / 2 + 1);
	CHECK(!ring_at(0, 1020, RING_FULL / 2), "%u frames hold %x", RING_FULL / 2, SL.full);
	CHECK(SL.ring[0].times == 1 && SL.ring[0].max == RING_FULL && !SL.ring[1].times, "counted %u, %u, %u",
	      SL.ring[0].times, SL.ring[0].max, SL.ring[1].times);

	/* equal indices: an empty ring, unless it was filling up */
	CHECK(!ring_at(0, 3, RING_N - 1) && SL.ring[0].max == RING_FULL, "equal indices after %u frames hold", RING_FULL / 2);
	ring_at(0, 3, RING_N / 2);
	CHECK(ring_at(0, 3, RING_N - 1) && ring_at(0, 3, RING_N - 1), "a full ring lets go");
	CHECK(ring_at(0, 4, RING_N - 2) && SL.ring[0].max == RING_N - 1, "a nearly full ring lets go");
	ring_at(0, 900, 300);
	CHECK(!ring_at(0, 0, RING_N - 1), "indices set back: held for good");
	/* a reset sets the DMA index back first: a look in between finds any number, and then they are equal */
	ring_at(0, 0, 900);
	CHECK(ring_at(0, 0, RING_N - 1), "a full ring lets go while the port is up");
	tokens = page[STA_TOKENS];
	page[STA_TOKENS] = 0;
	sta_look(&SL, page, sim_now += SIM_LOOK * MHZ);
	CHECK(!ring_at(0, 0, RING_N - 1), "reset while the ring was full: held for good");
	ring_at(0, 0, 900);
	CHECK(!ring_at(0, 0, RING_N - 1), "a look between the two indices: held for good");
	CHECK(ring_at(0, 0, 500) & b, "a stopped port takes nothing, and its ring fills up");
	ring_at(0, 0, 0);
	page[STA_TOKENS] = tokens;
	page[STA_STARTS]++;
	sta_look(&SL, page, sim_now += SIM_LOOK * MHZ);
	CHECK(!ring_at(0, 0, RING_N - 1), "started again, no buffers yet: held");
	/* the same without a look at the page while the port was down */
	ring_at(0, 0, 900);
	page[STA_STARTS]++;
	sta_look(&SL, page, sim_now += SIM_LOOK * MHZ);
	CHECK(!ring_at(0, 0, RING_N - 1), "started again unseen: held for good");
	CHECK(!ring_at(0, RING_N - 1, 0), "empty after the reset: held");

	/* no frame for 2 s: the slot is free again, but frames may still wait in the queue for the port to take them */
	sta_rings(&SL, 1, 0);
	c = sta_get(&SL, 2, 0);
	ring_at(0, 0, 100);
	for (i = 0; i < 6000; i++)
		sta_look(&SL, page, sim_now += SIM_LOOK * MHZ);
	CHECK(!SL.s[c].used && ring_at(0, 0, 100) >> c & 1, "a station without a slot goes on at a full port");
	CHECK(!(ring_at(0, 0, 0) >> c & 1), "and for good");

	/* the time that it was full, with the look that finds it free */
	sta_rings(&SL, 1, 0);
	CHECK(!SL.full && !SL.ring[0].max && !SL.ring[0].times, "not from the start");
	for (i = 0; i < 1000; i++)
		ring_at(0, i, i < 100 || i >= 600 ? 0 : 100);
	CHECK(SL.ring[0].times == 1 && SL.ring[0].time == 500 * (20 * MHZ >> 8), "full %u times, %u", SL.ring[0].times,
	      SL.ring[0].time);
	/* only count */
	sta_rings(&SL, 1, 1);
	CHECK(!ring_at(0, 0, 500) && SL.ring[0].times == 1, "held while it only counts");
	sta_get(&SL, 9, 0);
	CHECK(!SL.full, "a new station is held while it only counts");
	ring_at(0, 0, 0);
	/* off: nothing is held, and the counters stay */
	sta_rings(&SL, 1, 0);
	ring_at(0, 0, 500);
	sta_rings(&SL, 0, 0);
	CHECK(!SL.full && !SL.ring[0].full && SL.ring[0].max == 500, "off: %x, %u", SL.full, SL.ring[0].max);

	sta_rings(&SL, 1, 0);
	srand(1);
	for (i = 0; i < 100000; i++) {
		used += rand() % 80;
		used = used > 60 ? used - 60 + rand() % 40 : 0;
		if (used > RING_N - 1)
			used = RING_N - 1;
		full = full ? used > RING_FULL / 2 : used >= RING_FULL;
		bad += !!(ring_at(0, rand(), used) & b) != full;
	}
	CHECK(!bad, "%u of 100000 looks", bad);
}

int main(void)
{
	u32 i;

	for (slots = 0; slots < 2; slots++) {
		t_law();
		t_fifo();
		t_flows();
		t_hosts();
		t_codel(0);
		t_codel(1);
		t_codel(2);
		t_codel_wrap(0);
		t_codel_wrap(0xfffffff0u);
		t_codel_ecn_slow();
		t_codel_pause(1700);
		t_codel_pause(3000);
		t_codel_pause(4300);
		t_codel_pause(12000);
		t_codel_overflow_empty();
		t_codel_clock_zero();
		t_clock();
		t_l4s();
		t_ackf();
		t_overflow();
		t_overfat();
		t_records();
		t_overack();
		t_overmark();
		t_overdrop();
		t_flow_small();
		t_flow_place();
		t_flow_guests();
		t_flow_idle();
		t_flow_tags();
		t_share_queue();
		for (i = 0; i < 20; i++) {
			t_flow(i, 30, 1, 600);
			t_flow(i, 100, 1, 600);
			t_flow(i, 150, 9, 600);
			t_flow(i, 200, 256, 600);
			t_flow(i, 600, 256, 600);
			t_flow(i, 150, 256, 2);
			t_flow(i, 600, 60, 7);
		}
		for (i = 0; i < 20; i++)
			t_hold(i);
		t_hold_moves();
		t_hold_keeps();
		t_hold_two();
		t_hold_pays(F_HOSTS);
		t_hold_pays(F_HOSTS | F_ECN);
		t_hold_pays(F_HOSTS | F_OVLD_DROP);
		t_fields();
		t_parse();
		t_short();
		t_short_edges();
		t_short_cut();
		t_ce();
		t_pacer(100, 1000);
		t_pacer(1000, 1000);
		t_pacer(12345, 1000);
		t_pacer(100000, 1000);
		t_pacer(2200000, 1000);
		t_pacer(10000000, 1000);
		t_pacer(1000000, 19000);	/* a slow round: two frames at 1 Gbit/s are 19687 cycles */
		t_pacer(5000000, 7000);
		t_pacer_rate(20000, 50000);
		t_pacer_rate(300000, 900000);
		t_pacer_rate(1000000, 10000000);
		t_pacer_rate(50, 5000);		/* below 98 kbit/s rq is 0 */
		t_pacer(10000000, 7000);
	}
	t_sta_target();
	t_sta_share();
	t_sta_doze();
	t_sta_starved();
	t_promise();
	t_ring();
	t_sta_share_much();
	t_sta_turns();
	t_sta_grows();
	t_sta_each();
	t_sta_jump();
	t_sta_wrong();
	for (i = 0; i < 8; i++)
		t_sta_once(i);
	t_sta_restart();
	t_sta_unseen();
	for (i = 0; i < 20; i++)
		t_sta_noise(i);
	t_sta_slots();
	t_sta_off();
	t_sta_wrap();
	t_sta_moves();
	printf("%d checks, %d failed\n", checks, fails);
	return fails != 0;
}
