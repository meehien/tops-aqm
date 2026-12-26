// SPDX-License-Identifier: GPL-2.0-only
/*
 * test.c: host unit tests of the tops-aqm engine (aqm.c) and frame parser (parse.h). Build and run: make -C test.
 * Each test checks a property the design states (README.md), with exact expected values.
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "../aqm.h"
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
static unsigned char slot[AQM_NPKT << 7];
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
		aqm_pool(&Q, slot, 7, AQM_NPKT);
	ndropped = 0;
	dropreason[0] = dropreason[1] = dropreason[2] = dropreason[3] = 0;
}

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
			put(id, fl, fl % 5, len, 0, i);
			bytes[fl] += len;
			for (k = 0; k < AQM_NFLOW; k++)
				if (bytes[k] > most)
					most = bytes[k];
			for (k = 0; k < ndropped; k++) {
				u32 d = QP(&Q, dropped[k])->sig;

				if (bytes[d] < most - most / 4)
					bad++;
				bytes[d] -= QP(&Q, dropped[k])->len;
				freel[nf++] = dropped[k];
				drops++;
			}
		} else {
			id = aqm_dequeue(&Q, i);
			if (id != AQM_NONE) {
				bad += Q.cur.w3 != QP(&Q, id)->w3 || Q.cur.len != QP(&Q, id)->len;
				bytes[Q.cur.sig] -= Q.cur.len;
				freel[nf++] = id;
			}
		}
	}
	CHECK(drops > 100000 && !bad, "%u drops, %u from a flow that is not among the longest", drops, bad);
	CHECK(Q.st.backlog <= 300, "backlog %u", Q.st.backlog);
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
	QP(&Q, 13)->len = 54;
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
	CHECK(Q.st.mark_over == 1 && (QP(&Q, 0)->flags & PF_MARK) && Q.st.drop_over == 0, "big flow: marks %u head %u drops %u",
	      Q.st.mark_over, QP(&Q, 0)->flags & PF_MARK, Q.st.drop_over);
	put(106, 2, 1, 1514, 2, 0);
	CHECK(Q.st.mark_over == 1 && !(QP(&Q, 100)->flags & PF_MARK), "thin flow marked: %u", Q.st.mark_over);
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
	u32 len, i;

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
	/* not IP */
	memset(mem, 0, 64);
	mem[12] = 0x88;
	mem[13] = 0xb5;
	parse_one(0, 64, 1, 0, &m);
	CHECK(m.ip == 0 && m.flags == 0, "non-IP");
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
		t_overack();
		t_overmark();
		t_overdrop();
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
	printf("%d checks, %d failed\n", checks, fails);
	return fails != 0;
}
