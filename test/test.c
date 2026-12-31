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

#define CHECK_QUIET(c, ...) do { if (!(c)) CHECK(0, __VA_ARGS__); } while (0)	/* in long loops: counts a failure only */

/* --- memory for parse.h ---------------------------------------------------------------------------------------- */
static unsigned char mem[1 << 16];
u32 rdw(u32 a) { u32 v; memcpy(&v, mem + a, 4); return v; }
void wrw(u32 a, u32 v) { memcpy(mem + a, &v, 4); }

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
	QP(&Q, id)->len = len;
	QP(&Q, id)->flags = flags;
	QP(&Q, id)->ack = 0;
	QP(&Q, id)->sig = flow;
	QP(&Q, id)->tx = 0;
	aqm_enqueue(&Q, id, flow, host, now);
}

/* a frame with the fields of p */
static void enq(u32 id, const struct aqm_pkt *p, u32 flow, u32 host, u32 now)
{
	*QP(&Q, id) = *p;
	aqm_enqueue(&Q, id, flow, host, now);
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
			if (out != AQM_NONE && (QP(&Q, out)->flags & PF_MARK)) {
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
	CHECK(out == 1 && !(QP(&Q, 1)->flags & PF_MARK), "below step: no mark");
	out = aqm_dequeue(&Q, 1500 * MHZ);
	CHECK(out == 2 && (QP(&Q, 2)->flags & PF_MARK), "above step: mark");
	out = aqm_dequeue(&Q, 200000 * MHZ);
	CHECK(out == 3 && !(QP(&Q, 3)->flags & PF_MARK) && Q.st.drop_codel == 0, "CE stays, no drop");
	CHECK(Q.st.mark_l4s == 1, "l4s marks %u", Q.st.mark_l4s);
}

static void putack(u32 id, u32 flow, u32 sig, u32 ack, u32 pack)
{
	QP(&Q, id)->len = 66;
	QP(&Q, id)->flags = pack ? PF_PACK : 0;
	QP(&Q, id)->ack = ack;
	QP(&Q, id)->sig = sig;
	aqm_enqueue(&Q, id, flow, 1, 0);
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
		if (out != AQM_NONE && (QP(&Q, out)->flags & PF_MARK))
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
		if (out != AQM_NONE && (QP(&Q, out)->flags & PF_MARK))
			marked++;
	}
	CHECK(Q.flow[1].head != 1, "frame 1 still the head of flow 1");
	put(31, 1, 1, 1514, 0, 0);
	CHECK(Q.st.mark_over == 2 && dropreason[DR_OVLD] == 2, "after the head left: signals %u drops %u", Q.st.mark_over,
	      dropreason[DR_OVLD]);
	while ((out = aqm_dequeue(&Q, 1)) != AQM_NONE)
		if (QP(&Q, out)->flags & PF_MARK)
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
	len = build(0, 0, 0, 0, 6, 0x18, 0, ts, 12);
	parse_one(0, len, 1, 0, &m);
	CHECK(!(m.flags & PF_PACK), "PSH|ACK is not filterable");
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
 * pacer: a sender that always has a 1514-byte frame waiting and checks every 1000 cycles sends exactly
 * rate * time / (1538 * 8) frames, give or take the burst (2 frames) and one check interval.
 */
static void t_pacer(u32 kbps)
{
	struct pacer p;
	u32 now = 123456789u, end = now + 800u * 1000u * 1000u, frames = 0;	/* one second */
	double want = kbps * 1000.0 / (1538 * 8);

	pacer_init(&p, kbps, now);
	for (; (s32)(end - now) > 0; now += 1000) {
		pacer_tick(&p, now);
		while (pacer_may_send(&p)) {
			pacer_sent(&p, 1538);
			frames++;
		}
	}
	CHECK(frames >= want - 1 && frames <= want + 3, "pacer %u kbit/s: %u frames in 1 s, want %.1f", kbps,
	      frames, want);
}

/*
 * Frames below the Ethernet minimum, as the PPE hands them over: a 60 byte frame without its VLAN tag has 56 bytes.
 * A TCP ACK, UDP with 0 to 20 bytes and TCP with 1 to 9 bytes of data, each at the length of its packet and with
 * the padding that is left of a 60 byte frame.
 */
static void short_one(u32 base, u32 pkt, u32 len)
{
	u32 i, tot = 0, end = len < MINTX ? MINTX : len;
	unsigned char was[80];
	struct meta a, b;

	for (i = len; i < 80; i++)
		mem[base + i] = 0xa5;		/* what an earlier frame left in the buffer */
	memcpy(was, mem + base, 80);
	CHECK(len >= MINRX && head_fits(base, len), "short frame accepted: packet %u length %u", pkt, len);
	parse_one(base, len, 0, 0, &a);
	pad_head(base, len);
	parse_one(base, end, 0, 0, &b);
	for (i = len; i < end; i++)
		tot += mem[base + i];
	CHECK(!memcmp(was, mem + base, len), "frame unchanged up to its length %u", len);
	CHECK(!tot, "zeros from %u to %u", len, end);
	CHECK(!memcmp(was + end, mem + base + end, 80 - end), "nothing written behind byte %u", end);
	CHECK(a.flow == b.flow && a.sig == b.sig && a.host == b.host && a.flags == b.flags && a.ack == b.ack,
	      "same class before and after the padding, length %u", len);
}

static void t_short(void)
{
	u32 base = 2048, k, v, pkt;

	for (k = 0; k < 31; k++)
		for (v = 0; v < 2; v++) {
			pkt = !k ? build(base, 0, 0, 0, 6, 0x10, 0, 0, 0) :
			      k < 22 ? build(base, 0, 0, 0, 17, 0, k - 1, 0, 0) :
				       build(base, 0, 0, 0, 6, 0x18, k - 21, 0, 0);
			short_one(base, pkt, v && pkt < 56 ? 56 : pkt);
		}
	/* a head that does not belong to the frame is still found */
	build(base, 0, 0, 0, 6, 0x10, 1000, 0, 0);
	CHECK(!head_fits(base, 56) && !head_fits(base, 60) && !head_fits(base, 1514), "stale head, IP length %u", 1040);
	CHECK(head_fits(base, 1054), "long frame, length %u", 1054);
	build(base, 0, 0, 0, 6, 0x10, 0, 0, 0);
	CHECK(!head_fits(base, 1514) && !head_fits(base, 53), "short head for a long frame, IP length %u", 40);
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
			enq(id, &p, fi, k, now);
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
	enq(0, &p, 254, 0, 0);
	Q.flow[254].count = Q.flow[254].lastcount = 9;
	/* the places go on at 0 behind the last one */
	for (i = 1; i < 4; i++) {
		p.sig = i + 1;
		CHECK(flow_at(254, i + 1) == (254 + i) % AQM_NFLOW, "flow %u at %u", i, flow_at(254, i + 1));
		enq(i, &p, (254 + i) % AQM_NFLOW, 0, 0);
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
	enq(1, &p, 100, 0, 0);
	p.sig = 8;
	enq(2, &p, flow_at(100, 8), 0, 0);
	CHECK(Q.flow[101].qlen == 1 && flow_at(101, 8) == 102, "one signature, away from the hash");
	CHECK(aqm_dequeue(&Q, 0) == 1 && aqm_dequeue(&Q, 0) == 2 && aqm_dequeue(&Q, 0) == AQM_NONE, "not empty");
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
		enq(i, &p, fi, 0, 0);
	}
	CHECK(Q.st.shared == 2 && Q.st.moved == AQM_WAYS - 1, "%u shared, %u moved", Q.st.shared, Q.st.moved);
	/* two rounds of single frames: all but the first place are empty */
	for (i = 0; i < AQM_WAYS - 1; i++) {
		p.sig = 1;	/* and that one does not run empty */
		enq(100 + i, &p, flow_at(40, 1), 0, 0);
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
	enq(0, &p, flow_at(40, 1), 0, 0);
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
			enq(i, &p, flow_at(h, i), 0, 0);
		}
		for (i = 0; i < AQM_WAYS; i++)
			CHECK_QUIET(flow_at(h, i) == (h + i) % AQM_NFLOW, "hash %u, flow %u is at %u", h, i, flow_at(h, i));
		CHECK(!Q.st.shared, "hash %u: %u shared", h, Q.st.shared);
	}
	for (i = 1; i < AQM_WAYS; i++) {
		setup(F_HOSTS, 300, 0);
		p.sig = 1;
		enq(0, &p, flow_at(240, 1), 0, 0);
		p.sig = 2;
		enq(1, &p, flow_at(240 + i, 2), 0, 0);
		CHECK(flow_at(240, 2) != (240 + i) % AQM_NFLOW, "one place for the hashes 240 and %u", 240 + i);
	}
}

/* all places are in use, but no frame waits in any of them: shared, and not counted */
static void t_flow_idle(void)
{
	struct aqm_pkt p = { .len = 1514, .sig = 500 };
	u32 i;

	/* emptied new flows only stay on a list behind an old one */
	setup(F_HOSTS, 300, 0);
	for (i = 0; i < 4; i++)
		enq(i, &p, flow_at(200, 500), 0, 0);
	CHECK(aqm_dequeue(&Q, 0) == 0 && aqm_dequeue(&Q, 0) == 1 && Q.flow[200].list == 2, "no old flow");
	p.len = 100;
	for (i = 0; i < AQM_WAYS; i++) {
		p.sig = i + 1;
		enq(10 + i, &p, flow_at(40, i + 1), 0, 0);
	}
	CHECK(Q.st.moved == AQM_WAYS - 1, "%u moved", Q.st.moved);
	for (i = 0; i < AQM_WAYS; i++)
		CHECK_QUIET(aqm_dequeue(&Q, 0) == 10 + i, "frame %u", i);
	for (i = 0; i < AQM_WAYS; i++)
		CHECK_QUIET(Q.flow[40 + i].list && !Q.flow[40 + i].qlen, "place %u is not in use and empty", 40 + i);
	CHECK(flow_at(40, 99) == 40 && !Q.st.shared, "%u shared with empty queues", Q.st.shared);
	p.sig = 99;
	enq(100, &p, 40, 0, 0);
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
			enq(id, &p, fi, f % 7, now);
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
		t_overmark();
		t_overdrop();
		t_flow_small();
		t_flow_place();
		t_flow_guests();
		t_flow_idle();
		t_flow_tags();
		for (i = 0; i < 20; i++) {
			t_flow(i, 30, 1, 600);
			t_flow(i, 100, 1, 600);
			t_flow(i, 150, 9, 600);
			t_flow(i, 200, 256, 600);
			t_flow(i, 600, 256, 600);
			t_flow(i, 150, 256, 2);
			t_flow(i, 600, 60, 7);
		}
		t_parse();
		t_ce();
		t_short();
		t_pacer(100);
		t_pacer(1000);
		t_pacer(12345);
		t_pacer(100000);
		t_pacer(2200000);
		t_pacer(10000000);
	}
	printf("%d checks, %d failed\n", checks, fails);
	return fails != 0;
}
