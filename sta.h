// SPDX-License-Identifier: GPL-2.0-only
/*
 * sta.h: how many frames the Wi-Fi chip holds of each station, and when a station has enough. The chip has one long
 * queue for a station, 100 ms of it in a full channel, and no AQM. So no more goes in than it sends in a given time,
 * and the rest waits in aqm.c. The model is AQL in Linux (mac80211), which a frame past the CPU does not see.
 *
 * In: counted here, as the frames leave the scheduler. Out: counted by Linux from the chip's TX free events, in a page
 * that the scheduler gets a copy of (struct mtk_tops_tx_done in linux/soc/mediatek/mtk_tops.h). The difference is wrong
 * as soon as a frame or an event gets lost, so nothing here may trust it for long:
 *
 * - The page also has the number of TX tokens in use at the last event. The stations of a port together cannot have more
 *   frames in the chip. What they seem to have beyond that, for a whole window, is taken off (sta_window()).
 * - A station that is held while nothing comes back gets STA_PROBE more frames after STA_STALL. If these come back and
 *   then nothing, there was nothing else in the chip (sta_stall()).
 * - The chip sends A-MPDUs, and other stations between them. A limit from the rate alone may be too low for that: fewer
 *   frames come back then, and the limit goes down with them. So it is at least STA_BURSTS times what comes back at once.
 *   With as many A-MPDUs prepared in the chip, each is that part of the limit, whatever the limit is, and a low one would
 *   stay. So there is a try with twice as many for 80 ms now and then, and the limit follows if more comes back at once.
 * - The last of these A-MPDUs is there for the time until the scheduler has heard of what came back and has sent more.
 *   A station that shares the radio with others is not sent to for most of that time, and each of its A-MPDUs waits for
 *   one of every other station: with five stations three A-MPDUs are 90 ms and more. So with bit 19 of the target this
 *   last one is only what the station got in STA_REFILL at its rate of the last 1 to 2 s, which is a whole one for a
 *   station that is alone.
 * - The limit comes from what came back in the last 1 to 2 s. Nothing for so long: no limit. So a kernel that does not
 *   see the events, or a station that sleeps, ends up without a limit and never without frames.
 * - When this has to correct much of what it counted, for two seconds, then frames and events do not match (more than
 *   one frame in a token, say): no limit for this station for STA_OFF.
 * - A station may leave the channel for 100 ms, to look for other networks, and the chip takes it for asleep. The chip
 *   then keeps STA_DOZE_KEEP frames of it and drops all others, five times a second as long as the search goes on. So with
 *   bit 20 of the target, a station that has frames in the chip and gets none of them for STA_DOZE_LOOKS has a limit below
 *   that, until this has not happened for STA_DOZE_TIME. Only the first time costs frames then. This works without a
 *   target, too. The dropped frames come back as well, and hide it as long as the sender does not slow down: TCP does.
 * - What went into the chip before this program was started is not in the count, and as long as frames wait for the station
 *   it would never be. So a port that has many tokens in use then gets nothing until they are free, or for STA_DRAIN.
 * - A port that was started again has nothing of what went in before. And without a good copy of the page for STA_BLIND
 *   nobody is held, and then it is as after a start.
 *
 * Portable C without libc, as aqm.c.
 */
#ifndef STA_H
#define STA_H

#include "aqm.h"

#define STA_N		32u	/* station k is bit k of a mask; 0: none */
#define STA_WCIDS	1008u	/* wcids in the page */
#define STA_PAGE_CNT	16u	/* the word of wcid 0; before it 4 words per port: */
#define STA_TOKENS	0u	/* TX tokens, 0: the port is stopped */
#define STA_USED	1u	/* in use at the last event */
#define STA_EVENTS	2u
#define STA_STARTS	3u

/* times in us */
#define STA_WINDOW	20000u		/* the rate is the most frames in a window of the last 1 to 2 s */
#define STA_WINDOWS	50u		/* so many are 1 s */
#define STA_STALL	50000u		/* much longer than the longest time between two events of a busy station */
#define STA_BLIND	100000u
#define STA_DRAIN	200000u		/* the longest queue seen in the chip had 2300 frames, 150 ms in a full channel */
#define STA_TARGET_MAX	50000u
#define STA_OFF		60u		/* seconds */

#define STA_LIM_MIN	64u		/* one A-MPDU of a slow station */
#define STA_LIM_MAX	2048u
#define STA_BURSTS	3u		/* A-MPDUs: one in the air, one that the chip has prepared, and one more */
#define STA_REFILL	8000u		/* an A-MPDU is up to 5.5 ms long; then the event comes, and the scheduler looks */
#define STA_SHARE	(1u << 19)	/* in the target: the last A-MPDU by the station's share of the radio */
#define STA_TRY		4u		/* so many windows at the start of a second have twice the A-MPDUs, */
#define STA_TRY_GAP	7u		/* after up to so many seconds without */
#define STA_PROBE	32u
#define STA_EST_MAX	0x3fffu		/* more than the tokens of a port */

#define STA_DOZE	(1u << 20)	/* in the target: a limit for stations that doze */
#define STA_DOZE_KEEP	128u		/* the chip drops what a dozing station has beyond that (MT7996) */
#define STA_DOZE_LIM	112u		/* and there may be some from the CPU, which are not in the count */
#define STA_DOZE_MIN	16u		/* frames in the chip: fewer may be an error */
#define STA_DOZE_LOOKS	70u		/* 35 ms at 500 us each: longer than a turn of five stations */
#define STA_DOZE_TIME	50u		/* windows */
#define STA_DOZE_STALL	250000u		/* us, as STA_STALL */

/* sta_ring() */
#define RING_N		1024u		/* MTK_WED_WDMA_RING_SIZE of the driver */
#define RING_FULL	64u		/* frames; no more than 3 were seen as long as the chip takes them */

struct sta {
	u16 wcid;
	u8 used : 1;
	u8 port : 1;	/* 0: WDMA0, 1: WDMA1 */
	u8 fresh : 1;	/* done is not known yet */
	u8 quiet;	/* looks in which none of the frames in the chip came back */
	u8 doze;	/* windows for which it still counts as dozing */
	u8 idle;	/* windows without a frame to it */
	u8 probe;	/* held, nothing came back: got frames all the same */
	u8 allow;	/* that many are left of them */
	u32 est;	/* frames in the chip */
	u32 done;	/* the page's counter at the last look */
	u32 lim;	/* 0: none */
	u32 cnt;	/* frames that came back in this window */
	u32 peak[2];	/* the most in a window: in this second, in the last one */
	u32 last;	/* frames that came back at the last look */
	u32 burst[2];	/* the most at once, as peak */
	u32 sum[2];	/* all that came back: in this second, in the last one */
	u32 t_out;	/* when something came back last, or the station was held */
	u32 sent, back;	/* since the first probe */
	u32 in, fixed;	/* in this second: frames to it, and frames taken off est because they were not there */
	u8 bad;		/* seconds in which that was too much */
	u8 off;		/* seconds without a limit */
	u8 wait;	/* seconds without a try from now on */
	u8 gap;		/* and after the next one */
};

struct sta_stats {
	u32 holds;	/* a station was held */
	u32 fixed;	/* frames taken off by sta_window() and sta_stall() */
	u32 probes;	/* sta_stall() let frames through */
	u32 cleared;	/* and found that nothing was in the chip */
	u32 starved;	/* the limit was too low */
	u32 noslot;	/* frames without a limit, because of another station with the same slot */
	u32 restarts;	/* of a port */
	u32 off;	/* a station got no limit for STA_OFF */
	u32 blind;	/* no copy of the page for STA_BLIND: all let go */
	u32 dozes;	/* a station dozed, also counted without STA_DOZE */
};

struct stas {
	u32 mhz;	/* cycles in a us */
	u32 target;	/* us, 0: only count */
	u32 bursts;	/* and at least so many times what comes back at once */
	u32 share;	/* the last of them by the station's share of the radio (STA_SHARE) */
	u32 doze;	/* STA_DOZE: a limit for them, not only a count */
	u32 blind;	/* no page for STA_BLIND */
	u32 hold;	/* the stations that have enough */
	u32 t_look, t_window, windows;
	u32 t_held;	/* when any was held last */
	u32 top;	/* the highest wcid + 1 */
	struct {
		u32 starts, events;
		u32 looks;	/* with a new event in this window */
		u32 over;	/* the least that the stations seemed to have beyond the tokens in use */
		u32 up;
		u32 drain;	/* nothing goes to this port yet */
	} port[2];
	u32 t_start;
	struct ring {
		u32 used, t_look;	/* the last look */
		u32 full;
		u32 max;	/* frames */
		u32 times;	/* it became full */
		u32 time;	/* that it was full, in cycles >> 8 */
	} ring[2];
	u32 full;	/* the stations at a port whose ring is full */
	u32 count;	/* sta_rings(): leave l->full alone */
	struct sta_stats st;
	struct sta s[STA_N];
};

/*
 * @target: us, up to STA_TARGET_MAX, 0: only count; bits 18:16: l->bursts, 0: STA_BURSTS; bit 19: STA_SHARE; bit 20:
 * STA_DOZE
 */
void sta_init(struct stas *l, u32 mhz, u32 target, u32 now);
void sta_target(struct stas *l, u32 target);	/* may change at any time */
/* the station with this wcid at this port, 0 if it cannot have a limit */
u32 sta_get(struct stas *l, u32 wcid, u32 port);
/* a frame to station @k leaves for the chip; may set its bit in l->hold */
void sta_sent(struct stas *l, u32 k, u32 now);
/*
 * a look at the page, from time to time (much more often than STA_WINDOW); page 0: no copy this time. Changes l->hold
 */
void sta_look(struct stas *l, const u32 *page, u32 now);
/* from now on, sta_ring() is called (@on) or not; @count: it only counts */
void sta_rings(struct stas *l, u32 on, u32 count);
/* a look at the indices of the WDMA ring in front of a port. Changes l->full */
void sta_ring(struct stas *l, u32 port, u32 crx, u32 drx, u32 now);

#endif
