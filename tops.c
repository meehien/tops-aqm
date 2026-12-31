// SPDX-License-Identifier: GPL-2.0-only
/*
 * tops.c: tops-aqm on the MT7988 TOPS cores (README.md). One source, two images: the offload image (cores 0-3, role
 * from PRID) and the management image (-DMGMT). No data sections: all state lives at fixed addresses (DTCM, cluster
 * L2). Every wait on hardware is bounded by CCOUNT.
 *
 * Roles: offload 0/1 = RX rings 0+1 / 2+3 (parse, classify, hand over), offload 2/3 = upload / download scheduler
 * (aqm.c, pacing, CE rewrite), management = host commands, TDMA set-up and stop, the only writer of the TX ring.
 */
#include "aqm.h"
#include "sta.h"
#include "parse.h"

#define MHZ		800u
#define DTCM		0x40000000u
#define NETSYS		0x15100000u
#define TDMA(r)		(NETSYS + 0x6000u + (r))
#define TX_BASE		TDMA(0x000)
#define TX_CNT		TDMA(0x004)
#define TX_CTX		TDMA(0x008)
#define TX_DTX		TDMA(0x00c)
#define RX_BASE(n)	TDMA(0x100 + 0x10 * (n))
#define RX_CNT(n)	TDMA(0x104 + 0x10 * (n))
#define RX_CRX(n)	TDMA(0x108 + 0x10 * (n))
#define RX_DRX(n)	TDMA(0x10c + 0x10 * (n))
#define GLO_CFG		TDMA(0x204)
#define RST_IDX		TDMA(0x208)
#define INT_STA		TDMA(0x220)
#define TX_XDMA_FIFO	TDMA(0x238)
#define RX_XDMA_FIFO	TDMA(0x23c)
#define PREF_TX		TDMA(0x2d0)
#define PREF_TX_FIFO	TDMA(0x2d4)
#define PREF_RX		TDMA(0x2dc)
#define PREF_RX_FIFO0	TDMA(0x2e0)
#define PREF_SIDX	TDMA(0x2e4)
#define WRBK_TX		TDMA(0x300)
#define WRBK_TX_FIFO	TDMA(0x304)
#define WRBK_RX		TDMA(0x344)
#define WRBK_RX_FIFO(x)	TDMA(0x348 + 4 * (x))
#define WRBK_SIDX	TDMA(0x388)
#define PREF_RX_FIFO1	TDMA(0x3ec)
#define TDMA_RX_CFG	(NETSYS + 0x162cu)	/* bits 8:6 as MediaTek's firmware sets them */
#define PSE_OQ_TDMA	(NETSYS + 0x01b4u)	/* PSE OQ status 5: port 10 in bits 11:0 (pages) */

#define PREF_EN		(1u << 0)
#define PREF_BUSY	(1u << 1)
#define WRBK_EN		(1u << 30)
#define WRBK_BUSY	(1u << 0)
#define XDMA_TX_CLR	((1u << 0) | (1u << 4) | (1u << 8) | (1u << 12))
#define XDMA_RX_CLR	(XDMA_TX_CLR | (1u << 15) | (1u << 18) | (1u << 21))
#define SIDX_CLR	(1u | (0xfu << 4))
#define GLO_TX_EN	(1u << 0)
#define GLO_TX_BUSY	(1u << 1)
#define GLO_RX_EN	(1u << 2)
#define GLO_RX_BUSY	(1u << 3)
#define D_DDONE		(1u << 31)
#define D_LS0		(1u << 30)
#define D_LEN(l)	(((l) & 0xffffu) << 8)
#define D_GETLEN(w)	(((w) >> 8) & 0xffffu)

/*
 * packet buffers: 682 buffers of 1536 bytes in the packet SRAM, which both RX cores share. At start core 0 owns ids
 * 0-324 and core 1 owns 325-649. Ids 650-681 hold the management core's test frames (command 0x23). A buffer that
 * comes free (sent, or dropped) goes to the RX core with fewer free buffers at that moment (ret_to()), so traffic that
 * arrives on one core's rings can use the whole pool.
 */
#define PKTBASE		0x09700000u
#define BUFSZ		0x600u
#define NBUF		650u
#define NINJ		32u
#define NPKTBUF		(NBUF + NINJ)	/* every buffer in the packet SRAM */
/*
 * Containment: every address handed to the TDMA, and every core access to a frame, comes from PKT(). The TDMA is a
 * bus master with no IOMMU in front of it, and id * BUFSZ in 32 bits could point anywhere in the low 4 GB (DRAM
 * from 0x40000000) if an id were ever corrupted; out of range ids therefore map to buffer 0, so no descriptor can
 * point outside the packet SRAM. One compare per frame.
 */
typedef char pkt_pool_in_sram[(PKTBASE + NPKTBUF * BUFSZ <= 0x09800000u) ? 1 : -1];

/*
 * DRAM buffers: with two 4 MiB DRAM chunks from the host (command 0x1c) the frames live
 * in DRAM, 4064 buffers of 2 KiB (ids 0-2047 in chunk 0, 2048-4063 in chunk 1), and the packet SRAM holds per id a
 * 96-byte copy of the frame's head (HDR, made by HPDMA when the frame arrives; the parser reads 96 bytes at most), the
 * scheduler's 16-byte record (REC) and the 20 RX info words (INFO); the 32 test frames (ids 4064-4095) stay in SRAM.
 * The cores never write to DRAM, and load from it only with heads read in place (command 0x1f); otherwise only the
 * TDMA and HPDMA touch it, and every address they get comes from PKT(), which
 * cannot leave the two chunks (or the SRAM test frames): ids are bounded, and a chunk address is taken only if it is
 * page aligned and the chunk lies in DRAM below 4 GiB, [0x40000000, 0xffc00000] (chunk_ok(), checked by the
 * management core when it gets it and by every core again at start). Page alignment is enough (a chunk is only ever
 * added to); a 4 MiB block from CMA is aligned to CONFIG_CMA_ALIGNMENT (1 MiB by default), not to its size.
 */
#define DNBUF		4064u
#define DNID		(DNBUF + NINJ)		/* 4096 */
#define DCHUNK		0x400000u
#define DHDR		0x09700000u		/* 128 bytes per id (96 used) */
#define DREC		0x09780000u		/* 16 bytes per id: struct aqm_rec */
#define DINFO		0x09790000u		/* 20 bytes per id */
#define DINJ		0x097a4000u		/* the 32 test frames, BUFSZ each */
#define HDRLEN		96u
#define WBLEN		64u			/* written back after marking: the IP header lies in bytes 14-61 */
typedef char dram_layout[(DHDR + DNID * 128u <= DREC && DREC + DNID * 16u <= DINFO && DINFO + DNID * 20u <= DINJ &&
			  DINJ + NINJ * BUFSZ <= 0x09800000u && DNBUF == 2 * 2048u - NINJ) ? 1 : -1];

/* per core, at a fixed place in its DTCM (between struct aqm_cfg and the scheduler state); filled by pool_load() */
struct pool {
	u32 dram;	/* 1: frames in DRAM (D3); 0: frames in the packet SRAM */
	u32 ch[2];	/* the DRAM chunks */
	u32 nbuf;	/* buffers for traffic: ids 0..nbuf-1; test frames: nbuf..nbuf+NINJ-1 */
	u32 rxn;	/* slots of each RX ring, a power of 2 */
	u32 own0;	/* RX core 1 owns ids own0..nbuf-1 at start, core 0 the ids below own0 */
	u32 hp;		/* this core's HPDMA channel (cluster instance, channel = core) */
	u32 hp_err;	/* HPDMA jobs that did not finish in time */
	u32 hp_late;	/* a job may still run that nobody waits for any more, see hp_start() */
	u32 inplace;	/* command 0x1f and chunks that allow it: the RX cores are to read the heads in place, without a copy */
	u32 map;	/* RX cores: 1: the memory map is on and they do; 2: it could not be turned on, heads are copied */
	u32 memctl, cadis, vec;		/* MEMCTL, CACHEADRDIS and VECBASE as they were before */
};
#ifdef MGMT
#define POOL		((struct pool *)(DTCM + 0x6800))
#else
#define POOL		((struct pool *)(DTCM + 0x3c0))
#endif

static inline u32 chunk_ok(u32 a)
{
	return !(a & 0xfffu) && a >= 0x40000000u && a <= 0x100000000ull - DCHUNK;
}

/* the page of command 0x27, 4 KiB */
static inline u32 page_ok(u32 a)
{
	return !(a & 0xfffu) && a >= 0x40000000u;
}

static inline u32 PKT(u32 id)
{
	struct pool *p = POOL;

	if (!p->dram)
		return PKTBASE + (id < NPKTBUF ? id : 0) * BUFSZ;
	if (id >= DNID)
		id = 0;
	if (id >= DNBUF)
		return DINJ + (id - DNBUF) * BUFSZ;
	return p->ch[(id >> 11) & 1] + ((id & 2047u) << 11);
}

/*
 * Return rings (freed buffer ids back to RX core c from producer p) have no fullness check: they cannot overflow
 * because a ring holds at least as many entries as there are buffers, and an id is in one place at a time. 1024
 * entries in L2 are therefore enough for the 682 SRAM buffers. The 4096 DRAM ids need 4096 entries in the packet SRAM,
 * because with 1024 the idle RX core's hand-overs wrapped the ring, ids came out twice and the queues broke.
 */
#define DRETQ		0x097b0000u		/* 8 rings x 4096 x 4 bytes, up to 0x097d0000 */
#define DRQN		4096u
typedef char dretq_fits[(DRETQ >= DINJ + NINJ * BUFSZ && DRETQ + 8u * DRQN * 4u <= 0x09800000u &&
			 DRQN >= DNID) ? 1 : -1];

/*
 * The host's page of what the Wi-Fi chip is done with (command 0x27, sta.h) and the download scheduler's copy of it,
 * made by HPDMA as no core loads from DRAM. The packet SRAM has room for it only with the frames in DRAM.
 */
#define DDONE		0x097d0000u
#define DONE_LEN	4096u
typedef char ddone_fits[(DDONE >= DRETQ + 8u * DRQN * 4u && DDONE + DONE_LEN <= 0x09800000u &&
			 DONE_LEN == (STA_PAGE_CNT + STA_WCIDS) * 4u) ? 1 : -1];

/*
 * Command 0x1f 3: where an RX core has the head copied that it compares with what it read in place, 128 bytes each.
 * Free only with the frames in DRAM, as DDONE is, and heads are read in place only then.
 */
#define DCHK		0x097d1000u
typedef char dchk_fits[(DCHK >= DDONE + DONE_LEN && DCHK + 2u * 128u <= 0x09800000u && HDRLEN <= 128u) ? 1 : -1];

/* where the cores read the frame's head: the frame itself in SRAM, else its copy */
static inline u32 HDR(u32 id)
{
	return POOL->dram ? DHDR + (id & (DNID - 1)) * 128u : PKT(id);
}
#define C_FREE(c)	(0x09818800u + 0x40u * (c))	/* free buffers of RX core c (it publishes them) */
#define C_BACKLOG(d)	(0x09818900u + 0x40u * (d))	/* frames queued in scheduler d */
/*
 * Order. With all four RX rings in use the hardware fills them in turn, one frame each, so a frame's place in its ring
 * is its number: frame n of a run lies in ring (C_RXFIRST + n) % NRX. Each RX core takes its two rings in that order,
 * writes the number into the queue entry and publishes the number of the next frame it waits for (C_RXSEQ, after the
 * queue heads); the schedulers take the lower number first, and only once the other core has got past it. start()
 * sends frames of its own to find out which ring comes next (ring_turn()). C_ORDER 0: the rings are not filled in
 * turn (one gets everything), or the turn broke later on (turn_check(), TURN_WAIT); they are read as they fill then.
 * The numbers go on meanwhile, so turn_check() can switch the order on again once the rings agree with them.
 */
#define C_ORDER		0x09818980u
#define C_RXFIRST	0x09818984u
#define C_RXSLOT(n)	(0x09818990u + 4u * (n))	/* the first slot of ring n that is still to be filled */
#define C_RXSEQ(c)	(0x098189c0u + 0x40u * (c))
#define TURN_WAIT	(1000u * MHZ)			/* a frame whose turn it is comes within this time */
static inline u32 ret_to(void)
{
	return *(volatile u32 *)C_FREE(0) <= *(volatile u32 *)C_FREE(1) ? 0u : 1u;
}

/* rings in cluster L2 */
#define NRX		4
#define RXN		128		/* slots of an RX ring with DRAM buffers */
#define RXN_SRAM	32		/* with SRAM buffers: 682 of them have to fill the rings and hold the queues */
#define TXN		256
#define RXRING(n)	(0x09810000u + (n) * 0x1000u)
#define TXRING		0x09814000u

/* control block */
#define CTL		0x09818000u
#define C_GO		(CTL + 0x000)
#define C_STOP		(CTL + 0x040)	/* 1: RX cores stop taking frames, 2: schedulers flush, 3: all idle */
#define C_EPOCH		(CTL + 0x080)	/* statistics epoch: the schedulers reset their maxima when it changes */
#define C_READY(c)	(CTL + 0x100 + 0x40 * (c))	/* core c running (1) / stopped (2) */
#define C_CFG		(CTL + 0x400)	/* struct shcfg */
/* queue indices, one 64-byte line each */
#define IDX(k)		(0x09819000u + 0x40u * (k))
#define RXQ_H(c, d)	IDX((c) * 2 + (d))
#define RXQ_T(c, d)	IDX(4 + (c) * 2 + (d))
#define TXQ_H(d)	IDX(8 + (d))
#define TXQ_T(d)	IDX(10 + (d))
#define RET_H(c, p)	IDX(12 + (c) * 4 + (p))	/* producers: 0 mgmt (sent), 1/2 schedulers (dropped), 3 the other RX core */
#define RET_T(c, p)	IDX(20 + (c) * 4 + (p))
#define NIDX		28
#define QN		1024u
/*
 * RX queue entry, 16 bytes: w0 id 15:0, length 31:16; w1 flow 7:0, host 15:8, signature 31:16; w2 flags 7:0 (as in
 * struct aqm_pkt), final port 11:8, the entry's QID 15:12, no AQM (LAN to LAN) 16, frame number 31:17; w3 TCP ack
 */
#define RXQ(c, d)	(0x09820000u + ((c) * 2 + (d)) * 0x4000u)
#define E_BYP		(1u << 16)
#define E_SEQ		17
#define TXQ(d)		(0x09830000u + (d) * 0x2000u)			/* 8-byte entries */
#define RETQ(c, p)	(0x09834000u + ((c) * 4 + (p)) * 0x1000u)	/* 4-byte entries, up to 0x0983bfff */
#define STATS(c)	(0x0983c000u + (c) * 0x100u)
/*
 * RX words 5-7 of each frame for a WDMA (Wi-Fi) port, by buffer id: the PPE puts the frame's Wi-Fi info into the PSE
 * header, the TDMA shows it in these words, and TX words 5-7 come out in the same words again (measured): the
 * TX owner hands them back so that QDMA -> WDMA gets them. Up to 0x0983e800.
 */
/* entry n of return ring (c, p) */
#define RETE(c, p, n)	(POOL->dram ? DRETQ + ((c) * 4u + (p)) * (DRQN * 4u) + ((n) & (DRQN - 1)) * 4u : \
			 RETQ(c, p) + ((n) % QN) * 4u)
#define RXINFO_L2(id)	(0x0983c800u + ((id) < NPKTBUF ? (id) : 0) * 20u)	/* 682 buffers: up to 0x0983fd48 */
#define RXINFO(id)	(POOL->dram ? DINFO + ((id) & (DNID - 1)) * 20u : RXINFO_L2(id))	/* w2, w4, w5, w6, w7 */
#define S_RX_INFO	16	/* words 16-20 of STATS(c): RX w2, w4, w5, w6, w7 of a recent frame for an info port */
#define S_RX_W2UP	21	/* RX words 2 and 3 of the same upload frame (where tops_entry shows) */
#define S_RX_W3UP	22
#define S_RX_HPERR	23	/* DRAM mode: head copies (HPDMA) not done in time: frame dropped */
/*
 * Heads read in place (command 0x1f), in the RX core's own DTCM (debugfs mem, core 0 and 1): the state at the last
 * start (pool.map: 0 not asked for, 1 on, 2 asked for but not possible). Frames that are padded (S_RX_SHORT) get a
 * copy all the same. Words 112 to 115 hold an exception of a core that runs with the map: cause, pc, address, count
 * (map.S); they are cleared when a core turns the map on, so that they outlive a reload by the host's watchdog. With
 * F_INPLACE the map is on again right after the reload: words 108 to 111 keep the last one that was cleared.
 */
#define O_RX_MAP	8
#define O_RX_OLDEXC	108
#define O_RX_EXC	112	/* EXC in map.S */
#define O_RX_CHK	116	/* command 0x1f 3: heads compared, heads that differed, place and difference of the last */
#define S_RX_LATE	24	/* frames that arrived after the stop: dropped, buffer posted again */
#define S_RX_STALE	25	/* DRAM mode, IPv4: head copy whose IP length does not fit the frame length */
#define S_RX_STALEFIX	26	/* ... and a second copy that does: the first one ran ahead of the frame's data */
#define S_RX_TORN	27	/* 27: descriptors whose words 4-7 came after word 1, 28: or not at all (rx_words_late()) */
#define S_TX_SHIELDS	0	/* STATS(4), written by stats(): frames sent by tx_shield() */
#define S_TX_STAG	1	/* "SHLD": this version counts them */
#define S_TX_DIRECT	2	/* test: what 0x1e gave, written when it comes into use; 0 after a tx_recover() */
#define S_TX_DIRUP	3	/* test, since command 0x1e: upload frames posted to go past QDMA, 4: download frames */
#define S_TX_STILL	5	/* test: longest time without a finished frame while some were in the ring, in cycles */
#define S_TX_DTAG	6	/* test: "DRCT" */
#define S_TX_TURNLOST	8	/* how often the order of the RX rings was lost since the start, see turn_check() */
#define S_RX_TAG	29	/* "TORN": this version counts them; the host reads the three words from STATS */
#define S_RX_SHORT	30	/* frames that were padded */

/* mailbox */
#ifdef MGMT
#define TO_AP_SET	0x0911021cu
#define TO_AP_MSG	0x09110224u
#define FROM_AP_SET	0x09110200u
#define FROM_AP_CLR	0x09110204u
#define FROM_AP_MSG	0x09110208u
#define TO_STRIDE	0u
#define FROM_STRIDE	0u
#else
#define TO_AP_SET	0x09610240u
#define TO_AP_MSG	0x09610248u
#define FROM_AP_SET	0x09610b00u
#define FROM_AP_CLR	0x09610b04u
#define FROM_AP_MSG	0x09610b08u
#define TO_STRIDE	0x200u
#define FROM_STRIDE	0x40u
#endif
#define MSG_TOPS_LIVE	0x400u
#define MSG_TOPS_STOP	0x401u

/* configuration shared by the management core (writer) and the others (read at each start) */
struct shcfg {
	u32 wan_port, rate_up, rate_down, target_us, interval_us, l4s_us, feat, cap, overhead;
	u32 qid[16];		/* QID per final PSE port, 0xff = the entry's own */
	u32 info_ports;		/* final ports that get the frame's PSE info back (WDMA, MTK-tagged GDM) */
	u32 w4_copy;		/* bits of RX word 4 handed back to those ports */
	u32 chunk[2];		/* DRAM chunks from the host (0: none; both set: frames in DRAM) */
	u32 cap_req;		/* command 0x18 (0: the default of the pool in use) */
	u32 shield;		/* command 0x1d: shorter frames get a tx_shield() when they need one; 0: none */
	u32 done;		/* command 0x27: the host's page (DDONE), 0: none */
	u32 sta_us;		/* command 0x28: so much may wait in the Wi-Fi chip for a station, in us (sta_target()), 0: only count */
	/* test, command 0x1e: 15:0: final ports whose frames do not go through QDMA; 16: DIR_BARE, 17: DIR_COUNT */
	u32 direct;
	u32 inplace;		/* command 0x1f, with DRAM chunks: the RX cores read a frame's head where it lies */
};
#define CFG		((volatile struct shcfg *)C_CFG)
#define DIR_BARE	(1u << 16)	/* test: words 5-7 of a frame without its own are 0, no tx_shield() */
#define DIR_COUNT	(1u << 17)	/* test: only count when the ring of a Wi-Fi port is full, see ring_look() */

/* DTCM layout: words 0-127 for results/statistics (read by the host with debugfs mem), aqm state from 0x400 */
#define OUTW		((volatile u32 *)DTCM)
#define ACFG		((struct aqm_cfg *)(DTCM + 0x200))	/* schedulers: 284 bytes, below POOL */
#define QSTATE		((struct aqm *)(DTCM + 0x400))
#define STAQ		((struct stas *)(DTCM + 0x6f40))	/* download scheduler */
/*
 * The stack grows down from the top of the DTCM, 0x40008000. The schedulers leave it at least 1 KiB and need about half
 * of that (gcc -fstack-usage: tops_main() 400 bytes, below it 112 for sta_look(), aqm_dequeue() or aqm_enqueue() and
 * overflow()). The RX cores need more, but their state ends far below.
 */
#define STACK_MIN	0x400u
typedef char aqm_fits[(0x200 + sizeof(struct aqm_cfg) <= 0x3c0 && 0x3c0 + sizeof(struct pool) <= 0x400 &&
		       0x400 + sizeof(struct aqm) <= 0x6f40) ? 1 : -1];
typedef char ids_fit[DNID <= AQM_NLINK ? 1 : -1];
typedef char stas_fit[0x6f40 + sizeof(struct stas) <= 0x8000 - STACK_MIN ? 1 : -1];

static inline u32 ccount(void)
{
	u32 v;

	__asm__ volatile("rsr.ccount %0" : "=a"(v) : : "memory");
	return v;
}

static inline u32 prid(void)
{
	u32 v;

	__asm__ volatile("rsr.prid %0" : "=a"(v));
	return v;
}

static inline void memw(void)
{
	__asm__ volatile("memw" ::: "memory");
}

static inline u32 rd(u32 a)
{
	return *(volatile u32 *)a;
}

static inline void wr(u32 a, u32 v)
{
	*(volatile u32 *)a = v;
}

/*
 * gcc puts a memw before every volatile access, so rd() and wr() wait until all earlier writes have arrived: tens of
 * cycles each on L2 or the packet SRAM. These two do not wait. For runs of accesses whose order among themselves does
 * not matter; a memw() (or the one in the next rd()/wr()) must stand before the word that hands the data over, and
 * between the read of that word and the reads of the data.
 */
static inline u32 rdp(u32 a)
{
	u32 v;

	__asm__ volatile("l32i %0, %1, 0" : "=a"(v) : "a"(a));
	return v;
}

static inline void wrp(u32 a, u32 v)
{
	__asm__ volatile("s32i %0, %1, 0" : : "a"(v), "a"(a));
}

#ifndef MGMT
/*
 * The memory map and the data cache (map.S). An RX core switches them on when the host asked for heads read in
 * place (command 0x1f) and takes them back when it stops. The cache keeps lines of 128 bytes, 32 KiB of them.
 */
#define MAP_VEC		0x40027000u	/* link.ld */
#define MAP_MPUENB	0xfff0u		/* the 12 entries of the map, in entries 4 to 15 */
void map_on(void);
void map_off(u32 memctl, u32 cacheadrdis);
u32 map_rsr(u32 which);			/* 0 MEMCTL, 1 CACHEADRDIS, 2 MPUENB */

/* the line that holds a is not in the cache any more */
static inline void dhi(u32 a)
{
	__asm__ volatile("dhi %0, 0" : : "a"(a) : "memory");
}

/* ask for the line that holds a; the core goes on meanwhile */
static inline void dpfr(u32 a)
{
	__asm__ volatile("dpfr %0, 0" : : "a"(a));
}

static inline u32 vecbase(void)
{
	u32 v;

	__asm__ volatile("rsr.vecbase %0" : "=a"(v));
	return v;
}

static inline void set_vecbase(u32 v)
{
	__asm__ volatile("wsr.vecbase %0\n\trsync" : : "a"(v));
}
#endif

/*
 * NPU watchdog of each core (mtk-npu TOP_WDT_MODE 0x09112000, CLUST_WDT_MODE(x) 0x09612000 + 0x100 * x, mode 0x2d):
 * +0x18 counts down at 26 MHz, from 0xffffffff after a core reset (165 s). Writing 0x1971 to +0x08 reloads it to
 * about 0x07ff0000 (5.2 s; measured on an R4). If it runs out, mtk-npu's IRQ stops the AQM and restarts the
 * program, which is why every core reloads its own every 250 ms from the loop it sits in.
 */
#define WDT_KEY		0x1971u
#define WDT_RESTART(c)	((c) == 4 ? 0x09112008u : 0x09612008u + 0x100u * (c))
#define WDT_EVERY	(250000u * MHZ)

static inline void wdt_kick(u32 core, u32 *last)
{
	u32 now = ccount();

	if (now - *last > WDT_EVERY) {
		*last = now;
		wr(WDT_RESTART(core), WDT_KEY);
	}
}

/* for parse.h: no barrier, the one after the descriptor's DDONE (or the head copy's end) stands before these reads */
static inline u32 rdw(u32 a)
{
	return rdp(a);
}

static inline void wrw(u32 a, u32 v)
{
	wr(a, v);
	memw();		/* set_ce() reads the word again */
}

static void to_host(u32 core, u32 msg1, u32 msg2)
{
	u32 t0 = ccount();

	while (rd(TO_AP_SET + core * TO_STRIDE) && ccount() - t0 < 100000u * MHZ)
		;
	wr(TO_AP_MSG + core * TO_STRIDE, 0);
	wr(TO_AP_MSG + core * TO_STRIDE + 4, msg1);
	wr(TO_AP_MSG + core * TO_STRIDE + 8, msg2);
	memw();
	wr(TO_AP_SET + core * TO_STRIDE, 1);
	memw();
}

/*
 * HPDMA, the NPU's copy engine (registers from MediaTek's npu hpdma.h; behaviour measured on an R4): cluster
 * instance, channel = core. CTRL: 16-byte beats, 4-beat bursts (longer ones set AWMODE_ERR on packet SRAM writes),
 * 7 outstanding (reset value 0 means one DRAM round trip per beat: 15 us for a frame instead of 1). A job is done
 * when START bit 15 (taken) and bit 0 (busy) are both clear; bit 15 alone clears long before the data lands.
 */
#define HP_CLUST	0x09606000u
#define HP_SRC		0x00u
#define HP_DST		0x04u
#define HP_NUM		0x08u
#define HP_CTRL		0x0cu
#define HP_CLRIRQ	0x10u
#define HP_START	0x14u
#define HP_GO		(1u << 15)
#define HP_BUSY		(1u << 0)
#define HP_CTRL_VAL	0x0e000403u
#define HP_WAIT		(100u * MHZ)	/* 100 us; a 96-byte job takes about 0.3 us */

#ifndef MGMT
/*
 * Start a copy of len bytes (a multiple of 16, 16-byte aligned); hp_wait() has to follow before the next one. Not while
 * a job that hp_wait() gave up on may still run: if the channel does not take a start then, the end of the old job
 * passes for the end of this one, and the head that the core works with is a wrong one.
 */
static void hp_start(u32 src, u32 dst, u32 len)
{
	u32 ch = POOL->hp;

	if (POOL->hp_late) {
		if (rd(ch + HP_START) & (HP_GO | HP_BUSY))
			return;		/* hp_wait() says so */
		POOL->hp_late = 0;
	}
	memw();			/* the core's own writes to src land first */
	wr(ch + HP_SRC, src);
	wr(ch + HP_DST, dst);
	wr(ch + HP_NUM, len / 16);
	wr(ch + HP_START, HP_GO);
	memw();
}

/* wait for the copy; 0 done, 1 not done in time or not started (counted) */
static u32 hp_wait(void)
{
	u32 ch = POOL->hp, t0 = ccount();

	if (POOL->hp_late) {
		POOL->hp_err++;
		return 1;
	}
	while (rd(ch + HP_START) & (HP_GO | HP_BUSY))
		if (ccount() - t0 > HP_WAIT) {
			POOL->hp_err++;
			POOL->hp_late = 1;
			return 1;
		}
	wr(ch + HP_CLRIRQ, 1);
	memw();			/* before the reads of the copy */
	return 0;
}

static u32 hp_copy(u32 src, u32 dst, u32 len)
{
	hp_start(src, dst, len);
	return hp_wait();
}
#endif

#ifndef MGMT
/*
 * A chunk the core can read in place: DRAM at its own address, where the map (map.S) has it cached. Not where the
 * core sees the packet SRAM and the cluster L2 instead (0x4e000000 to 0x4e13ffff), and not below 0x40050000.
 */
static inline u32 map_ok(u32 a)
{
	return a >= 0x4e140000u || (a >= 0x40050000u && a <= 0x4e000000u - DCHUNK);
}

/* the vectors, the map and the cache ways on; 0: the core did not take them, and everything is as it was */
static u32 map_start(struct pool *p)
{
	u32 k, n = OUTW[O_RX_EXC + 3];

	for (k = 0; k < 4; k++) {	/* what an exception of an earlier start or another image left there */
		if (n)
			OUTW[O_RX_OLDEXC + k] = OUTW[O_RX_EXC + k];
		OUTW[O_RX_EXC + k] = 0;
	}
	p->vec = vecbase();
	p->memctl = map_rsr(0);
	p->cadis = map_rsr(1);
	set_vecbase(MAP_VEC);
	if (vecbase() != MAP_VEC) {
		set_vecbase(p->vec);
		return 0;
	}
	map_on();
	if (map_rsr(2) != MAP_MPUENB) {
		map_off(p->memctl, p->cadis);
		set_vecbase(p->vec);
		return 0;
	}
	return 1;
}

static void map_stop(struct pool *p)
{
	if (p->map != 1)
		return;
	map_off(p->memctl, p->cadis);
	set_vecbase(p->vec);
	p->map = 0;
}
#endif

/* each core at start: the pool as configured, the chunks checked again; HPDMA set up in DRAM mode */
static void pool_load(u32 core)
{
	struct pool *p = POOL;
	u32 a = CFG->chunk[0], b = CFG->chunk[1];

	p->dram = chunk_ok(a) && chunk_ok(b) && a != b;
	p->ch[0] = p->dram ? a : 0;
	p->ch[1] = p->dram ? b : 0;
	p->nbuf = p->dram ? DNBUF : NBUF;
	p->rxn = p->dram ? RXN : RXN_SRAM;
	p->own0 = p->nbuf / 2;
	p->hp = HP_CLUST + 0x100u * (core & 3);
	p->hp_err = 0;
	p->hp_late = 1;		/* nobody knows what an earlier start left there: the first job looks */
	p->map = 0;
	p->inplace = 0;
	if (p->dram && core < 4) {
		wr(p->hp + HP_CTRL, HP_CTRL_VAL);
		memw();
	}
#ifndef MGMT
	if (p->dram && CFG->inplace) {
		/* the same answer in all four cores; an RX core that then fails to take the map copies as before */
		p->inplace = map_ok(a) && map_ok(b) ? CFG->inplace : 0;
		if (core < 2)
			p->map = p->inplace && map_start(p) ? 1 : 2;
	}
#endif
}

static inline void setb(u32 reg, u32 m) { wr(reg, rd(reg) | m); }
static inline void clrb(u32 reg, u32 m) { wr(reg, rd(reg) & ~m); }

static inline void post_rx(u32 d, u32 buf)
{
	wrp(d, buf);
	wrp(d + 8, 0);
	wrp(d + 12, 0);
	wrp(d + 16, 0);
	wrp(d + 20, 0);
	wrp(d + 24, 0);
	wrp(d + 28, 0);
	memw();
	wrp(d + 4, D_LEN(BUFSZ));	/* the caller's memw() stands before the CPU index */
}

/*
 * The TDMA sets a done flag in RX words 1, 4 and 7. Word 1 says that the frame is there; the second half of the
 * descriptor, with the PSE info that goes back in TX words 4-7, may be written after it. Wait for word 7 as well, 2 us
 * at most. 1: it did not come. With TORN_OFF more of these than frames that had the flag, this is not how the hardware
 * works, and nobody waits until one has it again.
 */
#define TORN_WAIT	(2u * MHZ)
#define TORN_OFF	64u
#define TORN_LATE	(3u * MHZ)	/* from the first look at word 7 to the late one, not less than it was */

static u32 rx_words_late(u32 d)
{
	u32 t0 = ccount(), late = 0;

	while (!late && !(rd(d + 28) & D_DDONE))
		late = ccount() - t0 > TORN_WAIT;
	memw();
	return late;
}

/* --- statistics words (STATS(core), copied to the management core's DTCM by command 0x22) ---------------------- */
/* RX core */
#define S_RX_FRAMES	0
#define S_RX_BYTES	1
#define S_RX_UP		2
#define S_RX_DOWN	3
#define S_RX_BIG	4	/* more than one descriptor, longer than a buffer or no Ethernet header: dropped */
#define S_RX_QFULL	5	/* scheduler input full: dropped */
#define S_RX_NOFREE	6	/* no free buffer: dropped */
#define S_RX_NONIP	7
#define S_RX_LOOPS	8
#define S_RX_PACK	9
#define S_RX_W4UP	10	/* RX words 4-7 of a recent upload frame (every 64th) and word 4 of a download frame */
#define S_RX_W4DN	11
#define S_RX_W7UP	12
#define S_RX_W5UP	13
#define S_RX_W6UP	14
#define S_RX_GIVEN	15	/* buffers handed to the other RX core */
/* scheduler: struct aqm_stats (12 words), then */
#define S_SC_PACEWAIT	12
#define S_SC_TXQFULL	13
#define S_SC_BYPASS	14	/* LAN-to-LAN frames sent on without AQM */
#define S_SC_RATE	15	/* the rate in use, kbit/s */
#define S_SC_MARKOVER	16	/* CE marks above three quarters of the cap (aqm_stats.mark_over) */
#define S_SC_HPERR	17	/* DRAM mode: marks not made, the frame went unmarked: the write-back of the head was not done
				 * in time, or with heads read in place its copy was not, or was not the head expected */
#define S_SC_LOOPS	18
#define S_SC_MOVED	19	/* aqm_stats.moved and .shared: only where frames waited */
#define S_SC_SHARED	20
/* download scheduler: CFG->sta_us, "STA1", then struct sta_stats, and the station that was held last: */
#define S_SC_STA	32
#define S_SC_STATAG	33
#define S_SC_STAST	34
#define S_SC_STAONE	48	/* wcid | port << 16, frames in the chip, the limit, frames in the best window, at once */
/*
 * test, the rings in front of the Wi-Fi ports 8 and 9 since they are looked at: "RING", LAN-to-LAN frames dropped for a
 * full one, looks without a result; then for each of the two the most frames, how many times it was full, for how long
 * (cycles >> 8), and whether it is
 */
#define S_SC_RING	53
/* management */
#define S_TX_SENT	0
#define S_TX_DONE	1
#define S_TX_RINGFULL	2
#define S_TX_LOOPS	3
#define S_TX_DTX	4
#define S_TX_GLO	5
#define S_TX_INTSTA	6
#define S_TX_OQ		7

#ifndef MGMT
/* ============================================ offload cores ===================================================== */

static void wait_go(u32 core, u32 *wl)
{
	while (!rd(C_GO))
		wdt_kick(core, wl);
}

/* RX core c: rings 2c and 2c+1. Its free list (u16, up to 4096 ids) sits in its DTCM where a scheduler keeps its
 * queue state */
/*
 * DRAM mode: the frame's head into HDR(id). rx_core() starts the copy, gives the ring a new buffer meanwhile, and
 * only then waits for it here. With heads read in place (command 0x1f, pool.map) there is no copy: f->base is the
 * frame in DRAM, rx_core() asked for its first line, and the first word read here waits for what is left of that.
 *
 * Check (IPv4 without VLAN tag): the IP total length must fit the frame length from the
 * descriptor; a copy that does not fit is made once more. Counted, never dropped for it. It guards against a copy
 * that runs ahead of the frame's data in DRAM (the TDMA's DDONE in L2 before its data in DRAM), which the write-back
 * of a mark would turn into a broken frame; it has not found one in about 10 M frames. 0: copied.
 */
static inline u32 head_fits(struct frame *f)
{
	u32 w3 = fw(f, 3), w4 = fw(f, 4), tot;		/* classify() needs them too */

	if ((w3 & 0xffff) != 0x0008)		/* EtherType bytes 12-13 not 0x0800 */
		return 1;
	tot = ((w4 & 0xff) << 8) | ((w4 >> 8) & 0xff);
	return tot + 14 == f->len || (f->len <= 60 && tot + 14 < f->len);	/* or padded */
}

static inline u32 head_get(u32 id, struct frame *f, u32 inplace, u32 *stale, u32 *fixed)
{
	if (!inplace && hp_wait())	/* the copy that rx_core() started */
		return 1;
	if (head_fits(f))
		return 0;
	(*stale)++;
	f->have = 0;
	if (inplace)
		dhi(f->base);		/* the line again, as the copy would be made again */
	else if (hp_copy(PKT(id), f->base, HDRLEN))
		return 1;
	if (head_fits(f))
		(*fixed)++;
	return 0;
}

/*
 * Test (command 0x1f 3): what classify() read of a head in place against a copy that the HPDMA makes now, as it
 * made it for every frame before. Compared are the words that classify() kept (f->w) and the line as the cache still
 * holds it: the core has loaded nothing else from DRAM since, so that is what the reads past fw() (classify_v4())
 * saw. Bytes behind the end of the frame are left out. The copy goes to a place of the core's own (DCHK), not to
 * HDR(id), where one that ends late could meet the scheduler's mark. Counted in the core's DTCM (O_RX_CHK); the
 * frame goes on either way.
 */
static __attribute__((noinline)) void head_check(u32 core, u32 id, struct frame *f)
{
	u32 k, bad = 0, c = DCHK + core * 128u;

	if (f->base != PKT(id) || hp_copy(PKT(id), c, HDRLEN))
		return;		/* padded: classified from a copy already */
	for (k = 0; k < PW && 4 * k < f->len; k++) {
		u32 w = rd(c + 4 * k), diff = rdw(f->base + 4 * k) ^ w;

		if (f->have >> k & 1)
			diff |= f->w[k] ^ w;
		if (4 * k + 4 > f->len)		/* what lies behind the frame is not the frame's */
			diff &= (1u << (f->len - 4 * k) * 8) - 1;
		if (diff) {
			OUTW[O_RX_CHK + 2] = id | k << 16;
			OUTW[O_RX_CHK + 3] = diff;
			bad = 1;
		}
	}
	OUTW[O_RX_CHK]++;
	OUTW[O_RX_CHK + 1] += bad;
}

/*
 * Pad a frame that is shorter than its MAC would send, from Wi-Fi or because the PPE took a header off it. The MAC is
 * not trusted to do it: frames of up to 40 bytes got a wrong CRC on the way to the switch and stopped its queue
 * (MediaTek's Ethernet driver pads them in software for that). @f: the head as head_get() left it. 0: done.
 */
static u32 frame_pad(u32 id, struct frame *f, u32 to)
{
	if (POOL->map == 1) {
		/* read in place: the padding is written into a copy, as without the map, and the copy goes back */
		if (hp_copy(PKT(id), HDR(id), HDRLEN))
			return 1;
		f->base = HDR(id);
		f->have = 0;
	}
	pad_head(f, to);
	return POOL->dram ? hp_copy(HDR(id), PKT(id), WBLEN) : 0;
}

#define FREEL		((u16 *)(DTCM + 0x400))
typedef char freel_fits[(0x400 + 2 * DNID <= 0x6800) ? 1 : -1];

/* hand the queue entries written so far to the schedulers; num: the next frame this core waits for (C_RXSEQ) */
static inline void rx_publish(u32 c, const u32 *qh, u32 num)
{
	memw();
	wrp(RXQ_H(c, 0), qh[0]);
	wrp(RXQ_H(c, 1), qh[1]);
	memw();
	wrp(C_RXSEQ(c), num);
}

/* noinline: its 1.1 KiB of stack must not end up in tops_main(), where the schedulers would need them too */
static __attribute__((noinline)) void rx_core(u32 c, u32 *wl)
{
	u32 torn[2] = { 0, 0 };		/* RX words 4-7 that came late, and that did not come */
	u32 miss = 0;			/* of those that did not come, how many more than frames that had them */
	struct pool *pl = POOL;
	u16 *freel = FREEL, rxid[2][RXN];	/* rxid: the id posted in each slot of the two rings */
	u32 st = STATS(c), nf = 0, next[2] = { 0, 0 }, rt[4] = { 0, 0, 0, 0 }, qh[2] = { 0, 0 };
	u32 gh = 0, given = 0;	/* buffers handed to the other RX core */
	u32 base = c ? pl->own0 : 0, end = c ? pl->nbuf : pl->own0, qt[2] = { 0, 0 }, id, k, p, wan = CFG->wan_port;
	u32 frames = 0, bytes = 0, up = 0, down = 0, big = 0, qfull = 0, nofree = 0, nonip = 0, loops = 0, pack = 0;
	u32 w4s[2] = { 0, 0 }, w7s[2] = { 0, 0 }, w5u = 0, w6u = 0, w2u = 0, w3u = 0, hperr = 0, stale = 0, stalefix = 0;
	u32 seq[2], turn, late = 0, t_late = 0;		/* number of the next frame in each ring, and whose turn it is */
	u32 shrt = 0, ordered = 1;	/* what C_ORDER was in the round before */
	u32 rxn = pl->rxn, map = pl->map == 1 ? pl->inplace : 0;

	/* the management core posted ids base + k * rxn + i in ring 2c + k (start()) */
	for (k = 0; k < 2; k++)
		for (id = 0; id < rxn; id++)
			rxid[k][id] = base + k * rxn + id;
	for (k = 0; k < 2; k++) {
		next[k] = rd(C_RXSLOT(2 * c + k));
		seq[k] = (2 * c + k - rd(C_RXFIRST)) % NRX;
	}
	turn = seq[1] < seq[0];
	for (id = base + 2 * rxn; id < end; id++)
		freel[nf++] = id;
	wr(C_FREE(c), nf);
	for (k = 0; k <= S_RX_TORN + 1; k++)
		wr(st + 4 * k, 0);
	wr(st + 4 * S_RX_TAG, 0x4e524f54);
	OUTW[O_RX_MAP] = pl->map;
	for (k = 0; k < 4; k++)
		OUTW[O_RX_CHK + k] = 0;
	wr(st + 4 * S_RX_SHORT, 0);
	while (rd(C_STOP) < 1) {
		loops++;
		wdt_kick(c, wl);
		/* buffers back from TX (mgmt), from drops (schedulers) and from the other RX core */
		for (p = 0; p < 4; p++) {
			u32 h = rd(RET_H(c, p));

			if (rt[p] == h)
				continue;
			memw();
			while (rt[p] != h) {
				u32 r = rdp(RETE(c, p, rt[p]));

				if (r < pl->nbuf + NINJ && nf < DNID)
					freel[nf++] = r;
				rt[p]++;
			}
			wr(RET_T(c, p), rt[p]);
		}
		{
			u32 order = rd(C_ORDER), info = CFG->info_ports, n, took[2] = { 0, 0 };

			if (order != ordered) {
				if (order) {	/* it came back: go on with the older of the two frames */
					turn = (s32)(seq[1] - seq[0]) < 0;
					if (seq[turn ^ 1] - seq[turn] > 2 * rxn) {	/* see turn_check() */
						wr(C_ORDER, 0);
						order = 0;
					}
				}
				ordered = order;
			}
			for (n = 0; n < 16; n++) {
				u32 d, w1, w2, w3, w4 = 0, w7, len, least, dest, dir, e, byp, own, look, t7 = 0, never = 0;
				struct frame f;
				struct meta m;

				k = turn;
				d = RXRING(2 * c + k) + next[k] * 32;
				w1 = rd(d + 4);
				if (!(w1 & D_DDONE)) {
					k ^= 1;
					d = RXRING(2 * c + k) + next[k] * 32;
					w1 = rd(d + 4);
					if (!(w1 & D_DDONE)) {
						late = 0;
						break;
					}
					if (order) {	/* the ring after it has its frame: this one comes any moment */
						if (!late) {
							late = 1;
							t_late = ccount();
						} else if (ccount() - t_late > TURN_WAIT) {
							wr(C_ORDER, 0);
						}
						break;
					}
				}
				late = 0;
				memw();
				w7 = rdp(d + 28);
				if (w7 & D_DDONE) {
					if (miss)
						miss--;
				} else {
					t7 = ccount();		/* TORN_LATE counts from here, with the wait below in it */
					if (miss < TORN_OFF) {
						never = rx_words_late(d);
						torn[never]++;
						if (never)
							miss++;
						else if (miss)
							miss--;
						w7 = rdp(d + 28);
					}
				}
				len = D_GETLEN(w1);
				w2 = rdp(d + 8);
				w3 = rdp(d + 12);
				id = rxid[k][next[k]];	/* its buffer is PKT(id), as posted */
				dest = (w2 >> 8) & 0xf;
				/*
				 * direction: to the WAN port = upload; from it (RX w4 19:16 = ingress PSE port,
				 * measured: 2 for WAN downloads, 15 for LAN uploads on an R4 Pro) = download;
				 * anything else (LAN to LAN) goes through unpaced, without AQM (download core)
				 */
				dir = dest == wan ? 0 : 1;
				f.base = HDR(id);
				f.len = len;
				f.have = 0;
				least = dest == 1 ? 64 : 60;	/* GDM1: with the tag of 4 bytes the switch takes out */
				/* word 4 only where it is used: not for a frame to the WAN that takes no info back */
				own = info & (1u << dest);
				look = !((dir ? down : up) & 63);	/* for the host, not for every frame */
				if (dest != wan || own || look)
					w4 = rdp(d + 16);
				if (!(w1 & D_LS0) || len > BUFSZ || len < 14) {
					big++;
					post_rx(d, PKT(id));		/* the same buffer again: frame dropped */
				} else if (qh[dir] - qt[dir] >= QN - 1 && (qt[dir] = rd(RXQ_T(c, dir)),
						qh[dir] - qt[dir] >= QN - 1)) {
					qfull++;
					post_rx(d, PKT(id));
				} else if (!nf) {
					nofree++;
					post_rx(d, PKT(id));
				} else {
					u32 nid = freel[--nf], w5 = 0, w6 = 0;

					/*
					 * DRAM mode: the copy of the head runs while the slot gets its next buffer, and
					 * head_get() waits for what is left of it. SRAM mode: no copy to wait for,
					 * and the slot gets its buffer behind classify(), see there
					 */
					if (map) {
						/*
						 * No copy: the head (HDRLEN) lies in the first line of the buffer, and
						 * the cache fetches it while the slot gets its next buffer. What the
						 * cache still holds of that line is the frame that was there before
						 */
						f.base = PKT(id);
						dhi(f.base);
						dpfr(f.base);
					} else if (pl->dram) {
						hp_start(PKT(id), f.base, HDRLEN);
					}
					/*
					 * no done flag (rx_words_late() gave up, or nobody waits any more): words 4
					 * to 7 may still be on their way. The slot keeps them about as long as it did
					 * when post_rx() came behind classify(): for the frame's info, and so that a
					 * late word does not fall into the slot's next turn. They are taken in their
					 * order, and the way of the frame goes by the word 4 that its info gets.
					 */
					if (!(w7 & D_DDONE)) {
						while (ccount() - t7 < TORN_LATE)
							;
						w7 = rdp(d + 28);
						memw();
						if (w7 & D_DDONE) {	/* it came after all: late, but no miss */
							torn[1] -= never;
							torn[0] += never;
							if (miss)
								miss--;
						}
						if (dest != wan || own || look)
							w4 = rdp(d + 16);
					}
					byp = dest != wan && ((w4 >> 16) & 0xf) != wan;
					if (own || look) {		/* post_rx() clears them */
						w5 = rdp(d + 20);
						w6 = rdp(d + 24);
						if (!(w7 & D_DDONE))
							w7 = rdp(d + 28);
					}
					if (own) {
						wrp(RXINFO(id), w2);
						wrp(RXINFO(id) + 4, w4);
						wrp(RXINFO(id) + 8, w5);
						wrp(RXINFO(id) + 12, w6);
						wrp(RXINFO(id) + 16, w7);
					}
					rxid[k][next[k]] = nid;
					if (pl->dram)
						post_rx(d, PKT(nid));
					if (pl->dram && head_get(id, &f, map, &stale, &stalefix)) {
						hperr++;		/* the head did not arrive: frame dropped */
						freel[nf++] = id;
					} else if (len < least && frame_pad(id, &f, least)) {
						hperr++;
						freel[nf++] = id;
					} else {
						/*
						 * the device the kernel stamped into the entry (tops_entry, 2-63), in
						 * RX w2 5:0: proven by recomputing the kernel's hash for 4 addresses
						 * seen there
						 */
						u32 te = w2 & 0x3f;

						classify(&f, dir == 0, te >= 2 ? te : 0, w3 >> 16, &m);
						if (map & 2)
							head_check(c, id, &f);
						if (len < least) {
							shrt++;
							len = least;
						}
						if (!m.ip)
							nonip++;
						if (m.flags & PF_PACK)
							pack++;
						e = RXQ(c, dir) + (qh[dir] % QN) * 16;
						wrp(e, id | (len << 16));
						wrp(e + 4, m.flow | ((u32)m.host << 8) | ((u32)m.sig << 16));
						/* the IP header's offset (14, 18 or 22) in flags 7:6, for CE marks */
						wrp(e + 8, m.flags | (m.l3 ? ((m.l3 - 14u) / 4) << 6 : 0) |
							   (dest << 8) | (((w3 >> 8) & 0xf) << 12) |
							   (byp ? E_BYP : 0) | (seq[k] << E_SEQ));
						if (m.flags & PF_PACK)
							wrp(e + 12, m.ack);
						qh[dir]++;
						if (look) {
							if (own) {
								wrp(st + 4 * S_RX_INFO, w2);
								wrp(st + 4 * (S_RX_INFO + 1), w4);
								wrp(st + 4 * (S_RX_INFO + 2), w5);
								wrp(st + 4 * (S_RX_INFO + 3), w6);
								wrp(st + 4 * (S_RX_INFO + 4), w7);
							}
							w4s[dir] = w4;
							w7s[dir] = w7;
							if (!dir) {
								w5u = w5;
								w6u = w6;
								w2u = w2;
								w3u = w3;
							}
						}
						if (dir)
							down++;
						else
							up++;
						frames++;
						bytes += len;
					}
					/*
					 * SRAM mode: only now. Measured: posted in front of classify(), a 1514-byte
					 * frame costs about 100 cycles more
					 */
					if (!pl->dram)
						post_rx(RXRING(2 * c + k) + next[k] * 32, PKT(rxid[k][next[k]]));
				}
				next[k] = (next[k] + 1) & (rxn - 1);
				seq[k] += NRX;
				took[k] = 1;
				/* with the order the older of the two frames: one ring may still be behind after a fault */
				turn = order ? (s32)(seq[1] - seq[0]) < 0 : k ^ 1;
				/*
				 * not only at the end of the round: the scheduler holds the other core's frames back until
				 * this core is past them, and with whole rounds the two cores end up working in turns
				 */
				if (n & 1)
					rx_publish(c, qh, seq[turn]);
			}
			for (k = 0; k < 2; k++)
				if (took[k]) {
					memw();
					wr(RX_CRX(2 * c + k), (next[k] - 1) & (rxn - 1));
				}
		}
		/*
		 * one pool: when the other RX core runs short (its rings get the traffic), hand over everything above
		 * 32 spares (at most 128 at a time). Measured: keeping half left the busy core without buffers
		 * (RX "nofree" drops) before the schedulers' cap was reached
		 */
		{
			u32 of = rd(C_FREE(c ^ 1)), n2;

			if (of < 32 && nf > 64) {
				n2 = nf - 32;
				if (n2 > 128)
					n2 = 128;
				while (n2--) {
					wr(RETE(c ^ 1, 3, gh), freel[--nf]);
					gh++;
					given++;
				}
				memw();
				wr(RET_H(c ^ 1, 3), gh);
			}
		}
		rx_publish(c, qh, seq[turn]);
		wr(C_FREE(c), nf);
		if (!(loops & 1023)) {
			wr(st + 4 * S_RX_FRAMES, frames);
			wr(st + 4 * S_RX_BYTES, bytes);
			wr(st + 4 * S_RX_UP, up);
			wr(st + 4 * S_RX_DOWN, down);
			wr(st + 4 * S_RX_BIG, big);
			wr(st + 4 * S_RX_QFULL, qfull);
			wr(st + 4 * S_RX_NOFREE, nofree);
			wr(st + 4 * S_RX_NONIP, nonip);
			wr(st + 4 * S_RX_LOOPS, loops);
			wr(st + 4 * S_RX_PACK, pack);
			wr(st + 4 * S_RX_W4UP, w4s[0]);
			wr(st + 4 * S_RX_W4DN, w4s[1]);
			wr(st + 4 * S_RX_W7UP, w7s[0]);
			wr(st + 4 * S_RX_W5UP, w5u);
			wr(st + 4 * S_RX_GIVEN, given);
			wr(st + 4 * S_RX_W6UP, w6u);
			wr(st + 4 * S_RX_W2UP, w2u);
			wr(st + 4 * S_RX_W3UP, w3u);
			wr(st + 4 * S_RX_HPERR, hperr);
			wr(st + 4 * S_RX_STALE, stale);
			wr(st + 4 * S_RX_STALEFIX, stalefix);
			wr(st + 4 * S_RX_TORN, torn[0]);
			wr(st + 4 * (S_RX_TORN + 1), torn[1]);
			wr(st + 4 * S_RX_SHORT, shrt);
		}
	}
	wr(st + 4 * S_RX_FRAMES, frames);
	wr(st + 4 * S_RX_BYTES, bytes);
	wr(st + 4 * S_RX_UP, up);
	wr(st + 4 * S_RX_DOWN, down);
	wr(st + 4 * S_RX_BIG, big);
	wr(st + 4 * S_RX_QFULL, qfull);
	wr(st + 4 * S_RX_NOFREE, nofree);
	wr(st + 4 * S_RX_NONIP, nonip);
	wr(st + 4 * S_RX_LOOPS, loops);
	wr(st + 4 * S_RX_PACK, pack);
	wr(st + 4 * S_RX_W4UP, w4s[0]);
	wr(st + 4 * S_RX_W4DN, w4s[1]);
	wr(st + 4 * S_RX_W7UP, w7s[0]);
	wr(st + 4 * S_RX_W5UP, w5u);
	wr(st + 4 * S_RX_GIVEN, given);
	wr(st + 4 * S_RX_W6UP, w6u);
	wr(st + 4 * S_RX_W2UP, w2u);
	wr(st + 4 * S_RX_W3UP, w3u);
	wr(st + 4 * S_RX_HPERR, hperr);
	wr(st + 4 * S_RX_STALE, stale);
	wr(st + 4 * S_RX_STALEFIX, stalefix);
	wr(st + 4 * S_RX_TORN, torn[0]);
	wr(st + 4 * (S_RX_TORN + 1), torn[1]);
	wr(st + 4 * S_RX_SHORT, shrt);
	/*
	 * Stopped: report it, then keep the rings moving until the management core has turned the TDMA off (C_GO 0),
	 * so that a frame that still arrives is dropped and its buffer posted again. A frame that came after the stop
	 * would otherwise find no free descriptor and keep the TDMA RX busy for good, through module reloads too (seen
	 * on an R4 in a closed loop, where the schedulers' flush sends the test frames to port 10 again; only a reboot
	 * cleared it).
	 */
	wr(C_READY(c), 2);
	memw();
	frames = 0;
	while (rd(C_GO)) {
		wdt_kick(c, wl);
		for (k = 0; k < 2; k++) {
			u32 ring = 2 * c + k, n = 0, last = 0;

			for (;;) {
				u32 d = RXRING(ring) + next[k] * 32;

				if (!(rd(d + 4) & D_DDONE))
					break;
				post_rx(d, rd(d));
				last = next[k];
				next[k] = (next[k] + 1) & (rxn - 1);
				n++;
			}
			if (n) {
				memw();
				wr(RX_CRX(ring), last);
				frames += n;
			}
		}
	}
	wr(st + 4 * S_RX_LATE, frames);
}

/* scheduler drops: the buffer goes back to its RX core */
struct sctx {
	u32 p;			/* producer index in RETQ: 1 up, 2 down */
	u32 rh[2];
};

static void on_drop(void *ctx, u32 id, u32 reason)
{
	struct sctx *s = ctx;
	u32 o = ret_to();

	(void)reason;
	wr(RETE(o, s->p, s->rh[o]), id);
	s->rh[o]++;
	memw();
	wr(RET_H(o, s->p), s->rh[o]);
}

/* which RX core got the older frame, from word 2 of their entries (15-bit numbers in the top bits, they wrap) */
static inline u32 came_first(u32 a, u32 b)
{
	return (s32)((b >> E_SEQ << E_SEQ) - (a >> E_SEQ << E_SEQ)) < 0;
}

/*
 * The queue holds at most the pool (cap frames), which with pacing is cap * 1538 * 8 bits / rate of time. CoDel's
 * target and the L4S step are kept at a quarter of that, because otherwise the buffer limit drops first and CoDel
 * never acts (measured on an R4 Pro: 6.7 % overflow drops, 0 CoDel drops)
 */
static void sched_target(struct aqm_cfg *ac, u32 rate)
{
	u32 tgt = CFG->target_us, l4s = CFG->l4s_us, mbps = rate / 1000;

	if (mbps) {
		u32 buf_us = (CFG->cap * 12304u) / mbps;

		if (tgt > buf_us / 4)
			tgt = buf_us / 4;
		if (l4s > buf_us / 4)
			l4s = buf_us / 4;
	}
	ac->target = tgt * MHZ;
	ac->l4s_step = l4s * MHZ;
}

/* frames of the pool that direction d must leave to the other one; 0: only the 64 of aqm_room() */
static u32 sched_others(u32 d)
{
	if (CFG->feat & F_SHARE_POOL)
		return 0;
	return aqm_promise(CFG->cap, d ? CFG->rate_up : CFG->rate_down, d ? CFG->rate_down : CFG->rate_up);
}

/* the station of a frame in the chip's numbers (MTK_FOE_WINFO_WCID_V3 in RX word 6), 0: none with a limit */
static u32 frame_sta(u32 id, u32 port)
{
	return sta_get(STAQ, rdp(RXINFO(id) + 12) & 0xffff, port - 8);
}

#define STA_PORTS	(3u << 8)		/* WDMA0 and 1; WDMA2 (port 13) has no Wi-Fi behind it on the R4 Pro */
#define STA_EVERY	(500u * MHZ)

static void sta_stats(u32 st, u32 *last)
{
	struct stas *l = STAQ;
	u32 k;

	wr(st + 4 * S_SC_STA, CFG->sta_us);
	wr(st + 4 * S_SC_STATAG, 0x31415453);
	for (k = 0; k < sizeof(l->st) / 4; k++)
		wr(st + 4 * (S_SC_STAST + k), ((u32 *)&l->st)[k]);
	for (k = 1; k < STA_N; k++)
		if (l->hold >> k & 1)
			*last = k;
	if (*last) {
		struct sta *s = &l->s[*last];

		wr(st + 4 * S_SC_STAONE, s->wcid | (u32)s->port << 16);
		wr(st + 4 * (S_SC_STAONE + 1), s->est);
		wr(st + 4 * (S_SC_STAONE + 2), s->lim);
		wr(st + 4 * (S_SC_STAONE + 3), s->peak[0] > s->peak[1] ? s->peak[0] : s->peak[1]);
		wr(st + 4 * (S_SC_STAONE + 4), s->burst[0] > s->burst[1] ? s->burst[0] : s->burst[1]);
	}
}

/*
 * Test: a frame that does not go through QDMA waits in the TX ring of the TDMA for its port. That ring also has the
 * uploads and the downloads to all other ports, so a Wi-Fi port that takes nothing for a while stops them all (17 ms
 * measured). Before it does, the ring of its WDMA fills: look at it, and hold the stations at that port back
 * meanwhile. Then a port has at most RING_FULL frames in its ring, 254 in that of the TDMA, RING_ROOM in the TX queue
 * and twice that until the next look at it: 894, and the ring takes 1023.
 */
#define RING_EVERY	(20u * MHZ)	/* one port at a time, so each every 40 us */
#define RING_ROOM	192u
#define WDMA_RX(k)	(NETSYS + 0x4900u + 0x400u * (k))	/* RX ring 0: base, size, CRX, DRX */

struct looks {
	u32 set;		/* CFG->direct, 0 without a Wi-Fi port */
	u32 t, port;		/* the last look */
	u32 room;		/* so many frames may be in the TX queue, and go there from one look to the next */
	u32 sent;		/* since the last look */
	u32 skipped, dropped;	/* S_SC_RING */
};

/* no more frames before the next look */
static inline u32 ring_wait(const struct looks *r)
{
	return r->room == RING_ROOM && r->sent >= RING_ROOM;
}

static void ring_look(struct looks *r, u32 now)
{
	u32 set = CFG->direct, w, crx, drx, i;

	r->t = now;
	if (!(set & STA_PORTS))
		set = 0;
	if (set != r->set) {
		r->set = set;
		sta_rings(STAQ, set, set & DIR_COUNT);
		if (set)		/* else the counters stay for the host */
			r->skipped = r->dropped = 0;
	}
	r->room = QN - 1;
	r->sent = 0;
	if (!set)
		return;
	if (!(set & DIR_COUNT))
		r->room = RING_ROOM;
	r->port ^= 1;
	w = WDMA_RX(r->port);
	if ((rd(w + 4) & 0xfff) != RING_N) {		/* not in use: empty */
		sta_ring(STAQ, r->port, 0, 1, now);
	} else {
		/* both indices of the same moment, or an empty ring could look full */
		for (i = 0; i < 2; i++) {
			crx = rd(w + 8);
			drx = rd(w + 12);
			if (rd(w + 8) == crx) {
				sta_ring(STAQ, r->port, crx, drx, now);
				break;
			}
		}
		r->skipped += i == 2;
	}
}

static void ring_stats(u32 st, const struct looks *r)
{
	u32 k;

	wr(st + 4 * S_SC_RING, 0x474e4952);
	wr(st + 4 * (S_SC_RING + 1), r->dropped);
	wr(st + 4 * (S_SC_RING + 2), r->skipped);
	for (k = 0; k < 2; k++) {
		wr(st + 4 * (S_SC_RING + 3 + 4 * k), STAQ->ring[k].max);
		wr(st + 4 * (S_SC_RING + 4 + 4 * k), STAQ->ring[k].times);
		wr(st + 4 * (S_SC_RING + 5 + 4 * k), STAQ->ring[k].time);
		wr(st + 4 * (S_SC_RING + 6 + 4 * k), STAQ->ring[k].full);
	}
}

/* scheduler core: d = 0 upload, 1 download */
static void sched_core(u32 core, u32 d, u32 *wl)
{
	struct aqm *q = QSTATE;
	struct aqm_cfg *ac = ACFG;
	struct sctx sc;
	u32 st = STATS(core), rt[2] = { 0, 0 }, th = 0, tt = 0, c, k, loops = 0, pacewait = 0, txqfull = 0, byp = 0;
	u32 hperr = 0, nxt[2], upto[2], h[2], order, got, waits = 0, t_wait = 0;
	u32 rate = d ? CFG->rate_down : CFG->rate_up, oh = CFG->overhead, epoch = rd(C_EPOCH);
	u32 done = d && POOL->dram && page_ok(CFG->done) ? CFG->done : 0, t_sta = 0, last_sta = 0;
	u32 others = sched_others(d);
	struct looks look = { .room = QN - 1 };
	struct pacer pc;
	u8 qids[16];

	for (k = 0; k < 16; k++)		/* these change only while the cores are stopped */
		qids[k] = CFG->qid[k];
	sched_target(ac, rate);
	ac->interval = CFG->interval_us * MHZ;
	ac->feat = CFG->feat;
	if (!d && (CFG->feat & F_DROP_UP))	/* upload marks never reach the sender: drop instead (aqm.h) */
		ac->feat = (ac->feat & ~(F_ECN | F_L4S)) | F_OVLD_DROP;
	ac->cap = CFG->cap;
	ac->mtu = 1514;
	ac->quantum = 1514;
	aqm_cfg_law(ac);
	sc.p = 1 + d;
	sc.rh[0] = sc.rh[1] = 0;
	aqm_init(q, ac, CFG->feat & (d ? F_ACKF_DOWN : F_ACKF_UP), on_drop, &sc);
	if (POOL->dram)		/* 4096 records do not fit in the DTCM: in the packet SRAM, shared by both schedulers */
		aqm_pool(q, (void *)DREC, 4, DNID);
	for (k = 0; k <= S_SC_SHARED; k++)
		wr(st + 4 * k, 0);
	wr(st + 4 * S_SC_RATE, rate);
	pacer_init(&pc, rate, ccount());
	if (done) {
		for (k = 0; k < S_SC_RING + 11 - S_SC_STA; k++)
			wr(st + 4 * (S_SC_STA + k), 0);
		sta_init(STAQ, MHZ, CFG->sta_us, ccount());
	}
	wr(C_BACKLOG(d), 0);
	while (rd(C_STOP) < 2) {
		u32 now = ccount(), sent = 0, ob = rd(C_BACKLOG(d ^ 1));

		loops++;
		wdt_kick(core, wl);
		aqm_tick(q, now);
		ac->cap = aqm_room(CFG->cap, ob, others);
		if (done && now - t_sta > STA_EVERY) {
			struct stas *l = STAQ;

			t_sta = now;
			sta_target(l, CFG->sta_us);	/* may change while it runs */
			sta_look(l, hp_copy(done, DDONE, (4 * (STA_PAGE_CNT + l->top) + 63) & ~63u) ? 0 :
				 (const u32 *)DDONE, now);
			if (aqm_hold_due(q, l->hold | l->full))
				aqm_hold(q, l->hold | l->full);
		}
		if (done && now - look.t > RING_EVERY) {
			u32 full = STAQ->full;

			ring_look(&look, now);
			if (full != STAQ->full)
				aqm_hold(q, STAQ->hold | STAQ->full);
		}
		/* what waits for a station must leave room for the uploads */
		if (done && now - STAQ->t_held < STA_BLIND * MHZ && ac->cap > CFG->cap / 2)
			ac->cap = CFG->cap / 2;
		/*
		 * frames from both RX cores, in the order in which they came (C_ORDER). nxt: word 2 of each queue's next
		 * entry; for an empty queue the number that core has got to, read before the queue heads
		 */
		nxt[0] = rd(C_RXSEQ(0)) << E_SEQ;
		nxt[1] = rd(C_RXSEQ(1)) << E_SEQ;
		h[0] = rd(RXQ_H(0, d));
		h[1] = rd(RXQ_H(1, d));
		order = rd(C_ORDER);
		memw();
		for (c = 0; c < 2; c++) {
			upto[c] = nxt[c];
			if (rt[c] != h[c])
				nxt[c] = rdp(RXQ(c, d) + (rt[c] % QN) * 16 + 8);
		}
		for (got = 0;; got++) {
			u32 e, w0, w1, w2, id, tx, qid, fi = 0, room = QN - 1;
			struct aqm_pkt p;

			c = order ? came_first(nxt[0], nxt[1]) : rt[0] == h[0];
			if (rt[c] == h[c])	/* nothing left, or the core with the next frame is not done with it */
				break;
			e = RXQ(c, d) + (rt[c] % QN) * 16;
			w0 = rdp(e);
			w1 = rdp(e + 4);
			w2 = nxt[c];
			if (w2 & PF_PACK)
				p.ack = rdp(e + 12);
			rt[c]++;
			nxt[c] = rt[c] != h[c] ? rdp(RXQ(c, d) + (rt[c] % QN) * 16 + 8) : upto[c];
			id = w0 & 0xffff;
			if (id >= q->npkt)	/* not one of ours: never touch a record for it */
				continue;
			tx = (w2 >> 8) & 0xff;		/* final port, the entry's QID */
			qid = qids[tx & 0xf];
			if (qid != 0xff)
				tx = (tx & 0xf) | (qid & 0xf) << 4;
			if (!(w2 & E_BYP))
				fi = aqm_flow(q, w1 & 0xff, w1 >> 16);
			if (done && STA_PORTS >> (tx & 0xf) & 1) {
				u32 s = frame_sta(id, tx & 0xf);

				if (w2 & E_BYP) {
					if (STAQ->full >> s & 1 || ring_wait(&look)) {
						on_drop(&sc, id, DR_OVER);
						look.dropped++;
						continue;
					}
					room = look.room;
					look.sent++;
					if (s)		/* never held, but it is in the chip */
						sta_sent(STAQ, s, now);
				} else {
					aqm_station(q, fi, s);
				}
			} else if (!(w2 & E_BYP)) {
				aqm_station(q, fi, 0);
			}
			if (w2 & E_BYP) {
				/* LAN to LAN: straight to TX, no queue management, no pacing */
				if (th - tt >= room)
					tt = rd(TXQ_T(d));
				if (th - tt >= room) {
					on_drop(&sc, id, DR_OVER);
					txqfull++;
				} else {
					u32 e2 = TXQ(d) + (th % QN) * 8;

					wr(e2, w0);
					wr(e2 + 4, tx);
					th++;
					memw();
					wr(TXQ_H(d), th);
					byp++;
				}
				continue;
			}
			p.w0 = w0;
			p.w3 = w1 >> 16 | (w2 & 0xff) << 16 | tx << 24;
			aqm_enqueue(q, id, &p, fi, (w1 >> 8) & 0xff, now);
		}
		wr(RXQ_T(0, d), rt[0]);
		wr(RXQ_T(1, d), rt[1]);
		if (got || rt[c ^ 1] == h[c ^ 1]) {
			waits = 0;
		} else if (!waits) {
			waits = 1;
			t_wait = now;
		} else if (now - t_wait > TURN_WAIT) {	/* the other core waits for a frame that never came */
			wr(C_ORDER, 0);
		}
		pacer_tick(&pc, now);
		while (q->st.backlog && !ring_wait(&look) && pacer_may_send(&pc)) {
			u32 id, e;

			if (th - tt >= look.room) {
				tt = rd(TXQ_T(d));
				if (th - tt >= look.room) {
					txqfull++;
					break;
				}
			}
			id = aqm_dequeue(q, now);
			if (id == AQM_NONE)
				break;
			if (q->cur.flags & PF_MARK) {
				/*
				 * on the head copy in DRAM mode, which then goes back over the frame's head. With
				 * heads read in place the copy is made here first, of what goes back. Without it,
				 * or if it is not the head the mark was decided for (EtherType, IP version and
				 * ECT at the place the RX core found them), the frame goes unmarked and is counted
				 */
				u32 l3 = 14 + 4 * (q->cur.flags >> 6), v6 = q->cur.flags & PF_V6;

				if (POOL->inplace && (hp_copy(PKT(id), HDR(id), WBLEN) || !ce_fits(HDR(id), l3, v6))) {
					hperr++;
				} else {
					set_ce(HDR(id), l3, v6);
					if (POOL->dram && hp_copy(HDR(id), PKT(id), WBLEN))
						hperr++;
				}
			}
			e = TXQ(d) + (th % QN) * 8;
			wrp(e, id | ((u32)q->cur.len << 16));
			wrp(e + 4, q->cur.tx);
			if (done && STA_PORTS >> (q->cur.tx & 0xf) & 1) {
				u32 s = frame_sta(id, q->cur.tx & 0xf);

				if (s) {
					sta_sent(STAQ, s, now);
					q->hold = STAQ->hold | STAQ->full;
				}
			}
			th++;
			sent++;
			look.sent++;
			pacer_sent(&pc, q->cur.len + oh);
		}
		if (q->st.backlog && !pacer_may_send(&pc))
			pacewait++;
		if (sent) {
			memw();
			wr(TXQ_H(d), th);
		}
		wr(C_BACKLOG(d), q->st.backlog);
		if (!(loops & 1023)) {
			u32 *s = (u32 *)&q->st, ep = rd(C_EPOCH), r = d ? CFG->rate_down : CFG->rate_up;

			if (r != rate) {	/* commands 0x11 and 0x12 while running */
				rate = r;
				pacer_rate(&pc, rate);
				sched_target(ac, rate);
			}
			others = sched_others(d);
			for (k = 0; k < 12; k++)
				wr(st + 4 * k, s[k]);
			wr(st + 4 * S_SC_PACEWAIT, pacewait);
			wr(st + 4 * S_SC_TXQFULL, txqfull);
			wr(st + 4 * S_SC_BYPASS, byp);
			wr(st + 4 * S_SC_RATE, rate);
			wr(st + 4 * S_SC_MARKOVER, q->st.mark_over);
			wr(st + 4 * S_SC_MOVED, q->st.moved);
			wr(st + 4 * S_SC_SHARED, q->st.shared);
			wr(st + 4 * S_SC_HPERR, hperr);
			wr(st + 4 * S_SC_LOOPS, loops);
			if (done) {
				sta_stats(st, &last_sta);
				ring_stats(st, &look);
			}
			if (ep != epoch) {
				epoch = ep;
				q->st.sojourn_max = 0;
				q->st.sojourn_sum = 0;
			}
		}
	}
	/*
	 * stop: everything still queued goes out unpaced, then the management core sends it, for as long as it does. Not
	 * what waits for a station that has enough: the chip would hold it, and the next start knows nothing of it
	 */
	while (rd(C_STOP) == 2) {
		u32 id, e;

		wdt_kick(core, wl);
		if (done && ccount() - look.t > RING_EVERY)
			ring_look(&look, ccount());
		if (ring_wait(&look))
			continue;
		if (th - tt >= look.room) {
			tt = rd(TXQ_T(d));
			if (th - tt >= look.room)
				continue;
		}
		id = aqm_flush_one(q);
		if (id == AQM_NONE)
			break;
		if (done && STA_PORTS >> (q->cur.tx & 0xf) & 1) {
			u32 s = frame_sta(id, q->cur.tx & 0xf);

			if ((STAQ->hold | STAQ->full) >> s & 1) {
				on_drop(&sc, id, DR_OVER);
				continue;
			}
			if (s)
				sta_sent(STAQ, s, ccount());
		}
		e = TXQ(d) + (th % QN) * 8;
		wr(e, id | ((u32)q->cur.len << 16));
		wr(e + 4, q->cur.tx);
		th++;
		look.sent++;
		memw();
		wr(TXQ_H(d), th);
	}
	{
		u32 *s = (u32 *)&q->st;

		for (k = 0; k < 12; k++)
			wr(st + 4 * k, s[k]);
		wr(st + 4 * S_SC_PACEWAIT, pacewait);
		wr(st + 4 * S_SC_TXQFULL, txqfull);
		wr(st + 4 * S_SC_BYPASS, byp);
		wr(st + 4 * S_SC_RATE, rate);
		wr(st + 4 * S_SC_MARKOVER, q->st.mark_over);
		wr(st + 4 * S_SC_MOVED, q->st.moved);
		wr(st + 4 * S_SC_SHARED, q->st.shared);
		wr(st + 4 * S_SC_HPERR, hperr);
		if (done) {
			sta_stats(st, &last_sta);
			ring_stats(st, &look);
		}
	}
}

void tops_main(void)
{
	u32 core = prid() & 3, wl = ccount();

	wr(WDT_RESTART(core), WDT_KEY);
	OUTW[0] = 0x4d514154;	/* "TAQM" */
	OUTW[1] = prid();
	OUTW[2] = sizeof(struct aqm);
	to_host(core, 1, prid());	/* INIT_DONE */
	for (;;) {
		wait_go(core, &wl);
		pool_load(core);
		/*
		 * Running only now: pool_load() may turn the memory map on. A core that takes an exception there
		 * never reports, the start fails with 0x200, and the host is not told that the program is live.
		 */
		wr(C_READY(core), 1);
		memw();
		if (core < 2) {
			rx_core(core, &wl);
			map_stop(POOL);
		} else {
			sched_core(core, core - 2, &wl);
		}
		wr(C_READY(core), 2);
		memw();
		while (rd(C_GO))
			wdt_kick(core, &wl);
	}
}

#else
/* ============================================ management core =================================================== */

static u32 wait_clear(u32 reg, u32 mask, u32 max_us)
{
	u32 t0 = ccount();

	while (rd(reg) & mask)
		if (ccount() - t0 > max_us * MHZ)
			return 1;
	return 0;
}

static u32 tdma_stop(void)
{
	u32 err = 0;

	clrb(PREF_TX, PREF_EN);
	clrb(PREF_RX, PREF_EN);
	memw();
	err |= wait_clear(PREF_TX, PREF_BUSY, 10000);
	err |= wait_clear(PREF_RX, PREF_BUSY, 10000) << 1;
	err |= wait_clear(GLO_CFG, GLO_RX_BUSY, 10000) << 2;
	clrb(GLO_CFG, GLO_RX_EN);
	memw();
	err |= wait_clear(GLO_CFG, GLO_TX_BUSY, 10000) << 3;
	clrb(GLO_CFG, GLO_TX_EN);
	clrb(WRBK_TX, WRBK_EN);
	clrb(WRBK_RX, WRBK_EN);
	memw();
	err |= wait_clear(WRBK_TX, WRBK_BUSY, 10000) << 4;
	err |= wait_clear(WRBK_RX, WRBK_BUSY, 10000) << 5;
	clrb(GLO_CFG, 1u << 24);	/* LB_MODE */
	clrb(TDMA_RX_CFG, 1u << 6);	/* back to the reset value: a program that serves ring 0 alone may come next */
	memw();
	return err;
}

static void tdma_reset(void)
{
	u32 x;

	setb(PREF_TX_FIFO, 1);
	setb(PREF_RX_FIFO0, 1 | (1u << 16));
	setb(PREF_RX_FIFO1, 1 | (1u << 16));
	memw();
	clrb(PREF_TX_FIFO, 1);
	clrb(PREF_RX_FIFO0, 1 | (1u << 16));
	clrb(PREF_RX_FIFO1, 1 | (1u << 16));
	setb(TX_XDMA_FIFO, XDMA_TX_CLR);
	setb(RX_XDMA_FIFO, XDMA_RX_CLR);
	memw();
	clrb(TX_XDMA_FIFO, XDMA_TX_CLR);
	clrb(RX_XDMA_FIFO, XDMA_RX_CLR);
	setb(WRBK_TX_FIFO, 1);
	for (x = 0; x < NRX; x++)
		setb(WRBK_RX_FIFO(x), 1);
	memw();
	clrb(WRBK_TX_FIFO, 1);
	for (x = 0; x < NRX; x++)
		clrb(WRBK_RX_FIFO(x), 1);
	setb(RST_IDX, 1u | (0xfu << 16));
	memw();
	setb(PREF_SIDX, SIDX_CLR);
	memw();
	clrb(PREF_SIDX, SIDX_CLR);
	setb(WRBK_SIDX, SIDX_CLR);
	memw();
	clrb(WRBK_SIDX, SIDX_CLR);
	memw();
}

/* management state in its DTCM, after the 128 result words */
struct mstate {
	u32 running;
	u32 ctx, done;
	u32 tt[2];		/* TXQ tails */
	u32 rh[2];		/* RETQ heads (producer 0 = TX) per owner */
	u32 sent, reclaimed, ringfull, loops;
	u32 injected;
	u32 last_dtx, stall_t0, hb_t0;
	u32 recov, lost, failed;
	u32 hb_stopped;		/* test (command 0x25): the heartbeat stops, the host supervisor must restart us */
	u32 wdt_last;		/* last watchdog reload */
	u32 turn_first, turn_slot[NRX], turn_bad;	/* ring_turn(), turn_check() */
	u32 turn_on, turn_good, turn_sum, turn_lost;
	u32 txid[TXN];
	u32 tx_info[3];		/* TX words 5-7 of the last frame for an info port, see tx_pass() */
	u32 tx_own;		/* the last frame in the ring was one for an info port */
	u32 direct;		/* CFG->direct as tx_pass() has it in use, see direct_take() */
	u32 shields;
	u32 hold;		/* ms a rate given while running holds, up to HOLD_MAX, 0: for good */
	u32 rate_stay[2], hold_left[2];	/* upload, download: the rate to go back to, and in how many ms (0: it stays) */
	u32 dir[2], still, still_t0;	/* test: S_TX_DIRUP, S_TX_STILL; since when nothing was finished */
	u32 tx_qid;			/* test: TX word 3 of the last frame through QDMA */
};
/* read by the host (debugfs mem 0x300000 words 126/127): heartbeat about every millisecond, TX recoveries */
#define HB_WORD		126
#define RECOV_WORD	127
#define MS	((struct mstate *)(DTCM + 0x200))
typedef char mstate_fits[0x200 + sizeof(struct mstate) <= 0x6800 ? 1 : -1];

static void defaults(void)
{
	u32 k;

	CFG->wan_port = 15;
	CFG->rate_up = 0;
	CFG->rate_down = 0;
	CFG->target_us = 5000;
	CFG->interval_us = 100000;
	CFG->l4s_us = 1000;
	CFG->feat = F_ECN | F_L4S | F_ACKF_UP | F_ACKF_DOWN | F_HOSTS;
	CFG->cap = 400;
	CFG->cap_req = 0;
	CFG->shield = 1024;
	CFG->done = 0;
	CFG->sta_us = 0;
	CFG->direct = 0;
	CFG->inplace = 0;
	CFG->chunk[0] = CFG->chunk[1] = 0;
	CFG->overhead = 24;
	for (k = 0; k < 16; k++)
		CFG->qid[k] = 0xff;
	CFG->info_ports = (1u << 1) | (1u << 8) | (1u << 9) | (1u << 13);
	CFG->w4_copy = 0;
}

static u32 all_ready(u32 want)
{
	u32 c, t0 = ccount();

	for (;;) {
		u32 ok = 1;

		for (c = 0; c < 4; c++)
			if (rd(C_READY(c)) != want)
				ok = 0;
		if (ok)
			return 0;
		if (ccount() - t0 > 100000u * MHZ)
			return 1;
	}
}

/* before the RX cores run: take one frame out of the RX rings again; its length and ring, or 0: they are empty */
static u32 ring_drop(u32 *slot, u32 *ring)
{
	u32 r, d, w1;

	for (r = 0; r < NRX; r++) {
		d = RXRING(r) + slot[r] * 32;
		w1 = rd(d + 4);
		if (!(w1 & D_DDONE))
			continue;
		rx_words_late(d);	/* else a late word 7 lands in the descriptor that is posted here */
		post_rx(d, rd(d));
		memw();
		wr(RX_CRX(r), slot[r]);
		slot[r] = (slot[r] + 1) & (POOL->rxn - 1);
		*ring = r;
		return D_GETLEN(w1);
	}
	return 0;
}

/*
 * Which RX ring gets the next frame, and are they filled in turn at all? Frames straight to PSE port 10 (as in
 * inject()), one after the other, before the RX cores run and before the host steers anything here, until four in a
 * row came back in turn (C_ORDER 1), at most NTURN. Frames left in port 10's queue from before go first; one that
 * still gets between starts the row again. It is told by its length, the only mark the management core sees in DRAM
 * mode too, so the lengths differ from start to start. The frames are taken out of the rings, so the RX cores start
 * behind them. 1: one did not come back.
 */
#define NTURN		12u

static u32 ring_turn(void)
{
	struct mstate *m = MS;
	u32 slot[NRX] = { 0, 0, 0, 0 }, n, r = 0, last = 0, row = 0, k, len, t0 = ccount(), tq = t0;
	u32 mark = 128 + (t0 & 1023);

	while (ccount() - tq < 1000u * MHZ && ccount() - t0 < 100000u * MHZ)
		if (ring_drop(slot, &r) || (rd(PSE_OQ_TDMA) & 0xfff))
			tq = ccount();
	for (n = 0; n < NTURN && row < NRX; n++) {
		u32 b = PKT(POOL->nbuf + n), td = TXRING + n * 32;

		for (k = 0; k < 128; k += 4)
			wr(b + k, 0);
		wr(b, 0x00000002);		/* 02:00:00:00:00:00 */
		wr(b + 4, 0xff020000);		/* 02:ff:00:00:00:00 */
		wr(b + 12, 0x0000b588);		/* EtherType 0x88b5: local experiment */
		wr(td, b);
		wr(td + 8, 0);
		wr(td + 12, 0);
		wr(td + 16, 10u << 16);
		wr(td + 20, 0);
		wr(td + 24, 0);
		wr(td + 28, 0);
		memw();
		wr(td + 4, D_LEN(mark + n) | D_LS0);
		memw();
		wr(TX_CTX, n + 1);
		t0 = ccount();
		while ((len = ring_drop(slot, &r)) != mark + n) {
			if (len)
				row = 0;
			if (ccount() - t0 > 10000u * MHZ)
				return 1;
		}
		row = row && r == (last + 1) % NRX ? row + 1 : 1;
		last = r;
	}
	t0 = ccount();
	while (!(rd(TXRING + (n - 1) * 32 + 4) & D_DDONE))
		if (ccount() - t0 > 10000u * MHZ)
			return 1;
	m->ctx = m->done = n;
	for (r = 0; r < NRX; r++)
		wr(C_RXSLOT(r), slot[r]);
	m->turn_first = (last + 1) % NRX;
	for (r = 0; r < NRX; r++)
		m->turn_slot[r] = slot[r];
	m->turn_bad = m->turn_good = m->turn_sum = m->turn_lost = 0;
	m->turn_on = row >= NRX;
	wr(STATS(4) + 4 * S_TX_TURNLOST, 0);
	wr(C_RXFIRST, m->turn_first);
	wr(C_RXSEQ(0), 0);
	wr(C_RXSEQ(1), 0);
	wr(C_ORDER, m->turn_on);
	return 0;
}

/*
 * Are the RX rings still filled in turn? Counted from the start, a ring has as many frames as the one after it in the
 * turn, or one more. Read against the turn, so that frames that arrive meanwhile can only make a difference larger,
 * and the first ring also before the last, which can only make it smaller. A ring left out, or two places for one
 * frame, shows in most looks from then on, but not in all (all rings equal looks right again), so a look that is
 * right only takes back a quarter of one that is not.
 *
 * With the order off (one frame more than TURN_WAIT late is enough) the same looks tell when it can come back: the
 * numbers still count the places in the rings, so they are right as long as no ring was left out. It takes a row of
 * looks that are all right, twice as many after every loss, so that a fault that stays costs a wait of TURN_WAIT now
 * and then, not all the time. With a ring left out one of the four places in the turn still looks right, and frames in
 * groups of four show no other. So only a look at another place than the one before counts, and after a ring was left
 * out the order stays off until the next start. The looks cannot see a ring that is ahead by whole rounds of its
 * slots, 4 * rxn numbers each. So the two rings of a core and the two cores must also be close together when the order
 * comes back; if they only lag, a later look will do.
 */
#define TURN_BAD	64u
#define TURN_GOOD	2048u

static void turn_check(void)
{
	struct mstate *m = MS;
	u32 k, r, was, has, bad = 0, sum = 0, rxn = POOL->rxn, order = rd(C_ORDER);

	if (m->turn_on && !order) {
		m->turn_on = m->turn_good = 0;
		m->turn_lost++;
		wr(STATS(4) + 4 * S_TX_TURNLOST, m->turn_lost);
	}
	r = m->turn_first;
	has = (rd(RX_DRX(r)) - m->turn_slot[r]) & (rxn - 1);
	for (k = NRX; k-- > 0;) {
		was = has;
		r = (m->turn_first + k) % NRX;
		has = (rd(RX_DRX(r)) - m->turn_slot[r]) & (rxn - 1);
		sum += has;
		/* the first ring, read first, against the last: 0 or 1 ahead, or behind if frames came; else see above */
		if (k == NRX - 1 ? ((was - has) & (rxn - 1)) - 2 < rxn / 2 - 2 : ((has - was) & (rxn - 1)) >= rxn / 2)
			bad = 1;
	}
	if (!order) {
		if (bad)
			m->turn_good = 0;
		else if ((sum - m->turn_sum) % NRX)
			m->turn_good++;
		m->turn_sum = sum;
		if (m->turn_good >= TURN_GOOD << (m->turn_lost < 8 ? m->turn_lost : 8) &&
		    rd(C_RXSEQ(0)) - rd(C_RXSEQ(1)) + 2 * rxn <= 4 * rxn) {
			m->turn_bad = 0;
			m->turn_on = 1;
			wr(C_ORDER, 1);
		}
		return;
	}
	m->turn_bad = bad ? m->turn_bad + 4 : m->turn_bad - !!m->turn_bad;
	if (m->turn_bad >= TURN_BAD)
		wr(C_ORDER, 0);
}

static u32 stop(void);

static u32 start(void)
{
	struct mstate *m = MS;
	u32 n, i, k, err;

	if (m->running)
		return 0x10;
	pool_load(4);
	/*
	 * frames both directions may queue. The cap has to leave room for the buffers held in the RX rings, in the TX
	 * ring and as spares of the idle RX core. The SRAM pool (682 buffers) has a default of 400 and a maximum of 460,
	 * because with 480 the busy RX core ran out first. The DRAM pool (4064 buffers, 512 of them in the RX rings) has
	 * 3072 and 3200.
	 */
	{
		u32 dflt = POOL->dram ? 3072 : 400, max = POOL->dram ? 3200 : 460;

		CFG->cap = CFG->cap_req ? (CFG->cap_req > max ? max : CFG->cap_req) : dflt;
	}
	wr(C_GO, 0);
	wr(C_STOP, 0);
	for (k = 0; k < NIDX; k++)
		wr(IDX(k), 0);
	for (k = 0; k < 4; k++)
		wr(C_READY(k), 0);
	err = tdma_stop();
	if (err & (1u << 3)) {
		/*
		 * TX busy that does not clear (a TX fault left behind, e.g. before a restart by the host): the
		 * TDMA-only TX reset (measured to clear it), then stop again
		 */
		clrb(PREF_TX, PREF_EN);
		clrb(GLO_CFG, GLO_TX_EN);
		memw();
		setb(TX_XDMA_FIFO, XDMA_TX_CLR);
		setb(PREF_TX_FIFO, 1);
		setb(WRBK_TX_FIFO, 1);
		memw();
		clrb(TX_XDMA_FIFO, XDMA_TX_CLR);
		clrb(PREF_TX_FIFO, 1);
		clrb(WRBK_TX_FIFO, 1);
		wr(INT_STA, 1u << 29);
		memw();
		err = tdma_stop();
	}
	if (err)
		return 0x100 | err;	/* the TDMA did not get idle: do not touch it */
	/* RX rings: ring 0/1 with buffers 0-63 (core 0), ring 2/3 with 341-404 (core 1) */
	for (n = 0; n < NRX; n++) {
		u32 base = (n < 2 ? 0 : POOL->own0) + (n & 1) * POOL->rxn;

		for (i = 0; i < POOL->rxn; i++)
			post_rx(RXRING(n) + i * 32, PKT(base + i));
	}
	for (i = 0; i < TXN; i++) {
		u32 d = TXRING + i * 32;

		for (k = 0; k < 8; k++)
			wr(d + 4 * k, k == 1 ? D_DDONE : 0);
		m->txid[i] = 0xffffffffu;
	}
	memw();
	wr(TX_BASE, TXRING);
	wr(TX_CNT, TXN);
	wr(TX_CTX, 0);
	for (n = 0; n < NRX; n++) {
		wr(RX_BASE(n), RXRING(n));
		wr(RX_CNT(n), POOL->rxn);
		wr(RX_CRX(n), POOL->rxn - 1);
	}
	memw();
	tdma_reset();
	wr(WRBK_TX, (rd(WRBK_TX) & 0xfff03fffu) | (1u << 14));	/* write-back threshold 1 */
	wr(WRBK_RX, (rd(WRBK_RX) & 0xfff03fffu) | (1u << 14));
	/* MediaTek's management image sets these bits before it turns the TDMA on, its driver expects all 4 rings in use */
	setb(TDMA_RX_CFG, 7u << 6);
	wr(INT_STA, 0xffffffffu);
	setb(PREF_TX, PREF_EN);
	setb(PREF_RX, PREF_EN);
	setb(GLO_CFG, GLO_TX_EN | GLO_RX_EN);
	setb(WRBK_TX, WRBK_EN);
	setb(WRBK_RX, WRBK_EN);
	memw();
	m->ctx = m->done = 0;
	m->tt[0] = m->tt[1] = 0;
	m->rh[0] = m->rh[1] = 0;
	m->tx_info[0] = m->tx_info[1] = m->tx_info[2] = 0;
	m->tx_own = m->shields = m->tx_qid = 0;
	m->direct = CFG->direct;
	wr(STATS(4) + 4 * S_TX_DIRECT, m->direct);
	m->dir[0] = m->dir[1] = m->still = 0;
	m->still_t0 = ccount();
	m->sent = m->reclaimed = m->ringfull = m->loops = 0;
	m->injected = 0;
	m->recov = m->lost = m->failed = 0;
	m->last_dtx = 0;
	if (ring_turn()) {
		tdma_stop();
		return 0x400;
	}
	m->stall_t0 = ccount();
	wr(C_GO, 1);
	memw();
	m->running = 1;
	if (all_ready(1)) {
		stop();			/* else the cores that do run never wait for a start again */
		return 0x200;
	}
	to_host(0, MSG_TOPS_LIVE, 0);
	return 0;
}

/*
 * A short frame that nobody gets, between a frame for an info port and a short one with other words 5-7: the frame in
 * front can leave the TDMA with the words of the next one (see tx_pass()), and those are its own again then. It has to
 * go through QDMA like the others, to PSE port 7 (DROP) from there. Sent to the drop port at once it does not help
 * (measured). Not needed behind a frame for another port, which has no use for these words.
 */
static void tx_shield(void)
{
	struct mstate *m = MS;
	u32 td = TXRING + m->ctx * 32;

	wrp(td, PKT(POOL->nbuf));		/* whatever is in there */
	wrp(td + 8, 5u << 24);			/* TPORT 5: CDM6 -> QDMA */
	wrp(td + 12, m->tx_qid);		/* QID of the last frame that went there */
	wrp(td + 16, 7u << 16);			/* DROP */
	wrp(td + 20, m->tx_info[0]);
	wrp(td + 24, m->tx_info[1]);
	wrp(td + 28, m->tx_info[2]);
	memw();
	wrp(td + 4, D_LEN(64) | D_LS0);
	m->txid[m->ctx] = 0xffffffffu;		/* no buffer to return */
	m->ctx = (m->ctx + 1) % TXN;
	m->shields++;
}

/*
 * Take over what command 0x1e gave. What the last frame through QDMA left in tx_info would go on in the uploads for as
 * long as the downloads go past QDMA, so begin as after a start, with 0. A tx_shield() keeps the words of the frame in
 * front right, and without room for it the old setting goes on until the next pass.
 */
static void direct_take(void)
{
	struct mstate *m = MS;

	if (m->tx_own) {
		if ((m->done + TXN - 1 - m->ctx) % TXN < 2)
			return;
		tx_shield();
		memw();
		wr(TX_CTX, m->ctx);
	}
	m->tx_info[0] = m->tx_info[1] = m->tx_info[2] = 0;
	m->tx_own = 0;
	m->direct = CFG->direct;
	wr(STATS(4) + 4 * S_TX_DIRECT, m->direct);
}

/* one pass of the TX owner: frames from both schedulers into the ring, finished ones back to their owners */
static void tx_pass(void)
{
	struct mstate *m = MS;
	u32 d, got = 0, ret = 0, info = CFG->info_ports, wm = CFG->w4_copy & ~0x800fff00u, o = 0;
	u32 now, direct, shield, idle = m->done == m->ctx;

	m->loops++;
	if (CFG->direct != m->direct)
		direct_take();
	direct = m->direct;
	shield = direct & DIR_BARE ? 0 : CFG->shield;
	for (d = 0; d < 2; d++) {
		u32 h = rd(TXQ_H(d)), t = m->tt[d], n = 0;

		memw();
		while (t != h && n < 32) {
			u32 e = TXQ(d) + (t % QN) * 8, w0, tx, id, td, own, past, w5, w6, w7;

			if ((m->done + TXN - 1 - m->ctx) % TXN < 2) {	/* room for a tx_shield(), too */
				m->ringfull++;
				break;
			}
			w0 = rdp(e);
			tx = rdp(e + 4);
			id = w0 & 0xffff;
			own = info & (1u << (tx & 0xf));
			past = direct >> (tx & 0xf) & 1;
			w5 = w6 = w7 = 0;
			if (own) {
				w5 = rdp(RXINFO(id) + 8);
				w6 = rdp(RXINFO(id) + 12);
				w7 = rdp(RXINFO(id) + 16) & 0x7fffffffu;
			}
			/* frames get mixed up in QDMA only: tx_info and tx_own are about the last one that went there */
			if (past) {
				m->dir[d]++;
			} else {
				if (own) {
					if (m->tx_own && (w0 >> 16) < shield &&
					    (w5 != m->tx_info[0] || w6 != m->tx_info[1] || w7 != m->tx_info[2]))
						tx_shield();
					m->tx_info[0] = w5;
					m->tx_info[1] = w6;
					m->tx_info[2] = w7;
				} else if (!(direct & DIR_BARE)) {
					w5 = m->tx_info[0];
					w6 = m->tx_info[1];
					w7 = m->tx_info[2];
				}
				m->tx_own = own;
				m->tx_qid = ((tx >> 4) & 0xf) << 8;
			}
			td = TXRING + m->ctx * 32;
			wrp(td, PKT(id));
			wrp(td + 8, past ? 0 : 5u << 24);	/* TPORT 5: CDM6 -> QDMA, 0: to the port in word 4 */
			wrp(td + 12, past ? 0 : m->tx_qid);
			if (own) {
				/*
				 * Wi-Fi and MTK-tagged ports: the frame's PSE info as it came in. RX words 5-7 go back
				 * in TX words 5-7 (the Wi-Fi info is in w6: 0x20008 for WDMA0 on an R4 Pro), RX w2 7:0
				 * (tops_entry) in TX w4 15:8 (measured: TX w4 15:8 -> RX w2 7:0), plus the bits of RX
				 * word 4 in CFG->w4_copy. MTK-tagged GDMs need nothing more: the PPE wrote the tag
				 * into the frame. Bit 31 of RX words 4 and 7 is the RX write-back's done flag: posted
				 * in a TX descriptor it makes the TDMA take the descriptor for done (coherence error,
				 * TX hung; measured on an R4), so never.
				 */
				wrp(td + 16, ((tx & 0xf) << 16) | ((rdp(RXINFO(id)) & 0xff) << 8) |
					    (rdp(RXINFO(id) + 4) & wm));
			} else {
				/*
				 * Nothing on the way to the WAN port was seen to use words 5-7, but 0 will not do: when a
				 * short frame follows a long one at once, the long one can leave the TDMA with the words
				 * of the short one, and a download with those of an ACK has no station and is lost. So
				 * they stay as they were for the last frame with words of its own.
				 */
				wrp(td + 16, (tx & 0xf) << 16);	/* final PSE port */
			}
			wrp(td + 20, w5);
			wrp(td + 24, w6);
			wrp(td + 28, w7);
			memw();
			wrp(td + 4, D_LEN(w0 >> 16) | D_LS0);
			m->txid[m->ctx] = id;
			m->ctx = (m->ctx + 1) % TXN;
			t++;
			n++;
		}
		if (n) {
			m->tt[d] = t;
			wr(TXQ_T(d), t);
			got += n;
		}
	}
	if (got) {
		memw();
		wr(TX_CTX, m->ctx);
		m->sent += got;
		if (idle)		/* what the core did since the pass before does not count */
			m->still_t0 = ccount();
	}
	d = m->done;
	while (m->done != m->ctx && (rdp(TXRING + m->done * 32 + 4) & D_DDONE)) {
		u32 id = m->txid[m->done];

		if (id == 0xffffffffu) {	/* tx_shield() or a test descriptor (0x24): nothing to return */
			m->done = (m->done + 1) % TXN;
			continue;
		}
		if (!(ret++ & 7))		/* look again after every 8 buffers */
			o = ret_to();
		wrp(RETE(o, 0, m->rh[o]), id);
		m->rh[o]++;
		m->txid[m->done] = 0xffffffffu;
		m->done = (m->done + 1) % TXN;
		m->reclaimed++;
	}
	now = ccount();
	if (m->done != d || m->done == m->ctx || m->failed)
		m->still_t0 = now;
	else if (now - m->still_t0 > m->still)
		m->still = now - m->still_t0;
	if (ret) {
		memw();
		wr(RET_H(0, 0), m->rh[0]);
		wr(RET_H(1, 0), m->rh[1]);
	}
}

/*
 * TX self-recovery (measured on an R4: a descriptor the DMA fetched with DDONE set leaves TX_BUSY set and
 * INT_STA bit 29; this TDMA-only sequence clears it, no frame engine reset). The frames in flight are lost: their
 * buffers go back to their owners. If TX stays busy the program gives up and tells the host to stop steering.
 */
static void tx_recover(void)
{
	struct mstate *m = MS;
	u32 i, k, t0;

	CFG->direct = m->direct = 0;	/* test: a port that takes nothing may have stopped the TDMA: through QDMA again */
	wr(STATS(4) + 4 * S_TX_DIRECT, 0);
	OUTW[83] = rd(GLO_CFG);
	OUTW[84] = rd(INT_STA);
	OUTW[85] = rd(TX_DTX);
	clrb(PREF_TX, PREF_EN);
	clrb(GLO_CFG, GLO_TX_EN);
	memw();
	setb(TX_XDMA_FIFO, XDMA_TX_CLR);
	setb(PREF_TX_FIFO, 1);
	setb(WRBK_TX_FIFO, 1);
	memw();
	clrb(TX_XDMA_FIFO, XDMA_TX_CLR);
	clrb(PREF_TX_FIFO, 1);
	clrb(WRBK_TX_FIFO, 1);
	setb(RST_IDX, 1u);
	memw();
	setb(PREF_SIDX, 1u);
	memw();
	clrb(PREF_SIDX, 1u);
	setb(WRBK_SIDX, 1u);
	memw();
	clrb(WRBK_SIDX, 1u);
	wr(INT_STA, 1u << 29);
	memw();
	t0 = ccount();
	while ((rd(GLO_CFG) & GLO_TX_BUSY) && ccount() - t0 < 10000u * MHZ)
		;
	if (rd(GLO_CFG) & GLO_TX_BUSY) {
		m->failed = 1;
		to_host(0, MSG_TOPS_STOP, 1);	/* steering off: the TDMA TX needs more than this */
		return;
	}
	/* frames in flight are lost: their buffers back to the owners */
	for (i = m->done; i != m->ctx; i = (i + 1) % TXN) {
		u32 id = m->txid[i], o = ret_to();

		if (id != 0xffffffffu) {
			wr(RETE(o, 0, m->rh[o]), id);
			m->rh[o]++;
			m->lost++;
		}
		m->txid[i] = 0xffffffffu;
	}
	for (i = 0; i < TXN; i++) {
		u32 d = TXRING + i * 32;

		for (k = 0; k < 8; k++)
			wr(d + 4 * k, k == 1 ? D_DDONE : 0);
	}
	memw();
	wr(RET_H(0, 0), m->rh[0]);
	wr(RET_H(1, 0), m->rh[1]);
	m->ctx = m->done = 0;
	m->tx_own = 0;
	wr(TX_BASE, TXRING);
	wr(TX_CNT, TXN);
	wr(TX_CTX, 0);
	memw();
	setb(PREF_TX, PREF_EN);
	setb(GLO_CFG, GLO_TX_EN);
	setb(WRBK_TX, WRBK_EN);
	memw();
	m->recov++;
	m->last_dtx = 0;
	m->stall_t0 = m->still_t0 = ccount();
	OUTW[RECOV_WORD] = m->recov;
}

/* TX health: recover at once on the coherence error, and after 100 ms when work is pending without progress, since
 * QDMA back-pressure can stop TX for a shorter while */
static void tx_check(void)
{
	struct mstate *m = MS;
	u32 dtx, now = ccount();

	if (m->failed)
		return;
	if (rd(INT_STA) & (1u << 29)) {
		tx_recover();
		return;
	}
	dtx = rd(TX_DTX);
	if (m->done == m->ctx || dtx != m->last_dtx) {
		m->last_dtx = dtx;
		m->stall_t0 = now;
		return;
	}
	if (now - m->stall_t0 > 100000u * MHZ && (rd(GLO_CFG) & GLO_TX_BUSY))
		tx_recover();
}

/* test only (0x24): post one descriptor with DDONE still set, which the TDMA TX faults on, to exercise tx_check() */
static u32 tx_fault(void)
{
	struct mstate *m = MS;
	u32 td;

	if (!m->running || ((m->ctx + 1) % TXN) == m->done)
		return 0x10;
	td = TXRING + m->ctx * 32;
	wr(td, PKT(POOL->nbuf));
	wr(td + 8, 0);
	wr(td + 12, 0);
	wr(td + 16, 7u << 16);		/* DROP */
	wr(td + 20, 0);
	wr(td + 24, 0);
	wr(td + 28, 0);
	memw();
	wr(td + 4, D_DDONE | D_LS0 | D_LEN(128));
	m->txid[m->ctx] = 0xffffffffu;	/* no buffer to return */
	m->ctx = (m->ctx + 1) % TXN;
	memw();
	wr(TX_CTX, m->ctx);
	return 0;
}

static void rate_use(u32 d, u32 rate)
{
	if (d)
		CFG->rate_down = rate;
	else
		CFG->rate_up = rate;
}

/* ms went by: a rate given for a time runs out */
static void rate_tick(u32 ms)
{
	struct mstate *m = MS;
	u32 d;

	for (d = 0; d < 2; d++) {
		if (!m->hold_left[d])
			continue;
		if (m->hold_left[d] > ms) {
			m->hold_left[d] -= ms;
		} else {
			m->hold_left[d] = 0;
			rate_use(d, m->rate_stay[d]);
		}
	}
}

static u32 stop(void)
{
	struct mstate *m = MS;
	u32 t0, tq, oq, err, slow;

	if (!m->running)
		return 0x10;
	to_host(0, MSG_TOPS_STOP, 0);		/* steering off: nothing new is sent to port 10 */
	/* drain: keep serving until port 10's PSE queue is empty for 10 ms (1 s bound) */
	t0 = tq = ccount();
	for (;;) {
		tx_pass();
		oq = rd(PSE_OQ_TDMA) & 0xfff;
		if (oq)
			tq = ccount();
		if (ccount() - tq > 10000u * MHZ || ccount() - t0 > 1000000u * MHZ)
			break;
	}
	wr(C_ORDER, 0);				/* one RX core may stop before the other: do not wait for its frames */
	wr(C_STOP, 1);				/* RX cores stop */
	memw();
	t0 = ccount();
	while ((rd(C_READY(0)) != 2 || rd(C_READY(1)) != 2) && ccount() - t0 < 100000u * MHZ)
		tx_pass();
	wr(C_STOP, 2);				/* schedulers flush */
	memw();
	t0 = ccount();
	while ((rd(C_READY(2)) != 2 || rd(C_READY(3)) != 2) && ccount() - t0 < 100000u * MHZ)
		tx_pass();
	/* the rest of the TX queues and the ring */
	t0 = ccount();
	while ((m->done != m->ctx || rd(TXQ_H(0)) != m->tt[0] || rd(TXQ_H(1)) != m->tt[1]) &&
	       ccount() - t0 < 100000u * MHZ)
		tx_pass();
	err = tdma_stop();
	/* a scheduler that still has frames drops them at C_STOP 3; it must be done before the next start clears the rings */
	slow = rd(C_READY(0)) != 2 || rd(C_READY(1)) != 2 || rd(C_READY(2)) != 2 || rd(C_READY(3)) != 2;
	wr(C_STOP, 3);
	memw();
	t0 = ccount();
	while ((rd(C_READY(2)) != 2 || rd(C_READY(3)) != 2) && ccount() - t0 < 1000u * MHZ)
		;
	wr(C_GO, 0);
	memw();
	m->running = 0;
	rate_tick(~0u);				/* the next start begins with the rates given for good */
	return err | (m->done != m->ctx ? 0x1000 : 0) | (slow ? 0x4000 : 0);
}

/*
 * command 0x23: test frames straight to PSE port 10 (TDMA TX, no TPORT), so they come back on the RX rings as if
 * steered; with the WAN port set to 10 they count as upload, else as download, and the scheduler sends them to port
 * 10 again through QDMA: a closed loop whose rate is the pacer's. arg: bits 7:0 frames (1-32), 11:8 hosts (source
 * 10.0.0.1 + host), 15:12 flows per host (source port 1000 + flow), bit 16 1514-byte frames (else 128), 18:17 ECN
 * codepoint, bit 19 pure ACKs (66 bytes: TCP header with NOP NOP timestamps, no payload; ack number = frame number). Buffers 650-681, each used once per start.
 */
static u32 inject(u32 arg)
{
	struct mstate *m = MS;
	u32 n = arg & 0xff, hosts = (arg >> 8) & 0xf, flows = (arg >> 12) & 0xf, big = arg & (1u << 16);
	u32 ecn = (arg >> 17) & 3, ack = arg & (1u << 19), i, k;

	if (!m->running)
		return 0x10;
	if (!n || n > NINJ - m->injected)
		return 0x11;
	if (!hosts)
		hosts = 1;
	if (!flows)
		flows = 1;
	for (i = 0; i < n; i++) {
		u32 id = POOL->nbuf + m->injected + i, b = PKT(id), h = i % hosts, fl = (i / hosts) % flows;
		u32 len = ack ? 66 : (big ? 1514 : 128), tot = len - 14, doff = ack ? 32 : 20, sum, td;

		/* written byte by byte (rare, and easy to check): Ethernet, IPv4, TCP */
		for (k = 0; k < 64; k += 4)
			wr(b + k, 0);
		wb(b, 0, 0x02);
		wb(b, 5, 0x01);				/* destination 02:00:00:00:00:01 */
		wb(b, 6, 0x02);
		wb(b, 7, 0xff);
		wb(b, 8, 0xff);				/* source 02:ff:ff:00:00:00 */
		wb(b, 12, 0x08);			/* IPv4 */
		wb(b, 14, 0x45);
		wb(b, 15, ecn);
		wb(b, 16, tot >> 8);
		wb(b, 17, tot & 0xff);
		wb(b, 22, 64);				/* TTL */
		wb(b, 23, 6);				/* TCP */
		wb(b, 26, 10);
		wb(b, 29, 1 + h);			/* source 10.0.0.(1 + host) */
		wb(b, 30, 1);
		wb(b, 31, 1);
		wb(b, 32, 1);
		wb(b, 33, 1);				/* destination 1.1.1.1 */
		wb(b, 34, (1000 + fl) >> 8);
		wb(b, 35, (1000 + fl) & 0xff);		/* source port 1000 + flow */
		wb(b, 36, 0x01);
		wb(b, 37, 0xbb);			/* destination port 443 */
		wb(b, 44, (i >> 8) & 0xff);
		wb(b, 45, i & 0xff);			/* ack number = frame number */
		wb(b, 46, (doff / 4) << 4);		/* data offset */
		wb(b, 47, ack ? 0x10 : 0x18);		/* ACK, or PSH|ACK */
		wb(b, 48, 0xff);
		wb(b, 49, 0xff);			/* window */
		if (ack) {
			/* NOP NOP timestamps (10 bytes): a pure ACK of 66 bytes, no payload */
			wb(b, 54, 1);
			wb(b, 55, 1);
			wb(b, 56, 8);
			wb(b, 57, 10);
			wb(b, 61, i & 0xff);
		} else {
			for (k = 56; k < len && k < 128; k += 4)
				wr(b + k, 0x5a5a5a5au);
		}
		/* IPv4 header checksum over bytes 14-33 */
		sum = 0;
		for (k = 14; k < 34; k += 2)
			sum += (rb(b, k) << 8) | rb(b, k + 1);
		while (sum >> 16)
			sum = (sum & 0xffff) + (sum >> 16);
		sum = ~sum & 0xffff;
		wb(b, 24, sum >> 8);
		wb(b, 25, sum & 0xff);
		if (((m->ctx + 1) % TXN) == m->done)
			return 0x12;
		td = TXRING + m->ctx * 32;
		wr(td, b);
		wr(td + 8, 0);
		wr(td + 12, 0);
		wr(td + 16, 10u << 16);
		wr(td + 20, 0);
		wr(td + 24, 0);
		wr(td + 28, 0);
		memw();
		wr(td + 4, D_LEN(len) | D_LS0);
		m->txid[m->ctx] = id;
		m->ctx = (m->ctx + 1) % TXN;
	}
	m->injected += n;
	memw();
	wr(TX_CTX, m->ctx);
	return 0;
}

static void stats(void)
{
	struct mstate *m = MS;
	u32 c, k;

	OUTW[0] = 0x4d514154;
	OUTW[1] = m->running | (rd(C_ORDER) & 1) << 8;	/* bit 8: the RX rings are read in the order of arrival */
	OUTW[2] = CFG->wan_port;
	OUTW[3] = CFG->rate_up;
	OUTW[4] = CFG->rate_down;
	OUTW[5] = CFG->feat;
	OUTW[6] = CFG->cap;
	OUTW[7] = ccount();
	for (c = 0; c < 4; c++)
		for (k = 0; k < 16; k++)
			OUTW[8 + 16 * c + k] = rd(STATS(c) + 4 * k);
	OUTW[114] = rd(STATS(2) + 4 * S_SC_MARKOVER);	/* overload marks: upload, download */
	OUTW[115] = rd(STATS(3) + 4 * S_SC_MARKOVER);
	/* the pool: 116 frames in DRAM (1) or SRAM (0), 117/118 the DRAM chunks, 119/120 head copies lost (RX cores
	 * 0/1), 121/122 write-backs lost (upload/download) */
	OUTW[116] = chunk_ok(CFG->chunk[0]) && chunk_ok(CFG->chunk[1]) && CFG->chunk[0] != CFG->chunk[1];
	OUTW[117] = CFG->chunk[0];
	OUTW[118] = CFG->chunk[1];
	OUTW[119] = rd(STATS(0) + 4 * S_RX_HPERR);
	OUTW[120] = rd(STATS(1) + 4 * S_RX_HPERR);
	OUTW[121] = rd(STATS(2) + 4 * S_SC_HPERR);
	OUTW[122] = rd(STATS(3) + 4 * S_SC_HPERR);
	OUTW[123] = rd(STATS(0) + 4 * S_RX_LATE);	/* frames after the stop, dropped: RX cores 0/1 */
	OUTW[124] = rd(STATS(1) + 4 * S_RX_LATE);
	/* head copies that did not fit their frame (both RX cores), and of those, fixed by a second copy */
	OUTW[102] = rd(STATS(0) + 4 * S_RX_STALE) + rd(STATS(1) + 4 * S_RX_STALE);
	OUTW[103] = rd(STATS(0) + 4 * S_RX_STALEFIX) + rd(STATS(1) + 4 * S_RX_STALEFIX);
	/* rounds of the schedulers / 256: upload 15:0, download 31:16; read at least every 4 s, they wrap */
	OUTW[125] = ((rd(STATS(2) + 4 * S_SC_LOOPS) >> 8) & 0xffff) | ((rd(STATS(3) + 4 * S_SC_LOOPS) >> 8) << 16);
	OUTW[72 + S_TX_SENT] = m->sent;
	OUTW[72 + S_TX_DONE] = m->reclaimed;
	OUTW[72 + S_TX_RINGFULL] = m->ringfull;
	OUTW[72 + S_TX_LOOPS] = m->loops;
	OUTW[72 + S_TX_DTX] = rd(TX_DTX);
	OUTW[72 + S_TX_GLO] = rd(GLO_CFG);
	OUTW[72 + S_TX_INTSTA] = rd(INT_STA);
	OUTW[72 + S_TX_OQ] = rd(PSE_OQ_TDMA);
	OUTW[80] = m->injected;
	OUTW[81] = m->recov;
	OUTW[82] = m->lost;
	OUTW[86] = m->failed;
	wr(STATS(4) + 4 * S_TX_SHIELDS, m->shields);
	wr(STATS(4) + 4 * S_TX_STAG, 0x444c4853);
	wr(STATS(4) + 4 * S_TX_DIRUP, m->dir[0]);
	wr(STATS(4) + 4 * S_TX_DIRUP + 4, m->dir[1]);
	wr(STATS(4) + 4 * S_TX_STILL, m->still);
	wr(STATS(4) + 4 * S_TX_DTAG, 0x54435244);
	OUTW[87] = OUTW[HB_WORD];	/* the heartbeat (ms) when these counters were taken */
	/* the NPU watchdogs: mode and counter of the management core (104/105) and cluster cores 0-3 (106-113) */
	for (k = 0; k < 5; k++) {
		u32 b = WDT_RESTART(k == 0 ? 4 : k - 1) - 8;

		OUTW[104 + 2 * k] = rd(b);
		OUTW[105 + 2 * k] = rd(b + 0x18);
	}
	for (c = 0; c < 2; c++)
		for (k = 0; k < 5; k++)
			OUTW[88 + 5 * c + k] = rd(STATS(c) + 4 * (S_RX_INFO + k));
	for (c = 0; c < 2; c++)
		for (k = 0; k < 2; k++)
			OUTW[98 + 2 * c + k] = rd(STATS(c) + 4 * (S_RX_W2UP + k));
	wr(C_EPOCH, rd(C_EPOCH) + 1);
	memw();
}

#define HOLD_MAX	600000u		/* ms */

/*
 * A host that follows the line can give its rates for a time only (command 0x26) and has to repeat them. When it dies,
 * or its driver hangs, the last rate would stay else, maybe one that was only a test and far too low.
 */
static u32 rate_command(u32 d, u32 rate)
{
	struct mstate *m = MS;

	if (rate > RATE_MAX)
		return 0x12;
	m->hold_left[d] = m->running && m->hold ? m->hold + 1 : 0;	/* the ms that runs now does not count */
	if (!m->hold_left[d])
		m->rate_stay[d] = rate;
	rate_use(d, rate);
	return 0;
}

static u32 command(u32 cmd, u32 arg)
{
	if (cmd >= 0x10 && cmd <= 0x1c && cmd != 0x11 && cmd != 0x12 && MS->running)
		return 0x10;		/* configuration only while stopped, except for the rates */
	switch (cmd) {
	case 0x10: CFG->wan_port = arg & 0xf; return 0;
	case 0x11: return rate_command(0, arg);
	case 0x12: return rate_command(1, arg);
	case 0x13: CFG->target_us = arg; return 0;
	case 0x14: CFG->interval_us = arg; return 0;
	case 0x15: CFG->l4s_us = arg; return 0;
	case 0x16:
		CFG->feat = arg;
		if (arg & F_INPLACE)	/* the host sends this one at every start, also when its supervisor starts us again */
			CFG->inplace = 1;
		return 0;
	case 0x17: CFG->qid[(arg >> 8) & 0xf] = arg & 0xff; return 0;
	case 0x18: CFG->cap_req = arg > 3200 ? 3200 : (arg < 64 ? 64 : arg); return 0;
	case 0x19: CFG->overhead = arg; return 0;
	case 0x1a: CFG->info_ports = arg & 0xffff; return 0;
	case 0x1b: CFG->w4_copy = arg; return 0;
	case 0x1c:
		/* a DRAM chunk: arg = its address (page aligned) | index (bit 0); address 0 removes it */
		if ((arg & ~1u) && !chunk_ok(arg & ~1u))
			return 0x11;
		CFG->chunk[arg & 1] = arg & ~1u;
		return 0;
	case 0x1d: CFG->shield = arg; return 0;
	case 0x1f:		/* with DRAM chunks: the RX cores read the heads in place, see map.S */
		if (MS->running)
			return 0x10;
		CFG->inplace = arg & 1 ? arg & 3 : 0;	/* 3: and each head compared with a copy, see head_check() */
		return 0;
	case 0x27:
		if (MS->running)
			return 0x10;
		if (arg && !page_ok(arg))
			return 0x11;
		CFG->done = arg;
		return 0;
	case 0x28:
		if ((arg & 0xffff) > STA_TARGET_MAX || arg >> 21)
			return 0x12;
		CFG->sta_us = arg;
		return CFG->done ? 0 : 0x13;
	case 0x1e:
		CFG->direct = arg & 0x3ffff;
		MS->dir[0] = MS->dir[1] = MS->still = 0;
		MS->still_t0 = ccount();
		return 0;
	case 0x20: return start();
	case 0x21: return stop();
	case 0x22: stats(); return 0;
	case 0x23: return inject(arg);
	case 0x24: return tx_fault();
	case 0x25: MS->hb_stopped = 1; return 0;	/* test only: stop the heartbeat */
	case 0x26:
		if (arg > HOLD_MAX)
			return 0x12;
		MS->hold = arg;
		return 0;
	default: return 0xffff;
	}
}

void tops_main(void)
{
	struct mstate *m = MS;

	OUTW[0] = 0x4d514154;
	OUTW[1] = prid();
	m->running = 0;
	m->hb_stopped = 0;
	m->hold = 0;
	m->rate_stay[0] = m->rate_stay[1] = 0;
	m->hold_left[0] = m->hold_left[1] = 0;
	wr(C_GO, 0);
	wr(C_STOP, 0);
	wr(C_EPOCH, 0);
	wr(C_ORDER, 0);
	defaults();
	memw();
	to_host(0, 1, prid());		/* INIT_DONE */
	m->hb_t0 = ccount();
	m->wdt_last = m->hb_t0;
	wr(WDT_RESTART(4), WDT_KEY);
	OUTW[HB_WORD] = 0;
	OUTW[RECOV_WORD] = 0;
	for (;;) {
		u32 dt;

		if (!m->hb_stopped)
			wdt_kick(4, &m->wdt_last);
		if (m->running) {
			tx_pass();
			tx_check();
			if (!(m->loops & 255))
				turn_check();
		}
		/*
		 * Right before the mailbox: what tx_check() took must not count for a rate that comes now. A full mailbox costs
		 * 100 ms, a stop more than 1 s, that time counts for the rates before it (ccount() wraps after 5.3 s).
		 */
		dt = ccount() - m->hb_t0;
		if (dt > 1000u * MHZ && !m->hb_stopped) {
			u32 ms = dt / (1000u * MHZ);

			m->hb_t0 += ms * 1000u * MHZ;
			OUTW[HB_WORD]++;
			rate_tick(ms);
		}
		if (rd(FROM_AP_SET)) {
			u32 cmd = rd(FROM_AP_MSG + 4), arg = rd(FROM_AP_MSG + 8), ret;

			wr(FROM_AP_CLR, 0xffffffffu);
			memw();
			ret = command(cmd & 0xff, arg);
			to_host(0, 0x300 + (cmd & 0xff), ret);
		}
	}
}
#endif
