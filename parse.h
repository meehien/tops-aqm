// SPDX-License-Identifier: GPL-2.0-only
/*
 * parse.h: classify one PPE-rewritten frame for tops-aqm (README.md). Portable: the frame is read through rdw()
 * 32-bit words (on the cores the packet SRAM costs about 33 cycles a read, so each word is read once and kept).
 * The cores are little endian; network fields are big endian.
 */
#ifndef PARSE_H
#define PARSE_H

#include "aqm.h"

#define PW	24	/* words kept: 96 bytes cover Ethernet + 2 VLAN tags + IPv6 + TCP with timestamps */

struct frame {
	u32 base;	/* address of the frame */
	u32 len;
	u32 have;	/* bit k: w[k] read */
	u32 w[PW];
};

struct meta {
	u32 ack;
	u16 sig;
	u16 host;	/* 0..AQM_NHOST-1 */
	u16 flow;	/* 0..AQM_NFLOW-1: hash of addresses, protocol and ports (the FOE hash for non-IP) */
	u16 pad2;
	u8 flags;	/* PF_ECN, PF_V6, PF_PACK */
	u8 l3;		/* IP header offset, 0 = not IP */
	u8 ip;		/* 4 or 6, 0 = not IP */
	u8 pad;
};

static inline u32 rdw(u32 addr);	/* provided by the caller (target: load; tests: memory) */

static inline u32 fw(struct frame *f, u32 k)
{
	if (!(f->have & (1u << k))) {
		f->w[k] = rdw(f->base + 4 * k);
		f->have |= 1u << k;
	}
	return f->w[k];
}

static inline u32 fb(struct frame *f, u32 off)
{
	return (fw(f, off >> 2) >> ((off & 3) * 8)) & 0xff;
}

static inline u32 fbe16(struct frame *f, u32 off)
{
	u32 sh = (off & 3) * 8, v;

	if (sh == 24)
		return (fb(f, off) << 8) | fb(f, off + 1);
	v = (fw(f, off >> 2) >> sh) & 0xffff;
	return ((v & 0xff) << 8) | (v >> 8);
}

static inline u32 fbe32(struct frame *f, u32 off)
{
	u32 sh = (off & 3) * 8, v = fw(f, off >> 2);

	if (sh)
		v = (v >> sh) | (fw(f, (off >> 2) + 1) << (32 - sh));
	return __builtin_bswap32(v);
}

static inline u32 mix(u32 x)
{
	x ^= x >> 16;
	x *= 0x45d9f3bu;
	x ^= x >> 16;
	return x;
}

/* classify() from the IP header at off on; inlined into it twice, so that for frames without a VLAN tag off is constant */
static inline __attribute__((always_inline)) void classify_l3(struct frame *f, u32 et, u32 off, u32 dir_up,
							      u32 tops_entry, struct meta *m)
{
	u32 n, l4 = 0, proto = 0, paylen = 0, hk = 0, sport = 0, dport = 0, sa, da;

	if (et == 0x0800) {
		u32 ihl = (fb(f, off) & 0xf) * 4, tot = fbe16(f, off + 2), frag = fbe16(f, off + 6) & 0x3fff;

		if ((fb(f, off) >> 4) != 4 || ihl < 20 || off + ihl + 20 > 4 * PW || off + ihl > f->len)
			return;
		m->ip = 4;
		m->l3 = off;
		m->flags |= fb(f, off + 1) & PF_ECN;
		sa = fbe32(f, off + 12);
		da = fbe32(f, off + 16);
		hk = dir_up ? sa : da;
		if (dir_up && tops_entry)
			hk = 0x80000000u | tops_entry;
		if (!frag) {
			proto = fb(f, off + 9);
			l4 = off + ihl;
			paylen = tot > ihl ? tot - ihl : 0;
		}
	} else if (et == 0x86dd) {
		if ((fb(f, off) >> 4) != 6 || off + 40 > f->len)
			return;
		m->ip = 6;
		m->l3 = off;
		m->flags |= PF_V6 | ((fb(f, off + 1) >> 4) & PF_ECN);
		sa = fbe32(f, off + 8) ^ fbe32(f, off + 12) ^ fbe32(f, off + 16) ^ fbe32(f, off + 20);
		da = fbe32(f, off + 24) ^ fbe32(f, off + 28) ^ fbe32(f, off + 32) ^ fbe32(f, off + 36);
		hk = dir_up ? sa : da;
		proto = fb(f, off + 6);		/* no extension headers: anything else is not TCP here */
		l4 = off + 40;
		paylen = fbe16(f, off + 4);
	} else {
		return;
	}
	m->host = mix(hk) % AQM_NHOST;
	if ((proto == 6 || proto == 17) && l4 + 4 <= 4 * PW && l4 + 4 <= f->len) {
		sport = fbe16(f, l4);
		dport = fbe16(f, l4 + 2);
	}
	n = mix(sa ^ mix(da ^ proto) ^ ((sport << 16) | dport));
	m->flow = n % AQM_NFLOW;
	m->sig = n >> 16;
	if (proto != 6 && proto != 17)
		return;
	if (proto == 6 && l4 + 20 <= 4 * PW && l4 + 20 <= f->len) {
		u32 doff, flags, o, ok = 1;

		if (paylen > 60)	/* more than any TCP header: it carries data */
			return;
		doff = (fb(f, l4 + 12) >> 4) * 4;
		flags = fb(f, l4 + 13);
		if (doff < 20 || paylen != doff || flags != 0x10 || l4 + doff > 4 * PW || l4 + doff > f->len)
			return;
		/* options: only EOL, NOP and timestamps keep it filterable (no SACK, no window scale changes) */
		for (o = l4 + 20; o < l4 + doff;) {
			u32 k = fb(f, o);

			if (k == 0)
				break;
			if (k == 1) {
				o++;
				continue;
			}
			if (k == 8 && o + 10 <= l4 + doff && fb(f, o + 1) == 10) {
				o += 10;
				continue;
			}
			ok = 0;
			break;
		}
		if (ok) {
			m->flags |= PF_PACK;
			m->ack = fbe32(f, l4 + 8);
		}
	}
}

/*
 * classify_l3() for IPv4 without a VLAN tag and without IP options, which nearly all frames are. The fields lie at
 * fixed places then and come out of whole words, without the bookkeeping of fw(). A frame longer than a TCP/IP header
 * with all its options is not looked at as a pure ACK (classify_l3() goes by the IP length alone, which only differs
 * for a frame with a trailer). TCP options other than none or NOP, NOP, timestamps go the long way. The unit tests
 * compare both ways. Only for frames of 60 bytes and more: the fields up to the TCP flags are inside the frame then.
 */
static inline __attribute__((always_inline)) void classify_v4(struct frame *f, u32 w3, u32 dir_up, u32 tops_entry,
							       struct meta *m)
{
	u32 b = f->base, w5 = rdw(b + 20), w6 = rdw(b + 24), w7 = rdw(b + 28), w8 = rdw(b + 32);
	u32 sa = __builtin_bswap32(w6 >> 16 | w7 << 16), da = __builtin_bswap32(w7 >> 16 | w8 << 16);
	u32 hk = dir_up ? sa : da, proto = 0, ports = 0, n, w4, w10, w11, tot, doff;

	m->ip = 4;
	m->l3 = 14;
	m->flags = (w3 >> 24) & PF_ECN;
	if (dir_up && tops_entry)
		hk = 0x80000000u | tops_entry;
	m->host = mix(hk) % AQM_NHOST;
	if (!(w5 & 0xff3f)) {			/* not a fragment */
		proto = w5 >> 24;
		if (proto == 6 || proto == 17)	/* source port << 16 | destination port */
			ports = __builtin_bswap32(w8 >> 16 | rdw(b + 36) << 16);
	}
	n = mix(sa ^ mix(da ^ proto) ^ ports);
	m->flow = n % AQM_NFLOW;
	m->sig = n >> 16;
	if (proto != 6 || f->len > 14 + 20 + 60)
		return;
	w4 = fw(f, 4);
	tot = (w4 & 0xff) << 8 | (w4 >> 8 & 0xff);
	w11 = rdw(b + 44);
	doff = (w11 >> 20 & 0xf) * 4;
	if (doff < 20 || tot != 20 + doff || w11 >> 24 != 0x10)
		return;
	/* options other than a timestamp, or a timestamp that the frame does not hold: the long way decides */
	if (doff != 20 && (doff != 32 || f->len < 66 || rdw(b + 52) >> 16 != 0x0101 ||
			   (rdw(b + 56) & 0xffff) != 0x0a08)) {
		m->flags = 0;
		classify_l3(f, 0x0800, 14, dir_up, tops_entry, m);
		return;
	}
	w10 = rdw(b + 40);
	m->flags |= PF_PACK;
	m->ack = __builtin_bswap32(w10 >> 16 | w11 << 16);
}

/*
 * dir_up: the frame goes to the WAN (host = source address), else from it (host = destination). tops_entry: the
 * device stamped into the PPE entry by the kernel (1..63, 0 = none), used for IPv4 upload whose source is the WAN
 * address after NAT. foe: the FOE hash from RX w3.
 */
static inline void classify(struct frame *f, u32 dir_up, u32 tops_entry, u32 foe, struct meta *m)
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
	if (!n && f->len >= 60 && (fw(f, 3) & 0x00ffffff) == 0x00450008)
		classify_v4(f, fw(f, 3), dir_up, tops_entry, m);
	else if (!n)
		classify_l3(f, et, 14, dir_up, tops_entry, m);
	else
		classify_l3(f, et, off + 2, dir_up, tops_entry, m);
}

static inline void wrw(u32 addr, u32 v);	/* provided by the caller */

static inline void wb(u32 base, u32 off, u32 v)
{
	u32 a = base + (off & ~3u), sh = (off & 3) * 8;

	wrw(a, (rdw(a) & ~(0xffu << sh)) | ((v & 0xff) << sh));
}

static inline u32 rb(u32 base, u32 off)
{
	return (rdw(base + (off & ~3u)) >> ((off & 3) * 8)) & 0xff;
}

/* zeros behind the end of a short frame, up to to (64 at most), not what the buffer held before; f->len stays */
static inline void pad_head(struct frame *f, u32 to)
{
	u32 k = f->len / 4;

	if (f->len & 3) {
		f->w[k] = fw(f, k) & ((1u << (f->len & 3) * 8) - 1);
		wrw(f->base + 4 * k, f->w[k]);
		k++;
	}
	f->have &= (1u << k) - 1;
	for (; 4 * k < to; k++)
		wrw(f->base + 4 * k, 0);
}

/* is the head at base one that set_ce() may mark: IPv4 or IPv6 at l3 as @v6 says, and ECT or CE already */
static inline u32 ce_fits(u32 base, u32 l3, u32 v6)
{
	u32 et = (rb(base, l3 - 2) << 8) | rb(base, l3 - 1);

	if (v6)
		return et == 0x86dd && (rb(base, l3) >> 4) == 6 && (rb(base, l3 + 1) & 0x30);
	return et == 0x0800 && (rb(base, l3) >> 4) == 4 && (rb(base, l3 + 1) & 3);
}

/* set the ECN field of the frame at base (IP header at l3) to CE; IPv4 header checksum by RFC 1624 */
static inline void set_ce(u32 base, u32 l3, u32 v6)
{
	if (v6) {
		wb(base, l3 + 1, rb(base, l3 + 1) | 0x30);
	} else {
		u32 tos = rb(base, l3 + 1), m = (rb(base, l3) << 8) | tos, m2 = m | 3, hc, sum;

		if ((tos & 3) == 3)
			return;
		hc = (rb(base, l3 + 10) << 8) | rb(base, l3 + 11);
		sum = (~hc & 0xffff) + (~m & 0xffff) + m2;
		sum = (sum & 0xffff) + (sum >> 16);
		sum = (sum & 0xffff) + (sum >> 16);
		hc = ~sum & 0xffff;
		wb(base, l3 + 1, tos | 3);
		wb(base, l3 + 10, hc >> 8);
		wb(base, l3 + 11, hc & 0xff);
	}
}

#endif
