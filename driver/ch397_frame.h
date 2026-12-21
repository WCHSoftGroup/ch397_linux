/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Pure framing arithmetic for the ch397 USB Ethernet driver.
 * No kernel dependencies, so tests/test_frame.c can exercise it in userspace.
 */
#ifndef _CH397_FRAME_H
#define _CH397_FRAME_H

#define CH397_ETH_MIN   60   /* minimum Ethernet frame without FCS */
#define CH397_ETH_MAX   1514 /* maximum untagged frame without FCS */
#define CH397_VLAN_HLEN 4
#define CH397_FCS_LEN   4
#define CH397_OVERHEAD  8    /* USB header in front of every frame, TX and RX */

/*
 * TX: compute the length field written into the 8-byte header and the total
 * USB transfer length for a frame of @len bytes. Returns -1 if the frame is
 * larger than the hardware accepts (the caller must drop it).
 *
 * Total transfers of exactly 512 or 1024 bytes are grown by 4 so the bulk
 * transfer never ends on a 512-byte packet boundary (no ZLP needed); the
 * length field grows by the same 4 bytes, as in the V1.5 driver.
 */
static inline int ch397_tx_lengths(unsigned int len, int vlan,
				   unsigned int *packet_len, unsigned int *total)
{
	unsigned int max = CH397_ETH_MAX + (vlan ? CH397_VLAN_HLEN : 0);
	unsigned int plen, tot;

	if (len > max)
		return -1;

	plen = len < CH397_ETH_MIN ? CH397_ETH_MIN : len;
	tot = (plen + CH397_OVERHEAD + 3) & ~3u;
	if (tot == 512 || tot == 1024) {
		tot += 4;
		plen += 4;
	}

	*packet_len = plen;
	*total = tot;
	return 0;
}

/*
 * RX: validate the length field of a received header. @has_fcs means the
 * device counts the trailing FCS in that field (the 1a86:e396 profile).
 * Returns the frame length to hand to the stack (FCS removed), or -1.
 */
static inline int ch397_rx_frame_len(unsigned int header, int has_fcs)
{
	unsigned int fcs = has_fcs ? CH397_FCS_LEN : 0;

	if (header < CH397_ETH_MIN + fcs ||
	    header > CH397_ETH_MAX + CH397_VLAN_HLEN + fcs)
		return -1;

	return (int)(header - fcs);
}

/*
 * 1a86:e396 at 100 Mb: transmit workaround ("nibble shift").
 *
 * Fault (measured on a Cisco 2960-X, 2026-12-22): at 100 Mb the chip's
 * transmit stream is one nibble out of step. The wire carries the chip's
 * nibbles minus the very first one, plus one zero nibble after the chip's FCS.
 * A link partner that assembles bytes from the start of the stream never sees
 * the SFD byte 0xd5 and silently ignores every frame. 10 Mb is not affected.
 *
 * Workaround: hand the chip
 *
 *	[salt][4 steering bytes][0x55 x 8][d | frame shifted by a nibble | 0]
 *
 * The partner then sees more preamble, an SFD, the real frame, one extra byte
 * and, as FCS, the last 7 nibbles of the chip's own FCS plus the stray zero
 * nibble. The salt and steering bytes depend only on the frame length; they
 * leave the chip's CRC register in the one state that makes that FCS valid.
 *
 * Only correct for link partners that assemble bytes from the start of the
 * stream; the driver keeps a switch to turn it off.
 */
#define CH397_SHIFT_PRE      8                       /* 0x55 bytes in front of the shifted SFD */
#define CH397_SHIFT_STEER    5                       /* salt + 4 steering bytes */
#define CH397_SHIFT_HEAD     (CH397_SHIFT_STEER + CH397_SHIFT_PRE)
#define CH397_SHIFT_OVERHEAD (CH397_SHIFT_HEAD + 1)  /* buffer = frame + 14 bytes */
/*
 * Largest frame in shift mode. One byte more and the USB transfer is 1536
 * bytes, which ends on a 512-byte packet boundary and stalls the chip; from
 * 1514 on the partner, who sees one byte more than was sent, counts a giant.
 */
#define CH397_SHIFT_ETH_MAX  1510
#define CH397_SHIFT_MTU      (CH397_SHIFT_ETH_MAX - 14)

/* CRC-32 (reflected, 0xedb88320) one nibble at a time, forwards and backwards */
static const unsigned int ch397_crc4[16] = {
	0x00000000, 0x1db71064, 0x3b6e20c8, 0x26d930ac, 0x76dc4190, 0x6b6b51f4, 0x4db26158, 0x5005713c,
	0xedb88320, 0xf00f9344, 0xd6d6a3e8, 0xcb61b38c, 0x9b64c2b0, 0x86d3d2d4, 0xa00ae278, 0xbdbdf21c,
};
/* index of the table entry whose top nibble is i */
static const unsigned char ch397_crc4_rev[16] = { 0, 1, 3, 2, 6, 7, 5, 4, 13, 12, 14, 15, 11, 10, 8, 9 };

static inline unsigned int ch397_crc_fwd(unsigned int s, unsigned int nib)
{
	return (s >> 4) ^ ch397_crc4[(s ^ nib) & 15];
}

static inline unsigned int ch397_crc_back(unsigned int s, unsigned int nib)
{
	unsigned int i = ch397_crc4_rev[s >> 28];

	return (((s ^ ch397_crc4[i]) << 4) & 0xffffffffu) | (i ^ nib);
}

/*
 * CRC difference wanted at the end of the frame, so that after the chip's FCS
 * and the stray zero nibble the partner's CRC register holds the good-frame
 * residue 0xdebb20e3: K = back^9(residue ^ fwd(residue, 0)).
 */
#define CH397_SHIFT_K 0x00f93446u

/*
 * Salt + steering bytes for one frame length. @d is CH397_SHIFT_K run
 * backwards over the frame's 2 * len + 1 nibbles (see ch397_shift_table()).
 */
static inline void ch397_shift_steer(unsigned int d, unsigned char out[CH397_SHIFT_STEER])
{
	unsigned int want = 0xffffffffu ^ d, salt, i, s, t;
	unsigned char idx[8], nib[10];

	/* register wanted in front of the fake preamble: undo SFD nibble and preamble */
	want = ch397_crc_back(want, 13);
	for (i = 0; i < 2 * CH397_SHIFT_PRE; i++)
		want = ch397_crc_back(want, 5);

	for (salt = 0; salt < 256; salt++) {
		s = ch397_crc_fwd(ch397_crc_fwd(0xffffffffu, salt & 15), salt >> 4);
		/* the 8 nibbles that take s to want: table indices backwards, data forwards */
		for (t = want, i = 0; i < 8; i++) {
			idx[i] = ch397_crc4_rev[t >> 28];
			t = ((t ^ ch397_crc4[idx[i]]) << 4) & 0xffffffffu;
		}
		nib[0] = salt & 15;
		nib[1] = salt >> 4;
		for (i = 0; i < 8; i++) {
			nib[2 + i] = (s ^ idx[7 - i]) & 15;
			s = (s >> 4) ^ ch397_crc4[idx[7 - i]];
		}
		/*
		 * The partner pairs nibbles one step out of phase: (1,2) (3,4) ...
		 * (9, first preamble nibble). None may read as the SFD byte 0xd5.
		 */
		for (i = 1; i < 9; i += 2)
			if (nib[i] == 5 && nib[i + 1] == 13)
				break;
		if (i < 9)
			continue;
		for (i = 0; i < CH397_SHIFT_STEER; i++)
			out[i] = nib[2 * i] | nib[2 * i + 1] << 4;
		return;
	}
	/* not reached: 256 salts give 256 different steering words */
	for (i = 0; i < CH397_SHIFT_STEER; i++)
		out[i] = 0;
}

/* Fill @tbl[len] for every frame length 0..@max_len. */
static inline void ch397_shift_table(unsigned char (*tbl)[CH397_SHIFT_STEER], unsigned int max_len)
{
	unsigned int d = ch397_crc_back(CH397_SHIFT_K, 0), len;

	for (len = 0; len <= max_len; len++) {
		ch397_shift_steer(d, tbl[len]);
		d = ch397_crc_back(ch397_crc_back(d, 0), 0);
	}
}

/*
 * TX lengths in shift mode. The frame is zero-padded to @inner_len before it
 * is encoded: to the Ethernet minimum, and by 4 more bytes where the plain
 * driver would grow the transfer (512 or 1024 bytes in total), because bytes
 * added after encoding would move the FCS the partner sees.
 */
static inline int ch397_tx_shift_lengths(unsigned int len, unsigned int *inner_len,
					 unsigned int *packet_len, unsigned int *total)
{
	unsigned int inner, tot;

	if (len > CH397_SHIFT_ETH_MAX)
		return -1;

	inner = len < CH397_ETH_MIN ? CH397_ETH_MIN : len;
	tot = (inner + CH397_SHIFT_OVERHEAD + CH397_OVERHEAD + 3) & ~3u;
	if (tot == 512 || tot == 1024) {
		inner += 4;
		tot += 4;
	}

	*inner_len = inner;
	*packet_len = inner + CH397_SHIFT_OVERHEAD;
	*total = tot;
	return 0;
}

/*
 * Encode @len frame bytes, zero-padded to @inner_len, into @out
 * (@inner_len + CH397_SHIFT_OVERHEAD bytes). @steer is tbl[inner_len].
 */
static inline void ch397_shift_encode(const unsigned char *frame, unsigned int len, unsigned int inner_len,
				      const unsigned char steer[CH397_SHIFT_STEER], unsigned char *out)
{
	unsigned int i, prev = 13, cur;	/* prev: the nibble carried into the next byte, first the SFD's d */

	for (i = 0; i < CH397_SHIFT_STEER; i++)
		*out++ = steer[i];
	for (i = 0; i < CH397_SHIFT_PRE; i++)
		*out++ = 0x55;
	for (i = 0; i < inner_len; i++) {
		cur = i < len ? frame[i] : 0;
		*out++ = prev | (cur & 15) << 4;
		prev = cur >> 4;
	}
	*out = prev;	/* high nibble 0: the spare nibble */
}

#endif /* _CH397_FRAME_H */
