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

#endif /* _CH397_FRAME_H */
