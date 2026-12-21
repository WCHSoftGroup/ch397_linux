/* Userspace tests for driver/ch397_frame.h: cc -Wall -Werror -I driver tests/test_frame.c && ./a.out */
#include <stdio.h>
#include "ch397_frame.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

/* The V1.5 tx_fixup arithmetic, kept verbatim as the reference model. */
static void v15(unsigned int skb_len, int vlan, unsigned int *pl, unsigned int *tot)
{
	unsigned int len = skb_len, max = vlan ? 1518 : 1514;
	len = len < max ? len : max;
	if (len < 60) len = 60;
	*pl = len; len += 8; len = (len + 3) & 0xFFFFFFFC;
	if (len == 512 || len == 1024) { len += 4; *pl += 4; }
	*tot = len;
}

/* ---- e396 nibble-shift workaround: reference model of the wire and of a byte-assembling link partner ---- */
static unsigned int crc32_bits(const unsigned char *p, unsigned int n)	/* plain bitwise CRC-32, as the chip appends it */
{
	unsigned int s = 0xffffffffu, i, k;

	for (i = 0; i < n; i++)
		for (s ^= p[i], k = 0; k < 8; k++)
			s = s & 1 ? (s >> 1) ^ 0xedb88320u : s >> 1;
	return ~s;
}

/*
 * What the partner assembles from a chip buffer: the chip appends its FCS, the
 * wire loses the first nibble and gains a zero nibble at the end. Returns the
 * number of bytes after the first 0xd5, copied to @out, or -1 without an SFD.
 */
static int partner_view(const unsigned char *buf, unsigned int n, unsigned char *out)
{
	static unsigned char chip[2048], wire[2048];
	unsigned int fcs = crc32_bits(buf, n), i, k;

	for (i = 0; i < n; i++)
		chip[i] = buf[i];
	for (i = 0; i < 4; i++)
		chip[n + i] = fcs >> (8 * i);
	chip[n + 4] = 0;	/* supplies the stray zero nibble */
	for (i = 0; i < n + 4; i++)
		wire[i] = chip[i] >> 4 | (chip[i + 1] & 15) << 4;
	for (i = 0; i < n + 4; i++)
		if (wire[i] == 0xd5) {
			for (k = i + 1; k < n + 4; k++)
				out[k - i - 1] = wire[k];
			return n + 4 - i - 1;
		}
	return -1;
}

static unsigned char shift_tbl[CH397_SHIFT_ETH_MAX + 1][CH397_SHIFT_STEER];

static void test_shift(void)
{
	static unsigned char frame[1600], buf[1700], got[1700];
	static const unsigned char k60[] = { 0x00, 0x66, 0x16, 0x82, 0xdf }, k300[] = { 0x00, 0x07, 0x2d, 0xcc, 0x03 },
		k1500[] = { 0x00, 0x1b, 0xec, 0x40, 0xe3 },
		tricky[] = { 0xd5, 0x5d, 0x55, 0x0d, 0xd0 };
	unsigned int len, inner, pl, tot, i, seed = 12345, k, pass;
	int n;

	/* the constant: K = back^9(residue ^ fwd(residue, 0)) */
	k = 0xdebb20e3u ^ ch397_crc_fwd(0xdebb20e3u, 0);
	for (i = 0; i < 9; i++)
		k = ch397_crc_back(k, 0);
	CHECK(k == CH397_SHIFT_K);
	CHECK(ch397_crc_back(ch397_crc_fwd(0x12345678u, 9), 9) == 0x12345678u);

	ch397_shift_table(shift_tbl, CH397_SHIFT_ETH_MAX);
	/* steering bytes of the Python reference that was validated on hardware (tools/e396shift.py) */
	for (i = 0; i < 5; i++)
		CHECK(shift_tbl[60][i] == k60[i] && shift_tbl[300][i] == k300[i] && shift_tbl[1500][i] == k1500[i]);

	for (pass = 0; pass < 3; pass++)
		for (len = 14; len <= CH397_SHIFT_ETH_MAX; len++) {
			for (i = 0; i < len; i++) {	/* random, then bytes that look like preamble and SFD */
				seed = seed * 1103515245u + 12345u;
				frame[i] = pass == 0 ? seed >> 16 : pass == 1 ? tricky[i % 5] : 0xd5u;
			}
			CHECK(ch397_tx_shift_lengths(len, &inner, &pl, &tot) == 0);
			CHECK(inner >= CH397_ETH_MIN && inner >= len && inner <= CH397_SHIFT_ETH_MAX);
			CHECK(pl == inner + CH397_SHIFT_OVERHEAD && tot >= pl + CH397_OVERHEAD && tot < pl + CH397_OVERHEAD + 4);
			CHECK(tot % 4 == 0 && tot % 512 != 0);	/* never ends on a USB packet boundary */
			ch397_shift_encode(frame, len, inner, shift_tbl[inner], buf);
			n = partner_view(buf, pl, got);
			CHECK(n == (int)inner + 5);	/* frame, one extra byte, FCS */
			if (n != (int)inner + 5)
				continue;
			for (i = 0; i < inner; i++)
				if (got[i] != (i < len ? frame[i] : 0))
					break;
			CHECK(i == inner);
			k = crc32_bits(got, inner + 1);	/* the partner's FCS check */
			CHECK(got[inner + 1] == (k & 255) && got[inner + 2] == (k >> 8 & 255) &&
			      got[inner + 3] == (k >> 16 & 255) && got[inner + 4] == k >> 24);
			CHECK(inner + 1 + CH397_FCS_LEN <= 1518);	/* what the partner counts: never a giant */
		}
	CHECK(ch397_tx_shift_lengths(CH397_SHIFT_ETH_MAX, &inner, &pl, &tot) == 0 && tot == 1532);
	CHECK(ch397_tx_shift_lengths(CH397_SHIFT_ETH_MAX + 1, &inner, &pl, &tot) == -1);
	/* the two transfers the plain driver would grow after the fact */
	CHECK(ch397_tx_shift_lengths(487, &inner, &pl, &tot) == 0 && inner == 491 && tot == 516);
	CHECK(ch397_tx_shift_lengths(1002, &inner, &pl, &tot) == 0 && inner == 1006 && tot == 1028);
}

int main(void)
{
	test_shift();

	unsigned int sizes[] = { 14, 42, 59, 60, 64, 128, 256, 500, 503, 504, 505, 508, 512, 516, 600,
				 1000, 1012, 1013, 1016, 1017, 1024, 1028, 1514 };
	unsigned int i, pl, tot, rpl, rtot;

	/* TX: identical to V1.5 for every in-range size, untagged and tagged */
	for (i = 0; i < sizeof(sizes) / sizeof(sizes[0]); i++)
		for (int vlan = 0; vlan < 2; vlan++) {
			CHECK(ch397_tx_lengths(sizes[i], vlan, &pl, &tot) == 0);
			v15(sizes[i], vlan, &rpl, &rtot);
			CHECK(pl == rpl && tot == rtot);
			CHECK(tot % 4 == 0 && tot != 512 && tot != 1024);   /* never a 512-multiple: no ZLP */
			CHECK(tot >= pl + CH397_OVERHEAD);                   /* header + payload fit */
		}
	/* hardware-confirmed cases (2026-12-21): 60 -> 68-byte transfer, 1000 -> 1008 */
	CHECK(ch397_tx_lengths(60, 0, &pl, &tot) == 0 && pl == 60 && tot == 68);
	CHECK(ch397_tx_lengths(1000, 0, &pl, &tot) == 0 && pl == 1000 && tot == 1008);
	CHECK(ch397_tx_lengths(504, 0, &pl, &tot) == 0 && pl == 508 && tot == 516);
	/* VLAN max accepted, oversize rejected (V1.5 truncated silently with a negative pad) */
	CHECK(ch397_tx_lengths(1518, 1, &pl, &tot) == 0 && pl == 1518);
	CHECK(ch397_tx_lengths(1515, 0, &pl, &tot) == -1);
	CHECK(ch397_tx_lengths(1519, 1, &pl, &tot) == -1);

	/* RX, default profile: unchanged V1.5 limits [60, 1518] */
	CHECK(ch397_rx_frame_len(0x30, 0) == -1);   /* the "Bad Header Length: 0x30" case stays rejected */
	CHECK(ch397_rx_frame_len(59, 0) == -1 && ch397_rx_frame_len(60, 0) == 60);
	CHECK(ch397_rx_frame_len(1518, 0) == 1518 && ch397_rx_frame_len(1519, 0) == -1);
	/* RX, e396 profile: length counts FCS; 64-byte BPDU -> 60 bytes to the stack */
	CHECK(ch397_rx_frame_len(0x40, 1) == 60);
	CHECK(ch397_rx_frame_len(63, 1) == -1 && ch397_rx_frame_len(0x30, 1) == -1);
	CHECK(ch397_rx_frame_len(1522, 1) == 1518 && ch397_rx_frame_len(1523, 1) == -1);
	CHECK(ch397_rx_frame_len(0, 1) == -1 && ch397_rx_frame_len(0xFFFFFFFFu, 1) == -1);

	printf("%s (%d failures)\n", fails ? "FAILED" : "all tests passed", fails);
	return fails != 0;
}
