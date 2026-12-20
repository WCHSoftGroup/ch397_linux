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

int main(void)
{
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
