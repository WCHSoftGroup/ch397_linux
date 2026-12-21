# e396shift.py: reference implementation of the 1a86:e396 100 Mb transmit workaround (closed form, no solver).
#
# Fault: at 100 Mb the chip behaves as if its transmit-enable were one nibble late. On the wire the chip's nibble stream loses its first
# nibble and gains a zero nibble after the chip's FCS. A link partner that assembles bytes from the start of the stream
# (Cisco 2960-X) therefore never sees the SFD byte 0xD5 and ignores the frame.
#
# Workaround: hand the chip   [salt][4 steering bytes][0x55 x PRE][D | frame shifted by one nibble | 0]
# The partner then sees: preamble, SFD, the real frame, one extra byte, and as FCS the last 7 nibbles of the chip's FCS
# plus the stray zero nibble. The steering bytes depend only on the frame length and make that FCS valid.
import struct, zlib
PRE = 8
POLY = 0xEDB88320
T4 = []
for _i in range(16):
    _c = _i
    for _ in range(4): _c = (_c >> 1) ^ POLY if _c & 1 else _c >> 1
    T4.append(_c)
REV4 = {t >> 28: i for i, t in enumerate(T4)}
assert len(REV4) == 16
def fwd(s, nib): return (s >> 4) ^ T4[(s ^ nib) & 15]                    # CRC register after one more nibble
def back(s, nib):                                                         # register before that nibble
    i = REV4[s >> 28]; return (((s ^ T4[i]) << 4) & 0xFFFFFFFF) | (i ^ nib)
def nibs(b): return [n for x in b for n in (x & 15, x >> 4)]
def pack(n): return bytes(n[i] | n[i + 1] << 4 for i in range(0, len(n), 2))
MAGIC = 0xDEBB20E3                                                        # register after a frame and its correct FCS
K = MAGIC ^ fwd(MAGIC, 0)
for _ in range(9): K = back(K, 0)
def head_for_length(n):
    """the 13 constant-per-length bytes that go in front, as a nibble list ending in the shifted SFD nibble D"""
    d = K
    for _ in range(2 * n + 1): d = back(d, 0)                             # (a driver keeps a table: one step per length)
    want = 0xFFFFFFFF ^ d                                                 # chip CRC register wanted where the frame starts
    for nb in [13] + [5] * (2 * PRE): want = back(want, nb)               # ... and so before the fake preamble
    for salt in range(256):
        s = 0xFFFFFFFF
        for nb in nibs(bytes([salt])): s = fwd(s, nb)
        # 4 steering bytes = 8 nibbles taking register s to `want`: run backwards to learn the table indices, then forwards
        idx = []; t = want
        for _ in range(8): i = REV4[t >> 28]; idx.append(i); t = ((t ^ T4[i]) << 4) & 0xFFFFFFFF
        st = []
        for i in reversed(idx): st.append((s ^ i) & 15); s = (s >> 4) ^ T4[i]
        assert s == want
        h = nibs(bytes([salt])) + st + [5] * (2 * PRE) + [13]
        if not any(h[i] == 5 and h[i + 1] == 13 for i in range(1, len(h) - 2, 2)): return h   # no earlier 0xD5 for the partner
    raise ValueError(n)
def encode(frame): return pack(head_for_length(len(frame)) + nibs(frame) + [0])
def partner_view(buf):                        # model of the wire as a byte-assembling partner sees it
    by = pack(nibs(buf + struct.pack("<I", zlib.crc32(buf)))[1:] + [0])
    return by[by.index(b"\xd5") + 1:]
def selftest():
    t = b"\xff" * 6 + b"\x02\x00\x00\x00\x00\x01\x88\xb5" + bytes(range(256)) * 6 + b"\xd5\x5d\x55\x0d\xd0" * 4
    for n in list(range(14, 140)) + [511, 512, 513, 1000, 1499, 1500, 1513, 1514, 1518]:
        f = t[:n]; r = partner_view(encode(f))
        assert len(encode(f)) == n + 14 and len(r) == n + 5 and r[:n] == f and zlib.crc32(r[:-4]) == struct.unpack("<I", r[-4:])[0], n
selftest()
if __name__ == "__main__":
    import sys
    if len(sys.argv) < 5:
        print("self-test passed. usage (root, raw socket): e396shift.py <interface> <count> <gap seconds> <frame size>...")
        sys.exit(0)
    import socket, sys, time
    ifc, cnt, gap = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
    s = socket.socket(socket.AF_PACKET, socket.SOCK_RAW); s.bind((ifc, 0))
    mac = bytes.fromhex(open("/sys/class/net/%s/address" % ifc).read().strip().replace(":", ""))
    for size in map(int, sys.argv[4:]):
        bufs = [encode(b"\xff" * 6 + mac + b"\x88\xb5" + (b"e396forge X=%04d n=%04d " % (size, i)).ljust(size - 14, b"\xd5")[:size - 14]) for i in range(cnt)]
        for b in bufs:
            s.send(b)
            if gap: time.sleep(gap)
        time.sleep(0.3)
    print("sent %d frames of each size: %s (gap %g s)" % (cnt, " ".join(sys.argv[4:]), gap))
