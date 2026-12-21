#!/usr/bin/env python3
# CH9151 "USB 10/100 LAN" (1a86:e396): the chip sometimes comes up with its bulk-OUT max packet
# length at 64 (full-speed size) while the bus runs high-speed with 512. The host's TX URBs then
# never complete (NETDEV WATCHDOG, tx_packets stays 0). Writing 512 back makes TX work.
# The ch397 driver in this tree does this itself at bind; this script is for adapters left on the
# stock cdc_ether driver. The write is RAM only (expect the fault back after a power cycle), so
# run it on each "add".
#
# usage: e396_fix_epsize.py [/dev/bus/usb/BBB/DDD ...]    (no arguments: every 1a86:e396 present)
# udev:  ACTION=="add", SUBSYSTEM=="usb", ENV{DEVTYPE}=="usb_device", ATTR{idVendor}=="1a86", \
#        ATTR{idProduct}=="e396", RUN+="/usr/local/sbin/e396_fix_epsize.py $devnode"
import ctypes, fcntl, glob, os, struct, sys

USBDEVFS_CONTROL = 0xC0185500
RD_REG, WR_REG = 0x11, 0x12
EP_MAXLEN = (0x40000648, 0x4000064C)  # undocumented; 0x200 on every working adapter, 0x40 on every stuck one


class Ctrl(ctypes.Structure):
    _fields_ = [("rt", ctypes.c_uint8), ("req", ctypes.c_uint8), ("val", ctypes.c_uint16), ("idx", ctypes.c_uint16),
                ("len", ctypes.c_uint16), ("timeout", ctypes.c_uint32), ("data", ctypes.c_void_p)]


def rd(fd, addr):
    b = ctypes.create_string_buffer(4)
    fcntl.ioctl(fd, USBDEVFS_CONTROL, Ctrl(0xC0, RD_REG, addr & 0xFFFF, addr >> 16, 4, 500, ctypes.cast(b, ctypes.c_void_p)))
    return struct.unpack("<I", b.raw)[0]


def wr(fd, addr, val):
    b = ctypes.create_string_buffer(struct.pack("<I", val), 4)
    fcntl.ioctl(fd, USBDEVFS_CONTROL, Ctrl(0x40, WR_REG, addr & 0xFFFF, addr >> 16, 4, 500, ctypes.cast(b, ctypes.c_void_p)))


def fix(node):
    fd = os.open(node, os.O_RDWR)
    try:
        for addr in EP_MAXLEN:
            v = rd(fd, addr)
            if v == 0x200:
                continue
            if v != 0x40:  # not a state we have seen: leave it alone
                print("%s: %08x = %08x, unexpected, not touched" % (node, addr, v))
                return 1
            wr(fd, addr, 0x200)
            if rd(fd, addr) != 0x200:
                print("%s: %08x did not take the write" % (node, addr))
                return 1
            print("%s: %08x 0x40 -> 0x200" % (node, addr))
        return 0
    finally:
        os.close(fd)


def present():
    for d in glob.glob("/sys/bus/usb/devices/*/idProduct"):
        d = os.path.dirname(d)
        r = lambda f: open(os.path.join(d, f)).read().strip()
        if r("idVendor") == "1a86" and r("idProduct") == "e396":
            yield "/dev/bus/usb/%03d/%03d" % (int(r("busnum")), int(r("devnum")))


if __name__ == "__main__":
    sys.exit(max([fix(n) for n in (sys.argv[1:] or present())], default=0))
