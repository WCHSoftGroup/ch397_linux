#!/bin/sh
# Build ch397-dkms_<version>_all.deb from driver/. Needs dpkg-deb.
# usage: packaging/build-deb.sh [output directory]
set -e
cd "$(dirname "$0")/.."
V=$(sed -n 's/^PACKAGE_VERSION="\(.*\)"/\1/p' driver/dkms.conf)
out=$(cd "${1:-.}" && pwd)
t=$(mktemp -d)
trap 'rm -rf "$t"' EXIT
chmod 755 "$t"
mkdir -p "$t/DEBIAN" "$t/usr/src/ch397-$V" "$t/usr/share/doc/ch397-dkms"
cp driver/Makefile driver/ch397.c driver/ch397_frame.h driver/dkms.conf "$t/usr/src/ch397-$V/"
cp README.md E396-CH9151.md "$t/usr/share/doc/ch397-dkms/"

cat > "$t/DEBIAN/control" <<CONTROL
Package: ch397-dkms
Version: $V
Architecture: all
Section: kernel
Priority: optional
Depends: dkms (>= 3.0)
Recommends: linux-headers-generic | linux-headers-amd64 | linux-headers
Maintainer: aice09 <aice09@users.noreply.github.com>
Homepage: https://github.com/aice09/ch397_linux
Description: WCH ch397 USB Ethernet driver with 1a86:e396 (CH9151) fixes (DKMS)
 Out-of-tree driver for WCH USB 10/100 Ethernet adapters, with a workaround
 for the 1a86:e396 (CH9151) adapters that do not transmit at 100 Mb.
 Unofficial build; not a WCH release. DKMS rebuilds it for every kernel.
CONTROL

# The two scripts below are debhelper's dh_dkms templates with the names filled in.
cat > "$t/DEBIAN/postinst" <<POSTINST
#!/bin/sh
set -e
if [ "\$1" = configure ]; then
	/usr/lib/dkms/common.postinst ch397 $V /usr/share/ch397-dkms "" "\$2"
fi
POSTINST
cat > "$t/DEBIAN/prerm" <<PRERM
#!/bin/sh
set -e
case "\$1" in
remove|upgrade|deconfigure)
	if [ "\$(dkms status -m ch397 -v $V)" ]; then
		dkms remove -m ch397 -v $V --all
	fi
	;;
esac
PRERM
chmod 755 "$t/DEBIAN/postinst" "$t/DEBIAN/prerm"
find "$t/usr" -type d -exec chmod 755 {} +
find "$t/usr" -type f -exec chmod 644 {} +
dpkg-deb --root-owner-group --build "$t" "$out/ch397-dkms_${V}_all.deb"
