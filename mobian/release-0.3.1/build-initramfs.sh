#!/bin/sh
# starlte/build-initramfs.sh OUT: the Galaxy S9's initramfs, as a tree for the kernel to build in
# (CONFIG_INITRAMFS_SOURCE="OUT/root OUT/extra.list", with INITRAMFS_ROOT_UID/GID the builder's, squashed to root).
# S-Boot loads only BOOT, whose kernel slot holds U-Boot and the FIT: the initramfs is inside the kernel.
#   OUT/root        /init (starlte/init), busybox (static), e2fsck and resize2fs with every library they need
#                   (readelf NEEDED, recursively); root's passwd/shadow (no password: a shell starts only when there
#                   is no root to boot, see starlte/init). No SSH, no key, no kexec, no vendor firmware
#   OUT/extra.list  the device nodes the kernel creates in it (console, null)
# The binaries come from Debian's arm64 packages in STARLTE_INITRAMFS_DEBS (a directory of .debs: busybox-static,
# e2fsprogs and their libraries), unpacked into OUT/debs-root.
# REGDB_FROM=SYSTEM.img: wireless-regdb's upstream-signed regulatory.db and .p7s from that system image (read with
# debugfs, checked against the package's md5sums); without it, REGDB_DIR=DIR: the same two files from DIR, checked
# against the sums named in REGDB_SUMS ("MD5  regulatory.db" lines of wireless-regdb's md5sums). The built-in
# cfg80211 reads them before the root is there (without them Wi-Fi starts in the world domain).
set -eu
T=$(cd "$(dirname "$0")/.." && pwd)
[ ! -f "$T/local.conf" ] || . "$T/local.conf"
OUT=${1:?OUT}
DEBS=${STARLTE_INITRAMFS_DEBS:?set STARLTE_INITRAMFS_DEBS: a directory of the arm64 .debs (busybox-static, e2fsprogs, libraries)}
CC=${CROSS_COMPILE:-aarch64-linux-gnu-}
mkdir -p "$OUT"; OUT=$(cd "$OUT" && pwd)
D=$OUT/debs-root R=$OUT/root
rm -rf "${D:?}" "${R:?}"; mkdir -p "$D"
for p in busybox-static e2fsprogs libext2fs2t64 libcom-err2 libblkid1 libuuid1 libc6; do
	set -- "$DEBS"/${p}_*_arm64.deb
	[ -f "$1" ] && [ $# = 1 ] || { echo "not one ${p}_*_arm64.deb in $DEBS" >&2; exit 1; }
	dpkg-deb -x "$1" "$D"
	echo "$(sha256sum < "$1" | cut -d' ' -f1)  $(basename "$1")"
done > "$OUT/debs.sha256"
mkdir -p "$R/bin" "$R/usr/sbin" "$R/usr/bin" "$R/usr/lib/aarch64-linux-gnu" "$R/lib" "$R/etc" "$R/dev" "$R/root"
cp "$D/usr/bin/busybox" "$R/bin/busybox"
file "$R/bin/busybox" | grep -q 'statically linked' || { echo "busybox is not the static one (busybox-static)" >&2; exit 1; }
for a in blockdev devmem mkfifo telnetd udhcpd switch_root setsid; do
	"$R/bin/busybox" --list 2>/dev/null | grep -qx $a || qemu-aarch64 "$R/bin/busybox" --list | grep -qx $a ||
		{ echo "busybox has no $a" >&2; exit 1; }
done
install -m 755 "$T/starlte/init" "$R/init"
for f in e2fsck resize2fs; do cp "$D/usr/sbin/$f" "$R/usr/sbin/" 2>/dev/null || cp "$D/sbin/$f" "$R/usr/sbin/"; done
need() { ${CC}readelf -d "$1" 2>/dev/null | sed -n 's/.*Shared library: \[\(.*\)\]/\1/p'; }
lib() { for d in usr/lib/aarch64-linux-gnu lib/aarch64-linux-gnu; do [ -e "$D/$d/$1" ] && { echo "$D/$d/$1"; return; }; done; }
todo= done_=
for f in e2fsck resize2fs; do todo="$todo $(need "$R/usr/sbin/$f")"; done
while [ -n "$(echo $todo)" ]; do
	set -- $todo; l=$1; shift; todo="$*"
	case " $done_ " in *" $l "*) continue ;; esac
	done_="$done_ $l"
	f=$(lib "$l"); [ -n "$f" ] || { echo "no $l in $DEBS's packages" >&2; exit 1; }
	cp -L "$f" "$R/usr/lib/aarch64-linux-gnu/"
	todo="$todo $(need "$f")"
done
echo "libraries:$done_"
f=$(lib ld-linux-aarch64.so.1); [ -n "$f" ] || { echo "no ld-linux-aarch64.so.1" >&2; exit 1; }
cp -L "$f" "$R/usr/lib/aarch64-linux-gnu/ld-linux-aarch64.so.1"
ln -s ../usr/lib/aarch64-linux-gnu/ld-linux-aarch64.so.1 "$R/lib/ld-linux-aarch64.so.1"
ln -s ../usr/lib/aarch64-linux-gnu "$R/lib/aarch64-linux-gnu"
echo "root:x:0:0:root:/root:/bin/sh" > "$R/etc/passwd"
echo "root::0::::::" > "$R/etc/shadow"
echo "/bin/sh" > "$R/etc/shells"
ln -s /proc/mounts "$R/etc/mtab"
mkdir -p "$R/lib/firmware"
if [ -n "${REGDB_FROM:-}" ]; then
	DF=$(command -v debugfs || echo /sbin/debugfs)
	"$DF" -R "cat /var/lib/dpkg/info/wireless-regdb.md5sums" "$REGDB_FROM" 2> /dev/null > "$OUT/regdb.md5"
	for f in regulatory.db regulatory.db.p7s; do
		"$DF" -R "dump /usr/lib/firmware/$f-upstream $R/lib/firmware/$f" "$REGDB_FROM" 2> /dev/null
		m=$(awk -v p="usr/lib/firmware/$f-upstream" '$2 == p {print $1}' "$OUT/regdb.md5")
		[ -n "$m" ] && [ "$(md5sum < "$R/lib/firmware/$f" | cut -d' ' -f1)" = "$m" ] || { echo "$f-upstream: not wireless-regdb's" >&2; exit 1; }
	done
	rm -f "$OUT/regdb.md5"
elif [ -n "${REGDB_DIR:-}" ]; then
	for f in regulatory.db regulatory.db.p7s; do
		m=$(awk -v p="$f" '$2 == p {print $1}' "${REGDB_SUMS:?REGDB_DIR needs REGDB_SUMS}")
		[ -n "$m" ] && [ "$(md5sum < "$REGDB_DIR/$f" | cut -d' ' -f1)" = "$m" ] || { echo "$REGDB_DIR/$f: not the sum in $REGDB_SUMS" >&2; exit 1; }
		cp "$REGDB_DIR/$f" "$R/lib/firmware/$f"
	done
else
	echo "no REGDB_FROM or REGDB_DIR: the regulatory database is needed (cfg80211 is built in)" >&2; exit 1
fi
chmod 644 "$R/lib/firmware/regulatory.db" "$R/lib/firmware/regulatory.db.p7s"
echo "regulatory.db: wireless-regdb's upstream-signed copy, $(sha256sum < "$R/lib/firmware/regulatory.db" | cut -c1-16)"
printf 'nod /dev/console 600 0 0 c 5 1\nnod /dev/null 666 0 0 c 1 3\n' > "$OUT/extra.list"
# a release initramfs: nothing but these (no key, no SSH or kexec, no firmware but the regulatory database)
(cd "$R" && find . ! -type d | sort) > "$OUT/files.txt"
! grep -E '/\.ssh|authorized_keys|dropbear|kexec|/firmware/(brcm|.*\.(bin|hcd|fw|txt|blob))' "$OUT/files.txt" ||
	{ echo "the initramfs holds a file a release must not have" >&2; exit 1; }
echo "init $(sha256sum < "$R/init" | cut -c1-16), $(wc -l < "$OUT/files.txt") files, $(du -sh "$R" | cut -f1)"
