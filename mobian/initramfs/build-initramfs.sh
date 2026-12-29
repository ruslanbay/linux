#!/bin/sh
# SPDX-License-Identifier: GPL-2.0
# build-initramfs.sh DEBS OUT: the Galaxy S9's stage-1 initramfs, as a tree for the kernel to build in
# (CONFIG_INITRAMFS_SOURCE="OUT/root OUT/extra.list", INITRAMFS_ROOT_UID/GID = this user's, squashed to root).
# After the S20 FE's s20/build-initramfs.sh: S-Boot loads the boot image's ramdisk, which is the FIT U-Boot
# boots, so the initramfs is inside the kernel.
#   OUT/root        /init (init, next to this script), busybox (static), dropbear, kexec, e2fsck, resize2fs and every library they need
#                   (readelf NEEDED, recursively); root without a password; SSH_PUBKEY as root's authorized_keys
#                   (a developer's boot image: never publish it)
#   OUT/extra.list  the device nodes the kernel creates in it (console, null)
# DEBS: a directory of Debian trixie arm64 .debs (busybox-static, dropbear-bin, kexec-tools, e2fsprogs and their libraries).
set -eu
K=$(cd "$(dirname "$0")" && pwd)
DEBS=${1:?DEBS}
OUT=${2:?OUT}
CC=${CROSS_COMPILE:-aarch64-linux-gnu-}
mkdir -p "$OUT"; OUT=$(cd "$OUT" && pwd)
D=$OUT/debs-root R=$OUT/root
rm -rf "${D:?}" "${R:?}"; mkdir -p "$D"
for p in busybox-static dropbear-bin kexec-tools e2fsprogs; do
	ls "$DEBS"/${p}_*_arm64.deb > /dev/null 2>&1 || { echo "no ${p}_*_arm64.deb in $DEBS" >&2; exit 1; }
done
for f in "$DEBS"/*_arm64.deb; do dpkg-deb -x "$f" "$D"; done
(cd "$DEBS" && sha256sum *.deb) > "$OUT/debs.sha256"
mkdir -p "$R/bin" "$R/usr/sbin" "$R/usr/bin" "$R/usr/lib/aarch64-linux-gnu" "$R/lib" "$R/etc" "$R/dev" "$R/root"
cp "$D/usr/bin/busybox" "$R/bin/busybox"
file "$R/bin/busybox" | grep -q 'statically linked' || { echo "busybox is not the static one (busybox-static)" >&2; exit 1; }
install -m 755 "$K/init" "$R/init"
cp "$D/usr/sbin/dropbear" "$D/usr/sbin/kexec" "$R/usr/sbin/"
# the root's check and growth (stage 2b): e2fsck, resize2fs
for f in e2fsck resize2fs; do cp "$D/usr/sbin/$f" "$R/usr/sbin/" 2>/dev/null || cp "$D/sbin/$f" "$R/usr/sbin/"; done
need() { ${CC}readelf -d "$1" 2>/dev/null | sed -n 's/.*Shared library: \[\(.*\)\]/\1/p'; }
lib() { for d in usr/lib/aarch64-linux-gnu lib/aarch64-linux-gnu; do [ -e "$D/$d/$1" ] && { echo "$D/$d/$1"; return; }; done; }
todo= done_=
for f in dropbear kexec e2fsck resize2fs; do todo="$todo $(need "$R/usr/sbin/$f")"; done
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
if [ -n "${SSH_PUBKEY:-}" ]; then
	mkdir -p "$R/root/.ssh"
	cp "$SSH_PUBKEY" "$R/root/.ssh/authorized_keys"
	chmod 700 "$R/root/.ssh"; chmod 600 "$R/root/.ssh/authorized_keys"
	echo "root/.ssh/authorized_keys from $SSH_PUBKEY (a developer's boot image: never publish it)"
fi
# FIRMWARE: a tree for /lib/firmware, for drivers built in that probe before the root is mounted (brcmfmac's
# BCM4361 files copied from your own phone's VENDOR partition: Samsung's files, never publish them)
if [ -n "${FIRMWARE:-}" ]; then
	mkdir -p "$R/lib/firmware"
	cp -R "$FIRMWARE/." "$R/lib/firmware/"
	find "$R/lib/firmware" -type d -exec chmod 755 {} +; find "$R/lib/firmware" -type f -exec chmod 644 {} +
	echo "lib/firmware from $FIRMWARE: $(cd "$R/lib/firmware" && find . -type f | sort | tr '\n' ' ')"
fi
printf 'nod /dev/console 600 0 0 c 5 1\nnod /dev/null 666 0 0 c 1 3\n' > "$OUT/extra.list"
echo "init $(sha256sum < "$R/init" | cut -c1-16), $(du -sh "$R" | cut -f1)"
