#!/bin/sh
# SPDX-License-Identifier: GPL-2.0
# flash-boot.sh IMG "what it is": write a BOOT image to the Galaxy S9's BOOT from TWRP (adb), read it back,
# log both in LOG (default ./WRITES.log) with the undo, then reboot (warm, from TWRP). BOOT only, by name.
#   ADB_SERIAL   the phone's adb serial (adb devices), so no other device is written
#   STOCK_BOOT   optional: your stock BOOT.img backup, whose sha256 goes into the log's undo line
set -eu
IMG=${1:?IMG}; WHAT=${2:?what}
A="adb -s ${ADB_SERIAL:?ADB_SERIAL}"
LOG=${LOG:-./WRITES.log}
SZ=57671680
STOCK=${STOCK_BOOT:+$(sha256sum < "$STOCK_BOOT" | cut -d' ' -f1)}
[ "$(stat -c %s "$IMG")" = $SZ ] || { echo "$IMG is not $SZ bytes" >&2; exit 1; }
H=$(sha256sum < "$IMG" | cut -d' ' -f1)
[ "$(timeout 20 $A get-state)" = recovery ] || { echo "the S9 is not in TWRP" >&2; exit 1; }
B=$(timeout 20 $A shell readlink -f /dev/block/by-name/BOOT | tr -d '\r')
[ "$B" = /dev/block/sda10 ] || { echo "BOOT is $B, not sda10" >&2; exit 1; }
N=$(basename "$IMG")
echo "$(date -Iseconds) WRITE BOOT (sda10) of the Galaxy S9 from TWRP with dd: $N (sha256 $H, $SZ bytes: $WHAT) | undo: from TWRP, adb push BOOT.img /tmp/ && dd if=/tmp/BOOT.img of=/dev/block/by-name/BOOT bs=1048576 && sync (your stock BOOT${STOCK:+, sha256 $STOCK}), or heimdall flash --BOOT BOOT.img in Download mode" >> "$LOG"
timeout 120 $A push "$IMG" /tmp/boot-next.img > /dev/null
P=$(timeout 60 $A shell sha256sum /tmp/boot-next.img | cut -d' ' -f1)
[ "$P" = "$H" ] || { echo "pushed copy is $P" >&2; echo "$(date -Iseconds) push of $N failed its check ($P): BOOT not written" >> "$LOG"; exit 1; }
R=$(timeout 120 $A shell "dd if=/tmp/boot-next.img of=$B bs=1048576 2>/dev/null; sync; echo 3 > /proc/sys/vm/drop_caches; blockdev --flushbufs $B; sha256sum $B" | cut -d' ' -f1)
if [ "$R" != "$H" ]; then
	echo "$(date -Iseconds) BOOT read back as $R, not $N: NOT rebooting" >> "$LOG"
	echo "BOOT read back as $R" >&2; exit 1
fi
echo "$(date -Iseconds) BOOT (sda10) written and read back: sha256 $H (= $N); reboot from TWRP (warm boot)" >> "$LOG"
timeout 20 $A reboot
echo "written $H, rebooting $(date +%T)"
