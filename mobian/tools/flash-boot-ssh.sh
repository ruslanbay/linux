#!/bin/sh
# SPDX-License-Identifier: GPL-2.0
# flash-boot-ssh.sh IMG "what": write a BOOT image on the Galaxy S9 from its running VibeOS (root over ssh,
# HOST, default root@10.66.9.1 on the USB network), as flash-boot.sh does from TWRP: logged with its undo in
# LOG (default ./WRITES.log) first, sha256 checked on the phone before and after, BOOT found by its GPT name,
# then a clean reboot (reboot-mode writes "normal": S-Boot boots BOOT).
set -eu
IMG=${1:?IMG}; WHAT=${2:?what}
LOG=${LOG:-./WRITES.log}
SSH="ssh -o BatchMode=yes -o ConnectTimeout=5 ${HOST:-root@10.66.9.1}"
H=$(sha256sum < "$IMG" | cut -d' ' -f1); N=$(stat -c %s "$IMG")
B=$($SSH 'readlink -f /dev/disk/by-partlabel/BOOT')
[ "$B" = /dev/sda10 ] || { echo "BOOT is $B, not /dev/sda10" >&2; exit 1; }
[ "$($SSH 'blockdev --getsize64 /dev/sda10')" = "$N" ] || { echo "the image is not BOOT's size" >&2; exit 1; }
OLD=$($SSH 'sha256sum /dev/sda10' | cut -d' ' -f1)
echo "$(date -Iseconds) WRITE BOOT (sda10) from VibeOS over ssh: $(basename "$IMG") $H: $WHAT | undo: write the previous BOOT (sha256 $OLD) back, or your stock BOOT.img from TWRP" >> "$LOG"
$SSH 'cat > /run/boot-new.img' < "$IMG"
[ "$($SSH 'sha256sum /run/boot-new.img' | cut -d' ' -f1)" = "$H" ] || { echo "copy on the phone does not match" >&2; exit 1; }
$SSH 'blockdev --setrw /dev/sda10 && dd if=/run/boot-new.img of=/dev/sda10 bs=4M conv=fsync status=none && echo 3 > /proc/sys/vm/drop_caches && rm /run/boot-new.img'
R=$($SSH 'sha256sum /dev/sda10' | cut -d' ' -f1)
[ "$R" = "$H" ] || { echo "BOOT reads back $R" >&2; echo "$(date -Iseconds) BOOT read back $R, NOT $H" >> "$LOG"; exit 2; }
echo "$(date -Iseconds) BOOT (sda10) read back = $H" >> "$LOG"
echo "written $H, rebooting $(date +%T)"
$SSH 'systemctl reboot' || true
