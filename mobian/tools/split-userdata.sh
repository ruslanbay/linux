#!/bin/sh
# SPDX-License-Identifier: GPL-2.0
# split-userdata.sh PHASE: the Galaxy S9's 20 GiB 'linux' partition, cut from the end of USERDATA, from TWRP
# over adb (run on the PC). The tool is VibeOS's installer tool s10e-part with a --data option
# (s10e-part-data-option.diff), as the S10e's install does it: it shrinks only the last partition
# and adds one behind it, checks everything (CRCs, layout, backup table) before writing, writes the
# backup table first and the primary last, reads both back from the storage and tells the kernel.
#   check            read-only: TWRP, battery, /data not mounted, the GPT is your backup's, the tool's plan
#   apply GPT-WRITE  the GPT write (USERDATA #25 1697152-15614335 -> 1697152-10371327, linux #26
#                    10371328-15614335), then the read-back checks
#   format WIPE-ANDROID   TWRP's own Format Data (USERDATA's new ext4, 20 KiB left for the crypto
#                    footer as TWRP's fstab says: length=-20480): Android's data is gone
#   verify           read-only, after "adb reboot recovery": the 26-entry GPT as TWRP's kernel sees it,
#                    /data mounts in TWRP at the new size
#   undo GPT-RESTORE the stock GPT back from your backup (sda's first and last 64 blocks), then reboot to
#                    TWRP and "format WIPE-ANDROID" again for a 53.1 GiB USERDATA
# The numbers are the 64 GB SM-G960F's with the stock PIT (sda: 15616000 blocks of 4096); "check" refuses
# any other plan. Every write is logged in LOG (default ./WRITES.log), with its undo, before it is made.
#   ADB_SERIAL  the phone's adb serial
#   BACKUP      your backup folder (default ./backup): sda-gpt-head.bin and sda-gpt-tail.bin, taken first
#   TOOL        s10e-part for arm64, static, built from VibeOS's image/src/s10e-part.c with the diff
set -eu
K=$(cd "$(dirname "$0")" && pwd)
A="adb -s ${ADB_SERIAL:?ADB_SERIAL}"
BACKUP=${BACKUP:-./backup}
TOOL=${TOOL:?TOOL: s10e-part built with s10e-part-data-option.diff}
LOG=${LOG:-./WRITES.log}
TOOL_SHA=$(sha256sum < "$TOOL" | cut -d' ' -f1)
HEAD_SHA=$(sha256sum < "$BACKUP/sda-gpt-head.bin" | cut -d' ' -f1)
TAIL_SHA=$(sha256sum < "$BACKUP/sda-gpt-tail.bin" | cut -d' ' -f1)
TAIL_LBA=15615936	# sda has 15616000 blocks of 4096; the last 64
W=${W:-./split}; mkdir -p "$W"
log() { echo "$(date -Iseconds) $*" >> "$LOG"; echo "$*"; }
sh_() { timeout "${T:-60}" $A shell "$@" | tr -d '\r'; }
die() { echo "split: $*" >&2; exit 1; }

twrp_ok() { [ "$(timeout 20 $A get-state 2>/dev/null)" = recovery ] || die "the S9 is not in TWRP (adb)"; }
gpt_sums() {	# the GPT blocks as the storage holds them now: "HEADSHA TAILSHA"
	sh_ "dd if=/dev/block/sda bs=4096 count=64 2>/dev/null | sha256sum | cut -d' ' -f1;
	     dd if=/dev/block/sda bs=4096 skip=$TAIL_LBA count=64 2>/dev/null | sha256sum | cut -d' ' -f1" | tr '\n' ' '
}
pull_gpt() {	# $1: a name; both GPT ends to W, checked by gptcheck.py
	sh_ "dd if=/dev/block/sda bs=4096 count=64 of=/tmp/gpt-head.bin 2>/dev/null; dd if=/dev/block/sda bs=4096 skip=$TAIL_LBA count=64 of=/tmp/gpt-tail.bin 2>/dev/null"
	timeout 60 $A pull /tmp/gpt-head.bin "$W/$1-head.bin" > /dev/null
	timeout 60 $A pull /tmp/gpt-tail.bin "$W/$1-tail.bin" > /dev/null
	rm -f "$W/$1.img"; truncate -s 63963136000 "$W/$1.img"
	dd if="$W/$1-head.bin" of="$W/$1.img" conv=notrunc status=none
	dd if="$W/$1-tail.bin" of="$W/$1.img" bs=4096 seek=$TAIL_LBA conv=notrunc status=none
	python3 -I "$K/gptcheck.py" "$W/$1.img"
}
push_tool() {
	timeout 60 $A push "$TOOL" /tmp/s10e-part > /dev/null
	[ "$(sh_ 'chmod 755 /tmp/s10e-part; sha256sum /tmp/s10e-part' | cut -d' ' -f1)" = "$TOOL_SHA" ] || die "pushed tool differs"
}

case ${1:-} in
check)
	twrp_ok
	echo "battery: $(sh_ 'cat /sys/class/power_supply/battery/capacity')%, $(sh_ 'cat /sys/class/power_supply/battery/status')"
	sh_ 'mount' | grep -q ' /data ' && die "/data is mounted in TWRP: unmount it first (Mount screen, or: adb shell umount /data)"
	[ "$(sh_ 'ls /dev/block/sda26 2>/dev/null')" = "" ] || die "sda26 exists already"
	[ "$(gpt_sums)" = "$HEAD_SHA $TAIL_SHA " ] || die "the GPT is not your backup's (sums: $(gpt_sums))"
	echo "GPT = $BACKUP/sda-gpt-head.bin and -tail.bin"
	push_tool
	sh_ '/tmp/s10e-part --data USERDATA plan /dev/block/sda 20' | tee "$W/plan.txt"
	grep -qx 'userdata (#25): 1697152-15614335 -> 1697152-10371327 (33.1 GiB)' "$W/plan.txt" &&
	grep -qx 'linux    (#26): 10371328-15614335 (20.0 GiB)' "$W/plan.txt" || die "the plan is not the 64 GB SM-G960F's"
	echo "check: ok, nothing written" ;;
apply)
	[ "${2:-}" = GPT-WRITE ] || die "apply needs the word GPT-WRITE"
	sh "$0" check
	log "WRITE GPT of sda (UFS LU 0) of the Galaxy S9 from TWRP with s10e-part ($TOOL_SHA) --data USERDATA apply /dev/block/sda 20: USERDATA #25 1697152-15614335 -> 1697152-10371327, new linux #26 10371328-15614335 (4 KiB LBAs); primary LBA 1-2 and backup LBA 15615995-15615999 change | undo: split-userdata.sh undo GPT-RESTORE (dd $BACKUP/sda-gpt-head.bin to LBA 0-63 and $BACKUP/sda-gpt-tail.bin to LBA $TAIL_LBA-15615999 from TWRP), reboot to TWRP, Format Data; or the stock firmware with its PIT (re-partition) in Odin"
	T=120 sh_ '/tmp/s10e-part --data USERDATA apply /dev/block/sda 20; echo "exit $?"' | tee "$W/apply.txt"
	grep -qx 'exit 0' "$W/apply.txt" || { log "GPT apply did NOT exit 0: $(tr '\n' ' ' < "$W/apply.txt")"; exit 1; }
	pull_gpt after
	echo "sda26 in TWRP's kernel: $(sh_ 'blockdev --getsize64 /dev/block/sda26') bytes (want 21475360768)"
	log "GPT written: $(grep -E '^(created|exists)' "$W/apply.txt"); read back: $(python3 -I "$K/gptcheck.py" "$W/after.img" | head -1)" ;;
format)
	[ "${2:-}" = WIPE-ANDROID ] || die "format needs the word WIPE-ANDROID"
	twrp_ok
	log "FORMAT USERDATA (sda25) of the Galaxy S9 with TWRP's Format Data (twrp format data: ext4, length=-20480): Android's data and internal storage erased | undo: none for the data (Android's encrypted data cannot be kept by any split); Android sets up again on its next boot"
	T=600 sh_ 'twrp format data' | tail -5
	sh_ 'dd if=/dev/block/sda25 bs=1024 skip=1 count=1 2>/dev/null' > "$W/ud-sb.bin" || true
	python3 -I -c 'import struct,sys;s=open(sys.argv[1],"rb").read();print("USERDATA ext4" if struct.unpack_from("<H",s,0x38)[0]==0xef53 else "USERDATA not ext4", struct.unpack_from("<I",s,4)[0], "blocks (want 8674171)")' "$W/ud-sb.bin"
	log "USERDATA formatted: $(python3 -I -c 'import struct,sys;s=open(sys.argv[1],"rb").read();print(hex(struct.unpack_from("<H",s,0x38)[0]), struct.unpack_from("<I",s,4)[0], "blocks")' "$W/ud-sb.bin")" ;;
verify)
	twrp_ok
	pull_gpt verify
	echo "TWRP's kernel: $(sh_ 'ls /dev/block/sda25 /dev/block/sda26 | tr "\n" " "; for p in sda25 sda26; do blockdev --getsize64 /dev/block/$p; done | tr "\n" " "')"
	sh_ 'twrp mount data > /dev/null 2>&1; mount | grep " /data "; df -h /data | tail -1' ;;
undo)
	[ "${2:-}" = GPT-RESTORE ] || die "undo needs the word GPT-RESTORE"
	twrp_ok
	log "WRITE GPT of sda back to the stock table from TWRP: $BACKUP/sda-gpt-head.bin (LBA 0-63, $HEAD_SHA) and $BACKUP/sda-gpt-tail.bin (LBA $TAIL_LBA-15615999, $TAIL_SHA) | undo: split-userdata.sh apply GPT-WRITE"
	timeout 60 $A push "$BACKUP/sda-gpt-head.bin" /tmp/ > /dev/null; timeout 60 $A push "$BACKUP/sda-gpt-tail.bin" /tmp/ > /dev/null
	[ "$(sh_ 'sha256sum /tmp/sda-gpt-head.bin /tmp/sda-gpt-tail.bin' | cut -d' ' -f1 | tr '\n' ' ')" = "$HEAD_SHA $TAIL_SHA " ] || die "pushed copies differ"
	sh_ "sync; dd if=/tmp/sda-gpt-tail.bin of=/dev/block/sda bs=4096 seek=$TAIL_LBA count=64 conv=fsync 2>&1 | tail -1;
	     dd if=/tmp/sda-gpt-head.bin of=/dev/block/sda bs=4096 count=64 conv=fsync 2>&1 | tail -1; sync; blockdev --flushbufs /dev/block/sda"
	[ "$(gpt_sums)" = "$HEAD_SHA $TAIL_SHA " ] && log "stock GPT back (read back = your backup); next: adb reboot recovery, then format WIPE-ANDROID" || log "stock GPT write: read back differs ($(gpt_sums))" ;;
*)	sed -n '2,24p' "$0"; exit 1 ;;
esac
