#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 pulpoff <40654959+pulpoff@users.noreply.github.com>
#
# starlte/make-boot.sh OUT.img: the Galaxy S9's BOOT image for VibeOS (after the bring-up kit's make-boot.sh):
#   header, DT table  the stock BOOT's (STARLTE_STOCK_BOOT: G960FXXUHFVG4's boot.img): its addresses, os_version,
#                     name and command line, and the DT table S-Boot picks the board's revision from
#   kernel            the shim with U-Boot (build-ubshim.sh of STARLTE_UBOOT, U-Boot's u-boot.bin; its menu:
#                     VibeOS, TWRP, kernel log, A55 cores only, download mode), zero-padded to 4 MiB, then the FIT
#                     (starlte-fit.its): Image.gz of STARLTE_KBUILD's Image, the release initramfs built in
#                     (starlte/build-initramfs.sh), and its DTB. The arm64 header's image_size covers the slot.
#   ramdisk           a 512-byte stub
# zero-padded to BOOT's 55 MiB by mkboot-starlte.py, which checks its id formula against the stock image and
# STARLTE_TWRP's. check-boot.py then holds the result to its inputs. Tools: MKIMAGE (U-Boot's mkimage), and
# aarch64-linux-gnu-gcc, -ld, -objcopy for the shim.
set -eu
T=$(cd "$(dirname "$0")" && pwd)
OUT=${1:?OUT.img}
KB=${STARLTE_KBUILD:?set STARLTE_KBUILD: the release kernel build directory}
STOCK=${STARLTE_STOCK_BOOT:?set STARLTE_STOCK_BOOT: the stock BOOT image}
UB=${STARLTE_UBOOT:?set STARLTE_UBOOT: U-Boot u-boot.bin}
TW=${STARLTE_TWRP:?set STARLTE_TWRP: TWRP 3.7.0_9-0 for starlte (its id checks the formula)}
MK=${MKIMAGE:?set MKIMAGE: U-Boot mkimage}
IMG=$KB/arch/arm64/boot/Image
DTB=$KB/arch/arm64/boot/dts/exynos/exynos9810-starlte.dtb
[ ! -e "$OUT" ] || { echo "$OUT exists: move it aside first" >&2; exit 1; }
export SOURCE_DATE_EPOCH=${SOURCE_DATE_EPOCH:-$(stat -c %Y "$IMG")}
W=$(mktemp -d "${TMPDIR:-/tmp}/starlte-boot.XXXXXX")
trap 'rm -rf "$W"' EXIT
gzip -9 -n -c "$IMG" > "$W/Image.gz"
cp "$DTB" "$W/exynos9810-starlte.dtb"
cp "$T/starlte-fit.its" "$W/"
(cd "$W" && "$MK" -f starlte-fit.its starlte.itb > mkimage.log) || { cat "$W/mkimage.log" >&2; exit 1; }
"$T/build-ubshim.sh" "$UB" "$W/shim.bin" > "$W/shim.log"
grep -q 'payload at +0x1000 matches' "$W/shim.log" || { cat "$W/shim.log" >&2; exit 1; }
FO=$((0x400000))
[ "$(stat -c %s "$W/shim.bin")" -le $((FO - 0x100000)) ] || { echo "shim.bin too big for the FIT at +4 MiB" >&2; exit 1; }
{ cat "$W/shim.bin"; head -c $((FO - $(stat -c %s "$W/shim.bin"))) /dev/zero; cat "$W/starlte.itb"; } > "$W/kernel.bin"
{ printf 'starlte: the FIT is in the kernel slot, 4 MiB in\n'; head -c 512 /dev/zero; } | head -c 512 > "$W/ramdisk.bin"
tail -c +$((FO + 1)) "$W/kernel.bin" | cmp -s - "$W/starlte.itb" || { echo "FIT not at +4 MiB" >&2; exit 1; }
python3 -I -c 'import os, struct, sys
f = open(sys.argv[1], "r+b"); n = os.path.getsize(sys.argv[1]); f.seek(16); f.write(struct.pack("<Q", (n + 0xffff) & ~0xffff))' "$W/kernel.bin"
python3 -I "$T/mkboot-starlte.py" "$STOCK" "$W/kernel.bin" "$W/ramdisk.bin" "$OUT.part" --check "$TW"
mv "$OUT.part" "$OUT"
echo "$OUT: $(sha256sum < "$OUT" | cut -d' ' -f1), kernel $(cat "$KB/include/config/kernel.release"), FIT $(stat -c %s "$W/starlte.itb") bytes, U-Boot $(sha256sum < "$UB" | cut -c1-16)"
