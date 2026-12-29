#!/bin/sh
# SPDX-License-Identifier: GPL-2.0
# make-boot.sh OUT.img: the Galaxy S9's BOOT image (after the Galaxy S20 FE's make-boot.sh):
#   header, DT table  your phone's stock BOOT's (STOCK_BOOT: the BOOT.img you backed up from it)
#   kernel            the shim with U-Boot (build-ubshim.sh of UB's u-boot.bin), zero-padded to 4 MiB, then
#                     the FIT (starlte-fit.its): Image.gz of KB's Image (initramfs built in) and its DTB. S-Boot
#                     runs this slot where it read it (the address moves from image to image), so the shim finds
#                     the FIT at its own address + 4 MiB and leaves that address for U-Boot (starlte-ubshim.S).
#                     The arm64 header's image_size is set to the whole slot.
#   ramdisk           a 512-byte stub. S-Boot loads the ramdisk at 0x89000000 and its own DTB at 0x8a000000 after
#                     it: a FIT there is cut at 16 MiB (a 25 MB one failed its hash). FIT_IN=ramdisk puts
#                     the FIT back there, for FITs under 16 MiB.
# zero-padded to BOOT's 55 MiB by mkboot-starlte.py, which checks its id formula against the stock BOOT (and
# against TWRP=IMG, a TWRP image for the S9, if given).
#   KB          the kernel's build directory (O=): arch/arm64/boot/Image and dts/exynos/exynos9810-starlte.dtb
#   UB          U-Boot's build directory (build.sh's OUT/build): u-boot.bin and tools/mkimage
#   STOCK_BOOT  the phone's own stock BOOT.img
set -eu
K=$(cd "$(dirname "$0")" && pwd)
OUT=${1:?OUT.img}
KB=${KB:?KB: the kernel build directory}
UB=${UB:?UB: the U-Boot build directory}
STOCK_BOOT=${STOCK_BOOT:?STOCK_BOOT: your stock BOOT.img}
IMG=$KB/arch/arm64/boot/Image
DTB=$KB/arch/arm64/boot/dts/exynos/exynos9810-starlte.dtb
MK=$UB/tools/mkimage
[ ! -e "$OUT" ] || { echo "$OUT exists: move it aside first" >&2; exit 1; }
export SOURCE_DATE_EPOCH=${SOURCE_DATE_EPOCH:-$(stat -c %Y "$IMG")}
W=$(mktemp -d "${TMPDIR:-/tmp}/starlte-boot.XXXXXX")
trap 'rm -rf "$W"' EXIT
gzip -9 -n -c "$IMG" > "$W/Image.gz"
cp "$DTB" "$W/exynos9810-starlte.dtb"
cp "$K/starlte-fit.its" "$W/"
(cd "$W" && "$MK" -f starlte-fit.its starlte.itb > mkimage.log) || { cat "$W/mkimage.log" >&2; exit 1; }
"$K/build-ubshim.sh" "$UB/u-boot.bin" "$W/shim.bin" > "$W/shim.log"
grep -q 'payload at +0x1000 matches' "$W/shim.log" || { cat "$W/shim.log" >&2; exit 1; }
FO=$((0x400000))
if [ "${FIT_IN:-kernel}" = kernel ]; then
	[ "$(stat -c %s "$W/shim.bin")" -le $((FO - 0x100000)) ] || { echo "shim.bin too big for the FIT at +4 MiB" >&2; exit 1; }
	{ cat "$W/shim.bin"; head -c $((FO - $(stat -c %s "$W/shim.bin"))) /dev/zero; cat "$W/starlte.itb"; } > "$W/kernel.bin"
	{ printf 'starlte: the FIT is in the kernel slot, 4 MiB in\n'; head -c 512 /dev/zero; } | head -c 512 > "$W/ramdisk.bin"
	tail -c +$((FO + 1)) "$W/kernel.bin" | cmp -s - "$W/starlte.itb" || { echo "FIT not at +4 MiB" >&2; exit 1; }
	python3 -I -c 'import os, struct, sys
f = open(sys.argv[1], "r+b"); n = os.path.getsize(sys.argv[1]); f.seek(16); f.write(struct.pack("<Q", (n + 0xffff) & ~0xffff))' "$W/kernel.bin"
else
	[ "$(stat -c %s "$W/starlte.itb")" -lt $((0x1000000)) ] || { echo "FIT over 16 MiB: S-Boot's DTB at 0x8a000000 overwrites it" >&2; exit 1; }
	cp "$W/shim.bin" "$W/kernel.bin"; cp "$W/starlte.itb" "$W/ramdisk.bin"
fi
python3 -I "$K/mkboot-starlte.py" "$STOCK_BOOT" "$W/kernel.bin" "$W/ramdisk.bin" "$OUT.part" \
	${TWRP:+--check "$TWRP"}
mv "$OUT.part" "$OUT"
echo "$OUT: $(sha256sum < "$OUT" | cut -d' ' -f1), kernel $(cat "$KB/include/config/kernel.release"), FIT $(stat -c %s "$W/starlte.itb") bytes in the ${FIT_IN:-kernel} slot, U-Boot $(sha256sum < "$UB/u-boot.bin" | cut -c1-16)"
