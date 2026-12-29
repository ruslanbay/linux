#!/bin/sh
# SPDX-License-Identifier: GPL-2.0
# build.sh [OUT]: U-Boot for the Galaxy S9 (starlte, SM-G960F), as the phone runs it: chiffathefox/u-boot
# (branch exynos9820) at dec4927b4ad5 with u-boot-starlte.patch, built with exynos9810_defconfig.
#   OUT/src     the patched tree (cloned from GitHub, or SRC=DIR: a copy of that commit's tree you already have)
#   OUT/build   the build: u-boot.bin for make-boot.sh (UB=OUT/build), and tools/mkimage
# Needs git, an aarch64-linux-gnu- cross compiler (CROSS_COMPILE= for another) and U-Boot's usual host
# build tools (bison, flex, swig, python3, libssl).
set -eu
K=$(cd "$(dirname "$0")" && pwd)
BASE=dec4927b4ad5b789b0854050096fc80250627de7
OUT=${1:-u-boot-starlte}
CC=${CROSS_COMPILE:-aarch64-linux-gnu-}
mkdir -p "$OUT"; OUT=$(cd "$OUT" && pwd)
if [ ! -d "$OUT/src" ]; then
	if [ -n "${SRC:-}" ]; then
		cp -a "$SRC" "$OUT/src"
	else
		git init -q "$OUT/src"
		git -C "$OUT/src" fetch -q --depth 1 https://github.com/chiffathefox/u-boot $BASE
		git -C "$OUT/src" checkout -q FETCH_HEAD
	fi
fi
cd "$OUT/src"
if git apply --check "$K/u-boot-starlte.patch" 2>/dev/null; then
	git apply "$K/u-boot-starlte.patch"
elif git apply -R --check "$K/u-boot-starlte.patch" 2>/dev/null; then
	echo "u-boot-starlte.patch is applied already"
else
	echo "u-boot-starlte.patch does not apply to $OUT/src: is it $BASE?" >&2; exit 1
fi
make O="$OUT/build" CROSS_COMPILE="$CC" exynos9810_defconfig
# as the phone's build: without mkeficapsule, a host tool for EFI capsules that needs GnuTLS's headers
scripts/config --file "$OUT/build/.config" --disable TOOLS_MKEFICAPSULE
make O="$OUT/build" CROSS_COMPILE="$CC" olddefconfig
make O="$OUT/build" CROSS_COMPILE="$CC" -j"$(nproc)"
ls -l "$OUT/build/u-boot.bin" "$OUT/build/tools/mkimage"
