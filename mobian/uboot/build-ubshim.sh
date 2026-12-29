#!/bin/bash
# SPDX-License-Identifier: GPL-2.0
# build-ubshim.sh u-boot.bin out.bin: starlte-ubshim.S with U-Boot at +0x1000 (after the Galaxy S20 FE's)
set -eu
W=$(mktemp -d)
trap 'rm -rf "$W"' EXIT
aarch64-linux-gnu-gcc -DUBOOT_BIN="\"$(readlink -f "$1")\"" -x assembler-with-cpp \
	-c "$(dirname "$0")/starlte-ubshim.S" -o "$W/s.o"
aarch64-linux-gnu-ld -Ttext=0 "$W/s.o" -o "$W/s.elf"
aarch64-linux-gnu-objcopy -O binary "$W/s.elf" "$2"
aarch64-linux-gnu-objdump -d "$W/s.elf" | sed -n '/<_start>:/,/<payload>:/p' | head -60 > "$2.dis"
n=$(stat -c %s "$1")
cmp -s <(tail -c +4097 "$2" | head -c "$n") "$1" && echo "payload at +0x1000 matches $1"
python3 -I -c 'import struct,sys; d=open(sys.argv[1],"rb").read(64); t,s,f=struct.unpack_from("<QQQ",d,8); print("text_offset %#x image_size %d flags %#x magic %s" % (t,s,f,d[56:60]))' "$2"
ls -l "$2"
