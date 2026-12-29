#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Build a Galaxy S9 (starlte) BOOT image from the stock one (after the Galaxy S20 FE's mkboot-r8s.py).

Samsung header v0: page 2048, the header_version word holds the DT size, and the DT is a DTBH table
(dtbtool-exynos) after the second stage. Kept from the stock image: the addresses, os_version, name,
cmdline and the DT table (S-Boot picks the board's revision from it, fixes it up and passes it in x0).
Changed: the kernel (the shim with U-Boot), the ramdisk (the FIT U-Boot boots) and the id, which S-Boot
checks: SHA1 over kernel, ramdisk, second and dt, each followed by its size (u32 LE). Zero-padded to the
BOOT partition's size, which also clears the stock SEANDROIDENFORCE trailer.

mkboot-starlte.py stock-boot.img kernel ramdisk out.img [--pad BYTES] [--check IMG]...
--check: images whose id must come out right with this formula (the stock BOOT, TWRP), checked first.
"""
import argparse, hashlib, struct

def parse(d):
    assert d[:8] == b'ANDROID!', d[:8]
    ks, ka, rs, ra, ss, sa, ta, ps, dts, osv = struct.unpack_from('<10I', d, 8)
    pg = lambda n: (n + ps - 1) // ps * ps
    o = ps
    k = d[o:o + ks]; o += pg(ks)
    r = d[o:o + rs]; o += pg(rs)
    s = d[o:o + ss]; o += pg(ss)
    t = d[o:o + dts]; o += pg(dts)
    return dict(ps=ps, k=k, r=r, s=s, dt=t, end=o, id=d[576:608])

def img_id(k, r, s, dt):
    h = hashlib.sha1()
    for blob in (k, r, s, dt):
        h.update(blob); h.update(struct.pack('<I', len(blob)))
    return h.digest() + b'\0' * 12

ap = argparse.ArgumentParser()
ap.add_argument('stock'); ap.add_argument('kernel'); ap.add_argument('ramdisk'); ap.add_argument('out')
ap.add_argument('--pad', type=int, default=57671680)
ap.add_argument('--check', action='append', default=[])
a = ap.parse_args()

for c in [a.stock] + a.check:
    p = parse(open(c, 'rb').read())
    assert img_id(p['k'], p['r'], p['s'], p['dt']) == p['id'], f'{c}: the id formula does not give its id'
    print(f'{c}: id {p["id"][:20].hex()} = SHA1(kernel, ramdisk, second, dt)')

d = open(a.stock, 'rb').read()
st = parse(d)
ps = st['ps']
assert ps == 2048 and st['s'] == b'' and st['dt'][:4] == b'DTBH', (ps, len(st['s']), st['dt'][:4])
kernel = open(a.kernel, 'rb').read()
ramdisk = open(a.ramdisk, 'rb').read()
hdr = bytearray(d[:ps])
struct.pack_into('<I', hdr, 8, len(kernel))
struct.pack_into('<I', hdr, 16, len(ramdisk))
hdr[576:608] = img_id(kernel, ramdisk, b'', st['dt'])
pad = lambda b: b + b'\0' * ((-len(b)) % ps)
img = bytes(hdr) + pad(kernel) + pad(ramdisk) + pad(st['dt'])
assert len(img) <= a.pad, (len(img), a.pad)
img += b'\0' * (a.pad - len(img))
p = parse(img)
assert p['k'] == kernel and p['r'] == ramdisk and p['dt'] == st['dt'] and img_id(p['k'], p['r'], p['s'], p['dt']) == p['id']
open(a.out, 'wb').write(img)
print(f'{a.out}: {len(img)} bytes; kernel {len(kernel)}, ramdisk {len(ramdisk)}, dt {len(st["dt"])} (stock DTBH), '
      f'free {a.pad - p["end"]} bytes')
