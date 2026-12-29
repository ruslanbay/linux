#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 pulpoff <40654959+pulpoff@users.noreply.github.com>
"""check-boot.py BOOT.img STOCK.img KBUILD INIT UBOOT: is BOOT.img the Galaxy S9's boot image to publish?

  - the stock image's header (addresses, os_version, name, command line) and DT table, its id SHA1(kernel,
    ramdisk, second, dt) right, zero-padded to BOOT's 57671680 bytes
  - the kernel slot: the shim, U-Boot (UBOOT, byte for byte) at +0x1000, the FIT 4 MiB in; the ramdisk the stub
  - the FIT: its kernel (gzip) is KBUILD's Image byte for byte, its fdt KBUILD's exynos9810-starlte.dtb, each
    hash right, load and entry 0xa0000000
  - the initramfs built into that Image (KBUILD/usr/initramfs_data.cpio, uncompressed, found inside the Image):
    its /init is INIT byte for byte; no ssh keys, no dropbear, no kexec, no firmware but the regulatory database
Prints "ok: ..." and "FAIL: ..." lines; exit 1 on any FAIL.
"""
import gzip, hashlib, struct, sys

boot, stock, kb, initf, ubf = sys.argv[1:6]
fails = 0
def ok(m): print('ok: ' + m)
def fail(m):
    global fails; fails += 1; print('FAIL: ' + m)
def sha(b): return hashlib.sha256(b).hexdigest()

def parse(d):
    if d[:8] != b'ANDROID!': return None
    ks, ka, rs, ra, ss, sa, ta, ps, dts, osv = struct.unpack_from('<10I', d, 8)
    pg = lambda n: (n + ps - 1) // ps * ps
    o = ps; k = d[o:o + ks]; o += pg(ks); r = d[o:o + rs]; o += pg(rs); s = d[o:o + ss]; o += pg(ss)
    t = d[o:o + dts]; o += pg(dts)
    return dict(ps=ps, k=k, r=r, s=s, dt=t, end=o, id=d[576:608], hdr=d[:ps])
def img_id(k, r, s, dt):
    h = hashlib.sha1()
    for b in (k, r, s, dt): h.update(b); h.update(struct.pack('<I', len(b)))
    return h.digest() + b'\0' * 12

B = open(boot, 'rb').read(); S = open(stock, 'rb').read()
b = parse(B); s = parse(S)
if b is None: fail('not an Android boot image'); sys.exit(1)
(ok if len(B) == 57671680 else fail)(f'{len(B)} bytes (BOOT is 57671680)')
hb, hs = bytearray(b['hdr']), bytearray(s['hdr'])
for h in (hb, hs):
    h[8:12] = h[16:20] = b'\0' * 4; h[576:608] = b'\0' * 32
(ok if hb == hs else fail)("the header is the stock image's (but the kernel and ramdisk sizes and the id)")
(ok if b['dt'] == s['dt'] and b['dt'][:4] == b'DTBH' else fail)(f"the DT table is the stock image's ({len(s['dt'])} bytes)")
(ok if img_id(b['k'], b['r'], b['s'], b['dt']) == b['id'] else fail)('the id is SHA1(kernel, ramdisk, second, dt)')
(ok if B[b['end']:].count(0) == len(B) - b['end'] else fail)(f"zeros after the image ({len(B) - b['end']} bytes)")
(ok if len(b['r']) == 512 and b['r'].startswith(b'starlte: the FIT is in the kernel slot') else fail)('the ramdisk is the 512-byte stub')

K = b['k']; UB = open(ubf, 'rb').read()
(ok if K[56:60] == b'ARM\x64' and struct.unpack_from('<Q', K, 8)[0] == 0x80000 else fail)('the shim has an arm64 header, text_offset 0x80000')
(ok if K[0x1000:0x1000 + len(UB)] == UB else fail)(f'U-Boot at +0x1000 is {ubf} ({sha(UB)[:16]})')
for w in (b'starlte.debug', b'bootmenu_1=TWRP'):
    (ok if w in UB else fail)(f"U-Boot's environment has {w.decode()}")
F = K[0x400000:]

# the FIT: a flattened devicetree; the nodes under /images, their properties
def fdt(d):
    magic, total, off_s, off_str = struct.unpack_from('>IIII', d, 0)
    assert magic == 0xd00dfeed
    nodes, path, o = {}, [], off_s
    while True:
        tok = struct.unpack_from('>I', d, o)[0]; o += 4
        if tok == 1:
            e = d.index(b'\0', o); path.append(d[o:e].decode()); o = (e + 4) & ~3
            nodes.setdefault('/'.join(path), {})
        elif tok == 2: path.pop()
        elif tok == 3:
            ln, no = struct.unpack_from('>II', d, o); o += 8
            e = d.index(b'\0', off_str + no); name = d[off_str + no:e].decode()
            nodes['/'.join(path)][name] = d[o:o + ln]; o = (o + ln + 3) & ~3
        elif tok == 4: continue
        elif tok == 9: return nodes, total
try:
    N, total = fdt(F)
    ok(f'the FIT ({total} bytes) is 4 MiB into the kernel slot')
except Exception as e:
    fail(f'no FIT 4 MiB into the kernel slot ({e})'); print(f'== {fails} failures'); sys.exit(1)
img = open(f'{kb}/arch/arm64/boot/Image', 'rb').read()
dtb = open(f'{kb}/arch/arm64/boot/dts/exynos/exynos9810-starlte.dtb', 'rb').read()
kn, fn = N.get('/images/kernel', {}), N.get('/images/fdt', {})
for nm, node, want in (('kernel', kn, None), ('fdt', fn, dtb)):
    data = node.get('data', b'')
    h = N.get(f'/images/{nm}/hash', {})
    (ok if h.get('algo') == b'sha256\0' and h.get('value') == hashlib.sha256(data).digest() else fail)(f"the FIT's {nm} hash")
(ok if kn.get('compression') == b'gzip\0' and gzip.decompress(kn.get('data', b'')) == img else fail)(
    f"the FIT's kernel is {kb}'s Image ({len(img)} bytes, {sha(img)[:16]})")
(ok if fn.get('data') == dtb else fail)(f"the FIT's fdt is {kb}'s exynos9810-starlte.dtb ({sha(dtb)[:16]})")
(ok if kn.get('load') == kn.get('entry') == struct.pack('>I', 0xa0000000) else fail)('load and entry 0xa0000000')

# the initramfs (newc), built in uncompressed
cp = open(f'{kb}/usr/initramfs_data.cpio', 'rb').read()
(ok if cp[:6] == b'070701' and img.find(cp) >= 0 else fail)(f'the initramfs ({len(cp)} bytes, uncompressed newc) is inside the Image')
files, o = {}, 0
while o + 110 <= len(cp):
    h = cp[o:o + 110]
    if h[:6] != b'070701': break
    mode, fsize, nsize = int(h[14:22], 16), int(h[54:62], 16), int(h[94:102], 16)
    name = cp[o + 110:o + 110 + nsize - 1].decode(); o = (o + 110 + nsize + 3) & ~3
    data = cp[o:o + fsize]; o = (o + fsize + 3) & ~3
    if name == 'TRAILER!!!': break
    files[name.lstrip('./') or '.'] = (mode, data)
init = open(initf, 'rb').read()
(ok if files.get('init', (0, b''))[1] == init else fail)(f'its /init is {initf} ({sha(init)[:16]})')
bad = [n for n in files if any(w in n for w in ('.ssh', 'authorized_keys', 'dropbear', 'kexec'))]
bad += [n for n in files if n.startswith('lib/firmware/') and n not in ('lib/firmware/regulatory.db', 'lib/firmware/regulatory.db.p7s')]
(ok if not bad else fail)('no ssh keys, dropbear, kexec or firmware but the regulatory database' + (f': {bad}' if bad else ''))
if 'lib/firmware/regulatory.db' in files and 'lib/firmware/regulatory.db.p7s' in files:
    ok(f"the regulatory database is in it (regulatory.db {sha(files['lib/firmware/regulatory.db'][1])[:16]})")
else:
    fail('no regulatory.db and .p7s in it (cfg80211 is built in)')
print(f'== {fails} failures, {len(files)} entries in the initramfs')
sys.exit(1 if fails else 0)
