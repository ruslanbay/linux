# SPDX-License-Identifier: GPL-2.0
# gptcheck.py IMG [SS]: an independent check of a GPT (primary and backup): signatures, header and entry
# CRCs, the two tables' entries the same, partitions inside the usable range, sorted and not overlapping.
import sys, struct, zlib
img, ss = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 4096
f = open(img, "rb")
def rd(lba, n=1): f.seek(lba * ss); return f.read(n * ss)
def hdr(lba):
    h = rd(lba)
    sig, rev, hsz, hcrc, _, cur, alt, first, last, guid, elba, nent, esz, ecrc = struct.unpack_from("<8sIIIIQQQQ16sQIII", h)
    assert sig == b"EFI PART", "signature at %d" % lba
    z = bytearray(h[:hsz]); z[16:20] = b"\0\0\0\0"
    assert zlib.crc32(z) == hcrc, "header crc at %d" % lba
    ents = rd(elba, (nent * esz + ss - 1) // ss)[:nent * esz]
    assert zlib.crc32(ents) == ecrc, "entries crc at %d" % lba
    return dict(cur=cur, alt=alt, first=first, last=last, guid=guid, ents=ents, esz=esz, nent=nent)
p = hdr(1); b = hdr(p["alt"])
assert b["ents"] == p["ents"] and b["guid"] == p["guid"] and (b["first"], b["last"]) == (p["first"], p["last"])
parts = []
for i in range(p["nent"]):
    e = p["ents"][i * p["esz"]:(i + 1) * p["esz"]]
    if e[:16] == b"\0" * 16: continue
    s, t = struct.unpack_from("<QQ", e, 32)
    name = e[56:128].decode("utf-16-le").rstrip("\0")
    parts.append((s, t, i + 1, name))
parts.sort()
for (s, t, n, name), nxt in zip(parts, parts[1:] + [None]):
    assert p["first"] <= s <= t <= p["last"], name
    if nxt: assert t < nxt[0], "overlap %s %s" % (name, nxt[3])
print("GPT ok: primary and backup (LBA %d) agree, %d partitions, usable %d-%d" % (p["alt"], len(parts), p["first"], p["last"]))
for s, t, n, name in parts[-3:]:
    print("  #%d %-10s %d-%d (%.2f GiB)" % (n, name, s, t, (t - s + 1) * ss / 2**30))
