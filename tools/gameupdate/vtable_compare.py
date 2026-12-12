"""Slot-by-slot comparison of one virtual table in two game builds.

    python vtable_compare.py --db <file.sqlite> --a 250 --exe-a <exe> --vt-a 0x3649C50 --b 251 --exe-b <exe> [--vt-b 0x...] [--count 40]

The table of build B is found through the address index (same hash as the table of build A) unless --vt-b is given.
Every slot holds a pointer to a function; the function is named by its hash in the address table of its build, so
equal hashes in equal slots mean the slot order did not change. A slot whose function has no hash, or whose hash
differs, is marked; such a slot needs a look at the code (the compiler can fold identical functions, so a different
hash is not always a different function).
"""
import argparse
import os
import sqlite3
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from addr_index import PeImage, check_label  # noqa: E402


def hashes_at(con, label, rva):
    return [r[0] for r in con.execute('SELECT hash FROM sym_%s WHERE rva=? ORDER BY hash' % label, (rva,)).fetchall()]


def read_slots(pe, vt, count):
    out = []
    code_lo, code_hi = None, None
    for idx, name, va, vsize, rptr, rsize, chars in pe.sections:
        if name == '.text':
            code_lo, code_hi = va, va + vsize
    for i in range(count):
        raw = pe.read(vt + 8 * i, 8)
        if not raw or len(raw) < 8:
            break
        rva = struct.unpack('<Q', raw)[0] - pe.image_base
        if not (code_lo <= rva < code_hi):
            break   # the table ended (next data)
        out.append(rva)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--db', required=True)
    ap.add_argument('--a', required=True)
    ap.add_argument('--exe-a', required=True)
    ap.add_argument('--vt-a', required=True)
    ap.add_argument('--b', required=True)
    ap.add_argument('--exe-b', required=True)
    ap.add_argument('--vt-b')
    ap.add_argument('--count', type=int, default=64)
    a = ap.parse_args()
    la, lb = check_label(a.a), check_label(a.b)
    con = sqlite3.connect(a.db)
    pa, pb = PeImage(a.exe_a), PeImage(a.exe_b)
    vta = int(a.vt_a, 0)
    if a.vt_b:
        vtb = int(a.vt_b, 0)
    else:
        hs = hashes_at(con, la, vta)
        rows = []
        for h in hs:
            rows += con.execute('SELECT rva FROM sym_%s WHERE hash=?' % lb, (h,)).fetchall()
        if len(set(r[0] for r in rows)) != 1:
            raise SystemExit('the table of build %s is not found through the hash of 0x%X (hashes %s, hits %s); pass --vt-b'
                             % (lb, vta, ['0x%08X' % h for h in hs], ['0x%X' % r[0] for r in rows]))
        vtb = rows[0][0]
    sa, sb = read_slots(pa, vta, a.count), read_slots(pb, vtb, a.count)
    print('table %s: 0x%X (%d slots read)   table %s: 0x%X (%d slots read)' % (la, vta, len(sa), lb, vtb, len(sb)))
    same = diff = nohash = 0
    for i in range(max(len(sa), len(sb))):
        ra = sa[i] if i < len(sa) else None
        rb = sb[i] if i < len(sb) else None
        ha = hashes_at(con, la, ra) if ra is not None else []
        hb = hashes_at(con, lb, rb) if rb is not None else []
        if ra is None or rb is None:
            mark = 'ONLY ONE BUILD'
            diff += 1
        elif not ha or not hb:
            mark = 'no hash'
            nohash += 1
        elif set(ha) & set(hb):
            mark = 'same'
            same += 1
        else:
            mark = 'DIFFERENT HASH'
            diff += 1
        print('  slot %3d (+0x%03X)  %s: %-10s %-24s  %s: %-10s %-24s  %s' % (
            i, 8 * i, la, '0x%X' % ra if ra is not None else '-', ','.join('%08X' % h for h in ha[:2]) or '-',
            lb, '0x%X' % rb if rb is not None else '-', ','.join('%08X' % h for h in hb[:2]) or '-', mark))
    print('same %d, different or missing %d, without a hash %d' % (same, diff, nohash))


if __name__ == '__main__':
    main()
