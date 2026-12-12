"""Byte patterns in the game executable: check one at an address, or find every place it occurs.

    python pattern.py --exe <Cyberpunk2077.exe> at   --rva 0x20F3F00 "48 8b c4 48 89 58 ?? e8 ?? ?? ?? ??"
    python pattern.py --exe <Cyberpunk2077.exe> scan "48 8b c4 48 89 58 ?? e8 ?? ?? ?? ??" [--from 0x20F3F00 --to 0x20F4494] [--limit 50]
    python pattern.py --exe <Cyberpunk2077.exe> rel  --rva 0x20F01CA            (decodes e8 / e9 / 0f 8x rel32 at the address)
    python pattern.py --exe <Cyberpunk2077.exe> dump --rva 0x20F3F00 --len 48   (hex bytes)

A pattern is hex bytes separated by spaces; ?? stands for any byte. "scan" searches the code section (.text) unless
a range is given, and prints the RVA of every hit; "at" prints MATCH or MISMATCH with the bytes found.
"""
import argparse
import os
import re
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from addr_index import PeImage  # noqa: E402


def parse(text):
    """[(value or None)] for a pattern string."""
    out = []
    for tok in text.replace(',', ' ').split():
        if tok in ('??', '?'):
            out.append(None)
        else:
            if len(tok) != 2:
                raise SystemExit('bad pattern byte: ' + tok)
            out.append(int(tok, 16))
    if not out:
        raise SystemExit('empty pattern')
    return out


def to_regex(pat):
    return re.compile(b''.join(b'.' if b is None else re.escape(bytes([b])) for b in pat), re.DOTALL)


def text_range(pe):
    for idx, name, va, vsize, rptr, rsize, chars in pe.sections:
        if name == '.text':
            return va, va + min(vsize, rsize)
    raise SystemExit('no .text section')


def scan(pe, pat, lo=None, hi=None, limit=0):
    """RVAs of every (overlapping) occurrence of the pattern in [lo, hi) (default: the code section)."""
    tlo, thi = text_range(pe)
    lo = tlo if lo is None else lo
    hi = thi if hi is None else hi
    off_lo, off_hi = pe.rva_to_off(lo), pe.rva_to_off(hi - 1)
    if off_lo is None or off_hi is None:
        raise SystemExit('range outside the file')
    rx = to_regex(pat)
    hits = []
    pos = off_lo
    end = off_hi + 1
    while True:
        m = rx.search(pe.data, pos, end)
        if not m:
            break
        hits.append(lo + (m.start() - off_lo))
        if limit and len(hits) >= limit:
            break
        pos = m.start() + 1
    return hits


def match_at(pe, pat, rva):
    data = pe.read(rva, len(pat))
    if data is None or len(data) < len(pat):
        return False, data or b''
    ok = all(p is None or p == b for p, b in zip(pat, data))
    return ok, data


def rel_target(pe, rva):
    """(kind, target RVA) of the rel32 branch at the address, or (None, None)."""
    data = pe.read(rva, 6)
    if not data:
        return None, None
    if data[0] in (0xE8, 0xE9):
        return ('call' if data[0] == 0xE8 else 'jmp'), rva + 5 + struct.unpack_from('<i', data, 1)[0]
    if data[0] == 0x0F and 0x80 <= data[1] <= 0x8F:
        return 'jcc', rva + 6 + struct.unpack_from('<i', data, 2)[0]
    return None, None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--exe', required=True)
    sub = ap.add_subparsers(dest='cmd', required=True)
    a_at = sub.add_parser('at')
    a_at.add_argument('--rva', required=True)
    a_at.add_argument('pattern')
    a_scan = sub.add_parser('scan')
    a_scan.add_argument('pattern')
    a_scan.add_argument('--from', dest='lo')
    a_scan.add_argument('--to', dest='hi')
    a_scan.add_argument('--limit', type=int, default=50)
    a_rel = sub.add_parser('rel')
    a_rel.add_argument('--rva', required=True)
    a_dump = sub.add_parser('dump')
    a_dump.add_argument('--rva', required=True)
    a_dump.add_argument('--len', type=int, default=32)
    a = ap.parse_args()
    pe = PeImage(a.exe)
    if a.cmd == 'at':
        pat = parse(a.pattern)
        ok, data = match_at(pe, pat, int(a.rva, 0))
        print('%s at 0x%X: found %s' % ('MATCH' if ok else 'MISMATCH', int(a.rva, 0), data.hex(' ')))
        sys.exit(0 if ok else 1)
    if a.cmd == 'scan':
        pat = parse(a.pattern)
        lo = int(a.lo, 0) if a.lo else None
        hi = int(a.hi, 0) if a.hi else None
        hits = scan(pe, pat, lo, hi, a.limit)
        for h in hits:
            print('0x%X' % h)
        print('%d hit(s)%s' % (len(hits), ' (limit reached)' if a.limit and len(hits) >= a.limit else ''))
    elif a.cmd == 'rel':
        kind, target = rel_target(pe, int(a.rva, 0))
        print('%s -> 0x%X' % (kind, target) if kind else 'no rel32 branch at 0x%X' % int(a.rva, 0))
    elif a.cmd == 'dump':
        data = pe.read(int(a.rva, 0), a.len)
        print(data.hex(' ') if data else 'address outside the file')


if __name__ == '__main__':
    main()
