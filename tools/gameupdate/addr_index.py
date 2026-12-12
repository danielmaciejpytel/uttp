"""Index of the game's address tables, one SQLite file for several game builds.

The game ships a list of its functions and data next to the executable (cyberpunk2077_addresses.json): each entry
has a hash that stays the same between builds, a second hash, sometimes a symbol name, and a segment:offset
position. An address loader may also leave a binary hash table (hash -> RVA) for a build it has seen. Either
source turns into one table per build here, so that an address known in one build can be found in another.

    python addr_index.py build  --db <file.sqlite> --label 251 --exe <Cyberpunk2077.exe> --json <addresses.json>
    python addr_index.py build  --db <file.sqlite> --label 250 --exe <Cyberpunk2077.exe> --table <version-*.bin>
    python addr_index.py lookup --db <file.sqlite> --label 250 --rva 0x286EDC
    python addr_index.py lookup --db <file.sqlite> --label 251 --hash 0xA3961FF0
    python addr_index.py lookup --db <file.sqlite> --label 251 --symbol Ragdoll
    python addr_index.py map    --db <file.sqlite> --from 250 --to 251 0x286EDC 0x582B3C ...

"map" takes addresses inside a function too: it reports the entry at or before the address (the function start
when the address table lists it), the distance to it, and where the same hash lies in the other build. The
distance inside the function is NOT carried over; the code of the other build has to be read for that.

Tables: sym_<label>(hash, rva, seg, off, secondary, symbol), sections_<label>(idx, name, va, vsize, rptr, rsize),
functions_<label>(begin, end) from the exception directory of the executable, meta(label, key, value).
"""
import argparse
import json
import os
import sqlite3
import struct
import sys


# ---------------------------------------------------------------------------------------------------------------
# PE helpers

class PeImage:
    """Sections, the exception directory (function ranges) and RVA <-> file offset of a PE32+ file."""

    def __init__(self, path):
        with open(path, 'rb') as f:
            self.data = f.read()
        d = self.data
        if d[:2] != b'MZ':
            raise SystemExit('not a PE file: ' + path)
        nt = struct.unpack_from('<I', d, 0x3C)[0]
        if d[nt:nt + 4] != b'PE\0\0':
            raise SystemExit('no PE signature: ' + path)
        self.timestamp = struct.unpack_from('<I', d, nt + 8)[0]
        nsec = struct.unpack_from('<H', d, nt + 6)[0]
        opt_size = struct.unpack_from('<H', d, nt + 20)[0]
        opt = nt + 24
        if struct.unpack_from('<H', d, opt)[0] != 0x20B:
            raise SystemExit('not a PE32+ file: ' + path)
        self.image_base = struct.unpack_from('<Q', d, opt + 24)[0]
        self.size_of_image = struct.unpack_from('<I', d, opt + 56)[0]
        ndirs = struct.unpack_from('<I', d, opt + 108)[0]
        self.dirs = [struct.unpack_from('<II', d, opt + 112 + 8 * i) for i in range(min(ndirs, 16))]
        self.sections = []
        so = opt + opt_size
        for i in range(nsec):
            o = so + 40 * i
            name = d[o:o + 8].rstrip(b'\0').decode('ascii', 'replace')
            vsize, va, rsize, rptr = struct.unpack_from('<IIII', d, o + 8)
            chars = struct.unpack_from('<I', d, o + 36)[0]
            self.sections.append((i + 1, name, va, vsize, rptr, rsize, chars))

    def rva_to_off(self, rva):
        for _, _, va, vsize, rptr, rsize, _ in self.sections:
            if va <= rva < va + rsize:
                return rptr + (rva - va)
        return None

    def read(self, rva, size):
        off = self.rva_to_off(rva)
        if off is None:
            return None
        return self.data[off:off + size]

    def section_va(self, index):
        """VA of the 1-based section index (the segment number of a linker map)."""
        if 1 <= index <= len(self.sections):
            return self.sections[index - 1][2]
        return None

    def functions(self):
        """(begin, end, root) RVA triples of the exception directory, sorted. A function may own several ranges
        (the compiler splits prologues and cold parts into chained ranges); root is the begin of the range that the
        chain of unwind records leads to, so all ranges of one function share it. Leaf functions without unwind
        data are absent."""
        if len(self.dirs) <= 3:
            return []
        rva, size = self.dirs[3]
        off = self.rva_to_off(rva)
        if off is None or size == 0:
            return []
        raw = {}
        for i in range(size // 12):
            b, e, u = struct.unpack_from('<III', self.data, off + 12 * i)
            if b or e:
                raw[b] = (e, u)

        def parent_of(unwind_rva):
            """Begin RVA of the parent range when the unwind record is chained, else None."""
            uo = self.rva_to_off(unwind_rva)
            if uo is None or uo + 4 > len(self.data):
                return None
            flags = self.data[uo] >> 3
            if not flags & 0x4:   # UNW_FLAG_CHAININFO
                return None
            count = self.data[uo + 2]
            chained = uo + 4 + 2 * ((count + 1) & ~1)
            if chained + 12 > len(self.data):
                return None
            return struct.unpack_from('<III', self.data, chained)[0]

        roots = {}

        def root_of(b):
            seen = []
            cur = b
            while cur not in roots:
                seen.append(cur)
                if cur not in raw:
                    break
                p = parent_of(raw[cur][1])
                if p is None or p == cur or p in seen:
                    break
                cur = p
            r = roots.get(cur, cur)
            for s in seen:
                roots[s] = r
            return r

        out = [(b, raw[b][0], root_of(b)) for b in raw]
        out.sort()
        return out


# ---------------------------------------------------------------------------------------------------------------
# sources

def read_json_entries(path, pe):
    """Entries of the shipped address list. Segment n is the n-th section of the executable."""
    with open(path, 'rb') as f:
        doc = json.load(f)
    meta = {k: v for k, v in doc.items() if k != 'Addresses'}
    rows = []
    bad = 0
    for e in doc['Addresses']:
        try:
            h = int(e['hash'])
            seg_s, off_s = e['offset'].split(':')
            seg, off = int(seg_s, 16), int(off_s, 16)
        except (KeyError, ValueError):
            bad += 1
            continue
        base = pe.section_va(seg)
        rva = base + off if base is not None else None
        rows.append((h & 0xFFFFFFFF, rva, seg, off, e.get('secondary hash'), e.get('symbol')))
    return rows, meta, bad


def read_table_entries(path):
    """Entries of a dumped flat hash map: three 64-bit words (format mark, size, capacity), capacity + 17 control
    bytes, capacity slots of two 32-bit words (hash, RVA), one trailing 64-bit word. A control byte below 0x80
    marks a used slot."""
    with open(path, 'rb') as f:
        data = f.read()
    mark, size, cap = struct.unpack_from('<QQQ', data, 0)
    ctrl_len = cap + 17
    expect = 24 + ctrl_len + 8 * cap + 8
    if expect != len(data):
        raise SystemExit('unexpected table layout: size %d, expected %d (mark %x, size %d, capacity %d)'
                         % (len(data), expect, mark, size, cap))
    ctrl = data[24:24 + ctrl_len]
    slots = 24 + ctrl_len
    rows = []
    for i in range(cap):
        if ctrl[i] < 0x80:
            h, rva = struct.unpack_from('<II', data, slots + 8 * i)
            rows.append((h, rva, None, None, None, None))
    if len(rows) != size:
        raise SystemExit('used slots %d do not match the stored size %d' % (len(rows), size))
    return rows, {'format mark': '%x' % mark, 'capacity': str(cap)}, 0


# ---------------------------------------------------------------------------------------------------------------
# database

def connect(db):
    con = sqlite3.connect(db)
    con.execute('CREATE TABLE IF NOT EXISTS meta(label TEXT, key TEXT, value TEXT, PRIMARY KEY(label, key))')
    return con


def check_label(label):
    if not label.isalnum():
        raise SystemExit('the label has to be letters and digits only: ' + label)
    return label


def cmd_build(a):
    label = check_label(a.label)
    pe = PeImage(a.exe)
    if a.json:
        rows, meta, bad = read_json_entries(a.json, pe)
        source = 'json'
    else:
        rows, meta, bad = read_table_entries(a.table)
        source = 'table'
    con = connect(a.db)
    cur = con.cursor()
    for t in ('sym_', 'sections_', 'functions_'):
        cur.execute('DROP TABLE IF EXISTS %s%s' % (t, label))
    cur.execute('CREATE TABLE sym_%s(hash INTEGER, rva INTEGER, seg INTEGER, off INTEGER, secondary TEXT, symbol TEXT)' % label)
    cur.executemany('INSERT INTO sym_%s VALUES(?,?,?,?,?,?)' % label, rows)
    cur.execute('CREATE INDEX sym_%s_hash ON sym_%s(hash)' % (label, label))
    cur.execute('CREATE INDEX sym_%s_rva ON sym_%s(rva)' % (label, label))
    cur.execute('CREATE TABLE sections_%s(idx INTEGER, name TEXT, va INTEGER, vsize INTEGER, rptr INTEGER, rsize INTEGER, chars INTEGER)' % label)
    cur.executemany('INSERT INTO sections_%s VALUES(?,?,?,?,?,?,?)' % label, pe.sections)
    funcs = pe.functions()
    cur.execute('CREATE TABLE functions_%s(begin INTEGER, end INTEGER, root INTEGER)' % label)
    cur.executemany('INSERT INTO functions_%s VALUES(?,?,?)' % label, funcs)
    cur.execute('CREATE INDEX functions_%s_begin ON functions_%s(begin)' % (label, label))
    cur.execute('CREATE INDEX functions_%s_root ON functions_%s(root)' % (label, label))
    cur.execute('DELETE FROM meta WHERE label=?', (label,))
    meta = dict(meta)
    meta.update({'source': source, 'entries': str(len(rows)), 'skipped entries': str(bad),
                 'exe timestamp': '%08x' % pe.timestamp, 'exe size of image': '%x' % pe.size_of_image,
                 'function ranges': str(len(funcs))})
    cur.executemany('INSERT INTO meta VALUES(?,?,?)', [(label, k, str(v)) for k, v in meta.items()])
    con.commit()
    dup = cur.execute('SELECT COUNT(*) FROM (SELECT hash FROM sym_%s GROUP BY hash HAVING COUNT(*) > 1)' % label).fetchone()[0]
    named = cur.execute('SELECT COUNT(*) FROM sym_%s WHERE symbol IS NOT NULL' % label).fetchone()[0]
    print('label %s: %d entries from the %s (%d skipped), %d with a symbol, %d hashes listed more than once, %d function ranges'
          % (label, len(rows), source, bad, named, dup, len(funcs)))
    for k in sorted(meta):
        print('  %s: %s' % (k, meta[k]))
    con.close()


def fmt_row(r):
    h, rva, seg, off, sec, sym = r
    pos = '%d:%08x' % (seg, off) if seg is not None else '-'
    return 'hash=%10d (0x%08X) rva=%s seg:off=%s symbol=%s secondary=%s' % (
        h, h, '0x%X' % rva if rva is not None else '-', pos, sym if sym else '-', sec if sec else '-')


def entry_at_or_before(cur, label, rva):
    return cur.execute('SELECT hash, rva, seg, off, secondary, symbol FROM sym_%s WHERE rva <= ? ORDER BY rva DESC LIMIT 1' % label,
                       (rva,)).fetchone()


def function_range(cur, label, rva):
    """(begin, end) of the whole function that holds the address: from the first to the last of its ranges.
    The ranges of one function are normally adjacent; function_parts lists them when that matters."""
    r = cur.execute('SELECT begin, end, root FROM functions_%s WHERE begin <= ? ORDER BY begin DESC LIMIT 1' % label,
                    (rva,)).fetchone()
    if not r or not (r[0] <= rva < r[1]):
        return None
    lo, hi = cur.execute('SELECT MIN(begin), MAX(end) FROM functions_%s WHERE root=?' % label, (r[2],)).fetchone()
    return (lo, hi)


def function_parts(cur, label, rva):
    """All (begin, end) ranges of the function that holds the address, sorted; [] when no range holds it."""
    r = cur.execute('SELECT begin, end, root FROM functions_%s WHERE begin <= ? ORDER BY begin DESC LIMIT 1' % label,
                    (rva,)).fetchone()
    if not r or not (r[0] <= rva < r[1]):
        return []
    return cur.execute('SELECT begin, end FROM functions_%s WHERE root=? ORDER BY begin' % label, (r[2],)).fetchall()


def cmd_lookup(a):
    label = check_label(a.label)
    con = connect(a.db)
    cur = con.cursor()
    if a.rva is not None:
        rva = int(a.rva, 0)
        rows = cur.execute('SELECT hash, rva, seg, off, secondary, symbol FROM sym_%s WHERE rva=?' % label, (rva,)).fetchall()
        if not rows:
            near = entry_at_or_before(cur, label, rva)
            print('no entry at 0x%X; nearest entry at or before it:' % rva)
            if near:
                print('  +0x%X  %s' % (rva - near[1], fmt_row(near)))
        for r in rows:
            print(fmt_row(r))
        fr = function_range(cur, label, rva)
        print('function range: %s' % ('0x%X..0x%X (+0x%X)' % (fr[0], fr[1], rva - fr[0]) if fr else 'none'))
        parts = function_parts(cur, label, rva)
        if len(parts) > 1:
            print('  parts: ' + ', '.join('0x%X..0x%X' % p for p in parts))
    elif a.hash is not None:
        h = int(a.hash, 0) & 0xFFFFFFFF
        rows = cur.execute('SELECT hash, rva, seg, off, secondary, symbol FROM sym_%s WHERE hash=?' % label, (h,)).fetchall()
        if not rows:
            print('no entry with hash 0x%08X' % h)
        for r in rows:
            print(fmt_row(r))
    elif a.symbol is not None:
        rows = cur.execute('SELECT hash, rva, seg, off, secondary, symbol FROM sym_%s WHERE symbol LIKE ? ORDER BY symbol LIMIT ?' % label,
                           ('%' + a.symbol + '%', a.limit)).fetchall()
        for r in rows:
            print(fmt_row(r))
        print('%d row(s)' % len(rows))
    con.close()


def map_one(cur, src, dst, rva):
    """One address of build src: its entry (or the one before it), the function range, and the same hash in dst."""
    out = {'rva': rva}
    exact = cur.execute('SELECT hash, rva, seg, off, secondary, symbol FROM sym_%s WHERE rva=?' % src, (rva,)).fetchall()
    near = exact[0] if exact else entry_at_or_before(cur, src, rva)
    fr = function_range(cur, src, rva)
    out['function'] = fr
    if not near:
        out['status'] = 'no entry at or before the address'
        return out
    out['entry'] = near
    out['delta'] = rva - near[1]
    out['exact'] = bool(exact)
    if fr and near[1] < fr[0]:
        out['status'] = 'the nearest entry lies before the function that holds the address (function not listed)'
        return out
    targets = []
    for e in (exact if exact else [near]):
        targets += cur.execute('SELECT hash, rva, seg, off, secondary, symbol FROM sym_%s WHERE hash=?' % dst, (e[0],)).fetchall()
    out['targets'] = targets
    if not targets:
        out['status'] = 'hash not present in the other build'
    elif len(targets) > 1:
        out['status'] = 'hash listed %d times in the other build' % len(targets)
    else:
        out['status'] = 'ok' if exact else 'ok (entry before the address; position inside the function not carried over)'
        out['target function'] = function_range(cur, dst, targets[0][1])
    return out


def cmd_map(a):
    src, dst = check_label(getattr(a, 'from')), check_label(a.to)
    con = connect(a.db)
    cur = con.cursor()
    results = []
    for text in a.addresses:
        rva = int(text, 0)
        m = map_one(cur, src, dst, rva)
        results.append(m)
        if a.json_out:
            continue
        print('0x%X (%s):' % (rva, src))
        if 'entry' in m:
            print('  entry   +0x%X  %s' % (m['delta'], fmt_row(m['entry'])))
        if m.get('function'):
            print('  range   0x%X..0x%X (+0x%X, %d bytes)' % (m['function'][0], m['function'][1], rva - m['function'][0],
                                                               m['function'][1] - m['function'][0]))
        for t in m.get('targets', []):
            print('  -> %s  %s' % (dst, fmt_row(t)))
        if m.get('target function'):
            tf = m['target function']
            print('  -> range 0x%X..0x%X (%d bytes)' % (tf[0], tf[1], tf[1] - tf[0]))
        print('  status: %s' % m['status'])
    if a.json_out:
        json.dump(results, sys.stdout, indent=1)
        print()
    con.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    b = sub.add_parser('build')
    b.add_argument('--db', required=True)
    b.add_argument('--label', required=True)
    b.add_argument('--exe', required=True)
    g = b.add_mutually_exclusive_group(required=True)
    g.add_argument('--json')
    g.add_argument('--table')
    b.set_defaults(fn=cmd_build)
    lk = sub.add_parser('lookup')
    lk.add_argument('--db', required=True)
    lk.add_argument('--label', required=True)
    g = lk.add_mutually_exclusive_group(required=True)
    g.add_argument('--rva')
    g.add_argument('--hash')
    g.add_argument('--symbol')
    lk.add_argument('--limit', type=int, default=50)
    lk.set_defaults(fn=cmd_lookup)
    m = sub.add_parser('map')
    m.add_argument('--db', required=True)
    m.add_argument('--from', required=True)
    m.add_argument('--to', required=True)
    m.add_argument('--json-out', action='store_true')
    m.add_argument('addresses', nargs='+')
    m.set_defaults(fn=cmd_map)
    a = ap.parse_args()
    a.fn(a)


if __name__ == '__main__':
    main()
