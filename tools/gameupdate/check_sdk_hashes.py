"""Which address hashes of a RED4ext.SDK header are present in the address table of a game build?

    python check_sdk_hashes.py --db <file.sqlite> --label 251 --header <AddressHashes.hpp> [--label 250]

Reads every `constexpr std::uint32_t Name = value;` (decimal or hex, with optional suffix) from the header and looks
each value up in the address index (see addr_index.py). Prints the hashes that are missing or listed more than once.
"""
import argparse
import os
import re
import sqlite3
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from addr_index import check_label  # noqa: E402

LINE_RE = re.compile(r'constexpr\s+(?:std::)?uint32_t\s+(\w+)\s*=\s*(0[xX][0-9a-fA-F]+|\d+)\s*[uUlL]*\s*;')


def read_header(path):
    with open(path, encoding='utf-8', errors='replace') as f:
        return [(m.group(1), int(m.group(2), 0)) for m in LINE_RE.finditer(f.read())]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--db', required=True)
    ap.add_argument('--label', action='append', required=True)
    ap.add_argument('--header', required=True)
    ap.add_argument('--all', action='store_true', help='print every hash, not only the problems')
    a = ap.parse_args()
    entries = read_header(a.header)
    con = sqlite3.connect(a.db)
    print('%d hashes in %s' % (len(entries), a.header))
    for label in a.label:
        label = check_label(label)
        missing, multi = [], []
        for name, value in entries:
            rows = con.execute('SELECT rva, symbol FROM sym_%s WHERE hash=?' % label, (value,)).fetchall()
            if not rows:
                missing.append((name, value))
            elif len(rows) > 1:
                multi.append((name, value, rows))
            if a.all:
                print('  [%s] %-52s %10d  %s' % (label, name, value,
                                              ', '.join('0x%X%s' % (r, ' ' + s if s else '') for r, s in rows) or 'MISSING'))
        print('build %s: %d present, %d missing, %d listed more than once'
              % (label, len(entries) - len(missing), len(missing), len(multi)))
        for name, value in missing:
            print('  MISSING   %-52s %10d (0x%08X)' % (name, value, value))
        for name, value, rows in multi:
            print('  MULTIPLE  %-52s %10d: %s' % (name, value, ', '.join('0x%X' % r for r, _ in rows)))


if __name__ == '__main__':
    main()
