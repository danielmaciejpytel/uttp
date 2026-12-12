"""Compares every anchor of the plugin sources with the address tables of the game builds.

An anchor is written as   Anchor kName{0xHASHu, {0xRVA_2_50, 0xRVA_2_51}};   (src/GameBuild.hpp). The offline site tests
check the bytes at the RVAs, but they fill their test table from the anchor itself, so a wrong hash would go unnoticed:
on the reference builds the plugin uses the RVA, and only a later build of the game would look the hash up. This tool
closes that gap with the real tables (address index made by addr_index.py):

  * hash and RVA of a layout: the table of that build lists the hash at exactly that RVA;
  * RVA 0 ("not a separate object in that layout"): told when the table of that build lists the hash anyway;
  * a hash that the table lists more than once: told (on a later build the lookup could return another copy; the byte
    checks then keep the module off).

    python check_anchor_hashes.py --db <addr.sqlite> --sources <plugin>\\src --sources <plugin>\\testhost [--labels 250,251]

Exit code 1 when a hash is not listed at its RVA, 0 otherwise (also when the index is missing: SKIP is printed).
"""
import argparse
import os
import re
import sqlite3
import sys

ANCHOR = re.compile(r'\bAnchor\s+(\w+)\s*\{\s*(0[xX][0-9A-Fa-f]+|0)[uU]?\s*,\s*\{\s*(0[xX][0-9A-Fa-f]+|0)[uU]?\s*,\s*'
                    r'(0[xX][0-9A-Fa-f]+|0)[uU]?\s*\}\s*\}')


def anchors(root):
    found = []
    for d, _, names in os.walk(root):
        for n in sorted(names):
            if not n.endswith(('.hpp', '.cpp', '.h')):
                continue
            p = os.path.join(d, n)
            with open(p, encoding='utf-8', errors='replace') as f:
                text = f.read()
            for m in ANCHOR.finditer(text):
                line = text.count('\n', 0, m.start()) + 1
                found.append((os.path.relpath(p, root), line, m.group(1), int(m.group(2), 16),
                              (int(m.group(3), 16), int(m.group(4), 16))))
    return found


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--db', required=True)
    ap.add_argument('--sources', required=True, action='append', help='folder with plugin sources (may be given several times)')
    ap.add_argument('--labels', default='250,251')
    a = ap.parse_args()
    labels = a.labels.split(',')
    found = []
    for folder in a.sources:
        found += [(os.path.join(os.path.basename(os.path.normpath(folder)), rel), line, name, h, rvas)
                  for rel, line, name, h, rvas in anchors(folder)]
    if not found:
        print('no anchors found under ' + ', '.join(a.sources))
        return 1
    if not os.path.isfile(a.db):
        print('SKIP: address index not found: %s (%d anchors not compared)' % (a.db, len(found)))
        return 0
    con = sqlite3.connect('file:%s?mode=ro' % a.db.replace('\\', '/'), uri=True)
    cur = con.cursor()
    bad = notes = 0
    for rel, line, name, h, rvas in found:
        if h == 0:
            print('  note   %-34s no hash (reached from another anchor)   %s:%d' % (name, rel, line))
            notes += 1
            continue
        for label, rva in zip(labels, rvas):
            rows = [r[0] for r in cur.execute('SELECT rva FROM sym_%s WHERE hash=?' % label, (h,)).fetchall()]
            if rva == 0:
                if rows:
                    print('  note   %-34s 0x%08X is listed in %s at %s although the anchor has no place there   %s:%d'
                          % (name, h, label, ', '.join('0x%X' % x for x in rows[:3]), rel, line))
                    notes += 1
                continue
            if rva not in rows:
                print('  WRONG  %-34s 0x%08X in %s: anchor 0x%X, table %s   %s:%d'
                      % (name, h, label, rva, ', '.join('0x%X' % x for x in rows[:3]) or 'does not list it', rel, line))
                bad += 1
            elif len(rows) > 1:
                print('  note   %-34s 0x%08X is listed %d times in %s   %s:%d' % (name, h, len(rows), label, rel, line))
                notes += 1
    print('ANCHOR_HASHES=%s %d anchors, %d wrong, %d notes' % ('FAIL' if bad else 'PASS', len(found), bad, notes))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
