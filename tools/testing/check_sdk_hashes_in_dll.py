"""Which RED4ext.SDK address hashes does a built DLL hold, and are they all in the plugin's own list?

RED4ext.SDK code resolves game addresses by hash at first use and ends the process when a hash is unknown to the running
game. The plugin therefore looks up, before it uses the SDK, every hash that SDK code compiled into it can ask for
(the list in a header of the plugin). This script keeps that list honest:

    python check_sdk_hashes_in_dll.py --sdk-header <SDK>/include/RED4ext/Detail/AddressHashes.hpp --dll <UTPP.dll>
                                      [--list <src/SdkPreflight.hpp>] [--print]

It reads every `constexpr std::uint32_t Name = value;` of the SDK header and searches the DLL for the 4 little-endian
bytes of each value (the hash is an immediate operand or a table entry in the compiled code). With --list it fails
(exit 1) when the DLL holds an SDK hash that the list does not name, and reports list entries that the SDK header no
longer defines. A value that occurs in the DLL by coincidence only makes the list one entry longer than needed.
"""
import argparse
import re
import struct
import sys

LINE_RE = re.compile(r'constexpr\s+(?:std::)?uint32_t\s+(\w+)\s*=\s*(0[xX][0-9a-fA-F]+|\d+)\s*[uUlL]*\s*;')
LIST_RE = re.compile(r'\{\s*(0[xX][0-9a-fA-F]+)[uU]?\s*,\s*"(\w+)"\s*\}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--sdk-header', required=True)
    ap.add_argument('--dll', required=True, action='append')
    ap.add_argument('--list')
    ap.add_argument('--print', action='store_true', help='print the list entries for the hashes found')
    a = ap.parse_args()
    with open(a.sdk_header, encoding='utf-8', errors='replace') as f:
        sdk = [(m.group(1), int(m.group(2), 0)) for m in LINE_RE.finditer(f.read())]
    if not sdk:
        print('no hash constants found in ' + a.sdk_header)
        return 2
    found = {}
    for dll in a.dll:
        with open(dll, 'rb') as f:
            data = f.read()
        for name, value in sdk:
            n = data.count(struct.pack('<I', value))
            if n:
                found.setdefault(value, [name, 0])[1] += n
    print('%d of %d SDK hashes occur in %s' % (len(found), len(sdk), ', '.join(a.dll)))
    if a.print:
        for value in sorted(found, key=lambda v: found[v][0].lower()):
            print('    {0x%08Xu, "%s"},' % (value, found[value][0]))
    if not a.list:
        return 0
    with open(a.list, encoding='utf-8') as f:
        listed = {int(m.group(1), 16): m.group(2) for m in LIST_RE.finditer(f.read())}
    by_value = {v: n for n, v in sdk}
    missing = [(v, found[v][0]) for v in found if v not in listed]
    stale = [(v, n) for v, n in listed.items() if v not in by_value]
    renamed = [(v, n, by_value[v]) for v, n in listed.items() if v in by_value and by_value[v] != n
               and n not in [name for name, value in sdk if value == v]]
    for v, n in sorted(missing, key=lambda x: x[1].lower()):
        print('NOT LISTED  0x%08X %s  (the DLL holds this SDK hash; add it to the list)' % (v, n))
    for v, n in sorted(stale, key=lambda x: x[1].lower()):
        print('note: listed 0x%08X %s is not a hash of this SDK header' % (v, n))
    for v, n, sdk_name in renamed:
        print('note: listed 0x%08X as %s, the SDK header calls it %s' % (v, n, sdk_name))
    print('listed %d, missing from the list %d' % (len(listed), len(missing)))
    return 1 if missing else 0


if __name__ == '__main__':
    sys.exit(main())
