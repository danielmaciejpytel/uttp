"""Makes a TEST COPY of the game look like a build the mod does not know, to try in a real start how the mod treats one.

A later game update gives the executable another file version and, when the code was only linked again, the same code at
other addresses. Two things can be tried with the files of a test game made by make_test_game.py (never the installed game):

    python fake_unknown_build.py version   --game <test game> --revision <number>
        writes another file version revision (the last of the four numbers) into the version resource of the executable.
        The plugin then no longer sees a build it was checked against and has to find every place through the game's
        address table: the state it reports is "compatible".
    python fake_unknown_build.py hide-hash --game <test game> --hash 0x<hash>
        takes one entry out of the address table file (its hash is replaced by a number that no entry uses), as if that
        build did not have the function. With the version changed as well, the plugin cannot find that place and reports
        "unsupported" (or the module that needs it stays off).
    python fake_unknown_build.py restore   --game <test game>
        puts back what was changed (the changes are remembered in fake-unknown-build.json in the test game folder).
    python fake_unknown_build.py status    --game <test game>

Only bytes of the version numbers and of one table entry are changed; the size of both files stays the same.
"""
import argparse
import json
import os
import struct
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))   # the tools folder
from utpp_paths import project_root  # noqa: E402

STATE = 'fake-unknown-build.json'
FIXED_SIGNATURE = struct.pack('<II', 0xFEEF04BD, 0x00010000)   # VS_FIXEDFILEINFO: dwSignature, dwStrucVersion


def inside(path, root):
    path, root = os.path.normcase(os.path.abspath(path)), os.path.normcase(os.path.abspath(root))
    return path.startswith(root + os.sep)


def test_game(a):
    game = os.path.abspath(a.game)
    if not inside(game, project_root()) or not os.path.isfile(os.path.join(game, 'test-game.json')):
        raise SystemExit('not a test game made by make_test_game.py (inside the project, with test-game.json): ' + game)
    return game


def load_state(game):
    p = os.path.join(game, STATE)
    if os.path.isfile(p):
        with open(p, encoding='utf-8') as f:
            return json.load(f)
    return {'changes': []}


def save_state(game, state):
    p = os.path.join(game, STATE)
    if state['changes']:
        with open(p, 'w', encoding='utf-8') as f:
            json.dump(state, f, indent=1)
    elif os.path.isfile(p):
        os.remove(p)


def patch(path, offset, old, new):
    with open(path, 'r+b') as f:
        f.seek(offset)
        have = f.read(len(old))
        if have != old:
            raise SystemExit('%s: bytes at %d are not the expected ones' % (path, offset))
        f.seek(offset)
        f.write(new)


def fixed_info_offset(path):
    with open(path, 'rb') as f:
        data = f.read()
    hits = []
    at = data.find(FIXED_SIGNATURE)
    while at >= 0:
        hits.append(at)
        at = data.find(FIXED_SIGNATURE, at + 1)
    if len(hits) != 1:
        raise SystemExit('%s: %d version blocks found, expected one' % (path, len(hits)))
    return hits[0], data[hits[0]:hits[0] + 24]


def cmd_version(a):
    game = test_game(a)
    exe = os.path.join(game, 'bin', 'x64', 'Cyberpunk2077.exe')
    at, block = fixed_info_offset(exe)
    file_ms, file_ls, prod_ms, prod_ls = struct.unpack('<IIII', block[8:24])
    if not 0 <= a.revision <= 0xFFFF:
        raise SystemExit('--revision must be 0..65535')
    new_ls = (file_ls & 0xFFFF0000) | a.revision
    if new_ls == file_ls:
        raise SystemExit('the file version already has that revision')
    state = load_state(game)
    if any(c['kind'] == 'version' for c in state['changes']):
        raise SystemExit('the version is already changed; restore first')
    old, new = struct.pack('<I', file_ls), struct.pack('<I', new_ls)
    patch(exe, at + 12, old, new)
    state['changes'].append({'kind': 'version', 'file': exe, 'offset': at + 12, 'old': old.hex(), 'new': new.hex()})
    save_state(game, state)
    print('file version %d.%d.%d.%d -> %d.%d.%d.%d (product version %d.%d.%d.%d unchanged)'
          % (file_ms >> 16, file_ms & 0xFFFF, file_ls >> 16, file_ls & 0xFFFF,
             file_ms >> 16, file_ms & 0xFFFF, new_ls >> 16, new_ls & 0xFFFF,
             prod_ms >> 16, prod_ms & 0xFFFF, prod_ls >> 16, prod_ls & 0xFFFF))


def cmd_hide_hash(a):
    game = test_game(a)
    table = os.path.join(game, 'bin', 'x64', 'cyberpunk2077_addresses.json')
    h = int(a.hash, 16)
    with open(table, 'rb') as f:
        data = f.read()
    old = ('"%d"' % h).encode('ascii')
    count = data.count(old)
    if count == 0:
        raise SystemExit('hash 0x%08X (%d) is not in the table' % (h, h))
    # a replacement of the same length that the table does not hold (as a hash or as anything else)
    new = None
    for delta in range(1, 2000):
        cand = ('"%d"' % ((h + delta) & 0xFFFFFFFF)).encode('ascii')
        if len(cand) == len(old) and data.count(cand) == 0:
            new = cand
            break
    if new is None:
        raise SystemExit('no free replacement number found')
    state = load_state(game)
    offsets = []
    at = data.find(old)
    while at >= 0:
        offsets.append(at)
        at = data.find(old, at + 1)
    for off in offsets:
        patch(table, off, old, new)
        state['changes'].append({'kind': 'hash', 'file': table, 'offset': off, 'old': old.hex(), 'new': new.hex()})
    save_state(game, state)
    print('hash 0x%08X hidden in the address table (%d place(s): %s -> %s)' % (h, count, old.decode(), new.decode()))


def cmd_restore(a):
    game = test_game(a)
    state = load_state(game)
    for c in reversed(state['changes']):
        patch(c['file'], c['offset'], bytes.fromhex(c['new']), bytes.fromhex(c['old']))
    n = len(state['changes'])
    state['changes'] = []
    save_state(game, state)
    print('restored %d change(s)' % n)


def cmd_status(a):
    game = test_game(a)
    state = load_state(game)
    exe = os.path.join(game, 'bin', 'x64', 'Cyberpunk2077.exe')
    _, block = fixed_info_offset(exe)
    file_ms, file_ls = struct.unpack('<II', block[8:16])
    print('file version %d.%d.%d.%d; %d change(s) in place' % (file_ms >> 16, file_ms & 0xFFFF, file_ls >> 16, file_ls & 0xFFFF,
                                                               len(state['changes'])))
    for c in state['changes']:
        print('  %s %s @%d' % (c['kind'], os.path.relpath(c['file'], game), c['offset']))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    v = sub.add_parser('version')
    v.add_argument('--game', required=True)
    v.add_argument('--revision', type=int, required=True)
    v.set_defaults(fn=cmd_version)
    h = sub.add_parser('hide-hash')
    h.add_argument('--game', required=True)
    h.add_argument('--hash', required=True)
    h.set_defaults(fn=cmd_hide_hash)
    for name, fn in (('restore', cmd_restore), ('status', cmd_status)):
        p = sub.add_parser(name)
        p.add_argument('--game', required=True)
        p.set_defaults(fn=fn)
    a = ap.parse_args()
    a.fn(a)


if __name__ == '__main__':
    main()
