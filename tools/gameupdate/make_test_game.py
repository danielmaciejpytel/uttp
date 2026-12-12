"""A separate copy of the game for test runs, without touching the installed game.

After a game update the frameworks that the mod needs are often not released yet for the new build, or the installed
game still holds the old ones. This makes a second game folder inside the project that holds:

  * the game's own small files (executable folder, engine configuration, script and tweak caches, settings), copied
    from the installed game. Files that a mod manager deployed there (hard links: link count above 1) and a short list
    of known add-on files are left out;
  * the archives as FILE symbolic links to the installed game's files: nothing is copied and removing a link never
    touches its target. Directory links are not used. The game only reads archives; "check" proves it after a run;
  * the framework files given on the command line (each --overlay folder is laid over the game root in order);
  * steam_appid.txt next to the executable, so that the executable can be started directly.

    python make_test_game.py make   --out <folder> [--game <installed game>] [--overlay <folder>]... [--file <src>=<rel>]...
    python make_test_game.py add    --out <folder> [--overlay <folder>]... [--tree <src folder>=<rel>]... [--file <src>=<rel>]...
    python make_test_game.py check  --out <folder>
    python make_test_game.py remove --out <folder>

The installed game is only read. --out has to lie inside the project folder and must not exist yet for "make".
"check" compares every link target with the size and time written down when the link was made (exit code 1 when a
target changed or a link is no longer a link): run it after every session of the test game.
"remove" deletes the links first (each one checked to be a link), then the copied files, then the folder.
A manifest (test-game.json in the folder) lists every link and every copied file with its source.
"""
import argparse
import fnmatch
import json
import os
import shutil
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))   # the tools folder
from utpp_paths import game_dir, project_root  # noqa: E402

APP_ID = '1091500'
MANIFEST = 'test-game.json'

# Folders of the installed game that are copied (only files with a single hard link, see module text).
COPY_TREES = [
    ('bin/x64', {'skip_dirs': {'plugins', 'optiscaler'}}),
    ('engine/config', {}),
    ('r6/config', {'skip_dirs': {'cybercmd', 'redsuserhints'}}),
    ('r6/publishing', {}),     # registers the expansion: without it a save made with the expansion cannot start
]
# Single files that are copied.
COPY_FILES = ['r6/cache/final.redscripts', 'r6/cache/tweakdb.bin', 'r6/cache/tweakdb_ep1.bin',
              'engine/shader_final.cache', 'engine/staticshader_final.cache']
# Files that are linked (every file directly in these folders): only data the game never writes.
LINK_DIRS = ['archive/pc/content', 'archive/pc/ep1']
# Names in the executable folder that belong to add-ons and not to the game (lower case; also every *.log, *.vortex_backup).
SKIP_NAMES = {'version.dll', 'winmm.dll', 'global.ini', 'dxgi.dll', 'd3d11.dll', 'dinput8.dll', 'optiscaler.ini', 'optiscaler.log',
              'dlss5-install.json', 'symsrv.ini', 'nvngx.dll_dlssnr.dll', 'steam_appid.txt'}
SKIP_SUFFIXES = ('.log', '.vortex_backup', '.bak', '.dmp')
SKIP_PREFIXES = ('zz_',)
EMPTY_DIRS = ['archive/pc/mod', 'r6/scripts', 'r6/tweaks', 'r6/input', 'r6/logs', 'red4ext/plugins', 'red4ext/logs', 'mods']


def inside(path, root):
    path, root = os.path.normcase(os.path.abspath(path)), os.path.normcase(os.path.abspath(root))
    return path == root or path.startswith(root + os.sep)


def rel_path(rel):
    return os.path.join(*rel.split('/'))


def wanted(name):
    low = name.lower()
    return not (low in SKIP_NAMES or low.endswith(SKIP_SUFFIXES) or low.startswith(SKIP_PREFIXES))


def copy_file(src, dst, record, kind):
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    shutil.copyfile(src, dst)
    record.append({'path': dst, 'from': src, 'kind': kind, 'bytes': os.path.getsize(dst)})


def cmd_make(a):
    root = project_root()
    game = os.path.abspath(a.game or game_dir())
    out = os.path.abspath(a.out)
    if not inside(out, root):
        raise SystemExit('--out has to lie inside the project folder ' + root)
    if inside(out, game) or inside(game, out):
        raise SystemExit('--out must not be the installed game or lie inside it')
    if os.path.exists(out):
        raise SystemExit('--out exists already: ' + out)
    if not os.path.isfile(os.path.join(game, 'bin', 'x64', 'Cyberpunk2077.exe')):
        raise SystemExit('no game executable under ' + game)
    for o in a.overlay:
        if not os.path.isdir(o):
            raise SystemExit('overlay folder missing: ' + o)
    files, links, skipped = [], [], []
    os.makedirs(out)
    # 1. the game's own small files
    for rel, opt in COPY_TREES:
        base = os.path.join(game, rel_path(rel))
        skip_dirs = opt.get('skip_dirs', set())
        for d, dirs, names in os.walk(base):
            dirs[:] = [x for x in dirs if x.lower() not in skip_dirs]
            for n in sorted(names):
                src = os.path.join(d, n)
                r = os.path.relpath(src, game)
                if not wanted(n):
                    skipped.append({'path': r, 'why': 'add-on name'})
                    continue
                if os.stat(src).st_nlink > 1:
                    skipped.append({'path': r, 'why': 'deployed by a mod manager (hard link)'})
                    continue
                copy_file(src, os.path.join(out, r), files, 'game')
    for rel in COPY_FILES:
        src = os.path.join(game, rel_path(rel))
        if os.path.isfile(src):
            copy_file(src, os.path.join(out, rel_path(rel)), files, 'game')
        else:
            skipped.append({'path': rel, 'why': 'missing in the game'})
    # 2. links to the big data
    def link(src, dst):
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        os.symlink(src, dst)
        if not os.path.islink(dst):
            raise SystemExit('not a link after creation: ' + dst)
        st = os.stat(src)
        links.append({'path': dst, 'target': src, 'bytes': st.st_size, 'mtime_ns': st.st_mtime_ns})
    for rel in LINK_DIRS:
        base = os.path.join(game, rel_path(rel))
        if not os.path.isdir(base):
            skipped.append({'path': rel, 'why': 'missing in the game'})
            continue
        for n in sorted(os.listdir(base)):
            src = os.path.join(base, n)
            if os.path.isfile(src):
                link(src, os.path.join(out, rel_path(rel), n))
    for rel in EMPTY_DIRS:
        os.makedirs(os.path.join(out, rel_path(rel)), exist_ok=True)
    # 3. frameworks and other files laid over the root
    for o in a.overlay:
        o = os.path.abspath(o)
        for d, _, names in os.walk(o):
            for n in sorted(names):
                src = os.path.join(d, n)
                dst = os.path.join(out, os.path.relpath(src, o))
                if os.path.islink(dst):
                    raise SystemExit('an overlay file would replace a link: ' + dst)
                copy_file(src, dst, files, 'overlay ' + o)
    for spec in a.file:
        src, _, rel = spec.partition('=')
        if not rel or os.path.isabs(rel) or '..' in rel.replace('\\', '/').split('/'):
            raise SystemExit('bad --file (use <source file>=<path relative to the game root>): ' + spec)
        if not os.path.isfile(src):
            raise SystemExit('--file source missing: ' + src)
        dst = os.path.join(out, rel)
        if os.path.islink(dst):
            raise SystemExit('a file would replace a link: ' + dst)
        copy_file(os.path.abspath(src), dst, files, 'file')
    with open(os.path.join(out, 'bin', 'x64', 'steam_appid.txt'), 'w', encoding='ascii') as f:
        f.write(APP_ID)
    manifest = {'made': time.strftime('%Y-%m-%d %H:%M:%S'), 'game': game, 'overlays': [os.path.abspath(o) for o in a.overlay],
                'links': links, 'files': files, 'skipped': skipped}
    with open(os.path.join(out, MANIFEST), 'w', encoding='utf-8') as f:
        json.dump(manifest, f, indent=1)
    with open(os.path.join(out, 'README_TEST_GAME.txt'), 'w', encoding='utf-8') as f:
        f.write('Test copy of the game. The archives are symbolic links to the installed game.\n'
                'Remove this folder only with:  python make_test_game.py remove --out "<this folder>"\n')
    link_bytes = sum(x['bytes'] for x in links)
    file_bytes = sum(x['bytes'] for x in files)
    print('TEST_GAME_OK %s' % out)
    print('  copied %d files (%.2f GB), linked %d files (%.2f GB stay in the installed game), skipped %d'
          % (len(files), file_bytes / 2 ** 30, len(links), link_bytes / 2 ** 30, len(skipped)))
    for s in skipped:
        print('  skipped %-60s %s' % (s['path'], s['why']))


def cmd_add(a):
    """Copies more files into an existing test game (framework folders, single files, a folder of the installed game)."""
    root = project_root()
    out = os.path.abspath(a.out)
    man_path = os.path.join(out, MANIFEST)
    if not inside(out, root) or not os.path.isfile(man_path):
        raise SystemExit('no %s in %s: not a test game made by this tool' % (MANIFEST, out))
    with open(man_path, encoding='utf-8') as f:
        manifest = json.load(f)
    known = {os.path.normcase(x['path']): x for x in manifest['files']}
    added = []

    def put(src, rel, kind):
        if os.path.isabs(rel) or '..' in rel.replace('\\', '/').split('/'):
            raise SystemExit('bad target path (relative to the game root): ' + rel)
        dst = os.path.join(out, rel)
        if os.path.islink(dst):
            raise SystemExit('a file would replace a link: ' + dst)
        rec = []
        copy_file(os.path.abspath(src), dst, rec, kind)
        known[os.path.normcase(dst)] = rec[0]
        added.append(rec[0])

    for o in a.overlay:
        o = os.path.abspath(o)
        if not os.path.isdir(o):
            raise SystemExit('overlay folder missing: ' + o)
        for d, _, names in os.walk(o):
            for n in sorted(names):
                src = os.path.join(d, n)
                put(src, os.path.relpath(src, o), 'overlay ' + o)
    for spec in a.tree:
        src, _, rel = spec.partition('=')
        if src.startswith('{game}'):   # a folder of the installed game (read only), without its path on the command line
            src = game_dir() + src[len('{game}'):]
        if not rel or not os.path.isdir(src):
            raise SystemExit('bad --tree (use <source folder>=<folder relative to the game root>): ' + spec)
        src = os.path.abspath(src)
        for d, _, names in os.walk(src):
            for n in sorted(names):
                p = os.path.join(d, n)
                put(p, os.path.join(rel, os.path.relpath(p, src)), 'tree ' + src)
    for spec in a.file:
        src, _, rel = spec.partition('=')
        if not rel or not os.path.isfile(src):
            raise SystemExit('bad --file (use <source file>=<path relative to the game root>): ' + spec)
        put(src, rel, 'file')
    linked = 0
    for spec in a.link:   # symbolic links to every file of a folder of the installed game (big data, read only)
        src, _, rel = spec.partition('=')
        if src.startswith('{game}'):
            src = game_dir() + src[len('{game}'):]
        if not rel or os.path.isabs(rel) or '..' in rel.replace('\\', '/').split('/') or not os.path.isdir(src):
            raise SystemExit('bad --link (use <source folder>=<folder relative to the game root>): ' + spec)
        src = os.path.abspath(src)
        for d, _, names in os.walk(src):
            for n in sorted(names):
                if any(fnmatch.fnmatch(n.lower(), pat.lower()) for pat in a.skip):
                    continue
                p = os.path.join(d, n)
                dst = os.path.join(out, rel, os.path.relpath(p, src))
                if os.path.lexists(dst):
                    continue      # a file of the test game (copied or laid over) wins over the installed one
                os.makedirs(os.path.dirname(dst), exist_ok=True)
                os.symlink(p, dst)
                if not os.path.islink(dst):
                    raise SystemExit('not a link after creation: ' + dst)
                st = os.stat(p)
                manifest['links'].append({'path': dst, 'target': p, 'bytes': st.st_size, 'mtime_ns': st.st_mtime_ns})
                linked += 1
    manifest['files'] = list(known.values())
    with open(man_path, 'w', encoding='utf-8') as f:
        json.dump(manifest, f, indent=1)
    print('TEST_GAME_ADDED %d files (%.2f MB) and %d links to %s'
          % (len(added), sum(x['bytes'] for x in added) / 2 ** 20, linked, out))


def cmd_check(a):
    out = os.path.abspath(a.out)
    if not os.path.isfile(os.path.join(out, MANIFEST)):
        raise SystemExit('no %s in %s: not a test game made by this tool' % (MANIFEST, out))
    with open(os.path.join(out, MANIFEST), encoding='utf-8') as f:
        manifest = json.load(f)
    bad = []
    for x in manifest['links']:
        if not os.path.islink(x['path']):
            bad.append('no longer a link: ' + x['path'])
            continue
        if not os.path.isfile(x['target']):
            bad.append('target missing: ' + x['target'])
            continue
        st = os.stat(x['target'])
        if st.st_size != x['bytes'] or st.st_mtime_ns != x.get('mtime_ns', st.st_mtime_ns):
            bad.append('target changed: %s (%d B, was %d B)' % (x['target'], st.st_size, x['bytes']))
    untimed = sum(1 for x in manifest['links'] if 'mtime_ns' not in x)
    for b in bad:
        print('  ' + b)
    print('TEST_GAME_CHECK=%s links %d, changed or broken %d%s'
          % ('FAIL' if bad else 'PASS', len(manifest['links']), len(bad),
             ', %d without a recorded time (size only)' % untimed if untimed else ''))
    if bad:
        raise SystemExit(1)


def cmd_remove(a):
    root = project_root()
    out = os.path.abspath(a.out)
    if not inside(out, root) or out == os.path.abspath(root):
        raise SystemExit('--out has to be a folder inside the project folder')
    if not os.path.isfile(os.path.join(out, MANIFEST)):
        raise SystemExit('no %s in %s: not a test game made by this tool' % (MANIFEST, out))
    removed_links = 0
    # every link below the folder goes first, whatever the manifest says
    for d, dirs, names in os.walk(out, topdown=True, followlinks=False):
        for n in list(dirs):
            p = os.path.join(d, n)
            if os.path.islink(p) or (hasattr(os.path, 'isjunction') and os.path.isjunction(p)):
                raise SystemExit('a directory link is inside the folder; remove it by hand first: ' + p)
        for n in names:
            p = os.path.join(d, n)
            if os.path.islink(p):
                os.unlink(p)
                removed_links += 1
    for d, dirs, names in os.walk(out, followlinks=False):
        for n in names:
            if os.path.islink(os.path.join(d, n)):
                raise SystemExit('a link is still present: ' + os.path.join(d, n))
    shutil.rmtree(out)
    print('TEST_GAME_REMOVED %s (links removed first: %d)' % (out, removed_links))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    m = sub.add_parser('make')
    m.add_argument('--out', required=True)
    m.add_argument('--game')
    m.add_argument('--overlay', action='append', default=[])
    m.add_argument('--file', action='append', default=[])
    m.set_defaults(fn=cmd_make)
    d = sub.add_parser('add')
    d.add_argument('--out', required=True)
    d.add_argument('--overlay', action='append', default=[])
    d.add_argument('--tree', action='append', default=[])
    d.add_argument('--file', action='append', default=[])
    d.add_argument('--link', action='append', default=[], help='<source folder>=<rel>: link every file ({game} = installed game)')
    d.add_argument('--skip', action='append', default=[], help='file name pattern left out of --link (repeat)')
    d.set_defaults(fn=cmd_add)
    c = sub.add_parser('check')
    c.add_argument('--out', required=True)
    c.set_defaults(fn=cmd_check)
    r = sub.add_parser('remove')
    r.add_argument('--out', required=True)
    r.set_defaults(fn=cmd_remove)
    a = ap.parse_args()
    a.fn(a)


if __name__ == '__main__':
    main()
