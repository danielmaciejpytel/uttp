"""Difference between two decompiled script bundles of the game, by definition, not by line.

The order of the definitions inside a bundle changes from build to build, so a text diff is useless. This reads two
decompiled files (redscript-cli decompile -b <bundle> -o <file>), splits each into its top-level definitions
(enums, classes, structs, global functions) and the members of each class, and reports what was added, removed or
changed.

    python reds_bundle_diff.py <old.reds> <new.reds> [--json <out.json>] [--bodies] [--only <name-substring>]

--bodies   also print the old and the new text of every changed member
--only     limit the report to definitions whose name contains the text (case-insensitive)
"""
import argparse
import json
import re
import sys

HEAD_RE = re.compile(r'^(?P<mods>(?:(?:public|protected|private|native|importonly|abstract|final|static|cb|const|quest|exec|timer|persistent|inline|edit|rep|default|unsafe)\s+)*)'
                     r'(?P<kind>enum|class|struct|func)\s+(?P<name>[A-Za-z_0-9.]+)')
MEMBER_FUNC_RE = re.compile(r'\bfunc\s+(?P<name>[A-Za-z_0-9]+)\s*(?:<[^>]*>)?\s*\(')
FIELD_RE = re.compile(r'\blet\s+(?P<name>[A-Za-z_0-9]+)\s*:')


def end_of(lines, i, close):
    """Index after the definition that starts at line i. A signature may span several lines: the body starts at the first
    line that ends in '{' and ends at the line that equals `close`; a declaration without a body ends at the first line
    that ends in ';' or '}'."""
    n = len(lines)
    j = i
    while j < n:
        s = lines[j].rstrip()
        if s.endswith('{'):
            j += 1
            while j < n and lines[j].rstrip() != close:
                j += 1
            return j + 1
        if s.endswith(';') or s.endswith('}'):
            return j + 1
        j += 1
    return n


def signature(lines, i):
    """The signature text of the definition that starts at line i: every line up to the one that opens the body or ends
    the declaration, joined."""
    parts = []
    for j in range(i, len(lines)):
        s = lines[j].strip()
        parts.append(s)
        if s.endswith('{') or s.endswith(';') or s.endswith('}'):
            break
    return ' '.join(parts)


def split_top(lines):
    """Top-level blocks: (header line, [lines])."""
    blocks = []
    i, n = 0, len(lines)
    pending = []  # annotation lines such as @wrapMethod (not expected in vanilla, kept anyway)
    while i < n:
        line = lines[i]
        if not line.strip():
            i += 1
            continue
        if line.startswith('@') or line.startswith('//'):
            pending.append(line)
            i += 1
            continue
        if line.startswith((' ', '\t', '}')):
            i += 1
            continue
        start = i
        i = end_of(lines, i, '}')
        blocks.append((pending + lines[start:i]))
        pending = []
    return blocks


def norm_sig(line):
    return re.sub(r'\s+', ' ', line.strip().rstrip('{').rstrip(';').strip())


def top_key(block):
    for idx, line in enumerate(block):
        if line.startswith('@') or line.startswith('//'):
            continue
        m = HEAD_RE.match(line)
        if m:
            kind, name = m.group('kind'), m.group('name')
            if kind == 'func':
                return 'func ' + norm_sig(signature(block, idx)), kind, name
            return '%s %s' % (kind, name), kind, name
        return 'other ' + norm_sig(line), 'other', norm_sig(line)
    return 'other ?', 'other', '?'


def split_members(block):
    """Members of a class / struct block: {key: text}. Fields keyed by name, methods by full signature."""
    members = {}
    body = block[1:-1] if block and block[-1].rstrip() == '}' else block[1:]
    i, n = 0, len(body)
    pending = []
    while i < n:
        line = body[i]
        if not line.strip():
            i += 1
            continue
        indent = len(line) - len(line.lstrip(' '))
        if indent != 2:
            i += 1
            continue
        stripped = line.strip()
        if stripped.startswith('@') or stripped.startswith('//'):
            pending.append(line)
            i += 1
            continue
        start = i
        i = end_of(body, i, '  }')
        text = '\n'.join(pending + body[start:i])
        pending = []
        fm = MEMBER_FUNC_RE.search(stripped)
        if fm:
            key = 'func ' + norm_sig(signature(body, start))
        else:
            lm = FIELD_RE.search(stripped)
            key = ('let ' + lm.group('name')) if lm else ('other ' + norm_sig(stripped))
        k, dup = key, 1
        while k in members:
            dup += 1
            k = '%s #%d' % (key, dup)
        members[k] = text
    return members


def load(path):
    with open(path, encoding='utf-8', errors='replace') as f:
        lines = f.read().split('\n')
    tops = {}
    for block in split_top(lines):
        key, kind, name = top_key(block)
        k, dup = key, 1
        while k in tops:
            dup += 1
            k = '%s #%d' % (key, dup)
        tops[k] = (kind, name, block)
    return tops


def func_name_of(member_key):
    m = MEMBER_FUNC_RE.search(member_key)
    return m.group('name') if m else None


def diff(old, new):
    out = {'added': [], 'removed': [], 'changed': []}
    for k in sorted(set(new) - set(old)):
        out['added'].append({'key': k, 'kind': new[k][0], 'name': new[k][1], 'text': '\n'.join(new[k][2])})
    for k in sorted(set(old) - set(new)):
        out['removed'].append({'key': k, 'kind': old[k][0], 'name': old[k][1], 'text': '\n'.join(old[k][2])})
    for k in sorted(set(old) & set(new)):
        okind, name, oblock = old[k]
        _, _, nblock = new[k]
        if oblock == nblock:
            continue
        entry = {'key': k, 'kind': okind, 'name': name}
        if okind in ('class', 'struct'):
            om, nm = split_members(oblock), split_members(nblock)
            entry['header_old'] = norm_sig(oblock[0] if not oblock[0].startswith('@') else oblock[-1])
            entry['header_new'] = norm_sig(nblock[0] if not nblock[0].startswith('@') else nblock[-1])
            head_o = next((norm_sig(x) for x in oblock if HEAD_RE.match(x)), '')
            head_n = next((norm_sig(x) for x in nblock if HEAD_RE.match(x)), '')
            entry['header_old'], entry['header_new'] = head_o, head_n
            entry['members_added'] = sorted(set(nm) - set(om))
            entry['members_removed'] = sorted(set(om) - set(nm))
            entry['members_changed'] = [{'key': mk, 'old': om[mk], 'new': nm[mk]}
                                        for mk in sorted(set(om) & set(nm)) if om[mk] != nm[mk]]
            order_only = (not entry['members_added'] and not entry['members_removed']
                          and not entry['members_changed'] and head_o == head_n)
            if order_only:
                # same members, different order: fields order can matter for native layouts, so it is reported
                fo = [x for x in om if x.startswith('let ')]
                fn = [x for x in nm if x.startswith('let ')]
                if fo == fn:
                    continue
                entry['field_order_old'], entry['field_order_new'] = fo, fn
        else:
            entry['old'] = '\n'.join(oblock)
            entry['new'] = '\n'.join(nblock)
        out['changed'].append(entry)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('old')
    ap.add_argument('new')
    ap.add_argument('--json')
    ap.add_argument('--bodies', action='store_true')
    ap.add_argument('--only')
    a = ap.parse_args()
    old, new = load(a.old), load(a.new)
    d = diff(old, new)
    if a.only:
        needle = a.only.lower()
        for k in d:
            d[k] = [e for e in d[k] if needle in e['name'].lower()]
    if a.json:
        with open(a.json, 'w', encoding='utf-8') as f:
            json.dump(d, f, indent=1)
    print('definitions: old %d, new %d; added %d, removed %d, changed %d'
          % (len(old), len(new), len(d['added']), len(d['removed']), len(d['changed'])))
    for e in d['added']:
        print('ADDED    %s' % e['key'])
    for e in d['removed']:
        print('REMOVED  %s' % e['key'])
    for e in d['changed']:
        print('CHANGED  %s' % e['key'])
        if e['kind'] in ('class', 'struct'):
            if e.get('header_old') != e.get('header_new'):
                print('    header: %s  ->  %s' % (e['header_old'], e['header_new']))
            for mk in e.get('members_added', []):
                print('    + %s' % mk)
            for mk in e.get('members_removed', []):
                print('    - %s' % mk)
            for mc in e.get('members_changed', []):
                print('    ~ %s' % mc['key'])
                if a.bodies:
                    print('      --- old\n%s\n      --- new\n%s' % (mc['old'], mc['new']))
            if 'field_order_old' in e:
                print('    field order changed')
        elif a.bodies:
            print('  --- old\n%s\n  --- new\n%s' % (e['old'], e['new']))


if __name__ == '__main__':
    main()
