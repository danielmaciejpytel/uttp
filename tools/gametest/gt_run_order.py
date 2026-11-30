"""Order of the full in-game run (night.py --set full, or --order <file>): run_order.json next to this file, editable by hand.

File format (JSON):
  {"comment": text or [lines],
   "order": [entry, ...]}
  entry = a set name (loco, states, playground_traversal ... - night.py --help lists them), a scenario of scenarios.json /
          scenarios_playground.json or a macro (weapon_draw_aim_holster, melee_fists, vehicle_mount_exit ...),
          or {"run": <one of those>, "note": text}.
The entries run top to bottom; a scenario reached twice runs once, at its first place. 'full' itself cannot be an entry.
"""
from __future__ import annotations

import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
ORDER_FILE = os.path.join(HERE, 'run_order.json')
FULL = 'full'


class OrderError(ValueError):
    pass


def load_order(path: str = ORDER_FILE) -> list[dict]:
    """The entries of an order file as [{'run': name, 'note': text}]; OrderError (with the file name) when the file cannot be
    read or an entry has the wrong shape."""
    name = os.path.basename(path)
    try:
        with open(path, encoding='utf-8') as f:
            data = json.load(f)
    except OSError as e:
        raise OrderError(f'run order file {path}: cannot be read ({e.strerror or e})') from None
    except ValueError as e:
        raise OrderError(f'run order file {path}: not valid JSON ({e})') from None
    order = data.get('order') if isinstance(data, dict) else None
    if not isinstance(order, list) or not order:
        raise OrderError(f'{name}: "order" must be a non-empty list of set / scenario / macro names')
    out = []
    for i, e in enumerate(order, start=1):
        if isinstance(e, dict):
            run, note = e.get('run'), e.get('note', '')
        else:
            run, note = e, ''
        if not isinstance(run, str) or not run.strip() or ',' in run:
            raise OrderError(f'{name}: entry {i} {e!r}: a name (text without commas) or {{"run": name, "note": text}} expected')
        if not isinstance(note, str):
            raise OrderError(f'{name}: entry {i}: "note" must be text')
        out.append({'run': run.strip(), 'note': note})
    return out


def validate_order(entries: list[dict], sets: dict, macros: dict, scenarios, path: str = ORDER_FILE) -> list[str]:
    """Problems of the entries (empty = OK): every name must be a set, a macro or a scenario."""
    name = os.path.basename(path)
    errs = []
    for i, e in enumerate(entries, start=1):
        run = e['run']
        if run == FULL:
            errs.append(f'{name}: entry {i}: "{FULL}" cannot be part of the full order')
        elif run not in sets and run not in macros and run not in scenarios:
            errs.append(f'{name}: entry {i} {run!r}: not a set, macro or scenario (sets: {", ".join(sorted(sets))})')
    return errs


def expand_spec(spec: str, entries: list[dict]) -> str:
    """A --set text with every 'full' replaced by the order entries (other parts stay in their place)."""
    parts = []
    for p in (x.strip() for x in spec.split(',')):
        if not p:
            continue
        parts += [e['run'] for e in entries] if p == FULL else [p]
    return ','.join(parts)


def uses_full(spec: str | None) -> bool:
    return FULL in [p.strip() for p in (spec or '').split(',')]


def parts_before_full(spec: str | None) -> str:
    """The --set parts in front of the first 'full', joined with commas ('' = none)."""
    parts = [p.strip() for p in (spec or '').split(',') if p.strip()]
    return ','.join(parts[:parts.index(FULL)] if FULL in parts else parts)


def plan_lines(entries: list[dict], resolve, path: str = ORDER_FILE, before=()) -> list[str]:
    """--dry-run: the resolved order, one line per entry with the scenarios it adds (a scenario already added earlier is
    shown in brackets: it is not run again). resolve(name) -> [scenario / macro names]. before = the names the --set parts
    in front of 'full' run first (they keep positions 1..n, the order is numbered after them)."""
    out = [f'     run order ({path}): {len(entries)} entries'
           + (f', numbered after the {len(before)} scenarios of the --set parts before it' if before else '')]
    seen: set = set(before)
    k = len(seen)
    for i, e in enumerate(entries, start=1):
        names = resolve(e['run'])
        shown = []
        for n in names:
            if n in seen:
                shown.append(f'[{n}]')
            else:
                k += 1
                seen.add(n)
                shown.append(f'{k}.{n}')
        out.append(f'       {i:2}. {e["run"]}' + (f' ({e["note"]})' if e['note'] else '') + ': ' + ' '.join(shown))
    return out
