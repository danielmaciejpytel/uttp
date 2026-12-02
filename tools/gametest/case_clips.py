"""Cut a 1x clip of every playground case of a night run from its recording, cropped on V, with a caption.

Usage: python -I case_clips.py <night run dir> [--out DIR] [--topic TEXT] [--pre 2.5] [--post 3.5] [--crop 0.6]
                               [--centre 0.5,0.55] [--width 1280] [--name TEXT] [--captions FILE] [--list]

Reads <run>/summary.json (recording path and clock) and the UTPP log of the run (<run>/logs/utpp-*.log, rotated parts oldest
first). Each case starts at its mark line ('[night] PGRUN case=<name>'); its key moment is the first traversal start
('UTPP trav: action=') after the mark, else its first strike ('MMMASK on'), else the mark + DEFAULT_KEY_S. The clip runs
from --pre s before the key moment to --post s after the last moment of the case (its last hand-back from a traversal to the
motion system, 'MMGATE gate=0x0 (was 0x110)', so a mantle-climb chain and the restart after it are in the clip; else the key
moment), never before the mark or past the next mark, at real time (1x).
Video seconds = log time - clock_offset_s - video_start (the clock of summary.json, as the contact sheets use it).

The cases of the set playground_video look at V from the side (gt_playground_cases cam_side), V close to the middle of the
picture: the clip keeps the --crop part of the picture (width and height fraction) around --centre (fractions of the picture;
the camera's shoulder offset puts V a little off the middle) and scales it to --width. The caption is the case's label
(gt_playground_cases 'label') and the verdict of the run, drawn from a UTF-8 text file. A local captions file (--captions, by
default Data\\gametest\\case_captions.json of the project folder when it exists; not part of the repository) may give other
words: {"cases": {<scenario name>: caption}, "verdicts": {"PASS": word, ...}}; a case or verdict it lacks keeps the default.

Output: Media\\mp4\\<run date>_<topic>_<run stamp>\\NN_<case>.mp4 of the project folder (the outermost folder above this
file with Source and Build, or UTPP_PROJECT_ROOT), one flat folder per run, listed in Media\\mp4\\README.md. An existing
clip is never replaced (the clip is skipped and reported). --list prints the plan and cuts nothing.
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import re
import subprocess
import sys
import tempfile
from datetime import datetime, timedelta

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import gt_playground_cases as pgc  # noqa: E402

DEFAULT_KEY_S = 3.0
LOG_TS = re.compile(r'^\[(\d{4}-\d\d-\d\d \d\d:\d\d:\d\d\.\d+)\]')
MARK_RE = re.compile(r'\[night\] PGRUN case=(\S+)')
VERDICT_WORDS = {'PASS': 'passed', 'FAIL': 'failed', 'SKIP': 'skipped', 'TIMEOUT': 'stopped',
                 'INVALID': 'setup wrong'}


def project_root() -> str:
    """UTPP_PROJECT_ROOT, else the outermost folder above this file that holds both Source and Build (a working copy inside
    the project folder resolves to the project itself, so the clips land in the one Media folder)."""
    env = os.environ.get('UTPP_PROJECT_ROOT')
    if env:
        return env
    found, d = None, HERE
    while os.path.dirname(d) != d:
        d = os.path.dirname(d)
        if os.path.isdir(os.path.join(d, 'Source')) and os.path.isdir(os.path.join(d, 'Build')):
            found = d
    return found or os.path.abspath(os.path.join(HERE, '..', '..', '..'))


def default_captions() -> str:
    return os.path.join(project_root(), 'Data', 'gametest', 'case_captions.json')


def load_captions(path: str) -> dict:
    """{'cases': {scenario name: caption}, 'verdicts': {verdict: word}} of a local captions file; {} when there is none."""
    if not path or not os.path.isfile(path):
        return {}
    with open(path, encoding='utf-8') as f:
        d = json.load(f)
    return {'cases': dict(d.get('cases') or {}), 'verdicts': dict(d.get('verdicts') or {})}


def ffmpeg_path() -> str:
    return os.path.join(project_root(), 'Tools', 'pylibs', 'imageio_ffmpeg', 'binaries', 'ffmpeg-win-x86_64-v7.1.exe')


def _t(s) -> datetime:
    if isinstance(s, datetime):
        return s
    return datetime.strptime(s, '%Y-%m-%d %H:%M:%S.%f' if '.' in s else '%Y-%m-%d %H:%M:%S')


def log_parts(run_dir: str) -> list[str]:
    """The UTPP log files of the run, oldest first: utpp-<stamp>.<N>.log (higher N = older) before utpp-<stamp>.log."""
    def key(p):
        m = re.search(r'\.(\d+)\.log$', p)
        return (re.sub(r'(\.\d+)?\.log$', '', os.path.basename(p)), -int(m.group(1)) if m else 0)
    return sorted((p for p in glob.glob(os.path.join(run_dir, 'logs', 'utpp-*.log'))
                   if re.match(r'utpp-\d{4}-\d\d-\d\d-\d\d-\d\d-\d\d(\.\d+)?\.log$', os.path.basename(p))), key=key)


def case_spans(text: str) -> list[dict]:
    """[{'name', 'mark', 'end' (next mark or last line), 'key', 'key_why', 'last' (the last hand-back after a traversal start,
    else None)}] of every playground case in a log text (datetimes)."""
    spans, cur, last = [], None, None
    for raw in text.splitlines():
        m = LOG_TS.match(raw)
        if not m:
            continue
        t = _t(m.group(1))
        last = t
        mk = MARK_RE.search(raw)
        if mk:
            if cur:
                cur['end'] = t
                spans.append(cur)
            name = mk.group(1).strip('\'"')
            cur = ({'name': name, 'mark': t, 'end': None, 'key': None, 'key_why': None, 'last': None}
                   if pgc.is_case(name) else None)
            continue
        if cur and cur['key_why'] == 'traversal' and 'UTPP MMGATE gate=0x0 (was 0x110)' in raw:
            cur['last'] = t
        if cur and cur['key'] is None:
            if 'UTPP trav: action=' in raw:
                cur['key'], cur['key_why'] = t, 'traversal'
            elif re.search(r'MMMASK on reasons=0x[13] ', raw):
                cur['key'], cur['key_why'] = t, 'strike'
    if cur:
        cur['end'] = last
        spans.append(cur)
    for s in spans:
        if s['key'] is None:
            s['key'], s['key_why'] = s['mark'] + timedelta(seconds=DEFAULT_KEY_S), 'mark'
    return spans


def clip_window(span: dict, v0: datetime, offset: float = 0.0, pre: float = 2.5, post: float = 3.5,
                dur: float = 0.0) -> tuple[float, float]:
    """(start, end) video seconds of a case span (case_spans): from `pre` s before its key moment (never before the mark) to
    `post` s after its last moment (never past the next mark), inside the recording (dur 0 = length unknown).
    Video seconds = log time - offset - v0."""
    def vs(t: datetime) -> float:
        return (t - v0).total_seconds() - offset

    a = max(vs(span['key']) - pre, vs(span['mark']))
    last = max(span['key'], span['last']) if span.get('last') else span['key']
    b = min(vs(last) + post, vs(span['end']) if span.get('end') else vs(last) + post)
    return max(a, 0.0), (min(b, dur) if dur else b)


def run_log_text(run_dir: str) -> str:
    """The UTPP log of the run, its rotated parts oldest first, as one text."""
    text = ''
    for p in log_parts(run_dir):
        with open(p, encoding='utf-8', errors='replace') as f:
            text += f.read()
    return text


def plan(run_dir: str, pre: float = 2.5, post: float = 3.5, name_filter: str = '',
         captions: dict | None = None) -> tuple[str | None, list[dict], str]:
    """(recording path, clip items, why there is nothing to cut): each item {'name', 'label', 'verdict', 'start', 'end' (video
    seconds), 'key_why', 'caption'}. captions = load_captions() (local words; {} = the defaults). Nothing is cut."""
    captions = captions or {}
    with open(os.path.join(run_dir, 'summary.json'), encoding='utf-8') as f:
        summary = json.load(f)
    rec, ck = summary.get('recording') or {}, summary.get('clock') or {}
    video = next((p for p in (rec.get('path'), rec.get('recording_original')) if p and os.path.isfile(p)), None)
    if not video or not ck.get('video_start'):
        return None, [], 'no usable recording in the run'
    v0, dur, offset = _t(ck['video_start']), float(ck.get('duration_s') or 0.0), float(ck.get('clock_offset_s') or 0.0)
    text = run_log_text(run_dir)
    verdicts = {}
    cyc = os.path.join(run_dir, 'cycle.json')
    if os.path.isfile(cyc):
        with open(cyc, encoding='utf-8') as f:
            for s in json.load(f).get('scenarios', []):
                verdicts[s.get('name')] = s.get('verdict')

    items = []
    for s in case_spans(text):
        if name_filter and name_filter not in s['name']:
            continue
        c = pgc.CASES[pgc.CASE_NAMES.index(s['name'])]
        a, b = clip_window(s, v0, offset, pre, post, dur)
        if b - a < 0.5:
            continue
        verdict = verdicts.get(s['name']) or '?'
        label = (captions.get('cases') or {}).get(s['name']) or c.get('label') or c['note']
        word = (captions.get('verdicts') or {}).get(verdict) or VERDICT_WORDS.get(verdict, verdict)
        items.append({'name': s['name'], 'label': label, 'verdict': verdict, 'start': round(a, 2), 'end': round(b, 2),
                      'key_why': s['key_why'],
                      'caption': f'{label} - {word}'})
    return video, items, '' if items else 'no playground case in the log of the run'


def cut_command(video: str, it: dict, out: str, caption_file: str, ffmpeg: str, crop: float = 0.6,
                centre: tuple = (0.5, 0.55), width: int = 1280) -> list[str]:
    """ffmpeg: [start, end) at 1x, the crop x crop part of the picture around centre (kept inside the picture), scaled to
    width, the caption from caption_file (UTF-8) at the top; -n: an existing output file is never replaced."""
    cx, cy = centre
    x = f'max(0\\,min(iw-iw*{crop}\\,iw*{cx}-iw*{crop}/2))'        # '\,' = a comma inside a filter option
    y = f'max(0\\,min(ih-ih*{crop}\\,ih*{cy}-ih*{crop}/2))'
    font = 'C\\:/Windows/Fonts/arial.ttf'
    tf = caption_file.replace('\\', '/').replace(':', '\\:')
    vf = (f'crop=iw*{crop}:ih*{crop}:{x}:{y},scale={width}:-2,'
          f"drawtext=fontfile='{font}':textfile='{tf}':x=20:y=20:fontsize=30:fontcolor=white:box=1:boxcolor=black@0.6:"
          'boxborderw=8')
    return [ffmpeg, '-hide_banner', '-loglevel', 'error', '-n', '-ss', f'{it["start"]:.2f}', '-i', video,
            '-t', f'{it["end"] - it["start"]:.2f}', '-vf', vf, '-an', '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '23',
            '-pix_fmt', 'yuv420p', '-movflags', '+faststart', out]


def default_out(run_dir: str, topic: str) -> str:
    """Media\\mp4\\<run date>_<topic>_<run stamp>: one folder per run, so a second run of the same day never meets the clips
    of the first."""
    stamp = os.path.basename(os.path.abspath(run_dir))
    date = (f'{stamp[:4]}-{stamp[4:6]}-{stamp[6:8]}' if len(stamp) >= 8 and stamp[:8].isdigit()
            else datetime.now().strftime('%Y-%m-%d'))
    tag = re.sub(r'[^A-Za-z0-9_-]+', '_', stamp)
    return os.path.join(project_root(), 'Media', 'mp4', f'{date}_{topic}_{tag}')


def make_clips(run_dir: str, out: str, items: list[dict], video: str, ffmpeg: str, crop: float, centre: tuple,
               width: int, runner=subprocess.run) -> list[dict]:
    """Cut the items into `out` (NN_<case>.mp4) and list the folder in Media\\mp4\\README.md when `out` is a folder of it.
    A clip whose file exists already is skipped (never replaced). Returns the items that came out, with 'path'."""
    import failure_clips
    os.makedirs(out, exist_ok=True)
    done = []
    with tempfile.TemporaryDirectory() as tmp:
        for i, it in enumerate(items, 1):
            cap = os.path.join(tmp, f'{i:02d}.txt')
            with open(cap, 'w', encoding='utf-8', newline='\n') as f:
                f.write(it['caption'])
            path = os.path.join(out, f'{i:02d}_{it["name"]}.mp4')
            if os.path.exists(path):
                print(f'clip {path} exists: not replaced', file=sys.stderr)
                continue
            try:
                runner(cut_command(video, it, path, cap, ffmpeg, crop, centre, width), check=True)
            except (OSError, subprocess.SubprocessError) as e:
                print(f'clip {path} failed: {e!r}', file=sys.stderr)
                continue
            done.append(dict(it, path=path))
    if not done:
        try:
            os.rmdir(out)
        except OSError:
            pass
        return done
    if os.path.normcase(os.path.dirname(os.path.abspath(out))) == \
            os.path.normcase(os.path.join(project_root(), 'Media', 'mp4')):
        failure_clips.add_readme_row(out)
    return done


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('run_dir')
    ap.add_argument('--out', default='')
    ap.add_argument('--topic', default='playground_video')
    ap.add_argument('--pre', type=float, default=2.5)
    ap.add_argument('--post', type=float, default=3.5)
    ap.add_argument('--crop', type=float, default=0.6)
    ap.add_argument('--centre', default='0.5,0.55')
    ap.add_argument('--width', type=int, default=1280)
    ap.add_argument('--name', default='')
    ap.add_argument('--ffmpeg', default='')
    ap.add_argument('--captions', default='', help='local captions file (default: Data\\gametest\\case_captions.json)')
    ap.add_argument('--list', action='store_true')
    a = ap.parse_args(argv)
    if not 0.2 <= a.crop <= 1.0:
        ap.error('--crop must be within 0.2 .. 1.0')
    centre = tuple(float(v) for v in a.centre.split(','))
    video, items, why = plan(os.path.abspath(a.run_dir), a.pre, a.post, a.name,
                             load_captions(a.captions or default_captions()))
    if not items:
        print(why)
        return 1
    out = a.out or default_out(a.run_dir, re.sub(r'[^A-Za-z0-9_-]+', '_', a.topic))
    for it in items:
        print(f'{it["name"]}: {it["start"]:.2f} .. {it["end"]:.2f} s ({it["key_why"]})  {it["caption"]}')
    if a.list:
        print(f'{len(items)} clips -> {out} (not cut: --list)')
        return 0
    done = make_clips(a.run_dir, out, items, video, a.ffmpeg or ffmpeg_path(), a.crop, centre, a.width)
    print(f'{len(done)}/{len(items)} clips in {out}')
    return 0 if len(done) == len(items) else 1


if __name__ == '__main__':
    sys.dont_write_bytecode = True
    sys.exit(main())
