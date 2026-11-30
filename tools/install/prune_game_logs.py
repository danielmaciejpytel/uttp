"""Delete UTPP log files older than N days (default 7) from the game's red4ext\\logs folder.

Only top-level regular files named utpp-* are touched. Hardlinked files, folders and files in use (game running)
are skipped. Deletion is permanent. Each removed file is appended to a CSV record in the project.
Usage: python prune_game_logs.py [--days 7] [--dry-run] [--quiet]
"""
import argparse
import csv
import os
import stat
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from utpp_paths import game_dir, project_root  # noqa: E402

LOGS = Path(game_dir()) / "red4ext" / "logs"
RECORD = Path(project_root()) / "Research" / "logs" / "other" / "game-log-prune.csv"


def prune(days=7, dry_run=False):
    cutoff = time.time() - days * 86400
    removed, skipped = [], 0
    if not LOGS.is_dir():
        return removed, skipped
    for e in os.scandir(LOGS):
        if not e.name.lower().startswith("utpp-"):
            continue
        try:
            st = os.lstat(e.path)
            if not stat.S_ISREG(st.st_mode) or st.st_nlink > 1 or st.st_mtime >= cutoff:
                continue
            if not dry_run:
                os.remove(e.path)
            removed.append((e.name, st.st_size, time.strftime("%Y-%m-%d %H:%M", time.localtime(st.st_mtime))))
        except OSError:
            skipped += 1
    if removed and not dry_run:
        RECORD.parent.mkdir(parents=True, exist_ok=True)
        new = not RECORD.exists()
        with RECORD.open("a", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            if new:
                w.writerow(["deleted_at", "file", "bytes", "modified"])
            now = time.strftime("%Y-%m-%d %H:%M")
            w.writerows((now, n, s, m) for n, s, m in removed)
    return removed, skipped


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--days", type=float, default=7)
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--quiet", action="store_true")
    a = ap.parse_args()
    removed, skipped = prune(a.days, a.dry_run)
    if not a.quiet:
        print(f"{'would remove' if a.dry_run else 'removed'} {len(removed)} files, "
              f"{sum(s for _, s, _ in removed) / 1e9:.2f} GB; skipped {skipped} (in use or locked)")


if __name__ == "__main__":
    main()
