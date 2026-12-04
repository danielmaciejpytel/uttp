"""Time stamps of the run files (checkpoints, step and case windows)."""
from __future__ import annotations

from datetime import datetime


def parse_time(s) -> datetime:
    """'YYYY-MM-DD HH:MM:SS[.ffffff]' as a datetime; a datetime is returned unchanged."""
    if isinstance(s, datetime):
        return s
    return datetime.strptime(s, '%Y-%m-%d %H:%M:%S.%f' if '.' in s else '%Y-%m-%d %H:%M:%S')
