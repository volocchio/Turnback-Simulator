"""Winds-aloft table parsing for the sidebar editor.

The sidebar lets the pilot type rows of (altitude AGL, direction, speed).
Direction conventions, kept stable so existing entries behave as before:

* blank (empty cell) or 0   -> "speed only": use the surface wind direction
  at that altitude (the original meaning of 0).
* 1-359                     -> wind FROM that true bearing.
* 360                       -> wind FROM due north (so north can be entered
  without colliding with the "speed only" 0).

Anything above 360 or below 0 is wrapped with modulo 360, and a wrapped
result of 0 (e.g. 720) is treated as 360 (north), since the pilot gave a
direction explicitly.
"""
from __future__ import annotations

import math
from typing import Iterable, Optional

NORTH = 360.0


def _num(v) -> Optional[float]:
    try:
        f = float(v)
    except (TypeError, ValueError):
        return None
    if math.isnan(f) or math.isinf(f):
        return None
    return f


def normalize_direction(d) -> Optional[float]:
    """Return a FROM bearing in (0, 360], or None for speed-only / blank."""
    f = _num(d)
    if f is None or f == 0.0:
        return None
    wrapped = f % 360.0
    return NORTH if wrapped == 0.0 else wrapped


def editor_direction_for_surface(wind_from_true, wind_speed_kt) -> int:
    """Direction to pre-fill in a new winds-aloft row.

    Zero means "speed only" in the table, so a surface wind from due north
    is shown as 360 to keep it an explicit direction.  Calm surface wind
    pre-fills 0 (speed only), as before.
    """
    if not (_num(wind_speed_kt) or 0) > 0:
        return 0
    f = _num(wind_from_true)
    if f is None:
        return 0
    d = int(round(f)) % 360
    return int(NORTH) if d == 0 else d


def parse_wind_rows(rows: Iterable, runway_heading_true: float = 0.0,
                    use_airport_db: bool = True):
    """Convert editor rows into the engine's two profile lists.

    rows: iterable of mappings with keys "Alt (ft)", "Dir (°)", "Kt".
    Returns (wind_profile, wind_dir_profile):
      wind_profile      [(alt_ft, speed_kt), ...]  for rows with alt > 0
      wind_dir_profile  [(alt_ft, runway_relative_deg), ...] or None when
                        no row carries a direction.
    Rows with a blank altitude or speed, or an altitude <= 0, are ignored.
    """
    wind_profile = []
    wind_dir_profile = []
    for row in rows:
        a = _num(row.get("Alt (ft)"))
        s = _num(row.get("Kt"))
        if a is None or s is None or a <= 0:
            continue
        wind_profile.append((a, s))
        d = normalize_direction(row.get("Dir (°)"))
        if d is None:
            continue
        if use_airport_db:
            rel = (d - float(runway_heading_true)) % 360.0
        else:
            rel = d % 360.0
        wind_dir_profile.append((a, rel))
    return wind_profile, (wind_dir_profile or None)
