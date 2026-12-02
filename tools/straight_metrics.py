"""
How straight the car drove: the straight tour's numbers (controller_compare.py).

Ben, 29 Nov: "we want stable straight lines". On the proving ground's road the car
"goes curve then straightens out" when it pulls away. Each straight leg starts from a
standstill and drives along a line: the road's centre line, through the goal, along the
goal's heading. These numbers say how far it strayed from that line.

No ROS here, so the tests run anywhere (tools/tests/test_straight_metrics.py).

  the start swing      in the first SWING_M m after moving off: the furthest sideways
                       from the line, and the largest heading error
  the steady wander    after the first STEADY_M m: metres off the line, RMS and worst
  the steering         ego's steering rate (rad/s RMS) from moving off to the end
  the recovery         a leg that starts off the line: how far it crossed to the other
                       side, and the metres driven before it stayed within SETTLED_M

Inputs are plain series, as drive_metrics.py's: truth [(t, x, y, yaw)] (map frame, m,
rad), steering [(t, angle)] (rad), line (x, y, heading).
"""

import math

MOVED = 0.1        # m from where it stood: the car has moved off (drive_metrics.MOVED)
SWING_M = 5.0      # m after moving off: the start swing's window
STEADY_M = 10.0    # m after moving off: from here on, the steady wander
SETTLED_M = 0.25   # m: this near the line, the recovery is over
OFF_START_M = 0.25  # m: a leg that starts further off the line than this is a recovery


def wrap(angle):
    """Return an angle in (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def along_line(truth, line):
    """
    Return [(t, along m, sideways m, heading error rad)] for each sample.

    Sideways is + to the left of the line (REP-103); the heading error is the car's yaw
    less the line's, + to the left.
    """
    x0, y0, heading = line
    c, s = math.cos(heading), math.sin(heading)
    return [(t, (x - x0) * c + (y - y0) * s, -(x - x0) * s + (y - y0) * c,
             wrap(yaw - heading)) for t, x, y, yaw in truth]


def driven(truth):
    """Return [metres driven up to each sample] of a track."""
    out, total = [], 0.0
    for i, (_, x, y, _) in enumerate(truth):
        if i:
            total += math.hypot(x - truth[i - 1][1], y - truth[i - 1][2])
        out.append(total)
    return out


def moved_off(truth, moved=MOVED):
    """Return the index of the first sample `moved` m from the first one, or None."""
    if not truth:
        return None
    _, x0, y0, _ = truth[0]
    return next((i for i, (_, x, y, _) in enumerate(truth)
                 if math.hypot(x - x0, y - y0) >= moved), None)


def scores(truth, steering, line):
    """
    Return the straight scores of one leg, as a summary row's keys (see COLUMNS).

    NaN for a score the leg has no samples for (it never moved off, or never drove past
    STEADY_M).
    """
    nan = math.nan
    row = {'start_offset_m': nan, 'swing_side_m': nan, 'swing_heading_deg': nan,
           'wander_rms_m': nan, 'wander_max_m': nan, 'straight_steer_rate': nan,
           'recovery_overshoot_m': nan, 'recovery_settle_m': nan}
    if not truth:
        return row
    offsets = along_line(truth, line)
    first = offsets[0][2]
    row['start_offset_m'] = abs(first)
    i = moved_off(truth)
    if i is None:
        return row
    metres = driven(truth)
    base = metres[i]
    after = [(m - base, o) for m, o in zip(metres[i:], offsets[i:])]
    swing = [o for m, o in after if m <= SWING_M]
    row['swing_side_m'] = max(abs(o[2]) for o in swing)
    row['swing_heading_deg'] = math.degrees(max(abs(o[3]) for o in swing))
    steady = [o[2] for m, o in after if m > STEADY_M]
    if steady:
        row['wander_rms_m'] = math.sqrt(sum(e * e for e in steady) / len(steady))
        row['wander_max_m'] = max(abs(e) for e in steady)
    t0 = truth[i][0]
    moving = [(t, a) for t, a in steering if t >= t0]
    rates = [(b[1] - a[1]) / (b[0] - a[0]) for a, b in zip(moving, moving[1:])
             if b[0] > a[0]]
    if rates:
        row['straight_steer_rate'] = math.sqrt(sum(r * r for r in rates) / len(rates))
    if abs(first) > OFF_START_M:
        side = math.copysign(1.0, first)
        row['recovery_overshoot_m'] = max(0.0, max(-side * o[2] for _, o in after))
        # The metres driven before the car came within SETTLED_M and stayed there.
        last_out = max((k for k, (_, o) in enumerate(after) if abs(o[2]) > SETTLED_M),
                       default=None)
        if last_out is None:
            row['recovery_settle_m'] = 0.0
        elif last_out + 1 < len(after):
            row['recovery_settle_m'] = after[last_out + 1][0]
    return row


# (key, what it is, format): drive_metrics.table()'s rows for the straight scores.
COLUMNS = [
    ('start_offset_m', 'Straight: off the line at the start (m)', '{:.2f}'),
    ('swing_side_m', f'Start swing: furthest off the line, first {SWING_M:g} m (m)', '{:.2f}'),
    ('swing_heading_deg', f'Start swing: heading off the line, worst, first {SWING_M:g} m '
     '(deg)', '{:.1f}'),
    ('wander_rms_m', f'Steady wander: off the line after {STEADY_M:g} m (m RMS)', '{:.3f}'),
    ('wander_max_m', f'Steady wander: off the line after {STEADY_M:g} m, worst (m)', '{:.2f}'),
    ('straight_steer_rate', "Straight: ego's steering rate from moving off (rad/s RMS)",
     '{:.3f}'),
    ('recovery_overshoot_m', 'Recovery: crossed to the other side of the line (m)', '{:.2f}'),
    ('recovery_settle_m', f'Recovery: metres before it stayed within {SETTLED_M:g} m',
     '{:.1f}'),
]
KEYS = tuple(k for k, *_ in COLUMNS)


def mean_row(rows):
    """Return the mean of each straight score over rows (None rows skipped); NaN if none."""
    out = {}
    for key in KEYS:
        values = [r[key] for r in rows if r and isinstance(r.get(key), (int, float))
                  and not math.isnan(r[key])]
        out[key] = sum(values) / len(values) if values else math.nan
    return out


def worst_row(rows):
    """Return the worst (largest) of each straight score over rows; NaN if none."""
    out = {}
    for key in KEYS:
        values = [r[key] for r in rows if r and isinstance(r.get(key), (int, float))
                  and not math.isnan(r[key])]
        out[key] = max(values) if values else math.nan
    return out
