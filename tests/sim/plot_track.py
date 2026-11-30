"""Draws how the simulated B2 moved, from a run's track.jsonl (tests/sim/track.py).

    python3 tests/sim/plot_track.py data/sim/runs/<name> [map.yaml] [--from S] [--to S]

Writes <run>/track.png: on the map, Nav2's plans, the true path coloured by time with an arrow
every 2 s for the way the robot faced, the stack's own pose (dashed) and the goals; beside it vx,
vy and wz as commanded by Nav2, passed by the collision monitor and achieved, the heading (truth
against the stack's map pose) with the adapter's states, and the slip angle (0 deg walking
forward, 90 deg sideways). Prints, and writes to <run>/track_summary.json, per goal: time, path,
how much of it was walked diagonally or sideways, the end error; and the controller server's CPU
use. The truth is moved into the map frame where the first map pose meets it. Runs on the laptop
(matplotlib); sim-only tooling, so Python.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402

#: Heading arrows along the true path, simulated seconds apart.
ARROW_EVERY_S = 2.0
#: Below this speed the slip angle means nothing, m/s.
MOVING_MPS = 0.08
#: Slip angles, deg: diagonal between these, sideways between the second and 180 minus it.
DIAGONAL_DEG, SIDEWAYS_DEG = 20.0, 60.0
#: A plan whose end moves by more than this starts a new goal, m.
NEW_GOAL_M = 0.3
STATE_COLOURS = {'walking': '#c8e6c9', 'posture': '#ffe0b2', 'stopped': '#ffcdd2'}


def load(path: Path) -> dict[str, list[dict]]:
    """Return the track's samples by kind, in time order."""
    kinds: dict[str, list[dict]] = {}
    for line in path.read_text().splitlines():
        try:
            row = json.loads(line)
        except json.JSONDecodeError:
            continue  # a line cut short when the run was stopped
        kinds.setdefault(row['k'], []).append(row)
    return kinds


def columns(rows: list[dict], *keys: str) -> list[np.ndarray]:
    return [np.array([r[k] for r in rows], dtype=float) for k in ('t', *keys)]


def read_map(path: Path) -> tuple[np.ndarray, list[float]] | None:
    """Return a map's image and extent (x0, x1, y0, y1, metres) from its YAML and PGM."""
    if not path.is_file():
        return None
    meta = yaml.safe_load(path.read_text())
    raw = (path.parent / meta['image']).read_bytes()
    tokens, i = [], 0
    while len(tokens) < 4:  # P5, width, height, maxval, then one whitespace byte
        while raw[i : i + 1].isspace():
            i += 1
        j = i
        while not raw[j : j + 1].isspace():
            j += 1
        tokens.append(raw[i:j])
        i = j
    w, h = int(tokens[1]), int(tokens[2])
    image = np.frombuffer(raw, dtype=np.uint8, count=w * h, offset=i + 1).reshape(h, w)
    res, (ox, oy) = meta['resolution'], meta['origin'][:2]
    return image, [ox, ox + w * res, oy, oy + h * res]


def truth_in_map(truth: dict[str, np.ndarray], mapped: dict[str, np.ndarray]):
    """Return the truth's x, y and yaw in the map frame, aligned at the first map pose."""
    k = int(np.argmin(np.abs(truth['t'] - mapped['t'][0])))
    turn = mapped['yaw'][0] - truth['yaw'][k]
    c, s = math.cos(turn), math.sin(turn)
    dx, dy = truth['x'] - truth['x'][k], truth['y'] - truth['y'][k]
    x = mapped['x'][0] + c * dx - s * dy
    y = mapped['y'][0] + s * dx + c * dy
    return x, y, np.unwrap(truth['yaw'] + turn)


def goals_of(plans: list[dict]) -> list[dict]:
    """Return each goal (a plan whose end moved) with the time Nav2 first planned to it."""
    goals: list[dict] = []
    for p in plans:
        end = p['xy'][-1]
        if not goals or math.dist(end, goals[-1]['xy']) > NEW_GOAL_M:
            goals.append({'t': p['t'], 'xy': end, 'yaw': p['goal_yaw']})
    return goals


def summarise(goals, t, x, y, yaw, vx, vy, end_t, tilt=None) -> list[dict]:
    """Return, per goal, its time, path, diagonal, sideways and backward shares, and the end
    error."""
    rows = []
    for n, g in enumerate(goals):
        until = goals[n + 1]['t'] if n + 1 < len(goals) else end_t
        m = (t >= g['t']) & (t < until)
        if m.sum() < 2:
            continue
        speed = np.hypot(vx[m], vy[m])
        moving = speed > MOVING_MPS
        slip = np.abs(np.degrees(np.arctan2(vy[m], vx[m])))
        diagonal = moving & (slip > DIAGONAL_DEG) & (slip < 180.0 - DIAGONAL_DEG)
        sideways = moving & (slip > SIDEWAYS_DEG) & (slip < 180.0 - SIDEWAYS_DEG)
        # Walking backwards: within the diagonal angle of straight back.
        backward = moving & (slip >= 180.0 - DIAGONAL_DEG)
        last = np.flatnonzero(m)[-1]
        rows.append(
            {
                'goal': n + 1,
                'time_s': round(float(until - g['t']), 1),
                'path_m': round(float(np.sum(np.hypot(np.diff(x[m]), np.diff(y[m])))), 2),
                'moving_share': round(float(moving.mean()), 2),
                'diagonal_share': round(float(diagonal.sum() / max(moving.sum(), 1)), 2),
                'sideways_share': round(float(sideways.sum() / max(moving.sum(), 1)), 2),
                'backward_share': round(float(backward.sum() / max(moving.sum(), 1)), 2),
                'end_error_m': round(math.dist((x[last], y[last]), g['xy']), 3),
                'end_yaw_error_deg': round(
                    math.degrees(abs(math.remainder(yaw[last] - g['yaw'], math.tau))), 1
                ),
            }
        )
        if tilt is not None:
            # The trunk's sway while walking: how steady the gait is on this leg.
            rows[-1]['tilt_rms_deg'] = round(
                float(np.degrees(np.sqrt(np.mean(tilt[m][moving] ** 2)))) if moving.any() else 0.0,
                2,
            )
    return rows


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('run', type=Path)
    parser.add_argument('map', type=Path, nargs='?')
    parser.add_argument('--from', dest='t0', type=float, default=-math.inf)
    parser.add_argument('--to', dest='t1', type=float, default=math.inf)
    args = parser.parse_args()
    kinds = load(args.run / 'track.jsonl')
    keep = lambda rows: [r for r in rows if args.t0 <= r['t'] <= args.t1]  # noqa: E731
    tt, tx, ty, tyaw, tvx, tvy, twz = columns(
        keep(kinds['truth']), 'x', 'y', 'yaw', 'vx', 'vy', 'wz'
    )
    truth = {'t': tt, 'x': tx, 'y': ty, 'yaw': tyaw}
    mt, mx, my, myaw = columns(keep(kinds.get('map', [])), 'x', 'y', 'yaw')
    mapped = {'t': mt, 'x': mx, 'y': my, 'yaw': myaw}
    if len(mt):
        x, y, yaw = truth_in_map(truth, mapped)
    else:
        x, y, yaw = tx, ty, np.unwrap(tyaw)
    plans = keep(kinds.get('plan', []))
    goals = goals_of(plans)

    fig = plt.figure(figsize=(18, 11), constrained_layout=True)
    grid = fig.add_gridspec(5, 2, width_ratios=[1.15, 1])
    ax = fig.add_subplot(grid[:, 0])
    the_map = read_map(args.map or args.run / 'map.yaml')
    if the_map is not None:
        ax.imshow(the_map[0], cmap='gray', extent=the_map[1], origin='upper', alpha=0.6)
    for p in plans:
        xy = np.array(p['xy'])
        ax.plot(xy[:, 0], xy[:, 1], color='tab:blue', lw=0.6, alpha=0.25)
    path = np.column_stack([x, y]).reshape(-1, 1, 2)
    line = LineCollection(np.concatenate([path[:-1], path[1:]], axis=1), cmap='viridis', lw=2.5)
    line.set_array(tt[:-1])
    ax.add_collection(line)
    fig.colorbar(line, ax=ax, shrink=0.5, label='simulated s')
    every = max(1, int(round(ARROW_EVERY_S / max(np.median(np.diff(tt)), 1e-3))))
    ax.quiver(
        x[::every],
        y[::every],
        np.cos(yaw[::every]),
        np.sin(yaw[::every]),
        color='black',
        width=0.003,
        scale=35,
    )
    if len(mt):
        ax.plot(mx, my, 'r--', lw=0.8, label='stack (map pose)')
    for n, g in enumerate(goals):
        ax.plot(*g['xy'], marker='*', ms=14, color='tab:red')
        ax.annotate(str(n + 1), g['xy'], xytext=(6, 6), textcoords='offset points')
    ax.plot(x[0], y[0], 'o', color='tab:green', ms=9, label='start')
    ax.set_aspect('equal')
    ax.autoscale()
    ax.legend(loc='lower right')
    ax.set_title(f'{args.run.name}: true path by time, arrows = facing every {ARROW_EVERY_S:.0f} s')

    series = {k: columns(keep(kinds.get(k, [])), 'vx', 'vy', 'wz') for k in ('nav2', 'monitor')}
    for row, (axis, label) in enumerate((('vx', 'vx m/s'), ('vy', 'vy m/s'), ('wz', 'wz rad/s'))):
        a = fig.add_subplot(grid[row, 1])
        index = ('vx', 'vy', 'wz').index(axis) + 1
        for kind, style in (('nav2', ':'), ('monitor', '--')):
            if len(series[kind][0]):
                a.plot(series[kind][0], series[kind][index], style, lw=0.8, label=kind)
        a.plot(tt, (tvx, tvy, twz)[index - 1], lw=1.2, label='achieved')
        a.set_ylabel(label)
        a.legend(loc='upper right', fontsize=7)
    a_yaw = fig.add_subplot(grid[3, 1])
    for s, s_next in zip(kinds.get('state', []), kinds.get('state', [])[1:] + [None]):
        colour = STATE_COLOURS.get(s['s'])
        if colour:
            a_yaw.axvspan(s['t'], s_next['t'] if s_next else tt[-1], color=colour, lw=0)
    a_yaw.plot(tt, np.degrees(yaw), label='truth')
    if len(mt):
        a_yaw.plot(mt, np.degrees(np.unwrap(myaw)), '--', label='stack')
    a_yaw.set_ylabel('heading deg')
    a_yaw.legend(loc='upper right', fontsize=7)
    a_slip = fig.add_subplot(grid[4, 1])
    moving = np.hypot(tvx, tvy) > MOVING_MPS
    a_slip.plot(tt[moving], np.degrees(np.arctan2(tvy, tvx))[moving], '.', ms=2)
    a_slip.set_ylabel('slip deg')
    a_slip.set_xlabel('simulated s')
    for a in fig.axes[2:]:
        for g in goals:
            a.axvline(g['t'], color='tab:red', lw=0.5, alpha=0.5)

    truth_rows = keep(kinds['truth'])
    tilt = (
        np.hypot([r['roll'] for r in truth_rows], [r['pitch'] for r in truth_rows])
        if truth_rows and 'roll' in truth_rows[0]
        else None
    )
    rows = summarise(goals, tt, x, y, yaw, tvx, tvy, tt[-1], tilt)
    _, pct, hz = columns(kinds.get('cpu', []), 'controller_pct', 'command_hz')
    cpu = {}
    if len(pct):
        cpu = {
            'controller_cpu_mean_pct': round(float(pct.mean()), 1),
            'controller_cpu_p95_pct': round(float(np.percentile(pct, 95)), 1),
            'controller_cpu_max_pct': round(float(pct.max()), 1),
            'command_hz_mean': round(float(hz.mean()), 1),
        }
    fig.suptitle(' '.join(f'{k} {v}' for k, v in cpu.items()) or 'no CPU samples')
    fig.savefig(args.run / 'track.png', dpi=110)
    (args.run / 'track_summary.json').write_text(json.dumps({'goals': rows, **cpu}, indent=1))
    for r in rows:
        print(r)
    print(cpu)


if __name__ == '__main__':
    main()
