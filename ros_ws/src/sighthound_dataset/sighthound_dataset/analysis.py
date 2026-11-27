"""The numbers of a bag report, on plain arrays: a topic's rate and gaps, the lidar's floor noise
and body returns, an image's sharpness, the held commands of a drive and the robot's response.

No ROS here, so the arithmetic is tested on its own; bag_report.py reads the bag.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import cv2
import numpy as np

#: A robot moving slower than this counts as standing, m/s and rad/s.
STILL_MPS = 0.03
STILL_RPS = 0.03
#: A command held this long or longer is a step of the gait's response, s.
MIN_STEP_S = 1.5
#: Every n-th image and cloud is analysed: enough for statistics, far less work.
IMAGE_EVERY = 5
CLOUD_EVERY = 5


@dataclass
class Series:
    """One topic's arrival times (bag clock, s), sizes (bytes) and, for the messages decoded, the
    lag from their header stamp to their arrival (s)."""

    received: list[float] = field(default_factory=list)
    lags: list[float] = field(default_factory=list)
    sizes: list[int] = field(default_factory=list)


def rate_stats(s: Series) -> dict:
    """Return a topic's count, rate (Hz), interval spread and largest gap (s), and stamp lag."""
    t = np.asarray(s.received)
    out = {'count': len(t), 'mean_bytes': float(np.mean(s.sizes)) if s.sizes else 0.0}
    if len(t) >= 2:
        dt = np.diff(t)
        out |= {
            'rate_hz': float((len(t) - 1) / (t[-1] - t[0])) if t[-1] > t[0] else 0.0,
            'interval_std_s': float(np.std(dt)),
            'max_gap_s': float(np.max(dt)),
        }
    if s.lags:
        out |= {
            'stamp_lag_median_s': float(np.median(s.lags)),
            'stamp_lag_max_s': float(np.max(s.lags)),
        }
    return out


def floor_noise_m(xyz: np.ndarray) -> float | None:
    """Return the spread of the floor's returns about a plane through them, m.

    The floor's candidates are the returns 1 to 4 m out within 15 cm of their lowest decile; a
    plane is fitted to them, and fitted again to those within 5 cm of it, twice, so a low object
    or a wall's foot does not tilt it. None with fewer than 100 floor returns.
    """
    r = np.hypot(xyz[:, 0], xyz[:, 1])
    near = xyz[(r > 1.0) & (r < 4.0)]
    if len(near) < 200:
        return None
    floor = near[near[:, 2] < np.percentile(near[:, 2], 10) + 0.15]
    for _ in range(3):
        if len(floor) < 100:
            return None
        a = np.c_[floor[:, 0], floor[:, 1], np.ones(len(floor))]
        coef, *_ = np.linalg.lstsq(a, floor[:, 2], rcond=None)
        residual = floor[:, 2] - a @ coef
        inliers = np.abs(residual) < 0.05
        if inliers.all():
            break
        floor = floor[inliers]
    return float(np.std(residual))


def body_returns(xyz: np.ndarray, box: tuple[list[float], list[float]] | None) -> int:
    """Return how many points fall inside the robot's body box (lidar frame), when one is known."""
    if box is None:
        return 0
    lo, hi = np.asarray(box[0]), np.asarray(box[1])
    return int(np.count_nonzero(((xyz >= lo) & (xyz <= hi)).all(axis=1)))


def sharpness(gray: np.ndarray) -> float:
    """Return the variance of the Laplacian: higher is sharper, motion blur lowers it."""
    return float(cv2.Laplacian(gray, cv2.CV_64F).var())


def steps_of(times: np.ndarray, commands: np.ndarray, min_s: float = MIN_STEP_S) -> list[tuple]:
    """Return the held commands: (start, end, command) where it stayed within 1 % of its value
    for at least ``min_s`` seconds; the zero command included (a stop)."""
    out = []
    i = 0
    while i < len(times):
        j = i
        while j + 1 < len(times) and np.allclose(commands[j + 1], commands[i], atol=0.01):
            j += 1
        if times[j] - times[i] >= min_s:
            out.append((float(times[i]), float(times[j]), commands[i].tolist()))
        i = j + 1
    return out


def response(step: tuple, t: np.ndarray, v: np.ndarray, axis: int) -> dict:
    """Return how the robot followed one held command along ``axis`` (0 vx, 1 vy, 2 wz).

    The speed reached is the median over the step's second half; the lag is the time to 90 % of
    it.
    """
    start, end, cmd = step
    inside = (t >= start) & (t <= end)
    if np.count_nonzero(inside) < 5:
        return {}
    tt, vv = t[inside], v[inside, axis]
    reached = float(np.median(vv[tt >= (start + end) / 2]))
    out = {
        'command': cmd[axis],
        'reached': reached,
        'gain': reached / cmd[axis] if abs(cmd[axis]) > 1e-6 else None,
    }
    if abs(reached) > 1e-3:
        above = np.nonzero(np.abs(vv) >= 0.9 * abs(reached))[0]
        if len(above):
            out['lag_s'] = float(tt[above[0]] - start)
    return out
