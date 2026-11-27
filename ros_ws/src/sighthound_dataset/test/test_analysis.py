"""The bag report's arithmetic on synthetic data, without ROS."""

import numpy as np

from sighthound_dataset.analysis import Series, floor_noise_m, rate_stats, response, steps_of


def test_floor_noise_ignores_walls_and_low_objects():
    rng = np.random.default_rng(1)
    n = 4000
    angle, r = rng.uniform(0, 2 * np.pi, n), rng.uniform(1.0, 4.0, n)
    floor = np.c_[r * np.cos(angle), r * np.sin(angle), -0.7 + rng.normal(0, 0.01, n)]
    wall = np.c_[np.full(800, 3.0), rng.uniform(-2, 2, 800), rng.uniform(-0.7, 1.5, 800)]
    box = np.c_[
        rng.uniform(1.5, 1.8, 300), rng.uniform(-0.2, 0.2, 300), rng.uniform(-0.7, -0.58, 300)
    ]
    noise = floor_noise_m(np.vstack([floor, wall, box]))
    assert noise is not None and abs(noise - 0.01) < 0.004


def test_rates_gaps_and_lags():
    s = Series(received=[0.0, 0.1, 0.2, 0.5], lags=[0.02, 0.04], sizes=[10, 10, 10, 10])
    stats = rate_stats(s)
    assert stats['count'] == 4 and abs(stats['rate_hz'] - 6.0) < 1e-9
    assert abs(stats['max_gap_s'] - 0.3) < 1e-9 and abs(stats['stamp_lag_median_s'] - 0.03) < 1e-9


def test_a_held_command_and_the_speed_it_reached():
    t = np.arange(0.0, 6.0, 0.05)
    commands = np.array([[0.3, 0.0, 0.0] if 1.0 <= x < 4.0 else [0.0, 0.0, 0.0] for x in t])
    steps = steps_of(t, commands)
    held = [s for s in steps if s[2][0] > 0]
    assert len(held) == 1 and abs(held[0][0] - 1.0) < 1e-9
    # The robot reaches 0.25 m/s, 90 % of it 0.4 s after the command.
    speed = np.where(t < 1.0, 0.0, np.minimum((t - 1.0) / 0.4 * 0.225, 0.25))
    out = response(held[0], t, np.c_[speed, np.zeros_like(t), np.zeros_like(t)], 0)
    assert abs(out['reached'] - 0.25) < 1e-9 and abs(out['gain'] - 0.25 / 0.3) < 1e-9
    assert abs(out['lag_s'] - 0.4) < 0.06
