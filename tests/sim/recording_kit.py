"""The recording kit end to end in the simulator: a sensors session (every sensor raw) recorded by
sighthound_dataset's record.launch.py while the simulated remote (sim_remote) walks the B2 toward
the ladder ahead of the start, presses the buttons for snapshots at three postures and a mark, and
walks a table of held commands; then bag_report on the bag, and checks of what the kit produced.

    tests/sim/run.sh site_flat 600 recording_kit

Results in <out>: recordings/<session>/ (bag, snapshots, report.md, report.json) and
kit_checks.json. Exits 1 when a check fails.
"""

from __future__ import annotations

import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

#: What the remote does: settle, walk 2.4 m toward the ladder 5 m ahead, a snapshot at each of
#: the three postures, a mark, then held commands for the gait's response (the adapter refuses
#: velocity while a posture is held, so neutral comes first).
SESSION = [
    {'stop': 4},
    {'walk': [0.3, 0, 0], 's': 8},
    {'stop': 4},
    {'press': 'R1+A'},
    {'stop': 3},
    {'press': 'R1+X'},
    {'stop': 8},
    {'press': 'R1+A'},
    {'stop': 3},
    {'press': 'R1+X'},
    {'stop': 8},
    {'press': 'R1+A'},
    {'stop': 3},
    {'press': 'R1+Y'},
    {'stop': 7},
    {'press': 'R1+B'},
    {'stop': 2},
    {'walk': [-0.1, 0, 0], 's': 3},
    {'stop': 3},
    {'walk': [-0.2, 0, 0], 's': 3},
    {'stop': 3},
    {'walk': [0, 0, 0.2], 's': 3},
    {'stop': 3},
    {'walk': [0, 0, -0.4], 's': 3},
    {'stop': 3},
    {'walk': [0.05, 0, 0], 's': 3},
    {'stop': 3},
    {'walk': [0.35, 0, 0], 's': 3},
    {'stop': 3},
    {'walk': [0, 0.3, 0], 's': 3},
    {'stop': 4},
]
CAMERAS = 'front_optical,front_depth'
#: The recording profile: sensors by default; replay records the raw sensors only, for a bag to
#: replay into the stack elsewhere (its checks then fail where it holds less).
PROFILE = os.environ.get('KIT_PROFILE', 'sensors')
#: The ladder ahead of the start (site_flat's L1, step_alu_5), in odom (the start), m; and its
#: model's height (data/assets/ladders/models/step_alu_5.json).
LADDER_AT = (5.0, 0.0)
LADDER_HEIGHT_M = 1.42


def wait_for(what: str, test, timeout_s: float) -> None:
    """Wait until ``test()`` holds, polling every second.

    Raises:
        TimeoutError: If it does not hold within ``timeout_s``.
    """
    end = time.monotonic() + timeout_s
    while not test():
        if time.monotonic() > end:
            raise TimeoutError(f'{what} not ready after {timeout_s:.0f} s')
        time.sleep(1.0)


def has_service(name: str) -> bool:
    out = subprocess.run(['ros2', 'service', 'list'], capture_output=True, text=True, check=False)
    return name in out.stdout.split()


def checks(session: Path, report: dict) -> list[tuple[str, bool, str]]:
    """Return each check of the session's files and report: name, passed, what was found."""
    snaps = sorted(p for p in (session / 'snapshots').glob('[0-9][0-9][0-9]') if p.is_dir())
    metas = [json.loads((p / 'meta.json').read_text()) for p in snaps if (p / 'meta.json').exists()]
    complete = [
        m
        for m in metas
        if {'front_optical', 'front_depth'} <= m['cameras'].keys()
        and 'depth' in m['cameras']['front_depth']
    ]
    marks = [m['text'] for m in report['marks']]
    topics = report['topics']
    rate = lambda t: topics.get(t, {}).get('rate_hz') or 0.0  # noqa: E731
    moving = [g for g in report['gait'] if 'reached' in g]
    stops = [g for g in report['gait'] if g.get('stop')]
    depth = next(iter(report['depth'].values()), {})
    lidar = next(iter(report['lidar'].values()), {})
    return [
        (
            'three snapshots, each with both cameras and depth',
            len(complete) >= 3,
            f'{len(snaps)} folders, {len(complete)} complete',
        ),
        (
            'snapshot poses in odom',
            all('odom' in c.get('pose', {}) for m in complete for c in m['cameras'].values()),
            'pose frames '
            + str(
                sorted(
                    {f for m in complete for c in m['cameras'].values() for f in c.get('pose', {})}
                )
            ),
        ),
        (
            'postures marked and settled',
            sum(t.startswith('posture ') for t in marks) >= 3 and len(report['postures']) >= 3,
            f'{len(report["postures"])} postures',
        ),
        ('a numbered mark', any(t.startswith('mark ') for t in marks), str(marks)),
        (
            'lidar at about 10 Hz',
            rate('/rslidar_points') > 5.0,
            f'{rate("/rslidar_points"):.1f} Hz',
        ),
        (
            'colour and depth recorded',
            rate('/camera/front_optical/color/image_raw') > 2.0
            and rate('/camera/front/aligned_depth_to_color/image_raw') > 2.0,
            f'{rate("/camera/front_optical/color/image_raw"):.1f} and '
            f'{rate("/camera/front/aligned_depth_to_color/image_raw"):.1f} Hz',
        ),
        ('gait steps measured', len(moving) >= 6, f'{len(moving)} moving steps'),
        ('stops measured', len(stops) >= 5, f'{len(stops)} stops'),
        (
            'floor noise measured',
            lidar.get('floor_noise_mm') is not None,
            f'{lidar.get("floor_noise_mm")} mm',
        ),
        (
            'depth fill measured',
            (depth.get('valid_share') or 0) > 0.3,
            f'{depth.get("valid_share")}',
        ),
        (
            'IMU noise standing still',
            bool(report['imu_still']),
            f'{report["imu_still"].get("samples", 0)} samples',
        ),
    ]


def main() -> None:
    out = Path(sys.argv[1]).resolve()
    recordings = out / 'recordings'
    (out / 'session.yaml').write_text(json.dumps(SESSION))
    log = (out / 'record.log').open('w')
    record = subprocess.Popen(
        [
            'ros2',
            'launch',
            'sighthound_dataset',
            'record.launch.py',
            f'profile:={PROFILE}',
            f'cameras:={CAMERAS}',
            f'out:={recordings}',
            'use_sim_time:=true',
        ],
        stdout=log,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    status = 1
    try:
        wait_for('the snapshot service', lambda: has_service('/snapshot/take'), 120)
        wait_for('the bag', lambda: any(recordings.glob('*/bag')), 60)
        time.sleep(5)  # the recorder subscribes to every topic it found
        played = subprocess.run(
            [
                'ros2',
                'run',
                'sighthound_dataset',
                'sim_remote',
                str(out / 'session.yaml'),
                '--ros-args',
                '-p',
                'use_sim_time:=true',
            ],
            check=False,
            timeout=900,
        )
        print(f'sim_remote exited {played.returncode}', flush=True)
    finally:
        # SIGINT to the launch's group: the recorder closes its bag.
        if record.poll() is None:
            record.send_signal(signal.SIGINT)
            try:
                record.wait(60)
            except subprocess.TimeoutExpired:
                record.kill()
        log.close()
    session = next(iter(sorted(recordings.glob(f'{PROFILE}_*'))), None)
    if session is None:
        sys.exit('No session folder was made: see record.log')
    reported = subprocess.run(
        ['ros2', 'run', 'sighthound_dataset', 'bag_report', str(session / 'bag')],
        check=False,
        timeout=1200,
    )
    if reported.returncode != 0:
        sys.exit(f'bag_report exited {reported.returncode}')
    report = json.loads((session / 'report.json').read_text())
    cloud = subprocess.run(
        [
            'ros2',
            'run',
            'sighthound_dataset',
            'ladder_cloud',
            str(session / 'snapshots'),
            '--at',
            *map(str, LADDER_AT),
            '--out',
            str(session / 'ladder.ply'),
        ],
        capture_output=True,
        text=True,
        check=False,
        timeout=600,
    )
    print(cloud.stdout, cloud.stderr, flush=True)
    size = json.loads(cloud.stdout) if cloud.returncode == 0 else {}
    lidar = subprocess.run(
        [
            'ros2',
            'run',
            'sighthound_dataset',
            'ladder_cloud',
            str(session / 'bag'),
            '--at',
            *map(str, LADDER_AT),
            '--radius',
            '0.65',
            '--out',
            str(session / 'ladder_lidar.ply'),
        ],
        capture_output=True,
        text=True,
        check=False,
        timeout=1200,
    )
    print(lidar.stdout, lidar.stderr, flush=True)
    measured = json.loads(lidar.stdout) if lidar.returncode == 0 else {}
    height = measured.get('height_m') or 0.0
    results = checks(session, report) + [
        (
            'ladder cloud from the snapshots',
            size.get('points', 0) > 500,
            f'{size.get("points", 0)} points, height {size.get("height_m")} m (the depth camera '
            'looks 45 deg down and sees the lower part)',
        ),
        (
            'ladder height from the lidar within 10 %',
            abs(height - LADDER_HEIGHT_M) < 0.1 * LADDER_HEIGHT_M,
            f"{height:.2f} m against the model's {LADDER_HEIGHT_M} m",
        ),
    ]
    (out / 'kit_checks.json').write_text(
        json.dumps([{'check': n, 'passed': ok, 'found': f} for n, ok, f in results], indent=1)
    )
    for name, ok, found in results:
        print(f'{"PASS" if ok else "FAIL"}  {name}: {found}', flush=True)
    status = 0 if all(ok for _, ok, _ in results) else 1
    sys.exit(status)


if __name__ == '__main__':
    main()
