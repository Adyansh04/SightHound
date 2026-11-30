"""Simulates the Unitree B2 in Isaac Sim, behind the robot's own Unitree DDS interface.

Run inside the sim image (tests/sim/run.sh does):

    /isaac-sim/python.sh /sighthound/sim/sim.py --config /sighthound/sim/config/sim.yaml

HEADLESS, LIVESTREAM and SHOWCASE (true or false), WORLD (a file in config/worlds/), SEED (an
integer) and RUN_S (seconds) override app.headless, app.livestream.enabled, app.showcase,
world.name, world.seed and app.run_s. REAL_TIME_FACTOR (app.real_time_factor) slows the frames
against the wall clock, every frame rendered as at full speed, for a GPU that cannot keep up;
SIM_CAMERAS (sensor profile names, comma separated, sim_cameras included) keeps only those
cameras (over the world's `cameras`). KIT_ARGS adds Kit arguments, space separated, such as
--/plugins/carb.tasking.plugin/threadCount=8 (fewer worker
threads, for a machine with little memory). Python because Isaac Sim's scripting API is Python.
"""

from __future__ import annotations

import argparse
import logging
import math
import os
import signal
import sys
import threading
from pathlib import Path

import yaml

# Enabled before the simulator is imported: rclpy comes with the ROS 2 bridge.
EXTENSIONS = ('isaacsim.ros2.core', 'isaacsim.ros2.bridge', 'isaacsim.sensors.experimental.rtx')


def load_config(path: str) -> dict:
    """Return sim.yaml with the environment's overrides (the module's docstring lists them).

    Raises:
        ValueError: If the livestream is on without headless (the stream replaces the window), or
            SIM_CAMERAS names a camera the sensor profile does not have.
    """
    with open(path) as f:
        cfg = yaml.safe_load(f)
    with open(cfg['sensor_profile']) as f:
        cfg['sensors'] = yaml.safe_load(f)['sensors']
    if os.getenv('HEADLESS'):
        cfg['app']['headless'] = os.getenv('HEADLESS') == 'true'
    if os.getenv('LIVESTREAM'):
        cfg['app']['livestream']['enabled'] = os.getenv('LIVESTREAM') == 'true'
    if os.getenv('WORLD'):
        cfg['world']['name'] = os.getenv('WORLD')
    if os.getenv('SEED'):
        cfg['world']['seed'] = int(os.getenv('SEED'))
    if os.getenv('RUN_S'):
        cfg['app']['run_s'] = float(os.getenv('RUN_S'))
    if os.getenv('REAL_TIME_FACTOR'):
        cfg['app']['real_time_factor'] = float(os.getenv('REAL_TIME_FACTOR'))
    world_file = Path(__file__).resolve().parent / 'config/worlds' / f'{cfg["world"]["name"]}.yaml'
    world_cfg = yaml.safe_load(world_file.read_text())
    # A world sets where the robot starts and which cameras it carries (its own `cameras`, which
    # may name the profile's sim_cameras); SIM_CAMERAS overrides it.
    if 'robot_start' in world_cfg:
        start = world_cfg['robot_start']
        cfg['robot']['start_xy'] = start['xy']
        cfg['robot']['start_yaw'] = math.radians(float(start['yaw_deg']))
    cameras = cfg['sensors']['cameras']
    available = cameras + cfg['sensors'].get('sim_cameras', [])
    keep = (
        os.getenv('SIM_CAMERAS', '').split(',')
        if os.getenv('SIM_CAMERAS')
        else world_cfg.get('cameras')
    )
    if keep:
        unknown = set(keep) - {c['name'] for c in available}
        if unknown:
            raise ValueError(
                f'SIM_CAMERAS or the world names no camera of the sensor profile: '
                f'{sorted(unknown)}'
            )
        cameras = [c for c in available if c['name'] in keep]
    cfg['sensors']['cameras'] = cameras
    if os.getenv('FOLLOW_SIZE'):
        # The chase camera at another size, its field of view kept.
        follow = cfg['app']['follow_camera']
        width_px, height_px = (int(v) for v in os.getenv('FOLLOW_SIZE').split('x'))
        follow['fx_px'] = float(follow['fx_px']) * width_px / int(follow['width_px'])
        follow['width_px'], follow['height_px'] = width_px, height_px
    if os.getenv('SHOWCASE'):
        cfg['app']['showcase'] = os.getenv('SHOWCASE') == 'true'
    if os.getenv('INITIAL_PHASE'):
        cfg['sport_mode']['initial_phase'] = os.getenv('INITIAL_PHASE')
    if os.getenv('FOLLOW_CAMERA'):
        cfg['app']['follow_camera']['enabled'] = os.getenv('FOLLOW_CAMERA') == 'true'
    if cfg['app']['livestream']['enabled'] and not cfg['app']['headless']:
        raise ValueError('The livestream replaces the local window: it needs HEADLESS=true')
    return cfg


def start_livestream(app, stream: dict) -> None:
    """Stream the app's UI over WebRTC on the ports of sim.yaml's app.livestream."""
    import isaacsim.core.experimental.utils.app as app_utils

    prefix = '/exts/omni.kit.livestream.app/primaryStream'
    app.set_setting(f'{prefix}/signalPort', int(stream['signal_port']))
    app.set_setting(f'{prefix}/streamPort', int(stream['stream_port']))
    if stream['public_ip']:
        app.set_setting(f'{prefix}/publicIp', str(stream['public_ip']))
    app.set_setting('/app/window/drawMouse', True)
    app_utils.enable_extension('omni.kit.livestream.app')


def main() -> None:
    """Start Isaac Sim and run the simulator until its window closes or the process is stopped."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--config', default='/sighthound/sim/config/sim.yaml')
    args, _ = parser.parse_known_args()
    cfg = load_config(args.config)
    handler = logging.StreamHandler(sys.stdout)
    handler.setFormatter(logging.Formatter('[%(name)s] %(levelname)s: %(message)s'))
    root_log = logging.getLogger('sim')
    root_log.addHandler(handler)
    root_log.setLevel(logging.INFO)
    root_log.propagate = False
    # A container stop's SIGTERM and Ctrl-C end the run loop, so the simulator shuts down in order.
    stop = threading.Event()
    for signum in (signal.SIGTERM, signal.SIGINT):
        signal.signal(signum, lambda *_: stop.set())

    from isaacsim import SimulationApp

    stream = cfg['app']['livestream']
    app = SimulationApp(
        {
            'width': 1920,
            'height': 1080,
            'headless': cfg['app']['headless'],
            'hide_ui': not stream['enabled'],
            'renderer': 'RayTracedLighting',
            'extra_args': [
                '--/exts/isaacsim.core.simulation_manager/default_engine=physx',
                '--/exts/isaacsim.physics.newton/auto_switch_on_startup=false',
                *os.getenv('KIT_ARGS', '').split(),
            ],
        }
    )
    app.set_setting('/rtx/post/dlss/execMode', int(cfg['app']['dlss_exec_mode']))
    exit_code = 0
    try:
        import isaacsim.core.experimental.utils.app as app_utils

        if stream['enabled']:
            start_livestream(app, stream)
            root_log.info(
                'Livestream on: WebRTC signalling %s/tcp, media %s/udp',
                stream['signal_port'],
                stream['stream_port'],
            )
        for ext in EXTENSIONS:
            app_utils.enable_extension(ext)
        app.update()
        import simulator

        simulator.run(app, cfg, stop)
    except Exception:  # noqa: BLE001 - a top-level boundary: logged, then exit code 1
        # Kit's fast shutdown ends the process in close(): the traceback must be logged first.
        root_log.exception('The simulator failed')
        exit_code = 1
    finally:
        app.close(exit_code=exit_code)


if __name__ == '__main__':
    main()
