"""Runs NervROS against the simulated site, every request approved, which it allows on a simulator
only. Run in the stack container while the simulator, the stack with the semantic map and the
mission executor, and SAM 3.1 run (tests/sim/run.sh <world> <seconds> agent_run):

    python3 tests/sim/agent_run.py data/sim/runs/<name> [suite.toml | script.txt]

With an eval suite (default sighthound_bringup's config/nervros/eval/site.toml), nervros-cli plays
it while the desktop app runs on a virtual display, recorded: agent_gui.mp4 (the app's window),
agent_eval.log (the eval's report) and agent_gui.log; exits with the eval's code. With a script,
the app itself is driven as an operator drives it, prompts typed into its chat (NervROS's
live_eval test, offscreen on the GPU, so the simulator keeps its speed): every frame it renders in
gui/<script>.mkv with the playback speeds beside it, its session in gui/, and agent_gui.log;
AGENT_MODEL names the model of models.toml that answers; AGENT_PROFILE another profile than
sighthound_bringup's nervros.toml (without it, a world with `keepout` zones runs on
nervros.toml plus them, written to <run>/profile). Sim-only tooling, so Python.
"""

from __future__ import annotations

import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import yaml
from record import encoder

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'sim'))
import zones  # noqa: E402

NERVROS = Path('/sighthound/ros_ws/src/nervros')
CONFIG = Path('/sighthound/ros_ws/src/sighthound_bringup/config/nervros')
#: Where the NervROS build puts its binaries (CARGO_TARGET_DIR, as in regression.sh), dev profile.
TARGET = Path(os.environ.get('NERVROS_TARGET', '/sighthound/data/cache/nervros/target'))
BIN = TARGET / 'debug'
DISPLAY = ':91'
#: The app opens at 1600 x 960 in the screen's corner; the screen is larger, so the pointer, parked
#: in its middle, stays off the window and raises no hover tooltips over the map.
WINDOW = (1600, 960)
SCREEN = '3840x2160x24'
#: The eval's whole run may take this long, wall seconds: exploring a site is most of it.
LIMIT_S = float(os.environ.get('AGENT_LIMIT_S', '5400'))


def nervros_env() -> dict[str, str]:
    """Return the environment the NervROS binaries need.

    ROS with NervROS's interface overlay (NERVROS_OVERLAY, default ~/.cache/nervros/overlay) and
    the workspace (meshes by package).
    """
    script = (
        f'source {NERVROS}/scripts/ros-env.sh'
        ' && source /sighthound/ros_ws/install/setup.bash && env -0'
    )
    out = subprocess.run(['bash', '-c', script], capture_output=True, check=True).stdout
    env = dict(entry.split('=', 1) for entry in out.decode().split('\0') if '=' in entry)
    env.update(WGPU_BACKEND='vulkan', RUST_LOG='info')
    return env


def on_virtual_display(env: dict[str, str]) -> dict[str, str]:
    """Return the environment with Mesa's software Vulkan on the virtual display.

    The GPU's own drivers cannot draw there.
    """
    env = {
        key: value
        for key, value in env.items()
        if key not in ('__GLX_VENDOR_LIBRARY_NAME', '__EGL_VENDOR_LIBRARY_FILENAMES')
    }
    env.update(
        DISPLAY=DISPLAY,
        LIBGL_ALWAYS_SOFTWARE='1',
        VK_ICD_FILENAMES='/usr/share/vulkan/icd.d/lvp_icd.json',
    )
    return env


def stop(process: subprocess.Popen, sig: int, wait_s: float) -> None:
    """Send a process a signal and wait for it, killing it if it outlasts the wait."""
    if process.poll() is None:
        process.send_signal(sig)
        try:
            process.wait(wait_s)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def gui_test_binary(env: dict[str, str]) -> str:
    """Return the path of the app's test binary, which holds live_eval, building it if needed."""
    out = subprocess.run(
        ['cargo', 'test', '-p', 'nervros-gui', '--no-run', '--message-format=json'],
        cwd=NERVROS,
        env={**env, 'CARGO_TARGET_DIR': str(TARGET)},
        capture_output=True,
        text=True,
        check=True,
    ).stdout
    for line in out.splitlines():
        message = json.loads(line) if line.startswith('{') else {}
        if (
            message.get('reason') == 'compiler-artifact'
            and message.get('executable')
            and message['profile']['test']
            and 'nervros-gui' in message['package_id']
        ):
            return message['executable']
    raise RuntimeError('cargo test -p nervros-gui --no-run built no test binary')


def run_script(out: Path, script: Path, profile: str) -> int:
    """Drive the app's window by a script, recording every frame; return the test's exit code."""
    env = nervros_env()
    env.update(
        NERVROS_GUI_EVAL_SIM='1',
        NERVROS_PROFILE=profile,
        NERVROS_GUI_EVAL_OUT=str(out / 'gui'),
        NERVROS_GUI_EVAL_SCRIPT=str(script),
        NERVROS_GUI_EVAL_VIDEO=script.stem,
    )
    if model := os.environ.get('AGENT_MODEL'):
        env['NERVROS_GUI_EVAL_MODEL'] = model
    test = gui_test_binary(env)
    (out / 'gui').mkdir(exist_ok=True)
    with (out / 'agent_gui.log').open('w') as log:
        try:
            return subprocess.run(
                [test, 'live_eval', '--ignored', '--nocapture'],
                cwd=NERVROS,
                env=env,
                stdout=log,
                stderr=subprocess.STDOUT,
                timeout=LIMIT_S,
                check=False,
            ).returncode
        except subprocess.TimeoutExpired:
            return 124


def main() -> None:
    # Absolute: the window's test runs in NervROS's folder.
    out = Path(sys.argv[1]).resolve()
    suite = Path(sys.argv[2]) if len(sys.argv) > 2 else CONFIG / 'eval' / 'site.toml'
    out.mkdir(parents=True, exist_ok=True)
    profile = os.environ.get('AGENT_PROFILE') or str(CONFIG / 'nervros.toml')
    # A world with keep-out zones or named places gets a profile of its own: nervros.toml plus them.
    world = (
        Path(__file__).resolve().parents[2]
        / 'sim/config/worlds'
        / f'{os.environ.get("WORLD", "")}.yaml'
    )
    if not os.environ.get('AGENT_PROFILE') and world.is_file():
        world_cfg = yaml.safe_load(world.read_text())
        if world_cfg.get('keepout') or world_cfg.get('places'):
            profile = str(zones.write_profile(world_cfg, CONFIG / 'nervros.toml', out / 'profile'))
    if suite.suffix == '.txt':
        code = run_script(out, suite.resolve(), profile)
        print(f'nervros-gui live_eval exited {code}', flush=True)
        sys.exit(code)
    env = on_virtual_display(nervros_env())
    with (out / 'agent_xvfb.log').open('w') as log:
        xvfb = subprocess.Popen(
            ['Xvfb', DISPLAY, '-screen', '0', SCREEN, '-nolisten', 'tcp'],
            stdout=log,
            stderr=subprocess.STDOUT,
        )
    gui_log = (out / 'agent_gui.log').open('w')
    gui = rec = None
    code = 1
    try:
        time.sleep(2)
        gui = subprocess.Popen(
            [str(BIN / 'nervros-gui'), '--profile', profile],
            env=env,
            stdout=gui_log,
            stderr=subprocess.STDOUT,
        )
        time.sleep(20)  # the window opens and the viewer takes the map and the cameras
        rec = subprocess.Popen(
            [
                'ffmpeg',
                '-y',
                '-loglevel',
                'error',
                '-f',
                'x11grab',
                '-draw_mouse',
                '0',
                '-framerate',
                '10',
                '-video_size',
                f'{WINDOW[0]}x{WINDOW[1]}',
                '-i',
                f'{DISPLAY}+0,0',
                *encoder(),
                str(out / 'agent_gui.mp4'),
            ],
            stdin=subprocess.PIPE,
            env=env,
        )
        with (out / 'agent_eval.log').open('w') as log:
            code = subprocess.run(
                [str(BIN / 'nervros-cli'), '--profile', profile, 'eval', str(suite), '--live'],
                env=env,
                stdout=log,
                stderr=subprocess.STDOUT,
                timeout=LIMIT_S,
                check=False,
            ).returncode
    except subprocess.TimeoutExpired:
        code = 124
    finally:
        if rec is not None and rec.poll() is None:
            rec.communicate(b'q', timeout=120)  # ffmpeg finishes its file on 'q'
        if gui is not None:
            stop(gui, signal.SIGINT, 30.0)
        stop(xvfb, signal.SIGTERM, 10.0)
        gui_log.close()
    print(f'nervros-cli eval exited {code}', flush=True)
    sys.exit(code)


if __name__ == '__main__':
    main()
