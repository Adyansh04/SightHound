"""A page of buttons for the B2 through the adapter: posture presets (its /adapter/set_posture
action), stand up, lie down, stop and resume, and the controller switch (its Trigger services).
Each click shows the adapter's answer; the page also shows the adapter's state and latest log line.

    python3 tests/robot/posture/robot_panel.py [--host 127.0.0.1] [--port 8091] \
        [--presets look_up,neutral,look_down]

The panel listens on the loopback address only, with no password: it can stand the robot up and
lie it down. To reach it from the laptop, bind it to the Orin's address on the cable
(--host 192.168.123.222, then http://192.168.123.222:8091), and only on that network. Runs in the
stack container beside the adapter, which alone talks to the robot. Python: an operator page on
the standard library's HTTP server and rclpy.
"""

from __future__ import annotations

import argparse
import html
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rcl_interfaces.msg import Log
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from request_guard import request_allowed
from sighthound_msgs.action import SetPosture
from std_msgs.msg import String
from std_srvs.srv import Trigger

#: s: a goal ramps at 0.4 rad/s (adapter.yaml) and waits up to 5 s for the attitude to settle.
GOAL_TIMEOUT_S = 15.0
#: s: how long a refusal waits for the adapter's log line that says why.
REASON_WAIT_S = 1.0
#: The adapter's Trigger services on the page, in rows: (service, label, confirmation or '').
CALLS = [
    [
        ('stand_up', 'stand up', ''),
        ('stand_down', 'lie down', 'Lie the robot down?'),
        ('stop', 'stop', ''),
        ('resume', 'resume', ''),
    ],
    [
        (
            'select_normal',
            'normal controller',
            'Switch to the normal controller? The robot must lie down.',
        ),
        ('select_ai', 'ai controller', 'Switch to the ai controller? The robot must lie down.'),
    ],
]

PAGE = """<!doctype html><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>B2 panel</title>
<style>body{{font:18px sans-serif;margin:24px}}h2{{margin:20px 0 4px}}
button{{font-size:24px;padding:14px 24px;margin:6px}}#answer{{font-size:20px;margin-top:16px}}
#status{{color:#555}}</style>
<h1>B2 panel</h1>
<p>Walk only at neutral: the adapter refuses velocity commands while the body is tilted, and in
Unitree's pose mode the remote's sticks tilt the body instead of walking.</p>
<h2>Posture</h2>{postures}
<h2>Robot</h2>{robot}
<h2>Controller (switches only while the robot lies down)</h2>{controller}
<p id="answer">Ready</p>
<p id="status">Adapter: ?</p>
<script>
async function send(path, label, question) {{
  if (question && !confirm(question)) return;
  const answer = document.getElementById('answer');
  const buttons = document.querySelectorAll('button');
  answer.textContent = label + ': sent...';
  buttons.forEach(b => b.disabled = true);
  try {{
    const reply = await fetch(path, {{method: 'POST'}});
    answer.textContent = label + ': ' + await reply.text();
  }} catch (e) {{
    answer.textContent = label + ': no answer from the panel (' + e + ')';
  }}
  buttons.forEach(b => b.disabled = false);
}}
async function poll() {{
  try {{
    const s = await (await fetch('/status')).json();
    document.getElementById('status').textContent = 'Adapter: ' + s.state + ' | ' + s.log;
  }} catch (e) {{
    document.getElementById('status').textContent = 'Adapter: the panel does not answer';
  }}
}}
setInterval(poll, 1000);
poll();
</script>
"""


def wait(future, timeout_s: float):
    """Return the future's result once the spinning thread completes it, or None after timeout_s."""
    end = time.monotonic() + timeout_s
    while not future.done():
        if time.monotonic() > end:
            return None
        time.sleep(0.02)
    return future.result()


def spin(node: Node) -> None:
    """Spin the node until rclpy shuts down (the page's Ctrl-C)."""
    try:
        rclpy.spin(node)
    except ExternalShutdownException:
        pass


def button(path: str, label: str, question: str = '') -> str:
    args = ', '.join(f"'{html.escape(v)}'" for v in (path, label, question))
    return f'<button onclick="send({args})">{html.escape(label)}</button>'


class Panel(Node):
    """Sends the adapter one request at a time; keeps its state and its latest log lines."""

    def __init__(self) -> None:
        super().__init__('robot_panel')
        self.posture = ActionClient(self, SetPosture, '/adapter/set_posture')
        self.triggers = {
            name: self.create_client(Trigger, f'/adapter/{name}')
            for row in CALLS
            for name, _, _ in row
        }
        self.lock = threading.Lock()
        self.state = '?'
        self.log = ''
        self.warning = (0.0, '')
        self.create_subscription(
            String,
            '/adapter/state',
            self.on_state,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(Log, '/rosout', self.on_log, 50)

    def on_state(self, msg: String) -> None:
        self.state = msg.data

    def on_log(self, msg: Log) -> None:
        if msg.name != 'adapter' or msg.level < Log.INFO:
            return
        self.log = f'{time.strftime("%H:%M:%S")} {msg.msg}'
        if msg.level >= Log.WARN:
            self.warning = (time.monotonic(), msg.msg)

    def send_posture(self, preset: str) -> str:
        """Send a preset and wait for its result; return what to show."""
        with self.lock:
            if not self.posture.wait_for_server(timeout_sec=2.0):
                return 'the adapter is not running (no /adapter/set_posture)'
            sent = time.monotonic()
            handle = wait(self.posture.send_goal_async(SetPosture.Goal(preset=preset)), 5.0)
            if handle is None:
                return 'no answer from the adapter'
            if not handle.accepted:
                return f'refused: {self.reason_since(sent)}'
            reply = wait(handle.get_result_async(), GOAL_TIMEOUT_S)
            if reply is None:
                return f'no result after {GOAL_TIMEOUT_S:.0f} s'
            r = reply.result
            text = (
                f'{"settled" if r.settled else "NOT settled"}: '
                f'roll {r.roll_rad:+.2f} rad, pitch {r.pitch_rad:+.2f} rad'
            )
            return f'{text} ({r.message})' if r.message else text

    def call(self, name: str) -> str:
        """Call one of the adapter's Trigger services; return its answer."""
        with self.lock:
            client = self.triggers[name]
            if not client.wait_for_service(timeout_sec=2.0):
                return f'the adapter is not running (no /adapter/{name})'
            reply = wait(client.call_async(Trigger.Request()), 5.0)
            return reply.message if reply is not None else 'no answer from the adapter'

    def reason_since(self, sent: float) -> str:
        """The adapter's warning logged after sent, waiting up to REASON_WAIT_S for it."""
        end = time.monotonic() + REASON_WAIT_S
        while time.monotonic() < end:
            at, text = self.warning
            if at >= sent:
                return text
            time.sleep(0.05)
        return 'the adapter logged no reason'


def handler(panel: Panel, presets: list[str], host: str, port: int) -> type[BaseHTTPRequestHandler]:
    page = PAGE.format(
        postures='\n'.join(button(f'/posture/{p}', p.replace('_', ' ')) for p in presets),
        robot='\n'.join(button(f'/call/{n}', label, q) for n, label, q in CALLS[0]),
        controller='\n'.join(button(f'/call/{n}', label, q) for n, label, q in CALLS[1]),
    )

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self) -> None:  # noqa: N802 (http.server's name)
            if not request_allowed(self.headers, host, port):
                self.send_error(403)
                return
            if self.path == '/':
                self.reply(page, 'text/html; charset=utf-8')
            elif self.path == '/status':
                self.reply(json.dumps({'state': panel.state, 'log': panel.log}), 'application/json')
            else:
                self.send_error(404)

        def do_POST(self) -> None:  # noqa: N802
            if not request_allowed(self.headers, host, port):
                self.send_error(403)
                return
            kind, _, name = self.path.strip('/').partition('/')
            if kind == 'posture' and name in presets:
                answer = panel.send_posture(name)
            elif kind == 'call' and name in panel.triggers:
                answer = panel.call(name)
            else:
                self.send_error(404)
                return
            print(f'{time.strftime("%H:%M:%S")} {name}: {answer}', flush=True)
            self.reply(answer, 'text/plain; charset=utf-8')

        def reply(self, body: str, kind: str) -> None:
            data = body.encode()
            self.send_response(200)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, *args) -> None:  # the clicks are printed above
            pass

    return Handler


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        '--host', default='127.0.0.1', help='address to listen on; the panel has no password'
    )
    parser.add_argument('--port', type=int, default=8091)
    parser.add_argument(
        '--presets',
        default='look_up,neutral,look_down',
        help="adapter.yaml's preset names, comma-separated",
    )
    args = parser.parse_args()
    # Ctrl-C reaches serve_forever as KeyboardInterrupt; rclpy's own handler would only stop ROS.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    panel = Panel()
    # Daemon: a spin thread that missed the shutdown must not keep the process alive.
    spinner = threading.Thread(target=spin, args=(panel,), daemon=True)
    spinner.start()
    server = ThreadingHTTPServer(
        (args.host, args.port), handler(panel, args.presets.split(','), args.host, args.port)
    )
    print(f'robot panel on {args.host}:{args.port}', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        rclpy.try_shutdown()
        spinner.join(timeout=2.0)


if __name__ == '__main__':
    main()
