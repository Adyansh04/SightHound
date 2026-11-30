"""Drives the robot from the keyboard: geometry_msgs/Twist on /cmd_vel to the adapter, 20 times a
second while a key is held. Keys as teleop_twist_keyboard's: i forward, comma back, j and l turn,
u, o, m and period arc, J and L sideways, k or space stop, q and z 10 % faster or slower, Ctrl-C
quits.

    python3 tests/robot/posture/teleop_keys.py [--speed 0.2] [--turn 0.4] [--hold 1.0]

A held key repeats only after the keyboard's delay (X11's default 660 ms) and, through ssh and
a container, its repeats can come unevenly, so a key counts as held for `--hold` seconds after it
last came; then one zero goes out, and the adapter's watchdog (0.25 s) stops the robot as well. The
adapter clamps to its limits (0.4 m/s, 0.6 rad/s) and refuses velocity while
a posture is held. Python: a terminal tool on rclpy.
"""

from __future__ import annotations

import argparse
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.signals import SignalHandlerOptions

#: key: (forward, sideways, turn), as teleop_twist_keyboard binds them.
MOVES = {
    'i': (1, 0, 0),
    ',': (-1, 0, 0),
    'j': (0, 0, 1),
    'l': (0, 0, -1),
    'u': (1, 0, 1),
    'o': (1, 0, -1),
    'm': (-1, 0, -1),
    '.': (-1, 0, 1),
    'J': (0, 1, 0),
    'L': (0, -1, 0),
}
STILL = (0, 0, 0)
RATE_HZ = 20.0


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--speed', type=float, default=0.2, help='m/s, forward and sideways')
    parser.add_argument('--turn', type=float, default=0.4, help='rad/s')
    # Shorter than the gap between repeats, a hold cuts the walk into bursts the gait barely starts.
    parser.add_argument(
        '--hold',
        type=float,
        default=1.0,
        help='s a key counts as held after its last repeat: longer than the '
        "keyboard's first repeat delay",
    )
    args = parser.parse_args()
    speed, turn = args.speed, args.turn
    # Ctrl-C raises KeyboardInterrupt here, so the last zero goes out before ROS shuts down.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('teleop_keys')
    pub = node.create_publisher(Twist, '/cmd_vel', 10)

    def send(move: tuple[int, int, int]) -> None:
        msg = Twist()
        msg.linear.x = move[0] * speed
        msg.linear.y = move[1] * speed
        msg.angular.z = move[2] * turn
        pub.publish(msg)

    print(__doc__.split('\n\n')[0], flush=True)
    print(f'speed {speed:.2f} m/s, turn {turn:.2f} rad/s', flush=True)
    saved = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())  # keys one by one, no echo; Ctrl-C still interrupts
    move, held_until = STILL, 0.0
    try:
        while True:
            if select.select([sys.stdin], [], [], 1.0 / RATE_HZ)[0]:
                key = sys.stdin.read(1)
                if key in MOVES:
                    move, held_until = MOVES[key], time.monotonic() + args.hold
                elif key in 'k ':
                    move = STILL
                    send(move)
                elif key in 'qz':
                    factor = 1.1 if key == 'q' else 1 / 1.1
                    speed, turn = speed * factor, turn * factor
                    print(f'speed {speed:.2f} m/s, turn {turn:.2f} rad/s', flush=True)
            if move != STILL:
                if time.monotonic() > held_until:
                    move = STILL
                send(move)
    except KeyboardInterrupt:
        pass
    finally:
        send(STILL)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, saved)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
