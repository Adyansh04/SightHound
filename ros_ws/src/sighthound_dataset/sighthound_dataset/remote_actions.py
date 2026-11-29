"""Unitree's remote's buttons to the recording kit's actions, while the robot walks on the same
remote through Unitree's own firmware: a snapshot of every camera, a numbered mark in the bag,
the next posture preset and back to neutral. Postures go through the adapter's ``set_posture``
(the only client of the sport API), which refuses them unless the robot stands still.

    ros2 run sighthound_dataset remote_actions --ros-args --params-file config/remote_actions.yaml

Python because it is dataset tooling at the operator's pace: a few button presses a minute.
"""

from __future__ import annotations

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sighthound_msgs.action import SetPosture
from std_msgs.msg import String
from std_srvs.srv import Trigger

from sighthound_dataset.remote import (
    Combo,
    carries_remote,
    from_wireless_remote,
    parse_combo,
    pressed,
    triggered,
)

ACTIONS = ('snapshot', 'marker', 'posture_next', 'posture_neutral')


def parse_combos(entries: list[str]) -> list[Combo]:
    """Return the combos of ``action=BUTTONS`` entries.

    Raises:
        ValueError: If an entry has no ``=``, names an unknown action or a bad combo, or two
            actions share a combo.
    """
    combos = []
    for entry in entries:
        action, sep, buttons = entry.partition('=')
        if not sep or action.strip() not in ACTIONS:
            raise ValueError(
                f'combo entry {entry!r}: expected <action>=<buttons>, actions {ACTIONS}'
            )
        combos.append(parse_combo(action.strip(), buttons))
    keys = [(c.hold, c.press) for c in combos]
    if len(set(keys)) != len(keys):
        raise ValueError(f'two actions share a combo in {entries}')
    return combos


class RemoteActions(Node):
    """Watches the remote and runs the action of each combo pressed."""

    def __init__(self) -> None:
        super().__init__('remote_actions')
        source = self.declare_parameter('source', 'auto').value
        if source not in ('auto', 'lowstate', 'wirelesscontroller'):
            raise ValueError(f"source {source!r}: 'auto', 'lowstate' or 'wirelesscontroller'")
        self.combos = parse_combos(
            list(
                self.declare_parameter(
                    'combos',
                    ['snapshot=R1+A', 'marker=R1+B', 'posture_next=R2+B', 'posture_neutral=R2+Y'],
                ).value
            )
        )
        self.presets = list(
            self.declare_parameter(
                'posture_presets',
                [
                    'neutral',
                    'look_down',
                    'look_up',
                    'crouch',
                    'tall',
                    'lean_left',
                    'lean_right',
                    'turn_left',
                    'turn_right',
                ],
            ).value
        )
        self.snapshots = self.create_client(
            Trigger, self.declare_parameter('snapshot_service', '/snapshot/take').value
        )
        self.postures = ActionClient(
            self, SetPosture, self.declare_parameter('posture_action', '/adapter/set_posture').value
        )
        self.actions = {
            'snapshot': self.snapshot,
            'marker': self.marker,
            'posture_next': self.posture_next,
            'posture_neutral': self.posture_neutral,
        }
        self.marks = self.create_publisher(String, '/dataset/marks', 10)
        self.held = frozenset()
        self.preset = 0
        self.mark = 0
        #: LowState has carried the remote: /wirelesscontroller is ignored from then on.
        self.remote_in_lowstate = False
        from unitree_go.msg import LowState, WirelessController  # noqa: PLC0415 (Unitree's types)

        # The B2 fills LowState's remote packet in both its controllers but publishes
        # /wirelesscontroller only in the ai one; the simulator publishes only the latter.
        if source in ('auto', 'lowstate'):
            self.create_subscription(
                LowState, '/lowstate', self.on_lowstate, qos_profile_sensor_data
            )
        if source in ('auto', 'wirelesscontroller'):
            self.create_subscription(
                WirelessController, '/wirelesscontroller', self.on_keys, qos_profile_sensor_data
            )
        names = ', '.join(f'{c.action}={"+".join(sorted(c.hold) + [c.press])}' for c in self.combos)
        self.get_logger().info(f'Remote on {source}: {names}')

    def on_lowstate(self, msg) -> None:
        if not carries_remote(msg.wireless_remote):
            return
        self.remote_in_lowstate = True
        keys, _ = from_wireless_remote(msg.wireless_remote)
        self.on_word(keys)

    def on_keys(self, msg) -> None:
        # One source only, so a late message of the other never repeats or undoes a press.
        if not self.remote_in_lowstate:
            self.on_word(int(msg.keys))

    def on_word(self, keys: int) -> None:
        now = pressed(keys)
        for action in triggered(self.held, now, self.combos):
            # A failing action is logged; the remote keeps working for the next press.
            try:
                self.actions[action]()
            except Exception as err:  # noqa: BLE001 (the node must outlive any one action)
                self.get_logger().error(f'Action {action} failed: {err!r}')
        self.held = now

    def say(self, text: str) -> None:
        """Log an action and put it in the bag."""
        self.get_logger().info(text)
        self.marks.publish(String(data=text))

    def marker(self) -> None:
        self.mark += 1
        self.say(f'mark {self.mark:03d}')

    def snapshot(self) -> None:
        if not self.snapshots.service_is_ready():
            self.get_logger().warn('Snapshot refused: the snapshot node is not running')
            return
        self.snapshots.call_async(Trigger.Request()).add_done_callback(
            lambda f: self.get_logger().info(
                f.result().message if f.result() else 'snapshot failed'
            )
        )

    def posture_next(self) -> None:
        self.preset = (self.preset + 1) % len(self.presets)
        self.set_posture(self.presets[self.preset])

    def posture_neutral(self) -> None:
        self.preset = 0
        self.set_posture(self.presets[0])

    def set_posture(self, preset: str) -> None:
        """Ask the adapter for a preset; it refuses unless the robot stands still."""
        if not self.postures.server_is_ready():
            self.get_logger().warn(f'Posture {preset} refused: the adapter is not running')
            return
        self.say(f'posture {preset}')
        self.postures.send_goal_async(SetPosture.Goal(preset=preset)).add_done_callback(
            lambda f: self.on_accepted(preset, f.result())
        )

    def on_accepted(self, preset: str, handle) -> None:
        if handle is None or not handle.accepted:
            self.get_logger().warn(f'Posture {preset} rejected by the adapter')
            return
        handle.get_result_async().add_done_callback(
            lambda f: self.get_logger().info(
                f'Posture {preset}: {"settled" if f.result().result.settled else "not settled"}, '
                f'{f.result().result.message}'
            )
        )


def main() -> None:
    rclpy.init()
    node = RemoteActions()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
