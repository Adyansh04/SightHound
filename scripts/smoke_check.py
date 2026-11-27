"""Read-only checks of the robot's ROS graph on site, before anything moves: each sensor of the
sensor profile publishes at its rate, TF links map, odom, base_footprint, base_link and every
sensor frame, and each camera's info matches the profile. It sends nothing to the robot.

Run in the stack container beside the running stack (the motion checks are by hand, with the
e-stop holder: docs/guides/on-site-checks.md):

    python3 scripts/smoke_check.py
    python3 scripts/smoke_check.py --seconds 10 --min-share 0.8

Exits 1 when a check fails. Python because it only reads the graph once, at the operator's pace.
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import yaml

PROFILE = Path(__file__).resolve().parents[1] / (
    "ros_ws/src/sighthound_description/config/sensors.yaml"
)
# The interface contract's frames, robot side: map -> odom -> base_footprint -> base_link.
CHAIN = [("map", "odom"), ("odom", "base_footprint"), ("base_footprint", "base_link")]


@dataclass(frozen=True, slots=True)
class Stream:
    """A topic the profile expects, with its rate.

    Args:
        topic: The topic's name.
        rate_hz: Its rate in the profile, in hertz.
        what: What it is, for the report.
    """

    topic: str
    rate_hz: float
    what: str


def streams(profile: dict) -> list[Stream]:
    """Return the topics the sensor profile promises.

    Args:
        profile: The sensor profile, as read from its YAML file.

    Returns:
        The lidar's cloud, each camera's colour image and info, and each depth camera's aligned
        depth, with their rates.
    """
    sensors = profile["sensors"]
    out = []
    lidar = sensors.get("lidar", {})
    if lidar.get("enabled", False):
        out.append(Stream(lidar["topic"], float(lidar["rate_hz"]), "lidar"))
    for camera in sensors.get("cameras", []):
        ns, rate = camera["namespace"], float(camera["rate_hz"])
        out.append(Stream(f"{ns}/color/image_raw", rate, f"{camera['name']} colour"))
        out.append(Stream(f"{ns}/color/camera_info", rate, f"{camera['name']} info"))
        if camera.get("depth"):
            out.append(
                Stream(
                    f"{ns}/aligned_depth_to_color/image_raw",
                    rate,
                    f"{camera['name']} depth",
                )
            )
    return out


def rate_ok(
    *, count: int, seconds: float, expected_hz: float, min_share: float
) -> bool:
    """Return whether messages heard over a time reach a share of the expected rate.

    Args:
        count: The messages heard.
        seconds: Over how long, in seconds.
        expected_hz: The profile's rate, in hertz.
        min_share: The share of it the topic must reach.

    Returns:
        True when the rate heard reaches the share; False over no time at all.
    """
    return seconds > 0 and count / seconds >= min_share * expected_hz


def info_problems(info: object, camera: dict) -> list[str]:
    """Return what in a camera's info disagrees with its entry in the profile.

    Args:
        info: A ``sensor_msgs/CameraInfo`` (anything with ``width``, ``height`` and ``k``).
        camera: The camera's entry in the profile.

    Returns:
        A sentence per disagreement (the image size, a focal length more than 10 % off); empty
        when it matches.
    """
    problems = []
    if (info.width, info.height) != (camera["width_px"], camera["height_px"]):
        problems.append(
            f'size {info.width}x{info.height}, profile '
            f"{camera['width_px']}x{camera['height_px']}"
        )
    fx = info.k[0]
    if not math.isfinite(fx) or abs(fx - camera["fx_px"]) > 0.1 * camera["fx_px"]:
        problems.append(f"fx {fx:.1f} px, profile {camera['fx_px']} px")
    return problems


def main() -> int:
    """Run the checks and print a line per check.

    Returns:
        The exit status: 1 when a check failed, else 0.
    """
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--seconds", type=float, default=10.0, help="how long to count, s"
    )
    parser.add_argument(
        "--min-share",
        type=float,
        default=0.8,
        help="the share of its rate a topic must reach",
    )
    parser.add_argument(
        "--profile", type=Path, default=PROFILE, help="the sensor profile"
    )
    args = parser.parse_args()
    profile = yaml.safe_load(args.profile.read_text())

    # ROS only here: the checks above test without it.
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message
    from sensor_msgs.msg import CameraInfo
    from tf2_ros import Buffer, TransformException, TransformListener

    rclpy.init()
    node = rclpy.create_node("smoke_check")
    buffer = Buffer()
    TransformListener(buffer, node)
    time.sleep(1.0)  # discovery before the graph is asked for its topics
    types = dict(node.get_topic_names_and_types())
    expected = streams(profile)
    counts = {s.topic: 0 for s in expected}
    infos: dict[str, CameraInfo] = {}

    def counter(topic: str):  # noqa: ANN202: a callback factory for rclpy
        def on_message(message: object) -> None:
            counts[topic] += 1
            if isinstance(message, CameraInfo):
                infos[topic] = message

        return on_message

    for s in expected:
        if s.topic in types:
            node.create_subscription(
                get_message(types[s.topic][0]),
                s.topic,
                counter(s.topic),
                qos_profile_sensor_data,
            )
    start = time.monotonic()
    while time.monotonic() - start < args.seconds:
        rclpy.spin_once(node, timeout_sec=0.1)
    elapsed = time.monotonic() - start

    failed = 0
    for s in expected:
        hz = counts[s.topic] / elapsed
        ok = s.topic in types and rate_ok(
            count=counts[s.topic],
            seconds=elapsed,
            expected_hz=s.rate_hz,
            min_share=args.min_share,
        )
        failed += not ok
        why = (
            "not on the graph"
            if s.topic not in types
            else f"{hz:.1f} of {s.rate_hz:.0f} Hz"
        )
        print(f"{'PASS' if ok else 'FAIL'}  {s.what:<22} {s.topic}: {why}")
    for camera in profile["sensors"].get("cameras", []):
        topic = f"{camera['namespace']}/color/camera_info"
        problems = (
            info_problems(infos[topic], camera) if topic in infos else ["no info heard"]
        )
        failed += bool(problems)
        print(
            f"{'FAIL' if problems else 'PASS'}  {camera['name']} info: "
            f"{'; '.join(problems) or 'matches the profile'}"
        )
    frames = [profile["sensors"]["lidar"]["frame"]] + [
        c["frame"] for c in profile["sensors"].get("cameras", [])
    ]
    for parent, child in CHAIN + [("base_link", f) for f in frames]:
        try:
            t = buffer.lookup_transform(parent, child, rclpy.time.Time()).transform
            print(
                f"PASS  tf {parent} -> {child}: x {t.translation.x:.3f} y {t.translation.y:.3f} "
                f"z {t.translation.z:.3f} m"
            )
        except TransformException as error:
            failed += 1
            print(f"FAIL  tf {parent} -> {child}: {error}")
    node.destroy_node()
    rclpy.shutdown()
    print(f"{failed} check(s) failed" if failed else "all checks passed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
