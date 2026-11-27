"""Watches the global costmap while the semantic layer runs: when each lying ladder's footprint is
first marked and when /ladders first lists it (canopy's confirmation), how much of the timber pile
is marked, and the rate and age of semantic_masks' label masks. Run in the stack container beside
a simulator run with semantic_layer:=true (tests/sim/run.sh ... semantic_gate):

    python3 tests/sim/semantic_layer_check.py data/sim/runs/<name> [limit_s]

Writes semantic_layer.json there when /clock stops or after limit_s wall seconds (default 1800).
Sim-only tooling, so Python.
"""

from __future__ import annotations

import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image
from sighthound_msgs.msg import LadderArray
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from semantic_gate import category

#: A costmap cell this costly or more counts as marked (OccupancyGrid scale, 0 to 100).
MARKED = 50
#: /ladders lists a ladder when an entry lies within this of its true centre, m.
LISTED_M = 1.0
CAMERAS = ("front_depth", "rear_depth")


def yaw_of(q) -> float:
    """Return a quaternion's yaw, rad."""
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


class Check(Node):
    """Truth, costmap, /ladders and the masks, with the first times that matter."""

    def __init__(self) -> None:
        super().__init__(
            "semantic_layer_check",
            parameter_overrides=[
                rclpy.parameter.Parameter(
                    "use_sim_time", rclpy.Parameter.Type.BOOL, True
                )
            ],
        )
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.ladders: list[dict] | None = None
        self.truth: Odometry | None = None
        self.sim_s: float | None = None
        self.clock_wall = time.monotonic()
        self.grid: OccupancyGrid | None = None
        self.listed: LadderArray | None = None
        self.masks: dict[str, list[tuple[float, float]]] = {c: [] for c in CAMERAS}
        self.create_subscription(
            String,
            "/sim/ladders",
            lambda m: setattr(self, "ladders", json.loads(m.data)["ladders"]),
            latched,
        )
        self.create_subscription(
            Odometry, "/sim/ground_truth/odom", lambda m: setattr(self, "truth", m), 10
        )
        self.create_subscription(Clock, "/clock", self.on_clock, 10)
        self.create_subscription(
            OccupancyGrid,
            "/global_costmap/costmap",
            lambda m: setattr(self, "grid", m),
            latched,
        )
        self.create_subscription(
            LadderArray, "/ladders", lambda m: setattr(self, "listed", m), latched
        )
        for c in CAMERAS:
            self.create_subscription(
                Image,
                f"/semantic_masks/{c}/label_mask",
                lambda m, c=c: self.on_mask(c, m),
                qos_profile_sensor_data,
            )
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        #: The world in the map: rotation (rad), the robot's map and world x, y when taken.
        self.map_from_world: tuple[float, np.ndarray, np.ndarray] | None = None

    def on_clock(self, msg: Clock) -> None:
        self.sim_s = msg.clock.sec + msg.clock.nanosec * 1e-9
        self.clock_wall = time.monotonic()

    def on_mask(self, camera: str, msg: Image) -> None:
        if self.sim_s is not None:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.masks[camera].append((self.sim_s, self.sim_s - stamp))

    def align(self) -> bool:
        """Take how the world lies in the map from the robot's two poses; False until both exist."""
        try:
            t = self.tf.lookup_transform("map", "base_footprint", rclpy.time.Time())
        except Exception:  # noqa: BLE001 - not there yet, asked again
            return False
        if self.truth is None:
            return False
        p = self.truth.pose.pose.position
        rotation = yaw_of(t.transform.rotation) - yaw_of(
            self.truth.pose.pose.orientation
        )
        self.map_from_world = (
            rotation,
            np.array([t.transform.translation.x, t.transform.translation.y]),
            np.array([p.x, p.y]),
        )
        return True

    def to_map(self, xy: np.ndarray) -> np.ndarray:
        rotation, map0, world0 = self.map_from_world
        c, s = math.cos(rotation), math.sin(rotation)
        d = np.atleast_2d(xy) - world0
        return map0 + d @ np.array([[c, s], [-s, c]])

    def marked_share(self, low: np.ndarray, high: np.ndarray) -> float | None:
        """Return the marked share of a world box's footprint cells, or None off the costmap."""
        g = self.grid
        xs, ys = np.meshgrid(
            np.arange(low[0], high[0], 0.05), np.arange(low[1], high[1], 0.05)
        )
        pts = self.to_map(np.column_stack([xs.ravel(), ys.ravel()]))
        res, o = g.info.resolution, g.info.origin.position
        col = np.floor((pts[:, 0] - o.x) / res).astype(int)
        row = np.floor((pts[:, 1] - o.y) / res).astype(int)
        inside = (col >= 0) & (col < g.info.width) & (row >= 0) & (row < g.info.height)
        if not inside.any():
            return None
        data = np.asarray(g.data, dtype=np.int16).reshape(g.info.height, g.info.width)
        return float(np.mean(data[row[inside], col[inside]] >= MARKED))


def timber(world: str) -> list[tuple[np.ndarray, np.ndarray]]:
    """Return the world's timber boxes as floor rectangles (low, high), world frame, m."""
    path = Path("/sighthound/sim/config/worlds") / f"{world}.yaml"
    boxes = yaml.safe_load(path.read_text()).get("boxes") or []
    out = []
    for b in boxes:
        if b.get("material") == "timber":
            c, s = np.asarray(b["centre"][:2]), np.asarray(b["size"][:2]) / 2.0
            out.append((c - s, c + s))
    return out


def main() -> None:
    out = Path(sys.argv[1])
    limit_s = float(sys.argv[2]) if len(sys.argv) > 2 else 1800.0
    rclpy.init()
    g = Check()
    start = time.monotonic()
    while not (g.ladders and g.align() and g.sim_s is not None):
        rclpy.spin_once(g, timeout_sec=0.1)
        if time.monotonic() - start > 300.0:
            sys.exit("No /sim/ladders, ground truth, map -> base_footprint or clock")
    lying = [lad for lad in g.ladders if category(lad["placement"]) == "lying"]
    first_marked: dict[str, float] = {}
    first_listed: dict[str, float] = {}
    pile = timber(os.environ.get("WORLD", "site_flat"))
    pile_marked = 0.0

    def save() -> dict:
        """Write semantic_layer.json now: run.sh stops the container the moment the run ends."""
        masks = {}
        for c, seen in g.masks.items():
            ages = [a for _, a in seen]
            span = (seen[-1][0] - seen[0][0]) if len(seen) > 1 else 0.0
            masks[c] = {
                "count": len(seen),
                "rate_hz": round(len(seen) / span, 2) if span else 0.0,
                "age_median_s": round(float(np.median(ages)), 3) if ages else None,
                "age_max_s": round(float(np.max(ages)), 3) if ages else None,
            }
        result = {
            "lying": {
                lad["id"]: {
                    "placement": lad["placement"],
                    "first_marked_s": first_marked.get(lad["id"]),
                    "first_listed_s": first_listed.get(lad["id"]),
                }
                for lad in lying
            },
            "timber_marked_share_max": round(pile_marked, 3),
            "masks": masks,
        }
        (out / "semantic_layer.json").write_text(json.dumps(result, indent=2))
        return result

    saved = time.monotonic()
    while time.monotonic() - start < limit_s and time.monotonic() - g.clock_wall < 30.0:
        if time.monotonic() - saved > 20.0:
            save()
            saved = time.monotonic()
        rclpy.spin_once(g, timeout_sec=0.1)
        if g.grid is None:
            continue
        for lad in lying:
            low, high = (np.asarray(v[:2]) for v in lad["box_m"])
            share = g.marked_share(low, high)
            if share and share > 0.2 and lad["id"] not in first_marked:
                first_marked[lad["id"]] = g.sim_s
            centre = g.to_map((low + high) / 2.0)[0]
            if (
                lad["id"] not in first_listed
                and g.listed is not None
                and any(
                    math.hypot(
                        e.pose.position.x - centre[0], e.pose.position.y - centre[1]
                    )
                    < LISTED_M
                    for e in g.listed.ladders
                )
            ):
                first_listed[lad["id"]] = g.sim_s
        shares = [
            s for s in (g.marked_share(lo, hi) for lo, hi in pile) if s is not None
        ]
        if shares:
            pile_marked = max(pile_marked, float(np.mean(shares)))
    print(json.dumps(save(), indent=2), flush=True)
    g.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
