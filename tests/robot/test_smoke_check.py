"""The on-site smoke check's pure parts, without ROS: the topics the profile promises, the rate
judgement and the camera info's comparison."""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace

import yaml

ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location(
    "smoke_check", ROOT / "scripts" / "smoke_check.py"
)
smoke = importlib.util.module_from_spec(SPEC)
sys.modules["smoke_check"] = (
    smoke  # dataclasses read their module's annotations from here
)
SPEC.loader.exec_module(smoke)


def test_streams_lists_the_lidar_each_camera_and_the_depth_cameras_depth() -> None:
    profile = yaml.safe_load(smoke.PROFILE.read_text())
    topics = {s.topic: s for s in smoke.streams(profile)}
    assert topics["/scan_cloud"].rate_hz == 10.0
    assert "/camera_depth/head/aligned_depth_to_color/image_raw" in topics
    assert "/camera/front_optical/aligned_depth_to_color/image_raw" not in topics
    assert "/camera/rear_optical/color/camera_info" in topics


def test_rate_ok_needs_its_share_and_some_time() -> None:
    assert smoke.rate_ok(count=80, seconds=10.0, expected_hz=10.0, min_share=0.8)
    assert not smoke.rate_ok(count=79, seconds=10.0, expected_hz=10.0, min_share=0.8)
    assert not smoke.rate_ok(count=5, seconds=0.0, expected_hz=10.0, min_share=0.8)


def test_info_problems_names_a_wrong_size_and_focal_length() -> None:
    camera = {"width_px": 848, "height_px": 480, "fx_px": 425.0}
    good = SimpleNamespace(width=848, height=480, k=[430.0] + [0.0] * 8)
    assert smoke.info_problems(good, camera) == []
    bad = SimpleNamespace(width=640, height=480, k=[600.0] + [0.0] * 8)
    assert len(smoke.info_problems(bad, camera)) == 2
