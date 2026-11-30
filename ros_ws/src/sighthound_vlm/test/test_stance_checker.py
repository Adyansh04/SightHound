"""The stance checker's worker: a failed request frees its ladder, and logs go to a run folder."""

from __future__ import annotations

import json

import pytest
from sighthound_vlm.vlm_client import Answer


@pytest.fixture
def checker(tmp_path):
    """The node on a local provider, logging under tmp_path; skipped without ROS."""
    rclpy = pytest.importorskip('rclpy')
    from sighthound_vlm import stance_checker

    rclpy.init(
        args=[
            '--ros-args',
            '-p',
            f'log_dir:={tmp_path}',
            '-p',
            'provider:=local',
            '-p',
            "api_key_file:=''",
            '-p',
            'base_url:=http://127.0.0.1:9/v1',
        ]
    )
    node = stance_checker.StanceChecker()
    yield stance_checker, node
    node.destroy_node()
    rclpy.try_shutdown()


def test_a_failing_request_frees_its_ladder_to_be_asked_again(checker, monkeypatch) -> None:
    module, node = checker

    def broken(*args, **kwargs):
        raise KeyError('reply')

    monkeypatch.setattr(module, 'ask', broken)
    node._pending.add('L1')
    node._ask('L1', 'front_optical', {'sec': 1, 'nanosec': 2}, b'jpeg', 'L1-1')
    assert 'L1' not in node._pending


def test_the_log_goes_to_a_run_folder_with_the_crops_stamp(checker, monkeypatch, tmp_path) -> None:
    module, node = checker
    monkeypatch.setattr(module, 'ask', lambda *a, **k: Answer('lying', 0.95, '{"stance": "lying"}'))
    node._pending.add('L1')
    node._ask('L1', 'front_optical', {'sec': 1, 'nanosec': 2}, b'jpeg', 'L1-1')
    folder = next(p for p in tmp_path.iterdir() if p.is_dir())
    logged = json.loads((folder / 'L1-1.json').read_text())
    assert logged['stamp'] == {'sec': 1, 'nanosec': 2}
    assert logged['camera'] == 'front_optical'
    assert logged['accepted'] is True
