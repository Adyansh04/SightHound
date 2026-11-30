"""score_segmentation's matching on a made-up frame: a mask on the ladder finds it, one beside it
is false, one on the robot is false on the robot, a sliver is a part, and a cut-off ladder is
marked so. Runs with NumPy, OpenCV and pytest:

    python3 -m pytest tests/sim/test_score_segmentation.py
"""

from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np
from score_segmentation import ROBOT_VALUE, evaluate, load, run_lengths, summary


def segment(prompt: str, score: float, mask: np.ndarray) -> dict:
    """Return a predictions.jsonl segment for a full-image mask, cropped to its box."""
    vs, us = np.nonzero(mask)
    x, y, w, h = us.min(), vs.min(), us.max() - us.min() + 1, vs.max() - vs.min() + 1
    crop = mask[y : y + h, x : x + w].astype(np.uint8) * 255
    return {
        'prompt': prompt,
        'score': score,
        'roi': [int(x), int(y), int(w), int(h)],
        'rle': run_lengths(crop),
    }


def test_matching_kinds(tmp_path: Path) -> None:
    ids = np.zeros((100, 200), np.uint8)
    ids[20:80, 40:60] = 1  # the ladder L1, whole
    ids[30:100, 180:200] = 2  # L2, cut off by the right and bottom borders
    ids[90:100, 0:30] = ROBOT_VALUE  # the robot's leg
    (tmp_path / 'cam').mkdir()
    cv2.imwrite(str(tmp_path / 'cam' / '00000_ids.png'), ids)
    (tmp_path / 'ladders.json').write_text(
        json.dumps(
            {
                'ladders': [
                    {'id': 'L1', 'type': 'a', 'placement': 'open'},
                    {'id': 'L2', 'type': 'b', 'placement': 'open'},
                ]
            }
        )
    )
    seen = {
        'L1': {'px': 1200, 'box': [40, 20, 59, 79], 'distance_m': 2.0},
        'L2': {'px': 1400, 'box': [180, 30, 199, 99], 'distance_m': 3.0},
    }
    (tmp_path / 'frames.jsonl').write_text(
        json.dumps(
            {
                'camera': 'cam',
                'frame': 'cam/00000',
                'T_world_optical': np.eye(4).tolist(),
                'ladders': seen,
            }
        )
        + '\n'
    )
    on_ladder = ids == 1
    beside = np.zeros_like(on_ladder)
    beside[20:80, 100:120] = True
    on_robot = ids == ROBOT_VALUE
    sliver = np.zeros_like(on_ladder)
    sliver[20:30, 40:60] = True  # a sixth of L1: a part, not a find
    segments = [
        segment('ladder', 0.9, on_ladder),
        segment('ladder', 0.8, beside),
        segment('ladder', 0.7, on_robot),
        segment('ladder', 0.65, sliver),
        segment('ladder', 0.3, ids == 2),
    ]
    (tmp_path / 'predictions.jsonl').write_text(
        json.dumps(
            {'frame': 'cam/00000', 'latency_s': 0.1, 'prompts': ['ladder'], 'segments': segments}
        )
        + '\n'
    )

    frames = load([tmp_path])
    result = evaluate(frames, {'ladder'}, 0.5)
    found = {v['ladder']: v['found'] for v in result['views']}
    assert found == {'L1': True, 'L2': False}  # L2's mask scores under the threshold
    assert [v['clipped'] for v in result['views']] == [False, True]
    assert len(result['false']) == 2 and result['parts'] == 1
    s = summary(result, len(frames))
    assert s['false_per_frame'] == 2 and s['on_robot_per_frame'] == 1
    assert evaluate(frames, {'ladder'}, 0.2)['views'][1]['found']
