"""Segments the frames of a GT_MASKS run with SAM 3.1 (sam3_inference's segment_objects service),
every prompt on every frame, for tests/sim/score_segmentation.py. Run where the service runs:

    python3 tests/sim/segment_frames.py data/sim/runs/<run>/masks [prompt ...]

Writes predictions.jsonl beside frames.jsonl: per frame the request's latency and each instance's
prompt, score, box and mask (run-length coded over the box, rows first, starting with a run of
zeros). Frames already in the file are skipped, so an interrupted run carries on. Sim-only
tooling, so Python.
"""

from __future__ import annotations

import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from sam3_inference_msgs.srv import SegmentObjects
from score_segmentation import run_lengths
from sensor_msgs.msg import Image

#: Plain names first, then the kinds of ladder on the site, then descriptions.
PROMPTS = [
    'ladder',
    'stepladder',
    'step ladder',
    'extension ladder',
    'aluminum ladder',
    'fiberglass ladder',
    'orange ladder',
    'yellow ladder',
    'folded ladder',
    'ladder lying on the ground',
    'metal ladder with rungs',
]
#: Low, so the scorer can try thresholds without asking again.
MIN_SCORE = 0.2
TIMEOUT_S = 60.0


def main() -> None:
    root = Path(sys.argv[1])
    prompts = sys.argv[2:] or PROMPTS
    # Whole lines only: the simulator may be writing the next one.
    text = (root / 'frames.jsonl').read_text()
    frames = [json.loads(line) for line in text[: text.rfind('\n') + 1].splitlines()]
    out = root / 'predictions.jsonl'
    done = (
        {json.loads(line)['frame'] for line in out.read_text().splitlines()}
        if out.exists()
        else set()
    )
    rclpy.init()
    node = rclpy.create_node('segment_frames')
    client = node.create_client(SegmentObjects, 'segment_objects')
    if not client.wait_for_service(timeout_sec=120.0):
        sys.exit('No segment_objects service after 120 s')
    todo = [frame for frame in frames if frame['frame'] not in done]
    print(f'{len(todo)} of {len(frames)} frames to segment, {len(prompts)} prompts', flush=True)
    with out.open('a') as f:
        for n, frame in enumerate(todo, start=1):
            rgb = cv2.cvtColor(cv2.imread(str(root / f'{frame["frame"]}.png')), cv2.COLOR_BGR2RGB)
            image = Image(
                height=rgb.shape[0],
                width=rgb.shape[1],
                encoding='rgb8',
                step=rgb.shape[1] * 3,
                data=rgb.tobytes(),
            )
            image.header.frame_id = frame['camera']
            started = time.perf_counter()
            future = client.call_async(
                SegmentObjects.Request(image=image, prompts=prompts, min_score=MIN_SCORE)
            )
            rclpy.spin_until_future_complete(node, future, timeout_sec=TIMEOUT_S)
            latency_s = time.perf_counter() - started
            result = future.result()
            if result is None or not result.success:
                sys.exit(f'{frame["frame"]}: {"timeout" if result is None else result.message}')
            segments = []
            for s in result.segments:
                crop = np.frombuffer(s.mask.data, np.uint8).reshape(s.mask.height, s.mask.step)
                segments.append(
                    {
                        'prompt': s.label,
                        'score': round(float(s.score), 3),
                        'roi': [s.roi.x_offset, s.roi.y_offset, s.roi.width, s.roi.height],
                        'rle': run_lengths(crop[:, : s.mask.width]),
                    }
                )
            f.write(
                json.dumps(
                    {
                        'frame': frame['frame'],
                        'latency_s': round(latency_s, 4),
                        'prompts': prompts,
                        'segments': segments,
                    }
                )
                + '\n'
            )
            if n % 50 == 0:
                print(f'{n} / {len(todo)}, last {latency_s * 1000:.0f} ms', flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
