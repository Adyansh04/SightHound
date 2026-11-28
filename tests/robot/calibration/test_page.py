"""capture_frames.py's page: the parts of the image still missing, and the server's answers."""

from __future__ import annotations

import json
import sys
import urllib.request
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip('rclpy')  # capture_frames is a ROS node; its page needs the stack's Python
sys.path.insert(0, str(Path(__file__).resolve().parent))
from capture_frames import GRID, View, missing_parts, serve  # noqa: E402


def test_missing_parts_names_each_uncovered_region():
    covered = np.zeros(GRID[::-1], dtype=bool)
    assert len(missing_parts(covered)) == 9
    covered[:] = True
    assert missing_parts(covered) == []
    covered[0, 0] = False  # one cell at the top left
    assert missing_parts(covered) == ['top left']
    covered[0, 0], covered[3, 4] = True, False
    assert missing_parts(covered) == ['centre']


def test_page_serves_its_status_frame_and_html():
    view = View('/camera/front_optical/color/image_raw', 50)
    server = serve(view, 0)
    try:
        view.show(b'\xff\xd8jpeg', kept=3, state='Kept frame 3')
        base = f'http://127.0.0.1:{server.server_address[1]}'
        status = json.load(urllib.request.urlopen(f'{base}/status', timeout=5))
        assert status['kept'] == 3 and status['state'] == 'Kept frame 3'
        assert urllib.request.urlopen(f'{base}/frame.jpg', timeout=5).read() == b'\xff\xd8jpeg'
        assert b'What to do' in urllib.request.urlopen(f'{base}/', timeout=5).read()
    finally:
        server.closing.set()
        server.shutdown()
