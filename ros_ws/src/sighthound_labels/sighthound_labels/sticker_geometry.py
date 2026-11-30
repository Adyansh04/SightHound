"""Where the sticker is searched for in an evidence frame and which way is up there."""

from __future__ import annotations

import numpy as np

from sighthound_labels.sticker_settings import StickerSettings


def frame_geometry(
    frame: dict, index: dict, settings: StickerSettings | None = None
) -> tuple[tuple[int, int, int, int] | None, tuple[float, float] | None]:
    """Return where to look for the sticker and which way is up, from an evidence frame.

    Args:
        frame: A frame entry of the folder's `index.json` (`box_px`, intrinsics,
            camera_pose_map).
        index: The folder's `index.json` (the ladder's `pose` x, y, z, yaw).
        settings: Thresholds; defaults when None.

    Returns:
        The search region (x0, y0, x1, y1): the frame's `box_px` grown by `roi_margin_px`, None
        when the frame has no box; and the up vector (x, y) in the image, None when it cannot be
        projected.
    """
    s = settings or StickerSettings()
    box = frame.get('box_px')
    roi = None
    if box is not None:
        m = s.roi_margin_px
        roi = (int(box[0]) - m, int(box[1]) - m, int(np.ceil(box[2])) + m, int(np.ceil(box[3])) + m)
    try:
        k = frame['intrinsics']
        cam = np.array(frame['camera_pose_map'], dtype=float)
        x, y, z = (float(v) for v in index['pose'][:3])
    except (KeyError, TypeError, ValueError):
        return roi, None
    inv = np.linalg.inv(cam)

    def project(points: np.ndarray) -> np.ndarray | None:
        cam_pts = (inv[:3, :3] @ points.T).T + inv[:3, 3]
        if np.any(cam_pts[:, 2] < s.near_plane_m):
            return None
        return np.stack(
            [
                k['fx'] * cam_pts[:, 0] / cam_pts[:, 2] + k['cx'],
                k['fy'] * cam_pts[:, 1] / cam_pts[:, 2] + k['cy'],
            ],
            axis=1,
        )

    ends = project(np.array([[x, y, z], [x, y, z + s.up_probe_m]]))
    up = None
    if ends is not None and np.linalg.norm(ends[1] - ends[0]) > 1e-6:
        v = ends[1] - ends[0]
        up = (float(v[0] / np.linalg.norm(v)), float(v[1] / np.linalg.norm(v)))
    return roi, up
