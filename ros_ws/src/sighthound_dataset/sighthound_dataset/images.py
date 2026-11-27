"""ROS images as NumPy arrays and back, for the encodings the B2's cameras and the simulator send.

No cv_bridge: the few encodings in use are a reshape of the message's bytes.
"""

from __future__ import annotations

import numpy as np

#: Channels and dtype of each encoding read here.
ENCODINGS = {
    'rgb8': (3, np.uint8),
    'bgr8': (3, np.uint8),
    'rgba8': (4, np.uint8),
    'bgra8': (4, np.uint8),
    'mono8': (1, np.uint8),
    '16UC1': (1, np.uint16),
    'mono16': (1, np.uint16),
    '32FC1': (1, np.float32),
}


def to_array(
    height: int, width: int, step: int, encoding: str, data: bytes, big_endian: bool = False
) -> np.ndarray:
    """Return an image message's pixels, rows of ``step`` bytes cut to ``width``.

    Raises:
        ValueError: If the encoding is not one of ``ENCODINGS`` or the data is short.
    """
    if encoding not in ENCODINGS:
        raise ValueError(f'image encoding {encoding!r} not among {sorted(ENCODINGS)}')
    channels, dtype = ENCODINGS[encoding]
    item = np.dtype(dtype).newbyteorder('>' if big_endian else '<')
    if len(data) < step * height:
        raise ValueError(f'image data has {len(data)} bytes, {step * height} expected')
    rows = np.frombuffer(data, dtype=np.uint8, count=step * height).reshape(height, step)
    pixels = rows[:, : width * channels * item.itemsize].copy().view(item)
    shape = (height, width) if channels == 1 else (height, width, channels)
    return pixels.reshape(shape).astype(dtype, copy=False)


def to_bgr(image: np.ndarray, encoding: str) -> np.ndarray:
    """Return a colour image in OpenCV's channel order, for writing it to a file."""
    if encoding == 'rgb8':
        return image[..., ::-1]
    if encoding == 'rgba8':
        return image[..., 2::-1]
    if encoding == 'bgra8':
        return image[..., :3]
    return image


def depth_mm(image: np.ndarray, encoding: str) -> np.ndarray:
    """Return a depth image in millimetres as 16-bit, 0 where there is no depth.

    ``32FC1`` is metres (NaN and infinity for none); ``16UC1`` is millimetres already.
    """
    if encoding == '32FC1':
        metres = np.nan_to_num(image, nan=0.0, posinf=0.0, neginf=0.0)
        return np.clip(np.round(metres * 1000.0), 0, 65535).astype(np.uint16)
    return image.astype(np.uint16, copy=False)
