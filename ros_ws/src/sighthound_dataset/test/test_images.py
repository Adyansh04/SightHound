"""Image bytes to arrays and back, without ROS."""

import numpy as np
import pytest

from sighthound_dataset.images import depth_mm, to_array, to_bgr


def test_rows_with_padding_are_cut_to_the_width():
    # 2 x 3 rgb8 with 2 bytes of padding per row (step 11).
    row = bytes(range(9)) + b'\0\0'
    image = to_array(2, 3, 11, 'rgb8', row * 2)
    assert image.shape == (2, 3, 3)
    assert image[1, 2].tolist() == [6, 7, 8]
    assert to_bgr(image, 'rgb8')[0, 0].tolist() == [2, 1, 0]


def test_depth_in_either_encoding_ends_in_millimetres():
    mm = np.array([[1000, 0]], dtype='<u2')
    assert depth_mm(to_array(1, 2, 4, '16UC1', mm.tobytes()), '16UC1').tolist() == [[1000, 0]]
    metres = np.array([[1.234, np.nan, np.inf]], dtype='<f4')
    out = depth_mm(to_array(1, 3, 12, '32FC1', metres.tobytes()), '32FC1')
    assert out.dtype == np.uint16
    assert out.tolist() == [[1234, 0, 0]]


def test_big_endian_depth_and_unknown_encodings():
    big = np.array([[513]], dtype='>u2').tobytes()
    assert to_array(1, 1, 2, '16UC1', big, big_endian=True).tolist() == [[513]]
    with pytest.raises(ValueError, match='not among'):
        to_array(1, 1, 3, 'yuv422', b'\0' * 3)
    with pytest.raises(ValueError, match='expected'):
        to_array(2, 1, 3, 'rgb8', b'\0' * 3)
