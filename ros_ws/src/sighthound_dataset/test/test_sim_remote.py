"""The simulated remote's session parsing, without ROS."""

import pytest

from sighthound_dataset.remote import keys_of, pressed, timeline


def test_a_combination_sets_its_bits():
    assert pressed(keys_of('R1+A')) == {'R1', 'A'}
    with pytest.raises(ValueError, match='not a button'):
        keys_of('R1+Q')


def test_a_session_becomes_timed_segments():
    steps = [{'walk': [0.3, 0, 0], 's': 4}, {'stop': 2}, {'press': 'R1+X'}]
    segments = timeline(steps)
    assert segments[0] == (4.0, (0.3, 0.0, 0.0), 0)
    assert segments[1] == (2.0, (0.0, 0.0, 0.0), 0)
    # A press is held 0.3 s, then released.
    assert segments[2][0] == 0.3 and pressed(segments[2][2]) == {'R1', 'X'}
    assert segments[3][2] == 0
    with pytest.raises(ValueError, match='walk, stop or press'):
        timeline([{'jump': 1}])
