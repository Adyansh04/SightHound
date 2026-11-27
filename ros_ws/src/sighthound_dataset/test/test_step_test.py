"""The step test's session checks, without ROS."""

import pytest

from sighthound_dataset.remote import checked_walks


def test_walks_and_stops_pass_within_the_limits():
    steps = checked_walks(
        [{'walk': [0.1, 0, 0], 's': 3}, {'stop': 2}, {'walk': [0, 0, -0.3], 's': 2}]
    )
    assert steps == [(3.0, (0.1, 0.0, 0.0)), (2.0, (0.0, 0.0, 0.0)), (2.0, (0.0, 0.0, -0.3))]


def test_presses_fast_and_long_steps_are_refused():
    with pytest.raises(ValueError, match='no button presses'):
        checked_walks([{'press': 'R1+A'}])
    with pytest.raises(ValueError, match='exceeds'):
        checked_walks([{'walk': [0.5, 0, 0], 's': 1}])
    with pytest.raises(ValueError, match='exceeds'):
        checked_walks([{'walk': [0, 0, 0.8], 's': 1}])
    with pytest.raises(ValueError, match='10 s at most'):
        checked_walks([{'walk': [0.1, 0, 0], 's': 12}])
