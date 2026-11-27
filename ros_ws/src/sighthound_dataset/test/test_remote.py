"""The remote's decoding and the combos' firing, without ROS."""

import struct

import pytest

from sighthound_dataset.remote import (
    BUTTONS,
    Combo,
    from_wireless_remote,
    parse_combo,
    pressed,
    triggered,
)


def test_pressed_reads_the_bit_order():
    assert pressed(0) == frozenset()
    assert pressed(1) == {'R1'}
    assert pressed(1 << 8 | 1) == {'R1', 'A'}
    assert pressed(1 << 15) == {'left'}
    assert pressed((1 << 16) - 1) == set(BUTTONS)


def test_wireless_remote_bytes_give_the_word_and_the_sticks():
    raw = bytearray(40)
    raw[2], raw[3] = 0x01, 0x02  # R1, and B (bit 9)
    struct.pack_into('<3f', raw, 4, 0.5, -0.25, 1.0)
    struct.pack_into('<f', raw, 20, -1.0)
    keys, sticks = from_wireless_remote(list(raw))
    assert pressed(keys) == {'R1', 'B'}
    assert (sticks.lx, sticks.rx, sticks.ry, sticks.ly) == (0.5, -0.25, 1.0, -1.0)
    with pytest.raises(ValueError, match='24 or more'):
        from_wireless_remote(bytes(10))


def test_combos_parse_and_refuse_firmware_buttons():
    assert parse_combo('snapshot', 'R1+A') == Combo('snapshot', frozenset({'R1'}), 'A')
    assert parse_combo('marker', 'F1') == Combo('marker', frozenset(), 'F1')
    with pytest.raises(ValueError, match='firmware'):
        parse_combo('x', 'L2+A')
    with pytest.raises(ValueError, match='not among'):
        parse_combo('x', 'R1+Z')
    with pytest.raises(ValueError, match='empty'):
        parse_combo('x', ' + ')


def test_a_combo_fires_once_on_its_press_with_its_modifier_held():
    combos = [parse_combo('snapshot', 'R1+A'), parse_combo('marker', 'R1+B')]
    r1 = frozenset({'R1'})
    assert triggered(frozenset(), r1, combos) == []
    assert triggered(r1, r1 | {'A'}, combos) == ['snapshot']
    # Held, it does not fire again; A without R1 is not the combo.
    assert triggered(r1 | {'A'}, r1 | {'A'}, combos) == []
    assert triggered(frozenset(), frozenset({'A'}), combos) == []
    # Both at once in one reading still counts: R1 is held in that reading.
    assert triggered(frozenset(), r1 | {'B'}, combos) == ['marker']


def test_nothing_fires_while_a_firmware_button_is_held():
    combos = [parse_combo('snapshot', 'R1+A')]
    assert triggered(frozenset({'R1', 'L2'}), frozenset({'R1', 'L2', 'A'}), combos) == []
