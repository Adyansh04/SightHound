"""Unitree's handheld remote as the robot sends it, and the button combinations that trigger the
recording kit's actions.

The 16 buttons come as a word, bit 0 first: R1, L1, start, select, R2, L2, F1, F2, A, B, X, Y, up,
right, down, left (unitree_sdk2's ``unitree_joystick.hpp``). ``unitree_go/msg/WirelessController``
carries the word in ``keys``; ``unitree_go/msg/LowState`` carries the same 40 bytes the robot reads
the remote into, in ``wireless_remote``: the word in bytes 2 and 3, the sticks as little-endian
floats (lx at 4, rx at 8, ry at 12, ly at 20).
"""

from __future__ import annotations

import struct
from dataclasses import dataclass

#: The buttons by bit, bit 0 first.
BUTTONS = (
    'R1',
    'L1',
    'start',
    'select',
    'R2',
    'L2',
    'F1',
    'F2',
    'A',
    'B',
    'X',
    'Y',
    'up',
    'right',
    'down',
    'left',
)
#: The largest step the step test sends: the adapter's limits (sighthound_adapter's adapter.yaml),
#: m/s and rad/s.
MAX_MPS = 0.4
MAX_RPS = 0.6
#: Buttons the B2's firmware acts on alone or in its own combinations (Unitree's B2 remote page:
#: walk lock, damping, recovery, lying down, gait, speed; select enters pose mode, X visual
#: walking): a press while one is held is never ours.
FIRMWARE = frozenset({'L1', 'L2', 'start', 'select', 'X', 'up', 'down', 'left', 'right'})
#: The first bytes of Unitree's remote packet in LowState's wireless_remote (the simulator leaves
#: the packet zero).
REMOTE_HEADER = b'\x55\x51'


@dataclass(frozen=True, slots=True)
class Sticks:
    """The two sticks, each axis in [-1, 1]: left x and y, right x and y."""

    lx: float = 0.0
    ly: float = 0.0
    rx: float = 0.0
    ry: float = 0.0


@dataclass(frozen=True, slots=True)
class Combo:
    """An action's buttons: ``press`` going down while every button of ``hold`` is held."""

    action: str
    hold: frozenset[str]
    press: str


def pressed(keys: int) -> frozenset[str]:
    """Return the buttons a keys word holds down."""
    return frozenset(name for bit, name in enumerate(BUTTONS) if keys >> bit & 1)


def carries_remote(data: bytes | list[int]) -> bool:
    """Whether LowState's ``wireless_remote`` holds a packet of Unitree's remote (its header)."""
    return bytes(data[:2]) == REMOTE_HEADER


def from_wireless_remote(data: bytes | list[int]) -> tuple[int, Sticks]:
    """Return the keys word and the sticks of LowState's 40-byte ``wireless_remote``.

    Raises:
        ValueError: If fewer than 24 bytes are given.
    """
    raw = bytes(data)
    if len(raw) < 24:
        raise ValueError(f'wireless_remote has {len(raw)} bytes, 24 or more expected')
    keys = raw[2] | raw[3] << 8
    lx, rx, ry = struct.unpack_from('<3f', raw, 4)
    (ly,) = struct.unpack_from('<f', raw, 20)
    return keys, Sticks(lx=lx, ly=ly, rx=rx, ry=ry)


def parse_combo(action: str, text: str) -> Combo:
    """Return the combo a text such as ``R1+A`` names: the last button is pressed, the rest held.

    Raises:
        ValueError: If a name is not a button, the combo is empty, or it uses a firmware button.
    """
    names = [n.strip() for n in text.split('+') if n.strip()]
    if not names:
        raise ValueError(f'combo for {action} is empty')
    unknown = [n for n in names if n not in BUTTONS]
    if unknown:
        raise ValueError(f'combo {text!r} for {action}: {unknown} not among {BUTTONS}')
    taken = FIRMWARE.intersection(names)
    if taken:
        raise ValueError(f'combo {text!r} for {action} uses the firmware buttons {sorted(taken)}')
    return Combo(action=action, hold=frozenset(names[:-1]), press=names[-1])


def triggered(before: frozenset[str], now: frozenset[str], combos: list[Combo]) -> list[str]:
    """Return the actions whose button went down between two readings.

    A combo fires once, on its button's press, while its held buttons are down and no firmware
    button is: a press that is part of one of the B2's own combinations is left to the robot.
    """
    if now & FIRMWARE:
        return []
    went_down = now - before
    return [c.action for c in combos if c.press in went_down and c.hold <= now]


def keys_of(combo: str) -> int:
    """Return the keys word of a combination such as ``R1+A``.

    Raises:
        ValueError: If a name is not a button.
    """
    word = 0
    for name in (n.strip() for n in combo.split('+') if n.strip()):
        if name not in BUTTONS:
            raise ValueError(f'{name!r} is not a button: {BUTTONS}')
        word |= 1 << BUTTONS.index(name)
    return word


def timeline(steps: list[dict]) -> list[tuple[float, tuple[float, float, float], int]]:
    """Return the session as (duration s, walk command, keys word) segments, in order.

    Raises:
        ValueError: If a step is none of walk, stop and press.
    """
    out = []
    for step in steps:
        if 'walk' in step:
            out.append((float(step.get('s', 1.0)), tuple(float(v) for v in step['walk']), 0))
        elif 'stop' in step:
            out.append((float(step['stop']), (0.0, 0.0, 0.0), 0))
        elif 'press' in step:
            out += [(0.3, (0.0, 0.0, 0.0), keys_of(step['press'])), (0.3, (0.0, 0.0, 0.0), 0)]
        else:
            raise ValueError(f'step {step}: walk, stop or press expected')
    return out


def checked_walks(steps: list[dict]) -> list[tuple[float, tuple[float, float, float]]]:
    """Return a session's walks and stops as (seconds, command) pairs.

    Raises:
        ValueError: If a step presses a button, exceeds the limits or lasts over 10 s.
    """
    out = []
    for seconds, walk, keys in timeline(steps):
        if keys:
            raise ValueError(
                "step_test sends no button presses: the remote is in the operator's hand"
            )
        if max(abs(walk[0]), abs(walk[1])) > MAX_MPS or abs(walk[2]) > MAX_RPS:
            raise ValueError(f'step {walk} exceeds {MAX_MPS} m/s or {MAX_RPS} rad/s')
        if seconds > 10.0:
            raise ValueError(
                f'step {walk} lasts {seconds} s: 10 s at most, the e-stop holder walks'
            )
        out.append((seconds, walk))
    return out
