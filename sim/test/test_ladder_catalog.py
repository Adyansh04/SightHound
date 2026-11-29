"""The ladder library's catalogue agrees with the review's checklist and names its parts."""

from __future__ import annotations

import ast
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
BUILD = ast.parse((ROOT / 'assets/ladders/build.py').read_text())
CHECKLIST = tomllib.loads(
    (ROOT / 'ros_ws/src/sighthound_bringup/config/nervros/review/checklist.toml').read_text()
)


def constant(name: str):
    """Return the literal assigned to a module-level name of build.py."""
    for node in BUILD.body:
        targets = node.targets if isinstance(node, ast.Assign) else [getattr(node, 'target', None)]
        if any(isinstance(t, ast.Name) and t.id == name for t in targets):
            return ast.literal_eval(node.value)
    raise AssertionError(f'{name} not found in build.py')


def item_of(name: str) -> str:
    """Return the checklist item of a part name, by build.py's rule (first matching word)."""
    lower = name.lower()
    return next(
        (i for i, words in constant('PART_ITEMS') if any(w in lower for w in words)), 'other'
    )


def test_spread_limiters_of_the_wooden_ladder_are_its_spreaders() -> None:
    assert item_of('East spread limiter · loose fold beneath the rungs') == 'spreaders'
    assert item_of('West spread limiter · outside folded bight') == 'spreaders'
    assert item_of('Lower · mortised rung 01') == 'rungs'


def test_defects_equal_the_checklists_truth_keys() -> None:
    truth_keys = {k for item in CHECKLIST['item'] for k in item.get('truth_keys', [])}
    assert set(constant('DEFECTS')) == truth_keys
