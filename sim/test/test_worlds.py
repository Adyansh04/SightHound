"""Every world file parses into ladders with known keys, ladder models and defects."""

from __future__ import annotations

import ast
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
WORLDS = sorted((ROOT / 'sim/config/worlds').glob('*.yaml'))
LADDER_KEYS = {
    'id',
    'type',
    'usd',
    'xyz',
    'rpy',
    'placement',
    'defects',
    'label',
    'marker',
    'expected',
    'jitter',
    'strip',
    'type_plate',
    'plate',
    'label_scale',
    'label_shift_m',
    'align',
    'required',
}
VERDICTS = {'PASS', 'FAIL', 'NEEDS_REVIEW'}


def build_names(variable: str) -> set[str]:
    """Return the keys of build.py's module-level dict `variable`, read without importing bpy."""
    tree = ast.parse((ROOT / 'assets/ladders/build.py').read_text())
    for node in tree.body:
        targets = node.targets if isinstance(node, ast.Assign) else [getattr(node, 'target', None)]
        if any(isinstance(t, ast.Name) and t.id == variable for t in targets):
            return {k.value for k in node.value.keys if isinstance(k, ast.Constant)}
    raise AssertionError(f'{variable} not found in build.py')


def ladders(world: Path) -> list[dict]:
    """Return a world file's ladder entries."""
    return yaml.safe_load(world.read_text()).get('ladders', [])


@pytest.mark.parametrize('world', WORLDS, ids=lambda p: p.stem)
def test_ladder_entries_have_known_keys_and_no_null_values(world: Path) -> None:
    for ladder in ladders(world):
        assert set(ladder) <= LADDER_KEYS, (ladder['id'], set(ladder) - LADDER_KEYS)
        assert None not in ladder.values(), (ladder['id'], 'a null value: an unquoted comma?')


@pytest.mark.parametrize('world', WORLDS, ids=lambda p: p.stem)
def test_ladder_models_defects_and_verdicts_exist(world: Path) -> None:
    models, defects = build_names('LADDERS'), build_names('DEFECTS')
    for ladder in ladders(world):
        if ladder['usd'].startswith('ladders/'):
            assert Path(ladder['usd']).stem in models, ladder['id']
        assert set(ladder['defects']) <= defects, ladder['id']
        assert ladder['expected'] in VERDICTS, ladder['id']


def test_ladder_ids_are_unique_in_a_world() -> None:
    for world in WORLDS:
        ids = [ladder['id'] for ladder in ladders(world)]
        assert len(ids) == len(set(ids)), world.stem
