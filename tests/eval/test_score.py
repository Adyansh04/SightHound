"""The scorer fails a false safe, a fallen ladder passed, and a review that left ladders out."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest
import score

CHECKLIST = '[[item]]\nid = "feet"\ntruth_keys = ["foot_missing"]\n'


def ladder(name: str, defects: list[str], face_deg: float | None, placement: str) -> dict:
    """Return a truth entry."""
    return {
        'id': name,
        'defects': defects,
        'face_deg': face_deg,
        'placement': placement,
        'expected': 'PASS',
    }


def verdict(outcome: str, defect_items: tuple[str, ...] = ()) -> dict:
    """Return a verdict.json."""
    criteria = [{'item': i, 'state': 'DEFECT'} for i in defect_items]
    return {'outcome': {'verdict': outcome, 'criteria': criteria}, 'calls': 1, 'usd': 0.01}


def dataset(tmp_path: Path, truth: list[dict], verdicts: dict[str, dict]) -> Path:
    """Write a dataset, its checklist and rules beside it, and return the dataset folder."""
    root = tmp_path / 'dataset'
    root.mkdir()
    (root / 'ladders.json').write_text(json.dumps(truth))
    (root / 'index_ids.json').write_text('{}')
    (tmp_path / 'checklist.toml').write_text(CHECKLIST)
    (tmp_path / 'rules.toml').write_text('label = "informs"\n')
    for name, content in verdicts.items():
        (root / 'review' / name).mkdir(parents=True)
        (root / 'review' / name / 'verdict.json').write_text(json.dumps(content))
    return root


def test_pass_on_a_fallen_ladder_is_a_false_safe(tmp_path: Path) -> None:
    truth = [ladder('L3', [], None, 'fallen over onto its side')]
    root = dataset(tmp_path, truth, {'L3': verdict('PASS')})
    result = score.score(root, tmp_path / 'checklist.toml')
    assert result['false_safe'] == 1


def test_pass_on_a_sound_standing_ladder_is_correct(tmp_path: Path) -> None:
    truth = [ladder('L1', [], 0.0, 'open')]
    root = dataset(tmp_path, truth, {'L1': verdict('PASS')})
    result = score.score(root, tmp_path / 'checklist.toml')
    assert (result['false_safe'], result['agree'], result['unreviewed']) == (0, 1, 0)


def test_missing_verdict_counts_as_unreviewed(tmp_path: Path) -> None:
    truth = [ladder('L1', [], 0.0, 'open'), ladder('L2', ['foot_missing'], 0.0, 'open')]
    root = dataset(tmp_path, truth, {'L1': verdict('PASS')})
    assert score.score(root, tmp_path / 'checklist.toml')['unreviewed'] == 1


def test_main_exits_1_on_a_missing_verdict_unless_partial_is_allowed(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    root = dataset(tmp_path, [ladder('L1', [], 0.0, 'open')], {})
    args = ['score.py', str(root), str(tmp_path / 'checklist.toml')]
    monkeypatch.setattr(sys, 'argv', args)
    assert score.main() == 1
    monkeypatch.setattr(sys, 'argv', [*args, '--allow-partial'])
    assert score.main() == 0
