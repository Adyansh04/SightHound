"""Scores NervROS's ladder review of a dataset run against the simulator's truth.

    python3 tests/eval/score.py data/sim/runs/<run>/ladder_dataset \
        ros_ws/src/sighthound_bringup/config/nervros/review/checklist.toml [--allow-partial]

Reads the truth (ladders.json, index_ids.json) and each ladder's review/<index id>/verdict.json,
prints one line per ladder, writes review/score.json and exits 1 when any ladder the truth does
not pass got PASS (a false safe) or when a ladder has no verdict (--allow-partial accepts that).
A truth defect counts as found when the checklist item whose truth_keys name it is DEFECT.
Python because it only reads files the review wrote.
"""

from __future__ import annotations

import json
import sys
import tomllib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'sim'))
from gatekit.ladders import is_lying  # noqa: E402


def item_of(checklist: dict) -> dict[str, str]:
    """Return the checklist item id for each simulator defect key."""
    return {key: item['id'] for item in checklist['item'] for key in item.get('truth_keys', [])}


def expected(ladder: dict, label_informs: bool) -> str:
    """Return the verdict a correct inspection reaches: the world's own, or, when the label only
    informs (rules.toml label = "informs"), FAIL for a defect or a lying ladder and PASS otherwise,
    whatever the label says."""
    if not label_informs:
        return ladder['expected']
    return 'FAIL' if ladder['defects'] or is_lying(ladder) else 'PASS'


def score(dataset: Path, checklist_path: Path) -> dict:
    """Return the per-ladder results and the totals."""
    truth = json.loads((dataset / 'ladders.json').read_text())
    rules = tomllib.loads((checklist_path.parent / 'rules.toml').read_text())
    label_informs = rules.get('label') == 'informs'
    ids = json.loads((dataset / 'index_ids.json').read_text())
    items = item_of(tomllib.loads(checklist_path.read_text()))
    rows, false_safe, found, defects, false_alarms = [], 0, 0, 0, 0
    for ladder in truth:
        index_id = ids.get(ladder['id'], ladder['id'])
        path = dataset / 'review' / index_id / 'verdict.json'
        row = {
            'truth': ladder['id'],
            'object': index_id,
            'expected': expected(ladder, label_informs),
        }
        if not path.exists():
            rows.append(row | {'got': None})
            continue
        verdict = json.loads(path.read_text())
        outcome = verdict['outcome']
        states = {c['item']: c['state'] for c in outcome['criteria']}
        wanted = {items[d] for d in ladder['defects'] if d in items}
        seen = {i for i, s in states.items() if s == 'DEFECT'}
        defects += len(wanted)
        found += len(wanted & seen)
        false_alarms += len(seen - wanted)
        unsafe = outcome['verdict'] == 'PASS' and row['expected'] != 'PASS'
        false_safe += unsafe
        rows.append(
            row
            | {
                'got': outcome['verdict'],
                'false_safe': unsafe,
                'defects_wanted': sorted(wanted),
                'defects_seen': sorted(seen),
                'calls': verdict['calls'],
                'usd': verdict['usd'],
            }
        )
    reviewed = [r for r in rows if r['got']]
    return {
        'rows': rows,
        'reviewed': len(reviewed),
        'unreviewed': len(rows) - len(reviewed),
        'agree': sum(r['got'] == r['expected'] for r in reviewed),
        'false_safe': false_safe,
        'defects_found': found,
        'defects': defects,
        'false_alarms': false_alarms,
        'usd': round(sum(r['usd'] for r in reviewed), 4),
    }


def main() -> int:
    """Print the score and write review/score.json."""
    args = [a for a in sys.argv[1:] if a != '--allow-partial']
    if len(args) != 2:
        print(__doc__)
        return 2
    dataset, checklist = Path(args[0]), Path(args[1])
    result = score(dataset, checklist)
    for r in result['rows']:
        if not r['got']:
            print(f"{r['truth']:4} ({r['object']:4}) {r['expected']:13} not reviewed")
            continue
        mark = 'FALSE SAFE' if r['false_safe'] else ('ok' if r['got'] == r['expected'] else '')
        print(
            f"{r['truth']:4} ({r['object']:4}) {r['expected']:13} -> {r['got']:13} {mark:10} "
            f"defects {r['defects_seen']} of {r['defects_wanted']}, {r['calls']} calls"
        )
    print(
        f"{result['reviewed']} reviewed, {result['agree']} agree, false safe "
        f"{result['false_safe']}, defects found {result['defects_found']} of "
        f"{result['defects']}, false alarms {result['false_alarms']}, ${result['usd']}"
    )
    (dataset / 'review').mkdir(exist_ok=True)
    (dataset / 'review' / 'score.json').write_text(json.dumps(result, indent=1))
    missing = result['unreviewed'] and '--allow-partial' not in sys.argv
    if missing:
        print(f"{result['unreviewed']} ladder(s) without a verdict")
    return 1 if result['false_safe'] or missing else 0


if __name__ == '__main__':
    sys.exit(main())
