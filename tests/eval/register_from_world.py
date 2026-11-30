"""Writes the review's register (review/register.toml) for a simulated site: every ladder whose
label
carries a code, under the key the evidence recorder reads it as, with its type, dates and model
(the ladder's type, when the model library data/assets/ladders/models has it).

    python3 tests/eval/register_from_world.py <ladders.json|world.yaml>... <register.toml>

Each input is the simulator's truth (a ladder_dataset's ladders.json) or a world file
(sim/config/worlds/<world>.yaml); the worlds' tag ids are unique, so one register may hold several
worlds. Each key is what
OpenCV reads from the label texture the world uses (data/assets/labels/<id>_<marker>_<state>.png,
assets/markers/make.py's decode), so it matches what the robot reads even after the world list
behind the tag ids has changed; a QR code's key is its payload. The label's month ("06/2027")
becomes the last day of that month. Run where OpenCV and Pillow import, as in the stack
container. Sim-only tooling, so Python.
"""

from __future__ import annotations

import calendar
import json
import sys
from pathlib import Path

import yaml
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
LABELS = ROOT / 'data/assets/labels'
MODELS = ROOT / 'data/assets/ladders/models'
sys.path.insert(0, str(ROOT / 'assets/markers'))
import make  # noqa: E402

#: The world's ladder types to the checklist's type ids.
TYPES = {
    'step': 'stehleiter',
    'multi': 'mehrzweckleiter',
    'extension': 'schiebeleiter',
    'single': 'anlegeleiter',
    'lean': 'anlegeleiter',
    'platform': 'podestleiter',
}


def due(month_year: str) -> str:
    """Return the last day of "MM/YYYY" as YYYY-MM-DD."""
    month, year = (int(x) for x in month_year.split('/'))
    return f'{year:04d}-{month:02d}-{calendar.monthrange(year, month)[1]:02d}'


def checklist_type(kind: str) -> str:
    """Return the checklist's type id for a world type such as step_fiberglass_6_folded."""
    return next((t for prefix, t in TYPES.items() if kind.startswith(prefix)), 'unknown')


def ladders(path: Path) -> list[dict]:
    """Return the ladders of a run's ladders.json or of a world file."""
    if path.suffix in ('.yaml', '.yml'):
        return yaml.safe_load(path.read_text())['ladders']
    return json.loads(path.read_text())


def main() -> None:
    truth = [lad for arg in sys.argv[1:-1] for lad in ladders(Path(arg))]
    lines = [
        "# The site register NervROS's review looks dates up in ([review] register), written by",
        "# tests/eval/register_from_world.py from the simulator's truth: one entry per",
        '# ladder whose label carries a code, keyed as the evidence recorder reads it.',
        '',
    ]
    for lad in truth:
        marker, state = lad.get('marker', 'none'), lad.get('label', 'missing')
        if marker == 'none' or state not in make.DATES:
            continue
        date = make.DATES[state]
        texture = LABELS / f"{lad['id']}_{marker}_{state}.png"
        read = make.decode(Image.open(texture).convert('RGB'), marker) if texture.exists() else None
        if read is None:
            print(f"{lad['id']}: no code read from {texture.name}; left out")
            continue
        code = f'{marker}:{read}'
        lines += [
            '[[entry]]',
            f'code = {json.dumps(code)}',
            f"id = \"{lad['id']}\"",
            f"type = \"{checklist_type(lad['type'])}\"",
            f'next_inspection = "{due(date)}"',
        ]
        # The model the 3D view draws once the code is read: the ladder's own type in the library.
        if (MODELS / f"{lad['type']}.json").exists():
            lines.append(f"model = \"{lad['type']}\"")
        lines.append('')
    Path(sys.argv[-1]).write_text('\n'.join(lines))
    print(f"{sum(line == '[[entry]]' for line in lines)} entries -> {sys.argv[-1]}")


if __name__ == '__main__':
    main()
