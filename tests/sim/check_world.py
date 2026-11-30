"""Builds worlds into a stage in memory and lists placement mistakes: ladders reaching into
structures, props or the ground, or leaning on nothing (world.check_placement). Needs USD's
Python bindings and PyYAML, for example Blender's Python with the system's site packages:

    blender -b --python-use-system-env -P tests/sim/check_world.py -- site_flat site_rough

Exits 1 when a world has a mistake. Sim-only tooling, so Python.
"""

from __future__ import annotations

import sys
from pathlib import Path

import yaml
from pxr import Usd

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'sim'))
import world  # noqa: E402


def main() -> None:
    names = sys.argv[sys.argv.index('--') + 1 :] if '--' in sys.argv else sys.argv[1:]
    found = 0
    for name in names or ['site_flat', 'site_rough']:
        cfg = yaml.safe_load((ROOT / 'sim/config/worlds' / f'{name}.yaml').read_text())
        stage = Usd.Stage.CreateInMemory()
        world.build(stage, cfg, ROOT / 'data/assets', None)
        problems = world.check_placement(stage, cfg)
        print(f'{name}: {len(problems)} placement problems')
        for problem in problems:
            print(f'  {problem}')
        found += len(problems)
    sys.exit(1 if found else 0)


if __name__ == '__main__':
    main()
