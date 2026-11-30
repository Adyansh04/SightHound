"""Tests for the keep-out zones' map frame (sim/zones.py)."""

from pathlib import Path

import yaml
import zones

WORLDS = Path(__file__).resolve().parents[1] / 'config/worlds'


def test_the_start_is_the_origin_and_its_heading_the_x_axis():
    cfg = {
        'robot_start': {'xy': [8.0, 5.75], 'yaw_deg': 180.0},
        'keepout': [{'name': 'z', 'polygon': [[8.0, 5.75], [7.0, 5.75], [8.0, 6.75]]}],
    }
    assert zones.map_frame_zones(cfg)[0]['polygon'] == [[0.0, 0.0], [1.0, 0.0], [0.0, -1.0]]


def test_the_entrance_zones_keep_the_start_inside_and_the_stairs_out():
    cfg = yaml.safe_load((WORLDS / 'entrance.yaml').read_text())
    keep_in = next(z for z in cfg['keepout'] if z.get('keep_in'))['polygon']

    def inside(x, y):
        hits = False
        for (x1, y1), (x2, y2) in zip(keep_in, keep_in[1:] + keep_in[:1]):
            if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
                hits = not hits
        return hits

    assert inside(*cfg['robot_start']['xy'])
    assert not inside(-4.0, 13.5) and not inside(-14.0, 7.0)
    assert all(inside(*ladder['xyz'][:2]) for ladder in cfg['ladders'])
    assert 'keep_in = true' in zones.to_toml(zones.map_frame_zones(cfg))


def test_a_worlds_profile_is_the_base_plus_its_zones(tmp_path):
    base = tmp_path / 'cfg' / 'nervros.toml'
    base.parent.mkdir()
    base.write_text('persona = "site.md"\nurdf = "../x/b2.urdf"\n')
    (base.parent / 'site.md').write_text('x')
    cfg = yaml.safe_load((WORLDS / 'entrance.yaml').read_text())
    profile = zones.write_profile(cfg, base, tmp_path / 'out')
    assert profile.read_text().startswith('persona') and 'keep_in = true' in profile.read_text()
    assert (profile.parent / 'site.md').is_symlink()
    assert f'"{tmp_path / "x/b2.urdf"}"' in profile.read_text()
