"""Phase 0 renders: ring views with depth, and a label sweep.

MODE=ring: ladder_views.py's ring round every ladder, with the depth (uint16 PNG, mm) and the
ladder's mask, for the single- versus multi-view fit. MODE=label: each standing ladder's label
from DISTANCES_M x ANGLES_DEG at the robot's camera height and at the label's height, the colour
crop round the label, its visible pixels and the camera pose; LABEL_MARKER (qr, apriltag, aruco)
replaces every ladder's marker. Writes data/sim/phase0/<mode>[_<marker>]/<world>/.

    sim-run <world> 900 <log> 'sim/phase0_views.py <ring|label> [marker]'
"""

from __future__ import annotations

import json
import math
import os
import sys
from pathlib import Path

import numpy as np
import yaml

from ladder_views import (
    BEARINGS_DEG,
    CAMERA_HEIGHT_M,
    GAPS_M,
    MAX_PITCH_RAD,
    MIN_PIXELS,
    SETTLE_FRAMES,
    TONEMAP_ACES,
    optical_frame,
    views_of,
)

HERE = Path(__file__).resolve().parent
DISTANCES_M = (0.3, 0.4, 0.5, 0.6, 0.8, 1.0, 1.25, 1.5, 2.0)
ANGLES_DEG = (0, 20, 40, 60)


def _rpy(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y),
                              math.sin(y))
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def _T(xyz, R) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, xyz
    return T


#: base_link -> optical frames (b2.urdf): level colour camera, front RealSense (45 deg down), and
#: the lidar emitter (lidar_link + mount_offset 0.09 m) as a forward pinhole pitched 20 deg down.
MOUNTS = {
    'level': _T([0.39079, 0.0, -0.013433], _rpy(-1.5708, 0, -1.5708)),
    'realsense': _T([0.41251, 0.024997, 0.04765], _rpy(-2.3562, 0, -1.5708)),
    'lidar': _T([0.34218, 0.0, 0.17851 + 0.09], _rpy(-1.5708 - math.radians(20), 0, -1.5708)),
}
#: base_link above the ground in the neutral stance (the level camera sits 0.55 m up).
BASE_HEIGHT_M = 0.5635
#: Postures: body pitch (rad, positive nose down) and height offset (m), as the adapter's presets.
POSTURE = {'neutral': (0.0, 0.0), 'look_up': (-0.3, 0.05)}
#: The pinhole the lidar is sampled through: 100 x 70 deg.
LIDAR_CAM = {'name': 'lidar', 'width_px': 1000, 'height_px': 600, 'fx_px': 420.0,
             'near_m': 0.05, 'far_m': 60.0}
#: Phase 0's RealSense D435i 45 deg down at the nose (MOUNTS['realsense']), which the robot's
#: profile does not carry.
REALSENSE_CAM = {'name': 'realsense', 'width_px': 848, 'height_px': 480, 'fx_px': 425.0,
                 'near_m': 0.1, 'far_m': 10.0}


def station_poses(ladder: dict, ground_at) -> list[tuple[dict, np.ndarray]]:
    """Return (meta, base_link in the world) for each ring station, facing the ladder."""
    (x0, y0, z0), (x1, y1, z1) = ladder['box_m']
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    reach = math.hypot(x1 - x0, y1 - y0) / 2
    base = ladder['face_deg'] if ladder['face_deg'] is not None else ladder['yaw_deg']
    out = []
    for gap in GAPS_M:
        for bearing in BEARINGS_DEG:
            a = math.radians(base + bearing)
            d = reach + gap + MOUNTS['level'][0, 3]  # the camera at reach + gap, as the ring
            bx, by = cx + d * math.cos(a), cy + d * math.sin(a)
            yaw = math.atan2(cy - by, cx - bx)
            for posture, (pitch, dz) in POSTURE.items():
                T = _T([bx, by, ground_at(bx, by) + BASE_HEIGHT_M + dz], _rpy(0, pitch, yaw))
                out.append(({'bearing_deg': bearing, 'gap_m': gap, 'posture': posture}, T))
    return out


def label_views(ladder: dict, ground_at) -> list[tuple[dict, np.ndarray]]:
    """Return (meta, optical frame) for each label sweep view of one ladder."""
    p = np.asarray(ladder['label_xyz'], dtype=float)
    out = []
    for d in DISTANCES_M:
        for a in ANGLES_DEG:
            b = math.radians(ladder['label_facing_deg'] + a)
            ex, ey = p[0] + d * math.cos(b), p[1] + d * math.sin(b)
            for height in ('robot', 'level'):
                if height == 'level':
                    eye, target = np.array([ex, ey, p[2]]), p
                else:
                    eye = np.array([ex, ey, ground_at(ex, ey) + CAMERA_HEIGHT_M])
                    pitch = float(np.clip(math.atan2(p[2] - eye[2], d), -MAX_PITCH_RAD,
                                          MAX_PITCH_RAD))
                    target = np.array([p[0], p[1], eye[2] + d * math.tan(pitch)])
                out.append(({'distance_m': d, 'angle_deg': a, 'height': height},
                            optical_frame(eye, target)))
    return out


def main() -> None:
    """Build the world without the robot and render the mode's views."""
    from sim import load_config

    # sim-run passes no extra environment: the mode and marker may come as arguments.
    args = sys.argv[1:]
    mode = args[0] if args else os.getenv('MODE', 'ring')
    marker = args[1] if len(args) > 1 else os.getenv('LABEL_MARKER', '')
    cfg = load_config(str(HERE / 'config' / 'sim.yaml'))
    name = cfg['world']['name']
    out = Path('data/sim/phase0') / (f'{mode}_{marker}' if marker else mode) / name
    out.mkdir(parents=True, exist_ok=True)
    camera = next(c for c in cfg['sensors']['cameras'] if c['name'] == 'front_optical')
    w, h, fx = int(camera['width_px']), int(camera['height_px']), float(camera['fx_px'])
    K = {'width_px': w, 'height_px': h, 'fx_px': fx, 'fy_px': fx, 'cx_px': w / 2, 'cy_px': h / 2}

    from isaacsim import SimulationApp

    app = SimulationApp({'width': w, 'height': h, 'headless': True, 'hide_ui': True,
                         'renderer': 'RayTracedLighting',
                         'extra_args': ['--/exts/isaacsim.core.simulation_manager/default_engine'
                                        '=physx',
                                        '--/exts/isaacsim.physics.newton/auto_switch_on_startup'
                                        '=false']})
    app.set_setting('/rtx/post/dlss/execMode', int(cfg['app']['dlss_exec_mode']))
    try:
        import carb
        import omni.replicator.core as rep
        import omni.usd
        from PIL import Image

        import sensors
        import world

        stage = omni.usd.get_context().get_stage()
        world_cfg = yaml.safe_load((HERE / 'config' / 'worlds' / f'{name}.yaml').read_text())
        if marker:
            for ladder in world_cfg['ladders']:
                if ladder.get('label', 'valid') != 'missing':
                    ladder['marker'] = marker
        truth = world.build(stage, world_cfg, Path(cfg['world']['assets_dir']),
                            cfg['world'].get('seed'))
        (out / 'ladders.json').write_text(world.truth_json(truth))
        ground_at = world._flat
        if world_cfg['ground']['type'] != 'slab':
            import terrain

            heights, cell_m, origin = terrain.generate(world_cfg['ground'])
            ground_at = world._sampler(heights, cell_m, origin)
        settings = carb.settings.get_settings()
        settings.set('/rtx/post/tonemap/op', TONEMAP_ACES)
        settings.set('/rtx/post/tonemap/filmIso', float(world_cfg['light'].get('film_iso', 200.0)))
        path = '/World/LadderView'
        sensors.define_camera(stage, path, np.eye(4), camera)
        product = rep.create.render_product(path, (w, h))
        extra = {}
        if mode == 'sensors':
            for name, ccfg in (('realsense', REALSENSE_CAM), ('lidar', LIDAR_CAM)):
                cpath = f'/World/LadderView_{name}'
                sensors.define_camera(stage, cpath, np.eye(4), ccfg)
                cprod = rep.create.render_product(cpath, (int(ccfg['width_px']),
                                                          int(ccfg['height_px'])))
                anns = {'rgb': rep.AnnotatorRegistry.get_annotator('rgb'),
                        'ids': rep.AnnotatorRegistry.get_annotator(
                            'instance_id_segmentation_fast', init_params={'colorize': False}),
                        'depth': rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')}
                for annotator in anns.values():
                    annotator.attach([cprod])
                extra[name] = (cpath, ccfg, anns)
        annotators = {
            'rgb': rep.AnnotatorRegistry.get_annotator('rgb'),
            'ids': rep.AnnotatorRegistry.get_annotator('instance_id_segmentation_fast',
                                                       init_params={'colorize': False}),
            'depth': rep.AnnotatorRegistry.get_annotator('distance_to_image_plane'),
        }
        for annotator in annotators.values():
            annotator.attach([product])
        for _ in range(200):
            app.update()

        def render(T):
            sensors.move_camera(stage, path, T)
            for _ in range(SETTLE_FRAMES):
                app.update()
            rep.orchestrator.step()
            seg = annotators['ids'].get_data()
            return (np.asarray(annotators['rgb'].get_data()), seg,
                    np.asarray(annotators['depth'].get_data(), dtype=np.float32))

        def pixels(seg, prefix: str, part: str = '') -> np.ndarray:
            ids = np.asarray(seg['data'])
            keys = [int(k) for k, p in seg['info']['idToLabels'].items()
                    if str(p).startswith(prefix) and part in str(p)[len(prefix):]]
            return np.isin(ids, keys) if keys else np.zeros(ids.shape, bool)

        count = 0
        with (out / 'views.jsonl').open('w') as log:
            for ladder in truth:
                folder = out / ladder['id']
                folder.mkdir(exist_ok=True)
                prefix = f'/World/Ladders/{ladder["id"]}/'
                if mode == 'sensors':
                    n = 0
                    for meta, Tb in station_poses(ladder, ground_at):
                        sensors_out = {}
                        cams = [('level', path, camera, annotators)]
                        if meta['posture'] == 'neutral':
                            cams += [(k, *extra[k]) for k in ('realsense', 'lidar')]
                        for name, cpath, ccfg, anns in cams:
                            To = Tb @ MOUNTS[name]
                            sensors.move_camera(stage, cpath, To)
                        for _ in range(SETTLE_FRAMES):
                            app.update()
                        rep.orchestrator.step()
                        for name, cpath, ccfg, anns in cams:
                            To = Tb @ MOUNTS[name]
                            rgba = np.asarray(anns['rgb'].get_data())
                            seg = anns['ids'].get_data()
                            depth = np.asarray(anns['depth'].get_data(), dtype=np.float32)
                            if not isinstance(seg, dict) or rgba.ndim != 3:
                                continue
                            inside = pixels(seg, prefix)
                            stem = f'{n:03d}_{name}'
                            if name != 'lidar':
                                Image.fromarray(rgba[..., :3]).save(folder / f'{stem}.png')
                            Image.fromarray(np.where(inside, 255, 0).astype(np.uint8)).save(
                                folder / f'{stem}_mask.png')
                            mm = np.where(np.isfinite(depth), np.clip(depth * 1000, 0, 65535), 0)
                            Image.fromarray(mm.astype(np.uint16)).save(
                                folder / f'{stem}_depth.png')
                            fxc = float(ccfg['fx_px'])
                            wc, hc = int(ccfg['width_px']), int(ccfg['height_px'])
                            sensors_out[name] = {
                                'stem': f'{ladder["id"]}/{stem}', 'visible_px': int(inside.sum()),
                                'T_world_optical': np.round(To, 5).tolist(),
                                'intrinsics': {'width_px': wc, 'height_px': hc, 'fx_px': fxc,
                                               'fy_px': fxc, 'cx_px': wc / 2, 'cy_px': hc / 2}}
                        log.write(json.dumps({'ladder': ladder['id'], 'station': n, **meta,
                                              'T_world_base': np.round(Tb, 5).tolist(),
                                              'sensors': sensors_out}) + '\n')
                        n += 1
                        count += 1
                    print(f'[phase0] {ladder["id"]}: {n} stations', flush=True)
                    continue
                if mode == 'ring':
                    views = [({'bearing_deg': b, 'distance_m': d}, T)
                             for b, d, T in views_of(ladder, ground_at)]
                elif ladder.get('label_xyz') and ladder['face_deg'] is not None:
                    views = label_views(ladder, ground_at)
                else:
                    views = []
                for n, (meta, T) in enumerate(views):
                    rgba, seg, depth = render(T)
                    if not isinstance(seg, dict) or rgba.ndim != 3:
                        continue
                    stem = f'{n:03d}'
                    record = {'ladder': ladder['id'], **meta,
                              'T_world_optical': np.round(T, 5).tolist(), 'intrinsics': K}
                    if mode == 'ring':
                        inside = pixels(seg, prefix)
                        if int(inside.sum()) < MIN_PIXELS:
                            continue
                        Image.fromarray(rgba[..., :3]).save(folder / f'{stem}.jpg', quality=92)
                        Image.fromarray(np.where(inside, 255, 0).astype(np.uint8)).save(
                            folder / f'{stem}_mask.png')
                        mm = np.where(np.isfinite(depth), np.clip(depth * 1000, 0, 65535), 0)
                        Image.fromarray(mm.astype(np.uint16)).save(folder / f'{stem}_depth.png')
                        record.update({'image': f'{ladder["id"]}/{stem}.jpg',
                                       'mask': f'{ladder["id"]}/{stem}_mask.png',
                                       'depth': f'{ladder["id"]}/{stem}_depth.png',
                                       'visible_px': int(inside.sum())})
                    else:
                        label = pixels(seg, prefix, 'label')
                        p = np.linalg.inv(T) @ np.append(ladder['label_xyz'], 1.0)
                        u, v = fx * p[0] / p[2] + w / 2, fx * p[1] / p[2] + h / 2
                        half = int(np.clip(3 * 0.09 * fx / p[2], 80, 360))
                        x0, y0 = int(max(0, u - half)), int(max(0, v - half))
                        x1, y1 = int(min(w, u + half)), int(min(h, v + half))
                        if x1 - x0 < 32 or y1 - y0 < 32:
                            continue
                        Image.fromarray(rgba[y0:y1, x0:x1, :3]).save(folder / f'{stem}.png')
                        record.update({'image': f'{ladder["id"]}/{stem}.png',
                                       'marker': ladder['marker'], 'label': ladder['label'],
                                       'label_px': int(label.sum()), 'label_uv': [u, v],
                                       'crop': [x0, y0, x1, y1]})
                    log.write(json.dumps(record) + '\n')
                    count += 1
                print(f'[phase0] {ladder["id"]}: {len(views)} views', flush=True)
        print(f'[phase0] {name} {mode} {marker}: {count} views', flush=True)
    finally:
        app.close()


if __name__ == '__main__':
    main()
