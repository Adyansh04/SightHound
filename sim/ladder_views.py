"""Renders every ladder of a world as the B2's front colour camera sees it, for a defect dataset:
from the camera's height above the ground, at eight bearings and two distances round each ladder,
the colour image, the ladder's true mask and the view's pose. Run in the sim image (WORLD names
the world, LADDER_VIEWS the output directory, default data/sim/ladder_views):

    WORLD=site_flat /isaac-sim/python.sh sim/ladder_views.py

Writes <out>/<world>/ladders.json (the ground truth), per kept view <id>/<nn>.jpg and
<id>/<nn>_mask.png (255 on the ladder), and one line of <out>/<world>/views.jsonl: ladder, file,
the optical frame in the world (z forward, x right, y down), intrinsics, bearing, distance, the
ladder's visible pixels, box and median depth. A view showing fewer than ``MIN_PIXELS`` of the
ladder (hidden, out of frame, camera inside something) is dropped. Isaac Sim's API is Python.
"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
#: The B2's front colour camera, m above the ground in its neutral stance.
CAMERA_HEIGHT_M = 0.55
#: How far the camera may pitch, rad: the B2's posture range (0.3 rad) with a little to spare.
MAX_PITCH_RAD = 0.35
#: Bearings round the ladder, deg from its climbing side (from its long axis when lying).
BEARINGS_DEG = (0, 45, -45, 90, -90, 135, -135, 180)
#: Distances beyond the ladder's footprint, m: close (label range) and across a gap.
GAPS_M = (1.0, 2.0)
#: Frames rendered after each move before reading, so the denoiser settles.
SETTLE_FRAMES = 24
#: The least ladder pixels a kept view shows.
MIN_PIXELS = 6000
TONEMAP_ACES = 6


def optical_frame(eye: np.ndarray, target: np.ndarray) -> np.ndarray:
    """Return the 4 x 4 optical frame (z forward, x right, y down) at eye looking at target."""
    forward = target - eye
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, [0.0, 0.0, 1.0])
    right /= np.linalg.norm(right)
    T = np.eye(4)
    T[:3, :3] = np.column_stack([right, np.cross(forward, right), forward])
    T[:3, 3] = eye
    return T


def views_of(ladder: dict, ground_at) -> list[tuple[float, float, np.ndarray]]:
    """Return (bearing deg, distance m, optical frame) for each view of one ladder."""
    (x0, y0, z0), (x1, y1, z1) = ladder["box_m"]
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    reach = math.hypot(x1 - x0, y1 - y0) / 2
    standing = ladder["face_deg"] is not None
    base = ladder["face_deg"] if standing else ladder["yaw_deg"]
    # Aim at the lower half of a standing ladder (feet, steps, spreaders) or at a lying one.
    aim_z = z0 + (0.45 * (z1 - z0) if standing else 0.5 * (z1 - z0))
    out = []
    for gap in GAPS_M:
        distance = reach + gap
        for bearing in BEARINGS_DEG:
            a = math.radians(base + bearing)
            ex, ey = cx + distance * math.cos(a), cy + distance * math.sin(a)
            eye = np.array([ex, ey, ground_at(ex, ey) + CAMERA_HEIGHT_M])
            pitch = float(
                np.clip(
                    math.atan2(aim_z - eye[2], distance), -MAX_PITCH_RAD, MAX_PITCH_RAD
                )
            )
            target = np.array([cx, cy, eye[2] + distance * math.tan(pitch)])
            out.append((bearing, round(distance, 2), optical_frame(eye, target)))
    return out


def main() -> None:
    """Build the world without the robot and render each ladder's views."""
    from sim import load_config

    cfg = load_config(str(HERE / "config" / "sim.yaml"))
    out = (
        Path(os.getenv("LADDER_VIEWS", "data/sim/ladder_views")) / cfg["world"]["name"]
    )
    out.mkdir(parents=True, exist_ok=True)
    camera = next(c for c in cfg["sensors"]["cameras"] if c["name"] == "front_optical")
    width_px, height_px, fx_px = (
        int(camera["width_px"]),
        int(camera["height_px"]),
        float(camera["fx_px"]),
    )

    from isaacsim import SimulationApp

    app = SimulationApp(
        {
            "width": width_px,
            "height": height_px,
            "headless": True,
            "hide_ui": True,
            "renderer": "RayTracedLighting",
            "extra_args": [
                "--/exts/isaacsim.core.simulation_manager/default_engine" "=physx",
                "--/exts/isaacsim.physics.newton/auto_switch_on_startup" "=false",
            ],
        }
    )
    app.set_setting("/rtx/post/dlss/execMode", int(cfg["app"]["dlss_exec_mode"]))
    try:
        import carb
        import omni.replicator.core as rep
        import omni.usd
        from PIL import Image

        import sensors
        import world

        stage = omni.usd.get_context().get_stage()
        world_cfg = yaml.safe_load(
            (HERE / "config" / "worlds" / f'{cfg["world"]["name"]}.yaml').read_text()
        )
        truth = world.build(
            stage, world_cfg, Path(cfg["world"]["assets_dir"]), cfg["world"].get("seed")
        )
        (out / "ladders.json").write_text(world.truth_json(truth))
        ground_at = world._flat
        if world_cfg["ground"]["type"] != "slab":
            import terrain

            heights, cell_m, origin = terrain.generate(world_cfg["ground"])
            ground_at = world._sampler(heights, cell_m, origin)
        settings = carb.settings.get_settings()
        settings.set("/rtx/post/tonemap/op", TONEMAP_ACES)
        settings.set(
            "/rtx/post/tonemap/filmIso",
            float(world_cfg["light"].get("film_iso", 200.0)),
        )
        path = "/World/LadderView"
        sensors.define_camera(stage, path, np.eye(4), camera)
        product = rep.create.render_product(path, (width_px, height_px))
        annotators = {
            "rgb": rep.AnnotatorRegistry.get_annotator("rgb"),
            "ids": rep.AnnotatorRegistry.get_annotator(
                "instance_id_segmentation_fast", init_params={"colorize": False}
            ),
            "depth": rep.AnnotatorRegistry.get_annotator("distance_to_image_plane"),
        }
        for annotator in annotators.values():
            annotator.attach([product])
        # Textures and materials stream in, and RTX real time settles, over the first frames.
        for _ in range(200):
            app.update()
        intrinsics = {
            "width_px": width_px,
            "height_px": height_px,
            "fx_px": fx_px,
            "fy_px": fx_px,
            "cx_px": width_px / 2,
            "cy_px": height_px / 2,
        }
        kept = 0
        with (out / "views.jsonl").open("w") as log:
            for ladder in truth:
                folder = out / ladder["id"]
                folder.mkdir(exist_ok=True)
                n = 0
                for bearing, distance, T in views_of(ladder, ground_at):
                    sensors.move_camera(stage, path, T)
                    for _ in range(SETTLE_FRAMES):
                        app.update()
                    rep.orchestrator.step()
                    rgba = np.asarray(annotators["rgb"].get_data())
                    seg = annotators["ids"].get_data()
                    depth = np.asarray(annotators["depth"].get_data(), dtype=np.float32)
                    if not isinstance(seg, dict) or rgba.ndim != 3:
                        continue
                    ids = np.asarray(seg["data"])
                    keys = [
                        int(k)
                        for k, p in seg["info"]["idToLabels"].items()
                        if str(p).startswith(f'/World/Ladders/{ladder["id"]}/')
                    ]
                    inside = np.isin(ids, keys) if keys else np.zeros(ids.shape, bool)
                    if int(inside.sum()) < MIN_PIXELS:
                        continue
                    vs, us = np.nonzero(inside)
                    stem = f"{n:02d}"
                    Image.fromarray(rgba[..., :3]).save(
                        folder / f"{stem}.jpg", quality=92
                    )
                    Image.fromarray(np.where(inside, 255, 0).astype(np.uint8)).save(
                        folder / f"{stem}_mask.png"
                    )
                    log.write(
                        json.dumps(
                            {
                                "ladder": ladder["id"],
                                "image": f'{ladder["id"]}/{stem}.jpg',
                                "mask": f'{ladder["id"]}/{stem}_mask.png',
                                "bearing_deg": bearing,
                                "distance_m": distance,
                                "T_world_optical": np.round(T, 4).tolist(),
                                "intrinsics": intrinsics,
                                "visible_px": int(inside.sum()),
                                "box_px": [
                                    int(us.min()),
                                    int(vs.min()),
                                    int(us.max()),
                                    int(vs.max()),
                                ],
                                "median_depth_m": round(
                                    float(np.median(depth[inside])), 2
                                ),
                            }
                        )
                        + "\n"
                    )
                    n += 1
                kept += n
                print(f'[ladder_views] {ladder["id"]}: {n} views', flush=True)
        print(
            f'[ladder_views] {cfg["world"]["name"]}: {kept} views of {len(truth)} ladders',
            flush=True,
        )
    finally:
        app.close()


if __name__ == "__main__":
    main()
