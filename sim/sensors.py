"""The B2's cameras and lidar: RTX sensors on the URDF's sensor frames, publishing as the real
drivers do.

Cameras (the sensor profile's ``cameras``) publish ``<namespace>/color/image_raw`` and
``color/camera_info`` as realsense2_camera names them, and the depth cameras also
``aligned_depth_to_color/image_raw`` and its camera info. Depth goes out as realsense2_camera
sends it, 16UC1 in millimetres, with a stereo camera's error (DepthPublisher, from Python); the
rest publishes from C++ through Isaac's OmniGraph helpers. The lidar publishes a PointCloud2 on
the driver's topic and frame, its beams laid out as the profile's model.
"""

from __future__ import annotations

import json
import logging
import time
from pathlib import Path

import numpy as np
import omni.graph.core as og
import usdrt.Sdf
from pxr import Gf, Sdf, Usd, UsdGeom, Vt

log = logging.getLogger('sim.sensors')

# Every sensor publisher's QoS: reliable serves best-effort sensor subscribers and RViz alike;
# only the latest frames matter.
SENSOR_QOS = json.dumps(
    {
        'history': 'keepLast',
        'depth': 10,
        'reliability': 'reliable',
        'durability': 'volatile',
        'deadline': 0.0,
        'lifespan': 0.0,
        'liveliness': 'systemDefault',
        'leaseDuration': 0.0,
    }
)
CAMERA_HELPER = 'isaacsim.ros2.bridge.ROS2CameraHelper'
CAMERA_INFO_HELPER = 'isaacsim.ros2.bridge.ROS2CameraInfoHelper'
LIDAR_HELPER = 'isaacsim.ros2.bridge.ROS2RtxLidarHelper'
#: The RTX lidar profile each sim.yaml lidar model uses. Isaac Sim 6.2 ships no RoboSense or
#: Livox model: the Helios 5515 (32 beams, 360 x 70 deg) stands in as Hesai's XT32 (32 beams,
#: 360 x 31 deg) until a custom emitter pattern exists.
LIDAR_CONFIGS = {'rs_helios_5515': 'HESAI_XT32_SD10', 'hesai_xt32': 'HESAI_XT32_SD10'}


def frame_skip(render_hz: float, rate_hz: float) -> int:
    """Return the rendered frames to skip between published ones for the rate nearest rate_hz."""
    return min(range(int(render_hz)), key=lambda k: abs(render_hz / (k + 1) - rate_hz))


def place(stage: Usd.Stage, path: str, T: np.ndarray, type_name: str = 'Xform') -> Usd.Prim:
    """Define a prim at a path with a 4 x 4 transform in its parent."""
    prim = stage.DefinePrim(Sdf.Path(path), type_name)
    xformable = UsdGeom.Xformable(prim)
    xformable.ClearXformOpOrder()
    # USD's matrices act on row vectors.
    xformable.AddTransformOp().Set(Gf.Matrix4d(*np.asarray(T, dtype=float).T.flatten()))
    return prim


#: USD cameras look along -z with y up: half a turn about x from the optical frame.
USD_FROM_OPTICAL = np.diag([1.0, -1.0, -1.0, 1.0])


def define_camera(stage: Usd.Stage, path: str, T_optical: np.ndarray, cfg: dict) -> None:
    """Define a pinhole camera from its optical frame (z forward, x right, y down)."""
    width_px, height_px = int(cfg['width_px']), int(cfg['height_px'])
    camera = UsdGeom.Camera(place(stage, path, T_optical @ USD_FROM_OPTICAL, 'Camera'))
    aperture_mm = 20.955
    camera.CreateHorizontalApertureAttr(aperture_mm)
    camera.CreateVerticalApertureAttr(aperture_mm * height_px / width_px)
    camera.CreateFocalLengthAttr(aperture_mm * float(cfg['fx_px']) / width_px)
    camera.CreateClippingRangeAttr(Gf.Vec2f(float(cfg['near_m']), float(cfg['far_m'])))
    camera.CreateProjectionAttr('perspective')


def move_camera(stage: Usd.Stage, path: str, T_optical: np.ndarray) -> None:
    """Move a camera made by define_camera to a new optical frame in its parent."""
    op = UsdGeom.Xformable(stage.GetPrimAtPath(path)).GetOrderedXformOps()[0]
    op.Set(Gf.Matrix4d(*np.asarray(T_optical @ USD_FROM_OPTICAL, dtype=float).T.flatten()))


def _graph(graph: str, nodes: list[tuple[str, str]], connect: list, values: list) -> str:
    keys = og.Controller.Keys
    og.Controller.edit(
        {
            'graph_path': graph,
            'evaluator_name': 'push',
            'pipeline_stage': og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND,
        },
        {
            keys.CREATE_NODES: [
                ('OnTick', 'omni.graph.action.OnTick'),
                ('RenderProduct', 'isaacsim.core.nodes.IsaacCreateRenderProduct'),
                *nodes,
            ],
            keys.CONNECT: [('OnTick.outputs:tick', 'RenderProduct.inputs:execIn'), *connect],
            keys.SET_VALUES: values,
        },
    )
    og.Controller.evaluate_sync(graph)
    return og.Controller.attribute(f'{graph}/RenderProduct.outputs:renderProductPath').get()


def optical_frame(cfg: dict) -> str:
    """Return the frame a camera's images are stamped in: its driver's when the profile names it
    (``optical.frame``), else ``<name>_color_optical_frame``."""
    return cfg.get('optical', {}).get('frame', f'{cfg["name"]}_color_optical_frame')


def add_camera(
    stage: Usd.Stage, path: str, T_optical: np.ndarray, cfg: dict, render_hz: float
) -> str:
    """Add one camera, its colour publishers and, when ``cfg['depth']``, the aligned depth's
    camera info; return its render product, which DepthPublisher reads depth from.

    Args:
        stage: The stage.
        path: The camera's prim path, under the body that carries it.
        T_optical: Its optical frame in that body.
        cfg: One entry of sim.yaml's ``sensors.cameras``.
        render_hz: Frames rendered a second.
    """
    define_camera(stage, path, T_optical, cfg)
    frame_id = optical_frame(cfg)
    helpers = {
        'Rgb': (CAMERA_HELPER, 'color/image_raw', 'rgb'),
        'RgbInfo': (CAMERA_INFO_HELPER, 'color/camera_info', None),
    }
    if cfg['depth']:
        helpers['DepthInfo'] = (CAMERA_INFO_HELPER, 'aligned_depth_to_color/camera_info', None)
    skip = frame_skip(render_hz, float(cfg['rate_hz']))
    values = [
        ('RenderProduct.inputs:cameraPrim', [usdrt.Sdf.Path(path)]),
        ('RenderProduct.inputs:width', int(cfg['width_px'])),
        ('RenderProduct.inputs:height', int(cfg['height_px'])),
    ]
    for node, (_, topic, kind) in helpers.items():
        values += [
            (f'{node}.inputs:nodeNamespace', cfg['namespace'].lstrip('/')),
            (f'{node}.inputs:frameId', frame_id),
            (f'{node}.inputs:topicName', topic),
            (f'{node}.inputs:frameSkipCount', skip),
            (f'{node}.inputs:qosProfile', SENSOR_QOS),
        ]
        if kind is not None:
            values.append((f'{node}.inputs:type', kind))
    connect = [
        (f'RenderProduct.outputs:{out}', f'{node}.inputs:{inp}')
        for node in helpers
        for out, inp in (('execOut', 'execIn'), ('renderProductPath', 'renderProductPath'))
    ]
    render_product = _graph(
        f'/Graphs/{cfg["name"]}', [(n, t) for n, (t, _, _) in helpers.items()], connect, values
    )
    log.info(
        'Camera %s: %s x %s px at %.1f Hz on %s',
        cfg['name'],
        cfg['width_px'],
        cfg['height_px'],
        render_hz / (skip + 1),
        cfg['namespace'],
    )
    return render_product


class DepthPublisher:
    """Publishes a depth camera as realsense2_camera does: 16UC1 millimetres, aligned to colour,
    with a stereo camera's error (noise.stereo_depth_mm).

    Args:
        node: The simulator's node.
        render_product: The camera's render product path.
        cfg: Its entry of the sensor profile's cameras.
        noise: Its depth_noise: the profile's, with the camera's own keys over it.
        seed: Seeds the error.
    """

    def __init__(self, node, render_product: str, cfg: dict, noise: dict, seed: int) -> None:
        import omni.replicator.core as rep
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import Image

        self.annotator = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
        self.annotator.attach([render_product])
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = node.create_publisher(
            Image, f'{cfg["namespace"]}/aligned_depth_to_color/image_raw', qos
        )
        self.msg = Image()
        self.msg.header.frame_id = optical_frame(cfg)
        self.msg.encoding = '16UC1'
        self.period_s = 1.0 / float(cfg['rate_hz'])
        self.next_s = 0.0
        self.fx_px = float(cfg['fx_px'])
        self.noise = noise
        self.rng = np.random.default_rng(seed)

    def tick(self, t_s: float) -> None:
        """Publish a frame if one is due at simulation time t_s (seconds)."""
        if t_s < self.next_s:
            return
        z = np.asarray(self.annotator.get_data(), dtype=np.float32)
        if z.ndim != 2 or z.size == 0:
            return
        from noise import stereo_depth_mm
        from rclpy.time import Time

        self.next_s = t_s + self.period_s
        mm = stereo_depth_mm(z, self.fx_px, self.noise, self.rng)
        msg = self.msg
        msg.header.stamp = Time(seconds=t_s).to_msg()
        msg.height, msg.width = mm.shape
        msg.step = mm.shape[1] * 2
        msg.data = mm.tobytes()
        self.pub.publish(msg)


class FrameSaver:
    """Saves a camera's colour frames as JPEG files on simulation time, so a video of the run does
    not depend on a ROS subscriber keeping up: ``<out>/<simulation ms>.jpg`` every ``1 / rate_hz``
    of simulation time, and per frame written a line of ``frames.txt`` (file, simulation time and
    wall time, s). A background thread writes them; a frame is dropped while too many wait.

    Args:
        render_product: The camera's render product path.
        out: The directory frames go to.
        rate_hz: Frames saved per second of simulation time.
    """

    #: Frames waiting to be written before new ones are dropped.
    MAX_PENDING = 16

    def __init__(self, render_product: str, out: Path, rate_hz: float) -> None:
        from concurrent.futures import ThreadPoolExecutor

        import omni.replicator.core as rep

        self.rgb = rep.AnnotatorRegistry.get_annotator('rgb')
        self.rgb.attach([render_product])
        out.mkdir(parents=True, exist_ok=True)
        self.out, self.period_s, self.next_s = out, 1.0 / rate_hz, 0.0
        # One writer: frames.txt stays in order without a lock.
        self.writer = ThreadPoolExecutor(max_workers=1, thread_name_prefix='frames')
        self.index = (out / 'frames.txt').open('a')
        self.pending: list = []
        #: Frames dropped because the writer fell behind.
        self.dropped = 0

    def tick(self, sim_s: float) -> None:
        """Queue the frame just rendered when its time has come."""
        if sim_s < self.next_s:
            return
        self.next_s = max(self.next_s + self.period_s, sim_s)
        self.pending = [f for f in self.pending if not f.done()]
        if len(self.pending) >= self.MAX_PENDING:
            self.dropped += 1
            if self.dropped % 50 == 1:
                log.warning('Frame saver behind: %d frames dropped', self.dropped)
            return
        rgba = np.asarray(self.rgb.get_data())
        if rgba.ndim != 3:
            return
        self.pending.append(
            self.writer.submit(self._write, sim_s, time.time(), np.ascontiguousarray(rgba[..., :3]))
        )

    def _write(self, sim_s: float, wall_s: float, rgb: np.ndarray) -> None:
        from PIL import Image

        name = f'{round(sim_s * 1000):09d}.jpg'
        Image.fromarray(rgb).save(self.out / name, quality=90)
        self.index.write(f'{name} {sim_s:.4f} {wall_s:.4f}\n')
        self.index.flush()

    def close(self) -> None:
        """Write what is queued and close the index."""
        self.writer.shutdown(wait=True)
        self.index.close()


class MaskRecorder:
    """Saves a camera's colour frames with every ladder's true mask, to score segmentation offline
    (sim.yaml ``app.ground_truth_masks``; GT_MASKS names the directory and turns it on).

    Per frame: ``<camera>/<n>.png`` (the colour image as published), ``<camera>/<n>_ids.png``
    (pixel value k: the k-th ladder of ``ladders.json``, ``ROBOT_VALUE`` the robot's own body, 0
    anything else) and a line of ``frames.jsonl``
    (camera, simulation time, the optical frame in the world, and per visible ladder its pixels,
    box and median distance). A frame is taken at most every ``period_s`` of simulation time, and
    only once the camera moved or turned enough since its last one, so a long stop or a slow turn
    does not fill the disk with one view. Files are written by a background thread.

    Args:
        render_product: The camera's render product path.
        name: The camera's name in the sensor profile.
        T_body: Its optical frame in the trunk.
        trunk_pose: Returns the trunk's pose in the world (4 x 4, m), or None before the first
            physics step.
        ladders: Ladder ids, in the order of their mask values (1 first).
        robot_prim: The robot's prim path; its body is marked so a mask on it can be told apart.
        out: The directory frames go to.
        cfg: sim.yaml's ``app.ground_truth_masks``.
        writer: The thread that writes the files.
    """

    #: The true-mask value of the robot's own body (the cameras see its legs).
    ROBOT_VALUE = 255

    def __init__(
        self,
        render_product: str,
        name: str,
        T_body: np.ndarray,
        trunk_pose,
        ladders: list[str],
        robot_prim: str,
        out: Path,
        cfg: dict,
        writer,
    ) -> None:
        import omni.replicator.core as rep

        self.annotators = {
            'rgb': rep.AnnotatorRegistry.get_annotator('rgb'),
            'ids': rep.AnnotatorRegistry.get_annotator(
                'instance_id_segmentation_fast', init_params={'colorize': False}
            ),
            'depth': rep.AnnotatorRegistry.get_annotator('distance_to_image_plane'),
        }
        for annotator in self.annotators.values():
            annotator.attach([render_product])
        self.name, self.T_body, self.trunk_pose = name, T_body, trunk_pose
        self.ladders, self.robot_prim = ladders, robot_prim
        self.out, self.cfg, self.writer = out, cfg, writer
        (out / name).mkdir(parents=True, exist_ok=True)
        self.next_s, self.count = 0.0, 0
        #: The optical frame in the world when the last frame was taken.
        self.last: np.ndarray | None = None

    def tick(self, t_s: float) -> None:
        """Take a frame if one is due at simulation time t_s (seconds) and the camera moved."""
        trunk = self.trunk_pose()
        if t_s < self.next_s or trunk is None:
            return
        self.next_s = t_s + float(self.cfg['period_s'])
        T = trunk @ self.T_body
        if self.last is not None:
            step_m = float(np.linalg.norm(T[:3, 3] - self.last[:3, 3]))
            turn_deg = float(np.degrees(np.arccos(np.clip(T[:3, 2] @ self.last[:3, 2], -1, 1))))
            if step_m < float(self.cfg['min_move_m']) and turn_deg < float(
                self.cfg['min_turn_deg']
            ):
                return
        rgba = np.asarray(self.annotators['rgb'].get_data())
        seg = self.annotators['ids'].get_data()
        depth = np.asarray(self.annotators['depth'].get_data(), dtype=np.float32)
        if not isinstance(seg, dict) or rgba.ndim != 3 or rgba.shape[:2] != depth.shape:
            return
        ids = np.asarray(seg['data'])
        if ids.shape != depth.shape:
            return
        mask = np.zeros(ids.shape, dtype=np.uint8)
        paths = seg['info']['idToLabels']
        robot = [
            int(key) for key, path in paths.items() if str(path).startswith(f'{self.robot_prim}/')
        ]
        if robot:
            mask[np.isin(ids, robot)] = self.ROBOT_VALUE
        visible = {}
        for k, ladder in enumerate(self.ladders, start=1):
            keys = [
                int(key)
                for key, path in paths.items()
                if str(path).startswith(f'/World/Ladders/{ladder}/')
            ]
            inside = np.isin(ids, keys) if keys else None
            if inside is None or not inside.any():
                continue
            mask[inside] = k
            vs, us = np.nonzero(inside)
            visible[ladder] = {
                'px': int(inside.sum()),
                'box': [int(us.min()), int(vs.min()), int(us.max()), int(vs.max())],
                'distance_m': round(float(np.median(depth[inside])), 2),
            }
        self.last = T
        stem = f'{self.name}/{self.count:05d}'
        self.count += 1
        line = json.dumps(
            {
                'camera': self.name,
                'frame': stem,
                't_s': round(t_s, 3),
                'T_world_optical': np.round(T, 4).tolist(),
                'ladders': visible,
            }
        )
        self.writer.submit(_write_frame, self.out, stem, rgba[..., :3].copy(), mask, line)


def _write_frame(out: Path, stem: str, rgb: np.ndarray, mask: np.ndarray, line: str) -> None:
    from PIL import Image as PilImage

    PilImage.fromarray(rgb).save(out / f'{stem}.png')
    PilImage.fromarray(mask).save(out / f'{stem}_ids.png')
    with (out / 'frames.jsonl').open('a') as f:
        f.write(line + '\n')


def add_lidar(stage: Usd.Stage, path: str, T: np.ndarray, cfg: dict, assets: Path) -> None:
    """Add the RTX lidar at a frame of a body, publishing a PointCloud2 as the real driver does.

    Args:
        stage: The stage.
        path: The lidar's prim path, under the body that carries it.
        T: Its frame in that body (x forward, z up).
        cfg: sim.yaml's ``sensors.lidar``.
        assets: The assets directory its local profile (``cfg['usd']``) is relative to.
    """
    from isaacsim.sensors.experimental.rtx import Lidar

    parent = Sdf.Path(path).GetParentPath().AppendChild(Sdf.Path(path).name + '_mount')
    place(stage, str(parent), T)
    lidar_path = str(parent.AppendChild('lidar'))
    local = assets / cfg['usd'] if cfg.get('usd') else None
    source = (
        {'usd_path': str(local)}
        if local is not None and local.is_file()
        else {'config': LIDAR_CONFIGS[cfg['model']]}
    )
    try:
        lidar = Lidar.create(
            path=lidar_path, tick_rate=float(cfg['rate_hz']), accumulate_outputs=True, **source
        )
    except Exception as error:  # noqa: BLE001 - a missing profile falls back to a known one
        # Ouster OS1, 32 beams: the 6.2 sensor skill's own example, so known to exist.
        log.warning(
            'Lidar profile %s failed (%s): using Ouster OS1 32 beams',
            LIDAR_CONFIGS[cfg['model']],
            error,
        )
        stage.RemovePrim(lidar_path)
        lidar = Lidar.create(
            path=lidar_path,
            config='OS1',
            variant='OS1_REV6_32ch20hz512res',
            tick_rate=float(cfg['rate_hz']),
            accumulate_outputs=True,
        )
    if cfg.get('elevation_deg'):
        # The model's beams, top first: its measured table, or spread evenly between two values.
        attr = stage.GetPrimAtPath(lidar.paths[0]).GetAttribute(
            'omni:sensor:Core:emitterState:s001:elevationDeg'
        )
        beams, angles = len(attr.Get()), list(cfg['elevation_deg'])
        if len(angles) == 2:
            angles = list(np.linspace(angles[0], angles[1], beams))
        elif len(angles) != beams:
            raise ValueError(
                f'elevation_deg lists {len(angles)} beams; the RTX profile has {beams}'
            )
        attr.Set(Vt.FloatArray([float(v) for v in angles]))
    # The asset may nest its OmniLidar prim below the reference root: the render product needs it.
    values = [
        ('RenderProduct.inputs:cameraPrim', [usdrt.Sdf.Path(lidar.paths[0])]),
        ('Lidar.inputs:topicName', cfg['topic'].lstrip('/')),
        ('Lidar.inputs:frameId', cfg['frame_id']),
        ('Lidar.inputs:type', 'point_cloud'),
        ('Lidar.inputs:fullScan', True),
        ('Lidar.inputs:qosProfile', SENSOR_QOS),
        # Per-point time, as a spinning lidar's driver sends it: FAST-LIO deskews each point by its
        # time (sighthound_localization's lidar_front_end reads it). Isaac 6.2's point cloud
        # carries intensity and timestamp of the metadata; beam ids it leaves out.
        ('Lidar.inputs:selectedMetadata', ['intensity', 'timestamp']),
    ]
    connect = [
        ('RenderProduct.outputs:execOut', 'Lidar.inputs:execIn'),
        ('RenderProduct.outputs:renderProductPath', 'Lidar.inputs:renderProductPath'),
    ]
    _graph('/Graphs/lidar', [('Lidar', LIDAR_HELPER)], connect, values)
    log.info(
        'Lidar %s (RTX %s, %s) on %s',
        cfg['model'],
        LIDAR_CONFIGS[cfg['model']],
        'local' if 'usd_path' in source else 'asset server',
        cfg['topic'],
    )
