"""The construction-site worlds: ground, structures, props, ladders and light from a YAML file.

A world file (config/worlds/<name>.yaml) lists:
- ``ground``: a concrete ``slab`` or generated ``terrain`` (terrain.py), with its material;
- ``boxes`` (walls, columns, slabs, big bags, timber) as UV-mapped meshes, and ``tubes``
  (scaffolding), each a static collider with a PBR material;
- ``props``: third-party USD models (assets/manifest.yaml), placed and made static colliders
  (``approximation: keep`` leaves the colliders a model brings, as a building's; ``light_scale``
  multiplies the intensity of the lights it brings, the dome apart; ``static`` makes its rigid
  bodies kinematic; ``mounted`` exempts it from the floating check); a prop or ladder whose file is
  missing
  stops the build unless it has ``required: false``;
- ``ladders``: the ladder USDs the Blender factory builds (assets/ladders), each with its true
  condition, published as ground truth on ``/sim/ladders``;
- ``light``: an HDRI dome and a sun.
Optional: ``robot_start`` (xy, yaw_deg) and ``cameras`` (names of the sensor profile's cameras and
sim_cameras), read by sim.py; ``keepout`` (zones in the world frame), read by
zones.py.
Materials are UsdPreviewSurface over CC0 texture sets (``materials``). Lengths in metres, angles
in degrees in the YAML. Sim-only, so Python.
"""

from __future__ import annotations

import json
import logging
import math
import struct
from pathlib import Path

import numpy as np
from footprint import footprint
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt

log = logging.getLogger('sim.world')

#: Texture maps of a material, by the shader input they feed and their colour space.
MAPS = {
    'diffuse': ('diffuseColor', 'sRGB'),
    'roughness': ('roughness', 'raw'),
    'normal': ('normal', 'raw'),
    'metallic': ('metallic', 'raw'),
}


def _fix_textures(root: Usd.Prim, usd: Path) -> None:
    """Point texture paths that do not resolve at the file of that name (or stem) in the asset's
    textures folder: Poly Haven's USDs carry some paths from their build machine."""
    files = {f.stem: f for f in (usd.parent / 'textures').glob('*')}
    for prim in Usd.PrimRange(root):
        for attr in prim.GetAttributes():
            if attr.GetTypeName() != Sdf.ValueTypeNames.Asset:
                continue
            value = attr.Get()
            if not value or not value.path or value.resolvedPath:
                continue
            exact = usd.parent / 'textures' / Path(value.path).name
            found = exact if exact.is_file() else files.get(Path(value.path).stem)
            if found is not None:
                attr.Set(Sdf.AssetPath(str(found)))


def _xform(prim: Usd.Prim, xyz, rpy_deg=(0.0, 0.0, 0.0), scale=None) -> None:
    api = UsdGeom.XformCommonAPI(prim)
    api.SetTranslate(Gf.Vec3d(*[float(v) for v in xyz]))
    api.SetRotate(Gf.Vec3f(*[float(v) for v in rpy_deg]), UsdGeom.XformCommonAPI.RotationOrderXYZ)
    if scale is not None:
        api.SetScale(Gf.Vec3f(*([float(scale)] * 3 if np.isscalar(scale) else scale)))


def material(stage: Usd.Stage, name: str, spec: dict, assets: Path) -> UsdShade.Material:
    """Return a UsdPreviewSurface material: textures from a set, or a plain colour.

    Args:
        stage: The stage.
        name: Its name under /World/Looks.
        spec: ``textures`` (a folder under the assets with ``<map>.jpg|png`` files: diffuse,
            roughness, normal, metallic), or ``colour``, ``roughness``, ``metallic``.
        assets: The assets directory.
    """
    path = Sdf.Path(f'/World/Looks/{name}')
    existing = UsdShade.Material.Get(stage, path)
    if existing:
        return existing
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path.AppendChild('Surface'))
    shader.CreateIdAttr('UsdPreviewSurface')
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
    folder = assets / spec['textures'] if 'textures' in spec else None
    st = None
    if folder is not None:
        reader = UsdShade.Shader.Define(stage, path.AppendChild('st'))
        reader.CreateIdAttr('UsdPrimvarReader_float2')
        reader.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('st')
        st = reader.ConnectableAPI()
    for key, (shader_input, colour_space) in MAPS.items():
        files = sorted(folder.glob(f'{key}.*')) if folder is not None else []
        if files:
            tex = UsdShade.Shader.Define(stage, path.AppendChild(f'{key}_tex'))
            tex.CreateIdAttr('UsdUVTexture')
            tex.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(str(files[0]))
            tex.CreateInput('sourceColorSpace', Sdf.ValueTypeNames.Token).Set(colour_space)
            tex.CreateInput('wrapS', Sdf.ValueTypeNames.Token).Set('repeat')
            tex.CreateInput('wrapT', Sdf.ValueTypeNames.Token).Set('repeat')
            tex.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(st, 'result')
            if key == 'normal':
                # OpenGL normal maps in [0, 1] to [-1, 1].
                tex.CreateInput('scale', Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(2, 2, 2, 1))
                tex.CreateInput('bias', Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(-1, -1, -1, 0))
                out = tex.CreateOutput('rgb', Sdf.ValueTypeNames.Float3)
                shader.CreateInput('normal', Sdf.ValueTypeNames.Normal3f).ConnectToSource(out)
            elif key == 'diffuse':
                out = tex.CreateOutput('rgb', Sdf.ValueTypeNames.Float3)
                shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).ConnectToSource(out)
            else:
                out = tex.CreateOutput('r', Sdf.ValueTypeNames.Float)
                shader.CreateInput(shader_input, Sdf.ValueTypeNames.Float).ConnectToSource(out)
    if folder is None or not sorted(folder.glob('diffuse.*')):
        colour = spec.get('colour', [0.5, 0.5, 0.5])
        shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*colour))
    if folder is None or not sorted(folder.glob('roughness.*')):
        shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(spec.get('roughness', 0.8))
    if folder is None or not sorted(folder.glob('metallic.*')):
        shader.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(spec.get('metallic', 0.0))
    return mat


def _bind(prim: Usd.Prim, mat: UsdShade.Material) -> None:
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat)


def box_mesh(stage: Usd.Stage, path: str, size, tile_m: float) -> Usd.Prim:
    """Define a box mesh centred at its origin with UVs that repeat every tile_m metres."""
    sx, sy, sz = (float(v) / 2.0 for v in size)
    corners = np.array([[x, y, z] for z in (-sz, sz) for y in (-sy, sy) for x in (-sx, sx)])
    faces = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    points, uvs, normals = [], [], []
    for face in faces:
        quad = corners[list(face)]
        normal = np.cross(quad[1] - quad[0], quad[3] - quad[0])
        normal /= np.linalg.norm(normal)
        # UV axes: the face's two edges, in metres over the tile size.
        u_axis = (quad[1] - quad[0]) / max(np.linalg.norm(quad[1] - quad[0]), 1e-9)
        v_axis = (quad[3] - quad[0]) / max(np.linalg.norm(quad[3] - quad[0]), 1e-9)
        for p in quad:
            points.append(p)
            uvs.append(((p - quad[0]) @ u_axis / tile_m, (p - quad[0]) @ v_axis / tile_m))
            normals.append(normal)
    mesh = UsdGeom.Mesh.Define(stage, Sdf.Path(path))
    mesh.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*p) for p in points]))
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray([4] * 6))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray(list(range(24))))
    mesh.CreateNormalsAttr(Vt.Vec3fArray([Gf.Vec3f(*n) for n in normals]))
    mesh.SetNormalsInterpolation('faceVarying')
    mesh.CreateSubdivisionSchemeAttr('none')
    primvar = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar(
        'st', Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying
    )
    primvar.Set(Vt.Vec2fArray([Gf.Vec2f(*uv) for uv in uvs]))
    return mesh.GetPrim()


def heightfield_mesh(
    stage: Usd.Stage, path: str, heights: np.ndarray, cell_m: float, origin_xy, tile_m: float
) -> Usd.Prim:
    """Define a terrain mesh over a height grid, UVs repeating every tile_m metres."""
    rows, cols = heights.shape
    ys, xs = np.mgrid[0:rows, 0:cols]
    x = origin_xy[0] + xs * cell_m
    y = origin_xy[1] + ys * cell_m
    points = np.stack([x, y, heights], axis=-1).reshape(-1, 3)
    idx = np.arange(rows * cols).reshape(rows, cols)
    quads = np.stack([idx[:-1, :-1], idx[:-1, 1:], idx[1:, 1:], idx[1:, :-1]], axis=-1)
    mesh = UsdGeom.Mesh.Define(stage, Sdf.Path(path))
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points.astype(np.float32)))
    mesh.CreateFaceVertexCountsAttr(
        Vt.IntArray.FromNumpy(np.full(quads.shape[0] * quads.shape[1], 4, dtype=np.int32))
    )
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(quads.reshape(-1).astype(np.int32)))
    mesh.CreateSubdivisionSchemeAttr('none')
    uv = np.stack([x / tile_m, y / tile_m], axis=-1).reshape(-1, 2).astype(np.float32)
    primvar = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar(
        'st', Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex
    )
    primvar.Set(Vt.Vec2fArray.FromNumpy(uv))
    return mesh.GetPrim()


def _static_collider(prim: Usd.Prim, approximation: str = 'none') -> None:
    UsdPhysics.CollisionAPI.Apply(prim)
    if prim.IsA(UsdGeom.Mesh):
        UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr(approximation)


#: Thin overlays of the ladder factory (decals, prints, tags, labels): seen, not collided with.
OVERLAY_PREFIXES = ('decal_', 'print_', 'tag_', 'label')


def _collide_all(root: Usd.Prim, approximation: str) -> int:
    count = 0
    for prim in Usd.PrimRange(root):
        if prim.IsA(UsdGeom.Mesh) and not prim.GetName().startswith(OVERLAY_PREFIXES):
            _static_collider(prim, approximation)
            count += 1
    return count


def build(stage: Usd.Stage, cfg: dict, assets: Path, seed: int | None) -> list[dict]:
    """Build a world into the stage and return its ladders' ground truth.

    Args:
        stage: The stage.
        cfg: The world file's content.
        assets: The assets directory (data/assets).
        seed: Jitters the ladders' poses (up to ``ladder_jitter``); None keeps the file's.

    Returns:
        One entry per ladder: id, type, pose, condition, expected verdict, marker.
    """
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    mats = {name: material(stage, name, spec, assets) for name, spec in cfg['materials'].items()}
    ground = cfg['ground']
    # Where things stand (level_m, default 0); the slab can lie lower as a safety net
    # (slab_top_m), for a building with floors of its own.
    level_m = float(ground.get('level_m', 0.0))
    ground_at = _level(level_m)
    # Boxes collide as solid convex shapes; a triangle mesh is hollow, and a foot that starts
    # inside it stays inside.
    approximation = 'convexHull'
    if ground['type'] == 'slab':
        prim = box_mesh(stage, '/World/Ground', [*ground['size'], 0.3], ground.get('tile_m', 2.0))
        _xform(
            prim,
            [
                ground.get('centre', [0, 0])[0],
                ground.get('centre', [0, 0])[1],
                float(ground.get('slab_top_m', level_m)) - 0.15,
            ],
        )
    else:
        import terrain

        heights, cell_m, origin = terrain.generate(ground)
        prim = heightfield_mesh(
            stage, '/World/Ground', heights, cell_m, origin, ground.get('tile_m', 2.0)
        )
        ground_at = _sampler(heights, cell_m, origin)
        approximation = 'none'
    _bind(prim, mats[ground['material']])
    _static_collider(prim, approximation)
    physics = UsdShade.Material.Define(stage, Sdf.Path('/World/Looks/ground_physics'))
    api = UsdPhysics.MaterialAPI.Apply(physics.GetPrim())
    api.CreateStaticFrictionAttr(float(ground.get('friction', 0.9)))
    api.CreateDynamicFrictionAttr(float(ground.get('friction', 0.9)))
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(
        physics, UsdShade.Tokens.weakerThanDescendants, 'physics'
    )
    for box in cfg.get('boxes', []):
        size = np.asarray(box['size'], dtype=float)
        centre = np.asarray(box['centre'], dtype=float)
        ground_m = ground_at(*centre[:2])
        if abs(centre[2] - size[2] / 2) < 0.01 and not np.any(box.get('rpy', (0, 0))[:2]):
            # A box standing on the ground reaches down to the lowest ground under it: on uneven
            # ground a gap would show under its lower side.
            yaw = math.radians(box.get('rpy', (0, 0, 0))[2])
            u, v = np.meshgrid(
                np.linspace(-0.5, 0.5, 9) * size[0], np.linspace(-0.5, 0.5, 9) * size[1]
            )
            low = min(
                ground_at(
                    centre[0] + a * math.cos(yaw) - b * math.sin(yaw),
                    centre[1] + a * math.sin(yaw) + b * math.cos(yaw),
                )
                for a, b in zip(u.ravel(), v.ravel())
            )
            size[2] += ground_m - low
            centre[2] -= (ground_m - low) / 2
        centre[2] += ground_m
        prim = box_mesh(stage, f'/World/Site/{box["name"]}', size, box.get('tile_m', 1.0))
        _xform(prim, centre, box.get('rpy', (0, 0, 0)))
        _bind(prim, mats[box['material']])
        if box.get('collision', True):
            _static_collider(prim, 'convexHull')
    for tube in cfg.get('tubes', []):
        a, b = np.asarray(tube['from'], dtype=float), np.asarray(tube['to'], dtype=float)
        a[2] += ground_at(*a[:2])
        b[2] += ground_at(*b[:2])
        cyl = UsdGeom.Cylinder.Define(stage, Sdf.Path(f'/World/Site/{tube["name"]}'))
        length = float(np.linalg.norm(b - a))
        cyl.CreateHeightAttr(length)
        cyl.CreateRadiusAttr(float(tube.get('radius', 0.024)))
        cyl.CreateAxisAttr('Z')
        direction = (b - a) / max(length, 1e-9)
        rotation = Gf.Rotation(Gf.Vec3d(0, 0, 1), Gf.Vec3d(*direction))
        xf = UsdGeom.Xformable(cyl.GetPrim())
        xf.AddTranslateOp().Set(Gf.Vec3d(*((a + b) / 2.0)))
        xf.AddOrientOp().Set(Gf.Quatf(rotation.GetQuat()))
        _bind(cyl.GetPrim(), mats[tube['material']])
        UsdPhysics.CollisionAPI.Apply(cyl.GetPrim())
    for prop in cfg.get('props', []):
        usd = assets / prop['usd']
        if not usd.is_file():
            if prop.get('required', True):
                raise FileNotFoundError(f'Prop {prop["name"]} missing: {usd}')
            log.warning('Optional prop %s missing (%s): skipped', prop['name'], usd)
            continue
        prim = stage.DefinePrim(Sdf.Path(f'/World/Props/{prop["name"]}'), 'Xform')
        prim.GetReferences().AddReference(str(usd))
        _fix_textures(prim, usd)
        xyz = np.asarray(prop['xyz'], dtype=float)
        rpy = np.asarray(prop.get('rpy', (0, 0, 0)), dtype=float)
        xyz[2] += ground_at(*xyz[:2])
        if prop.get('align') == 'terrain':
            rpy[:2] += _ground_tilt_deg(ground_at, *xyz[:2])
        _xform(prim, xyz, rpy, prop.get('scale'))
        # A stage authored for another renderer's exposure: its own lights (the dome, the sky,
        # left alone) scaled by `light_scale`.
        if prop.get('light_scale'):
            for light in Usd.PrimRange(prim):
                if light.HasAPI(UsdLux.LightAPI) and not light.IsA(UsdLux.DomeLight):
                    attr = light.GetAttribute('inputs:intensity')
                    attr.Set(float(attr.Get()) * float(prop['light_scale']))
        # A kit asset (several variants side by side) keeps only the parts named in `keep`.
        if prop.get('keep'):
            for part in prim.GetChildren():
                part.SetActive(part.GetName().startswith(tuple(prop['keep'])))
        # A building (a scanned room) collides as its triangles: its convex hull would be solid.
        # A SimReady asset carries a rigid body per part: `static` makes them kinematic, so they
        # stay where they are placed and still collide.
        if prop.get('static'):
            for body in Usd.PrimRange(prim):
                if body.HasAPI(UsdPhysics.RigidBodyAPI):
                    UsdPhysics.RigidBodyAPI(body).CreateKinematicEnabledAttr(True)
                elif body.IsA(UsdPhysics.Joint):
                    body.SetActive(False)  # a joint between fixed parts would only log errors
        # `approximation: keep` leaves the model's own colliders, authored for its stage.
        if prop.get('collision', True) and prop.get('approximation') != 'keep':
            _collide_all(prim, prop.get('approximation', 'convexHull'))
    rng = np.random.default_rng(seed) if seed is not None else None
    jitter = cfg.get('ladder_jitter', {'xy_m': 0.5, 'yaw_deg': 20.0})
    truth = []
    for ladder in cfg.get('ladders', []):
        usd = assets / ladder['usd']
        xyz = np.asarray(ladder['xyz'], dtype=float)
        rpy = np.asarray(ladder.get('rpy', (0, 0, 0)), dtype=float)
        if rng is not None and ladder.get('jitter', True):
            xyz[:2] += rng.uniform(-jitter['xy_m'], jitter['xy_m'], 2)
            rpy[2] += rng.uniform(-jitter['yaw_deg'], jitter['yaw_deg'])
        if not usd.is_file():
            if ladder.get('required', True):
                raise FileNotFoundError(f'Ladder {ladder["id"]} missing: {usd}')
            log.warning('Optional ladder %s missing (%s): skipped', ladder['id'], usd)
            continue
        face = climb_bearing_deg(rpy)
        xyz[2] += ground_at(*xyz[:2])
        if ladder.get('align') == 'terrain':
            rpy[:2] += _ground_tilt_deg(ground_at, *xyz[:2])
        prim = stage.DefinePrim(Sdf.Path(f'/World/Ladders/{ladder["id"]}'), 'Xform')
        prim.GetReferences().AddReference(str(usd))
        _fix_textures(prim, usd)
        _xform(prim, xyz, rpy)
        _collide_all(prim, 'convexHull')
        _cut_out(prim)
        _bind_label(stage, prim, ladder, assets)
        label = _label_pose(prim) if ladder.get('label', 'valid') != 'missing' else None
        purposes = [UsdGeom.Tokens.default_, UsdGeom.Tokens.render]
        box = (
            UsdGeom.BBoxCache(Usd.TimeCode.Default(), purposes)
            .ComputeWorldBound(prim)
            .ComputeAlignedRange()
        )
        # The footprint from the ladder's own vertices in the world (its label left out): bounds
        # composed through the assets' up-axis fixes came out too large.
        xforms = UsdGeom.XformCache(Usd.TimeCode.Default())
        parts = []
        for part in Usd.PrimRange(prim):
            if part.IsA(UsdGeom.Mesh) and not part.GetName().startswith(OVERLAY_PREFIXES):
                m = np.array(xforms.GetLocalToWorldTransform(part))
                points = np.asarray(UsdGeom.Mesh(part).GetPointsAttr().Get() or [], dtype=float)
                if len(points):
                    parts.append(points @ m[:3, :3] + m[3, :3])
        corners = (
            np.concatenate(parts)[:, :2]
            if parts
            else np.array(
                [
                    [x, y]
                    for x in (box.GetMin()[0], box.GetMax()[0])
                    for y in (box.GetMin()[1], box.GetMax()[1])
                ]
            )
        )
        truth.append(
            {
                'id': ladder['id'],
                'type': ladder['type'],
                'usd': ladder['usd'],
                'xyz': [round(float(v), 3) for v in xyz],
                'yaw_deg': round(float(rpy[2]), 1),
                'face_deg': face,
                'placement': ladder.get('placement', ''),
                'defects': ladder.get('defects', []),
                'label': ladder.get('label', 'valid'),
                'marker': ladder.get('marker', 'none'),
                'plate': ladder.get('plate'),
                'expected': ladder.get('expected', 'PASS'),
                'label_xyz': label and label[0],
                'label_facing_deg': label and label[1],
                # The world-aligned box around the ladder, m: [min x y z, max x y z].
                'box_m': [
                    [round(float(v), 3) for v in box.GetMin()],
                    [round(float(v), 3) for v in box.GetMax()],
                ],
                # The ladder's own box seen from above: centre, sides and the long side's heading.
                'footprint': footprint(corners),
            }
        )
    light = cfg['light']
    dome = UsdLux.DomeLight.Define(stage, Sdf.Path('/World/Light/Dome'))
    dome.CreateIntensityAttr(float(light['dome_intensity']))
    if light.get('hdri'):
        hdri = assets / light['hdri']
        if hdri.is_file():
            dome.CreateTextureFileAttr(str(hdri))
            dome.CreateTextureFormatAttr('latlong')
        else:
            log.warning('HDRI missing (%s): plain dome', hdri)
    _xform(dome.GetPrim(), (0, 0, 0), (0, 0, float(light.get('dome_yaw_deg', 0.0))))
    sun = UsdLux.DistantLight.Define(stage, Sdf.Path('/World/Light/Sun'))
    sun.CreateIntensityAttr(float(light['sun_intensity']))
    sun.CreateAngleAttr(0.53)
    sun.CreateColorAttr(Gf.Vec3f(*light.get('sun_colour', (1.0, 0.96, 0.9))))
    _xform(sun.GetPrim(), (0, 0, 0), light.get('sun_rpy_deg', (45.0, 0.0, 30.0)))
    for i, lamp in enumerate(light.get('lamps', [])):
        rect = UsdLux.RectLight.Define(stage, Sdf.Path(f'/World/Light/Lamp{i}'))
        width_m, height_m = lamp.get('size_m', (0.4, 0.3))
        rect.CreateWidthAttr(float(width_m))
        rect.CreateHeightAttr(float(height_m))
        rect.CreateIntensityAttr(float(lamp['intensity']))
        rect.CreateColorAttr(Gf.Vec3f(*lamp.get('colour', (1.0, 0.95, 0.85))))
        _xform(rect.GetPrim(), lamp['xyz'], lamp['rpy_deg'])
    log.info(
        'World %s: %d boxes, %d tubes, %d props, %d ladders',
        cfg['name'],
        len(cfg.get('boxes', [])),
        len(cfg.get('tubes', [])),
        len(cfg.get('props', [])),
        len(truth),
    )
    return truth


def check_placement(stage: Usd.Stage, cfg: dict, tolerance_m: float = 0.01) -> list[str]:
    """Return a line for each ladder or prop that reaches into a structure or the ground, each
    ladder that reaches into a prop, and each leaning ladder that leans on nothing: placement
    mistakes a review image would show.

    Points every 2 cm over a ladder's or prop's surface (overlays excluded) are tested against
    each structure's (and, for ladders, each prop's) oriented bounding box shrunk by
    ``tolerance_m`` (m), and against the ground (3 cm allowed: feet sink into soil). A ladder its
    world file leans 5 to 60 degrees must come within 3 cm of a structure or prop with its upper
    half (a wall at its top, or a scaffold ledger it reaches past), and nothing may float more
    than 3 cm above the ground without a structure or prop within 3 cm under it.
    """
    ground = cfg['ground']
    ground_at = _level(float(ground.get('level_m', 0.0)))
    if ground['type'] != 'slab':
        import terrain

        ground_at = _sampler(*terrain.generate(ground))
    cache = UsdGeom.XformCache()
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])

    def children(path: str) -> list[Usd.Prim]:
        parent = stage.GetPrimAtPath(path)
        return list(parent.GetChildren()) if parent else []

    boxes = []
    # A building prop (a scanned room, collision `approximation: none` or `keep`) holds the
    # ladders: its bounding box says nothing about where its walls are.
    buildings = {
        p['name'] for p in cfg.get('props', []) if p.get('approximation') in ('none', 'keep')
    }
    for group, path in (('Site', '/World/Site'), ('Props', '/World/Props')):
        for prim in children(path):
            if group == 'Props' and prim.GetName() in buildings:
                continue
            box = bounds.ComputeWorldBound(prim)
            if box.GetRange().IsEmpty():
                continue
            # Row vectors: world = local @ m[:3, :3] + m[3, :3]; a row's length is that axis' scale.
            scale = np.linalg.norm(np.array(box.GetMatrix())[:3, :3], axis=1)
            boxes.append(
                (
                    group,
                    prim.GetName(),
                    np.array(box.GetInverseMatrix()),
                    scale,
                    np.array(box.GetRange().GetMin()),
                    np.array(box.GetRange().GetMax()),
                )
            )
    problems = []
    # Props hung on a wall (`mounted: true`) or set on furniture float by design.
    mounted = {p['name'] for p in cfg.get('props', []) if p.get('mounted')}
    rng = np.random.default_rng(0)
    entries = {lad['id']: lad for lad in cfg.get('ladders', [])}
    items = [('Ladder', p) for p in children('/World/Ladders')] + [
        ('Prop', p) for p in children('/World/Props')
    ]
    for kind, item in items:
        # A building has floors of its own at other heights (a sunken courtyard): not checked.
        if kind == 'Prop' and item.GetName() in buildings:
            continue
        parts = []
        for prim in Usd.PrimRange(item):
            if not prim.IsA(UsdGeom.Mesh) or prim.GetName().startswith(OVERLAY_PREFIXES):
                continue
            m = np.array(cache.GetLocalToWorldTransform(prim))
            parts.append(_surface_points(UsdGeom.Mesh(prim), rng) @ m[:3, :3] + m[3, :3])
        pts = np.concatenate(parts) if parts else np.empty((0, 3))
        if not len(pts):
            continue
        name = item.GetName()
        up = np.array(cache.GetLocalToWorldTransform(item))[2, :3]
        up /= np.linalg.norm(up)
        height = pts @ up
        top = pts[height > height.min() + 0.5 * (height.max() - height.min())]
        bottom = pts[pts[:, 2] < pts[:, 2].min() + 0.02]
        gap = support = np.inf

        def distance(points, inverse, scale, lo, hi) -> float:
            local = points @ inverse[:3, :3] + inverse[3, :3]
            outside = np.clip(np.maximum(lo - local, local - hi), 0, None)
            return float(np.linalg.norm(outside * scale, axis=1).min())

        for group, obstacle, inverse, scale, lo, hi in boxes:
            if group == 'Props' and obstacle == name:
                continue
            # Prop bounding boxes are loose: props reaching into props are not reported.
            if kind == 'Ladder' or group == 'Site':
                inside = (
                    np.minimum(
                        pts @ inverse[:3, :3] + inverse[3, :3] - lo,
                        hi - (pts @ inverse[:3, :3] + inverse[3, :3]),
                    )
                    * scale
                )
                depth = inside.min(axis=1).max()
                if depth > tolerance_m:
                    problems.append(f'{kind} {name} reaches {depth * 100:.0f} cm into {obstacle}')
            gap = min(gap, distance(top, inverse, scale, lo, hi))
            support = min(support, distance(bottom, inverse, scale, lo, hi))
        low = pts[pts[:, 2] < pts[:, 2].min() + 0.3]
        low = low[:: max(1, len(low) // 400)]
        below = max(ground_at(x, y) - z for x, y, z in low)
        if below > 0.03:
            problems.append(f'{kind} {name} reaches {below * 100:.0f} cm into the ground')
        lift = min(z - ground_at(x, y) for x, y, z in bottom[:: max(1, len(bottom) // 200)])
        if lift > 0.03 and support > 0.03 and name not in mounted:
            problems.append(f'{kind} {name} floats {lift * 100:.0f} cm above the ground')
        r, p = np.radians(entries.get(name, {}).get('rpy', (0.0, 0.0, 0.0))[:2])
        if (
            kind == 'Ladder'
            and 0.5 < np.cos(r) * np.cos(p) < np.cos(np.radians(5.0))
            and gap > 0.03
        ):
            problems.append(
                f'Ladder {name} leans on nothing: its upper half is {gap * 100:.0f} cm '
                'from the nearest structure or prop'
            )
    return problems


def _surface_points(mesh: UsdGeom.Mesh, rng, spacing_m: float = 0.02) -> np.ndarray:
    """Return the mesh's vertices and random points over its faces, about one per spacing_m
    squared, in its local frame: a long thin part through a thin one has no vertex inside it."""
    points = np.asarray(mesh.GetPointsAttr().Get() or [], dtype=float)
    counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get() or [], dtype=int)
    indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get() or [], dtype=int)
    if not len(points) or not len(counts):
        return points
    # Fan triangles: (first, k, k + 1) of each face.
    starts = np.concatenate([[0], np.cumsum(counts)[:-1]])
    tri_face = np.repeat(np.arange(len(counts)), np.maximum(counts - 2, 0))
    k = np.arange(len(tri_face)) - np.repeat(
        np.cumsum(np.maximum(counts - 2, 0)) - np.maximum(counts - 2, 0), np.maximum(counts - 2, 0)
    )
    a = points[indices[starts[tri_face]]]
    b = points[indices[starts[tri_face] + k + 1]]
    c = points[indices[starts[tri_face] + k + 2]]
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    n = rng.poisson(area / spacing_m**2)
    tri = np.repeat(np.arange(len(area)), n)
    u, v = rng.random(len(tri)), rng.random(len(tri))
    flip = u + v > 1.0
    u[flip], v[flip] = 1.0 - u[flip], 1.0 - v[flip]
    samples = a[tri] + u[:, None] * (b[tri] - a[tri]) + v[:, None] * (c[tri] - a[tri])
    return np.concatenate([points, samples])


def _ground_tilt_deg(ground_at, x: float, y: float) -> np.ndarray:
    """Return the roll and pitch (degrees) that tilt an object standing at (x, y) with the
    ground's slope there."""
    gx = (ground_at(x + 0.2, y) - ground_at(x - 0.2, y)) / 0.4
    gy = (ground_at(x, y + 0.2) - ground_at(x, y - 0.2)) / 0.4
    return np.array([math.degrees(math.atan(gy)), -math.degrees(math.atan(gx))])


def _level(height_m: float):
    """Return a ground height function for ground at one height (m)."""
    return lambda _x, _y: height_m


def _sampler(heights: np.ndarray, cell: float, origin):
    """Return a function giving the ground height at a point (bilinear in the grid)."""
    rows, cols = heights.shape

    def at(x: float, y: float) -> float:
        fx = np.clip((x - origin[0]) / cell, 0, cols - 1.001)
        fy = np.clip((y - origin[1]) / cell, 0, rows - 1.001)
        i, j = int(fy), int(fx)
        u, v = fx - j, fy - i
        return float(
            (1 - u) * (1 - v) * heights[i, j]
            + u * (1 - v) * heights[i, j + 1]
            + (1 - u) * v * heights[i + 1, j]
            + u * v * heights[i + 1, j + 1]
        )

    return at


def _cut_out(root: Usd.Prim) -> None:
    """Make every textured opacity below a prim a cut-out (decals, prints): Blender's USD export
    leaves UsdPreviewSurface's opacityThreshold at 0, which RTX renders as glass."""
    for prim in Usd.PrimRange(root):
        shader = UsdShade.Shader(prim)
        if not shader or shader.GetIdAttr().Get() != 'UsdPreviewSurface':
            continue
        opacity = shader.GetInput('opacity')
        if opacity and opacity.HasConnectedSource():
            shader.CreateInput('opacityThreshold', Sdf.ValueTypeNames.Float).Set(0.5)


def _bind_label(stage: Usd.Stage, ladder_prim: Usd.Prim, ladder: dict, assets: Path) -> None:
    """Give the ladder's label meshes the inspection label its world entry asks for.

    The Blender factory names them ``label*``; the texture is ``labels/<id>_<marker>_<state>.png``
    (assets/markers/make.py), so a different marker or label state is a YAML change. A missing
    label hides the meshes. The label takes its texture's size (10 px per mm) about its centre,
    moved along its long side by the entry's ``label_shift_m`` (up the part when positive) and
    scaled
    by its ``label_scale``; the texture's transparent parts are cut out (a plate's sticker and
    number on the rail).
    """
    labels = [
        p
        for p in Usd.PrimRange(ladder_prim)
        if p.GetName().startswith('label') and p.IsA(UsdGeom.Mesh)
    ]
    state = ladder.get('label', 'valid')
    for prim in labels:
        if state == 'missing':
            UsdGeom.Imageable(prim).MakeInvisible()
            continue
        texture = assets / 'labels' / f'{ladder["id"]}_{ladder.get("marker", "none")}_{state}.png'
        if not texture.is_file():
            log.warning('Label texture missing (%s): label left as built', texture)
            continue
        _fit_label(
            prim,
            texture,
            float(ladder.get('label_shift_m', 0.0)),
            float(ladder.get('label_scale', 1.0)),
        )
        _texture(stage, prim, texture, f'label_{ladder["id"]}')
    # The maker's type plate on a stile (``print_plate*``): <id>_typeplate_valid.png when the
    # entry has a ``type_plate``, else hidden.
    plates = [
        p
        for p in Usd.PrimRange(ladder_prim)
        if p.GetName().startswith('print_plate') and p.IsA(UsdGeom.Mesh)
    ]
    for prim in plates:
        texture = assets / 'labels' / f'{ladder["id"]}_typeplate_valid.png'
        if not ladder.get('type_plate') or not texture.is_file():
            UsdGeom.Imageable(prim).MakeInvisible()
            continue
        _fit_label(prim, texture, 0.0, float(ladder.get('label_scale', 1.0)))
        _texture(stage, prim, texture, f'plate_{ladder["id"]}')


def _texture(stage: Usd.Stage, prim: Usd.Prim, texture: Path, folder: str) -> None:
    """Bind a texture to a label quad, its transparent parts cut out."""
    mat = UsdShade.Material.Define(stage, Sdf.Path(f'/World/Looks/{folder}'))
    shader = UsdShade.Shader.Define(stage, Sdf.Path(f'/World/Looks/{folder}/Surface'))
    shader.CreateIdAttr('UsdPreviewSurface')
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
    reader = UsdShade.Shader.Define(stage, Sdf.Path(f'/World/Looks/{folder}/st'))
    reader.CreateIdAttr('UsdPrimvarReader_float2')
    reader.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('st')
    tex = UsdShade.Shader.Define(stage, Sdf.Path(f'/World/Looks/{folder}/tex'))
    tex.CreateIdAttr('UsdUVTexture')
    tex.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(str(texture))
    tex.CreateInput('sourceColorSpace', Sdf.ValueTypeNames.Token).Set('sRGB')
    tex.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(
        reader.ConnectableAPI(), 'result'
    )
    shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).ConnectToSource(
        tex.CreateOutput('rgb', Sdf.ValueTypeNames.Float3)
    )
    shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.45)
    # A texture without alpha reads as opaque.
    shader.CreateInput('opacity', Sdf.ValueTypeNames.Float).ConnectToSource(
        tex.CreateOutput('a', Sdf.ValueTypeNames.Float)
    )
    shader.CreateInput('opacityThreshold', Sdf.ValueTypeNames.Float).Set(0.5)
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.strongerThanDescendants)


#: Label textures are drawn at 10 px per mm (assets/markers/make.py).
LABEL_PX_PER_M = 10000.0


def _fit_label(prim: Usd.Prim, texture: Path, shift_m: float, scale: float = 1.0) -> None:
    """Resize a label quad about its centre to its texture's size, the long side along the long
    side at LABEL_PX_PER_M times `scale` (the entry's ``label_scale``: a printed label made
    bigger than life for a demo), and move it `shift_m` along its long side (positive up). A quad
    already that size and place is left as it is."""
    with texture.open('rb') as f:
        width_px, height_px = struct.unpack('>II', f.read(24)[16:24])
    mesh = UsdGeom.Mesh(prim)
    points = np.asarray(mesh.GetPointsAttr().Get() or [], dtype=float)
    order = list(mesh.GetFaceVertexIndicesAttr().Get() or [])[:4]
    if len(points) != 4 or len(order) != 4:
        return
    m = np.array(UsdGeom.XformCache().GetLocalToWorldTransform(prim))[:3, :3]
    centre = points.mean(axis=0)
    edges = [points[order[1]] - points[order[0]], points[order[3]] - points[order[0]]]
    world = [float(np.linalg.norm(e @ m)) for e in edges]
    target = sorted((scale * width_px / LABEL_PX_PER_M, scale * height_px / LABEL_PX_PER_M))
    long_first = world[0] >= world[1]
    gains = (
        [target[1] / world[0], target[0] / world[1]]
        if long_first
        else [target[0] / world[0], target[1] / world[1]]
    )
    if all(abs(g - 1.0) < 1e-3 for g in gains) and shift_m == 0.0:
        return
    units = [e / np.linalg.norm(e) for e in edges]
    offsets = points - centre
    along = [offsets @ u for u in units]
    fitted = (
        centre
        + offsets
        + sum((g - 1.0) * a[:, None] * u for g, a, u in zip(gains, along, units, strict=True))
    )
    if shift_m:
        long_unit = units[0] if long_first else units[1]
        up = long_unit @ m
        sign = 1.0 if up[2] >= 0.0 else -1.0
        fitted = fitted + long_unit * (sign * shift_m / float(np.linalg.norm(up)))
    mesh.GetPointsAttr().Set(Vt.Vec3fArray([Gf.Vec3f(*map(float, q)) for q in fitted]))
    mesh.GetExtentAttr().Set(UsdGeom.PointBased.ComputeExtent(mesh.GetPointsAttr().Get()))


def _label_pose(ladder_prim: Usd.Prim) -> tuple[list[float], float] | None:
    """Return a ladder's label centre (world, m) and the bearing its face looks along (degrees
    about world z), or None if it has no label."""
    cache = UsdGeom.XformCache()
    for prim in Usd.PrimRange(ladder_prim):
        if not (prim.GetName().startswith('label') and prim.IsA(UsdGeom.Mesh)):
            continue
        mesh = UsdGeom.Mesh(prim)
        local = np.asarray(mesh.GetPointsAttr().Get() or [], dtype=float)
        if len(local) < 3:
            continue
        m = np.array(cache.GetLocalToWorldTransform(prim))
        points = local @ m[:3, :3] + m[3, :3]
        a, b, c = points[np.asarray(mesh.GetFaceVertexIndicesAttr().Get()[:3])]
        # The quad's winding gives its front: the side the label is printed on.
        normal = np.cross(b - a, c - a)
        return (
            [round(float(v), 3) for v in points.mean(axis=0)],
            round(math.degrees(math.atan2(normal[1], normal[0])), 1),
        )
    return None


def climb_bearing_deg(rpy_deg) -> float | None:
    """Return the bearing of the side a ladder is climbed from, in degrees about world z.

    A leaning ladder is climbed from the side it leans away from, a free-standing one from its +x
    side. ``rpy_deg`` is the placement's rotation (XYZ order, degrees) before any tilt with the
    ground. Returns None for a lying ladder (tilted beyond 60 degrees).
    """
    r, p, y = np.radians(rpy_deg)
    # The ladder's local z in the world: Rz(y) Ry(p) Rx(r) e_z.
    up = np.array(
        [
            np.cos(y) * np.sin(p) * np.cos(r) + np.sin(y) * np.sin(r),
            np.sin(y) * np.sin(p) * np.cos(r) - np.cos(y) * np.sin(r),
            np.cos(p) * np.cos(r),
        ]
    )
    if up[2] < 0.5:
        return None
    if np.hypot(up[0], up[1]) > np.sin(np.radians(5.0)):
        return round(math.degrees(math.atan2(-up[1], -up[0])), 1)
    return round(float(rpy_deg[2]), 1)


def truth_json(truth: list[dict]) -> str:
    """Return the ladders' ground truth as the JSON /sim/ladders carries."""
    return json.dumps({'frame_id': 'world', 'ladders': truth})
