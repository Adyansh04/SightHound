"""Builds the simulation's ladders in Blender and exports each as USD, with optional preview
renders.

Run headless in Blender 5.3, after assets/ladders/textures.py:

    blender -b -Y -P assets/ladders/build.py -- <out_dir> [--render <png_dir>] [--only NAME ...]
    blender -b -Y -P assets/ladders/build.py -- <out_dir> --models <dir>   # glTF for NervROS

Types after a Werner ladder video and German site ladders (DGUV Information 208-016,
EN 131): a single-sided step ladder with fibreglass C-channel rails or aluminium rails
(Stufenstehleiter; Werner type A), a double-sided rung ladder (Sprossenstehleiter; type B), a
lean-to ladder with its stabiliser bar (Anlegeleiter), a podium ladder (Podestleiter; type C) and a
two-section extension ladder with rung locks, rope, pulley and swivel shoes (types D and E); plus
the downloaded Poly Haven and Sketchfab ladders with our label added.

Every part is its own object, so each check of the video is a defect setting (``DEFECTS``) built
as geometry (a split or sagging step, a dent, a bend, a missing part) or as a decal (oil, paint,
crushed fibres, corrosion). Materials are the tiling sets of the texture kit, mapped in metres
along each part. Each ladder carries a ``label`` mesh (60 x 90 mm, UV 0 to 1) whose texture
world.py binds per world (marker and label state). Dimensions in metres, after Werner, Zarges and
Hymer datasheets. Python because Blender is.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector

ASSETS = Path(__file__).resolve().parents[2] / 'data/assets'
#: The texture kit (assets/ladders/textures.py), next to the exported ladders.
KIT = ASSETS / 'ladders/textures/kit'
#: Metres one texture tile covers (textures.py TILE_M).
TILE_M = 0.5

#: Materials: a kit texture set where named, else a plain colour.
MATERIALS = {
    'aluminium': {
        'kit': 'aluminium',
        'colour': (0.80, 0.81, 0.83),
        'metallic': 1.0,
        'roughness': 0.32,
    },
    'aluminium_worn': {
        'kit': 'aluminium_worn',
        'colour': (0.70, 0.71, 0.72),
        'metallic': 1.0,
        'roughness': 0.5,
    },
    'aluminium_dull': {
        'kit': 'aluminium_worn',
        'colour': (0.70, 0.71, 0.72),
        'metallic': 1.0,
        'roughness': 0.5,
    },
    'tread': {'kit': 'tread', 'colour': (0.7, 0.7, 0.72), 'metallic': 1.0, 'roughness': 0.5},
    'fiberglass_orange': {
        'kit': 'fiberglass_orange',
        'colour': (0.85, 0.22, 0.04),
        'roughness': 0.4,
    },
    'fiberglass_yellow': {
        'kit': 'fiberglass_yellow',
        'colour': (0.92, 0.70, 0.04),
        'roughness': 0.4,
    },
    'fiberglass_blue': {'kit': 'fiberglass_blue', 'colour': (0.08, 0.28, 0.62), 'roughness': 0.4},
    'plastic_yellow': {'kit': 'plastic_yellow', 'colour': (0.95, 0.75, 0.05), 'roughness': 0.5},
    'plastic_black': {'kit': 'plastic_black', 'colour': (0.03, 0.03, 0.03), 'roughness': 0.6},
    'plastic_grey': {'kit': 'plastic_grey', 'colour': (0.25, 0.26, 0.27), 'roughness': 0.6},
    'rubber': {'kit': 'rubber', 'colour': (0.02, 0.02, 0.02), 'roughness': 0.9},
    'strap_red': {'kit': 'webbing_red', 'colour': (0.65, 0.04, 0.03), 'roughness': 0.8},
    'steel': {'kit': 'galvanised', 'colour': (0.55, 0.56, 0.58), 'metallic': 1.0, 'roughness': 0.4},
    'duct_tape': {
        'kit': 'duct_tape',
        'colour': (0.55, 0.55, 0.57),
        'metallic': 0.2,
        'roughness': 0.5,
    },
    'rope': {'colour': (0.85, 0.75, 0.2), 'roughness': 0.85},
    'label': {'colour': (0.96, 0.96, 0.94), 'roughness': 0.5},
    # Varnished pine: the wooden ladder's own procedural wood does not survive the USD export.
    'wood': {'colour': (0.62, 0.43, 0.25), 'roughness': 0.6},
}
#: Decal and print materials: an RGBA image of the kit, cut out by its alpha, and a roughness.
OVERLAYS = {
    'decal_oil': 0.12,
    'decal_paint_white': 0.45,
    'decal_paint_blue': 0.45,
    'decal_mud': 0.9,
    'decal_crushed_fibres': 0.75,
    'decal_crack': 0.8,
    'decal_corrosion': 0.75,
    'decal_rust': 0.8,
    'print_warning_strip': 0.35,
    'print_warning_strip_peeled': 0.5,
    'print_duty_plate': 0.3,
    'print_tag_do_not_use': 0.7,
}

#: Every defect a ladder can carry; the world files name them per ladder.
DEFECTS = {
    'foot_missing': 'a foot or boot is gone',
    'foot_worn': 'a foot pad is worn through',
    'spreader_missing': 'a spreader is gone',
    'spreader_broken': 'a spreader is snapped and hangs in two',
    'spreader_unlocked': 'the rear frame is not fully open, the spreaders not locked',
    'step_cracked': 'a step is split next to the rail and sags',
    'step_bent': 'a step sags in the middle',
    'step_missing': 'a step is gone',
    'rung_missing': 'a rung is gone',
    'rung_bent': 'a rung is bent',
    'rung_loose': 'a rung is loose and tilted',
    'stile_bent': 'a rail is kinked',
    'rail_bent_foot': 'a rail is bent at the foot',
    'stile_dented': 'a rail is dented',
    'fiberglass_crushed': 'a fibreglass rail edge is crushed, fibres showing',
    'contaminated': 'oil on the steps, paint on the rails',
    'corroded': 'white corrosion on aluminium parts',
    'tape_repair': 'a rail is repaired with tape',
    'tagged_out': 'a "do not use" tag is tied to it',
    'labels_peeled': 'the warning strip is torn and unreadable',
    'labels_missing': 'the warning strip and the duty plate are gone',
    'rung_lock_missing': 'a rung lock is gone',
    'rope_missing': 'the fly rope is gone',
    'shoe_pad_missing': 'a swivel shoe has lost its pad',
}

STEP_A = {
    'rails': 'fiberglass_orange',
    'cap': 'plastic_yellow',
    'feet': 'plastic_yellow',
    'spreader': 'aluminium',
    'profile': 'channel',
}
STEP_ALU = {
    'rails': 'aluminium',
    'cap': 'plastic_grey',
    'feet': 'plastic_black',
    'spreader': 'strap_red',
    'profile': 'box',
}

#: The team's reconstructions of the venue's three ladders, metric, parts named. Each carries our
#: printed strip tag (tests/robot/tags/README.md) centred on the front of a step or rung, along
#: it: that face looks along the A-frame's depth axis, about which a ladder falls onto its side, so
#: the label view still finds it on a fallen ladder. `label_normal` places it on that face as
#: measured on the mesh (a thin step's nearest surface can be its edge); `label_along` points to
#: the right of someone facing the tag, so its text reads left to right. `plate_at` puts the
#: maker's type plate (print_plate, world.py's type_plate) on a stile's outer face, where the
#: makers put theirs. An aluminium double stepladder, 7 rungs a
#: side, with clamped leg extensions: the tag on side A's third step from the bottom (rung A05,
#: 0.67 to 0.70 m up, its face 36 mm tall).
RECONSTRUCTED = {
    'file': Path(__file__).resolve().parent / 'reconstructed/ladder_01.blend',
    'label_at': (0.0, -0.5558, 0.684),
    'label_normal': (0.0, -1.0, 0.0),
    'label_along': (1.0, 0.0, 0.0),
    'plate_at': (0.30, -0.377, 1.022),
    'facts': {'steps': 7, 'material': 'aluminium', 'maker': 'Layher'},
}
#: A HACA three-section aluminium combination ladder standing as an A-frame (6 rungs a section,
#: its own safety label modelled): the tag on the wide base section's third rung (0.68 to 0.73 m
#: up, 45 mm), on its outer side.
RECONSTRUCTED_COMBI = {
    'file': Path(__file__).resolve().parent / 'reconstructed/ladder_02.blend',
    'label_at': (-0.5037, 0.028, 0.6983),
    'label_normal': (-0.964, 0.0, 0.264),
    'label_along': (0.0, -1.0, 0.0),
    'plate_at': (-0.385, -0.275, 0.84),
    'facts': {'steps': 6, 'material': 'aluminium', 'maker': 'HACA'},
}
#: A two-step aluminium double stepladder: the tag on the top step of its inspection side (0.42
#: to 0.46 m up, 33 mm).
RECONSTRUCTED_STEP_2 = {
    'file': Path(__file__).resolve().parent / 'reconstructed/ladder_03.blend',
    'label_at': (0.003, 0.1938, 0.4282),
    'label_normal': (0.0, 0.930, 0.367),
    'label_along': (-1.0, 0.0, 0.0),
    'plate_at': (-0.201, 0.19, 0.32),
    'facts': {'steps': 2, 'material': 'aluminium'},
}
#: A wooden double ladder, 10 rungs a side, modelled folded and lying flat (2.92 x 0.8 m, 0.15 m
#: high): its stiles' 64 mm faces stand upright, so the tag and the orange label go on the lower
#: left stile's outer face, which faces sideways (the label view's way) as the ladder lies.
RECONSTRUCTED_WOOD = {
    'file': Path(__file__).resolve().parent / 'reconstructed/ladder_04.blend',
    'label_at': (-0.2081, 0.8885, 0.032),
    'label_normal': (-0.999, 0.047, 0.0),
    'label_along': (0.0, -1.0, 0.0),
    'plate_at': (-0.1702, 1.6867, 0.032),
    'plate_normal': (-0.999, 0.047, 0.0),
    'plate_along': (0.0, 1.0, 0.0),
    'recolour': {
        'wooden stile': 'wood',
        'rung': 'wood',
        'hinge': 'steel',
        'tie rod': 'steel',
        'fixing': 'steel',
    },
    'facts': {'steps': 10, 'material': 'wood'},
}
#: An aluminium platform step ladder, 1.56 m (in the library, not yet in a world).
RECONSTRUCTED_PLATFORM = {
    'file': Path(__file__).resolve().parent / 'reconstructed/ladder_05.blend',
    'label_at': None,
    'facts': {'material': 'aluminium'},
}

#: The ladders the worlds use: name -> (builder, its settings).
LADDERS = {
    'step_alu_5': ('step', {'steps': 5, **STEP_ALU}),
    'step_alu_5_spreader_missing': (
        'step',
        {'steps': 5, **STEP_ALU, 'defects': ['spreader_missing']},
    ),
    'step_alu_5_step_bent': ('step', {'steps': 5, **STEP_ALU, 'defects': ['step_bent']}),
    'step_alu_5_corroded_taped': (
        'step',
        {'steps': 5, **STEP_ALU, 'rails': 'aluminium_worn', 'defects': ['corroded', 'tape_repair']},
    ),
    'step_fiberglass_6': ('step', {'steps': 6, **STEP_A}),
    'step_fiberglass_6_spreader_broken': (
        'step',
        {'steps': 6, **STEP_A, 'defects': ['spreader_broken', 'tagged_out']},
    ),
    'step_fiberglass_6_contaminated': ('step', {'steps': 6, **STEP_A, 'defects': ['contaminated']}),
    'step_fiberglass_6_step_cracked': ('step', {'steps': 6, **STEP_A, 'defects': ['step_cracked']}),
    'step_fiberglass_6_crushed': (
        'step',
        {'steps': 6, **STEP_A, 'rails': 'fiberglass_yellow', 'defects': ['fiberglass_crushed']},
    ),
    'step_fiberglass_6_unlocked': (
        'step',
        {'steps': 6, **STEP_A, 'defects': ['spreader_unlocked']},
    ),
    'step_fiberglass_5_blue_labels_peeled': (
        'step',
        {
            'steps': 5,
            **STEP_A,
            'rails': 'fiberglass_blue',
            'defects': ['labels_peeled', 'foot_worn'],
        },
    ),
    'step_fiberglass_6_folded': ('step', {'steps': 6, **STEP_A, 'folded': True}),
    'multi_alu_4x4': ('multi', {'rungs': 4}),
    'lean_fiberglass_yellow_6': ('lean_step', {'steps': 6}),
    'twin_rung_6': ('twin', {'rungs': 6}),
    'twin_rung_6_foot_missing': ('twin', {'rungs': 6, 'defects': ['foot_missing']}),
    'twin_rung_6_label_dirty': ('twin', {'rungs': 6}),
    'twin_rung_6_rung_missing': ('twin', {'rungs': 6, 'defects': ['rung_missing', 'rung_bent']}),
    'leaning_alu_12': ('leaning', {'rungs': 12}),
    'leaning_alu_10': ('leaning', {'rungs': 10}),
    'leaning_alu_10_stile_bent': ('leaning', {'rungs': 10, 'defects': ['stile_bent']}),
    'leaning_alu_12_dented': ('leaning', {'rungs': 12, 'defects': ['stile_dented', 'rung_loose']}),
    'podium_4': ('podium', {'steps': 4}),
    # 2 x 6 rungs: 2.85 m extended, its top on a 3 m wall at the worlds' 18 degree lean.
    'extension_fiberglass_2x6': (
        'extension',
        {'rungs': 6, 'rails': 'fiberglass_orange', 'profile': 'channel'},
    ),
    'extension_fiberglass_2x6_lock_missing': (
        'extension',
        {
            'rungs': 6,
            'rails': 'fiberglass_orange',
            'profile': 'channel',
            'defects': ['rung_lock_missing', 'shoe_pad_missing'],
        },
    ),
    'extension_alu_2x6_rail_bent': (
        'extension',
        {
            'rungs': 6,
            'rails': 'aluminium',
            'profile': 'box',
            'defects': ['rail_bent_foot', 'rope_missing'],
        },
    ),
    'polyhaven_sectioned': (
        'import_usd',
        {
            'file': 'models/ladder_sectioned_01/ladder_sectioned_01.usdc',
            'label_at': (0.31, 0.05, 1.1),
            'facts': {'material': 'aluminium'},
        },
    ),
    'polyhaven_wooden': (
        'import_usd',
        {
            'file': 'models/wooden_ladder/wooden_ladder.usdc',
            'label_at': None,
            'facts': {'material': 'holz'},
        },
    ),
    'sketchfab_fiberglass_step': (
        'import_gltf',
        {
            # Modelled in centimetres: 6 ft is 1.83 m.
            'file': 'sketchfab/fiberglass_step_ladder_6ft_new/scene.gltf',
            'scale': 0.01,
            'label_at': (0.19, -0.30, 1.0),
            'recolour': {'Top': 'plastic_yellow'},
            'facts': {'material': 'kunststoff'},
        },
    ),
    'reconstructed_step_alu_7': ('import_blend', RECONSTRUCTED),
    'reconstructed_step_alu_7_shoe_missing': (
        'import_blend',
        {**RECONSTRUCTED, 'drop': ('Orange extension shoe · FA',), 'defects': ['foot_missing']},
    ),
    'reconstructed_step_alu_7_strap_missing': (
        'import_blend',
        {
            **RECONSTRUCTED,
            'drop': ('Restraint webbing · N', 'Restraint webbing · F'),
            'defects': ['spreader_missing'],
        },
    ),
    'reconstructed_combi_alu_3x6': ('import_blend', RECONSTRUCTED_COMBI),
    'reconstructed_step_alu_2': ('import_blend', RECONSTRUCTED_STEP_2),
    'reconstructed_wood_double_10': ('import_blend', RECONSTRUCTED_WOOD),
    'reconstructed_platform_alu': ('import_blend', RECONSTRUCTED_PLATFORM),
}

#: Points a preview render closes in on (a defect's place), filled while a ladder is built.
FOCUS: list[Vector] = []


# --------------------------------------------------------------------------- basics
def reset_scene() -> None:
    bpy.ops.wm.read_factory_settings(use_empty=True)
    FOCUS.clear()


def image_node(nodes, path: Path, colour: bool):
    node = nodes.new('ShaderNodeTexImage')
    node.image = bpy.data.images.load(str(path), check_existing=True)
    node.image.colorspace_settings.name = 'sRGB' if colour else 'Non-Color'
    return node


def material(name: str) -> bpy.types.Material:
    """Return a material: kit textures (diffuse, roughness, normal) or a colour; overlays cut
    out."""
    mat = bpy.data.materials.get(name)
    if mat is not None:
        return mat
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    nodes, links = mat.node_tree.nodes, mat.node_tree.links
    bsdf = nodes['Principled BSDF']
    if name in OVERLAYS:
        image = image_node(nodes, KIT / f'{name}.png', True)
        links.new(image.outputs['Color'], bsdf.inputs['Base Color'])
        links.new(image.outputs['Alpha'], bsdf.inputs['Alpha'])
        bsdf.inputs['Roughness'].default_value = OVERLAYS[name]
        return mat
    spec = MATERIALS[name]
    bsdf.inputs['Metallic'].default_value = spec.get('metallic', 0.0)
    kit = spec.get('kit')
    if kit and (KIT / f'{kit}_diffuse.png').is_file():
        links.new(
            image_node(nodes, KIT / f'{kit}_diffuse.png', True).outputs['Color'],
            bsdf.inputs['Base Color'],
        )
        links.new(
            image_node(nodes, KIT / f'{kit}_roughness.png', False).outputs['Color'],
            bsdf.inputs['Roughness'],
        )
        normal_map = nodes.new('ShaderNodeNormalMap')
        links.new(
            image_node(nodes, KIT / f'{kit}_normal.png', False).outputs['Color'],
            normal_map.inputs['Color'],
        )
        links.new(normal_map.outputs['Normal'], bsdf.inputs['Normal'])
    else:
        bsdf.inputs['Base Color'].default_value = (*spec['colour'], 1.0)
        bsdf.inputs['Roughness'].default_value = spec['roughness']
    return mat


def box_uv(obj: bpy.types.Object, tile: float = TILE_M) -> None:
    """Map UVs in metres by each face's dominant local axis, the part's length along v."""
    mesh = obj.data
    uv = mesh.uv_layers[0] if mesh.uv_layers else mesh.uv_layers.new(name='UVMap')
    co = np.empty(len(mesh.vertices) * 3)
    mesh.vertices.foreach_get('co', co)
    co = co.reshape(-1, 3)
    # The long axis (the most extended) goes to v.
    long_axis = int(np.argmax(np.ptp(co, axis=0))) if len(co) else 2
    for poly in mesh.polygons:
        normal_axis = int(np.argmax(np.abs(np.asarray(poly.normal))))
        others = [a for a in range(3) if a != normal_axis]
        if long_axis in others:
            u_axis, v_axis = [a for a in others if a != long_axis][0], long_axis
        else:
            u_axis, v_axis = others
        for loop in poly.loop_indices:
            p = co[mesh.loops[loop].vertex_index]
            uv.data[loop].uv = (p[u_axis] / tile, p[v_axis] / tile)


def select_only(obj: bpy.types.Object) -> None:
    bpy.ops.object.select_all(action='DESELECT')
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj


def box(
    name: str,
    size,
    location=(0, 0, 0),
    rotation=(0, 0, 0),
    mat: str = 'aluminium',
    bevel: float = 0.003,
    cuts: int = 0,
) -> bpy.types.Object:
    """Add a bevelled box (size in metres, centred at location, Euler XYZ rotation in rad).

    ``cuts`` splits the box along its longest side, so it can bend or dent smoothly.
    """
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=location, rotation=rotation)
    obj = bpy.context.active_object
    obj.name = obj.data.name = name
    obj.scale = size
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    if cuts:
        axis = int(np.argmax(size))
        normal = Vector([1.0 if a == axis else 0.0 for a in range(3)])
        bm = bmesh.new()
        bm.from_mesh(obj.data)
        half = size[axis] / 2
        for i in range(1, cuts):
            bmesh.ops.bisect_plane(
                bm,
                geom=bm.verts[:] + bm.edges[:] + bm.faces[:],
                plane_co=normal * (-half + 2 * half * i / cuts),
                plane_no=normal,
            )
        bm.to_mesh(obj.data)
        bm.free()
    if bevel > 0:
        mod = obj.modifiers.new('bevel', 'BEVEL')
        mod.width = min(bevel, min(size) / 3)
        mod.segments = 2
        mod.limit_method = 'ANGLE'
        select_only(obj)
        bpy.ops.object.modifier_apply(modifier=mod.name)
    obj.data.materials.append(material(mat))
    select_only(obj)
    bpy.ops.object.shade_smooth_by_angle()
    return obj


def cylinder(
    name: str, radius: float, start, end, mat: str = 'aluminium', vertices: int = 20, cuts: int = 0
) -> bpy.types.Object:
    """Add a cylinder between two points; ``cuts`` splits it along its axis for bending."""
    a, b = Vector(start), Vector(end)
    direction = b - a
    bpy.ops.mesh.primitive_cylinder_add(
        radius=radius, depth=direction.length, vertices=vertices, location=(a + b) / 2
    )
    obj = bpy.context.active_object
    obj.name = obj.data.name = name
    if cuts:
        bm = bmesh.new()
        bm.from_mesh(obj.data)
        half = direction.length / 2
        for i in range(1, cuts):
            bmesh.ops.bisect_plane(
                bm,
                geom=bm.verts[:] + bm.edges[:] + bm.faces[:],
                plane_co=(0, 0, -half + 2 * half * i / cuts),
                plane_no=(0, 0, 1),
            )
        bm.to_mesh(obj.data)
        bm.free()
    obj.rotation_euler = direction.to_track_quat('Z', 'Y').to_euler()
    obj.data.materials.append(material(mat))
    select_only(obj)
    bpy.ops.object.shade_smooth_by_angle()
    return obj


def join(objs: list[bpy.types.Object], name: str) -> bpy.types.Object:
    """Join objects into the first one, under a name."""
    bpy.ops.object.select_all(action='DESELECT')
    for obj in objs:
        obj.select_set(True)
    bpy.context.view_layer.objects.active = objs[0]
    bpy.ops.object.join()
    obj = bpy.context.active_object
    obj.name = obj.data.name = name
    return obj


def deform(obj: bpy.types.Object, fn) -> None:
    """Move an object's vertices (local coordinates, an (n, 3) array) through fn."""
    co = np.empty(len(obj.data.vertices) * 3)
    obj.data.vertices.foreach_get('co', co)
    co = fn(co.reshape(-1, 3))
    obj.data.vertices.foreach_set('co', co.ravel())
    obj.data.update()


def place_along(obj: bpy.types.Object, bottom, top, across=(0.0, 1.0, 0.0)) -> None:
    """Put an object built along its local z (centred) between two points, its local y as close
    to ``across`` (the ladder's width) as the direction allows, so local x is its depth."""
    a, b = Vector(bottom), Vector(top)
    z = (b - a).normalized()
    y = Vector(across) - z * Vector(across).dot(z)
    if y.length < 1e-6:
        y = Vector((1.0, 0.0, 0.0)) - z * z.x
    y.normalize()
    x = y.cross(z)
    obj.matrix_world = Matrix.Translation((a + b) / 2) @ Matrix((x, y, z)).transposed().to_4x4()
    # Later parts read this one's matrix_world.
    bpy.context.view_layer.update()


def rail(
    name: str,
    bottom,
    top,
    depth: float,
    width: float,
    mat: str,
    profile: str = 'box',
    inward: float = 0.0,
    cuts: int = 40,
) -> bpy.types.Object:
    """Add a rail from bottom to top: a bevelled box or a C-channel open towards ``inward`` (y).

    Local axes: x across the ladder's depth, y across its width, z along the rail.
    """
    length = (Vector(top) - Vector(bottom)).length
    if profile == 'channel':
        t = 0.0045
        web_y = -math.copysign(1.0, inward) * (width / 2 - t / 2) if inward else 0.0
        parts = [
            box(f'{name}_web', (depth, t, length), (0, web_y, 0), mat=mat, bevel=0.0015, cuts=cuts)
        ]
        for sx in (-1, 1):
            parts.append(
                box(
                    f'{name}_flange{sx:+d}',
                    (t, width, length),
                    (sx * (depth / 2 - t / 2), 0, 0),
                    mat=mat,
                    bevel=0.0015,
                    cuts=cuts,
                )
            )
        obj = join(parts, name)
        select_only(obj)
        bpy.ops.object.transform_apply(location=True, rotation=False, scale=False)
    else:
        obj = box(name, (depth, width, length), mat=mat, bevel=0.004, cuts=cuts)
    place_along(obj, bottom, top)
    return obj


def plane(
    name: str, centre, normal, up, size_u: float, size_v: float, mat: str, offset: float = 0.0015
) -> bpy.types.Object:
    """Add a textured quad (UV 0 to 1) facing along normal, its v along up, lifted off a surface."""
    n, u_dir = Vector(normal).normalized(), Vector(up).normalized()
    side = u_dir.cross(n).normalized()
    up_dir = n.cross(side).normalized()
    bpy.ops.mesh.primitive_plane_add(size=1.0)
    obj = bpy.context.active_object
    obj.name = obj.data.name = name
    obj.scale = (size_u, size_v, 1.0)
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    rot = Matrix((side, up_dir, n)).transposed().to_4x4()
    obj.matrix_world = Matrix.Translation(Vector(centre) + n * offset) @ rot
    obj.data.materials.append(material(mat))
    return obj


def label(at, normal_yaw: float) -> bpy.types.Object:
    """Add the 60 x 90 mm label quad (UV 0 to 1) at a point, facing along a yaw."""
    bpy.ops.mesh.primitive_plane_add(
        size=1.0, location=at, rotation=(math.pi / 2, 0, normal_yaw + math.pi / 2)
    )
    obj = bpy.context.active_object
    obj.name = 'label'
    obj.data.name = 'label_mesh'
    obj.scale = (0.06, 0.09, 1.0)
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    obj.data.materials.append(material('label'))
    return obj


def stick_label(centre, normal, along) -> bpy.types.Object:
    """Add the 60 x 90 mm label (UV 0 to 1) flat on a surface at a point of it, facing along its
    outward normal, its long side along a part's axis."""
    n = Vector(normal).normalized()
    up = Vector(along) - n * Vector(along).dot(n)
    obj = plane('label', centre, n, up if up.z >= 0 else -up, 0.06, 0.09, 'label')
    obj.data.name = 'label_mesh'
    # The label gets a review close-up after the defects'.
    FOCUS.append(Vector(centre))
    return obj


def part_axis(obj: bpy.types.Object, near=None, radius: float = 0.3) -> Vector:
    """Return a part's long axis, pointing up: its vertices' principal direction (those within
    radius, m, of a point if at least three are), else the world's z."""
    co = np.array([obj.matrix_world @ v.co for v in obj.data.vertices])
    if near is not None:
        close = co[np.linalg.norm(co - np.asarray(near), axis=1) < radius]
        co = close if len(close) >= 3 else co
    axis = Vector(np.linalg.svd(co - co.mean(axis=0), full_matrices=False)[2][0])
    axis = axis if axis.z >= 0 else -axis
    # A cluster of rung and stile vertices can point across: then the stile is taken as upright.
    return axis if axis.z > 0.5 else Vector((0.0, 0.0, 1.0))


def label_on(stile: bpy.types.Object, fraction: float, outward) -> bpy.types.Object:
    """Stick the label on a stile's face that looks along ``outward`` (world), its centre at a
    fraction of the stile's length from the bottom."""
    co = np.array([stile.matrix_world @ v.co for v in stile.data.vertices])
    axis = part_axis(stile)
    a = np.asarray(axis)
    along = co @ a
    mid = co.mean(axis=0)
    centre = mid + (along.min() + fraction * (along.max() - along.min()) - mid @ a) * a
    n = Vector(outward) - axis * axis.dot(Vector(outward))
    n.normalize()
    band = co[np.abs(along - centre @ a) < 0.06]
    face = float(((band - centre) @ np.asarray(n)).max())
    return stick_label(Vector(centre) + n * face, n, axis)


def label_near(point, along=None) -> bpy.types.Object | None:
    """Stick the label on the mesh surface nearest a point: a downloaded ladder's stile, its long
    side along the part's axis, or along ``along`` (world) when given: a step's front."""
    best = None
    for obj in [o for o in bpy.context.scene.objects if o.type == 'MESH']:
        found, local, normal, _ = obj.closest_point_on_mesh(
            obj.matrix_world.inverted() @ Vector(point)
        )
        if not found:
            continue
        hit = obj.matrix_world @ local
        if best is None or (hit - Vector(point)).length < best[0]:
            world_normal = (obj.matrix_world.to_3x3().inverted().transposed() @ normal).normalized()
            best = ((hit - Vector(point)).length, obj, hit, world_normal)
    if best is None:
        return None
    _, obj, hit, normal = best
    return stick_label(hit, normal, Vector(along) if along is not None else part_axis(obj, hit))


def foot(name: str, location, mat: str) -> bpy.types.Object:
    return box(name, (0.09, 0.07, 0.045), (location[0], location[1], 0.0225), mat=mat, bevel=0.008)


def boot(
    name: str, location, depth: float, width: float, mat: str, pad: bool = True, worn: bool = False
) -> list[bpy.types.Object]:
    """A moulded boot around a rail foot with its rubber pad (Werner type A)."""
    parts = [
        box(
            f'boot_{name}',
            (depth + 0.014, width + 0.014, 0.11),
            (location[0], location[1], 0.065),
            mat=mat,
            bevel=0.006,
        )
    ]
    if pad:
        thickness = 0.004 if worn else 0.012
        parts.append(
            box(
                f'pad_{name}',
                (depth + 0.02, width + 0.03, thickness),
                (location[0], location[1], thickness / 2),
                mat='rubber',
                bevel=0.002,
            )
        )
        if worn:
            FOCUS.append(Vector((location[0], location[1], 0.03)))
    return parts


def decal(name: str, kind: str, centre, normal, up, size: float) -> bpy.types.Object:
    """A decal of the kit (decal_<kind>) on a surface; its place becomes a focus point."""
    FOCUS.append(Vector(centre))
    return plane(f'decal_{name}', centre, normal, up, size, size, f'decal_{kind}')


def add_spreader(
    name: str, a, b, kind: str, broken: bool = False, unlocked: bool = False
) -> list[bpy.types.Object]:
    """A spreader: a strap, or two aluminium braces hinged in the middle (Werner type A).

    Broken: snapped at the hinge, each half hanging; unlocked: the hinge folded upwards.
    """
    a, b = Vector(a), Vector(b)
    if kind == 'strap_red':
        if broken:
            return [
                rail(f'{name}_{i}', p, p + Vector((0, 0, -0.18)), 0.004, 0.03, 'strap_red', cuts=0)
                for i, p in enumerate((a, b))
            ]
        return [rail(name, a, b, 0.004, 0.03, 'strap_red', cuts=0)]
    middle = (a + b) / 2 + Vector((0.0, 0.0, 0.09 if unlocked else 0.0))
    if broken:
        FOCUS.append(middle)
        half = (middle - a).length * 0.95
        parts = []
        for i, pivot in enumerate((a, b)):
            end = pivot + Vector((0.0, 0.0, -half)) + (middle - pivot) * 0.15
            parts.append(rail(f'{name}_{i}', pivot, end, 0.006, 0.022, kind, cuts=0))
        return parts
    if unlocked:
        FOCUS.append(middle)
    parts = [
        rail(f'{name}_front', a, middle, 0.006, 0.022, kind, cuts=0),
        rail(f'{name}_rear', middle, b, 0.006, 0.022, kind, cuts=0),
        cylinder(
            f'{name}_hinge',
            0.009,
            middle - Vector((0, 0.008, 0)),
            middle + Vector((0, 0.008, 0)),
            'steel',
            vertices=12,
        ),
    ]
    return parts


def sag(obj: bpy.types.Object, axis: int, amount: float, down: int = 2) -> None:
    """Sag a part along its local ``axis`` (it spans the axis); ``amount`` metres at its middle."""

    def fn(co):
        span = np.ptp(co[:, axis]) / 2 or 1.0
        mid = (co[:, axis].max() + co[:, axis].min()) / 2
        co[:, down] -= amount * np.clip(1 - ((co[:, axis] - mid) / span) ** 2, 0, 1)
        return co

    deform(obj, fn)


def dent(obj: bpy.types.Object, z: float, radius: float, depth: float, axis: int = 1) -> None:
    """Dent a rail (local z along it) at local height z, pushing the +axis face in."""

    def fn(co):
        near = np.abs(co[:, 2] - z) < radius
        face = co[:, axis] > co[:, axis].max() - 0.006
        w = np.cos(np.clip((co[:, 2] - z) / radius, -1, 1) * math.pi / 2) ** 2
        co[near & face, axis] -= depth * w[near & face]
        return co

    deform(obj, fn)


def bend(
    obj: bpy.types.Object, z0: float, angle: float, below: bool = False, axis: int = 0
) -> None:
    """Bend a rail (local z along it) at local height z0 by angle (rad) along local ``axis``."""

    def fn(co):
        d = (z0 - co[:, 2]) if below else (co[:, 2] - z0)
        part = d > 0
        co[part, axis] += np.tan(angle) * d[part]
        return co

    deform(obj, fn)


# --------------------------------------------------------------------------- builders
def step_with_braces(
    i: int, x: float, z: float, w: float, depth: float, defects, rail_depth: float, side_out: float
) -> list[bpy.types.Object]:
    """A ribbed step with its nosing, two braces under it and rivets on the rails."""
    name = f'step_{i}'
    parts = []
    if 'step_missing' in defects and i == 3:
        FOCUS.append(Vector((x, 0.0, z)))
        return parts
    if 'step_cracked' in defects and i == 3:
        # Split 9 cm from the left rail; the long piece sags 5 degrees from the crack.
        crack_y = w / 2 - 0.09
        short = box(f'{name}_a', (depth, 0.09, 0.022), (x, crack_y + 0.045, z), mat='tread')
        long_w = w - 0.09 - 0.004
        long_piece = box(f'{name}_b', (depth, long_w, 0.022), (0, 0, 0), mat='tread', cuts=0)
        long_piece.location = (
            x,
            crack_y - 0.002 - long_w / 2 * math.cos(math.radians(5)),
            z - long_w / 2 * math.sin(math.radians(5)),
        )
        long_piece.rotation_euler = (math.radians(-5), 0, 0)
        parts += [short, long_piece]
        parts.append(
            decal(f'{name}_crack', 'crack', (x, crack_y, z + 0.0115), (0, 0, 1), (1, 0, 0), 0.1)
        )
    else:
        tread = box(name, (depth, w, 0.022), (x, 0.0, z), mat='tread', cuts=12)
        if 'step_bent' in defects and i == 2:
            sag(tread, axis=1, amount=0.03)
            FOCUS.append(Vector((x, 0.0, z)))
        parts.append(tread)
    parts.append(
        box(
            f'{name}_nosing',
            (0.012, w, 0.032),
            (x + depth / 2, 0.0, z - 0.004),
            mat='aluminium',
            bevel=0.002,
        )
    )
    for side in (-1, 1):
        y = side * (w / 2 - 0.012)
        parts.append(
            rail(
                f'{name}_brace_{"L" if side > 0 else "R"}',
                (x - depth / 2 + 0.01, y, z - 0.008),
                (x + depth / 2 - 0.005, y, z - 0.11),
                0.004,
                0.018,
                'aluminium',
                cuts=0,
            )
        )
        for dx in (-0.025, 0.025):
            parts.append(
                cylinder(
                    f'{name}_rivet_{side:+d}_{dx:+.3f}',
                    0.0045,
                    (x + dx, side * (w / 2 + side_out), z - 0.004),
                    (x + dx, side * (w / 2 + side_out + 0.003), z - 0.004),
                    'steel',
                    vertices=10,
                )
            )
    return parts


def build_step(
    steps: int,
    rails: str,
    cap: str,
    feet: str,
    spreader: str,
    profile: str = 'box',
    folded: bool = False,
    defects=(),
) -> None:
    """A single-sided step ladder: steps on the front frame, a braced rear frame, a top cap.

    Folded: the rear frame closed against the front one, the spreaders hanging folded.
    """
    defects = list(defects)
    pitch = 0.27 if profile == 'channel' else 0.25
    height = steps * pitch + 0.12
    width_bottom, width_top = 0.56, 0.38
    rail_depth, rail_width = (0.076, 0.03) if profile == 'channel' else (0.06, 0.025)
    front_x = 0.30 + 0.035 * steps
    rear_x = -(0.26 + 0.035 * steps) * (0.62 if 'spreader_unlocked' in defects else 1.0)
    rear_top_x = -0.06
    if folded:
        rear_x, rear_top_x = front_x - 0.09, 0.06 - 0.09
    rail_mat = rails
    rail_objs = {}
    for side in (-1, 1):
        s = 'L' if side > 0 else 'R'
        rail_objs[f'front_{s}'] = rail(
            f'front_rail_{s}',
            (front_x, side * width_bottom / 2, 0.02),
            (0.06, side * width_top / 2, height),
            rail_depth,
            rail_width,
            rail_mat,
            profile,
            inward=-side,
        )
        rail_objs[f'rear_{s}'] = rail(
            f'rear_rail_{s}',
            (rear_x, side * width_bottom / 2, 0.02),
            (rear_top_x, side * width_top / 2, height - 0.03),
            rail_depth * 0.7,
            rail_width,
            rail_mat,
            profile,
            inward=-side,
        )
    front_len = (
        Vector((front_x, width_bottom / 2, 0.02)) - Vector((0.06, width_top / 2, height))
    ).length
    for i in range(1, steps + 1):
        z = i * pitch
        t = z / height
        x = front_x + t * (0.06 - front_x)
        w = width_bottom + t * (width_top - width_bottom) - rail_width
        step_with_braces(
            i,
            x - 0.015,
            z,
            w,
            0.09 if profile == 'channel' else 0.08,
            defects,
            rail_depth,
            rail_width / 2,
        )
    # The rear frame: two horizontal braces and a cross brace between them.
    rear_points = []
    for i, z in enumerate((0.3, 0.75 * height)):
        t = z / height
        x = rear_x + t * (rear_top_x - rear_x)
        w = width_bottom + t * (width_top - width_bottom) - rail_width
        box(f'rear_brace_{i + 1}', (0.02, w, 0.024), (x, 0.0, z), mat='aluminium', bevel=0.002)
        rear_points.append((x, w, z))
    (x1, w1, z1), (x2, w2, z2) = rear_points
    rail('rear_cross_1', (x1, -w1 / 2, z1), (x2, w2 / 2, z2), 0.004, 0.02, 'aluminium', cuts=0)
    rail('rear_cross_2', (x1, w1 / 2, z1), (x2, -w2 / 2, z2), 0.004, 0.02, 'aluminium', cuts=0)
    # The top cap: moulded, with a tool slot and a tray.
    box('top_cap', (0.26, width_top + 0.08, 0.055), (0.0, 0.0, height + 0.02), mat=cap, bevel=0.012)
    box(
        'top_cap_slot',
        (0.05, 0.16, 0.012),
        (0.03, 0.07, height + 0.044),
        mat='plastic_black',
        bevel=0.002,
    )
    box(
        'top_cap_tray',
        (0.09, 0.12, 0.012),
        (-0.05, -0.08, height + 0.044),
        mat='plastic_black',
        bevel=0.002,
    )
    for name, x, y in (
        ('FL', front_x, width_bottom / 2),
        ('FR', front_x, -width_bottom / 2),
        ('RL', rear_x, width_bottom / 2),
        ('RR', rear_x, -width_bottom / 2),
    ):
        if 'foot_missing' in defects and name == 'RL':
            FOCUS.append(Vector((x, y, 0.05)))
            continue
        if profile == 'channel':
            boot(
                name,
                (x, y),
                rail_depth if name[0] == 'F' else rail_depth * 0.7,
                rail_width,
                feet,
                worn='foot_worn' in defects and name == 'FR',
            )
        else:
            foot(f'foot_{name}', (x, y, 0.0), feet)
    if 'spreader_missing' in defects:
        FOCUS.append(Vector((0.0, width_bottom / 2, 0.55 * height)))
    elif folded:
        # Folded spreaders hang from their front pivots along the closed frames.
        z = 0.55 * height
        t = z / height
        for side in (-1, 1):
            y = side * (width_bottom + t * (width_top - width_bottom)) / 2
            xf = front_x + t * (0.06 - front_x) - 0.045
            rail(
                f'spreader_{"L" if side > 0 else "R"}',
                (xf, y, z),
                (xf + 0.02, y, z - 0.2),
                0.006,
                0.022,
                spreader if spreader != 'strap_red' else 'strap_red',
                cuts=0,
            )
    else:
        z = 0.55 * height
        t = z / height
        for side in (-1, 1):
            y = side * (width_bottom + t * (width_top - width_bottom)) / 2
            xf = front_x + t * (0.06 - front_x)
            xr = rear_x + t * (rear_top_x - rear_x)
            add_spreader(
                f'spreader_{"L" if side > 0 else "R"}',
                (xf - 0.03, y, z),
                (xr + 0.02, y, z),
                spreader,
                broken='spreader_broken' in defects and side > 0,
                unlocked='spreader_unlocked' in defects,
            )
    # Rail damage.
    front_l, front_r = rail_objs['front_L'], rail_objs['front_R']
    if 'fiberglass_crushed' in defects:
        dent(front_l, z=0.85 - front_len / 2, radius=0.06, depth=0.012, axis=0)
        p = front_l.matrix_world @ Vector((rail_depth / 2, 0.0, 0.85 - front_len / 2))
        decal(
            'crushed',
            'crushed_fibres',
            p,
            front_l.matrix_world.to_3x3() @ Vector((1, 0, 0)),
            front_l.matrix_world.to_3x3() @ Vector((0, 0, 1)),
            0.12,
        )
    if 'stile_dented' in defects:
        dent(front_r, z=0.7 - front_len / 2, radius=0.08, depth=0.015, axis=0)
    if 'rail_bent_foot' in defects:
        bend(front_l, z0=0.3 - front_len / 2, angle=math.radians(10), below=True, axis=1)
        FOCUS.append(front_l.matrix_world @ Vector((0, 0, 0.15 - front_len / 2)))
    # Labels: the warning strip on the left front rail's outer face, the duty plate on the rear
    # rail.
    out_l = front_l.matrix_world.to_3x3() @ Vector((0, 1, 0))
    along = front_l.matrix_world.to_3x3() @ Vector((0, 0, 1))
    if 'labels_missing' not in defects:
        strip = (
            'print_warning_strip_peeled' if 'labels_peeled' in defects else 'print_warning_strip'
        )
        centre = front_l.matrix_world @ Vector((0.0, rail_width / 2, 0.95 - front_len / 2))
        plane('print_warning_strip', centre, out_l, along, 0.04, 0.4, strip)
        if 'labels_peeled' in defects:
            FOCUS.append(Vector(centre))
        rear_l = rail_objs['rear_L']
        plane(
            'print_duty_plate',
            rear_l.matrix_world @ Vector((0.0, rail_width / 2, 0.0)),
            rear_l.matrix_world.to_3x3() @ Vector((0, 1, 0)),
            rear_l.matrix_world.to_3x3() @ Vector((0, 0, 1)),
            0.06,
            0.12,
            'print_duty_plate',
        )
    else:
        FOCUS.append(front_l.matrix_world @ Vector((0.0, rail_width / 2, 0.95 - front_len / 2)))
    if 'contaminated' in defects:
        for i in (2, 3):
            z = i * pitch
            t = z / height
            x = front_x + t * (0.06 - front_x) - 0.015
            decal(f'oil_{i}', 'oil', (x, 0.04 * (i - 2.5), z + 0.0115), (0, 0, 1), (1, 0, 0), 0.16)
        centre = front_r.matrix_world @ Vector((rail_depth / 2, 0.0, 0.6 - front_len / 2))
        decal(
            'paint',
            'paint_white',
            centre,
            front_r.matrix_world.to_3x3() @ Vector((1, 0, 0)),
            front_r.matrix_world.to_3x3() @ Vector((0, 0, 1)),
            0.14,
        )
        decal(
            'mud',
            'mud',
            (front_x - 0.015 - 1 * pitch / height * (front_x - 0.06), -0.12, pitch + 0.0115),
            (0, 0, 1),
            (1, 0, 0),
            0.18,
        )
    if 'corroded' in defects:
        for i, zc in enumerate((0.45, 1.0)):
            centre = front_l.matrix_world @ Vector((rail_depth / 2, 0.0, zc - front_len / 2))
            decal(
                f'corrosion_{i}',
                'corrosion',
                centre,
                front_l.matrix_world.to_3x3() @ Vector((1, 0, 0)),
                front_l.matrix_world.to_3x3() @ Vector((0, 0, 1)),
                0.1,
            )
    if 'tape_repair' in defects:
        sleeve = box(
            'tape_repair',
            (rail_depth + 0.008, rail_width + 0.008, 0.09),
            mat='duct_tape',
            bevel=0.002,
        )
        sleeve.matrix_world = front_r.matrix_world @ Matrix.Translation(
            (0, 0, 0.75 - front_len / 2)
        )
        FOCUS.append(sleeve.matrix_world.translation.copy())
    if 'tagged_out' in defects:
        z = 3 * pitch
        t = z / height
        x = front_x + t * (0.06 - front_x)
        hole = Vector((x + 0.03, 0.08, z - 0.03))
        cylinder('tag_cord', 0.0012, (x + 0.03, 0.08, z), hole + Vector((0, 0, -0.04)), 'rope', 6)
        plane(
            'tag_do_not_use',
            hole + Vector((0, 0, -0.04 - 0.07)),
            (1, 0, 0),
            (0, 0, 1),
            0.075,
            0.14,
            'print_tag_do_not_use',
            offset=0.0,
        )
        FOCUS.append(hole + Vector((0, 0, -0.1)))
    label_on(front_r, 0.62, (0.0, -1.0, 0.0))


def build_twin(rungs: int, defects=()) -> None:
    """A double-sided rung ladder (Sprossenstehleiter): D-rungs on both frames, a hinge cap."""
    pitch = 0.28
    height = rungs * pitch + 0.1
    width_bottom, width_top = 0.50, 0.34
    spread = 0.22 + 0.04 * rungs
    stiles = {}
    for frame, sign in (('front', 1), ('rear', -1)):
        for side in (-1, 1):
            stiles[frame, side] = rail(
                f'{frame}_stile_{"L" if side > 0 else "R"}',
                (sign * spread, side * width_bottom / 2, 0.02),
                (sign * 0.05, side * width_top / 2, height),
                0.06,
                0.025,
                'aluminium',
            )
        for i in range(rungs):
            z = (i + 1) * pitch - 0.05
            t = z / height
            x = sign * (spread + t * (0.05 - spread))
            w = width_bottom + t * (width_top - width_bottom)
            if frame == 'front' and 'rung_missing' in defects and i == 2:
                FOCUS.append(Vector((x, 0, z)))
                continue
            rung = cylinder(
                f'{frame}_rung_{i + 1}',
                0.015,
                (x, -w / 2, z),
                (x, w / 2, z),
                'aluminium_dull',
                cuts=16 if i == 3 else 0,
            )
            if frame == 'front' and 'rung_bent' in defects and i == 3:
                sag(rung, axis=2, amount=0.025, down=0)
                FOCUS.append(Vector((x, 0, z)))
    box(
        'hinge_cap',
        (0.16, width_top + 0.08, 0.07),
        (0.0, 0.0, height + 0.025),
        mat='plastic_black',
        bevel=0.012,
    )
    for name, x, y in (
        ('foot_FL', spread, width_bottom / 2),
        ('foot_FR', spread, -width_bottom / 2),
        ('foot_RL', -spread, width_bottom / 2),
        ('foot_RR', -spread, -width_bottom / 2),
    ):
        if 'foot_missing' in defects and name == 'foot_FL':
            FOCUS.append(Vector((x, y, 0.05)))
            continue
        foot(name, (x, y, 0.0), 'rubber')
    z = 0.5 * height
    for side in (-1, 1):
        y = side * (width_bottom + 0.5 * (width_top - width_bottom)) / 2
        x = spread + 0.5 * (0.05 - spread)
        add_spreader(f'spreader_{"L" if side > 0 else "R"}', (x, y, z), (-x, y, z), 'strap_red')
    label_on(stiles['front', -1], 0.6, (0.0, -1.0, 0.0))


def build_leaning(rungs: int, defects=()) -> None:
    """A lean-to ladder (Anlegeleiter), upright in the y-z plane, with its stabiliser bar.

    The world file tilts it against a wall (about 18 degrees from vertical for 70 to 75 degrees).
    """
    pitch = 0.28
    length = rungs * pitch + 0.15
    width = 0.42
    for side in (-1, 1):
        name = f'stile_{"L" if side > 0 else "R"}'
        if 'stile_bent' in defects and side > 0:
            # Bent at 0.9 m: the lower part stays, the upper part kinks 7 degrees sideways.
            knee = Vector((0.0, side * width / 2, 0.9))
            rail(f'{name}_lower', (0.0, side * width / 2, 0.08), knee, 0.07, 0.025, 'aluminium')
            top = knee + Vector(
                (0.0, side * math.sin(math.radians(7)), math.cos(math.radians(7)))
            ) * (length - 0.9)
            rail(f'{name}_upper', knee, top, 0.07, 0.025, 'aluminium')
            FOCUS.append(knee)
        else:
            obj = rail(
                name,
                (0.0, side * width / 2, 0.08),
                (0.0, side * width / 2, length),
                0.07,
                0.025,
                'aluminium',
                cuts=80,
            )
            if 'stile_dented' in defects and side < 0:
                dent(obj, z=1.3 - (length - 0.08) / 2 - 0.08, radius=0.07, depth=0.02, axis=0)
                FOCUS.append(Vector((0.035, side * width / 2, 1.3)))
    for i in range(rungs):
        z = 0.08 + (i + 1) * pitch - 0.1
        a, b = Vector((0.0, -width / 2, z)), Vector((0.0, width / 2, z))
        if 'rung_loose' in defects and i == 3:
            # Loose at its left end: dropped 2.5 cm and turned.
            b = b + Vector((0.01, 0.0, -0.025))
            FOCUS.append((a + b) / 2)
        cylinder(f'rung_{i + 1}', 0.015, a, b, 'aluminium_dull')
    # The stabiliser bar (Traverse) EN 131 asks for above 3 m: 0.9 m wide.
    box('traverse', (0.06, 0.9, 0.035), (0.0, 0.0, 0.05), mat='aluminium')
    for name, y in (('foot_L', 0.43), ('foot_R', -0.43)):
        foot(name, (0.0, y, 0.0), 'rubber')
    for name, y in (('cap_L', width / 2), ('cap_R', -width / 2)):
        box(name, (0.075, 0.03, 0.05), (0.0, y, length + 0.02), mat='plastic_grey', bevel=0.008)
    plane(
        'print_warning_strip',
        (0.0, width / 2 + 0.0125, 0.7),
        (0, 1, 0),
        (0, 0, 1),
        0.04,
        0.4,
        'print_warning_strip',
    )
    label((0.0, width / 2 + 0.014, 1.15), math.pi / 2)


def build_multi(rungs: int, defects=()) -> None:
    """A multi-position ladder (Werner type F) in A-frame mode: two aluminium sections with flat
    D-rungs, flared at the base, joined at the top by two locking hinges."""
    pitch = 0.29
    height = rungs * pitch + 0.12
    spread = 0.24 + 0.045 * rungs
    width_bottom, width_top = 0.62, 0.40
    rails = {}
    for frame, sign in (('front', 1), ('rear', -1)):
        for side in (-1, 1):
            rails[frame, side] = rail(
                f'{frame}_rail_{"L" if side > 0 else "R"}',
                (sign * spread, side * width_bottom / 2, 0.03),
                (sign * 0.07, side * width_top / 2, height),
                0.065,
                0.028,
                'aluminium',
            )
        for i in range(rungs):
            z = (i + 1) * pitch - 0.04
            t = z / height
            x = sign * (spread + t * (0.07 - spread))
            w = width_bottom + t * (width_top - width_bottom) - 0.03
            box(f'{frame}_rung_{i + 1}', (0.032, w, 0.03), (x, 0.0, z), mat='tread', bevel=0.004)
    for side in (-1, 1):
        y = side * (width_top / 2 + 0.03)
        cylinder(
            f'hinge_{"L" if side > 0 else "R"}',
            0.06,
            (0.0, y - 0.012, height + 0.02),
            (0.0, y + 0.012, height + 0.02),
            'plastic_black',
            vertices=32,
        )
        cylinder(
            f'hinge_knob_{"L" if side > 0 else "R"}',
            0.022,
            (0.0, y + side * 0.012, height + 0.02),
            (0.0, y + side * 0.04, height + 0.02),
            'plastic_yellow',
            vertices=16,
        )
    for name, x, y in (
        ('FL', spread, width_bottom / 2),
        ('FR', spread, -width_bottom / 2),
        ('RL', -spread, width_bottom / 2),
        ('RR', -spread, -width_bottom / 2),
    ):
        if 'foot_missing' in defects and name == 'FL':
            FOCUS.append(Vector((x, y, 0.05)))
            continue
        foot(f'foot_{name}', (x, y, 0.0), 'plastic_black')
    plane(
        'print_warning_strip',
        (
            spread + 0.55 * (0.07 - spread),
            width_bottom / 2 + 0.015 - 0.55 * (width_bottom - width_top) / 2,
            0.55 * height,
        ),
        (0, 1, 0),
        (0, 0, 1),
        0.04,
        0.4,
        'print_warning_strip',
    )
    label_on(rails['front', -1], 0.62, (0.0, -1.0, 0.0))


def build_lean_step(steps: int, defects=()) -> None:
    """A fibreglass lean ladder (Werner type G): yellow C-channel rails with steps, a V-shaped top
    that rests on a wall or post, boots at the foot; upright in the x-z plane, steps facing +x.
    The world file leans it (about 15 degrees from vertical)."""
    pitch = 0.30
    length = steps * pitch + 0.2
    width_bottom, width_top = 0.50, 0.40
    rails = {
        side: rail(
            f'rail_{"L" if side > 0 else "R"}',
            (0.0, side * width_bottom / 2, 0.02),
            (0.0, side * width_top / 2, length),
            0.076,
            0.03,
            'fiberglass_yellow',
            'channel',
            inward=-side,
        )
        for side in (-1, 1)
    }
    for i in range(1, steps + 1):
        z = i * pitch
        t = z / length
        w = width_bottom + t * (width_top - width_bottom) - 0.03
        if 'step_missing' in defects and i == 3:
            FOCUS.append(Vector((0.0, 0.0, z)))
            continue
        box(f'step_{i}', (0.08, w, 0.022), (0.0, 0.0, z), mat='tread', cuts=0)
    # The V-shaped top bracket with its rubber pads.
    for side in (-1, 1):
        box(
            f'top_bracket_{"L" if side > 0 else "R"}',
            (0.16, 0.03, 0.12),
            (-0.06, side * (width_top / 2 - 0.06), length - 0.02),
            (0.0, 0.0, side * math.radians(35)),
            mat='plastic_black',
            bevel=0.006,
        )
        box(
            f'top_pad_{"L" if side > 0 else "R"}',
            (0.03, 0.035, 0.12),
            (-0.14, side * (width_top / 2 - 0.11), length - 0.02),
            mat='rubber',
            bevel=0.004,
        )
    for side in (-1, 1):
        boot(
            'L' if side > 0 else 'R',
            (0.0, side * width_bottom / 2),
            0.076,
            0.03,
            'plastic_yellow',
            worn='foot_worn' in defects and side > 0,
        )
    plane(
        'print_warning_strip',
        (0.0, width_bottom / 2 + 0.015 - 0.4 / length * 0.05, 0.9),
        (0, 1, 0),
        (0, 0, 1),
        0.04,
        0.4,
        'print_warning_strip',
    )
    label_on(rails[-1], 1.2 / length, (0.0, -1.0, 0.0))


def build_podium(steps: int) -> None:
    """A podium ladder (Podestleiter): steps to a platform with a guard rail all round."""
    pitch = 0.24
    platform_z = steps * pitch
    width = 0.55
    front_x, rear_x = 0.55 + 0.04 * steps, -0.45
    front = {}
    for side in (-1, 1):
        y = side * width / 2
        front[side] = rail(
            f'front_stile_{"L" if side > 0 else "R"}',
            (front_x, y, 0.02),
            (0.25, y, platform_z),
            0.07,
            0.03,
            'aluminium',
        )
        rail(
            f'rear_stile_{"L" if side > 0 else "R"}',
            (rear_x, y, 0.02),
            (-0.2, y, platform_z),
            0.06,
            0.03,
            'aluminium',
        )
        # The guard rail posts and hand rails, 1.0 m above the platform.
        for x in (0.22, -0.18):
            cylinder(
                f'post_{x:+.2f}_{side:+d}',
                0.016,
                (x, y, platform_z),
                (x, y, platform_z + 1.0),
                'aluminium',
            )
        cylinder(
            f'rail_{side:+d}',
            0.016,
            (0.22, y, platform_z + 1.0),
            (-0.18, y, platform_z + 1.0),
            'aluminium',
        )
        cylinder(
            f'knee_rail_{side:+d}',
            0.014,
            (0.22, y, platform_z + 0.5),
            (-0.18, y, platform_z + 0.5),
            'aluminium',
        )
    cylinder(
        'rail_back',
        0.016,
        (-0.18, -width / 2, platform_z + 1.0),
        (-0.18, width / 2, platform_z + 1.0),
        'aluminium',
    )
    for i in range(steps - 1):
        z = (i + 1) * pitch
        t = z / platform_z
        x = front_x + t * (0.25 - front_x)
        box(f'step_{i + 1}', (0.12, width - 0.06, 0.03), (x - 0.03, 0.0, z), mat='tread')
    box('platform', (0.45, width - 0.04, 0.035), (0.02, 0.0, platform_z), mat='tread')
    box(
        'toe_board',
        (0.42, 0.012, 0.1),
        (0.0, width / 2 - 0.01, platform_z + 0.06),
        mat='plastic_yellow',
    )
    for name, x, y in (
        ('foot_FL', front_x, width / 2),
        ('foot_FR', front_x, -width / 2),
        ('foot_RL', rear_x, width / 2),
        ('foot_RR', rear_x, -width / 2),
    ):
        foot(name, (x, y, 0.0), 'rubber')
    label_on(front[-1], 0.55, (0.0, -1.0, 0.0))


def build_extension(rungs: int, rails: str, profile: str, defects=()) -> None:
    """A two-section extension ladder (Werner types D and E), upright in the y-z plane.

    The fly section runs on the climbing side (-x) of the base, 1 m of overlap, locked on a base
    rung by two rung locks, raised by a rope over a pulley; swivel shoes with pads at the base.
    The world file tilts it against a wall like the lean-to ladders.
    """
    pitch = 0.30
    base_len = rungs * pitch + 0.15
    fly_len = rungs * pitch + 0.1
    fly_z0 = base_len - 1.0
    base_w, fly_w = 0.48, 0.40
    depth, width = (0.084, 0.03) if profile == 'channel' else (0.07, 0.025)
    fly_x = -0.085
    rails_obj = {}
    for side in (-1, 1):
        s = 'L' if side > 0 else 'R'
        rails_obj[s] = rail(
            f'base_rail_{s}',
            (0.0, side * base_w / 2, 0.09),
            (0.0, side * base_w / 2, base_len),
            depth,
            width,
            rails,
            profile,
            inward=-side,
            cuts=60,
        )
        rail(
            f'fly_rail_{s}',
            (fly_x, side * fly_w / 2, fly_z0),
            (fly_x, side * fly_w / 2, fly_z0 + fly_len),
            depth,
            width,
            rails,
            profile,
            inward=-side,
        )
    for i in range(rungs):
        z = 0.09 + (i + 1) * pitch - 0.08
        cylinder(
            f'base_rung_{i + 1}',
            0.019,
            (0.0, -base_w / 2 + width, z),
            (0.0, base_w / 2 - width, z),
            'aluminium',
        )
        zf = fly_z0 + (i + 1) * pitch - 0.12
        if 'rung_missing' in defects and i == 4:
            continue
        cylinder(
            f'fly_rung_{i + 1}',
            0.019,
            (fly_x, -fly_w / 2 + width, zf),
            (fly_x, fly_w / 2 - width, zf),
            'aluminium',
        )
    # Rung locks on the fly, hooked over a base rung.
    lock_z = fly_z0 + pitch - 0.12
    for side in (-1, 1):
        s = 'L' if side > 0 else 'R'
        if 'rung_lock_missing' in defects and side > 0:
            FOCUS.append(Vector((fly_x / 2, side * fly_w / 2, lock_z)))
            continue
        box(
            f'rung_lock_{s}',
            (0.09, 0.02, 0.07),
            (fly_x / 2, side * (fly_w / 2 - 0.03), lock_z),
            mat='steel',
            bevel=0.004,
        )
    # Guide brackets on the base top, the pulley and the rope.
    for side in (-1, 1):
        box(
            f'guide_{"L" if side > 0 else "R"}',
            (0.11, 0.035, 0.05),
            (fly_x / 2, side * (base_w / 2 - 0.005), base_len - 0.04),
            mat='steel',
            bevel=0.004,
        )
    pulley_at = Vector((0.03, 0.0, base_len - 0.5 * pitch))
    if 'pulley_missing' not in defects:
        cylinder(
            'pulley',
            0.045,
            pulley_at - Vector((0.012, 0, 0)),
            pulley_at + Vector((0.012, 0, 0)),
            'steel',
            vertices=24,
        )
    if 'rope_missing' not in defects:
        cylinder(
            'rope_fly',
            0.005,
            pulley_at + Vector((-0.04, 0.0, 0.0)),
            Vector((fly_x, 0.0, fly_z0 + 0.12)),
            'rope',
            8,
        )
        cylinder(
            'rope_tail',
            0.005,
            pulley_at + Vector((0.04, 0.0, 0.0)),
            Vector((0.04, 0.0, 1.0)),
            'rope',
            8,
        )
    else:
        FOCUS.append(pulley_at)
    # Swivel safety shoes: a steel shoe, a rubber pad and a spur.
    for side in (-1, 1):
        s = 'L' if side > 0 else 'R'
        y = side * base_w / 2
        box(f'shoe_{s}', (0.13, width + 0.03, 0.07), (0.0, y, 0.05), mat='steel', bevel=0.005)
        box(f'shoe_spur_{s}', (0.03, width, 0.03), (0.07, y, 0.02), mat='steel', bevel=0.003)
        if 'shoe_pad_missing' in defects and side > 0:
            FOCUS.append(Vector((0.0, y, 0.03)))
        else:
            box(
                f'shoe_pad_{s}',
                (0.14, width + 0.04, 0.014),
                (0.0, y, 0.008),
                mat='rubber',
                bevel=0.002,
            )
    if 'rail_bent_foot' in defects:
        obj = rails_obj['L']
        bend(obj, z0=0.4 - (base_len - 0.09) / 2, angle=math.radians(9), below=True, axis=1)
        FOCUS.append(obj.matrix_world @ Vector((0, 0, 0.2 - (base_len - 0.09) / 2)))
    base_l = rails_obj['L']
    plane(
        'print_warning_strip',
        base_l.matrix_world @ Vector((0.0, width / 2, 1.2 - (base_len - 0.09) / 2)),
        (0, 1, 0),
        (0, 0, 1),
        0.04,
        0.4,
        'print_warning_strip',
    )
    plane(
        'print_duty_plate',
        base_l.matrix_world @ Vector((0.0, width / 2, 0.55 - (base_len - 0.09) / 2)),
        (0, 1, 0),
        (0, 0, 1),
        0.06,
        0.12,
        'print_duty_plate',
    )
    label((0.0, base_w / 2 + width / 2 + 0.002, 1.5), math.pi / 2)


def srgb(linear: float) -> float:
    """Return a linear colour channel (0 to 1) sRGB-encoded, as 8-bit image pixels are."""
    return 12.92 * linear if linear <= 0.0031308 else 1.055 * linear ** (1 / 2.4) - 0.055


def flatten_materials(textures: Path) -> None:
    """Make an imported .blend's materials exportable to USD and glTF, whose exporters read one
    Principled BSDF on the output: a photo mixed over a plain finish by its alpha becomes one
    flat texture on the photo's BSDF, bump maps are dropped, and packed images are written to
    `textures` as PNG."""
    textures.mkdir(parents=True, exist_ok=True)
    for mat in [m for m in bpy.data.materials if m.use_nodes]:
        tree = mat.node_tree
        name = re.sub(r'[^A-Za-z0-9]+', '_', mat.name).strip('_').lower()
        # The USD exporter wires a Bump node's height image into `normal` as if it were a normal
        # map, and an unsaved packed one as a missing file, which RTX shades black. The bumps are
        # sub-millimetre grain (a tread's 1.35 mm grip ribs), lost at the cameras' range.
        for bump in [n for n in tree.nodes if n.type == 'BUMP']:
            tree.nodes.remove(bump)
        for node in [
            n
            for n in tree.nodes
            if n.type == 'TEX_IMAGE' and not any(output.is_linked for output in n.outputs)
        ]:
            tree.nodes.remove(node)
        tex = next((n for n in tree.nodes if n.type == 'TEX_IMAGE' and n.image), None)
        mix = next((n for n in tree.nodes if n.type == 'MIX_SHADER'), None)
        out = next((n for n in tree.nodes if n.type == 'OUTPUT_MATERIAL'), None)
        if tex is None:
            continue
        if mix is not None and out is not None:
            shaders = {
                list(mix.inputs).index(link.to_socket): link.from_node
                for link in tree.links
                if link.to_node == mix and link.from_node.type == 'BSDF_PRINCIPLED'
            }
            if sorted(shaders) == [1, 2]:
                # Factor (the photo's alpha) 1 shows the second shader: the photo.
                plain, photo = shaders[1], shaders[2]
                image = tex.image
                pixels = np.empty(len(image.pixels), np.float32)
                image.pixels.foreach_get(pixels)
                pixels = pixels.reshape(-1, 4)
                colour = np.array([srgb(c) for c in plain.inputs['Base Color'].default_value[:3]])
                alpha = pixels[:, 3:4]
                pixels[:, :3] = pixels[:, :3] * alpha + colour * (1.0 - alpha)
                pixels[:, 3] = 1.0
                flat = bpy.data.images.new(name, *image.size)
                flat.pixels.foreach_set(pixels.ravel())
                flat.filepath_raw = str(textures / f'{name}.png')
                flat.file_format = 'PNG'
                flat.save()
                # As a file image: the exporters reference files, not generated images.
                tex.image = bpy.data.images.load(flat.filepath_raw)
                for key in ('Metallic', 'Roughness'):
                    photo.inputs[key].default_value = (
                        plain.inputs[key].default_value + photo.inputs[key].default_value
                    ) / 2
                tree.links.new(photo.outputs['BSDF'], out.inputs['Surface'])
                # The USD exporter takes a material's first Principled BSDF, linked or not.
                tree.nodes.remove(plain)
                tree.nodes.remove(mix)
        image = tex.image
        if image.packed_file is not None or not image.filepath:
            image.filepath_raw = str(textures / f'{name}.png')
            image.file_format = 'PNG'
            image.save()
            if image.packed_file is not None:
                image.unpack(method='REMOVE')


def import_model(
    kind: str,
    file: str,
    label_at,
    recolour=None,
    scale: float = 1.0,
    drop=(),
    label_along=None,
    label_normal=None,
    plate_at=None,
    plate_normal=None,
    plate_along=None,
) -> None:
    """Import a downloaded ladder, scaled to metres, and add our label at a point (metres).
    Parts named in `drop` are left out: a defect variant with a part gone. A file is found under
    the assets folder unless its path is absolute."""
    path = ASSETS / file
    if kind == 'import_blend':
        with bpy.data.libraries.load(str(path)) as (data_from, data_to):
            data_to.objects = list(data_from.objects)
        for obj in data_to.objects:
            if obj is not None and obj.type == 'MESH':
                bpy.context.scene.collection.objects.link(obj)
        # Appended objects get their world matrices only when the scene is evaluated.
        bpy.context.view_layer.update()
        flatten_materials(ASSETS / 'ladders' / 'textures' / path.stem)
    elif kind == 'import_usd':
        bpy.ops.wm.usd_import(filepath=str(path))
    else:
        bpy.ops.import_scene.gltf(filepath=str(path))
    # Bake parents' scales (the glTF comes in centimetres under a scaled root) into the meshes.
    for obj in [o for o in bpy.context.scene.objects if o.type == 'MESH']:
        world = obj.matrix_world.copy()
        obj.parent = None
        obj.matrix_world = world
    for obj in [o for o in bpy.context.scene.objects if o.type != 'MESH']:
        bpy.data.objects.remove(obj)
    for obj in bpy.context.scene.objects:
        obj.matrix_world = Matrix.Scale(scale, 4) @ obj.matrix_world
    bpy.ops.object.select_all(action='SELECT')
    bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
    meshes = [o for o in bpy.context.scene.objects if o.type == 'MESH']
    lowest = min((o.matrix_world @ Vector(c)).z for o in meshes for c in o.bound_box)
    for obj in meshes:
        obj.location.z -= lowest
    bpy.context.view_layer.update()
    for obj in meshes:
        for key, mat in (recolour or {}).items():
            if key.lower() in obj.name.lower():
                obj.data.materials.clear()
                obj.data.materials.append(material(mat))
    for obj in [o for o in meshes if o.name in drop]:
        FOCUS.append(obj.matrix_world @ (sum((Vector(c) for c in obj.bound_box), Vector()) / 8))
        bpy.data.objects.remove(obj)
    if label_at is not None and label_normal is not None:
        normal = Vector(label_normal).normalized()
        # 1 mm off the face, so the label does not z-fight it.
        stick_label(Vector(label_at) + normal * 0.001, normal, Vector(label_along or (0, 0, 1)))
    elif label_at is not None:
        label_near(label_at, label_along)
    if plate_at is not None and plate_normal is not None:
        normal = Vector(plate_normal).normalized()
        plate = stick_label(Vector(plate_at) + normal * 0.001, normal, Vector(plate_along))
    else:
        plate = label_near(plate_at) if plate_at is not None else None
    if plate is not None:
        plate.name, plate.data.name = 'print_plate', 'print_plate_mesh'


# ------------------------------------------------------------------------------ main
def map_uvs() -> None:
    """Metre UVs on every built part; labels, prints and decals keep their 0-to-1 UVs."""
    for obj in bpy.context.scene.objects:
        if obj.type == 'MESH' and not obj.name.startswith(('label', 'decal_', 'print_', 'tag_')):
            box_uv(obj)


def export(name: str, out: Path) -> Path:
    out.mkdir(parents=True, exist_ok=True)
    path = out / f'{name}.usd'
    bpy.ops.wm.usd_export(
        filepath=str(path),
        export_materials=True,
        generate_preview_surface=True,
        export_uvmaps=True,
        export_normals=True,
        export_textures_mode='PRESERVE',
        relative_paths=True,
        selected_objects_only=False,
        root_prim_path='/ladder',
    )
    return path


#: Each builder's type in the review's checklist (review/checklist.toml); the imports by name.
CHECKLIST_TYPES = {
    'step': 'stehleiter',
    'twin': 'stehleiter',
    'leaning': 'anlegeleiter',
    'lean_step': 'anlegeleiter',
    'podium': 'podestleiter',
    'extension': 'schiebeleiter',
    'multi': 'mehrzweckleiter',
    'polyhaven_sectioned': 'anlegeleiter',
    'polyhaven_wooden': 'anlegeleiter',
    'sketchfab_fiberglass_step': 'stehleiter',
    'reconstructed_step_alu_7': 'stehleiter',
    'reconstructed_step_alu_7_shoe_missing': 'stehleiter',
    'reconstructed_step_alu_7_strap_missing': 'stehleiter',
    'reconstructed_combi_alu_3x6': 'mehrzweckleiter',
    'reconstructed_step_alu_2': 'stehleiter',
    'reconstructed_wood_double_10': 'stehleiter',
    'reconstructed_platform_alu': 'podestleiter',
}

#: Each builder's rail material as the form names it (form.toml), where no `rails` setting says.
BUILDER_MATERIALS = {
    'twin': 'aluminium',
    'leaning': 'aluminium',
    'multi': 'aluminium',
    'podium': 'aluminium',
    'lean_step': 'kunststoff',
}


def facts_of(builder: str, settings: dict, stile_boxes: list[dict]) -> dict:
    """Return a ladder's facts for the form: steps or rungs a side, material (form ids), the
    longest stile's length (m, its box diagonal), and any the settings give (`facts`: an
    imported model's maker, article and the rest)."""
    rails = settings.get('rails', '')
    material = (
        'kunststoff'
        if rails.startswith('fiberglass')
        else 'aluminium'
        if rails.startswith('aluminium')
        else BUILDER_MATERIALS.get(builder)
    )
    length = max((math.dist((0, 0, 0), b['size_m']) for b in stile_boxes), default=None)
    facts = {
        'steps': settings.get('steps') or settings.get('rungs'),
        'material': material,
        'length_m': round(length, 2) if length else None,
        **settings.get('facts', {}),
    }
    return {k: v for k, v in facts.items() if v is not None}


#: A part's checklist item by words in its object name, first match wins; the rest is `other`.
PART_ITEMS = [
    ('tagged_out', ('tag_',)),
    ('marking', ('decal_', 'print_')),
    ('rung_hooks', ('rung_lock', 'hook')),
    ('guide_brackets', ('guide',)),
    ('fasteners', ('rivet', 'retaining')),
    ('catches', ('clamp',)),
    ('stile_joints', ('corner stay',)),
    ('rope_pulley', ('rope', 'pulley')),
    ('hinges', ('hinge', 'pivot', 'top_cap', 'ladder_top')),
    ('feet', ('foot', 'feet', 'shoe', 'boot', 'pad', 'spur', 'cap_')),
    (
        'spreaders',
        (
            'spreader',
            'spread limiter',
            'limiter',
            'rear_brace',
            'rear_cross',
            'strap',
            'support',
            'webbing',
        ),
    ),
    ('platform', ('platform', 'toe_board')),
    ('rungs', ('rung', 'step', 'tread')),
    (
        'stiles',
        (
            'rail',
            'stile',
            'leg',
            'web',
            'flange',
            'channel',
            'rear',
            'front',
            'bracket',
            'traverse',
            'post',
            'tape',
        ),
    ),
]


def item_of(name: str) -> str:
    """Return the checklist item a part belongs to, by its object name."""
    lower = name.lower()
    # Our label quads only: a model's own safety label or a strap named after one is not ours.
    if lower.startswith('label'):
        return 'label'
    return next((item for item, words in PART_ITEMS if any(w in lower for w in words)), 'other')


def mesh_box(obj: bpy.types.Object) -> dict[str, list[float]]:
    """Return a mesh's axis-aligned box in the model's frame: its lowest corner and size, m."""
    corners = [obj.matrix_world @ Vector(c) for c in obj.bound_box]
    lo = [min(c[i] for c in corners) for i in range(3)]
    hi = [max(c[i] for c in corners) for i in range(3)]
    return {
        'min_m': [round(v, 3) for v in lo],
        'size_m': [round(hi[i] - lo[i], 3) for i in range(3)],
    }


#: Spacing of a model's surface sample, m: the localizer fits the models by these points.
SURFACE_SPACING_M = 0.02


def surface_sample(meshes: list, spacing_m: float = SURFACE_SPACING_M) -> np.ndarray:
    """Return points on the meshes' surfaces, one per `spacing_m` voxel, with their face normals:
    N x 6 float32 (x, y, z, nx, ny, nz), the model's frame, m."""
    depsgraph = bpy.context.evaluated_depsgraph_get()
    rng = np.random.default_rng(0)
    samples = []
    for obj in meshes:
        evaluated = obj.evaluated_get(depsgraph)
        mesh = evaluated.to_mesh()
        mesh.calc_loop_triangles()
        co = np.empty(len(mesh.vertices) * 3, np.float64)
        mesh.vertices.foreach_get('co', co)
        tris = np.empty(len(mesh.loop_triangles) * 3, np.int64)
        mesh.loop_triangles.foreach_get('vertices', tris)
        evaluated.to_mesh_clear()
        if not len(tris):
            continue
        m = np.array(obj.matrix_world)
        world = co.reshape(-1, 3) @ m[:3, :3].T + m[:3, 3]
        a, b, c = (world[tris.reshape(-1, 3)[:, k]] for k in range(3))
        cross = np.cross(b - a, c - a)
        area = 0.5 * np.linalg.norm(cross, axis=1)
        # Four draws per voxel of area, then one kept per voxel: an even sample of every face.
        idx = np.repeat(np.arange(len(area)), rng.poisson(area * 4.0 / spacing_m**2))
        u, v = rng.random(len(idx)), rng.random(len(idx))
        flip = u + v > 1.0
        u[flip], v[flip] = 1.0 - u[flip], 1.0 - v[flip]
        points = a[idx] + u[:, None] * (b - a)[idx] + v[:, None] * (c - a)[idx]
        normals = cross[idx] / np.maximum(2.0 * area[idx], 1e-12)[:, None]
        samples.append(np.hstack([points, normals]))
    every = np.vstack(samples)
    _, first = np.unique(
        np.floor(every[:, :3] / spacing_m).astype(np.int64), axis=0, return_index=True
    )
    return every[np.sort(first)].astype(np.float32)


def write_ply(path: Path, data: np.ndarray) -> None:
    """Write points with normals (N x 6 float32) as a binary little-endian PLY."""
    names = ('x', 'y', 'z', 'nx', 'ny', 'nz')
    header = (
        f'ply\nformat binary_little_endian 1.0\nelement vertex {len(data)}\n'
        + ''.join(f'property float {n}\n' for n in names)
        + 'end_header\n'
    )
    with path.open('wb') as f:
        f.write(header.encode('ascii'))
        f.write(np.ascontiguousarray(data, '<f4').tobytes())


def export_models(name: str, builder: str, settings: dict, defects: list[str], out: Path) -> None:
    """Write the ladder as glTF for the agent's viewer and report: the whole ladder with its
    materials (`<name>.glb`), each checklist item's parts plain (`<name>/<item>.glb`, tinted where
    a defect is), and `<name>.json` with its type and box and each part's mesh boxes (for the
    review's part crops) and its surface sample (`<name>.surface.ply`, for the localizer's shape
    match), Z up, metres, its base at the origin."""
    out.mkdir(parents=True, exist_ok=True)
    meshes = [o for o in bpy.context.scene.objects if o.type == 'MESH']
    write_ply(out / f'{name}.surface.ply', surface_sample(meshes))
    corners = [o.matrix_world @ Vector(c) for o in meshes for c in o.bound_box]
    lo = [min(c[i] for c in corners) for i in range(3)]
    hi = [max(c[i] for c in corners) for i in range(3)]
    common = {
        'export_format': 'GLB',
        'use_selection': True,
        'export_yup': False,
        'export_apply': True,
    }
    bpy.ops.object.select_all(action='DESELECT')
    for o in meshes:
        o.select_set(True)
    bpy.ops.export_scene.gltf(
        filepath=str(out / f'{name}.glb'),
        export_materials='EXPORT',
        export_image_format='JPEG',
        **common,
    )
    groups: dict[str, list] = {}
    for o in meshes:
        groups.setdefault(item_of(o.name), []).append(o)
    parts = {}
    (out / name).mkdir(exist_ok=True)
    for item, objs in groups.items():
        bpy.ops.object.select_all(action='DESELECT')
        for o in objs:
            o.select_set(True)
        path = out / name / f'{item}.glb'
        bpy.ops.export_scene.gltf(filepath=str(path), export_materials='NONE', **common)
        parts[item] = f'{name}/{item}.glb'
    checklist_type = CHECKLIST_TYPES.get(builder, CHECKLIST_TYPES.get(name))
    if checklist_type is None:
        raise ValueError(f'{name}: no checklist type in CHECKLIST_TYPES')
    manifest = {
        'name': name,
        'type': checklist_type,
        'size_m': [round(hi[i] - lo[i], 3) for i in range(3)],
        'min_m': [round(v, 3) for v in lo],
        'model': f'{name}.glb',
        'parts': parts,
        'surface': f'{name}.surface.ply',
        'part_boxes': {
            item: [mesh_box(o) for o in objs] for item, objs in groups.items() if item != 'other'
        },
        'facts': facts_of(builder, settings, [mesh_box(o) for o in groups.get('stiles', [])]),
        'defects': defects,
    }
    (out / f'{name}.json').write_text(json.dumps(manifest, indent=1))
    unmatched = sorted(o.name for o in groups.get('other', []))
    print(f'MODELS {name}: {len(parts)} part groups, other: {unmatched[:12]}')


def render(name: str, out: Path) -> None:
    """Render previews with Cycles on the GPU: the ladder on a concrete floor under the site's
    HDRI, then a close-up of each defect."""
    scene = bpy.context.scene
    meshes = [o for o in scene.objects if o.type == 'MESH']
    corners = [o.matrix_world @ Vector(c) for o in meshes for c in o.bound_box]
    lo = Vector([min(c[i] for c in corners) for i in range(3)])
    hi = Vector([max(c[i] for c in corners) for i in range(3)])
    centre, size = (lo + hi) / 2, max(hi - lo)
    bpy.ops.mesh.primitive_plane_add(size=20, location=(0, 0, 0))
    floor = bpy.context.active_object
    floor_mat = bpy.data.materials.new('floor')
    floor_mat.use_nodes = True
    concrete = ASSETS / 'textures/concrete_floor_worn_001/diffuse.jpg'
    if concrete.is_file():
        tex = image_node(floor_mat.node_tree.nodes, concrete, True)
        mapping = floor_mat.node_tree.nodes.new('ShaderNodeTexCoord')
        scale = floor_mat.node_tree.nodes.new('ShaderNodeMapping')
        scale.inputs['Scale'].default_value = (6.0, 6.0, 1.0)
        floor_mat.node_tree.links.new(mapping.outputs['UV'], scale.inputs['Vector'])
        floor_mat.node_tree.links.new(scale.outputs['Vector'], tex.inputs['Vector'])
        floor_mat.node_tree.links.new(
            tex.outputs['Color'], floor_mat.node_tree.nodes['Principled BSDF'].inputs['Base Color']
        )
    floor.data.materials.append(floor_mat)
    world = bpy.data.worlds.new('world')
    world.use_nodes = True
    hdri = ASSETS / 'hdri/abandoned_construction.hdr'
    if hdri.is_file():
        env = world.node_tree.nodes.new('ShaderNodeTexEnvironment')
        env.image = bpy.data.images.load(str(hdri), check_existing=True)
        world.node_tree.links.new(
            env.outputs['Color'], world.node_tree.nodes['Background'].inputs[0]
        )
    else:
        world.node_tree.nodes['Background'].inputs[0].default_value = (0.6, 0.62, 0.66, 1)
    scene.world = world
    cam = bpy.data.objects.new('cam', bpy.data.cameras.new('cam'))
    scene.collection.objects.link(cam)
    scene.camera = cam
    scene.render.engine = 'CYCLES'
    prefs = bpy.context.preferences.addons['cycles'].preferences
    prefs.compute_device_type = 'OPTIX'
    prefs.get_devices()
    for device in prefs.devices:
        device.use = device.type == 'OPTIX'
    scene.cycles.device = 'GPU'
    scene.cycles.samples = 64
    scene.cycles.use_denoising = True
    scene.render.resolution_x, scene.render.resolution_y = 640, 800
    out.mkdir(parents=True, exist_ok=True)
    views = [(centre + Vector((1.5, -1.9, 0.6)) * size, centre, 40, name)]
    for k, point in enumerate(FOCUS[:3]):
        # From the front or back of the ladder (whichever side the defect is on), a little to
        # its side and above, so rails do not hide it.
        front = 1.0 if point.x >= centre.x else -1.0
        side = 1.0 if point.y >= centre.y else -1.0
        eye = point + Vector((0.55 * front, 0.25 * side, 0.35))
        views.append((eye, point, 50, f'{name}_closeup_{k + 1}'))
    for eye, target, lens, file in views:
        cam.location = eye
        cam.rotation_euler = (target - eye).to_track_quat('-Z', 'Y').to_euler()
        cam.data.lens = lens
        scene.render.filepath = str(out / f'{file}.png')
        bpy.ops.render.render(write_still=True)


def main() -> None:
    argv = sys.argv[sys.argv.index('--') + 1 :] if '--' in sys.argv else []
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('out')
    parser.add_argument('--render')
    parser.add_argument('--only', nargs='*')
    parser.add_argument(
        '--markers',
        action='store_true',
        help="also render each ladder's label close up with each marker",
    )
    parser.add_argument(
        '--models', help='write glTF models and their manifests here instead of the USDs'
    )
    args = parser.parse_args(argv)
    for name, (builder, settings) in LADDERS.items():
        if args.only and name not in args.only:
            continue
        if builder.startswith('import_') and not (ASSETS / settings['file']).is_file():
            print(
                f'SKIPPED {name}: {ASSETS / settings["file"]} is missing; fetch it with '
                'scripts/fetch_assets.py or download it as assets/manifest.yaml says'
            )
            continue
        reset_scene()
        settings = dict(settings)
        defects = settings.pop('defects', [])
        unknown = [d for d in defects if d not in DEFECTS]
        if unknown:
            raise ValueError(f'{name}: unknown defects {unknown}')
        if builder == 'step':
            build_step(**settings, defects=defects)
        elif builder == 'twin':
            build_twin(settings['rungs'], defects)
        elif builder == 'leaning':
            build_leaning(settings['rungs'], defects)
        elif builder == 'podium':
            build_podium(settings['steps'])
        elif builder == 'extension':
            build_extension(**settings, defects=defects)
        elif builder == 'multi':
            build_multi(settings['rungs'], defects)
        elif builder == 'lean_step':
            build_lean_step(settings['steps'], defects)
        else:
            import_model(
                builder,
                settings['file'],
                settings['label_at'],
                settings.get('recolour'),
                settings.get('scale', 1.0),
                settings.get('drop', ()),
                settings.get('label_along'),
                settings.get('label_normal'),
                settings.get('plate_at'),
                settings.get('plate_normal'),
                settings.get('plate_along'),
            )
        if builder in ('step', 'twin', 'leaning', 'podium', 'extension', 'multi', 'lean_step'):
            map_uvs()
        if args.models:
            export_models(name, builder, settings, defects, Path(args.models))
            continue
        path = export(name, Path(args.out))
        print(
            f'LADDER {name} -> {path} ({len(bpy.context.scene.objects)} objects, '
            f'{len(FOCUS)} defect points)'
        )
        if args.render:
            render(name, Path(args.render))
            if args.markers and bpy.data.objects.get('label') is not None:
                render_markers(name, Path(args.render))


def render_markers(name: str, out: Path) -> None:
    """Render the label close up with each marker (L1's valid labels from make.py)."""
    scene = bpy.context.scene
    obj = bpy.data.objects['label']
    centre = obj.matrix_world.translation.copy()
    normal = (obj.matrix_world.to_3x3() @ Vector((0, 0, 1))).normalized()
    cam = scene.camera
    cam.location = centre + normal * 0.45 + Vector((0.0, 0.0, 0.06))
    cam.rotation_euler = (centre - cam.location).to_track_quat('-Z', 'Y').to_euler()
    cam.data.lens = 50
    mat = bpy.data.materials.new('label_review')
    mat.use_nodes = True
    obj.data.materials.clear()
    obj.data.materials.append(mat)
    for marker in ('qr', 'apriltag', 'aruco'):
        texture = ASSETS / 'labels' / f'L1_{marker}_valid.png'
        if not texture.is_file():
            continue
        nodes = mat.node_tree.nodes
        image = image_node(nodes, texture, True)
        mat.node_tree.links.new(
            image.outputs['Color'], nodes['Principled BSDF'].inputs['Base Color']
        )
        scene.render.filepath = str(out / f'{name}_marker_{marker}.png')
        bpy.ops.render.render(write_still=True)


if __name__ == '__main__':
    main()
