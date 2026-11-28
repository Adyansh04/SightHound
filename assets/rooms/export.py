"""Exports a room's .blend to USD for the simulator (a world's prop with approximation: none).

    blender -b assets/rooms/venue_room.blend -P assets/rooms/export.py -- data/assets/models/venue_room/venue_room.usdc

Python: a Blender script.
"""

import sys

import bpy

out = sys.argv[sys.argv.index('--') + 1]
bpy.ops.wm.usd_export(filepath=out, export_materials=True,
                      relative_paths=True, selected_objects_only=False)
print(f'exported {out}')
