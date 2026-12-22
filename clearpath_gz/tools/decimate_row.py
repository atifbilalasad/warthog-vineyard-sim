"""
Blender step of build_vineyard.py: lighten one vine row and export it as OBJ.

Usage: blender -b -P decimate_row.py -- <parts.npz> <out.obj>
"""
import sys

import bpy
import numpy as np

src, out = sys.argv[sys.argv.index('--') + 1:]
data = np.load(src)
bpy.ops.wm.read_factory_settings(use_empty=True)

for name in sorted({k.split('__')[0] for k in data.files}):
    verts, faces, uvs = (data[f'{name}__{k}'] for k in ('v', 'f', 'uv'))
    ratio = float(data[f'{name}__ratio'])
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(verts.tolist(), [], faces.tolist())
    mesh.uv_layers.new(name='UVMap').data.foreach_set('uv', uvs.reshape(-1))
    mesh.shade_smooth()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)

    # Only the name matters: build_vineyard.py writes the .mtl file itself.
    mat = bpy.data.materials.new(name)
    mesh.materials.append(mat)

    if ratio < 1:
        mod = obj.modifiers.new('decimate', 'DECIMATE')
        mod.ratio = ratio
    done = len(obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data.polygons)
    print(f'{name}: {len(faces)} -> {done} triangles')

bpy.ops.wm.obj_export(
    filepath=out, forward_axis='Y', up_axis='Z', apply_modifiers=True,
    export_triangulated_mesh=True, export_materials=True, path_mode='RELATIVE')
