"""Blender's automatic weights as a black box: figure.npz out.npz merged|unmerged (PyPI bpy)."""
import sys, time
import numpy as np
import bpy
from mathutils import Vector

path, out, how = sys.argv[1:4]
z = np.load(path)
P, F, B = z['P'], z['F'], z['B']
scale = 2 / np.ptp(P[:, 2])
if how == 'merged':
    _, first, back = np.unique(np.round(P / np.ptp(P[:, 2]), 6), axis=0, return_index=True, return_inverse=True)
    V, T, back = P[first], back.ravel()[F], back.ravel()
else:
    V, T, back = P, F, np.arange(len(P))
T = T[(T[:, 0] != T[:, 1]) & (T[:, 1] != T[:, 2]) & (T[:, 2] != T[:, 0])]
bpy.ops.wm.read_factory_settings(use_empty=True)
mesh = bpy.data.meshes.new('m')
mesh.from_pydata((V * scale).tolist(), [], T.tolist())
mesh.update()
body = bpy.data.objects.new('m', mesh)
bpy.context.collection.objects.link(body)
rig = bpy.data.objects.new('a', bpy.data.armatures.new('a'))
bpy.context.collection.objects.link(rig)
bpy.context.view_layer.objects.active = rig
bpy.ops.object.mode_set(mode='EDIT')
for b in range(17):
    e = rig.data.edit_bones.new(f'b{b:02d}')
    e.head = Vector(B[b, 0] * scale)
    e.tail = Vector(B[b, 1] * scale)
bpy.ops.object.mode_set(mode='OBJECT')
body.select_set(True)
rig.select_set(True)
start = time.perf_counter()
bpy.ops.object.parent_set(type='ARMATURE_AUTO')
seconds = time.perf_counter() - start
W = np.zeros((len(V), 17))
group = {g.index: int(g.name[1:]) for g in body.vertex_groups}
for v in body.data.vertices:
    for g in v.groups:
        W[v.index, group[g.group]] = g.weight
np.savez(out, W=W[back], seconds=seconds)
