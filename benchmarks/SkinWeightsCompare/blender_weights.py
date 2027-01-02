"""Blender's automatic weights as a black box: figure.npz out.npz merged|unmerged|best (PyPI bpy).
best: tries sizes and clean-ups a user would try and keeps the first that weights all but 1 % of the vertices, else the one that leaves fewest."""
import sys, time
import numpy as np
import bpy
from mathutils import Vector
from mathutils.kdtree import KDTree

path, out, how = sys.argv[1:4]
z = np.load(path)
P, F, B = z['P'], z['F'], z['B']
if how != 'unmerged':
    _, first, back = np.unique(np.round(P / np.ptp(P[:, 2]), 6), axis=0, return_index=True, return_inverse=True)
    V, T, back = P[first], back.ravel()[F], back.ravel()
else:
    V, T, back = P, F, np.arange(len(P))
T = T[(T[:, 0] != T[:, 1]) & (T[:, 1] != T[:, 2]) & (T[:, 2] != T[:, 0])]


def weights(size, clean):
    """(weights per vertex of V, seconds) with the figure `size` units high."""
    scale = size / np.ptp(P[:, 2])
    bpy.ops.wm.read_factory_settings(use_empty=True)
    mesh = bpy.data.meshes.new('m')
    mesh.from_pydata((V * scale).tolist(), [], T.tolist())
    mesh.update()
    body = bpy.data.objects.new('m', mesh)
    bpy.context.collection.objects.link(body)
    if clean:  # merge by distance (0.1 % of the height) and recalculate the normals
        import bmesh
        bm = bmesh.new()
        bm.from_mesh(mesh)
        bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=size * 1e-3)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        bm.to_mesh(mesh)
        bm.free()
        mesh.validate()
    rig = bpy.data.objects.new('a', bpy.data.armatures.new('a'))
    bpy.context.collection.objects.link(rig)
    bpy.context.view_layer.objects.active = rig
    bpy.ops.object.mode_set(mode='EDIT')
    for b in range(len(B)):
        e = rig.data.edit_bones.new(f'b{b:04d}')
        e.head = Vector(B[b, 0] * scale)
        e.tail = Vector(B[b, 1] * scale)
    bpy.ops.object.mode_set(mode='OBJECT')
    body.select_set(True)
    rig.select_set(True)
    start = time.perf_counter()
    bpy.ops.object.parent_set(type='ARMATURE_AUTO')
    seconds = time.perf_counter() - start
    kd = KDTree(len(body.data.vertices))
    for v in body.data.vertices:
        kd.insert(v.co, v.index)
    kd.balance()
    near = [kd.find(Vector(p))[1] for p in V * scale]  # back from the cleaned mesh
    W = np.zeros((len(body.data.vertices), len(B)))
    group = {g.index: int(g.name[1:]) for g in body.vertex_groups}
    for v in body.data.vertices:
        for g in v.groups:
            W[v.index, group[g.group]] = g.weight
    return W[near], seconds


tries = [(2, False), (20, False), (20, True), (2, True), (200, True)] if how == 'best' else [(2, False)]
best, total = None, 0.0
for size, clean in tries:
    W, seconds = weights(size, clean)
    total += seconds
    empty = float((W.sum(1) < 1e-6)[back].mean())
    if best is None or empty < best[0]:
        best = (empty, W, f'{size}{"c" if clean else ""}')
    if empty <= .01:
        break
np.savez(out, W=best[1][back], seconds=total, used=best[2])
