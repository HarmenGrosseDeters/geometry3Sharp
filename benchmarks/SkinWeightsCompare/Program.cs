// MeshSkinWeights on one figure written by run.py. Usage: figure.bin out.w plain|groups|onlygroups|onlyareas
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using g3;

using var input = new BinaryReader(File.OpenRead(args[0]));
int nv = input.ReadInt32(), nt = input.ReadInt32();
var builder = new DMesh3(false, false, false, false);
var position = new Vector3d[nv];
for (int i = 0; i < nv; i++) builder.AppendVertex(position[i] = new Vector3d(input.ReadDouble(), input.ReadDouble(), input.ReadDouble()));
var copies = new Dictionary<int, int>(); // a triangle the mesh cannot take gets vertices of its own
for (int i = 0; i < nt; i++) {
    var t = new Index3i(input.ReadInt32(), input.ReadInt32(), input.ReadInt32());
    if (t.a == t.b || t.b == t.c || t.c == t.a) continue;
    if (builder.AppendTriangle(t) >= 0) continue;
    var u = new Index3i();
    for (int k = 0; k < 3; k++) { u[k] = builder.AppendVertex(position[t[k]]); copies.TryAdd(t[k], u[k]); }
    builder.AppendTriangle(u);
}
var bones = new Segment3d[17];
for (int b = 0; b < 17; b++)
    bones[b] = new Segment3d(new Vector3d(input.ReadDouble(), input.ReadDouble(), input.ReadDouble()), new Vector3d(input.ReadDouble(), input.ReadDouble(), input.ReadDouble()));

var skin = new MeshSkinWeights(builder, bones);
if (args[2] is "groups" or "onlygroups")
    skin.BoneGroups = Enumerable.Range(0, 17).Select(b => b < 5 ? 0 : 1 + (b - 5) / 3).ToArray();
if (args[2] is "groups" or "onlyareas") {
    Vector3d lh = bones[8].P0, rh = bones[14].P0, ls = bones[5].P0, rs = bones[11].P0;
    double[] cut = { 0, 0.25, 0.55, 1 };
    var areas = new IReadOnlyList<Triangle3d>[17];
    for (int b = 0; b < 3; b++) {
        Vector3d a = Vector3d.Lerp(lh, ls, cut[b]), c = Vector3d.Lerp(rh, rs, cut[b]);
        Vector3d d = Vector3d.Lerp(lh, ls, cut[b + 1]), e = Vector3d.Lerp(rh, rs, cut[b + 1]);
        areas[b] = new[] { new Triangle3d(a, c, e), new Triangle3d(a, e, d) };
    }
    skin.BoneAreas = areas;
}
var watch = Stopwatch.StartNew();
bool ok = skin.Compute();
watch.Stop();
using var output = new BinaryWriter(File.Create(args[1]));
output.Write(ok ? "Success" : skin.ResultStatus.ToString());
output.Write(watch.Elapsed.TotalSeconds);
if (!ok) return;
for (int v = 0; v < nv; v++) {
    int use = builder.VtxTrianglesItr(v).Any() || !copies.TryGetValue(v, out int c) ? v : c;
    var w = new double[17];
    for (int k = 0; k < 4; k++) if (skin.BoneIndex[4 * use + k] >= 0) w[skin.BoneIndex[4 * use + k]] += skin.Weight[4 * use + k];
    foreach (var x in w) output.Write(x);
}
