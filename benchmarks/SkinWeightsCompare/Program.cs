// MeshSkinWeights on one figure written by run.py. Usage: figure.bin out.w plain|given|groups
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using g3;

using var input = new BinaryReader(File.OpenRead(args[0]));
int nv = input.ReadInt32(), nt = input.ReadInt32(), nb = input.ReadInt32();
var builder = new DMesh3(false, false, false, false);
Vector3d V() => new Vector3d(input.ReadDouble(), input.ReadDouble(), input.ReadDouble());
var position = new Vector3d[nv];
for (int i = 0; i < nv; i++) builder.AppendVertex(position[i] = V());
var copies = new Dictionary<int, int>(); // a triangle the mesh cannot take gets vertices of its own
for (int i = 0; i < nt; i++) {
    var t = new Index3i(input.ReadInt32(), input.ReadInt32(), input.ReadInt32());
    if (t.a == t.b || t.b == t.c || t.c == t.a) continue;
    if (builder.AppendTriangle(t) >= 0) continue;
    var u = new Index3i();
    for (int k = 0; k < 3; k++) { u[k] = builder.AppendVertex(position[t[k]]); copies.TryAdd(t[k], u[k]); }
    builder.AppendTriangle(u);
}
var bones = new Segment3d[nb];
for (int b = 0; b < nb; b++) bones[b] = new Segment3d(V(), V());
var group = new int[nb]; var width = new Vector3d[nb][];
for (int b = 0; b < nb; b++) { group[b] = input.ReadInt32(); if (input.ReadInt32() != 0) width[b] = new[] { V(), V(), V(), V() }; }

var skin = new MeshSkinWeights(builder, bones);
if (args[2] is "given" or "groups") skin.BoneGroups = group;
if (args[2] == "given") {
    skin.BoneAreas = width.Select(q => q == null ? null : (IReadOnlyList<Triangle3d>)new[] { new Triangle3d(q[0], q[1], q[3]), new Triangle3d(q[0], q[3], q[2]) }).ToArray();
}
var watch = Stopwatch.StartNew();
bool ok = skin.Compute();
watch.Stop();
object Get(string n) => typeof(MeshSkinWeights).GetProperty(n)?.GetValue(skin);
var groups = Get("DerivedBoneGroups") as IReadOnlyList<int>; var areas = Get("DerivedBoneAreaIndices") as IReadOnlyList<int>;
Console.WriteLine("lib " + typeof(MeshSkinWeights).Module.ModuleVersionId);
Console.WriteLine("why " + (Get("DerivedHintsReason") as string ?? "none"));
Console.WriteLine("groups " + (groups == null ? "" : string.Join(",", groups)));
Console.WriteLine("areas " + (areas == null ? "" : string.Join(",", areas)));
using var output = new BinaryWriter(File.Create(args[1]));
output.Write(ok ? "Success" : skin.ResultStatus.ToString());
output.Write(watch.Elapsed.TotalSeconds);
if (!ok) return;
for (int v = 0; v < nv; v++) {
    int use = builder.VtxTrianglesItr(v).Any() || !copies.TryGetValue(v, out int c) ? v : c;
    var w = new float[nb];
    for (int k = 0; k < 4; k++) if (skin.BoneIndex[4 * use + k] >= 0) w[skin.BoneIndex[4 * use + k]] += (float)skin.Weight[4 * use + k];
    foreach (var x in w) output.Write(x);
}
