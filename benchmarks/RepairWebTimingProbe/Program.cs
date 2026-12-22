// Probe (never merge): time, path and result hash of MeshRobustRepair on one web model of an end_to_end.py cases file.
using System; using System.IO; using System.Linq; using System.Diagnostics; using System.Text.Json; using g3; using gs;
// args: cases.jsonl mesh-dir pair side(A|B)
var row = File.ReadAllLines(args[0]).Select(l => JsonDocument.Parse(l).RootElement).First(e => e.GetProperty("pair").GetInt32() == int.Parse(args[2]));
string id = row.GetProperty(args[3].ToLowerInvariant()).GetString();
var builder = new DMesh3Builder();
if (StandardMeshReader.ReadFile(Directory.GetFiles(args[1], id + ".*")[0], ReadOptions.Defaults, builder).code != IOCode.Ok) throw new Exception("read");
var m = builder.Meshes.Count == 1 ? builder.Meshes[0] : new DMesh3();
if (builder.Meshes.Count != 1) foreach (DMesh3 part in builder.Meshes) MeshEditor.Append(m, part);
var bb = m.GetBounds(); double s = 1.0 / bb.MaxDim;
foreach (int v in m.VertexIndices()) m.SetVertex(v, (m.GetVertex(v) - bb.Center) * s);
if (args[3] == "B") {
    var q = row.GetProperty("q").EnumerateArray().Select(x => x.GetDouble()).ToArray();
    var t = row.GetProperty("t").EnumerateArray().Select(x => x.GetDouble()).ToArray();
    var rot = new Quaterniond(q[0], q[1], q[2], q[3]);
    foreach (int v in m.VertexIndices()) m.SetVertex(v, rot * m.GetVertex(v) + new Vector3d(t[0], t[1], t[2]));
}
var r = new MeshRobustRepair(m);
var sw = Stopwatch.StartNew();
bool ok = r.Apply();
long ms = sw.ElapsedMilliseconds;
long h = 17;
if (r.Mesh != null) {
    foreach (int v in r.Mesh.VertexIndices()) { var p = r.Mesh.GetVertex(v); h = h * 31 + BitConverter.DoubleToInt64Bits(p.x); h = h * 31 + BitConverter.DoubleToInt64Bits(p.y); h = h * 31 + BitConverter.DoubleToInt64Bits(p.z); }
    foreach (int tid in r.Mesh.TriangleIndices()) { var tr = r.Mesh.GetTriangle(tid); h = h * 31 + tr.a; h = h * 31 + tr.b; h = h * 31 + tr.c; }
}
long Phase(string n) => r.PhaseMilliseconds.TryGetValue(n, out var v) ? v : 0;
Console.WriteLine($"total={ms} solidify={Phase("solidify") + Phase("solidify.finish")} exact={Phase("exact")} wrap={Phase("wrap")} ok={ok} path={r.ResultPath} tris={m.TriangleCount} out={r.Mesh?.TriangleCount} hash={h}");
