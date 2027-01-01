// THROWAWAY (#4795 measurement): UV4795 atlas model  |  UV4795 pack dumpfile...
using System;
using System.Diagnostics;
using System.IO;
using System.Linq;
using g3;
using gs;

static string Hash(Action<BinaryWriter> write)
{
    var ms = new MemoryStream();
    var w = new BinaryWriter(ms);
    write(w); w.Flush();
    return Convert.ToHexString(System.Security.Cryptography.SHA256.HashData(ms.ToArray()))[..16];
}

if (args[0] == "atlas") {
    var builder = new DMesh3Builder();
    if (StandardMeshReader.ReadFile(args[1], new ReadOptions(), builder).code != IOCode.Ok) throw new Exception("load failed");
    DMesh3 mesh = builder.Meshes[0];
    for (int i = 1; i < builder.Meshes.Count; ++i) MeshEditor.Append(mesh, builder.Meshes[i]);
    new MergeCoincidentEdges(mesh) { MergeDistance = 0 }.Apply();
    Console.WriteLine($"MESH faces={mesh.TriangleCount} verts={mesh.VertexCount}");
    var gen = new UVAtlasGenerator(mesh);
    var sw = Stopwatch.StartNew();
    gen.Compute();
    sw.Stop();
    var methods = string.Join(",", gen.Charts.GroupBy(c => c.Method).Select(g => g.Key + "=" + g.Count()));
    string hash = gen.UV == null ? "-" : Hash(w => { foreach (var u in gen.UV) { w.Write(u.x); w.Write(u.y); } });
    Console.WriteLine($"ATLAS ms={sw.Elapsed.TotalMilliseconds:F0} status={gen.Status} charts={gen.ChartCount} coverage={gen.Coverage:F4} methods {methods} hash={hash}");
    Console.WriteLine($"ERROR {gen.Error}");
    return;
}
foreach (string file in args.Skip(1)) {
    var r = new BinaryReader(File.OpenRead(file));
    double padding = r.ReadDouble(); bool scale = r.ReadBoolean(); int maxv = r.ReadInt32(), nt = r.ReadInt32();
    var mesh = new DMesh3();
    var uv = new Vector2d[maxv];
    for (int v = 0; v < maxv; ++v) {
        bool used = r.ReadBoolean();
        var p = new Vector3d(r.ReadDouble(), r.ReadDouble(), r.ReadDouble());
        uv[v] = new Vector2d(r.ReadDouble(), r.ReadDouble());
        if (used) mesh.InsertVertex(v, new NewVertexInfo(p));
    }
    for (int t = 0; t < nt; ++t) mesh.AppendTriangle(r.ReadInt32(), r.ReadInt32(), r.ReadInt32());
    var packer = new UVPacker(mesh) { UV = uv, Padding = padding, ScaleChartsToSurfaceArea = scale };
    var sw = Stopwatch.StartNew();
    var res = packer.Compute();
    sw.Stop();
    Console.WriteLine($"REPLAY {Path.GetFileName(file)} ms={sw.Elapsed.TotalMilliseconds:F0} charts={packer.ChartCount} coverage={packer.Coverage:F6} iterations={res.Iterations} inputhash={Hash(w => { foreach (var u in uv) { w.Write(u.x); w.Write(u.y); } })} outhash={Hash(w => { foreach (var u in res.UV) { w.Write(u.x); w.Write(u.y); } })}");
}
