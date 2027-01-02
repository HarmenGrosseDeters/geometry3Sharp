// Convex decomposition of one library version on a mesh that was read and repaired once (#4710).
//   ConvexShapeAB repair <model> <mesh.bin> <input.obj>   read, repair if not clean (as Program.cs), write the mesh without rounding
//   ConvexShapeAB decompose <mesh.bin> <hulls.obj>        plain defaults
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using g3;
using gs;

static class Ab
{
    static int Main(string[] a) => a[0] == "repair" ? Repair(a[1], a[2], a[3]) : Decompose(a[1], a[2]);

    static void Row(Dictionary<string, object> row) => Console.WriteLine(JsonSerializer.Serialize(row));

    static int Repair(string model, string bin, string obj)
    {
        var sw = Stopwatch.StartNew();
        DMesh3 mesh = StandardMeshReader.ReadMergedMesh(model);
        if (mesh == null || mesh.TriangleCount == 0) { Row(new() { ["skipped"] = "unreadable" }); return 0; }
        string dirty = MeshRobustRepair.NotCleanReason(mesh);
        int tris = mesh.TriangleCount;
        string shell = "";   // not empty: the repair was refused and this is a rough shell around the surfaces (#3248)
        if (dirty != "") {
            var repair = new MeshRobustRepair(mesh);
            if (!repair.Apply() || MeshRobustRepair.NotCleanReason(repair.Mesh) != "") { Row(new() { ["skipped"] = "not clean and not repaired", ["reason"] = repair.ResultReason.ToString(), ["tris"] = tris }); return 0; }
            mesh = repair.Mesh;
            shell = repair.InputWrapReason.ToString();
        }
        double s = sw.Elapsed.TotalSeconds;
        mesh = new DMesh3(mesh, true);
        using (var w = new BinaryWriter(File.Create(bin))) {
            w.Write(mesh.VertexCount); w.Write(mesh.TriangleCount);
            foreach (int v in mesh.VertexIndices()) { var p = mesh.GetVertex(v); w.Write(p.x); w.Write(p.y); w.Write(p.z); }
            foreach (int t in mesh.TriangleIndices()) { var f = mesh.GetTriangle(t); w.Write(f.a); w.Write(f.b); w.Write(f.c); }
        }
        Write(obj, new[] { mesh });
        Row(new() { ["read"] = tris, ["tris"] = mesh.TriangleCount, ["repaired"] = dirty != "", ["repair_s"] = s, ["shell"] = shell });
        return 0;
    }

    static int Decompose(string bin, string obj)
    {
        var mesh = new DMesh3(false, false, false, false);
        using (var r = new BinaryReader(File.OpenRead(bin))) {
            int nv = r.ReadInt32(), nt = r.ReadInt32();
            for (int i = 0; i < nv; ++i) mesh.AppendVertex(new Vector3d(r.ReadDouble(), r.ReadDouble(), r.ReadDouble()));
            for (int i = 0; i < nt; ++i) if (mesh.AppendTriangle(r.ReadInt32(), r.ReadInt32(), r.ReadInt32()) < 0) throw new InvalidDataException("triangle refused");
        }
        var d = new MeshConvexDecomposition(mesh);
        // experiments on one build: internal fields by name, G3_SET="Field=1;Other=2"
        foreach (string kv in (Environment.GetEnvironmentVariable("G3_SET") ?? "").Split(';', StringSplitOptions.RemoveEmptyEntries)) {
            string[] p = kv.Split('=');
            FieldInfo f = typeof(MeshConvexDecomposition).GetField(p[0], BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public);
            if (f != null) f.SetValue(d, Convert.ChangeType(p[1], f.FieldType, CultureInfo.InvariantCulture));
            else typeof(MeshConvexDecomposition).GetProperty(p[0]).SetValue(d, Convert.ChangeType(p[1], typeof(int), CultureInfo.InvariantCulture));
        }
        var sw = Stopwatch.StartNew();
        d.Compute();
        double s = sw.Elapsed.TotalSeconds;
        if (d.Hulls.Count > 0) Write(obj, d.Hulls);
        object Get(string name) => typeof(MeshConvexDecomposition).GetField(name, BindingFlags.Instance | BindingFlags.NonPublic)?.GetValue(d);
        Row(new() { ["status"] = d.Status.ToString(), ["hulls"] = d.Hulls.Count, ["seconds"] = s, ["overlap"] = d.UsedOverlapFallback, ["error"] = d.Error, ["hash"] = Hash(d.Hulls),
            ["uncentered"] = typeof(MeshConvexDecomposition).GetProperty("UsedUncenteredFrame", BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public)?.GetValue(d) ?? Get("UsedUncenteredFrame"),
            ["passengers"] = d.Counts.TryGetValue("input_passengers", out long np) ? np : 0,
            ["ms"] = d.PhaseMilliseconds.Where(k => k.Value >= 500).ToDictionary(k => k.Key, k => k.Value) });
        return 0;
    }

    static string Hash(IReadOnlyList<DMesh3> hulls)
    {
        using var ms = new MemoryStream();
        using var w = new BinaryWriter(ms);
        foreach (DMesh3 h in hulls) {
            w.Write(h.VertexCount);
            foreach (int v in h.VertexIndices()) { var p = h.GetVertex(v); w.Write(p.x); w.Write(p.y); w.Write(p.z); }
            foreach (int t in h.TriangleIndices()) { var f = h.GetTriangle(t); w.Write(f.a); w.Write(f.b); w.Write(f.c); }
        }
        w.Flush();
        return Convert.ToHexString(SHA256.HashData(ms.ToArray())).Substring(0, 16);
    }

    static void Write(string path, IReadOnlyList<DMesh3> meshes)
    {
        var sb = new StringBuilder();
        int offset = 1;
        for (int i = 0; i < meshes.Count; ++i) {
            var m = new DMesh3(meshes[i], true);
            sb.Append("o hull_").Append(i).Append('\n');
            foreach (int v in m.VertexIndices()) { var p = m.GetVertex(v); sb.AppendFormat(CultureInfo.InvariantCulture, "v {0:R} {1:R} {2:R}\n", p.x, p.y, p.z); }
            foreach (int t in m.TriangleIndices()) { var f = m.GetTriangle(t); sb.Append($"f {f.a + offset} {f.b + offset} {f.c + offset}\n"); }
            offset += m.VertexCount;
        }
        File.WriteAllText(path, sb.ToString());
    }
}
