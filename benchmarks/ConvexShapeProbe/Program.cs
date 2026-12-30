// MeshConvexDecomposition with its defaults on one file, for the shape check of judge.py (#4466).
//   ConvexShapeProbe <model> <input.obj> <hulls.obj>
// The input must be clean; if it is not, MeshRobustRepair with its defaults runs first (as the class's documentation says), and the row says so.
using System;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text;
using g3;
using gs;

static class P
{
    static int Main(string[] a)
    {
        var c = CultureInfo.InvariantCulture;
        DMesh3 mesh = StandardMeshReader.ReadMergedMesh(a[0]);
        if (mesh == null || mesh.TriangleCount == 0) { Console.WriteLine("{\"skipped\":\"unreadable\"}"); return 0; }
        string dirty = MeshRobustRepair.NotCleanReason(mesh);
        string repaired = "";
        if (dirty != "") {
            var repair = new MeshRobustRepair(mesh);
            if (!repair.Apply() || MeshRobustRepair.NotCleanReason(repair.Mesh) != "") { Console.WriteLine($"{{\"skipped\":\"not clean and not repaired\",\"reason\":\"{repair.ResultReason}\",\"dirty\":\"{dirty}\",\"tris\":{mesh.TriangleCount}}}"); return 0; }
            mesh = repair.Mesh;
            repaired = dirty;
        }
        Write(a[1], new[] { mesh });
        var d = new MeshConvexDecomposition(mesh);
        var sw = Stopwatch.StartNew();
        d.Compute();
        double s = sw.Elapsed.TotalSeconds;
        if (d.Hulls.Count > 0) Write(a[2], d.Hulls);
        Console.WriteLine(string.Create(c, $"{{\"tris\":{mesh.TriangleCount},\"repaired\":\"{repaired}\",\"status\":\"{d.Status}\",\"hulls\":{d.Hulls.Count},\"seconds\":{s:F3}}}"));
        return 0;
    }

    static void Write(string path, System.Collections.Generic.IReadOnlyList<DMesh3> meshes)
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
