extern alias old;
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using g3;
using gs;

// measuring branch only: the same file repaired by the library of master. Where the results differ, both are compared with the file's own winding number at the points where they differ
static partial class Program
{
    static void CompareWithOld(DMesh3 mesh, DMesh3 result)
    {
        var given = new old::g3.DMesh3();
        var ids = new Dictionary<int, int>();
        foreach (int v in mesh.VertexIndices()) {
            Vector3d p = mesh.GetVertex(v);
            ids[v] = given.AppendVertex(new old::g3.Vector3d(p.x, p.y, p.z));
        }
        foreach (Index3i t in mesh.Triangles())
            given.AppendTriangle(ids[t.a], ids[t.b], ids[t.c]);
        var repair = new old::gs.MeshRobustRepair(given);
        var sw = Stopwatch.StartNew();
        bool ok = repair.Apply();
        row["old_s"] = sw.Elapsed.TotalSeconds;
        row["old_apply"] = ok; row["old_path"] = repair.ResultPath.ToString(); row["old_losses"] = repair.ResultLosses.ToString();
        if (!ok) return;
        var before = new DMesh3();
        ids.Clear();
        foreach (int v in repair.Mesh.VertexIndices()) {
            old::g3.Vector3d p = repair.Mesh.GetVertex(v);
            ids[v] = before.AppendVertex(new Vector3d(p.x, p.y, p.z));
        }
        foreach (old::g3.Index3i t in repair.Mesh.Triangles())
            before.AppendTriangle(ids[t.a], ids[t.b], ids[t.c]);
        // (#4386: the mark on the result of master, and that it changes neither mesh)
        int givenStamp = mesh.ShapeTimestamp, beforeStamp = before.ShapeTimestamp;
        var clock = Stopwatch.StartNew();
        row["old_parts_shrunk"] = MeshRobustRepair.shrunk_parts(mesh, before, () => false);
        row["mark_s"] = clock.Elapsed.TotalSeconds;
        row["mark_changed"] = mesh.ShapeTimestamp != givenStamp || before.ShapeTimestamp != beforeStamp;
        bool same = before.TriangleCount == result.TriangleCount && before.VertexCount == result.VertexCount
            && before.Vertices().SequenceEqual(result.Vertices());
        row["same"] = same;
        if (same) return;
        DMeshAABBTree3 file = new DMeshAABBTree3(mesh, true), a = new DMeshAABBTree3(before, true), b = new DMeshAABBTree3(result, true);
        foreach (DMeshAABBTree3 t in new[] { file, a, b }) t.FastWindingNumber(Vector3d.Zero);
        double d = mesh.CachedBounds.DiagonalLength;
        AxisAlignedBox3d changed = AxisAlignedBox3d.Empty;
        foreach (var (x, y, n) in new[] { (a, b, "old"), (b, a, "new") }) {
            double area = 0, off = 0, offFile = 0, worst = 0;
            foreach (int t in x.Mesh.TriangleIndices()) {
                double q = x.Mesh.GetTriArea(t);
                int points = (int)Math.Clamp(q / (d * d) * 2e5, 1, 200);
                for (int i = 0; i < points; ++i) {
                    double u = Math.Sqrt((i + 0.5) / points), v = (i * 0.618034) % 1;
                    Vector3d p = x.Mesh.GetTriBaryPoint(t, 1 - u, u * (1 - v), u * v);
                    y.FindNearestTriangle(p, out double e);
                    file.FindNearestTriangle(p, out double f);
                    e = Math.Sqrt(e);
                    area += q / points;
                    if (e > 1e-3 * d) off += q / points;
                    if (Math.Sqrt(f) > 1e-3 * d) offFile += q / points;
                    if (e > 1e-5 * d) changed.Contain(p);
                    worst = Math.Max(worst, e);
                }
            }
            row[n + "_off_other"] = off / area; row[n + "_off_file"] = offFile / area; row[n + "_farthest"] = worst / d;
        }
        Judge("all", mesh.CachedBounds, 300000, file, a, b);
        if (changed.Volume > 0) {
            row["changed_box"] = changed.DiagonalLength / d;
            Judge("box", changed, 1000000, file, a, b);
        }
    }

    // points of the box that only one of the results has inside, and what the file says there
    static void Judge(string name, AxisAlignedBox3d box, int n, DMeshAABBTree3 file, DMeshAABBTree3 a, DMeshAABBTree3 b)
    {
        var rnd = new Random(1);
        var points = new Vector3d[n];
        for (int i = 0; i < n; ++i)
            points[i] = box.Min + new Vector3d(rnd.NextDouble() * box.Width, rnd.NextDouble() * box.Height, rnd.NextDouble() * box.Depth);
        int differ = 0, onlyNew = 0, newRight = 0, oldRight = 0, solid = 0;
        Parallel.For(0, n, i => {
            bool inA = a.FastWindingNumber(points[i]) > 0.5, inB = b.FastWindingNumber(points[i]) > 0.5;
            if (inA) Interlocked.Increment(ref solid);
            if (inA == inB) return;
            Interlocked.Increment(ref differ);
            if (inB) Interlocked.Increment(ref onlyNew);
            double w = Math.Abs(file.WindingNumber(points[i]));
            if (w > 0.25 && w < 0.75) return;
            if (w >= 0.75 == inB) Interlocked.Increment(ref newRight); else Interlocked.Increment(ref oldRight);
        });
        row[name + "_differ"] = differ; row[name + "_only_new"] = onlyNew; row[name + "_new_right"] = newRight; row[name + "_old_right"] = oldRight; row[name + "_solid"] = solid;
    }
}
