// run-labels <A> <B> <op> <out>: the boolean with PreserveTriangleGroups and TrackFaceProvenance (A is group 1, B group 2) next to the same
// boolean without them, for the label check of #2709 (coplanar same-orientation overlap labels after SafeRounding). One JSON line:
//   geom_identical   the grouped result equals the plain result bit for bit (informational: PreserveTriangleGroups keeps group boundaries in the planar simplification, so it is false by design on many pairs; the check is geom_hash across the two libraries)
//   aligned_boxes    how many pair searches of the grouped boolean used boxes aligned to the mesh (#2230)
//   geom_hash        order independent hash of the result's triangles (positions only); label_hash adds the group of each triangle
//   area_g1/area_g2  area of the triangles per group; prov_mesh0/1 the triangles whose provenance names input A / B
//   canary_*         the scene of #2709 (three boxes, decimal coordinates, a coplanar same-orientation overlap of boxes 2 and 3):
//                    the overlap must be one group, the lowest input's (canary_overlap_tris == canary_overlap_group2_tris); a run
//                    whose canary is wrong on the ref that has the fix is invalid
// Two runs, one with the library of master and one with the fix (workflow thingi-pairs, method ours_labels, library_ref), are compared
// by pair: the same geom_hash and a different label_hash is a label change. Writes no result file (eval skips the method).
// Benchmark code only: nothing here is part of the library.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json;
using g3;
using gs;

static class LabelRun
{
    static ulong Mix(ulong h, long x) { unchecked { return (h ^ (ulong)x) * 1099511628211UL; } }

    // order independent hashes of the triangles of a mesh: positions only, and positions with the group
    static void Hashes(DMesh3 m, out ulong geom, out ulong label)
    {
        geom = 0; label = 0;
        foreach (int tid in m.TriangleIndices()) {
            Index3i t = m.GetTriangle(tid);
            Vector3d[] p = { m.GetVertex(t.a), m.GetVertex(t.b), m.GetVertex(t.c) };
            int s = 0;   // rotate to the smallest vertex, keeping the orientation
            for (int k = 1; k < 3; ++k)
                if (Less(p[k], p[s])) s = k;
            ulong h = 14695981039346656037UL;
            for (int k = 0; k < 3; ++k) {
                Vector3d v = p[(s + k) % 3];
                h = Mix(h, BitConverter.DoubleToInt64Bits(v.x == 0 ? 0.0 : v.x));
                h = Mix(h, BitConverter.DoubleToInt64Bits(v.y == 0 ? 0.0 : v.y));
                h = Mix(h, BitConverter.DoubleToInt64Bits(v.z == 0 ? 0.0 : v.z));
            }
            unchecked { geom += h; label += Mix(h, m.HasTriangleGroups ? m.GetTriangleGroup(tid) : 0); }
        }
    }

    static bool Less(Vector3d a, Vector3d b) => a.x != b.x ? a.x < b.x : a.y != b.y ? a.y < b.y : a.z < b.z;

    static bool SameMesh(DMesh3 a, DMesh3 b)
    {
        if (a.MaxVertexID != b.MaxVertexID || a.MaxTriangleID != b.MaxTriangleID) return false;
        for (int v = 0; v < a.MaxVertexID; ++v) {
            if (a.IsVertex(v) != b.IsVertex(v)) return false;
            if (a.IsVertex(v) && a.GetVertex(v) != b.GetVertex(v)) return false;
        }
        for (int t = 0; t < a.MaxTriangleID; ++t) {
            if (a.IsTriangle(t) != b.IsTriangle(t)) return false;
            if (a.IsTriangle(t) && a.GetTriangle(t) != b.GetTriangle(t)) return false;
        }
        return true;
    }

    static DMesh3 Grouped(DMesh3 src, int group)
    {
        var m = new DMesh3(src);
        m.EnableTriangleGroups(group);
        return m;
    }

    static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1, int group)
    {
        var m = new DMesh3();
        for (int k = 0; k < 8; ++k)
            m.AppendVertex(new Vector3d((k & 1) == 0 ? x0 : x1, (k & 2) == 0 ? y0 : y1, (k & 4) == 0 ? z0 : z1));
        int[][] quads = { new[] { 0, 4, 6, 2 }, new[] { 1, 3, 7, 5 }, new[] { 0, 1, 5, 4 }, new[] { 2, 6, 7, 3 }, new[] { 0, 2, 3, 1 }, new[] { 4, 5, 7, 6 } };
        foreach (int[] q in quads) { m.AppendTriangle(q[0], q[1], q[2]); m.AppendTriangle(q[0], q[2], q[3]); }
        m.EnableTriangleGroups(group);
        return m;
    }

    public static int Run(string[] args)
    {
        string fa = args[0], fb = args[1], op = args[2];
        var ops = new Dictionary<string, ExactMeshBoolean.Operations> {
            ["union"] = ExactMeshBoolean.Operations.Union, ["intersection"] = ExactMeshBoolean.Operations.Intersection,
            ["difference"] = ExactMeshBoolean.Operations.Difference };
        var r = new Dictionary<string, object>();

        // canary: the scene of #2709; the overlap of the bottoms of boxes 2 and 3 (y = 2.5, x 1.6..1.9, z 2.2..2.5) is one face of group 2
        // (translated by UTM-like offsets, where the doubles of the three bottoms stay on one plane but the decimals are rounded, as in a map
        // frame; without the translation the libraries before the fix also get this scene right)
        var shift = new Vector3d(632117.25, 5712043.5, 113.75);
        var boxes = new List<DMesh3> {
            Box(1.6, 1.9, 1.6, 2.5, 2.2, 2.5, 1), Box(1.0, 2.5, 1.6, 1.9, 3.4, 2.5, 2), Box(1.6, 2.5, 2.2, 1.9, 3.1, 2.8, 3) };
        foreach (DMesh3 bx in boxes)
            foreach (int v in bx.VertexIndices()) bx.SetVertex(v, bx.GetVertex(v) + shift);
        var canary = new ExactMeshBoolean(boxes, ExactMeshBoolean.Operations.Union) { PreserveTriangleGroups = true, TrackFaceProvenance = true };
        bool cok = canary.Compute();
        int overlap = 0, overlapG2 = 0;
        if (cok)
            foreach (int tid in canary.Result.TriangleIndices()) {
                Vector3d c = canary.Result.GetTriCentroid(tid) - shift;
                if (Math.Abs(c.y - 2.5) > 1e-6 || c.x < 1.6 || c.x > 1.9 || c.z < 2.2 || c.z > 2.5 || canary.Result.GetTriNormal(tid).y > -0.5) continue;
                ++overlap;
                if (canary.Result.GetTriangleGroup(tid) == 2) ++overlapG2;
            }
        r["canary_ok"] = cok;
        r["canary_overlap_tris"] = overlap;
        r["canary_overlap_group2_tris"] = overlapG2;

        DMesh3 a = StandardMeshReader.ReadMergedMesh(fa), b = StandardMeshReader.ReadMergedMesh(fb);
        if (a == null || b == null) {
            r["ok"] = false; r["error"] = "load failed";
            Console.WriteLine(JsonSerializer.Serialize(r));
            return 0;
        }
        var plain = Program.Configure(new ExactMeshBoolean(a, b, ops[op]) { AllowOpenMeshes = true });
        bool okPlain = plain.Compute();
        long aligned = ExactMeshAlignedBoxes.Activations;
        var sw = System.Diagnostics.Stopwatch.StartNew();
        var grouped = Program.Configure(new ExactMeshBoolean(Grouped(a, 1), Grouped(b, 2), ops[op]) { AllowOpenMeshes = true, PreserveTriangleGroups = true, TrackFaceProvenance = true });
        bool ok = grouped.Compute();
        r["ms"] = sw.ElapsedMilliseconds;
        r["aligned_boxes"] = ExactMeshAlignedBoxes.Activations - aligned;
        r["ok"] = ok;
        r["plain_ok"] = okPlain;
        if (!ok) r["error"] = grouped.Error;
        if (ok && okPlain) {
            r["geom_identical"] = SameMesh(plain.Result, grouped.Result);
            Hashes(grouped.Result, out ulong g, out ulong l);
            r["geom_hash"] = g.ToString();
            r["label_hash"] = l.ToString();
            double[] area = new double[3];
            int p0 = 0, p1 = 0;
            foreach (int tid in grouped.Result.TriangleIndices()) {
                int grp = grouped.Result.GetTriangleGroup(tid);
                if (grp == 1 || grp == 2) area[grp] += grouped.Result.GetTriArea(tid);
                if (grouped.ResultProvenance[tid].MeshIndex == 0) ++p0; else if (grouped.ResultProvenance[tid].MeshIndex == 1) ++p1;
            }
            r["result_tris"] = grouped.Result.TriangleCount;
            r["area_g1"] = area[1];
            r["area_g2"] = area[2];
            r["prov_mesh0"] = p0;
            r["prov_mesh1"] = p1;
            r["rounding_edits"] = grouped.Counts.TryGetValue("rounding_edits", out long e) ? e : 0;
        }
        Console.WriteLine(JsonSerializer.Serialize(r));
        return 0;
    }
}
