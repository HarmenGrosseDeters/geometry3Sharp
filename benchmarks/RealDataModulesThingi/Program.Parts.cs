// Real-data checks: do the parts of a model stay on their side of each other when the model is simplified (issue #3698)?
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

static partial class Program
{
    // ---------------------------------------------------------------- reduce_parts
    // A clean closed model of several parts (hollow spaces are parts too) is simplified with Reducer.PreventSelfIntersections to 1/2, 1/4, 1/10 and 1/20 of its triangles
    // and to a quadric error of 0.1 % and 1 % of the diagonal, and with PartitionedReducer to these two errors; each without ("old") and with ("new") the check
    // for parts that a collapse jumps over. Oracle: every part lies inside the same others as before and has the same orientation (winding numbers in floating point, not the code
    // under test). The result of "new" must be that of "old", bit for bit, wherever "old" is right; "changed" counts the exceptions.
    // Every process first runs a canary: a ball with a small hollow space just below its surface, which "old" pushes out of the ball.
    static void ReduceParts(DMesh3 mesh, double diag)
    {
        if (MeshRobustRepair.NotCleanReason(mesh, true) != "") { refused = "input not clean"; skipped = true; return; }
        DMesh3 ball = BallWithSpeck();
        LabelParts(ball);
        string canaryBefore = PartSides(ball);
        row["canary_old_wrong"] = PartSides(ReducedParts(ball, "t0.09", false, out long _, out double _)) != canaryBefore;
        row["canary_new_right"] = PartSides(ReducedParts(ball, "t0.09", true, out long _, out double _)) == canaryBefore;
        if (!(bool)row["canary_old_wrong"] || !(bool)row["canary_new_right"]) Defect("canary", 1);

        int parts = LabelParts(mesh);
        string before = PartSides(mesh);
        row["parts"] = parts;
        row["nested"] = before.Count(c => c == '=');
        double msOld = 0, msNew = 0;
        int runs = 0, wrongOld = 0, wrongNew = 0, changed = 0;
        long refusedJumps = 0;
        foreach (string mode in new[] { "t0.5", "t0.25", "t0.1", "t0.05", "e0.001", "e0.01", "p0.001", "p0.01" }) {
            if (mode[0] == 'p' && mesh.TriangleCount < 2000) continue;
            // (each arm twice in the order old, new, new, old; the smaller time counts)
            DMesh3 a = ReducedParts(mesh, mode, false, out long _, out double a1), b = ReducedParts(mesh, mode, true, out long jumps, out double b1);
            ReducedParts(mesh, mode, true, out long _, out double b2); ReducedParts(mesh, mode, false, out long _, out double a2);
            runs++;
            msOld += Math.Min(a1, a2); msNew += Math.Min(b1, b2);
            refusedJumps += jumps;
            bool rightOld = PartSides(a) == before, rightNew = PartSides(b) == before;
            if (!rightOld) { wrongOld++; row[mode + "_old"] = "wrong"; row[mode + "_kept"] = (double)a.TriangleCount / mesh.TriangleCount; }
            if (!rightNew) { wrongNew++; Defect("part_on_the_wrong_side", 1); row[mode + "_new"] = "wrong"; }
            if (rightOld && !SameMesh(a, b)) { changed++; row[mode + "_changed"] = true; }
            string dirty = MeshRobustRepair.NotCleanReason(b, true);
            if (dirty != "") { row[mode + "_new_not_clean"] = Head(dirty); if (MeshRobustRepair.NotCleanReason(a, true) == "") Defect("new_not_clean", 1); }
            if (!rightOld) { row[mode + "_tris_old"] = a.TriangleCount; row[mode + "_tris_new"] = b.TriangleCount; }
        }
        row["runs"] = runs; row["wrong_old"] = wrongOld; row["wrong_new"] = wrongNew; row["changed"] = changed; row["jumps_refused"] = refusedJumps;
        row["old_ms"] = msOld; row["new_ms"] = msNew; row["time_factor"] = msNew / msOld;
    }

    // (mode: t triangles left, e quadric error, p the same with PartitionedReducer; the triangle groups number the parts of the input)
    static DMesh3 ReducedParts(DMesh3 mesh, string mode, bool check, out long jumps, out double ms)
    {
        var m = new DMesh3(mesh);
        double value = double.Parse(mode.Substring(1), ci);
        double error = value * MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength;
        jumps = 0;
        var sw = Stopwatch.StartNew();
        if (mode[0] == 'p') {
            m = new PartitionedReducer() { MinTriangles = 2000, MaxThreads = 1, Configure = (r) => { r.PreventSelfIntersections = true; r.AreaWeightedQuadrics = false; r.PreventPartJumps = check; } }.Reduce(m, error * error);
            ms = sw.Elapsed.TotalMilliseconds;
            LabelLike(m, mesh);
            return m;
        }
        var reducer = new Reducer(m) { PreventSelfIntersections = true, PreventPartJumps = check, AreaWeightedQuadrics = mode[0] == 't' };
        if (mode[0] == 't') reducer.ReduceToTriangleCount(Math.Max(4, (int)(value * mesh.TriangleCount)));
        else reducer.ReduceToMaxQuadricError(error * error);
        ms = sw.Elapsed.TotalMilliseconds;
        jumps = reducer.PartJumpsRefused;
        return m;
    }

    static bool SameMesh(DMesh3 a, DMesh3 b)
    {
        if (a.MaxVertexID != b.MaxVertexID || a.MaxTriangleID != b.MaxTriangleID || a.VertexCount != b.VertexCount || a.TriangleCount != b.TriangleCount) return false;
        foreach (int v in a.VertexIndices()) if (!b.IsVertex(v) || a.GetVertex(v) != b.GetVertex(v)) return false;
        foreach (int t in a.TriangleIndices()) if (!b.IsTriangle(t) || a.GetTriangle(t) != b.GetTriangle(t)) return false;
        return true;
    }

    static int LabelParts(DMesh3 m)
    {
        var find = new MeshConnectedComponents(m);
        find.FindConnectedT();
        m.EnableTriangleGroups(0);
        int n = 0;
        foreach (MeshConnectedComponents.Component c in find.Components) {
            ++n;
            foreach (int t in c.Indices) m.SetTriangleGroup(t, n);
        }
        return n;
    }

    // the result of PartitionedReducer has no groups: a part keeps the number of the input part whose surface lies nearest to its vertices (most of them)
    static void LabelLike(DMesh3 m, DMesh3 input)
    {
        var tree = new DMeshAABBTree3(input, true);
        var find = new MeshConnectedComponents(m);
        find.FindConnectedT();
        m.EnableTriangleGroups(0);
        foreach (MeshConnectedComponents.Component c in find.Components) {
            var votes = new SortedDictionary<int, int>();
            foreach (int t in c.Indices) {
                int g = input.GetTriangleGroup(tree.FindNearestTriangle(m.GetTriCentroid(t)));
                votes.TryGetValue(g, out int k); votes[g] = k + 1;
            }
            int best = votes.OrderByDescending(kv => kv.Value).First().Key;
            foreach (int t in c.Indices) m.SetTriangleGroup(t, best);
        }
    }

    // per part (triangle group): its orientation and the parts whose first vertex it winds around, with the winding number
    static string PartSides(DMesh3 m)
    {
        var parts = new SortedDictionary<int, List<int>>();
        foreach (int t in m.TriangleIndices()) {
            int g = m.GetTriangleGroup(t);
            if (!parts.TryGetValue(g, out List<int> list)) parts[g] = list = new List<int>();
            list.Add(t);
        }
        var sb = new System.Text.StringBuilder();
        foreach (var outer in parts) {
            var box = AxisAlignedBox3d.Empty;
            foreach (int t in outer.Value) box.Contain(m.GetTriBounds(t));
            Vector3d c = box.Center;
            double volume = 0;
            foreach (int t in outer.Value) {
                Index3i v = m.GetTriangle(t);
                volume += (m.GetVertex(v.a) - c).Dot((m.GetVertex(v.b) - c).Cross(m.GetVertex(v.c) - c));
            }
            sb.Append(outer.Key).Append(volume > 0 ? '+' : '-');
            foreach (var inner in parts) {
                if (inner.Key == outer.Key) continue;
                Vector3d p = m.GetVertex(m.GetTriangle(inner.Value[0]).a);
                if (!box.Contains(p)) continue;
                double w = 0;
                foreach (int t in outer.Value) w += m.GetTriSolidAngle(t, ref p);
                int k = (int)Math.Round(w / (4 * Math.PI));
                if (k != 0) sb.Append(' ').Append(inner.Key).Append('=').Append(k);
            }
            sb.Append(';');
        }
        return sb.ToString();
    }

    static DMesh3 BallWithSpeck()
    {
        const int n = 8, k = 16;
        var m = new DMesh3();
        m.AppendVertex(Vector3d.AxisZ);
        for (int i = 1; i < n; ++i)
            for (int j = 0; j < k; ++j) {
                double u = Math.PI * i / n, v = 2 * Math.PI * j / k;
                m.AppendVertex(new Vector3d(Math.Sin(u) * Math.Cos(v), Math.Sin(u) * Math.Sin(v), Math.Cos(u)));
            }
        int end = m.AppendVertex(-Vector3d.AxisZ);
        int V(int i, int j) => 1 + (i - 1) * k + j % k;
        for (int j = 0; j < k; ++j) {
            m.AppendTriangle(0, V(1, j), V(1, j + 1));
            m.AppendTriangle(end, V(n - 1, j + 1), V(n - 1, j));
            for (int i = 1; i < n - 1; ++i) {
                m.AppendTriangle(V(i, j), V(i + 1, j), V(i + 1, j + 1));
                m.AppendTriangle(V(i, j), V(i + 1, j + 1), V(i, j + 1));
            }
        }
        var speck = new int[6];
        var dirs = new[] { new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(-1, 0, 0), new Vector3d(0, -1, 0), new Vector3d(0, 0, 1), new Vector3d(0, 0, -1) };
        for (int i = 0; i < 6; ++i) speck[i] = m.AppendVertex(new Vector3d(0.93, 0, 0) + 0.02 * dirs[i]);
        for (int i = 0; i < 4; ++i) {      // (turned inwards: a hollow space)
            m.AppendTriangle(speck[(i + 1) % 4], speck[i], speck[4]);
            m.AppendTriangle(speck[i], speck[(i + 1) % 4], speck[5]);
        }
        return m;
    }
}
