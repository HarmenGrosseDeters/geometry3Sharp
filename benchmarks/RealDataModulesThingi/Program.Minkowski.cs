// Real-data check for ExactMeshMinkowskiSum (issue #3077): a closed model with a small convex tool (2 % of the diagonal: a cube and an icosahedron in general
// position), without the work limits (MaxPatchHulls, MaxArrangementPieces), within budget_s. The row holds what each limit would have to be
// (patch_count, arrangement_pieces) and whether the default limits of the library refuse the case, so that limits can be chosen from the rows.
// The judge shares no code with the library: a triangle of the model is clipped against the faces of the tool placed at the point.
// Points closer to a change than the margin are left out and counted. One row per case, no geometry.
//   canary-plate-hole: a plate 5 x 5 x 1 with a hole 1 x 1 and a cube of edge 2 gives exactly 7 * 7 * 3 = 147 (the cube covers the hole);
//   the judge must also find two planted errors.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using g3;
using gs;

static partial class Program
{
    static DMesh3 MakePlateWithHole()
    {
        // (no T-junctions: the 8 cells of a 3 x 3 grid around the hole, walls outside and in the hole)
        double[] at = { 0, 2, 3, 5 };
        var m = new DMesh3();
        var index = new Dictionary<(int, int, int), int>();
        int V(int i, int j, int k)
        {
            if (index.TryGetValue((i, j, k), out int v) == false)
                index[(i, j, k)] = v = m.AppendVertex(new Vector3d(at[i], at[j], k));
            return v;
        }
        bool Full(int i, int j) => i >= 0 && j >= 0 && i < 3 && j < 3 && (i != 1 || j != 1);
        void Quad(int a, int b, int c, int d) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) {
                if (Full(i, j) == false) continue;
                Quad(V(i, j, 1), V(i + 1, j, 1), V(i + 1, j + 1, 1), V(i, j + 1, 1));
                Quad(V(i, j, 0), V(i, j + 1, 0), V(i + 1, j + 1, 0), V(i + 1, j, 0));
                if (Full(i, j - 1) == false) Quad(V(i, j, 0), V(i + 1, j, 0), V(i + 1, j, 1), V(i, j, 1));
                if (Full(i + 1, j) == false) Quad(V(i + 1, j, 0), V(i + 1, j + 1, 0), V(i + 1, j + 1, 1), V(i + 1, j, 1));
                if (Full(i, j + 1) == false) Quad(V(i + 1, j + 1, 0), V(i, j + 1, 0), V(i, j + 1, 1), V(i + 1, j + 1, 1));
                if (Full(i - 1, j) == false) Quad(V(i, j + 1, 0), V(i, j, 0), V(i, j, 1), V(i, j + 1, 1));
            }
        return m;
    }

    static DMesh3 MakeIcosahedron(double radius)
    {
        double t = 0.5 * (1 + Math.Sqrt(5));
        var points = new List<Vector3d>();
        foreach (double s in new[] { -1.0, 1.0 })
            foreach (double u in new[] { -t, t }) {
                points.Add(new Vector3d(0, s, u));
                points.Add(new Vector3d(s, u, 0));
                points.Add(new Vector3d(u, 0, s));
            }
        var q = Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 23);
        return ConvexHull3.Compute(points.Select(p => q * (radius * p.Normalized)).ToList());
    }

    static void Minkowski(DMesh3 mesh, double diag, ulong seed, string id)
    {
        double volIn = MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x;
        row["vol_in"] = volIn;
        if (id == "canary-plate-hole") {
            var tool = MakeClosedBox(-1, -1, -1, 1, 1, 1);
            MinkowskiCase(mesh, tool, "cube", diag, seed);
            if (row.TryGetValue("cube_vol", out object v) == false || Math.Abs((double)v - 147.0) > 1e-9)
                Defect("canary_volume", 1);
            // the judge must find two planted errors: a tool that is 2 % smaller, and a hole that is filled although the tool (edge 0.4) leaves it open
            var small = new ExactMeshMinkowskiSum(mesh, MakeClosedBox(-0.98, -0.98, -0.98, 0.98, 0.98, 0.98));
            if (small.Compute() == false || JudgeMinkowski(mesh, tool, small.Result, diag, seed, 400, out _, out _) == 0)
                Defect("canary_judge_missed_the_small_tool", 1);
            if (JudgeMinkowski(mesh, MakeClosedBox(-0.2, -0.2, -0.2, 0.2, 0.2, 0.2), MakeClosedBox(-0.2, -0.2, -0.2, 5.2, 5.2, 1.2), diag, seed, 4000, out _, out _) == 0)
                Defect("canary_judge_missed_the_filled_hole", 1);
            return;
        }
        if (volIn <= 0.0) { skipped = true; refused = "non-positive input volume"; return; }
        double h = 0.01 * diag;
        foreach (string name in new[] { "cube", "ico" }) {
            DMesh3 tool = name == "cube" ? MakeClosedBox(-h, -h, -h, h, h, h) : MakeIcosahedron(h);
            MinkowskiCase(mesh, tool, name, diag, seed);
        }
    }

    static void MinkowskiCase(DMesh3 mesh, DMesh3 tool, string name, double diag, ulong seed)
    {
        string p = name + "_";
        using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(Math.Max(1.0, budgetS)));
        var op = new ExactMeshMinkowskiSum(mesh, tool) { Cancellation = cts.Token };
        long maxHulls = op.MaxPatchHulls, maxPieces = op.MaxArrangementPieces;
        op.MaxPatchHulls = int.MaxValue;
        op.MaxArrangementPieces = 0;
        var sw = Stopwatch.StartNew();
        bool ok = op.Compute();
        long ms = sw.ElapsedMilliseconds;
        row[p + "ms"] = ms;
        row[p + "status"] = op.Status.ToString();
        row[p + "path"] = op.ExecutionPath.ToString();
        foreach (string k in new[] { "coplanar_patch_count", "patch_count", "arrangement_pieces", "union_calls", "rounding_edits", "single_patch_retry" })
            if (op.Counts.TryGetValue(k, out long n)) row[p + k] = n;
        op.Counts.TryGetValue("patch_count", out long hulls);
        op.Counts.TryGetValue("arrangement_pieces", out long pieces);
        row[p + "default_limits_refuse"] = hulls > maxHulls || (maxPieces > 0 && pieces > maxPieces);
        row[p + "peak_mb"] = Process.GetCurrentProcess().PeakWorkingSet64 >> 20;
        if (ms > 20000) Defect(p + "over_20s", ms / 1000.0);
        if (ok == false) {
            row[p + "error"] = Head(op.Error);
            refused = name + ": " + op.Status;
            return;
        }
        DMesh3 res = op.Result;
        row[p + "tris"] = res.TriangleCount;
        row[p + "vol"] = MeshMeasurements.VolumeArea(res, res.TriangleIndices(), res.GetVertex).x;
        row[p + "drift_over_diag"] = op.MaxRoundingDrift / diag;
        string notClean = MeshRobustRepair.NotCleanReason(res, checkSelfIntersections: true);
        if (string.IsNullOrEmpty(notClean) == false || op.RoundingClean == false) {
            row[p + "not_clean"] = Head(string.IsNullOrEmpty(notClean) ? "RoundingClean is false" : notClean);
            Defect(p + "not_clean", 1);
            return;
        }
        int wrong = JudgeMinkowski(mesh, tool, res, diag, seed ^ 0x3077UL, 400, out int judged, out int undecided);
        row[p + "judged"] = judged; row[p + "undecided"] = undecided; row[p + "wrong"] = wrong;
        if (wrong > 0) Defect(p + "wrong_points", wrong);
        if (judged < 200) Defect(p + "too_few_points", judged);
    }

    // Points beside the surface of the result, on both sides of it and at random in its box, against the definition of the sum: x is inside where the tool
    // placed at x (mirrored) meets the solid.
    static int JudgeMinkowski(DMesh3 mesh, DMesh3 tool, DMesh3 result, double diag, ulong seed, int probes, out int judged, out int undecided)
    {
        double margin = 1e-4 * diag;        // (well above the largest move of the rounding, 1e-5)
        var solid = new DMeshAABBTree3(mesh, true);
        var sum = new DMeshAABBTree3(result, true);
        solid.WindingNumber(Vector3d.Zero);
        sum.WindingNumber(Vector3d.Zero);
        AxisAlignedBox3d box = result.GetBounds(), reach = tool.GetBounds();
        // the faces of the mirrored tool: n . y <= d
        var planes = new List<(Vector3d n, double d)>();
        foreach (int t in tool.TriangleIndices()) {
            Vector3d n = -tool.GetTriNormal(t);
            planes.Add((n, n.Dot(-tool.GetVertex(tool.GetTriangle(t).a))));
        }
        var tris = result.TriangleIndices().ToList();
        var rng = new Rng(seed);
        judged = undecided = 0;
        int wrong = 0;
        for (int i = 0; i < probes; ++i) {
            Vector3d x;
            if (i % 4 == 0)
                x = new Vector3d(box.Min.x + rng.Uniform() * box.Width, box.Min.y + rng.Uniform() * box.Height, box.Min.z + rng.Uniform() * box.Depth);
            else {
                int t = tris[rng.Below(tris.Count)];
                x = result.GetTriCentroid(t) + (i % 2 == 0 ? 1 : -1) * (3 + 30 * rng.Uniform()) * margin * result.GetTriNormal(t);
            }
            bool small = Meets(mesh, solid, planes, reach, x, -margin), large = Meets(mesh, solid, planes, reach, x, margin);
            if (small != large) { undecided++; continue; }
            judged++;
            if (small != Math.Abs(sum.WindingNumber(x)) > 0.5) wrong++;
        }
        return wrong;
    }

    // does the mirrored tool at x, grown by grow, meet the solid?
    static bool Meets(DMesh3 mesh, DMeshAABBTree3 solid, List<(Vector3d n, double d)> planes, AxisAlignedBox3d reach, Vector3d x, double grow)
    {
        if (Math.Abs(solid.WindingNumber(x)) > 0.5)
            return true;                    // (the tools hold the origin)
        var q = new AxisAlignedBox3d(x - reach.Max, x - reach.Min);
        q.Expand(Math.Abs(grow));
        q.Expand(1e-6 * (1 + q.Max.MaxAbs + q.Min.MaxAbs));       // (the boxes of the walk are floats)
        var qf = new AxisAlignedBox3f((Vector3f)q.Min, (Vector3f)q.Max);
        bool met = false;
        var walk = new DMeshAABBTree3.TreeTraversal() {
            NextBoxF = (b, depth) => met == false && b.Intersects(qf),
            NextTriangleF = t => {
                if (met) return;
                Index3i f = mesh.GetTriangle(t);
                var poly = new List<Vector3d> { mesh.GetVertex(f.a) - x, mesh.GetVertex(f.b) - x, mesh.GetVertex(f.c) - x };
                foreach ((Vector3d n, double d) in planes) {
                    var next = new List<Vector3d>();
                    for (int i = 0; i < poly.Count; ++i) {
                        Vector3d a = poly[i], b = poly[(i + 1) % poly.Count];
                        double da = n.Dot(a) - d - grow, db = n.Dot(b) - d - grow;
                        if (da <= 0) next.Add(a);
                        if ((da < 0 && db > 0) || (da > 0 && db < 0)) next.Add(a + da / (da - db) * (b - a));
                    }
                    poly = next;
                    if (poly.Count == 0) return;
                }
                met = true;
            }
        };
        solid.DoTraversal(walk);
        return met;
    }
}
