// The second attempt of PolyhedralGeodesicDistance on real meshes (#3387, #3424): the model as it is and as marching cubes output (64 cells), up to three seeded sources each.
// Per source: the first run alone (status, time), then the second attempt whatever the first said (proven, time, bound). Where both answer, the first is compared with the proven distances.
// Rows hold counts, times and ratios only.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

static partial class Program
{
    static void GeodesicProven(DMesh3 mesh, ulong seed)
    {
        GeodesicCanary();
        var rng = new Rng(seed);
        GeodesicVariant("raw", mesh, rng);
        double cell = mesh.CachedBounds.MaxDim / 64;
        var sd = new MeshSignedDistanceGrid(mesh, cell); sd.Compute();
        var mc = new MarchingCubes { Implicit = new DenseGridTrilinearImplicit(sd.Grid, sd.GridOrigin, sd.CellSize), Bounds = mesh.CachedBounds, CubeSize = cell };
        mc.Bounds.Expand(3 * cell); mc.Generate();
        if (mc.Mesh.TriangleCount > 0) GeodesicVariant("mc", mc.Mesh, rng); else row["mc_empty"] = true;
    }

    static PolyhedralGeodesicDistance Second(DMesh3 m) => new PolyhedralGeodesicDistance(m) { MaxWindows = 1, WorkFollowsMaxWindows = false, CancelRequested = Deadline(120) };

    // a cube with a known distance (corner to corner: the square root of 5), and a planted error the comparison has to see
    static void GeodesicCanary()
    {
        var gen = new GridBox3Generator { Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), 0.5 * Vector3d.One), EdgeVertices = 5, NoSharedVertices = false }; gen.Generate();
        DMesh3 m = gen.MakeDMesh();
        int a = m.VertexIndices().First(v => m.GetVertex(v).Length < 1e-9), b = m.VertexIndices().First(v => (m.GetVertex(v) - Vector3d.One).Length < 1e-9);
        var g = Second(m); g.Compute(new[] { a });
        var first = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; first.Compute(new[] { a });
        double off = Disagreement(m, first, g), root = Math.Sqrt(5);
        first.Distance[b] += 1e-6; double planted = Disagreement(m, first, g);
        bool ok = g.Proven && g.Distance[b] >= root - 1e-14 && g.Distance[b] - g.MaxErrorBound <= root + 1e-14 && off == 0 && planted > 1e-7;
        // the L shape of #3424: 2.5 before the correction, 1 + sqrt(1.25) with it (else the comparison of both runs below could not see a difference)
        const double u = 1.0 / (1 << 26); var l = new DMesh3();
        foreach (var (x, y) in new[] { (0.0, 0.0), (2, 0), (0, 1), (1, 1), (1, 2), (u, 1), (2, 16 * u), (2, 2), (1 + 6 * u, 1 + 6 * u), (1.5, 2) }) l.AppendVertex(new Vector3d(x, y, 0));
        foreach (var (p, q, r) in new[] { (0, 5, 2), (5, 6, 3), (1, 5, 0), (5, 1, 6), (6, 8, 3), (9, 6, 7), (8, 6, 4), (8, 4, 3), (4, 6, 9) }) l.AppendTriangle(p, q, r);
        var old = new PolyhedralGeodesicDistance(l) { SecondAttempt = false, BeforeSplit = true }; old.Compute(new[] { 2 }); var now = new PolyhedralGeodesicDistance(l) { SecondAttempt = false }; now.Compute(new[] { 2 });
        ok &= Math.Abs(now.Distance[9] - (1 + Math.Sqrt(1.25))) < 1e-9; var q8 = new DMesh3(); foreach (var (x, y) in new[] { (-1.5684864526847377, -8.493079803884029E-07), (-1.5684858363238163, -8.535571396350861E-07), (0.5, -1), (0.8438436455908231, -5.029141902923584E-08), (1, 0), (0, 0), (0.0005730929551646113, 8.032657206058502E-09), (0.5, 1) }) q8.AppendVertex(new Vector3d(x, y, 0)); foreach (var (p, q, r) in new[] { (0, 1, 3), (0, 2, 1), (1, 2, 3), (3, 2, 4), (5, 3, 4), (5, 4, 6), (5, 6, 7), (6, 4, 7) }) q8.AppendTriangle(p, q, r);
        old = new PolyhedralGeodesicDistance(q8) { SecondAttempt = false, BeforeSplit = true }; old.Compute(new[] { 0 }); now = new PolyhedralGeodesicDistance(q8) { SecondAttempt = false }; now.Compute(new[] { 0 }); row["canary_before"] = old.MaxErrorBound; row["canary_after"] = now.MaxErrorBound; row["canary_d5"] = now.Distance[5];
        row["canary"] = ok ? "ok" : "failed";
        if (!ok) Defect("canary", 1);
    }

    // by how much (of the extent) a distance of the first run lies outside the bounds of the proven one and its own; > 0: too long, < 0: too short
    static double Disagreement(DMesh3 m, PolyhedralGeodesicDistance first, PolyhedralGeodesicDistance proven)
    {
        double worst = 0;
        foreach (int v in m.VertexIndices()) {
            double high = first.Distance[v] - first.MaxErrorBound - proven.Distance[v], low = proven.Distance[v] - proven.MaxErrorBound - first.Distance[v] - first.MaxErrorBound;
            if (high > Math.Abs(worst)) worst = high; else if (low > Math.Abs(worst)) worst = -low;
        }
        return worst / m.CachedBounds.MaxDim;
    }

    static void GeodesicVariant(string name, DMesh3 whole, Rng rng)
    {
        var cc = new MeshConnectedComponents(whole); cc.FindConnectedT();
        DMesh3 m = Compact(new DSubmesh3(whole, cc.Components[cc.LargestByCount].Indices).SubMesh);
        double extent = m.CachedBounds.MaxDim, height = double.MaxValue;
        foreach (int t in m.TriangleIndices()) {
            Index3i tv = m.GetTriangle(t); Vector3d a = m.GetVertex(tv.a), b = m.GetVertex(tv.b), c = m.GetVertex(tv.c);
            double side = Math.Max((b - a).Length, Math.Max((c - b).Length, (a - c).Length)); height = Math.Min(height, side > 0 ? (b - a).Cross(c - a).Length / side : 0);
        }
        row[name + "_verts"] = m.VertexCount; row[name + "_min_height_over_extent"] = height / extent;
        var total = Stopwatch.StartNew();
        for (int k = 0; k < 3 && total.Elapsed.TotalSeconds < 45; ++k) {
            string key = $"{name}{k}_"; int s = rng.Below(m.MaxVertexID);
            // the run before the correction and the one with it, in turns first; the same distances bit for bit?
            PolyhedralGeodesicDistance before = null; long beforeMs = 0;
            void Before() { var wb = Stopwatch.StartNew(); before = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, BeforeSplit = true, CancelRequested = Deadline(budgetS) }; before.Compute(new[] { s }); beforeMs = wb.ElapsedMilliseconds; }
            if (k % 2 == 0) Before();
            var w = Stopwatch.StartNew();
            var first = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, CancelRequested = Deadline(budgetS) }; PolyhedralGeodesicStatus st = first.Compute(new[] { s });
            row[key + "first"] = st.ToString(); row[key + "first_ms"] = w.ElapsedMilliseconds; row[key + "first_bound"] = first.MaxErrorBound / extent;
            if (k % 2 == 1) Before();
            row[key + "before"] = before.Status.ToString(); row[key + "before_ms"] = beforeMs; row[key + "before_windows"] = before.Windows; row[key + "before_bound"] = before.MaxErrorBound / extent; row[key + "R"] = first.WorstR; row[key + "C"] = first.WorstC; row[key + "far"] = m.VertexIndices().Max(v => Math.Abs(before.Distance[v] - first.Distance[v]) / extent); row[key + "first_windows"] = first.Windows;
            row[key + "changed"] = m.VertexIndices().Count(v => BitConverter.DoubleToInt64Bits(before.Distance[v]) != BitConverter.DoubleToInt64Bits(first.Distance[v]));
            w.Restart(); var g = Second(m); PolyhedralGeodesicStatus st2 = g.Compute(new[] { s });
            row[key + "second"] = g.Proven ? "proven" : st2.ToString(); row[key + "second_ms"] = w.ElapsedMilliseconds; row[key + "work"] = g.SecondWork; row[key + "bound"] = g.MaxErrorBound / extent;
            if (!g.Proven) continue;
            double[] edges = Dijkstra(m, s); Vector3d ps = m.GetVertex(s);
            foreach (int v in m.VertexIndices()) {
                double line = (m.GetVertex(v) - ps).Length, d = g.Distance[v];
                if (!(d >= line * (1 - 1e-12) - 1e-14 * extent && d - g.MaxErrorBound <= edges[v] + 1e-12 * extent)) Defect(name + "_proven_outside_line_and_edges", Math.Max(line - d, d - edges[v]) / extent);
            }
            if (st != PolyhedralGeodesicStatus.Ok) continue;
            double off = Disagreement(m, first, g); row[key + "disagree"] = off;
            row[key + "diff"] = m.VertexIndices().Max(v => Math.Abs(first.Distance[v] - g.Distance[v])) / extent;      // (without regard to the bounds)
            if (Math.Abs(off) > 1e-12) Defect(name + "_first_run_wrong", Math.Abs(off));
        }
    }
}
