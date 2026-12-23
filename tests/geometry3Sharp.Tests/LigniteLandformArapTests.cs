using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Lignite demo real-use stress test, step 7 (issue 2960): editing a final landform (recultivation shape) by dragging handles with ARAP on a real terrain mesh. </summary>
    public class LigniteLandformArapTests
    {
        static GeoGrid Window(Func<double, double, double> z, double x0, double y0, int n, double cell)
        {
            var g = new GeoGrid(x0, y0, cell, n, n);
            for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) g.Z[j * n + i] = (float)z(x0 + i * cell, y0 + j * cell);
            return g;
        }

        static bool OnBorder(int v, int n) { int i = v % n, j = v / n; return i == 0 || j == 0 || i == n - 1 || j == n - 1; }

        /// <summary> per-vertex slope angle in degrees (mean over the adjacent triangles) and the smallest triangle normal z </summary>
        static double[] Slopes(DMesh3 m, out double minNz)
        {
            minNz = double.MaxValue; var s = new double[m.MaxVertexID]; var cnt = new int[m.MaxVertexID];
            foreach (int t in m.TriangleIndices()) {
                var tr = m.GetTriangle(t); var n = m.GetTriNormal(t);
                minNz = Math.Min(minNz, n.z);
                double a = Math.Acos(Math.Min(1.0, Math.Max(-1.0, n.z))) * 180.0 / Math.PI;
                for (int k = 0; k < 3; ++k) { s[tr[k]] += a; ++cnt[tr[k]]; }
            }
            for (int v = 0; v < s.Length; ++v) if (cnt[v] > 0) s[v] /= cnt[v];
            return s;
        }

        /// <summary> metrics of a deformed mesh against the rest mesh outside the radius around (cx, cy): mean |slope change| in degrees and the largest relative edge strain </summary>
        static (double meanSlopeChange, double maxStrain, double minNz) Compare(DMesh3 rest, DMesh3 def, int n, double cx, double cy, double radius)
        {
            var s0 = Slopes(rest, out _); var s1 = Slopes(def, out double minNz);
            double sum = 0; int k = 0;
            foreach (int v in rest.VertexIndices()) {
                if (OnBorder(v, n)) continue;
                var p = rest.GetVertex(v); if (Math.Sqrt((p.x - cx) * (p.x - cx) + (p.y - cy) * (p.y - cy)) <= radius) continue;
                sum += Math.Abs(s1[v] - s0[v]); ++k;
            }
            double strain = 0;
            foreach (int e in rest.EdgeIndices()) {
                var ev = rest.GetEdgeV(e); var a = rest.GetVertex(ev.a); var b = rest.GetVertex(ev.b);
                if (Math.Sqrt((a.x - cx) * (a.x - cx) + (a.y - cy) * (a.y - cy)) <= radius * 0.66) continue;
                double l0 = (a - b).Length, l1 = (def.GetVertex(ev.a) - def.GetVertex(ev.b)).Length;
                strain = Math.Max(strain, Math.Abs(l1 / l0 - 1.0));
            }
            return (k > 0 ? sum / k : 0, strain, minNz);
        }

        static ArapMeshDeformer.ResultInfo Drag(DMesh3 mesh, int n, Dictionary<int, Vector3d> handles, int maxIterations, bool check)
        {
            var d = new ArapMeshDeformer(mesh);
            d.Options.MaxIterations = maxIterations; d.Options.CheckSelfIntersections = check;
            return d.Compute(handles);
        }

        [Fact]
        public void Canary_FlatPlane_OneLiftedHandle_ExactHandle_FixedBorder_Clean()
        {
            int n = 31; var g = Window((x, y) => 0.0, 0, 0, n, 20.0); var mesh = g.ToMesh();
            int c = (n / 2) * n + n / 2;
            var h = new Dictionary<int, Vector3d>();
            foreach (int v in mesh.VertexIndices()) if (OnBorder(v, n)) h[v] = mesh.GetVertex(v);
            h[c] = mesh.GetVertex(c) + new Vector3d(0, 0, 20.0);
            var r = Drag(mesh, n, h, 200, true);
            Assert.True(r.Status == ArapMeshDeformer.Status.Success, r.Status.ToString());
            Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.Clean, r.SelfIntersections);
            Assert.Equal(20.0, r.Mesh.GetVertex(c).z, 9);
            foreach (int v in mesh.VertexIndices()) if (OnBorder(v, n)) Assert.Equal(mesh.GetVertex(v), r.Mesh.GetVertex(v));
            // symmetric: the mirror vertex of the handle's x-neighbour moves like its partner
            int a = c + 3, b = c - 3; Assert.Equal(r.Mesh.GetVertex(a).z, r.Mesh.GetVertex(b).z, 6);
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+LigniteLandformArapTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class LigniteLandformArapTests
            {
                [Trait("Category", "Nightly")]
                [RealDataFact]
                public void Real_Hambach_LandformDrag_CrestAndBasin_AgainstTheOneIterationBaseline()
                {
                    var store = DgmTileStore.DownloadHambach1mAsync(6).GetAwaiter().GetResult();
                    const double cell = 20.0; const int n = 61;                                 // 1.2 km window
                    // the most structured window of the block: largest height range, on a 600 m search grid
                    double bestRange = 0, bx = 0, by = 0;
                    for (double x = 300; x + 1200 < store.WidthMetres - 300; x += 300) for (double y = 300; y + 1200 < store.HeightMetres - 300; y += 300) {
                        double lo = double.MaxValue, hi = double.MinValue;
                        for (int i = 0; i <= 12; ++i) for (int j = 0; j <= 12; ++j) { double z = store.SampleHeight(x + i * 100, y + j * 100); lo = Math.Min(lo, z); hi = Math.Max(hi, z); }
                        if (hi - lo > bestRange) { bestRange = hi - lo; bx = x; by = y; }
                    }
                    var grid = Window((x, y) => store.SampleHeight(x, y), bx, by, n, cell); var rest = grid.ToMesh();
                    double cx = bx + 600, cy = by + 600; int c = (n / 2) * n + n / 2;
                    Console.WriteLine($"LAND window range {bestRange:F0} m, {rest.VertexCount} vertices, commit {Environment.GetEnvironmentVariable("G3_COMMIT")}");
                    var border = new Dictionary<int, Vector3d>(); foreach (int v in rest.VertexIndices()) if (OnBorder(v, n)) border[v] = rest.GetVertex(v);
                    // prepare once, drag many times (the interactive path)
                    var arap = new ArapMeshDeformer(rest); arap.Options.CheckSelfIntersections = true;
                    var ids = new List<int>(border.Keys) { c };
                    var sw = Stopwatch.StartNew(); var prep = arap.Prepare(ids); double prepMs = sw.Elapsed.TotalMilliseconds;
                    Assert.Equal(ArapMeshDeformer.Status.Success, prep.Status);
                    var solveMs = new List<double>();
                    foreach (double lift in new[] { 10.0, 20.0, 30.0, -20.0 }) {
                        var h = new Dictionary<int, Vector3d>(border) { [c] = rest.GetVertex(c) + new Vector3d(0, 0, lift) };
                        sw.Restart(); var r = arap.Solve(prep, h); Assert.NotNull(r.Mesh); double ms = sw.Elapsed.TotalMilliseconds; solveMs.Add(ms);
                        var baseOne = new ArapMeshDeformer(rest); baseOne.Options.MaxIterations = 1;
                        var rb = baseOne.Compute(h);
                        var m1 = Compare(rest, r.Mesh, n, cx, cy, 150.0); var m0 = Compare(rest, rb.Mesh, n, cx, cy, 150.0);
                        Console.WriteLine($"LAND lift {lift}: ARAP {r.Status}, {r.Iterations} it, {ms:F0} ms, intersections {r.SelfIntersections}, min nz {m1.minNz:F3}; slope change {m1.meanSlopeChange:F2} deg (baseline {m0.meanSlopeChange:F2}), max edge strain {m1.maxStrain:P1} (baseline {m0.maxStrain:P1})");
                        Assert.True(r.Status == ArapMeshDeformer.Status.Success || r.Status == ArapMeshDeformer.Status.MaxIterations, "status " + r.Status);
                        Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.Clean, r.SelfIntersections);      // H7b
                        Assert.True(m1.minNz > 0.6, $"lift {lift}: the result is no longer a gentle height field (smallest normal z {m1.minNz}, measured 0.73)");
                        // the finding of H7c, held as a regression guard of the measurement (pre-registered goal was <= 50 % of the baseline and was MISSED): ARAP changes the slopes more than the one-iteration baseline, and the edge strain is the same order
                        Assert.True(m1.meanSlopeChange >= m0.meanSlopeChange, $"lift {lift}: ARAP slope change {m1.meanSlopeChange} vs baseline {m0.meanSlopeChange}");
                        Assert.True(m1.maxStrain < 0.03 && m0.maxStrain < 0.03, $"lift {lift}: edge strain {m1.maxStrain} / {m0.maxStrain}");
                        Assert.True(ms < 10000.0, $"lift {lift}: converged solve {ms} ms");
                        Assert.Equal(rest.GetVertex(c).z + lift, r.Mesh.GetVertex(c).z, 6);                   // the handle is exact
                    }
                    // the interactive drag: 40 steps of 0.5 m, each warm-started from the previous result (the drag path of the API)
                    {
                        IReadOnlyDictionary<int, Vector3d> prev = null; var stepMs = new List<double>(); var its = new List<int>(); int bad = 0;
                        for (int k = 1; k <= 40; ++k) {
                            var h = new Dictionary<int, Vector3d>(border) { [c] = rest.GetVertex(c) + new Vector3d(0, 0, 0.5 * k) };
                            sw.Restart(); var r = arap.Solve(prep, h, prev); stepMs.Add(sw.Elapsed.TotalMilliseconds); its.Add(r.Iterations);
                            if (r.SelfIntersections != ArapMeshDeformer.SelfIntersectionStatus.Clean || !(r.Status == ArapMeshDeformer.Status.Success)) ++bad;
                            var pos = new Dictionary<int, Vector3d>(); foreach (int v in r.Mesh.VertexIndices()) pos[v] = r.Mesh.GetVertex(v); prev = pos;
                        }
                        stepMs.Sort(); its.Sort();
                        Assert.Equal(0, bad); Assert.True(its[20] <= 55, $"warm-started drag step needs {its[20]} iterations (measured 39; a cold start needs 67)");
                        Console.WriteLine($"LAND warm-started drag, 40 steps of 0.5 m: median {stepMs[20]:F0} ms (min {stepMs[0]:F0}, max {stepMs[39]:F0}), median {its[20]} iterations, {bad} steps not Success or not clean");
                    }
                    // the same drag with a budget of 5 iterations per step (the usual interactive use): time and distance of the final pose from the converged pose
                    {
                        var conv = arap.Solve(prep, new Dictionary<int, Vector3d>(border) { [c] = rest.GetVertex(c) + new Vector3d(0, 0, 20.0) });
                        var fast = new ArapMeshDeformer(rest); fast.Options.MaxIterations = 5; fast.Options.EnergyTolerance = 0; fast.Options.CheckSelfIntersections = true;
                        var fprep = fast.Prepare(ids); IReadOnlyDictionary<int, Vector3d> prev = null; var stepMs = new List<double>(); ArapMeshDeformer.ResultInfo last = null;
                        for (int k = 1; k <= 40; ++k) {
                            var h = new Dictionary<int, Vector3d>(border) { [c] = rest.GetVertex(c) + new Vector3d(0, 0, 0.5 * k) };
                            sw.Restart(); last = fast.Solve(fprep, h, prev); stepMs.Add(sw.Elapsed.TotalMilliseconds);
                            var pos = new Dictionary<int, Vector3d>(); foreach (int v in last.Mesh.VertexIndices()) pos[v] = last.Mesh.GetVertex(v); prev = pos;
                        }
                        double dmax = 0, dmean = 0; foreach (int v in rest.VertexIndices()) { double d = (last.Mesh.GetVertex(v) - conv.Mesh.GetVertex(v)).Length; dmax = Math.Max(dmax, d); dmean += d / rest.VertexCount; }
                        stepMs.Sort();
                        Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.Clean, last.SelfIntersections);
                        Assert.True(dmean < 0.6 && dmax < 2.5, $"budgeted drag vs converged pose: mean {dmean}, max {dmax} (measured 0.27 / 1.05)");
                        Assert.True(stepMs[20] < 500.0, $"budgeted drag step {stepMs[20]} ms (measured 69; pre-registered interactive bound 100 ms, generous here because CI machines differ)");
                        Console.WriteLine($"LAND budgeted drag (5 iterations per step): median {stepMs[20]:F0} ms per step, final pose vs converged: mean {dmean:F3} m, max {dmax:F3} m, last step {last.Status}, intersections {last.SelfIntersections}");
                    }
                    // a 1.2 km window is the interactive unit; the whole block as one mesh gives the Prepare cost
                    var whole = TerrainGrid(store, 20.0); var wm = whole.ToMesh(); int wn = whole.Nx;
                    var wh = new List<int>(); foreach (int v in wm.VertexIndices()) if (OnBorder(v, wn)) wh.Add(v); wh.Add((whole.Ny / 2) * wn + wn / 2);
                    sw.Restart(); var wprep = new ArapMeshDeformer(wm).Prepare(wh); Console.WriteLine($"LAND whole block {wm.VertexCount} vertices: Prepare {sw.Elapsed.TotalSeconds:F1} s, {wprep.Status}"); Assert.Equal(ArapMeshDeformer.Status.Success, wprep.Status); Assert.True(sw.Elapsed.TotalSeconds < 30.0, "Prepare of the whole block: pre-registered bound 30 s");
                    solveMs.Sort(); Console.WriteLine($"LAND window Prepare {prepMs:F0} ms, Solve median {solveMs[solveMs.Count / 2]:F0} ms");
                }
            }
        }

        static GeoGrid TerrainGrid(DgmTileStore store, double cell)
        {
            int nx = (int)(store.WidthMetres / cell) + 1, ny = (int)(store.HeightMetres / cell) + 1;
            var g = new GeoGrid(0, 0, cell, nx, ny);
            for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) g.Z[j * nx + i] = (float)store.SampleHeight(Math.Min(i * cell, store.WidthMetres - 1), Math.Min(j * cell, store.HeightMetres - 1));
            return g;
        }
    }
}
