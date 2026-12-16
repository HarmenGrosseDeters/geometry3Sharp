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
    /// <summary>
    /// Lignite demo as a real-use stress test, step 4 (issue 2960): geology layers as closed solids, inside/outside by the winding number,
    /// tonnage by the tet block model, and the remaining seam as an exact boolean against the terrain. The synthetic cases run in CI;
    /// the real Hambach DGM1 cases need the NRW download and run with G3_REAL_TERRAIN=1 (Nightly).
    /// </summary>
    public class LigniteGeologyVolumeTests
    {
        // ------------------------------------------------------------------ oracles (independent of the meshes)

        /// <summary> triangle-linear height of a grid at x, y on the grid's own diagonals (v00,v10,v11) and (v00,v11,v01), the surface that GeoGrid.ToMesh builds </summary>
        static double TriLin(GeoGrid g, double x, double y)
        {
            double fx = Math.Clamp((x - g.X0) / g.Cell, 0.0, g.Nx - 1.0), fy = Math.Clamp((y - g.Y0) / g.Cell, 0.0, g.Ny - 1.0);
            int i = Math.Min((int)fx, g.Nx - 2), j = Math.Min((int)fy, g.Ny - 2);
            double tx = fx - i, ty = fy - j;
            double z00 = g.Z[j * g.Nx + i], z10 = g.Z[j * g.Nx + i + 1], z01 = g.Z[(j + 1) * g.Nx + i], z11 = g.Z[(j + 1) * g.Nx + i + 1];
            return tx >= ty ? z00 + tx * (z10 - z00) + ty * (z11 - z10) : z00 + tx * (z11 - z01) + ty * (z01 - z00);
        }

        /// <summary> volume of a closed mesh summed about its own centroid of vertices (a tiny component at world coordinates is cancellation noise otherwise) </summary>
        static double Volume(DMesh3 m)
        {
            var o = Vector3d.Zero; int n = 0;
            foreach (int v in m.VertexIndices()) { o += m.GetVertex(v); ++n; }
            o /= Math.Max(1, n);
            double s = 0;
            foreach (int t in m.TriangleIndices()) {
                var tr = m.GetTriangle(t);
                s += (m.GetVertex(tr.a) - o).Cross(m.GetVertex(tr.b) - o).Dot(m.GetVertex(tr.c) - o) / 6.0;
            }
            return s;
        }

        struct P { public double X, Y; public double[] V; }

        /// <summary> clips a convex polygon (vertices with linear value vectors) to f >= 0 where f is linear in the values </summary>
        static List<P> Clip(List<P> poly, Func<double[], double> f)
        {
            var res = new List<P>();
            for (int i = 0; i < poly.Count; ++i) {
                var a = poly[i]; var b = poly[(i + 1) % poly.Count];
                double fa = f(a.V), fb = f(b.V);
                if (fa >= 0) res.Add(a);
                if ((fa >= 0) != (fb >= 0)) {
                    double t = fa / (fa - fb);
                    var v = new double[a.V.Length];
                    for (int k = 0; k < v.Length; ++k) v[k] = a.V[k] + t * (b.V[k] - a.V[k]);
                    res.Add(new P { X = a.X + t * (b.X - a.X), Y = a.Y + t * (b.Y - a.Y), V = v });
                }
            }
            return res;
        }

        /// <summary> ∫ max(0, min(roof, terrain) − base) over the window, exact for surfaces that are linear on the triangles of one common grid </summary>
        static double RemainingSeamOracle(GeoGrid roof, GeoGrid bas, GeoGrid terr)
        {
            double total = 0;
            for (int j = 0; j + 1 < roof.Ny; ++j)
                for (int i = 0; i + 1 < roof.Nx; ++i) {
                    int q00 = j * roof.Nx + i, q10 = q00 + 1, q01 = q00 + roof.Nx, q11 = q01 + 1;
                    double x0 = roof.X0 + i * roof.Cell, y0 = roof.Y0 + j * roof.Cell, x1 = x0 + roof.Cell, y1 = y0 + roof.Cell;
                    foreach (var tri in new[] { new[] { q00, q10, q11 }, new[] { q00, q11, q01 } }) {
                        var poly = new List<P>();
                        foreach (int q in tri) {
                            int qi = q % roof.Nx, qj = q / roof.Nx;
                            poly.Add(new P { X = roof.X0 + qi * roof.Cell, Y = roof.Y0 + qj * roof.Cell, V = new double[] { roof.Z[q], bas.Z[q], terr.Z[q] } });
                        }
                        var kept = Clip(poly, v => v[2] - v[1]);          // terrain above the base
                        if (kept.Count < 3) continue;
                        // thickness = min(roof, terrain) - base: split by roof <= terrain
                        var lower = Clip(kept, v => v[2] - v[0]);          // roof <= terrain: thickness roof - base
                        var upper = Clip(kept, v => v[0] - v[2]);          // terrain <= roof: thickness terrain - base
                        bool tie = kept.All(v => v.V[0] == v.V[2]);       // roof and terrain coincide on the whole triangle: count it once
                        total += Integrate(lower, v => v[0] - v[1]) + (tie ? 0.0 : Integrate(upper, v => v[2] - v[1]));
                    }
                }
            return total;
        }

        static double Integrate(List<P> poly, Func<double[], double> f)
        {
            double s = 0;
            for (int k = 1; k + 1 < poly.Count; ++k) {
                var a = poly[0]; var b = poly[k]; var c = poly[k + 1];
                double area = 0.5 * Math.Abs((b.X - a.X) * (c.Y - a.Y) - (c.X - a.X) * (b.Y - a.Y));
                s += area * (f(a.V) + f(b.V) + f(c.V)) / 3.0;
            }
            return s;
        }

        /// <summary> exact volume of a layer solid = sum over grid triangles of area x mean thickness (thickness is linear on a triangle) </summary>
        static double PrismOracle(GeoLayer l, bool clampVertices = false)
        {
            double cell2 = l.Top.Cell * l.Top.Cell, s = 0;
            for (int j = 0; j + 1 < l.Top.Ny; ++j)
                for (int i = 0; i + 1 < l.Top.Nx; ++i) {
                    int q00 = j * l.Top.Nx + i, q10 = q00 + 1, q01 = q00 + l.Top.Nx, q11 = q01 + 1;
                    double T(int q) { double t = l.Top.Z[q] - (l.Base != null ? l.Base.Z[q] : l.Top.Z[q] - GeologyModel.FloorBelowM); return clampVertices ? Math.Max(0.0, t) : t; }
                    s += 0.5 * cell2 * (T(q00) + T(q10) + T(q11)) / 3.0 + 0.5 * cell2 * (T(q00) + T(q11) + T(q01)) / 3.0;
                }
            return s;
        }

        // ------------------------------------------------------------------ checks shared by the synthetic and real cases

        static void AssertClosedManifold(DMesh3 m, string what)
        {
            Assert.True(m.TriangleCount > 0, what + " empty");
            Assert.True(m.IsClosed(), what + " not closed");
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly), what + " invalid");
            foreach (int e in m.EdgeIndices()) Assert.True(m.GetEdgeT(e).b != DMesh3.InvalidID, what + " open edge");
        }

        /// <summary> H1 and H2 for every layer: volume against the prism oracle, winding inside test against the triangle-linear oracle; returns (points checked, disagreements) </summary>
        static (int n, int bad) CheckLayerSolid(GeologyModel model, int k, int samples, int seed, Vector3d offset)
        {
            var layer = model.Layers[k];
            var solid = model.BuildLayerSolid(k);
            AssertClosedManifold(solid, layer.Name);
            double vol = Volume(solid), oracle = PrismOracle(layer);
            Assert.True(Math.Abs(vol - oracle) <= 1e-9 * oracle, $"{layer.Name}: solid volume {vol} vs prism oracle {oracle}");
            if (offset != Vector3d.Zero) {          // the same solid in a UTM-like frame: the volume must not depend on the frame
                var shifted = new DMesh3(solid);
                foreach (int v in shifted.VertexIndices()) shifted.SetVertex(v, shifted.GetVertex(v) + offset);
                double v2 = Volume(shifted);
                Assert.True(Math.Abs(v2 - vol) <= 1e-9 * vol, $"{layer.Name}: volume in the shifted frame {v2} vs {vol}");
            }
            var tree = new DMeshAABBTree3(solid, true);
            tree.WindingNumber(Vector3d.Zero);          // builds the winding tree
            var rnd = new Random(seed);
            double w = layer.Top.Cell * (layer.Top.Nx - 1), h = layer.Top.Cell * (layer.Top.Ny - 1);
            int n = 0, bad = 0;
            while (n < samples) {
                double x = rnd.NextDouble() * w, y = rnd.NextDouble() * h;
                double zt = TriLin(layer.Top, x, y), zb = layer.Base != null ? TriLin(layer.Base, x, y) : zt - GeologyModel.FloorBelowM;
                double z = zb - 30.0 + rnd.NextDouble() * (zt - zb + 60.0);
                if (Math.Abs(z - zt) < 0.05 || Math.Abs(z - zb) < 0.05) continue;       // not on the surface
                bool expect = z < zt && z > zb;
                bool got = tree.WindingNumber(new Vector3d(x, y, z)) > 0.5;
                ++n; if (got != expect) ++bad;
            }
            return (n, bad);
        }

        static GeologyModel BoxModel(double cell, int nx, int ny)
        {
            GeoGrid G(double z) { var g = new GeoGrid(0, 0, cell, nx, ny); for (int q = 0; q < g.Z.Length; ++q) g.Z[q] = (float)z; return g; }
            var m = new GeologyModel { Basis = "canary box" };
            m.Layers.Add(new GeoLayer { Name = "box seam", Cls = 3, Top = G(-100.0), Base = G(-170.0) });
            return m;
        }

        // ------------------------------------------------------------------ tests

        [Fact]
        public void Canary_BoxSeam_KnownVolume_Winding_AndFrame()
        {
            var m = BoxModel(500.0, 7, 7);                                   // 3000 x 3000 x 70 m
            var solid = m.BuildLayerSolid(0);
            AssertClosedManifold(solid, "box");
            Assert.Equal(3000.0 * 3000.0 * 70.0, Volume(solid), 3);
            var (n, bad) = CheckLayerSolid(m, 0, 4000, 1, new Vector3d(340000.0, 5640000.0, 0.0));
            Assert.Equal(0, bad); Assert.True(n == 4000);
        }

        [Fact]
        public void PinchedLayers_WedgeAndZeroPatch_StayClosedManifold_WithTheOracleVolume()
        {
            int n = 9; double cell = 100.0;
            foreach (bool wedge in new[] { true, false }) {
                var m = BoxModel(cell, n, n); var l = m.Layers[0];
                for (int j = 0; j < n; ++j)
                    for (int i = 0; i < n; ++i) {
                        double t = wedge ? 70.0 * i / (n - 1) : ((i >= 2 && i <= 5 && j >= 3 && j <= 6) ? 0.0 : 70.0);   // wedge pinches along x = 0; the patch is a hole of zero thickness inside
                        l.Base.Z[j * n + i] = (float)(l.Top.Z[j * n + i] - t);
                    }
                var solid = m.BuildLayerSolid(0);
                AssertClosedManifold(solid, wedge ? "wedge" : "patch");
                Assert.Equal(solid.VertexCount, solid.VertexIndices().Select(v => solid.GetVertex(v)).Distinct().Count());   // the pinched top and base vertices are one vertex
                double oracle = PrismOracle(l);
                Assert.True(Math.Abs(Volume(solid) - oracle) <= 1e-9 * oracle, $"{(wedge ? "wedge" : "patch")}: {Volume(solid)} vs {oracle}");
                if (wedge) Assert.Equal(800.0 * 800.0 * 35.0, oracle, 3);
            }
        }

        [Fact]
        public void BaseAboveTop_IsCollapsedToZeroThickness_AndMatchesTheClampedOracle()
        {
            int n = 9; var m = BoxModel(100.0, n, n); var l = m.Layers[0];
            for (int j = 2; j <= 5; ++j) for (int i = 3; i <= 6; ++i) l.Base.Z[j * n + i] = (float)(l.Top.Z[j * n + i] + 15.0);   // an inverted patch: base 15 m above top
            var solid = m.BuildLayerSolid(0);
            AssertClosedManifold(solid, "inverted patch");
            double oracle = PrismOracle(l, clampVertices: true);
            Assert.True(Math.Abs(Volume(solid) - oracle) <= 1e-9 * oracle, $"{Volume(solid)} vs {oracle}");
            Assert.True(oracle > PrismOracle(l), "the unclamped oracle would be smaller (negative thickness), the solid never is");
        }

        [Fact]
        public void AssumedGeology_FoldedAndFaulted_LayerSolidsAreExactAndWindingAgrees()
        {
            var store = DgmTileStore.CreateFlatForTest(tiles: 2);
            var model = GeologyModel.BuildAssumed(store, new GeologyModel.AssumedOptions { CellM = 100.0, FoldAmplitudeM = 8.0, SecondFaultThrowM = 12.0 });
            int coal = 0;
            for (int k = 0; k < model.Layers.Count; ++k) {
                if (model.Layers[k].Base == null) continue;                  // the half-space layer below is not a seam
                var (n, bad) = CheckLayerSolid(model, k, 3000, 7 + k, new Vector3d(340000.0, 5640000.0, 0.0));
                Assert.True(bad == 0, $"{model.Layers[k].Name}: {bad} of {n} winding tests disagree with the layer heights");
                if (model.Layers[k].Cls == 3) ++coal;
            }
            Assert.Equal(2, coal);
        }

        /// <summary> terrain grids over the seam of a canary box: bowl into the seam, coplanar with the roof, a hair above the roof </summary>
        public static IEnumerable<object[]> RemainingCases() => new[] {
            new object[] { "bowl", 0 }, new object[] { "coplanar", 1 }, new object[] { "hair above", 2 }
        };

        [Theory]
        [MemberData(nameof(RemainingCases))]
        public void RemainingSeam_ExactBoolean_AgainstTheColumnOracle(string name, int kind)
        {
            int nx = 21, ny = 21; double cell = 100.0;
            var m = BoxModel(cell, nx, ny);
            var seam = m.Layers[0];
            double roof = -100.0;
            var terr = new GeoGrid(0, 0, cell, nx, ny);
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    double r = Math.Sqrt(Math.Pow(i - 10, 2) + Math.Pow(j - 10, 2));
                    double z = kind switch { 0 => roof - 30.0 + Math.Min(r, 8.0) * 8.0, 1 => roof, _ => roof + 1e-3 };
                    terr.Z[j * nx + i] = (float)z;
                }
            var air = new GeoGrid(0, 0, cell, nx, ny); for (int q = 0; q < air.Z.Length; ++q) air.Z[q] = 300f;
            var pit = new GeologyModel(); pit.Layers.Add(new GeoLayer { Name = "air", Cls = 0, Top = air, Base = terr });
            var seamSolid = m.BuildLayerSolid(0); var pitSolid = pit.BuildLayerSolid(0);
            double oracle = RemainingSeamOracle(seam.Top, seam.Base, terr);
            var res = BooleanHealthLog.Run(null, "geo-test", name, seamSolid, pitSolid, ExactMeshBoolean.Operations.Difference, double.NaN, out var op, out _);
            Assert.True(res != null, $"{name}: boolean failed {op.Status} {op.Error}");
            Assert.True(op.RoundingClean, name + ": SafeRounding not clean");
            if (res.TriangleCount > 0) AssertClosedManifold(res, name);
            double got = res.TriangleCount > 0 ? Volume(res) : 0.0;
            Assert.True(Math.Abs(got - oracle) <= 1e-6 * Math.Max(1.0, oracle), $"{name}: remaining {got} vs column oracle {oracle}");
        }

        [Fact]
        public void Oracle_RemainingSeam_MatchesAClosedFormCase()
        {
            // flat terrain half-way through a 70 m box: remaining = half
            var m = BoxModel(500.0, 5, 5); var s = m.Layers[0];
            var terr = new GeoGrid(0, 0, 500.0, 5, 5); for (int q = 0; q < terr.Z.Length; ++q) terr.Z[q] = -135f;
            Assert.Equal(2000.0 * 2000.0 * 35.0, RemainingSeamOracle(s.Top, s.Base, terr), 3);
        }

        [Trait("Category", "Nightly")]
        [RealDataFact]
        public void Real_Hambach_SeamSolids_Winding_Tets_AndRemainingSeam()
        {
            var store = DgmTileStore.DownloadHambach1mAsync(6).GetAwaiter().GetResult();
            double cell = double.Parse(Environment.GetEnvironmentVariable("G3_GEO_CELL") ?? "50", System.Globalization.CultureInfo.InvariantCulture);
            var model = GeologyModel.BuildAssumed(store, new GeologyModel.AssumedOptions { CellM = cell, FoldAmplitudeM = 8.0, SecondFaultThrowM = 12.0 });
            Console.WriteLine($"GEO store {store.WidthMetres:F0} x {store.HeightMetres:F0} m, cell {cell} m, commit {Environment.GetEnvironmentVariable("G3_COMMIT")}");
            var utm = new Vector3d(330000.0, 5640000.0, 0.0);
            var seams = new List<int>();
            for (int k = 0; k < model.Layers.Count; ++k) if (model.Layers[k].Cls == 3) seams.Add(k);
            foreach (int k in seams) {
                var sw = Stopwatch.StartNew();
                var (n, bad) = CheckLayerSolid(model, k, 200000, 11 + k, utm);
                Console.WriteLine($"GEO H1/H2 {model.Layers[k].Name}: {bad}/{n} winding disagreements, {sw.Elapsed.TotalSeconds:F1} s");
                Assert.Equal(0, bad);
            }
            // H4: remaining seam against the real terrain on the same grid
            var roofL = model.Layers[seams[0]]; var baseL = model.Layers[seams[^1]];
            var terr = new GeoGrid(0, 0, cell, roofL.Top.Nx, roofL.Top.Ny);
            for (int j = 0; j < terr.Ny; ++j) for (int i = 0; i < terr.Nx; ++i) terr.Z[j * terr.Nx + i] = (float)store.SampleHeight(Math.Min(i * cell, store.WidthMetres - 1), Math.Min(j * cell, store.HeightMetres - 1));
            var air = new GeoGrid(0, 0, cell, terr.Nx, terr.Ny); for (int q = 0; q < air.Z.Length; ++q) air.Z[q] = (float)(store.ZMax + 200.0);
            var pit = new GeologyModel(); pit.Layers.Add(new GeoLayer { Name = "air", Cls = 0, Top = air, Base = terr });
            foreach (double shift in new[] { 0.0, 30.0, 60.0 })      // the assumed horizon moved up: the real pit then cuts deeper into the seam
                foreach (bool inUtm in new[] { false, true }) {
                    store.GeologyHorizonShiftM = shift;
                    var m2 = GeologyModel.BuildAssumed(store, new GeologyModel.AssumedOptions { CellM = cell });
                    foreach (int k in seams) {
                        var seam = m2.Layers[k];
                        var sw = Stopwatch.StartNew();
                        double oracle = RemainingSeamOracle(seam.Top, seam.Base, terr);
                        var a = m2.BuildLayerSolid(k); var b = pit.BuildLayerSolid(0);
                        if (inUtm) foreach (var mm in new[] { a, b }) foreach (int v in mm.VertexIndices().ToList()) mm.SetVertex(v, mm.GetVertex(v) + utm);
                        var res = BooleanHealthLog.Run(null, "geo-real", seam.Name, a, b, ExactMeshBoolean.Operations.Difference, double.NaN, out var op, out _);
                        Assert.True(res != null, "boolean failed " + op.Error);
                        double got = res.TriangleCount > 0 ? Volume(res) : 0.0, whole = PrismOracle(seam);
                        Console.WriteLine($"GEO H4 shift {shift} utm {inUtm} {seam.Name}: status {op.Status} clean {op.RoundingClean} removed {whole - got:F1} m3 ({(whole - got) / whole:P2}), remaining vs oracle rel {(got - oracle) / oracle:E2}, {sw.Elapsed.TotalSeconds:F1} s");
                        if (res.TriangleCount > 0) AssertClosedManifold(res, seam.Name);
                        Assert.True(op.RoundingClean, "SafeRounding not clean");
                        Assert.True(Math.Abs(got - oracle) <= 1e-6 * oracle, $"remaining {got} vs oracle {oracle}");
                    }
                }
            store.GeologyHorizonShiftM = 0.0;
        }

        static double Dist(DMeshAABBTree3 t, Vector3d p) { t.FindNearestTriangle(p, out double d2); return Math.Sqrt(d2); }

        /// <summary> H3: tet block model of a seam solid; reports status, time, volume drift, inverted tets and the boundary deviation from the input surface (both ways, vertex sampled) </summary>
        static (bool ok, double ms, int tets, double drift, int inverted, double devOut, double devIn) TetProbe(DMesh3 solid, int targetTets, double zScale, double relAlpha, double relOffset, string tag)
        {
            var input = new DMesh3(solid);
            foreach (int v in input.VertexIndices().ToList()) { var p = input.GetVertex(v); input.SetVertex(v, new Vector3d(p.x, p.y, p.z * zScale)); }
            var sw = Stopwatch.StartNew();
            var gen = new MeshTetrahedralization(input) { RelativeAlpha = relAlpha, RelativeOffset = relOffset, TargetTetCount = targetTets, CreaseAngleDegrees = 30.0 };
            bool ok = gen.Compute();
            double ms = sw.Elapsed.TotalMilliseconds;
            if (!ok || gen.Result == null || gen.Result.Tets.Count == 0) { Console.WriteLine($"GEO H3 {tag}: FAILED {gen.Status} {gen.Error} after {ms:F0} ms"); return (false, ms, 0, double.NaN, 0, double.NaN, double.NaN); }
            var r = gen.Result;
            for (int i = 0; i < r.Vertices.Count; ++i) { var p = r.Vertices[i]; r.Vertices[i] = new Vector3d(p.x, p.y, p.z / zScale); }
            double tv = 0; int inv = 0;
            foreach (var t in r.Tets) {
                double sv = (r.Vertices[t.b] - r.Vertices[t.a]).Cross(r.Vertices[t.c] - r.Vertices[t.a]).Dot(r.Vertices[t.d] - r.Vertices[t.a]) / 6.0;
                if (sv <= 0) ++inv; tv += Math.Abs(sv);
            }
            double sv0 = Volume(solid), drift = (tv - sv0) / sv0;
            var surf = r.ToSurfaceMesh();
            var treeIn = new DMeshAABBTree3(solid, true); var treeOut = new DMeshAABBTree3(surf, true);
            double devOut = 0, devIn = 0;
            foreach (int v in surf.VertexIndices()) devOut = Math.Max(devOut, Dist(treeIn, surf.GetVertex(v)));
            foreach (int v in solid.VertexIndices()) devIn = Math.Max(devIn, Dist(treeOut, solid.GetVertex(v)));
            Console.WriteLine($"GEO H3 {tag}: {r.Tets.Count} tets in {ms:F0} ms, volume drift {drift:P3}, inverted {inv}, boundary vertices up to {devOut:F3} m from the input surface, input vertices up to {devIn:F3} m from the tet boundary");
            return (true, ms, r.Tets.Count, drift, inv, devOut, devIn);
        }

        [Trait("Category", "Nightly")]
        [RealDataFact]
        public void Real_Hambach_SeamTets_VolumeAndBoundary()
        {
            var store = DgmTileStore.DownloadHambach1mAsync(6).GetAwaiter().GetResult();
            var model = GeologyModel.BuildAssumed(store, new GeologyModel.AssumedOptions { CellM = 200.0, FoldAmplitudeM = 8.0, SecondFaultThrowM = 12.0 });
            for (int k = 0; k < model.Layers.Count; ++k) {
                if (model.Layers[k].Cls != 3) continue;
                var solid = model.BuildLayerSolid(k);
                double th = PrismOracle(model.Layers[k]) / (store.WidthMetres * store.HeightMetres);
                Console.WriteLine($"GEO H3 {model.Layers[k].Name}: {solid.TriangleCount} triangles, mean thickness {th:F1} m, window {store.WidthMetres:F0} m");
                var first = TetProbe(solid, 20000, 1.0, 40.0, 1600.0, model.Layers[k].Name + " zScale 1");
                Assert.True(first.ok && first.inverted == 0, "tet mesh valid (the drift is the defect of issue 2964 and is reported, not asserted)");
                foreach (double ra in new[] { 300.0, 1000.0, 3000.0 })
                    foreach (int tt in new[] { 20000, 200000 })
                        TetProbe(solid, tt, 1.0, ra, ra * 40.0, model.Layers[k].Name + $" alpha 1/{ra} target {tt}");
                TetProbe(solid, 20000, Math.Clamp(store.WidthMetres / (th * 10.0), 1.0, 20.0), 40.0, 1600.0, model.Layers[k].Name + " zScale auto (demo setting)");
            }
        }

        /// <summary> procedural repro for issue 2964 (a thin slab, no terrain, no download): the tet mesh must be valid; the drift and the boundary deviation are reported, not asserted (they are the defect) </summary>
        [Fact]
        public void Procedural_ThinSlabTets_AreValid_AndReportDriftAndBoundaryDeviation()
        {
            var m = BoxModel(250.0, 7, 7);                      // 1500 x 1500 x 70 m, the aspect of a seam
            var solid = m.BuildLayerSolid(0);
            var (ok, ms, tets, drift, inverted, devOut, devIn) = TetProbe(solid, 3000, 1.0, 300.0, 300.0 * 40.0, "box 1500x1500x70 alpha 1/300");
            Assert.True(ok); Assert.True(tets > 100); Assert.Equal(0, inverted);
            Assert.True(!double.IsNaN(drift) && Math.Abs(drift) < 0.5 && devOut < 70.0 && devIn < 70.0, $"drift {drift}, deviations {devOut}/{devIn}");   // sanity bound only; see 2964 for the measured defect
        }
    }
}
