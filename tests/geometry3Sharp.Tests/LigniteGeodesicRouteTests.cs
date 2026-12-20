using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using g3;
using gs;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Lignite demo real-use stress test, step 5 (issue 2960): grid A* haul roads against geodesic shortening on the terrain mesh. </summary>
    public class LigniteGeodesicRouteTests
    {
        static GeoGrid TerrainGrid(DgmTileStore store, double cell)
        {
            int nx = (int)(store.WidthMetres / cell) + 1, ny = (int)(store.HeightMetres / cell) + 1;
            var g = new GeoGrid(0, 0, cell, nx, ny);
            for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) g.Z[j * nx + i] = (float)store.SampleHeight(Math.Min(i * cell, store.WidthMetres - 1), Math.Min(j * cell, store.HeightMetres - 1));
            return g;
        }

        /// <summary> the polyline as a chain of grid-edge vertex ids (axis-aligned steps exist in every grid mesh) </summary>
        static List<int> EdgePath(GeoGrid g, IList<Vector2> poly)
        {
            var ids = new List<int>();
            int pi = -1, pj = -1;
            foreach (var p in poly) {
                int i = Math.Clamp((int)Math.Round(p.X / g.Cell), 0, g.Nx - 1), j = Math.Clamp((int)Math.Round(p.Y / g.Cell), 0, g.Ny - 1);
                if (pi < 0) { ids.Add(j * g.Nx + i); pi = i; pj = j; continue; }
                while (pi != i) { pi += Math.Sign(i - pi); ids.Add(pj * g.Nx + pi); }
                while (pj != j) { pj += Math.Sign(j - pj); ids.Add(pj * g.Nx + pi); }
            }
            // remove immediate back-tracking (a, b, a)
            for (int k = ids.Count - 1; k >= 2; --k) if (ids[k] == ids[k - 2]) { ids.RemoveRange(k - 1, 2); k = Math.Min(k, ids.Count); }
            return ids;
        }


        /// <summary> grade-aware shortening: from each anchor of the A* route the farthest later anchor is sought (galloping, then bisection) whose free geodesic keeps the grade contract; the A* leg is kept where none does </summary>
        static List<Vector2> GradeAwareShortening(DgmTileStore store, GeoGrid grid, DMesh3 mesh, IList<Vector2> route, float limit, int anchorStep, out int geodesicCalls, MeshGeodesicPath reusable = null)
        {
            int calls = 0;
            var gp = reusable ?? new MeshGeodesicPath(mesh);
            var idx = new List<int>(); for (int i = 0; i < route.Count; i += anchorStep) idx.Add(i); if (idx[idx.Count - 1] != route.Count - 1) idx.Add(route.Count - 1);
            int Vid(int k) => Math.Clamp((int)Math.Round(route[idx[k]].Y / grid.Cell), 0, grid.Ny - 1) * grid.Nx + Math.Clamp((int)Math.Round(route[idx[k]].X / grid.Cell), 0, grid.Nx - 1);
            List<Vector2> Geo(int a, int b, out bool ok)
            {
                ++calls;
                var st = gp.Compute(Vid(a), Vid(b));
                var poly = gp.Path.Select(q => new Vector2((float)q.x, (float)q.y)).ToList();
                // the anchors are snapped to the nearest mesh vertex (up to cell / sqrt 2 off the A* point), so the legs join at snapped points: the grade-aware numbers include this snapping artefact
                ok = (st == GeodesicPathStatus.Success || st == GeodesicPathStatus.NotConverged) && poly.Count >= 2 && TerrainPlanner.MaxGradeDeg(store, poly) <= limit + TerrainPlanner.GradeToleranceDeg;
                return poly;
            }
            var result = new List<Vector2> { route[0] };
            int cur = 0;
            while (cur < idx.Count - 1) {
                int best = cur + 1; List<Vector2> bestPoly = null; int step = 1;
                // galloping
                int lastOk = cur, firstBad = -1;
                while (true) {
                    int b = Math.Min(cur + step, idx.Count - 1);
                    var poly = Geo(cur, b, out bool ok);
                    if (ok) { lastOk = b; bestPoly = poly; if (b == idx.Count - 1) break; step *= 2; } else { firstBad = b; break; }
                }
                if (firstBad > 0) {
                    int lo = lastOk, hi = firstBad;
                    while (hi - lo > 1) {
                        int mid = (lo + hi) / 2; var poly = Geo(cur, mid, out bool ok);
                        if (ok) { lo = mid; bestPoly = poly; } else hi = mid;
                    }
                    lastOk = lo;
                }
                if (lastOk == cur || bestPoly == null) {      // not even the next anchor: keep the A* leg
                    for (int i = idx[cur] + 1; i <= idx[cur + 1]; ++i) result.Add(route[i]);
                    cur = cur + 1;
                } else {
                    result.AddRange(bestPoly.Skip(1)); best = lastOk; cur = best;
                }
            }
            geodesicCalls = calls;
            return result;
        }

        static double Len(IList<Vector2> p) { double s = 0; for (int i = 1; i < p.Count; ++i) s += Vector2.Distance(p[i - 1], p[i]); return s; }

        [Fact]
        public void Canary_TiltedPlane_GeodesicIsTheStraightLine()
        {
            var g = new GeoGrid(0, 0, 10.0, 41, 41);
            for (int j = 0; j < 41; ++j) for (int i = 0; i < 41; ++i) g.Z[j * 41 + i] = (float)(0.2 * i * 10.0 + 0.1 * j * 10.0);   // exactly planar
            var mesh = g.ToMesh();
            var gp = new MeshGeodesicPath(mesh);
            int a = 3 * 41 + 2, b = 33 * 41 + 37;
            Assert.Equal(GeodesicPathStatus.Success, gp.Compute(a, b));
            double dx = 350.0, dy = 300.0, dz = 0.2 * 350 + 0.1 * 300;
            Assert.Equal(Math.Sqrt(dx * dx + dy * dy + dz * dz), gp.Length, 6);
        }

        [Fact]
        public void GradeAwareShortening_OnFlatGround_PullsAZigzagStraight_AndEdgePathIsAChainOfMeshEdges()
        {
            var store = DgmTileStore.CreateFlatForTest(tiles: 2);               // 2000 m, flat: every shortening keeps the grade
            var grid = new GeoGrid(0, 0, 10.0, 201, 201); for (int q = 0; q < grid.Z.Length; ++q) grid.Z[q] = 50f;
            var mesh = grid.ToMesh();
            var zig = new List<Vector2>();
            Vector2 a = new Vector2(100, 100), b = new Vector2(500, 100), c = new Vector2(500, 700), d = new Vector2(900, 700);
            foreach (var (p, q) in new[] { (a, b), (b, c), (c, d) }) for (int k = 0; k < 60; ++k) zig.Add(Vector2.Lerp(p, q, k / 60f));
            zig.Add(d);
            var ids = EdgePath(grid, zig);
            Assert.Equal(grid.Nx * (int)Math.Round(100 / 10.0) + (int)Math.Round(100 / 10.0), ids[0]);
            Assert.Equal(grid.Nx * 70 + 90, ids[ids.Count - 1]);
            for (int k = 1; k < ids.Count; ++k) Assert.True(mesh.FindEdge(ids[k - 1], ids[k]) != DMesh3.InvalidID, $"vertices {k - 1} and {k} of the edge path share no mesh edge");
            var aware = GradeAwareShortening(store, grid, mesh, zig, 6f, 8, out int calls);
            Assert.True(calls > 0);
            double straight = Vector2.Distance(a, d);
            Assert.InRange(Len(aware), straight - 1e-3, straight * 1.002);      // snapped anchors: a few metres at most
            Assert.True(TerrainPlanner.MaxGradeDeg(store, aware) <= 0.01);
        }

        [Trait("Category", "Nightly")]
        [RealDataFact]
        public void Real_Hambach_AStarRoutes_Against_GeodesicShortening()
        {
            var store = DgmTileStore.DownloadHambach1mAsync(6).GetAwaiter().GetResult();
            double cell = double.Parse(Environment.GetEnvironmentVariable("G3_GEO_CELL") ?? "10", System.Globalization.CultureInfo.InvariantCulture);
            int pairs = int.Parse(Environment.GetEnvironmentVariable("G3_GEO_PAIRS") ?? "40");
            Assert.InRange(cell, 1.0, 100.0); Assert.InRange(pairs, 1, 1000);
            var grid = TerrainGrid(store, cell); var mesh = grid.ToMesh();
            Console.WriteLine($"GEOD mesh {mesh.TriangleCount} triangles, cell {cell}, commit {Environment.GetEnvironmentVariable("G3_COMMIT")}");
            var g0 = new MeshGeodesicPath(mesh);
            { // profile: is the per-call cost the setup (whole mesh) or the path length? a 20 m path against a 2 km path on the same mesh
                int c = (grid.Ny / 2) * grid.Nx + grid.Nx / 2;
                foreach (int far in new[] { 2, 20, 200, 2, 20, 200 }) {
                    var sw0 = Stopwatch.StartNew(); var st0 = g0.Compute(c, c + far);   // one instance, reused
                    Console.WriteLine($"GEOD profile: path of {far * grid.Cell:F0} m: {sw0.Elapsed.TotalMilliseconds:F0} ms, length {g0.Length:F1} m, {st0}");
                }
            }
            var rnd = new Random(5);
            foreach (float limit in new[] { 6f, 10f }) {
                int solved = 0, shorter = 0, gradeOk = 0, tried = 0; var awareSave = new List<double>(); int awareKept = 0; var save = new List<double>(); var lowerSave = new List<double>(); double maxMs = 0;
                while (tried < pairs) {
                    ++tried;
                    var from = new Vector2((float)(300 + rnd.NextDouble() * (store.WidthMetres - 600)), (float)(300 + rnd.NextDouble() * (store.HeightMetres - 600)));
                    double ang = rnd.NextDouble() * 2 * Math.PI, dist = 400 + rnd.NextDouble() * 2600;
                    var to = new Vector2((float)Math.Clamp(from.X + dist * Math.Cos(ang), 300, store.WidthMetres - 300), (float)Math.Clamp(from.Y + dist * Math.Sin(ang), 300, store.HeightMetres - 300));
                    var route = TerrainPlanner.Plan(store, from, to, limit, out _, wide: false);
                    if (route == null) continue;
                    ++solved;
                    var sw = Stopwatch.StartNew();
                    var ids = EdgePath(grid, route);
                    var st = g0.Shorten(ids);
                    double ms = sw.Elapsed.TotalMilliseconds; maxMs = Math.Max(maxMs, ms);
                    if (st != GeodesicPathStatus.Success && st != GeodesicPathStatus.NotConverged) { Console.WriteLine($"GEOD pair {tried}: Shorten status {st}"); continue; }
                    double shortenedLen = g0.Length;
                    var poly = g0.Path.Select(p => new Vector2((float)p.x, (float)p.y)).ToList();
                    double aL = Len(route), gL = Len(poly);
                    // lengths in 3D for both, on the same DGM (route) and the mesh (geodesic): compare 2D-plus-z on the mesh surface
                    double gGrade = TerrainPlanner.MaxGradeDeg(store, poly), aGrade = TerrainPlanner.MaxGradeDeg(store, route);
                    Assert.Equal(GeodesicPathStatus.Success, g0.Compute(ids[0], ids[ids.Count - 1]));
                    double freeLen = g0.Length;
                    var sw2 = Stopwatch.StartNew();
                    var aware = GradeAwareShortening(store, grid, mesh, route, limit, 8, out int calls, g0);
                    double awareMs = sw2.Elapsed.TotalMilliseconds, awareGrade = TerrainPlanner.MaxGradeDeg(store, aware), awareLen = SurfaceLength(grid, aware);
                    bool awareOk = awareGrade <= limit + TerrainPlanner.GradeToleranceDeg; if (awareOk) ++awareKept; awareSave.Add(1.0 - awareLen / SurfaceLength(grid, route));
                    Console.WriteLine($"GEOD limit {limit} pair {tried}: grade-aware {awareLen:F0} m grade {awareGrade:F1} {(awareOk ? "ok" : "VIOLATES")}, {calls} geodesics, {awareMs:F0} ms");
                    double aSurf = SurfaceLength(grid, route);
                    if (shortenedLen <= aSurf * 1.005 + 1.0) ++shorter;      // by definition the shortened path is not longer than the A* route on the same surface (sampling tolerance 0.5 % + 1 m)
                    Assert.True(freeLen <= shortenedLen + 1e-6, "the free geodesic is the lower bound");
                    save.Add(1.0 - shortenedLen / aSurf); lowerSave.Add(1.0 - freeLen / aSurf);
                    bool ok = gGrade <= limit + TerrainPlanner.GradeToleranceDeg; if (ok) ++gradeOk;
                    Console.WriteLine($"GEOD limit {limit} pair {tried}: A* {aL:F0} m (surface {aSurf:F0}) grade {aGrade:F1}; shortened {shortenedLen:F0} m grade {gGrade:F1} {(ok ? "ok" : "VIOLATES")}; free geodesic {freeLen:F0} m; {ms:F0} ms");
                }
                Assert.True(solved > 0, "A* solved no pair"); Assert.Equal(solved, shorter);
                save.Sort(); lowerSave.Sort(); awareSave.Sort();
                Console.WriteLine($"GEOD limit {limit}: grade-aware shortening keeps the grade in {awareKept}/{solved}, median saving {(awareSave.Count > 0 ? awareSave[awareSave.Count / 2] : 0):P1}");
                Console.WriteLine($"GEOD limit {limit}: solved {solved}/{tried}, shortened <= A* in {shorter}, grade kept in {gradeOk}, median saving {(save.Count > 0 ? save[save.Count / 2] : 0):P1}, median saving of the unconstrained geodesic {(lowerSave.Count > 0 ? lowerSave[lowerSave.Count / 2] : 0):P1}, slowest {maxMs:F0} ms");
            }
        }

        /// <summary> length of the polyline on the triangle-linear terrain surface (sampled every 1 m, as the surface the geodesic lives on) </summary>
        static double SurfaceLength(GeoGrid g, IList<Vector2> poly)
        {
            double s = 0; Vector3d? prev = null;
            for (int k = 1; k < poly.Count; ++k) {
                double d = Vector2.Distance(poly[k - 1], poly[k]); int n = Math.Max(1, (int)Math.Ceiling(d));
                for (int q = (k == 1 ? 0 : 1); q <= n; ++q) {
                    var p = Vector2.Lerp(poly[k - 1], poly[k], (float)q / n);
                    var v = new Vector3d(p.X, p.Y, TriLinZ(g, p.X, p.Y));
                    if (prev.HasValue) s += (v - prev.Value).Length;
                    prev = v;
                }
            }
            return s;
        }

        static double TriLinZ(GeoGrid g, double x, double y)
        {
            double fx = Math.Clamp(x / g.Cell, 0.0, g.Nx - 1.0), fy = Math.Clamp(y / g.Cell, 0.0, g.Ny - 1.0);
            int i = Math.Min((int)fx, g.Nx - 2), j = Math.Min((int)fy, g.Ny - 2); double tx = fx - i, ty = fy - j;
            double z00 = g.Z[j * g.Nx + i], z10 = g.Z[j * g.Nx + i + 1], z01 = g.Z[(j + 1) * g.Nx + i], z11 = g.Z[(j + 1) * g.Nx + i + 1];
            return tx >= ty ? z00 + tx * (z10 - z00) + ty * (z11 - z10) : z00 + tx * (z11 - z01) + ty * (z01 - z00);
        }
    }
}
