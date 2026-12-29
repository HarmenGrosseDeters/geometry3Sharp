using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;

namespace TerrainTilesBenchmark
{
    public sealed record CheckSummary(string Name, bool Passed, string Detail);

    public static class AdversarialTests
    {
        public static CheckSummary CheckTiltedPlane(double x0, double y0, string tag)
        {
            int n = 257, tileSize = 128;
            var g = new HeightGrid(new double[n * n], n, n, x0, y0, 1.0);
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    g[i, j] = 123.5 + 0.37 * i - 0.19 * j;

            double[] eps = { 0.1, 0.2, 0.4, 0.8 };
            var details = new List<string>();
            bool ok = true;
            foreach (var rule in new[] { EdgeRule.E1, EdgeRule.E2 })
            {
                var res = TiledTinPrototype.Build(g, tileSize, eps, rule, maxThreads: 2);
                int minT = int.MaxValue, maxT = 0;
                double maxErr = 0;
                for (int l = 0; l < eps.Length; ++l)
                {
                    var crack = CrackChecker.CheckSameLevelExact($"plane-{tag}-{rule}-L{l}", g, res.TilesX, res.TilesY, (tx, ty) => res.Tiles[tx, ty, l].Mesh, res.TileBounds);
                    if (!crack.Passed) { ok = false; details.Add($"CRACK {crack.Label}: {crack.Detail}"); }
                    for (int ty = 0; ty < res.TilesY; ++ty)
                        for (int tx = 0; tx < res.TilesX; ++tx)
                        {
                            var t = res.Tiles[tx, ty, l];
                            minT = Math.Min(minT, t.Mesh.TriangleCount);
                            maxT = Math.Max(maxT, t.Mesh.TriangleCount);
                            maxErr = Math.Max(maxErr, t.CheckedSurfaceError);
                            if (t.Mesh.TriangleCount != 2 || t.CheckedSurfaceError > eps[l])
                                ok = false;
                        }
                }
                details.Add($"{rule}: tris=[{minT},{maxT}] maxSurfErr={maxErr:E2}");
            }
            return new CheckSummary($"TiltedPlane({tag})", ok, string.Join("; ", details));
        }

        public static List<CheckSummary> CheckMadeCliffsAndCorners()
        {
            var outList = new List<CheckSummary>();
            double[] eps = { 0.1, 0.4 };

            // 1. Cliff 1 cell beside vertical shared edge x = 128 (flat seam z = 0, cliff z = 100 at x = 129, y = 30..90).
            {
                int n = 257, tileSize = 128;
                var g = new HeightGrid(new double[n * n], n, n, 632000, 5712000, 1.0);
                for (int j = 30; j <= 90; ++j) g[129, j] = 100.0;
                var e1 = TiledTinPrototype.Build(g, tileSize, eps, EdgeRule.E1, maxThreads: 2);
                var e2 = TiledTinPrototype.Build(g, tileSize, eps, EdgeRule.E2, maxThreads: 2);
                double e1MaxNode = 0, e1MaxSurf = 0, e2MaxNode = 0, e2MaxSurf = 0;
                for (int ty = 0; ty < 2; ++ty)
                    for (int tx = 0; tx < 2; ++tx)
                    {
                        e1MaxNode = Math.Max(e1MaxNode, e1.Tiles[tx, ty, 0].CheckedNodeError);
                        e1MaxSurf = Math.Max(e1MaxSurf, e1.Tiles[tx, ty, 0].CheckedSurfaceError);
                        e2MaxNode = Math.Max(e2MaxNode, e2.Tiles[tx, ty, 0].CheckedNodeError);
                        e2MaxSurf = Math.Max(e2MaxSurf, e2.Tiles[tx, ty, 0].CheckedSurfaceError);
                    }
                outList.Add(new CheckSummary(
                    "Cliff1CellBesideEdge(eps=0.1)",
                    e1MaxSurf > 0.1 && e2MaxSurf <= 0.1,
                    $"E1 node={e1MaxNode:F4} surf={e1MaxSurf:F4} ({e1.Tiles[1, 0, 0].Status}); E2 node={e2MaxNode:F4} surf={e2MaxSurf:F4} ({e2.Tiles[1, 0, 0].Status})"));
            }

            // 2. Cliff spike 1 cell diagonally inside tile corner (128, 128) -> (129, 129) = 100.
            {
                int n = 257, tileSize = 128;
                var g = new HeightGrid(new double[n * n], n, n, 632000, 5712000, 1.0);
                g[129, 129] = 100.0;
                var e1 = TiledTinPrototype.Build(g, tileSize, eps, EdgeRule.E1, maxThreads: 2);
                var e2 = TiledTinPrototype.Build(g, tileSize, eps, EdgeRule.E2, maxThreads: 2);
                double e1MaxSurf = 0, e2MaxSurf = 0;
                for (int ty = 0; ty < 2; ++ty)
                    for (int tx = 0; tx < 2; ++tx)
                    {
                        e1MaxSurf = Math.Max(e1MaxSurf, e1.Tiles[tx, ty, 0].CheckedSurfaceError);
                        e2MaxSurf = Math.Max(e2MaxSurf, e2.Tiles[tx, ty, 0].CheckedSurfaceError);
                    }
                outList.Add(new CheckSummary(
                    "CliffAtCornerSpike(eps=0.1)",
                    e1MaxSurf > 0.1 && e2MaxSurf <= 0.1,
                    $"E1 surf={e1MaxSurf:F4} ({e1.Tiles[1, 1, 0].Status}); E2 surf={e2MaxSurf:F4} ({e2.Tiles[1, 1, 0].Status})"));
            }

            // 3. Coupled corner height test: z(129,128)=0.5, z(128,129)=0.5, z(129,129)=-1.0, eps=0.6
            {
                int n = 257, tileSize = 128;
                var g = new HeightGrid(new double[n * n], n, n, 0, 0, 1.0);
                g[129, 128] = 0.5;
                g[128, 129] = 0.5;
                g[129, 129] = -1.0;
                var e2 = TiledTinPrototype.Build(g, tileSize, new[] { 0.6 }, EdgeRule.E2, maxThreads: 2);
                double e2MaxSurf = 0;
                for (int ty = 0; ty < 2; ++ty)
                    for (int tx = 0; tx < 2; ++tx)
                        e2MaxSurf = Math.Max(e2MaxSurf, e2.Tiles[tx, ty, 0].CheckedSurfaceError);
                outList.Add(new CheckSummary(
                    "CoupledCorner(eps=0.6)",
                    e2MaxSurf <= 0.6,
                    $"E2 surf={e2MaxSurf:F4} ({e2.Tiles[1, 1, 0].Status})"));
            }

            // 4. Adversarial tiny-grid search for E2 counterexamples (both plain E2 and E2 + lockInnerStripLine).
            {
                var rng = new Random(20261229);
                int trials = 120;
                int plainFails = 0, lockedFails = 0, bu1dFails = 0;
                string firstPlain = "", firstLocked = "", firstBu1d = "";
                double[] multiEps = { 0.2, 0.6 };

                for (int tr = 0; tr < trials; ++tr)
                {
                    int n = 9, ts = 4; // 2x2 tiles of 4x4 cells
                    var g = new HeightGrid(new double[n * n], n, n, 0, 0, 1.0);
                    int mode = tr % 4;
                    for (int j = 0; j < n; ++j)
                        for (int i = 0; i < n; ++i)
                        {
                            if (mode == 0)
                                g[i, j] = rng.NextDouble() < 0.25 ? (rng.Next(2) == 0 ? 1.0 : -1.0) : 0.0;
                            else if (mode == 1)
                                g[i, j] = (i == 4 || j == 4) ? 0.0 : (rng.NextDouble() < 0.35 ? rng.NextDouble() * 4.0 - 2.0 : 0.0);
                            else if (mode == 2)
                                g[i, j] = Math.Round((rng.NextDouble() * 2.0 - 1.0) * 4.0) / 4.0;
                            else
                                g[i, j] = (i == 5 || j == 5) ? 5.0 * (rng.NextDouble() - 0.5) : 0.45 * (rng.Next(3) - 1);
                        }

                    var res = TiledTinPrototype.Build(g, ts, multiEps, EdgeRule.E2, maxThreads: 1, lockInnerStripLine: false);
                    for (int l = 0; l < multiEps.Length; ++l)
                    {
                        double worst = 0; int wtx = 0, wty = 0;
                        for (int ty = 0; ty < 2; ++ty)
                            for (int tx = 0; tx < 2; ++tx)
                            {
                                double e = res.Tiles[tx, ty, l].CheckedSurfaceError;
                                if (e > worst) { worst = e; wtx = tx; wty = ty; }
                            }
                        if (worst > multiEps[l] + 1e-12)
                        {
                            plainFails++;
                            if (firstPlain.Length == 0)
                                firstPlain = $"trial={tr} mode={mode} L={l} eps={multiEps[l]} tile=({wtx},{wty}) surf={worst:F4}";
                            // Check if locking the 1-cell border strip's inner line eliminates the violation!
                            var resL = TiledTinPrototype.Build(g, ts, multiEps, EdgeRule.E2, maxThreads: 1, lockInnerStripLine: true);
                            double worstL = 0;
                            for (int ty = 0; ty < 2; ++ty)
                                for (int tx = 0; tx < 2; ++tx)
                                    worstL = Math.Max(worstL, resL.Tiles[tx, ty, l].CheckedSurfaceError);
                            if (worstL > multiEps[l] + 1e-12)
                            {
                                lockedFails++;
                                if (firstLocked.Length == 0)
                                    firstLocked = $"trial={tr} mode={mode} L={l} eps={multiEps[l]} surfLocked={worstL:F4}";
                            }
                        }
                    }

                    // Also test bottom-up "coarse reuses fine seam points via 1D decimation" on vertical seam x = 4, y = 0..4!
                    if (tr < 40)
                    {
                        var fine = TiledTinPrototype.ComputeSeamE2(g, true, 4, 0, 4, new[] { 0.2 }, out _)[0];
                        // Naive 1D decimation of fine seam points at eps = 0.6:
                        var coarse1D = new SortedSet<int> { 0, 4 };
                        while (true)
                        {
                            int bs = -1; double be = 0.6;
                            var arr = coarse1D.ToArray();
                            for (int k = 0; k + 1 < arr.Length; ++k)
                            {
                                int a = arr[k], b = arr[k + 1];
                                foreach (int s in fine)
                                {
                                    if (s <= a || s >= b) continue;
                                    double lin = g[4, a] + (double)(s - a) / (b - a) * (g[4, b] - g[4, a]);
                                    double er = Math.Abs(g[4, s] - lin);
                                    if (er > be) { be = er; bs = s; }
                                }
                            }
                            if (bs < 0) break;
                            coarse1D.Add(bs);
                        }
                        var subR = TiledTinPrototype.CopySubGrid(g, 4, 0, 8, 4);
                        var hook = new TerrainGridTinSeamHook
                        {
                            GlobalX0 = 0, GlobalY0 = 0, GlobalNX = n, GlobalNY = n,
                            OriginI = 4, OriginJ = 0,
                            FrozenWest = coarse1D.ToArray()
                        };
                        var tin = new TerrainGridTin { Grid = subR, Epsilon = 0.6, SeamHook = hook };
                        tin.Compute();
                        TerrainGridTin.ErrorOfTin(subR, tin.Result, out _, out double buSurf);
                        if (buSurf > 0.6 + 1e-12)
                        {
                            bu1dFails++;
                            if (firstBu1d.Length == 0)
                                firstBu1d = $"trial={tr} mode={mode} bu1dSurf={buSurf:F4} > 0.6 (fine={fine.Count}, coarse1D={coarse1D.Count})";
                        }
                    }
                }

                outList.Add(new CheckSummary(
                    "AdversarialE2Search(120 grids)",
                    plainFails == 0,
                    $"plainE2Fails={plainFails}/240 [{firstPlain}]; lockedInnerStripFails={lockedFails} [{firstLocked}]; bottomUp1DFails={bu1dFails}/40 [{firstBu1d}]"));
            }

            // 5. Explicit 1-cell border strip Delaunay flip probe (flat long seam, cliff at x = 1, distractor at x = 2).
            {
                int n = 17, ts = 16; // 1x1? Make 2x1 tiles of 16 -> seam at x = 16, width 33
                var g = new HeightGrid(new double[33 * 17], 33, 17, 0, 0, 1.0);
                // Put two slight bumps along x = 17 (1 cell inside seam x = 16), plus steep ridge along x = 18!
                g[17, 8] = 0.55;
                g[17, 9] = -0.55;
                g[18, 5] = 3.0;
                g[18, 12] = -3.0;
                var res = TiledTinPrototype.Build(g, 16, new[] { 0.6 }, EdgeRule.E2, maxThreads: 1);
                var resL = TiledTinPrototype.Build(g, 16, new[] { 0.6 }, EdgeRule.E2, maxThreads: 1, lockInnerStripLine: true);
                double w = Math.Max(res.Tiles[0, 0, 0].CheckedSurfaceError, res.Tiles[1, 0, 0].CheckedSurfaceError);
                double wL = Math.Max(resL.Tiles[0, 0, 0].CheckedSurfaceError, resL.Tiles[1, 0, 0].CheckedSurfaceError);
                outList.Add(new CheckSummary(
                    "E2DelaunayFlipProbe(eps=0.6)",
                    w <= 0.6,
                    $"plainE2={w:F4}, lockedInnerStrip={wL:F4}"));
            }

            return outList;
        }

        public static CheckSummary CheckPlantedCracks()
        {
            int n = 129, ts = 64;
            var g = new HeightGrid(new double[n * n], n, n, 632000, 5712000, 1.0);
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    g[i, j] = 10.0 + 2.5 * Math.Sin(i * 0.1) * Math.Cos(j * 0.12) + (i > 64 && j > 20 && j < 40 ? 1.5 : 0.0);

            var res = TiledTinPrototype.Build(g, ts, new[] { 0.1, 0.4 }, EdgeRule.E2, maxThreads: 2);
            var clean = CrackChecker.CheckSameLevelExact("clean", g, res.TilesX, res.TilesY, (tx, ty) => res.Tiles[tx, ty, 0].Mesh, res.TileBounds);
            if (!clean.Passed) return new CheckSummary("PlantedCrackCanary", false, "clean baseline already failed: " + clean.Detail);

            // Plant 1: perturb a vertex on the East seam of tile (0,0) by +1e-4 m
            var p1 = new DMesh3(res.Tiles[0, 0, 0].Mesh, bCompact: true);
            int targetVid = -1;
            double xSeam = g.X0 + 64 * g.CellSize;
            foreach (int vid in p1.VertexIndices())
            {
                Vector3d v = p1.GetVertex(vid);
                if (Math.Abs(v.x - xSeam) < 1e-9 && v.y > g.Y0 + 1 && v.y < g.Y0 + 63) { targetVid = vid; break; }
            }
            if (targetVid < 0) return new CheckSummary("PlantedCrackCanary", false, "could not find interior seam vertex");
            Vector3d orig = p1.GetVertex(targetVid);
            p1.SetVertex(targetVid, new Vector3d(orig.x, orig.y, orig.z + 1e-4));
            var r1 = CrackChecker.CheckSameLevelExact("plant-1e-4", g, res.TilesX, res.TilesY, (tx, ty) => (tx == 0 && ty == 0) ? p1 : res.Tiles[tx, ty, 0].Mesh, res.TileBounds);

            // Plant 2: perturb by 1 double ULP on z!
            var p2 = new DMesh3(res.Tiles[0, 0, 0].Mesh, bCompact: true);
            long bits = BitConverter.DoubleToInt64Bits(orig.z);
            p2.SetVertex(targetVid, new Vector3d(orig.x, orig.y, BitConverter.Int64BitsToDouble(bits + 1)));
            var r2 = CrackChecker.CheckSameLevelExact("plant-1ulp", g, res.TilesX, res.TilesY, (tx, ty) => (tx == 0 && ty == 0) ? p2 : res.Tiles[tx, ty, 0].Mesh, res.TileBounds);

            // Plant 3: perturb by 0.05 m for float32 UTM checker
            var p3 = new DMesh3(res.Tiles[0, 0, 0].Mesh, bCompact: true);
            p3.SetVertex(targetVid, new Vector3d(orig.x, orig.y, orig.z + 0.05));
            var r3 = CrackChecker.CheckSameLevelFloat32Utm("plant-f32-0.05", g, res.TilesX, res.TilesY,
                (tx, ty) => (tx == 0 && ty == 0) ? p3 : res.Tiles[tx, ty, 0].Mesh,
                (tx, ty) => CrackChecker.MeshBoundsCenter((tx == 0 && ty == 0) ? p3 : res.Tiles[tx, ty, 0].Mesh),
                res.TileBounds);

            // Plant 4: drop a triangle from joining strip (a)
            var segFine = CrackChecker.ExtractSeamBoundarySegments(res.Tiles[0, 0, 0].Mesh, true, xSeam, g.Y0, g.Y0 + 64);
            var segCoarse = CrackChecker.ExtractSeamBoundarySegments(res.Tiles[1, 0, 1].Mesh, true, xSeam, g.Y0, g.Y0 + 64);
            var strip = CrackClosure.BuildJoiningStrip(segFine, segCoarse, true);
            bool stripOkClean = CrackChecker.CheckJoiningStripClosed(strip, segFine, segCoarse, out string stripCleanErr);
            bool stripCaught = true;
            if (strip.TriangleCount > 0)
            {
                int firstT = strip.TriangleIndices().First();
                strip.RemoveTriangle(firstT);
                stripCaught = !CrackChecker.CheckJoiningStripClosed(strip, segFine, segCoarse, out _);
            }

            bool allCaught = !r1.Passed && !r2.Passed && !r3.Passed && stripOkClean && stripCaught;
            return new CheckSummary(
                "PlantedCrackCanary",
                allCaught,
                $"1e-4 caught={!r1.Passed}; 1ulp caught={!r2.Passed}; f32(0.05) caught={!r3.Passed} ({r3.MaxFloat32Gap:F3}m); stripClean={stripOkClean}({stripCleanErr}) stripDropCaught={stripCaught}");
        }
    }
}
