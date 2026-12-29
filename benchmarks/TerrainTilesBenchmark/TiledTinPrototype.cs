using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading.Tasks;
using g3;
using gs;

namespace TerrainTilesBenchmark
{
    public enum EdgeRule
    {
        E1 = 1, // Pure 1D seam simplification along E
        E2 = 2, // Symmetric 2-cell strip E +- 1 via TerrainGridTin
    }

    public sealed class BuiltTile
    {
        public int TileX, TileY, Level;
        public int CellX0, CellY0, CellX1, CellY1;
        public bool HasData;
        public DMesh3 Mesh;
        public double GuaranteedError;
        public double ReportedSurfaceError;
        public double ReportedNodeError;
        public double CheckedSurfaceError;
        public double CheckedNodeError;
        public TerrainGridTinStatus Status;
        public int Rounds;
        public int LockedCreases;
    }

    public sealed class TiledBuildResult
    {
        public HeightGrid Grid;
        public int TileSize;
        public int TilesX, TilesY;
        public double[] LevelErrors;
        public EdgeRule Rule;
        public double GlobalMinZ;
        public double GlobalBottomZ;
        public double BuildSeconds;
        public double SeamSeconds;
        public double TileSeconds;
        public long PeakWorkingSetBytes;
        public long RetainedHeapDeltaBytes;
        public int NonIntegerSeamPoints;
        public List<int>[][,] VSeams; // [level][sx, ty] -> local offsets along [gj0, gj1]
        public List<int>[][,] HSeams; // [level][tx, sy] -> local offsets along [gi0, gi1]
        public BuiltTile[,,] Tiles;   // [tx, ty, level]

        public (int ci0, int cj0, int ci1, int cj1) TileBounds(int tx, int ty)
        {
            int ci0 = tx * TileSize;
            int ci1 = Math.Min(ci0 + TileSize, Grid.NX - 1);
            int cj0 = ty * TileSize;
            int cj1 = Math.Min(cj0 + TileSize, Grid.NY - 1);
            return (ci0, cj0, ci1, cj1);
        }

        public ulong TotalHash()
        {
            ulong h = 14695981039346656037UL;
            for (int l = 0; l < LevelErrors.Length; ++l)
            {
                for (int ty = 0; ty < TilesY; ++ty)
                {
                    for (int tx = 0; tx < TilesX; ++tx)
                    {
                        var t = Tiles[tx, ty, l];
                        h = HashUtil.MixInt(h, tx);
                        h = HashUtil.MixInt(h, ty);
                        h = HashUtil.MixInt(h, l);
                        h = HashUtil.MixInt(h, (int)t.Status);
                        h = HashUtil.Combine(h, t.Mesh != null ? HashUtil.HashMesh(t.Mesh) : 0UL);
                        h = HashUtil.MixDouble(h, t.ReportedSurfaceError);
                        h = HashUtil.MixDouble(h, t.ReportedNodeError);
                    }
                }
            }
            return h;
        }
    }

    public static class TiledTinPrototype
    {
        public static TiledBuildResult Build(
            HeightGrid grid,
            int tileSize,
            double[] levelErrors,
            EdgeRule rule,
            int maxThreads = 4,
            string buildOrder = "forward",
            bool verifyEveryTile = true,
            bool lockInnerStripLine = false)
        {
            int nx = grid.NX, ny = grid.NY;
            int tilesX = (nx - 2) / tileSize + 1;
            int tilesY = (ny - 2) / tileSize + 1;
            int levelCount = levelErrors.Length;
            maxThreads = Math.Max(1, Math.Min(maxThreads, 4));

            long memBefore = GC.GetTotalMemory(true);
            var swTotal = Stopwatch.StartNew();

            double globalMinZ = double.PositiveInfinity;
            for (int k = 0; k < grid.Z.Length; ++k)
                if (HeightGrid.IsData(grid.Z[k]) && grid.Z[k] < globalMinZ) globalMinZ = grid.Z[k];
            if (double.IsInfinity(globalMinZ)) globalMinZ = 0.0;
            double maxEps = levelErrors.Max();
            double globalBottomZ = globalMinZ - Math.Max(1.0, 2.0 * maxEps);

            // 1. Build all seams (strictly deterministic, symmetric, order-independent).
            var swSeam = Stopwatch.StartNew();
            var vSeams = new List<int>[levelCount][,];
            var hSeams = new List<int>[levelCount][,];
            for (int l = 0; l < levelCount; ++l)
            {
                vSeams[l] = new List<int>[tilesX + 1, tilesY];
                hSeams[l] = new List<int>[tilesX, tilesY + 1];
            }

            var seamJobs = new List<(bool isVert, int a, int b)>();
            for (int sx = 0; sx <= tilesX; ++sx)
                for (int ty = 0; ty < tilesY; ++ty)
                    seamJobs.Add((true, sx, ty));
            for (int tx = 0; tx < tilesX; ++tx)
                for (int sy = 0; sy <= tilesY; ++sy)
                    seamJobs.Add((false, tx, sy));

            int nonIntSeamPts = 0;
            var seamLock = new object();
            RunJobs(seamJobs.Count, maxThreads, idx =>
            {
                var job = seamJobs[idx];
                int nonInt = 0;
                if (job.isVert)
                {
                    int gx = Math.Min(job.a * tileSize, nx - 1);
                    int gj0 = job.b * tileSize;
                    int gj1 = Math.Min(gj0 + tileSize, ny - 1);
                    var perLevel = rule == EdgeRule.E1
                        ? ComputeSeamE1(grid, true, gx, gj0, gj1, levelErrors)
                        : ComputeSeamE2(grid, true, gx, gj0, gj1, levelErrors, out nonInt);
                    for (int l = 0; l < levelCount; ++l)
                        vSeams[l][job.a, job.b] = perLevel[l];
                }
                else
                {
                    int gy = Math.Min(job.b * tileSize, ny - 1);
                    int gi0 = job.a * tileSize;
                    int gi1 = Math.Min(gi0 + tileSize, nx - 1);
                    var perLevel = rule == EdgeRule.E1
                        ? ComputeSeamE1(grid, false, gy, gi0, gi1, levelErrors)
                        : ComputeSeamE2(grid, false, gy, gi0, gi1, levelErrors, out nonInt);
                    for (int l = 0; l < levelCount; ++l)
                        hSeams[l][job.a, job.b] = perLevel[l];
                }
                if (nonInt > 0)
                    lock (seamLock) nonIntSeamPts += nonInt;
            });
            swSeam.Stop();

            // 2. Build all (tx, ty, level) tiles in requested order with capped threads.
            var swTile = Stopwatch.StartNew();
            var tiles = new BuiltTile[tilesX, tilesY, levelCount];
            var tileJobs = new List<(int tx, int ty, int level)>();
            for (int l = 0; l < levelCount; ++l)
                for (int ty = 0; ty < tilesY; ++ty)
                    for (int tx = 0; tx < tilesX; ++tx)
                        tileJobs.Add((tx, ty, l));
            ApplyOrder(tileJobs, buildOrder);

            RunJobs(tileJobs.Count, maxThreads, idx =>
            {
                var (tx, ty, l) = tileJobs[idx];
                int ci0 = tx * tileSize, ci1 = Math.Min(ci0 + tileSize, nx - 1);
                int cj0 = ty * tileSize, cj1 = Math.Min(cj0 + tileSize, ny - 1);
                var south = hSeams[l][tx, ty].ToArray();
                var north = hSeams[l][tx, ty + 1].ToArray();
                var west = vSeams[l][tx, ty].ToArray();
                var east = vSeams[l][tx + 1, ty].ToArray();
                tiles[tx, ty, l] = BuildSingleTile(
                    grid, tx, ty, l, ci0, cj0, ci1, cj1,
                    levelErrors[l], south, north, west, east,
                    verifyEveryTile, lockInnerStripLine);
            });
            swTile.Stop();
            swTotal.Stop();

            long memAfter = GC.GetTotalMemory(false);
            long peakWs = Process.GetCurrentProcess().PeakWorkingSet64;

            return new TiledBuildResult
            {
                Grid = grid,
                TileSize = tileSize,
                TilesX = tilesX,
                TilesY = tilesY,
                LevelErrors = (double[])levelErrors.Clone(),
                Rule = rule,
                GlobalMinZ = globalMinZ,
                GlobalBottomZ = globalBottomZ,
                BuildSeconds = swTotal.Elapsed.TotalSeconds,
                SeamSeconds = swSeam.Elapsed.TotalSeconds,
                TileSeconds = swTile.Elapsed.TotalSeconds,
                PeakWorkingSetBytes = peakWs,
                RetainedHeapDeltaBytes = Math.Max(0, memAfter - memBefore),
                NonIntegerSeamPoints = nonIntSeamPts,
                VSeams = vSeams,
                HSeams = hSeams,
                Tiles = tiles
            };
        }

        static void RunJobs(int count, int maxThreads, Action<int> body)
        {
            if (maxThreads <= 1 || count <= 1)
            {
                bool prev = gParallel.SerialOnThisThread;
                gParallel.SerialOnThisThread = true;
                try
                {
                    for (int i = 0; i < count; ++i)
                        body(i);
                }
                finally
                {
                    gParallel.SerialOnThisThread = prev;
                }
                return;
            }
            Parallel.For(0, count, new ParallelOptions { MaxDegreeOfParallelism = maxThreads }, i =>
            {
                bool prev = gParallel.SerialOnThisThread;
                gParallel.SerialOnThisThread = true;
                try
                {
                    body(i);
                }
                finally
                {
                    gParallel.SerialOnThisThread = prev;
                }
            });
        }

        static void ApplyOrder<T>(List<T> list, string order)
        {
            if (string.IsNullOrEmpty(order) || order == "forward") return;
            if (order == "reverse") { list.Reverse(); return; }
            if (order.StartsWith("shuffled:", StringComparison.Ordinal))
            {
                int seed = int.Parse(order["shuffled:".Length..]);
                var rng = new Random(seed);
                for (int i = list.Count - 1; i > 0; --i)
                {
                    int k = rng.Next(i + 1);
                    (list[i], list[k]) = (list[k], list[i]);
                }
            }
        }

        static bool CellOk(HeightGrid g, int ci, int cj)
        {
            if (ci < 0 || cj < 0 || ci >= g.NX - 1 || cj >= g.NY - 1) return false;
            return HeightGrid.IsData(g[ci, cj]) && HeightGrid.IsData(g[ci + 1, cj]) &&
                   HeightGrid.IsData(g[ci, cj + 1]) && HeightGrid.IsData(g[ci + 1, cj + 1]);
        }

        static SortedSet<int> MandatoryBreakpoints(HeightGrid g, bool isVert, int fixedIdx, int s0, int s1)
        {
            int len = s1 - s0;
            var kept = new SortedSet<int> { 0, len };
            for (int s = 1; s < len; ++s)
            {
                int gs = s0 + s;
                bool l0, l1, r0, r1;
                if (isVert)
                {
                    l0 = CellOk(g, fixedIdx - 1, gs - 1);
                    l1 = CellOk(g, fixedIdx - 1, gs);
                    r0 = CellOk(g, fixedIdx, gs - 1);
                    r1 = CellOk(g, fixedIdx, gs);
                }
                else
                {
                    l0 = CellOk(g, gs - 1, fixedIdx - 1);
                    l1 = CellOk(g, gs, fixedIdx - 1);
                    r0 = CellOk(g, gs - 1, fixedIdx);
                    r1 = CellOk(g, gs, fixedIdx);
                }
                if (l0 != l1 || r0 != r1)
                    kept.Add(s);
            }
            return kept;
        }

        static bool SegmentBordersData(HeightGrid g, bool isVert, int fixedIdx, int s0, int sa, int sb)
        {
            int mid = s0 + sa;
            if (isVert) return CellOk(g, fixedIdx - 1, mid) || CellOk(g, fixedIdx, mid);
            return CellOk(g, mid, fixedIdx - 1) || CellOk(g, mid, fixedIdx);
        }

        /// <summary>
        /// E1: pure 1D nested greedy simplification strictly along the seam line E.
        /// Computed top-down (coarsest -> finest) so V_E(L-1) subset ... subset V_E(0).
        /// </summary>
        public static List<int>[] ComputeSeamE1(HeightGrid g, bool isVert, int fixedIdx, int s0, int s1, double[] levelErrors)
        {
            int len = s1 - s0;
            var z = new double[len + 1];
            double zmax = 0, maxDz = 0;
            for (int s = 0; s <= len; ++s)
            {
                double val = isVert ? g[fixedIdx, s0 + s] : g[s0 + s, fixedIdx];
                z[s] = val;
                if (HeightGrid.IsData(val))
                {
                    zmax = Math.Max(zmax, Math.Abs(val));
                    if (s > 0 && HeightGrid.IsData(z[s - 1]))
                        maxDz = Math.Max(maxDz, Math.Abs(val - z[s - 1]));
                }
            }
            double u = 1.1102230246251565e-16;
            double extX = (g.NX - 1) * g.CellSize, extY = (g.NY - 1) * g.CellSize;
            double dx = u * (Math.Abs(g.X0) + 2 * extX), dy = u * (Math.Abs(g.Y0) + 2 * extY);
            double delta = Math.Sqrt(dx * dx + dy * dy);
            double margin = 64 * 2 * u * (1 + zmax) * Math.Max(1, len) + 2 * Math.Sqrt(2) * maxDz / g.CellSize * delta;

            var kept = MandatoryBreakpoints(g, isVert, fixedIdx, s0, s1);
            var perLevel = new List<int>[levelErrors.Length];
            for (int l = levelErrors.Length - 1; l >= 0; --l)
            {
                double act = Math.Max(0.0, levelErrors[l] - margin);
                while (true)
                {
                    int bestS = -1;
                    double bestErr = act;
                    var arr = kept.ToArray();
                    for (int k = 0; k + 1 < arr.Length; ++k)
                    {
                        int a = arr[k], b = arr[k + 1];
                        if (b - a <= 1) continue;
                        if (!SegmentBordersData(g, isVert, fixedIdx, s0, a, b)) continue;
                        double za = z[a], zb = z[b];
                        if (!HeightGrid.IsData(za) || !HeightGrid.IsData(zb)) continue;
                        for (int s = a + 1; s < b; ++s)
                        {
                            if (!HeightGrid.IsData(z[s])) continue;
                            double t = (double)(s - a) / (b - a);
                            double lin = za + t * (zb - za);
                            double err = Math.Abs(z[s] - lin);
                            if (err > bestErr)
                            {
                                bestErr = err;
                                bestS = s;
                            }
                        }
                    }
                    if (bestS < 0) break;
                    kept.Add(bestS);
                }
                perLevel[l] = new List<int>(kept);
            }
            return perLevel;
        }

        /// <summary>
        /// E2: symmetric 2-cell strip (E +- 1, clamped at outer border) meshed with TerrainGridTin,
        /// constraining the seam line E as a FromGrid breakline.
        /// Computed top-down (coarsest -> finest) so V_E(L-1) subset ... subset V_E(0).
        /// </summary>
        public static List<int>[] ComputeSeamE2(
            HeightGrid g, bool isVert, int fixedIdx, int s0, int s1,
            double[] levelErrors, out int nonIntegerPoints)
        {
            nonIntegerPoints = 0;
            int len = s1 - s0;
            var kept = MandatoryBreakpoints(g, isVert, fixedIdx, s0, s1);
            var perLevel = new List<int>[levelErrors.Length];

            int ci0 = isVert ? Math.Max(0, fixedIdx - 1) : s0;
            int ci1 = isVert ? Math.Min(g.NX - 1, fixedIdx + 1) : s1;
            int cj0 = isVert ? s0 : Math.Max(0, fixedIdx - 1);
            int cj1 = isVert ? s1 : Math.Min(g.NY - 1, fixedIdx + 1);
            HeightGrid strip = CopySubGrid(g, ci0, cj0, ci1, cj1);

            bool hasAnyCell = false;
            for (int j = 0; j < strip.NY - 1 && !hasAnyCell; ++j)
                for (int i = 0; i < strip.NX - 1 && !hasAnyCell; ++i)
                    if (CellOk(strip, i, j)) hasAnyCell = true;

            if (!hasAnyCell)
            {
                for (int l = 0; l < levelErrors.Length; ++l)
                    perLevel[l] = new List<int>(kept);
                return perLevel;
            }

            bool seamIsInterior = isVert
                ? (fixedIdx > ci0 && fixedIdx < ci1)
                : (fixedIdx > cj0 && fixedIdx < cj1);
            int localFixed = isVert ? (fixedIdx - ci0) : (fixedIdx - cj0);

            for (int l = levelErrors.Length - 1; l >= 0; --l)
            {
                var hook = new TerrainGridTinSeamHook
                {
                    GlobalX0 = g.X0,
                    GlobalY0 = g.Y0,
                    GlobalNX = g.NX,
                    GlobalNY = g.NY,
                    OriginI = ci0,
                    OriginJ = cj0
                };
                var tin = new TerrainGridTin
                {
                    Grid = strip,
                    Epsilon = levelErrors[l],
                    SeamHook = hook
                };

                if (seamIsInterior)
                {
                    // Lock the seam line as contiguous runs of FromGrid breakline segments.
                    var arr = kept.ToArray();
                    int k = 0;
                    while (k + 1 < arr.Length)
                    {
                        if (!SegmentBordersData(g, isVert, fixedIdx, s0, arr[k], arr[k + 1]))
                        {
                            k++;
                            continue;
                        }
                        var pts = new List<Vector2d>();
                        while (k < arr.Length)
                        {
                            int s = arr[k];
                            double wx = isVert ? g.X0 + fixedIdx * g.CellSize : g.X0 + (s0 + s) * g.CellSize;
                            double wy = isVert ? g.Y0 + (s0 + s) * g.CellSize : g.Y0 + fixedIdx * g.CellSize;
                            pts.Add(new Vector2d(wx, wy));
                            if (k + 1 >= arr.Length || !SegmentBordersData(g, isVert, fixedIdx, s0, arr[k], arr[k + 1]))
                                break;
                            k++;
                        }
                        if (pts.Count >= 2)
                            tin.Breaklines.Add(new TerrainBreakline(pts));
                        k++;
                    }
                }

                bool ok = tin.Compute();
                if (tin.Result != null)
                {
                    double seamCoord = isVert ? g.X0 + fixedIdx * g.CellSize : g.Y0 + fixedIdx * g.CellSize;
                    foreach (int vid in tin.Result.VertexIndices())
                    {
                        Vector3d p = tin.Result.GetVertex(vid);
                        double cross = isVert ? p.x : p.y;
                        if (Math.Abs(cross - seamCoord) > 1e-6 * g.CellSize) continue;
                        double sCoord = isVert ? (p.y - g.Y0) / g.CellSize - s0 : (p.x - g.X0) / g.CellSize - s0;
                        int sr = (int)Math.Round(sCoord);
                        if (Math.Abs(sCoord - sr) > 1e-6)
                            nonIntegerPoints++;
                        if (sr >= 0 && sr <= len)
                            kept.Add(sr);
                    }
                }
                else if (!ok)
                {
                    throw new InvalidOperationException($"E2 strip failed (isVert={isVert}, fixed={fixedIdx}, s=[{s0},{s1}], eps={levelErrors[l]}): {tin.Status} {tin.Message}");
                }
                perLevel[l] = new List<int>(kept);
            }
            return perLevel;
        }

        static BuiltTile BuildSingleTile(
            HeightGrid g,
            int tx, int ty, int level,
            int ci0, int cj0, int ci1, int cj1,
            double eps,
            int[] south, int[] north, int[] west, int[] east,
            bool verify,
            bool lockInnerStripLine)
        {
            HeightGrid sub = CopySubGrid(g, ci0, cj0, ci1, cj1);
            bool hasData = false;
            for (int j = 0; j < sub.NY - 1 && !hasData; ++j)
                for (int i = 0; i < sub.NX - 1 && !hasData; ++i)
                    if (CellOk(sub, i, j)) hasData = true;

            if (!hasData)
            {
                return new BuiltTile
                {
                    TileX = tx, TileY = ty, Level = level,
                    CellX0 = ci0, CellY0 = cj0, CellX1 = ci1, CellY1 = cj1,
                    HasData = false, Mesh = new DMesh3(MeshComponents.None),
                    GuaranteedError = eps, Status = TerrainGridTinStatus.NoData
                };
            }

            var hook = new TerrainGridTinSeamHook
            {
                GlobalX0 = g.X0,
                GlobalY0 = g.Y0,
                GlobalNX = g.NX,
                GlobalNY = g.NY,
                OriginI = ci0,
                OriginJ = cj0,
                FrozenSouth = south,
                FrozenNorth = north,
                FrozenWest = west,
                FrozenEast = east
            };
            var tin = new TerrainGridTin
            {
                Grid = sub,
                Epsilon = eps,
                SeamHook = hook
            };

            if (lockInnerStripLine && sub.NX > 4 && sub.NY > 4)
            {
                // Optional diagnostic: isolate the 1-cell border strip from interior Delaunay flips.
                double xL = g.X0 + (ci0 + 1) * g.CellSize, xR = g.X0 + (ci1 - 1) * g.CellSize;
                double yB = g.Y0 + (cj0 + 1) * g.CellSize, yT = g.Y0 + (cj1 - 1) * g.CellSize;
                tin.Breaklines.Add(new TerrainBreakline(new[] { new Vector2d(xL, yB), new Vector2d(xR, yB), new Vector2d(xR, yT), new Vector2d(xL, yT), new Vector2d(xL, yB) }));
            }

            tin.Compute();
            double chkNode = tin.NodeError, chkSurf = tin.SurfaceError;
            if (verify && tin.Result != null && tin.Result.TriangleCount > 0)
            {
                TerrainGridTin.ErrorOfTin(sub, tin.Result, out chkNode, out chkSurf);
            }
            return new BuiltTile
            {
                TileX = tx, TileY = ty, Level = level,
                CellX0 = ci0, CellY0 = cj0, CellX1 = ci1, CellY1 = cj1,
                HasData = true,
                Mesh = tin.Result,
                GuaranteedError = eps,
                ReportedSurfaceError = tin.SurfaceError,
                ReportedNodeError = tin.NodeError,
                CheckedSurfaceError = chkSurf,
                CheckedNodeError = chkNode,
                Status = tin.Status,
                Rounds = tin.Rounds,
                LockedCreases = tin.LockedCreases
            };
        }

        public static HeightGrid CopySubGrid(HeightGrid g, int ci0, int cj0, int ci1, int cj1)
        {
            int nx = ci1 - ci0 + 1, ny = cj1 - cj0 + 1;
            double[] z = new double[nx * ny];
            for (int j = 0; j < ny; ++j)
                Array.Copy(g.Z, ci0 + g.NX * (cj0 + j), z, nx * j, nx);
            return new HeightGrid(z, nx, ny, g.X0 + ci0 * g.CellSize, g.Y0 + cj0 * g.CellSize, g.CellSize);
        }

        /// <summary>
        /// Extracts all shared interior boundary segments of tile (tx, ty, level) for skirts (b) / walls (c).
        /// </summary>
        public static List<SeamSegment> ExtractSharedInteriorEdges(TiledBuildResult res, int tx, int ty, int level)
        {
            var segs = new List<SeamSegment>();
            var tile = res.Tiles[tx, ty, level];
            if (!tile.HasData || tile.Mesh == null || tile.Mesh.TriangleCount == 0) return segs;
            var b = res.TileBounds(tx, ty);
            double x0 = res.Grid.X0 + b.ci0 * res.Grid.CellSize;
            double x1 = res.Grid.X0 + b.ci1 * res.Grid.CellSize;
            double y0 = res.Grid.Y0 + b.cj0 * res.Grid.CellSize;
            double y1 = res.Grid.Y0 + b.cj1 * res.Grid.CellSize;

            if (tx > 0) segs.AddRange(CrackChecker.ExtractSeamBoundarySegments(tile.Mesh, true, x0, y0, y1));
            if (tx + 1 < res.TilesX) segs.AddRange(CrackChecker.ExtractSeamBoundarySegments(tile.Mesh, true, x1, y0, y1));
            if (ty > 0) segs.AddRange(CrackChecker.ExtractSeamBoundarySegments(tile.Mesh, false, y0, x0, x1));
            if (ty + 1 < res.TilesY) segs.AddRange(CrackChecker.ExtractSeamBoundarySegments(tile.Mesh, false, y1, x0, x1));
            return segs;
        }

        public static List<Vector3d> ExtractSeamPolyline(HeightGrid g, bool isVert, int fixedIdx, int s0, IReadOnlyList<int> offsets)
        {
            var pts = new List<Vector3d>(offsets.Count);
            foreach (int s in offsets)
            {
                int i = isVert ? fixedIdx : s0 + s;
                int j = isVert ? s0 + s : fixedIdx;
                pts.Add(new Vector3d(g.X0 + i * g.CellSize, g.Y0 + j * g.CellSize, g[i, j]));
            }
            return pts;
        }
    }
}
