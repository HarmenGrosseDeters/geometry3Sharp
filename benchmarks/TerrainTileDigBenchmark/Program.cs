#pragma warning disable G3EXP006
using System;
using System.Diagnostics;
using g3;
using gs;

// Interleaved benchmark comparing full TerrainTilePyramid.Compute() against incremental UpdateRegion()
// for a small dig on a large procedural terrain (default: 2049x2049, TileSize=128, LevelCount=4, HeightError=0.1).
// Verifies bit-for-bit equality against a fresh full rebuild on every measured case.
static class Program
{
    static HeightGrid MakeTerrain(int n)
    {
        var g = new HeightGrid(new double[n * n], n, n, x0: 552000.5, y0: 4182000.5, cellSize: 1.0);
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i) {
                double ridge = 14.0 * Math.Sin(i * 0.011) * Math.Cos(j * 0.009);
                double detail = 1.6 * Math.Sin(i * 0.073) * Math.Sin(j * 0.067) + 0.5 * Math.Cos(0.029 * (i + j));
                g[i, j] = 120.0 + ridge + detail;
            }
        return g;
    }

    static ulong HashFullState(TerrainTilePyramid p)
    {
        ulong h = 14695981039346656037UL;
        void Mix(long v) { unchecked { h = (h ^ (ulong)v) * 1099511628211UL; } }
        void MixD(double d) => Mix(double.IsNaN(d) ? 0x7FF8000000000000L : BitConverter.DoubleToInt64Bits(d == 0 ? 0.0 : d));
        void MixMesh(DMesh3 m)
        {
            Mix(m.MaxVertexID); Mix(m.VertexCount);
            for (int v = 0; v < m.MaxVertexID; ++v) {
                Mix(m.IsVertex(v) ? 1 : 0);
                if (m.IsVertex(v)) { Vector3d pt = m.GetVertex(v); MixD(pt.x); MixD(pt.y); MixD(pt.z); }
            }
            Mix(m.MaxTriangleID); Mix(m.TriangleCount);
            for (int t = 0; t < m.MaxTriangleID; ++t) {
                Mix(m.IsTriangle(t) ? 1 : 0);
                if (m.IsTriangle(t)) { Index3i tr = m.GetTriangle(t); Mix(tr.a); Mix(tr.b); Mix(tr.c); }
            }
        }
        Mix(p.TilesX); Mix(p.TilesY); Mix(p.LevelCount);
        MixD(p.SharedDatumZ);
        for (int l = 0; l < p.LevelCount; ++l)
            for (int ty = 0; ty < p.TilesY; ++ty)
                for (int tx = 0; tx < p.TilesX; ++tx) {
                    TerrainTile t = p.GetTile(tx, ty, l);
                    Mix(t.HasData ? 1 : 0);
                    MixD(t.SurfaceError); MixD(t.NodeError);
                    MixD(t.TileOrigin.x); MixD(t.TileOrigin.y); MixD(t.TileOrigin.z);
                    MixMesh(t.SurfaceMesh);
                    MixMesh(t.MeshWithWalls);
                }
        return h;
    }

    static void ApplyDig(HeightGrid g, int i0, int j0, int i1, int j1, double depth)
    {
        for (int j = j0; j <= j1; ++j)
            for (int i = i0; i <= i1; ++i)
                g[i, j] -= depth;
    }

    static double Median(double[] values)
    {
        var copy = (double[])values.Clone();
        Array.Sort(copy);
        return copy[copy.Length / 2];
    }

    static int Main(string[] args)
    {
        int n = args.Length > 0 ? int.Parse(args[0]) : 2049;
        int tileSize = args.Length > 1 ? int.Parse(args[1]) : 128;
        int levels = args.Length > 2 ? int.Parse(args[2]) : 4;
        double eps = args.Length > 3 ? double.Parse(args[3], System.Globalization.CultureInfo.InvariantCulture) : 0.1;
        int runs = args.Length > 4 ? int.Parse(args[4]) : 3;
        if (runs <= 0) { Console.WriteLine("runs must be >= 1."); return 1; }

        if (tileSize < 2 || n < 2 * tileSize + 1) {
            Console.WriteLine($"Require tileSize >= 2 and n >= 2 * tileSize + 1 (got n={n}, tileSize={tileSize}).");
            return 1;
        }
        Console.WriteLine($"TerrainTileDigBenchmark: n={n}x{n}, tileSize={tileSize}, levels={levels}, eps={eps}, runs={runs}, processorCount={Environment.ProcessorCount}");

        int anchor = ((n - 1) / 2 / tileSize) * tileSize;
        int dig = Math.Min(16, Math.Max(1, tileSize / 2));
        int half = dig / 2;
        int off = Math.Min(40, Math.Max(1, tileSize / 2 - dig));
        var cases = new (string name, int i0, int j0, int i1, int j1, double depth)[] {
            ($"interior_{dig}x{dig}", anchor + off, anchor + off, anchor + off + dig - 1, anchor + off + dig - 1, 2.5),
            ($"seam_{dig}x{dig}", anchor - half, anchor + off, anchor - half + dig - 1, anchor + off + dig - 1, 2.5),
            ($"corner_{dig}x{dig}", anchor - half, anchor - half, anchor - half + dig - 1, anchor - half + dig - 1, 2.5),
        };

        // Warmup on a small grid.
        {
            HeightGrid gw = MakeTerrain(257);
            var pw = new TerrainTilePyramid { Grid = gw, TileSize = 64, LevelCount = 3, HeightError = eps };
            pw.Compute();
            ApplyDig(gw, 80, 80, 95, 95, 2.5);
            pw.UpdateRegion(80, 80, 95, 95);
        }

        HeightGrid baseGrid = MakeTerrain(n);
        foreach (var c in cases) {
            double[] fullMs = new double[runs];
            double[] incMs = new double[runs];
            TerrainTileUpdateResult lastRes = null;
            int totalTiles = 0;

            for (int r = 0; r < runs; ++r) {
                var gInc = new HeightGrid((double[])baseGrid.Z.Clone(), baseGrid.NX, baseGrid.NY, baseGrid.X0, baseGrid.Y0, baseGrid.CellSize);
                var pInc = new TerrainTilePyramid { Grid = gInc, TileSize = tileSize, LevelCount = levels, HeightError = eps };
                if (!pInc.Compute()) {
                    Console.WriteLine($"FAIL base Compute: {pInc.Status} {pInc.Message}");
                    return 1;
                }
                totalTiles = pInc.TilesX * pInc.TilesY * pInc.LevelCount;

                // Interleave full rebuild and incremental update order across runs.
                ApplyDig(gInc, c.i0, c.j0, c.i1, c.j1, c.depth);
                var gFull = new HeightGrid((double[])gInc.Z.Clone(), gInc.NX, gInc.NY, gInc.X0, gInc.Y0, gInc.CellSize);
                var pFull = new TerrainTilePyramid { Grid = gFull, TileSize = tileSize, LevelCount = levels, HeightError = eps };

                if (r % 2 == 0) {
                    var swFull = Stopwatch.StartNew();
                    bool okF = pFull.Compute();
                    swFull.Stop();
                    if (!okF) { Console.WriteLine($"FAIL full Compute: {pFull.Status} {pFull.Message}"); return 1; }
                    fullMs[r] = swFull.Elapsed.TotalMilliseconds;

                    var swInc = Stopwatch.StartNew();
                    lastRes = pInc.UpdateRegion(c.i0, c.j0, c.i1, c.j1);
                    swInc.Stop();
                    if (lastRes.Status != TerrainTilePyramidStatus.Ok) { Console.WriteLine($"FAIL inc: {lastRes.Status} {lastRes.Message}"); return 1; }
                    incMs[r] = swInc.Elapsed.TotalMilliseconds;
                } else {
                    var swInc = Stopwatch.StartNew();
                    lastRes = pInc.UpdateRegion(c.i0, c.j0, c.i1, c.j1);
                    swInc.Stop();
                    if (lastRes.Status != TerrainTilePyramidStatus.Ok) { Console.WriteLine($"FAIL inc: {lastRes.Status} {lastRes.Message}"); return 1; }
                    incMs[r] = swInc.Elapsed.TotalMilliseconds;

                    var swFull = Stopwatch.StartNew();
                    bool okF = pFull.Compute();
                    swFull.Stop();
                    if (!okF) { Console.WriteLine($"FAIL full Compute: {pFull.Status} {pFull.Message}"); return 1; }
                    fullMs[r] = swFull.Elapsed.TotalMilliseconds;
                }

                ulong hFull = HashFullState(pFull);
                ulong hInc = HashFullState(pInc);
                if (hFull != hInc) {
                    Console.WriteLine($"MISMATCH {c.name} run {r}: full={hFull:X16} inc={hInc:X16}");
                    return 2;
                }
            }

            double medFull = Median(fullMs);
            double medInc = Median(incMs);
            Console.WriteLine(
                $"{c.name}: full_med={medFull:F1}ms [{string.Join(", ", Array.ConvertAll(fullMs, x => x.ToString("F1")))}] | " +
                $"inc_med={medInc:F1}ms [{string.Join(", ", Array.ConvertAll(incMs, x => x.ToString("F1")))}] | " +
                $"speedup={medFull / medInc:F1}x | rebuiltTiles={lastRes.RebuiltTiles}/{totalTiles} " +
                $"seams={lastRes.RebuiltSeams} changedSeams={lastRes.ChangedSeams} walls={lastRes.RebuiltWallMeshes} " +
                $"rescues={lastRes.RescuePasses} bitIdentical=true");
        }
        return 0;
    }
}
#pragma warning restore G3EXP006
