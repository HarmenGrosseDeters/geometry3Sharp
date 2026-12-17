using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using g3;
using gs;
using LigniteDesktop;

namespace geometry3Sharp.Tests
{
    public sealed class EpochDigResult
    {
        public double CutM3, FillM3, RefCutM3, RefFillM3, GridCutM3, GridFillM3;
        public int Chunks, Failed;
        public double MaxChunkDiffM3;
        public double ShapeMaxM, ShapeRmsM; public int ShapePoints, ShapeMisses, ShapeChunksFailed;
        public List<string> Failures = new List<string>();
        public override string ToString() => FormattableString.Invariant($"epoch dig: {Chunks} chunks ({Failed} failed); cut {CutM3:F3} m3 (prism {RefCutM3:F3}, grid sum {GridCutM3:F1}), fill {FillM3:F3} m3 (prism {RefFillM3:F3}, grid sum {GridFillM3:F1}); largest |exact - prism| per chunk {MaxChunkDiffM3:G3} m3; dug-state top surface vs min(E0, T) at {ShapePoints} points: max {ShapeMaxM:G3} m, rms {ShapeRmsM:G3} m, {ShapeMisses} misses, {ShapeChunksFailed} chunks with a failed intersection");
    }

    /// <summary>
    /// Issue 3000, part 1: the exact dig between two terrain epochs. The first epoch is the exact-dig world, the second a target height per sample (<paramref name="target"/>; NaN = no data,
    /// the first epoch stays). Cut is first minus second, fill is second minus first, by <see cref="SurveyReconciliation.Reconcile"/> (the demo's own exact path) and by the prism reference (no Boolean);
    /// the dug state is the exact intersection of both solids and is compared at points with the piecewise linear minimum of the two surfaces.
    /// </summary>
    public static class LigniteEpochDig
    {
        /// <summary> piecewise linear surface of a height function at (x, y): the cell split of the chunk solids (diagonal (i, j)-(i + 1, j + 1)), samples at index + 0.5 </summary>
        public static double SurfaceAt(Func<int, int, double> h, double x, double y)
        {
            double a = x - 0.5, b = y - 0.5;
            int i = (int)Math.Floor(a), j = (int)Math.Floor(b);
            double fx = a - i, fy = b - j;
            double h00 = h(i, j), h10 = h(i + 1, j), h11 = h(i + 1, j + 1), h01 = h(i, j + 1);
            return fx >= fy ? h00 + fx * (h10 - h00) + fy * (h11 - h10) : h00 + fx * (h11 - h01) + fy * (h01 - h00);
        }

        /// <summary> analytic volume between two surfaces on the chunk's cell split when the second is nowhere above the first: sum over cells of (2 d00 + d10 + d01 + 2 d11) / 6, d = first - second at the corners </summary>
        public static double AnalyticLoweredVolume(Func<int, int, double> first, Func<int, int, double> second, int x0, int x1, int y0, int y1)
        {
            double sum = 0;
            for (int y = y0; y < y1; ++y)
                for (int x = x0; x < x1; ++x) {
                    double d00 = first(x, y) - second(x, y), d10 = first(x + 1, y) - second(x + 1, y), d01 = first(x, y + 1) - second(x, y + 1), d11 = first(x + 1, y + 1) - second(x + 1, y + 1);
                    sum += (2 * d00 + d10 + d01 + 2 * d11) / 6.0;
                }
            return sum;
        }

        public static EpochDigResult Run(DgmTileStore e0, Func<int, int, double> target, (int cx0, int cy0, int cx1, int cy1) range, int shapePointsPerChunk = 12, ulong seed = 5)
        {
            var res = new EpochDigResult();
            var world = e0.EnsureExactWorld();
            Func<int, int, double> plan = (x, y) => { double t = target(x, y); return double.IsNaN(t) ? e0.CellHeight(x, y) : t; };
            var rep = SurveyReconciliation.Reconcile(e0, plan, null, computeUntouched: true, withReference: true, chunkRange: range);
            res.Chunks = rep.ChunksComputed; res.Failed = rep.ChunksFailed;
            res.CutM3 = rep.UnderM3; res.FillM3 = rep.OverM3;   // under = mined minus plan (ground above the target): the cut; over = plan minus mined: the fill
            res.RefCutM3 = rep.RefUnderM3; res.RefFillM3 = rep.RefOverM3;
            foreach (var c in rep.Chunks) {
                if (c.Failure.Length > 0) res.Failures.Add(c.ToString());
                else if (!c.Skipped) res.MaxChunkDiffM3 = Math.Max(res.MaxChunkDiffM3, Math.Max(Math.Abs(c.OverM3 - c.RefOverM3), Math.Abs(c.UnderM3 - c.RefUnderM3)));
            }
            // grid sum: cells of the first epoch above the target, at the samples (a rough control without any triangulation, not an oracle)
            world.ChunkRange(range.cx0, range.cy0, out int gx0, out _, out int gy0, out _);
            world.ChunkRange(range.cx1, range.cy1, out _, out int gx1, out _, out int gy1);
            for (int y = gy0; y <= gy1; ++y)
                for (int x = gx0; x <= gx1; ++x) {
                    double d = e0.CellHeight(x, y) - plan(x, y);
                    if (d > 0) res.GridCutM3 += d; else res.GridFillM3 -= d;
                }
            // shape: dug state = mined intersect plan, exactly; its top surface must be min(first, target) wherever both are defined
            var rng = new StressRng(seed);
            double sumSq = 0;
            for (int cy = range.cy0; cy <= range.cy1; ++cy)
                for (int cx = range.cx0; cx <= range.cx1; ++cx) {
                    world.ChunkRange(cx, cy, out int x0, out int x1, out int y0, out int y1);
                    DMesh3 mined = world.ChunkMesh(cx, cy), planMesh = world.BuildPlanChunkMesh(cx, cy, plan);
                    var op = new ExactMeshBoolean(mined, new DMesh3(planMesh), ExactMeshBoolean.Operations.Intersection);
                    if (!op.Compute() || op.Result == null || op.Result.TriangleCount == 0) { ++res.ShapeChunksFailed; continue; }
                    var tree = new DMeshAABBTree3(op.Result, true);
                    for (int k = 0; k < shapePointsPerChunk; ++k) {
                        double x = rng.U(x0 + 0.75, x1 + 0.25), y = rng.U(y0 + 0.75, y1 + 0.25);
                        var ray = new Ray3d(new Vector3d(x, y, 5000.0), new Vector3d(0, 0, -1));
                        int t = tree.FindNearestHitTriangle(ray);
                        if (t == DMesh3.InvalidID) { ++res.ShapeMisses; continue; }
                        double z = 5000.0 - MeshQueries.TriangleIntersection(op.Result, t, ray).RayParameter;
                        double want = Math.Min(SurfaceAt(e0.CellHeight, x, y), SurfaceAt(plan, x, y));
                        double dz = Math.Abs(z - want);
                        res.ShapeMaxM = Math.Max(res.ShapeMaxM, dz); sumSq += dz * dz; ++res.ShapePoints;
                    }
                }
            res.ShapeRmsM = res.ShapePoints > 0 ? Math.Sqrt(sumSq / res.ShapePoints) : 0;
            return res;
        }

        /// <summary> Reads a target raster written by <c>tools/epoch_rasters.py</c>: one raw little-endian float32 file per 1 km tile ("{prefix}_{E}_{N}.f32", 1000 x 1000, north row first, NaN = no data). </summary>
        public sealed class TileRasters
        {
            readonly float[][] _t; readonly int _nx, _ny;
            public TileRasters(string dir, string prefix, int e0Km, int n0Km, int nx, int ny)
            {
                _nx = nx; _ny = ny; _t = new float[nx * ny][];
                int n = DgmTileStore.TileSize;
                for (int ty = 0; ty < ny; ++ty)
                    for (int tx = 0; tx < nx; ++tx) {
                        string f = Path.Combine(dir, $"{prefix}_{e0Km + tx}_{n0Km + ty}.f32");
                        if (!File.Exists(f)) continue;
                        byte[] b = File.ReadAllBytes(f);
                        if (b.Length != 4 * n * n) throw new InvalidDataException(f + ": wrong size");
                        var a = new float[n * n]; Buffer.BlockCopy(b, 0, a, 0, b.Length);
                        _t[ty * nx + tx] = a;
                    }
            }
            public double this[int gx, int gy]
            {
                get
                {
                    int n = DgmTileStore.TileSize;
                    if (gx < 0 || gy < 0 || gx >= _nx * n || gy >= _ny * n) return double.NaN;
                    int tx = gx / n, ty = gy / n;
                    var t = _t[ty * _nx + tx];
                    return t == null ? double.NaN : t[(n - 1 - (gy - ty * n)) * n + (gx - tx * n)];
                }
            }
            public int Loaded => _t.Count(x => x != null);
        }
    }
}
