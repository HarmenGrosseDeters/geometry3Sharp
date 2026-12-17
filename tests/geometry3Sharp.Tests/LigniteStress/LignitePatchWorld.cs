using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using LigniteDesktop;

namespace geometry3Sharp.Tests
{
    /// <summary> Deterministic generator (SplitMix64) for the stress harness: the same seed gives the same cut list on every platform. </summary>
    public sealed class StressRng
    {
        ulong _s;
        public StressRng(ulong seed) { _s = seed; }
        public ulong Next()
        {
            ulong z = (_s += 0x9E3779B97F4A7C15UL);
            z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
            z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
            return z ^ (z >> 31);
        }
        public double U() => (Next() >> 11) * (1.0 / 9007199254740992.0);
        public double U(double a, double b) => a + (b - a) * U();
        public int I(int n) => (int)(Next() % (ulong)n);
        public T Pick<T>(IReadOnlyList<T> l) => l[I(l.Count)];
        /// <summary> a value on a 2^-16 grid (dyadic, so that adding a whole-metre shift is exact) </summary>
        public double Dyadic(double a, double b) => Math.Round(U(a, b) * 65536.0) / 65536.0;
    }

    /// <summary>
    /// The same procedural ground stamped into one canvas twice: patch A in the frame <see cref="FA"/> (a translation) and patch B in the frame <see cref="FB"/> (any
    /// of the grid symmetries), each of S + 1 samples per side with S = K m (so the seam columns of both map to seam columns). One store holds both, so the two
    /// copies are cut by the same code in the same run and can be compared chunk by chunk; the cut list of B is the cut list of A mapped by <c>FB o FA^-1</c>.
    /// </summary>
    public sealed class LignitePatchWorld
    {
        public const int K = 16;
        public DgmTileStore Store { get; private set; }
        public int S { get; private set; }
        public WorldFrame FA { get; private set; }
        public WorldFrame FB { get; private set; }
        public const double Background = 60.0;

        /// <summary> the ground of the patch at patch sample (u, v): flat, a gentle plane (near coplanar after the 1.4 cm height quantisation) and a noisy bowl; level at the border </summary>
        public static double PatchHeight(int u, int v, int s)
        {
            double edge = Math.Min(Math.Min(u, v), Math.Min(s - u, s - v));
            double w = Math.Clamp((edge - 24.0) / 24.0, 0.0, 1.0);
            double third = s / 3.0;
            double dev = 0;
            if (u >= third && u < 2 * third) {
                double t = Math.Clamp((2 * third - u) / 32.0, 0.0, 1.0); t = t * t * (3 - 2 * t);   // the plane fades out before the bowl: no cliff between the zones
                dev += (-0.125 * (u - third) + 0.0625 * (v - s / 2.0) * 0.5) * t;
            }
            {
                double cx = 5.0 * s / 6.0, cy = s / 2.0, r = Math.Sqrt((u - cx) * (u - cx) + (v - cy) * (v - cy));
                double bowl = Math.Max(0.0, 1.0 - r / 70.0);
                dev += -24.0 * bowl * bowl * (3 - 2 * bowl) + (bowl > 0 ? 0.15 * Noise(u, v) : 0.0);
            }
            return Background + w * dev;
        }
        static double Noise(int u, int v)
        {
            ulong h = (ulong)(u * 73856093 ^ v * 19349663) * 0x9E3779B97F4A7C15UL;
            h ^= h >> 29; h *= 0xBF58476D1CE4E5B9UL; h ^= h >> 32;
            return (h & 0xFFFF) / 65535.0 * 2.0 - 1.0;
        }

        /// <summary> tilesX x tilesY km canvas; patch A at sample (ax, ay) (multiples of K), patch B by <paramref name="fB"/> (its offset places it) </summary>
        public static LignitePatchWorld Build(int tilesX, int s, int ax, int ay, WorldFrame fB, Func<int, int, double> height = null, int tilesY = 1)
        {
            if (s % K != 0) throw new ArgumentException("patch size must be a multiple of the chunk size");
            height ??= (u, v) => PatchHeight(u, v, s);
            int n = DgmTileStore.TileSize, w = tilesX * n, hgt = tilesY * n;
            var canvas = new float[(long)w * hgt];
            Array.Fill(canvas, (float)Background);
            var fA = WorldFrame.Translate(ax, ay);
            for (int v = 0; v <= s; ++v)
                for (int u = 0; u <= s; ++u) {
                    float h = (float)height(u, v);
                    var (x, y) = fA.Sample(u, v); canvas[(long)y * w + x] = h;
                    if (fB != null) { var (x2, y2) = fB.Sample(u, v); canvas[(long)y2 * w + x2] = h + (float)fB.Dz; }
                }
            var raw = new float[tilesX * tilesY][];
            for (int ty = 0; ty < tilesY; ++ty)
                for (int tx = 0; tx < tilesX; ++tx) {
                    var t = new float[n * n];
                    for (int row = 0; row < n; ++row) {
                        int gy = ty * n + (n - 1 - row);
                        long src = (long)gy * w + tx * n;
                        Array.Copy(canvas, src, t, row * n, n);
                    }
                    raw[ty * tilesX + tx] = t;
                }
            var store = DgmTileStore.FromRasterTiles(tilesX, tilesY, raw, 0, 0, "procedural stress patch");
            store.DigMode = DigMode.ExactBoolean;
            store.GeologyHorizonShiftM = 60.0;   // the layer table starts at the reference horizon: put the whole patch (z 36..60) inside its depth range so that every removed metre is booked to a class
            return new LignitePatchWorld { Store = store, S = s, FA = fA, FB = fB };
        }

        /// <summary> the chunk index rectangle (cx0, cy0, cx1, cy1, inclusive) that the patch in frame f covers: S / K chunks per axis </summary>
        public (int, int, int, int) ChunkRange(WorldFrame f)
        {
            var (x0, y0) = f.Sample(0, 0); var (x1, y1) = f.Sample(S, S);
            int ax = Math.Min(x0, x1), bx = Math.Max(x0, x1), ay = Math.Min(y0, y1), by = Math.Max(y0, y1);
            return (ax / K, ay / K, bx / K - 1, by / K - 1);
        }

        /// <summary> all vertices of the patch's chunks, mapped back to the patch frame (so that the copies in two frames are comparable) </summary>
        public List<Vector3d> PatchVertices(WorldFrame f, out int triangles, out double volume)
        {
            var (cx0, cy0, cx1, cy1) = ChunkRange(f);
            var world = Store.EnsureExactWorld();
            var list = new List<Vector3d>();
            triangles = 0; volume = 0;
            for (int cy = cy0; cy <= cy1; ++cy)
                for (int cx = cx0; cx <= cx1; ++cx) {
                    DMesh3 m = world.ChunkMesh(cx, cy);
                    triangles += m.TriangleCount;
                    foreach (int vid in m.VertexIndices()) list.Add(f.Unmap(m.GetVertex(vid)));
                    world.ChunkRange(cx, cy, out int x0, out _, out int y0, out _);
                    volume += SurveyReconciliation.Volume(m, x0 + 0.5, y0 + 0.5);
                }
            return list;
        }

        /// <summary> top surface height of the patch at patch points (u, v), by a vertical ray into the chunk solids of frame f (no overhangs exist, so the top surface is the solid); NaN if the ray misses </summary>
        public double[] TopHeights(WorldFrame f, IReadOnlyList<(double u, double v)> pts)
        {
            var world = Store.EnsureExactWorld();
            var trees = new Dictionary<(int, int), (DMesh3, DMeshAABBTree3)>();
            var res = new double[pts.Count];
            for (int i = 0; i < pts.Count; ++i) {
                var (x, y) = f.Point(pts[i].u, pts[i].v);
                int cx = (int)Math.Floor((x - 0.5) / K), cy = (int)Math.Floor((y - 0.5) / K);
                if (!trees.TryGetValue((cx, cy), out var mt)) { var m = world.ChunkMesh(cx, cy); mt = (m, new DMeshAABBTree3(m, true)); trees[(cx, cy)] = mt; }
                var ray = new Ray3d(new Vector3d(x, y, 1000.0), new Vector3d(0, 0, -1));
                int t = mt.Item2.FindNearestHitTriangle(ray);
                res[i] = t == DMesh3.InvalidID ? double.NaN : 1000.0 - MeshQueries.TriangleIntersection(mt.Item1, t, ray).RayParameter - f.Dz;
            }
            return res;
        }

        /// <summary> sorted copy: lexicographic by the bit patterns, the key for bit-identity </summary>
        public static List<Vector3d> Sorted(List<Vector3d> l)
        {
            var c = new List<Vector3d>(l);
            c.Sort((a, b) => { int d = a.x.CompareTo(b.x); if (d != 0) return d; d = a.y.CompareTo(b.y); return d != 0 ? d : a.z.CompareTo(b.z); });
            return c;
        }

        /// <summary> number of vertices of <paramref name="a"/> without a partner within tol in <paramref name="b"/> (greedy one-to-one, sorted sweep on x) </summary>
        public static int Unmatched(List<Vector3d> a, List<Vector3d> b, double tol, out double maxDev)
        {
            var sa = Sorted(a); var sb = Sorted(b);
            var used = new bool[sb.Count];
            int lo = 0, miss = 0; maxDev = 0;
            foreach (var p in sa) {
                while (lo < sb.Count && sb[lo].x < p.x - tol) ++lo;
                int best = -1; double bd = double.MaxValue;
                for (int j = lo; j < sb.Count && sb[j].x <= p.x + tol; ++j) {
                    if (used[j]) continue;
                    double d = Math.Max(Math.Abs(sb[j].y - p.y), Math.Abs(sb[j].z - p.z));
                    if (d <= tol && d < bd) { bd = d; best = j; }
                }
                if (best < 0) ++miss; else { used[best] = true; maxDev = Math.Max(maxDev, Math.Max(bd, Math.Abs(sb[best].x - p.x))); }
            }
            return miss + (sb.Count - sa.Count > 0 ? sb.Count - sa.Count : 0);
        }
    }
}
