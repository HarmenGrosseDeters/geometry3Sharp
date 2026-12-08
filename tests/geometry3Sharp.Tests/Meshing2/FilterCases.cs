using System;
using System.Collections.Generic;
using g3;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Inputs around the two tolerances of <see cref="ConstrainedDelaunayMesh2"/> (merge tolerance <c>tol</c> = magnitude * 2^-41, cover
    /// tube <c>2 * tol</c>), and an FNV-1a hash of every observable field of a result. The pinned hashes in
    /// <c>ConstrainedDelaunayMesh2FilterTests</c> were computed with this file on master c6abb1b4, before the exact filters of
    /// #2220 PR 2; the file reads the same members on master and on the branch, so it compiles against both.
    /// </summary>
    internal static class FilterCases
    {
        /// <summary> the magnitude of every case (not a power of two: the tolerance has a full mantissa, so that the squares of the merge test round) </summary>
        public const double M = 1.7;

        public static double Tol => M * ConstrainedDelaunayMesh2.AutoToleranceFactor;

        static ulong xs = 0x9E3779B97F4A7C15UL;
        static double Rnd(ref ulong s) { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }

        /// <summary> the square (0, 0)-(M, M) as a ring, plus a filler of <paramref name="filler"/> well separated points inside it (n >= 128 takes the radix path) </summary>
        static ConstrainedMesh2Input Square(int filler, ulong seed, double side = M, double offset = 0)
        {
            var input = new ConstrainedMesh2Input();
            input.Points.Add(new Vector2d(offset, offset)); input.Points.Add(new Vector2d(offset + side, offset)); input.Points.Add(new Vector2d(offset + side, offset + side)); input.Points.Add(new Vector2d(offset, offset + side));
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, false, 1));
            ulong s = xs ^ seed;
            for (int i = 0; i < filler; ++i)   // multiples of 2^-12 in [0.125, M - 0.125): separated by far more than the tolerance only on average, so keep a lattice
                input.Points.Add(new Vector2d(offset + 0.125 + (i % 16) * 0.09375 + Math.Floor(Rnd(ref s) * 64) / 4096.0, offset + 0.125 + (i / 16) * 0.09375 + Math.Floor(Rnd(ref s) * 64) / 4096.0));
            return input;
        }

        /// <summary> ulp steps relative to the tolerance: the exact tolerance and its neighbours </summary>
        static readonly int[] Steps = { -4, -2, -1, 0, 1, 2, 3, 8 };

        static double Dist(int step) => Tol * (1 + step * Math.Pow(2, -52));

        /// <summary> kind: "none", "x", "y", "diag", "dups", "column", "columnPair", "offAxis", "all" </summary>
        public static ConstrainedMesh2Input Merge(string kind)
        {
            var input = Square(kind == "column" || kind == "columnPair" ? 0 : 200, 1);
            double y = 0.0123;
            void Pair(double dx, double dy)
            {
                double px = 0.05 + (input.Points.Count % 7) * 1.0 / 128, py = y;
                y += 0.0071;
                input.Points.Add(new Vector2d(px, py));
                input.Points.Add(new Vector2d(px + dx, py + dy));
            }
            switch (kind) {
                case "none": break;
                case "sx0": case "sx1": case "sx2": case "sx3": case "sx4": case "sx5": case "sx6": case "sx7":   // one pair at Steps[i]: nothing else makes the filter give up
                    Pair(Dist(Steps[kind[2] - '0']), 0); break;
                case "sy0": case "sy1": case "sy2": case "sy3": case "sy4": case "sy5": case "sy6": case "sy7":
                    Pair(0, Dist(Steps[kind[2] - '0'])); break;
                case "x": foreach (int st in Steps) Pair(Dist(st), 0); break;
                case "y": foreach (int st in Steps) Pair(0, Dist(st)); break;
                case "diag":   // inside the box of half side tol and inside / outside the circle of radius tol
                    foreach (double f in new[] { 0.5, 0.7, 0.7071, 0.7072, 0.72, 0.9, 1.0 }) Pair(f * Tol, f * Tol);
                    break;
                case "offAxis":   // near in x, far in y and the reverse: the box test says no
                    Pair(0.5 * Tol, 1.5 * Tol); Pair(1.5 * Tol, 0.5 * Tol); Pair(0.9 * Tol, 1e-3); Pair(1e-3, 0.9 * Tol);
                    break;
                case "dups":
                    input.Points.Add(new Vector2d(-0.0, 0.5)); input.Points.Add(new Vector2d(0.0, 0.5)); input.Points.Add(new Vector2d(-0.0, 0.5));
                    input.Points.Add(new Vector2d(0.25, -0.0)); input.Points.Add(new Vector2d(0.25, 0.0));
                    input.Points.Add(input.Points[10]); input.Points.Add(input.Points[11]); input.Points.Add(input.Points[10]);
                    break;
                case "column":   // a run of equal x: the y ascend, the run ends at the first y beyond the window
                case "columnPair":
                    for (int i = 0; i < 300; ++i) input.Points.Add(new Vector2d(0.5, 0.05 + i * (M - 0.1) / 300.0 * 0.999));
                    if (kind == "columnPair") input.Points.Add(new Vector2d(0.5, 0.05 + 100 * (M - 0.1) / 300.0 * 0.999 + 0.5 * Tol));
                    break;
                case "all":
                    foreach (int st in Steps) { Pair(Dist(st), 0); Pair(0, Dist(st)); Pair(Dist(st) * 0.7, Dist(st) * 0.7); }
                    break;
                default: throw new ArgumentException(kind);
            }
            return input;
        }

        /// <summary>
        /// Magnitude 2 (a power of two): the tolerance is exactly 2^-40, so that pairs lie exactly at it, one ulp (2^-54) below and above it.
        /// axis 0: x, 1: y
        /// </summary>
        public static ConstrainedMesh2Input MergePow2(int axis, int which)
        {
            var input = Square(200, 3, 2.0);
            double tol = 2.0 * ConstrainedDelaunayMesh2.AutoToleranceFactor;
            double ulp = Math.Pow(2, -54);
            double d = new[] { tol, tol - ulp, tol + ulp, tol * 0.5, tol * 1.5 }[which];
            input.Points.Add(new Vector2d(0.0625, 0.0625));
            input.Points.Add(axis == 0 ? new Vector2d(0.0625 + d, 0.0625) : new Vector2d(0.0625, 0.0625 + d));
            return input;
        }

        /// <summary>
        /// The square centred on the origin and a pair (0, y), (d, y): the first x is exactly 0, so the difference is d itself, d = the
        /// tolerance plus <paramref name="ulps"/> ulp (2^-52 relative). Whether the squares of the merge test, which round, still accept
        /// a difference a hair above the tolerance depends on the mantissa of the tolerance; the prefilter window is wider than the tolerance for this.
        /// </summary>
        public static ConstrainedMesh2Input MergeHair(int ulps)
        {
            var input = Square(200, 5, M, -M / 2);
            double d = Tol;
            for (int i = 0; i < Math.Abs(ulps); ++i) d = ulps > 0 ? BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(d) + 1) : BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(d) - 1);
            input.Points.Add(new Vector2d(0.0, -0.8));
            input.Points.Add(new Vector2d(d, -0.8));
            return input;
        }

        /// <summary>
        /// A near-vertical road with noise in x: the ring (0,0)-(1,0)-(1,n)-(0,n) and n points (0.5 + 0.3 * tol * r, 1 + 0.9 i), tol = n * 2^-41.
        /// The x of all points lie within the tolerance of each other, the y are 0.9 apart (far beyond it): no pair in the box, but an x window as long as the input.
        /// </summary>
        public static ConstrainedMesh2Input JitterColumn(int n)
        {
            var input = new ConstrainedMesh2Input();
            input.Points.Add(new Vector2d(0, 0)); input.Points.Add(new Vector2d(1, 0)); input.Points.Add(new Vector2d(1, n)); input.Points.Add(new Vector2d(0, n));
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, false, 1));
            double tol = n * ConstrainedDelaunayMesh2.AutoToleranceFactor;
            ulong s = xs ^ 99;
            for (int i = 0; i < n; ++i) input.Points.Add(new Vector2d(0.5 + 0.3 * tol * Rnd(ref s), 1 + 0.9 * i));
            return input;
        }

        /// <summary> two columns of equal x, the second a half tolerance on, whose y interleave far from each other, except the first point of the second (the lowest y, the start of its run) and the first of the first </summary>
        public static ConstrainedMesh2Input TwoColumns()
        {
            // (short columns: every point of the first scans the whole second one, 40 * 40 steps, inside the step budget)
            var input = Square(100, 6);
            for (int i = 0; i < 40; ++i) input.Points.Add(new Vector2d(0.5, 0.05 + i * 0.03));
            for (int i = 0; i < 40; ++i)
                input.Points.Add(new Vector2d(0.5 + 0.5 * Tol, i == 0 ? 0.05 + 0.25 * Tol : 0.05 + i * 0.03 + 0.015));
            return input;
        }

        /// <summary> a column of equal x with a point beside it (x a half tolerance on) near the y of one of its points: a pair across the end of the run </summary>
        public static ConstrainedMesh2Input ColumnNear()
        {
            var input = Merge("column");
            input.Points.Add(new Vector2d(0.5 + 0.5 * Tol, 0.05 + 100 * (M - 0.1) / 300.0 * 0.999 + 0.25 * Tol));
            return input;
        }

        /// <summary> parallel and overlapping segments (markers, some locked) whose ends differ by factor * tol: around the merge tolerance and the tube 2 * tol </summary>
        public static ConstrainedMesh2Input Cover(double[] factors, bool filler)
        {
            var input = Square(filler ? 150 : 0, 2);
            for (int i = 0; i < factors.Length; ++i) {
                double eps = factors[i] * Tol, yy = 0.2 + 0.0625 * i;
                int a = input.Points.Count;
                input.Points.Add(new Vector2d(0.0625, yy)); input.Points.Add(new Vector2d(1.5, yy));                    // a, a + 1: the long segment
                input.Points.Add(new Vector2d(0.0625, yy + eps)); input.Points.Add(new Vector2d(1.5, yy + eps));        // a + 2, a + 3: parallel, both ends eps away
                input.Points.Add(new Vector2d(0.75, yy - eps * 0.5)); input.Points.Add(new Vector2d(1.25, yy + eps));   // a + 4, a + 5: a part of it, skewed
                input.Segments.Add(new Mesh2Segment(a, a + 1, 10 + i));
                input.Segments.Add(new Mesh2Segment(a + 2, a + 3, 100 + i, i % 2 == 0));
                input.Segments.Add(new Mesh2Segment(a + 4, a + 5, 200 + i));
            }
            return input;
        }

        public static readonly double[] QualityFactors = { 1.5 };

        public static readonly double[] CoverFactors = { 0.25, 0.9, 1.0, 1.0000001, 1.5, 1.9, 2.0, 2.0000001, 2.5, 4 };

        /// <summary> a lock-only cover: one marker everywhere, the long segment locked or not, parallel copies ends eps apart, so that the lock is all there is to add </summary>
        public static ConstrainedMesh2Input CoverLockOnly()
        {
            var input = Square(0, 8);
            foreach (var (i, f) in new[] { (0, 0.9), (1, 1.5), (2, 1.9), (3, 2.1), (4, 3.0) }) {
                double yy = 0.2 + 0.1 * i, eps = f * Tol;
                int a = input.Points.Count;
                input.Points.Add(new Vector2d(0.1, yy)); input.Points.Add(new Vector2d(1.5, yy));
                input.Points.Add(new Vector2d(0.1, yy + eps)); input.Points.Add(new Vector2d(1.5, yy + eps));
                input.Segments.Add(new Mesh2Segment(a, a + 1, 5, false));
                input.Segments.Add(new Mesh2Segment(a + 2, a + 3, 5, true));
            }
            return input;
        }

        /// <summary> random crossing segments in the unit square (the benchmark's crossings), some locked, markers 0..6 </summary>
        public static ConstrainedMesh2Input Crossings(int n, bool locks)
        {
            var input = new ConstrainedMesh2Input();
            ulong s = xs ^ (ulong)n;
            for (int i = 0; i < n / 2; ++i) {
                input.Points.Add(new Vector2d(Math.Floor(Rnd(ref s) * 4096) / 4096, Math.Floor(Rnd(ref s) * 4096) / 4096));
                input.Points.Add(new Vector2d(Math.Floor(Rnd(ref s) * 4096) / 4096, Math.Floor(Rnd(ref s) * 4096) / 4096));
                input.Segments.Add(new Mesh2Segment(2 * i, 2 * i + 1, i % 7, locks && i % 5 == 0));
            }
            return input;
        }

        /// <summary>
        /// Magnitude 4 (a power of two): tol = 2^-39, the cover tube 2^-38. A long source B (marker 1) at y = 1 and a parallel source C (marker 2)
        /// whose ends lie at distance tube + <paramref name="ulps"/> * 2^-52 from it, inside the span of B: with 0 exactly at SegDist2 == tube^2 (dyadic, exact), where `&lt;=` takes B
        /// and `&lt;` does not.
        /// </summary>
        public static ConstrainedMesh2Input CoverPow2(int ulps)
        {
            var input = new ConstrainedMesh2Input();
            input.Points.Add(new Vector2d(0, 0)); input.Points.Add(new Vector2d(4, 0)); input.Points.Add(new Vector2d(4, 4)); input.Points.Add(new Vector2d(0, 4));
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, false, 9));
            double d = Math.Pow(2, -38) + ulps * Math.Pow(2, -52);
            input.Points.Add(new Vector2d(0.5, 1)); input.Points.Add(new Vector2d(3.5, 1));
            input.Points.Add(new Vector2d(1, 1 + d)); input.Points.Add(new Vector2d(3, 1 + d));
            input.Segments.Add(new Mesh2Segment(4, 5, 1));
            input.Segments.Add(new Mesh2Segment(6, 7, 2));
            return input;
        }

        /// <summary>
        /// A source B (marker 1) just below a border between two rows of the cover grid and a parallel source C (marker 2) just above it, both
        /// of its ends 1.4 tolerances from B: B is only in the row below, the ends of C are in the row above and reach B only through the
        /// neighbour row. (<paramref name="border"/> is the border y found by a first run with the same sources at other y; NaN: a placeholder.)
        /// </summary>
        public static ConstrainedMesh2Input CoverStraddle(double border)
        {
            var input = Square(0, 11);
            double yb = double.IsNaN(border) ? 0.9 : border - 0.4 * Tol, yc = double.IsNaN(border) ? 1.0 : border + 1.0 * Tol;
            int a = input.Points.Count;
            input.Points.Add(new Vector2d(0.2, yb)); input.Points.Add(new Vector2d(1.5, yb));
            input.Points.Add(new Vector2d(0.5, yc)); input.Points.Add(new Vector2d(1.2, yc));
            input.Segments.Add(new Mesh2Segment(a, a + 1, 1));
            input.Segments.Add(new Mesh2Segment(a + 2, a + 3, 2));
            return input;
        }

        /// <summary> points (i, 0) for i = 0..n, an apex, and the nested collinear segments (0, i) with marker i: the near list of the vertex 0 holds n sources </summary>
        public static ConstrainedMesh2Input NestedCollinear(int n)
        {
            var input = new ConstrainedMesh2Input();
            for (int i = 0; i <= n; ++i) input.Points.Add(new Vector2d(i, 0));
            input.Points.Add(new Vector2d(n / 2.0, 1));
            for (int i = 1; i <= n; ++i) input.Segments.Add(new Mesh2Segment(0, i, i));
            return input;
        }

        /// <summary> the inputs of <c>Meshing2Benchmark perf --m2</c> (kinds "crossings" and "parcels"; the same generators, here for hashes) </summary>
        public static ConstrainedMesh2Input Perf(string kind, int n)
        {
            var input = new ConstrainedMesh2Input();
            ulong s = 0x9E3779B97F4A7C15UL ^ (ulong)n;
            double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }
            if (kind == "crossings") {
                for (int i = 0; i < n / 2; ++i) {
                    input.Points.Add(new Vector2d(Next(), Next())); input.Points.Add(new Vector2d(Next(), Next()));
                    input.Segments.Add(new Mesh2Segment(2 * i, 2 * i + 1, i % 7));
                }
                return input;
            }
            int side = Math.Max(1, (int)Math.Sqrt(n / 2.0));
            for (int j = 0; j <= side; ++j) for (int i = 0; i <= side; ++i) input.Points.Add(new Vector2d(300000 + 20 * i, 5600000 + 20 * j));
            for (int j = 0; j < side; ++j)
                for (int i = 0; i < side; ++i) {
                    int a = j * (side + 1) + i;
                    input.Rings.Add(new Mesh2Ring(new[] { a, a + 1, a + side + 2, a + side + 1 }, false, j * side + i));
                    input.Points.Add(new Vector2d(300000 + 20 * i + 20 * Next(), 5600000 + 20 * j + 20 * Next()));
                }
            return input;
        }

        /// <summary> the shape of the parcels of the benchmark (markers per ring, shared borders), small </summary>
        public static ConstrainedMesh2Input Parcels(int side)
        {
            var input = new ConstrainedMesh2Input();
            ulong s = xs ^ 77;
            for (int j = 0; j <= side; ++j) for (int i = 0; i <= side; ++i) input.Points.Add(new Vector2d(300000 + 20 * i, 5600000 + 20 * j));
            for (int j = 0; j < side; ++j)
                for (int i = 0; i < side; ++i) {
                    int a = j * (side + 1) + i;
                    input.Rings.Add(new Mesh2Ring(new[] { a, a + 1, a + side + 2, a + side + 1 }, false, j * side + i));
                    input.Points.Add(new Vector2d(300000 + 20 * i + 20 * Math.Floor(Rnd(ref s) * 1024) / 1024, 5600000 + 20 * j + 20 * Math.Floor(Rnd(ref s) * 1024) / 1024));
                }
            return input;
        }

        public static ulong Hash(ConstrainedTriangulation2Result res)
        {
            ulong h = 14695981039346656037UL;
            void U(ulong v) { h ^= v; h *= 1099511628211UL; }
            void I(int v) => U((ulong)(uint)v);
            void D(double d) => U((ulong)BitConverter.DoubleToInt64Bits(d));
            I((int)res.Status); I((int)res.FailureKind);
            I(res.Diagnostics?.Count ?? -1);
            if (res.Diagnostics != null) foreach (var d in res.Diagnostics) { I(d.Length); foreach (char c in d) U(c); }
            var m = res.Mesh;
            if (m == null) return h;
            I(m.InputCount); I(m.Vertices.Count);
            foreach (var v in m.Vertices) { D(v.x); D(v.y); }
            foreach (int v in m.InputToVertex) I(v);
            foreach (var t in m.Triangles) { I(t.a); I(t.b); I(t.c); }
            foreach (var t in m.Neighbours) { I(t.a); I(t.b); I(t.c); }
            foreach (int l in m.TriangleLabels) I(l);
            I(m.Subsegments.Count);
            foreach (var s in m.Subsegments) { I(s.A); I(s.B); I(s.Marker); I(s.Locked ? 1 : 0); I(s.Markers?.Length ?? -1); if (s.Markers != null) foreach (int k in s.Markers) I(k); }
            foreach (var row in m.SubsegmentSources) { I(row.Length); foreach (int k in row) I(k); }
            foreach (var row in m.SubsegmentSourceIds) { I(row.Length); foreach (int k in row) I(k); }
            foreach (var q in m.SavedSources) {
                I(q.Ring); I(q.Marker); I(q.Locked ? 1 : 0); I(q.Hull ? 1 : 0); D(q.AX); D(q.AY); D(q.BX); D(q.BY); I(q.VA); I(q.VB); I(q.Input);
            }
            return h;
        }

        /// <summary> the cases the quality mesher refines: its split points ask the cover grid (NearOtherSource) whether another constraint is within the tolerance </summary>
        public static IEnumerable<KeyValuePair<string, Func<ConstrainedTriangulation2Result>>> Quality()
        {
            yield return new KeyValuePair<string, Func<ConstrainedTriangulation2Result>>("quality-cover", () => new QualityMesh2 { MaxArea = 0.08 }.Compute(Cover(QualityFactors, false)));
            yield return new KeyValuePair<string, Func<ConstrainedTriangulation2Result>>("quality-cover-angle", () => new QualityMesh2 { MinAngle = 20 * Math.PI / 180, MaxArea = 0.2 }.Compute(Cover(QualityFactors, true)));
            yield return new KeyValuePair<string, Func<ConstrainedTriangulation2Result>>("quality-parcels", () => new QualityMesh2 { MaxArea = 60 }.Compute(Parcels(5)));
            yield return new KeyValuePair<string, Func<ConstrainedTriangulation2Result>>("quality-merge-all", () => new QualityMesh2 { MaxArea = 0.02 }.Compute(Merge("all")));
        }

        /// <summary> every case with its name: the pinned ones </summary>
        public static IEnumerable<KeyValuePair<string, ConstrainedMesh2Input>> All()
        {
            foreach (var k in new[] { "none", "x", "y", "diag", "offAxis", "dups", "column", "columnPair", "all" })
                yield return new KeyValuePair<string, ConstrainedMesh2Input>("merge-" + k, Merge(k));
            for (int i = 0; i < 8; ++i) {
                yield return new KeyValuePair<string, ConstrainedMesh2Input>("merge-sx" + i, Merge("sx" + i));
                yield return new KeyValuePair<string, ConstrainedMesh2Input>("merge-sy" + i, Merge("sy" + i));
            }
            foreach (int u in new[] { -2, -1, 0, 1, 2, 3, 4, 6 }) yield return new KeyValuePair<string, ConstrainedMesh2Input>("merge-hair" + (u < 0 ? "m" : "p") + Math.Abs(u), MergeHair(u));
            for (int i = 0; i < 5; ++i) {
                yield return new KeyValuePair<string, ConstrainedMesh2Input>("merge-p2x" + i, MergePow2(0, i));
                yield return new KeyValuePair<string, ConstrainedMesh2Input>("merge-p2y" + i, MergePow2(1, i));
            }
            yield return new KeyValuePair<string, ConstrainedMesh2Input>("merge-jitterColumn", JitterColumn(3000));
            yield return new KeyValuePair<string, ConstrainedMesh2Input>("merge-twoColumns", TwoColumns());
            yield return new KeyValuePair<string, ConstrainedMesh2Input>("merge-columnNear", ColumnNear());
            yield return new KeyValuePair<string, ConstrainedMesh2Input>("cover", Cover(CoverFactors, false));
            yield return new KeyValuePair<string, ConstrainedMesh2Input>("cover-filler", Cover(CoverFactors, true));
            yield return new KeyValuePair<string, ConstrainedMesh2Input>("parcels12", Parcels(12));
            yield return new KeyValuePair<string, ConstrainedMesh2Input>("parcels30", Parcels(30));
            yield return new KeyValuePair<string, ConstrainedMesh2Input>("cover-lockOnly", CoverLockOnly());
            foreach (int u in new[] { -1, 0, 1 }) yield return new KeyValuePair<string, ConstrainedMesh2Input>("cover-pow2-" + (u < 0 ? "m1" : u == 0 ? "0" : "p1"), CoverPow2(u));
            yield return new KeyValuePair<string, ConstrainedMesh2Input>("cover-nested40", NestedCollinear(40));
            yield return new KeyValuePair<string, ConstrainedMesh2Input>("crossings300", Crossings(300, false));
            yield return new KeyValuePair<string, ConstrainedMesh2Input>("crossings600lock", Crossings(600, true));
        }
    }
}
