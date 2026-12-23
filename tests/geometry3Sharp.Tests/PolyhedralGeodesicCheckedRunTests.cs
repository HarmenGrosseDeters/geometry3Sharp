using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using g3.CoreMathPort;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> a finished run of PolyhedralGeodesicDistance on a mesh with needle triangles is compared with proven distances (#3424): a wrong one is replaced, a right one keeps its bits </summary>
    public class PolyhedralGeodesicCheckedRunTests
    {
        const PolyhedralGeodesicStatus Ok = PolyhedralGeodesicStatus.Ok;

        // a flat polygon twice, glued along its boundary, with points a few 1e-11 to 1e-9 apart inside: random cases the first run finishes with a distance far too long.
        // Right: the exact distance (the best path over one boundary edge, in 128 digits)
        sealed class Case { public (double X, double Y)[] P; public (int A, int B, int C)[] T; public int Source, Vertex; public double Wrong, Right; }
        static readonly Case[] cases = {
            new Case { Source = 7, Vertex = 1, Wrong = 0.94547672, Right = 0.9289256124050203,
                P = new[] { (-0.981455186675985, 0.1916917226872552), (0.5593263270112018, -0.8289475616178373), (0.9139904354534866, -0.40573573160315324), (-0.028467147102118673, -0.27862468534823476), (-0.16736085226107522, -0.23808040381874643), (-0.1673608522617141, -0.2380804038180249), (0.21884469294723188, -0.2979586487606462), (-0.15857769308774894, -0.23944216613124183), (-0.1673940073454704, -0.23816594734806187) },
                T = new[] { (0, 1, 3), (1, 2, 3), (2, 0, 3), (2, 1, 4), (0, 2, 5), (4, 0, 5), (2, 4, 6), (5, 2, 6), (4, 5, 7), (6, 4, 7), (5, 6, 7), (1, 0, 8), (4, 1, 8), (0, 4, 8) } },
            new Case { Source = 9, Vertex = 5, Wrong = 0.83352713, Right = 0.2773587008108817,
                P = new[] { (-0.4802671734654936, 0.8771222503684795), (-0.7413397340877524, 0.6711299417122593), (-0.16236890274133886, -0.9867301249189535), (0.9957026261027191, -0.09260820898899222), (0.1019481324635575, 0.27690890627870823), (0.10194813276787151, 0.27690890595527623), (-0.23723594291764827, 0.6883741964844551), (-0.06316422736025695, 0.2861647101976115), (0.8265524709679724, 0.018525540029551153), (0.3768143299308091, 0.3140090753980722), (-0.036820015104554515, 0.5857719688763237) },
                T = new[] { (0, 1, 4), (1, 2, 5), (2, 3, 5), (3, 4, 5), (5, 4, 1), (3, 0, 6), (0, 4, 6), (4, 3, 6), (7, 1, 8), (2, 1, 7), (8, 3, 7), (8, 1, 9), (2, 7, 3), (9, 1, 10), (3, 8, 9), (0, 3, 10), (0, 10, 1), (3, 9, 10) } },
        };
        static DMesh3 Mesh(Case c)
        {
            var m = new DMesh3();
            foreach (var p in c.P) m.AppendVertex(new Vector3d(p.X, p.Y, 0));
            foreach (var t in c.T) Assert.True(m.AppendTriangle(t.A, t.B, t.C) >= 0);
            Assert.True(m.IsClosed());
            return m;
        }

        // A random convex polygon twice, glued along its boundary (n corners), each side with random points inside, some a distance of 10^-low to 10^-high from another one, and random edge flips.
        // Correctly rounded sines and powers of two only, so a seed gives the same mesh everywhere. null: not a valid draw
        internal static DMesh3 Doubled(int seed, double low, double high, out Vector2d[] at, out int[] side, out int corners)
        {
            var r = new Random(seed); int n = corners = r.Next(3, 9); var p = new List<Vector2d>(); var sides = new List<int>(); at = null; side = null;
            double flat = r.Next(3) == 0 ? ExactPoint3.ScaleB(1 + r.NextDouble(), -r.Next(1, 17)) : 1;
            foreach (double a in Enumerable.Range(0, n).Select(_ => r.NextDouble() * 2 * Math.PI).OrderBy(a => a).ToArray()) { p.Add(new Vector2d(CoreMath.Cos(a), flat * CoreMath.Sin(a))); sides.Add(2); }
            bool Left(int a, int b, int c) => ExactPredicates.Orient2d(p[a], p[b], p[c]) > 0;
            for (int i = 0; i < n; ++i) if (!Left(i, (i + 1) % n, (i + 2) % n)) return null;
            var all = new List<int[]>();
            for (int s = 0; s < 2; ++s) {
                var w = Enumerable.Range(0, n).Select(_ => 0.05 + r.NextDouble()).ToArray(); var c = Vector2d.Zero; for (int i = 0; i < n; ++i) c += w[i] / w.Sum() * p[i];
                int mid = p.Count; p.Add(c); sides.Add(s); var t = new List<int[]>();
                for (int i = 0; i < n; ++i) { if (!Left(i, (i + 1) % n, mid)) return null; t.Add(new[] { i, (i + 1) % n, mid }); }
                for (int k = r.Next(2, 14); k > 0; --k) {
                    int[] z = t[r.Next(t.Count)]; Vector2d q;
                    if (r.Next(5) < 3) {
                        double a = r.NextDouble() * 7, e = -(high + (low - high) * r.NextDouble()) * 3.3219280948873623, whole = Math.Floor(e);
                        q = p[z[r.Next(3)]] + ExactPoint3.ScaleB(1 + (e - whole), (int)whole) * new Vector2d(CoreMath.Cos(a), CoreMath.Sin(a) * (flat < 0.1 ? flat : 1));
                    } else { double x = r.NextDouble(), y = r.NextDouble() * (1 - x); q = p[z[0]] + x * (p[z[1]] - p[z[0]]) + y * (p[z[2]] - p[z[0]]); }
                    int v = p.Count; p.Add(q); int hit = t.FindIndex(u => Left(u[0], u[1], v) && Left(u[1], u[2], v) && Left(u[2], u[0], v));
                    if (hit < 0) { p.RemoveAt(v); continue; }
                    sides.Add(s); int[] h = t[hit]; t.RemoveAt(hit); t.Add(new[] { h[0], h[1], v }); t.Add(new[] { h[1], h[2], v }); t.Add(new[] { h[2], h[0], v });
                    for (int f = 0; f < 4; ++f) {
                        int i = r.Next(t.Count), e = r.Next(3), a = t[i][e], b = t[i][(e + 1) % 3], c1 = t[i][(e + 2) % 3], j = t.FindIndex(u => u != t[i] && u.Contains(a) && u.Contains(b));
                        if (j < 0) continue;
                        int d = t[j].First(u => u != a && u != b);
                        if ((c1 < n && d < n) || t.Any(u => u.Contains(c1) && u.Contains(d)) || !Left(c1, a, d) || !Left(d, b, c1)) continue;
                        t[i] = new[] { c1, a, d }; t[j] = new[] { d, b, c1 };
                    }
                }
                foreach (int[] u in t) all.Add(s == 0 ? u : new[] { u[1], u[0], u[2] });
            }
            var m = new DMesh3(); foreach (Vector2d q in p) m.AppendVertex(new Vector3d(q.x, q.y, 0));
            foreach (int[] u in all) if (m.AppendTriangle(u[0], u[1], u[2]) < 0) return null;
            at = p.ToArray(); side = sides.ToArray(); return m;
        }

        // on one side the straight line, else the best straight path over one boundary edge (the other side unfolded about it); right to a few 1e-15
        internal static double DoubledDistance(Vector2d[] at, int[] side, int corners, int a, int b)
        {
            if (side[a] == 2 || side[b] == 2 || side[a] == side[b]) return (at[a] - at[b]).Length;
            double best = double.PositiveInfinity;
            for (int i = 0; i < corners; ++i) {
                Vector2d p = at[i], u = at[(i + 1) % corners] - p; double l = u.Length; u /= l; Vector2d x = at[a] - p, y = at[b] - p;
                double ta = x.Dot(u), tb = y.Dot(u), ha = Math.Abs(u.x * x.y - u.y * x.x), hb = Math.Abs(u.x * y.y - u.y * y.x), t = Math.Max(0, Math.Min(l, (ta * hb + tb * ha) / (ha + hb)));
                best = Math.Min(best, Math.Sqrt((ta - t) * (ta - t) + ha * ha) + Math.Sqrt((tb - t) * (tb - t) + hb * hb));
            }
            return best;
        }

        // a cone, a saddle cone or an open fan of flat sectors around vertex 0, points only on its rays (some nearly equal, neighbouring rays sometimes nearly equal). bits: the largest gap and angle, in bits of 2^-32 and 2^-20
        internal static DMesh3 Rays(int seed, int gapFrom, int gapTo, int angleFrom, int angleTo, out double[] radius)
        {
            var r = new Random(seed); int n = r.Next(3, 9); bool closed = r.Next(3) > 0; const double t20 = 1 << 20, t31 = 2147483648.0; radius = null;
            double Q(double x) => Math.Round(x * t20) / t20;
            int Angle() => r.Next(1, angleFrom == angleTo ? 40 : 1 << r.Next(angleFrom, angleTo));
            var dir = new List<Vector3d>(); double z0 = r.NextDouble() * 2; bool saddle = r.Next(2) == 0;
            for (int k = 0; k < n; ++k) {
                double a = 2 * Math.PI * (k + (r.Next(3) == 0 ? 0 : 0.6 * r.NextDouble())) / n, z = saddle && k % 2 == 1 ? -z0 : z0;
                if (k > 0 && r.Next(4) == 0) {
                    Vector3d p = dir[k - 1]; double x = Angle() * -Math.Sign(CoreMath.Sin(a) + 1e-9) / t20, y = Math.Sign(CoreMath.Cos(a) + 1e-9) * Angle() / t20;
                    dir.Add(new Vector3d(p.x + x, p.y + y, p.z));
                } else dir.Add(new Vector3d(Q(CoreMath.Cos(a)), Q(CoreMath.Sin(a)), Q(z)));
            }
            for (int i = 0; i < n; ++i) for (int j = 0; j < i; ++j) if (dir[i].Cross(dir[j]).Length < 1e-9) return null;
            var m = new DMesh3(); m.AppendVertex(Vector3d.Zero); var rad = new List<double> { 0 }; var rows = new List<int[]>();
            for (int k = 0; k < n; ++k) {
                var rs = new SortedSet<double>();
                for (int i = r.Next(2, 6); i > 0; --i) {
                    double x = 0.1 + r.NextDouble(); rs.Add(Math.Round(x * t31) / t31);
                    if (r.Next(2) == 0) rs.Add(Math.Round(x * t31 + r.Next(1, 1 << r.Next(gapFrom, gapTo))) / t31);
                }
                if (r.Next(4) == 0) rs.Add(r.Next(1, 1000) / t31);
                rows.Add(rs.Select(x => { rad.Add(x * dir[k].Length); return m.AppendVertex(x * dir[k]); }).ToArray());
            }
            for (int k = 0; k < (closed ? n : n - 1); ++k) {
                int[] a = rows[k], b = rows[(k + 1) % n]; int i = 0, j = 0; if (m.AppendTriangle(0, a[0], b[0]) < 0) return null;
                while (i + 1 < a.Length || j + 1 < b.Length) {
                    if (j + 1 >= b.Length || (i + 1 < a.Length && r.Next(2) == 0)) { if (m.AppendTriangle(a[i], a[i + 1], b[j]) < 0) return null; ++i; }
                    else { if (m.AppendTriangle(a[i], b[j + 1], b[j]) < 0) return null; ++j; }
                }
            }
            radius = rad.ToArray(); return m;
        }

        // The way over the middle is never shorter than the distance, but the run reported far more (#3424): a ray that just misses the middle was charged for the flat vertex next to it,
        // not for the windows behind it, which then ruled out the right ones. The first case has no triangle of a height below 1e-9 of the extent. Now the first run itself is right
        [Theory]
        [InlineData(60016089, 26, 10, 28, 2, 12, true)]
        [InlineData(50009831, 29, 1, 20, 0, 0, false)]
        public void FlatVertexNextToTheMiddle_DoesNotHideTheWayBehindIt(int seed, int source, int gapFrom, int gapTo, int angleFrom, int angleTo, bool aboveTheHeightLimit)
        {
            DMesh3 m = Rays(seed, gapFrom, gapTo, angleFrom, angleTo, out double[] radius); double extent = m.CachedBounds.MaxDim;
            Assert.Equal(aboveTheHeightLimit, LeastHeight(m) > PolyhedralGeodesicDistance.NarrowHeight * extent);
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; Assert.Equal(Ok, g.Compute(new[] { source }));
            foreach (int v in m.VertexIndices()) if (v != source) Assert.True(g.Distance[v] - g.MaxErrorBound <= (radius[v] + radius[source]) * (1 + 1e-15), $"{v}");
        }

        // the smallest case (found by the review of #3453): an L shape, 3 its inner corner, 8 a flat vertex 1.3e-7 behind it. From 2 the way to 9 turns at 3: 1 + sqrt(1.25); it was 2.5, and no edge showed it
        static DMesh3 SmallL()
        {
            const double u = 1.0 / (1 << 26); var m = new DMesh3();
            var at = new[] { (0.0, 0.0), (2, 0), (0, 1), (1, 1), (1, 2), (u, 1), (2, 16 * u), (2, 2), (1 + 6 * u, 1 + 6 * u), (1.5, 2) }; for (int v = 0; v < 10; ++v) m.AppendVertex(new Vector3d(at[v].Item1, at[v].Item2, 0));
            foreach (var (a, b, c) in new[] { (0, 5, 2), (5, 6, 3), (1, 5, 0), (5, 1, 6), (6, 8, 3), (9, 6, 7), (8, 6, 4), (8, 4, 3), (4, 6, 9) }) Assert.True(m.AppendTriangle(a, b, c) >= 0);
            return m;
        }

        // no window may promise more than the true distance allows: here 5-3 and 3-0 bound a slit, and the way from 0 to 5 turns at 4 or 3. The ray over the end of an interval is turned past the parallel
        // to the short edge 5-6, so no ray is near any point of the child there, and the bound by the nearest ray (2 errU) gave it 0.008 instead of 0.22 (found by round 3 of the review of #3453)
        [Theory]
        [InlineData(false, "01234567")]
        [InlineData(true, "01234567")]
        [InlineData(false, "10465327")]         // (numbered so that it is a left child: the side follows the numbers, not the mirror image)
        [InlineData(true, "10465327")]
        public void EveryWindow_AllowsTheTrueDistance_AlsoWhereNoRayReachesTheChild(bool mirrored, string numbers)
        {
            int N(int v) => numbers[v] - '0'; var m = new DMesh3(); var at0 = new[] { (-1.5684864526847377, -8.493079803884029E-07), (-1.5684858363238163, -8.535571396350861E-07), (0.5, -1), (0.8438436455908231, -5.029141902923584E-08), (1, 0), (0, 0), (0.0005730929551646113, 8.032657206058502E-09), (0.5, 1) };
            for (int v = 0; v < 8; ++v) { var (x, y) = at0[numbers.IndexOf((char)('0' + v))]; m.AppendVertex(new Vector3d(x, mirrored ? -y : y, 0)); }
            foreach (var (a, b, c) in new[] { (0, 1, 3), (0, 2, 1), (1, 2, 3), (3, 2, 4), (5, 3, 4), (5, 4, 6), (5, 6, 7), (6, 4, 7) }) Assert.True((mirrored ? m.AppendTriangle(N(b), N(a), N(c)) : m.AppendTriangle(N(a), N(b), N(c))) >= 0);
            var proven = new PolyhedralGeodesicDistance(m) { MaxWindows = 1, WorkFollowsMaxWindows = false }; Assert.Equal(Ok, proven.Compute(new[] { N(0) })); Assert.True(proven.Proven); Assert.InRange(proven.Distance[N(5)], 3.25617, 3.25618);
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; Assert.Equal(Ok, g.Compute(new[] { N(0) })); int ends = 0;
            foreach (var (a, b, at, largest) in g.WindowEnds()) {
                double length = m.GetVertex(a).Distance(m.GetVertex(b)), least = Math.Max(proven.Distance[a] - at, proven.Distance[b] - (length - at)) - proven.MaxErrorBound;
                Assert.True(largest >= least - 1e-12, $"edge {a}-{b} at {at}: {largest} < {least}"); ++ends;
            }
            Assert.InRange(ends, 20, 200);
        }

        // the bound of a right run stays small where a child is closed onto a vertex beyond the last ray (seed 189858: the largest error is 2e-15 of the extent)
        [Fact]
        public void ChildClosedOntoAVertexBeyondTheLastRay_KeepsASmallBound()
        {
            DMesh3 m = Rays(189858, 1, 20, 0, 0, out _); var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
            Assert.Equal(Ok, g.Compute(new[] { 21 })); Assert.InRange(g.MaxErrorBound / m.CachedBounds.MaxDim, 1e-12, 1e-6);
        }

        // what the bound by the nearest ray misses at a child closed onto c, whose ray crosses the parent's edge at xc: the detour of c over the end of the interval [0, 2]; nothing inside; no bound where no ray reaches the child
        [Theory]
        [InlineData(1.0, double.NaN, double.NaN)]
        [InlineData(3.0, 2.0, double.PositiveInfinity)]             // (the left child, then the right one)
        [InlineData(-1.0, double.PositiveInfinity, 0.0)]
        public void BeyondLastRay_IsTheDetourOfTheVertex_OrNoBound(double xc, double leftTurn, double rightTurn)
        {
            double sx = 1, sy = -1, cx = sx + (xc - sx) * 1.5, cy = 0.5;     // (c on the ray from S over xc)
            foreach (bool left in new[] { true, false }) {
                double turn = left ? leftTurn : rightTurn, detour = double.IsNaN(turn) ? 0 : double.IsInfinity(turn) ? turn : Math.Sqrt((turn - sx) * (turn - sx) + sy * sy) + Math.Sqrt((cx - turn) * (cx - turn) + cy * cy) - Math.Sqrt((cx - sx) * (cx - sx) + (cy - sy) * (cy - sy));
                Assert.Equal(detour, PolyhedralGeodesicDistance.BeyondLastRay(left, true, sx, sy, sy, xc, 0, 2, cx, cy), 13); if (turn >= 0 && turn < 3) Assert.True(detour > 0.01);
                Assert.Equal(0, PolyhedralGeodesicDistance.BeyondLastRay(left, false, sx, sy, sy, xc, 0, 2, cx, cy));
            }
        }

        // a child snapped to c though the parent's interval [B0, B1] lies wholly beyond xc: every ray turns at the near end of the interval, and the charge holds that detour for every point of the child
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void IntervalWhollyBeyondTheSnappedEnd_ChargeHoldsTheDetourEverywhere(bool left)
        {
            var r = new Random(7); double least = double.PositiveInfinity; double Sq(double x) => x * x;
            for (int k = 0; k < 20000; ++k) {
                // the left child runs from (0, 0) to c, the interval begins a gap right of xc; the right one is its mirror image about x = 1/2
                double sx = 3 * r.NextDouble() - 1, sy = -ExactPoint3.ScaleB(1 + r.NextDouble(), -r.Next(0, 20)), xc = r.NextDouble() * 0.9, t = r.NextDouble() + 0.01, cx = xc + t * (xc - sx), cy = -t * sy, B = xc + ExactPoint3.ScaleB(r.NextDouble(), -r.Next(4, 30));
                if (B > 1) continue;
                double len = Math.Sqrt(cx * cx + cy * cy), ux = cx / len, uy = cy / len, csx = ux * sx + uy * sy, csy = -Math.Abs(ux * sy - uy * sx), need = 0;
                double M(double x) => left ? x : 1 - x; double mx = left ? ux : -ux;
                for (int i = 0; i <= 16; ++i) { double x = ux * len * i / 16, y = uy * len * i / 16; need = Math.Max(need, Math.Sqrt(Sq(B - sx) + sy * sy) + Math.Sqrt(Sq(x - B) + y * y) - Math.Sqrt(Sq(x - sx) + Sq(y - sy))); }
                double sgn = mx * (sy - 0) - uy * (M(sx) - M(0)) > 0 ? -1 : 1;
                double charge = PolyhedralGeodesicDistance.OpeningCharge(double.MaxValue, 0, len, left ? B : M(xc), left ? xc : M(B), M(0), 0, mx, uy, sgn, csx, csy, len, left, 0, !left, left, true, true, left ? B : 0, left ? 1 : M(B), M(xc));
                Assert.True(charge >= need - 1e-14, $"{k}: {charge} {need}"); if (need > 1e-9) least = Math.Min(least, charge / need);
            }
            Assert.InRange(least, 1, 2);        // (and not far above it where it is tight)
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void SmallL_TurnsAtTheInnerCorner(string name)
        {
            Similarity f = Similarity.ByName(name); DMesh3 one = SmallL(), m = Invariance.Transformed(one, f); double s = f.Scale, right = (1 + Math.Sqrt(1.25)) * s;
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; PolyhedralGeodesicStatus st = g.Compute(new[] { 2 });
            if (!f.IsExact && st != Ok) { Assert.Equal(PolyhedralGeodesicStatus.DegenerateTriangles, st); return; }         // (far away the points 1e-8 apart fall together)
            Assert.Equal(Ok, st); Assert.InRange(g.Distance[9], right - 1e-6 * s, right + 1e-6 * s);
            PolyhedralGeodesicPath path = g.TracePath(9); if (f.IsExact) { Assert.Equal(PolyhedralGeodesicPathStatus.Ok, path.Status); Assert.InRange(path.Distance, right * (1 - 1e-9), right * (1 + 1e-9)); }
            if (!f.IsExact) return;
            var h = new PolyhedralGeodesicDistance(one) { SecondAttempt = false }; Assert.Equal(Ok, h.Compute(new[] { 2 })); foreach (int v in m.VertexIndices()) Assert.Equal(h.Distance[v] * s, g.Distance[v]);
        }

        // an edge contradicts the run where a distance is longer than over it by more than the errors of both ends, not before: planted errors. 4 is at 2 and 9 at 0.5 from it, 3 at 1 (the unit of the run)
        [Fact]
        public void DistanceLongerThanOverAnEdge_RefusesTheRun_BeyondBothErrors()
        {
            DMesh3 m = SmallL(); var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; Assert.Equal(Ok, g.Compute(new[] { 2 })); double bound = g.MaxErrorBound; Assert.InRange(bound, 1e-9, 1e-7);
            foreach (double bounds in new[] { -1, 0, 1.5, 2.5, 1e6 }) {
                g.SecondAttempt = g.SecondOnlyChecks = false; g.BeforeEdges = d => d[9] = (2.5 + bounds * bound) * d[3];
                PolyhedralGeodesicStatus st = g.Compute(new[] { 2 });
                if (bounds < 2) { Assert.Equal(Ok, st); continue; }
                Assert.Equal(PolyhedralGeodesicStatus.DegenerateTriangles, st); Assert.All(g.Distance, x => Assert.True(double.IsNaN(x))); Assert.True(double.IsNaN(g.MaxErrorBound));
                g.SecondAttempt = true; Assert.Equal(Ok, g.Compute(new[] { 2 })); Assert.True(g.Proven); Assert.InRange(g.Distance[9], 2.1180339, 2.1180341);
                g.SecondOnlyChecks = true; Assert.Equal(PolyhedralGeodesicStatus.DegenerateTriangles, g.Compute(new[] { 2 }));
            }
        }

        // flat vertices in rows, distances that grow by exactly the length of the edges: no false alarm, and no second computation
        [Theory]
        [InlineData(double.PositiveInfinity)]
        [InlineData(7.5)]
        public void RegularGrid_IsNeitherRefusedNorChecked(double maxDistance)
        {
            var m = new DMesh3(); const int n = 25;
            for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) m.AppendVertex(new Vector3d(0.1 * i, 0.1 * j, 0));
            for (int j = 0; j + 1 < n; ++j) for (int i = 0; i + 1 < n; ++i) { int a = j * n + i; m.AppendTriangle(a, a + 1, a + n + 1); m.AppendTriangle(a, a + n + 1, a + n); }
            var g = new PolyhedralGeodesicDistance(m) { MaxDistance = 0.1 * maxDistance }; Assert.Equal(Ok, g.Compute(new[] { 60 })); Assert.Null(g.LastCheck);
            foreach (int v in m.VertexIndices()) { double d = m.GetVertex(v).Distance(m.GetVertex(60)); if (d < 0.1 * maxDistance - 1e-9) Assert.Equal(d, g.Distance[v], 12); }
        }

        [Theory]
        [InlineData(1.0, 1.5, 0.25, 0.0, double.PositiveInfinity, true)]
        [InlineData(1.0, 1.25, 0.25, 0.0, double.PositiveInfinity, false)]       // (as long as the edge)
        [InlineData(1.0, 1.5, 0.25, 0.1, double.PositiveInfinity, true)]         // (0.5 > 0.25 + 2 * 0.1)
        [InlineData(1.0, 1.5, 0.25, 0.15, double.PositiveInfinity, false)]
        [InlineData(1.0, double.PositiveInfinity, 0.25, 0.0, double.PositiveInfinity, false)]
        [InlineData(1.0, double.PositiveInfinity, 0.25, 0.0, 1.5, true)]
        [InlineData(1.0, double.PositiveInfinity, 0.25, 0.0, 1.2, false)]        // (rightly beyond the largest distance)
        [InlineData(1.0, 9.0, 0.25, 0.0, 1.2, false)]
        [InlineData(double.PositiveInfinity, double.PositiveInfinity, 0.25, 0.0, 1.2, false)]
        public void EdgeContradicts_OnlyBeyondTheLengthAndBothErrors(double a, double b, double length, double error, double max, bool contradicts)
        {
            Assert.Equal(contradicts, PolyhedralGeodesicDistance.EdgeContradicts(a, b, length, error, max, 1e-18)); Assert.Equal(contradicts, PolyhedralGeodesicDistance.EdgeContradicts(b, a, length, error, max, 1e-18));
        }

        static double LeastHeight(DMesh3 m) => m.TriangleIndices().Min(t => { Index3i v = m.GetTriangle(t); Vector3d p = m.GetVertex(v.a), q = m.GetVertex(v.b), u = m.GetVertex(v.c);
            return (q - p).Cross(u - p).Length / Math.Max((q - p).Length, Math.Max((u - q).Length, (p - u).Length)); });

        // every wrong finished run that a search over 50,533 finished runs with a height of at most 1e-9 of the extent found (seed of Doubled, source), with the gaps it was drawn from
        static readonly (int seed, int source, double low, double high)[] wrongRuns = {
            (5000156, 15, 13, 9), (5000211, 12, 13, 9), (5000212, 14, 13, 9), (5001070, 17, 13, 9), (5001070, 15, 13, 9), (5001070, 14, 13, 9), (5001300, 11, 13, 9), (5001931, 10, 13, 9), (5002297, 12, 13, 9),
            (5002384, 17, 13, 9), (5002432, 20, 13, 9), (5002526, 21, 13, 9), (5002526, 18, 13, 9), (5002757, 19, 13, 9), (5002980, 8, 13, 9), (12000119, 17, 13, 9), (12000119, 15, 13, 9), (12000125, 20, 13, 9),
            (12000125, 14, 13, 9), (12000853, 9, 13, 9), (12000853, 7, 13, 9), (12000853, 6, 13, 9), (12001444, 26, 13, 9), (12001444, 24, 13, 9), (12001444, 20, 13, 9), (12001580, 18, 13, 9), (12001669, 16, 13, 9),
            (12001669, 11, 13, 9), (12001669, 9, 13, 9), (12002196, 18, 13, 9), (12002196, 16, 13, 9), (9000567, 11, 12, 9.5), (9000690, 11, 12, 9.5), (9001336, 22, 12, 9.5), (14001234, 15, 11, 9), (14001802, 17, 11, 9) };

        // the largest error beyond the run's own bound, in extents
        static double Off(PolyhedralGeodesicDistance g, DMesh3 m, Vector2d[] at, int[] side, int corners, int source)
            => m.VertexIndices().Max(v => Math.Abs(g.Distance[v] - DoubledDistance(at, side, corners, source, v)) - g.MaxErrorBound) / m.CachedBounds.MaxDim;

        // they were wrong by more than 1e-6 of the extent before #3492 (a window beside an edge on its line lost all directions but the edge's); now the first run itself is right, or refuses and the second attempt answers
        [Fact]
        public void EveryWrongRunFound_IsRightNow()
        {
            int refused = 0;
            foreach (var c in wrongRuns) {
                DMesh3 m = Doubled(c.seed, c.low, c.high, out Vector2d[] at, out int[] side, out int corners); Assert.NotNull(m); double extent = m.CachedBounds.MaxDim;
                var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; bool first = g.Compute(new[] { c.source }) == Ok;
                if (first) { Assert.True(Off(g, m, at, side, corners, c.source) <= 1e-14, $"{c.seed} {c.source}"); Assert.True(g.MaxErrorBound <= 1e-4 * extent, $"{c.seed} {c.source}: {g.MaxErrorBound}"); }
                else { Assert.Equal(PolyhedralGeodesicStatus.DegenerateTriangles, g.Status); ++refused; }
                g.SecondAttempt = true; Assert.Equal(Ok, g.Compute(new[] { c.source })); Assert.False(g.FirstRunReplaced); Assert.Equal(!first, g.Proven);
                Assert.True(Off(g, m, at, side, corners, c.source) <= 1e-14, $"{c.seed} {c.source}");
            }
            Assert.InRange(refused, 0, 5);       // (measured 4)
        }

        // above the height limit (not checked) every finished run is right
        [Theory]
        [InlineData(9.0, 5.0)]
        [InlineData(10.0, 8.0)]
        public void AboveTheHeightLimit_EveryFinishedRunIsRight(double low, double high)
        {
            int runs = 0;
            for (int seed = 0; seed < 1500; ++seed) {
                DMesh3 m = Doubled(seed, low, high, out Vector2d[] at, out int[] side, out int corners); if (m == null) continue;
                if (LeastHeight(m) <= PolyhedralGeodesicDistance.NarrowHeight * m.CachedBounds.MaxDim) continue;
                int source = seed % m.VertexCount; var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
                if (g.Compute(new[] { source }) != Ok) continue;
                ++runs; Assert.True(Off(g, m, at, side, corners, source) <= 1e-9, $"seed {seed}");
            }
            Assert.True(runs > 15, $"{runs}");
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        public void FinishedRunThatWasTooLong_IsRight_AndAWrongOneIsReplaced(int which)
        {
            Case c = cases[which]; DMesh3 m = Mesh(c);
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; Assert.Equal(Ok, g.Compute(new[] { c.Source }));
            Assert.InRange(g.Distance[c.Vertex], c.Right - g.MaxErrorBound - 1e-15, c.Right + g.MaxErrorBound + 1e-15); Assert.True(g.MaxErrorBound < 1e-5);
            g.SecondAttempt = true; g.BeforeCheck = _ => g.FirstValues[c.Vertex] += c.Wrong - c.Right;       // (the value it had before #3492, planted)
            Assert.Equal(Ok, g.Compute(new[] { c.Source })); Assert.True(g.Proven); Assert.True(g.FirstRunReplaced);
            Assert.InRange(g.Distance[c.Vertex], c.Right - 1e-15, c.Right + 1e-10);
            Assert.True(g.Distance[c.Vertex] - g.MaxErrorBound <= c.Right + 1e-15);
            Assert.Equal(PolyhedralGeodesicPathStatus.NotComputed, g.TracePath(c.Vertex).Status);
        }

        // a vertex left out although the largest distance lies well above its distance is a contradiction too (the first run did that before #3492, now it is planted)
        [Fact]
        public void VertexLeftOutAtMaxDistance_IsFound()
        {
            Case c = cases[0]; DMesh3 m = Mesh(c); double max = 0.5 * (c.Right + c.Wrong);
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxDistance = max }; Assert.Equal(Ok, g.Compute(new[] { c.Source }));
            Assert.InRange(g.Distance[c.Vertex], c.Right - 1e-9, c.Right + 1e-9);
            g.SecondAttempt = true; g.BeforeCheck = _ => g.Distance[c.Vertex] = double.NaN;
            Assert.Equal(Ok, g.Compute(new[] { c.Source })); Assert.True(g.FirstRunReplaced); Assert.InRange(g.Distance[c.Vertex], c.Right - 1e-15, c.Right + 1e-10);
            g.BeforeCheck = null; g.MaxDistance = 0.5 * c.Right;                       // (both leave it out: nothing to correct at that vertex)
            Assert.Equal(Ok, g.Compute(new[] { c.Source })); Assert.True(double.IsNaN(g.Distance[c.Vertex]));
        }

        static DMesh3 Grid(double gap, double height = 0.05)
        {
            double[] x = { 0, 0.4, 0.4 + gap, 1, 1.3, 1.9 }; var m = new DMesh3(); int n = x.Length;
            for (int j = 0; j < 5; ++j) for (int i = 0; i < n; ++i) m.AppendVertex(new Vector3d(x[i], 0.37 * j, height * CoreMath.Sin(3 * x[i]) * CoreMath.Cos(2.0 * j)));
            for (int j = 0; j < 4; ++j) for (int i = 0; i + 1 < n; ++i) { int a = j * n + i; m.AppendTriangle(a, a + 1, a + n + 1); m.AppendTriangle(a, a + n + 1, a + n); }
            return m;
        }
        static void SameBits(PolyhedralGeodesicDistance a, PolyhedralGeodesicDistance b)
        {
            Assert.Equal(a.Status, b.Status); Assert.Equal(a.NearestSource, b.NearestSource); Assert.Equal(BitConverter.DoubleToInt64Bits(a.MaxErrorBound), BitConverter.DoubleToInt64Bits(b.MaxErrorBound));
            Assert.Equal(a.Distance.Select(BitConverter.DoubleToInt64Bits), b.Distance.Select(BitConverter.DoubleToInt64Bits));
        }

        [Fact]
        public void RightRun_KeepsItsBitsAndItsPaths()
        {
            DMesh3 m = Grid(1e-10); int asked = 0;
            foreach (int s in m.VertexIndices()) {
                var a = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; if (a.Compute(new[] { s }) != Ok) continue;
                var b = new PolyhedralGeodesicDistance(m); b.Compute(new[] { s });
                Assert.False(b.Proven); Assert.False(b.FirstRunReplaced); Assert.True(b.SecondWork > 0); Assert.True(b.LastCheck.Bounded);
                SameBits(a, b); ++asked;
                int far = m.VertexIndices().OrderByDescending(v => a.Distance[v]).First();
                PolyhedralGeodesicPath p = a.TracePath(far), q = b.TracePath(far);
                Assert.Equal(PolyhedralGeodesicPathStatus.Ok, q.Status); Assert.Equal(p.Points, q.Points);
            }
            Assert.True(asked > 20, $"{asked}");
        }

        [Fact]
        public void CallersThatNeedThePaths_StillCheckAFinishedRun()
        {
            var g = new PolyhedralGeodesicDistance(Grid(1e-10)) { SecondOnlyChecks = true }; Assert.Equal(Ok, g.Compute(new[] { 7 })); Assert.True(g.SecondWork > 0); Assert.False(g.Proven);
        }

        // no triangle here is narrow: the large stated error alone asks for the second attempt. Nothing contradicts the first run (its error is honest), so it does not count as wrong
        [Fact]
        public void LargeStatedError_TakesTheProvenDistances_OnlyWhereTheyExistAndNoPathsAreNeeded()
        {
            DMesh3 m = PolyhedralGeodesicStatedErrorTests.Slit(); Assert.True(LeastHeight(m) > PolyhedralGeodesicDistance.NarrowHeight * m.CachedBounds.MaxDim);
            var first = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; Assert.Equal(Ok, first.Compute(new[] { 0 })); Assert.True(first.LargeBound); Assert.InRange(first.MaxErrorBound, 1.6876, 1.7);
            Assert.InRange(first.Distance[5], 1.568, 1.569);        // (too short by 1.6877)
            var g = new PolyhedralGeodesicDistance(m); Assert.Equal(Ok, g.Compute(new[] { 0 })); Assert.True(g.Proven); Assert.False(g.FirstRunReplaced); Assert.False(g.LargeBound);
            Assert.Equal(PolyhedralGeodesicPathStatus.NotComputed, g.TracePath(5).Status);
            var paths = new PolyhedralGeodesicDistance(m) { SecondOnlyChecks = true }; Assert.Equal(Ok, paths.Compute(new[] { 0 })); SameBits(first, paths); Assert.Equal(0, paths.SecondWork);
            var limit = new PolyhedralGeodesicDistance(m) { SecondWorkMost = 5 }; Assert.Equal(Ok, limit.Compute(new[] { 0 })); SameBits(first, limit); Assert.False(limit.Proven);
        }

        // with a narrow triangle anywhere the run is checked in any case; callers that need the paths keep it although its stated error is large
        [Fact]
        public void LargeStatedError_OfACheckedRun_StaysForCallersThatNeedThePaths()
        {
            DMesh3 m = PolyhedralGeodesicStatedErrorTests.Slit(); int e = -1; foreach (int i in m.BoundaryEdgeIndices()) if (e < 0 || m.GetEdgePoint(i, 0).Distance(m.GetEdgePoint(i, 1)) > m.GetEdgePoint(e, 0).Distance(m.GetEdgePoint(e, 1))) e = i;
            Index2i ab = m.GetOrientedBoundaryEdgeV(e); Vector3d a = m.GetVertex(ab.a), b = m.GetVertex(ab.b); int c = m.AppendVertex(0.5 * (a + b) + 1e-11 * Vector3d.AxisZ); Assert.True(m.AppendTriangle(ab.b, ab.a, c) >= 0);
            Assert.True(LeastHeight(m) < PolyhedralGeodesicDistance.NarrowHeight * m.CachedBounds.MaxDim);
            var first = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; Assert.Equal(Ok, first.Compute(new[] { 0 })); Assert.True(first.LargeBound);
            var paths = new PolyhedralGeodesicDistance(m) { SecondOnlyChecks = true }; Assert.Equal(Ok, paths.Compute(new[] { 0 })); Assert.True(paths.SecondWork > 0); SameBits(first, paths); Assert.False(paths.Proven);
            var g = new PolyhedralGeodesicDistance(m); Assert.Equal(Ok, g.Compute(new[] { 0 })); Assert.True(g.Proven); Assert.False(g.LargeBound);
        }

        [Fact]
        public void MeshWithoutNarrowTriangles_IsNotChecked()
        {
            var g = new PolyhedralGeodesicDistance(Grid(1e-6)); Assert.Equal(Ok, g.Compute(new[] { 0 })); Assert.Equal(0, g.SecondWork); Assert.Null(g.LastCheck);
        }

        // where nothing is proven (work limit, or a candidate that fails the check) a finished run stays
        [Fact]
        public void WithoutAProof_TheFinishedRunStays()
        {
            DMesh3 m = Grid(1e-10); var a = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; Assert.Equal(Ok, a.Compute(new[] { 7 }));
            var limit = new PolyhedralGeodesicDistance(m) { SecondWorkMost = 50 }; limit.Compute(new[] { 7 }); SameBits(a, limit); Assert.False(limit.Proven);
            var broken = new PolyhedralGeodesicDistance(m) { BeforeCheck = c => { for (int i = 0; i < c.D.Length; ++i) c.D[i] += 1e-4 * i; } }; broken.Compute(new[] { 7 }); SameBits(a, broken); Assert.False(broken.Proven);
            // cancelled in the check: the caller asked for no result
            bool now = false; var cancelled = new PolyhedralGeodesicDistance(m) { BeforeCheck = c => { now = true; c.D[0] = double.NaN; } }; cancelled.CancelRequested = () => now;
            Assert.Equal(PolyhedralGeodesicStatus.Cancelled, cancelled.Compute(new[] { 7 })); Assert.All(cancelled.Distance, d => Assert.True(double.IsNaN(d)));
        }

        // errors planted into a finished run before the comparison
        [Fact]
        public void PlantedErrors_TooShortOrLeftOut_AreFound()
        {
            DMesh3 m = Grid(1e-10); var right = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; Assert.Equal(Ok, right.Compute(new[] { 7 })); int v = m.MaxVertexID - 1; double d = right.Distance[v];
            var g = new PolyhedralGeodesicDistance(m);
            foreach (double error in new[] { -1e-2, 1e-2 }) {
                g.BeforeCheck = _ => g.FirstValues[v] += error; Assert.Equal(Ok, g.Compute(new[] { 7 }));
                Assert.True(g.FirstRunReplaced); Assert.True(g.Proven); Assert.InRange(g.Distance[v], d - 1e-9, d + 1e-9);
            }
            g.BeforeCheck = _ => g.Distance[v] = double.NaN; Assert.Equal(Ok, g.Compute(new[] { 7 })); Assert.True(g.FirstRunReplaced); Assert.InRange(g.Distance[v], d - 1e-9, d + 1e-9);
            // the limit lies above the distance by less than the error bounds: leaving the vertex out is no contradiction
            g.MaxDistance = d * (1 + 1e-14); Assert.Equal(Ok, g.Compute(new[] { 7 })); Assert.False(g.FirstRunReplaced); Assert.True(double.IsNaN(g.Distance[v]));
            g.MaxDistance = double.PositiveInfinity; g.BeforeCheck = null; Assert.Equal(Ok, g.Compute(new[] { 7 })); Assert.False(g.FirstRunReplaced); Assert.Equal(d, g.Distance[v]);
        }

        // the bounds are too far apart for an answer (one interval of the candidate raised), but good enough to see that the finished run is wrong: refused. Without the error it stays
        [Fact]
        public void WrongRun_WithoutAProvenAnswer_IsRefused()
        {
            DMesh3 m = Grid(1e-10); int v = m.MaxVertexID - 1; var g = new PolyhedralGeodesicDistance(m); double error = 0;
            g.BeforeCheck = c => { c.D[0] += 1e-4; g.FirstValues[v] += error; };
            Assert.Equal(Ok, g.Compute(new[] { 7 })); Assert.False(g.Proven); Assert.False(g.FirstRunReplaced); Assert.True(g.LastCheck.Bounded); Assert.True(g.Distance[v] > 0);
            error = -1e-2;
            Assert.Equal(PolyhedralGeodesicStatus.DegenerateTriangles, g.Compute(new[] { 7 })); Assert.False(g.Proven); Assert.All(g.Distance, d => Assert.True(double.IsNaN(d))); Assert.True(double.IsNaN(g.MaxErrorBound));
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void Replacement_IsInvariant_AndRepeats(string name)
        {
            Similarity s = Similarity.ByName(name); Case c = cases[1]; DMesh3 m = Mesh(c), q = Invariance.Transformed(m, s);
            var a = new PolyhedralGeodesicDistance(m); a.BeforeCheck = _ => a.FirstValues[c.Vertex] += c.Wrong - c.Right; Assert.Equal(Ok, a.Compute(new[] { c.Source })); Assert.True(a.FirstRunReplaced);
            var b = new PolyhedralGeodesicDistance(q); b.BeforeCheck = _ => b.FirstValues[c.Vertex] += (c.Wrong - c.Right) * s.Scale;
            for (int k = 0; k < 2; ++k) {
                Assert.Equal(Ok, b.Compute(new[] { c.Source }));
                double size = q.CachedBounds.MaxDim, far = Math.Max(Math.Abs(q.CachedBounds.Max.MaxAbs), size);
                if (s.IsExact) { Assert.True(b.Proven); foreach (int v in m.VertexIndices()) Assert.Equal(a.Distance[v] * s.Scale, b.Distance[v]); }
                else Assert.InRange(b.Distance[c.Vertex], c.Right * s.Scale - 1e-9 * size - 1e-14 * far, c.Right * s.Scale + 1e-9 * size + 1e-14 * far);
            }
        }
    }
}
