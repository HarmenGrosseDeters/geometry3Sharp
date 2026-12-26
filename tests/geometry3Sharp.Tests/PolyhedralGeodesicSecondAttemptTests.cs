using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Threading.Tasks;
using g3;
using g3.CoreMathPort;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> the second attempt of PolyhedralGeodesicDistance (#3387): where the first run refuses or stops, distances in about 106 bits with proven bounds </summary>
    public class PolyhedralGeodesicSecondAttemptTests
    {
        const PolyhedralGeodesicStatus Ok = PolyhedralGeodesicStatus.Ok, Refused = PolyhedralGeodesicStatus.DegenerateTriangles, Stopped = PolyhedralGeodesicStatus.WindowLimit;

        // a sheet bent along its columns: it unrolls to the grid xs x ys (flat[]), so the distance is the straight line there
        static DMesh3 Sheet(double[] xs, double[] ys, double bend, out Vector2d[] flat)
        {
            var m = new DMesh3(); flat = new Vector2d[xs.Length * ys.Length];
            var column = new Vector2d[xs.Length];
            for (int i = 1; i < xs.Length; ++i) { double a = bend * i; column[i] = column[i - 1] + (xs[i] - xs[i - 1]) * new Vector2d(CoreMath.Cos(a), CoreMath.Sin(a)); }
            for (int j = 0; j < ys.Length; ++j) for (int i = 0; i < xs.Length; ++i) { flat[j * xs.Length + i] = new Vector2d(xs[i], ys[j]); m.AppendVertex(new Vector3d(column[i].x, ys[j], column[i].y)); }
            for (int j = 0; j + 1 < ys.Length; ++j)
                for (int i = 0; i + 1 < xs.Length; ++i) { int a = j * xs.Length + i, b = a + 1, c = a + xs.Length, d = c + 1; m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, c); }
            return m;
        }

        internal static DMesh3 RandomSheet(int seed, out Vector2d[] flat, double? bend = null)
        {
            var r = new Random(seed);
            double[] Axis(int n, int gaps)
            {
                var x = new double[n]; var narrow = new HashSet<int>(); for (int k = 0; k < gaps; ++k) narrow.Add(r.Next(1, n));
                double w = CoreMath.Exp(2.302585092994046 * (-12 + 5 * r.NextDouble()));
                for (int i = 1; i < n; ++i) x[i] = x[i - 1] + (narrow.Contains(i) ? w * (1 + r.NextDouble()) : 0.3 + r.NextDouble());
                return x;
            }
            double[] xs = Axis(r.Next(3, 8), r.Next(1, 4)), ys = Axis(r.Next(3, 8), r.Next(0, 4));
            return Sheet(xs, ys, bend ?? new[] { 0, 1e-3, 0.4, 1.1 }[r.Next(4)], out flat);
        }

        static void AssertProven(PolyhedralGeodesicDistance g, DMesh3 m, Func<int, double> distance, string what)
        {
            double extent = m.CachedBounds.MaxDim;
            Assert.True(g.Proven, what);
            Assert.True(g.MaxErrorBound >= 0 && g.MaxErrorBound <= PolyhedralGeodesicDistance.ProvenTolerance * extent, $"{what}: bound {g.MaxErrorBound}");
            foreach (int v in m.VertexIndices()) {
                double d = distance(v);     // (known to a few 1e-16)
                Assert.True(g.Distance[v] >= d - 2e-15 * extent && g.Distance[v] - g.MaxErrorBound <= d + 2e-15 * extent, $"{what}, vertex {v}: {g.Distance[v]:R} with bound {g.MaxErrorBound:E2} instead of {d:R}");
            }
        }

        // sheets with gaps of two sizes, flat and bent, of which the first run refuses some sources
        [Theory]
        [InlineData(new[] { 0.0, 0.71, 0.71 + 5e-15, 1.02, 1.37 }, new[] { 0.0, 1, 1 + 1e-11, 1.75, 2.52 }, 0.0)]
        [InlineData(new[] { 0.0, 0.71, 0.71 + 1e-13, 1.02, 1.37 }, new[] { 0.0, 1, 1 + 1e-11, 1.75, 2.52 }, 0.0)]
        [InlineData(new[] { 0.0, 0.71, 0.71 + 1e-14, 1.02, 1.37 }, new[] { 0.0, 1, 1 + 1e-11, 1.75, 2.52 }, 0.7)]
        public void RefusedSheet_IsAnswered_WithAProvenBound(double[] xs, double[] ys, double bend)
        {
            DMesh3 m = Sheet(xs, ys, bend, out Vector2d[] flat); int second = 0;
            foreach (int s in m.VertexIndices()) {
                var first = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
                PolyhedralGeodesicStatus st = first.Compute(new[] { s });
                Assert.False(first.Proven);
                var g = new PolyhedralGeodesicDistance(m);
                Assert.Equal(Ok, g.Compute(new[] { s }));
                if (st == Ok) { Assert.False(g.Proven); Assert.Equal(first.Distance, g.Distance); Assert.InRange(g.MaxErrorBound, 0, first.MaxErrorBound); continue; }       // (the check can show a smaller error, #3626)
                ++second;
                AssertProven(g, m, v => (flat[v] - flat[s]).Length, $"source {s}");
                Assert.All(m.VertexIndices(), v => Assert.Equal(s, g.NearestSource[v]));
                Assert.Equal(0, g.UnreachedVertices);
                PolyhedralGeodesicPathTests.AssertValidPath(m, g, g.TracePath(m.MaxVertexID - 1), new[] { s }, m.CachedBounds.MaxDim);
            }
            Assert.True(second > 0);
        }

        // 3000 sheets with gaps of 1e-12 to 1e-7: a finished first run is right within its bound, whatever the second attempt answers is within its bound, and it answers nearly everything
        [Fact]
        public void RandomSheets_AnsweredOrRefused_NeverWrong()
        {
            int asked = 0, proven = 0; object sync = new object();
            Parallel.For(0, 3000, seed => {
                DMesh3 m = RandomSheet(seed, out Vector2d[] flat); int s = seed % m.VertexCount;
                var first = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; PolyhedralGeodesicStatus st = first.Compute(new[] { s });
                var g = new PolyhedralGeodesicDistance(m); PolyhedralGeodesicStatus st2 = g.Compute(new[] { s });
                if (st == Ok) {
                    foreach (int v in m.VertexIndices()) Assert.True(Math.Abs(first.Distance[v] - (flat[v] - flat[s]).Length) <= first.MaxErrorBound + 1e-13 * m.CachedBounds.MaxDim, $"seed {seed}, vertex {v}");
                    Assert.True(first.MaxErrorBound <= PolyhedralGeodesicDistance.BoundLimit * m.CachedBounds.MaxDim * (1 + 1e-12)); Assert.Equal(first.Distance, g.Distance); Assert.False(g.Proven);
                    return;
                }
                if (st2 == Ok) AssertProven(g, m, v => (flat[v] - flat[s]).Length, $"seed {seed}"); else { Assert.Equal(st, st2); Assert.False(g.Proven); }
                lock (sync) { ++asked; if (st2 == Ok) ++proven; }
            });
            Assert.True(asked >= 40, $"asked {asked}");
            Assert.True(proven >= 0.98 * asked, $"{proven} of {asked}");
        }

        // On a flat sheet the distance is the straight line between two points with double coordinates: its square is known exactly, so the bounds are checked without any tolerance
        [Fact]
        public void ProvenBounds_HoldExactly_OnFlatSheets()
        {
            double scale = 1; for (int i = 0; i < 300; ++i) scale *= 2;        // every number here times 2^300 is a whole number
            BigInteger Big(double x) { double y = x * scale; Assert.Equal(Math.Floor(y), y); return new BigInteger(y); }
            int proven = 0, pairs = 0; object sync = new object();
            Parallel.For(0, 600, seed => {
                DMesh3 m = RandomSheet(seed, out Vector2d[] flat, 0); int s = seed % m.VertexCount;
                var g = Forced(m);
                if (g.Compute(new[] { s }) != Ok) return;
                BigInteger bound = Big(g.MaxErrorBound);
                foreach (int v in m.VertexIndices()) {
                    BigInteger dx = Big(flat[v].x) - Big(flat[s].x), dy = Big(flat[v].y) - Big(flat[s].y), square = dx * dx + dy * dy, high = Big(g.Distance[v]), low = high - bound;
                    Assert.True(high * high >= square, $"seed {seed} vertex {v}: {g.Distance[v]:R} is below the distance");
                    Assert.True(low <= 0 || low * low <= square, $"seed {seed} vertex {v}: {g.Distance[v]:R} minus {g.MaxErrorBound:R} is above the distance");
                }
                lock (sync) { ++proven; pairs += m.VertexCount; }
            });
            Assert.True(proven > 580 && pairs > 10000, $"{proven} runs, {pairs} vertices");
        }

        // a violation far below the lengths in the triangle, but above the rounding, is seen in full: the values of one edge raised by 1e-11, seen from the opposite corner
        [Fact]
        public void TinyViolation_IsSeenInFull()
        {
            var r = new Random(1);
            for (int trial = 0; trial < 300; ++trial) {
                var p = new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(-0.3 + 1.6 * r.NextDouble(), 0.2 + r.NextDouble(), 0) };
                var m = new DMesh3(); foreach (Vector3d q in p) m.AppendVertex(q); m.AppendTriangle(0, 1, 2);
                var frame = new PolyhedralGeodesicFrame(m, p.Select(q => q.x).ToArray(), p.Select(q => q.y).ToArray(), p.Select(q => q.z).ToArray(), new bool[3], new[] { 0 });
                var c = new PolyhedralGeodesicCheck(frame, 1) { Offset = new[] { 0, 1, 2, 3 }, L = new double[3], A = new double[3], B = new double[3], S = new double[3], H = new double[3], D = new double[3], From = new sbyte[3] };
                const double raise = 1e-11;
                var o = new Vector3d(0.1 + 0.8 * r.NextDouble(), -r.NextDouble() - 0.1, 0);     // the values come from a point below the edge 0-1
                for (int e = 0; e < 3; ++e) {
                    Index2i ev = m.GetEdgeV(e); Vector3d u = p[ev.b] - p[ev.a], w = o - p[ev.a];
                    c.L[e] = c.B[e] = u.Length; c.S[e] = w.Dot(u) / u.Length; c.H[e] = Math.Abs(w.x * u.y - w.y * u.x) / u.Length; if (ev.a != 0 && ev.b != 0) c.D[e] = raise;
                }
                if (trial % 2 == 1) {   // that edge's origin moved a little to the side: the violation is largest at the corner 2, and there no line through both origins meets the edge
                    int e = m.FindEdge(1, 2); Index2i ev = m.GetEdgeV(e); Vector3d t = p[2] - o, u = p[ev.b] - p[ev.a];
                    t = new Vector3d(t.y, -t.x, 0).Normalized; if (t.Dot(p[1] - o) < 0) t = -t;
                    Vector3d w = o + 0.5 * raise * t - p[ev.a];
                    c.S[e] = w.Dot(u) / u.Length; c.H[e] = Math.Abs(w.x * u.y - w.y * u.x) / u.Length; c.D[e] = raise;     // (at the corner the distance changes by a square of the move only)
                }
                if (trial % 3 == 0) for (int e = 0; e < 3; ++e) c.L[e] = c.B[e] = 1.5 * c.L[e];             // (any parameter along the edge will do)
                Assert.True(c.Run(new[] { 0 }, long.MaxValue, null) || c.Slack > 1e-3);       // (the source's value is not 0 here; the triangle is what counts)
                Assert.InRange(c.LargestTriangleSlack, raise * (1 - 1e-3), raise * (1 + 1e-2));
            }
        }

        // ------------------------------------------------------------------ candidates that are wrong on purpose

        static readonly (string Name, Action<PolyhedralGeodesicCheck, Random> Change)[] faults = {
            ("raised far away", (c, r) => { for (int i = 0; i < c.D.Length; ++i) if (Middle(c, i) > 1) c.D[i] += 1e-5; }),
            ("lowered far away", (c, r) => { for (int i = 0; i < c.D.Length; ++i) if (Middle(c, i) > 1) c.D[i] -= 1e-5; }),
            ("longer", (c, r) => { for (int i = 0; i < c.D.Length; ++i) { c.D[i] *= 1 + 1e-5; c.S[i] += (c.S[i] - Middle(c, i)) * 1e-5; c.H[i] *= 1 + 1e-5; } }),
            ("one interval raised", (c, r) => c.D[r.Next(c.D.Length)] += 1e-3),
            ("one interval lowered", (c, r) => c.D[r.Next(c.D.Length)] -= 1e-3),
            ("one origin moved", (c, r) => c.S[r.Next(c.D.Length)] += 1e-3),
            ("one origin farther", (c, r) => c.H[r.Next(c.D.Length)] += 1e-3),
            ("raised everywhere", (c, r) => { for (int i = 0; i < c.D.Length; ++i) c.D[i] += 1e-5; }),
            ("zero", (c, r) => { for (int i = 0; i < c.D.Length; ++i) { c.D[i] = c.H[i] = 0; } }),
        };
        static double Middle(PolyhedralGeodesicCheck c, int i) { double x = 0.5 * (c.A[i] + c.B[i]) - c.S[i]; return c.D[i] + Math.Sqrt(x * x + c.H[i] * c.H[i]); }

        [Fact]
        public void WrongCandidates_AreNeverAcceptedWithAWrongDistance()
        {
            int refused = 0, tried = 0; object sync = new object();
            Parallel.For(0, 800, seed => {
                DMesh3 m = RandomSheet(seed, out Vector2d[] flat); int s = seed % m.VertexCount;
                (string name, var change) = faults[seed % faults.Length]; var r = new Random(seed);
                var g = new PolyhedralGeodesicDistance(m) { MaxWindows = 1, WorkFollowsMaxWindows = false, BeforeCheck = c => change(c, r) };
                PolyhedralGeodesicStatus st = g.Compute(new[] { s });
                if (st == Ok) AssertProven(g, m, v => (flat[v] - flat[s]).Length, $"{name}, seed {seed}");
                lock (sync) { ++tried; if (st != Ok) ++refused; }
            });
            Assert.True(refused >= 0.7 * tried, $"{refused} of {tried} refused");    // (a change of one interval can be harmless)
        }

        // The two bounds themselves, also where their gap refuses the answer: they hold for every candidate the check gives bounds for, small faults of all kinds included
        [Fact]
        public void Bounds_HoldForWrongCandidates()
        {
            int tooHigh = 0, bounded = 0; object sync = new object();
            Parallel.For(0, 1200, seed => {
                DMesh3 m = RandomSheet(seed, out Vector2d[] flat); int s = seed % m.VertexCount; double extent = m.CachedBounds.MaxDim, size = Math.Pow(10, -7 + 3 * new Random(seed).NextDouble());
                var r = new Random(seed); int kind = seed % 6; var raise = new double[6]; for (int k = 0; k < 6; ++k) raise[k] = 0.5 + r.NextDouble();
                var g = Forced(m);
                g.BeforeCheck = c => {
                    for (int i = 0; i < c.D.Length; ++i) {
                        double f = Middle(c, i);
                        if (kind == 0) c.D[i] += size;                                                              // everywhere
                        else if (kind == 1) { if (f > 0.5 * raise[0]) c.D[i] += size; }                             // beyond a distance
                        else if (kind == 2) { if (f > 0.2) c.D[i] += size * r.NextDouble(); }                       // each by itself
                        else if (kind == 3) c.D[i] += size * f;                                                     // more and more
                        else if (kind == 4) c.S[i] += size * (r.NextDouble() - 0.5);
                        else c.H[i] += size * r.NextDouble();
                    }
                };
                g.Compute(new[] { s });
                PolyhedralGeodesicCheck k0 = g.LastCheck;
                if (k0 == null || !k0.Bounded) return;
                double unit = Unit(m, k0); bool high = false;
                foreach (int v in m.VertexIndices()) {
                    double d = (flat[v] - flat[s]).Length;
                    Assert.True(k0.Lower[v] * unit <= d + 2e-15 * extent, $"seed {seed} kind {kind} vertex {v}: lower bound {k0.Lower[v] * unit:R}, distance {d:R}");
                    Assert.True(k0.Upper[v] * unit >= d - 2e-15 * extent, $"seed {seed} kind {kind} vertex {v}: upper bound {k0.Upper[v] * unit:R}, distance {d:R}");
                    high |= Value(m, k0, v) * unit > d + 0.1 * size;
                }
                lock (sync) { ++bounded; if (high) ++tooHigh; }
            });
            Assert.True(bounded > 500 && tooHigh > 300, $"{bounded} with bounds, {tooHigh} of them too high somewhere");
        }
        // a length of the mesh / the same length in the unit scale of the check
        static double Unit(DMesh3 m, PolyhedralGeodesicCheck c) => m.GetEdgePoint(0, 0).Distance(m.GetEdgePoint(0, 1)) / c.L[0];
        // the candidate's value at a vertex: the smallest over its edges
        static double Value(DMesh3 m, PolyhedralGeodesicCheck c, int v)
        {
            double f = double.PositiveInfinity;
            foreach (int e in m.VtxEdgesItr(v)) {
                bool a = m.GetEdgeV(e).a == v; int i = a ? c.Offset[e] : c.Offset[e + 1] - 1; double x = (a ? 0 : c.L[e]) - c.S[i];
                f = Math.Min(f, c.D[i] + Math.Sqrt(x * x + c.H[i] * c.H[i]));
            }
            return f;
        }

        // Two sheets that share one vertex only: no triangle compares the values the two sides have there, the spread at the vertex has to. (Compute refuses such a mesh before; the check stands alone)
        [Fact]
        public void SpreadAtAVertex_BetweenTwoFans_CountsInTheLowerBound()
        {
            var m = new DMesh3();
            foreach (Vector3d q in new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0.5, 0.5, 0), new Vector3d(2, 0, 0), new Vector3d(1.5, 0.5, 0) }) m.AppendVertex(q);
            m.AppendTriangle(0, 1, 2); m.AppendTriangle(1, 3, 4);
            double[] Axis(int k) => m.VertexIndices().Select(v => m.GetVertex(v)[k]).ToArray();
            var frame = new PolyhedralGeodesicFrame(m, Axis(0), Axis(1), Axis(2), new[] { true, true, true, true, true }, new[] { 0 });
            foreach (double raise in new[] { 0, 1e-5 }) {
                // one interval per edge: seen from the vertex 0 in the first triangle, from the vertex 1 in the second
                int n = m.MaxEdgeID;
                var c = new PolyhedralGeodesicCheck(frame, 2) { Offset = Enumerable.Range(0, n + 1).ToArray(), L = new double[n], A = new double[n], B = new double[n], S = new double[n], H = new double[n], D = new double[n], From = new sbyte[n] };
                foreach (int e in m.EdgeIndices()) {
                    bool second = m.GetEdgeT(e).a == 1; Vector3d p = m.GetEdgePoint(e, 0), u = m.GetEdgePoint(e, 1) - p, o = m.GetVertex(second ? 1 : 0) - p;
                    c.L[e] = c.B[e] = u.Length; c.S[e] = o.Dot(u) / u.Length; c.H[e] = o.Cross(u).Length / u.Length; c.D[e] = second ? 1 + raise : 0; c.From[e] = 2;
                }
                Assert.True(c.Run(new[] { 0 }, 100000, null)); Assert.True(c.Bounded);
                Assert.Equal(2 + raise, Value(m, c, 3), 12);
                Assert.InRange(c.Lower[3], 2 - 2 * raise - 1e-12, 2);
                Assert.InRange(c.Upper[3], 2, 2 + 1e-12);
            }
        }

        // A flat sheet whose values jump up by the same step again and again on the way outwards, always inside the edges: the vertices agree on every edge, so only the triangles see it, each
        // about one step. The bound has to add them up
        [Fact]
        public void StepsInsideTheEdges_AddUpInTheLowerBound()
        {
            double[] axis = Enumerable.Range(0, 12).Select(i => i + 0.1 * (i % 3)).ToArray(); const double step = 1e-5;
            DMesh3 m = Sheet(axis, axis, 0, out Vector2d[] flat); int nv = m.MaxVertexID, ne = m.MaxEdgeID;
            double[] Axis(int k) => m.VertexIndices().Select(v => m.GetVertex(v)[k]).ToArray();
            var frame = new PolyhedralGeodesicFrame(m, Axis(0), Axis(1), Axis(2), new bool[nv], new[] { 0 });
            int Level(int v) => (int)(flat[v].Length / 2.5);
            var c = new PolyhedralGeodesicCheck(frame, 12) { Offset = Enumerable.Range(0, ne + 1).Select(e => 2 * e).ToArray(), L = new double[ne], A = new double[2 * ne], B = new double[2 * ne], S = new double[2 * ne], H = new double[2 * ne], D = new double[2 * ne], From = new sbyte[2 * ne] };
            foreach (int e in m.EdgeIndices()) {
                Index2i ev = m.GetEdgeV(e); Vector2d p = flat[ev.a], u = flat[ev.b] - p; double l = c.L[e] = u.Length;
                for (int i = 2 * e; i < 2 * e + 2; ++i) { c.S[i] = -p.Dot(u) / l; c.H[i] = Math.Abs(p.x * u.y - p.y * u.x) / l; c.From[i] = 2; }
                c.B[2 * e] = c.A[2 * e + 1] = 0.5 * l; c.B[2 * e + 1] = l; c.D[2 * e] = step * Level(ev.a); c.D[2 * e + 1] = step * Level(ev.b);
            }
            Assert.True(c.Run(new[] { 0 }, long.MaxValue, null));
            int far = nv - 1; Assert.True(Level(far) >= 5);
            Assert.Equal(flat[far].Length + step * Level(far), Value(m, c, far), 12);
            Assert.True(c.LargestTriangleSlack < 2.5 * step, $"{c.LargestTriangleSlack}");
            foreach (int v in m.VertexIndices()) { Assert.True(c.Lower[v] <= flat[v].Length, $"{v}: {c.Lower[v]:R} above {flat[v].Length:R}"); Assert.True(c.Upper[v] >= flat[v].Length - 1e-14); }
            // a hole, or two intervals over the same points, in the middle of an edge: no bounds
            foreach (double move in new[] { 0.1, -0.1 }) { double a = c.A[7]; c.A[7] += move; Assert.False(c.Run(new[] { 0 }, long.MaxValue, null)); Assert.False(c.Bounded); c.A[7] = a; }
        }

        // The review's counterexample to a check that samples the triangles: on three edges one smooth wave that is right at the ends of the edges and at a few points between,
        // and too high at the vertex 3 by 5e-3 of the extent. No narrow triangle
        [Fact]
        public void SmoothWrongWave_BetweenTheSamples_IsRefused()
        {
            var p = new[] { new Vector3d(0, 0, 0), new Vector3d(0.5625, 0.05, 0), new Vector3d(1, 0, 0), new Vector3d(0.36242208105291274, -0.480699819240853, 0),
                            new Vector3d(0.8022201328024829, 0.4887084415658938, 0.008316322984626447), new Vector3d(0.7109155395393304, 0.191760723575348, -0.24803934953445256) };
            var m = new DMesh3(); foreach (Vector3d q in p) m.AppendVertex(q);
            foreach (var t in new[] { (0, 2, 1), (0, 3, 2), (0, 1, 4), (4, 1, 5), (5, 1, 2) }) m.AppendTriangle(t.Item1, t.Item2, t.Item3);
            double d = 0.317174264344082, s = 0.5708523800001712, h = 0.247559539492421;
            var g = Forced(m);
            Assert.Equal(Ok, g.Compute(new[] { 4 })); Assert.True(g.Proven); double right = g.Distance[3];
            Assert.InRange(right, 1.06716, 1.06717);
            g.BeforeCheck = c => {      // (the unit scale of this mesh is 1)
                foreach ((int a, int b) in new[] { (0, 2), (0, 3), (2, 3) }) {
                    int e = m.FindEdge(a, b); Index2i ev = m.GetEdgeV(e); 
                    Vector3d u = (p[ev.b] - p[ev.a]) / (p[ev.b] - p[ev.a]).Length, w = new Vector3d(s, h, 0) - p[ev.a];
                    for (int i = c.Offset[e]; i < c.Offset[e + 1]; ++i) { c.D[i] = d; c.S[i] = w.Dot(u); c.H[i] = Math.Abs(w.x * u.y - w.y * u.x); }
                }
            };
            Assert.Equal(Stopped, g.Compute(new[] { 4 }));
            Assert.False(g.Proven); Assert.True(double.IsNaN(g.MaxErrorBound));
            Assert.True(g.LastCheck.LargestTriangleSlack > 1e-4 || double.IsInfinity(g.LastCheck.Slack), $"{g.LastCheck.LargestTriangleSlack}");
        }

        [Fact]
        public void NotANumber_OrAHole_IsRefused()
        {
            DMesh3 m = Sheet(new[] { 0.0, 1, 2, 3 }, new[] { 0.0, 1, 2 }, 0.3, out _);
            var changes = new Action<PolyhedralGeodesicCheck, int>[] {
                (c, i) => c.S[i] = double.NaN, (c, i) => c.H[i] = double.NaN, (c, i) => c.D[i] = double.NaN, (c, i) => c.D[i] = double.NegativeInfinity, (c, i) => c.H[i] = -1e-3,
                (c, i) => c.B[i] = double.NaN, (c, i) => c.A[i] += 1e-3, (c, i) => c.B[i] -= 1e-3, (c, i) => c.S[i] = 1e300 };
            foreach (var change in changes)
                for (int i = 0; i < 20; i += 3) {
                    var g = Forced(m); int k = i; g.BeforeCheck = c => change(c, k);
                    Assert.Equal(Stopped, g.Compute(new[] { 0 })); Assert.False(g.Proven);
                }
        }

        // The number the check uses for a triangle is never below the largest violation found by sampling, for random functions on its edges, and not far above it
        [Fact]
        public void TriangleSlack_IsNotBelowASampledViolation()
        {
            int positive = 0; double loosest = 0; object sync = new object();
            Parallel.For(0, 1500, seed => {
                var r = new Random(seed); double thin = seed % 3 == 0 ? Math.Pow(10, -12 * r.NextDouble()) : 1;
                var p = new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(-0.5 + 2 * r.NextDouble(), thin * (0.1 + r.NextDouble()), 0) };
                var m = new DMesh3(); foreach (Vector3d q in p) m.AppendVertex(q); m.AppendTriangle(0, 1, 2);
                var frame = new PolyhedralGeodesicFrame(m, p.Select(q => q.x).ToArray(), p.Select(q => q.y).ToArray(), p.Select(q => q.z).ToArray(), new bool[3], new[] { 0 });
                var c = new PolyhedralGeodesicCheck(frame, 1e4) { Offset = new int[4], L = new double[3], A = new double[6], B = new double[6], S = new double[6], H = new double[6], D = new double[6], From = new sbyte[6] };
                for (int e = 0; e < 3; ++e) {
                    Index2i ev = m.GetEdgeV(e); c.L[e] = (p[ev.b] - p[ev.a]).Length; c.Offset[e + 1] = 2 * e + 2;
                    double cut = c.L[e] * r.NextDouble(); c.B[2 * e] = c.A[2 * e + 1] = cut; c.B[2 * e + 1] = c.L[e];
                    for (int i = 2 * e; i < 2 * e + 2; ++i) { c.S[i] = -1 + 3 * r.NextDouble(); c.H[i] = r.Next(4) == 0 ? 0 : Math.Pow(10, -3 * r.NextDouble()); c.D[i] = r.NextDouble() * (seed % 2 == 0 ? 0.01 : 1); }
                }
                c.Run(new[] { 0 }, long.MaxValue, null);
                double worst = 0;
                const int N = 60;
                for (int ei = 0; ei < 3; ++ei) for (int ej = 0; ej < 3; ++ej) {
                    if (ei == ej) continue;
                    for (int i = 2 * ei; i < 2 * ei + 2; ++i) for (int j = 2 * ej; j < 2 * ej + 2; ++j)
                        for (int a = 0; a <= N; ++a) {
                            double x = c.A[i] + (c.B[i] - c.A[i]) * a / N, fx = c.D[i] + Math.Sqrt((x - c.S[i]) * (x - c.S[i]) + c.H[i] * c.H[i]), low = double.PositiveInfinity;
                            Vector3d px = At(m, p, ei, x / c.L[ei]);
                            for (int b = 0; b <= N; ++b) { double y = c.A[j] + (c.B[j] - c.A[j]) * b / N; low = Math.Min(low, c.D[j] + Math.Sqrt((y - c.S[j]) * (y - c.S[j]) + c.H[j] * c.H[j]) + (px - At(m, p, ej, y / c.L[ej])).Length); }
                            worst = Math.Max(worst, fx - low);
                        }
                }
                Assert.True(c.LargestTriangleSlack >= worst - 1e-14, $"seed {seed}: {c.LargestTriangleSlack} below {worst}");
                lock (sync) { if (worst > 0.01) ++positive; loosest = Math.Max(loosest, c.LargestTriangleSlack - worst); }
            });
            Assert.True(positive > 500, $"{positive}");
            Assert.True(loosest < 0.03, $"{loosest}");      // (the samples are 1/60 of an interval apart)
        }

        // the review's case: the largest violation is inside an edge although the origin is less than twice as far from it as the other point
        [Fact]
        public void TriangleSlack_InnerMaximum_OfACloseOrigin()
        {
            var p = new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(-0.38, 1.38, 0) };
            var m = new DMesh3(); foreach (Vector3d q in p) m.AppendVertex(q); m.AppendTriangle(0, 1, 2);
            var frame = new PolyhedralGeodesicFrame(m, p.Select(q => q.x).ToArray(), p.Select(q => q.y).ToArray(), p.Select(q => q.z).ToArray(), new bool[3], new[] { 0 });
            var c = new PolyhedralGeodesicCheck(frame, 1e4) { Offset = new[] { 0, 1, 2, 3 }, L = new double[3], A = new double[3], B = new double[3], S = new[] { -0.47, 1.22, 0.55 }, H = new[] { 0.79, 0.97, 0.07 }, D = new[] { 0.08, 0.09, 0.09 }, From = new sbyte[3] };
            for (int e = 0; e < 3; ++e) { Index2i ev = m.GetEdgeV(e); c.L[e] = c.B[e] = (p[ev.b] - p[ev.a]).Length; }
            c.Run(new[] { 0 }, long.MaxValue, null);
            double worst = 0; const int N = 200;
            for (int ei = 0; ei < 3; ++ei) for (int a = 0; a <= N; ++a) {
                double x = c.L[ei] * a / N, fx = c.D[ei] + Math.Sqrt((x - c.S[ei]) * (x - c.S[ei]) + c.H[ei] * c.H[ei]); Vector3d px = At(m, p, ei, (double)a / N);
                for (int ej = 0; ej < 3; ++ej) if (ej != ei) for (int b = 0; b <= N; ++b) { double y = c.L[ej] * b / N; worst = Math.Max(worst, fx - c.D[ej] - Math.Sqrt((y - c.S[ej]) * (y - c.S[ej]) + c.H[ej] * c.H[ej]) - (px - At(m, p, ej, (double)b / N)).Length); }
            }
            Assert.InRange(c.LargestTriangleSlack, worst - 1e-14, worst + 0.01);
        }

        static Vector3d At(DMesh3 m, Vector3d[] p, int e, double t) { Index2i ev = m.GetEdgeV(e); return p[ev.a] + t * (p[ev.b] - p[ev.a]); }

        // ------------------------------------------------------------------ curved surfaces, several sources, limits

        // the second attempt on a mesh the first run would answer
        static PolyhedralGeodesicDistance Forced(DMesh3 m) => new PolyhedralGeodesicDistance(m) { MaxWindows = 1, WorkFollowsMaxWindows = false };

        static DMesh3 Cube(int n)
        {
            var g = new GridBox3Generator { Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), 0.5 * Vector3d.One), EdgeVertices = n, NoSharedVertices = false };
            return g.Generate().MakeDMesh();
        }

        [Fact]
        public void Cube_OppositeCorner()
        {
            DMesh3 m = Cube(4); int a = m.VertexIndices().First(v => m.GetVertex(v).Length < 1e-12), b = m.VertexIndices().First(v => (m.GetVertex(v) - Vector3d.One).Length < 1e-12);
            var g = Forced(m);
            Assert.Equal(Ok, g.Compute(new[] { a })); Assert.True(g.Proven);
            Assert.True(g.Distance[b] >= Math.Sqrt(5) - 1e-15 && g.Distance[b] - g.MaxErrorBound <= Math.Sqrt(5) + 1e-15, $"{g.Distance[b]:R} {g.MaxErrorBound}");
        }

        // a wavy surface with saddles, against the first run (right to 1e-13 there)
        [Theory]
        [InlineData(1)]
        [InlineData(3)]
        public void WavySurface_AgreesWithTheFirstRun(int sourceCount)
        {
            DMesh3 m = Waves(14); int[] sources = new[] { 17, 101, 180 }.Take(sourceCount).ToArray();
            var a = new PolyhedralGeodesicDistance(m); Assert.Equal(Ok, a.Compute(sources)); Assert.False(a.Proven);
            var b = Forced(m); Assert.Equal(Ok, b.Compute(sources)); Assert.True(b.Proven); Assert.InRange(b.MaxErrorBound, 0, 1e-8);
            foreach (int v in m.VertexIndices()) { Assert.InRange(b.Distance[v] - a.Distance[v], -1e-12, b.MaxErrorBound + 1e-12); Assert.Contains(b.NearestSource[v], sources); }
            foreach (int s in sources) { Assert.Equal(0, b.Distance[s]); Assert.Equal(s, b.NearestSource[s]); }
            Assert.True(m.VertexIndices().Count(v => a.NearestSource[v] == b.NearestSource[v]) >= m.VertexCount - 1);
        }
        // (CoreMath: the same mesh on every platform, the last bits of Math.Sin differ between Linux and Windows)
        static DMesh3 Waves(int n)
        {
            var m = new DMesh3();
            for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) { double x = i / (n - 1.0), y = j / (n - 1.0); m.AppendVertex(new Vector3d(x + 0.01 * CoreMath.Sin(9 * y), y, 0.15 * CoreMath.Sin(6 * x) * CoreMath.Cos(5 * y))); }
            for (int j = 0; j + 1 < n; ++j) for (int i = 0; i + 1 < n; ++i) { int a = j * n + i; m.AppendTriangle(a, a + 1, a + n + 1); m.AppendTriangle(a, a + n + 1, a + n); }
            return m;
        }

        [Fact]
        public void MaxDistance_AndOtherComponents_StayWithoutADistance()
        {
            DMesh3 m = Waves(8); int n = m.MaxVertexID; DMesh3 other = Waves(4); MeshTransforms.Translate(other, new Vector3d(3, 0, 0)); new MeshEditor(m).AppendMesh(other); int lonely = m.AppendVertex(new Vector3d(1, 1, 1));
            var all = Forced(m); Assert.Equal(Ok, all.Compute(new[] { 0 }));
            var cut = Forced(m); cut.MaxDistance = 0.6; Assert.Equal(Ok, cut.Compute(new[] { 0 })); Assert.True(cut.Proven);
            for (int v = 0; v < m.MaxVertexID; ++v) {
                Assert.Equal(v >= n, double.IsNaN(all.Distance[v]));
                if (v < n && all.Distance[v] <= 0.6) { Assert.Equal(all.Distance[v], cut.Distance[v]); Assert.Equal(0, cut.NearestSource[v]); } else { Assert.True(double.IsNaN(cut.Distance[v])); Assert.Equal(-1, cut.NearestSource[v]); }
            }
            Assert.True(double.IsNaN(all.Distance[lonely]));
        }

        [Fact]
        public void WorkLimit_KeepsTheResultOfTheFirstRun_AndCancelEnds()
        {
            DMesh3 m = Waves(14);
            var first = new PolyhedralGeodesicDistance(m) { MaxWindows = 1500, SecondAttempt = false }; Assert.Equal(Stopped, first.Compute(new[] { 0 }));
            Assert.Contains(first.Distance, d => d > 0);
            var full = Forced(m); full.Compute(new[] { 0 }); long needed = full.SecondWork;
            foreach (long most in new[] { 100, needed / 10, needed / 2, needed - 1000 }) {
                var g = new PolyhedralGeodesicDistance(m) { MaxWindows = 1500, SecondWorkMost = most };
                Assert.Equal(Stopped, g.Compute(new[] { 0 })); Assert.False(g.Proven);
                Assert.Equal(first.Distance, g.Distance); Assert.Equal(first.NearestSource, g.NearestSource); Assert.Equal(first.MaxErrorBound, g.MaxErrorBound);
                Assert.InRange(g.SecondWork, 1, most + 100000);
            }
            var c = Forced(m); int polls = 0; c.CancelRequested = () => ++polls > 2;
            Assert.Equal(PolyhedralGeodesicStatus.Cancelled, c.Compute(new[] { 0 }));
            Assert.All(c.Distance, d => Assert.True(double.IsNaN(d))); Assert.False(c.Proven);
            c = Forced(m); bool once = false; c.BeforeCheck = _ => once = true; c.CancelRequested = () => { bool now = once; once = false; return now; };     // (true once only, in the check)
            Assert.Equal(PolyhedralGeodesicStatus.Cancelled, c.Compute(new[] { 0 }));
        }

        // a flat elliptic cylinder: n corners on each rim, one face cut into a fan from one corner, the other into a zigzag, so that all triangles are long and thin
        static DMesh3 ThinTriangleCylinder(int n)
        {
            var m = new DMesh3();
            for (int i = 0; i < 2 * n; ++i) { double a = 2 * Math.PI * (i % n) / n; m.AppendVertex(new Vector3d(CoreMath.Cos(a), 0.05 * CoreMath.Sin(a), i < n ? 0 : 3)); }
            for (int i = 0; i < n; ++i) { int j = (i + 1) % n; m.AppendTriangle(i, j, n + j); m.AppendTriangle(i, n + j, n + i); }
            for (int i = 1; i < n - 1; ++i) m.AppendTriangle(n, n + i, n + i + 1);
            for (int lo = 0, hi = n - 1; hi - lo > 1;) if (((lo + hi) & 1) == (n & 1)) { m.AppendTriangle(lo, hi, hi - 1); --hi; } else { m.AppendTriangle(lo, hi, lo + 1); ++lo; }
            Assert.True(m.IsClosed()); Assert.True(m.CheckValidity(true, FailMode.ReturnOnly)); return m;
        }

        // #2659: a small mesh whose second attempt needs far more than 8000 steps per vertex. The old least limit of one million left it without an answer
        [Fact]
        public void SmallMeshOfThinTriangles_IsAnsweredWithinTheLeastWork()
        {
            DMesh3 m = ThinTriangleCylinder(500); var g = Forced(m);
            Assert.Equal(Ok, g.Compute(new[] { 1 })); Assert.True(g.Proven);
            Assert.InRange(g.SecondWork, 8000L * m.VertexCount + 1, 50000000);
            Assert.InRange(g.MaxErrorBound, 0, 1e-6 * 3.7);
            Assert.All(m.VertexIndices(), v => Assert.InRange(g.Distance[v], m.GetVertex(v).Distance(m.GetVertex(1)) * (1 - 1e-12) - g.MaxErrorBound, 10));
            Assert.InRange(g.Distance[501], 3 * (1 - 1e-6), 3 * (1 + 1e-6));                  // (straight up the wall)
            var old = Forced(m); old.SecondWorkLeast = 1000000; Assert.Equal(Stopped, old.Compute(new[] { 1 })); Assert.False(old.Proven);
        }

        // MaxWindows bounds the second attempt too: 32 steps for each window
        [Fact]
        public void MaxWindows_LimitsTheSecondAttempt()
        {
            var g = new PolyhedralGeodesicDistance(Waves(14)) { MaxWindows = 100 };
            Assert.Equal(Stopped, g.Compute(new[] { 0 }));
            Assert.InRange(g.SecondWork, 3200, 4000);
        }

        // an exact pin of the work counter (a change of what is counted has to be seen, since the limits are in these steps), and other vertex numbers cost about the same
        [Fact]
        public void Work_IsPinned_AndDoesNotDependOnTheNumbering()
        {
            DMesh3 m = Waves(14); var g = Forced(m); Assert.Equal(Ok, g.Compute(new[] { 0 }));
            Assert.Equal(42190, g.SecondWork);
            // (and every bit of the result, on every platform)
            ulong bits = 14695981039346656037UL; foreach (double d in g.Distance.Append(g.MaxErrorBound)) bits = (bits ^ (ulong)BitConverter.DoubleToInt64Bits(d)) * 1099511628211UL;
            Assert.Equal(11073027751086504131UL, bits);
            var r = new Random(3); int[] to = m.VertexIndices().OrderBy(v => r.Next()).ToArray(), at = new int[to.Length]; var q = new DMesh3();
            for (int k = 0; k < to.Length; ++k) { at[to[k]] = k; q.AppendVertex(m.GetVertex(to[k])); }
            foreach (int t in m.TriangleIndices().OrderBy(t => r.Next())) { Index3i tv = m.GetTriangle(t); q.AppendTriangle(at[tv.a], at[tv.b], at[tv.c]); }
            var h = Forced(q); Assert.Equal(Ok, h.Compute(new[] { at[0] }));
            Assert.InRange((double)h.SecondWork / g.SecondWork, 0.9, 1.1);
            foreach (int v in m.VertexIndices()) Assert.InRange(h.Distance[at[v]] - g.Distance[v], -1e-10, 1e-10);
        }

        [Fact]
        public void MeshAboveTheVertexLimit_IsNotTriedAgain()
        {
            DMesh3 m = Waves(8); var g = Forced(m); g.SecondMostVertices = m.VertexCount - 1;
            Assert.Equal(Stopped, g.Compute(new[] { 0 })); Assert.Equal(0, g.SecondWork);
            g.SecondMostVertices = m.VertexCount; Assert.Equal(Ok, g.Compute(new[] { 0 }));
        }

        // the result holds nothing of the first run: eg no values beyond MaxDistance
        [Fact]
        public void ProvenResult_ReplacesThatOfTheFirstRun()
        {
            DMesh3 m = Waves(14);
            var g = new PolyhedralGeodesicDistance(m) { MaxWindows = 300, WorkFollowsMaxWindows = false, SecondAttempt = false };
            Assert.Equal(Stopped, g.Compute(new[] { 0 }));
            var planted = 0; g.SecondAttempt = true; g.MaxDistance = 0.5; g.MaxWindows = 1; g.BeforeCheck = c => { foreach (int v in m.VertexIndices()) if (double.IsNaN(g.Distance[v])) { g.Distance[v] = 0.25; g.NearestSource[v] = 7; ++planted; } };
            Assert.Equal(Ok, g.Compute(new[] { 0 })); Assert.True(g.Proven); Assert.True(planted > 0);
            Assert.Equal(0, g.UnreachedVertices);
            var full = Forced(m); full.Compute(new[] { 0 });
            foreach (int v in m.VertexIndices()) { Assert.Equal(full.Distance[v] <= 0.5 ? full.Distance[v] : double.NaN, g.Distance[v]); Assert.Equal(full.Distance[v] <= 0.5 ? 0 : -1, g.NearestSource[v]); }
        }

        // moved vertices between two runs on one instance: nothing of the first mesh is used, a triangle that lost its area is refused
        [Fact]
        public void MeshChangedBetweenTwoRuns_IsReadAgain()
        {
            DMesh3 m = Sheet(new[] { 0.0, 1, 1 + 1e-13, 2, 3 }, new[] { 0.0, 1, 2 }, 0, out _); var g = Forced(m);
            Assert.Equal(Ok, g.Compute(new[] { 0 })); Assert.True(g.Proven);
            for (int j = 0; j < 3; ++j) { m.SetVertex(5 * j + 4, m.GetVertex(5 * j + 4) + new Vector3d(7, 0, 0)); m.SetVertex(5 * j + 2, m.GetVertex(5 * j + 1)); }
            Assert.Equal(Refused, g.Compute(new[] { 0 })); Assert.False(g.Proven);
            for (int j = 0; j < 3; ++j) m.SetVertex(5 * j + 2, m.GetVertex(5 * j + 1) + new Vector3d(0.5, 0, 0));
            Assert.Equal(Ok, g.Compute(new[] { 0 })); Assert.InRange(g.Distance[4], 10, 10 + 1e-12);
        }

        [Fact]
        public void SourceWithoutEdges_DoesNotPreventAnAnswer()
        {
            DMesh3 m = Sheet(new[] { 0.0, 0.41, 0.41 + 5e-15, 1.46 }, new[] { 0.0, 0.4, 0.89 }, 0, out Vector2d[] flat); int lonely = m.AppendVertex(new Vector3d(0, 0, 1));
            var g = Forced(m); Assert.Equal(Ok, g.Compute(new[] { 0, lonely })); Assert.True(g.Proven);
            Assert.Equal(0, g.Distance[lonely]); Assert.Equal(lonely, g.NearestSource[lonely]);
            foreach (int v in m.VertexIndices()) if (v != lonely) Assert.InRange(g.Distance[v], flat[v].Length - 1e-15, flat[v].Length + 1e-12);
        }

        // at the ends of the range: Distance is not below the distance and Distance - MaxErrorBound not above it, in exact whole multiples of 2^-1074, where the result is subnormal too
        [Theory]
        [InlineData(-46, false)]
        [InlineData(-30, true)]
        public void SmallestScales_KeepTheBounds(int gap, bool forced)
        {
            double[] xs = { 0, 0.71, 0.71 + ExactPoint3.ScaleB(1, gap), 1.02, 1.37 }; int proven = 0, subnormal = 0;
            foreach (int second in forced ? new[] { gap - 1 } : new[] { -37, -36, -33, -30, -27, -24 })     // (the first run refuses a few sources at each)
            foreach (int e in new[] { -1000, -1015, -1025, -1028, -1030, -1040 }) {
                if (!forced && e < -1028) continue;         // (the narrow columns coincide)
                double[] ys = { 0, 1, 1 + ExactPoint3.ScaleB(1, second), 1.75, 2.52 }; DMesh3 m = Sheet(xs.Select(x => ExactPoint3.ScaleB(x, e)).ToArray(), ys.Select(y => ExactPoint3.ScaleB(y, e)).ToArray(), 0, out _);
                foreach (int s in m.VertexIndices()) {
                    var g = forced ? Forced(m) : new PolyhedralGeodesicDistance(m) { AbsorbCopies = false }; g.Compute(new[] { s });      // (with the absorption of #3346 the first run refuses fewer)
                    if (!g.Proven) continue;
                    ++proven; BigInteger bound = Steps(g.MaxErrorBound);
                    foreach (int v in m.VertexIndices()) {
                        Vector3d p = m.GetVertex(s), q = m.GetVertex(v); BigInteger dx = Steps(p.x) - Steps(q.x), dy = Steps(p.y) - Steps(q.y), square = dx * dx + dy * dy, high = Steps(g.Distance[v]), low = high - bound;
                        Assert.True(high * high >= square, $"2^{e} source {s} vertex {v}: {g.Distance[v]:R} is below the distance");
                        Assert.True(low <= 0 || low * low <= square, $"2^{e} source {s} vertex {v}: {g.Distance[v]:R} minus {g.MaxErrorBound:R} is above the distance");
                        if (g.Distance[v] > 0 && g.Distance[v] < 2.2250738585072014E-308) ++subnormal;
                    }
                }
            }
            Assert.True(proven > 30 && subnormal > 100, $"{proven} {subnormal}");
        }

        // the squared distance is k^2 - 1 in steps of 2^-1074: rounding it up moves it by nearly a whole step, which MaxErrorBound has to cover (the review's case)
        [Theory]
        [InlineData(10000)]
        [InlineData(100000)]
        public void SmallestScales_DistanceJustBelowAWholeStep(long n)
        {
            long x = 2 * n * n, y = 2 * n; double at(long c) => ExactPoint3.ScaleB(c, -1074);
            DMesh3 m = Sheet(new[] { 0, at(x / 2), at(x) }, new[] { 0, at(y) }, 0, out _); var g = Forced(m);
            Assert.Equal(Ok, g.Compute(new[] { 0 })); Assert.True(g.Proven);
            BigInteger square = new BigInteger(x) * x + new BigInteger(y) * y, high = Steps(g.Distance[5]), low = high - Steps(g.MaxErrorBound);
            Assert.True(high * high >= square); Assert.True(low * low <= square, $"{g.Distance[5]:R} minus {g.MaxErrorBound:R} is above the distance");
        }
        static BigInteger Steps(double x) { long b = BitConverter.DoubleToInt64Bits(Math.Abs(x)); int e = (int)(b >> 52); BigInteger f = b & 0xFFFFFFFFFFFFFL; if (e == 0) e = 1; else f += 1L << 52; return (x < 0 ? -f : f) << (e - 1); }

        // the mesh fits into the range of double, the distance along it does not
        [Fact]
        public void DistanceBeyondTheLargestDouble_IsNotProven()
        {
            var m = new DMesh3(); double s = ExactPoint3.ScaleB(1, 1021);
            for (int i = 0; i < 9; ++i) for (int j = 0; j < 2; ++j) m.AppendVertex(new Vector3d(i % 2 * 1.5 * s, j * s, i * 0.1 * s));
            for (int i = 0; i < 8; ++i) { int a = 2 * i; m.AppendTriangle(a, a + 2, a + 3); m.AppendTriangle(a, a + 3, a + 1); }
            var g = Forced(m); g.Compute(new[] { 0 });
            Assert.False(g.Proven); Assert.All(g.Distance, d => Assert.False(double.IsInfinity(d)));
        }

        // a triangle without area is refused before any run, as without the second attempt
        [Fact]
        public void TriangleWithoutArea_StaysRefused()
        {
            var g = new PolyhedralGeodesicDistance(Sheet(new[] { 0.0, 1, 1, 2 }, new[] { 0.0, 1 }, 0, out _));
            Assert.Equal(Refused, g.Compute(new[] { 0 })); Assert.False(g.Proven);
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void SecondAttempt_IsInvariant_AndReuseGivesTheSameBits(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = Sheet(new[] { 0.0, 0.71, 0.71 + 5e-15, 1.02, 1.37 }, new[] { 0.0, 1, 1 + 1e-11, 1.75, 2.52 }, 0, out Vector2d[] flat); int from = s.IsExact ? 10 : 0;      // (10: refused by the first run)
            if (!s.IsExact) m = Waves(9);        // (a translation or rotation moves the narrow rows by more than their width)
            PolyhedralGeodesicDistance New(DMesh3 q) => s.IsExact ? new PolyhedralGeodesicDistance(q) : Forced(q);
            var a = New(m); Assert.Equal(Ok, a.Compute(new[] { from })); Assert.True(a.Proven);
            double[] first = (double[])a.Distance.Clone(); int[] near = (int[])a.NearestSource.Clone(); double bound = a.MaxErrorBound; long work = a.SecondWork;
            Assert.Equal(Ok, a.Compute(new[] { 3 })); Assert.NotEqual(first, a.Distance);
            Assert.Equal(Ok, a.Compute(new[] { from }));
            Assert.Equal(first, a.Distance); Assert.Equal(near, a.NearestSource); Assert.Equal(bound, a.MaxErrorBound);
            DMesh3 mb = Invariance.Transformed(m, s);
            var b = New(mb); Assert.Equal(Ok, b.Compute(new[] { from })); Assert.True(b.Proven);
            double size = mb.CachedBounds.MaxDim, far = Math.Max(Math.Abs(mb.CachedBounds.Max.MaxAbs), size);
            foreach (int v in m.VertexIndices())
                if (s.IsExact) Assert.Equal(first[v] * s.Scale, b.Distance[v]);
                else Assert.True(Math.Abs(first[v] * s.Scale - b.Distance[v]) <= 1e-9 * size + 1e-14 * far, $"{v}: {first[v] * s.Scale} {b.Distance[v]}");
            if (s.IsExact) { Assert.Equal(bound * s.Scale, b.MaxErrorBound); Assert.Equal(work, b.SecondWork); }
        }

        // a proven run after an Ok one and the other way round, on one instance
        [Fact]
        public void Reuse_AfterAFirstRunThatIsOk()
        {
            DMesh3 m = Sheet(new[] { 0.0, 0.71, 0.71 + 5e-15, 1.02, 1.37 }, new[] { 0.0, 1, 1 + 1e-11, 1.75, 2.52 }, 0, out _);
            var g = new PolyhedralGeodesicDistance(m); var by = new Dictionary<int, (bool, double[])>();
            foreach (int s in m.VertexIndices()) { Assert.Equal(Ok, new PolyhedralGeodesicDistance(m).Compute(new[] { s })); var one = new PolyhedralGeodesicDistance(m); one.Compute(new[] { s }); by[s] = (one.Proven, one.Distance); }
            Assert.Contains(by.Values, t => t.Item1); Assert.Contains(by.Values, t => !t.Item1);
            foreach (int s in m.VertexIndices().Concat(m.VertexIndices().Reverse())) { g.Compute(new[] { s }); Assert.Equal(by[s].Item1, g.Proven); Assert.Equal(by[s].Item2, g.Distance); }
        }

        // the 106-bit numbers against exact integers
        [Fact]
        public void TwoDouble_HasAbout100Bits()
        {
            var r = new Random(5);
            for (int k = 0; k < 2000; ++k) {
                TwoDouble a = new TwoDouble(r.NextDouble() + 0.5, (r.NextDouble() - 0.5) * 1e-17), b = new TwoDouble(r.NextDouble() + 0.5, (r.NextDouble() - 0.5) * 1e-17);
                TwoDouble q = a / b, root = TwoDouble.Sqrt(a), zero = q * b - a, zero2 = root * root - a, zero3 = (a + b) - a - b, zero4 = (a - b) * (a + b) - (a * a - b * b);
                foreach (TwoDouble z in new[] { zero, zero2, zero3, zero4 }) Assert.True(Math.Abs(z.Hi) < 1e-30, $"{k}: {z.Hi}");
            }
            Assert.Equal(0, TwoDouble.Sqrt(0.0).Hi);
        }
    }
}
