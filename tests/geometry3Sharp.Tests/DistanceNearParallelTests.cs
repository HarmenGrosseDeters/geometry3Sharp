using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// R38 / R39 of docs/ROBUSTNESS_SWEEP.md: the distance of two lines, rays or segments that cross (or diverge) at an
    /// angle below about 1e-4 (DistSegment2Segment2, DistLine2Line2, DistRay3Segment3, DistLine3Ray3, DistRay3Ray3 took
    /// the parallel branch), and DistPoint3Cylinder3 of a point on the midplane (z = 0). Checks: the expected values,
    /// an independent oracle (nested convex minimisation with point-to-object distances) on random nearly parallel
    /// configurations, invariance over Similarity.All() / All2D() (2^k scales bit for bit), reuse, and bit identity of
    /// ordinary (well-conditioned and exactly parallel) input with the results of master before the change.
    /// </summary>
    public class DistanceNearParallelTests
    {
        static Vector3d P(double x, double y, double z) => new Vector3d(x, y, z);

        // ---- the fixtures: distance (input units) and the closest points mapped back, in the frame s -----------------

        delegate (double dist, Vector3d[] points) Query(Similarity s);

        static Vector3d V(Similarity s, Vector3d p) => s.Apply(p);
        static Vector3d D(Similarity s, Vector3d d) => s.ApplyDirection(d.Normalized);
        static Vector2d V2(Similarity s, double x, double y) => s.Apply2d(new Vector2d(x, y));
        static Vector2d D2(Similarity s, double x, double y) { Vector3d r = s.ApplyDirection(new Vector3d(x, y, 0).Normalized); return new Vector2d(r.x, r.y); }
        static Vector3d B(Similarity s, Vector2d p) => s.Inverse(new Vector3d(p.x, p.y, s.Translation.z));

        // name, query, expected distance (input units)
        static IEnumerable<(string name, Query q, double expected, bool planar)> Cases()
        {
            // crossing at x = 3333, 1.5e-5 rad (the sweep's cases)
            yield return ("Segment2Segment2 crossing", s => {
                var r = new DistSegment2Segment2(new Segment2d(V2(s, 0, 0), V2(s, 2e4, 0)), new Segment2d(V2(s, -1e4, -0.5), V2(s, 1e4, 0.25))).Compute();
                return (Math.Sqrt(r.DistanceSquared) / s.Scale, new[] { B(s, r.Segment1Closest), B(s, r.Segment2Closest) });
            }, 0, true);
            yield return ("Line2Line2 crossing", s => {
                var r = new DistLine2Line2(new Line2d(V2(s, 0, 0), D2(s, 1, 0)), new Line2d(V2(s, -1e4, -0.1), D2(s, 1, 1e-5))).Compute();
                return (Math.Sqrt(r.DistanceSquared) / s.Scale, new[] { B(s, r.Line1Closest), B(s, r.Line2Closest) });
            }, 0, true);
            yield return ("Ray3Segment3 crossing", s => {
                var r = new DistRay3Segment3(new Ray3d(V(s, P(0, 0, 0)), D(s, P(1, 0, 0))), new Segment3d(V(s, P(0, -0.5, 0)), V(s, P(1e5, 0.5, 0)))).Compute();
                return (Math.Sqrt(r.DistanceSquared) / s.Scale, new[] { s.Inverse(r.RayClosest), s.Inverse(r.SegmentClosest) });
            }, 0, false);
            yield return ("Ray3Segment3 skew", s => {
                // the same, the segment 0.25 above the ray: the distance is 0.25 everywhere
                var r = new DistRay3Segment3(new Ray3d(V(s, P(0, 0, 0)), D(s, P(1, 0, 0))), new Segment3d(V(s, P(0, -0.5, 0.25)), V(s, P(1e5, 0.5, 0.25)))).Compute();
                return (Math.Sqrt(r.DistanceSquared) / s.Scale, new[] { s.Inverse(r.RayClosest), s.Inverse(r.SegmentClosest) });
            }, 0.25, false);
            yield return ("Ray3Ray3 diverging", s => {
                var r = new DistRay3Ray3(new Ray3d(V(s, P(0, 0, 0)), D(s, P(1, 0, 0))), new Ray3d(V(s, P(0, 1, 0)), D(s, P(1, 1e-5, 0)))).Compute();
                return (Math.Sqrt(r.DistanceSquared) / s.Scale, new[] { s.Inverse(r.Ray1Closest), s.Inverse(r.Ray2Closest) });
            }, 1, false);
            yield return ("Ray3Ray3 crossing", s => {
                var r = new DistRay3Ray3(new Ray3d(V(s, P(-1, 0, 0)), D(s, P(1, 0, 0))), new Ray3d(V(s, P(-1e4, -0.1, 0)), D(s, P(1, 1e-5, 0)))).Compute();
                return (Math.Sqrt(r.DistanceSquared) / s.Scale, new[] { s.Inverse(r.Ray1Closest), s.Inverse(r.Ray2Closest) });
            }, 0, false);
            // crossing far outside the parameter ranges (nearest approach at the endpoints): one per class
            yield return ("Segment2Segment2 clamped", s => {
                var r = new DistSegment2Segment2(new Segment2d(V2(s, 0, 0), V2(s, 10, 0)), new Segment2d(V2(s, 0, 1), V2(s, 10, 1 + 1e-4))).Compute();
                return (Math.Sqrt(r.DistanceSquared) / s.Scale, new[] { B(s, r.Segment1Closest), B(s, r.Segment2Closest) });
            }, 1, true);
            yield return ("Ray3Segment3 clamped", s => {
                var r = new DistRay3Segment3(new Ray3d(V(s, P(0, 0, 0)), D(s, P(1, 0, 0))), new Segment3d(V(s, P(0, 1, 0)), V(s, P(1e3, 1 + 1e-2, 0)))).Compute();
                return (Math.Sqrt(r.DistanceSquared) / s.Scale, new[] { s.Inverse(r.RayClosest), s.Inverse(r.SegmentClosest) });
            }, 1, false);
            yield return ("Line3Ray3 clamped", s => {
                var r = new DistLine3Ray3(new Ray3d(V(s, P(0, 1, 0)), D(s, P(1, 1e-5, 0))), new Line3d(V(s, P(0, 0, 0)), D(s, P(1, 0, 0)))).Compute();
                return (Math.Sqrt(r.DistanceSquared) / s.Scale, new[] { s.Inverse(r.LineClosest), s.Inverse(r.RayClosest) });
            }, 1, false);
            yield return ("Line3Ray3 crossing", s => {
                var r = new DistLine3Ray3(new Ray3d(V(s, P(-1e4, -0.5, 0)), D(s, P(1, 0.5e-4, 0))), new Line3d(V(s, P(0, 0, 0)), D(s, P(1, 0, 0)))).Compute();
                return (Math.Sqrt(r.DistanceSquared) / s.Scale, new[] { s.Inverse(r.LineClosest), s.Inverse(r.RayClosest) });
            }, 0, false);
        }

        static double Tolerance(Similarity s, double size) => 1e-9 * size + 64 * s.Resolution(size);

        public static IEnumerable<object[]> Names() => Similarity.All().SelectMany(s => Cases().Where(c => !c.planar).Select(c => new object[] { c.name, s.Name }));

        [Theory]
        [MemberData(nameof(Names))]
        public void NearlyParallel_ExpectedDistance_AllSimilarities(string query, string frame)
        {
            Similarity s = Similarity.ByName(frame);
            var c = Cases().First(x => x.name == query);
            var reference = c.q(Similarity.Identity);
            var result = c.q(s);
            Assert.True(Math.Abs(reference.dist - c.expected) <= 1e-9, $"{query}: identity frame {reference.dist}, expected {c.expected}");
            if (s.IsExact) {
                Assert.Equal(reference.dist, result.dist);
                Assert.Equal(reference.points, result.points);
            } else {
                Assert.True(Math.Abs(result.dist - c.expected) <= Tolerance(s, 1e5), $"{query} {s.Name}: {result.dist} (expected {c.expected})");
            }
        }

        public static IEnumerable<object[]> Names2D() => Similarity.All2D().SelectMany(s => Cases().Where(c => c.planar).Select(c => new object[] { c.name, s.Name }));

        [Theory]
        [MemberData(nameof(Names2D))]
        public void NearlyParallel2D_ExpectedDistance_AllPlanarSimilarities(string query, string frame)
        {
            Similarity s = Similarity.ByName(frame);
            var c = Cases().First(x => x.name == query);
            var reference = c.q(Similarity.Identity);
            var result = c.q(s);
            Assert.True(Math.Abs(reference.dist - c.expected) <= 1e-9, $"{query}: identity frame {reference.dist}, expected {c.expected}");
            if (s.IsExact) {
                Assert.Equal(reference.dist, result.dist);
                Assert.Equal(reference.points, result.points);
            } else {
                Assert.True(Math.Abs(result.dist - c.expected) <= Tolerance(s, 1e5), $"{query} {s.Name}: {result.dist}");
            }
        }

        // ---- an independent oracle on random nearly parallel configurations --------------------------------------------

        struct Obj
        {
            public Vector3d C, Dir; public double Lo, Hi;
            public Vector3d At(double t) => C + t * Dir;
        }

        static double PointDist(Vector3d p, Obj o)
        {
            double t = Math.Min(o.Hi, Math.Max(o.Lo, o.Dir.Dot(p - o.C)));
            return p.Distance(o.At(t));
        }

        // min over s of PointDist(a(s), b): convex in s, nested minimisation by ternary search
        static double Oracle(Obj a, Obj b)
        {
            double lo = Math.Max(a.Lo, -1e8), hi = Math.Min(a.Hi, 1e8);
            for (int i = 0; i < 300; ++i) {
                double m1 = lo + (hi - lo) / 3, m2 = hi - (hi - lo) / 3;
                if (PointDist(a.At(m1), b) <= PointDist(a.At(m2), b)) hi = m2; else lo = m1;
            }
            return PointDist(a.At(0.5 * (lo + hi)), b);
        }

        // kind: 0 segment, 1 ray, 2 line
        static Obj MakeObj(int kind, Vector3d c, Vector3d d, double ext)
        {
            if (kind == 0) return new Obj { C = c, Dir = d, Lo = -ext, Hi = ext };
            if (kind == 1) return new Obj { C = c, Dir = d, Lo = 0, Hi = double.PositiveInfinity };
            return new Obj { C = c, Dir = d, Lo = double.NegativeInfinity, Hi = double.PositiveInfinity };
        }

        static Vector3d RandomUnit(Random rng)
        {
            while (true) {
                var v = P(rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1);
                if (v.LengthSquared > 0.01 && v.LengthSquared < 1) return v.Normalized;
            }
        }

        static IEnumerable<(string name, int kindA, int kindB, bool planar)> Pairs()
        {
            yield return ("Ray3Segment3", 1, 0, false);
            yield return ("Ray3Ray3", 1, 1, false);
            yield return ("Line3Ray3", 2, 1, false);
            yield return ("Segment2Segment2", 0, 0, true);
            yield return ("Line2Line2", 2, 2, true);
        }

        public static IEnumerable<object[]> PairNames() => Pairs().Select(p => new object[] { p.name });

        [Theory]
        [MemberData(nameof(PairNames))]
        public void NearlyParallel_RandomConfigurations_MatchOracle(string pair)
        {
            var p = Pairs().First(x => x.name == pair);
            var rng = new Random(38);
            int nearParallel = 0;
            for (int i = 0; i < 400; ++i) {
                Vector3d d0 = RandomUnit(rng);
                if (p.planar) d0 = P(d0.x, d0.y, 0).Normalized;
                // d1: d0 turned by an angle 10^-U(4.2 .. 7.8) about an axis perpendicular to it (the plane normal in 2D)
                Vector3d axis = p.planar ? P(0, 0, 1) : d0.Cross(RandomUnit(rng)).Normalized;
                double ang = Math.Pow(10, -(4.2 + 3.6 * rng.NextDouble())) * (rng.Next(2) == 0 ? 1 : -1);
                Vector3d d1 = (Math.Cos(ang) * d0 + Math.Sin(ang) * axis.Cross(d0)).Normalized;
                // the lateral offset keeps the nearest approach of the infinite lines within about 4e6 of the origins (the oracle's range)
                double lateral = Math.Min(10, Math.Abs(ang) * 3e6);
                double e0 = Math.Pow(10, rng.NextDouble() * 4), e1 = Math.Pow(10, rng.NextDouble() * 4);
                Vector3d c0 = 1e3 * P(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, p.planar ? 0 : rng.NextDouble() - 0.5);
                // c1 near the first object (so a crossing within the extents is common), and 30 % far away
                Vector3d c1 = c0 + (rng.NextDouble() < 0.7 ? 1 : 100) * e0 * (rng.NextDouble() * 2 - 1) * d0 + lateral * (p.planar ? P(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, 0) : P(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5));
                Obj a = MakeObj(p.kindA, c0, d0, e0), b = MakeObj(p.kindB, c1, d1, e1);
                double expected = Oracle(a, b), expected2 = Oracle(b, a);
                double got = Distance(pair, a, b);
                double tol = 1e-7 * (1 + expected) + 1e-8 * Math.Max(e0, e1) * Math.Abs(ang);
                Assert.True(Math.Abs(expected - expected2) <= tol, $"oracle disagrees with itself: {expected} {expected2}");
                Assert.True(Math.Abs(got - expected) <= tol, $"{pair} #{i}: {got}, oracle {expected}, angle {ang}");
                if (Math.Abs(ang) < 1e-4) ++nearParallel;
            }
            Assert.True(nearParallel > 300);
        }

        static double Distance(string pair, Obj a, Obj b) => Detail(pair, a, b).dist;

        // distance, closest points and parameters (of a and b)
        static (double dist, Vector3d p0, Vector3d p1, double s0, double s1) Detail(string pair, Obj a, Obj b)
        {
            Vector2d p2(Vector3d v) => new Vector2d(v.x, v.y);
            Vector3d q3(Vector2d v) => new Vector3d(v.x, v.y, 0);
            switch (pair) {
                case "Ray3Segment3": { var q = new DistRay3Segment3(new Ray3d(a.C, a.Dir), new Segment3d(b.C, b.Dir, b.Hi)).Compute(); return (Math.Sqrt(q.DistanceSquared), q.RayClosest, q.SegmentClosest, q.RayParameter, q.SegmentParameter); }
                case "Ray3Ray3": { var q = new DistRay3Ray3(new Ray3d(a.C, a.Dir), new Ray3d(b.C, b.Dir)).Compute(); return (Math.Sqrt(q.DistanceSquared), q.Ray1Closest, q.Ray2Closest, q.Ray1Parameter, q.Ray2Parameter); }
                case "Line3Ray3": { var q = new DistLine3Ray3(new Ray3d(b.C, b.Dir), new Line3d(a.C, a.Dir)).Compute(); return (Math.Sqrt(q.DistanceSquared), q.LineClosest, q.RayClosest, q.LineParameter, q.RayParameter); }
                case "Segment2Segment2": { var q = new DistSegment2Segment2(new Segment2d(p2(a.C), p2(a.Dir), a.Hi), new Segment2d(p2(b.C), p2(b.Dir), b.Hi)).Compute(); return (Math.Sqrt(q.DistanceSquared), q3(q.Segment1Closest), q3(q.Segment2Closest), q.Segment1Parameter, q.Segment2Parameter); }
                default: { var q = new DistLine2Line2(new Line2d(p2(a.C), p2(a.Dir)), new Line2d(p2(b.C), p2(b.Dir))).Compute(); return (Math.Sqrt(q.DistanceSquared), q3(q.Line1Closest), q3(q.Line2Closest), q.Line1Parameter, q.Line2Parameter); }
            }
        }

        // ---- parameters in range, closest points consistent with the distance, near misses ------------------------------

        static void AssertConsistent(string pair, Obj a, Obj b, string what)
        {
            var d = Detail(pair, a, b);
            Assert.True(d.s0 >= a.Lo && d.s0 <= a.Hi, $"{what}: parameter {d.s0} of the first object outside [{a.Lo}, {a.Hi}]");
            Assert.True(d.s1 >= b.Lo && d.s1 <= b.Hi, $"{what}: parameter {d.s1} of the second object outside [{b.Lo}, {b.Hi}]");
            double sin = a.Dir.Cross(b.Dir).Length, w = (b.C - a.C).Length;
            // the crossing parameters are good to about eps |w| / sin, the points to the same (docs of NearParallelDistance)
            double bound = 16 * 2.3e-16 * (w + 1) / Math.Max(sin, 1e-12) + 1e-9 * (1 + d.dist);
            double between = d.p0.Distance(d.p1);
            Assert.True(Math.Abs(between - d.dist) <= bound, $"{what}: closest points {between} apart, distance {d.dist} (bound {bound})");
        }

        [Theory]
        [MemberData(nameof(PairNames))]
        public void NearlyParallel_RandomConfigurations_ParametersInRange_ClosestPointsMatchDistance(string pair)
        {
            var p = Pairs().First(x => x.name == pair);
            var rng = new Random(65);
            for (int i = 0; i < 300; ++i) {
                Vector3d d0 = p.planar ? P(1, 0, 0) : RandomUnit(rng);
                Vector3d axis = p.planar ? P(0, 0, 1) : d0.Cross(RandomUnit(rng)).Normalized;
                double ang = Math.Pow(10, -(4.2 + 3.6 * rng.NextDouble())) * (rng.Next(2) == 0 ? 1 : -1);
                Vector3d d1 = (Math.Cos(ang) * d0 + Math.Sin(ang) * axis.Cross(d0)).Normalized;
                double e0 = Math.Pow(10, rng.NextDouble() * 4), e1 = Math.Pow(10, rng.NextDouble() * 4);
                Vector3d c0 = 1e3 * P(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, p.planar ? 0 : rng.NextDouble() - 0.5);
                // c1 on the first object's range (a crossing inside both ranges is common)
                double along = (rng.NextDouble() * 2 - 1) * e0;
                Vector3d c1 = c0 + along * d0 + Math.Min(10, Math.Abs(ang) * 3e6) * (p.planar ? P(0, rng.NextDouble() - 0.5, 0) : P(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5));
                AssertConsistent(pair, MakeObj(p.kindA, c0, d0, e0), MakeObj(p.kindB, c1, d1, e1), $"{pair} #{i} angle {ang}");
            }
        }

        [Theory]
        [MemberData(nameof(PairNames))]
        public void NearlyParallel_CrossingJustOutsideAnEnd_StaysInRange_AndMatchesOracle(string pair)
        {
            var p = Pairs().First(x => x.name == pair);
            foreach (double miss in new[] { 0.005, 0.0001 }) {
                foreach (double ang in new[] { 3e-5, -3e-5, 4e-7 }) {
                    Vector3d d0 = P(1, 0, 0), d1 = P(Math.Cos(ang), Math.Sin(ang), 0);
                    // (1) the crossing is just beyond the first object's end (a segment's +Extent, a ray's origin), inside the second
                    if (p.kindA != 2) {
                        double x = p.kindA == 0 ? 10 + miss : -miss;
                        Obj a = MakeObj(p.kindA, P(0, 0, 0), d0, 10), b = MakeObj(p.kindB, P(x, 0, 0) - 2 * d1, d1, 10);
                        Check(pair, a, b, $"first end, miss {miss}, angle {ang}");
                    }
                    // (2) just before the second object's origin / beyond its end, inside the first
                    if (p.kindB != 2) {
                        double t = p.kindB == 0 ? 10 + miss : -miss;
                        Obj a = MakeObj(p.kindA, P(0, 0, 0), d0, 10), b = MakeObj(p.kindB, P(3, 0, 0) - t * d1, d1, 10);
                        Check(pair, a, b, $"second end, miss {miss}, angle {ang}");
                    }
                }
            }
        }

        static void Check(string pair, Obj a, Obj b, string what)
        {
            AssertConsistent(pair, a, b, what);
            double expected = Oracle(a, b);
            double got = Distance(pair, a, b);
            Assert.True(Math.Abs(got - expected) <= 1e-9 * (1 + expected) + 1e-12, $"{pair} {what}: {got}, oracle {expected}");
        }

        [Fact]
        public void Line2Line2_UtmLinesCrossingAt2e8Rad_ClosestPointsCoincide()
        {
            // the review's input: lines at UTM coordinates (not normalised directions), 1.9e-8 rad, crossing 5e4 from the origins
            var l1 = new Line2d(new Vector2d(500000.0, 5700000.0), new Vector2d(-0.3614604622817507, -0.9323874378213507));
            var l2 = new Line2d(new Vector2d(552528.0946016135, 5835496.240462583), new Vector2d(-0.3614604804308413, -0.932387430785457));
            var q = new DistLine2Line2(l1, l2).Compute();
            Assert.Equal(0.0, q.DistanceSquared);
            double gap = q.Line1Closest.Distance(q.Line2Closest);
            Assert.True(gap <= 2e-5, $"closest points {gap} apart");
        }

        // ---- non-finite input keeps the old branch ----------------------------------------------------------------------

        [Fact]
        public void NonFiniteOrOverflowingInput_KeepsTheOldBranchResult()
        {
            // nearly parallel directions with an origin offset that overflows every candidate distance: the old parallel
            // branch decides (here: c - b0^2 = infinity - infinity = NaN); not +Infinity from the new candidates
            foreach (double off in new[] { 1e300, double.PositiveInfinity }) {
                var line = new Line3d(Vector3d.Zero, Vector3d.AxisX);
                var ray = new Ray3d(new Vector3d(off, off, 0), new Vector3d(1, 1e-6, 0));
                var q = new DistLine3Ray3(ray, line).Compute();
                Vector3d diff = line.Origin - ray.Origin;
                double b0 = diff.Dot(line.Direction), c = diff.LengthSquared;
                double old = b0 * -b0 + c; if (old < 0) old = 0;
                Assert.True(double.IsNaN(old) ? double.IsNaN(q.DistanceSquared) : q.DistanceSquared == old, $"offset {off}: {q.DistanceSquared}, old branch {old}");
            }
            // NaN input: no exception, NaN stays NaN
            var nan = new DistRay3Ray3(new Ray3d(Vector3d.Zero, Vector3d.AxisX), new Ray3d(new Vector3d(double.NaN, 1, 0), new Vector3d(1, 1e-6, 0))).Compute();
            Assert.True(double.IsNaN(nan.DistanceSquared) || nan.DistanceSquared >= 0);
        }

        // ---- the gate: directions parallel to within the rounding of large coordinates keep the parallel result ----------

        [Fact]
        public void ParallelToRounding_KeepsTheParallelResult()
        {
            // lines 5 apart whose directions differ by 1e-11 or 1e-10 (normalised differences of UTM-size coordinates): not a crossing
            foreach (double e in new[] { 1e-11, 1e-10 }) {
                var l = new DistLine2Line2(new Line2d(new Vector2d(0, 0), new Vector2d(1, 0)), new Line2d(new Vector2d(0, 5), new Vector2d(1, e).Normalized)).Compute();
                Assert.True(Math.Abs(Math.Sqrt(l.DistanceSquared) - 5) < 1e-9, $"Line2Line2 {e}: {Math.Sqrt(l.DistanceSquared)}");
                Assert.True(Math.Abs(l.Line1Parameter) < 100, $"parameter {l.Line1Parameter}");
                var s = new DistSegment2Segment2(new Segment2d(new Vector2d(0, 0), new Vector2d(10, 0)), new Segment2d(new Vector2d(0, 5), new Vector2d(10, 5 + 10 * e))).Compute();
                Assert.True(Math.Abs(Math.Sqrt(s.DistanceSquared) - 5) < 1e-6, $"Segment2Segment2 {e}: {Math.Sqrt(s.DistanceSquared)}");
                var lr = new DistLine3Ray3(new Ray3d(new Vector3d(0, 5, 0), new Vector3d(1, e, 0)), new Line3d(Vector3d.Zero, Vector3d.AxisX)).Compute();
                Assert.True(Math.Abs(Math.Sqrt(lr.DistanceSquared) - 5) < 1e-6, $"Line3Ray3 {e}: {Math.Sqrt(lr.DistanceSquared)}");
            }
        }

        // ---- the static ray-segment overload, and argument order ------------------------------------------------------

        [Fact]
        public void StaticRaySegment_NearlyParallel_MatchesTheInstance()
        {
            var ray = new Ray3d(P(0, 0, 0), P(1, 0, 0));
            var seg = new Segment3d(P(0, -0.5, 0.25), P(1e5, 0.5, 0.25));
            double sq = DistRay3Segment3.SquaredDistance(ref ray, ref seg, out double rt, out double st);
            var inst = new DistRay3Segment3(ray, seg).Compute();
            Assert.Equal(inst.DistanceSquared, sq);
            Assert.Equal(inst.RayParameter, rt); Assert.Equal(inst.SegmentParameter, st);
            Assert.Equal(0.25, Math.Sqrt(sq), 9);
            Assert.Equal(0.25, DistRay3Segment3.MinDistance(ray, seg), 9);
            var crossing = new Segment3d(P(0, -0.5, 0), P(1e5, 0.5, 0));
            Assert.True(DistRay3Segment3.MinDistance(ray, crossing) < 1e-6);
        }

        [Fact]
        public void Segment2Segment2_NearlyParallel_SwappedArguments_SameDistance()
        {
            var rng = new Random(5);
            for (int i = 0; i < 100; ++i) {
                double ang = Math.Pow(10, -(4.2 + 3.6 * rng.NextDouble()));
                var a = new Segment2d(new Vector2d(rng.NextDouble(), rng.NextDouble()), new Vector2d(1, 0), 10 * rng.NextDouble() + 1);
                var b = new Segment2d(new Vector2d(5 * rng.NextDouble(), 3 * rng.NextDouble()), new Vector2d(Math.Cos(ang), Math.Sin(ang)), 10 * rng.NextDouble() + 1);
                Assert.True(Math.Abs(new DistSegment2Segment2(a, b).Get() - new DistSegment2Segment2(b, a).Get()) < 1e-9);
            }
        }

        // ---- reuse -------------------------------------------------------------------------------------------------

        [Fact]
        public void Reuse_ComputeTwiceAndAfterSetter_SameResult()
        {
            var ray = new Ray3d(P(0, 0, 0), P(1, 0, 0));
            var seg = new Segment3d(P(0, -0.5, 0.25), P(1e5, 0.5, 0.25));
            var q = new DistRay3Segment3(ray, seg);
            double d1 = q.Compute().DistanceSquared, t1 = q.RayParameter;
            double d2 = q.Compute().DistanceSquared, t2 = q.RayParameter;
            Assert.Equal(d1, d2); Assert.Equal(t1, t2);
            q.Segment = new Segment3d(P(0, -0.5, 1), P(1e5, 0.5, 1));
            Assert.True(Math.Abs(Math.Sqrt(q.Compute().DistanceSquared) - 1) < 1e-9);
            q.Segment = seg;
            Assert.Equal(d1, q.Compute().DistanceSquared);

            var s2 = new DistSegment2Segment2(new Segment2d(new Vector2d(0, 0), new Vector2d(2e4, 0)), new Segment2d(new Vector2d(-1e4, -0.5), new Vector2d(1e4, 0.25)));
            Assert.Equal(0.0, s2.Compute().DistanceSquared);
            Assert.Equal(0.0, s2.Compute().DistanceSquared);
        }

        // ---- the closest points are consistent with the distance and the parameters ------------------------------------

        [Fact]
        public void Parameters_AreInRange_AndClosestPointsAtThoseParameters()
        {
            var r = new DistRay3Ray3(new Ray3d(P(0, 0, 0), P(1, 0, 0)), new Ray3d(P(0, 1, 0), P(1, 1e-5, 0)));
            r.Compute();
            Assert.True(r.Ray1Parameter >= 0 && r.Ray2Parameter >= 0);
            Assert.Equal(1.0, Math.Sqrt(r.DistanceSquared), 9);
            Assert.True(r.Ray1Closest.Distance(r.Ray2Closest) - Math.Sqrt(r.DistanceSquared) < 1e-9);
            var sg = new DistSegment2Segment2(new Segment2d(new Vector2d(0, 0), new Vector2d(2e4, 0)), new Segment2d(new Vector2d(-1e4, -0.5), new Vector2d(1e4, 0.25))).Compute();
            Assert.True(Math.Abs(sg.Segment1Parameter) <= 1e4 + 1e-6 && Math.Abs(sg.Segment2Parameter) <= 1e4 + 1e-6);
            Assert.True(sg.Segment1Closest.Distance(sg.Segment2Closest) < 1e-3);
        }

        // ---- R39: DistPoint3Cylinder3 on the midplane -------------------------------------------------------------------

        static IEnumerable<(string name, Query q, double expected)> CylinderCases()
        {
            yield return ("centre", s => Cyl(s, P(0, 0, 0)), 0.5);
            yield return ("off axis", s => Cyl(s, P(3, -2, 0)), 0.5);
            yield return ("near wall, wall closer", s => Cyl(s, P(9.9, 0, 0)), 0.1);
            yield return ("z = 1e-9", s => Cyl(s, P(0, 0, 1e-9)), 0.5 - 1e-9);
        }

        static (double, Vector3d[]) Cyl(Similarity s, Vector3d point)
        {
            // a flat cylinder (radius 10, height 1) with its axis along z in the frame
            var r = new DistPoint3Cylinder3(V(s, point), new Cylinder3d(V(s, P(0, 0, 0)), D(s, P(0, 0, 1)), 10 * s.Scale, 1 * s.Scale)).Compute();
            return (Math.Sqrt(r.DistanceSquared) / s.Scale, new[] { s.Inverse(r.CylinderClosest) });
        }

        public static IEnumerable<object[]> CylinderNames() => Similarity.All().SelectMany(s => CylinderCases().Select(c => new object[] { c.name, s.Name }));

        [Theory]
        [MemberData(nameof(CylinderNames))]
        public void Cylinder_PointOnMidplane_DistanceToNearerCap(string name, string frame)
        {
            Similarity s = Similarity.ByName(frame);
            var c = CylinderCases().First(x => x.name == name);
            var reference = c.q(Similarity.Identity);
            var result = c.q(s);
            Assert.True(Math.Abs(reference.dist - c.expected) <= 1e-9, $"{name}: identity {reference.dist}, expected {c.expected}");
            if (s.IsExact) {
                Assert.Equal(reference.dist, result.dist);
                Assert.Equal(reference.points, result.points);
            } else {
                Assert.True(Math.Abs(result.dist - c.expected) <= Tolerance(s, 10), $"{name} {s.Name}: {result.dist}");
            }
        }

        [Fact]
        public void Cylinder_MidplanePoint_ClosestPointOnACap_Inside()
        {
            var cyl = new Cylinder3d(Vector3d.Zero, Vector3d.AxisZ, 10, 1);
            var q = new DistPoint3Cylinder3(Vector3d.Zero, cyl).Compute();
            Assert.True(q.IsInside);
            Assert.Equal(0.5, Math.Abs(q.CylinderClosest.z), 12);
            Assert.Equal(0.5, Math.Sqrt(q.DistanceSquared), 12);
            Assert.Equal(-0.5, q.SignedDistance, 12);
            // a tall cylinder: the point on the midplane is nearest the wall, as before
            var tall = new DistPoint3Cylinder3(P(1, 0, 0), new Cylinder3d(Vector3d.Zero, Vector3d.AxisZ, 2, 10)).Compute();
            Assert.Equal(1.0, Math.Sqrt(tall.DistanceSquared), 12);
        }

        // ---- bit identity of ordinary input with master (before the change) ----------------------------------------------

        // Results of well-conditioned crossings, skew pairs, clamped pairs, exactly parallel pairs and
        // parallel to within rounding (the old branches, kept), as 64-bit patterns (generated on master; env G3_DUMP=<file>)
        // (the ray and segment of the parallel pairs: generated again when they changed to the first point along the ray, #3898)
        static IEnumerable<double> OrdinaryResults()
        {
            var rng = new Random(2026);
            Func<double> u = () => rng.NextDouble() * 2 - 1;
            for (int i = 0; i < 40; ++i) {
                Vector3d c0 = P(u(), u(), u()) * 3, d0 = P(u(), u(), u()).Normalized;
                Vector3d c1 = P(u(), u(), u()) * 3, d1 = (i % 4 == 0) ? d0 : (i % 4 == 1) ? -d0 : (i % 4 == 2) ? P(u(), u(), u()).Normalized : (d0 + 1e-13 * P(u(), u(), u())).Normalized;
                double e0 = 0.5 + rng.NextDouble() * 3, e1 = 0.5 + rng.NextDouble() * 3;
                var a = new DistRay3Segment3(new Ray3d(c0, d0), new Segment3d(c1, d1, e1)).Compute();
                yield return a.DistanceSquared; yield return a.RayParameter; yield return a.SegmentParameter;
                var b = new DistRay3Ray3(new Ray3d(c0, d0), new Ray3d(c1, d1)).Compute();
                yield return b.DistanceSquared; yield return b.Ray1Parameter; yield return b.Ray2Parameter;
                var c = new DistLine3Ray3(new Ray3d(c1, d1), new Line3d(c0, d0)).Compute();
                yield return c.DistanceSquared; yield return c.LineParameter; yield return c.RayParameter;
                Vector2d p0 = new Vector2d(c0.x, c0.y), p1 = new Vector2d(c1.x, c1.y);
                Vector2d q0 = new Vector2d(d0.x, d0.y).Normalized, q1 = (i % 4 == 0) ? q0 : (i % 4 == 1) ? -q0 : (i % 4 == 2) ? new Vector2d(d1.x, d1.y).Normalized : new Vector2d(q0.x + 1e-13, q0.y).Normalized;
                var d = new DistSegment2Segment2(new Segment2d(p0, q0, e0), new Segment2d(p1, q1, e1)).Compute();
                yield return d.DistanceSquared; yield return d.Segment1Parameter; yield return d.Segment2Parameter;
                var e = new DistLine2Line2(new Line2d(p0, q0), new Line2d(p1, q1)).Compute();
                yield return e.DistanceSquared; yield return e.Line1Parameter; yield return e.Line2Parameter;
                var cyl = new DistPoint3Cylinder3(c0 * 2, new Cylinder3d(c1, d1, 1 + Math.Abs(u()), 2 + Math.Abs(u()))).Compute();
                yield return cyl.DistanceSquared; yield return cyl.SignedDistance;
            }
        }

        [Fact]
        public void OrdinaryInput_BitIdenticalWithMaster()
        {
            long[] bits = OrdinaryResults().Select(BitConverter.DoubleToInt64Bits).ToArray();
            string dump = Environment.GetEnvironmentVariable("G3_DUMP");
            if (!string.IsNullOrEmpty(dump)) {
                System.IO.File.WriteAllText(dump, string.Join(",\n", bits.Select(b => b.ToString(CultureInfo.InvariantCulture) + "L")));
                return;
            }
            Assert.Equal(DistanceNearParallelExpected.Bits.Length, bits.Length);
            for (int i = 0; i < bits.Length; ++i)
                Assert.True(DistanceNearParallelExpected.Bits[i] == bits[i], $"value {i}: {BitConverter.Int64BitsToDouble(bits[i])} vs master {BitConverter.Int64BitsToDouble(DistanceNearParallelExpected.Bits[i])}");
        }
    }
}
