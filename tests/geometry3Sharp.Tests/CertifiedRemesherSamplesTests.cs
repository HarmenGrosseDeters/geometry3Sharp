// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The samples of certified remeshing (#3930, wave R9): they lie on the surface also where a Voronoi edge is almost parallel to
    /// a face, keep MinSeparation from the first one on, and MaxSamples and the count of too large balls mean what they say.
    /// </summary>
    public class CertifiedRemesherSamplesTests
    {
        const RestrictedDelaunayRefinement.ResultStatus Certified = RestrictedDelaunayRefinement.ResultStatus.Certified;
        const RestrictedDelaunayRefinement.ResultStatus LimitReached = RestrictedDelaunayRefinement.ResultStatus.LimitReached;

        static DMesh3 Cube(int edgeVertices)
        {
            return new GridBox3Generator() { Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)), EdgeVertices = edgeVertices,
                NoSharedVertices = false }.Generate().MakeDMesh();
        }

        // turned by 3-4-5 and 7-24-25 angles (no libm)
        static DMesh3 Turned(DMesh3 m, int turn)
        {
            var steps = new[] { new[] { (2, 0.6, 0.8) }, new[] { (2, 0.6, 0.8), (0, 0.8, 0.6) }, new[] { (0, 0.28, 0.96), (1, 0.8, 0.6), (2, 0.6, 0.8) } };
            foreach ((int axis, double c, double s) in steps[turn])
                foreach (int v in m.VertexIndices()) {
                    Vector3d p = m.GetVertex(v), q = p;
                    int a = (axis + 1) % 3, b = (axis + 2) % 3;
                    q[a] = c * p[a] - s * p[b]; q[b] = s * p[a] + c * p[b];
                    m.SetVertex(v, q);
                }
            return m;
        }

        static void AssertSameMesh(DMesh3 expected, DMesh3 mesh)
        {
            var a = RestrictedDelaunayRefinementTests.Bits(expected);
            var b = RestrictedDelaunayRefinementTests.Bits(mesh);
            Assert.True(a.v.SequenceEqual(b.v), "the vertices differ");
            Assert.True(a.t.SequenceEqual(b.t), "the triangles differ");
        }

        static double WorstDistance(DMesh3 surface, IEnumerable<Vector3d> points)
        {
            var tree = new DMeshAABBTree3(surface, true);
            double worst = 0;
            foreach (Vector3d p in points) {
                Triangle3d t = new Triangle3d();
                surface.GetTriVertices(tree.FindNearestTriangle(p), ref t.V0, ref t.V1, ref t.V2);
                DistPoint3Triangle3 d = new DistPoint3Triangle3(p, t);
                d.GetSquared();
                worst = Math.Max(worst, d.TriangleClosest.Distance(p));     // (not sqrt of the squared distance: noise of 1e-8)
            }
            return worst;
        }

        [Theory]
        [InlineData(0, 0.15)]
        [InlineData(1, 0.2)]
        [InlineData(2, 0.2)]
        [InlineData(2, 0.25)]
        public void TurnedCube_SamplesLieOnTheSurface(int turn, double radius)
        {
            DMesh3 cube = Turned(Cube(2), turn);
            var op = new CertifiedRemesher { MaxBallRadius = radius };
            op.Compute(cube);
            Assert.Equal(CertifiedRemesher.ResultStatus.Certified, op.Status);
            Assert.True(op.Result.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result) ?? "");
            double worst = WorstDistance(cube, op.Result.Vertices());
            Assert.True(worst <= 1e-9, "a sample is " + worst + " off the cube");
            // the same bits at scales 2^k, and again on the same instance
            foreach (double scale in new[] { 1.0, 1.0 / 1024, 1024 }) {
                DMesh3 scaled = new DMesh3(cube);
                MeshTransforms.Scale(scaled, scale);
                DMesh3 first = op.Result;
                op.MaxBallRadius = radius * scale;
                op.Compute(scaled);
                Assert.Equal(first.VertexCount, op.Result.VertexCount);
                op.MaxBallRadius = radius;
                foreach (int v in op.Result.VertexIndices())
                    op.Result.SetVertex(v, op.Result.GetVertex(v) / scale);
                AssertSameMesh(first, op.Result);
            }
        }

        [Fact]
        public void EveryPointOfTheDiagram_LiesOnItsTriangle_AndIsAsFarFromItsThreeSites()
        {
            long exact = 0, all = 0;
            for (int turn = 0; turn < 3; ++turn) {
                DMesh3 cube = Turned(Cube(2), turn);
                var rdr = new RestrictedDelaunayRefinement { RMax = 0.2 };
                rdr.Compute(cube);
                ExactRestrictedVoronoi rvd = rdr.Diagram;
                exact += rvd.Kind3Exact; all += rvd.Kind3Points;
                DMesh3 S = rvd.Surface;
                for (int i = 0; i < rvd.SiteCount; ++i)
                    foreach (var piece in rvd.Cell(i)) {
                        Index3i tv = S.GetTriangle(piece.T);
                        foreach (var q in piece.V.Where(q => q.Kind == 3)) {
                            var d = new DistPoint3Triangle3(q.P, new Triangle3d(S.GetVertex(tv.a), S.GetVertex(tv.b), S.GetVertex(tv.c)));
                            d.GetSquared();
                            Assert.True(d.TriangleClosest.Distance(q.P) < 1e-9, "off its triangle by " + d.TriangleClosest.Distance(q.P));
                            double di = q.P.Distance(rvd.Triangulation.GetVertex(i));
                            Assert.True(Math.Abs(di - q.P.Distance(rvd.Triangulation.GetVertex(q.A))) < 1e-9 && Math.Abs(di - q.P.Distance(rvd.Triangulation.GetVertex(q.B))) < 1e-9);
                        }
                    }
            }
            // both ways of computing a point are used, the exact one rarely
            Assert.InRange(exact, 1, all / 4);
        }

        [Fact]
        public void ExactPoint_IsTheCentreOfASphereThroughTheSites()
        {
            // the sites are x + (1, 2, 2) permuted and signed (distance 3), the plane goes through x and is almost parallel to the line of
            // the points at the same distance from the three sites
            var x = new Vector3d(5, -7, 11);
            Vector3d a = x + new Vector3d(1, 2, 2), b = x + new Vector3d(2, 1, 2), c = x + new Vector3d(2, 2, 1);      // that line: x + s (1, 1, 1)
            var u = new Vector3d(1, -1, 0);
            foreach (int k in new[] { 0, 10, 30, 45 }) {
                Vector3d w = new Vector3d(1, 1, 1 + Math.Pow(2, -k)), t0 = x + u + w, t1 = x - 2 * u, t2 = x - w;
                foreach (double s in new[] { 1.0, Math.Pow(2, -90), Math.Pow(2, 90) }) {
                    Assert.Equal(x * s, ExactRestrictedVoronoi.exact_btpi(a * s, b * s, c * s, t0 * s, t1 * s, t2 * s));
                    Assert.Equal(x * s, ExactRestrictedVoronoi.exact_btpi(c * s, a * s, b * s, t2 * s, t1 * s, t0 * s));
                }
            }
            // a plane parallel to that line has no such point
            Assert.Throws<InvalidOperationException>(() => ExactRestrictedVoronoi.exact_btpi(a, b, c, x + u, x - u, x + new Vector3d(1, 1, 1)));
        }

        [Fact]
        public void FloatPoint_IsUsedOnlyWhereItsErrorBoundHolds()
        {
            // random sites and planes, the plane turned towards the line of equal distances by 2^-k: from well conditioned to noise
            var rnd = new Random(31);
            Vector3d Next() => new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
            int trusted = 0, refused = 0;
            double worst = 0;
            for (int i = 0; i < 20000; ++i) {
                double size = Math.Pow(2, -(i % 7)), tilt = Math.Pow(2, -(i % 45));
                Vector3d o = Next(), a = o + size * Next(), b = o + size * Next(), c = o + size * Next();
                Vector3d line = (b - a).Cross(c - a).Normalized, side = line.Cross(Next()).Normalized, up = line + tilt * line.Cross(side);
                Vector3d t0 = o + size * Next(), t1 = t0 + side + 0.3 * up, t2 = t0 + up;
                if (!ExactRestrictedVoronoi.float_btpi(a, b, c, t0, t1, t2, out Vector3d x)) { refused++; continue; }
                trusted++;
                double error = x.Distance(ExactRestrictedVoronoi.exact_btpi(a, b, c, t0, t1, t2));
                worst = Math.Max(worst, Math.Max(0, error - 1e-15) / x.Distance(a));      // (1e-15: the last sum, coordinates below 2)
            }
            Assert.True(worst <= Math.Pow(2, -30), "relative error 2^" + Math.Log(worst, 2));
            Assert.True(worst >= Math.Pow(2, -42), "the test does not come near the bound: 2^" + Math.Log(worst, 2));
            Assert.InRange(trusted, 5000, 19000);
            Assert.InRange(refused, 1000, 15000);
        }

        // each case is made for one part of the gate: without it a point that is wrong by more than 2^-30 is taken
        [Theory]
        [InlineData("large face")]       // sites 2^-10 to 2^-39 apart on a large face: the term |t0 - pa|
        [InlineData("needle face")]      // two sides of the face almost parallel: |t1 - t0| |t2 - t0|, not |n|
        [InlineData("no determinant")]   // the rounded determinant is 0, the exact one is not: infinite or NaN
        public void FloatPoint_EveryPartOfTheGateIsNeeded(string kind)
        {
            var rnd = new Random(7);
            Vector3d Next() => new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
            int trusted = 0, refused = 0, infinite = 0;
            for (int i = 0; i < 20000; ++i) {
                double small = Math.Pow(2, -10 - i % 30);
                Vector3d a, b, c, t0, t1, t2;
                if (kind == "large face") {
                    t0 = Next(); t1 = Next(); t2 = Next();
                    a = t0 + rnd.NextDouble() * (t1 - t0) + 0.3 * (t2 - t0); b = a + small * Next(); c = a + small * Next();
                } else if (kind == "needle face") {
                    a = Next(); b = Next(); c = Next(); t0 = Next(); t1 = t0 + Next(); t2 = t0 + 0.7 * (t1 - t0) + small * Next();
                } else {
                    // a right triangle of sites, turned, and a plane through the direction of the line of equal distances up to rounding
                    Vector3d u = Next().Normalized, v = u.Cross(Next()).Normalized, w = u.Cross(v);
                    a = Vector3d.Zero; b = u; c = v; t0 = 0.3 * u; t1 = t0 + v; t2 = t0 + w;
                }
                bool ok = ExactRestrictedVoronoi.float_btpi(a, b, c, t0, t1, t2, out Vector3d x);
                if (!(x.LengthSquared <= double.MaxValue)) infinite++;
                if (!ok) { refused++; continue; }
                trusted++;
                Assert.True(x.LengthSquared <= double.MaxValue, "case " + i + ": an infinite point is taken");
                double error = x.Distance(ExactRestrictedVoronoi.exact_btpi(a, b, c, t0, t1, t2));
                Assert.True(error <= Math.Pow(2, -30) * x.Distance(a) + 4e-16, "case " + i + ": off by " + error / x.Distance(a) + " of the distance");
            }
            Assert.True(refused > 100, "refused " + refused);
            Assert.True(kind == "no determinant" ? infinite > 100 : trusted > 1000, "trusted " + trusted + ", infinite " + infinite);
        }

        static DMesh3 Build(double[][] v, int[][] t)
        {
            var m = new DMesh3();
            foreach (double[] p in v) m.AppendVertex(new Vector3d(p[0], p[1], p[2]));
            foreach (int[] k in t) Assert.True(m.AppendTriangle(k[0], k[1], k[2]) >= 0);
            return m;
        }

        // the prism over the counterclockwise triangle A B C between z = -1 and z = 0; the bottom triangle has id 0, the top 7
        static DMesh3 Prism(double ax, double ay, double bx, double by, double cx, double cy)
        {
            return Build(
                new[] { new[] { ax, ay, 0 }, new[] { bx, by, 0 }, new[] { cx, cy, 0 }, new[] { ax, ay, -1 }, new[] { bx, by, -1 }, new[] { cx, cy, -1 } },
                new[] { new[] { 3, 5, 4 }, new[] { 0, 3, 4 }, new[] { 0, 4, 1 }, new[] { 1, 4, 5 }, new[] { 1, 5, 2 }, new[] { 2, 5, 3 }, new[] { 2, 3, 0 }, new[] { 0, 1, 2 } });
        }

        // the point of the plane of t0 t1 t2 with equal distance to a, b, c (false if none, or if it is outside the triangle)
        static bool BallCentre(Vector3d a, Vector3d b, Vector3d c, Vector3d t0, Vector3d t1, Vector3d t2, out Vector3d x)
        {
            Vector3d n = (t1 - t0).Cross(t2 - t0), u = b - a, v = c - a;
            double ru = 0.5 * u.Dot(u), rv = 0.5 * v.Dot(v), rn = n.Dot(t0 - a), det = u.Dot(v.Cross(n));
            x = Vector3d.Zero;
            if (Math.Abs(det) < 1e-12) return false;
            x = a + (ru * v.Cross(n) + rv * n.Cross(u) + rn * u.Cross(v)) * (1 / det);
            return n.Dot((t1 - t0).Cross(x - t0)) > 0 && n.Dot((t2 - t1).Cross(x - t1)) > 0 && n.Dot((t0 - t2).Cross(x - t2)) > 0;
        }

        // the site triples with a surface Delaunay ball larger than r, by brute force over all triples and triangles
        static int TriplesWithAFarBall(DMesh3 m, List<Vector3d> s, double r)
        {
            int count = 0;
            for (int a = 0; a < s.Count; ++a)
                for (int b = a + 1; b < s.Count; ++b)
                    for (int c = b + 1; c < s.Count; ++c) {
                        bool far = false;
                        foreach (int t in m.TriangleIndices()) {
                            Index3i tv = m.GetTriangle(t);
                            if (!BallCentre(s[a], s[b], s[c], m.GetVertex(tv.a), m.GetVertex(tv.b), m.GetVertex(tv.c), out Vector3d x)) continue;
                            double d = x.Distance(s[a]);
                            bool empty = true;
                            for (int k = 0; k < s.Count; ++k)
                                if (k != a && k != b && k != c && x.Distance(s[k]) < d) empty = false;
                            if (empty && d > r) far = true;
                        }
                        if (far) count++;
                    }
            return count;
        }

        // a Voronoi edge that meets the prism twice, in the bottom (ball within the radius) and in the top (ball beyond it);
        // case 1: the sample limit; case 2: MinSeparation stops the refinement
        [Theory]
        [InlineData(-2.0, -1.3, -0.1, -1.0, -0.7, 0.1, 1.1, 0.0, 12)]   // balls 0.910 and 1.194
        [InlineData(1.4, 1.1, -1.4, -0.2, 0.2, -1.4, 1.3, 1.6, 1000)]   // balls 1.250 and 1.350
        public void FarBalls_CountsABallThatIsNotTheFirstOfItsVoronoiEdge(double ax, double ay, double bx, double by, double cx, double cy,
            double rmax, double hmin, int maxSamples)
        {
            DMesh3 m = Prism(ax, ay, bx, by, cx, cy);
            var rdr = new RestrictedDelaunayRefinement { RMax = rmax, HMin = hmin, MaxSamples = maxSamples };
            rdr.Compute(m);
            double scale = Math.Pow(2, rdr.ScaleExponent);
            var sites = new List<Vector3d>();
            for (int i = 8; i < rdr.Diagram.SiteCount; ++i) sites.Add(rdr.Diagram.Triangulation.GetVertex(i) * scale);
            Assert.Equal(4, sites.Count);
            int expected = TriplesWithAFarBall(m, sites, rmax);
            Assert.Equal(1, expected);
            Assert.True(rdr.FarBalls >= expected, "far balls " + rdr.FarBalls + ", by brute force at least " + expected);
            RestrictedDelaunayRefinementTests.AssertCountsMatch(rdr);
        }

        [Theory]
        [InlineData(2, 2.7, 0.4, 0.9, 1.2)]
        [InlineData(1.2, 2.4, 0.4, 0.8, 1)]
        public void FarBalls_CountsAVoronoiEdgeOnce_HoweverManyOfItsBallsAreTooLarge(double width, double depth, double height, double rmax, double hmin)
        {
            // three thin plates above each other, few samples (MinSeparation): Voronoi edges go through the whole stack
            var m = new DMesh3();
            var first = new Dictionary<int, int>();
            foreach (int level in new[] { 0, 1, -1 }) {
                first[level] = m.VertexCount;
                for (int k = 0; k < 8; ++k) m.AppendVertex(new Vector3d((k & 1) * width, (k >> 1 & 1) * depth, level * height + (k >> 2) * 0.05));
            }
            foreach (int level in new[] { 1, 0, -1 })
                foreach (var (a, b, c) in new[] { (0, 2, 3), (0, 3, 1), (4, 5, 7), (4, 7, 6), (0, 1, 5), (0, 5, 4), (2, 6, 7), (2, 7, 3), (0, 4, 6), (0, 6, 2), (1, 3, 7), (1, 7, 5) })
                    Assert.True(m.AppendTriangle(first[level] + a, first[level] + b, first[level] + c) >= 0);
            var rdr = new RestrictedDelaunayRefinement { RMax = rmax, HMin = hmin };
            rdr.Compute(m);
            // the case is what it is meant to be: some Voronoi edge has a ball that is not too large between two that are
            var far = new Dictionary<(int, int, int), List<bool>>();
            for (int i = 8; i < rdr.Diagram.SiteCount; ++i)
                foreach (var q in rdr.Diagram.Cell(i).SelectMany(piece => piece.V).Where(q => q.Kind == 3 && q.A > i)) {
                    if (!far.TryGetValue((i, q.A, q.B), out var list)) far[(i, q.A, q.B)] = list = new List<bool>();
                    list.Add(q.Far);
                }
            Assert.Contains(far.Values, f => f.Contains(true) && f.LastIndexOf(true) > f.IndexOf(false, f.IndexOf(true)) && f.IndexOf(false, f.IndexOf(true)) > 0);
            RestrictedDelaunayRefinementTests.AssertCountsMatch(rdr);
        }

        [Theory]
        [InlineData("sphere", 20, true)]
        [InlineData("torus", 8, true)]
        [InlineData("cube", 12, true)]
        [InlineData("lens15", 12, false)]       // (refused points, also after the last accepted one)
        public void MaxSamples_ExactlyWhatTheRunNeeds_ChangesNothing(string name, double part, bool certified)
        {
            DMesh3 m = RestrictedDelaunayRefinementTests.Make(name);
            double rmax = m.CachedBounds.Diagonal.Length / part;
            var full = new RestrictedDelaunayRefinement { RMax = rmax };
            full.Compute(m);
            Assert.Equal(certified, full.Status == Certified);
            int need = full.Diagram.SiteCount;
            var limited = new RestrictedDelaunayRefinement { RMax = rmax, MaxSamples = need };
            limited.Compute(m);
            Assert.Equal((full.Status, full.Inserted, full.Refused, need), (limited.Status, limited.Inserted, limited.Refused, limited.Diagram.SiteCount));
            AssertSameMesh(full.Output, limited.Output);
            // one less is too few, and the same instance then gives the full result again
            limited.MaxSamples = need - 1;
            limited.Compute(m);
            Assert.Equal((LimitReached, need - 1), (limited.Status, limited.Diagram.SiteCount));
            Assert.True(limited.Refused <= full.Refused, "the sample taken back counts as refused");
            limited.MaxSamples = need;
            limited.Compute(m);
            AssertSameMesh(full.Output, limited.Output);
        }

        [Fact]
        public void MinSeparation_AboveFourRadii_HoldsForTheFirstSamplesToo()
        {
            var op = new CertifiedRemesher { MaxBallRadius = 0.1, MinSeparation = 0.6 };
            op.Compute(Cube(3));        // (vertices 0.5 apart)
            Assert.Equal(CertifiedRemesher.ResultStatus.Uncertified, op.Status);
            var rdr = new RestrictedDelaunayRefinement { RMax = 0.1, HMin = 0.6 };
            rdr.Compute(Cube(3));
            double scale = Math.Pow(2, rdr.ScaleExponent);
            Vector3d[] s = Enumerable.Range(8, rdr.Diagram.SiteCount - 8).Select(i => rdr.Diagram.Triangulation.GetVertex(i) * scale).ToArray();
            Assert.True(s.Length > 4);
            for (int i = 0; i < s.Length; ++i)
                for (int j = 0; j < i; ++j)
                    Assert.True(s[i].Distance(s[j]) >= 0.6, "two samples are " + s[i].Distance(s[j]) + " apart");
        }
    }
}
