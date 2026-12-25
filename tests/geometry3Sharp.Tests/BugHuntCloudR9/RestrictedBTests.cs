using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR9.RestrictedB
{
    public class RestrictedBTests
    {
        static DMesh3 Build(double[][] v, int[][] t)
        {
            var m = new DMesh3();
            foreach (double[] p in v) m.AppendVertex(new Vector3d(p[0], p[1], p[2]));
            foreach (int[] k in t) Assert.True(m.AppendTriangle(k[0], k[1], k[2]) >= 0);
            return m;
        }

        // the box [0,a] x [0,b] x [0,c], 8 vertices, outward
        static DMesh3 Box(double a, double b, double c)
        {
            return Build(
                new[] { new[] { 0, 0, 0.0 }, new[] { a, 0, 0 }, new[] { a, b, 0 }, new[] { 0, b, 0 }, new[] { 0, 0, c }, new[] { a, 0, c }, new[] { a, b, c }, new[] { 0, b, c } },
                new[] { new[] { 0, 2, 1 }, new[] { 0, 3, 2 }, new[] { 4, 5, 6 }, new[] { 4, 6, 7 }, new[] { 0, 1, 5 }, new[] { 0, 5, 4 },
                        new[] { 1, 2, 6 }, new[] { 1, 6, 5 }, new[] { 2, 3, 7 }, new[] { 2, 7, 6 }, new[] { 3, 0, 4 }, new[] { 3, 4, 7 } });
        }

        // the prism over the counterclockwise triangle A B C between z = -1 and z = 0; the bottom triangle has id 0, the top 7
        static DMesh3 Prism(double ax, double ay, double bx, double by, double cx, double cy)
        {
            return Build(
                new[] { new[] { ax, ay, 0 }, new[] { bx, by, 0 }, new[] { cx, cy, 0 }, new[] { ax, ay, -1 }, new[] { bx, by, -1 }, new[] { cx, cy, -1 } },
                new[] { new[] { 3, 5, 4 }, new[] { 0, 3, 4 }, new[] { 0, 4, 1 }, new[] { 1, 4, 5 }, new[] { 1, 5, 2 }, new[] { 2, 5, 3 }, new[] { 2, 3, 0 }, new[] { 0, 1, 2 } });
        }

        static double MinPairDistance(List<Vector3d> p)
        {
            double best = double.MaxValue;
            for (int i = 0; i < p.Count; ++i)
                for (int j = i + 1; j < p.Count; ++j) best = Math.Min(best, p[i].Distance(p[j]));
            return best;
        }

        // CertifiedRemesher.MinSeparation: "no sample is inserted closer than this to another one".
        // The initial sample is separated by 4 MaxBallRadius only: all 8 box vertices go in, at distance 1.
        [Fact]
        public void MinSeparation_AboveFourBallRadii_HoldsForTheInitialSampleToo()
        {
            DMesh3 box = Box(1, 1.25, 1.5);
            const double sep = 1.6;
            var r = new CertifiedRemesher { MaxBallRadius = 0.2, MinSeparation = sep };
            r.Compute(box);
            Assert.NotEqual(CertifiedRemesher.ResultStatus.InvalidInput, r.Status);
            var p = new List<Vector3d>();
            foreach (int v in r.Result.VertexIndices()) p.Add(r.Result.GetVertex(v));
            double d = MinPairDistance(p);
            Assert.True(d >= sep * (1 - 1e-9), "two samples at distance " + d + ", MinSeparation " + sep);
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

        // A Voronoi edge that meets the prism twice, in the bottom (ball within the radius) and in the top (ball beyond it):
        // the far ball is not counted, since only the first point of a site triple is looked at.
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
        }

        // ResultStatus.LimitReached: "MaxSamples samples were used before the refinement finished". With MaxSamples equal to
        // the number the full run needs, the refinement is finished and the result is the certified one.
        // (docs/design/CERTIFIED_REMESHING.md 14.9 calls the status conservative)
        [Fact]
        [Trait("Kind", "OpenContract")]
        public void MaxSamples_ExactlyWhatTheRunNeeds_IsNotLimitReached()
        {
            var m = new DMesh3();
            const int nu = 48, nv = 16;
            for (int i = 0; i < nu; ++i)
                for (int j = 0; j < nv; ++j) {
                    double u = 2 * Math.PI * i / nu, v = 2 * Math.PI * j / nv, q = 1 + 0.3 * Math.Cos(v);
                    m.AppendVertex(new Vector3d(q * Math.Cos(u), q * Math.Sin(u), 0.3 * Math.Sin(v)));
                }
            for (int i = 0; i < nu; ++i)
                for (int j = 0; j < nv; ++j) {
                    int i1 = (i + 1) % nu, j1 = (j + 1) % nv;
                    m.AppendTriangle(i * nv + j, i1 * nv + j, i1 * nv + j1);
                    m.AppendTriangle(i * nv + j, i1 * nv + j1, i * nv + j1);
                }
            var full = new RestrictedDelaunayRefinement { RMax = 0.37 };
            full.Compute(m);
            Assert.Equal(RestrictedDelaunayRefinement.ResultStatus.Certified, full.Status);
            var exact = new RestrictedDelaunayRefinement { RMax = 0.37, MaxSamples = full.Diagram.SiteCount };
            exact.Compute(m);
            Assert.Equal(full.Output.TriangleCount, exact.Output.TriangleCount);
            Assert.Equal(RestrictedDelaunayRefinement.ResultStatus.Certified, exact.Status);
        }
    }
}
