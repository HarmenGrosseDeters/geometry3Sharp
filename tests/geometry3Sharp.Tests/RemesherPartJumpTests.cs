using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // issue 3708: Remesher.PreventSelfIntersections alone, a collapse could jump over a small separate part, which was then on the other side of the surface
    // without a crossing (as issue 3698 of the Reducer). Public API only
    public class RemesherPartJumpTests
    {
        internal static DMesh3 Body(int n) => ReducerPartJumpTests.Sphere(n, p => p * (1 + 0.15 * Math.Sin(5 * p.x + 1) * Math.Cos(4 * p.y)));

        internal static DMesh3 Small(int n, Vector3d center, double radius, bool hollow)
        {
            DMesh3 m = ReducerPartJumpTests.Sphere(n, p => center + radius * p);
            if (hollow)
                m.ReverseOrientation();
            return m;
        }

        // the scene of the issue: a bumpy ball, a hollow space and a small part 0.01 outside
        internal static DMesh3 Scene()
        {
            DMesh3 m = Body(44);
            ReducerPartJumpTests.Joined(m, Small(3, new Vector3d(0.7323248091860475, -0.09153676762152047, -0.44541739515451456), 0.005544703012297314, true));
            ReducerPartJumpTests.Joined(m, Small(2, new Vector3d(0.10450736430630583, 0.5423051846640053, -0.7006833371922452), 0.004136568143051522, false));
            return ReducerPartJumpTests.Numbered(m);
        }

        [Fact]
        public void SmallPartsStayOnTheirSide()
        {
            DMesh3 m = Scene();
            string before = ReducerPartJumpTests.Sides(m);
            var r = new Remesher(m) { PreventSelfIntersections = true };
            r.SetTargetEdgeLength(0.21759669480146066);
            r.SetProjectionTarget(MeshProjectionTarget.Auto(new DMesh3(m)));
            for (int pass = 0; pass < 5; ++pass)
                r.BasicRemeshPass();
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.Equal(before, ReducerPartJumpTests.Sides(m));
        }

        // many small parts close to the surface, on both sides
        internal static DMesh3 ManyParts(int seed, int parts, out double edge, int fineness = 16)
        {
            var random = new Random(seed);
            DMesh3 body = Body(fineness + seed % 10), m = new DMesh3(body);
            for (int k = 0; k < parts; ++k) {
                int t = random.Next(body.TriangleCount);
                double size = 0.003 + 0.006 * random.NextDouble(), away = size * (1.2 + 2 * random.NextDouble());
                bool hollow = k % 2 == 0;
                ReducerPartJumpTests.Joined(m, Small(2, body.GetTriCentroid(t) + (hollow ? -away : away) * body.GetTriNormal(t), size, hollow));
            }
            edge = 0.2 + 0.2 * random.NextDouble();
            return MeshRobustRepair.NotCleanReason(m) == "" ? ReducerPartJumpTests.Numbered(m) : null;
        }

        [Theory]
        [InlineData(15)]
        [InlineData(60)]
        public void ManySmallPartsStayOnTheirSide(int parts)
        {
            int scenes = 0;
            for (int seed = 0; scenes < 12; ++seed) {
                DMesh3 m = ManyParts(seed, parts, out double edge);
                if (m == null)
                    continue;
                scenes++;
                string before = ReducerPartJumpTests.Sides(m);
                var r = new Remesher(m) { PreventSelfIntersections = true };
                r.SetTargetEdgeLength(edge);
                r.SetProjectionTarget(MeshProjectionTarget.Auto(new DMesh3(m)));
                for (int pass = 0; pass < 4; ++pass)
                    r.BasicRemeshPass();
                Assert.Empty(MeshRepairMetrics.SelfIntersectionPairs(m));
                Assert.True(before == ReducerPartJumpTests.Sides(m), "seed " + seed);
            }
        }

        // issue 3730: the smoothing moves all vertices at once and carried the surface past small parts, without a projection to hold it
        [Fact]
        public void SmallPartsStayOnTheirSide_WhenTheSurfaceIsSmoothed()
        {
            int scenes = 0;
            for (int seed = 0; scenes < 20; ++seed) {
                DMesh3 m = ManyParts(seed, 40, out double edge, 6);
                if (m == null)
                    continue;
                scenes++;
                string before = ReducerPartJumpTests.Sides(m);
                var r = new Remesher(m) { PreventSelfIntersections = true, EnableSmoothing = true, SmoothSpeedT = 0.5 };
                r.SetTargetEdgeLength(edge);
                for (int pass = 0; pass < 2; ++pass)
                    r.BasicRemeshPass();
                Assert.Empty(MeshRepairMetrics.SelfIntersectionPairs(m));
                Assert.True(before == ReducerPartJumpTests.Sides(m), "seed " + seed);
            }
        }

        // a few larger parts beside a coarse surface that shrinks with the smoothing: nearly every scene went wrong
        internal static DMesh3 LargerParts(int seed, out double edge)
        {
            var random = new Random(seed);
            DMesh3 body = Body(7 + seed % 6), m = new DMesh3(body);
            int parts = 3 + random.Next(6);
            for (int k = 0; k < parts; ++k) {
                int t = random.Next(body.TriangleCount);
                double size = 0.03 + 0.08 * random.NextDouble(), away = size * (1.1 + 0.5 * random.NextDouble());
                bool hollow = k % 2 == 0;
                ReducerPartJumpTests.Joined(m, Small(3 + random.Next(3), body.GetTriCentroid(t) + (hollow ? -away : away) * body.GetTriNormal(t), size, hollow));
            }
            edge = 0.4 + 0.8 * random.NextDouble();
            return MeshRobustRepair.NotCleanReason(m) == "" ? ReducerPartJumpTests.Numbered(m) : null;
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void LargerPartsStayOnTheirSide_WhenTheSurfaceIsSmoothed(bool pro)
        {
            // (249, 542, 783: parts have to be looked for again after moves were taken back; 959: with the grid up to date)
            foreach (int seed in Enumerable.Range(100, 120).Concat(new[] { 249, 542, 783, 959 })) {
                DMesh3 m = LargerParts(seed, out double edge);
                if (m == null)
                    continue;
                string before = ReducerPartJumpTests.Sides(m);
                Remesher r = pro ? new RemesherPro(m) : new Remesher(m);
                r.PreventSelfIntersections = true; r.EnableSmoothing = true; r.SmoothSpeedT = 0.3;
                r.SetTargetEdgeLength(edge);
                if (pro)
                    ((RemesherPro)r).FastestRemesh(12, true);
                else
                    for (int pass = 0; pass < 5; ++pass)
                        r.BasicRemeshPass();
                Assert.Empty(MeshRepairMetrics.SelfIntersectionPairs(m));
                Assert.True(before == ReducerPartJumpTests.Sides(m), "seed " + seed);
            }
        }
    }
}
