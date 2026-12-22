using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #2230 step 2: the self-join of a fan-capped cylinder tilted against the axes. Every box of its long thin triangles is fat on the
    // world axes, so the join was quadratic: cap against cap and cap against wall. (Only members that exist without the fix: this file also
    // compiles against the base branch's library.)
    public class TiltedFanSelfJoinTests
    {
        internal static DMesh3 Cylinder(int slices, double degrees, double height = 50)
        {
            var m = new DMesh3();
            var q = new Quaterniond(new Vector3d(1, 2, 3).Normalized, degrees);
            for (int k = 0; k < 2; ++k)
                for (int i = 0; i < slices; ++i) {
                    double a = 2 * Math.PI * i / slices;
                    m.AppendVertex(q * new Vector3d(10 * Math.Cos(a), 10 * Math.Sin(a), height * k));
                }
            int c0 = m.AppendVertex(Vector3d.Zero), c1 = m.AppendVertex(q * new Vector3d(0, 0, height));
            for (int i = 0; i < slices; ++i) {
                int j = (i + 1) % slices;
                m.AppendTriangle(i, j, slices + j);
                m.AppendTriangle(i, slices + j, slices + i);
                m.AppendTriangle(c0, j, i);
                m.AppendTriangle(c1, slices + i, slices + j);
            }
            return m;
        }

        // the work (box pairs and star candidates) of the join behind HasSelfIntersections and NotCleanReason
        static long Work(DMesh3 m)
        {
            Assert.False(MeshRepairMetrics.HasSelfIntersections(m));
            return MeshRepairMetrics.LastJoinWork;
        }

        [Fact]
        public void TiltedCylinder_WorkGrowsWithTheSizeNotItsSquare()
        {
            long w1 = Work(Cylinder(1000, 37)), w2 = Work(Cylinder(2000, 37)), w4 = Work(Cylinder(4000, 37));
            Assert.True(w2 < 2.8 * w1, $"{w1} -> {w2}");        // (743698 -> 2946860 before)
            Assert.True(w4 < 2.8 * w2, $"{w2} -> {w4}");
            Assert.True(w4 < 100L * 16000, $"{w4} for 16000 triangles");    // (2.9 million before, for half as many)
            Assert.Equal("", MeshRobustRepair.NotCleanReason(Cylinder(4000, 37)));
        }

        [Theory]
        [InlineData(0.5)]       // (a disc: the box of a cap triangle is large in every frame, flat only in that of the cap)
        [InlineData(2)]
        [InlineData(20)]
        [InlineData(500)]
        public void AnyHeight_WorkGrowsWithTheSizeNotItsSquare(double height)
        {
            long w1 = Work(Cylinder(1000, 37, height)), w2 = Work(Cylinder(2000, 37, height));
            Assert.True(w2 < 2.8 * w1 && w2 < 100L * 8000, $"{w1} -> {w2}");
        }

        [Theory]
        [InlineData(0.65)]
        [InlineData(20)]
        [InlineData(45)]
        [InlineData(90)]
        [InlineData(123)]
        public void AnyTilt_CostsLikeTheUprightCylinder(double degrees)
        {
            long upright = Work(Cylinder(2000, 0)), tilted = Work(Cylinder(2000, degrees));
            Assert.True(tilted < 4 * upright, $"{upright} upright, {tilted} at {degrees} degrees");
        }

        // a square bar whose four sides are cut in strips along its length: the boxes are thin only in the frame of the bar, so
        // the second axis of the frame matters too
        [Fact]
        public void TiltedBarOfStrips_CostsLikeTheUprightBar()
        {
            long upright = Work(Bar(500, 0)), tilted = Work(Bar(500, 37));
            Assert.True(tilted < 2 * upright, $"{upright} upright, {tilted} tilted");
        }

        // a plate of parallel strips: no side faces, so only the edges of the strips give the second axis
        [Fact]
        public void TiltedPlateOfStrips_CostsLikeTheUprightPlate()
        {
            Func<double, DMesh3> plate = degrees => {
                var m = new DMesh3();
                var q = new Quaterniond(new Vector3d(1, 2, 3).Normalized, degrees);
                for (int i = 0; i <= 1500; ++i) {
                    m.AppendVertex(q * new Vector3d(0, 0.01 * i, 0));
                    m.AppendVertex(q * new Vector3d(100, 0.01 * i, 0));
                }
                for (int i = 0; i < 3000; i += 2) {
                    m.AppendTriangle(i, i + 1, i + 3);
                    m.AppendTriangle(i, i + 3, i + 2);
                }
                return m;
            };
            long upright = Work(plate(0)), tilted = Work(plate(37));
            Assert.True(tilted < 2 * upright, $"{upright} upright, {tilted} tilted");
        }

        static DMesh3 Bar(int strips, double degrees)
        {
            var m = new DMesh3();
            var q = new Quaterniond(new Vector3d(1, 2, 3).Normalized, degrees);
            Vector2d[] corner = { new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10) };
            int n = 4 * strips;
            for (int i = 0; i < n; ++i) {
                Vector2d p = Vector2d.Lerp(corner[i / strips], corner[(i / strips + 1) % 4], (i % strips) / (double)strips);
                m.AppendVertex(q * new Vector3d(0, p.x, p.y));
                m.AppendVertex(q * new Vector3d(100, p.x, p.y));
            }
            for (int i = 0; i < n; ++i) {
                int a = 2 * i, b = 2 * ((i + 1) % n);
                m.AppendTriangle(a, b, b + 1);
                m.AppendTriangle(a, b + 1, a + 1);
            }
            return m;
        }
    }
}
