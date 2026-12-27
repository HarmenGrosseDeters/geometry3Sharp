using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // A closed hollow space beside a hole in the wall of its solid: the winding number of the solid falls below 3/4 there, and the space was filled without a word (#1786)
    public class MeshRobustRepairHollowNearHoleTests
    {
        static readonly Vector3d Low = new Vector3d(2.6, 5, 2.6), High = new Vector3d(2.6, 5, 7.4);

        // a box from 0 to 10 that misses two of its 12 triangles, with a ball of radius 2 that runs inward (or outward)
        static DMesh3 Scene(int a, int b, Vector3d at, bool inward = true)
        {
            DMesh3 m = new DMesh3(DegenerateFamilies.Box(Vector3d.Zero, 10 * Vector3d.One), false, MeshComponents.None);
            m.RemoveTriangle(a);
            m.RemoveTriangle(b);
            var ball = new DMesh3(new Sphere3Generator_NormalizedCube { Radius = 2, EdgeVertices = 4 }.Generate().MakeDMesh(), true, false, false, false);
            if (Invariance.Volume(ball) > 0 == inward)
                ball.ReverseOrientation();
            MeshTransforms.Translate(ball, at);
            MeshEditor.Append(m, ball);
            return m;
        }

        // how much of the ball is solid, by points up to 1.6 from its middle
        static double Filled(DMesh3 m, Vector3d at, Func<Vector3d, Vector3d> frame = null)
        {
            var tree = new DMeshAABBTree3(m, true);
            var r = new Random(1);
            int inside = 0;
            for (int i = 0; i < 64; ++i) {
                Vector3d p = at + 1.6 * Math.Pow(r.NextDouble(), 1.0 / 3) * new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5).Normalized;
                inside += Math.Abs(tree.WindingNumber(frame == null ? p : frame(p))) > 0.5 ? 1 : 0;
            }
            return inside / 64.0;
        }

        [Theory]
        [InlineData(0, 1, true)] [InlineData(0, 4, true)] [InlineData(0, 8, true)] [InlineData(0, 11, true)]
        [InlineData(2, 3, false)] [InlineData(2, 4, false)] [InlineData(3, 5, false)]
        public void AHollowSpaceBesideAHole_IsKept(int a, int b, bool low)
        {
            Vector3d at = low ? Low : High;
            var r = new MeshRobustRepair(Scene(a, b, at));
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.Equal(0, Filled(r.Mesh, at));
            Assert.Equal(0, r.HollowSpacesFilled);
        }

        // the surface that closes the hole runs through the ball, so its wall cannot be put back
        [Fact]
        public void AHollowSpaceThatTheClosingSurfaceCrosses_IsRefused()
        {
            var r = new MeshRobustRepair(Scene(0, 5, Low));
            Assert.False(r.Apply());
            Assert.Equal(MeshRobustRepair.HollowFilled, r.ResultReason);
            Assert.Equal(1, r.HollowSpacesFilled);
        }

        // a ball that runs outward is solid there, as before
        [Fact]
        public void ABallThatRunsOutward_StaysSolid()
        {
            var r = new MeshRobustRepair(Scene(0, 1, Low, inward: false));
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(1, Filled(r.Mesh, Low));
        }

        [Fact]
        public void EveryFrame_KeepsTheHollowSpace_AndARepeatGivesTheSame()
        {
            DMesh3 m = Scene(0, 1, Low);
            DMesh3 repaired(DMesh3 x) {
                var r = new MeshRobustRepair(new DMesh3(x));
                Assert.True(r.Apply(), r.ResultReason);
                return r.Mesh;
            }
            DMesh3 plain = repaired(m);
            Assert.Equal("", Invariance.Difference(plain, repaired(m)));
            foreach (Similarity s in Similarity.All()) {
                DMesh3 here = repaired(Invariance.Transformed(m, s));
                Assert.Equal(0, Filled(here, Low, s.Apply));
                if (s.IsExact)
                    Assert.Equal("", Invariance.Difference(Invariance.Transformed(plain, s), here));
            }
        }
    }
}
