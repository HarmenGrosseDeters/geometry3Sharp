using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Hollow spaces of the result that the input does not clearly have were not reported. #4679: a space that was open to the outside in the input and is an inner space of the result, behind a lid that the repair made, was not reported </summary>
    public class MeshRobustRepairDoubtfulSpacesTests
    {
        const MeshRobustRepair.Losses Unclear = MeshRobustRepair.Losses.UnclearHollowSpace;

        static DMesh3 Box(Vector3d min, Vector3d max, bool inward = false, int n = 6)
        {
            DMesh3 m = new GridBox3Generator { Box = new Box3d(new AxisAlignedBox3d(min, max)), EdgeVertices = n, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0 != inward) m.ReverseOrientation();
            return m;
        }

        static DMesh3 Without(DMesh3 m, Func<Vector3d, bool> gone)
        {
            foreach (int t in m.TriangleIndices().ToArray())
                if (gone(m.GetTriCentroid(t))) m.RemoveTriangle(t);
            return m;
        }

        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts) MeshEditor.Append(m, p);
            return m;
        }

        // a body with an opening in its top, and below it a tub without a lid that does not quite reach up to it, eg the cockpit of an airplane
        static DMesh3 Cockpit(bool opening) => Join(Without(Box(Vector3d.Zero, 10 * Vector3d.One), p => opening && p.z > 9.99 && Math.Abs(p.x - 5) < 3 && Math.Abs(p.y - 5) < 3),
            Without(Box(new Vector3d(2.5, 2.5, 4), new Vector3d(7.5, 7.5, 9.9), true), p => p.z > 9.89));

        // the outer wall of a disk and the walls of two holes, all without the flat faces
        static DMesh3 Disk(double recess)
        {
            DMesh3 wall(double x, double radius, double z0, double z1, bool inward)
            {
                var m = new DMesh3();
                const int n = 32;
                for (int i = 0; i < 2 * n; ++i)
                    m.AppendVertex(new Vector3d(x + radius * Math.Cos(Math.PI * (i / 2) / (n / 2)), radius * Math.Sin(Math.PI * (i / 2) / (n / 2)), i % 2 == 0 ? z0 : z1));
                for (int i = 0; i < n; ++i) {
                    int a = 2 * i, b = 2 * ((i + 1) % n);
                    m.AppendTriangle(a, b, b + 1);
                    m.AppendTriangle(a, b + 1, a + 1);
                }
                if (inward) m.ReverseOrientation();
                return m;
            }
            return Join(wall(0, 10, 0, 4, false), wall(-4.5, 2, recess, 4 - recess, true), wall(4.5, 2, recess, 4 - recess, true));
        }

        [Fact]
        public void AnOpenTubThatGetsALid_IsReported()
        {
            foreach (Similarity sim in Similarity.All()) {
                var r = new MeshRobustRepair(Invariance.Transformed(Cockpit(true), sim));
                Assert.True(r.Apply(), r.ResultReason);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
                Assert.Equal(1, r.DoubtfulHollowSpaces);
                Assert.Equal(Unclear, r.ResultLosses);
                // (computed twice, the second time with nothing to report)
                r.MarkLostSurface = false;
                Assert.True(r.Apply());
                Assert.Equal((0, MeshRobustRepair.Losses.None), (r.DoubtfulHollowSpaces, r.ResultLosses));
            }
        }

        // the same tub in a body without the opening: nobody could look into it
        [Fact]
        public void ASpaceThatWasClosedOff_IsNot()
        {
            var r = new MeshRobustRepair(Cockpit(false));
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(1000 - 25 * 5.9, Invariance.Volume(r.Mesh), 6);
            Assert.Equal((0, MeshRobustRepair.Losses.None), (r.DoubtfulHollowSpaces, r.ResultLosses));
        }

        // #4698, #4699: a solid inside a shell with 7 of 12 triangles turned: the shell counts as turned, the solid then as a hollow space
        [Theory]
        [InlineData(0, 0)]
        [InlineData(5, 0)]      // (most of the shell runs outward: two solids)
        [InlineData(7, 1)]
        [InlineData(10, 1)]
        [InlineData(12, 0)]     // (all of it runs inward: the file is inside out)
        public void ASolidInAShellWithTurnedTriangles_IsDoubtful(int turned, int doubtful)
        {
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 shell = Box(Vector3d.Zero, 2 * Vector3d.One, false, 2);
                foreach (int t in shell.TriangleIndices().Take(turned).ToArray()) shell.ReverseTriOrientation(t);
                DMesh3 m = Invariance.Transformed(Join(shell, Box(0.5 * Vector3d.One, 1.5 * Vector3d.One, false, 2)), sim);
                var robust = new MeshRobustRepair(new DMesh3(m));
                Assert.True(robust.Apply(), robust.ResultReason);
                Assert.Equal((doubtful, doubtful > 0 ? Unclear : MeshRobustRepair.Losses.None), (robust.DoubtfulHollowSpaces, robust.ResultLosses));
                var auto = new MeshAutoRepair(new DMesh3(m));
                Assert.True(auto.Apply());
                Assert.Equal(doubtful, auto.DoubtfulHollowSpaces);
            }
        }

        [Fact]
        public void ThroughHolesOfADiskWithoutFaces_AreDoubtful()
        {
            foreach (Similarity sim in Similarity.All()) {
                var r = new MeshAutoRepair(Invariance.Transformed(Disk(0.01), sim));
                Assert.True(r.Apply());
                Assert.Equal((2, 2), (r.KeptHollowSpaces, r.DoubtfulHollowSpaces));
            }
            // (with the faces they are holes)
            var closed = new MeshAutoRepair(Join(Box(Vector3d.Zero, 10 * Vector3d.One), Box(3 * Vector3d.One, 6 * Vector3d.One, true)));
            Assert.True(closed.Apply());
            Assert.Equal((1, 0), (closed.KeptHollowSpaces, closed.DoubtfulHollowSpaces));
        }
    }
}
