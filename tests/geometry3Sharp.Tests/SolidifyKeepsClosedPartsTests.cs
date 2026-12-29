using g3;
using System.Linq;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // Part of #3947: an inside-out open part decides that the mesh is inside out as a whole. A closed part that stands apart from the open
    // ones is oriented for its nesting already; turning it with the rest lost it from the solid, without a mark
    public class SolidifyKeepsClosedPartsTests
    {
        static DMesh3 Box(Vector3d center, double half)
        {
            var g = new TrivialBox3Generator { Box = new Box3d(center, half * Vector3d.One) };
            g.Generate();
            return g.MakeDMesh();
        }

        // a box of side 1, with or without a hollow space of side 0.4, beside an inside-out box of side 3 that lacks a triangle
        static DMesh3 Scene(int missing, bool hollow)
        {
            DMesh3 mesh = Box(Vector3d.Zero, 0.5);
            if (hollow) {
                DMesh3 space = Box(Vector3d.Zero, 0.2);
                space.ReverseOrientation();
                MeshEditor.Append(mesh, space);
            }
            DMesh3 open = Box(new Vector3d(5, 0, 0), 1.5);
            open.RemoveTriangle(missing, true, false);
            open.ReverseOrientation();
            MeshEditor.Append(mesh, open);
            return mesh;
        }

        static readonly Vector3d InWall = new Vector3d(0.35, 0.1, 0.05), Middle = new Vector3d(0.05, 0.03, 0.02), InBig = new Vector3d(5.1, 0.2, 0.1);

        [Theory]
        [InlineData(0, false)]
        [InlineData(3, false)]
        [InlineData(7, false)]
        [InlineData(3, true)]
        public void OrientedCopy_KeepsTheClosedPart(int missing, bool hollow)
        {
            DMesh3 input = Scene(missing, hollow);
            foreach (Similarity sim in Similarity.All()) {
                var tree = new DMeshAABBTree3(WindingContouring.OrientedCopy(Invariance.Transformed(input, sim)), true);
                Assert.True(tree.WindingNumber(sim.Apply(InWall)) > 0.9, sim.Name);
                Assert.Equal(hollow ? 0 : 1, tree.WindingNumber(sim.Apply(Middle)), 0.1);
                Assert.True(tree.WindingNumber(sim.Apply(InBig)) > 0.5, sim.Name);
            }
        }

        [Fact]
        public void Solidify_KeepsTheClosedPart()
        {
            var solidify = new MeshWindingNumberSolidify(Scene(3, false)) { CellSize = 0.25 };

            Assert.True(solidify.Compute());

            Assert.True(solidify.Result.IsClosed());
            var tree = new DMeshAABBTree3(solidify.Result, true);
            Assert.True(tree.WindingNumber(Middle) > 0.9);
            Assert.True(tree.WindingNumber(InBig) > 0.9);
            double volume = MeshMeasurements.VolumeArea(solidify.Result, solidify.Result.TriangleIndices(), solidify.Result.GetVertex).x;
            Assert.InRange(volume, 27.5, 28.5);
        }
    }
}
