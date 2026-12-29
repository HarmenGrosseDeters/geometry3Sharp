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

        static DMesh3 OpenInsideOut(Vector3d center, double half, int missing)
        {
            DMesh3 open = Box(center, half);
            open.RemoveTriangle(missing, true, false);
            open.ReverseOrientation();
            return open;
        }

        // a box of side 1, with or without a hollow space of side 0.4, beside an inside-out box of side 3 that lacks a triangle
        static DMesh3 Scene(int missing, bool hollow, double bigAt = 5)
        {
            DMesh3 mesh = Box(Vector3d.Zero, 0.5);
            if (hollow) {
                DMesh3 space = Box(Vector3d.Zero, 0.2);
                space.ReverseOrientation();
                MeshEditor.Append(mesh, space);
            }
            MeshEditor.Append(mesh, OpenInsideOut(new Vector3d(bigAt, 0, 0), 1.5, missing));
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

        // a gap of 0.5: turned, the boxes around the two parts overlap
        [Fact]
        public void OrientedCopy_KeepsTheClosedPartCloseBy_InEveryFrame()
        {
            DMesh3 input = Scene(3, false, 2.5);
            var inBig = new Vector3d(2.6, 0.2, 0.1);
            foreach (double degrees in new[] { 20.0, 45.0 }) {
                var turned = new DMesh3(input);
                Quaterniond q = Quaterniond.AxisAngleD(Vector3d.AxisZ, degrees);
                MeshTransforms.Rotate(turned, Vector3d.Zero, q);
                var tree = new DMeshAABBTree3(WindingContouring.OrientedCopy(turned), true);
                Assert.True(tree.WindingNumber(q * InWall) > 0.9, "turned " + degrees);
                Assert.True(tree.WindingNumber(q * inBig) > 0.5, "turned " + degrees);
            }
            foreach (Similarity sim in Similarity.All())
                Assert.True(new DMeshAABBTree3(WindingContouring.OrientedCopy(Invariance.Transformed(input, sim)), true)
                    .WindingNumber(sim.Apply(InWall)) > 0.9, sim.Name);
        }

        [Fact]
        public void OrientedCopy_KeepsAClosedPartBetweenTwoOpenOnes()
        {
            DMesh3 input = Scene(3, false);
            MeshEditor.Append(input, OpenInsideOut(new Vector3d(-5, 0, 0), 1.5, 2));

            var tree = new DMeshAABBTree3(WindingContouring.OrientedCopy(input), true);

            Assert.True(tree.WindingNumber(Middle) > 0.9);
            Assert.True(tree.WindingNumber(InBig) > 0.5);
            Assert.True(tree.WindingNumber(new Vector3d(-5.1, 0.2, 0.1)) > 0.5);
        }

        // an inside-out file: the open box runs inward, and the hollow space in it outward
        [Fact]
        public void OrientedCopy_AHollowInTheOpenPart_StaysHollow()
        {
            DMesh3 input = OpenInsideOut(Vector3d.Zero, 1.5, 3);
            MeshEditor.Append(input, Box(Vector3d.Zero, 0.5));

            var tree = new DMeshAABBTree3(WindingContouring.OrientedCopy(input), true);

            Assert.Equal(0, tree.WindingNumber(Middle), 0.2);
            Assert.True(tree.WindingNumber(new Vector3d(1.0, 0.1, 0.05)) > 0.5);
        }

        // the measure turns its reference the same way: the right result matches it, and in an inside-out file the closed part is still turned
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Fidelity_TurnsTheReferenceLikeTheSolid(bool closedPartInwardToo)
        {
            DMesh3 reference = Box(Vector3d.Zero, 0.5);
            if (closedPartInwardToo)
                reference.ReverseOrientation();
            MeshEditor.Append(reference, OpenInsideOut(new Vector3d(5, 0, 0), 1.5, 3));
            DMesh3 right = Box(Vector3d.Zero, 0.5);
            MeshEditor.Append(right, Box(new Vector3d(5, 0, 0), 1.5));

            var metrics = new MeshFidelityMetrics(reference, right);
            Assert.True(metrics.Compute());

            Assert.True(metrics.VolumeIoU > 0.99, "VolumeIoU " + metrics.VolumeIoU);
        }

        // the closed group is judged by its volume as a whole: the hollow space alone runs inward
        [Fact]
        public void Fidelity_KeepsACorrectSolidWithItsHollowSpace()
        {
            DMesh3 reference = Scene(3, true);
            DMesh3 filled = Box(Vector3d.Zero, 0.5);
            MeshEditor.Append(filled, Box(new Vector3d(5, 0, 0), 1.5));
            DMesh3 right = Box(Vector3d.Zero, 0.5);
            DMesh3 space = Box(Vector3d.Zero, 0.2);
            space.ReverseOrientation();
            MeshEditor.Append(right, space);
            MeshEditor.Append(right, Box(new Vector3d(5, 0, 0), 1.5));

            var metrics = new MeshFidelityMetrics(reference, right);
            Assert.True(metrics.Compute());
            var other = new MeshFidelityMetrics(reference, filled);
            Assert.True(other.Compute());

            Assert.True(metrics.VolumeIoU > 0.999, "VolumeIoU " + metrics.VolumeIoU);
            Assert.True(other.VolumeIoU < metrics.VolumeIoU, "filled " + other.VolumeIoU);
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
