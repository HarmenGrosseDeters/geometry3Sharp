using System;
using g3;
using gs;
using Xunit;

namespace g3.tests
{
    // MeshAutoRepair's final short edge collapse (1e-6 of the diagonal) took up to 24 % of the volume of a plate hardly
    // thicker than that length (#3423)
    public class MeshAutoRepairThinVolumeTests
    {
        // an intact plate of 12 x t x 6 with 8 x 8 cells per face, so its edges across the thickness are t / 8
        static DMesh3 Plate(double thicknessOverDiagonal, int cells = 8)
        {
            var size = new Vector3d(12, thicknessOverDiagonal * Math.Sqrt(180), 6);
            DMesh3 m = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, 0.5 * size), EdgeVertices = cells + 1 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            return new DMesh3(m, false, MeshComponents.None);
        }

        static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

        [Theory]
        [InlineData(7e-6)]
        [InlineData(1e-6)]
        [InlineData(1e-7)]
        public void ThinPlateKeepsItsVolume(double thickness)
        {
            DMesh3 input = Plate(thickness);
            double volume = Volume(input);
            var repair = new MeshAutoRepair(new DMesh3(input, true)) { PostRepairCleanup = false };
            Assert.True(repair.Apply());
            Assert.True(repair.Mesh.IsClosed());
            Assert.InRange(Volume(repair.Mesh) / volume, 1 - 1.001e-4, 1 + 1.001e-4);
        }

        // the budget is for all collapses together: with 32 cells each one is below it, their sum is not
        [Fact]
        public void ManySmallChangesStayInTheBudget()
        {
            DMesh3 input = Plate(7e-6, 32);
            var repair = new MeshAutoRepair(new DMesh3(input, true)) { PostRepairCleanup = false };
            Assert.True(repair.Apply());
            Assert.InRange(Volume(repair.Mesh) / Volume(input), 1 - 1.001e-4, 1 + 1.001e-4);
        }

        // short edges that hold no volume are collapsed as before
        [Fact]
        public void FlatShortEdgesStillCollapse()
        {
            DMesh3 input = Plate(1e-6);
            var repair = new MeshAutoRepair(new DMesh3(input, true)) { PostRepairCleanup = false };
            Assert.True(repair.Apply());
            Assert.InRange(repair.Mesh.TriangleCount, 1, input.TriangleCount - 100);
        }

        // a length set by the caller, and the Absolute mode, collapse every shorter edge
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void SetLengthAndAbsoluteModeAreUnchanged(bool absolute)
        {
            DMesh3 input = Plate(1e-7);
            var repair = new MeshAutoRepair(new DMesh3(input, true)) { PostRepairCleanup = false };
            if (absolute)
                repair.ToleranceMode = MeshAutoRepair.ToleranceModes.Absolute;
            else
                repair.MinEdgeLengthTol = 2e-5;
            Assert.True(repair.Apply());
            Assert.True(Volume(repair.Mesh) < 0.9 * Volume(input), $"{Volume(repair.Mesh) / Volume(input)}");
        }

        // the budget is per part: a large box beside the plate does not pay for it
        [Fact]
        public void EachPartKeepsItsOwnVolume()
        {
            DMesh3 input = Plate(1e-6);
            double plate = Volume(input);
            var box = new GridBox3Generator { Box = new Box3d(new Vector3d(0, 8, 0), 3 * Vector3d.One), EdgeVertices = 2 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(box).Apply();
            MeshEditor.Append(input, box);
            double both = Volume(input);
            var repair = new MeshAutoRepair(new DMesh3(input, true)) { PostRepairCleanup = false };
            Assert.True(repair.Apply());
            Assert.InRange(Volume(repair.Mesh), both - 1.001e-4 * plate - 1e-9 * both, both + 1.001e-4 * plate + 1e-9 * both);
        }

        // a speck of the size of that length is collapsed as before, here to fewer triangles
        [Fact]
        public void SpecksAreNotHeld()
        {
            var box = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, 3 * Vector3d.One), EdgeVertices = 17 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(box).Apply();
            var speck = new GridBox3Generator { Box = new Box3d(new Vector3d(0, 8, 0), 2e-5 * Vector3d.One), EdgeVertices = 9 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(speck).Apply();
            var input = new DMesh3(box, false, MeshComponents.None);
            MeshEditor.Append(input, speck);
            var repair = new MeshAutoRepair(new DMesh3(input, true)) { PostRepairCleanup = false };
            Assert.True(repair.Apply());
            // (the same length set by the caller holds no volume)
            var unheld = new MeshAutoRepair(new DMesh3(input, true)) { PostRepairCleanup = false, MinEdgeLengthTol = repair.EffectiveMinEdgeLength };
            Assert.True(unheld.Apply());
            Assert.Equal(unheld.Mesh.TriangleCount, repair.Mesh.TriangleCount);
            Assert.True(repair.Mesh.TriangleCount < input.TriangleCount - 500, $"{input.TriangleCount} {repair.Mesh.TriangleCount}");
        }

        [Fact]
        public void PowerOfTwoScalesGiveTheSameResult()
        {
            DMesh3 input = Plate(1e-6);
            var reference = new MeshAutoRepair(new DMesh3(input, true)) { PostRepairCleanup = false };
            Assert.True(reference.Apply());
            foreach (double scale in new[] { 1.0 / 1024, 1024.0 }) {
                var moved = new DMesh3(input, true);
                foreach (int v in moved.VertexIndices())
                    moved.SetVertex(v, scale * moved.GetVertex(v));
                var repair = new MeshAutoRepair(moved) { PostRepairCleanup = false };
                Assert.True(repair.Apply());
                Assert.Equal(reference.Mesh.TriangleCount, repair.Mesh.TriangleCount);
                Assert.Equal(reference.Mesh.VertexCount, repair.Mesh.VertexCount);
                foreach (int v in reference.Mesh.VertexIndices())
                    Assert.Equal(scale * reference.Mesh.GetVertex(v), repair.Mesh.GetVertex(v));
            }
        }
    }
}
