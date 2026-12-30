using System;
using System.Linq;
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

        // the cleanup step, when switched on, took 13 to 23 % of such a plate, and 8 % of a box through a flip against a fold
        [Theory]
        [InlineData(2e-3)]
        [InlineData(1e-4)]
        [InlineData(7e-6)]
        [InlineData(1e-7)]
        public void TheCleanupStepKeepsTheVolume(double thickness)
        {
            DMesh3 input = Plate(thickness);
            var repair = new MeshAutoRepair(new DMesh3(input, true)) { PostRepairCleanup = true };
            Assert.True(repair.Apply());
            Assert.True(repair.Mesh.IsClosed());
            Assert.False(repair.ResultSelfIntersects);
            Assert.InRange(Volume(repair.Mesh) / Volume(input), 1 - 2.001e-4, 1 + 2.001e-4);     // (the short edges and the cleanup: 1e-4 each)
        }

        static DMesh3 Repaired(DMesh3 m)
        {
            var repair = new MeshAutoRepair(new DMesh3(m));
            Assert.True(repair.Apply());
            return repair.Mesh;
        }

        // a box with small, partly flat triangles (found by the review of PR 4462): a flip against a fold took 8 % of its volume
        [Fact]
        public void AFlipAgainstAFoldKeepsTheVolume()
        {
            double[] v = {
                0, 0, 0, 0.062922330701451895, 0.7348734483250714, 0.65267397013932427, -0.062449446484100356, 0.69886360070561848, 0.44779507366983151,
                -0.1253717771855522, -0.036009847619452799, -0.20487889646949281, -0.71013613262184072, 0.50734472072720371, -0.45775063299258928,
                -0.64721380192038869, 1.2422181690522751, 0.1949233371467351, -0.77258557910594094, 1.2062083214328221, -0.0099555593227576254,
                -0.83550790980739276, 0.4713348731077508, -0.66262952946208198, -0.74121836473051106, 0.85661203495328919, -0.23381221766714866,
                -0.74143915255708381, 0.85683714238175857, -0.23389740492648259, -0.74138348944522003, 0.85681337606337893, -0.23384917512812958,
                -0.74123178902692755, 0.85674860497317706, -0.23371773295144671 };
            int[] f = { 0,2,1, 0,3,2, 0,1,5, 0,5,4, 1,2,6, 1,6,5, 2,3,7, 2,7,6, 3,0,4, 3,4,7, 4,10,9, 4,5,10, 5,11,10, 5,6,11, 6,8,11, 6,7,8, 7,9,8, 7,4,9, 11,8,9, 11,9,10 };
            var m = new DMesh3();
            for (int i = 0; i < v.Length; i += 3)
                m.AppendVertex(new Vector3d(v[i], v[i + 1], v[i + 2]));
            for (int i = 0; i < f.Length; i += 3)
                m.AppendTriangle(f[i], f[i + 1], f[i + 2]);
            // as it is, and in 399 turned and slightly moved copies: without the distance limit for flips against a fold 18 of them lose volume
            var rng = new Random(1);
            for (int k = 0; k < 400; ++k) {
                var copy = new DMesh3(m);
                double jitter = k < 100 ? 0 : k < 200 ? 1e-12 : k < 300 ? 1e-6 : 1e-3;
                var axis = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5).Normalized;
                var turn = Quaterniond.AxisAngleD(axis, k == 0 ? 0 : 360 * rng.NextDouble());
                foreach (int vid in copy.VertexIndices())
                    copy.SetVertex(vid, turn * copy.GetVertex(vid) + jitter * new Vector3d(rng.NextDouble(), rng.NextDouble(), rng.NextDouble()));
                double volume = Volume(Repaired(copy));
                var repair = new MeshAutoRepair(new DMesh3(copy)) { PostRepairCleanup = true };
                Assert.True(repair.Apply());
                Assert.True(repair.Mesh.IsClosed());
                double result = Volume(repair.Mesh);
                Assert.True(Math.Abs(result - volume) <= 1.001e-4 * Math.Abs(volume), $"copy {k}: {result / volume}");
            }
        }

        // a flat sheet stored with both sides is closed and has no volume; turned, its measured volume is rounding noise, which allowed no
        // collapse at all (155 triangles without area stayed, not 6)
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ATurnedTwoSidedSheetIsRepairedAsALevelOne(bool cleanup)
        {
            DMesh3 level = TwoSidedSheet();
            var turned = new DMesh3(level, true);
            var turn = new Quaterniond(1, 2, 3, 4);
            turn.Normalize();
            foreach (int v in turned.VertexIndices())
                turned.SetVertex(v, turn * turned.GetVertex(v));
            var flat = new MeshAutoRepair(new DMesh3(level, true)) { PostRepairCleanup = cleanup };
            var other = new MeshAutoRepair(turned) { PostRepairCleanup = cleanup };
            Assert.True(flat.Apply());
            Assert.True(other.Apply());
            Assert.True(Degenerate(other.Mesh) <= Degenerate(flat.Mesh) + 3, $"{Degenerate(level)}: {Degenerate(flat.Mesh)} {Degenerate(other.Mesh)}");
            Assert.True(Degenerate(other.Mesh) < 30, $"{Degenerate(other.Mesh)}");
        }

        static int Degenerate(DMesh3 m)
        {
            int n = 0;
            double limit = 1e-12 * m.CachedBounds.DiagonalLength * m.CachedBounds.DiagonalLength;
            foreach (int t in m.TriangleIndices())
                if (m.GetTriArea(t) <= limit)
                    ++n;
            return n;
        }

        // a box without thickness, merged: both sides of a 10 x 6 sheet, 12 of its edges split near an end or in the middle
        static DMesh3 TwoSidedSheet()
        {
            DMesh3 m = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(5, 0, 3)), EdgeVertices = 6 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            m = new DMesh3(m, true, MeshComponents.None);
            var r = new Random(6);
            var edges = new System.Collections.Generic.List<int>(m.EdgeIndices());
            for (int k = 0; k < 12; ++k) {
                DMesh3.EdgeSplitInfo info;
                m.SplitEdge(edges[k], out info, r.Next(2) == 0 ? 1e-7 : .5);
            }
            return m;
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

        // a speck of the size of that length loses its short edges, but keeps its volume (#4676: it was collapsed to nearly nothing without a word)
        [Fact]
        public void SpecksLoseEdgesButNoVolume()
        {
            var box = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, 3 * Vector3d.One), EdgeVertices = 17 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(box).Apply();
            var speck = new GridBox3Generator { Box = new Box3d(new Vector3d(0, 8, 0), 2e-5 * Vector3d.One), EdgeVertices = 9 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(speck).Apply();
            var input = new DMesh3(box, false, MeshComponents.None);
            MeshEditor.Append(input, speck);
            var repair = new MeshAutoRepair(new DMesh3(input, true)) { PostRepairCleanup = false };
            Assert.True(repair.Apply());
            Assert.True(repair.Mesh.TriangleCount < input.TriangleCount - 500, $"{input.TriangleCount} {repair.Mesh.TriangleCount}");
            var kept = new MeshConnectedComponents(repair.Mesh);
            kept.FindConnectedT();
            Assert.Equal(2, kept.Count);
            double was = Volume(speck), now = Volume(new DSubmesh3(repair.Mesh, kept.Components.OrderBy(c => c.Indices.Length).First().Indices).SubMesh);
            Assert.InRange(now, was * (1 - 1.01e-4), was * (1 + 1.01e-4));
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
