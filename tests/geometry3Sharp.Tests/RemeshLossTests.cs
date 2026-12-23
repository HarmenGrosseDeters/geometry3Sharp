using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> RemeshLoss (#3454): a remesh result that lost part of the input is marked, although it is a clean mesh </summary>
    public class RemeshLossTests
    {
        const double Edge = 0.05;

        // the unit square of the given thickness as a closed box, 24 x 24 cells
        static DMesh3 Plate(double thickness, double size = 1, int cells = 24)
        {
            var g = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(size / 2, size / 2, thickness / 2)), EdgeVertices = cells + 1, NoSharedVertices = false };
            g.Generate();
            return g.MakeDMesh();
        }

        static GuardedRemeshStatus Remesh(DMesh3 input, bool features, bool redo, double edge, out DMesh3 result, out GuardedRemeshReport report)
        {
            result = new DMesh3(input);
            return GuardedRemesh.Run(result, m => {
                var r = new Remesher(m) { SmoothSpeedT = 0.5 };
                r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                if (features) MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
                r.SetTargetEdgeLength(edge);
                return r;
            }, r => { for (int k = 0; k < 7; ++k) r.BasicRemeshPass(); }, 0, GuardedRemesh.DefaultMaxRerunWork, redo, out long _, out report);
        }

        [Theory]
        [InlineData(0.4, false)]
        [InlineData(0.4, true)]
        [InlineData(0.8, false)]
        public void ThinPlateWithoutFeatures_IsMarked_WithFeaturesNot(double thickness, bool redo)
        {
            DMesh3 plate = Plate(thickness * Edge);
            Remesh(plate, false, redo, Edge, out DMesh3 eaten, out GuardedRemeshReport report);
            Assert.True(report.Loss.SurfaceLost);
            Assert.True(report.Loss.InputDistanceFound > 1.5 * Edge, $"{report.Loss.InputDistanceFound / Edge}");
            Assert.Equal(Invariance.Volume(eaten) / Invariance.Volume(plate), report.Loss.VolumeRatio, 9);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(eaten, true));      // (nothing else reports it)

            Remesh(plate, true, redo, Edge, out DMesh3 _, out report);
            Assert.False(report.Loss.SurfaceLost);
            Assert.True(report.Loss.InputDistanceFound < 0.1 * Edge && Math.Abs(report.Loss.VolumeRatio - 1) < 1e-6);
        }

        /// <summary> the volume is a second number: a plate of half the thickness is nowhere far from the input </summary>
        [Theory]
        [InlineData(0.5, true)]
        [InlineData(0.74, true)]
        [InlineData(0.76, false)]
        [InlineData(1.24, false)]
        [InlineData(1.26, true)]
        public void VolumeChange_IsMarked_WhereTheDistanceIsSmall(double factor, bool lost)
        {
            RemeshLoss loss = RemeshLoss.Compute(Plate(0.4 * Edge), Plate(factor * 0.4 * Edge), Edge);
            Assert.True(loss.InputDistanceFound < 0.3 * Edge);
            Assert.Equal(factor, loss.VolumeRatio, 9);
            Assert.Equal(lost, loss.SurfaceLost);
        }

        /// <summary> the distance holds between the vertices and centres of the input's triangles: a narrow pit in the result away from all of them </summary>
        [Fact]
        public void PitBetweenTheTestPoints_IsFound()
        {
            DMesh3 box = Plate(1, 1, 1), result = Plate(1, 1, 40);
            var pit = new Vector2d(0.25, 0.05);
            foreach (int v in result.VertexIndices().ToArray()) {
                Vector3d p = result.GetVertex(v);
                if (p.z > 0.499 && p.xy.Distance(pit) < 0.08) result.SetVertex(v, p - new Vector3d(0, 0, 0.5));
            }
            foreach (Vector3d p in box.Vertices().Concat(box.TriangleIndices().Select(t => box.GetTriCentroid(t))))
                Assert.True(new Vector3d(p.x, p.y, 0).Distance(new Vector3d(pit.x, pit.y, 0)) > 0.085);
            RemeshLoss loss = RemeshLoss.Compute(box, result, 0.03);
            Assert.True(loss.SurfaceLost && loss.InputDistanceFound > 0.045, $"{loss.InputDistanceFound}");
            Assert.True(Math.Abs(loss.VolumeRatio - 1) < 0.05);
        }

        [Fact]
        public void LimitIsOneTargetEdgeLength()
        {
            DMesh3 input = Plate(1), moved = new DMesh3(input);
            MeshTransforms.Translate(moved, new Vector3d(0.1, 0, 0));
            Assert.True(RemeshLoss.Compute(input, moved, 0.099).SurfaceLost);
            RemeshLoss loss = RemeshLoss.Compute(input, moved, 0.107);
            Assert.False(loss.SurfaceLost);
            Assert.Equal(0.1, loss.InputDistanceFound, 12);
            Assert.Equal(1, loss.VolumeRatio, 12);
        }

        /// <summary> a coarse input under a fine result: large triangles are shown to be near it, and one missing piece of an edge length and more is found </summary>
        [Fact]
        public void LargeInputTriangles_AreCheckedToTheEdgeLength()
        {
            DMesh3 box = Plate(1, 1, 1), fine = Plate(1, 1, 60);
            Assert.False(RemeshLoss.Compute(box, fine, 0.02).SurfaceLost);
            var hole = new DMesh3(fine);
            foreach (int t in hole.TriangleIndices().ToArray()) {
                Vector3d c = hole.GetTriCentroid(t);
                if (c.z > 0.499 && c.xy.Distance(new Vector2d(0.21, 0.07)) < 0.06) hole.RemoveTriangle(t);
            }
            RemeshLoss loss = RemeshLoss.Compute(box, hole, 0.02);
            Assert.True(loss.SurfaceLost && loss.InputDistanceFound > 0.035 && loss.InputDistanceFound < 0.07, $"{loss.InputDistanceFound}");
            Assert.False(RemeshLoss.Compute(box, hole, 0.08).SurfaceLost);
        }

        /// <summary> a vertex without triangles is no surface; a triangle that is not finite cannot be judged, and is marked </summary>
        [Fact]
        public void InputWithAStrayOrABrokenVertex()
        {
            DMesh3 box = Plate(1), stray = new DMesh3(box);
            stray.AppendVertex(new Vector3d(50, 0, 0));
            RemeshLoss loss = RemeshLoss.Compute(stray, box, Edge);
            Assert.True(!loss.SurfaceLost && loss.InputDistanceFound == 0);
            foreach (double bad in new[] { double.NaN, double.PositiveInfinity }) {
                var broken = new DMesh3(box);
                broken.SetVertex(broken.VertexIndices().First(), new Vector3d(bad, 0, 0));
                loss = RemeshLoss.Compute(broken, box, Edge);
                Assert.True(loss.SurfaceLost && double.IsNaN(loss.InputDistanceFound), $"{bad}: {loss.InputDistanceFound}");
            }
        }

        /// <summary> the direction is from the input to the result: more surface in the result is no loss </summary>
        [Fact]
        public void OpenAndEmptyMeshes()
        {
            DMesh3 box = Plate(1), half = new DMesh3(box);
            foreach (int t in half.TriangleIndices().ToArray())
                if (half.GetTriCentroid(t).x > 0) half.RemoveTriangle(t);
            RemeshLoss lost = RemeshLoss.Compute(box, half, Edge), more = RemeshLoss.Compute(half, box, Edge);
            Assert.True(lost.SurfaceLost && lost.InputDistanceFound > 0.4 && double.IsNaN(lost.VolumeRatio));
            Assert.True(!more.SurfaceLost && more.InputDistanceFound < 1e-6 * Edge && double.IsNaN(more.VolumeRatio));

            RemeshLoss gone = RemeshLoss.Compute(box, new DMesh3(), Edge);
            Assert.True(gone.SurfaceLost && double.IsPositiveInfinity(gone.InputDistanceFound));
            Assert.False(RemeshLoss.Compute(new DMesh3(), new DMesh3(), Edge).SurfaceLost);

            var broken = new DMesh3(box);
            broken.SetVertex(0, new Vector3d(double.NaN, 0, 0));
            RemeshLoss unknown = RemeshLoss.Compute(box, broken, Edge);
            Assert.True(unknown.SurfaceLost && double.IsNaN(unknown.InputDistanceFound));

            Assert.Throws<ArgumentNullException>(() => RemeshLoss.Compute(null, box, Edge));
            Assert.Throws<ArgumentNullException>(() => RemeshLoss.Compute(box, null, Edge));
            foreach (double bad in new[] { 0, -1, double.NaN, double.PositiveInfinity })
                Assert.Throws<ArgumentOutOfRangeException>(() => RemeshLoss.Compute(box, box, bad));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SameUnderSimilarity_AndRepeated(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 input = Plate(0.4 * Edge), result = Plate(0.3 * Edge, 0.8, 10);
            RemeshLoss one = RemeshLoss.Compute(input, result, Edge);
            DMesh3 a = Invariance.Transformed(input, s), b = Invariance.Transformed(result, s);
            RemeshLoss loss = RemeshLoss.Compute(a, b, s.ApplyLength(Edge)), again = RemeshLoss.Compute(a, b, s.ApplyLength(Edge));
            Assert.Equal(loss, again);
            Assert.True(one.SurfaceLost && loss.SurfaceLost);
            if (s == Similarity.Identity || s == Similarity.Pow2Small || s == Similarity.Pow2Large) {
                Assert.Equal(s.ApplyLength(one.InputDistanceFound), loss.InputDistanceFound);
                Assert.Equal(one.VolumeRatio, loss.VolumeRatio);
            }
            Assert.InRange(loss.InputDistanceFound / s.ApplyLength(1), one.InputDistanceFound - 0.051 * Edge, one.InputDistanceFound + 0.051 * Edge);
            Assert.Equal(0.48, loss.VolumeRatio, 4);
        }
    }
}
