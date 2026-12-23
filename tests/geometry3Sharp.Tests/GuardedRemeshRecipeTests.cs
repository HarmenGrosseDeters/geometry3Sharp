using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> GuardedRemesh.Remesh (#3454): the recipe that keeps thin walls, as one call </summary>
    public class GuardedRemeshRecipeTests
    {
        const double Edge = 0.05;

        // the unit square of the given thickness as a closed box
        static DMesh3 Plate(double thickness, int cells = 24)
        {
            var g = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.5, thickness / 2)), EdgeVertices = cells + 1, NoSharedVertices = false };
            g.Generate();
            return g.MakeDMesh();
        }

        // a closed round rod of length 1
        static DMesh3 Rod(double radius, int slices, int rings = 20)
        {
            var m = new DMesh3();
            for (int k = 0; k <= rings; ++k)
                for (int i = 0; i < slices; ++i) {
                    double a = 2 * Math.PI * i / slices;
                    m.AppendVertex(new Vector3d(radius * Math.Cos(a), radius * Math.Sin(a), (double)k / rings));
                }
            int bottom = m.AppendVertex(Vector3d.Zero), top = m.AppendVertex(new Vector3d(0, 0, 1));
            for (int i = 0; i < slices; ++i) {
                int j = (i + 1) % slices, last = rings * slices;
                for (int k = 0; k < rings; ++k) {
                    int o = k * slices;
                    m.AppendTriangle(o + i, o + j, o + slices + j);
                    m.AppendTriangle(o + i, o + slices + j, o + slices + i);
                }
                m.AppendTriangle(bottom, j, i);
                m.AppendTriangle(top, last + i, last + j);
            }
            return m;
        }

        // the recipe with the general call, every setting spelled out
        static DMesh3 ByHand(DMesh3 input, double edge, int passes, double creaseAngle)
        {
            var result = new DMesh3(input);
            GuardedRemesh.Run(result, m => {
                var r = new Remesher(m) { SmoothSpeedT = 0.5, KeepNarrowGaps = true };
                r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                MeshConstraintUtil.PreserveBoundaryAndFeatures(r, creaseAngle);
                r.SetTargetEdgeLength(edge);
                return r;
            }, r => { for (int k = 0; k < passes; ++k) r.BasicRemeshPass(); });
            return result;
        }

        /// <summary> a plain Remesher keeps 0.49 to 0.82 of these plates </summary>
        [Theory]
        [InlineData(0.2)]
        [InlineData(0.4)]
        [InlineData(0.8)]
        public void ThinPlate_IsKept(double thickness)
        {
            DMesh3 plate = Plate(thickness * Edge), result = new DMesh3(plate);
            GuardedRemesh.Remesh(result, Edge, out GuardedRemeshReport report);
            Assert.True(result.TriangleCount < plate.TriangleCount / 2, $"{result.TriangleCount}");      // (it was remeshed)
            Assert.InRange(Invariance.Volume(result) / Invariance.Volume(plate), 1 - 1e-6, 1 + 1e-6);
            Assert.True(!report.Loss.SurfaceLost && report.Loss.InputDistanceFound < 0.1 * Edge);
            Assert.True(result.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(result, true));
        }

        /// <summary> the call is the documented recipe, bit for bit, on a rod whose bends and rims make every setting matter </summary>
        [Theory]
        [InlineData(14, 7, 30)]
        [InlineData(10, 7, 30)]     // (its sides meet at 36 degrees: held)
        [InlineData(14, 3, 30)]
        [InlineData(14, 7, 100)]
        public void SameAsTheRecipeByHand(int slices, int passes, double creaseAngle)
        {
            DMesh3 input = Rod(0.1, slices), result = new DMesh3(input);
            if (passes == 7 && creaseAngle == 30) GuardedRemesh.Remesh(result, 0.06, out GuardedRemeshReport _);
            else GuardedRemesh.Remesh(result, 0.06, out GuardedRemeshReport _, passes, creaseAngle);
            Assert.Equal("", Invariance.Difference(ByHand(input, 0.06, passes, creaseAngle), result));
            Assert.NotEqual("", Invariance.Difference(ByHand(input, 0.06, passes + 1, creaseAngle), result));
        }

        /// <summary> a round rod far thinner than an edge has no sharp side to hold: what it loses is reported (0.61 of the volume is left) </summary>
        [Fact]
        public void RodThinnerThanAnEdge_IsMarked()
        {
            DMesh3 input = Rod(0.005, 24), result = new DMesh3(input);
            GuardedRemesh.Remesh(result, 0.12, out GuardedRemeshReport report);
            Assert.True(report.Loss.SurfaceLost, $"{report.Loss.VolumeRatio}");
            Assert.True(report.Loss.PartsLost == 1 && report.Loss.VolumeRatio < 0.75, $"{report.Loss.PartsLost} {report.Loss.VolumeRatio}");
            Assert.Equal(Invariance.Volume(result) / Invariance.Volume(input), report.Loss.VolumeRatio, 9);
        }

        [Fact]
        public void OpenSheet_KeepsItsBorder()
        {
            var g = new GriddedRectGenerator { Width = 1, Height = 1, EdgeVertices = 25 };
            g.Generate();
            DMesh3 sheet = g.MakeDMesh(), result = new DMesh3(sheet);
            GuardedRemesh.Remesh(result, Edge, out GuardedRemeshReport report);
            double area(DMesh3 m) { double a = 0; foreach (int t in m.TriangleIndices()) a += m.GetTriArea(t); return a; }
            Assert.InRange(area(result), 1 - 1e-9, 1 + 1e-9);
            Assert.False(report.Loss.SurfaceLost);
        }

        [Fact]
        public void SameUnderSimilarity_AndOnRepeatedRuns()
        {
            DMesh3 input = Rod(0.1, 14, 10);
            DMesh3 run(Similarity s, out GuardedRemeshReport report) {
                DMesh3 m = Invariance.Transformed(input, s);
                GuardedRemesh.Remesh(m, s.ApplyLength(0.06), out report);
                return m;
            }
            DMesh3 one = run(Similarity.Identity, out GuardedRemeshReport first);
            Assert.Equal("", Invariance.Difference(one, run(Similarity.Identity, out GuardedRemeshReport again)));
            Assert.True(first.Equals(again));
            foreach (Similarity s in Similarity.All()) {
                DMesh3 other = run(s, out GuardedRemeshReport report);
                Assert.True(other.IsClosed() && !report.Loss.SurfaceLost, s.Name);
                if (s == Similarity.Pow2Small || s == Similarity.Pow2Large)
                    Assert.Equal("", Invariance.Difference(Invariance.Transformed(one, s), other));
                else
                    Assert.InRange(report.Loss.VolumeRatio, first.Loss.VolumeRatio - 0.02, first.Loss.VolumeRatio + 0.02);
            }
        }

        [Fact]
        public void EmptyMesh_StaysEmpty()
        {
            var m = new DMesh3();
            GuardedRemesh.Remesh(m, 1, out GuardedRemeshReport _);
            Assert.Equal(0, m.TriangleCount);
        }

        [Fact]
        public void Arguments()
        {
            DMesh3 plate = Plate(0.5, 4), before = new DMesh3(plate);
            Assert.Throws<ArgumentNullException>(() => GuardedRemesh.Remesh(null, 1, out GuardedRemeshReport _));
            foreach (double edge in new[] { 0, -1, double.NaN, double.PositiveInfinity })
                Assert.Equal("targetEdgeLength", Assert.Throws<ArgumentOutOfRangeException>(() => GuardedRemesh.Remesh(plate, edge, out GuardedRemeshReport _)).ParamName);
            Assert.Equal("passes", Assert.Throws<ArgumentOutOfRangeException>(() => GuardedRemesh.Remesh(plate, 1, out GuardedRemeshReport _, 0)).ParamName);
            foreach (double angle in new[] { -1, 181, double.NaN })
                Assert.Equal("creaseAngle", Assert.Throws<ArgumentOutOfRangeException>(() => GuardedRemesh.Remesh(plate, 1, out GuardedRemeshReport _, 7, angle)).ParamName);
            Assert.Equal("", Invariance.Difference(before, plate));
        }
    }
}
