using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W2_G8_R2_ConfirmedTests
    {
        [Fact]
        public void DenseGrid_Value_AtBoundsMax_DecimalCellSize_ReturnsGridSample()
        {
            var grid = new DenseGrid3f(4, 4, 4, 0.0f);
            for (int k = 0; k < 4; ++k)
                for (int j = 0; j < 4; ++j)
                    for (int i = 0; i < 4; ++i)
                        grid[i, j, k] = i + 2 * j + 3 * k;

            var isoOrigin = new DenseGridTrilinearImplicit(grid, Vector3d.Zero, 0.1);
            Vector3d ptMaxOrigin = isoOrigin.Bounds().Max;
            double vOrigin = isoOrigin.Value(ref ptMaxOrigin);
            Assert.True(Math.Abs(vOrigin - 18.0) < 1e-6, $"Expected 18.0 at Bounds().Max, got {vOrigin}");

            var isoUtm = new DenseGridTrilinearImplicit(grid, new Vector3d(1e6, -1e6, 1.0), 0.1);
            Vector3d ptMaxUtm = isoUtm.Bounds().Max;
            double vUtm = isoUtm.Value(ref ptMaxUtm);
            Assert.True(Math.Abs(vUtm - 18.0) < 1e-6, $"Expected 18.0 at UTM Bounds().Max, got {vUtm}");
        }

        [Fact]
        public void DenseGrid_MarchingCubes_MaxFaceCrossing_NotDistortedByOutside()
        {
            var grid = new DenseGrid3f(4, 4, 4, 0.0f);
            for (int k = 0; k < 4; ++k)
                for (int j = 0; j < 4; ++j)
                    for (int i = 0; i < 4; ++i)
                        grid[i, j, k] = (i - 2.5f) * 0.1f;

            var iso = new DenseGridTrilinearImplicit(grid, Vector3d.Zero, 0.1);
            AxisAlignedBox3d isoBounds = iso.Bounds();
            var mc = new MarchingCubes {
                Implicit = iso,
                Bounds = new AxisAlignedBox3d(0.0, 0.0, 0.0, isoBounds.Max.x, 0.15, 0.15),
                CubeSize = 0.1,
                IsoValue = 0.0,
                RootMode = MarchingCubes.RootfindingModes.SingleLerp,
                ParallelCompute = false
            };
            mc.Generate();

            Assert.True(mc.Mesh.VertexCount > 0, "Expected vertices on the x = 0.25 plane");
            foreach (Vector3d v in mc.Mesh.Vertices()) {
                Assert.True(Math.Abs(v.x - 0.25) < 1e-4, $"Expected vertex x near 0.25, got {v.x}");
            }
        }

        [Fact]
        public void DenseGrid_EmptyGrid_Bounds_DoesNotCorruptUnion()
        {
            var empty = new DenseGridTrilinearImplicit(new DenseGrid3f(), Vector3d.Zero, 1.0);
            var sphere = new ImplicitSphere3d {
                Origin = new Vector3d(100.0, 100.0, 100.0),
                Radius = 1.0
            };
            var union = new ImplicitUnion3d { A = empty, B = sphere };
            AxisAlignedBox3d b = union.Bounds();

            Assert.True(Math.Abs(b.Min.x - 99.0) < 1e-9 && Math.Abs(b.Max.x - 101.0) < 1e-9,
                $"Expected X bounds [99, 101], got [{b.Min.x}, {b.Max.x}]");
            Assert.True(Math.Abs(b.Min.y - 99.0) < 1e-9 && Math.Abs(b.Max.y - 101.0) < 1e-9,
                $"Expected Y bounds [99, 101], got [{b.Min.y}, {b.Max.y}]");
            Assert.True(Math.Abs(b.Min.z - 99.0) < 1e-9 && Math.Abs(b.Max.z - 101.0) < 1e-9,
                $"Expected Z bounds [99, 101], got [{b.Min.z}, {b.Max.z}]");
        }

        [Fact]
        public void DenseGrid_SingleNodeAxis_Value_AtGridOrigin_ReturnsSample()
        {
            var sliceGrid = new DenseGrid3f(1, 2, 2, 0.0f);
            for (int k = 0; k < 2; ++k)
                for (int j = 0; j < 2; ++j)
                    sliceGrid[0, j, k] = 2.0f + j + 4 * k;

            var isoSlice = new DenseGridTrilinearImplicit(sliceGrid, Vector3d.Zero, 1.0);
            Vector3d ptSlice = new Vector3d(0.0, 0.5, 0.5);
            double vSlice = isoSlice.Value(ref ptSlice);
            Assert.True(Math.Abs(vSlice - 4.5) < 1e-6, $"Expected 4.5 on 1x2x2 slice, got {vSlice}");

            var singleGrid = new DenseGrid3f(1, 1, 1, 7.25f);
            var isoSingle = new DenseGridTrilinearImplicit(singleGrid, new Vector3d(2.0, -3.0, 4.0), 0.5);
            Vector3d ptSingle = isoSingle.GridOrigin;
            double vSingle = isoSingle.Value(ref ptSingle);
            Assert.True(Math.Abs(vSingle - 7.25) < 1e-6, $"Expected 7.25 on 1x1x1 grid, got {vSingle}");
        }

        [Fact]
        public void DenseGrid_SingleNodeAxis_Value_DoesNotReadAdjacentRow()
        {
            var grid = new DenseGrid3f(1, 3, 2, 5.0f);
            grid[0, 0, 0] = float.NaN;

            var iso = new DenseGridTrilinearImplicit(grid, Vector3d.Zero, 1.0);
            Vector3d pt = new Vector3d(0.0, 1.5, 0.5);
            double val = iso.Value(ref pt);

            Assert.False(double.IsNaN(val), "Value should not be NaN from unrelated cell (0,0,0)");
            Assert.True(Math.Abs(val - 5.0) < 1e-6, $"Expected 5.0, got {val}");
        }

        [Fact]
        public void DenseGrid_NaNCoordinate_GradientAndValue_DoNotFabricateFiniteCell0()
        {
            var grid = new DenseGrid3f(3, 3, 3, 0.0f);
            for (int k = 0; k < 3; ++k)
                for (int j = 0; j < 3; ++j)
                    for (int i = 0; i < 3; ++i)
                        grid[i, j, k] = 2 * i + 3 * j + 5 * k;

            var iso = new DenseGridTrilinearImplicit(grid, Vector3d.Zero, 1.0);
            Vector3d ptX = new Vector3d(double.NaN, 0.5, 0.5);
            Vector3d gX = iso.Gradient(ref ptX);
            Assert.True(
                gX == Vector3d.Zero || (double.IsNaN(gX.x) && double.IsNaN(gX.y) && double.IsNaN(gX.z)),
                $"Expected Zero or all-NaN gradient for NaN X, got ({gX.x}, {gX.y}, {gX.z})");

            Vector3d ptY = new Vector3d(0.5, double.NaN, 0.5);
            Vector3d gY = iso.Gradient(ref ptY);
            Assert.True(
                gY == Vector3d.Zero || (double.IsNaN(gY.x) && double.IsNaN(gY.y) && double.IsNaN(gY.z)),
                $"Expected Zero or all-NaN gradient for NaN Y, got ({gY.x}, {gY.y}, {gY.z})");

            Vector3d ptZ = new Vector3d(0.5, 0.5, double.NaN);
            Vector3d gZ = iso.Gradient(ref ptZ);
            Assert.True(
                gZ == Vector3d.Zero || (double.IsNaN(gZ.x) && double.IsNaN(gZ.y) && double.IsNaN(gZ.z)),
                $"Expected Zero or all-NaN gradient for NaN Z, got ({gZ.x}, {gZ.y}, {gZ.z})");

            var isoEmpty = new DenseGridTrilinearImplicit(new DenseGrid3f(), Vector3d.Zero, 1.0);
            double vEmpty = isoEmpty.Value(ref ptX);
            Assert.True(vEmpty == isoEmpty.Outside || double.IsNaN(vEmpty));
            Vector3d gEmpty = isoEmpty.Gradient(ref ptX);
            Assert.True(
                gEmpty == Vector3d.Zero || (double.IsNaN(gEmpty.x) && double.IsNaN(gEmpty.y) && double.IsNaN(gEmpty.z)));
        }

        [Fact]
        public void DenseGrid_Gradient_OnMaxFaces_MatchesLinearField()
        {
            Vector3d origin = new Vector3d(-1.0, 2.0, -3.0);
            double h = 0.5;
            var grid = new DenseGrid3f(3, 3, 3, 0.0f);
            for (int k = 0; k < 3; ++k)
                for (int j = 0; j < 3; ++j)
                    for (int i = 0; i < 3; ++i) {
                        double x = origin.x + h * i;
                        double y = origin.y + h * j;
                        double z = origin.z + h * k;
                        grid[i, j, k] = (float)(2.0 * x - 4.0 * y + 6.0 * z);
                    }

            var iso = new DenseGridTrilinearImplicit(grid, origin, h);
            AxisAlignedBox3d b = iso.Bounds();
            Vector3d expected = new Vector3d(2.0, -4.0, 6.0);

            Vector3d[] queries = new[] {
                new Vector3d(b.Max.x, 2.5, -2.5),
                new Vector3d(-0.5, b.Max.y, -2.5),
                new Vector3d(-0.5, 2.5, b.Max.z),
                b.Max
            };

            for (int q = 0; q < queries.Length; ++q) {
                Vector3d pt = queries[q];
                Vector3d g = iso.Gradient(ref pt);
                Assert.True((g - expected).Length < 1e-5,
                    $"Query {q} at ({pt.x}, {pt.y}, {pt.z}): expected ({expected.x}, {expected.y}, {expected.z}), got ({g.x}, {g.y}, {g.z})");
            }
        }

        [Fact]
        public void ImplicitPoint2d_ZeroRadius_AtCenter_IsFiniteAndZero()
        {
            var p = new ImplicitPoint2d(3.0f, -4.0f, 0.0f);
            float v = p.Value(3.0f, -4.0f);
            Assert.False(float.IsNaN(v), "Value at center with zero radius must not be NaN");
            Assert.False(float.IsInfinity(v), "Value at center with zero radius must be finite");
            Assert.Equal(0.0f, v);

            float gx = 1.0f, gy = 1.0f;
            p.Gradient(3.0f, -4.0f, ref gx, ref gy);
            Assert.False(float.IsNaN(gx) || float.IsNaN(gy), "Gradient at center with zero radius must not be NaN");
            Assert.Equal(0.0f, gx);
            Assert.Equal(0.0f, gy);
        }

        [Fact]
        public void ImplicitPoint2d_ZeroRadius_InImplicitBlend2d_DoesNotPoisonOtherChildren()
        {
            var blend = new ImplicitBlend2d();
            blend.AddChild(new ImplicitPoint2d(0.0f, 0.0f, 2.0f));
            blend.AddChild(new ImplicitPoint2d(1.0f, 0.0f, 0.0f));

            float val = blend.Value(1.0f, 0.0f);
            Assert.False(float.IsNaN(val), "Zero-radius sibling must not poison ImplicitBlend2d.Value with NaN");
            Assert.True(Math.Abs(val - 0.421875f) < 1e-6f, $"Expected 0.421875, got {val}");

            float gx = 0.0f, gy = 0.0f;
            blend.Gradient(1.0f, 0.0f, ref gx, ref gy);
            Assert.False(float.IsNaN(gx) || float.IsNaN(gy), "Zero-radius sibling must not poison ImplicitBlend2d.Gradient with NaN");
            Assert.True(Math.Abs(gx - (-0.84375f)) < 1e-6f, $"Expected gx = -0.84375, got {gx}");
            Assert.True(Math.Abs(gy) < 1e-6f, $"Expected gy = 0, got {gy}");
        }
    }
}
