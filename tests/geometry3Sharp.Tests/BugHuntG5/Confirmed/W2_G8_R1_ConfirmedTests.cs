using System;
using g3;
using Xunit;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W2_G8_R1_ConfirmedTests
    {
        private static DenseGrid3f CreateLinearGrid(int ni, int nj, int nk, double ax, double ay, double az)
        {
            DenseGrid3f grid = new DenseGrid3f(ni, nj, nk, 0.0f);
            for (int k = 0; k < nk; ++k) {
                for (int j = 0; j < nj; ++j) {
                    for (int i = 0; i < ni; ++i) {
                        grid[i, j, k] = (float)(ax * i + ay * j + az * k);
                    }
                }
            }
            return grid;
        }

        [Fact]
        public void DenseGridTrilinearImplicit_Value_AtBoundsMax_DecimalCellSize_MatchesMaxFaceSample()
        {
            DenseGrid3f grid = new DenseGrid3f(4, 4, 4, -1.0f);
            DenseGridTrilinearImplicit iso = new DenseGridTrilinearImplicit(grid, Vector3d.Zero, 0.1);
            AxisAlignedBox3d bounds = iso.Bounds();

            Vector3d ptMax = bounds.Max;
            double vMax = iso.Value(ref ptMax);
            Assert.True(Math.Abs(vMax - (-1.0)) < 1e-12, "Expected -1.0 at Bounds().Max, got " + vMax);

            Vector3d ptFaceX = new Vector3d(bounds.Max.x, 0.15, 0.15);
            double vFaceX = iso.Value(ref ptFaceX);
            Assert.True(Math.Abs(vFaceX - (-1.0)) < 1e-12, "Expected -1.0 on max-X face, got " + vFaceX);

            DenseGrid3f smallGrid = new DenseGrid3f(2, 2, 2, -1.0f);
            DenseGridTrilinearImplicit shifted = new DenseGridTrilinearImplicit(
                smallGrid, new Vector3d(1.0, 1.0, 1.0), 0.1);
            Vector3d shiftedMax = shifted.Bounds().Max;
            double vShiftedMax = shifted.Value(ref shiftedMax);
            Assert.True(Math.Abs(vShiftedMax - (-1.0)) < 1e-12, "Expected -1.0 at shifted Bounds().Max, got " + vShiftedMax);
        }

        [Fact]
        public void DenseGridTrilinearImplicit_Gradient_OnMaxFaces_MatchesLinearFieldDerivative()
        {
            DenseGrid3f grid = CreateLinearGrid(4, 4, 4, 2.0, 3.0, 5.0);
            DenseGridTrilinearImplicit iso = new DenseGridTrilinearImplicit(grid, Vector3d.Zero, 1.0);

            Vector3d ptMinFace = new Vector3d(0.0, 1.5, 1.5);
            Vector3d gMin = iso.Gradient(ref ptMinFace);
            Assert.True(Math.Abs(gMin.x - 2.0) < 1e-12 && Math.Abs(gMin.y - 3.0) < 1e-12 && Math.Abs(gMin.z - 5.0) < 1e-12);

            Vector3d ptMaxX = new Vector3d(3.0, 1.5, 1.5);
            Vector3d gMaxX = iso.Gradient(ref ptMaxX);
            Assert.True(Math.Abs(gMaxX.x - 2.0) < 1e-12 && Math.Abs(gMaxX.y - 3.0) < 1e-12 && Math.Abs(gMaxX.z - 5.0) < 1e-12,
                "Expected (2,3,5) on max-X face, got " + gMaxX);

            Vector3d ptMaxY = new Vector3d(1.5, 3.0, 1.5);
            Vector3d gMaxY = iso.Gradient(ref ptMaxY);
            Assert.True(Math.Abs(gMaxY.x - 2.0) < 1e-12 && Math.Abs(gMaxY.y - 3.0) < 1e-12 && Math.Abs(gMaxY.z - 5.0) < 1e-12,
                "Expected (2,3,5) on max-Y face, got " + gMaxY);

            Vector3d ptMaxZ = new Vector3d(1.5, 1.5, 3.0);
            Vector3d gMaxZ = iso.Gradient(ref ptMaxZ);
            Assert.True(Math.Abs(gMaxZ.x - 2.0) < 1e-12 && Math.Abs(gMaxZ.y - 3.0) < 1e-12 && Math.Abs(gMaxZ.z - 5.0) < 1e-12,
                "Expected (2,3,5) on max-Z face, got " + gMaxZ);

            Vector3d ptMaxCorner = new Vector3d(3.0, 3.0, 3.0);
            Vector3d gMaxCorner = iso.Gradient(ref ptMaxCorner);
            Assert.True(Math.Abs(gMaxCorner.x - 2.0) < 1e-12 && Math.Abs(gMaxCorner.y - 3.0) < 1e-12 && Math.Abs(gMaxCorner.z - 5.0) < 1e-12,
                "Expected (2,3,5) at max corner, got " + gMaxCorner);
        }

        [Fact]
        public void DenseGridTrilinearImplicit_Gradient_NaNCoordinate_DoesNotFabricateFiniteComponent()
        {
            DenseGrid3f grid = CreateLinearGrid(3, 3, 3, 2.0, 3.0, 5.0);
            DenseGridTrilinearImplicit iso = new DenseGridTrilinearImplicit(grid, Vector3d.Zero, 1.0);

            Vector3d ptX = new Vector3d(double.NaN, 0.5, 0.5);
            Vector3d gX = iso.Gradient(ref ptX);
            Assert.True(double.IsNaN(gX.x) || gX.x == 0.0, "Unexpected finite non-zero gradX for NaN x: " + gX);

            Vector3d ptY = new Vector3d(0.5, double.NaN, 0.5);
            Vector3d gY = iso.Gradient(ref ptY);
            Assert.True(double.IsNaN(gY.y) || gY.y == 0.0, "Unexpected finite non-zero gradY for NaN y: " + gY);

            Vector3d ptZ = new Vector3d(0.5, 0.5, double.NaN);
            Vector3d gZ = iso.Gradient(ref ptZ);
            Assert.True(double.IsNaN(gZ.z) || gZ.z == 0.0, "Unexpected finite non-zero gradZ for NaN z: " + gZ);
        }

        [Fact]
        public void DenseGridTrilinearImplicit_Value_NaNCoordinate_ConsistentWithOutOfBounds()
        {
            DenseGrid3f grid = CreateLinearGrid(3, 3, 3, 2.0, 3.0, 5.0);
            DenseGridTrilinearImplicit iso = new DenseGridTrilinearImplicit(grid, Vector3d.Zero, 1.0);

            Vector3d ptInY = new Vector3d(double.NaN, 0.5, 0.5);
            Vector3d ptOutY = new Vector3d(double.NaN, -1.0, 0.5);

            double vIn = iso.Value(ref ptInY);
            double vOut = iso.Value(ref ptOutY);

            Assert.Equal(double.IsNaN(vIn), double.IsNaN(vOut));
        }

        [Fact]
        public void DenseGridTrilinearImplicit_Value_SingleSampleAxis_DoesNotReadUnrelatedCell()
        {
            DenseGrid3f grid = new DenseGrid3f(1, 3, 3, 2.0f);
            grid[0, 0, 1] = float.PositiveInfinity;
            DenseGridTrilinearImplicit iso = new DenseGridTrilinearImplicit(grid, Vector3d.Zero, 1.0);

            Vector3d pt = new Vector3d(0.0, 1.5, 1.5);
            double v = iso.Value(ref pt);

            Assert.False(double.IsNaN(v));
            Assert.True(Math.Abs(v - 2.0) < 1e-12 || v == iso.Outside, "Expected 2.0 or Outside, got " + v);
        }

        [Fact]
        public void DenseGridTrilinearImplicit_Bounds_EmptyGrid_IsEmptyAndDoesNotPolluteUnion()
        {
            DenseGrid3f empty = new DenseGrid3f();
            DenseGridTrilinearImplicit iso = new DenseGridTrilinearImplicit(
                empty, new Vector3d(10.0, 20.0, 30.0), 1.0);

            AxisAlignedBox3d b = iso.Bounds();
            AxisAlignedBox3d union = new AxisAlignedBox3d(
                new Vector3d(100.0, 100.0, 100.0), new Vector3d(110.0, 110.0, 110.0));
            union.Contain(b);

            Assert.Equal(AxisAlignedBox3d.Empty, b);
            Assert.Equal(100.0, union.Min.x);
            Assert.Equal(100.0, union.Min.y);
            Assert.Equal(100.0, union.Min.z);
            Assert.Equal(110.0, union.Max.x);
            Assert.Equal(110.0, union.Max.y);
            Assert.Equal(110.0, union.Max.z);
        }

        [Fact]
        public void ImplicitPoint2d_ZeroRadius_ValueAndGradientAtCenter_AreNotNaN()
        {
            ImplicitPoint2d p = new ImplicitPoint2d(1.0f, 2.0f, 0.0f);

            float v = p.Value(1.0f, 2.0f);
            Assert.False(float.IsNaN(v));

            float gx = 123.0f;
            float gy = 456.0f;
            p.Gradient(1.0f, 2.0f, ref gx, ref gy);
            Assert.False(float.IsNaN(gx));
            Assert.False(float.IsNaN(gy));
        }
    }
}
