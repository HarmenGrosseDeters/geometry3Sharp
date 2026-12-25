using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W2_G7_R2_ConfirmedTests
    {
        [Fact]
        public void PointSetHashtable_FindInBall_LargeOriginSmallCellSize_FindsNeighborAcrossCellBorder()
        {
            double baseCoord = 9e8;
            double ulp = 1.0 / 8388608.0;
            Vector3d v0 = new Vector3d(baseCoord + 8.0 * ulp, baseCoord + 4.0 * ulp, baseCoord + 4.0 * ulp);
            Vector3d v1 = new Vector3d(baseCoord + 9.0 * ulp, baseCoord + 4.0 * ulp, baseCoord + 4.0 * ulp);

            DMesh3 pts = new DMesh3();
            int id0 = pts.AppendVertex(v0);
            int id1 = pts.AppendVertex(v1);

            PointSetHashtable hash = new PointSetHashtable(pts);
            hash.Build(1e-6, new Vector3d(baseCoord, baseCoord, baseCoord));

            int[] buffer = new int[16];
            int count;
            bool ok = hash.FindInBall(v1, 1.3e-7, buffer, out count);

            Assert.True(ok);
            Assert.Equal(2, count);
            bool found0 = false;
            bool found1 = false;
            for (int i = 0; i < count; ++i) {
                if (buffer[i] == id0) found0 = true;
                if (buffer[i] == id1) found1 = true;
            }
            Assert.True(found0);
            Assert.True(found1);
        }

        [Fact]
        public void PointSetHashtable_FindInBall_LargeOriginDefaultBuild_FindsNeighborAcrossCellBorder()
        {
            double baseCoord = 9e8;
            double ulp = 1.0 / 8388608.0;
            Vector3d vMin = new Vector3d(baseCoord, baseCoord, baseCoord);
            Vector3d vMax = new Vector3d(baseCoord + 537.0 * ulp, baseCoord, baseCoord);
            Vector3d v0 = new Vector3d(baseCoord + 8.0 * ulp, baseCoord + 4.0 * ulp, baseCoord + 4.0 * ulp);
            Vector3d v1 = new Vector3d(baseCoord + 9.0 * ulp, baseCoord + 4.0 * ulp, baseCoord + 4.0 * ulp);

            DMesh3 pts = new DMesh3();
            pts.AppendVertex(vMin);
            pts.AppendVertex(vMax);
            int id0 = pts.AppendVertex(v0);
            int id1 = pts.AppendVertex(v1);

            PointSetHashtable hash = new PointSetHashtable(pts);
            hash.Build(64);

            int[] buffer = new int[16];
            int count;
            bool ok = hash.FindInBall(v1, 1.3e-7, buffer, out count);

            Assert.True(ok);
            bool found0 = false;
            bool found1 = false;
            for (int i = 0; i < count; ++i) {
                if (buffer[i] == id0) found0 = true;
                if (buffer[i] == id1) found1 = true;
            }
            Assert.True(found0);
            Assert.True(found1);
        }

        [Fact]
        public void PointSetHashtable_FindInBall_LargeCellSizeSmallRadiusOnBorder_FindsNeighbor()
        {
            Vector3d v0 = new Vector3d(-1e-8, 5e8, 5e8);
            Vector3d v1 = new Vector3d(0.0, 5e8, 5e8);

            DMesh3 pts = new DMesh3();
            int id0 = pts.AppendVertex(v0);
            int id1 = pts.AppendVertex(v1);

            PointSetHashtable hash = new PointSetHashtable(pts);
            hash.Build(1e9, Vector3d.Zero);

            int[] buffer = new int[16];
            int count;
            bool ok = hash.FindInBall(v1, 2e-8, buffer, out count);

            Assert.True(ok);
            Assert.Equal(2, count);
            bool found0 = false;
            bool found1 = false;
            for (int i = 0; i < count; ++i) {
                if (buffer[i] == id0) found0 = true;
                if (buffer[i] == id1) found1 = true;
            }
            Assert.True(found0);
            Assert.True(found1);
        }

        [Fact]
        public void PointSetHashtable_FindInBall_NegativeRadius_ReturnsZeroHits()
        {
            DMesh3 pts = new DMesh3();
            pts.AppendVertex(new Vector3d(0.2, 0.2, 0.2));
            pts.AppendVertex(new Vector3d(0.3, 0.2, 0.2));

            PointSetHashtable hash = new PointSetHashtable(pts);
            hash.Build(1.0, Vector3d.Zero);

            int[] buffer = new int[16];
            int count;
            bool ok = hash.FindInBall(new Vector3d(0.2, 0.2, 0.2), -0.5, buffer, out count);

            Assert.True(ok);
            Assert.Equal(0, count);
        }

        [Fact]
        public void ContOrientedBox3_TiltedCoplanarPointsShiftedTo1e9_ContainsAllInputPoints()
        {
            double shift = 9e8;
            double[] weights = new double[] { 1.0, 2.0, 5.0 };

            for (int k = 1; k <= 4; ++k) {
                double span = k + 1.3;
                Vector3d[] points = new Vector3d[] {
                    new Vector3d(shift, shift, shift),
                    new Vector3d(shift + 1.0, shift - 1.0, shift),
                    new Vector3d(shift, shift + span, shift - span)
                };

                ContOrientedBox3 fit = new ContOrientedBox3(points);
                Assert.True(fit.ResultValid);
                for (int i = 0; i < points.Length; ++i) {
                    Assert.True(fit.Box.Contains(points[i]));
                    Assert.Equal(0.0, fit.Box.DistanceSquared(points[i]));
                }

                ContOrientedBox3 weightedFit = new ContOrientedBox3(points, weights);
                Assert.True(weightedFit.ResultValid);
                for (int i = 0; i < points.Length; ++i) {
                    Assert.True(weightedFit.Box.Contains(points[i]));
                    Assert.Equal(0.0, weightedFit.Box.DistanceSquared(points[i]));
                }
            }
        }

        [Fact]
        public void ContOrientedBox3_TiltedCollinearPointsShiftedTo1e9_ContainsAllInputPoints()
        {
            double shift = 9e8;
            Vector3d[] points = new Vector3d[] {
                new Vector3d(shift, shift, shift),
                new Vector3d(shift + 1.0, shift + 2.0, shift + 3.0),
                new Vector3d(shift + 4.7, shift + 9.4, shift + 14.1)
            };
            double[] weights = new double[] { 1.0, 2.0, 5.0 };

            ContOrientedBox3 fit = new ContOrientedBox3(points);
            Assert.True(fit.ResultValid);
            for (int i = 0; i < points.Length; ++i) {
                Assert.True(fit.Box.Contains(points[i]));
                Assert.Equal(0.0, fit.Box.DistanceSquared(points[i]));
            }

            ContOrientedBox3 weightedFit = new ContOrientedBox3(points, weights);
            Assert.True(weightedFit.ResultValid);
            for (int i = 0; i < points.Length; ++i) {
                Assert.True(weightedFit.Box.Contains(points[i]));
                Assert.Equal(0.0, weightedFit.Box.DistanceSquared(points[i]));
            }
        }

        [Fact]
        public void ContOrientedBox3_Rotated3DCloudShiftedTo1e9_ContainsAllInputPoints()
        {
            Vector3d origin = new Vector3d(9e8, 9e8, 9e8);
            Vector3d u = new Vector3d(2.0 / 3.0, 2.0 / 3.0, -1.0 / 3.0);
            Vector3d v = new Vector3d(-1.0 / 3.0, 2.0 / 3.0, 2.0 / 3.0);
            Vector3d w = new Vector3d(2.0 / 3.0, -1.0 / 3.0, 2.0 / 3.0);

            Vector3d[] points = new Vector3d[9];
            int idx = 0;
            for (int ix = 0; ix <= 1; ++ix) {
                for (int iy = 0; iy <= 1; ++iy) {
                    for (int iz = 0; iz <= 1; ++iz) {
                        points[idx++] = origin + (ix * 1.0) * u + (iy * 2.0) * v + (iz * 3.0) * w;
                    }
                }
            }
            points[8] = origin + 4.3 * u + 3.7 * v + 5.1 * w;

            double[] weights = new double[] { 10.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0 };

            ContOrientedBox3 fit = new ContOrientedBox3(points);
            Assert.True(fit.ResultValid);
            for (int i = 0; i < points.Length; ++i) {
                Assert.True(fit.Box.Contains(points[i]));
                Assert.Equal(0.0, fit.Box.DistanceSquared(points[i]));
            }

            ContOrientedBox3 weightedFit = new ContOrientedBox3(points, weights);
            Assert.True(weightedFit.ResultValid);
            for (int i = 0; i < points.Length; ++i) {
                Assert.True(weightedFit.Box.Contains(points[i]));
                Assert.Equal(0.0, weightedFit.Box.DistanceSquared(points[i]));
            }
        }

        [Fact]
        public void ContOrientedBox3_PlanarGridShiftedTo9e8_PreservesZeroThickness()
        {
            double baseCoord = 9e8;
            double ulp = 1.0 / 8388608.0;
            double zConst = baseCoord + 40.0 * ulp;

            int n = 33;
            Vector3d[] points = new Vector3d[n * n];
            double[] weights = new double[n * n];
            int idx = 0;
            for (int iy = 0; iy < n; ++iy) {
                double y = baseCoord + (24 + iy) * ulp;
                for (int ix = 0; ix < n; ++ix) {
                    double x = baseCoord + (24 + ix) * ulp;
                    points[idx] = new Vector3d(x, y, zConst);
                    weights[idx] = 1.0;
                    ++idx;
                }
            }

            ContOrientedBox3 fit = new ContOrientedBox3(points);
            Assert.True(fit.ResultValid);
            Assert.True(fit.Box.MinExtent <= 1e-12);

            ContOrientedBox3 weightedFit = new ContOrientedBox3(points, weights);
            Assert.True(weightedFit.ResultValid);
            Assert.True(weightedFit.Box.MinExtent <= 1e-12);
        }

        [Fact]
        public void ContOrientedBox3_AxisAlignedBoxAndSinglePoint_ProducesRightHandedAxes()
        {
            Vector3d[] boxCorners = new Vector3d[8];
            double[] weights = new double[8];
            int idx = 0;
            for (int ix = 0; ix <= 1; ++ix) {
                for (int iy = 0; iy <= 1; ++iy) {
                    for (int iz = 0; iz <= 1; ++iz) {
                        boxCorners[idx] = new Vector3d(ix * 1.0, iy * 2.0, iz * 3.0);
                        weights[idx] = 1.0;
                        ++idx;
                    }
                }
            }

            ContOrientedBox3 fit = new ContOrientedBox3(boxCorners);
            Assert.True(fit.ResultValid);
            double det = fit.Box.AxisX.Cross(fit.Box.AxisY).Dot(fit.Box.AxisZ);
            Assert.True(det > 0.999999);

            ContOrientedBox3 weightedFit = new ContOrientedBox3(boxCorners, weights);
            Assert.True(weightedFit.ResultValid);
            double weightedDet = weightedFit.Box.AxisX.Cross(weightedFit.Box.AxisY).Dot(weightedFit.Box.AxisZ);
            Assert.True(weightedDet > 0.999999);

            ContOrientedBox3 singleFit = new ContOrientedBox3(new Vector3d[] { new Vector3d(3.0, 4.0, 5.0) });
            Assert.True(singleFit.ResultValid);
            double singleDet = singleFit.Box.AxisX.Cross(singleFit.Box.AxisY).Dot(singleFit.Box.AxisZ);
            Assert.True(singleDet > 0.999999);
        }

        [Fact]
        public void DSparseGrid3_EmptyGrid_HasZeroDimensionsAndEmptyBounds()
        {
            DSparseGrid3<Bitmap3> grid = new DSparseGrid3<Bitmap3>(new Bitmap3(new Vector3i(4, 4, 4)));

            Assert.Equal(0, grid.Count);
            Assert.Equal(0.0, grid.Density);
            Assert.Equal(AxisAlignedBox3i.Empty, grid.BoundsInclusive);
            Assert.Equal(Vector3i.Zero, grid.Dimensions);
        }

        [Fact]
        public void DSparseGrid3_FreeAllAndReuse_ResetsBoundsDimensionsAndDensity()
        {
            DSparseGrid3<Bitmap3> grid = new DSparseGrid3<Bitmap3>(new Bitmap3(new Vector3i(2, 2, 2)));
            grid.Get(new Vector3i(-5, -5, -5), true);
            grid.Get(new Vector3i(5, 5, 5), true);

            grid.FreeAll();

            Assert.Equal(0, grid.Count);
            Assert.Equal(AxisAlignedBox3i.Empty, grid.BoundsInclusive);
            Assert.Equal(Vector3i.Zero, grid.Dimensions);

            grid.Get(Vector3i.Zero, true);

            Assert.Equal(1, grid.Count);
            Assert.Equal(new AxisAlignedBox3i(Vector3i.Zero, Vector3i.Zero), grid.BoundsInclusive);
            Assert.Equal(Vector3i.One, grid.Dimensions);
            Assert.Equal(1.0, grid.Density, 12);
        }

        [Fact]
        public void DSparseGrid3_FreeExtremeElement_UpdatesBoundsDimensionsAndDensity()
        {
            DSparseGrid3<Bitmap3> grid = new DSparseGrid3<Bitmap3>(new Bitmap3(new Vector3i(2, 2, 2)));
            Vector3i kept = new Vector3i(-2, -3, -4);
            Vector3i extreme = new Vector3i(10, 10, 10);
            grid.Get(kept, true);
            grid.Get(extreme, true);

            bool freed = grid.Free(extreme);

            Assert.True(freed);
            Assert.Equal(1, grid.Count);
            Assert.Equal(new AxisAlignedBox3i(kept, kept), grid.BoundsInclusive);
            Assert.Equal(Vector3i.One, grid.Dimensions);
            Assert.Equal(1.0, grid.Density, 12);

            Assert.True(grid.Free(kept));
            Assert.Equal(0, grid.Count);
            Assert.Equal(AxisAlignedBox3i.Empty, grid.BoundsInclusive);
            Assert.Equal(Vector3i.Zero, grid.Dimensions);
        }

        [Fact]
        public void PointSetHashtable_PointList_CreateNewGridElement_WithCopyTrue_CopiesElements()
        {
            PointSetHashtable.PointList source = new PointSetHashtable.PointList();
            source.Add(10);
            source.Add(20);
            source.Add(30);

            PointSetHashtable.PointList copied = source.CreateNewGridElement(true) as PointSetHashtable.PointList;
            Assert.NotNull(copied);
            Assert.NotSame(source, copied);
            Assert.Equal(3, copied.Count);
            Assert.Equal(10, copied[0]);
            Assert.Equal(20, copied[1]);
            Assert.Equal(30, copied[2]);

            PointSetHashtable.PointList empty = source.CreateNewGridElement(false) as PointSetHashtable.PointList;
            Assert.NotNull(empty);
            Assert.NotSame(source, empty);
            Assert.Empty(empty);
        }
    }
}
