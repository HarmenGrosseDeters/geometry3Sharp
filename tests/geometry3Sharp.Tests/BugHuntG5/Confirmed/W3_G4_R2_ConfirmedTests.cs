using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W3_G4_R2_ConfirmedTests
    {
        static int UnsignedPointInTriangle(Vector2d test, Vector2d v0, Vector2d v1, Vector2d v2)
        {
            int s0 = SideSign(test, v1, v2);
            int s1 = SideSign(test, v0, v2);
            int s2 = SideSign(test, v0, v1);
            if ((s0 <= 0 && s1 >= 0 && s2 <= 0) || (s0 >= 0 && s1 <= 0 && s2 >= 0))
                return (s0 != 0 && s1 != 0 && s2 != 0) ? -1 : 0;
            return 1;
        }

        static int SideSign(Vector2d test, Vector2d vec0, Vector2d vec1)
        {
            double x0 = test.x - vec0.x;
            double y0 = test.y - vec0.y;
            double x1 = vec1.x - vec0.x;
            double y1 = vec1.y - vec0.y;
            double det = x0 * y1 - x1 * y0;
            return det > 0.0 ? 1 : (det < 0.0 ? -1 : 0);
        }

        [Fact]
        public void TriangleBinsGrid2d_InsertOutsideRight_DoesNotWrapIntoOppositeLeftRow()
        {
            AxisAlignedBox2d bounds = new AxisAlignedBox2d(0.0, 0.0, 10.0, 10.0);
            TriangleBinsGrid2d grid = new TriangleBinsGrid2d(bounds, 4);
            Vector2d a = new Vector2d(15.0, 2.0);
            Vector2d b = new Vector2d(15.5, 2.0);
            Vector2d c = new Vector2d(15.25, 2.5);

            bool threw = false;
            try {
                grid.InsertTriangle(42, ref a, ref b, ref c);
            } catch (ArgumentOutOfRangeException) {
                threw = true;
            }

            if (!threw) {
                HashSet<int> found = new HashSet<int>();
                grid.FindTrianglesInRange(new AxisAlignedBox2d(0.0, 4.0, 0.5, 4.5), found);
                Assert.DoesNotContain(42, found);
            }
        }

        [Fact]
        public void TriangleBinsGrid2d_InsertOutsideLeft_DoesNotWrapIntoOppositeRightRow()
        {
            AxisAlignedBox2d bounds = new AxisAlignedBox2d(0.0, 0.0, 10.0, 10.0);
            TriangleBinsGrid2d grid = new TriangleBinsGrid2d(bounds, 4);
            Vector2d a = new Vector2d(-2.5, 4.5);
            Vector2d b = new Vector2d(-2.0, 4.5);
            Vector2d c = new Vector2d(-2.25, 5.0);

            bool threw = false;
            try {
                grid.InsertTriangle(43, ref a, ref b, ref c);
            } catch (ArgumentOutOfRangeException) {
                threw = true;
            }

            if (!threw) {
                HashSet<int> found = new HashSet<int>();
                grid.FindTrianglesInRange(new AxisAlignedBox2d(11.5, 2.0, 12.0, 2.5), found);
                Assert.DoesNotContain(43, found);
            }
        }

        [Fact]
        public void TriangleBinsGrid2d_InsertAboveTop_DoesNotAliasFirstAllocatedBin()
        {
            AxisAlignedBox2d bounds = new AxisAlignedBox2d(0.0, 0.0, 10.0, 10.0);
            TriangleBinsGrid2d grid = new TriangleBinsGrid2d(bounds, 4);
            Vector2d va = new Vector2d(0.1, 0.1);
            Vector2d vb = new Vector2d(0.5, 0.1);
            Vector2d vc = new Vector2d(0.3, 0.5);
            grid.InsertTriangle(7, ref va, ref vb, ref vc);

            Vector2d oa = new Vector2d(0.1, 14.0);
            Vector2d ob = new Vector2d(0.5, 14.0);
            Vector2d oc = new Vector2d(0.3, 14.5);

            bool threw = false;
            try {
                grid.InsertTriangle(99, ref oa, ref ob, ref oc);
            } catch (ArgumentOutOfRangeException) {
                threw = true;
            }

            if (!threw) {
                HashSet<int> found = new HashSet<int>();
                grid.FindTrianglesInRange(new AxisAlignedBox2d(0.0, 0.0, 0.6, 0.6), found);
                Assert.Contains(7, found);
                Assert.DoesNotContain(99, found);
            }
        }

        [Fact]
        public void TriangleBinsGrid2d_RemoveAboveTop_DoesNotDeleteFromFirstAllocatedBin()
        {
            AxisAlignedBox2d bounds = new AxisAlignedBox2d(0.0, 0.0, 10.0, 10.0);
            TriangleBinsGrid2d grid = new TriangleBinsGrid2d(bounds, 4);
            Vector2d va = new Vector2d(0.1, 0.1);
            Vector2d vb = new Vector2d(0.5, 0.1);
            Vector2d vc = new Vector2d(0.3, 0.5);
            grid.InsertTriangle(7, ref va, ref vb, ref vc);

            Vector2d oa = new Vector2d(0.1, 14.0);
            Vector2d ob = new Vector2d(0.5, 14.0);
            Vector2d oc = new Vector2d(0.3, 14.5);

            try {
                grid.RemoveTriangle(7, ref oa, ref ob, ref oc);
            } catch (ArgumentOutOfRangeException) {
            }

            HashSet<int> found = new HashSet<int>();
            grid.FindTrianglesInRange(new AxisAlignedBox2d(0.0, 0.0, 0.6, 0.6), found);
            Assert.Contains(7, found);
        }

        [Fact]
        public void TriangleBinsGrid2d_LargeNumCellsOverflow_DoesNotSilentlyCorruptGrid()
        {
            AxisAlignedBox2d bounds = new AxisAlignedBox2d(0.0, 0.0, 100.0, 100.0);
            Assert.ThrowsAny<Exception>(() => new TriangleBinsGrid2d(bounds, 50000));
        }

        [Fact]
        public void TriangleBinsGrid2d_NegativeNumCells_ThrowsOrFindsInsertedTriangle()
        {
            AxisAlignedBox2d bounds = new AxisAlignedBox2d(0.0, 0.0, 10.0, 10.0);
            TriangleBinsGrid2d grid = null;
            bool ctorThrew = false;
            try {
                grid = new TriangleBinsGrid2d(bounds, -1);
            } catch (Exception) {
                ctorThrew = true;
            }

            if (!ctorThrew) {
                Vector2d a = new Vector2d(1.0, 1.0);
                Vector2d b = new Vector2d(9.0, 1.0);
                Vector2d c = new Vector2d(5.0, 9.0);
                grid.InsertTriangle(0, ref a, ref b, ref c);
                int hit = grid.FindContainingTriangle(
                    new Vector2d(5.0, 4.0),
                    (tid, pt) => tid == 0 && UnsignedPointInTriangle(pt, a, b, c) <= 0);
                Assert.Equal(0, hit);
            }
        }

        [Fact]
        public void TriangleBinsGrid2d_ZeroNumCells_ThrowsOrRejectsOutOfBoundsRange()
        {
            AxisAlignedBox2d bounds = new AxisAlignedBox2d(0.0, 0.0, 10.0, 10.0);
            TriangleBinsGrid2d grid = null;
            bool ctorThrew = false;
            try {
                grid = new TriangleBinsGrid2d(bounds, 0);
            } catch (Exception) {
                ctorThrew = true;
            }

            if (!ctorThrew) {
                Vector2d a = new Vector2d(1.0, 1.0);
                Vector2d b = new Vector2d(2.0, 1.0);
                Vector2d c = new Vector2d(1.5, 2.0);
                grid.InsertTriangle(1, ref a, ref b, ref c);
                Assert.ThrowsAny<Exception>(() => {
                    HashSet<int> found = new HashSet<int>();
                    grid.FindTrianglesInRange(new AxisAlignedBox2d(50.0, 50.0, 60.0, 60.0), found);
                });
            }
        }

        [Fact]
        public void TriangleBinsGrid2d_NaNBounds_DoesNotSilentlyMapFarRangeToBinZero()
        {
            AxisAlignedBox2d bounds = new AxisAlignedBox2d(double.NaN, 0.0, 10.0, 10.0);
            TriangleBinsGrid2d grid = null;
            bool ctorThrew = false;
            try {
                grid = new TriangleBinsGrid2d(bounds, 4);
            } catch (Exception) {
                ctorThrew = true;
            }

            if (!ctorThrew) {
                Vector2d a = new Vector2d(1.0, 1.0);
                Vector2d b = new Vector2d(2.0, 1.0);
                Vector2d c = new Vector2d(1.5, 2.0);
                grid.InsertTriangle(1, ref a, ref b, ref c);
                HashSet<int> found = new HashSet<int>();
                bool queryThrew = false;
                try {
                    grid.FindTrianglesInRange(new AxisAlignedBox2d(500.0, 500.0, 600.0, 600.0), found);
                } catch (Exception) {
                    queryThrew = true;
                }
                Assert.True(queryThrew || !found.Contains(1));
            }
        }

        [Fact]
        public void TriangleBinsGrid2d_FindContainingTriangle_NaNQuery_DoesNotReturnTriangle()
        {
            AxisAlignedBox2d bounds = new AxisAlignedBox2d(0.0, 0.0, 10.0, 10.0);
            TriangleBinsGrid2d grid = new TriangleBinsGrid2d(bounds, 4);
            Vector2d a = new Vector2d(0.1, 0.1);
            Vector2d b = new Vector2d(0.9, 0.1);
            Vector2d c = new Vector2d(0.5, 0.9);
            grid.InsertTriangle(5, ref a, ref b, ref c);

            int hit = grid.FindContainingTriangle(
                new Vector2d(double.NaN, double.NaN),
                (tid, pt) => UnsignedPointInTriangle(pt, a, b, c) <= 0);
            Assert.Equal(DMesh3.InvalidID, hit);
        }

        [Fact]
        public void TriangleBinsGrid2d_FindTrianglesInRange_NaNRange_DoesNotReturnBinZeroTriangles()
        {
            AxisAlignedBox2d bounds = new AxisAlignedBox2d(0.0, 0.0, 10.0, 10.0);
            TriangleBinsGrid2d grid = new TriangleBinsGrid2d(bounds, 4);
            Vector2d a = new Vector2d(0.1, 0.1);
            Vector2d b = new Vector2d(0.9, 0.1);
            Vector2d c = new Vector2d(0.5, 0.9);
            grid.InsertTriangle(5, ref a, ref b, ref c);

            HashSet<int> found = new HashSet<int>();
            bool threw = false;
            try {
                grid.FindTrianglesInRange(new AxisAlignedBox2d(double.NaN, double.NaN, double.NaN, double.NaN), found);
            } catch (Exception) {
                threw = true;
            }
            Assert.True(threw || found.Count == 0);
        }

        [Fact]
        public void TriangleBinsGrid2d_InsertTriangle_AllNaNVertices_DoesNotPolluteBinZero()
        {
            AxisAlignedBox2d bounds = new AxisAlignedBox2d(0.0, 0.0, 10.0, 10.0);
            TriangleBinsGrid2d grid = new TriangleBinsGrid2d(bounds, 4);
            Vector2d nan = new Vector2d(double.NaN, double.NaN);

            bool threw = false;
            try {
                grid.InsertTriangle(88, ref nan, ref nan, ref nan);
            } catch (Exception) {
                threw = true;
            }

            if (!threw) {
                HashSet<int> found = new HashSet<int>();
                grid.FindTrianglesInRange(new AxisAlignedBox2d(0.0, 0.0, 0.5, 0.5), found);
                Assert.DoesNotContain(88, found);
            }
        }

        [Fact]
        public void DenseGrid2_ResizeAndConstructor_NegativeDimensions_RejectsNegativeSizes()
        {
            Assert.ThrowsAny<Exception>(() => new DenseGrid2f(-3, -4, 1.0f));
            Assert.ThrowsAny<Exception>(() => new DenseGrid2i(-3, -4, 1));
            Assert.ThrowsAny<Exception>(() => {
                DenseGrid2f g = new DenseGrid2f();
                g.resize(-3, 0);
            });
            Assert.ThrowsAny<Exception>(() => {
                DenseGrid2i g = new DenseGrid2i();
                g.resize(-3, 0);
            });
        }

        [Fact]
        public void DenseGrid2_ResizeAndConstructor_IntOverflowDimensions_DoesNotSilentlyAllocateEmptyBuffer()
        {
            Assert.ThrowsAny<Exception>(() => new DenseGrid2f(65536, 65536, 1.0f));
            Assert.ThrowsAny<Exception>(() => new DenseGrid2i(65536, 65536, 1));
        }

        [Fact]
        public void DenseGrid2_CopyAndMinMax_MismatchedDimensions_DoNotSilentlyCorruptLayout()
        {
            DenseGrid2f srcF = new DenseGrid2f(3, 2, 0.0f);
            srcF[2, 0] = 99.0f;
            srcF[0, 1] = 1.0f;

            DenseGrid2f dstF = new DenseGrid2f(2, 3, 10.0f);
            bool copyFThrew = false;
            try {
                dstF.copy(srcF);
            } catch (Exception) {
                copyFThrew = true;
            }
            Assert.True(copyFThrew || (dstF.ni == 3 && dstF.nj == 2 && dstF[2, 0] == 99.0f && dstF[0, 1] == 1.0f));

            DenseGrid2f minF = new DenseGrid2f(2, 3, 10.0f);
            Assert.ThrowsAny<Exception>(() => minF.set_min(srcF));

            DenseGrid2f maxF = new DenseGrid2f(2, 3, 10.0f);
            Assert.ThrowsAny<Exception>(() => maxF.set_max(srcF));

            DenseGrid2i srcI = new DenseGrid2i(3, 2, 0);
            srcI[2, 0] = 99;
            srcI[0, 1] = 1;
            DenseGrid2i dstI = new DenseGrid2i(2, 3, 10);
            bool copyIThrew = false;
            try {
                dstI.copy(srcI);
            } catch (Exception) {
                copyIThrew = true;
            }
            Assert.True(copyIThrew || (dstI.ni == 3 && dstI.nj == 2 && dstI[2, 0] == 99 && dstI[0, 1] == 1));
        }

        [Fact]
        public void DenseGrid2_InsetIndices_NegativeBorderWidth_DoesNotYieldOutOfBoundsIndices()
        {
            DenseGrid2f gf = new DenseGrid2f(4, 4, 0.0f);
            bool threwF = false;
            List<Vector2i> indicesF = null;
            try {
                indicesF = gf.InsetIndices(-1).ToList();
            } catch (ArgumentOutOfRangeException) {
                threwF = true;
            }
            if (!threwF) {
                foreach (Vector2i v in indicesF) {
                    Assert.True(v.x >= 0 && v.x < 4);
                    Assert.True(v.y >= 0 && v.y < 4);
                }
            }

            DenseGrid2i gi = new DenseGrid2i(4, 4, 0);
            bool threwI = false;
            List<Vector2i> indicesI = null;
            try {
                indicesI = gi.InsetIndices(-1).ToList();
            } catch (ArgumentOutOfRangeException) {
                threwI = true;
            }
            if (!threwI) {
                foreach (Vector2i v in indicesI) {
                    Assert.True(v.x >= 0 && v.x < 4);
                    Assert.True(v.y >= 0 && v.y < 4);
                }
            }
        }

        [Fact]
        public void DenseGrid2_TwoDimensionalIndexingAndGetXPair_OutOfRangeX_DoesNotSilentlyWrapRow()
        {
            DenseGrid2f gf = new DenseGrid2f(4, 4, 0.0f);
            gf[3, 0] = 11.0f;
            gf[0, 1] = 22.0f;
            float readVal = 0.0f;
            Assert.ThrowsAny<Exception>(() => { readVal = gf[-1, 1]; });
            Assert.ThrowsAny<Exception>(() => { readVal = gf[4, 0]; });
            Assert.ThrowsAny<Exception>(() => {
                double a, b;
                gf.get_x_pair(3, 0, out a, out b);
            });
            Assert.Equal(0.0f, readVal);

            DenseGrid2i gi = new DenseGrid2i(4, 4, 0);
            Assert.ThrowsAny<Exception>(() => gi.increment(-1, 1));
            Assert.Equal(0, gi[3, 0]);
        }

        [Fact]
        public void DenseGrid2i_Sum_RealisticValuesExceedingInt32Max_DoesNotSilentlyReturnNegative()
        {
            DenseGrid2i grid = new DenseGrid2i(2, 2, 1000000000);
            bool threw = false;
            int total = 0;
            try {
                total = grid.sum();
            } catch (OverflowException) {
                threw = true;
            }
            Assert.True(threw || total > 0);
        }
}
}
