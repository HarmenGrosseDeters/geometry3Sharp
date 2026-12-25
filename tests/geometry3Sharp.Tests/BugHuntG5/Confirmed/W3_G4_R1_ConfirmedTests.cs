using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W3_G4_R1_ConfirmedTests
    {
        [Fact]
        public void TriangleBinsGrid2d_InsertRightOfGrid_DoesNotPolluteOppositeRow()
        {
            var grid = new TriangleBinsGrid2d(new AxisAlignedBox2d(0.0, 0.0, 10.0, 10.0), 10);
            Vector2d a = new Vector2d(11.6, 2.0);
            Vector2d b = new Vector2d(12.2, 2.0);
            Vector2d c = new Vector2d(11.6, 2.4);
            try {
                grid.InsertTriangle(7, ref a, ref b, ref c);
            } catch (ArgumentOutOfRangeException) {
                return;
            }
            var found = new HashSet<int>();
            grid.FindTrianglesInRange(new AxisAlignedBox2d(0.0, 2.6, 0.4, 3.0), found);
            Assert.DoesNotContain(7, found);
        }

        [Fact]
        public void TriangleBinsGrid2d_InsertLeftOfGrid_DoesNotPollutePreviousRow()
        {
            var grid = new TriangleBinsGrid2d(new AxisAlignedBox2d(0.0, 0.0, 10.0, 10.0), 10);
            Vector2d a = new Vector2d(-1.2, 2.0);
            Vector2d b = new Vector2d(-0.8, 2.0);
            Vector2d c = new Vector2d(-1.2, 2.4);
            try {
                grid.InsertTriangle(9, ref a, ref b, ref c);
            } catch (ArgumentOutOfRangeException) {
                return;
            }
            var found = new HashSet<int>();
            grid.FindTrianglesInRange(new AxisAlignedBox2d(10.6, 0.6, 11.0, 1.0), found);
            Assert.DoesNotContain(9, found);
        }

        [Fact]
        public void TriangleBinsGrid2d_InsertAboveGrid_DoesNotAliasFirstValidBin()
        {
            var grid = new TriangleBinsGrid2d(new AxisAlignedBox2d(0.0, 0.0, 10.0, 10.0), 10);
            Vector2d va = new Vector2d(-0.2, -0.2);
            Vector2d vb = new Vector2d(0.2, -0.2);
            Vector2d vc = new Vector2d(-0.2, 0.2);
            grid.InsertTriangle(1, ref va, ref vb, ref vc);

            Vector2d oa = new Vector2d(0.0, 12.0);
            Vector2d ob = new Vector2d(0.2, 12.0);
            Vector2d oc = new Vector2d(0.0, 12.2);
            try {
                grid.InsertTriangle(42, ref oa, ref ob, ref oc);
            } catch (ArgumentOutOfRangeException) {
                return;
            }
            var found = new HashSet<int>();
            grid.FindTrianglesInRange(new AxisAlignedBox2d(-0.2, -0.2, 0.2, 0.2), found);
            Assert.Contains(1, found);
            Assert.DoesNotContain(42, found);
        }

        [Fact]
        public void TriangleBinsGrid2d_InsertBelowRightCorner_DoesNotPolluteOriginRow()
        {
            var grid = new TriangleBinsGrid2d(new AxisAlignedBox2d(0.0, 0.0, 10.0, 10.0), 10);
            Vector2d a = new Vector2d(11.6, -1.2);
            Vector2d b = new Vector2d(12.0, -1.2);
            Vector2d c = new Vector2d(11.6, -0.8);
            try {
                grid.InsertTriangle(55, ref a, ref b, ref c);
            } catch (ArgumentOutOfRangeException) {
                return;
            }
            var found = new HashSet<int>();
            grid.FindTrianglesInRange(new AxisAlignedBox2d(-0.2, -0.2, 0.2, 0.2), found);
            Assert.DoesNotContain(55, found);
        }

        [Fact]
        public void TriangleBinsGrid2d_RemoveOutsideGrid_DoesNotDeleteValidTriangleInAliasedBin()
        {
            var grid = new TriangleBinsGrid2d(new AxisAlignedBox2d(0.0, 0.0, 10.0, 10.0), 10);
            Vector2d va = new Vector2d(10.6, 0.6);
            Vector2d vb = new Vector2d(11.0, 0.6);
            Vector2d vc = new Vector2d(10.6, 1.0);
            grid.InsertTriangle(3, ref va, ref vb, ref vc);

            Vector2d oa = new Vector2d(-1.2, 2.0);
            Vector2d ob = new Vector2d(-0.8, 2.0);
            Vector2d oc = new Vector2d(-1.2, 2.4);
            try {
                grid.RemoveTriangle(3, ref oa, ref ob, ref oc);
            } catch (ArgumentOutOfRangeException) {
            }
            var found = new HashSet<int>();
            grid.FindTrianglesInRange(new AxisAlignedBox2d(10.6, 0.6, 11.0, 1.0), found);
            Assert.Contains(3, found);
        }

        [Fact]
        public void TriangleBinsGrid2d_FindTrianglesInRange_NaNRange_DoesNotReturnBinZeroTriangles()
        {
            var grid = new TriangleBinsGrid2d(new AxisAlignedBox2d(0.0, 0.0, 10.0, 10.0), 10);
            Vector2d va = new Vector2d(-0.2, -0.2);
            Vector2d vb = new Vector2d(0.2, -0.2);
            Vector2d vc = new Vector2d(-0.2, 0.2);
            grid.InsertTriangle(1, ref va, ref vb, ref vc);

            var found = new HashSet<int>();
            try {
                grid.FindTrianglesInRange(
                    new AxisAlignedBox2d(double.NaN, double.NaN, double.NaN, double.NaN),
                    found);
            } catch (Exception) {
                return;
            }
            Assert.Empty(found);
        }

        [Fact]
        public void TriangleBinsGrid2d_FindContainingTriangle_NaNPoint_ReturnsInvalidWithoutMatching()
        {
            var grid = new TriangleBinsGrid2d(new AxisAlignedBox2d(0.0, 0.0, 10.0, 10.0), 10);
            Vector2d va = new Vector2d(-0.2, -0.2);
            Vector2d vb = new Vector2d(0.2, -0.2);
            Vector2d vc = new Vector2d(-0.2, 0.2);
            grid.InsertTriangle(1, ref va, ref vb, ref vc);

            bool predicateCalled = false;
            int tid = grid.FindContainingTriangle(
                new Vector2d(double.NaN, double.NaN),
                (id, pt) => {
                    predicateCalled = true;
                    return true;
                });
            Assert.Equal(DMesh3.InvalidID, tid);
            Assert.False(predicateCalled);
        }

        [Fact]
        public void TriangleBinsGrid2d_InsertTriangle_NaNVertex_DoesNotPolluteBinZero()
        {
            var grid = new TriangleBinsGrid2d(new AxisAlignedBox2d(0.0, 0.0, 10.0, 10.0), 10);
            Vector2d a = new Vector2d(double.NaN, double.NaN);
            Vector2d b = new Vector2d(double.NaN, double.NaN);
            Vector2d c = new Vector2d(double.NaN, double.NaN);
            try {
                grid.InsertTriangle(11, ref a, ref b, ref c);
            } catch (ArgumentException) {
                return;
            }
            var found = new HashSet<int>();
            grid.FindTrianglesInRange(new AxisAlignedBox2d(-0.2, -0.2, 0.2, 0.2), found);
            Assert.DoesNotContain(11, found);
        }

        [Fact]
        public void TriangleBinsGrid2d_Ctor_ZeroNumCells_DoesNotSilentlyAliasAllPoints()
        {
            TriangleBinsGrid2d grid;
            try {
                grid = new TriangleBinsGrid2d(new AxisAlignedBox2d(0.0, 0.0, 10.0, 10.0), 0);
            } catch (ArgumentException) {
                return;
            }
            Vector2d a = new Vector2d(1.0, 1.0);
            Vector2d b = new Vector2d(2.0, 1.0);
            Vector2d c = new Vector2d(1.0, 2.0);
            grid.InsertTriangle(1, ref a, ref b, ref c);
            int tid = grid.FindContainingTriangle(new Vector2d(500.0, 500.0), (id, pt) => true);
            Assert.Equal(DMesh3.InvalidID, tid);
        }

        [Fact]
        public void TriangleBinsGrid2d_Ctor_NegativeNumCells_DoesNotSilentlyDropTriangles()
        {
            TriangleBinsGrid2d grid;
            try {
                grid = new TriangleBinsGrid2d(new AxisAlignedBox2d(0.0, 0.0, 10.0, 10.0), -5);
            } catch (ArgumentException) {
                return;
            }
            Vector2d a = new Vector2d(1.0, 1.0);
            Vector2d b = new Vector2d(3.0, 1.0);
            Vector2d c = new Vector2d(1.0, 3.0);
            grid.InsertTriangle(1, ref a, ref b, ref c);
            int tid = grid.FindContainingTriangle(new Vector2d(1.5, 1.5), (id, pt) => true);
            Assert.Equal(1, tid);
        }

        [Fact]
        public void TriangleBinsGrid2d_Ctor_BinsProductOverflow_ThrowsInConstructor()
        {
            Assert.ThrowsAny<Exception>(() => {
                _ = new TriangleBinsGrid2d(new AxisAlignedBox2d(0.0, 0.0, 10.0, 10.0), 46340);
            });
        }

        [Fact]
        public void DenseGrid2f_CtorAndResize_BothNegativeDimensions_Throws()
        {
            Assert.ThrowsAny<ArgumentException>(() => {
                _ = new DenseGrid2f(-3, -4, 1.0f);
            });
            var g = new DenseGrid2f();
            Assert.ThrowsAny<ArgumentException>(() => {
                g.resize(-3, -4);
            });
        }

        [Fact]
        public void DenseGrid2i_CtorAndResize_BothNegativeDimensions_Throws()
        {
            Assert.ThrowsAny<ArgumentException>(() => {
                _ = new DenseGrid2i(-3, -4, 1);
            });
            var g = new DenseGrid2i();
            Assert.ThrowsAny<ArgumentException>(() => {
                g.resize(-3, -4);
            });
        }

        [Fact]
        public void DenseGrid2f_CtorAndResize_NegativeAndZeroDimension_Throws()
        {
            Assert.ThrowsAny<ArgumentException>(() => {
                _ = new DenseGrid2f(-5, 0, 0.0f);
            });
            Assert.ThrowsAny<ArgumentException>(() => {
                _ = new DenseGrid2i(0, -5, 0);
            });
        }

        [Fact]
        public void DenseGrid2f_CtorAndResize_ProductOverflowToZero_Throws()
        {
            Assert.ThrowsAny<Exception>(() => {
                _ = new DenseGrid2f(65536, 65536, 0.0f);
            });
            var g = new DenseGrid2f();
            Assert.ThrowsAny<Exception>(() => {
                g.resize(65536, 65536);
            });
        }

        [Fact]
        public void DenseGrid2i_CtorAndResize_ProductOverflowToZero_Throws()
        {
            Assert.ThrowsAny<Exception>(() => {
                _ = new DenseGrid2i(65536, 65536, 0);
            });
            var g = new DenseGrid2i();
            Assert.ThrowsAny<Exception>(() => {
                g.resize(65536, 65536);
            });
        }

        [Fact]
        public void DenseGrid2f_Copy_MismatchedShapeSameSize_Throws()
        {
            var a = new DenseGrid2f(2, 3, 0.0f);
            var b = new DenseGrid2f(3, 2, 1.0f);
            Assert.ThrowsAny<ArgumentException>(() => {
                a.copy(b);
            });
        }

        [Fact]
        public void DenseGrid2i_Copy_MismatchedShapeSameSize_Throws()
        {
            var a = new DenseGrid2i(2, 3, 0);
            var b = new DenseGrid2i(3, 2, 1);
            Assert.ThrowsAny<ArgumentException>(() => {
                a.copy(b);
            });
        }

        [Fact]
        public void DenseGrid2f_SetMinMax_MismatchedDimensions_ThrowsWithoutPartialMutation()
        {
            var a = new DenseGrid2f(3, 3, 10.0f);
            var smaller = new DenseGrid2f(2, 2, 1.0f);
            Assert.ThrowsAny<ArgumentException>(() => {
                a.set_min(smaller);
            });
            Assert.Equal(10.0f, a[0, 0]);

            var rect = new DenseGrid2f(3, 2, 10.0f);
            var transposed = new DenseGrid2f(2, 3, 20.0f);
            Assert.ThrowsAny<ArgumentException>(() => {
                rect.set_max(transposed);
            });
        }

        [Fact]
        public void DenseGrid2f_Indexer2D_NegativeOrOutOfRangeX_ThrowsInsteadOfWrappingRow()
        {
            var g = new DenseGrid2f(4, 3, 0.0f);
            g[3, 0] = 7.0f;
            g[0, 1] = 9.0f;
            var ex1 = Record.Exception(() => { _ = g[-1, 1]; });
            var ex2 = Record.Exception(() => { _ = g[4, 0]; });
            var ex3 = Record.Exception(() => { _ = g[new Vector2i(-1, 1)]; });
            var ex4 = Record.Exception(() => { _ = g[new Vector2i(4, 0)]; });
            Assert.True(ex1 is IndexOutOfRangeException || ex1 is ArgumentOutOfRangeException);
            Assert.True(ex2 is IndexOutOfRangeException || ex2 is ArgumentOutOfRangeException);
            Assert.True(ex3 is IndexOutOfRangeException || ex3 is ArgumentOutOfRangeException);
            Assert.True(ex4 is IndexOutOfRangeException || ex4 is ArgumentOutOfRangeException);
        }

        [Fact]
        public void DenseGrid2f_GetXPair_AtRightEdge_ThrowsInsteadOfWrappingRow()
        {
            var g = new DenseGrid2f(4, 3, 0.0f);
            g[3, 0] = 1.0f;
            g[0, 1] = 2.0f;
            double a = 0.0;
            double b = 0.0;
            var ex = Record.Exception(() => { g.get_x_pair(3, 0, out a, out b); });
            Assert.True(ex is IndexOutOfRangeException || ex is ArgumentOutOfRangeException);
        }

        [Fact]
        public void DenseGrid2i_IndexerAndIncrement_NegativeOrOutOfRangeX_ThrowsInsteadOfWrappingRow()
        {
            var g = new DenseGrid2i(4, 3, 0);
            var ex1 = Record.Exception(() => { g.increment(-1, 1); });
            var ex2 = Record.Exception(() => { g.atomic_increment(4, 0); });
            var ex3 = Record.Exception(() => { _ = g[new Vector2i(-1, 1)]; });
            Assert.True(ex1 is IndexOutOfRangeException || ex1 is ArgumentOutOfRangeException);
            Assert.True(ex2 is IndexOutOfRangeException || ex2 is ArgumentOutOfRangeException);
            Assert.True(ex3 is IndexOutOfRangeException || ex3 is ArgumentOutOfRangeException);
            Assert.Equal(0, g[3, 0]);
            Assert.Equal(0, g[0, 1]);
        }

        [Fact]
        public void DenseGrid2f_InsetIndices_NegativeBorderWidth_DoesNotYieldOutOfBounds()
        {
            var g = new DenseGrid2f(4, 4, 0.0f);
            List<Vector2i> indices;
            try {
                indices = g.InsetIndices(-1).ToList();
            } catch (ArgumentOutOfRangeException) {
                return;
            }
            Assert.All(indices, idx => {
                Assert.InRange(idx.x, 0, 3);
                Assert.InRange(idx.y, 0, 3);
            });
        }

        [Fact]
        public void DenseGrid2i_InsetIndices_NegativeBorderWidth_DoesNotYieldOutOfBounds()
        {
            var g = new DenseGrid2i(4, 4, 0);
            List<Vector2i> indices;
            try {
                indices = g.InsetIndices(-1).ToList();
            } catch (ArgumentOutOfRangeException) {
                return;
            }
            Assert.All(indices, idx => {
                Assert.InRange(idx.x, 0, 3);
                Assert.InRange(idx.y, 0, 3);
            });
        }

        [Fact]
        public void DenseGrid2i_Sum_Overflow_ThrowsInsteadOfWrappingNegative()
        {
            var g = new DenseGrid2i(2, 2, 1000000000);
            Assert.Throws<OverflowException>(() => {
                _ = g.sum();
            });
        }
}
}
