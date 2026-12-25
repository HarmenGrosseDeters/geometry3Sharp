using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W2_G7_R1_ConfirmedTests
    {
        private sealed class DummyGridElem : IGridElement3
        {
            public int Value;

            public IGridElement3 CreateNewGridElement(bool bCopy)
            {
                return new DummyGridElem { Value = bCopy ? Value : 0 };
            }
        }

        private sealed class ArrayPointSet : IPointSet
        {
            private readonly Vector3d[] _points;

            public ArrayPointSet(Vector3d[] points)
            {
                _points = points;
            }

            public int VertexCount => _points.Length;
            public int MaxVertexID => _points.Length;
            public bool HasVertexNormals => false;
            public bool HasVertexColors => false;
            public Vector3d GetVertex(int i) => _points[i];
            public Vector3f GetVertexNormal(int i) => Vector3f.Zero;
            public Vector3f GetVertexColor(int i) => Vector3f.Zero;
            public bool IsVertex(int vID) => vID >= 0 && vID < _points.Length;
            public IEnumerable<int> VertexIndices() => Enumerable.Range(0, _points.Length);
            public int Timestamp => 0;
        }

        private sealed class OneShotEnumerable<T> : IEnumerable<T>
        {
            private readonly T[] _items;
            private bool _consumed;

            public OneShotEnumerable(T[] items)
            {
                _items = items;
            }

            public IEnumerator<T> GetEnumerator()
            {
                if (_consumed)
                    yield break;
                _consumed = true;
                for (int i = 0; i < _items.Length; ++i)
                    yield return _items[i];
            }

            IEnumerator IEnumerable.GetEnumerator() => GetEnumerator();
        }

        [Fact]
        public void PointSetHashtable_FindInBall_LargeOrigin_DoesNotMissCellBorderNeighbor()
        {
            double u = 1.0 / (1 << 23);
            double cellSize = 1.0 + 3.5 * u;
            double halfCell = cellSize * 0.5;
            Vector3d origin = new Vector3d(1e9, 0.0, 0.0);
            Vector3d p0 = new Vector3d(1e9 + 2.0 + 6.0 * u, halfCell, halfCell);
            Vector3d p1 = new Vector3d(1e9 + 2.0 + 7.0 * u, halfCell, halfCell);
            double r = 1.5 * u;

            Assert.True(p0.Distance(p1) < r);

            var ht = new PointSetHashtable(new ArrayPointSet(new Vector3d[] { p0, p1 }));
            ht.Build(cellSize, origin);

            int[] buffer = new int[8];
            int count;
            Assert.True(ht.FindInBall(p0, r, buffer, out count));
            Assert.Equal(2, count);
            Assert.Contains(0, buffer.Take(count));
            Assert.Contains(1, buffer.Take(count));
        }

        [Fact]
        public void PointSetHashtable_BuildDefault_LargeOrigin_FindInBallMatchesBruteForce()
        {
            double u = 1.0 / (1 << 23);
            double cellSize = 1.0 + 3.5 * u;
            double halfCell = cellSize * 0.5;
            Vector3d pMin = new Vector3d(1e9, 0.0, 0.0);
            Vector3d pMax = new Vector3d(1e9 + 64.0 * cellSize, 0.0, 0.0);
            Vector3d p0 = new Vector3d(1e9 + 2.0 + 6.0 * u, halfCell, halfCell);
            Vector3d p1 = new Vector3d(1e9 + 2.0 + 7.0 * u, halfCell, halfCell);
            double r = 1.5 * u;

            Assert.True(p0.Distance(p1) < r);

            var ht = new PointSetHashtable(new ArrayPointSet(new Vector3d[] { pMin, pMax, p0, p1 }));
            ht.Build(64);

            int[] buffer = new int[8];
            int count;
            Assert.True(ht.FindInBall(p0, r, buffer, out count));
            Assert.Equal(2, count);
            Assert.Contains(2, buffer.Take(count));
            Assert.Contains(3, buffer.Take(count));
        }

        [Fact]
        public void PointSetHashtable_FindInBall_NegativeRadius_ReturnsZeroHits()
        {
            var pts = new Vector3d[]
            {
                new Vector3d(0.2, 0.5, 0.5),
                new Vector3d(0.3, 0.5, 0.5),
                new Vector3d(10.0, 0.5, 0.5)
            };
            var ht = new PointSetHashtable(new ArrayPointSet(pts));
            ht.Build(1.0, Vector3d.Zero);

            int[] buffer = new int[8];
            int count;
            Assert.True(ht.FindInBall(new Vector3d(0.25, 0.5, 0.5), -0.5, buffer, out count));
            Assert.Equal(0, count);
        }

        [Fact]
        public void DSparseGrid3_EmptyGrid_DimensionsIsZero()
        {
            var grid = new DSparseGrid3<DummyGridElem>(new DummyGridElem());

            Assert.Equal(0, grid.Count);
            Assert.Equal(0.0, grid.Density);
            Assert.Equal(Vector3i.Zero, grid.Dimensions);
        }

        [Fact]
        public void DSparseGrid3_Free_UpdatesBoundsDimensionsAndDensity()
        {
            var grid = new DSparseGrid3<DummyGridElem>(new DummyGridElem());
            grid.Get(Vector3i.Zero, true);
            grid.Get(new Vector3i(10, 10, 10), true);

            Assert.True(grid.Free(new Vector3i(10, 10, 10)));
            Assert.Equal(1, grid.Count);
            Assert.Equal(new AxisAlignedBox3i(Vector3i.Zero, Vector3i.Zero), grid.BoundsInclusive);
            Assert.Equal(Vector3i.One, grid.Dimensions);
            Assert.Equal(1.0, grid.Density, 12);

            Assert.True(grid.Free(Vector3i.Zero));
            Assert.Equal(0, grid.Count);
            Assert.Equal(AxisAlignedBox3i.Empty, grid.BoundsInclusive);
            Assert.Equal(Vector3i.Zero, grid.Dimensions);
        }

        [Fact]
        public void DSparseGrid3_FreeAllAndReuse_ResetsBoundsAndDimensions()
        {
            var grid = new DSparseGrid3<DummyGridElem>(new DummyGridElem());
            grid.Get(new Vector3i(-5, -5, -5), true);
            grid.Get(new Vector3i(5, 5, 5), true);

            grid.FreeAll();
            Assert.Equal(0, grid.Count);
            Assert.Equal(AxisAlignedBox3i.Empty, grid.BoundsInclusive);
            Assert.Equal(Vector3i.Zero, grid.Dimensions);

            Vector3i idx = new Vector3i(-2, -2, -2);
            grid.Get(idx, true);
            Assert.Equal(1, grid.Count);
            Assert.Equal(new AxisAlignedBox3i(idx, idx), grid.BoundsInclusive);
            Assert.Equal(Vector3i.One, grid.Dimensions);
            Assert.Equal(1.0, grid.Density, 12);
        }

        [Fact]
        public void ContOrientedBox3_LargeOffset_CoplanarTriangle_ContainsAllInputPoints()
        {
            Vector3d shift = new Vector3d(1e9, 1e9, 1e9);
            Vector3d[] pts = new Vector3d[]
            {
                shift,
                shift + new Vector3d(1.0, 0.25, 0.5),
                shift + new Vector3d(0.25, 1.0, 0.75)
            };

            var cont = new ContOrientedBox3(pts);
            Assert.True(cont.ResultValid);
            for (int i = 0; i < pts.Length; ++i)
                Assert.True(cont.Box.Contains(pts[i]));
        }

        [Fact]
        public void ContOrientedBox3_LargeOffset_NonDegenerateTetrahedron_ContainsAllInputPoints()
        {
            Vector3d shift = new Vector3d(1e9, 1e9, 1e9);
            Vector3d[] pts = new Vector3d[]
            {
                shift,
                shift + new Vector3d(1.0, 0.25, 0.5),
                shift + new Vector3d(0.25, 1.0, 0.75),
                shift + new Vector3d(0.5, 0.5, 1.5)
            };
            double[] weights = new double[] { 10.0, 1.0, 1.0, 1.0 };

            var cont = new ContOrientedBox3(pts);
            Assert.True(cont.ResultValid);
            for (int i = 0; i < pts.Length; ++i)
                Assert.True(cont.Box.Contains(pts[i]));

            var contWeighted = new ContOrientedBox3(pts, weights);
            Assert.True(contWeighted.ResultValid);
            for (int i = 0; i < pts.Length; ++i)
                Assert.True(contWeighted.Box.Contains(pts[i]));
        }

        [Fact]
        public void ContOrientedBox3_ReturnedAxes_FormRightHandedBasis()
        {
            Vector3d[] corners = new Vector3d[]
            {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1.0, 0.0, 0.0),
                new Vector3d(0.0, 2.0, 0.0),
                new Vector3d(1.0, 2.0, 0.0),
                new Vector3d(0.0, 0.0, 3.0),
                new Vector3d(1.0, 0.0, 3.0),
                new Vector3d(0.0, 2.0, 3.0),
                new Vector3d(1.0, 2.0, 3.0)
            };
            double[] weights = new double[] { 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0 };

            var cont = new ContOrientedBox3(corners);
            Assert.True(cont.ResultValid);
            double det = cont.Box.AxisX.Cross(cont.Box.AxisY).Dot(cont.Box.AxisZ);
            Assert.True(det > 0.999999);

            var contWeighted = new ContOrientedBox3(corners, weights);
            Assert.True(contWeighted.ResultValid);
            double detW = contWeighted.Box.AxisX.Cross(contWeighted.Box.AxisY).Dot(contWeighted.Box.AxisZ);
            Assert.True(detW > 0.999999);
        }

        [Fact]
        public void PointList_CreateNewGridElement_WithCopyTrue_CopiesElements()
        {
            var list = new PointSetHashtable.PointList { 3, 7, 11 };

            var emptyCopy = (PointSetHashtable.PointList)list.CreateNewGridElement(false);
            Assert.Empty(emptyCopy);

            var fullCopy = (PointSetHashtable.PointList)list.CreateNewGridElement(true);
            Assert.Equal(new int[] { 3, 7, 11 }, fullCopy);
        }
    }
}
