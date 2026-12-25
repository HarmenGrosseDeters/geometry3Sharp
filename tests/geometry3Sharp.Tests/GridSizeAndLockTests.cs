using System;
using Xunit;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    /// <summary> dense grids and bitmaps whose size does not fit an array, and locks left taken by an exception (issue 3926) </summary>
    public class GridSizeAndLockTests
    {
        [Theory]
        [InlineData(65536, 1, 65537)]     // the product wraps to 65536
        [InlineData(65536, 65536, 1)]     // ... to 0
        [InlineData(2048, 2048, 1024)]    // 2^32
        [InlineData(46341, 46341, 2)]
        [InlineData(-2, -3, 4)]           // a positive product of negative sizes
        [InlineData(-5, 0, 4)]
        [InlineData(3, 4, -5)]
        public void Grids3_SizeThatNoArrayHolds_IsRefusedAndChangesNothing(int ni, int nj, int nk)
        {
            Assert.Throws<ArgumentOutOfRangeException>(() => new Bitmap3(new Vector3i(ni, nj, nk)));
            Assert.Throws<ArgumentOutOfRangeException>(() => new DenseGrid3f(ni, nj, nk, 1f));
            Assert.Throws<ArgumentOutOfRangeException>(() => new DenseGrid3i(ni, nj, nk, 1));
            var f = new DenseGrid3f(2, 3, 4, 5f);
            var i = new DenseGrid3i(2, 3, 4, 5);
            Assert.Throws<ArgumentOutOfRangeException>(() => f.resize(ni, nj, nk));
            Assert.Throws<ArgumentOutOfRangeException>(() => i.resize(ni, nj, nk));
            Assert.Equal((2, 3, 4, 24), (f.ni, f.nj, f.nk, f.Buffer.Length));
            Assert.Equal((2, 3, 4, 24), (i.ni, i.nj, i.nk, i.Buffer.Length));
        }

        [Theory]
        [InlineData(65536, 65537)]
        [InlineData(65536, 65536)]
        [InlineData(-2, -3)]
        [InlineData(-5, 0)]
        public void Grids2_SizeThatNoArrayHolds_IsRefusedAndChangesNothing(int ni, int nj)
        {
            Assert.Throws<ArgumentOutOfRangeException>(() => new Bitmap2(ni, nj));
            Assert.Throws<ArgumentOutOfRangeException>(() => new DenseGrid2f(ni, nj, 1f));
            Assert.Throws<ArgumentOutOfRangeException>(() => new DenseGrid2i(ni, nj, 1));
            var f = new DenseGrid2f(2, 3, 5f);
            var i = new DenseGrid2i(2, 3, 5);
            var b = new Bitmap2(2, 3);
            Assert.Throws<ArgumentOutOfRangeException>(() => f.resize(ni, nj));
            Assert.Throws<ArgumentOutOfRangeException>(() => i.resize(ni, nj));
            Assert.Throws<ArgumentOutOfRangeException>(() => b.Resize(new Vector2i(ni, nj)));
            Assert.Equal((2, 3, 6), (f.ni, f.nj, f.Buffer.Length));
            Assert.Equal((2, 3, 6), (i.ni, i.nj, i.Buffer.Length));
            Assert.Equal((new Vector2i(2, 3), 6), (b.Dimensions, b.Bits.Count));
        }

        [Fact]
        public void Grids_EmptyOnAnAxis_IsStillAllowed()
        {
            Assert.Empty(new DenseGrid3f(0, 70000, 70000, 1f).Buffer);
            Assert.Empty(new DenseGrid3i(70000, 70000, 0, 1).Buffer);
            Assert.Equal(0, new Bitmap3(new Vector3i(3, 0, 3)).Bits.Count);
            Assert.Empty(new DenseGrid2f(0, 70000, 1f).Buffer);
        }

        static MarchingCubesPro Cubes(Vector3d size) => new MarchingCubesPro {
            Implicit = new ImplicitSphere3d() { Origin = Vector3d.Zero, Radius = 2 },
            Bounds = new AxisAlignedBox3d(Vector3d.Zero, size), CubeSize = 1, ParallelCompute = false
        };

        [Fact]
        public void MarchingCubesPro_GridThatNoArrayHolds_SaysTheCellSizeIsTooSmall()
        {
            var x = Assert.Throws<ArgumentOutOfRangeException>(() => Cubes(new Vector3d(1625, 1625, 1625)).Generate());
            Assert.Contains("cell size is too small for the bounds", x.Message);
            // one cell too many: n^3 cells still fit an array, the (n + 1)^3 (continuation: (n + 2)^3) values don't
            x = Assert.Throws<ArgumentOutOfRangeException>(() => Cubes(new Vector3d(1289, 1289, 1289)).Generate());
            Assert.Contains("cell size is too small for the bounds", x.Message);
            x = Assert.Throws<ArgumentOutOfRangeException>(() => Cubes(new Vector3d(1288, 1288, 1288)).GenerateContinuation(new Vector3d[0]));
            Assert.Contains("cell size is too small for the bounds", x.Message);
            x = Assert.Throws<ArgumentOutOfRangeException>(() => Cubes(new Vector3d(65535, 65535, 0.5)).GenerateContinuation(new Vector3d[0]));
            Assert.Contains("cell size is too small for the bounds", x.Message);
        }

        [Fact]
        public void Bitmap_CopyOfTheGridElement_IsIndependent()
        {
            var bmp = new Bitmap3(new Vector3i(4, 3, 2));
            bmp.Set(new Vector3i(3, 2, 1), true);
            var copy = (Bitmap3)bmp.CreateNewGridElement(true);
            Assert.Equal(bmp.Dimensions, copy.Dimensions);
            Assert.True(copy.Get(new Vector3i(3, 2, 1)));
            copy.Set(new Vector3i(3, 2, 1), false);
            copy.Set(new Vector3i(1, 0, 0), true);
            Assert.True(bmp.Get(new Vector3i(3, 2, 1)));
            Assert.False(bmp.Get(new Vector3i(1, 0, 0)));
            Assert.False(((Bitmap3)bmp.CreateNewGridElement(false)).Get(new Vector3i(3, 2, 1)));
        }

        [Fact]
        public void Bitmap_SafeSetOutOfRange_LeavesNoLockTaken()
        {
            var bmp = new Bitmap3(new Vector3i(3, 3, 3));
            Assert.Throws<ArgumentOutOfRangeException>(() => bmp.SafeSet(new Vector3i(0, 0, 3), true));
            bmp.SafeSet(new Vector3i(0, 0, 0), true);
            Assert.True(bmp.Get(new Vector3i(0, 0, 0)));
        }

        sealed class Key
        {
            public static bool Fail;
            public override bool Equals(object o) { if (Fail) throw new InvalidOperationException("equals"); return ReferenceEquals(this, o); }
            public override int GetHashCode() => 1;
        }

        static void AfterAFailedRemove(Action insert, Func<bool> remove)
        {
            insert();
            try {
                Key.Fail = true;
                Assert.Throws<InvalidOperationException>(() => remove());
            } finally { Key.Fail = false; }
            insert();
            Assert.True(remove());
        }

        [Fact]
        public void HashGrids_ThrowingEquals_LeavesNoLockTaken()
        {
            Key a = new Key(), none = new Key();
            var g3 = new PointHashGrid3d<Key>(1.0, none);
            AfterAFailedRemove(() => g3.InsertPoint(a, Vector3d.Zero), () => g3.RemovePoint(a, Vector3d.Zero));
            var g2 = new PointHashGrid2d<Key>(1.0, none);
            AfterAFailedRemove(() => g2.InsertPoint(a, Vector2d.Zero), () => g2.RemovePoint(a, Vector2d.Zero));
            var s = new SegmentHashGrid2d<Key>(1.0, none);
            AfterAFailedRemove(() => s.InsertSegment(a, Vector2d.Zero, 0.5), () => s.RemoveSegment(a, Vector2d.Zero));
        }

        [Fact]
        public void SafeListBuilder_ThrowingOperation_LeavesNoLockTaken()
        {
            var list = new SafeListBuilder<int>();
            Assert.Throws<InvalidOperationException>(() => list.SafeOperation(l => throw new InvalidOperationException()));
            list.SafeAdd(1);
            list.SafeOperation(l => l.Add(2));
            Assert.Equal(new[] { 1, 2 }, list.Result);
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection)
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class GridSizeAndLockTests
            {
                // the query of the vertex pass runs under a lock: a tree that is out of date throws there, and the other
                // threads waited for that lock for ever
                [Fact]
                public void SignedDistanceGrid_OutOfDateTree_ThrowsAndDoesNotHang()
                {
                    var sphere = new Sphere3Generator_NormalizedCube() { EdgeVertices = 20, Radius = 1 };
                    DMesh3 mesh = sphere.Generate().MakeDMesh();
                    var tree = new DMeshAABBTree3(mesh, true);
                    mesh.SetVertex(0, 1.01 * mesh.GetVertex(0));
                    var sdf = new MeshSignedDistanceGrid(mesh, 0.1) {
                        ComputeMode = MeshSignedDistanceGrid.ComputeModes.NarrowBand_SpatialFloodFill,
                        Spatial = tree, NarrowBandMaxDistance = 0.2, UseParallel = true
                    };
                    var run = System.Threading.Tasks.Task.Run(() => Record.Exception(() => sdf.Compute()));
                    Assert.True(run.Wait(TimeSpan.FromSeconds(4)), "Compute() hangs");
                    Assert.NotNull(run.Result);
                }
            }
        }

    }
}
