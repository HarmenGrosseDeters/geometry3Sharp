using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class DSparseGrid3Tests
    {
        static DSparseGrid3<Bitmap3> Grid() => new DSparseGrid3<Bitmap3>(new Bitmap3(new Vector3i(2, 2, 2)));

        static void AssertEmpty(DSparseGrid3<Bitmap3> grid)
        {
            Assert.Equal(0, grid.Count);
            Assert.Equal(0.0, grid.Density);
            Assert.Equal(AxisAlignedBox3i.Empty, grid.BoundsInclusive);
            Assert.Equal(Vector3i.Zero, grid.Dimensions);
        }

        // C49, C51
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void EmptiedGrid_StartsAgainFromNothing(bool all)
        {
            DSparseGrid3<Bitmap3> grid = Grid();
            AssertEmpty(grid);
            grid.Get(new Vector3i(-5, -5, -5));
            grid.Get(new Vector3i(5, 5, 5));
            if (all)
                grid.FreeAll();
            else {
                Assert.True(grid.Free(new Vector3i(-5, -5, -5)));
                Assert.True(grid.Free(new Vector3i(5, 5, 5)));
            }
            AssertEmpty(grid);
            grid.Get(Vector3i.One);
            Assert.Equal(new AxisAlignedBox3i(Vector3i.One, Vector3i.One), grid.BoundsInclusive);
            Assert.Equal(Vector3i.One, grid.Dimensions);
            Assert.Equal(1.0, grid.Density);
        }

        // C59
        [Fact]
        public void Elements_AreCopiedWhenAsked()
        {
            var list = new PointSetHashtable.PointList { 3, 7, 11 };
            var copy = (PointSetHashtable.PointList)list.CreateNewGridElement(true);
            Assert.Equal(list.ToArray(), copy.ToArray());
            copy.Add(1);
            Assert.Equal(3, list.Count);
            Assert.Empty((PointSetHashtable.PointList)list.CreateNewGridElement(false));

            var bits = new Bitmap3(new Vector3i(2, 2, 2));
            bits[new Vector3i(1, 0, 1)] = true;
            var bitCopy = (Bitmap3)bits.CreateNewGridElement(true);
            Assert.True(bitCopy[new Vector3i(1, 0, 1)]);
            bitCopy[new Vector3i(1, 0, 1)] = false;
            Assert.True(bits[new Vector3i(1, 0, 1)]);
        }
    }
}
