using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.OpenContract
{
    public class Bitmap3OpenContractTests
    {
        // Two negative dimensions yield a positive int32 product (-2 * -3 * 4 = 24), so
        // Bitmap3(Vector3i) returns normally with negative Dimensions, inverted GridBounds,
        // empty Indices(), and Bits.Count = 24.
        [Fact]
        public void Constructor_TwoNegativeDimensions_ThrowsInsteadOfCorruptedState()
        {
            Assert.ThrowsAny<ArgumentException>(() => new Bitmap3(new Vector3i(-2, -3, 4)));
        }

        // A negative dimension combined with a zero dimension yields product 0, so
        // Bitmap3(Vector3i) returns normally with negative Dimensions and inverted GridBounds.
        [Fact]
        public void Constructor_NegativeAndZeroDimension_ThrowsInsteadOfCorruptedState()
        {
            Assert.ThrowsAny<ArgumentException>(() => new Bitmap3(new Vector3i(-5, 0, 4)));
        }

        // Set and this[Vector3i] lack per-axis bounds checks: positive out-of-bounds x or y
        // silently wraps across row/slab boundaries and corrupts unrelated valid voxels.
        [Fact]
        public void OutOfBoundsPositiveAxis_SetAndIndexer_DoNotWrapIntoValidCells()
        {
            Bitmap3 bmp = new Bitmap3(new Vector3i(4, 3, 2));

            bool threwX = false;
            try
            {
                bmp.Set(new Vector3i(4, 0, 0), true);
            }
            catch (ArgumentException)
            {
                threwX = true;
            }
            catch (IndexOutOfRangeException)
            {
                threwX = true;
            }

            Assert.False(bmp.Get(new Vector3i(0, 1, 0)));
            Assert.True(threwX);

            bool threwY = false;
            try
            {
                bmp[new Vector3i(0, 3, 0)] = true;
            }
            catch (ArgumentException)
            {
                threwY = true;
            }
            catch (IndexOutOfRangeException)
            {
                threwY = true;
            }

            Assert.False(bmp.Get(new Vector3i(0, 0, 1)));
            Assert.True(threwY);
        }

        // Negative x or y coordinates with positive y or z silently wrap into valid earlier
        // voxels and overwrite them instead of rejecting the out-of-bounds index.
        [Fact]
        public void OutOfBoundsNegativeAxis_Set_DoesNotWrapIntoValidCells()
        {
            Bitmap3 bmp = new Bitmap3(new Vector3i(4, 3, 2));

            bool threwX = false;
            try
            {
                bmp.Set(new Vector3i(-1, 1, 0), true);
            }
            catch (ArgumentException)
            {
                threwX = true;
            }
            catch (IndexOutOfRangeException)
            {
                threwX = true;
            }

            Assert.False(bmp.Get(new Vector3i(3, 0, 0)));
            Assert.True(threwX);

            bool threwY = false;
            try
            {
                bmp.Set(new Vector3i(0, -1, 1), true);
            }
            catch (ArgumentException)
            {
                threwY = true;
            }
            catch (IndexOutOfRangeException)
            {
                threwY = true;
            }

            Assert.False(bmp.Get(new Vector3i(0, 2, 0)));
            Assert.True(threwY);
        }

        // Unchecked int32 z * slab_size overflows modulo 2^32: on (4,4,4) (slab_size = 16),
        // z = 1 << 28 wraps to linear index 0 and silently overwrites valid voxel (0,0,0).
        [Fact]
        public void OverflowingZIndex_Set_DoesNotWrapIntoValidCellZero()
        {
            Bitmap3 bmp = new Bitmap3(new Vector3i(4, 4, 4));
            Vector3i hugeZ = new Vector3i(0, 0, 1 << 28);

            bool threw = false;
            try
            {
                bmp.Set(hugeZ, true);
            }
            catch (ArgumentException)
            {
                threw = true;
            }
            catch (IndexOutOfRangeException)
            {
                threw = true;
            }
            catch (OverflowException)
            {
                threw = true;
            }

            Assert.False(bmp.Get(new Vector3i(0, 0, 0)));
            Assert.True(threw);
        }
    }
}
