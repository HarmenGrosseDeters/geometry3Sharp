using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.Confirmed
{
    public class Bitmap3ConfirmedTests
    {
        // Documented in IGridElement3 (spatial/DSparseGrid3.cs) and spatial/Bitmap3.cs:
        // CreateNewGridElement(true) must return a new Bitmap3 copying all bits independently,
        // instead of throwing NotImplementedException.
        [Fact]
        public void CreateNewGridElement_CopyTrue_CopiesBitsIndependently()
        {
            Bitmap3 bmp = new Bitmap3(new Vector3i(4, 3, 2));
            bmp.Set(new Vector3i(0, 0, 0), true);
            bmp.Set(new Vector3i(3, 2, 1), true);
            bmp.Set(new Vector3i(1, 2, 0), true);
            bmp.Set(new Vector3i(2, 0, 1), true);

            IGridElement3 elem = bmp.CreateNewGridElement(true);
            Bitmap3 copy = Assert.IsType<Bitmap3>(elem);

            Assert.Equal(bmp.Dimensions, copy.Dimensions);
            foreach (Vector3i idx in bmp.Indices())
            {
                Assert.Equal(bmp.Get(idx), copy.Get(idx));
            }

            // Mutating copy must not affect original.
            copy.Set(new Vector3i(0, 0, 0), false);
            copy.Set(new Vector3i(1, 0, 0), true);
            Assert.True(bmp.Get(new Vector3i(0, 0, 0)));
            Assert.False(bmp.Get(new Vector3i(1, 0, 0)));
        }

        // SafeSet acquires SpinLock bit_lock without try/finally (spatial/Bitmap3.cs):
        // an out-of-range ArgumentOutOfRangeException permanently leaks bit_lock so subsequent
        // valid SafeSet calls throw LockRecursionException on the same thread (or deadlock other threads).
        [Fact]
        public void SafeSet_AfterOutOfBoundsThrow_ReleasesLockForSubsequentCalls()
        {
            Bitmap3 bmp = new Bitmap3(new Vector3i(3, 3, 3));

            Assert.Throws<ArgumentOutOfRangeException>(() => bmp.SafeSet(new Vector3i(0, 0, 3), true));

            bmp.SafeSet(new Vector3i(0, 0, 0), true);
            Assert.True(bmp.Get(new Vector3i(0, 0, 0)));
        }

        // Bitmap3(Vector3i) computes unchecked int32 dims.x * dims.y * dims.z (spatial/Bitmap3.cs):
        // 65536 * 1 * 65537 wraps to +65536 (8 KB), silently constructing a truncated bitmap
        // where distinct in-bounds coordinates (0,0,0) and (0,0,65536) alias the same bit.
        [Fact]
        public void Constructor_PositiveDimensionProductOverflow_ThrowsInsteadOfTruncatingAndAliasing()
        {
            bool threw = false;
            Bitmap3 bmp = null;
            try
            {
                bmp = new Bitmap3(new Vector3i(65536, 1, 65537));
            }
            catch (OverflowException)
            {
                threw = true;
            }
            catch (ArgumentException)
            {
                threw = true;
            }
            catch (OutOfMemoryException)
            {
                threw = true;
            }

            if (!threw)
            {
                bmp.Set(new Vector3i(0, 0, 0), true);
                bool aliased = bmp.Get(new Vector3i(0, 0, 65536));
                Assert.True(
                    threw,
                    "Expected constructor to throw on int32 overflow, but got Bits.Count="
                    + bmp.Bits.Count + " and (0,0,65536) aliased (0,0,0)=" + aliased);
            }
        }

        // Bitmap3(Vector3i) computes unchecked int32 dims.x * dims.y for slab_size and size (spatial/Bitmap3.cs):
        // 65536 * 65536 * 1 wraps to 0 (0 bytes), silently returning an empty BitArray(0)
        // while reporting Dimensions = (65536, 65536, 1).
        [Fact]
        public void Constructor_SlabSizeOverflowToZero_ThrowsInsteadOfEmptyBitmap()
        {
            bool threw = false;
            Bitmap3 bmp = null;
            try
            {
                bmp = new Bitmap3(new Vector3i(65536, 65536, 1));
            }
            catch (OverflowException)
            {
                threw = true;
            }
            catch (ArgumentException)
            {
                threw = true;
            }
            catch (OutOfMemoryException)
            {
                threw = true;
            }

            Assert.True(
                threw,
                "Expected constructor to throw on slab_size int32 overflow, but got Bits.Count="
                + (bmp != null ? bmp.Bits.Count : -1));
        }
    }
}
