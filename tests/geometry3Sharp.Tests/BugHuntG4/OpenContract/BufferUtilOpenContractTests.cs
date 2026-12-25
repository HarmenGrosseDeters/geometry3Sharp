using System;
using System.Collections.Generic;
using System.IO;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.OpenContract
{
    public class BufferUtilOpenContractTests
    {
        // S9: core/BufferUtil.cs — Filter<T> returns null instead of an empty array when zero elements pass FilterF,
        // despite XML doc stating "return a new array containing only elements ... that pass FilterF test".
        [Fact]
        public void Filter_NoMatchingElements_ReturnsEmptyArrayNotNull()
        {
            int[] result = BufferUtil.Filter(new int[] { 1, 2, 3 }, x => x > 10);

            Assert.NotNull(result);
            Assert.Empty(result);
        }

        // S10: core/BufferUtil.cs — Filter<T> evaluates FilterF twice per element (CountValid then copy loop),
        // returning default(T)-filled elements [0, 0, 0] for a stateful deduplicating predicate.
        [Fact]
        public void Filter_StatefulDeduplicatingPredicate_ReturnsMatchingElementsNotDefaults()
        {
            var seen = new HashSet<int>();
            int[] input = new int[] { 5, 7, 5, 9, 7 };

            int[] result = BufferUtil.Filter(input, x => seen.Add(x));

            Assert.NotNull(result);
            Assert.Equal(new int[] { 5, 7, 9 }, result);
        }

        // S12: core/BufferUtil.cs — FilterInPlace with max_i > data.Length mutates data in place before
        // throwing IndexOutOfRangeException.
        [Fact]
        public void FilterInPlace_MaxIGreaterThanLength_DoesNotPartiallyMutateBeforeThrowing()
        {
            int[] data = new int[] { 1, 2, 3 };

            Assert.ThrowsAny<Exception>(() => BufferUtil.FilterInPlace(data, x => x == 2, 5));
            Assert.Equal(new int[] { 1, 2, 3 }, data);
        }

        // S13: core/BufferUtil.cs — DecompressZLib stops reading once header msgLength bytes are produced,
        // silently returning truncated data when header length is smaller than actual decompressed stream.
        [Fact]
        public void DecompressZLib_TruncatedLengthHeader_ThrowsInvalidDataException()
        {
            byte[] original = new byte[] { 10, 20, 30, 40, 50, 60, 70, 80 };
            byte[] compressed = BufferUtil.CompressZLib(original, false);
            byte[] forged = (byte[])compressed.Clone();
            Buffer.BlockCopy(BitConverter.GetBytes(4), 0, forged, 0, 4);

            Assert.Throws<InvalidDataException>(() => BufferUtil.DecompressZLib(forged));
        }

        // S14: core/BufferUtil.cs — DecompressZLib with msgLength == 0 never reads from DeflateStream,
        // silently returning an empty buffer on corrupt non-deflate payload bytes.
        [Fact]
        public void DecompressZLib_ZeroLengthHeaderWithCorruptPayload_ThrowsInvalidDataException()
        {
            byte[] corrupt = new byte[] { 0, 0, 0, 0, 0xFF, 0xFE, 0xFD, 0xFC };

            Assert.Throws<InvalidDataException>(() => BufferUtil.DecompressZLib(corrupt));
        }

        // S17: core/BufferUtil.cs — SetVertex3 and SetTriangle compute 3 * i in unchecked 32-bit arithmetic;
        // overflowing indices (e.g., 1431655766 -> 2, -1431655765 -> 1) silently overwrite valid slots.
        [Fact]
        public void SetVertex3_And_SetTriangle_OverflowingIndex_ThrowsInsteadOfSilentlyOverwriting()
        {
            double[] verts = new double[5];
            int[] tris = new int[4];

            Assert.ThrowsAny<Exception>(() => BufferUtil.SetVertex3(verts, 1431655766, 1.0, 2.0, 3.0));
            Assert.ThrowsAny<Exception>(() => BufferUtil.SetTriangle(tris, -1431655765, 7, 8, 9));
        }

        // S18: core/BufferUtil.cs — SetVertex2 computes 2 * i in unchecked 32-bit arithmetic;
        // i = int.MinValue wraps 2 * i to 0 and silently overwrites v[0] and v[1].
        [Fact]
        public void SetVertex2_IntMinValueIndex_ThrowsInsteadOfSilentlyOverwriting()
        {
            double[] verts = new double[2];

            Assert.ThrowsAny<Exception>(() => BufferUtil.SetVertex2(verts, int.MinValue, 1.0, 2.0));
        }

        // S19: core/BufferUtil.cs — SetVertex3 writes v[3*i] before failing on v[3*i+1],
        // partially mutating the array on out-of-range index.
        [Fact]
        public void SetVertex3_ShortBuffer_DoesNotPartiallyMutateBeforeThrowing()
        {
            double[] verts = new double[] { 1.0, 2.0, 3.0, 4.0 };

            Assert.Throws<IndexOutOfRangeException>(() => BufferUtil.SetVertex3(verts, 1, 99.0, 98.0, 97.0));
            Assert.Equal(4.0, verts[3]);
        }

        // S20: core/BufferUtil.cs — Dot and DistanceSquared iterate only up to a.Length, silently ignoring
        // trailing elements of b when a.Length < b.Length (while reversing arguments throws IndexOutOfRangeException).
        [Fact]
        public void Dot_And_DistanceSquared_MismatchedLengths_ThrowArgumentException()
        {
            double[] a = new double[] { 1.0 };
            double[] b = new double[] { 1.0, 100.0 };

            Assert.Throws<ArgumentException>(() => BufferUtil.Dot(a, b));
            Assert.Throws<ArgumentException>(() => BufferUtil.DistanceSquared(a, b));
        }

        // S21: core/BufferUtil.cs — MultiplyAdd overloads and MultiplyAdd_GetSqrSum iterate only up to dest.Length,
        // silently ignoring trailing elements when dest is shorter than add/multiply.
        [Fact]
        public void MultiplyAdd_And_MultiplyAddGetSqrSum_MismatchedLengths_ThrowArgumentException()
        {
            double[] dest = new double[] { 1.0 };
            double[] mul = new double[] { 2.0, 9.0 };
            double[] add = new double[] { 3.0, 4.0 };

            Assert.Throws<ArgumentException>(() => BufferUtil.MultiplyAdd(dest, 2.0, add));
            Assert.Throws<ArgumentException>(() => BufferUtil.MultiplyAdd(dest, mul, add));
            Assert.Throws<ArgumentException>(() => BufferUtil.MultiplyAdd_GetSqrSum(dest, 2.0, add));
        }

        // S22: core/BufferUtil.cs — ParallelDot iterates only over a.Length and b.Length,
        // silently leaving trailing elements/rows untouched on mismatched array dimensions.
        [Fact]
        public void ParallelDot_MismatchedLengths_ThrowsArgumentException()
        {
            double[] a = new double[] { 2.0 };
            double[][] b = new double[][] { new double[] { 3.0, 4.0 } };
            double[][] result = new double[][] { new double[] { 0.0, 0.0 } };

            Assert.Throws<ArgumentException>(() => BufferUtil.ParallelDot(a, b, result));
        }

        // S24: core/BufferUtil.cs — Byte-array decoders (ToInt, ToVectorArray3d, etc.) silently discard
        // trailing bytes when buffer.Length is not a multiple of element/tuple byte size.
        [Fact]
        public void ByteDecoders_NonMultipleByteLength_ThrowArgumentException()
        {
            Assert.Throws<ArgumentException>(() => BufferUtil.ToInt(new byte[5]));
            Assert.Throws<ArgumentException>(() => BufferUtil.ToVectorArray3d(new byte[23]));
        }

        // S25: core/BufferUtil.cs — ArrayAlias<T> does not check for unchecked Index + i overflow;
        // with Index = int.MinValue, alias[int.MinValue] wraps to index 0 and silently reads Source[0].
        [Fact]
        public void ArrayAlias_IntMinValueOverflow_ThrowsInsteadOfAccessingIndex0()
        {
            int[] arr = new int[] { 42, 99 };
            var alias = new ArrayAlias<int>(arr, int.MinValue);

            Assert.ThrowsAny<Exception>(() => { int x = alias[int.MinValue]; });
        }
    }
}
