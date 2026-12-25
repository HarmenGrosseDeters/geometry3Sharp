using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.Confirmed
{
    public class DVectorConfirmedTests
    {
        // S1: core/DVector.cs — back getter crashes with IndexOutOfRangeException after resize(k * 2048)
        [Fact]
        public void BackGetter_AfterResizeToBlockMultiple_ReturnsLastElement()
        {
            var v = new DVector<int>();
            v.resize(2048);
            v[2047] = 12345;

            Assert.Equal(2048, v.Length);
            Assert.False(v.empty);
            Assert.Equal(12345, v.back);
        }

        // S2: core/DVector.cs — back setter crashes with IndexOutOfRangeException after resize(k * 2048)
        [Fact]
        public void BackSetter_AfterResizeToBlockMultiple_UpdatesLastElement()
        {
            var v = new DVector<int>();
            v.resize(4096);
            v.back = 777;

            Assert.Equal(777, v[4095]);
        }

        // S3: core/DVector.cs — copy crashes when dst (via Add, 1 block) copies src (via resize(2048), 2 blocks)
        [Fact]
        public void Copy_SameLengthBlockMultiple_AddDstFromResizeSrc_CopiesAllElements()
        {
            var dst = new DVector<int>();
            for (int i = 0; i < 2048; ++i)
                dst.Add(i);

            var src = new DVector<int>();
            src.resize(2048);
            for (int i = 0; i < 2048; ++i)
                src[i] = 10000 + i;

            dst.copy(src);

            Assert.Equal(2048, dst.Length);
            for (int i = 0; i < 2048; ++i)
                Assert.Equal(10000 + i, dst[i]);
        }

        // S4: core/DVector.cs — copy crashes when src retained an unused trailing block after pop_back
        [Fact]
        public void Copy_FromVectorShrunkByPopBackAcrossBlockBoundary_CopiesAllElements()
        {
            var src = new DVector<int>();
            for (int i = 0; i < 2049; ++i)
                src.Add(i);
            src.pop_back();
            src.pop_back();

            var dst = new DVector<int>();
            dst.copy(src);

            Assert.Equal(2047, dst.Length);
            for (int i = 0; i < 2047; ++i)
                Assert.Equal(i, dst[i]);
        }

        // S5: core/DVector.cs — copy leaves trailing unused block that crashes a subsequent copy
        [Fact]
        public void Copy_ChainedCopyThroughLargerVector_CopiesAllElements()
        {
            var b = new DVector<int>();
            for (int i = 0; i < 2048; ++i)
                b.Add(i * 3);

            var a = new DVector<int>();
            a.resize(5000);
            a.copy(b);

            var c = new DVector<int>();
            for (int i = 0; i < 2048; ++i)
                c.Add(-1);
            c.copy(a);

            Assert.Equal(2048, c.Length);
            for (int i = 0; i < 2048; ++i)
                Assert.Equal(i * 3, c[i]);
        }

        // S6: core/DVector.cs — GetBytes on DVector<char> uses Marshal.SizeOf(char)==1 with Buffer.BlockCopy (2 bytes/char), silently truncating half the data
        [Fact]
        public void GetBytes_CharVector_ReturnsExactUtf16Bytes()
        {
            char[] expectedChars = new char[] { 'A', 'B', 'C', '\u03A9' };
            var v = new DVector<char>(expectedChars);

            byte[] bytes = v.GetBytes();

            byte[] expectedBytes = new byte[expectedChars.Length * sizeof(char)];
            Buffer.BlockCopy(expectedChars, 0, expectedBytes, 0, expectedBytes.Length);
            Assert.Equal(expectedBytes, bytes);
        }

        // S7: core/DVector.cs — GetBytes on DVector<bool> uses Marshal.SizeOf(bool)==4 with Buffer.BlockCopy (1 byte/bool),
        // silently returning 4x bytes leaking popped/adjacent slots for <= 512 elements (and crashing for >= 513 elements)
        [Fact]
        public void GetBytes_BoolVector_ReturnsExactBoolBytes()
        {
            var v = new DVector<bool>();
            v.Add(true);
            v.Add(true);
            v.pop_back(); // Length == 1, single element is true

            byte[] bytes = v.GetBytes();

            byte[] expectedBytes = new byte[1];
            Buffer.BlockCopy(new bool[] { true }, 0, expectedBytes, 0, 1);
            Assert.Equal(expectedBytes, bytes);
        }

        // S9: core/DVector.cs — Fill writes beyond Length to full block capacity, corrupting elements added by subsequent resize
        [Fact]
        public void Fill_ThenResizeLarger_NewElementsAreDefaultNotFillValue()
        {
            var v = new DVector<int>();
            v.Add(1);
            v.Add(2);
            v.Add(3);
            v.Fill(99);

            v.resize(2050);

            Assert.Equal(99, v[0]);
            Assert.Equal(99, v[1]);
            Assert.Equal(99, v[2]);
            Assert.Equal(0, v[3]);
            Assert.Equal(0, v[2047]);
            Assert.Equal(0, v[2048]);
            Assert.Equal(0, v[2049]);
        }

        // S10: core/DVector.cs — resize(0) (documented to empty the vector) then resize(larger) resurrects stale values in block 0 while zeroing block 1
        [Fact]
        public void ResizeToZeroThenLarger_NewElementsAreDefaultNotStale()
        {
            var v = new DVector<int>();
            for (int i = 0; i < 3000; ++i)
                v.Add(7);

            v.resize(0);
            Assert.True(v.empty);

            v.resize(3000);

            Assert.Equal(0, v[0]);
            Assert.Equal(0, v[2047]);
            Assert.Equal(0, v[2048]);
            Assert.Equal(0, v[2999]);
        }
    }
}
