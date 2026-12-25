using System;
using System.Globalization;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.OpenContract
{
    public class DVectorOpenContractTests
    {
        // S8: core/DVector.cs — GetBytes uses Buffer.BlockCopy (primitives only) and throws ArgumentException on blittable structs like Vector3d
        [Fact]
        public void GetBytes_Vector3dStruct_ReturnsRawStructBytes()
        {
            var v = new DVector<Vector3d>();
            v.Add(new Vector3d(1.0, 2.0, 3.0));

            byte[] bytes = v.GetBytes();

            Assert.Equal(24, bytes.Length);
            Assert.Equal(1.0, BitConverter.ToDouble(bytes, 0));
            Assert.Equal(2.0, BitConverter.ToDouble(bytes, 8));
            Assert.Equal(3.0, BitConverter.ToDouble(bytes, 16));
        }

        // S11: core/DVector.cs — resize with negative count in [-2048, -1] does not throw and silently corrupts Length negative
        [Fact]
        public void Resize_NegativeCount_ThrowsArgumentOutOfRangeException()
        {
            var v = new DVector<int>();
            Assert.Throws<ArgumentOutOfRangeException>(() => v.resize(-1));
        }

        // S12: core/DVector.cs — FastGetBuffer throws ArgumentNullException on empty vector when pinning a zero-length array (pointer is null)
        [Fact]
        public unsafe void FastGetBuffer_EmptyVectorWithEmptyPinnedArray_Succeeds()
        {
            var vd = new DVector<double>();
            double[] bd = new double[0];
            fixed (double* pd = bd) {
                DVector<double>.FastGetBuffer(vd, pd);
            }

            var vf = new DVector<float>();
            float[] bf = new float[0];
            fixed (float* pf = bf) {
                DVector<float>.FastGetBuffer(vf, pf);
            }

            var vi = new DVector<int>();
            int[] bi = new int[0];
            fixed (int* pi = bi) {
                DVector<int>.FastGetBuffer(vi, pi);
            }
        }

        // S13: core/DVector.cs — MemoryUsageBytes calls Marshal.SizeOf(Blocks[0][0]) which throws on reference types (e.g. DVector<string>)
        [Fact]
        public void MemoryUsageBytes_ReferenceType_DoesNotThrow()
        {
            var v = new DVector<string>();
            int bytes = v.MemoryUsageBytes;
            Assert.True(bytes > 0);
        }

        // S14: core/DVector.cs — front silently returns stale element Blocks[0][0] on an empty vector instead of throwing
        [Fact]
        public void Front_OnEmptyVector_Throws()
        {
            var v = new DVector<int>();
            v.Add(42);
            v.pop_back();
            Assert.True(v.empty);

            Assert.ThrowsAny<Exception>(() => { int x = v.front; });
        }

        // S15: core/DVector.cs — indexer does not check i < Length, silently allowing read/write into unused capacity of allocated blocks
        [Fact]
        public void Indexer_BeyondLengthWithinFirstBlock_Throws()
        {
            var v = new DVector<int>();
            Assert.Equal(0, v.Length);

            Assert.ThrowsAny<Exception>(() => { int x = v[0]; });
        }

        // S17: core/DVector.cs — Add(value, nRepeat) silently ignores negative repeat counts instead of throwing
        [Fact]
        public void Add_NegativeRepeatCount_ThrowsArgumentOutOfRangeException()
        {
            var v = new DVector<int>();
            Assert.Throws<ArgumentOutOfRangeException>(() => v.Add(1, -5));
        }

        // S19: core/DVector.cs — GetBufferCast<T2> uses culture-dependent Convert.ChangeType, parsing "1.5" as 15 under de-DE
        [Fact]
        public void GetBufferCast_StringToDouble_IsCultureIndependent()
        {
            CultureInfo prev = Thread.CurrentThread.CurrentCulture;
            try {
                Thread.CurrentThread.CurrentCulture = new CultureInfo("de-DE");
                var v = new DVector<string>(new[] { "1.5", "2.25" });
                double[] result = v.GetBufferCast<double>();
                Assert.Equal(1.5, result[0]);
                Assert.Equal(2.25, result[1]);
            } finally {
                Thread.CurrentThread.CurrentCulture = prev;
            }
        }
    }
}
