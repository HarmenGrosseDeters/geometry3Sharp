using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using Xunit;
using g3;

namespace geometry3Sharp.Tests
{
    public class DVectorStorageTests
    {
        [Fact]
        public void LargeListGuards_ExceedingArrayLimit_FailWithClearMessageWithoutAllocating()
        {
            var v = new DVector<int>();

            var exReserve = Assert.Throws<OutOfMemoryException>(() => v.Reserve(DVector<int>.MaxArrayLength + 1));
            Assert.Contains("DVector<Int32>", exReserve.Message);
            Assert.Contains(DVector<int>.MaxArrayLength.ToString(), exReserve.Message);

            var exResize = Assert.Throws<OutOfMemoryException>(() => v.resize(DVector<int>.MaxArrayLength + 1));
            Assert.Contains("DVector<Int32>", exResize.Message);

            Assert.Throws<ArgumentOutOfRangeException>(() => v.resize(-1));

            var exCtor = Assert.Throws<OutOfMemoryException>(() => new DVector<int>(DVector<int>.MaxArrayLength + 1));
            Assert.Contains("DVector<Int32>", exCtor.Message);

            var exInsert = Assert.Throws<OutOfMemoryException>(() => v.insertAt(7, DVector<int>.MaxArrayLength));
            Assert.Contains("DVector<Int32>", exInsert.Message);

            var exInsertMax = Assert.Throws<OutOfMemoryException>(() => v.insertAt(7, int.MaxValue));
            Assert.Contains("2147483648", exInsertMax.Message);

            v.Add(42);
            var exRepeat = Assert.Throws<OutOfMemoryException>(() => v.Add(1, int.MaxValue));
            Assert.Contains("2147483648", exRepeat.Message);

            var exArrRepeat = Assert.Throws<OutOfMemoryException>(() => v.Add(new[] { 1, 2 }, int.MaxValue));
            Assert.Contains("DVector<Int32>", exArrRepeat.Message);

            Assert.Equal(1, v.Length);
            Assert.Equal(42, v[0]);
        }

        [Fact]
        public void SizeCalculation_SixtyFourBitAndNet48TwoGbLimits_ExactWithoutAllocating()
        {
            // 64-bit .NET / netstandard2.0 without 2 GB object cap: element count limit is MaxArrayLength.
            Assert.Equal(DVector<double>.MaxArrayLength, DVector<double>.MaxElementsFor(8, twoGbObjectLimit: false));
            Assert.Equal(DVector<int>.MaxArrayLength, DVector<int>.MaxElementsFor(4, twoGbObjectLimit: false));
            Assert.Equal(DVector<Vector3d>.MaxArrayLength, DVector<Vector3d>.MaxElementsFor(24, twoGbObjectLimit: false));
            Assert.Equal(DVector<byte>.MaxArrayLength, DVector<byte>.MaxElementsFor(1, twoGbObjectLimit: false));

            // 2 GB single-array limit (.NET Framework 4.8 default without gcAllowVeryLargeObjects, and 32-bit).
            int maxByte = DVector<byte>.MaxElementsFor(1, twoGbObjectLimit: true);
            int maxShort = DVector<short>.MaxElementsFor(2, twoGbObjectLimit: true);
            int maxInt = DVector<int>.MaxElementsFor(4, twoGbObjectLimit: true);
            int maxDouble = DVector<double>.MaxElementsFor(8, twoGbObjectLimit: true);
            int maxVec3d = DVector<Vector3d>.MaxElementsFor(24, twoGbObjectLimit: true);

            Assert.Equal(DVector<byte>.MaxArrayLength, maxByte);
            Assert.Equal((int)(DVector<short>.MaxTwoGbArrayPayloadBytes / 2), maxShort);
            Assert.Equal((int)(DVector<int>.MaxTwoGbArrayPayloadBytes / 4), maxInt);
            Assert.Equal((int)(DVector<double>.MaxTwoGbArrayPayloadBytes / 8), maxDouble);
            Assert.Equal((int)(DVector<Vector3d>.MaxTwoGbArrayPayloadBytes / 24), maxVec3d);

            // Payload bytes never exceed MaxTwoGbArrayPayloadBytes.
            Assert.True((long)maxDouble * 8 <= DVector<double>.MaxTwoGbArrayPayloadBytes);
            Assert.True((long)(maxDouble + 1) * 8 > DVector<double>.MaxTwoGbArrayPayloadBytes);
            Assert.True((long)maxVec3d * 24 <= DVector<Vector3d>.MaxTwoGbArrayPayloadBytes);
            Assert.True((long)(maxVec3d + 1) * 24 > DVector<Vector3d>.MaxTwoGbArrayPayloadBytes);

            // Exact capacity validation fails with clear diagnostic messages for both limits.
            Assert.Equal(maxDouble, DVector<double>.ValidateExactCapacity(maxDouble, 8, twoGbObjectLimit: true));
            var ex2gb = Assert.Throws<OutOfMemoryException>(() => DVector<double>.ValidateExactCapacity(maxDouble + 1, 8, twoGbObjectLimit: true));
            Assert.Contains("2 GB", ex2gb.Message);
            Assert.Contains("gcAllowVeryLargeObjects", ex2gb.Message);
            Assert.Contains("DVector<Double>", ex2gb.Message);

            Assert.Equal(DVector<double>.MaxArrayLength, DVector<double>.ValidateExactCapacity(DVector<double>.MaxArrayLength, 8, twoGbObjectLimit: false));
            var exMax = Assert.Throws<OutOfMemoryException>(() => DVector<double>.ValidateExactCapacity((long)DVector<double>.MaxArrayLength + 1, 8, twoGbObjectLimit: false));
            Assert.Contains("single-array limit", exMax.Message);

            // 1.5x growth near MaxArrayLength clamps to MaxArrayLength instead of overflowing int32.
            int clamped64 = DVector<int>.ComputeNextCapacity(1_800_000_000, 1_800_000_001L, 4, twoGbObjectLimit: false);
            Assert.Equal(DVector<int>.MaxArrayLength, clamped64);

            // 1.5x growth on .NET Framework 4.8 (clampGeometricAtTwoGb: true) does not overshoot 2 GB when minCapacity fits.
            int clampedNet48 = DVector<double>.ComputeNextCapacity(200_000_000, 200_000_001L, 8, twoGbObjectLimit: false, clampGeometricAtTwoGb: true);
            Assert.Equal(maxDouble, clampedNet48);

            // When minCapacity itself exceeds 2 GB with twoGbObjectLimit=false (gcAllowVeryLargeObjects on), it still grows to minCapacity.
            int above2gb = DVector<double>.ComputeNextCapacity(maxDouble, (long)maxDouble + 1, 8, twoGbObjectLimit: false, clampGeometricAtTwoGb: true);
            Assert.True(above2gb > maxDouble);
            Assert.True(above2gb <= DVector<double>.MaxArrayLength);

            // When twoGbObjectLimit=true, requesting above maxDouble throws a clear 2 GB error.
            var exGrow2gb = Assert.Throws<OutOfMemoryException>(() => DVector<double>.ComputeNextCapacity(maxDouble, (long)maxDouble + 1, 8, twoGbObjectLimit: true));
            Assert.Contains("gcAllowVeryLargeObjects", exGrow2gb.Message);

            // Managed element strides for primitives, structs, and reference types.
            Assert.Equal(1, DVector<bool>.ElementSizeBytes);
            Assert.Equal(2, DVector<char>.ElementSizeBytes);
            Assert.Equal(4, DVector<int>.ElementSizeBytes);
            Assert.Equal(8, DVector<double>.ElementSizeBytes);
            Assert.Equal(24, DVector<Vector3d>.ElementSizeBytes);
            Assert.Equal(IntPtr.Size, DVector<string>.ElementSizeBytes);
        }

        [Fact]
        public void LargeList_TwoMillionElements_PresizedAndTrimmed()
        {
            const int N = 2_000_000;
            var v = new DVector<int>();
            v.Reserve(N);
            Assert.Equal(N, v.Capacity);
            for (int i = 0; i < N; ++i)
                v.Add(i ^ 0x5A5A5A);
            Assert.Equal(N, v.Length);
            Assert.Equal(N, v.Capacity);
            Assert.Equal(0 ^ 0x5A5A5A, v[0]);
            Assert.Equal((N / 2) ^ 0x5A5A5A, v[N / 2]);
            Assert.Equal((N - 1) ^ 0x5A5A5A, v[N - 1]);

            var copy = new DVector<int>(v);
            Assert.Equal(N, copy.Length);
            Assert.Equal(N, copy.Capacity);
            Assert.Equal(v[N - 1], copy[N - 1]);

            v.resize(1234);
            Assert.Equal(1234, v.Length);
            Assert.Equal(1234, v.Capacity);
            Assert.Equal(1233 ^ 0x5A5A5A, v[1233]);
        }

        [Theory]
        [InlineData(30)]
        [InlineData(2048)]
        [InlineData(5000)]
        public void BlockIterator_ReturnsLiveStorage_WritesThroughBlockArriveInVector(int count)
        {
            var v = new DVector<int>();
            for (int i = 0; i < count; ++i)
                v.Add(i * 3);

            var blocks = v.BlockIterator().ToList();
            Assert.Single(blocks);
            var block = blocks[0];
            Assert.Equal(count, block.usedCount);
            Assert.True(block.usedCount <= v.BlockCount);

            // Writing through the yielded block mutates the vector directly.
            block.data[0] = -12345;
            block.data[count / 2] = 77777;
            block.data[count - 1] = -99999;

            Assert.Equal(-12345, v[0]);
            Assert.Equal(77777, v[count / 2]);
            Assert.Equal(-99999, v[count - 1]);

            // Mutations through the indexer are also visible in the block while no reallocation occurs.
            v[1] = 424242;
            Assert.Equal(424242, block.data[1]);
        }

        [Fact]
        public void BlockIterator_BlockTakenBeforeGrowth_DetachesCleanlyFromNewLiveStorage()
        {
            var v = new DVector<int>();
            for (int i = 0; i < 30; ++i)
                v.Add(i * 3);

            var oldBlock = v.BlockIterator().Single();
            Assert.Equal(30, oldBlock.usedCount);

            // Write before growth reaches v.
            oldBlock.data[0] = 111;
            Assert.Equal(111, v[0]);

            // Force reallocation past initial capacity (64 -> ... -> >5000).
            for (int i = 30; i < 6000; ++i)
                v.Add(i * 3);

            // Old block retains pre-growth data intact, and is no longer the live storage.
            Assert.Equal(111, oldBlock.data[0]);
            for (int i = 1; i < 30; ++i)
                Assert.Equal(i * 3, oldBlock.data[i]);

            v[0] = -999;
            Assert.Equal(111, oldBlock.data[0]);
            oldBlock.data[1] = -777;
            Assert.Equal(3, v[1]);

            // A fresh BlockIterator() call returns the new live storage.
            var newBlock = v.BlockIterator().Single();
            Assert.Equal(6000, newBlock.usedCount);
            Assert.Equal(6000, v.BlockCount);
            newBlock.data[5999] = -555;
            Assert.Equal(-555, v[5999]);
        }

        [Fact]
        public void BlockIterator_EmptyVector_YieldsOneEmptyBlockAndDefaultBlockCountIs2048()
        {
            var v = new DVector<short>();
            Assert.Equal(2048, v.BlockCount);
            var block = v.BlockIterator().Single();
            Assert.Equal(0, block.usedCount);
            Assert.NotNull(block.data);
        }

        [Fact]
        public void ReferenceTypeVector_MemoryUsageAndPopBack_WorkCleanly()
        {
            var v = new DVector<string>();
            Assert.Equal(0, v.MemoryUsageBytes);
            v.Add("alpha");
            v.Add("beta");
            Assert.Equal(v.Capacity * IntPtr.Size, v.MemoryUsageBytes);
            v.pop_back();
            Assert.Equal(1, v.Length);
            Assert.Equal("alpha", v[0]);
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2047)]
        [InlineData(2048)]
        [InlineData(2049)]
        [InlineData(5000)]
        public void SerializationRoundTrip_ChunkedLiveBlockStoreAndAdoptExact_PreserveData(int count)
        {
            var dv = new DVector<double>();
            var iv = new DVector<int>();
            var fv = new DVector<float>();
            var sv = new DVector<short>();
            for (int i = 0; i < count; ++i) {
                dv.Add(i * 0.25 - 10.5);
                iv.Add(i * 7 - 3);
                fv.Add(i * 0.5f);
                sv.Add((short)(i % 30000));
            }

            using var ms = new MemoryStream();
            using (var w = new BinaryWriter(ms, System.Text.Encoding.UTF8, leaveOpen: true)) {
                gSerialization.Store(dv, w);
                gSerialization.Store(iv, w);
                gSerialization.Store(fv, w);
                gSerialization.Store(sv, w);
            }

            ms.Position = 0;
            var dv2 = new DVector<double>();
            var iv2 = new DVector<int>();
            var fv2 = new DVector<float>();
            var sv2 = new DVector<short>();
            using (var r = new BinaryReader(ms, System.Text.Encoding.UTF8, leaveOpen: true)) {
                gSerialization.Restore(dv2, r);
                gSerialization.Restore(iv2, r);
                gSerialization.Restore(fv2, r);
                gSerialization.Restore(sv2, r);
            }

            Assert.Equal(count, dv2.Length);
            Assert.Equal(count, dv2.Capacity);
            Assert.Equal(count, iv2.Length);
            Assert.Equal(count, iv2.Capacity);
            Assert.Equal(count, fv2.Length);
            Assert.Equal(count, sv2.Length);
            for (int i = 0; i < count; ++i) {
                Assert.Equal(dv[i], dv2[i]);
                Assert.Equal(iv[i], iv2[i]);
                Assert.Equal(fv[i], fv2[i]);
                Assert.Equal(sv[i], sv2[i]);
            }
        }

        [Fact]
        public void RefCountVector_TrimAcrossLargeTail_MatchesExactMaxIndex()
        {
            var rcv = new RefCountVector();
            rcv.Reserve(5000);
            for (int i = 0; i < 5000; ++i)
                rcv.allocate();
            for (int i = 100; i < 200; ++i)
                rcv.decrement(i);
            for (int i = 2050; i < 5000; ++i)
                rcv.decrement(i);
            rcv.trim(3000);
            Assert.Equal(3000, rcv.max_index);
            Assert.Equal(1950, rcv.count);
            Assert.True(rcv.isValid(99));
            Assert.False(rcv.isValid(150));
            Assert.True(rcv.isValid(2049));
            Assert.False(rcv.isValid(2050));
            Assert.False(rcv.isValid(2999));
        }

        [Fact]
        public void MeshCopyCompactAndReaders_ProduceExactExpectedTopologyAndGeometry()
        {
            var gen = new Sphere3Generator_NormalizedCube { EdgeVertices = 16 };
            DMesh3 src = gen.Generate().MakeDMesh();
            DMesh3 copy = new DMesh3(src);

            // Create a genuinely non-compact manifold source so CompactCopy executes its non-compact path
            DMesh3 nonCompact = new DMesh3(src);
            int removed = 0;
            foreach (int tid in new List<int>(nonCompact.TriangleIndices())) {
                if (nonCompact.GetTriCentroid(tid).z > 0.5) {
                    nonCompact.RemoveTriangle(tid, bRemoveIsolatedVertices: true);
                    removed++;
                }
            }
            Assert.True(removed > 0);
            Assert.False(nonCompact.IsCompact);
            Assert.True(nonCompact.CheckValidity(eFailMode: FailMode.ReturnOnly));
            DMesh3 compact = new DMesh3(nonCompact, bCompact: true);

            Assert.True(copy.IsClosed());
            Assert.True(copy.CheckValidity(eFailMode: FailMode.ReturnOnly));
            Assert.Equal(src.VertexCount, copy.VertexCount);
            Assert.Equal(src.TriangleCount, copy.TriangleCount);
            Assert.Equal(src.VerticesBuffer.Length, copy.VerticesBuffer.Capacity);
            foreach (int vid in src.VertexIndices()) {
                Vector3d v = copy.GetVertex(vid);
                Assert.True(!double.IsNaN(v.x) && !double.IsInfinity(v.x)
                         && !double.IsNaN(v.y) && !double.IsInfinity(v.y)
                         && !double.IsNaN(v.z) && !double.IsInfinity(v.z));
                Assert.Equal(src.GetVertex(vid), v);
            }

            Assert.True(compact.IsCompact);
            Assert.True(compact.CheckValidity(eFailMode: FailMode.ReturnOnly));
            Assert.Equal(nonCompact.VertexCount, compact.VertexCount);
            Assert.Equal(nonCompact.TriangleCount, compact.TriangleCount);
            Assert.Equal(src.TriangleCount - removed, compact.TriangleCount);
            Assert.Equal(compact.TrianglesBuffer.Length, compact.TrianglesBuffer.Capacity);
            Assert.Equal(nonCompact.CachedBounds.Min.x, compact.CachedBounds.Min.x, 12);
            Assert.Equal(nonCompact.CachedBounds.Max.z, compact.CachedBounds.Max.z, 12);

            // Binary STL round-trip through pre-sized STLReader
            using var ms = new MemoryStream();
            var writer = new STLWriter();
            var meshes = new List<WriteMesh> { new WriteMesh(src) };
            using (var bw = new BinaryWriter(ms, System.Text.Encoding.UTF8, leaveOpen: true)) {
                var writeRes = writer.Write(bw, meshes, WriteOptions.Defaults);
                Assert.Equal(IOCode.Ok, writeRes.code);
            }
            ms.Position = 0;

            var builder = new DMesh3Builder();
            var reader = new STLReader();
            using var br = new BinaryReader(ms, System.Text.Encoding.UTF8, leaveOpen: true);
            var readRes = reader.Read(br, ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, readRes.code);
            Assert.Single(builder.Meshes);
            DMesh3 readMesh = builder.Meshes[0];
            Assert.True(readMesh.IsClosed());
            Assert.True(readMesh.CheckValidity(eFailMode: FailMode.ReturnOnly));
            Assert.Equal(src.TriangleCount, readMesh.TriangleCount);
            Assert.Equal(src.VertexCount, readMesh.VertexCount);
            Assert.Equal(src.CachedBounds.Volume, readMesh.CachedBounds.Volume, 3);
        }

        [Fact]
        public void SelfCopy_WhenOversized_PreservesAllElements()
        {
            var v = new DVector<int>();
            v.Reserve(5000);
            for (int i = 0; i < 100; ++i)
                v.Add(i + 1);

            v.copy(v);

            Assert.Equal(100, v.Length);
            for (int i = 0; i < 100; ++i)
                Assert.Equal(i + 1, v[i]);
        }

        [Fact]
        public void PopBack_ClearsSlot_SoSubsequentResizeOrInsertAtHasNoStaleValue()
        {
            var v = new DVector<int>();
            v.Add(10);
            v.Add(20);
            v.pop_back();
            v.insertAt(99, 3);
            Assert.Equal(10, v[0]);
            Assert.Equal(0, v[1]);
            Assert.Equal(0, v[2]);
            Assert.Equal(99, v[3]);

            var v2 = new DVector<double>();
            v2.Add(1.5);
            v2.Add(2.5);
            v2.pop_back();
            v2.resize(5);
            Assert.Equal(1.5, v2[0]);
            Assert.Equal(0.0, v2[1]);
            Assert.Equal(0.0, v2[4]);
        }

        [Fact]
        public void MeshEditor_RepeatedAppendMesh_StaysLinearInAllocations()
        {
            DMesh3 box = new TrivialBox3Generator().Generate().MakeDMesh();
            DMesh3 target = new DMesh3();
            var editor = new MeshEditor(target);

            const int count = 1500;
#if NET5_0_OR_GREATER
            long before = GC.GetAllocatedBytesForCurrentThread();
#endif
            for (int i = 0; i < count; ++i)
                editor.AppendMesh(box);
#if NET5_0_OR_GREATER
            long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
            // Quadratic exact-reserve reallocation for 1500 boxes allocates > 1 GB; linear 1.5x growth stays < 64 MB.
            Assert.True(allocated < 64L * 1024L * 1024L, $"Expected linear allocation (< 64 MB), got {allocated:N0} bytes");
#endif

            Assert.Equal(box.VertexCount * count, target.VertexCount);
            Assert.Equal(box.TriangleCount * count, target.TriangleCount);
            Assert.True(target.CheckValidity(eFailMode: FailMode.ReturnOnly));
        }

        enum SampleByteEnum : byte { A = 1, B = 2 }
        enum SampleLongEnum : long { X = 1, Y = 2 }

        [System.Runtime.InteropServices.StructLayout(System.Runtime.InteropServices.LayoutKind.Sequential)]
        struct SeqStructWithBool
        {
            public double X;
            public bool Flag;
        }

        struct AutoMixedStruct
        {
            public byte A;
            public double B;
            public byte C;
        }

        struct EmptyTestStruct { }

        [Fact]
        public void ComputeManagedSize_MatchesClrUnsafeSizeOf_AcrossEnumsAndStructs()
        {
            // Fixed expected sizes from Unsafe.SizeOf<T>() on .NET 10 (64-bit).
            Assert.Equal(1, DVector<bool>.ElementSizeBytes);
            Assert.Equal(1, DVector<byte>.ElementSizeBytes);
            Assert.Equal(2, DVector<char>.ElementSizeBytes);
            Assert.Equal(4, DVector<int>.ElementSizeBytes);
            Assert.Equal(8, DVector<double>.ElementSizeBytes);
            Assert.Equal(16, DVector<decimal>.ElementSizeBytes);
            Assert.Equal(8, DVector<string>.ElementSizeBytes);
            Assert.Equal(1, DVector<SampleByteEnum>.ElementSizeBytes);
            Assert.Equal(8, DVector<SampleLongEnum>.ElementSizeBytes);
            Assert.Equal(24, DVector<Vector3d>.ElementSizeBytes);
            Assert.Equal(12, DVector<Vector3f>.ElementSizeBytes);
            Assert.Equal(12, DVector<Index3i>.ElementSizeBytes);
            Assert.Equal(8, DVector<DateTime>.ElementSizeBytes);
            Assert.Equal(48, DVector<(Vector3d, Vector3d)>.ElementSizeBytes);
            Assert.Equal(32, DVector<Vector3d?>.ElementSizeBytes);
            Assert.Equal(16, DVector<KeyValuePair<double, double>>.ElementSizeBytes);
            Assert.Equal(16, DVector<SeqStructWithBool>.ElementSizeBytes);
            Assert.Equal(24, DVector<AutoMixedStruct>.ElementSizeBytes);
            Assert.Equal(1, DVector<EmptyTestStruct>.ElementSizeBytes);

#if !NET5_0_OR_GREATER
            Assert.Equal(1, DVector<bool>.ComputeManagedSize(typeof(bool)));
            Assert.Equal(1, DVector<byte>.ComputeManagedSize(typeof(byte)));
            Assert.Equal(2, DVector<char>.ComputeManagedSize(typeof(char)));
            Assert.Equal(4, DVector<int>.ComputeManagedSize(typeof(int)));
            Assert.Equal(8, DVector<double>.ComputeManagedSize(typeof(double)));
            Assert.Equal(16, DVector<decimal>.ComputeManagedSize(typeof(decimal)));
            Assert.Equal(8, DVector<string>.ComputeManagedSize(typeof(string)));
            Assert.Equal(1, DVector<SampleByteEnum>.ComputeManagedSize(typeof(SampleByteEnum)));
            Assert.Equal(8, DVector<SampleLongEnum>.ComputeManagedSize(typeof(SampleLongEnum)));
            Assert.Equal(24, DVector<Vector3d>.ComputeManagedSize(typeof(Vector3d)));
            Assert.Equal(12, DVector<Vector3f>.ComputeManagedSize(typeof(Vector3f)));
            Assert.Equal(12, DVector<Index3i>.ComputeManagedSize(typeof(Index3i)));
            Assert.Equal(8, DVector<DateTime>.ComputeManagedSize(typeof(DateTime)));
            Assert.Equal(48, DVector<(Vector3d, Vector3d)>.ComputeManagedSize(typeof((Vector3d, Vector3d))));
            Assert.Equal(32, DVector<Vector3d?>.ComputeManagedSize(typeof(Vector3d?)));
            Assert.Equal(16, DVector<KeyValuePair<double, double>>.ComputeManagedSize(typeof(KeyValuePair<double, double>)));
            Assert.Equal(16, DVector<SeqStructWithBool>.ComputeManagedSize(typeof(SeqStructWithBool)));
            Assert.Equal(24, DVector<AutoMixedStruct>.ComputeManagedSize(typeof(AutoMixedStruct)));
            Assert.Equal(1, DVector<EmptyTestStruct>.ComputeManagedSize(typeof(EmptyTestStruct)));
#else
            Assert.Equal(1, System.Runtime.CompilerServices.Unsafe.SizeOf<bool>());
            Assert.Equal(1, System.Runtime.CompilerServices.Unsafe.SizeOf<byte>());
            Assert.Equal(2, System.Runtime.CompilerServices.Unsafe.SizeOf<char>());
            Assert.Equal(4, System.Runtime.CompilerServices.Unsafe.SizeOf<int>());
            Assert.Equal(8, System.Runtime.CompilerServices.Unsafe.SizeOf<double>());
            Assert.Equal(16, System.Runtime.CompilerServices.Unsafe.SizeOf<decimal>());
            Assert.Equal(8, System.Runtime.CompilerServices.Unsafe.SizeOf<string>());
            Assert.Equal(1, System.Runtime.CompilerServices.Unsafe.SizeOf<SampleByteEnum>());
            Assert.Equal(8, System.Runtime.CompilerServices.Unsafe.SizeOf<SampleLongEnum>());
            Assert.Equal(24, System.Runtime.CompilerServices.Unsafe.SizeOf<Vector3d>());
            Assert.Equal(12, System.Runtime.CompilerServices.Unsafe.SizeOf<Vector3f>());
            Assert.Equal(12, System.Runtime.CompilerServices.Unsafe.SizeOf<Index3i>());
            Assert.Equal(8, System.Runtime.CompilerServices.Unsafe.SizeOf<DateTime>());
            Assert.Equal(48, System.Runtime.CompilerServices.Unsafe.SizeOf<(Vector3d, Vector3d)>());
            Assert.Equal(32, System.Runtime.CompilerServices.Unsafe.SizeOf<Vector3d?>());
            Assert.Equal(16, System.Runtime.CompilerServices.Unsafe.SizeOf<KeyValuePair<double, double>>());
            Assert.Equal(16, System.Runtime.CompilerServices.Unsafe.SizeOf<SeqStructWithBool>());
            Assert.Equal(24, System.Runtime.CompilerServices.Unsafe.SizeOf<AutoMixedStruct>());
            Assert.Equal(1, System.Runtime.CompilerServices.Unsafe.SizeOf<EmptyTestStruct>());
#endif
        }

        [Fact]
        public void DVectorArray3_ReserveOverflow_ThrowsOutOfMemoryInsteadOfWrapping()
        {
            var arr = new DVectorArray3f();
            Assert.Throws<OutOfMemoryException>(() => arr.Reserve(int.MaxValue));
            Assert.Throws<OutOfMemoryException>(() => arr.Reserve((DVector<float>.MaxArrayLength / 3) + 1));
        }

        sealed class NonSeekableMemoryStream : Stream
        {
            readonly MemoryStream inner;
            public NonSeekableMemoryStream(byte[] data) { inner = new MemoryStream(data); }
            public override bool CanRead => true;
            public override bool CanSeek => false;
            public override bool CanWrite => false;
            public override long Length => throw new NotSupportedException();
            public override long Position { get => throw new NotSupportedException(); set => throw new NotSupportedException(); }
            public override void Flush() { }
            public override int Read(byte[] buffer, int offset, int count) => inner.Read(buffer, offset, count);
            public override long Seek(long offset, SeekOrigin origin) => throw new NotSupportedException();
            public override void SetLength(long value) => throw new NotSupportedException();
            public override void Write(byte[] buffer, int offset, int count) => throw new NotSupportedException();
            protected override void Dispose(bool disposing) { if (disposing) inner.Dispose(); base.Dispose(disposing); }
        }

        [Fact]
        public void HostileSTLHeaders_DoNotOverAllocate()
        {
            // 1. Non-seekable 84-byte binary STL claiming int.MaxValue triangles
            byte[] binHeader = new byte[84];
            BitConverter.GetBytes(int.MaxValue).CopyTo(binHeader, 80);
#if NET5_0_OR_GREATER
            long beforeBin = GC.GetAllocatedBytesForCurrentThread();
#endif
            using (var ns = new NonSeekableMemoryStream(binHeader))
            using (var br = new BinaryReader(ns)) {
                var reader = new STLReader();
                var res = reader.Read(br, ReadOptions.Defaults, new DMesh3Builder());
                Assert.NotEqual(IOCode.Ok, res.code);
            }
#if NET5_0_OR_GREATER
            long binAlloc = GC.GetAllocatedBytesForCurrentThread() - beforeBin;
            Assert.True(binAlloc < 2L * 1024L * 1024L, $"Non-seekable hostile binary STL allocated {binAlloc:N0} bytes");
#endif

            // 2. Seekable ASCII STL with "solid x\nvertex bad\n" + 24 MB trailing padding (fails on line 2;
            //    upfront reserve on "solid" would allocate ~10.8 MB before reading line 2, deferred reserve allocates 0)
            byte[] asciiPayload = new byte[24 * 1024 * 1024];
            byte[] prefix = System.Text.Encoding.ASCII.GetBytes("solid x\nvertex bad\n");
            Array.Copy(prefix, asciiPayload, prefix.Length);

#if NET5_0_OR_GREATER
            long beforeAscii = GC.GetAllocatedBytesForCurrentThread();
#endif
            using (var ms = new MemoryStream(asciiPayload))
            using (var sr = new StreamReader(ms)) {
                var reader = new STLReader();
                var res = reader.Read(sr, ReadOptions.Defaults, new DMesh3Builder());
                Assert.NotEqual(IOCode.Ok, res.code);
            }
#if NET5_0_OR_GREATER
            long asciiAlloc = GC.GetAllocatedBytesForCurrentThread() - beforeAscii;
            Assert.True(asciiAlloc < 2L * 1024L * 1024L, $"Hostile ASCII STL allocated {asciiAlloc:N0} bytes");
#endif

            // 3. Seekable 84-byte binary STL claiming 10 million triangles (without CanSeek cap, would allocate ~380 MB)
            byte[] seekBinHeader = new byte[84];
            BitConverter.GetBytes(10_000_000).CopyTo(seekBinHeader, 80);
#if NET5_0_OR_GREATER
            long beforeSeekBin = GC.GetAllocatedBytesForCurrentThread();
#endif
            using (var ms = new MemoryStream(seekBinHeader))
            using (var br = new BinaryReader(ms)) {
                var reader = new STLReader();
                var res = reader.Read(br, ReadOptions.Defaults, new DMesh3Builder());
                Assert.NotEqual(IOCode.Ok, res.code);
            }
#if NET5_0_OR_GREATER
            long seekBinAlloc = GC.GetAllocatedBytesForCurrentThread() - beforeSeekBin;
            Assert.True(seekBinAlloc < 2L * 1024L * 1024L, $"Seekable hostile binary STL allocated {seekBinAlloc:N0} bytes");
#endif
        }

        [Fact]
        public void PointCloudReserveCapacity_DoesNotAllocateEdgeBlockStore()
        {
            var mesh = new DMesh3();
            mesh.ReserveCapacity(10000, 0, 0);
            Assert.Equal(30000, mesh.VerticesBuffer.Capacity);
            Assert.Equal(0, mesh.EdgesBuffer.Capacity);
            Assert.Equal(0, mesh.VertexEdges.BlockStoreCapacity);
        }

        [Fact]
        public void StepByStepResize_StaysLinearInAllocations_ForDVectorDVectorArray3AndSmallListSet()
        {
            const int steps = 50_000;
            var dv = new DVector<double>();
            var da = new DVectorArray3d();
            var sl = new SmallListSet();

#if NET5_0_OR_GREATER
            long b1 = GC.GetAllocatedBytesForCurrentThread();
#endif
            for (int n = 1; n <= steps; ++n)
                dv.resize(n);
#if NET5_0_OR_GREATER
            long dvAlloc = GC.GetAllocatedBytesForCurrentThread() - b1;
            // Exact reallocation on every step allocates ~10 GB; 1.5x geometric growth allocates ~1.2 MB.
            Assert.True(dvAlloc < 16L * 1024L * 1024L, $"DVector<double>.resize step-by-step allocated {dvAlloc:N0} bytes");
#endif
            Assert.Equal(steps, dv.Length);

#if NET5_0_OR_GREATER
            long b2 = GC.GetAllocatedBytesForCurrentThread();
#endif
            for (int n = 1; n <= steps; ++n)
                da.Resize(n);
#if NET5_0_OR_GREATER
            long daAlloc = GC.GetAllocatedBytesForCurrentThread() - b2;
            // Exact reallocation on every step allocates ~30 GB; 1.5x geometric growth allocates ~3.6 MB.
            Assert.True(daAlloc < 32L * 1024L * 1024L, $"DVectorArray3d.Resize step-by-step allocated {daAlloc:N0} bytes");
#endif
            Assert.Equal(steps, da.Count);

#if NET5_0_OR_GREATER
            long b3 = GC.GetAllocatedBytesForCurrentThread();
#endif
            for (int n = 1; n <= steps; ++n)
                sl.Resize(n);
#if NET5_0_OR_GREATER
            long slAlloc = GC.GetAllocatedBytesForCurrentThread() - b3;
            // Exact reallocation on every step allocates ~5 GB; 1.5x geometric growth allocates ~0.6 MB.
            Assert.True(slAlloc < 16L * 1024L * 1024L, $"SmallListSet.Resize step-by-step allocated {slAlloc:N0} bytes");
#endif
            Assert.Equal(steps, sl.Size);
        }

        [Fact]
        public void ResizeDown_ClearsTail_SoGrowingBackReturnsZeros()
        {
            var v = new DVector<int>();
            for (int i = 0; i < 100; ++i)
                v.Add(i + 1);
            v.resize(50);
            v.resize(100);
            Assert.Equal(50, v[49]);
            Assert.Equal(0, v[50]);
            Assert.Equal(0, v[60]);
            Assert.Equal(0, v[99]);
        }

        [Fact]
        public void CopyShorterVector_ClearsTail_SoGrowingBackReturnsZeros()
        {
            var dst = new DVector<int>();
            for (int i = 0; i < 100; ++i)
                dst.Add(i + 1);
            var src = new DVector<int>();
            for (int i = 0; i < 50; ++i)
                src.Add(1000 + i);
            dst.copy(src);
            dst.resize(100);
            Assert.Equal(1049, dst[49]);
            Assert.Equal(0, dst[50]);
            Assert.Equal(0, dst[60]);
            Assert.Equal(0, dst[99]);
        }

        [Fact]
        public void MeshGenerator_RepeatedMakeMesh_StaysLinearInAllocations()
        {
            var boxGen = new TrivialBox3Generator();
            boxGen.Generate();
            var target = new DMesh3();

            const int count = 1500;
#if NET5_0_OR_GREATER
            long before = GC.GetAllocatedBytesForCurrentThread();
#endif
            for (int i = 0; i < count; ++i)
                boxGen.MakeMesh(target);
#if NET5_0_OR_GREATER
            long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
            // Exact ReserveCapacity on every MakeMesh call would reallocate quadratically; non-empty geometric growth stays well below 64 MB.
            Assert.True(allocated < 64L * 1024L * 1024L, $"Expected linear allocation (< 64 MB), got {allocated:N0} bytes");
#endif
            Assert.Equal(boxGen.vertices.Count * count, target.VertexCount);
        }

        [Fact]
        public void ComputeNextCapacity_NegativeMinCapacity_ThrowsArgumentOutOfRange()
        {
            Assert.Throws<ArgumentOutOfRangeException>(() => DVector<int>.ComputeNextCapacity(0, -1, 4, twoGbObjectLimit: false));
            Assert.Throws<ArgumentOutOfRangeException>(() => DVector<int>.ComputeNextCapacity(0, -1, 4, twoGbObjectLimit: true));
            string byteMsg = DVector<double>.FormatByteLimitExceededMessage("Double", 3_000_000_000L, twoGbObjectLimit: true);
            Assert.Contains("GetBytes()", byteMsg);
            Assert.Contains("gcAllowVeryLargeObjects", byteMsg);
        }

        class TestPQNode : DynamicPriorityQueueNode
        {
            public int Id;
        }

        [Fact]
        public void DynamicPriorityQueue_ContainsAndDebugEnqueue_OnEmptyAndClearedQueue_DoNotThrow()
        {
            var pq = new DynamicPriorityQueue<TestPQNode> { EnableDebugChecks = true };
            var a = new TestPQNode { Id = 1 };
            var b = new TestPQNode { Id = 2 };

            Assert.False(pq.Contains(a));
            Assert.Null(pq.First);
            pq.Enqueue(a, 1.0f);
            Assert.True(pq.Contains(a));
            Assert.False(pq.Contains(b));
            Assert.Equal(a, pq.First);

            pq.Clear(bFreeMemory: true);
            Assert.False(pq.Contains(a));
            Assert.False(pq.Contains(b));
            Assert.Null(pq.First);
            pq.Enqueue(b, 2.0f);
            Assert.True(pq.Contains(b));
            Assert.Equal(b, pq.First);
            Assert.Equal(b, pq.Dequeue());
            Assert.False(pq.Contains(b));
            Assert.Null(pq.First);

            pq.Enqueue(a, 3.0f);
            pq.Clear(bFreeMemory: false);
            Assert.False(pq.Contains(a));
            Assert.Null(pq.First);
        }

        [Fact]
        public void GetBytes_UsesTheManagedSizeOfPrimitives()
        {
            Assert.Equal(new byte[] { 1, 0, 1 }, new DVector<bool>(new[] { true, false, true }).GetBytes());
            var chars = new[] { 'A', 'B', 'C' };
            byte[] bytes = new DVector<char>(chars).GetBytes();
            Assert.Equal(6, bytes.Length);
            var back = new char[3];
            Buffer.BlockCopy(bytes, 0, back, 0, bytes.Length);
            Assert.Equal(chars, back);
            Assert.Equal(16, new DVector<double>(new[] { 1.0, 2.0 }).GetBytes().Length);
        }
    }
}
