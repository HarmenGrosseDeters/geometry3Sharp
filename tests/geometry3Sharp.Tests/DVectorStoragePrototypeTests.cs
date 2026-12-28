using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using Xunit;
using g3;

namespace geometry3Sharp.Tests
{
    public class DVectorStoragePrototypeTests
    {
        [Fact]
        public void LargeListGuards_ExceedingMaxArrayLength_ThrowCleanly()
        {
            var v = new DVector<int>();
            Assert.Throws<OutOfMemoryException>(() => v.Reserve(DVector<int>.MaxArrayLength + 1));
            Assert.Throws<OutOfMemoryException>(() => v.resize(DVector<int>.MaxArrayLength + 1));
            Assert.Throws<ArgumentOutOfRangeException>(() => v.resize(-1));
            Assert.Throws<OutOfMemoryException>(() => new DVector<int>(DVector<int>.MaxArrayLength + 1));
            Assert.Throws<OutOfMemoryException>(() => v.insertAt(7, DVector<int>.MaxArrayLength));
            Assert.Throws<OverflowException>(() => v.insertAt(7, int.MaxValue));

            v.Add(42);
            Assert.Throws<OverflowException>(() => v.Add(1, int.MaxValue));
            Assert.Throws<OverflowException>(() => v.Add(new[] { 1, 2 }, int.MaxValue));
            Assert.Equal(1, v.Length);
            Assert.Equal(42, v[0]);
        }

        [Fact]
        public void LargeList_TenMillionElements_RoundTripsAndTrims()
        {
            const int N = 10_000_000;
            var v = new DVector<int>();
            v.Reserve(N);
            Assert.Equal(N, v.Capacity);
            for (int i = 0; i < N; ++i)
                v.Add(i ^ 0x5A5A5A);
            Assert.Equal(N, v.Length);
            Assert.Equal(N, v.Capacity); // exact pre-size: zero geometric overshoot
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

        [Fact]
        public void BlockIterator_HeldBlockStaysIntactWhenVectorGrows_AndIsSnapshotNotLiveAlias()
        {
            var v = new DVector<int>();
            for (int i = 0; i < 30; ++i)
                v.Add(i * 3);

            var held = new List<DVector<int>.DBlock>();
            foreach (var block in v.BlockIterator()) {
                Assert.True(block.usedCount <= v.BlockCount);
                held.Add(block);
            }
            Assert.Single(held);
            Assert.Equal(30, held[0].usedCount);

            // Grow past multiple 1.5x reallocations and well past BlockCount (2048).
            for (int i = 30; i < 6000; ++i)
                v.Add(i * 3);

            // Held block still contains original snapshot values intact.
            for (int i = 0; i < 30; ++i)
                Assert.Equal(i * 3, held[0].data[i]);

            // Documented behavioral difference vs upstream 1.0.324:
            // DBlock.data is an independent chunk snapshot, not a live alias into internal storage.
            v[0] = -999;
            Assert.Equal(0, held[0].data[0]);
            held[0].data[1] = -777;
            Assert.Equal(3, v[1]);
        }

        [Fact]
        public void BlockIterator_GrowDuringIteration_RemainsValidAndBoundedByBlockCount()
        {
            var v = new DVector<int>();
            for (int i = 0; i < 3000; ++i)
                v.Add(i);

            int seen = 0;
            bool grew = false;
            foreach (var b in v.BlockIterator()) {
                Assert.InRange(b.usedCount, 1, v.BlockCount);
                Assert.True(b.data.Length <= v.BlockCount);
                for (int k = 0; k < b.usedCount; ++k)
                    Assert.Equal(seen + k, b.data[k]);
                seen += b.usedCount;
                if (!grew) {
                    // Trigger reallocation while enumerating BlockIterator
                    for (int j = 3000; j < 7000; ++j)
                        v.Add(j);
                    grew = true;
                }
            }
            Assert.Equal(7000, seen);
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2047)]
        [InlineData(2048)]
        [InlineData(2049)]
        [InlineData(5000)]
        public void SerializationRoundTrip_BlockIteratorAndAdoptExact_PreserveData(int count)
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
        public void MeshCopyCompactAndReaders_ProduceExactExpectedTopology()
        {
            var gen = new Sphere3Generator_NormalizedCube { EdgeVertices = 16 };
            DMesh3 src = gen.Generate().MakeDMesh();
            DMesh3 copy = new DMesh3(src);
            DMesh3 compact = new DMesh3(src, bCompact: true);

            Assert.Equal(src.VertexCount, copy.VertexCount);
            Assert.Equal(src.TriangleCount, copy.TriangleCount);
            Assert.Equal(src.VerticesBuffer.Length, copy.VerticesBuffer.Capacity);
            Assert.Equal(src.TrianglesBuffer.Length, compact.TrianglesBuffer.Capacity);

            // Binary STL round-trip through pre-sized STLReader
            using var ms = new MemoryStream();
            var writer = new STLWriter();
            var meshes = new List<WriteMesh> { new WriteMesh(src) };
            var writeRes = writer.Write(new BinaryWriter(ms, System.Text.Encoding.UTF8, leaveOpen: true), meshes, WriteOptions.Defaults);
            Assert.Equal(IOCode.Ok, writeRes.code);
            ms.Position = 0;

            var builder = new DMesh3Builder();
            var reader = new STLReader();
            using var br = new BinaryReader(ms, System.Text.Encoding.UTF8, leaveOpen: true);
            var readRes = reader.Read(br, ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, readRes.code);
            Assert.Single(builder.Meshes);
            Assert.Equal(src.TriangleCount, builder.Meshes[0].TriangleCount);
            Assert.Equal(src.VertexCount, builder.Meshes[0].VertexCount);
        }
    }
}
