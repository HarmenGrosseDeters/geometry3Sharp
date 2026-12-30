using System;
using System.Collections.Generic;
using System.Security.Cryptography;
using System.Threading;
using Xunit;
using g3;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for gParallel.ForRangeCapped (both overloads) and bit-identity of ExactMeshArrangement /
    /// ExactMeshBoolean with the 128-triangle guided chunk cap (#4570).
    /// </summary>
    [Collection("GParallelCallerFirst")]
    public class ExactArrangementCap128Tests
    {
        sealed class LocalSlot
        {
            public int InUse;
            public int Seen;
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(127)]
        [InlineData(128)]
        [InlineData(129)]
        [InlineData(4000)]
        public void ForRangeCapped_Action_VisitsEveryIndexOnce(int count)
        {
            var hits = new int[count];
            gParallel.ForRangeCapped(count, i => Interlocked.Increment(ref hits[i]), 128);
            for (int i = 0; i < count; ++i)
                Assert.Equal(1, hits[i]);
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(127)]
        [InlineData(128)]
        [InlineData(129)]
        [InlineData(4000)]
        public void ForRangeCapped_TLocal_VisitsEveryIndexOnceAndIsolatesLocals(int count)
        {
            var hits = new int[count];
            var locals = new List<LocalSlot>();
            gParallel.ForRangeCapped(
                count,
                () => {
                    var slot = new LocalSlot();
                    lock (locals) locals.Add(slot);
                    return slot;
                },
                (i, slot) => {
                    Assert.Equal(0, Interlocked.Exchange(ref slot.InUse, 1));
                    Interlocked.Increment(ref hits[i]);
                    slot.Seen++;
                    Assert.Equal(1, Interlocked.Exchange(ref slot.InUse, 0));
                },
                128);

            for (int i = 0; i < count; ++i)
                Assert.Equal(1, hits[i]);

            int totalSeen = 0;
            foreach (var slot in locals)
                totalSeen += slot.Seen;
            Assert.Equal(count, totalSeen);
            if (count == 0)
                Assert.Empty(locals);
        }

        [Fact]
        public void ForRangeCapped_Action_EnforcesMaxChunk128()
        {
            if (Environment.ProcessorCount < 2)
                return;
            // With n=4096 and <=4 participants, uncapped guided chunk 0 is >=512 items and contains index 128.
            // With maxChunk=128, chunk 0 is [0,128) so a helper immediately runs index 128.
            using var saw128 = new CountdownEvent(1);
            bool released = false;
            int prevMax = gParallel.MaxThreadsOnThisThread;
            try {
                gParallel.MaxThreadsOnThisThread = Math.Min(4, Environment.ProcessorCount);
                gParallel.ForRangeCapped(4096, i => {
                    if (i == 0)
                        released = saw128.Wait(TimeSpan.FromSeconds(2));
                    else if (i == 128)
                        saw128.Signal();
                }, 128);
            } finally {
                gParallel.MaxThreadsOnThisThread = prevMax;
            }
            Assert.True(released, "index 128 waited behind index 0: MaxChunk=128 was not enforced");
        }

        [Fact]
        public void ForRangeCapped_TLocal_EnforcesMaxChunk128()
        {
            if (Environment.ProcessorCount < 2)
                return;
            using var saw128 = new CountdownEvent(1);
            bool released = false;
            int prevMax = gParallel.MaxThreadsOnThisThread;
            try {
                gParallel.MaxThreadsOnThisThread = Math.Min(4, Environment.ProcessorCount);
                gParallel.ForRangeCapped(
                    4096,
                    () => 0,
                    (i, unused) => {
                        if (i == 0)
                            released = saw128.Wait(TimeSpan.FromSeconds(2));
                        else if (i == 128)
                            saw128.Signal();
                    },
                    128);
            } finally {
                gParallel.MaxThreadsOnThisThread = prevMax;
            }
            Assert.True(released, "index 128 waited behind index 0: TLocal MaxChunk=128 was not enforced");
        }

        [Fact]
        public void ForRangeCapped_SerialAndReverseOrder_MatchExpectedOrder()
        {
            var orderAction = new List<int>();
            var orderLocal = new List<int>();
            try {
                gParallel.SerialOnThisThread = true;
                gParallel.SerialOrderOnThisThread = -1;
                gParallel.ForRangeCapped(200, i => orderAction.Add(i), 128);
                gParallel.ForRangeCapped(200, () => orderLocal, (i, list) => list.Add(i), 128);
            } finally {
                gParallel.SerialOnThisThread = false;
                gParallel.SerialOrderOnThisThread = 0;
            }
            Assert.Equal(200, orderAction.Count);
            Assert.Equal(200, orderLocal.Count);
            for (int k = 0; k < 200; ++k) {
                Assert.Equal(199 - k, orderAction[k]);
                Assert.Equal(199 - k, orderLocal[k]);
            }
        }

        [Fact]
        public void ForRangeCapped_SingleException_IsUnwrapped()
        {
            var exAction = Assert.Throws<InvalidOperationException>(() =>
                gParallel.ForRangeCapped(300, i => {
                    if (i == 5)
                        throw new InvalidOperationException("boom-action");
                }, 128));
            Assert.Equal("boom-action", exAction.Message);

            var exLocal = Assert.Throws<InvalidOperationException>(() =>
                gParallel.ForRangeCapped(300, () => 0, (i, unused) => {
                    if (i == 5)
                        throw new InvalidOperationException("boom-local");
                }, 128));
            Assert.Equal("boom-local", exLocal.Message);
        }

        [Fact]
        public void ExactMeshBoolean_BitIdenticalAcrossThreadCountsAndSerialOrders()
        {
            var a = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 14 }.Generate().MakeDMesh();
            var b = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 14 }.Generate().MakeDMesh();
            foreach (int vid in b.VertexIndices())
                b.SetVertex(vid, b.GetVertex(vid) + new Vector3d(0.45, 0.30, 0.20));

            string baseline = RunBooleanHash(a, b, 1, false, 0, out int baseTris);
            Assert.True(baseTris > 0);

            foreach (int threads in new[] { 2, 4 }) {
                string h = RunBooleanHash(a, b, threads, false, 0, out int tris);
                Assert.Equal(baseTris, tris);
                Assert.Equal(baseline, h);
            }

            foreach (int order in new[] { -1, 17 }) {
                string h = RunBooleanHash(a, b, 1, true, order, out int tris);
                Assert.Equal(baseTris, tris);
                Assert.Equal(baseline, h);
            }
        }

        static string RunBooleanHash(DMesh3 a, DMesh3 b, int maxThreads, bool serial, int serialOrder, out int triCount)
        {
            int prevMax = gParallel.MaxThreadsOnThisThread;
            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                gParallel.MaxThreadsOnThisThread = maxThreads;
                gParallel.SerialOnThisThread = serial;
                gParallel.SerialOrderOnThisThread = serialOrder;
                var eb = new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), ExactMeshBoolean.Operations.Union);
                Assert.True(eb.Compute(), $"ExactMeshBoolean failed: {eb.Status} {eb.Error}");
                Assert.NotNull(eb.Result);
                triCount = eb.Result.TriangleCount;
                return MeshBitHash(eb.Result);
            } finally {
                gParallel.MaxThreadsOnThisThread = prevMax;
                gParallel.SerialOnThisThread = prevSerial;
                gParallel.SerialOrderOnThisThread = prevOrder;
            }
        }

        static string MeshBitHash(DMesh3 m)
        {
            using var sha = SHA256.Create();
            var vbuf = new byte[24];
            foreach (int vid in m.VertexIndices()) {
                Vector3d v = m.GetVertex(vid);
                Buffer.BlockCopy(BitConverter.GetBytes(v.x), 0, vbuf, 0, 8);
                Buffer.BlockCopy(BitConverter.GetBytes(v.y), 0, vbuf, 8, 8);
                Buffer.BlockCopy(BitConverter.GetBytes(v.z), 0, vbuf, 16, 8);
                sha.TransformBlock(vbuf, 0, 24, null, 0);
            }
            var tbuf = new byte[12];
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                Buffer.BlockCopy(BitConverter.GetBytes(t.a), 0, tbuf, 0, 4);
                Buffer.BlockCopy(BitConverter.GetBytes(t.b), 0, tbuf, 4, 4);
                Buffer.BlockCopy(BitConverter.GetBytes(t.c), 0, tbuf, 8, 4);
                sha.TransformBlock(tbuf, 0, 12, null, 0);
            }
            sha.TransformFinalBlock(Array.Empty<byte>(), 0, 0);
            return Convert.ToHexString(sha.Hash);
        }
    }
}
