using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Unit and memory tests for #4570 Cure 1:
    /// releasing ExactMeshArrangement.keyIndex after merge.crossings,
    /// releasing triTouch.{Segments, Points, Partners, Aliases} after triangulation for closed meshes (keeping Coplanar),
    /// and in-place parallel ExactMeshEdgeGroups.SortByKeyParallel for non-decreasing items.
    /// </summary>
    [Collection("EdgeGroupsHooks")]
    public class ExactArrangementMemoryReleaseTests
    {
        static DMesh3 Box(Vector3d lo, Vector3d hi)
        {
            return new TrivialBox3Generator {
                Box = new Box3d((lo + hi) * 0.5, (hi - lo) * 0.5)
            }.Generate().MakeDMesh();
        }

        static DMesh3 OpenPlate(double z, double lo, double hi)
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(lo, lo, z));
            int v1 = m.AppendVertex(new Vector3d(hi, lo, z));
            int v2 = m.AppendVertex(new Vector3d(hi, hi, z));
            int v3 = m.AppendVertex(new Vector3d(lo, hi, z));
            m.AppendTriangle(v0, v1, v2);
            m.AppendTriangle(v0, v2, v3);
            return m;
        }

        static FieldInfo Field(string name) =>
            typeof(ExactMeshArrangement).GetField(name, BindingFlags.Instance | BindingFlags.NonPublic);

        [Fact]
        public void KeyIndex_IsReleasedAfterCompute_ReuseIsBitIdentical_AndPostComputeImplicitWorks()
        {
            // Three mutually intersecting boxes guarantee interior segment crossings (PlanesPointImplicit) inside prepare_triangle.
            DMesh3 a = Box(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            DMesh3 b = Box(new Vector3d(0.4, 0.3, 0.2), new Vector3d(1.4, 1.3, 1.2));
            DMesh3 c = Box(new Vector3d(0.2, 0.5, 0.1), new Vector3d(1.1, 1.2, 1.3));
            var arr = new ExactMeshArrangement(new List<DMesh3> { a, b, c });
            arr.Compute();

            var keyIndexField = Field("keyIndex");
            Assert.Null(keyIndexField.GetValue(arr));

            int firstOutputCount = arr.Output.Count;
            int firstConstraintCount = arr.ConstraintEdges.Count;
            int firstPoints = arr.PointCount;

            // Reuse resets keyIndex and reproduces identical counts (raw parallel new_id() indices are schedule-dependent).
            arr.Compute();
            Assert.Null(keyIndexField.GetValue(arr));
            Assert.Equal(firstPoints, arr.PointCount);
            Assert.Equal(firstOutputCount, arr.Output.Count);
            Assert.Equal(firstConstraintCount, arr.ConstraintEdges.Count);

            // Geometric result of ExactMeshBoolean reuse is bit-identical.
            var boolOp = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
            Assert.True(boolOp.Compute(), boolOp.Error);
            DMesh3 firstMesh = new DMesh3(boolOp.Result);
            Assert.True(boolOp.Compute(), boolOp.Error);
            Assert.Equal("", Invariance.Difference(firstMesh, boolOp.Result));

            // Post-Compute internal implicit construction helper lazily recreates keyIndex (when not inCompute).
            int planeTri0 = 0;
            int planeTri1 = 12;
            int planeTri2 = 2;
            for (int i = 0; i < arr.Triangles.Count; ++i) {
                var pl = arr.Triangles[i].P;
                if (pl.A != 0 && pl.B == 0 && pl.C == 0) planeTri0 = i;
                else if (pl.A == 0 && pl.B != 0 && pl.C == 0) planeTri1 = i;
                else if (pl.A == 0 && pl.B == 0 && pl.C != 0) planeTri2 = i;
            }
            int p = arr.PlanesPointImplicit(4 * planeTri0, 4 * planeTri1, 4 * planeTri2);
            Assert.True(p >= 0);
            Assert.NotNull(keyIndexField.GetValue(arr));
        }

        [Fact]
        public void ClosedBoolean_ReleasesTouchTablesExceptCoplanar_AndMatchesKeptBitForBit()
        {
            // Overlapping boxes sharing z = 0 and z = 1 planes guarantee non-empty Coplanar, Segments, Points, Partners.
            DMesh3 a = Box(new Vector3d(0, 0, 0), new Vector3d(2, 2, 1));
            DMesh3 b = Box(new Vector3d(0.5, 0.5, 0), new Vector3d(2.5, 1.5, 1));

            var released = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
            var kept = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { KeepArrangementTouch = true };
            Assert.True(released.Compute(), released.Error);
            Assert.True(kept.Compute(), kept.Error);
            Assert.Equal("", Invariance.Difference(kept.Result, released.Result));

            var arr = released.Arrangement;
            Assert.True(arr.ReleaseTouchAfterTriangulation);
            Assert.Contains(arr.Triangles, t => t.Coplanar.Count > 0);
            Assert.All(arr.Triangles, t => {
                Assert.Empty(t.Segments);
                Assert.Empty(t.Points);
                Assert.Empty(t.Partners);
                Assert.Null(t.Aliases);
            });

            // Kept run still has populated Segments/Points/Partners (confirming we actually exercised non-empty tables).
            Assert.Contains(kept.Arrangement.Triangles, t => t.Segments.Count > 0);
            Assert.Contains(kept.Arrangement.Triangles, t => t.Points.Count > 0);
            Assert.Contains(kept.Arrangement.Triangles, t => t.Partners.Count > 0);
        }

        [Fact]
        public void OpenBoolean_RetainsPartners_AndExactMeshImprint_RetainsSegments()
        {
            // Open plate cutting through a closed box: CrossingGrid requires Partners.
            DMesh3 box = Box(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            DMesh3 plate = OpenPlate(0.5, -0.5, 1.5);

            var openOp = new ExactMeshBoolean(box, plate, ExactMeshBoolean.Operations.Union) { AllowOpenMeshes = true };
            Assert.True(openOp.Compute(), openOp.Error);
            Assert.False(openOp.Arrangement.ReleaseTouchAfterTriangulation);
            Assert.Contains(openOp.Arrangement.Triangles, t => t.Partners.Count > 0);
            Assert.Contains(openOp.Arrangement.Triangles, t => t.Segments.Count > 0);

            // ExactMeshImprint reads Segments on untouched triangles after Compute().
            DMesh3 cutter = Box(new Vector3d(0.2, 0.2, -0.5), new Vector3d(0.8, 0.8, 0.5));
            var imp = new ExactMeshImprint() { Target = box, Cutter = cutter };
            Assert.True(imp.Compute(), imp.Error);
            Assert.True(imp.Result.TriangleCount > box.TriangleCount);
        }

        [Fact]
        public void DirectArrangement_RetainsTouchTables_ForCallersAndTests()
        {
            DMesh3 a = Box(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            DMesh3 b = Box(new Vector3d(0.5, 0.5, 0.5), new Vector3d(1.5, 1.5, 1.5));
            var arr = new ExactMeshArrangement(new List<DMesh3> { a, b });
            arr.Compute();
            Assert.False(arr.ReleaseTouchAfterTriangulation);
            Assert.Contains(arr.Triangles, t => t.Segments.Count > 0);
            Assert.Contains(arr.Triangles, t => t.Points.Count > 0);
            Assert.Contains(arr.Triangles, t => t.Partners.Count > 0);
        }

        static void WithBlocks(int parallelFrom, int blockSize, Action body)
        {
            int f = ExactMeshEdgeGroups.ParallelFrom, b = ExactMeshEdgeGroups.BlockSize;
            ExactMeshEdgeGroups.ParallelFrom = parallelFrom;
            ExactMeshEdgeGroups.BlockSize = blockSize;
            try { body(); }
            finally { ExactMeshEdgeGroups.ParallelFrom = f; ExactMeshEdgeGroups.BlockSize = b; }
        }

        [Theory]
        [InlineData(0, 70000, 1)]
        [InlineData(1, 70000, 2)]
        [InlineData(2, 70000, 3)]
        [InlineData(3, 70000, 4)]
        [InlineData(4, 120000, 5)] // low-32bit only (high part == 0)
        [InlineData(5, 70000, 6)]  // all equal keys
        [InlineData(6, 100003, 7)] // heavily skewed into a few buckets + tail
        public void SortByKey_InPlaceMonotone_MatchesStableReference(int kind, int n, int seed)
        {
            var rng = new Random(seed);
            var keys0 = new long[n];
            var items0 = new int[n];
            for (int i = 0; i < n; ++i) {
                items0[i] = i / 3; // non-decreasing, matching GroupEdges
                switch (kind) {
                    case 0:
                        keys0[i] = ((long)rng.Next(int.MaxValue) << 32) | (uint)rng.Next();
                        break;
                    case 1:
                        keys0[i] = ((long)rng.Next(1000) << 32) | (uint)rng.Next(1000);
                        break;
                    case 2:
                        keys0[i] = i % 5 == 0 ? keys0[Math.Max(0, i - rng.Next(1, 10))] : (((long)rng.Next(int.MaxValue) << 32) | (uint)rng.Next());
                        break;
                    case 3:
                        keys0[i] = ((long)rng.Next(2) << 32) | (uint)rng.Next(50);
                        break;
                    case 4:
                        keys0[i] = rng.Next(50000);
                        break;
                    case 5:
                        keys0[i] = 0x00000005_00000007L;
                        break;
                    case 6:
                        keys0[i] = (i % 10 == 0) ? (((long)rng.Next(int.MaxValue) << 32) | (uint)rng.Next()) : ((long)rng.Next(3) << 32 | (uint)rng.Next(200));
                        break;
                }
            }
            var expected = keys0.Select((k, idx) => (k, it: items0[idx])).OrderBy(p => p.k).ThenBy(p => p.it).ToArray();

            // Serial vs parallel with multiple block sizes.
            foreach (var cfg in new[] { (int.MaxValue, 1 << 13), (1, 1 << 13), (1, 1000), (1, 37) }) {
                WithBlocks(cfg.Item1, cfg.Item2, () => {
                    var k = (long[])keys0.Clone();
                    var it = (int[])items0.Clone();
                    ExactMeshEdgeGroups.SortByKey(k, it);
                    Assert.Equal(expected.Select(p => p.k).ToArray(), k);
                    Assert.Equal(expected.Select(p => p.it).ToArray(), it);
                });
            }
        }

        [Fact]
        public void SortByKey_InPlaceNonMonotone_StillStable()
        {
            const int n = 80000;
            var rng = new Random(42);
            var keys0 = new long[n];
            var items0 = new int[n];
            for (int i = 0; i < n; ++i) {
                keys0[i] = ((long)rng.Next(200) << 32) | (uint)rng.Next(500);
                items0[i] = n - i; // strictly decreasing -> uses stable fallback
            }
            var expected = keys0.Select((k, idx) => (k, it: items0[idx], idx)).OrderBy(p => p.k).ThenBy(p => p.idx).ToArray();
            var k = (long[])keys0.Clone();
            var it = (int[])items0.Clone();
            WithBlocks(1, 1 << 12, () => ExactMeshEdgeGroups.SortByKey(k, it));
            Assert.Equal(expected.Select(p => p.k).ToArray(), k);
            Assert.Equal(expected.Select(p => p.it).ToArray(), it);
        }

        [Fact]
        public void SortByKey_InPlace_AllocatesFarLessThanFullDuplicateBuffers()
        {
            const int n = 4_000_000;
            var rng = new Random(99);
            var keys = new long[n];
            var items = new int[n];
            for (int i = 0; i < n; ++i) {
                keys[i] = ((long)rng.Next(int.MaxValue) << 32) | (uint)rng.Next();
                items[i] = i / 3;
            }
            // Full duplicate (k2 + i2) would allocate 12 * n = 48,000,000 bytes (plus array headers).
            // Run on this thread so concurrent xUnit tests cannot pollute the measurement, while forcing SortByKeyParallelInPlace.
            bool prevSerial = gParallel.SerialOnThisThread;
            long allocated;
            try {
                gParallel.SerialOnThisThread = true;
                long before = GC.GetAllocatedBytesForCurrentThread();
                WithBlocks(1, 1 << 13, () => ExactMeshEdgeGroups.SortByKey(keys, items));
                allocated = GC.GetAllocatedBytesForCurrentThread() - before;
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
            }

            // Verify sorted.
            for (int i = 1; i < n; ++i) {
                Assert.True(keys[i - 1] <= keys[i]);
                if (keys[i - 1] == keys[i])
                    Assert.True(items[i - 1] <= items[i]);
            }
            Assert.True(allocated < 3L * n, $"expected < {3L * n:N0} bytes allocated for in-place SortByKey on n={n:N0}, got {allocated:N0}");
        }

        [Fact]
        public void SortByKey_InPlace_BucketAboveMaxBucketScratch_SortsEqualKeyItems()
        {
            const int n = 1_100_000;
            var keys0 = new long[n];
            var items0 = new int[n];
            for (int i = 0; i < n; ++i) {
                keys0[i] = ((long)(i % 7) << 32) | (long)(i % 3);
                items0[i] = i / 3;
            }
            keys0[n - 1] = (long)int.MaxValue << 32;
            var expected = keys0.Select((k, idx) => (k, it: items0[idx], idx)).OrderBy(p => p.k).ThenBy(p => p.idx).ToArray();
            var k = (long[])keys0.Clone();
            var it = (int[])items0.Clone();
            WithBlocks(1, 8192, () => ExactMeshEdgeGroups.SortByKey(k, it));
            Assert.Equal(expected.Select(p => p.k).ToArray(), k);
            Assert.Equal(expected.Select(p => p.it).ToArray(), it);
        }

        [Fact]
        public void SortByKey_InPlace_TailWritesToFirstGapBeforeSecondGap()
        {
            const int n = 6420;
            var r = new Random(3);
            var keys0 = new long[n];
            var items0 = new int[n];
            for (int i = 0; i < n; ++i) {
                keys0[i] = r.Next(100) < 97 ? (5L << 32) : ((long)r.Next(1000) << 32);
                items0[i] = i / 3;
            }
            var expected = keys0.Select((k, idx) => (k, it: items0[idx], idx)).OrderBy(p => p.k).ThenBy(p => p.idx).ToArray();
            var k = (long[])keys0.Clone();
            var it = (int[])items0.Clone();
            WithBlocks(1, 1000, () => ExactMeshEdgeGroups.SortByKey(k, it));
            Assert.Equal(expected.Select(p => p.k).ToArray(), k);
            Assert.Equal(expected.Select(p => p.it).ToArray(), it);
        }

        [Fact]
        public void SortByKey_InPlace_IsNonDecreasingDetectsDropAtBlockBorder()
        {
            const int n = 8000;
            var keys0 = new long[n];
            var items0 = new int[n];
            for (int i = 0; i < n; ++i) {
                keys0[i] = (long)(i % 50) << 32;
                items0[i] = i < 4000 ? i + 4000 : i - 4000;
            }
            var expected = keys0.Select((k, idx) => (k, it: items0[idx], idx)).OrderBy(p => p.k).ThenBy(p => p.idx).ToArray();
            var k = (long[])keys0.Clone();
            var it = (int[])items0.Clone();
            WithBlocks(1, 1000, () => ExactMeshEdgeGroups.SortByKey(k, it));
            Assert.Equal(expected.Select(p => p.k).ToArray(), k);
            Assert.Equal(expected.Select(p => p.it).ToArray(), it);
        }
    }
}
