// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Allocation regression, reuse, determinism, and similarity-invariance tests for Reducer and
    /// PartitionedReduction (#2226 S1). Uses only pre-existing APIs so it compiles and fails directly
    /// on base before S1.
    /// </summary>
    public class ReducerAllocationRegressionTests
    {
        readonly ITestOutputHelper output;
        public ReducerAllocationRegressionTests(ITestOutputHelper output) { this.output = output; }

        static DMesh3 MakeSphere(double radius, int subdivisions, Vector3d center)
        {
            var gen = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = subdivisions };
            DMesh3 m = gen.Generate().MakeDMesh();
            if (center != Vector3d.Zero)
                MeshTransforms.Translate(m, center);
            return m;
        }

        static ulong HashMesh(DMesh3 m)
        {
            const ulong fnvOffset = 14695981039346656037UL;
            const ulong fnvPrime = 1099511628211UL;
            ulong h = fnvOffset;
            void mix(ulong x) { h ^= x; h *= fnvPrime; }
            mix((ulong)m.VertexCount);
            mix((ulong)m.TriangleCount);
            foreach (int vid in m.VertexIndices()) {
                mix((ulong)vid);
                Vector3d v = m.GetVertex(vid);
                mix((ulong)BitConverter.DoubleToInt64Bits(v.x));
                mix((ulong)BitConverter.DoubleToInt64Bits(v.y));
                mix((ulong)BitConverter.DoubleToInt64Bits(v.z));
            }
            foreach (int tid in m.TriangleIndices()) {
                mix((ulong)tid);
                Index3i t = m.GetTriangle(tid);
                mix((ulong)t.a); mix((ulong)t.b); mix((ulong)t.c);
            }
            return h;
        }

        [Fact]
        public void TrianglesTouchAndTetrahedraMeet_AllocateZeroBytes()
        {
            DMesh3 obstacle = MakeSphere(0.8, 10, Vector3d.Zero);
            var tree = new DMeshAABBTree3(obstacle, true);

            // Miss whose union box overlaps the obstacle box so NextTriangle is actually entered
            var trisMiss = new List<Triangle3d> {
                new Triangle3d(new Vector3d(0.75, 0.75, 0), new Vector3d(0.85, 0.75, 0), new Vector3d(0.75, 0.85, 0.05)),
                new Triangle3d(new Vector3d(0.76, 0.76, 0.05), new Vector3d(0.86, 0.76, 0.05), new Vector3d(0.76, 0.86, 0.1))
            };
            var trisHit = new List<Triangle3d> {
                new Triangle3d(new Vector3d(0.5, 0, 0), new Vector3d(1.1, 0.1, 0), new Vector3d(0.5, 0.2, 0.1))
            };
            // Tetrahedron outside sphere whose box overlaps obstacle box (exercises TetrahedraInsideVisitor.NextTriangle)
            var cornersMiss = new List<Vector3d> {
                new Vector3d(0.75, 0.75, 0), new Vector3d(0.85, 0.75, 0), new Vector3d(0.75, 0.85, 0), new Vector3d(0.75, 0.75, 0.1)
            };
            var facesMiss = new List<Triangle3d> {
                new Triangle3d(cornersMiss[0], cornersMiss[1], cornersMiss[3]),
                new Triangle3d(cornersMiss[1], cornersMiss[2], cornersMiss[3]),
                new Triangle3d(cornersMiss[2], cornersMiss[0], cornersMiss[3])
            };
            // Large tetrahedron strictly enclosing the entire obstacle sphere (clear faces, hits strictly_inside)
            var cornersEnclose = new List<Vector3d> {
                new Vector3d(-5, -5, -5), new Vector3d(15, -5, -5), new Vector3d(-5, 15, -5), new Vector3d(-5, -5, 15)
            };
            var emptyFaces = new List<Triangle3d>();

            // Warmup + correctness checks
            Assert.False(Reducer.TrianglesTouch(tree, trisMiss));
            Assert.True(Reducer.TrianglesTouch(tree, trisHit));
            Assert.False(Reducer.TetrahedraMeet(tree, cornersMiss, facesMiss));
            Assert.True(Reducer.TetrahedraMeet(tree, cornersEnclose, emptyFaces));

            long b0 = GC.GetAllocatedBytesForCurrentThread();
            bool anyMiss = false, allHit = true, anyTetMiss = false, allTetEnclose = true;
            for (int i = 0; i < 200; ++i) {
                anyMiss |= Reducer.TrianglesTouch(tree, trisMiss);
                allHit &= Reducer.TrianglesTouch(tree, trisHit);
                anyTetMiss |= Reducer.TetrahedraMeet(tree, cornersMiss, facesMiss);
                allTetEnclose &= Reducer.TetrahedraMeet(tree, cornersEnclose, emptyFaces);
            }
            long allocated = GC.GetAllocatedBytesForCurrentThread() - b0;

            Assert.False(anyMiss);
            Assert.True(allHit);
            Assert.False(anyTetMiss);
            Assert.True(allTetEnclose);
#if NETFRAMEWORK
            // 200 x 5 traversals would allocate > 150 KB with TreeTraversal + closures
            Assert.True(allocated <= 16 * 1024, $"Expected <= 16 KB (one net48 quantum), got {allocated} B");
#else
            Assert.Equal(0L, allocated);
            // every measured run of the loop allocates nothing, after the warm-up above (#2953)
            Assert.Equal(0L, AllocationProbe.Measure(() => {
                for (int i = 0; i < 200; ++i) {
                    Reducer.TrianglesTouch(tree, trisMiss);
                    Reducer.TrianglesTouch(tree, trisHit);
                    Reducer.TetrahedraMeet(tree, cornersMiss, facesMiss);
                    Reducer.TetrahedraMeet(tree, cornersEnclose, emptyFaces);
                }
            }, 3).Max);
#endif
        }

        [Fact]
        public void TetrahedraMeet_CentroidOnlyInsideSmallTet_ReturnsTrue()
        {
            // Large obstacle triangle whose 3 vertices are all outside the small tet's union box [-0.5, 1.5]^3,
            // while its centroid (0, 0, 0) lies strictly inside the tet. With faces empty, only the centroid
            // branch (k == 3) of TetrahedraInsideVisitor can detect the enclosure (kills mutant M7: k < 4 -> k < 3).
            var obstacle = new DMesh3();
            int v0 = obstacle.AppendVertex(new Vector3d(10, -5, 0));
            int v1 = obstacle.AppendVertex(new Vector3d(-5, 10, 0));
            int v2 = obstacle.AppendVertex(new Vector3d(-5, -5, 0));
            obstacle.AppendTriangle(v0, v1, v2);
            var tree = new DMeshAABBTree3(obstacle, true);

            var corners = new List<Vector3d> {
                new Vector3d(-0.5, -0.5, -0.5),
                new Vector3d(1.5, -0.5, -0.5),
                new Vector3d(-0.5, 1.5, -0.5),
                new Vector3d(-0.5, -0.5, 1.5)
            };
            var emptyFaces = new List<Triangle3d>();

            Assert.True(Reducer.TetrahedraMeet(tree, corners, emptyFaces));
        }

        [Fact]
        public void Reducer_WrapSettings_ResultHashMatchesMaster()
        {
            // Wrap-settings reduction (KeepClearOf + PreventSelfIntersections) on deterministic procedural spheres
            // (exact IEEE 754 EdgeFlipTolerance = 0.5 = cos(60 deg) so no libm dependency across runtimes).
            DMesh3 obstacle = MakeSphere(0.90, 10, Vector3d.Zero);
            var clearTree = new DMeshAABBTree3(obstacle, true);
            DMesh3 m = MakeSphere(1.0, 14, Vector3d.Zero);
            var r = new Reducer(m) {
                KeepClearOf = clearTree,
                PreventSelfIntersections = true,
                AreaWeightedQuadrics = false,
                MinCollapseTriangleQuality = MeshRobustRepair.WrapSimplifyMinQuality,
                CollapseQualityAgainstWorst = true,
                EdgeFlipTolerance = 0.5
            };
            r.ReduceToMaxQuadricError(0.002);

            Assert.Equal("", MeshRobustRepair.NotCleanReason(new DMesh3(m, true), true));
            Assert.Equal("", r.TriangleGridDifference());
            // Hash recorded on origin/master (a9d0ad1bf) before S1.
            Assert.Equal("0ACA14B24154730748C09AD9", ReducerPairedContactsTests.Hash(m));
        }

        class CountingReducer : Reducer
        {
            public long Collapses;
            public long LoopBytes;
            long loopBytesStart;

            public CountingReducer(DMesh3 m) : base(m) { }

            protected override void begin_ops()
            {
                base.begin_ops();
                loopBytesStart = GC.GetAllocatedBytesForCurrentThread();
            }

            protected override void end_ops()
            {
                LoopBytes = GC.GetAllocatedBytesForCurrentThread() - loopBytesStart;
                base.end_ops();
            }

            protected override ProcessResult CollapseEdge(int edgeID, Vector3d vNewPos, out int collapseToV)
            {
                var r = base.CollapseEdge(edgeID, vNewPos, out collapseToV);
                if (r == ProcessResult.Ok_Collapsed) Collapses++;
                return r;
            }
        }

        [Fact]
        public void Reducer_WrapSettings_AllocationPerCollapseBelowBound()
        {
            DMesh3 obstacle = MakeSphere(0.92, 12, Vector3d.Zero);
            var clearTree = new DMeshAABBTree3(obstacle, true);

            // Warm up JIT on a small mesh with identical reducer settings
            {
                DMesh3 warm = MakeSphere(1.0, 6, Vector3d.Zero);
                var rw = new CountingReducer(warm) {
                    KeepClearOf = clearTree,
                    PreventSelfIntersections = true,
                    AreaWeightedQuadrics = false,
                    MinCollapseTriangleQuality = MeshRobustRepair.WrapSimplifyMinQuality,
                    CollapseQualityAgainstWorst = true,
                    EdgeFlipTolerance = Math.Cos(60 * MathUtil.Deg2Rad)
                };
                rw.ReduceToMaxQuadricError(0.01);
            }

            DMesh3 mesh = MakeSphere(1.0, 20, Vector3d.Zero);
            var r = new CountingReducer(mesh) {
                KeepClearOf = clearTree,
                PreventSelfIntersections = true,
                AreaWeightedQuadrics = false,
                MinCollapseTriangleQuality = MeshRobustRepair.WrapSimplifyMinQuality,
                CollapseQualityAgainstWorst = true,
                EdgeFlipTolerance = Math.Cos(60 * MathUtil.Deg2Rad)
            };
            r.ReduceToMaxQuadricError(0.002);

            Assert.True(r.Collapses >= 800, $"Expected >= 800 collapses, got {r.Collapses}");
            double bytesPerCollapse = (double)r.LoopBytes / r.Collapses;
            output.WriteLine($"Collapses={r.Collapses}, LoopBytes={r.LoopBytes}, Bytes/collapse={bytesPerCollapse:F1}");

            var compact = new DMesh3(mesh, true);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(compact, true));
            Assert.Equal("", r.TriangleGridDifference());

            // Pre-S1 allocated > 2,100 B/collapse on this sphere (and 7,500-9,500 B/collapse on Thingi10K wraps).
            // With S1, the 1-ring and AABB paths allocate 0 B; only TriangleHashGrid.Insert key arrays remain (~380 B/collapse).
            Assert.True(bytesPerCollapse < 600.0, $"Expected < 600 B/collapse, got {bytesPerCollapse:F1} B/collapse");
        }

        [Fact]
        public void ReducerAndPartitionedReduction_ReuseAndDeterminism()
        {
            DMesh3 obstacle = MakeSphere(0.90, 10, Vector3d.Zero);
            var clearTree = new DMeshAABBTree3(obstacle, true);
            DMesh3 src = MakeSphere(1.0, 14, Vector3d.Zero);

            Action<Reducer> configure = (r) => {
                r.KeepClearOf = clearTree;
                r.PreventSelfIntersections = true;
                r.AreaWeightedQuadrics = false;
                r.MinCollapseTriangleQuality = MeshRobustRepair.WrapSimplifyMinQuality;
                r.CollapseQualityAgainstWorst = true;
                r.EdgeFlipTolerance = Math.Cos(60 * MathUtil.Deg2Rad);
            };

            // 1. PartitionedReduction serial == parallel bit-for-bit, and reuse on same instance
            var prSerial = new PartitionedReduction { Slabs = 4, MaxThreads = 1, Configure = configure };
            var prPar = new PartitionedReduction { Slabs = 4, MaxThreads = 4, Configure = configure };
            DMesh3 res1 = prSerial.Reduce(src, 0.002);
            DMesh3 res2 = prPar.Reduce(src, 0.002);
            DMesh3 res3 = prPar.Reduce(src, 0.002);

            Assert.Equal("", MeshRobustRepair.NotCleanReason(res1, true));
            Assert.Equal(HashMesh(res1), HashMesh(res2));
            Assert.Equal(HashMesh(res1), HashMesh(res3));

            // 2. Reducer reuse on same instance (two successive ReduceToMaxQuadricError calls)
            DMesh3 mReuse = new DMesh3(src);
            var red = new Reducer(mReuse);
            configure(red);
            red.ReduceToMaxQuadricError(0.0005);
            int afterFirst = mReuse.TriangleCount;
            Assert.True(afterFirst < src.TriangleCount);
            red.ReduceToMaxQuadricError(0.002);
            Assert.True(mReuse.TriangleCount <= afterFirst);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(new DMesh3(mReuse, true), true));
            Assert.Equal("", red.TriangleGridDifference());

            // 3. Repeated fresh Reducer runs give bit-identical output
            DMesh3 mA = new DMesh3(src), mB = new DMesh3(src);
            var rA = new Reducer(mA); configure(rA); rA.ReduceToMaxQuadricError(0.002);
            var rB = new Reducer(mB); configure(rB); rB.ReduceToMaxQuadricError(0.002);
            Assert.Equal(HashMesh(new DMesh3(mA, true)), HashMesh(new DMesh3(mB, true)));
        }

        [Fact]
        public void Reducer_WrapSettings_SimilarityInvariance_AllFrames()
        {
            DMesh3 obstacleBase = MakeSphere(0.88, 8, Vector3d.Zero);
            DMesh3 inputBase = MakeSphere(1.0, 10, Vector3d.Zero);
            double baseMaxErr = 0.002;

            DMesh3 RunOnce(DMesh3 input, DMesh3 obstacle, double maxErr)
            {
                DMesh3 m = new DMesh3(input);
                var tree = new DMeshAABBTree3(obstacle, true);
                var r = new Reducer(m) {
                    KeepClearOf = tree,
                    PreventSelfIntersections = true,
                    AreaWeightedQuadrics = false,
                    MinCollapseTriangleQuality = MeshRobustRepair.WrapSimplifyMinQuality,
                    CollapseQualityAgainstWorst = true,
                    EdgeFlipTolerance = Math.Cos(60 * MathUtil.Deg2Rad)
                };
                r.ReduceToMaxQuadricError(maxErr);
                return new DMesh3(m, true);
            }

            DMesh3 reference = RunOnce(inputBase, obstacleBase, baseMaxErr);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(reference, true));
            Assert.True(reference.TriangleCount < inputBase.TriangleCount);

            foreach (Similarity s in Similarity.All()) {
                DMesh3 tIn = Invariance.Transformed(inputBase, s);
                DMesh3 tObs = Invariance.Transformed(obstacleBase, s);
                double lenScale = s.ApplyLength(1.0);
                DMesh3 tRes = RunOnce(tIn, tObs, baseMaxErr * lenScale * lenScale);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(tRes, true));
                Assert.True(tRes.TriangleCount < tIn.TriangleCount, s.Name);
                if (s.IsExact) {
                    DMesh3 back = Invariance.MappedBack(tRes, s);
                    Assert.Equal("", Invariance.Difference(reference, back));
                }
            }
        }
    }
}
