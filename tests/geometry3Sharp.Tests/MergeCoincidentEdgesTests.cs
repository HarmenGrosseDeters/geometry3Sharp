using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MergeCoincidentEdges: deterministic ranking in ambiguous clusters (distance then dihedral angle),
    /// preservation of master order on unique mutual pairs, MergeDistance == 0 exact welding, OnlyUniquePairs,
    /// null/negative-distance contract, reuse, invariance and determinism.
    /// </summary>
    public class MergeCoincidentEdgesTests
    {
        // three separate triangles meeting along the segment (0,0,0)-(1,0,0):
        //   left:  in z=0 plane extending to y=-1, normal -z
        //   right: in z=0 plane extending to y=+1, normal -z (coplanar continuation of left)
        //   fin:   in y=0 plane extending to z=+1, normal +y (90 deg bend against left, compatible orientation with left)
        // insertionOrder permutes which triangle gets the lowest edge IDs.
        static DMesh3 TJunction(int[] insertionOrder, out int tidLeft, out int tidRight, out int tidFin)
        {
            var m = new DMesh3();
            tidLeft = tidRight = tidFin = -1;
            foreach (int which in insertionOrder) {
                if (which == 0) {
                    // left: boundary edge runs (0,0,0) -> (1,0,0), normal -z
                    int a = m.AppendVertex(new Vector3d(0, 0, 0));
                    int b = m.AppendVertex(new Vector3d(1, 0, 0));
                    int c = m.AppendVertex(new Vector3d(0.5, -1, 0));
                    tidLeft = m.AppendTriangle(a, b, c);
                } else if (which == 1) {
                    // right: boundary edge runs (1,0,0) -> (0,0,0), normal -z
                    int a = m.AppendVertex(new Vector3d(1, 0, 0));
                    int b = m.AppendVertex(new Vector3d(0, 0, 0));
                    int c = m.AppendVertex(new Vector3d(0.5, 1, 0));
                    tidRight = m.AppendTriangle(a, b, c);
                } else {
                    // fin: boundary edge runs (1,0,0) -> (0,0,0), normal +y (90 deg against left)
                    int a = m.AppendVertex(new Vector3d(1, 0, 0));
                    int b = m.AppendVertex(new Vector3d(0, 0, 0));
                    int c = m.AppendVertex(new Vector3d(0.5, 0, 1));
                    tidFin = m.AppendTriangle(a, b, c);
                }
            }
            return m;
        }

        static bool ShareEdge(DMesh3 m, int t1, int t2)
        {
            Index3i n1 = m.GetTriNeighbourTris(t1);
            return n1.a == t2 || n1.b == t2 || n1.c == t2;
        }

        [Theory]
        [InlineData(0, 1, 2)]
        [InlineData(0, 2, 1)]
        [InlineData(2, 0, 1)]
        [InlineData(2, 1, 0)]
        [InlineData(1, 2, 0)]
        [InlineData(1, 0, 2)]
        public void CoincidentTJunction_AlwaysWeldsCoplanarContinuationRegardlessOfIdOrder(int a, int b, int c)
        {
            // All three triangles meet at distance 0; dihedral angle must decide in favor of (left, right) (0 deg)
            // over (left, fin) (90 deg), regardless of which triangle has the smallest edge IDs.
            DMesh3 m = TJunction(new[] { a, b, c }, out int tidLeft, out int tidRight, out int tidFin);
            var merge = new MergeCoincidentEdges(m) { MergeDistance = 1e-4 };
            Assert.True(merge.Apply());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(ShareEdge(m, tidLeft, tidRight), "expected coplanar left-right to weld");
            Assert.False(ShareEdge(m, tidLeft, tidFin), "fin must not steal the weld from coplanar continuation");
            Assert.False(ShareEdge(m, tidRight, tidFin));
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void ThinWallAmbiguousCrack_AlwaysWeldsCloserPair(bool farFirst)
        {
            // Two triangles on top face (z=0, z=0.001, gap 0.001) and a third opposite-facing triangle on bottom
            // face (z=-0.004, gap 0.004 to z=0). All are within MergeDistance = 0.01. Must weld the closer pair.
            var m = new DMesh3();
            int AddTri(double z, double yApex, bool flip) {
                int v0 = m.AppendVertex(new Vector3d(0, 0, z));
                int v1 = m.AppendVertex(new Vector3d(1, 0, z));
                int v2 = m.AppendVertex(new Vector3d(0.5, yApex, z));
                return flip ? m.AppendTriangle(v1, v0, v2) : m.AppendTriangle(v0, v1, v2);
            }
            int tidFar, tidA, tidB;
            if (farFirst) {
                tidFar = AddTri(-0.004, -1.5, true); // compatible orientation with tidA, 180 deg fold, farther
                tidA = AddTri(0.0, -1, false);
                tidB = AddTri(0.001, 1, true);      // compatible orientation with tidA, 0 deg, closer
            } else {
                tidA = AddTri(0.0, -1, false);
                tidB = AddTri(0.001, 1, true);
                tidFar = AddTri(-0.004, -1.5, true);
            }

            var merge = new MergeCoincidentEdges(m) { MergeDistance = 0.01 };
            Assert.True(merge.Apply());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(ShareEdge(m, tidA, tidB), "expected closer pair (gap 0.001) to weld");
            Assert.False(ShareEdge(m, tidA, tidFar), "farther fold (gap 0.004) must not weld");
        }

        [Fact]
        public void DistantDegreeOneEdge_DoesNotStealCloserPair()
        {
            // e2 at z=+0.9*r (lowest edge ID, only sees e0 at distance 0.9*r -> true degree 1, since |e2-e1|=1.1*r > r),
            // e0 at z=0.0 (sees both e2 and e1 -> degree 2), e1 at z=-0.2*r (only sees e0 at distance 0.2*r -> degree 1).
            // Because e0 is ambiguous, neither (e2, e0) nor (e1, e0) is a unique mutual pair; pair ranking must weld
            // the closer pair (e0, e1) rather than letting the lowest-ID degree-1 edge e2 steal e0, and OnlyUniquePairs
            // must leave all three unwelded.
            const double r = 0.01;
            DMesh3 Build(out int t0, out int t1, out int t2) {
                var m = new DMesh3();
                int Add(double z, double y, bool flip) {
                    int v0 = m.AppendVertex(new Vector3d(0, 0, z));
                    int v1 = m.AppendVertex(new Vector3d(1, 0, z));
                    int v2 = m.AppendVertex(new Vector3d(0.5, y, z));
                    return flip ? m.AppendTriangle(v1, v0, v2) : m.AppendTriangle(v0, v1, v2);
                }
                // put e2 FIRST so it gets the lowest edge ID
                t2 = Add(0.9 * r, 1, true);
                t0 = Add(0.0, -1, false);
                t1 = Add(-0.2 * r, 1, true);
                return m;
            }

            DMesh3 mAll = Build(out int t0, out int t1, out int t2);
            var merge = new MergeCoincidentEdges(mAll) { MergeDistance = r };
            Assert.True(merge.Apply());
            Assert.True(mAll.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(ShareEdge(mAll, t0, t1), "closest pair (0.2*r) must weld before distant degree-1 candidate (0.9*r)");
            Assert.False(ShareEdge(mAll, t0, t2));
            Assert.Equal(2, merge.LastRankedPairs);

            DMesh3 mUnique = Build(out int u0, out int u1, out int u2);
            var uniqueOnly = new MergeCoincidentEdges(mUnique) { MergeDistance = r, OnlyUniquePairs = true };
            Assert.True(uniqueOnly.Apply());
            Assert.False(ShareEdge(mUnique, u0, u1));
            Assert.False(ShareEdge(mUnique, u0, u2));
        }

        [Fact]
        public void UniqueMutualPair_KeepsMasterEdgeAndVertexPositions()
        {
            // Master enqueues both edges of a unique mutual pair at priority 1 into DynamicPriorityQueue, which
            // swaps equal-priority children upward (so the second enqueued edge e1 is dequeued first and passed as
            // eKeep to MergeEdges(e1, e0)). Pinning this keeps master's exact keep/discard choice and vertex positions.
            var m = new DMesh3();
            int a0 = m.AppendVertex(new Vector3d(0, 0, 0.0));
            int a1 = m.AppendVertex(new Vector3d(1, 0, 0.0));
            int a2 = m.AppendVertex(new Vector3d(0.5, -1, 0.0));
            int t0 = m.AppendTriangle(a0, a1, a2);
            int e0 = m.FindEdge(a0, a1);

            int b0 = m.AppendVertex(new Vector3d(1, 0, 0.001));
            int b1 = m.AppendVertex(new Vector3d(0, 0, 0.001));
            int b2 = m.AppendVertex(new Vector3d(0.5, 1, 0.001));
            int t1 = m.AppendTriangle(b0, b1, b2);
            int e1 = m.FindEdge(b0, b1);

            var merge = new MergeCoincidentEdges(m) { MergeDistance = 0.01 };
            Assert.True(merge.Apply());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(ShareEdge(m, t0, t1));
            Assert.True(m.IsEdge(e1), "expected master's dequeued edge e1 to be kept");
            Assert.False(m.IsEdge(e0), "expected partner edge e0 to be discarded");
            Index2i keptV = m.GetEdgeV(e1);
            Assert.Equal(0.001, m.GetVertex(keptV.a).z, 12);
            Assert.Equal(0.001, m.GetVertex(keptV.b).z, 12);
        }

        [Fact]
        public void DegenerateTriangleCandidate_RankedBehindWellFormedTriangle()
        {
            // Three coincident edges at z=0: a collinear degenerate triangle (lowest ID), a well-formed base
            // triangle, and a well-formed tilted neighbor (~11 deg dihedral). The degenerate triangle must receive
            // worst dihedral rank (pi) so the two well-formed triangles weld instead of welding onto the sliver.
            var m = new DMesh3();
            // tDeg FIRST (lowest edge ID): collinear apex on the segment -> zero normal
            int d0 = m.AppendVertex(new Vector3d(1, 0, 0));
            int d1 = m.AppendVertex(new Vector3d(0, 0, 0));
            int d2 = m.AppendVertex(new Vector3d(0.5, 0, 0));
            int tDeg = m.AppendTriangle(d0, d1, d2);

            int a0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int a1 = m.AppendVertex(new Vector3d(1, 0, 0));
            int a2 = m.AppendVertex(new Vector3d(0.5, -1, 0));
            int tA = m.AppendTriangle(a0, a1, a2);

            int b0 = m.AppendVertex(new Vector3d(1, 0, 0));
            int b1 = m.AppendVertex(new Vector3d(0, 0, 0));
            int b2 = m.AppendVertex(new Vector3d(0.5, 1, 0.2));
            int tB = m.AppendTriangle(b0, b1, b2);

            var merge = new MergeCoincidentEdges(m) { MergeDistance = 1e-4 };
            Assert.True(merge.Apply());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(ShareEdge(m, tA, tB), "well-formed tilted neighbor must beat degenerate collinear triangle");
            Assert.False(ShareEdge(m, tA, tDeg));
        }

        [Fact]
        public void OversizedAmbiguousClusters_BoundRankedWorkAndFallBackCleanly()
        {
            // 1) Per-edge candidate cap: a single cluster with > MaxRankedCandidatesPerEdge coincident edges
            //    (distinct apices so only the shared edge is coincident) routes straight to master's queue
            //    fallback with zero ranked pairs built.
            var bigCluster = new DMesh3();
            int stackCount = MergeCoincidentEdges.MaxRankedCandidatesPerEdge + 10;
            for (int i = 0; i < stackCount; ++i) {
                int v0 = bigCluster.AppendVertex(new Vector3d(0, 0, 0));
                int v1 = bigCluster.AppendVertex(new Vector3d(1, 0, 0));
                int v2 = bigCluster.AppendVertex(new Vector3d(0.5, (i % 2 == 0) ? -(1.0 + i) : (1.0 + i), 0));
                if (i % 2 == 0)
                    bigCluster.AppendTriangle(v0, v1, v2);
                else
                    bigCluster.AppendTriangle(v1, v0, v2);
            }
            var mergeBig = new MergeCoincidentEdges(bigCluster) { MergeDistance = 1e-4 };
            Assert.True(mergeBig.Apply());
            Assert.Equal(0, mergeBig.LastRankedPairs);
            Assert.True(bigCluster.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(stackCount * 3 - stackCount / 2, bigCluster.EdgeCount);

            // 2) Global pair cap: many medium clusters (each <= MaxRankedCandidatesPerEdge, 20 edges/cluster ->
            //    190 pairs/cluster; 400 clusters = 76 000 > MaxRankedPairs) cap ranked pairs at MaxRankedPairs and
            //    finish remaining clusters cleanly via the fallback queue.
            var manyClusters = new DMesh3();
            const int perCluster = 20;
            const int clusters = 400;
            for (int c = 0; c < clusters; ++c) {
                double x0 = c * 10.0;
                for (int i = 0; i < perCluster; ++i) {
                    int v0 = manyClusters.AppendVertex(new Vector3d(x0, 0, 0));
                    int v1 = manyClusters.AppendVertex(new Vector3d(x0 + 1, 0, 0));
                    int v2 = manyClusters.AppendVertex(new Vector3d(x0 + 0.5, (i % 2 == 0) ? -(1.0 + 0.1 * i) : (1.0 + 0.1 * i), 0));
                    if (i % 2 == 0)
                        manyClusters.AppendTriangle(v0, v1, v2);
                    else
                        manyClusters.AppendTriangle(v1, v0, v2);
                }
            }
            var mergeMany = new MergeCoincidentEdges(manyClusters) { MergeDistance = 1e-4 };
            Assert.True(mergeMany.Apply());
            Assert.Equal(MergeCoincidentEdges.MaxRankedPairs, mergeMany.LastRankedPairs);
            Assert.True(manyClusters.CheckValidity(false, FailMode.ReturnOnly));
            // every cluster of 20 opposite-facing triangles along the shared edge welds into 10 interior edges
            Assert.Equal(clusters * perCluster * 3 - clusters * (perCluster / 2), manyClusters.EdgeCount);
        }

        [Fact]
        public void OnlyUniquePairs_MergesUniquePairAndSkipsThreeWayAmbiguous()
        {
            DMesh3 m = TJunction(new[] { 0, 1, 2 }, out int tidLeft, out int tidRight, out int tidFin);
            // Add a separate unambiguous pair of triangles at x in [5, 6]
            int a0 = m.AppendVertex(new Vector3d(5, 0, 0));
            int a1 = m.AppendVertex(new Vector3d(6, 0, 0));
            int a2 = m.AppendVertex(new Vector3d(5.5, -1, 0));
            int tU0 = m.AppendTriangle(a0, a1, a2);
            int b0 = m.AppendVertex(new Vector3d(6, 0, 0));
            int b1 = m.AppendVertex(new Vector3d(5, 0, 0));
            int b2 = m.AppendVertex(new Vector3d(5.5, 1, 0));
            int tU1 = m.AppendTriangle(b0, b1, b2);

            var merge = new MergeCoincidentEdges(m) { MergeDistance = 1e-4, OnlyUniquePairs = true };
            Assert.True(merge.Apply());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(ShareEdge(m, tU0, tU1), "unambiguous pair must weld with OnlyUniquePairs = true");
            Assert.False(ShareEdge(m, tidLeft, tidRight), "3-way ambiguous edge must be skipped");
            Assert.False(ShareEdge(m, tidLeft, tidFin));
            Assert.False(ShareEdge(m, tidRight, tidFin));
        }

        [Fact]
        public void UniqueMutualPairs_MatchOnlyUniquePairsBitForBit()
        {
            // B1: on ordinary inputs where every crack edge has a unique mutual partner, OnlyUniquePairs=false
            // must follow the exact same merge order and keep/discard choice as OnlyUniquePairs=true (master).
            var gen = new TrivialBox3Generator { NoSharedVertices = true };
            gen.Generate();
            DMesh3 boxA = gen.MakeDMesh();
            DMesh3 boxB = new DMesh3(boxA);
            Assert.True(new MergeCoincidentEdges(boxA) { MergeDistance = 1e-4, OnlyUniquePairs = false }.Apply());
            Assert.True(new MergeCoincidentEdges(boxB) { MergeDistance = 1e-4, OnlyUniquePairs = true }.Apply());
            Assert.True(boxA.IsClosed());
            Assert.Equal("", Invariance.Difference(boxB, boxA));
        }

        [Fact]
        public void MergeDistanceZero_WeldsExactCoincidentEdgesOnly()
        {
            // Box split into disconnected triangles (exact coincident vertices): MergeDistance = 0 must close it
            DMesh3 exact = MeshTestUtil.CubeWithShortCrack(0.01, 0.0);
            Assert.False(exact.IsClosed());
            var m0 = new MergeCoincidentEdges(exact) { MergeDistance = 0.0 };
            Assert.True(m0.Apply());
            Assert.Equal(0.0, m0.EffectiveMergeDistance);
            Assert.True(exact.IsClosed());
            Assert.True(exact.CheckValidity(false, FailMode.ReturnOnly));

            // A real non-zero gap (1e-12) must NOT be closed when MergeDistance == 0
            DMesh3 gapped = MeshTestUtil.CubeWithShortCrack(0.01, 1e-12);
            Assert.False(gapped.IsClosed());
            Assert.True(new MergeCoincidentEdges(gapped) { MergeDistance = 0.0 }.Apply());
            Assert.False(gapped.IsClosed());
        }

        [Fact]
        public void NullMeshAndNegativeDistance_FollowContract()
        {
            var mNull = new MergeCoincidentEdges(null);
            Assert.False(mNull.Apply());
            Assert.True(double.IsNaN(mNull.EffectiveMergeDistance));

            // F1: negative MergeDistance preserves master's contract (acts as |r|, returns true)
            DMesh3 m = MeshTestUtil.CubeWithShortCrack(0.01, 1e-4);
            var neg = new MergeCoincidentEdges(m) { MergeDistance = -1e-3 };
            Assert.True(neg.Apply());
            Assert.Equal(-1e-3, neg.EffectiveMergeDistance);
            Assert.True(m.IsClosed());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
        }

        [Fact]
        public void Reuse_NothingLeaksBetweenRuns()
        {
            DMesh3 m1 = MeshTestUtil.CubeWithShortCrack(0.01, 1e-4);
            DMesh3 m2 = MeshTestUtil.CubeWithShortCrack(0.01, 1e-4);
            MeshTransforms.Scale(m2, 100.0);

            // reference fresh runs
            DMesh3 ref1 = new DMesh3(m1);
            var fRef1 = new MergeCoincidentEdges(ref1) { MergeDistance = 1e-3 };
            Assert.True(fRef1.Apply());
            DMesh3 ref2 = new DMesh3(m2);
            var fRef2 = new MergeCoincidentEdges(ref2) { MergeDistance = 1e-3 * 100.0 };
            Assert.True(fRef2.Apply());

            // fail (null) -> succeed (m1) -> succeed (m2) on the same instance
            var reused = new MergeCoincidentEdges(null);
            Assert.False(reused.Apply());

            reused.Mesh = m1;
            reused.MergeDistance = 1e-3;
            Assert.True(reused.Apply());
            Assert.Equal("", Invariance.Difference(ref1, m1));

            reused.Mesh = m2;
            reused.MergeDistance = 1e-3 * 100.0;
            Assert.True(reused.Apply());
            Assert.Equal(fRef2.EffectiveMergeDistance, reused.EffectiveMergeDistance);
            Assert.Equal("", Invariance.Difference(ref2, m2));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Invariance_SameResultUnderAllSimilarities(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 m0 = TJunction(new[] { 2, 0, 1 }, out int l0, out int r0, out int f0);
            DMesh3 m1 = Invariance.Transformed(m0, s);

            Assert.True(new MergeCoincidentEdges(m0) { MergeDistance = 1e-4 }.Apply());
            Assert.True(new MergeCoincidentEdges(m1) { MergeDistance = s.ApplyLength(1e-4) }.Apply());
            Assert.True(m1.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(ShareEdge(m1, l0, r0));
            Assert.False(ShareEdge(m1, l0, f0));
            if (s.IsExact)
                Assert.Equal("", Invariance.GeometricDifference(m0, Invariance.MappedBack(m1, s)));
        }

        [Fact]
        public void Deterministic_RepeatedRunsBitIdentical()
        {
            DMesh3 Run() {
                DMesh3 m = MeshTestUtil.CubeWithShortCrack(0.01, 1e-4);
                Assert.True(new MergeCoincidentEdges(m) { MergeDistance = 1e-3 }.Apply());
                return m;
            }
            DMesh3 a = Run();
            for (int k = 0; k < 3; ++k)
                Assert.Equal("", Invariance.Difference(a, Run()));
        }
    }
}
