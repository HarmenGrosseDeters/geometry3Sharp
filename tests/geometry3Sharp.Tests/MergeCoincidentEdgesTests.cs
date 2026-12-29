using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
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

        static string ExactMeshSha256(DMesh3 m)
        {
            using (var ms = new MemoryStream())
            using (var bw = new BinaryWriter(ms)) {
                bw.Write(m.MaxVertexID);
                bw.Write(m.VertexCount);
                for (int v = 0; v < m.MaxVertexID; ++v) {
                    bw.Write(m.IsVertex(v));
                    if (m.IsVertex(v)) {
                        Vector3d p = m.GetVertex(v);
                        bw.Write(BitConverter.DoubleToInt64Bits(p.x));
                        bw.Write(BitConverter.DoubleToInt64Bits(p.y));
                        bw.Write(BitConverter.DoubleToInt64Bits(p.z));
                    }
                }
                bw.Write(m.MaxTriangleID);
                bw.Write(m.TriangleCount);
                for (int t = 0; t < m.MaxTriangleID; ++t) {
                    bw.Write(m.IsTriangle(t));
                    if (m.IsTriangle(t)) {
                        Index3i tv = m.GetTriangle(t);
                        bw.Write(tv.a);
                        bw.Write(tv.b);
                        bw.Write(tv.c);
                    }
                }
                bw.Write(m.MaxEdgeID);
                bw.Write(m.EdgeCount);
                for (int e = 0; e < m.MaxEdgeID; ++e) {
                    bw.Write(m.IsEdge(e));
                    if (m.IsEdge(e)) {
                        Index4i ev = m.GetEdge(e);
                        bw.Write(ev.a);
                        bw.Write(ev.b);
                        bw.Write(ev.c);
                        bw.Write(ev.d);
                    }
                }
                using (var sha = SHA256.Create())
                    return BitConverter.ToString(sha.ComputeHash(ms.ToArray())).Replace("-", "");
            }
        }

        [Theory]
        [InlineData(true, "108B5745A1552EB8361F7C456F94142E58C4BA9214B3E69FD32E48D65211B943")]
        [InlineData(false, "FD7B2F810A9B2A7B96A1C6CC21FC712BFFDDA62B5868A7A3738FD64C17A5A167")]
        public void UniquePairsPlusOversizedCluster_MatchesMasterHashBitForBit(bool sphereFirst, string expectedMasterSha256)
        {
            // When nothing is ranked and an oversized cluster falls back, unique pairs and oversized edges must
            // enter the same single DynamicPriorityQueue in remaining-iteration order so the result matches
            // master bit for bit regardless of part ordering.
            var gen = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 12, NoSharedVertices = true };
            gen.Generate();
            DMesh3 sp = gen.MakeDMesh();
            var stack = new DMesh3();
            for (int i = 0; i < 74; ++i) {
                int v0 = stack.AppendVertex(new Vector3d(5, 0, 0));
                int v1 = stack.AppendVertex(new Vector3d(6, 0, 0));
                int v2 = stack.AppendVertex(new Vector3d(5.5, (i % 2 == 0) ? -(1.0 + i) : (1.0 + i), 0));
                if (i % 2 == 0) stack.AppendTriangle(v0, v1, v2);
                else stack.AppendTriangle(v1, v0, v2);
            }
            DMesh3 m = sphereFirst ? new DMesh3(sp) : new DMesh3(stack);
            MeshEditor.Append(m, sphereFirst ? stack : sp);

            var merge = new MergeCoincidentEdges(m);
            Assert.True(merge.Apply());
            Assert.Equal(0, merge.LastRankedPairs);
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(expectedMasterSha256, ExactMeshSha256(m));
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void CloserFoldedPair_BeatsFartherCoplanarPair(bool coplanarFirst)
        {
            // Tie-key order: endpoint distance must outrank dihedral angle.
            // Base triangle at z=0 (normal -z), folded 90-deg candidate at z=0.2*r (closer),
            // coplanar 0-deg candidate at z=0.8*r (farther). The closer folded pair must weld.
            const double r = 0.01;
            var m = new DMesh3();
            int AddBase() {
                int v0 = m.AppendVertex(new Vector3d(0, 0, 0));
                int v1 = m.AppendVertex(new Vector3d(1, 0, 0));
                int v2 = m.AppendVertex(new Vector3d(0.5, -1, 0));
                return m.AppendTriangle(v0, v1, v2);
            }
            int AddFoldedClose() {
                double z = 0.2 * r;
                int v0 = m.AppendVertex(new Vector3d(1, 0, z));
                int v1 = m.AppendVertex(new Vector3d(0, 0, z));
                int v2 = m.AppendVertex(new Vector3d(0.5, 0, z + 1.0)); // normal +y (90 deg vs -z)
                return m.AppendTriangle(v0, v1, v2);
            }
            int AddCoplanarFar() {
                double z = 0.8 * r;
                int v0 = m.AppendVertex(new Vector3d(1, 0, z));
                int v1 = m.AppendVertex(new Vector3d(0, 0, z));
                int v2 = m.AppendVertex(new Vector3d(0.5, 1, z)); // normal -z (0 deg vs -z)
                return m.AppendTriangle(v0, v1, v2);
            }

            int tCoplanar, tBase, tFolded;
            if (coplanarFirst) {
                tCoplanar = AddCoplanarFar();
                tBase = AddBase();
                tFolded = AddFoldedClose();
            } else {
                tBase = AddBase();
                tFolded = AddFoldedClose();
                tCoplanar = AddCoplanarFar();
            }

            var merge = new MergeCoincidentEdges(m) { MergeDistance = r };
            Assert.True(merge.Apply());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(ShareEdge(m, tBase, tFolded), "closer folded pair (0.2*r, 90 deg) must beat farther coplanar pair (0.8*r, 0 deg)");
            Assert.False(ShareEdge(m, tBase, tCoplanar));
        }

        [Fact]
        public void MixedRankedAndOversizedClusters_DoNotThrowAndWeldCleanly()
        {
            // Mixed cluster: 40 edges at z=0 and 40 at z=0.008 (each sees 85 > 64 candidates -> fallback),
            // flanked by 6 edges at z=-0.008 and 6 at z=0.016 (each sees 45 <= 64 candidates -> ranked, with
            // oversized partners in their EquivSets). merge_ambiguous_ranked must skip oversized partners cleanly.
            var m = new DMesh3();
            int nextApex = 1;
            void AddLayer(double z, int count) {
                for (int i = 0; i < count; ++i) {
                    int v0 = m.AppendVertex(new Vector3d(0, 0, z));
                    int v1 = m.AppendVertex(new Vector3d(1, 0, z));
                    double y = (i % 2 == 0) ? -(1.0 + nextApex) : (1.0 + nextApex);
                    nextApex++;
                    int v2 = m.AppendVertex(new Vector3d(0.5, y, z));
                    if (i % 2 == 0) m.AppendTriangle(v0, v1, v2);
                    else m.AppendTriangle(v1, v0, v2);
                }
            }
            AddLayer(0.0, 40);
            AddLayer(0.008, 40);
            AddLayer(-0.008, 6);
            AddLayer(0.016, 6);
            int totalTris = m.TriangleCount;

            var merge = new MergeCoincidentEdges(m) { MergeDistance = 1e-2 };
            Assert.True(merge.Apply());
            Assert.True(merge.LastRankedPairs > 0, "expected the 6-edge flanks to be ranked");
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(totalTris * 3 - totalTris / 2, m.EdgeCount);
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

            // Signed-zero midpoint (-0.0 vs +0.0): on net48 (-0.0).GetHashCode() != (0.0).GetHashCode(), so
            // exactMidpoints must normalize -0.0 before lookup so coincident edges still weld.
            var signedZero = new DMesh3();
            double negZero = BitConverter.Int64BitsToDouble(unchecked((long)0x8000000000000000L));
            int s0 = signedZero.AppendVertex(new Vector3d(negZero, -1.0, negZero));
            int s1 = signedZero.AppendVertex(new Vector3d(negZero, 1.0, negZero));
            int s2 = signedZero.AppendVertex(new Vector3d(-1.0, 0.0, 0.0));
            int ts0 = signedZero.AppendTriangle(s0, s1, s2);
            int p0 = signedZero.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            int p1 = signedZero.AppendVertex(new Vector3d(0.0, -1.0, 0.0));
            int p2 = signedZero.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int ts1 = signedZero.AppendTriangle(p0, p1, p2);
            Assert.True(new MergeCoincidentEdges(signedZero) { MergeDistance = 0.0 }.Apply());
            Assert.True(ShareEdge(signedZero, ts0, ts1), "edges with -0.0 and +0.0 midpoints must weld at MergeDistance = 0");

            // A real non-zero gap (1e-12) must NOT be closed when MergeDistance == 0
            DMesh3 gapped = MeshTestUtil.CubeWithShortCrack(0.01, 1e-12);
            Assert.False(gapped.IsClosed());
            Assert.True(new MergeCoincidentEdges(gapped) { MergeDistance = 0.0 }.Apply());
            Assert.False(gapped.IsClosed());

            // Positive MergeDistance uses strict < in both FindInBall and is_same_edge (midpoint gap 0.125 < 0.25,
            // endpoint gap 0.25 == MergeDistance must NOT merge)
            var exactBound = new DMesh3();
            int b0 = exactBound.AppendVertex(new Vector3d(0, 0, 0)), b1 = exactBound.AppendVertex(new Vector3d(1, 0, 0)), b2 = exactBound.AppendVertex(new Vector3d(0.5, -1, 0));
            int tb0 = exactBound.AppendTriangle(b0, b1, b2);
            int c0 = exactBound.AppendVertex(new Vector3d(1, 0.25, 0)), c1 = exactBound.AppendVertex(new Vector3d(0, 0, 0)), c2 = exactBound.AppendVertex(new Vector3d(0.5, 1.25, 0));
            int tb1 = exactBound.AppendTriangle(c0, c1, c2);
            Assert.True(new MergeCoincidentEdges(exactBound) { MergeDistance = 0.25 }.Apply());
            Assert.False(ShareEdge(exactBound, tb0, tb1));
        }

        [Theory]
        [InlineData(6, "3B224E59B3F3F513EDF1DDDBF6FF0DF72D99F6F354FD9019C287E1503419812B")]
        [InlineData(10, "57BA831BDB46ADD4B054BD5AF2827BE75CED4DCC4B8BBA465682E98F98D486E7")]
        public void SphereSoupPlusThreeEdgeCluster_SphereMatchesMasterHashBitForBit(int edgeVerts, string expectedMasterSphereHash)
        {
            // When an ambiguous 3-edge cluster exists elsewhere in the mesh, enqueuing all of remaining into
            // master's single heap before draining unique mutual pairs keeps the sphere soup's own vertex IDs
            // and coordinates bit-identical to master.
            var gen = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = edgeVerts, NoSharedVertices = true };
            gen.Generate();
            DMesh3 m = gen.MakeDMesh();
            int sphereTris = m.TriangleCount;

            int a0 = m.AppendVertex(new Vector3d(5, 0, 0)), a1 = m.AppendVertex(new Vector3d(6, 0, 0)), a2 = m.AppendVertex(new Vector3d(5.5, -1, 0));
            int tLeft = m.AppendTriangle(a0, a1, a2);
            int b0 = m.AppendVertex(new Vector3d(6, 0, 0)), b1 = m.AppendVertex(new Vector3d(5, 0, 0)), b2 = m.AppendVertex(new Vector3d(5.5, 1, 0));
            int tRight = m.AppendTriangle(b0, b1, b2);
            int c0 = m.AppendVertex(new Vector3d(6, 0, 0)), c1 = m.AppendVertex(new Vector3d(5, 0, 0)), c2 = m.AppendVertex(new Vector3d(5.5, 0, 1));
            int tFin = m.AppendTriangle(c0, c1, c2);

            var merge = new MergeCoincidentEdges(m) { MergeDistance = 1e-6 };
            Assert.True(merge.Apply());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(ShareEdge(m, tLeft, tRight));
            Assert.False(ShareEdge(m, tLeft, tFin));

            using (var ms = new MemoryStream())
            using (var bw = new BinaryWriter(ms)) {
                for (int t = 0; t < sphereTris; ++t) {
                    Index3i tv = m.GetTriangle(t);
                    bw.Write(tv.a);
                    bw.Write(tv.b);
                    bw.Write(tv.c);
                    foreach (int v in new[] { tv.a, tv.b, tv.c }) {
                        Vector3d p = m.GetVertex(v);
                        bw.Write(BitConverter.DoubleToInt64Bits(p.x));
                        bw.Write(BitConverter.DoubleToInt64Bits(p.y));
                        bw.Write(BitConverter.DoubleToInt64Bits(p.z));
                    }
                }
                using (var sha = SHA256.Create())
                    Assert.Equal(expectedMasterSphereHash, BitConverter.ToString(sha.ComputeHash(ms.ToArray())).Replace("-", ""));
            }
        }

        [Fact]
        public void UniquePairRunsBeforeAmbiguousRanking_SharedVertexMovedFirst()
        {
            // Unique mutual pair (tU0 at z=2e-4, tU1 at z=0) shares vertex v0 with tHub in a 3-edge cluster.
            // Draining unique mutual pairs first welds v0 onto z=0, making tNearAfter closer than tNearBefore;
            // running ambiguous ranking before unique pairs would see v0 still at z=2e-4 and weld tNearBefore.
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(0, 0, 2e-4)), v1 = m.AppendVertex(new Vector3d(0, 1, 2e-4)), v2 = m.AppendVertex(new Vector3d(-1, 0.5, 2e-4));
            int tU0 = m.AppendTriangle(v0, v1, v2);
            int v3 = m.AppendVertex(new Vector3d(0, 1, 0)), v4 = m.AppendVertex(new Vector3d(0, 0, 0)), v5 = m.AppendVertex(new Vector3d(1, 0.5, 0));
            int tU1 = m.AppendTriangle(v3, v4, v5);

            int v6 = m.AppendVertex(new Vector3d(0, -1, 2e-4));
            int tHub = m.AppendTriangle(v6, v0, v2);

            int a0 = m.AppendVertex(new Vector3d(0, 0, 2e-4)), a1 = m.AppendVertex(new Vector3d(0, -1, 2e-4)), a2 = m.AppendVertex(new Vector3d(1, -0.5, 2e-4));
            int tNearBefore = m.AppendTriangle(a0, a1, a2);

            int b0 = m.AppendVertex(new Vector3d(0, 0, 0.2e-4)), b1 = m.AppendVertex(new Vector3d(0, -1, 1.5e-4)), b2 = m.AppendVertex(new Vector3d(2, -0.5, 1e-4));
            int tNearAfter = m.AppendTriangle(b0, b1, b2);

            var merge = new MergeCoincidentEdges(m) { MergeDistance = 5e-4 };
            Assert.True(merge.Apply());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(ShareEdge(m, tU0, tU1));
            Assert.True(ShareEdge(m, tHub, tNearAfter), "unique pair weld must happen before ambiguous ranking");
            Assert.False(ShareEdge(m, tHub, tNearBefore));
        }

        [Fact]
        public void CandidateLimitBoundary_65EdgesRanked_66EdgesFallback()
        {
            // 65 coincident edges -> each edge has exactly 64 (= MaxRankedCandidatesPerEdge) candidates -> ranked:
            // C(65, 2) = 2080 ranked pairs. 66 coincident edges -> 65 (> 64) candidates -> fallback (0 ranked pairs).
            DMesh3 BuildStack(int count) {
                var m = new DMesh3();
                for (int i = 0; i < count; ++i) {
                    int v0 = m.AppendVertex(new Vector3d(0, 0, 0));
                    int v1 = m.AppendVertex(new Vector3d(1, 0, 0));
                    int v2 = m.AppendVertex(new Vector3d(0.5, (i % 2 == 0) ? -(1.0 + i) : (1.0 + i), 0));
                    if (i % 2 == 0) m.AppendTriangle(v0, v1, v2);
                    else m.AppendTriangle(v1, v0, v2);
                }
                return m;
            }

            DMesh3 m65 = BuildStack(65);
            var f65 = new MergeCoincidentEdges(m65) { MergeDistance = 1e-4 };
            Assert.True(f65.Apply());
            Assert.Equal(2080, f65.LastRankedPairs);
            Assert.True(m65.CheckValidity(false, FailMode.ReturnOnly));

            DMesh3 m66 = BuildStack(66);
            var f66 = new MergeCoincidentEdges(m66) { MergeDistance = 1e-4 };
            Assert.True(f66.Apply());
            Assert.Equal(0, f66.LastRankedPairs);
            Assert.True(m66.CheckValidity(false, FailMode.ReturnOnly));
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void CoplanarEquidistantCandidates_TieBreakByLowestEdgeId(bool firstCandidateLowerId)
        {
            // Three coplanar triangles sharing exact edge (0,0,0)-(1,0,0) with identical distance (0) and
            // identical dihedral angle (0 deg): the final tie-break must weld base with the lower-ID candidate.
            var m = new DMesh3();
            int AddBase() {
                int v0 = m.AppendVertex(new Vector3d(0, 0, 0));
                int v1 = m.AppendVertex(new Vector3d(1, 0, 0));
                int v2 = m.AppendVertex(new Vector3d(0.5, -1, 0));
                return m.AppendTriangle(v0, v1, v2);
            }
            int AddCand(double yApex) {
                int v0 = m.AppendVertex(new Vector3d(1, 0, 0));
                int v1 = m.AppendVertex(new Vector3d(0, 0, 0));
                int v2 = m.AppendVertex(new Vector3d(0.5, yApex, 0));
                return m.AppendTriangle(v0, v1, v2);
            }

            int tBase = AddBase();
            int tLow, tHigh;
            if (firstCandidateLowerId) {
                tLow = AddCand(1.0);
                tHigh = AddCand(2.0);
            } else {
                tLow = AddCand(2.0);
                tHigh = AddCand(1.0);
            }

            var merge = new MergeCoincidentEdges(m) { MergeDistance = 1e-4 };
            Assert.True(merge.Apply());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(ShareEdge(m, tBase, tLow), "equidistant coplanar tie must weld lowest edge ID (EidB)");
            Assert.False(ShareEdge(m, tBase, tHigh));

            // Base between the two candidates: competing mergeable pairs (eLow, eBase) vs (eBase, eHigh) differ in EidA.
            var m2 = new DMesh3();
            int AddCand2(double yApex) {
                int v0 = m2.AppendVertex(new Vector3d(1, 0, 0));
                int v1 = m2.AppendVertex(new Vector3d(0, 0, 0));
                int v2 = m2.AppendVertex(new Vector3d(0.5, yApex, 0));
                return m2.AppendTriangle(v0, v1, v2);
            }
            int AddBase2() {
                int v0 = m2.AppendVertex(new Vector3d(0, 0, 0));
                int v1 = m2.AppendVertex(new Vector3d(1, 0, 0));
                int v2 = m2.AppendVertex(new Vector3d(0.5, -1, 0));
                return m2.AppendTriangle(v0, v1, v2);
            }
            int tLow2 = AddCand2(firstCandidateLowerId ? 1.0 : 2.0);
            int tBase2 = AddBase2();
            int tHigh2 = AddCand2(firstCandidateLowerId ? 2.0 : 1.0);
            Assert.True(new MergeCoincidentEdges(m2) { MergeDistance = 1e-4 }.Apply());
            Assert.True(m2.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(ShareEdge(m2, tBase2, tLow2), "equidistant coplanar tie must weld lowest edge ID (EidA)");
            Assert.False(ShareEdge(m2, tBase2, tHigh2));
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void OneSidedCandidateEdge_DeferredToRankedPass(bool farEdgeFirst)
        {
            // Three edges: i (z = +0.8e-3) lists only j (z = 0), while j lists both i and closer k (z = -0.4e-3)
            // because dist(i, k) = 1.2e-3 > MergeDistance = 1e-3. i is NOT mutually unique with j and must defer
            // to the ranked pass so j welds with closer k regardless of edge-ID / heap order.
            var m = new DMesh3();
            int AddFar() {
                int i0 = m.AppendVertex(new Vector3d(0, 0, 0.8e-3)), i1 = m.AppendVertex(new Vector3d(1, 0, 0.8e-3)), i2 = m.AppendVertex(new Vector3d(0.5, -1, 0.8e-3));
                return m.AppendTriangle(i0, i1, i2);
            }
            int AddMid() {
                int j0 = m.AppendVertex(new Vector3d(1, 0, 0)), j1 = m.AppendVertex(new Vector3d(0, 0, 0)), j2 = m.AppendVertex(new Vector3d(0.5, 1, 0));
                return m.AppendTriangle(j0, j1, j2);
            }
            int AddClose() {
                int k0 = m.AppendVertex(new Vector3d(0, 0, -0.4e-3)), k1 = m.AppendVertex(new Vector3d(1, 0, -0.4e-3)), k2 = m.AppendVertex(new Vector3d(0.5, -2, -0.4e-3));
                return m.AppendTriangle(k0, k1, k2);
            }

            int tI, tJ, tK;
            if (farEdgeFirst) {
                tI = AddFar(); tJ = AddMid(); tK = AddClose();
            } else {
                tK = AddClose(); tJ = AddMid(); tI = AddFar();
            }

            var merge = new MergeCoincidentEdges(m) { MergeDistance = 1e-3 };
            Assert.True(merge.Apply());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(ShareEdge(m, tJ, tK), "one-sided count-1 edge must defer to ranked pass so closer pair welds");
            Assert.False(ShareEdge(m, tJ, tI));
        }

        [Fact]
        public void NullMeshAndNegativeDistance_FollowContract()
        {
            var mNull = new MergeCoincidentEdges(null);
            Assert.Throws<ArgumentNullException>(() => mNull.Apply());
            Assert.True(double.IsNaN(mNull.EffectiveMergeDistance));

            // Negative MergeDistance acts as |d| (merge_r2 = d * d), matching master.
            DMesh3 m = MeshTestUtil.CubeWithShortCrack(0.01, 5e-4);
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

            // ambiguous (LastRankedPairs > 0) -> null (throws, resets to 0) -> unambiguous m1 (0) -> m2 (0)
            var reused = new MergeCoincidentEdges(TJunction(new[] { 0, 1, 2 }, out _, out _, out _)) { MergeDistance = 1e-4 };
            Assert.True(reused.Apply());
            Assert.True(reused.LastRankedPairs > 0);

            reused.Mesh = null;
            Assert.Throws<ArgumentNullException>(() => reused.Apply());
            Assert.Equal(0, reused.LastRankedPairs);

            reused.Mesh = m1;
            reused.MergeDistance = 1e-3;
            Assert.True(reused.Apply());
            Assert.Equal(0, reused.LastRankedPairs);
            Assert.Equal("", Invariance.Difference(ref1, m1));

            reused.Mesh = m2;
            reused.MergeDistance = 1e-3 * 100.0;
            Assert.True(reused.Apply());
            Assert.Equal(0, reused.LastRankedPairs);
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

        // n x n squares of separate triangles in a corner, and one triangle far away: all edges to weld lie in one cell of a
        // grid over the whole scene
        static DMesh3 SmallDetailInLargeScene(int n, bool farTriangle, double scale = 1)
        {
            DMesh3 m = DMesh3.WithoutNormals();
            void Triangle(double ax, double ay, double bx, double by, double cx, double cy) =>
                m.AppendTriangle(m.AppendVertex(scale * new Vector3d(ax, ay, 0)), m.AppendVertex(scale * new Vector3d(bx, by, 0)), m.AppendVertex(scale * new Vector3d(cx, cy, 0)));
            for (int x = 0; x < n; ++x) {
                for (int y = 0; y < n; ++y) {
                    Triangle(x, y, x + 1, y, x + 1, y + 1);
                    Triangle(x, y, x + 1, y + 1, x, y + 1);
                }
            }
            if (farTriangle)
                Triangle(1e6, 1e6, 1e6 + 1, 1e6, 1e6 + 1, 1e6 + 1);
            return m;
        }

        [Theory]
        [InlineData(1.0)]
        [InlineData(1024.0)]
        [InlineData(1.0 / 1024)]
        public void SmallDetailInALargeSceneIsWeldedLikeAlone(double scale)
        {
            DMesh3 scene = SmallDetailInLargeScene(40, true, scale), alone = SmallDetailInLargeScene(40, false, scale);
            foreach (DMesh3 m in new[] { scene, alone }) {
                var weld = new MergeCoincidentEdges(m) { MergeDistance = 1e-4 * scale };
                Assert.True(weld.Apply());
                Assert.Equal(m == scene, weld.SearchRefinements > 0);
            }
            Assert.True(scene.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(41 * 41 + 3, scene.VertexCount);
            Assert.Equal(41 * 41, alone.VertexCount);
            Assert.Equal(4 * 40 + 3, scene.BoundaryEdgeIndices().Count());

            DMesh3 twice = SmallDetailInLargeScene(40, true, scale);
            twice.AppendTriangle(0, 1, 2);
            var duplicates = new RemoveDuplicateTriangles(twice) { VertexTolerance = 1e-4 * scale };
            Assert.True(duplicates.Apply());
            Assert.Equal(1, duplicates.Removed);
            Assert.True(duplicates.SearchRefinements > 0);
        }

        // (a search with cells narrower than the distance would throw)
        [Theory]
        [InlineData(50)]
        [InlineData(-50)]
        public void TheRefinedSearchKeepsToAWideDistance(double distance)
        {
            DMesh3 m = SmallDetailInLargeScene(20, true), n = new DMesh3(m);
            var weld = new MergeCoincidentEdges(m) { MergeDistance = distance };
            weld.Apply();
            var duplicates = new RemoveDuplicateTriangles(n) { VertexTolerance = distance };
            duplicates.Apply();
            Assert.True(weld.SearchRefinements > 0 && duplicates.SearchRefinements > 0);
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
        }

        // Where more than 64 edges lie on one place, they are tried in the order in which the search finds them. Finer cells must not change it
        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void RefinedCellsFindInTheSameOrder(int seed)
        {
            const double radius = 0.05;
            var r = new Random(seed);
            DMesh3 m = SmallDetailInLargeScene(1, true);
            // (the cells asked for are 1e6 / 64 wide and start at the corner: a cluster on a border of them, and one on a border of finer cells only)
            double border = 1000001.0 / 64, finer = 210 * border / 32768;
            for (int i = 0; i < 3000; ++i)
                m.AppendVertex(new Vector3d(i % 2 == 0 ? border : finer, 100, 0) + 0.15 * new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, 0));
            AxisAlignedBox3d bounds = BoundsUtil.Bounds(m);
            PointSetHashtable asked = new PointSetHashtable(m), refined = new PointSetHashtable(m);
            asked.Build(bounds.MaxDim / 64, bounds.Min);
            refined.BuildForBalls(bounds.MaxDim / 64, bounds.Min, radius);
            int[] a = new int[4096], b = new int[4096];
            bool finerCellsGiveAnotherOrder = false;
            foreach (int v in m.VertexIndices()) {
                Assert.True(asked.FindInBall(m.GetVertex(v), radius, a, out int na));
                Assert.True(refined.FindInBall(m.GetVertex(v), radius, b, out int nb));
                finerCellsGiveAnotherOrder |= a.Take(na).SequenceEqual(b.Take(nb)) == false;
                Assert.True(refined.FindInBallInOrder(m.GetVertex(v), radius, b, out nb));
                Assert.Equal(a.Take(na), b.Take(nb));
            }
            Assert.True(finerCellsGiveAnotherOrder);
        }

        // (where the points were taken as the finer cells give them, the first of these meshes was welded differently)
        [Fact]
        public void PlacesWithVeryManyEdgesWeldAsWithoutRefinement()
        {
            for (int seed = 0; seed < 6; ++seed) {
                var r = new Random(seed);
                DMesh3 m = SmallDetailInLargeScene(1, true), sheet = SmallDetailInLargeScene(6, false);
                double border = 1000001.0 / 64;         // (of the cells asked for)
                for (int copy = 0; copy < 36; ++copy)
                    foreach (int t in sheet.TriangleIndices()) {
                        var c = new int[3];
                        for (int j = 0; j < 3; ++j)
                            c[j] = m.AppendVertex(sheet.GetVertex(sheet.GetTriangle(t)[j]) + new Vector3d(border - 3, 100, 0) + 0.04 * new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5));
                        m.AppendTriangle(c[0], c[1], c[2]);
                    }
                var plain = new DMesh3(m);
                var weld = new MergeCoincidentEdges(m) { MergeDistance = 0.05 };
                weld.Apply();
                new MergeCoincidentEdges(plain) { MergeDistance = 0.05, RefineSearch = false }.Apply();
                Assert.True(weld.SearchRefinements > 0);
                Assert.Equal("", Invariance.Difference(plain, m));
            }
        }

        // a negative tolerance works as its size, also where a pair lies on both sides of a border of the finer cells
        [Theory]
        [InlineData(1e-2)]
        [InlineData(-1e-2)]
        public void DuplicatesInACrowdedScene_AreAllFound(double tolerance)
        {
            var r = new Random(1);
            DMesh3 m = DMesh3.WithoutNormals();
            for (int i = 0; i < 3200; ++i) {
                int x = i % 40, y = i / 40 % 40;
                var o = new Vector3d(0.301 * x + 3e-4 * (y * 7919 % 1000), 0.301 * y + 3e-4 * (x * 6421 % 1000), 0) + 5e-3 * new Vector3d(r.NextDouble(), r.NextDouble(), r.NextDouble());
                m.AppendTriangle(m.AppendVertex(o), m.AppendVertex(o + Vector3d.AxisX), m.AppendVertex(o + Vector3d.AxisY));
            }
            m.AppendTriangle(m.AppendVertex(new Vector3d(1e4, 1e4, 0)), m.AppendVertex(new Vector3d(1e4 + 1, 1e4, 0)), m.AppendVertex(new Vector3d(1e4, 1e4 + 1, 0)));
            var duplicates = new RemoveDuplicateTriangles(m) { VertexTolerance = tolerance };
            Assert.True(duplicates.Apply() && duplicates.SearchRefinements > 0);
            Assert.Equal(1600, duplicates.Removed);
        }

        sealed class CountingPoints : IPointSet
        {
            public DMesh3 Mesh;
            public long Reads;
            public int VertexCount => Mesh.VertexCount;
            public int MaxVertexID => Mesh.MaxVertexID;
            public bool HasVertexNormals => false;
            public bool HasVertexColors => false;
            public int Timestamp => Mesh.Timestamp;
            public Vector3d GetVertex(int i) { ++Reads; return Mesh.GetVertex(i); }
            public Vector3f GetVertexNormal(int i) => Vector3f.AxisY;
            public Vector3f GetVertexColor(int i) => Vector3f.One;
            public bool IsVertex(int vID) => Mesh.IsVertex(vID);
            public IEnumerable<int> VertexIndices() => Mesh.VertexIndices();
        }

        [Fact]
        public void CrowdedCellsAreRefinedAndFindTheSamePoints()
        {
            const double radius = 1e-3;
            DMesh3 m = SmallDetailInLargeScene(40, true);
            AxisAlignedBox3d bounds = m.CachedBounds;
            var points = new CountingPoints { Mesh = m };
            PointSetHashtable coarse = new PointSetHashtable(points), refined = new PointSetHashtable(points);
            coarse.Build(bounds.MaxDim / 64, bounds.Min);
            refined.BuildForBalls(bounds.MaxDim / 64, bounds.Min, radius);
            long Reads(PointSetHashtable table, List<string> found) {
                points.Reads = 0;
                int[] buffer = new int[64];
                foreach (int v in m.VertexIndices()) {
                    Assert.True(table.FindInBall(m.GetVertex(v), radius, buffer, out int count));
                    found.Add(string.Join(" ", buffer.Take(count).OrderBy(i => i)));
                }
                return points.Reads;
            }
            List<string> a = new List<string>(), b = new List<string>();
            long before = Reads(coarse, a), after = Reads(refined, b);
            Assert.Equal(a, b);
            Assert.True(before > 9000L * 9000L, $"the scene is not crowded: {before} reads");
            Assert.True(after < 1000L * m.VertexCount, $"{after} reads for {m.VertexCount} points");
        }

        [Fact]
        public void RefinedCellsStayWiderThanTheBall()
        {
            // a ball about as wide as the detail: finer cells would not be allowed for it
            DMesh3 m = SmallDetailInLargeScene(20, true);
            var table = new PointSetHashtable(m);
            table.BuildForBalls(m.CachedBounds.MaxDim / 64, m.CachedBounds.Min, 50);
            int[] buffer = new int[4096];
            Assert.True(table.FindInBall(new Vector3d(10, 10, 0), 50, buffer, out int count));
            Assert.Equal(6 * 400, count);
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
