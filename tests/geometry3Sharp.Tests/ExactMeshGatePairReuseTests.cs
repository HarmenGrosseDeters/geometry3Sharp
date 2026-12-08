using System;
using System.Collections.Generic;
using System.Security.Cryptography;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for #2359 Step 3: reusing the ExactResolveMaxPairs gate's pair list G(m) inside ExactMeshBoolean /
    /// ExactMeshArrangement on Round 0 (bit-identical output to the unguided self-join).
    /// Covers welded meshes, unwelded coincident vertices (strict superset U(m) &lt; G(m)), hub stars,
    /// coplanar/usedLinear meshes, multi-round (round &gt; 0), ExactResolveMaxPairs = 0 and boundary k / k-1,
    /// Similarity.All(), reuse (Compute twice on one instance), and every mutant-killing guard (ReferenceEquals,
    /// round == 0, +1 early-stop limit, touch_only / degenerate / culled filter, ti &lt; ui normalisation and dedup).
    /// </summary>
    public class ExactMeshGatePairReuseTests
    {
        static DMesh3 MakeCrossingBoxes()
        {
            DMesh3 a = new TrivialBox3Generator() {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1.0, 1.0, 1.0))
            }.Generate().MakeDMesh();
            DMesh3 b = new TrivialBox3Generator() {
                Box = new Box3d(new Vector3d(0.4, 0.2, 0.3), new Vector3d(1.0, 1.0, 1.0))
            }.Generate().MakeDMesh();
            MeshEditor.Append(a, b);
            return a;
        }

        static DMesh3 ExplodeVertices(DMesh3 src)
        {
            var dst = new DMesh3();
            foreach (int tid in src.TriangleIndices()) {
                Index3i t = src.GetTriangle(tid);
                int a = dst.AppendVertex(src.GetVertex(t.a));
                int b = dst.AppendVertex(src.GetVertex(t.b));
                int c = dst.AppendVertex(src.GetVertex(t.c));
                dst.AppendTriangle(a, b, c);
            }
            return dst;
        }

        // Closed bipyramid with N radial segments (> MeshRepairMetrics.DefaultHubDegree = 64), intersected by a box.
        static DMesh3 MakeHubStarWithCrossingBox(int segments = 80)
        {
            var m = new DMesh3();
            int top = m.AppendVertex(new Vector3d(0.0, 0.0, 1.0));
            int bot = m.AppendVertex(new Vector3d(0.0, 0.0, -1.0));
            int[] ring = new int[segments];
            for (int i = 0; i < segments; ++i) {
                double ang = 2.0 * Math.PI * i / segments;
                ring[i] = m.AppendVertex(new Vector3d(Math.Cos(ang), Math.Sin(ang), 0.0));
            }
            for (int i = 0; i < segments; ++i) {
                int j = (i + 1) % segments;
                m.AppendTriangle(top, ring[i], ring[j]);
                m.AppendTriangle(bot, ring[j], ring[i]);
            }
            DMesh3 box = new TrivialBox3Generator() {
                Box = new Box3d(new Vector3d(0.3, 0.1, 0.0), new Vector3d(0.8, 0.8, 0.8))
            }.Generate().MakeDMesh();
            MeshEditor.Append(m, box);
            return m;
        }

        // Closed cylinder with 100-segment flat fan caps (vertex degree 100 on each cap plane, so mean t >= default
        // LinearProxyCostRatio = 100 triggers Stage 5 UsedLinearCoplanarPairs under default settings), intersected by
        // a closed box sharing the top cap plane z = 1 and cutting into the cylinder interior.
        static DMesh3 MakeCoplanarCylinderAndBox(int segments = 100)
        {
            var m = new DMesh3();
            int topCenter = m.AppendVertex(new Vector3d(0.0, 0.0, 1.0));
            int botCenter = m.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int[] topRing = new int[segments];
            int[] botRing = new int[segments];
            for (int i = 0; i < segments; ++i) {
                double ang = 2.0 * Math.PI * i / segments;
                double x = Math.Cos(ang), y = Math.Sin(ang);
                topRing[i] = m.AppendVertex(new Vector3d(x, y, 1.0));
                botRing[i] = m.AppendVertex(new Vector3d(x, y, 0.0));
            }
            for (int i = 0; i < segments; ++i) {
                int j = (i + 1) % segments;
                m.AppendTriangle(topCenter, topRing[i], topRing[j]);
                m.AppendTriangle(botCenter, botRing[j], botRing[i]);
                m.AppendTriangle(botRing[i], botRing[j], topRing[j]);
                m.AppendTriangle(botRing[i], topRing[j], topRing[i]);
            }
            DMesh3 b = new TrivialBox3Generator() {
                Box = new Box3d(new Vector3d(0.4, 0.2, 0.6), new Vector3d(0.5, 0.5, 0.4))
            }.Generate().MakeDMesh();
            MeshEditor.Append(m, b);
            return m;
        }

        static DMesh3 MakeNearlyCoincidentBoxes(int seed, int n)
        {
            var rnd = new Random(seed);
            var m = new DMesh3();
            var c = new Vector3d(0.5, 0.5, 0.5);
            for (int i = 0; i < n; ++i) {
                rnd.NextDouble(); rnd.NextDouble(); rnd.NextDouble();
                DMesh3 p = new TrivialBox3Generator() { Box = new Box3d(c, new Vector3d(0.3, 0.2, 0.25)) }.Generate().MakeDMesh();
                var axis = new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5).Normalized;
                MeshTransforms.Rotate(p, c, Quaterniond.AxisAngleD(axis, Math.Pow(10, -2 - 5 * rnd.NextDouble())));
                MeshTransforms.Translate(p, Math.Pow(10, -3 - 6 * rnd.NextDouble()) * axis);
                MeshEditor.Append(m, p);
            }
            return m;
        }

        [Fact]
        public void PrecomputedSelfPairs_WeldedMesh_BitIdentical_SelfJoinAndCandidates()
        {
            DMesh3 m = MakeCrossingBoxes();
            List<Index2i> gatePairs = MeshRepairMetrics.SelfIntersectionPairsAtMost(m, 50000);
            Assert.True(gatePairs.Count > 0);

            var withoutPre = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                AllowOpenMeshes = true
            };
            var withPre = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                AllowOpenMeshes = true,
                PrecomputedSelfPairs = new IReadOnlyList<Index2i>[] { gatePairs, null }
            };
            Assert.True(withoutPre.Compute());
            Assert.True(withPre.Compute());
            Assert.Equal(0, withoutPre.ArrangementUsedPrecomputedSelfPairs);
            Assert.Equal(1, withPre.ArrangementUsedPrecomputedSelfPairs);
            Assert.Equal(withoutPre.SelfIntersectingPairs, withPre.SelfIntersectingPairs);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(withPre.Result, true));
            Assert.Equal(HashMesh(withoutPre.Result), HashMesh(withPre.Result));

            // Also verify ExactMeshArrangement directly for both SelfJoin = true and SelfJoin = false.
            foreach (bool selfJoin in new[] { true, false }) {
                var refArr = new ExactMeshArrangement(new List<DMesh3> { m, new DMesh3() }) {
                    SelfIntersections = true,
                    SelfJoin = selfJoin,
                    KeepCandidatePairs = true
                };
                refArr.Compute();
                var preArr = new ExactMeshArrangement(new List<DMesh3> { m, new DMesh3() }) {
                    SelfIntersections = true,
                    SelfJoin = selfJoin,
                    KeepCandidatePairs = true,
                    PrecomputedSelfPairs = new IReadOnlyList<Index2i>[] { gatePairs, null }
                };
                preArr.Compute();
                Assert.Equal(1, preArr.UsedPrecomputedSelfPairs);
                Assert.Equal(refArr.SelfIntersectingPairs, preArr.SelfIntersectingPairs);
                Assert.Equal(refArr.CandidatePairs, preArr.CandidatePairs);
                Assert.Equal(SortedSet(refArr.CandidatePairList), SortedSet(preArr.CandidatePairList));
            }
        }

        [Fact]
        public void PrecomputedSelfPairs_UnweldedCoincidentVertices_FiltersTouchOnlyAndBitIdentical()
        {
            // Exploding vertices gives every triangle unique raw vertex IDs while keeping positions identical.
            // MeshRepairMetrics sees raw IDs so adjacent triangles enter G(m) (strict superset U(m) < G(m));
            // ExactMeshArrangement must filter them via touch_only to recover U(m) exactly.
            DMesh3 m = ExplodeVertices(MakeCrossingBoxes());
            List<Index2i> gatePairs = MeshRepairMetrics.SelfIntersectionPairsAtMost(m, 50000);

            var withoutPre = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                AllowOpenMeshes = true
            };
            var withPre = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                AllowOpenMeshes = true,
                PrecomputedSelfPairs = new IReadOnlyList<Index2i>[] { gatePairs, null }
            };
            Assert.True(withoutPre.Compute());
            Assert.True(withPre.Compute());
            Assert.True(gatePairs.Count > withoutPre.SelfIntersectingPairs,
                $"Expected strict superset G(m) > U(m), got {gatePairs.Count} vs {withoutPre.SelfIntersectingPairs}");
            Assert.Equal(1, withPre.ArrangementUsedPrecomputedSelfPairs);
            Assert.Equal(withoutPre.SelfIntersectingPairs, withPre.SelfIntersectingPairs);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(withPre.Result, true));
            Assert.Equal(HashMesh(withoutPre.Result), HashMesh(withPre.Result));
        }

        [Fact]
        public void PrecomputedSelfPairs_HubStarMesh_BitIdentical()
        {
            DMesh3 m = MakeHubStarWithCrossingBox(80);
            List<Index2i> gatePairs = MeshRepairMetrics.SelfIntersectionPairsAtMost(m, 50000);
            Assert.True(MeshRepairMetrics.LastJoinHubs >= 2, $"Expected hub_join, got LastJoinHubs={MeshRepairMetrics.LastJoinHubs}");
            Assert.True(gatePairs.Count > 0);

            var withoutPre = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                AllowOpenMeshes = true
            };
            var withPre = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                AllowOpenMeshes = true,
                PrecomputedSelfPairs = new IReadOnlyList<Index2i>[] { gatePairs, null }
            };
            Assert.True(withoutPre.Compute());
            Assert.True(withPre.Compute());
            Assert.Equal(1, withPre.ArrangementUsedPrecomputedSelfPairs);
            Assert.Equal(withoutPre.SelfIntersectingPairs, withPre.SelfIntersectingPairs);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(withPre.Result, true));
            Assert.Equal(HashMesh(withoutPre.Result), HashMesh(withPre.Result));

            // End-to-end through MeshRobustRepair (gate on vs gate off).
            var rGate = new MeshRobustRepair(new DMesh3(m)) {
                RepairF = (x) => new DMesh3(x),
                SkipSolidifyForTests = true,
                AlphaWrapFallback = false
            };
            var rNoGate = new MeshRobustRepair(new DMesh3(m)) {
                RepairF = (x) => new DMesh3(x),
                ExactResolveMaxPairs = 0,
                SkipSolidifyForTests = true,
                AlphaWrapFallback = false
            };
            Assert.True(rGate.Apply());
            Assert.True(rNoGate.Apply());
            Assert.True(rGate.UsedExactResolve);
            Assert.Equal(1, rGate.ExactResolvePrecomputedSelfPairsUsed);
            Assert.Equal(0, rNoGate.ExactResolvePrecomputedSelfPairsUsed);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(rGate.Mesh, true));
            Assert.Equal(HashMesh(rNoGate.Mesh), HashMesh(rGate.Mesh));
        }

        [Fact]
        public void PrecomputedSelfPairs_CoplanarUsedLinearMesh_BitIdentical()
        {
            DMesh3 m = MakeCoplanarCylinderAndBox(100);
            List<Index2i> gatePairs = MeshRepairMetrics.SelfIntersectionPairsAtMost(m, 50000);
            Assert.True(gatePairs.Count > 0);

            // Confirm the unguided arrangement actually takes the Stage 5 LinearCoplanarPairs path on this mesh.
            var arrWithout = new ExactMeshArrangement(new List<DMesh3> { m, new DMesh3() }) {
                SelfIntersections = true,
                RegionClipping = true,
                LinearCoplanarPairs = true
            };
            arrWithout.Compute();
            Assert.True(arrWithout.UsedLinearCoplanarPairs, "Expected reference run to trigger LinearCoplanarPairs");

            var arrWith = new ExactMeshArrangement(new List<DMesh3> { m, new DMesh3() }) {
                SelfIntersections = true,
                RegionClipping = true,
                LinearCoplanarPairs = true,
                PrecomputedSelfPairs = new IReadOnlyList<Index2i>[] { gatePairs, null }
            };
            arrWith.Compute();
            Assert.Equal(1, arrWith.UsedPrecomputedSelfPairs);
            Assert.False(arrWith.UsedLinearCoplanarPairs);
            Assert.Equal(arrWithout.SelfIntersectingPairs, arrWith.SelfIntersectingPairs);

            // Full boolean bit-identity.
            var bWithout = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                AllowOpenMeshes = true
            };
            var bWith = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                AllowOpenMeshes = true,
                PrecomputedSelfPairs = new IReadOnlyList<Index2i>[] { gatePairs, null }
            };
            Assert.True(bWithout.Compute());
            Assert.True(bWith.Compute());
            Assert.Equal(1, bWith.ArrangementUsedPrecomputedSelfPairs);
            Assert.Equal(bWithout.SelfIntersectingPairs, bWith.SelfIntersectingPairs);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(bWith.Result, true));
            Assert.Equal(HashMesh(bWithout.Result), HashMesh(bWith.Result));
        }

        [Fact]
        public void GatePairReuse_MultiRound_RoundGreaterThanZero_BitIdentical()
        {
            // NearlyCoincidentBoxes(22, 9) with reduced rounding budget takes >= 2 exact resolve rounds
            // (10000 since #2402 / #2380 b2, matching MeshRobustRepairTests).
            // Reusing Round 0's gatePairs on Round 1 would pass stale triangle IDs and miss Round 1's intersections.
            DMesh3 m1 = MakeNearlyCoincidentBoxes(22, 9);
            DMesh3 m2 = new DMesh3(m1);

            var withGate = new MeshRobustRepair(m1) {
                RepairF = (x) => new DMesh3(x),
                AlphaWrapFallback = false,
                SkipSolidifyForTests = true,
                RoundingMaxPairTests = 10000
            };
            var withoutGate = new MeshRobustRepair(m2) {
                RepairF = (x) => new DMesh3(x),
                ExactResolveMaxPairs = 0,
                AlphaWrapFallback = false,
                SkipSolidifyForTests = true,
                RoundingMaxPairTests = 10000
            };
            Assert.True(withGate.Apply(), withGate.ExactResolveReason);
            Assert.True(withoutGate.Apply(), withoutGate.ExactResolveReason);
            Assert.True(withGate.UsedExactResolve);
            Assert.True(withGate.ExactResolveRoundsUsed >= 2, $"Expected >= 2 rounds, got {withGate.ExactResolveRoundsUsed}");
            Assert.Equal(withoutGate.ExactResolveRoundsUsed, withGate.ExactResolveRoundsUsed);
            // Round 0 only: count is 1 even when multiple resolve rounds run (kills wrong-index M7 and round > 0 reuse).
            Assert.Equal(1, withGate.ExactResolvePrecomputedSelfPairsUsed);
            Assert.Equal(0, withoutGate.ExactResolvePrecomputedSelfPairsUsed);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(withGate.Mesh, true));
            Assert.Equal(HashMesh(withoutGate.Mesh), HashMesh(withGate.Mesh));
        }

        [Fact]
        public void GatePairReuse_ExactResolveMaxPairsZeroAndBoundary_KillsLimitMutant()
        {
            DMesh3 m = MakeCrossingBoxes();
            List<Index2i> allPairs = MeshRepairMetrics.SelfIntersectionPairs(m);
            int k = allPairs.Count;
            Assert.True(k >= 2);

            // Boundary of SelfIntersectionPairsAtMost (+1 early-stop limit, int.MaxValue wraparound, and limit = 0):
            // at limit = k, must return all k pairs; at limit = k - 1 (run serially so parallel tasks cannot overshoot),
            // must return > k - 1 (specifically k); int.MaxValue and int.MaxValue - 1 must return all k pairs.
            List<Index2i> atLimit = MeshRepairMetrics.SelfIntersectionPairsAtMost(m, k);
            List<Index2i> atMax = MeshRepairMetrics.SelfIntersectionPairsAtMost(m, int.MaxValue);
            List<Index2i> atMaxMinus1 = MeshRepairMetrics.SelfIntersectionPairsAtMost(m, int.MaxValue - 1);
            List<Index2i> atZero = MeshRepairMetrics.SelfIntersectionPairsAtMost(m, 0);
            Assert.Equal(k, atLimit.Count);
            Assert.Equal(allPairs, atLimit);
            Assert.Equal(allPairs, atMax);
            Assert.Equal(allPairs, atMaxMinus1);
            Assert.True(atZero.Count >= 1);

            bool prevSerial = gParallel.SerialOnThisThread;
            List<Index2i> belowLimit;
            try {
                gParallel.SerialOnThisThread = true;
                belowLimit = MeshRepairMetrics.SelfIntersectionPairsAtMost(m, k - 1);
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
            }
            Assert.True(belowLimit.Count > k - 1, $"Expected > {k - 1}, got {belowLimit.Count}");

            // Repair at ExactResolveMaxPairs = 0, k, and default 50000: all succeed, clean, bit-identical.
            var rZero = new MeshRobustRepair(new DMesh3(m)) {
                RepairF = (x) => new DMesh3(x),
                ExactResolveMaxPairs = 0,
                SkipSolidifyForTests = true,
                AlphaWrapFallback = false
            };
            var rExact = new MeshRobustRepair(new DMesh3(m)) {
                RepairF = (x) => new DMesh3(x),
                ExactResolveMaxPairs = k,
                SkipSolidifyForTests = true,
                AlphaWrapFallback = false
            };
            var rDefault = new MeshRobustRepair(new DMesh3(m)) {
                RepairF = (x) => new DMesh3(x),
                SkipSolidifyForTests = true,
                AlphaWrapFallback = false
            };
            Assert.True(rZero.Apply());
            Assert.True(rExact.Apply());
            Assert.True(rDefault.Apply());
            Assert.Equal(0, rZero.ExactResolvePrecomputedSelfPairsUsed);
            Assert.Equal(1, rExact.ExactResolvePrecomputedSelfPairsUsed);
            Assert.Equal(1, rDefault.ExactResolvePrecomputedSelfPairsUsed);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(rExact.Mesh, true));
            string hZero = HashMesh(rZero.Mesh);
            Assert.Equal(hZero, HashMesh(rExact.Mesh));
            Assert.Equal(hZero, HashMesh(rDefault.Mesh));

            // Reuse on one MeshRobustRepair instance resets ExactResolvePrecomputedSelfPairsUsed when gate is disabled.
            rDefault.Mesh = new DMesh3(m);
            rDefault.ExactResolveMaxPairs = 0;
            Assert.True(rDefault.Apply());
            Assert.Equal(0, rDefault.ExactResolvePrecomputedSelfPairsUsed);
            Assert.Equal(hZero, HashMesh(rDefault.Mesh));

            // Repair at ExactResolveMaxPairs = k - 1: must reject at the gate.
            var rReject = new MeshRobustRepair(new DMesh3(m)) {
                RepairF = (x) => new DMesh3(x),
                ExactResolveMaxPairs = k - 1,
                SkipSolidifyForTests = true,
                AlphaWrapFallback = false
            };
            Assert.False(rReject.Apply());
            Assert.False(rReject.UsedExactResolve);
            Assert.Equal("too many self-intersections", rReject.ExactResolveReason);
        }

        [Fact]
        public void GatePairReuse_SimilarityInvariance_AllFrames()
        {
            DMesh3 baseMesh = MakeCrossingBoxes();
            var idRef = new MeshRobustRepair(new DMesh3(baseMesh)) {
                RepairF = (x) => new DMesh3(x),
                SkipSolidifyForTests = true,
                AlphaWrapFallback = false
            };
            Assert.True(idRef.Apply());
            string idHash = HashMesh(idRef.Mesh);
            int exactFrames = 0;

            foreach (Similarity sim in Similarity.All()) {
                DMesh3 moved = new DMesh3(baseMesh);
                MeshTransforms.PerVertexTransform(moved, sim.Apply);

                var withGate = new MeshRobustRepair(new DMesh3(moved)) {
                    RepairF = (x) => new DMesh3(x),
                    SkipSolidifyForTests = true,
                    AlphaWrapFallback = false
                };
                var withoutGate = new MeshRobustRepair(new DMesh3(moved)) {
                    RepairF = (x) => new DMesh3(x),
                    ExactResolveMaxPairs = 0,
                    SkipSolidifyForTests = true,
                    AlphaWrapFallback = false
                };
                Assert.True(withGate.Apply(), sim.Name);
                Assert.True(withoutGate.Apply(), sim.Name);
                Assert.True(withGate.UsedExactResolve, sim.Name);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(withGate.Mesh, true));
                Assert.Equal(HashMesh(withoutGate.Mesh), HashMesh(withGate.Mesh));

                if (sim.IsExact) {
                    exactFrames++;
                    DMesh3 unmoved = new DMesh3(withGate.Mesh);
                    MeshTransforms.PerVertexTransform(unmoved, p => sim.Inverse(p));
                    Assert.Equal(idHash, HashMesh(unmoved));
                }
            }
            Assert.True(exactFrames >= 3);
        }

        [Fact]
        public void PrecomputedSelfPairs_ReuseComputeTwiceOnOneInstance_BitIdentical()
        {
            DMesh3 m = MakeCrossingBoxes();
            List<Index2i> gatePairs = MeshRepairMetrics.SelfIntersectionPairsAtMost(m, 50000);

            var op = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                AllowOpenMeshes = true,
                PrecomputedSelfPairs = new IReadOnlyList<Index2i>[] { gatePairs, null }
            };
            Assert.True(op.Compute());
            Assert.Equal(1, op.ArrangementUsedPrecomputedSelfPairs);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, true));
            string h1 = HashMesh(op.Result);
            int si1 = op.SelfIntersectingPairs;

            // Second Compute() on the same instance must reuse cleanly and match bit for bit.
            Assert.True(op.Compute());
            Assert.Equal(1, op.ArrangementUsedPrecomputedSelfPairs);
            Assert.Equal(si1, op.SelfIntersectingPairs);
            Assert.Equal(h1, HashMesh(op.Result));

            // Third Compute() after clearing PrecomputedSelfPairs must reset the diagnostic and stay bit-identical.
            op.PrecomputedSelfPairs = null;
            Assert.True(op.Compute());
            Assert.Equal(0, op.ArrangementUsedPrecomputedSelfPairs);
            Assert.Equal(si1, op.SelfIntersectingPairs);
            Assert.Equal(h1, HashMesh(op.Result));

            // Serial vs parallel determinism with PrecomputedSelfPairs.
            bool prevSerial = gParallel.SerialOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                var serialOp = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                    AllowOpenMeshes = true,
                    PrecomputedSelfPairs = new IReadOnlyList<Index2i>[] { gatePairs, null }
                };
                Assert.True(serialOp.Compute());
                Assert.Equal(1, serialOp.ArrangementUsedPrecomputedSelfPairs);
                Assert.Equal(h1, HashMesh(serialOp.Result));
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
            }

            // ExactMeshArrangement reuse: early cancellation before find_intersections must clear UsedPrecomputedSelfPairs,
            // and SkipSelfPairs takes precedence over PrecomputedSelfPairs.
            var arr = new ExactMeshArrangement(new List<DMesh3> { m, new DMesh3() }) {
                SelfIntersections = true,
                PrecomputedSelfPairs = new IReadOnlyList<Index2i>[] { gatePairs, null }
            };
            arr.Compute();
            Assert.Equal(1, arr.UsedPrecomputedSelfPairs);
            using (var cts = new System.Threading.CancellationTokenSource()) {
                cts.Cancel();
                arr.Cancellation = cts.Token;
                arr.Compute();
                Assert.Equal(0, arr.UsedPrecomputedSelfPairs);
            }
            arr.Cancellation = default(System.Threading.CancellationToken);
            arr.SkipSelfPairs = new[] { true, false };
            arr.Compute();
            Assert.Equal(0, arr.UsedPrecomputedSelfPairs);
            Assert.Equal(1, arr.SkippedSelfJoins);
            Assert.Equal(0, arr.SelfIntersectingPairs);
        }

        [Fact]
        public void PrecomputedSelfPairs_ReferenceEqualsGuard_DropsPairsWhenPrepareReorients()
        {
            // Flip one triangle so prepare_input calls oriented() and replaces inputs[0] with a new copy != Source.
            // Supplying an empty PrecomputedSelfPairs list simulates stale pairs for the un-prepared mesh:
            // with the ReferenceEquals guard, ExactMeshBoolean drops them and finds every self-intersection.
            DMesh3 m = MakeCrossingBoxes();
            m.ReverseTriOrientation(0);

            var withoutPre = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                Orientation = ExactMeshBoolean.OrientationModes.AreaMajority,
                AllowOpenMeshes = true
            };
            var withGuard = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                Orientation = ExactMeshBoolean.OrientationModes.AreaMajority,
                AllowOpenMeshes = true,
                PrecomputedSelfPairs = new IReadOnlyList<Index2i>[] { new List<Index2i>(), null }
            };
            Assert.True(withoutPre.Compute());
            Assert.True(withGuard.Compute());
            Assert.True(withGuard.ReorientedTriangles > 0, "Expected prepare_input to reorient into a copy");
            Assert.Equal(0, withGuard.ArrangementUsedPrecomputedSelfPairs);
            Assert.True(withGuard.SelfIntersectingPairs > 0);
            Assert.Equal(withoutPre.SelfIntersectingPairs, withGuard.SelfIntersectingPairs);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(withGuard.Result, true));
            Assert.Equal(HashMesh(withoutPre.Result), HashMesh(withGuard.Result));
        }

        [Fact]
        public void PrecomputedSelfPairs_NormalizationDedupDegenerateAndCulledFilters()
        {
            // (a) Non-compact mesh (deleted tid 0 shifts every tid != arrangement index), normalization (ti < ui),
            // deduplication, self-pairs, deleted tids, and symmetric out-of-range IDs.
            var m = new DMesh3();
            int dummy0 = m.AppendVertex(new Vector3d(-10.0, -10.0, -10.0));
            int dummy1 = m.AppendVertex(new Vector3d(-9.0, -10.0, -10.0));
            int dummy2 = m.AppendVertex(new Vector3d(-10.0, -9.0, -10.0));
            int removedTid = m.AppendTriangle(dummy0, dummy1, dummy2);
            MeshEditor.Append(m, MakeCrossingBoxes());
            m.RemoveTriangle(removedTid);
            Assert.False(m.IsTriangle(removedTid));

            List<Index2i> gatePairs = MeshRepairMetrics.SelfIntersectionPairs(m);
            Assert.True(gatePairs.Count > 0);
            int firstLiveTid = gatePairs[0].a;
            var dirty = new List<Index2i>();
            dirty.Add(new Index2i(-1, firstLiveTid));
            dirty.Add(new Index2i(firstLiveTid, -1));
            dirty.Add(new Index2i(m.MaxTriangleID, firstLiveTid));
            dirty.Add(new Index2i(firstLiveTid, m.MaxTriangleID + 5));
            dirty.Add(new Index2i(removedTid, firstLiveTid));
            dirty.Add(new Index2i(firstLiveTid, removedTid));
            // Interleave passes so duplicates are non-adjacent in the input (kills dropping SortByKey, M13).
            foreach (Index2i pr in gatePairs)
                dirty.Add(new Index2i(pr.b, pr.a)); // reversed (ti > ui)
            for (int i = gatePairs.Count - 1; i >= 0; --i)
                dirty.Add(new Index2i(gatePairs[i].a, gatePairs[i].b)); // non-adjacent forward duplicate of reversed
            foreach (Index2i pr in gatePairs) {
                dirty.Add(new Index2i(pr.a, pr.b)); // non-adjacent exact duplicate
                dirty.Add(new Index2i(pr.a, pr.a)); // self-pair (ti == ui)
            }

            var refArr = new ExactMeshArrangement(new List<DMesh3> { m, new DMesh3() }) {
                SelfIntersections = true,
                KeepCandidatePairs = true
            };
            refArr.Compute();
            var dirtyArr = new ExactMeshArrangement(new List<DMesh3> { m, new DMesh3() }) {
                SelfIntersections = true,
                KeepCandidatePairs = true,
                PrecomputedSelfPairs = new IReadOnlyList<Index2i>[] { dirty, null }
            };
            dirtyArr.Compute();
            Assert.Equal(1, dirtyArr.UsedPrecomputedSelfPairs);
            Assert.Equal(refArr.SelfIntersectingPairs, dirtyArr.SelfIntersectingPairs);
            Assert.Equal(refArr.CandidatePairs, dirtyArr.CandidatePairs);
            foreach (long key in dirtyArr.CandidatePairList) {
                int ti = (int)(key >> 32), ui = (int)(key & 0xFFFFFFFF);
                Assert.True(ti < ui, $"Expected normalized ti < ui, got ({ti}, {ui})");
            }
            Assert.Equal(SortedSet(refArr.CandidatePairList), SortedSet(dirtyArr.CandidatePairList));

            var bRef = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) { AllowOpenMeshes = true };
            var bDirty = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                AllowOpenMeshes = true,
                PrecomputedSelfPairs = new IReadOnlyList<Index2i>[] { dirty, null }
            };
            Assert.True(bRef.Compute());
            Assert.True(bDirty.Compute());
            Assert.Equal(HashMesh(bRef.Result), HashMesh(bDirty.Result));

            // (b) Degenerate triangle filter on BOTH ti and ui: place one piercing collinear triangle BEFORE the
            // crossing boxes (tid 0 -> ti is degenerate after ti < ui) and one AFTER them (ui is degenerate).
            var mDeg = new DMesh3();
            int f0 = mDeg.AppendVertex(new Vector3d(0.25, 0.25, -0.5));
            int f1 = mDeg.AppendVertex(new Vector3d(0.25, 0.25, 1.5));
            int f2 = mDeg.AppendVertex(new Vector3d(0.25, 0.25, 0.5));
            int degFirst = mDeg.AppendTriangle(f0, f1, f2);
            MeshEditor.Append(mDeg, MakeCrossingBoxes());
            int l0 = mDeg.AppendVertex(new Vector3d(0.75, 0.75, -0.5));
            int l1 = mDeg.AppendVertex(new Vector3d(0.75, 0.75, 1.5));
            int l2 = mDeg.AppendVertex(new Vector3d(0.75, 0.75, 0.5));
            int degLast = mDeg.AppendTriangle(l0, l1, l2);
            var withDegPairs = new List<Index2i>(MeshRepairMetrics.SelfIntersectionPairs(mDeg));
            foreach (int tid in mDeg.TriangleIndices()) {
                if (tid != degFirst && tid != degLast) {
                    withDegPairs.Add(new Index2i(degFirst, tid)); // ti degenerate
                    withDegPairs.Add(new Index2i(tid, degLast));  // ui degenerate
                }
            }

            var degRef = new ExactMeshArrangement(new List<DMesh3> { mDeg, new DMesh3() }) {
                SelfIntersections = true,
                KeepCandidatePairs = true
            };
            degRef.Compute();
            var degPre = new ExactMeshArrangement(new List<DMesh3> { mDeg, new DMesh3() }) {
                SelfIntersections = true,
                KeepCandidatePairs = true,
                PrecomputedSelfPairs = new IReadOnlyList<Index2i>[] { withDegPairs, null }
            };
            degPre.Compute();
            Assert.Equal(1, degPre.UsedPrecomputedSelfPairs);
            Assert.Equal(degRef.SelfIntersectingPairs, degPre.SelfIntersectingPairs);
            Assert.Equal(degRef.CandidatePairs, degPre.CandidatePairs);

            // (c) Culled triangle filter on BOTH Culled[ti] and Culled[ui]:
            // Difference(A, B) with CullOutsideA = true where B has farBefore (culled, low tids), a long bridge box
            // overlapping A and piercing both far boxes (not culled, mid tids), and farAfter (culled, high tids).
            // Pairs (farBefore, bridge) have Culled[ti]=true, Culled[ui]=false; pairs (bridge, farAfter) have
            // Culled[ti]=false, Culled[ui]=true. Dropping either half leaks intersections.
            DMesh3 boxA = new TrivialBox3Generator() {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1.0, 1.0, 1.0))
            }.Generate().MakeDMesh();
            DMesh3 boxB = new TrivialBox3Generator() {
                Box = new Box3d(new Vector3d(10.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5))
            }.Generate().MakeDMesh(); // farBefore: x in [10, 11], misses A -> culled
            DMesh3 bridge = new TrivialBox3Generator() {
                Box = new Box3d(new Vector3d(6.25, 0.5, 0.5), new Vector3d(5.75, 0.3, 0.3))
            }.Generate().MakeDMesh(); // bridge: x in [0.5, 12], meets A -> NOT culled, pierces both far boxes
            DMesh3 farAfter = new TrivialBox3Generator() {
                Box = new Box3d(new Vector3d(10.5, 0.6, 0.6), new Vector3d(0.5, 0.5, 0.5))
            }.Generate().MakeDMesh(); // farAfter: x in [10, 11], misses A -> culled
            MeshEditor.Append(boxB, bridge);
            MeshEditor.Append(boxB, farAfter);
            List<Index2i> bPairs = MeshRepairMetrics.SelfIntersectionPairs(boxB);
            Assert.True(bPairs.Count > 0);

            var diffRef = new ExactMeshBoolean(boxA, boxB, ExactMeshBoolean.Operations.Difference) {
                CullOutsideA = true,
                ArrangementLinearCoplanarPairs = false
            };
            var diffPre = new ExactMeshBoolean(boxA, boxB, ExactMeshBoolean.Operations.Difference) {
                CullOutsideA = true,
                ArrangementLinearCoplanarPairs = false,
                PrecomputedSelfPairs = new IReadOnlyList<Index2i>[] { null, bPairs }
            };
            Assert.True(diffRef.Compute());
            Assert.True(diffPre.Compute());
            Assert.Equal(1, diffPre.ArrangementUsedPrecomputedSelfPairs);
            Assert.Equal(0, diffRef.SelfIntersectingPairs);
            Assert.Equal(0, diffPre.SelfIntersectingPairs);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(diffPre.Result, true));
            Assert.Equal(HashMesh(diffRef.Result), HashMesh(diffPre.Result));
        }

        static List<long> SortedSet(List<long> list)
        {
            var copy = new List<long>(list);
            copy.Sort();
            return copy;
        }

        static string HashMesh(DMesh3 mesh)
        {
            var compacted = new DMesh3(mesh, true);
            using (var sha = SHA256.Create()) {
                var bytes = new List<byte>(compacted.VertexCount * 24 + compacted.TriangleCount * 12);
                foreach (int vid in compacted.VertexIndices()) {
                    Vector3d v = compacted.GetVertex(vid);
                    bytes.AddRange(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(v.x)));
                    bytes.AddRange(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(v.y)));
                    bytes.AddRange(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(v.z)));
                }
                foreach (int tid in compacted.TriangleIndices()) {
                    Index3i t = compacted.GetTriangle(tid);
                    bytes.AddRange(BitConverter.GetBytes(t.a));
                    bytes.AddRange(BitConverter.GetBytes(t.b));
                    bytes.AddRange(BitConverter.GetBytes(t.c));
                }
                return BitConverter.ToString(sha.ComputeHash(bytes.ToArray())).Replace("-", "");
            }
        }
    }
}
