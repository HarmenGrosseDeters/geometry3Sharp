using System;
using System.Collections.Generic;
using System.Security.Cryptography;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for the "exact.gate" phase accounting of ExactResolveMaxPairs in MeshRobustRepair.resolve_exactly (#2359):
    ///   - records "exact.gate" when the gate passes and when it rejects ("too many self-intersections"),
    ///   - omits "exact.gate" when ExactResolveMaxPairs &lt;= 0 while keeping the output bit-identical,
    ///   - clears and repopulates on reuse and holds across Similarity.All() frames (2^k frames bit-identical).
    /// </summary>
    public class MeshRobustRepairExactGatePhaseTests
    {
        static DMesh3 MakeIntersectingBoxes()
        {
            DMesh3 a = new TrivialBox3Generator() {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1.0, 1.0, 1.0))
            }.Generate().MakeDMesh();
            DMesh3 b = new TrivialBox3Generator() {
                Box = new Box3d(new Vector3d(0.75, 0.25, 0.25), new Vector3d(1.0, 1.0, 1.0))
            }.Generate().MakeDMesh();
            MeshEditor.Append(a, b);
            return a;
        }

        [Fact]
        public void ExactGatePhase_RecordedOnPassAndClearedOnReuse()
        {
            DMesh3 m1 = MakeIntersectingBoxes();
            var repair = new MeshRobustRepair(m1) {
                SkipSolidifyForTests = true,
                AlphaWrapFallback = false,
            };
            Assert.True(repair.Apply());
            Assert.True(repair.UsedExactResolve);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh, true));
            Assert.True(repair.PhaseMilliseconds.ContainsKey("exact.gate"));
            Assert.True(repair.PhaseMilliseconds["exact.gate"] >= 0);
            Assert.True(repair.PhaseMilliseconds.ContainsKey("exact.resolve"));
            string firstHash = HashMesh(repair.Mesh);

            // Reuse on a fresh intersecting mesh clears stale PhaseMilliseconds and reproduces bit-identically
            repair.Mesh = MakeIntersectingBoxes();
            Assert.True(repair.Apply());
            Assert.True(repair.UsedExactResolve);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh, true));
            Assert.True(repair.PhaseMilliseconds.ContainsKey("exact.gate"));
            Assert.True(repair.PhaseMilliseconds["exact.gate"] >= 0);
            Assert.Equal(firstHash, HashMesh(repair.Mesh));

            // Reuse with gate disabled proves stale "exact.gate" key is cleared on Apply()
            repair.Mesh = MakeIntersectingBoxes();
            repair.ExactResolveMaxPairs = 0;
            Assert.True(repair.Apply());
            Assert.True(repair.UsedExactResolve);
            Assert.False(repair.PhaseMilliseconds.ContainsKey("exact.gate"));
            Assert.Equal(firstHash, HashMesh(repair.Mesh));
        }

        [Fact]
        public void ExactGatePhase_RecordedOnRejectBeforeResolve()
        {
            DMesh3 m = MakeIntersectingBoxes();
            var repair = new MeshRobustRepair(m) {
                ExactResolveMaxPairs = 1,
                SkipSolidifyForTests = true,
                AlphaWrapFallback = false,
            };
            Assert.False(repair.Apply());
            Assert.False(repair.UsedExactResolve);
            Assert.Equal("too many self-intersections", repair.ExactResolveReason);
            Assert.True(repair.PhaseMilliseconds.ContainsKey("exact.gate"));
            Assert.True(repair.PhaseMilliseconds["exact.gate"] >= 0);
            Assert.False(repair.PhaseMilliseconds.ContainsKey("exact.resolve"));
        }

        [Fact]
        public void ExactGatePhase_OmittedWhenDisabledAndResultBitIdentical()
        {
            var withGate = new MeshRobustRepair(MakeIntersectingBoxes()) {
                SkipSolidifyForTests = true,
                AlphaWrapFallback = false,
            };
            var withoutGate = new MeshRobustRepair(MakeIntersectingBoxes()) {
                ExactResolveMaxPairs = 0,
                SkipSolidifyForTests = true,
                AlphaWrapFallback = false,
            };
            Assert.True(withGate.Apply());
            Assert.True(withoutGate.Apply());
            Assert.True(withGate.UsedExactResolve);
            Assert.True(withoutGate.UsedExactResolve);
            Assert.True(withGate.PhaseMilliseconds.ContainsKey("exact.gate"));
            Assert.False(withoutGate.PhaseMilliseconds.ContainsKey("exact.gate"));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(withoutGate.Mesh, true));
            Assert.Equal(HashMesh(withGate.Mesh), HashMesh(withoutGate.Mesh));
        }

        [Fact]
        public void ExactGatePhase_SimilarityInvariance()
        {
            DMesh3 baseMesh = MakeIntersectingBoxes();
            var idRepair = new MeshRobustRepair(new DMesh3(baseMesh)) {
                SkipSolidifyForTests = true,
                AlphaWrapFallback = false,
            };
            Assert.True(idRepair.Apply());
            string idHash = HashMesh(idRepair.Mesh);
            int exactFrames = 0;

            foreach (Similarity sim in Similarity.All()) {
                DMesh3 moved = new DMesh3(baseMesh);
                MeshTransforms.PerVertexTransform(moved, sim.Apply);
                var r = new MeshRobustRepair(moved) {
                    SkipSolidifyForTests = true,
                    AlphaWrapFallback = false,
                };
                Assert.True(r.Apply(), sim.Name);
                Assert.True(r.UsedExactResolve, sim.Name);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
                Assert.True(r.PhaseMilliseconds.ContainsKey("exact.gate"), sim.Name);
                Assert.True(r.PhaseMilliseconds["exact.gate"] >= 0, sim.Name);
                if (sim.IsExact) {
                    exactFrames++;
                    DMesh3 unmoved = new DMesh3(r.Mesh);
                    MeshTransforms.PerVertexTransform(unmoved, p => sim.Inverse(p));
                    Assert.Equal(idHash, HashMesh(unmoved));
                }
            }
            Assert.True(exactFrames >= 3);
        }

        [Fact]
        public void ExactGatePhase_SubPhasesSumWithinExactTotal_AndKillsZeroGateMutant()
        {
            // Pass path: gate ran (ExactResolvePrecomputedSelfPairsUsed == 1), all exact.* sub-phases are present
            // and non-negative, and their sum is <= the enclosing "exact" phase (monotonic Stopwatch truncation).
            var pass = new MeshRobustRepair(MakeIntersectingBoxes()) {
                SkipSolidifyForTests = true,
                AlphaWrapFallback = false,
            };
            Assert.True(pass.Apply());
            Assert.True(pass.UsedExactResolve);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(pass.Mesh, true));
            Assert.Equal(1, pass.ExactResolveRoundsUsed);
            Assert.Equal(1, pass.ExactResolvePrecomputedSelfPairsUsed);
            long passExact = require_phase(pass.PhaseMilliseconds, "exact");
            long passSubSum = require_phase(pass.PhaseMilliseconds, "exact.orient")
                + require_phase(pass.PhaseMilliseconds, "exact.closed")
                + require_phase(pass.PhaseMilliseconds, "exact.gate")
                + require_phase(pass.PhaseMilliseconds, "exact.resolve")
                + require_phase(pass.PhaseMilliseconds, "exact.check")
                + require_phase(pass.PhaseMilliseconds, "exact.volume");
            Assert.True(passSubSum <= passExact,
                $"exact.* sub-phases ({passSubSum} ms) exceeded exact total ({passExact} ms)");

            // Reject path: dense intersecting boxes run serially with ExactResolveMaxPairs just below the mesh's
            // actual pair count so exact.gate traverses nearly the whole tree. Structural checks verify the gate
            // ran and rejected before resolve, every pre-resolve sub-phase is present and non-negative, resolve
            // sub-phases are absent, exact.gate > 0 (kills add_phase("exact.gate", 0), M3 from #2376; shared-runner
            // load can only increase elapsed time, never make it 0), and the sub-phase sum is <= the "exact" total
            // without any flaky wall-clock gap upper bound (#2462).
            DMesh3 dense = MakeDenseIntersectingBoxes(edgeVertices: 20);
            int totalPairs = MeshRepairMetrics.SelfIntersections(dense);
            Assert.True(totalPairs > 10);
            var reject = new MeshRobustRepair(dense) {
                RepairF = (x) => new DMesh3(x),
                ExactResolveMaxPairs = totalPairs - 1,
                SkipSolidifyForTests = true,
                AlphaWrapFallback = false,
            };
            bool prevSerial = gParallel.SerialOnThisThread;
            bool rejOk;
            try {
                gParallel.SerialOnThisThread = true;
                rejOk = reject.Apply();
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
            }
            Assert.False(rejOk);
            Assert.False(reject.UsedExactResolve);
            Assert.Equal("too many self-intersections", reject.ExactResolveReason);
            Assert.Equal(0, reject.ExactResolveRoundsUsed);
            Assert.Equal(0, reject.ExactResolvePrecomputedSelfPairsUsed);

            long rejExact = require_phase(reject.PhaseMilliseconds, "exact");
            long rejOrient = require_phase(reject.PhaseMilliseconds, "exact.orient");
            long rejClosed = require_phase(reject.PhaseMilliseconds, "exact.closed");
            long rejGate = require_phase(reject.PhaseMilliseconds, "exact.gate");
            Assert.False(reject.PhaseMilliseconds.ContainsKey("exact.resolve"));
            Assert.False(reject.PhaseMilliseconds.ContainsKey("exact.check"));
            Assert.False(reject.PhaseMilliseconds.ContainsKey("exact.volume"));

            Assert.True(rejGate > 0, $"Expected exact.gate > 0 ms on serial dense reject mesh, got {rejGate} ms (exact={rejExact} ms)");
            long rejSubSum = rejOrient + rejClosed + rejGate;
            Assert.True(rejSubSum <= rejExact,
                $"reject exact.* sub-phases ({rejSubSum} ms) exceeded exact total ({rejExact} ms)");
        }

        static long require_phase(Dictionary<string, long> phases, string key)
        {
            Assert.True(phases.TryGetValue(key, out long ms), $"Missing expected phase '{key}'");
            Assert.True(ms >= 0, $"Phase '{key}' must be non-negative, got {ms} ms");
            return ms;
        }

        static DMesh3 MakeDenseIntersectingBoxes(int edgeVertices)
        {
            DMesh3 a = new GridBox3Generator() {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1.0, 1.0, 1.0)),
                EdgeVertices = edgeVertices
            }.Generate().MakeDMesh();
            DMesh3 b = new GridBox3Generator() {
                Box = new Box3d(new Vector3d(0.4, 0.2, 0.3), new Vector3d(1.0, 1.0, 1.0)),
                EdgeVertices = edgeVertices
            }.Generate().MakeDMesh();
            MeshEditor.Append(a, b);
            return a;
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
