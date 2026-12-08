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
