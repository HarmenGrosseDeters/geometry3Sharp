using System;
using System.Collections.Generic;
using System.Threading;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Public-API tests for #1806 Option C: local convex-cap hollow-shell replacement for non-convex needle tips
    /// in <see cref="MeshMiteredOffset.OffsetModes.Inward"/> mode.
    /// Uses only public API so tests compile on master (where the MaxPieces needle tests fail with BudgetExceeded).
    /// </summary>
    public class MeshMiteredOffsetInwardCapsTests
    {
        readonly ITestOutputHelper output;
        public MeshMiteredOffsetInwardCapsTests(ITestOutputHelper output) { this.output = output; }

        static DMesh3 FlangedNeedleCone(int slices, float topRadius = 0.01f, float baseRadius = 1.0f, float height = 3.0f)
        {
            var cone = new CappedCylinderGenerator {
                BaseRadius = baseRadius, TopRadius = topRadius, Height = height, Slices = slices
            }.Generate().MakeDMesh();
            var slab = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(0, -0.15, 0), new Vector3d(1.4, 0.35, 1.4))
            }.Generate().MakeDMesh();
            var eb = new ExactMeshBoolean(cone, slab, ExactMeshBoolean.Operations.Union);
            Assert.True(eb.Compute() && eb.Status == ExactMeshBoolean.BooleanStatus.Success, eb.Error);
            return eb.Result;
        }

        static DMesh3 SphereWithNeedle(int slices)
        {
            var sphere = new Sphere3Generator_NormalizedCube { Radius = 1.2, EdgeVertices = 4 }.Generate().MakeDMesh();
            var cone = new CappedCylinderGenerator {
                BaseRadius = 0.6f, TopRadius = 0.01f, Height = 2.8f, Slices = slices
            }.Generate().MakeDMesh();
            MeshTransforms.Translate(cone, new Vector3d(0, 0.8, 0));
            var eb = new ExactMeshBoolean(sphere, cone, ExactMeshBoolean.Operations.Union);
            Assert.True(eb.Compute() && eb.Status == ExactMeshBoolean.BooleanStatus.Success, eb.Error);
            return eb.Result;
        }

        static DMesh3 TwoNeedlesOnBox(int slices)
        {
            var box = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(0, -0.25, 0), new Vector3d(2.2, 0.45, 1.0))
            }.Generate().MakeDMesh();
            var c1 = new CappedCylinderGenerator {
                BaseRadius = 0.65f, TopRadius = 0.01f, Height = 2.6f, Slices = slices
            }.Generate().MakeDMesh();
            MeshTransforms.Translate(c1, new Vector3d(-1.0, 0.0, 0));
            var c2 = new CappedCylinderGenerator {
                BaseRadius = 0.65f, TopRadius = 0.01f, Height = 2.6f, Slices = slices
            }.Generate().MakeDMesh();
            MeshTransforms.Translate(c2, new Vector3d(1.0, 0.0, 0));
            var u1 = new ExactMeshBoolean(box, c1, ExactMeshBoolean.Operations.Union);
            Assert.True(u1.Compute() && u1.Status == ExactMeshBoolean.BooleanStatus.Success, u1.Error);
            var u2 = new ExactMeshBoolean(u1.Result, c2, ExactMeshBoolean.Operations.Union);
            Assert.True(u2.Compute() && u2.Status == ExactMeshBoolean.BooleanStatus.Success, u2.Error);
            return u2.Result;
        }

        static void AssertCleanInset(DMesh3 res, DMesh3 input, double d, string label)
        {
            Assert.NotNull(res);
            Assert.True(res.TriangleCount > 0, label + ": empty result");
            Assert.True(res.IsClosed(), label + ": not closed");
            foreach (int vid in res.VertexIndices())
                Assert.True(res.GetVertex(vid).IsFinite, label + ": non-finite vertex");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(res, checkSelfIntersections: true));
            double vIn = Invariance.Volume(input);
            double vOut = Invariance.Volume(res);
            Assert.True(vOut > 0 && vOut < vIn, $"{label}: unexpected volume {vOut} vs input {vIn}");

            var tree = new DMeshAABBTree3(input, autoBuild: true);
            foreach (int vid in res.VertexIndices()) {
                Vector3d p = res.GetVertex(vid);
                tree.FindNearestTriangleByClosestPoint(p, out double dist);
                Assert.True(dist >= 0.90 * d - 1e-6 * d, $"{label}: vertex too close to input ({dist / d:F4}*d)");
            }
        }

        static DMesh3 PermuteMesh(DMesh3 src, int seed)
        {
            var rng = new Random(seed);
            var verts = new List<Vector3d>(src.VertexCount);
            var vidToIdx = new Dictionary<int, int>(src.VertexCount);
            foreach (int vid in src.VertexIndices()) {
                vidToIdx[vid] = verts.Count;
                verts.Add(src.GetVertex(vid));
            }
            var vPerm = new int[verts.Count];
            for (int i = 0; i < vPerm.Length; ++i) vPerm[i] = i;
            for (int i = vPerm.Length - 1; i > 0; --i) {
                int j = rng.Next(i + 1);
                int tmp = vPerm[i]; vPerm[i] = vPerm[j]; vPerm[j] = tmp;
            }
            var invV = new int[vPerm.Length];
            for (int i = 0; i < vPerm.Length; ++i) invV[vPerm[i]] = i;

            var tris = new List<Index3i>(src.TriangleCount);
            foreach (int tid in src.TriangleIndices()) {
                Index3i t = src.GetTriangle(tid);
                int a = invV[vidToIdx[t.a]], b = invV[vidToIdx[t.b]], c = invV[vidToIdx[t.c]];
                int rot = rng.Next(3);
                if (rot == 1) { int tmp = a; a = b; b = c; c = tmp; }
                else if (rot == 2) { int tmp = c; c = b; b = a; a = tmp; }
                tris.Add(new Index3i(a, b, c));
            }
            for (int i = tris.Count - 1; i > 0; --i) {
                int j = rng.Next(i + 1);
                Index3i tmp = tris[i]; tris[i] = tris[j]; tris[j] = tmp;
            }

            var dst = new DMesh3();
            for (int i = 0; i < vPerm.Length; ++i) dst.AppendVertex(verts[vPerm[i]]);
            for (int i = 0; i < tris.Count; ++i) dst.AppendTriangle(tris[i]);
            return dst;
        }

        static bool SameMeshBitForBit(DMesh3 a, DMesh3 b)
        {
            if (a == null || b == null) return false;
            if (a.VertexCount != b.VertexCount || a.TriangleCount != b.TriangleCount) return false;
            var va = new List<Vector3d>(a.VertexCount);
            foreach (int vid in a.VertexIndices()) va.Add(a.GetVertex(vid));
            var vb = new List<Vector3d>(b.VertexCount);
            foreach (int vid in b.VertexIndices()) vb.Add(b.GetVertex(vid));
            for (int i = 0; i < va.Count; ++i) {
                if (BitConverter.DoubleToInt64Bits(va[i].x) != BitConverter.DoubleToInt64Bits(vb[i].x)
                    || BitConverter.DoubleToInt64Bits(va[i].y) != BitConverter.DoubleToInt64Bits(vb[i].y)
                    || BitConverter.DoubleToInt64Bits(va[i].z) != BitConverter.DoubleToInt64Bits(vb[i].z))
                    return false;
            }
            var ta = new List<Index3i>(a.TriangleCount);
            foreach (int tid in a.TriangleIndices()) ta.Add(a.GetTriangle(tid));
            var tb = new List<Index3i>(b.TriangleCount);
            foreach (int tid in b.TriangleIndices()) tb.Add(b.GetTriangle(tid));
            for (int i = 0; i < ta.Count; ++i) {
                if (ta[i] != tb[i]) return false;
            }
            return true;
        }

        // On master, FlangedNeedleCone(24) produces 169,528 pieces (BudgetExceeded at MaxPieces = 80,000).
        [Fact]
        public void FlangedNeedleCone24_Inward_SucceedsUnderMaxPiecesBudget()
        {
            DMesh3 mesh = FlangedNeedleCone(24);
            var op = new MeshMiteredOffset {
                Mesh = mesh,
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = 0.05,
                MaxPieces = 80_000
            };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
            AssertCleanInset(op.Result, mesh, 0.05, "FlangedNeedleCone(24)");
            double vol = Invariance.Volume(op.Result);
            Assert.InRange(vol, 6.641543 * (1 - 1e-4), 6.641543 * (1 + 1e-4));
        }

        // On master, FlangedNeedleCone(32) produces 387,086 pieces (~13-20 s, BudgetExceeded at MaxPieces = 100,000).
        [Fact]
        public void FlangedNeedleCone32_Inward_SucceedsUnderMaxPiecesBudget()
        {
            DMesh3 mesh = FlangedNeedleCone(32);
            var op = new MeshMiteredOffset {
                Mesh = mesh,
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = 0.05,
                MaxPieces = 100_000
            };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
            AssertCleanInset(op.Result, mesh, 0.05, "FlangedNeedleCone(32)");
            double vol = Invariance.Volume(op.Result);
            Assert.InRange(vol, 6.654317 * (1 - 1e-4), 6.654317 * (1 + 1e-4));
        }

        [Fact]
        public void SphereWithNeedle16_Inward_ProducesCleanInset()
        {
            DMesh3 sph = SphereWithNeedle(16);
            var opSph = new MeshMiteredOffset {
                Mesh = sph,
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = 0.05,
                MaxPieces = 150_000
            };
            Assert.True(opSph.Compute(), "SphereWithNeedle: " + opSph.Error);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, opSph.Status);
            AssertCleanInset(opSph.Result, sph, 0.05, "SphereWithNeedle(16)");
        }

        [Fact]
        public void TwoNeedlesOnBox14_Inward_ProducesCleanInset()
        {
            DMesh3 two = TwoNeedlesOnBox(14);
            var opTwo = new MeshMiteredOffset {
                Mesh = two,
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = 0.05,
                MaxPieces = 100_000
            };
            Assert.True(opTwo.Compute(), "TwoNeedlesOnBox: " + opTwo.Error);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, opTwo.Status);
            AssertCleanInset(opTwo.Result, two, 0.05, "TwoNeedlesOnBox(14)");
        }

        [Fact]
        public void FullyConsumedSpike16_Inward_ProducesCleanInset()
        {
            DMesh3 spike = FlangedNeedleCone(16, topRadius: 0.005f, baseRadius: 0.08f, height: 1.5f);
            var opSpike = new MeshMiteredOffset {
                Mesh = spike,
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = 0.05,
                MaxPieces = 100_000
            };
            Assert.True(opSpike.Compute(), "FullyConsumedSpike: " + opSpike.Error);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, opSpike.Status);
            AssertCleanInset(opSpike.Result, spike, 0.05, "FullyConsumedSpike(16)");
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void FlangedNeedleCone12_Inward_Similarities_Pow2BitIdentical_AllFramesSameSolid()
        {
            DMesh3 baseMesh = FlangedNeedleCone(12);
            double d = 0.05;
            var baseOp = new MeshMiteredOffset {
                Mesh = baseMesh,
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = d,
                MaxPieces = 80_000
            };
            Assert.True(baseOp.Compute(), baseOp.Error);
            double baseVol = Invariance.Volume(baseOp.Result);

            // Exact 2^k scaling bit-identity (both up and down).
            foreach (int exp in new[] { -6, 6 }) {
                double s = ExactPoint3.ScaleB(1.0, exp);
                DMesh3 scaled = new DMesh3(baseMesh);
                foreach (int vid in scaled.VertexIndices())
                    scaled.SetVertex(vid, scaled.GetVertex(vid) * s);
                var opS = new MeshMiteredOffset {
                    Mesh = scaled,
                    Mode = MeshMiteredOffset.OffsetModes.Inward,
                    Distance = d * s,
                    MaxPieces = 80_000
                };
                Assert.True(opS.Compute(), $"scale 2^{exp}: " + opS.Error);
                Assert.Equal(baseOp.Result.VertexCount, opS.Result.VertexCount);
                Assert.Equal(baseOp.Result.TriangleCount, opS.Result.TriangleCount);
                foreach (int vid in baseOp.Result.VertexIndices()) {
                    Vector3d expected = baseOp.Result.GetVertex(vid) * s;
                    Vector3d actual = opS.Result.GetVertex(vid);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(expected.x), BitConverter.DoubleToInt64Bits(actual.x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(expected.y), BitConverter.DoubleToInt64Bits(actual.y));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(expected.z), BitConverter.DoubleToInt64Bits(actual.z));
                }
            }

            // Full Similarity.All() invariance (translations, arbitrary rotations, scales, reflections).
            foreach (var sim in Similarity.All()) {
                DMesh3 tr = Invariance.Transformed(baseMesh, sim);
                double dTr = sim.ApplyLength(d);
                var opTr = new MeshMiteredOffset {
                    Mesh = tr,
                    Mode = MeshMiteredOffset.OffsetModes.Inward,
                    Distance = dTr
                };
                Assert.True(opTr.Compute(), $"frame {sim.Name}: " + opTr.Error);
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, opTr.Status);
                AssertCleanInset(opTr.Result, tr, dTr, "frame " + sim.Name);
                double volMapped = Invariance.Volume(Invariance.MappedBack(opTr.Result, sim));
                double relErr = Math.Abs(volMapped - baseVol) / baseVol;
                Assert.True(relErr < 1e-4, $"frame {sim.Name}: volume relErr={relErr:E2}");
            }
        }

        [Fact]
        public void FlangedNeedleCone12_Inward_PermutationInvariance()
        {
            DMesh3 needle = FlangedNeedleCone(12);
            DMesh3 perm = PermuteMesh(needle, seed: 42);
            double d = 0.05;

            var op1 = new MeshMiteredOffset { Mesh = needle, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = d, MaxPieces = 80_000 };
            var op2 = new MeshMiteredOffset { Mesh = perm, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = d, MaxPieces = 80_000 };
            Assert.True(op1.Compute(), op1.Error);
            Assert.True(op2.Compute(), op2.Error);
            AssertCleanInset(op2.Result, perm, d, "permuted");
            double relErr = Math.Abs(Invariance.Volume(op2.Result) - Invariance.Volume(op1.Result)) / Invariance.Volume(op1.Result);
            Assert.True(relErr < 1e-5, $"permuted volume relErr={relErr:E2}");
        }

        [Fact]
        public void FlangedNeedleCone12_Inward_Reuse_Determinism_AndPostCancelRecovery()
        {
            DMesh3 needle = FlangedNeedleCone(12);
            DMesh3 blunt = FlangedNeedleCone(12, topRadius: 0.25f);
            double d = 0.05;

            var op = new MeshMiteredOffset {
                Mesh = needle,
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = d,
                MaxPieces = 80_000
            };

            // Run 1: needle
            Assert.True(op.Compute(), op.Error);
            DMesh3 res1 = op.Result;
            AssertCleanInset(res1, needle, d, "run1");

            // Run 2: reuse on blunt mesh
            op.Mesh = blunt;
            Assert.True(op.Compute(), op.Error);
            AssertCleanInset(op.Result, blunt, d, "blunt reuse");

            // Run 3: pre-cancelled token on needle
            using (var cts = new CancellationTokenSource()) {
                cts.Cancel();
                op.Mesh = needle;
                op.Cancellation = cts.Token;
                Assert.False(op.Compute());
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Cancelled, op.Status);
                Assert.Null(op.Result);
            }

            // Run 4: post-cancel recovery on needle must be bit-identical to run 1 (determinism + reuse).
            op.Cancellation = CancellationToken.None;
            op.Mesh = needle;
            Assert.True(op.Compute(), op.Error);
            Assert.True(SameMeshBitForBit(res1, op.Result), "post-cancel reuse run must be bit-identical to run 1");
        }
    }
}
