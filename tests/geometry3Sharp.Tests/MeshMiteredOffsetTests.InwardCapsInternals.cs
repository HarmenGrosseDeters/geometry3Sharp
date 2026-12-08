using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Internal A/B equivalence, trigger-boundary, and mutant-killer tests for #1806 Option C
    /// (<see cref="MeshMiteredOffset.InwardCapsEnabled"/>).
    /// </summary>
    public class MeshMiteredOffsetInwardCapsInternalsTests
    {
        readonly ITestOutputHelper output;
        public MeshMiteredOffsetInwardCapsInternalsTests(ITestOutputHelper output) { this.output = output; }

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

        static double SymmetricVertexHausdorff(DMesh3 a, DMesh3 b)
        {
            var ta = new DMeshAABBTree3(a, autoBuild: true);
            var tb = new DMeshAABBTree3(b, autoBuild: true);
            double maxD = 0;
            foreach (int vid in a.VertexIndices()) {
                tb.FindNearestTriangleByClosestPoint(a.GetVertex(vid), out double dist);
                if (dist > maxD) maxD = dist;
            }
            foreach (int vid in b.VertexIndices()) {
                ta.FindNearestTriangleByClosestPoint(b.GetVertex(vid), out double dist);
                if (dist > maxD) maxD = dist;
            }
            return maxD;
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
            for (int i = 0; i < ta.Count; ++i)
                if (ta[i] != tb[i]) return false;
            return true;
        }

        [Fact]
        public void FlangedNeedleCone16_MatchesLegacyGeneralPath_InVolumeAndHausdorff()
        {
            DMesh3 mesh = FlangedNeedleCone(16);
            double d = 0.05;

            var opOn = new MeshMiteredOffset {
                Mesh = mesh, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = d, InwardCapsEnabled = true
            };
            var opOff = new MeshMiteredOffset {
                Mesh = mesh, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = d, InwardCapsEnabled = false
            };
            Assert.True(opOn.Compute(), opOn.Error);
            Assert.True(opOff.Compute(), opOff.Error);

            Assert.Equal(1, opOn.InwardCapCount);
            Assert.Equal(0, opOn.InwardCapFallbackCount);
            Assert.Equal(0, opOff.InwardCapCount);
            Assert.True(opOn.BooleanPieces * 2 < opOff.BooleanPieces,
                $"expected >= 2x piece reduction, got ON={opOn.BooleanPieces} vs OFF={opOff.BooleanPieces}");

            double vOn = Invariance.Volume(opOn.Result);
            double vOff = Invariance.Volume(opOff.Result);
            double relDiff = Math.Abs(vOn - vOff) / vOff;
            double hausdorff = SymmetricVertexHausdorff(opOn.Result, opOff.Result);
            output.WriteLine($"Flanged(16): pieces {opOff.BooleanPieces} -> {opOn.BooleanPieces}, vol relDiff={relDiff:E2}, hausdorff={hausdorff / d:E2}*d");

            Assert.True(relDiff < 1e-5, $"volume relDiff={relDiff:E2}");
            Assert.True(hausdorff < 2e-3 * d, $"hausdorff={hausdorff / d:E2}*d");
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void TwoNeedlesOnBox12_ReplacesBothCaps_AndMatchesLegacy()
        {
            DMesh3 mesh = TwoNeedlesOnBox(12);
            double d = 0.05;

            var opOn = new MeshMiteredOffset {
                Mesh = mesh, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = d, InwardCapsEnabled = true
            };
            var opOff = new MeshMiteredOffset {
                Mesh = mesh, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = d, InwardCapsEnabled = false
            };
            Assert.True(opOn.Compute(), opOn.Error);
            Assert.True(opOff.Compute(), opOff.Error);

            Assert.Equal(2, opOn.InwardCapCount);
            Assert.Equal(0, opOn.InwardCapFallbackCount);
            Assert.True(opOn.BooleanPieces < opOff.BooleanPieces,
                $"expected piece reduction, got ON={opOn.BooleanPieces} vs OFF={opOff.BooleanPieces}");

            double relDiff = Math.Abs(Invariance.Volume(opOn.Result) - Invariance.Volume(opOff.Result)) / Invariance.Volume(opOff.Result);
            double hausdorff = SymmetricVertexHausdorff(opOn.Result, opOff.Result);
            Assert.True(relDiff < 1e-5, $"volume relDiff={relDiff:E2}");
            Assert.True(hausdorff < 2e-3 * d, $"hausdorff={hausdorff / d:E2}*d");
        }

        [Fact]
        public void FullyConsumedSpike12_EmptyInnerInset_ReplacesCap_AndMatchesLegacy()
        {
            DMesh3 mesh = FlangedNeedleCone(12, topRadius: 0.005f, baseRadius: 0.08f, height: 1.5f);
            double d = 0.05;

            var opOn = new MeshMiteredOffset {
                Mesh = mesh, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = d, InwardCapsEnabled = true
            };
            var opOff = new MeshMiteredOffset {
                Mesh = mesh, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = d, InwardCapsEnabled = false
            };
            Assert.True(opOn.Compute(), opOn.Error);
            Assert.True(opOff.Compute(), opOff.Error);

            Assert.Equal(1, opOn.InwardCapCount);
            Assert.Equal(0, opOn.InwardCapFallbackCount);
            double relDiff = Math.Abs(Invariance.Volume(opOn.Result) - Invariance.Volume(opOff.Result)) / Invariance.Volume(opOff.Result);
            double hausdorff = SymmetricVertexHausdorff(opOn.Result, opOff.Result);
            Assert.True(relDiff < 1e-5, $"volume relDiff={relDiff:E2}");
            Assert.True(hausdorff < 2e-3 * d, $"hausdorff={hausdorff / d:E2}*d");
        }

        [Fact]
        public void BluntConeAndLBracket_DoNotTriggerInwardCaps_BitIdenticalToLegacy()
        {
            // Blunt flanged cone (topRadius = 0.20, d = 0.05): low prism overlap -> must stay untouched bit-for-bit.
            DMesh3 blunt = FlangedNeedleCone(24, topRadius: 0.20f);
            var bOn = new MeshMiteredOffset {
                Mesh = blunt, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.05, InwardCapsEnabled = true
            };
            var bOff = new MeshMiteredOffset {
                Mesh = blunt, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.05, InwardCapsEnabled = false
            };
            Assert.True(bOn.Compute(), bOn.Error);
            Assert.True(bOff.Compute(), bOff.Error);
            Assert.Equal(0, bOn.InwardCapCount);
            Assert.Equal(0, bOn.InwardCapFallbackCount);
            Assert.True(SameMeshBitForBit(bOn.Result, bOff.Result), "blunt control must be bit-identical to legacy");

            // Non-convex L-bracket: must stay untouched bit-for-bit.
            var b1 = DegenerateFamilies.Box(new Vector3d(0, 0, 0), new Vector3d(2, 1, 1));
            var b2 = DegenerateFamilies.Box(new Vector3d(0, 0, 0), new Vector3d(1, 2, 1));
            var eb = new ExactMeshBoolean(b1, b2, ExactMeshBoolean.Operations.Union);
            Assert.True(eb.Compute() && eb.Status == ExactMeshBoolean.BooleanStatus.Success);
            DMesh3 lBracket = eb.Result;

            var lOn = new MeshMiteredOffset {
                Mesh = lBracket, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.1, InwardCapsEnabled = true
            };
            var lOff = new MeshMiteredOffset {
                Mesh = lBracket, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.1, InwardCapsEnabled = false
            };
            Assert.True(lOn.Compute(), lOn.Error);
            Assert.True(lOff.Compute(), lOff.Error);
            Assert.Equal(0, lOn.InwardCapCount);
            Assert.True(SameMeshBitForBit(lOn.Result, lOff.Result), "L-bracket must be bit-identical to legacy");
        }

        // Mutant killer on InwardCapMinClusterPatches == 12 boundary:
        // 10 slices -> 11 distinct patches in cap (below 12 -> 0 caps); 11 slices -> 12 distinct patches (== 12 -> 1 cap).
        [Fact]
        public void ClusterThresholdBoundary_11Vs12Patches()
        {
            DMesh3 cone10 = FlangedNeedleCone(10); // 10 lateral + 1 top = 11 patches
            var op10 = new MeshMiteredOffset {
                Mesh = cone10, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.05
            };
            Assert.True(op10.Compute(), op10.Error);
            Assert.Equal(0, op10.InwardCapCount);

            DMesh3 cone11 = FlangedNeedleCone(11); // 11 lateral + 1 top = 12 patches
            var op11 = new MeshMiteredOffset {
                Mesh = cone11, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.05
            };
            Assert.True(op11.Compute(), op11.Error);
            Assert.Equal(1, op11.InwardCapCount);
            Assert.Equal(0, op11.InwardCapFallbackCount);
        }

        // Mutant killer on Step 7 external_interference guard:
        // Place a separate solid overhang bar hovering 0.005 (0.10*d < 0.25*d outward margin) above the needle tip.
        // Without the Step 7 external-interference check, capA (+0.25*d outward) would chop into the overhang bar.
        [Fact]
        public void ExternalOverhangWithinOutwardMargin_FailsClosedAndFallsBackCleanly()
        {
            DMesh3 baseNeedle = FlangedNeedleCone(14);
            // Attach a vertical pillar on the side of the flange + horizontal bridge hovering 0.005 above the needle tip (y=3.005..3.305).
            var pillar = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(1.2, 1.5, 0), new Vector3d(0.2, 1.805, 0.3))
            }.Generate().MakeDMesh();
            var bridge = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(0.6, 3.155, 0), new Vector3d(0.8, 0.15, 0.3))
            }.Generate().MakeDMesh();
            var u1 = new ExactMeshBoolean(baseNeedle, pillar, ExactMeshBoolean.Operations.Union);
            Assert.True(u1.Compute() && u1.Status == ExactMeshBoolean.BooleanStatus.Success, u1.Error);
            var u2 = new ExactMeshBoolean(u1.Result, bridge, ExactMeshBoolean.Operations.Union);
            Assert.True(u2.Compute() && u2.Status == ExactMeshBoolean.BooleanStatus.Success, u2.Error);
            DMesh3 mesh = u2.Result;

            double d = 0.05;
            var opOn = new MeshMiteredOffset {
                Mesh = mesh, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = d, InwardCapsEnabled = true
            };
            var opOff = new MeshMiteredOffset {
                Mesh = mesh, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = d, InwardCapsEnabled = false
            };
            Assert.True(opOn.Compute(), opOn.Error);
            Assert.True(opOff.Compute(), opOff.Error);

            Assert.Equal(0, opOn.InwardCapCount);
            Assert.True(opOn.InwardCapFallbackCount >= 1, "expected cap candidate to fall back on external overhang");
            Assert.Equal("external_interference", opOn.InwardCapLastFallbackReason);
            Assert.True(SameMeshBitForBit(opOn.Result, opOff.Result), "fallback must match legacy bit-for-bit");
        }

        [Fact]
        public void ReuseResetsInwardCapDiagnostics()
        {
            DMesh3 needle = FlangedNeedleCone(14);
            DMesh3 blunt = FlangedNeedleCone(14, topRadius: 0.25f);
            var op = new MeshMiteredOffset {
                Mesh = needle, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.05
            };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(1, op.InwardCapCount);

            op.Mesh = blunt;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(0, op.InwardCapCount);
            Assert.Equal(0, op.InwardCapFallbackCount);
            Assert.Equal("", op.InwardCapLastFallbackReason);
        }
    }
}
