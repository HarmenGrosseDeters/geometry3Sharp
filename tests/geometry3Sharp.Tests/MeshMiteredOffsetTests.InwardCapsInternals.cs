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
            Assert.True(op.InwardCapWorkCount > 0);

            op.Mesh = blunt;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(0, op.InwardCapCount);
            Assert.Equal(0, op.InwardCapFallbackCount);
            Assert.Equal("", op.InwardCapLastFallbackReason);
        }

        // Regression test for review Needed #1: a mushroom/umbrella cap whose convex component includes a flat
        // downward-facing underside ring (n . axis = -1) overhanging a narrower stem. Without the upward-plane guard,
        // the shifted underside plane slices horizontally through the entire stem. Must fail closed and match legacy.
        [Fact]
        public void MushroomCapWithDownwardUnderside_FailsClosedAndMatchesLegacyBitForBit()
        {
            var cap = new CappedCylinderGenerator {
                BaseRadius = 1.0f, TopRadius = 0.01f, Height = 3.0f, Slices = 12
            }.Generate().MakeDMesh();
            // Narrower stem attached under the cap's bottom face (y = -1.2..0.05, radius 0.5 < cap base 1.0),
            // creating a reflex undercut ring at r = 0.5, y = 0 while leaving the cap's flat underside r in [0.5, 1.0] in K.
            var stem = new CappedCylinderGenerator {
                BaseRadius = 0.5f, TopRadius = 0.5f, Height = 1.25f, Slices = 12
            }.Generate().MakeDMesh();
            MeshTransforms.Translate(stem, new Vector3d(0, -1.2, 0));
            var eb = new ExactMeshBoolean(cap, stem, ExactMeshBoolean.Operations.Union);
            Assert.True(eb.Compute() && eb.Status == ExactMeshBoolean.BooleanStatus.Success, eb.Error);
            DMesh3 mushroom = eb.Result;

            double d = 0.05;
            var opOn = new MeshMiteredOffset {
                Mesh = mushroom, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = d, InwardCapsEnabled = true
            };
            var opOff = new MeshMiteredOffset {
                Mesh = mushroom, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = d, InwardCapsEnabled = false
            };
            Assert.True(opOn.Compute(), opOn.Error);
            Assert.True(opOff.Compute(), opOff.Error);

            Assert.Equal(0, opOn.InwardCapCount);
            Assert.True(opOn.InwardCapFallbackCount >= 1);
            Assert.Equal("downward_cap_plane", opOn.InwardCapLastFallbackReason);
            Assert.True(SameMeshBitForBit(opOn.Result, opOff.Result), "downward-plane mushroom cap must fall back bit-identically");
        }

        // Kills M4 (withinTau quad-diagonal linking), M7 (near-coplanar plane merging), and verifies extreme 2^k scales
        // (Class 2) fire InwardCaps cleanly without silent fallback.
        [Fact]
        [Trait("Category", "Slow")]
        public void FramesAndExtremePow2Scales_FireInwardCapsWithoutFallback()
        {
            DMesh3 baseMesh = FlangedNeedleCone(12);
            double d = 0.05;

            var baseOp = new MeshMiteredOffset { Mesh = baseMesh, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = d };
            Assert.True(baseOp.Compute(), baseOp.Error);
            Assert.Equal(1, baseOp.InwardCapCount);
            Assert.Equal(0, baseOp.InwardCapFallbackCount);
            double baseVol = Invariance.Volume(baseOp.Result);

            foreach (string frameName in new[] { "rotated", "utm", "rotated, scale 1e-3, utm" }) {
                Similarity sim = Similarity.ByName(frameName);
                DMesh3 tr = Invariance.Transformed(baseMesh, sim);
                var op = new MeshMiteredOffset {
                    Mesh = tr, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = sim.ApplyLength(d)
                };
                Assert.True(op.Compute(), $"{frameName}: " + op.Error);
                Assert.Equal(1, op.InwardCapCount);
                Assert.Equal(0, op.InwardCapFallbackCount);
                double volMapped = Invariance.Volume(Invariance.MappedBack(op.Result, sim));
                double relErr = Math.Abs(volMapped - baseVol) / baseVol;
                Assert.True(relErr < 1e-4, $"{frameName}: vol relErr={relErr:E2}");
            }

            // Extreme 2^k scales (2^-300 and 2^+300): exact scale bit-identity with InwardCapCount == 1.
            foreach (int exp in new[] { -300, 300 }) {
                double s = ExactPoint3.ScaleB(1.0, exp);
                DMesh3 scaled = new DMesh3(baseMesh);
                foreach (int vid in scaled.VertexIndices())
                    scaled.SetVertex(vid, scaled.GetVertex(vid) * s);
                var opS = new MeshMiteredOffset {
                    Mesh = scaled, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = d * s
                };
                Assert.True(opS.Compute(), $"scale 2^{exp}: " + opS.Error);
                Assert.Equal(1, opS.InwardCapCount);
                Assert.Equal(0, opS.InwardCapFallbackCount);
                Assert.Equal(baseOp.Result.VertexCount, opS.Result.VertexCount);
                foreach (int vid in baseOp.Result.VertexIndices()) {
                    Vector3d expected = baseOp.Result.GetVertex(vid) * s;
                    Vector3d actual = opS.Result.GetVertex(vid);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(expected.x), BitConverter.DoubleToInt64Bits(actual.x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(expected.y), BitConverter.DoubleToInt64Bits(actual.y));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(expected.z), BitConverter.DoubleToInt64Bits(actual.z));
                }
            }
        }

        // Kills M16 (mid-run cancellation inside try_build_inward_caps) and verifies post-cancel recovery.
        [Fact]
        public void MidRunCancellationInsideInwardCaps_CancelsCleanlyAndRecoversOnReuse()
        {
            DMesh3 needle = FlangedNeedleCone(12);
            double d = 0.05;

            var op = new MeshMiteredOffset { Mesh = needle, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = d };
            Assert.True(op.Compute(), op.Error);
            DMesh3 baseline = op.Result;

            using (var cts = new System.Threading.CancellationTokenSource()) {
                bool hookFired = false;
                op.Cancellation = cts.Token;
                op.InwardCapProgressHook = () => { hookFired = true; cts.Cancel(); };
                Assert.False(op.Compute());
                Assert.True(hookFired, "expected mid-run cancellation hook inside try_build_inward_caps to fire");
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Cancelled, op.Status);
                Assert.Null(op.Result);
            }

            // Recover cleanly on reuse and match baseline bit-for-bit.
            op.InwardCapProgressHook = null;
            op.Cancellation = System.Threading.CancellationToken.None;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(1, op.InwardCapCount);
            Assert.True(SameMeshBitForBit(baseline, op.Result), "post-mid-run-cancel reuse must be bit-identical");
        }

        // Class 14 global work budget test + kills M5: pins shipped default, checks sub-cubic growth across 3 sizes,
        // and verifies exact work[0] (succeeds) vs work[0] - 1 (fails closed with "work_budget").
        [Fact]
        [Trait("Category", "Slow")]
        public void GlobalWorkBudget_ScalesAcrossThreeSizes_AndFailsClosedAtBoundary()
        {
            long[] work = new long[3];
            int[] sizes = new[] { 12, 24, 48 };
            for (int i = 0; i < sizes.Length; ++i) {
                DMesh3 m = FlangedNeedleCone(sizes[i]);
                var op = new MeshMiteredOffset {
                    Mesh = m, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.05, MaxPieces = 120_000
                };
                Assert.Equal(4_000_000L, op.InwardCapWorkBudget);
                Assert.True(op.Compute(), $"slices={sizes[i]}: " + op.Error);
                Assert.Equal(1, op.InwardCapCount);
                Assert.Equal(0, op.InwardCapFallbackCount);
                work[i] = op.InwardCapWorkCount;
                Assert.True(work[i] > 0 && work[i] < op.InwardCapWorkBudget / 10,
                    $"slices={sizes[i]}: work={work[i]} vs budget={op.InwardCapWorkBudget}");
            }
            output.WriteLine($"InwardCapWorkCount: 12->{work[0]}, 24->{work[1]}, 48->{work[2]}");
            Assert.True(work[0] < work[1] && work[1] < work[2]);
            // Doubling slices from 24 to 48 must stay well below cubic (8x) growth.
            Assert.True(work[2] <= 5 * work[1], $"expected sub-cubic work growth, got 24->{work[1]}, 48->{work[2]}");

            // Exact boundary: budget == work[0] succeeds; budget == work[0] - 1 fails closed with "work_budget".
            DMesh3 m12 = FlangedNeedleCone(12);
            var opExact = new MeshMiteredOffset {
                Mesh = m12, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.05,
                InwardCapWorkBudget = work[0]
            };
            Assert.True(opExact.Compute(), opExact.Error);
            Assert.Equal(1, opExact.InwardCapCount);
            Assert.Equal(0, opExact.InwardCapFallbackCount);

            var opBelow = new MeshMiteredOffset {
                Mesh = m12, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.05,
                InwardCapWorkBudget = work[0] - 1
            };
            var opOff = new MeshMiteredOffset {
                Mesh = m12, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.05,
                InwardCapsEnabled = false
            };
            Assert.True(opBelow.Compute(), opBelow.Error);
            Assert.True(opOff.Compute(), opOff.Error);
            Assert.Equal(0, opBelow.InwardCapCount);
            Assert.True(opBelow.InwardCapFallbackCount >= 1);
            Assert.Equal("work_budget", opBelow.InwardCapLastFallbackReason);
            Assert.True(SameMeshBitForBit(opBelow.Result, opOff.Result), "budget fallback must match legacy bit-for-bit");
        }

        // Regression test for delta-review C1: eccentric nested convex triangles where the advancing-front outer step
        // would swallow the inner hole without the curNext >= 0 guard.
        [Fact]
        public void EmitAnnularBottom_EccentricNestedTriangles_ProducesCleanNonOverlappingAnnulus()
        {
            var mesh = new DMesh3();
            // Plane z = 0, axis = (0, 0, -1) so nPlane = -axis = (0, 0, +1).
            var outerCoords = new[] {
                new Vector3d(0.0, -0.25, 0.0),
                new Vector3d(0.20, 0.05, 0.0),
                new Vector3d(-0.10, 0.09, 0.0)
            };
            var innerCoords = new[] {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(0.01, 0.06, 0.0),
                new Vector3d(-0.01, 0.06, 0.0)
            };
            var outerPts = new List<(int vid, Vector3d pos)>();
            foreach (var p in outerCoords) outerPts.Add((mesh.AppendVertex(p), p));
            var innerPts = new List<(int vid, Vector3d pos)>();
            foreach (var p in innerCoords) innerPts.Add((mesh.AppendVertex(p), p));

            var op = new MeshMiteredOffset();
            Assert.True(op.emit_annular_bottom(mesh, outerPts, innerPts, new Vector3d(0, 0, -1), 0.05));
            Assert.Equal(outerCoords.Length + innerCoords.Length, mesh.TriangleCount);

            // Verify every triangle has positive +Z orientation and exact total area == Area(O) - Area(I).
            double totalArea = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);
                double zCross = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
                Assert.True(zCross > 0, $"annulus triangle {tid} has non-positive orientation ({zCross:E2})");
                totalArea += 0.5 * zCross;
            }
            double areaO = 0.5 * Math.Abs((outerCoords[1].x - outerCoords[0].x) * (outerCoords[2].y - outerCoords[0].y)
                - (outerCoords[1].y - outerCoords[0].y) * (outerCoords[2].x - outerCoords[0].x));
            double areaI = 0.5 * Math.Abs((innerCoords[1].x - innerCoords[0].x) * (innerCoords[2].y - innerCoords[0].y)
                - (innerCoords[1].y - innerCoords[0].y) * (innerCoords[2].x - innerCoords[0].x));
            Assert.InRange(totalArea, (areaO - areaI) * (1 - 1e-12), (areaO - areaI) * (1 + 1e-12));
        }
    }
}
