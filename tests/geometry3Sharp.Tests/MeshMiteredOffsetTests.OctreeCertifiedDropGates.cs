// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Gates of the certified octree drop (#2363): no octree where nothing can be buried, the Outward benefit rule,
    /// the thin-rim retry, the failed pre-check of the Inward empty proof, the 0.992 slack and the pinned counters.
    /// Internal members, so these tests run against the PR's library only.
    /// </summary>
    public class MeshMiteredOffsetTests_OctreeCertifiedDropGates
    {
        static DMesh3 Box(double lo, double hi) =>
            QuadBooleanScenarioShapes.Box(new Vector3d(lo, lo, lo), new Vector3d(hi, hi, hi), 1);

        static DMesh3 BlockWithCavity(double cavityRadius = 0.06, int edgeVertices = 2)
        {
            DMesh3 outer = Box(-0.5, 0.5);
            DMesh3 cav = new Sphere3Generator_NormalizedCube { Radius = cavityRadius, EdgeVertices = edgeVertices }.Generate().MakeDMesh();
            cav.ReverseOrientation();
            MeshEditor.Append(outer, cav);
            return outer;
        }

        static DMesh3 BlockWithKnob()
        {
            DMesh3 block = Box(-0.5, 0.5);
            DMesh3 neck = QuadBooleanScenarioShapes.Box(new Vector3d(-0.03, -0.03, 0.45), new Vector3d(0.03, 0.03, 0.75), 1);
            DMesh3 knob = new Sphere3Generator_NormalizedCube { Radius = 0.06, EdgeVertices = 2 }.Generate().MakeDMesh();
            MeshTransforms.Translate(knob, new Vector3d(0.0, 0.0, 0.78));
            var u1 = new ExactMeshBoolean(block, neck, ExactMeshBoolean.Operations.Union);
            Assert.True(u1.Compute());
            var u2 = new ExactMeshBoolean(u1.Result, knob, ExactMeshBoolean.Operations.Union);
            Assert.True(u2.Compute());
            return u2.Result;
        }

        static MeshMiteredOffset Run(DMesh3 m, MeshMiteredOffset.OffsetModes mode, double d, double ml, Action<MeshMiteredOffset> setup = null)
        {
            var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = mode, Distance = d, MiterLimit = ml, OutwardOctreeDrop = true };
            setup?.Invoke(op);
            op.Compute();
            return op;
        }

        [Theory]
        [InlineData(0.02, 1.0)]
        [InlineData(0.05, 4.0)]
        [InlineData(0.12, 4.0)]
        public void Outward_ConvexCube_BuildsNoOctree_AndIsBitIdenticalToOff(double d, double ml)
        {
            // Nothing of a convex solid can be buried: the cube used to hit the 65 536 node cap for nothing (6 ms to 280 ms at d = 0.02).
            DMesh3 cube = Box(-0.5, 0.5);
            var on = Run(cube, MeshMiteredOffset.OffsetModes.Outward, d, ml);
            var off = Run(cube, MeshMiteredOffset.OffsetModes.Outward, d, ml, o => o.OctreeCertifiedDropEnabled = false);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, on.Status);
            Assert.True(on.OctreeSkippedNoBuriedCandidate);
            Assert.Equal(0, on.OctreeNodesVisited);
            Assert.Equal(0, on.OctreeDroppedPrisms + on.OctreeDroppedWedges + on.OctreeDroppedCorners + on.OctreeFillerBoxes);
            Assert.Equal("", Invariance.Difference(off.Result, on.Result));
        }

        // Timeout Class 3 (moved here from the public-API file): Outward offset closing a finely tessellated small interior
        // spherical cavity. With every cut line all cavity prisms/wedges/corners shoot across the cavity centre and blow past MaxPieces = 15 000;
        // leaving out the covered lines stays below it, and so does the opt-in: the drop plus cuboid fillers collapse the buried cavity to about 700 pieces.
        [Fact]
        public void TimeoutClass3_OutwardClosedUpSmallInteriorCavity_SucceedsWithinPieceBudget_WithoutEveryCutLine()
        {
            DMesh3 input = BlockWithCavity(0.06, 4);
            const double d = 0.12;
            var op = Run(input, MeshMiteredOffset.OffsetModes.Outward, d, 4.0, o => o.MaxPieces = 15000);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
            Assert.True(op.OctreeDroppedPrisms > 0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            Assert.True(MiteredOffsetOracle.CheckSampledContainment(input, op.Result, MeshMiteredOffset.OffsetModes.Outward, d, 4.0).Passed);
            // without the drop: every cut line exceeds the piece budget; with the covered parts left out (the default) the budget is enough
            var all = Run(input, MeshMiteredOffset.OffsetModes.Outward, d, 4.0, o => { o.OutwardOctreeDrop = false; o.LeaveOutCoveredLines = false; o.MaxPieces = 15000; });
            Assert.Equal(MeshMiteredOffset.OffsetStatus.BudgetExceeded, all.Status);
            var def = Run(input, MeshMiteredOffset.OffsetModes.Outward, d, 4.0, o => { o.OutwardOctreeDrop = false; o.MaxPieces = 15000; });
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, def.Status);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(def.Result, checkSelfIntersections: true));
            Assert.True(MiteredOffsetOracle.CheckSampledContainment(input, def.Result, MeshMiteredOffset.OffsetModes.Outward, d, 4.0).Passed);
        }

        [Fact]
        public void Outward_DefaultIsTheUndroppedPath_BitForBit_AndOptInIsSimilarityInvariant()
        {
            DMesh3 cavity = BlockWithCavity(0.06, 2); // 2 edge vertices: about 20 ms (3 took 15 s, over the 5 s rule)
            var def = Run(cavity, MeshMiteredOffset.OffsetModes.Outward, 0.12, 4.0, o => o.OutwardOctreeDrop = false);
            var off = Run(cavity, MeshMiteredOffset.OffsetModes.Outward, 0.12, 4.0, o => { o.OutwardOctreeDrop = false; o.OctreeCertifiedDropEnabled = false; });
            Assert.False(new MeshMiteredOffset().OutwardOctreeDrop);
            Assert.Equal(0, def.OctreeNodesVisited);
            Assert.False(def.OctreeSkippedNoBuriedCandidate || def.OctreeFellBackNoBenefit || def.OctreeFellBackThinRim);
            Assert.Equal(0, def.OctreeDroppedPrisms + def.OctreeFillerBoxes);
            Assert.Equal("", Invariance.Difference(off.Result, def.Result));
            Assert.Equal(off.PolyhedraCount, def.PolyhedraCount);

            // opt-in: exact frames give the same bits mapped back, every frame the same volume
            DMesh3 refMesh = null; double refVol = 0.0;
            foreach (Similarity s in Similarity.All()) {
                var op = new MeshMiteredOffset { Mesh = Invariance.Transformed(cavity, s), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = s.ApplyLength(0.12), MiterLimit = 4.0, MaxPieces = 50000, OutwardOctreeDrop = true };
                Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, $"{s.Name}: {op.Error}");
                Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
                DMesh3 back = Invariance.MappedBack(op.Result, s);
                if (s == Similarity.Identity) { refMesh = back; refVol = Invariance.Volume(back); }
                else if (s.IsExact) Assert.Equal("", Invariance.Difference(refMesh, back));
                else Assert.True(Math.Abs(Invariance.Volume(back) - refVol) / Math.Max(1e-12, refVol) < 1e-4, $"{s.Name} volume drift");
            }
        }

        [Fact]
        public void Outward_Cavity_IsACandidate_AndPinsTheCounters()
        {
            DMesh3 m = BlockWithCavity();
            var op = Run(m, MeshMiteredOffset.OffsetModes.Outward, 0.12, 4.0);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
            Assert.False(op.OctreeSkippedNoBuriedCandidate);
            Assert.False(op.OctreeFellBackNoBenefit);
            Assert.Equal(12, op.OctreeDroppedPrisms);
            Assert.Equal(0, op.OctreeDroppedWedges);
            Assert.Equal(0, op.OctreeDroppedCorners);
            Assert.Equal(1, op.OctreeFillerBoxes);
            Assert.Equal(46345, op.OctreeNodesVisited);
            Assert.Equal(33, op.PolyhedraCount);
            Assert.False(op.OctreeHitNodeCap);
        }

        [Fact]
        public void Inward_Knob_PinsTheCounters_AndIsNotGatedByTheBenefitRule()
        {
            // 34 drops for 4 fillers (8.5 per filler, below the Outward threshold): the Inward knob needs them to stay under the piece budget.
            var op = Run(BlockWithKnob(), MeshMiteredOffset.OffsetModes.Inward, 0.12, 4.0);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
            Assert.False(op.OctreeFellBackNoBenefit);
            Assert.Equal(26, op.OctreeDroppedPrisms);
            Assert.Equal(4, op.OctreeDroppedWedges);
            Assert.Equal(4, op.OctreeDroppedCorners);
            Assert.Equal(4, op.OctreeFillerBoxes);
            Assert.Equal(20297, op.OctreeNodesVisited);
            Assert.Equal(30, op.PolyhedraCount);
        }

        static DMesh3 FoldedSliverBuried()
        {
            double ulp = 5.5511151231257827e-17;
            var sa = new Vector3d(0.30, 0.35, 0.35);
            var sb = new Vector3d(0.30 + 1e-6, 0.35 + 3 * ulp, 0.35 - 3 * ulp);
            var sc = new Vector3d(0.30 + 5e-7, 0.35 + 2 * ulp, 0.35 - 2 * ulp);
            var m = new DMesh3();
            int p0 = m.AppendVertex(new Vector3d(0.25, 0.25, 0.25));
            int p1 = m.AppendVertex(new Vector3d(0.25, 0.45, 0.25));
            int p2 = m.AppendVertex(new Vector3d(0.25, 0.25, 0.45));
            int q0 = m.AppendVertex(new Vector3d(0.45, 0.25, 0.25));
            int q1 = m.AppendVertex(new Vector3d(0.45, 0.45, 0.25));
            int q2 = m.AppendVertex(new Vector3d(0.45, 0.25, 0.45));
            int isa = m.AppendVertex(sa), isb = m.AppendVertex(sb), isc = m.AppendVertex(sc);
            m.AppendTriangle(p0, p2, p1);
            m.AppendTriangle(q0, q1, q2);
            m.AppendTriangle(p0, p1, q1); m.AppendTriangle(p0, q1, q0);
            m.AppendTriangle(p0, q0, q2); m.AppendTriangle(p0, q2, p2);
            m.AppendTriangle(isa, isb, isc);
            m.AppendTriangle(p2, q2, isb); m.AppendTriangle(p2, isb, isa);
            m.AppendTriangle(q2, q1, isb); m.AppendTriangle(q1, isc, isb);
            m.AppendTriangle(q1, p1, isc); m.AppendTriangle(p1, isa, isc);
            m.AppendTriangle(p1, p2, isa);
            MeshEditor.Append(m, Box(-0.5, -0.45));
            MeshEditor.Append(m, Box(0.45, 0.5));
            return m;
        }

        [Fact]
        public void Outward_FewDropsPerFiller_FallBackToTheUndroppedPath()
        {
            DMesh3 m = FoldedSliverBuried();
            double d = 0.25, ml = 1.5;
            var off = Run(m, MeshMiteredOffset.OffsetModes.Outward, d, ml, o => o.OctreeCertifiedDropEnabled = false);
            var forced = Run(m, MeshMiteredOffset.OffsetModes.Outward, d, ml, o => o.OctreeMinDropsPerFiller = 0);
            Assert.True(forced.OctreeDroppedPrisms > 0 && forced.OctreeFillerBoxes > 0, "fixture must drop when the rule is off");
            Assert.False(forced.OctreeFellBackNoBenefit);
            // The folded sliver prism has Orient3d <= 0 on its top cap: it must be emitted (not dropped) so the two-mesh fallback still fires.
            Assert.True(off.NonPositivePolyhedronFallback);
            Assert.True(forced.NonPositivePolyhedronFallback);
            Assert.Equal("", Invariance.Difference(off.Result, forced.Result));

            var def = Run(m, MeshMiteredOffset.OffsetModes.Outward, d, ml);
            Assert.True(def.OctreeFellBackNoBenefit);
            Assert.Equal(0, def.OctreeDroppedPrisms + def.OctreeDroppedWedges + def.OctreeDroppedCorners + def.OctreeFillerBoxes);
            Assert.Equal(off.PolyhedraCount, def.PolyhedraCount);
            Assert.Equal("", Invariance.Difference(off.Result, def.Result));
        }

        [Fact]
        public void Inward_FailedPreCheck_DoesNotReturnEmpty()
        {
            // A thin torus is provably empty after the inset, but the winding pre-check runs first: when it fails (piece budget 1)
            // the proof must not be used and the result must match the un-dropped path.
            DMesh3 torus = MeshMiteredOffsetTests_OctreeCertifiedDrop_Fixtures.ThinTorus(16, 10);
            var off = Run(torus, MeshMiteredOffset.OffsetModes.Inward, 0.14, 4.0, o => { o.OctreeCertifiedDropEnabled = false; o.MaxPieces = 1; });
            var on = Run(torus, MeshMiteredOffset.OffsetModes.Inward, 0.14, 4.0, o => o.MaxPieces = 1);
            Assert.NotEqual(MeshMiteredOffset.OffsetStatus.Empty, off.Status);
            Assert.Equal(off.Status, on.Status);
            Assert.False(on.OctreeProvedInwardEmpty);
            // sanity: with the default budget the same input is proved empty
            var ok = Run(torus, MeshMiteredOffset.OffsetModes.Inward, 0.14, 4.0);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Empty, ok.Status);
            Assert.True(ok.OctreeProvedInwardEmpty);
        }

        [Fact]
        public void Outward_ThinBladeBesideBuriedCavity_StillRefusesAndRetriesWithoutDrops()
        {
            // A thin blade (refused on master) next to a cavity block whose prisms are buried: the drops must not mask the refusal.
            DMesh3 m = BlockWithCavity();
            DMesh3 blade = new DMesh3();
            int a = blade.AppendVertex(new Vector3d(-1, 0, 0)), b = blade.AppendVertex(new Vector3d(1.3, 0, 0));
            int c = blade.AppendVertex(new Vector3d(0.2, 1.1, 0)), c2 = blade.AppendVertex(new Vector3d(0.3, 1.0, -1e-7));
            blade.AppendTriangle(a, b, c); blade.AppendTriangle(b, a, c2); blade.AppendTriangle(b, c2, c); blade.AppendTriangle(a, c, c2);
            MeshTransforms.Scale(blade, 0.2);
            MeshTransforms.Translate(blade, new Vector3d(1.2, 0.0, 0.0));
            MeshEditor.Append(m, blade);

            // Without the joins at blades (#2062), as in the second try of Compute: with them no rim corner is missing.
            Assert.False(Run(m, MeshMiteredOffset.OffsetModes.Outward, 0.12, 4.0, o => o.OctreeMinDropsPerFiller = 0).OctreeFellBackThinRim);
            var off = Run(m, MeshMiteredOffset.OffsetModes.Outward, 0.12, 4.0, o => { o.NoBladeJoinsForTests = true; o.OctreeCertifiedDropEnabled = false; });
            var on = Run(m, MeshMiteredOffset.OffsetModes.Outward, 0.12, 4.0, o => { o.NoBladeJoinsForTests = true; o.OctreeMinDropsPerFiller = 0; });
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Failed, off.Status);
            Assert.Equal(off.Status, on.Status);
            Assert.Equal(off.Error, on.Error);
            Assert.True(on.OctreeFellBackThinRim, "the drops of the cavity must have been discarded");
        }

        static DMesh3 BladeInCavity()
        {
            DMesh3 m = BlockWithCavity(0.2);
            DMesh3 blade = new DMesh3();
            int a = blade.AppendVertex(new Vector3d(-1, 0, 0)), b = blade.AppendVertex(new Vector3d(1.3, 0, 0));
            int c = blade.AppendVertex(new Vector3d(0.2, 1.1, 0)), c2 = blade.AppendVertex(new Vector3d(0.3, 1.0, -1e-7));
            blade.AppendTriangle(a, b, c); blade.AppendTriangle(b, a, c2); blade.AppendTriangle(b, c2, c); blade.AppendTriangle(a, c, c2);
            MeshTransforms.Scale(blade, 0.08);
            MeshTransforms.Translate(blade, new Vector3d(-0.012, -0.044, 0.0)); // inside the cavity: no overlap with its wall
            MeshEditor.Append(m, blade);

            return m;
        }

        [Fact]
        public void Outward_ThinBladeInsideACavity_RetryGivesTheUndroppedResultBitForBit()
        {
            // A thin blade floating inside a block's cavity: its rim corner is lost (thinRimCornerLost) while the cavity's primitives are
            // buried. The offset itself succeeds (the neighbouring primitives cover the rim), but with the drops the cuboid fillers would
            // replace them. The solid is the same with and without the retry here (the fixture is bit-identical either way), so the retry is
            // pinned at counter level: after it no primitive is dropped and no filler is emitted, and the result equals the path without drops.
            DMesh3 m = BladeInCavity();
            // Without the joins at blades (#2062), as in the second try of Compute: with them no rim corner is missing.
            Assert.False(Run(m, MeshMiteredOffset.OffsetModes.Outward, 0.12, 4.0, o => o.OctreeMinDropsPerFiller = 0).OctreeFellBackThinRim);
            var off = Run(m, MeshMiteredOffset.OffsetModes.Outward, 0.12, 4.0, o => { o.NoBladeJoinsForTests = true; o.OctreeCertifiedDropEnabled = false; });
            var on = Run(m, MeshMiteredOffset.OffsetModes.Outward, 0.12, 4.0, o => { o.NoBladeJoinsForTests = true; o.OctreeMinDropsPerFiller = 0; });
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, off.Status);
            Assert.True(on.OctreeFellBackThinRim);
            Assert.Equal(0, on.OctreeDroppedPrisms + on.OctreeDroppedWedges + on.OctreeDroppedCorners + on.OctreeFillerBoxes);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, on.Status);
            Assert.Equal("", Invariance.Difference(off.Result, on.Result));

        }

        [Fact]
        public void Outward_SimilarityAll_GateNegativeAndBenefitFallback_MatchTheUndroppedPath()
        {
            // cube: the gate skips the octree; cavity with a threshold above its 12 drops per filler: the benefit rule falls back.
            DMesh3 cube = Box(-0.5, 0.5);
            DMesh3 cavity = BlockWithCavity();
            DMesh3 refCube = null, refCavity = null;
            foreach (Similarity sim in Similarity.All()) {
                var oc = new MeshMiteredOffset { Mesh = Invariance.Transformed(cube, sim), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = sim.ApplyLength(0.05), MiterLimit = 4.0, OutwardOctreeDrop = true };
                Assert.True(oc.Compute(), $"{sim.Name} cube: {oc.Error}");
                Assert.True(oc.OctreeSkippedNoBuriedCandidate, $"{sim.Name} cube");
                Assert.False(oc.OctreeFellBackNoBenefit || oc.OctreeFellBackThinRim);
                var ob = new MeshMiteredOffset { Mesh = Invariance.Transformed(cavity, sim), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = sim.ApplyLength(0.12), MiterLimit = 4.0, OctreeMinDropsPerFiller = 13, OutwardOctreeDrop = true };
                Assert.True(ob.Compute(), $"{sim.Name} cavity: {ob.Error}");
                Assert.True(ob.OctreeFellBackNoBenefit, $"{sim.Name} cavity");
                Assert.False(ob.OctreeSkippedNoBuriedCandidate || ob.OctreeFellBackThinRim);
                Assert.Equal(0, ob.OctreeDroppedPrisms + ob.OctreeFillerBoxes);
                if (!sim.IsExact) continue;
                DMesh3 backCube = Invariance.MappedBack(oc.Result, sim), backCavity = Invariance.MappedBack(ob.Result, sim);
                if (sim == Similarity.Identity) { refCube = backCube; refCavity = backCavity; }
                else {
                    Assert.Equal("", Invariance.Difference(refCube, backCube));
                    Assert.Equal("", Invariance.Difference(refCavity, backCavity));
                }
            }
        }

        [Fact]
        public void Outward_DropsPerFillerThreshold_IsPinnedFromBelowAndAbove()
        {
            // default 10: the cavity (12 drops for 1 filler) keeps its drops, the Outward knob (8 for 1) falls back;
            // the boundary is exact: 12 keeps, 13 falls back.
            Assert.Equal(10, new MeshMiteredOffset().OctreeMinDropsPerFiller);
            DMesh3 cavity = BlockWithCavity();
            var keep12 = Run(cavity, MeshMiteredOffset.OffsetModes.Outward, 0.12, 4.0, o => o.OctreeMinDropsPerFiller = 12);
            Assert.False(keep12.OctreeFellBackNoBenefit);
            Assert.Equal(12, keep12.OctreeDroppedPrisms);
            var fall13 = Run(cavity, MeshMiteredOffset.OffsetModes.Outward, 0.12, 4.0, o => o.OctreeMinDropsPerFiller = 13);
            Assert.True(fall13.OctreeFellBackNoBenefit);
            // the Outward knob drops 8 primitives for 1 filler: kept at a threshold of 8, discarded by the default 10 (so the default lies in 9..12)
            DMesh3 knob = BlockWithKnob();
            var knob8 = Run(knob, MeshMiteredOffset.OffsetModes.Outward, 0.12, 4.0, o => o.OctreeMinDropsPerFiller = 8);
            Assert.False(knob8.OctreeFellBackNoBenefit);
            Assert.Equal(8, knob8.OctreeDroppedPrisms + knob8.OctreeDroppedWedges + knob8.OctreeDroppedCorners);
            Assert.Equal(1, knob8.OctreeFillerBoxes);
            var knob9 = Run(knob, MeshMiteredOffset.OffsetModes.Outward, 0.12, 4.0, o => o.OctreeMinDropsPerFiller = 9);
            Assert.True(knob9.OctreeFellBackNoBenefit);
            var knobDefault = Run(knob, MeshMiteredOffset.OffsetModes.Outward, 0.12, 4.0);
            Assert.True(knobDefault.OctreeFellBackNoBenefit);
        }

        [Fact]
        public void Flags_AreResetOnReuseOfOneInstance()
        {
            var op = new MeshMiteredOffset { MiterLimit = 4.0, Mode = MeshMiteredOffset.OffsetModes.Outward, OutwardOctreeDrop = true };
            void Go(DMesh3 m, double d, int minDrops)
            {
                op.Mesh = new DMesh3(m); op.Distance = d; op.OctreeMinDropsPerFiller = minDrops;
                op.Compute();
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
            }
            Go(Box(-0.5, 0.5), 0.05, 10);
            Assert.True(op.OctreeSkippedNoBuriedCandidate); Assert.False(op.OctreeFellBackNoBenefit); Assert.False(op.OctreeFellBackThinRim);
            Go(BlockWithCavity(), 0.12, 13);
            Assert.False(op.OctreeSkippedNoBuriedCandidate); Assert.True(op.OctreeFellBackNoBenefit); Assert.False(op.OctreeFellBackThinRim);
            op.NoBladeJoinsForTests = true;      // (with the joins at blades no rim corner is missing, #2062)
            Go(BladeInCavity(), 0.12, 0);
            op.NoBladeJoinsForTests = false;
            Assert.False(op.OctreeSkippedNoBuriedCandidate); Assert.False(op.OctreeFellBackNoBenefit); Assert.True(op.OctreeFellBackThinRim);
            Go(BlockWithCavity(), 0.12, 10);
            Assert.False(op.OctreeSkippedNoBuriedCandidate); Assert.False(op.OctreeFellBackNoBenefit); Assert.False(op.OctreeFellBackThinRim);
            Assert.Equal(12, op.OctreeDroppedPrisms);
        }

        [Fact]
        public void CoveredEmitCells_AreWithin0_992D_AndTheSlackIsUsed()
        {
            // Every CoveredEmit cell must lie inside B(dM, 0.992 d): every corner is at most that far from the surface, and the
            // 0.992 slack is non-vacuous (some cell is certified beyond 0.97 d, so replacing 0.992 by 1.0 would be seen).
            DMesh3 m = BlockWithCavity();
            double d = 0.12;
            var op = new MeshMiteredOffset();
            var oct = op.build_certified_octree(m, d, isOutward: true);
            Assert.NotNull(oct);
            var tree = new DMeshAABBTree3(m, true);
            double maxCorner = 0.0;
            int cells = 0;
            void Visit(MeshMiteredOffset.CertifiedOctNode n)
            {
                if (n.State == MeshMiteredOffset.OctCellState.Internal) {
                    foreach (var k in n.Kids) Visit(k);
                    return;
                }
                if (n.State != MeshMiteredOffset.OctCellState.CoveredEmit) return;
                cells++;
                // the certified bound is dist(center) + radius; the true corner distances are smaller, so test the bound the cell was certified with
                Vector3d c = 0.5 * (n.Min + n.Max);
                tree.FindNearestTriangle(c, out double dsq);
                maxCorner = Math.Max(maxCorner, Math.Sqrt(dsq) + 0.5 * (n.Max - n.Min).Length);
            }
            Visit(oct.Root);
            Assert.True(cells > 0);
            Assert.True(maxCorner <= 0.992 * d, $"corner at {maxCorner / d} d");
            Assert.True(maxCorner > 0.97 * d, $"slack unused: max corner {maxCorner / d} d");
        }
    }

    internal static class MeshMiteredOffsetTests_OctreeCertifiedDrop_Fixtures
    {
        internal static DMesh3 ThinTorus(int majorSegs, int minorSegs, double majorR = 1.0, double minorR = 0.08)
        {
            var mesh = new DMesh3();
            for (int i = 0; i < majorSegs; ++i) {
                double u = 2.0 * Math.PI * i / majorSegs;
                double cu = Math.Cos(u), su = Math.Sin(u);
                for (int j = 0; j < minorSegs; ++j) {
                    double v = 2.0 * Math.PI * j / minorSegs;
                    double r = majorR + minorR * Math.Cos(v);
                    mesh.AppendVertex(new Vector3d(r * cu, r * su, minorR * Math.Sin(v)));
                }
            }
            for (int i = 0; i < majorSegs; ++i) {
                int i1 = (i + 1) % majorSegs;
                for (int j = 0; j < minorSegs; ++j) {
                    int j1 = (j + 1) % minorSegs;
                    int a = i * minorSegs + j, b = i1 * minorSegs + j, c = i1 * minorSegs + j1, d = i * minorSegs + j1;
                    mesh.AppendTriangle(a, b, c);
                    mesh.AppendTriangle(a, c, d);
                }
            }
            return mesh;
        }
    }
}
