using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class SolidifyLocalRefinementSwitchTests
    {
        // Two thin parallel slabs separated by a narrow gap (width gapSize) along Z,
        // spanning [-halfXY, halfXY]^2. The fraction of coarse surface cells inside the gap
        // region is controlled by how much of the model is the thin gap vs a bulky pedestal.
        static DMesh3 MakeThinGapPlate(double halfXY, double thickness, double gapSize, bool withBulkyPedestal)
        {
            var mesh = new DMesh3();
            AddBox(mesh, new Vector3d(-halfXY, -halfXY, 0.5 * gapSize), new Vector3d(halfXY, halfXY, 0.5 * gapSize + thickness));
            AddBox(mesh, new Vector3d(-halfXY, -halfXY, -0.5 * gapSize - thickness), new Vector3d(halfXY, halfXY, -0.5 * gapSize));
            if (withBulkyPedestal) {
                // Large cube beside the thin plates so only part of the surface is in the gap region
                AddBox(mesh, new Vector3d(halfXY + 0.4, -halfXY, -halfXY), new Vector3d(halfXY + 0.4 + 2 * halfXY, halfXY, halfXY));
            }
            // Exact rational rotation around X (60/61, 11/61, ~10.39 deg; no Math.Sin/Cos)
            const double cosA = 60.0 / 61.0, sinA = 11.0 / 61.0;
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d v = mesh.GetVertex(vid);
                mesh.SetVertex(vid, new Vector3d(v.x, cosA * v.y - sinA * v.z, sinA * v.y + cosA * v.z));
            }
            return mesh;
        }

        static void AddBox(DMesh3 target, Vector3d min, Vector3d max)
        {
            var gen = new TrivialBox3Generator() {
                Box = new Box3d(0.5 * (min + max), Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, 0.5 * (max - min)),
                NoSharedVertices = false
            };
            gen.Generate();
            DMesh3 box = gen.MakeDMesh();
            MeshEditor.Append(target, box);
        }

        static ulong MeshHash(DMesh3 m)
        {
            const ulong offset = 14695981039346656037UL;
            const ulong prime = 1099511628211UL;
            ulong h = offset;
            void Mix(ulong v) { h ^= v; h *= prime; }
            Mix((ulong)m.VertexCount);
            Mix((ulong)m.TriangleCount);
            foreach (int vid in m.VertexIndices()) {
                Vector3d p = m.GetVertex(vid);
                Mix((ulong)BitConverter.DoubleToInt64Bits(p.x));
                Mix((ulong)BitConverter.DoubleToInt64Bits(p.y));
                Mix((ulong)BitConverter.DoubleToInt64Bits(p.z));
            }
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                Mix((ulong)(uint)t.a);
                Mix((ulong)(uint)t.b);
                Mix((ulong)(uint)t.c);
            }
            return h;
        }

        static void AssertCleanSolid(DMesh3 m)
        {
            Assert.NotNull(m);
            Assert.True(m.TriangleCount > 0, "Result mesh must be non-empty");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, checkSelfIntersections: true));
            foreach (int vid in m.VertexIndices()) {
                Vector3d v = m.GetVertex(vid);
                Assert.True(MathUtil.IsFinite(v.x) && MathUtil.IsFinite(v.y) && MathUtil.IsFinite(v.z));
            }
        }

        static double SymmetricHausdorffUpper(DMesh3 a, DMesh3 b)
        {
            var hd = new MeshHausdorffDistance(a, b) {
                Symmetric = true,
                RelativeTolerance = 1e-3,
                PatchBound = true,
                MaxSubdivisions = 500000
            };
            Assert.True(hd.Compute());
            return hd.UpperBound;
        }

        [Fact]
        public void Defaults_AreFalse_AndPreserveGlobalFallbackBitIdentical()
        {
            Assert.False(WindingContouring.DefaultKeepLocalAboveMaxFraction);
            Assert.False(WindingContouring.DefaultStepOneLevelAtATime);

            DMesh3 input = MakeThinGapPlate(halfXY: 0.7, thickness: 0.35, gapSize: 0.16, withBulkyPedestal: false);
            double cellA = 0.35;
            var wcA = new WindingContouring(new[] { input }, null, 2.0) { MaxLocalFraction = 0.5 };
            Assert.False(wcA.KeepLocalAboveMaxFraction);
            Assert.False(wcA.StepOneLevelAtATime);
            DMesh3 meshA = wcA.ContourRefined(ref cellA, maxLevels: 2, minEdges: 1);
            var statsA = WindingContouring.LastRefinementStats;

            Assert.NotNull(statsA);
            Assert.True(statsA.UsedGlobalFallback, "Default must fall back to global when region exceeds MaxLocalFraction");
            AssertCleanSolid(meshA);

            double cellB = 0.35;
            var wcB = new WindingContouring(new[] { input }, null, 2.0) {
                MaxLocalFraction = 0.5,
                KeepLocalAboveMaxFraction = false,
                StepOneLevelAtATime = false
            };
            DMesh3 meshB = wcB.ContourRefined(ref cellB, maxLevels: 2, minEdges: 1);

            Assert.Equal(cellA, cellB);
            Assert.Equal(0x23F0924FB7EFC6DEUL, MeshHash(meshA));
            Assert.Equal(MeshHash(meshA), MeshHash(meshB));

            // Reviewer master-pinned probe cases (plate 1.0/0.4/0.16, cell 0.25, maxLevels 2; pedestal 0.7/0.4/0.16):
            DMesh3 plate = MakeThinGapPlate(halfXY: 1.0, thickness: 0.4, gapSize: 0.16, withBulkyPedestal: false);
            double cLoc = 0.25;
            var wcLoc = new WindingContouring(new[] { plate }, null, 2.0) { MaxLocalFraction = 0.5 };
            DMesh3 mLoc = wcLoc.ContourRefined(ref cLoc, maxLevels: 2, minEdges: 1);
            AssertCleanSolid(mLoc);
            Assert.Equal(3357198880133760804UL, MeshHash(mLoc));

            double cFb = 0.25;
            var wcFb = new WindingContouring(new[] { plate }, null, 2.0) { MaxLocalFraction = 0.0 };
            DMesh3 mFb = wcFb.ContourRefined(ref cFb, maxLevels: 2, minEdges: 1);
            AssertCleanSolid(mFb);
            Assert.Equal(5382007939886208510UL, MeshHash(mFb));

            double cNoLoc = 0.25;
            var wcNoLoc = new WindingContouring(new[] { plate }, null, 2.0) { LocalRefinement = false };
            DMesh3 mNoLoc = wcNoLoc.ContourRefined(ref cNoLoc, maxLevels: 2, minEdges: 1);
            AssertCleanSolid(mNoLoc);
            Assert.Equal(5382007939886208510UL, MeshHash(mNoLoc));

            DMesh3 ped = MakeThinGapPlate(halfXY: 0.7, thickness: 0.4, gapSize: 0.16, withBulkyPedestal: true);
            double cPed = 0.25;
            var wcPed = new WindingContouring(new[] { ped }, null, 2.0) { MaxLocalFraction = 0.25 };
            DMesh3 mPed = wcPed.ContourRefined(ref cPed, maxLevels: 2, minEdges: 1);
            AssertCleanSolid(mPed);
            Assert.Equal(1551889066853698920UL, MeshHash(mPed));
        }

        [Fact]
        public void MasterPinned_OptInOff_BitIdenticalToMaster()
        {
            // Recorded on clean origin/master (278465de) with default opt-in-off settings.
            DMesh3 inputGlobal = MakeThinGapPlate(halfXY: 0.7, thickness: 0.35, gapSize: 0.16, withBulkyPedestal: false);
            double cellG = 0.35;
            var wcG = new WindingContouring(new[] { inputGlobal }, null, 2.0) { MaxLocalFraction = 0.5 };
            DMesh3 meshG = wcG.ContourRefined(ref cellG, maxLevels: 2, minEdges: 1);
            AssertCleanSolid(meshG);
            Assert.Equal(0x23F0924FB7EFC6DEUL, MeshHash(meshG));
            Assert.Equal(1704, meshG.VertexCount);
            Assert.Equal(3400, meshG.TriangleCount);
            Assert.Equal(0.0875, cellG);
            Assert.Equal(0, wcG.RefinedCells);
            Assert.Equal(1, wcG.RefineFactor);
            Assert.Equal(new[] { 12, 0 }, wcG.GapEdgesPerLevel);

            DMesh3 inputLocal = MakeThinGapPlate(halfXY: 0.7, thickness: 0.35, gapSize: 0.16, withBulkyPedestal: true);
            double cellL = 0.35;
            var wcL = new WindingContouring(new[] { inputLocal }, null, 2.0) { MaxLocalFraction = 0.5 };
            DMesh3 meshL = wcL.ContourRefined(ref cellL, maxLevels: 2, minEdges: 1);
            AssertCleanSolid(meshL);
            Assert.Equal(0xB73190D6310E3912UL, MeshHash(meshL));
            Assert.Equal(2057, meshL.VertexCount);
            Assert.Equal(4102, meshL.TriangleCount);
            Assert.Equal(0.0875, cellL);
            Assert.Equal(126, wcL.RefinedCells);
            Assert.Equal(4, wcL.RefineFactor);
            Assert.Equal(new[] { 12, 0 }, wcL.GapEdgesPerLevel);

            var sol = new MeshWindingNumberSolidify(inputGlobal) {
                Adaptive = true,
                CellSize = 0.25,
                MaxRefineLevels = 2,
                MinRefineEdges = 1
            };
            Assert.True(sol.Compute());
            AssertCleanSolid(sol.Result);
            Assert.Equal(0xF37FBED086A25859UL, MeshHash(sol.Result));
            Assert.Equal(67, sol.Result.VertexCount);
            Assert.Equal(126, sol.Result.TriangleCount);
        }

        [Theory]
        [InlineData(0.25, true)]   // mid-fraction (pedestal stays coarse, gap refined locally)
        [InlineData(0.0, false)]   // high-fraction control (entire plate above MaxLocalFraction)
        public void KeepLocalAboveMaxFraction_StaysLocal_CleanAndCloseToDefault(double maxLocalFraction, bool withPedestal)
        {
            DMesh3 input = MakeThinGapPlate(halfXY: 0.7, thickness: 0.35, gapSize: 0.16, withBulkyPedestal: withPedestal);
            double coarse = 0.35;

            double cellDefault = coarse;
            var wcDefault = new WindingContouring(new[] { input }, null, 2.0) {
                MaxLocalFraction = maxLocalFraction,
                KeepLocalAboveMaxFraction = false
            };
            DMesh3 meshDefault = wcDefault.ContourRefined(ref cellDefault, maxLevels: 2, minEdges: 1);
            var statsDefault = WindingContouring.LastRefinementStats;
            Assert.True(statsDefault.UsedGlobalFallback);
            AssertCleanSolid(meshDefault);

            double cellLocal = coarse;
            var wcLocal = new WindingContouring(new[] { input }, null, 2.0) {
                MaxLocalFraction = maxLocalFraction,
                KeepLocalAboveMaxFraction = true
            };
            DMesh3 meshLocal = wcLocal.ContourRefined(ref cellLocal, maxLevels: 2, minEdges: 1);
            var statsLocal = WindingContouring.LastRefinementStats;

            Assert.False(statsLocal.UsedGlobalFallback);
            Assert.True(statsLocal.FinalLocalFraction > maxLocalFraction);
            Assert.True(wcLocal.RefineFactor >= 2);
            Assert.True(wcLocal.RefinedCells > 0);
            AssertCleanSolid(meshLocal);

            double hd = SymmetricHausdorffUpper(meshDefault, meshLocal);
            Assert.True(hd <= coarse, $"Expected Hausdorff distance <= coarse cell ({coarse}), got {hd}");

            if (withPedestal) {
                // Pedestal stays at coarse resolution when keeping refinement local
                Assert.True(meshLocal.TriangleCount < meshDefault.TriangleCount,
                    $"Expected fewer raw triangles locally ({meshLocal.TriangleCount}) than globally ({meshDefault.TriangleCount})");
            }
        }

        [Fact]
        public void StepOneLevelAtATime_StopsAtFactor2_WhenOneLevelResolvesGap()
        {
            // Gap of 0.15 with coarse cell 0.25 -> 2 * 0.25 / 0.15 = 3.33 -> default jumps need=2 (F=4),
            // whereas F=2 (cell 0.125 < 0.15) already separates the two slabs so k=1 can stop at F=2.
            DMesh3 input = MakeThinGapPlate(halfXY: 1.0, thickness: 0.4, gapSize: 0.16, withBulkyPedestal: true);
            double coarse = 0.25;

            double cellJump = coarse;
            var wcJump = new WindingContouring(new[] { input }, null, 2.0) {
                KeepLocalAboveMaxFraction = true,
                StepOneLevelAtATime = false
            };
            DMesh3 meshJump = wcJump.ContourRefined(ref cellJump, maxLevels: 2, minEdges: 1);
            AssertCleanSolid(meshJump);
            Assert.Equal(4, wcJump.RefineFactor);

            double cellStep = coarse;
            var wcStep = new WindingContouring(new[] { input }, null, 2.0) {
                KeepLocalAboveMaxFraction = true,
                StepOneLevelAtATime = true
            };
            DMesh3 meshStep = wcStep.ContourRefined(ref cellStep, maxLevels: 2, minEdges: 1);
            var statsStep = WindingContouring.LastRefinementStats;
            AssertCleanSolid(meshStep);

            Assert.Equal(2, wcStep.RefineFactor);
            Assert.Equal(1, statsStep.RefineSteps);
            Assert.False(statsStep.UsedGlobalFallback);
            Assert.True(meshStep.TriangleCount < meshJump.TriangleCount);
            double hd = SymmetricHausdorffUpper(meshJump, meshStep);
            Assert.True(hd <= coarse, $"Expected Hausdorff distance <= coarse cell ({coarse}), got {hd}");
        }

        [Fact]
        public void StepOneLevelAtATime_EscalatesPastFactor2_WhenGapStillHiddenAtFactor2()
        {
            // Gap of 0.05 with coarse cell 0.25, maxLevels=3 (MinFixableWidth = 0.03125):
            // still hidden at F=2 (cell 0.125), so k=1 must escalate past F=2 (RefineSteps >= 2).
            DMesh3 input = MakeThinGapPlate(halfXY: 0.7, thickness: 0.35, gapSize: 0.05, withBulkyPedestal: true);
            double coarse = 0.25;

            double cellStep = coarse;
            var wcStep = new WindingContouring(new[] { input }, null, 2.0) {
                KeepLocalAboveMaxFraction = true,
                StepOneLevelAtATime = true
            };
            DMesh3 meshStep = wcStep.ContourRefined(ref cellStep, maxLevels: 3, minEdges: 1);
            var statsStep = WindingContouring.LastRefinementStats;
            AssertCleanSolid(meshStep);

            Assert.True(wcStep.RefineFactor >= 4, $"Expected RefineFactor >= 4, got {wcStep.RefineFactor}");
            Assert.True(statsStep.RefineSteps >= 2, $"Expected RefineSteps >= 2, got {statsStep.RefineSteps}");
            Assert.False(statsStep.UsedGlobalFallback);
        }

        [Fact]
        public void StepOneLevelAtATime_GlobalPath_StopsAtFactor2_WhenOneLevelResolvesGap()
        {
            DMesh3 input = MakeThinGapPlate(halfXY: 1.0, thickness: 0.4, gapSize: 0.16, withBulkyPedestal: false);
            double cellJump = 0.25;
            var wcJump = new WindingContouring(new[] { input }, null, 2.0) {
                LocalRefinement = false,
                StepOneLevelAtATime = false
            };
            DMesh3 meshJump = wcJump.ContourRefined(ref cellJump, maxLevels: 2, minEdges: 1);
            var statsJump = WindingContouring.LastRefinementStats;
            AssertCleanSolid(meshJump);
            Assert.Equal(4, statsJump.RefineFactor);

            double cellStep = 0.25;
            var wcStep = new WindingContouring(new[] { input }, null, 2.0) {
                LocalRefinement = false,
                StepOneLevelAtATime = true
            };
            DMesh3 meshStep = wcStep.ContourRefined(ref cellStep, maxLevels: 2, minEdges: 1);
            var statsStep = WindingContouring.LastRefinementStats;
            AssertCleanSolid(meshStep);
            Assert.Equal(2, statsStep.RefineFactor);
            Assert.Equal(1, statsStep.RefineSteps);
            Assert.True(meshStep.TriangleCount < meshJump.TriangleCount);

            // Global fallback after tooLarge (hasCoarse jump) must also honor StepOneLevelAtATime = true
            double cellFallback = 0.25;
            var wcFallback = new WindingContouring(new[] { input }, null, 2.0) {
                LocalRefinement = true,
                MaxLocalFraction = 0.0,
                KeepLocalAboveMaxFraction = false,
                StepOneLevelAtATime = true
            };
            DMesh3 meshFallback = wcFallback.ContourRefined(ref cellFallback, maxLevels: 2, minEdges: 1);
            var statsFallback = WindingContouring.LastRefinementStats;
            AssertCleanSolid(meshFallback);
            Assert.True(statsFallback.UsedGlobalFallback);
            Assert.Equal(2, statsFallback.RefineFactor);
            Assert.Equal(1, statsFallback.RefineSteps);
            Assert.Equal("", Invariance.Difference(meshStep, meshFallback));

            // Global k=1 must also escalate past F=2 when the gap is still hidden at F=2
            DMesh3 narrow = MakeThinGapPlate(halfXY: 0.7, thickness: 0.35, gapSize: 0.05, withBulkyPedestal: false);
            double cellEsc = 0.25;
            var wcEsc = new WindingContouring(new[] { narrow }, null, 2.0) {
                LocalRefinement = false,
                StepOneLevelAtATime = true
            };
            DMesh3 meshEsc = wcEsc.ContourRefined(ref cellEsc, maxLevels: 3, minEdges: 1);
            var statsEsc = WindingContouring.LastRefinementStats;
            AssertCleanSolid(meshEsc);
            Assert.True(statsEsc.RefineFactor >= 4, $"Expected global k=1 RefineFactor >= 4, got {statsEsc.RefineFactor}");
            Assert.True(statsEsc.RefineSteps >= 2, $"Expected global k=1 RefineSteps >= 2, got {statsEsc.RefineSteps}");
        }

        [Fact]
        public void ThreadStaticDefaults_ReuseAndDeterminism_BitIdentical()
        {
            // With MaxLocalFraction=0.5 (default) and no pedestal, default falls back to global (F=4);
            // setting both ThreadStatic defaults forces local refinement AND k=1 stopping at F=2.
            DMesh3 input = MakeThinGapPlate(halfXY: 0.7, thickness: 0.35, gapSize: 0.16, withBulkyPedestal: false);
            bool prevKeep = WindingContouring.DefaultKeepLocalAboveMaxFraction;
            bool prevStep = WindingContouring.DefaultStepOneLevelAtATime;
            try {
                WindingContouring.DefaultKeepLocalAboveMaxFraction = true;
                WindingContouring.DefaultStepOneLevelAtATime = true;

                WindingContouring.LastRefinementStats = null;
                var solidify = new MeshWindingNumberSolidify(input) {
                    Adaptive = true,
                    CellSize = 0.25,
                    MaxRefineLevels = 2,
                    MinRefineEdges = 1
                };
                Assert.True(solidify.Compute());
                DMesh3 first = solidify.Result;
                var stats1 = WindingContouring.LastRefinementStats;
                Assert.NotNull(stats1);
                AssertCleanSolid(first);
                Assert.False(stats1.UsedGlobalFallback);
                Assert.Equal(2, stats1.RefineFactor);
                Assert.Equal(1, stats1.RefineSteps);

                // Reuse the same MeshWindingNumberSolidify instance
                WindingContouring.LastRefinementStats = null;
                Assert.True(solidify.Compute());
                DMesh3 second = solidify.Result;
                var stats2 = WindingContouring.LastRefinementStats;
                Assert.NotNull(stats2);
                AssertCleanSolid(second);
                Assert.Equal("", Invariance.Difference(first, second));
                Assert.Equal(stats1.RefineFactor, stats2.RefineFactor);
                Assert.Equal(stats1.RefineSteps, stats2.RefineSteps);

                // Fresh instance determinism check
                var fresh = new MeshWindingNumberSolidify(input) {
                    Adaptive = true,
                    CellSize = 0.25,
                    MaxRefineLevels = 2,
                    MinRefineEdges = 1
                };
                Assert.True(fresh.Compute());
                Assert.Equal("", Invariance.Difference(first, fresh.Result));
            } finally {
                WindingContouring.DefaultKeepLocalAboveMaxFraction = prevKeep;
                WindingContouring.DefaultStepOneLevelAtATime = prevStep;
            }
            Assert.False(WindingContouring.DefaultKeepLocalAboveMaxFraction);
            Assert.False(WindingContouring.DefaultStepOneLevelAtATime);
        }

        [Fact]
        public void WindingContouring_ReuseTwice_ResetsStatsAndIsBitIdentical()
        {
            DMesh3 input = MakeThinGapPlate(halfXY: 0.7, thickness: 0.35, gapSize: 0.16, withBulkyPedestal: true);
            var wc = new WindingContouring(new[] { input }, null, 2.0) {
                MaxLocalFraction = 0.25,
                KeepLocalAboveMaxFraction = true,
                StepOneLevelAtATime = true
            };
            double c1 = 0.25;
            DMesh3 m1 = wc.ContourRefined(ref c1, maxLevels: 2, minEdges: 1);
            var s1 = WindingContouring.LastRefinementStats;
            AssertCleanSolid(m1);
            Assert.False(s1.UsedGlobalFallback);
            // Seed a sentinel phase entry to verify ContourRefined clears PhaseMilliseconds on reuse
            wc.PhaseMilliseconds["sentinel_stale"] = 999999;

            double c2 = 0.25;
            DMesh3 m2 = wc.ContourRefined(ref c2, maxLevels: 2, minEdges: 1);
            var s2 = WindingContouring.LastRefinementStats;
            AssertCleanSolid(m2);
            Assert.Equal(c1, c2);
            Assert.Equal("", Invariance.Difference(m1, m2));
            Assert.False(s2.PhaseMilliseconds.ContainsKey("sentinel_stale"));
            Assert.Equal(s1.RefineSteps, s2.RefineSteps);
            Assert.Equal(s1.GrowRounds, s2.GrowRounds);
            Assert.Equal(s1.FinalRefinedCells, s2.FinalRefinedCells);
            Assert.Equal(s1.UsedGlobalFallback, s2.UsedGlobalFallback);
        }

        [Fact]
        public void OptInFlags_MaxLevelsZero_AndCancelMidRefinementThenReuse_HandledCleanly()
        {
            DMesh3 input = MakeThinGapPlate(halfXY: 0.7, thickness: 0.35, gapSize: 0.16, withBulkyPedestal: false);
            double cDef = 0.35, cOpt = 0.35;
            var wcDef = new WindingContouring(new[] { input }, null, 2.0);
            var wcOpt = new WindingContouring(new[] { input }, null, 2.0) {
                KeepLocalAboveMaxFraction = true,
                StepOneLevelAtATime = true
            };
            DMesh3 mDef = wcDef.ContourRefined(ref cDef, maxLevels: 0, minEdges: 1);
            DMesh3 mOpt = wcOpt.ContourRefined(ref cOpt, maxLevels: 0, minEdges: 1);
            AssertCleanSolid(mOpt);
            Assert.Equal(cDef, cOpt);
            Assert.Equal(1, wcOpt.RefineFactor);
            Assert.Equal(0, WindingContouring.LastRefinementStats.RefineSteps);
            Assert.Equal("", Invariance.Difference(mDef, mOpt));

            // Cancel AFTER coarse octree + coarse FindCrossings (once RefineSteps >= 1 inside the fine refinement loop),
            // verify null result and cleared LastRefinementStats, then reuse the same instance cleanly
            bool cancelAfterCoarse = true;
            bool cancelTriggered = false;
            var wcCan = new WindingContouring(new[] { input }, null, 2.0) {
                MaxLocalFraction = 0.1,
                KeepLocalAboveMaxFraction = true,
                StepOneLevelAtATime = true,
                CancelF = () => {
                    if (cancelAfterCoarse && WindingContouring.LastRefinementStats != null && WindingContouring.LastRefinementStats.RefineSteps >= 1) {
                        cancelTriggered = true;
                        return true;
                    }
                    return false;
                }
            };
            double cCan = 0.25;
            DMesh3 cancelled = wcCan.ContourRefined(ref cCan, maxLevels: 2, minEdges: 1);
            Assert.True(cancelTriggered, "CancelF must have triggered inside fine refinement (after RefineSteps >= 1)");
            Assert.Null(cancelled);
            Assert.Null(WindingContouring.LastRefinementStats);

            // Reuse the cancelled instance with CancelF off -> must match a fresh instance bit-for-bit
            cancelAfterCoarse = false;
            double cReused = 0.25;
            DMesh3 reused = wcCan.ContourRefined(ref cReused, maxLevels: 2, minEdges: 1);
            AssertCleanSolid(reused);
            Assert.NotNull(WindingContouring.LastRefinementStats);
            Assert.False(WindingContouring.LastRefinementStats.UsedGlobalFallback);

            double cFresh = 0.25;
            var wcFresh = new WindingContouring(new[] { input }, null, 2.0) {
                MaxLocalFraction = 0.1,
                KeepLocalAboveMaxFraction = true,
                StepOneLevelAtATime = true
            };
            DMesh3 fresh = wcFresh.ContourRefined(ref cFresh, maxLevels: 2, minEdges: 1);
            AssertCleanSolid(fresh);
            Assert.Equal(cFresh, cReused);
            Assert.Equal("", Invariance.Difference(fresh, reused));
        }

        [Theory]
        [InlineData(false)] // KeepLocalAboveMaxFraction only
        [InlineData(true)]  // KeepLocalAboveMaxFraction + StepOneLevelAtATime
        public void OptInFlags_SimilarityAll_CleanAndExactPow2BitIdentical(bool stepOne)
        {
            DMesh3 baseInput = MakeThinGapPlate(halfXY: 0.50, thickness: 0.36, gapSize: 0.18, withBulkyPedestal: false);
            const double coarse = 0.36;
            bool prevKeep = WindingContouring.DefaultKeepLocalAboveMaxFraction;
            bool prevStep = WindingContouring.DefaultStepOneLevelAtATime;
            try {
                WindingContouring.DefaultKeepLocalAboveMaxFraction = true;
                WindingContouring.DefaultStepOneLevelAtATime = stepOne;

                var baseSol = new MeshWindingNumberSolidify(baseInput) {
                    Adaptive = true,
                    CellSize = coarse,
                    MaxRefineLevels = 2,
                    MinRefineEdges = 1
                };
                Assert.True(baseSol.Compute());
                DMesh3 baseOut = baseSol.Result;
                AssertCleanSolid(baseOut);
                var baseStats = WindingContouring.LastRefinementStats;
                Assert.False(baseStats.UsedGlobalFallback);
                Assert.True(baseStats.InitialLocalFraction > 0.5,
                    $"Expected InitialLocalFraction > 0.5 so KeepLocalAboveMaxFraction is exercised, got {baseStats.InitialLocalFraction}");
                Vector2d baseVolArea = MeshMeasurements.VolumeArea(baseOut, baseOut.TriangleIndices(), baseOut.GetVertex);

                foreach (Similarity sim in Similarity.All()) {
                    DMesh3 xInput = Invariance.Transformed(baseInput, sim);
                    var xSol = new MeshWindingNumberSolidify(xInput) {
                        Adaptive = true,
                        CellSize = coarse * sim.Scale,
                        MaxRefineLevels = 2,
                        MinRefineEdges = 1
                    };
                    Assert.True(xSol.Compute());
                    DMesh3 xOut = xSol.Result;
                    AssertCleanSolid(xOut);
                    Assert.False(WindingContouring.LastRefinementStats.UsedGlobalFallback);

                    if (sim.IsExact) {
                        Assert.Equal("", Invariance.Difference(baseOut, Invariance.MappedBack(xOut, sim)));
                    } else {
                        Vector2d xVolArea = MeshMeasurements.VolumeArea(xOut, xOut.TriangleIndices(),
                            vid => xOut.GetVertex(vid) - sim.Translation);
                        double expectedVol = baseVolArea.x * sim.Scale * sim.Scale * sim.Scale;
                        double expectedArea = baseVolArea.y * sim.Scale * sim.Scale;
                        Assert.True(Math.Abs(xVolArea.x - expectedVol) / expectedVol < 0.03,
                            $"{sim.Name}: volume mismatch got {xVolArea.x}, expected {expectedVol}");
                        Assert.True(Math.Abs(xVolArea.y - expectedArea) / expectedArea < 0.03,
                            $"{sim.Name}: area mismatch got {xVolArea.y}, expected {expectedArea}");
                    }
                }
            } finally {
                WindingContouring.DefaultKeepLocalAboveMaxFraction = prevKeep;
                WindingContouring.DefaultStepOneLevelAtATime = prevStep;
            }
        }
    }
}
