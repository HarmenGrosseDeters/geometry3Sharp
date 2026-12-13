using System;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for WindingContouring.KeepLocalAfterGrow / DefaultKeepLocalAfterGrow (#2429, #2546):
    ///   - on by default (owner 2026-12-11, #2546), while explicit false restores pre-#2546 global-fallback pins,
    ///   - if local refinement starts within MaxLocalFraction and a grow round pushes the region
    ///     above MaxLocalFraction, keeps the local result (and subsequent non-manifold rounds) instead of
    ///     falling back globally,
    ///   - a subsequent new refinement level above MaxLocalFraction still falls back globally,
    ///   - clean Similarity.All(), thread-static isolation, reuse, and mid-flight cancellation recovery.
    /// </summary>
    public class SolidifyKeepLocalAfterGrowTests
    {
        readonly ITestOutputHelper o;
        public SolidifyKeepLocalAfterGrowTests(ITestOutputHelper output) { o = output; }

        static readonly Quaterniond OffAxis =
            Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 23.0);

        internal static DMesh3 AddBox(Vector3d min, Vector3d max)
        {
            return new TrivialBox3Generator() {
                Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)),
                NoSharedVertices = false
            }.Generate().MakeDMesh();
        }

        // Two close thin slabs with a sub-cell gap rotated off-axis so grow rounds trigger on fine borders,
        // paired with a pedestal sized so InitialLocalFraction <= 0.5 and grown FinalLocalFraction > 0.5.
        internal static DMesh3 MakeGrowOverflowScene(double cell = 0.4)
        {
            DMesh3 input = AddBox(new Vector3d(0.4, -0.55, -0.55), new Vector3d(1.6, 0.55, 0.55));
            MeshEditor.Append(input, AddBox(new Vector3d(2.0, -0.8, -0.8), new Vector3d(3.4, 0.0, 0.8)));
            MeshEditor.Append(input, AddBox(new Vector3d(2.0, 0.35 * cell, -0.8), new Vector3d(3.4, 0.8 + 0.35 * cell, 0.8)));
            MeshTransforms.Rotate(input, Vector3d.Zero, OffAxis);
            return input;
        }

        static DMesh3 MakeHighInitialFractionScene()
        {
            DMesh3 input = new DMesh3();
            MeshEditor.Append(input, AddBox(new Vector3d(-0.7, -0.7, 0.08), new Vector3d(0.7, 0.7, 0.43)));
            MeshEditor.Append(input, AddBox(new Vector3d(-0.7, -0.7, -0.43), new Vector3d(0.7, 0.7, -0.08)));
            const double cosA = 60.0 / 61.0, sinA = 11.0 / 61.0;
            foreach (int vid in input.VertexIndices()) {
                Vector3d v = input.GetVertex(vid);
                input.SetVertex(vid, new Vector3d(v.x, cosA * v.y - sinA * v.z, sinA * v.y + cosA * v.z));
            }
            return input;
        }

        // Scene for StepOneLevelAtATime=true, cell=0.4, maxLevels=2 where:
        // - coarse (cell=0.4) sees one wider gap (0.28) resolved at F=2 (initFrac <= MaxLocalFraction),
        // - grow round expands into ImposedCell (4,3,6) containing a thin wall (0.12 >= MinFixableWidth=0.10)
        //   aligned strictly inside the coarse cell interior so coarse F=1 misses it while F=2 detects it,
        //   causing level 2 (newLevel=true) above the cap.
        static DMesh3 MakeNewLevelAfterGrowOverflowScene()
        {
            double cell = 0.4;
            DMesh3 input = AddBox(new Vector3d(0.4, -0.55, -0.55), new Vector3d(1.6, 0.55, 0.55));
            MeshEditor.Append(input, AddBox(new Vector3d(2.0, -0.8, -0.8), new Vector3d(3.4, 0.0, 0.8)));
            MeshEditor.Append(input, AddBox(new Vector3d(2.0, 0.70 * cell, -0.8), new Vector3d(3.4, 0.8 + 0.70 * cell, 0.8)));
            MeshTransforms.Rotate(input, Vector3d.Zero, OffAxis);

            AxisAlignedBox3d b = WindingNumberOctree.Bounds(new[] { input });
            Vector3d origin = b.Min - new Vector3d(2.1371, 2.2713, 2.3891) * cell;
            Vector3d cellBase = origin + new Vector3d(4, 3, 6) * cell;
            // the box lies inside a slab: reversed it is a thin void (a cavity by the nonzero rule, #2609; an outward box there would merge with the slab)
            DMesh3 wall = AddBox(
                cellBase + new Vector3d(0.04, 0.04, 0.04),
                cellBase + new Vector3d(0.36, 0.36, 0.16));
            wall.ReverseOrientation(false);
            MeshEditor.Append(input, wall);
            return input;
        }

        internal static ulong MeshHash(DMesh3 m)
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

        internal static void AssertCleanSolid(DMesh3 m)
        {
            Assert.NotNull(m);
            Assert.True(m.TriangleCount > 0, "Result mesh must be non-empty");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, checkSelfIntersections: true));
            foreach (int vid in m.VertexIndices()) {
                Vector3d v = m.GetVertex(vid);
                Assert.True(MathUtil.IsFinite(v.x) && MathUtil.IsFinite(v.y) && MathUtil.IsFinite(v.z));
            }
        }

        [Fact]
        public void DefaultOn_IsTrueOnEveryThread_MatchesKeptLocalPins_AndOptOutMatchesPre2546GlobalPins()
        {
            Assert.True(WindingContouring.DefaultKeepLocalAfterGrow);
            bool freshDefault = false;
            var initThread = new System.Threading.Thread(() => freshDefault = WindingContouring.DefaultKeepLocalAfterGrow);
            initThread.Start();
            initThread.Join();
            Assert.True(freshDefault);

            DMesh3 scene = MakeGrowOverflowScene();
            const double coarse = 0.4;

            // Default (true): keeps local after grow and matches pinned kept-local outputs
            double cDef = coarse;
            var wcDef = new WindingContouring(new[] { scene }, null, 1.5, false) { LocalRefinement = true };
            Assert.True(wcDef.KeepLocalAfterGrow);

            DMesh3 mDef = wcDef.ContourRefined(ref cDef, maxLevels: 2, minEdges: 1);
            var sDef = WindingContouring.LastRefinementStats;
            Assert.NotNull(sDef);
            Assert.True(sDef.KeptLocalAfterGrow);
            Assert.False(sDef.UsedGlobalFallback);
            AssertCleanSolid(mDef);
            Assert.Equal(0.1, cDef, 12);
            Assert.Equal(2901, mDef.VertexCount);
            Assert.Equal(5790, mDef.TriangleCount);
            Assert.Equal(0x7266F5BE92F3D4DDUL, MeshHash(mDef));

            var solDef = new MeshWindingNumberSolidify(scene) {
                Adaptive = true,
                CellSize = coarse,
                MaxRefineLevels = 2,
                MinRefineEdges = 1
            };
            Assert.True(solDef.Compute());
            DMesh3 solOut = solDef.Result;
            AssertCleanSolid(solOut);
            var solStats = WindingContouring.LastRefinementStats;
            Assert.True(solStats.KeptLocalAfterGrow);
            Assert.False(solStats.UsedGlobalFallback);
            Assert.Equal(0.1, solDef.UsedCellSize, 12);
            Assert.Equal(300, solOut.VertexCount);
            Assert.Equal(588, solOut.TriangleCount);
            Assert.Equal(0x0EC22F1D56752DB7UL, MeshHash(solOut));

            // Explicit opt-out restores pre-#2546 global-fallback pins and stays thread-local
            double cOff = coarse;
            var wcOff = new WindingContouring(new[] { scene }, null, 1.5, false) {
                LocalRefinement = true,
                KeepLocalAfterGrow = false
            };
            DMesh3 mOff = wcOff.ContourRefined(ref cOff, maxLevels: 2, minEdges: 1);
            var sOff = WindingContouring.LastRefinementStats;
            Assert.NotNull(sOff);
            Assert.False(sOff.KeptLocalAfterGrow);
            Assert.True(sOff.UsedGlobalFallback);
            AssertCleanSolid(mOff);
            Assert.Equal(0.1, cOff, 12);
            Assert.Equal(3507, mOff.VertexCount);
            Assert.Equal(7002, mOff.TriangleCount);
            Assert.Equal(0x50C4A27350B59038UL, MeshHash(mOff));

            bool prev = WindingContouring.DefaultKeepLocalAfterGrow;
            try {
                WindingContouring.DefaultKeepLocalAfterGrow = false;
                Assert.False(WindingContouring.DefaultKeepLocalAfterGrow);

                bool otherThreadDefault = false;
                var otherThread = new System.Threading.Thread(() => otherThreadDefault = WindingContouring.DefaultKeepLocalAfterGrow);
                otherThread.Start();
                otherThread.Join();
                Assert.True(otherThreadDefault);

                var offSol = new MeshWindingNumberSolidify(scene) {
                    Adaptive = true,
                    CellSize = coarse,
                    MaxRefineLevels = 2,
                    MinRefineEdges = 1
                };
                Assert.True(offSol.Compute());
                DMesh3 offOut = offSol.Result;
                AssertCleanSolid(offOut);
                Assert.Equal(0.1, offSol.UsedCellSize, 12);
                Assert.Equal(366, offOut.VertexCount);
                Assert.Equal(720, offOut.TriangleCount);
                Assert.Equal(0x33B1B3955F39FEB9UL, MeshHash(offOut));
            } finally {
                WindingContouring.DefaultKeepLocalAfterGrow = prev;
            }
            Assert.True(WindingContouring.DefaultKeepLocalAfterGrow);
        }

        [Fact]
        public void GrowOverflow_KeepsLocalWhenOn_FallsBackGloballyWhenOff()
        {
            DMesh3 scene = MakeGrowOverflowScene();
            const double coarse = 0.4;

            double cOff = coarse;
            var wcOff = new WindingContouring(new[] { scene }, null, 1.5, false) {
                LocalRefinement = true,
                KeepLocalAfterGrow = false
            };
            DMesh3 mOff = wcOff.ContourRefined(ref cOff, maxLevels: 2, minEdges: 1);
            var sOff = WindingContouring.LastRefinementStats;
            AssertCleanSolid(mOff);
            Assert.True(sOff.UsedGlobalFallback,
                $"Expected global fallback when off: init={sOff.InitialLocalFraction:F4} final={sOff.FinalLocalFraction:F4}");
            Assert.False(sOff.KeptLocalAfterGrow);
            Assert.True(sOff.InitialRegionSurfaceCells <= wcOff.MaxLocalFraction * sOff.CoarseSurfaceCells);
            Assert.True(sOff.FinalRegionSurfaceCells > wcOff.MaxLocalFraction * sOff.CoarseSurfaceCells);

            double cOn = coarse;
            var wcOn = new WindingContouring(new[] { scene }, null, 1.5, false) {
                LocalRefinement = true,
                KeepLocalAfterGrow = true
            };
            DMesh3 mOn = wcOn.ContourRefined(ref cOn, maxLevels: 2, minEdges: 1);
            var sOn = WindingContouring.LastRefinementStats;
            AssertCleanSolid(mOn);
            Assert.False(sOn.UsedGlobalFallback);
            Assert.True(sOn.KeptLocalAfterGrow);
            Assert.True(sOn.GrowRounds >= 1);
            Assert.True(sOn.InitialRegionSurfaceCells <= wcOn.MaxLocalFraction * sOn.CoarseSurfaceCells);
            Assert.True(sOn.FinalRegionSurfaceCells > wcOn.MaxLocalFraction * sOn.CoarseSurfaceCells);
            Assert.True(wcOn.RefinedCells > 0);
            Assert.Equal(4, wcOn.RefineFactor);
            o.WriteLine($"GrowOverflow on: init={sOn.InitialLocalFraction:F4} final={sOn.FinalLocalFraction:F4} growRounds={sOn.GrowRounds} cells={wcOn.RefinedCells}");

            // Deterministic on second run
            double cOn2 = coarse;
            var wcOn2 = new WindingContouring(new[] { scene }, null, 1.5, false) {
                LocalRefinement = true,
                KeepLocalAfterGrow = true
            };
            DMesh3 mOn2 = wcOn2.ContourRefined(ref cOn2, maxLevels: 2, minEdges: 1);
            Assert.Equal(cOn, cOn2);
            Assert.Equal("", Invariance.Difference(mOn, mOn2));

            // Close geometrically to the global fallback result
            double diag = MeshRepairMetrics.TriangleBounds(scene).DiagonalLength;
            var hd = new MeshHausdorffDistance(mOff, mOn) {
                Symmetric = true,
                RelativeTolerance = 1e-3,
                PatchBound = true,
                MaxSubdivisions = 500000
            };
            Assert.True(hd.Compute());
            Assert.True(hd.UpperBound < 0.05 * diag, $"Hausdorff {hd.UpperBound} exceeded 5% of diag {diag}");
        }

        [Fact]
        public void InitialAboveMaxFraction_StillFallsBackBitIdentical()
        {
            DMesh3 scene = MakeHighInitialFractionScene();
            const double coarse = 0.35;

            double cOff = coarse;
            var wcOff = new WindingContouring(new[] { scene }, null, 2.0) {
                MaxLocalFraction = 0.5,
                KeepLocalAfterGrow = false
            };
            DMesh3 mOff = wcOff.ContourRefined(ref cOff, maxLevels: 2, minEdges: 1);
            var sOff = WindingContouring.LastRefinementStats;
            AssertCleanSolid(mOff);
            Assert.True(sOff.UsedGlobalFallback);
            Assert.False(sOff.KeptLocalAfterGrow);
            Assert.True(sOff.InitialRegionSurfaceCells > wcOff.MaxLocalFraction * sOff.CoarseSurfaceCells);

            double cOn = coarse;
            var wcOn = new WindingContouring(new[] { scene }, null, 2.0) {
                MaxLocalFraction = 0.5,
                KeepLocalAfterGrow = true
            };
            DMesh3 mOn = wcOn.ContourRefined(ref cOn, maxLevels: 2, minEdges: 1);
            var sOn = WindingContouring.LastRefinementStats;
            AssertCleanSolid(mOn);
            Assert.True(sOn.UsedGlobalFallback);
            Assert.False(sOn.KeptLocalAfterGrow);
            Assert.Equal(cOff, cOn);
            Assert.Equal("", Invariance.Difference(mOff, mOn));
        }

        [Fact]
        public void NewLevelAfterKeptGrow_StillFallsBackGlobally()
        {
            DMesh3 scene = MakeNewLevelAfterGrowOverflowScene();
            const double coarse = 0.4;

            double cOn = coarse;
            var wcOn = new WindingContouring(new[] { scene }, null, 1.5, false) {
                LocalRefinement = true,
                StepOneLevelAtATime = true,
                KeepLocalAfterGrow = true
            };
            DMesh3 mOn = wcOn.ContourRefined(ref cOn, maxLevels: 2, minEdges: 1);
            var sOn = WindingContouring.LastRefinementStats;
            o.WriteLine($"NewLevelAfterKeptGrow: init={sOn.InitialLocalFraction:F4} final={sOn.FinalLocalFraction:F4} growRounds={sOn.GrowRounds} usedGlobal={sOn.UsedGlobalFallback} kept={sOn.KeptLocalAfterGrow} factor={wcOn.RefineFactor}");
            AssertCleanSolid(mOn);
            Assert.True(sOn.GrowRounds >= 1, $"Expected grow round before level-2 overflow, got growRounds={sOn.GrowRounds}");
            Assert.True(sOn.InitialRegionSurfaceCells <= wcOn.MaxLocalFraction * sOn.CoarseSurfaceCells);
            Assert.True(sOn.FinalRegionSurfaceCells > wcOn.MaxLocalFraction * sOn.CoarseSurfaceCells);
            Assert.True(sOn.UsedGlobalFallback, "Expected newLevel above MaxLocalFraction after a kept grow to fall back globally");
            Assert.False(sOn.KeptLocalAfterGrow);
        }

        [Fact]
        public void ThreadDefault_SimilarityAll_ReuseAndCancel_WorkCleanly()
        {
            DMesh3 scene = MakeGrowOverflowScene();
            const double coarse = 0.4;
            bool prev = WindingContouring.DefaultKeepLocalAfterGrow;
            try {
                WindingContouring.DefaultKeepLocalAfterGrow = true;

                var baseSol = new MeshWindingNumberSolidify(scene) {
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
                Assert.True(baseStats.KeptLocalAfterGrow);
                Vector2d baseVolArea = MeshMeasurements.VolumeArea(baseOut, baseOut.TriangleIndices(), baseOut.GetVertex);

                foreach (Similarity sim in Similarity.All()) {
                    DMesh3 xInput = Invariance.Transformed(scene, sim);
                    var xSol = new MeshWindingNumberSolidify(xInput) {
                        Adaptive = true,
                        CellSize = coarse * sim.Scale,
                        MaxRefineLevels = 2,
                        MinRefineEdges = 1
                    };
                    Assert.True(xSol.Compute());
                    AssertCleanSolid(xSol.Result);
                    if (sim.IsExact)
                        Assert.Equal("", Invariance.Difference(baseOut, Invariance.MappedBack(xSol.Result, sim)));
                    else {
                        Vector2d xVolArea = MeshMeasurements.VolumeArea(xSol.Result, xSol.Result.TriangleIndices(),
                            vid => xSol.Result.GetVertex(vid) - sim.Translation);
                        double expectedVol = baseVolArea.x * sim.Scale * sim.Scale * sim.Scale;
                        double expectedArea = baseVolArea.y * sim.Scale * sim.Scale;
                        Assert.True(Math.Abs(xVolArea.x - expectedVol) / expectedVol < 0.03, $"{sim.Name}: vol");
                        Assert.True(Math.Abs(xVolArea.y - expectedArea) / expectedArea < 0.03, $"{sim.Name}: area");
                    }
                }
            } finally {
                WindingContouring.DefaultKeepLocalAfterGrow = prev;
            }
            Assert.True(WindingContouring.DefaultKeepLocalAfterGrow);

            // Reuse: second call with KeepLocalAfterGrow = false must clear KeptLocalAfterGrow
            var wc = new WindingContouring(new[] { scene }, null, 1.5, false) {
                LocalRefinement = true,
                KeepLocalAfterGrow = true
            };
            double c1 = coarse;
            DMesh3 m1 = wc.ContourRefined(ref c1, maxLevels: 2, minEdges: 1);
            AssertCleanSolid(m1);
            Assert.True(WindingContouring.LastRefinementStats.KeptLocalAfterGrow);

            wc.KeepLocalAfterGrow = false;
            double c2 = coarse;
            DMesh3 m2 = wc.ContourRefined(ref c2, maxLevels: 2, minEdges: 1);
            AssertCleanSolid(m2);
            Assert.False(WindingContouring.LastRefinementStats.KeptLocalAfterGrow);
            Assert.True(WindingContouring.LastRefinementStats.UsedGlobalFallback);

            // Cancel mid-refinement during grow round then recover cleanly on reuse
            bool shouldCancel = true;
            bool triggered = false;
            wc.KeepLocalAfterGrow = true;
            wc.CancelF = () => {
                if (shouldCancel && WindingContouring.LastRefinementStats != null && WindingContouring.LastRefinementStats.KeptLocalAfterGrow) {
                    triggered = true;
                    return true;
                }
                return false;
            };
            double cCan = coarse;
            Assert.Null(wc.ContourRefined(ref cCan, maxLevels: 2, minEdges: 1));
            Assert.True(triggered, "Expected CancelF to fire after KeptLocalAfterGrow became true");
            Assert.Null(WindingContouring.LastRefinementStats);

            shouldCancel = false;
            double cRec = coarse;
            DMesh3 mRec = wc.ContourRefined(ref cRec, maxLevels: 2, minEdges: 1);
            AssertCleanSolid(mRec);
            Assert.Equal(c1, cRec);
            Assert.Equal("", Invariance.Difference(m1, mRec));
        }
    }

    [Collection("DualContouringDiagnostics")]
    public class SolidifyKeepLocalAfterGrowNonManifoldTests
    {
        [Fact]
        public void NonManifoldRound_AfterKeptGrow_ContinuesRefining()
        {
            DMesh3 scene = SolidifyKeepLocalAfterGrowTests.MakeGrowOverflowScene();
            const double coarse = 0.4;
            Action<DualContouring> prev = DualContouring.GenerateFinished;
            bool injected = false;
            DualContouring.GenerateFinished = dc => {
                if (!injected && dc.CandidateCells != null && dc.CandidateCells.Any()) {
                    injected = true;
                    // Pick the candidate cell with minimum x (on the pedestal far from the gap, outside region)
                    Vector3i target = dc.CandidateCells.OrderBy(c => c.x).ThenBy(c => c.y).ThenBy(c => c.z).First();
                    dc.NonManifoldCells.Add(target);
                }
            };
            try {
                var wc = new WindingContouring(new[] { scene }, null, 1.5, false) {
                    LocalRefinement = true,
                    KeepLocalAfterGrow = true
                };
                double c = coarse;
                DMesh3 m = wc.ContourRefined(ref c, maxLevels: 2, minEdges: 1);
                var stats = WindingContouring.LastRefinementStats;
                Assert.True(injected);
                SolidifyKeepLocalAfterGrowTests.AssertCleanSolid(m);
                Assert.True(stats.KeptLocalAfterGrow);
                Assert.False(stats.UsedGlobalFallback);
                Assert.Equal(1, wc.NonManifoldRefinements);
            } finally {
                DualContouring.GenerateFinished = prev;
            }
        }
    }
}
