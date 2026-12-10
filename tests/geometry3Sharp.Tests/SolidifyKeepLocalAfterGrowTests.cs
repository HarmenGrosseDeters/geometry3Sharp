using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for WindingContouring.KeepLocalAfterGrow / DefaultKeepLocalAfterGrow (#2429):
    ///   - off by default and bit-identical to master across Similarity.All() and solidify tests,
    ///   - when on, if InitialRegionSurfaceCells &lt;= MaxLocalFraction * CoarseSurfaceCells and a grow
    ///     round pushes the region above MaxLocalFraction, keeps the local result instead of falling back globally,
    ///   - if InitialRegionSurfaceCells &gt; MaxLocalFraction * CoarseSurfaceCells, still falls back globally bit-identically,
    ///   - clean Similarity.All(), thread-static default reset, reuse, and mid-flight cancellation recovery.
    /// </summary>
    public class SolidifyKeepLocalAfterGrowTests
    {
        readonly ITestOutputHelper o;
        public SolidifyKeepLocalAfterGrowTests(ITestOutputHelper output) { o = output; }

        static readonly Quaterniond OffAxis =
            Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 23.0);

        static DMesh3 AddBox(Vector3d min, Vector3d max)
        {
            return new TrivialBox3Generator() {
                Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)),
                NoSharedVertices = false
            }.Generate().MakeDMesh();
        }

        // Two close thin slabs with a sub-cell gap rotated off-axis so grow rounds trigger on fine borders,
        // paired with a pedestal sized so InitialLocalFraction <= 0.5 and grown FinalLocalFraction > 0.5.
        static DMesh3 MakeGrowOverflowScene(double cell = 0.4)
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

        [Fact]
        public void DefaultOff_IsFalse_AndPreservesMasterBitIdenticalAcrossSimilarityAll()
        {
            Assert.False(WindingContouring.DefaultKeepLocalAfterGrow);

            DMesh3 scene = MakeGrowOverflowScene();
            const double coarse = 0.4;
            double cDef = coarse, cExplicitOff = coarse;
            var wcDef = new WindingContouring(new[] { scene }, null, 1.5, false) { LocalRefinement = true };
            var wcOff = new WindingContouring(new[] { scene }, null, 1.5, false) { LocalRefinement = true, KeepLocalAfterGrow = false };
            Assert.False(wcDef.KeepLocalAfterGrow);

            DMesh3 mDef = wcDef.ContourRefined(ref cDef, maxLevels: 2, minEdges: 1);
            var sDef = WindingContouring.LastRefinementStats;
            DMesh3 mOff = wcOff.ContourRefined(ref cExplicitOff, maxLevels: 2, minEdges: 1);
            Assert.NotNull(sDef);
            Assert.False(sDef.KeptLocalAfterGrow);
            Assert.Equal(cDef, cExplicitOff);
            Assert.Equal("", Invariance.Difference(mDef, mOff));
            AssertCleanSolid(mDef);
            o.WriteLine($"DefaultOff grow scene: init={sDef.InitialLocalFraction:F4} final={sDef.FinalLocalFraction:F4} usedGlobal={sDef.UsedGlobalFallback} factor={sDef.RefineFactor}");

            // Solidify across all Similarity.All() frames must remain deterministic and exact 2^k bit-identical when off
            var baseSol = new MeshWindingNumberSolidify(scene) {
                Adaptive = true,
                CellSize = coarse,
                MaxRefineLevels = 2,
                MinRefineEdges = 1
            };
            Assert.True(baseSol.Compute());
            DMesh3 baseOut = baseSol.Result;
            AssertCleanSolid(baseOut);
            ulong refHash = MeshHash(baseOut);

            var repeatSol = new MeshWindingNumberSolidify(new DMesh3(scene)) {
                Adaptive = true,
                CellSize = coarse,
                MaxRefineLevels = 2,
                MinRefineEdges = 1
            };
            Assert.True(repeatSol.Compute());
            Assert.Equal(refHash, MeshHash(repeatSol.Result));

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
            }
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
            Assert.False(WindingContouring.DefaultKeepLocalAfterGrow);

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
}
