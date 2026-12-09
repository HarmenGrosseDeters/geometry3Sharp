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
            Quaterniond tilt = Quaterniond.AxisAngleD(Vector3d.AxisX, 12.0);
            foreach (int vid in mesh.VertexIndices())
                mesh.SetVertex(vid, tilt * mesh.GetVertex(vid));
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
            Assert.Equal(MeshHash(meshA), MeshHash(meshB));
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
        public void StepOneLevelAtATime_GlobalPath_WorksCleanly()
        {
            DMesh3 input = MakeThinGapPlate(halfXY: 1.0, thickness: 0.4, gapSize: 0.16, withBulkyPedestal: false);
            double cellStep = 0.25;
            var wcStep = new WindingContouring(new[] { input }, null, 2.0) {
                LocalRefinement = false,
                StepOneLevelAtATime = true
            };
            DMesh3 meshStep = wcStep.ContourRefined(ref cellStep, maxLevels: 2, minEdges: 1);
            var statsStep = WindingContouring.LastRefinementStats;
            AssertCleanSolid(meshStep);
            Assert.True(statsStep.RefineFactor >= 2, $"Expected RefineFactor >= 2, got {statsStep.RefineFactor}");
            Assert.True(statsStep.RefineSteps >= 1, $"Expected RefineSteps >= 1, got {statsStep.RefineSteps}");
        }

        [Fact]
        public void ThreadStaticDefaults_ReuseAndDeterminism_BitIdentical()
        {
            DMesh3 input = MakeThinGapPlate(halfXY: 1.0, thickness: 0.4, gapSize: 0.14, withBulkyPedestal: true);
            bool prevKeep = WindingContouring.DefaultKeepLocalAboveMaxFraction;
            bool prevStep = WindingContouring.DefaultStepOneLevelAtATime;
            try {
                WindingContouring.DefaultKeepLocalAboveMaxFraction = true;
                WindingContouring.DefaultStepOneLevelAtATime = true;

                var solidify = new MeshWindingNumberSolidify(input) {
                    CellSize = 0.25,
                    MaxRefineLevels = 2,
                    MinRefineEdges = 1
                };
                Assert.True(solidify.Compute());
                DMesh3 first = solidify.Result;
                var stats1 = WindingContouring.LastRefinementStats;
                AssertCleanSolid(first);
                Assert.False(stats1.UsedGlobalFallback);

                // Reuse the same MeshWindingNumberSolidify instance
                Assert.True(solidify.Compute());
                DMesh3 second = solidify.Result;
                AssertCleanSolid(second);
                Assert.Equal(MeshHash(first), MeshHash(second));
            } finally {
                WindingContouring.DefaultKeepLocalAboveMaxFraction = prevKeep;
                WindingContouring.DefaultStepOneLevelAtATime = prevStep;
            }
            Assert.False(WindingContouring.DefaultKeepLocalAboveMaxFraction);
            Assert.False(WindingContouring.DefaultStepOneLevelAtATime);
        }

        [Fact]
        public void KeepLocalAboveMaxFraction_SimilarityInvariance_PreservesCleanSolidAndVolume()
        {
            DMesh3 baseInput = MakeThinGapPlate(halfXY: 1.0, thickness: 0.4, gapSize: 0.14, withBulkyPedestal: false);
            double baseCell = 0.25;
            var wcBase = new WindingContouring(new[] { baseInput }, null, 2.0) {
                MaxLocalFraction = 0.1,
                KeepLocalAboveMaxFraction = true
            };
            DMesh3 baseOut = wcBase.ContourRefined(ref baseCell, maxLevels: 2, minEdges: 1);
            AssertCleanSolid(baseOut);
            Vector2d baseVolArea = MeshMeasurements.VolumeArea(baseOut, baseOut.TriangleIndices(), baseOut.GetVertex);

            // Rigid rotation + translation + uniform scale 3.0
            DMesh3 xformed = new DMesh3(baseInput);
            Quaterniond rot = Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37.0);
            Vector3d shift = new Vector3d(12.5, -7.25, 4.75);
            const double scale = 3.0;
            foreach (int vid in xformed.VertexIndices())
                xformed.SetVertex(vid, rot * (scale * xformed.GetVertex(vid)) + shift);

            double xCell = baseCell * scale;
            var wcX = new WindingContouring(new[] { xformed }, null, 2.0) {
                MaxLocalFraction = 0.1,
                KeepLocalAboveMaxFraction = true
            };
            DMesh3 xOut = wcX.ContourRefined(ref xCell, maxLevels: 2, minEdges: 1);
            AssertCleanSolid(xOut);
            Assert.False(WindingContouring.LastRefinementStats.UsedGlobalFallback);
            Vector2d xVolArea = MeshMeasurements.VolumeArea(xOut, xOut.TriangleIndices(), xOut.GetVertex);

            double expectedVol = baseVolArea.x * scale * scale * scale;
            double expectedArea = baseVolArea.y * scale * scale;
            Assert.True(Math.Abs(xVolArea.x - expectedVol) / expectedVol < 0.02,
                $"Volume mismatch: got {xVolArea.x}, expected {expectedVol}");
            Assert.True(Math.Abs(xVolArea.y - expectedArea) / expectedArea < 0.02,
                $"Area mismatch: got {xVolArea.y}, expected {expectedArea}");
        }
    }
}
