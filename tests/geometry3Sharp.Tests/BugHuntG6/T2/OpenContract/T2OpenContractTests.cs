using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG6.T2.OpenContract
{
    /// <summary>
    /// Minimal standalone red tests for the 5 OpenContract items of Bug Hunt Wave T2
    /// where public docs are genuinely silent or contradictory.
    /// Procedural inputs only; net48-compatible; zero external files.
    /// </summary>
    public class T2OpenContractTests
    {
        static DMesh3 MakeBox(Vector3d min, Vector3d max)
        {
            return T2RandomGenerator.MakeBox(min, max, 2);
        }

        [Fact]
        public void OC01_MeshMeshCut_Obsolete_RefuseContact_TransversalIntegerBoxes_MissesSegmentWithZeroFailures()
        {
#pragma warning disable 618
            // [Obsolete] MeshMeshCut with RefuseContact = true on clean integer boxes (zero contact).
            // Competing docs: [Obsolete] not-robust vs XML doc claiming transversal cuts are handled and uninserted segments count in FailedSegmentInsertions.
            DMesh3 target = MakeBox(new Vector3d(0, 0, 0), new Vector3d(10, 10, 10));
            DMesh3 cutter = MakeBox(new Vector3d(6, 6, 8), new Vector3d(9, 8, 12));

            var mmc = new MeshMeshCut { Target = target, CutMesh = cutter, RefuseContact = true };
            mmc.Compute();
            Assert.Equal(MeshMeshCut.CutStatus.Ok, mmc.Status);
            Assert.Equal(0, mmc.FailedSegmentInsertions);
            mmc.RemoveContained();
#pragma warning restore 618

            double areaZ10 = 0.0;
            foreach (int t in target.TriangleIndices()) {
                Index3i tv = target.GetTriangle(t);
                if (Math.Abs(target.GetVertex(tv.a).z - 10.0) < 1e-6 &&
                    Math.Abs(target.GetVertex(tv.b).z - 10.0) < 1e-6 &&
                    Math.Abs(target.GetVertex(tv.c).z - 10.0) < 1e-6)
                    areaZ10 += target.GetTriArea(t);
            }
            Assert.True(Math.Abs(areaZ10 - 94.0) < 1e-6,
                $"Expected top-face remaining area 94.0 (100 - 6), got {areaZ10:G8} with FailedSegmentInsertions=0");
        }

        [Fact]
        public void OC02_SolidPlaneCut_SeparateInsideOutThinPlate_SilentlyDroppedViaPipeline()
        {
            // Competing docs: SolidPlaneCut promises to refuse inside-out components (InconsistentOrientation) and exposes no DroppedInsideOutComponents,
            // vs delegating to SolidBooleanPipeline (#1555 1e-5*Extent drop) and noting parts thinner than ~1e-6*diag may be dropped.
            DMesh3 m = MakeBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            DMesh3 plate = MakeBox(new Vector3d(2, 0, 0), new Vector3d(3, 1, 1e-6));
            plate.ReverseOrientation();
            MeshEditor.Append(m, plate);

            var cut = new SolidPlaneCut(m, new Vector3d(0.5, 0.5, 0.5), Vector3d.AxisZ);
            bool ok = cut.Compute();
            Assert.False(ok);
            Assert.Equal(SolidPlaneCut.CutStatus.InconsistentOrientation, cut.Status);
        }

        [Fact]
        public void OC03_ExactMeshPartition_Seed3142_SafeRoundingFalse_ExtractMaterialReturnsOpenMesh()
        {
            // Found by random campaign T2_Campaign_03 (seed=3142): SafeRounding=false, StrictRounding=false returns
            // Status=Success with RoundingClean=false (marked!), yet ExtractMaterial(3) returns an open mesh (edge (9,10)).
            // Competing docs: ExtractMaterial XML doc ("Closed 2-manifold DMesh3") vs RoundingClean=false warning / ToleranceBandBoolean's "when RoundingClean is true".
            var sc = T2RandomGenerator.BuildCleanSolidScene(3142, 2, 4);
            var part = new ExactMeshPartition(sc.Solids) {
                Rule = PartitionMaterialRule.LowestIndexWins,
                SafeRounding = false,
                StrictRounding = false
            };
            Assert.True(part.Compute());
            Assert.Equal(PartitionStatus.Success, part.Status);
            DMesh3 m3 = part.ExtractMaterial(3);
            Assert.Equal("", T2IndependentOracle.ClosedManifold(m3));
        }

        [Fact]
        public void OC04_SolidBooleanPipeline_RepairOnRefusal_ChangesCleanRunWithThinInsideOutResidue()
        {
            // Competing docs in booleans-and-imprint.md: "A call that gives a clean solid ... without the option returns
            // the same mesh with it, bit for bit" vs "a closed part that is inside out ... is turned on a copy before the first run (TurnParts)".
            DMesh3 a = MakeBox(new Vector3d(0, 0, 0), new Vector3d(10, 10, 10));
            DMesh3 thin = MakeBox(new Vector3d(20, 20, 20), new Vector3d(21, 21, 20 + 5e-6));
            thin.ReverseOrientation();
            MeshEditor.Append(a, thin);
            DMesh3 b = MakeBox(new Vector3d(5, 0, 0), new Vector3d(15, 10, 10));

            var pOff = new SolidBooleanPipeline(new[] { new DMesh3(a), new DMesh3(b) }, ExactMeshBoolean.Operations.Union) {
                RepairOnRefusal = false
            };
            var pOn = new SolidBooleanPipeline(new[] { new DMesh3(a), new DMesh3(b) }, ExactMeshBoolean.Operations.Union) {
                RepairOnRefusal = true
            };
            Assert.True(pOff.Compute());
            Assert.True(pOff.Report.Clean);
            Assert.True(pOn.Compute());
            Assert.True(pOn.Report.Clean);
            Assert.Equal(pOff.Result.TriangleCount, pOn.Result.TriangleCount);
        }

        [Fact]
        public void OC05_SolidBooleanPipeline_StatedSheetPlusUnstatedOpenTool_RefusalPrecedence()
        {
            // Competing docs: "Sheet gives the sheet role with its own refusal (BooleanFailed, SheetReason) and no fallback"
            // vs "Several open tools are all tried as sheets; one refusal sends the run to the fallback for all of them".
            DMesh3 work = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));
            DMesh3 shortSheet = T2RandomGenerator.MakeRectSheet(
                new Vector3d(2, 2, 2), Vector3d.AxisX, Vector3d.AxisY, 1.5, 1.5, 2);
            DMesh3 openTool = MakeBox(new Vector3d(0.5, 0.5, 0.5), new Vector3d(1.5, 1.5, 1.5));
            openTool.RemoveTriangle(0, false, false);

            var pipe = new SolidBooleanPipeline(new[] { work, shortSheet, openTool }, ExactMeshBoolean.Operations.Difference) {
                InputRoles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet },
                InputRepair = SolidBooleanPipeline.InputRepairModes.Refuse,
                SheetExtension = SolidBooleanPipeline.SheetExtensionModes.Off
            };
            Assert.False(pipe.Compute());
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.BooleanFailed, pipe.Status);
            Assert.Equal(ExactMeshBoolean.SheetRefusal.RimInsideWorkpiece, pipe.SheetReason);
        }
    }
}
