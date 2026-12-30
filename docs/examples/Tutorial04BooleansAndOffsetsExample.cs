// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Tutorial 4 ("Then and Now" — Booleans, Contouring, and Offsets):
    /// compares the classic 1.0.324 voxel/implicit CSG and MarchingCubes offset workflow against
    /// modern ExactMesh chains, SolidBooleanPipeline diagnostics/repair, DualContouring (ExactHermite),
    /// certified MeshOffset, and feature-preserving MeshMiteredOffset.
    /// </summary>
    public static class Tutorial04BooleansAndOffsetsExample
    {
        public sealed class BooleanComparisonResult
        {
            public DMesh3 BlockMesh;
            public DMesh3 StepMesh;
            public DMesh3 BoreMesh;
            public DMesh3 VoxelBooleanMesh;
            public DMesh3 ExactBooleanMesh;

            public double ExactExpectedVolume;
            public int VoxelTriangles;
            public double VoxelVolume;
            public double VoxelVolumeErrorPct;
            public double VoxelHausdorffToExact;
            public string VoxelCleanReason;

            public int ExactTriangles;
            public double ExactVolume;
            public double ExactVolumeErrorPct;
            public string ExactCleanReason;
            public bool ExactRoundingClean;
        }

        public sealed class PipelineDiagnosticResult
        {
            public SolidBooleanPipeline.PipelineStatus RefuseStatus;
            public bool DiagnosedInput0Closed;
            public int DiagnosedInput0BoundaryEdges;
            public bool DiagnosedInput1InsideOut;
            public int RemediationCount;
            public string FirstRemediationAction;

            public SolidBooleanPipeline.PipelineStatus RepairedStatus;
            public SolidBooleanResultKind RepairedKind;
            public bool RepairedClean;
            public string RepairedNotCleanReason;
            public int RepairedCount;
            public int RepairedTriangles;
            public double RepairedVolume;
            public DMesh3 RepairedMesh;
        }

        public sealed class ContouringAndOffsetResult
        {
            public DMesh3 InputLBlock;
            public DMesh3 AnalyticStepTarget;
            public DMesh3 DualContourExactMesh;
            public DMesh3 DualContourFastMesh;
            public DMesh3 ClassicSdfOffsetMesh;
            public DMesh3 CertifiedOffsetMesh;
            public DMesh3 MiteredOutwardMesh;
            public DMesh3 MiteredInwardMesh;

            public double OffsetDistance;
            public double DualContourCellSize;
            public double ClassicCellSize;

            public double AnalyticCornerErrorExact;
            public double AnalyticCornerErrorFast;
            public double DualContourExactHausdorff;
            public double DualContourFastHausdorff;
            public bool DualContourExactSelfIntFree;
            public int DualContourExactTriangles;
            public int DualContourFastTriangles;

            public double InputVolume;
            public int ClassicOffsetTriangles;
            public double ClassicOffsetVolume;
            public string ClassicOffsetCleanReason;

            public gs.MeshOffset.Status CertifiedStatus;
            public bool CertifiedBandValid;
            public bool CertifiedSelfIntFree;
            public double CertifiedBandDeviation;
            public double CertifiedUsedCellSize;
            public int CertifiedOffsetTriangles;
            public double CertifiedOffsetVolume;

            public gs.MeshMiteredOffset.OffsetStatus MiteredOutwardStatus;
            public bool MiteredOutwardRoundingClean;
            public string MiteredOutwardCleanReason;
            public int MiteredOutwardTriangles;
            public double MiteredOutwardVolume;

            public gs.MeshMiteredOffset.OffsetStatus MiteredInwardStatus;
            public bool MiteredInwardRoundingClean;
            public string MiteredInwardCleanReason;
            public int MiteredInwardTriangles;
            public double MiteredInwardVolume;
        }

        public static DMesh3 BuildSlottedBlock(out DMesh3 stepCut, out DMesh3 boreCut)
        {
            DMesh3 block = new TrivialBox3Generator() {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(2.0, 1.0, 1.2)))
            }.Generate().MakeDMesh();

            stepCut = new TrivialBox3Generator() {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0.6, -0.15, 0.65), new Vector3d(2.2, 1.15, 1.4)))
            }.Generate().MakeDMesh();

            boreCut = new CappedCylinderGenerator() {
                BaseRadius = 0.2f,
                TopRadius = 0.2f,
                Height = 1.4f,
                Slices = 24
            }.Generate().MakeDMesh();
            MeshTransforms.Translate(boreCut, new Vector3d(1.3, -0.2, 0.325));

            return block;
        }

        public static DMesh3 BuildCreasedLBlock()
        {
            DMesh3 baseBar = new TrivialBox3Generator() {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(2.4, 1.0, 0.8)))
            }.Generate().MakeDMesh();
            DMesh3 uprightBar = new TrivialBox3Generator() {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(0.8, 1.0, 2.0)))
            }.Generate().MakeDMesh();

            var op = new ExactMeshBoolean(baseBar, uprightBar, ExactMeshBoolean.Operations.Union);
            if (!op.Compute() || !op.RoundingClean || op.Result == null)
                throw new InvalidOperationException("Failed to build L-block fixture: " + op.Error);
            return op.Result;
        }

        /// <summary>
        /// Section 1: Compares the classic 1.0.324 voxel SDF difference + MarchingCubes pipeline against
        /// an ExactMesh lazy boolean chain on a crisp slotted mechanical block.
        /// </summary>
        public static BooleanComparisonResult CompareVoxelVsExactBoolean(double voxelCellSize = 0.08)
        {
            DMesh3 stepCut;
            DMesh3 boreCut;
            DMesh3 block = BuildSlottedBlock(out stepCut, out boreCut);

            // <snippet:t04_voxel_boolean>
            int exactBand = (int)Math.Ceiling(0.6 / voxelCellSize) + 2;
            MeshSignedDistanceGrid blockSdf = new MeshSignedDistanceGrid(block, voxelCellSize) { ExactBandWidth = exactBand };
            MeshSignedDistanceGrid stepSdf = new MeshSignedDistanceGrid(stepCut, voxelCellSize) { ExactBandWidth = exactBand };
            MeshSignedDistanceGrid boreSdf = new MeshSignedDistanceGrid(boreCut, voxelCellSize) { ExactBandWidth = exactBand };
            blockSdf.Compute();
            stepSdf.Compute();
            boreSdf.Compute();

            BoundedImplicitFunction3d blockImplicit = new DenseGridTrilinearImplicit(blockSdf);
            BoundedImplicitFunction3d stepImplicit = new DenseGridTrilinearImplicit(stepSdf);
            BoundedImplicitFunction3d boreImplicit = new DenseGridTrilinearImplicit(boreSdf);
            var afterStep = new ImplicitDifference3d { A = blockImplicit, B = stepImplicit };
            var afterBore = new ImplicitDifference3d { A = afterStep, B = boreImplicit };

            AxisAlignedBox3d bounds = block.CachedBounds;
            bounds.Expand(2.0 * voxelCellSize);
            var mc = new MarchingCubes {
                Implicit = afterBore,
                IsoValue = 0.0,
                Bounds = bounds,
                CubeSize = voxelCellSize
            };
            mc.Generate();
            DMesh3 voxelResult = mc.Mesh;
            // </snippet:t04_voxel_boolean>

            // <snippet:t04_exact_chain>
            ExactMeshBoolean exactOp = ExactMesh.FromDMesh(block)
                .Difference(ExactMesh.FromDMesh(stepCut))
                .Difference(ExactMesh.FromDMesh(boreCut))
                .ToBoolean();
            if (!exactOp.Compute() || !exactOp.RoundingClean || exactOp.Result == null)
                throw new InvalidOperationException("ExactMesh boolean failed: " + exactOp.Error);
            DMesh3 exactResult = exactOp.Result;
            // </snippet:t04_exact_chain>

            double boreExactCrossSectionArea = MeshMeasurements.VolumeArea(
                boreCut, boreCut.TriangleIndices(), boreCut.GetVertex).x / (double)1.4f;
            double blockMinusStep = 2.0 * 1.0 * 1.2 - (1.4 * 1.0 * 0.55);
            double expectedVolume = blockMinusStep - boreExactCrossSectionArea * 1.0;

            double voxelVolume = MeshMeasurements.VolumeArea(
                voxelResult, voxelResult.TriangleIndices(), voxelResult.GetVertex).x;
            double exactVolume = MeshMeasurements.VolumeArea(
                exactResult, exactResult.TriangleIndices(), exactResult.GetVertex).x;

            double hausdorffUpper = SymmetricHausdorffUpper(voxelResult, exactResult);

            return new BooleanComparisonResult {
                BlockMesh = block,
                StepMesh = stepCut,
                BoreMesh = boreCut,
                VoxelBooleanMesh = voxelResult,
                ExactBooleanMesh = exactResult,
                ExactExpectedVolume = expectedVolume,
                VoxelTriangles = voxelResult.TriangleCount,
                VoxelVolume = voxelVolume,
                VoxelVolumeErrorPct = 100.0 * Math.Abs(voxelVolume - expectedVolume) / expectedVolume,
                VoxelHausdorffToExact = hausdorffUpper,
                VoxelCleanReason = MeshRobustRepair.NotCleanReason(voxelResult),
                ExactTriangles = exactResult.TriangleCount,
                ExactVolume = exactVolume,
                ExactVolumeErrorPct = 100.0 * Math.Abs(exactVolume - expectedVolume) / expectedVolume,
                ExactCleanReason = MeshRobustRepair.NotCleanReason(exactResult),
                ExactRoundingClean = exactOp.RoundingClean
            };
        }

        /// <summary>
        /// Section 2: Runs SolidBooleanPipeline.Diagnose() on broken soup inputs (an open cracked housing
        /// and an inside-out cutter), reads diagnostics and typed remediations, and executes the opt-in repair route.
        /// </summary>
        public static PipelineDiagnosticResult RunPipelineDiagnoseAndRepair()
        {
            DMesh3 crackedBase = new GridBox3Generator() {
                EdgeVertices = 4,
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(2.0, 1.0, 1.0)))
            }.Generate().MakeDMesh();

            // Delete a corner triangle on the side away from the cutter to simulate an open soup defect.
            int tidToRemove = -1;
            foreach (int tid in crackedBase.TriangleIndices()) {
                Vector3d c = crackedBase.GetTriCentroid(tid);
                if (c.x > 1.75 && c.y > 0.75 && c.z > 0.75) {
                    tidToRemove = tid;
                    break;
                }
            }
            if (tidToRemove < 0 || crackedBase.RemoveTriangle(tidToRemove) != MeshResult.Ok)
                throw new InvalidOperationException("Failed to create open hole on base box.");

            DMesh3 invertedTool = new TrivialBox3Generator() {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0.4, 0.25, 0.3), new Vector3d(1.2, 0.75, 1.2)))
            }.Generate().MakeDMesh();
            invertedTool.ReverseOrientation(false);

            // <snippet:t04_pipeline_diagnose>
            var strictPipeline = new SolidBooleanPipeline(crackedBase, invertedTool, ExactMeshBoolean.Operations.Difference);
            bool diagnosedClean = strictPipeline.Diagnose();
            SolidBooleanReport diagReport = strictPipeline.Report;

            var repairedPipeline = new SolidBooleanPipeline(crackedBase, invertedTool, ExactMeshBoolean.Operations.Difference) {
                InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepair,
                Orientation = ExactMeshBoolean.OrientationModes.ByNesting,
                TargetFraction = 0.5,
                PreventSelfIntersections = true
            };
            bool ok = repairedPipeline.Compute();
            // </snippet:t04_pipeline_diagnose>

            if (diagnosedClean)
                throw new InvalidOperationException("Broken inputs unexpectedly diagnosed as clean.");
            if (!ok || repairedPipeline.Result == null)
                throw new InvalidOperationException("Repaired pipeline failed: " + repairedPipeline.Error);

            double repairedVolume = MeshMeasurements.VolumeArea(
                repairedPipeline.Result, repairedPipeline.Result.TriangleIndices(), repairedPipeline.Result.GetVertex).x;

            return new PipelineDiagnosticResult {
                RefuseStatus = strictPipeline.Status,
                DiagnosedInput0Closed = diagReport.InputDiagnostics[0].Closed,
                DiagnosedInput0BoundaryEdges = diagReport.InputDiagnostics[0].BoundaryEdgeCount,
                DiagnosedInput1InsideOut = diagReport.InputDiagnostics[1].IsInsideOut,
                RemediationCount = diagReport.Remediations.Count,
                FirstRemediationAction = diagReport.Remediations.Count > 0 ? diagReport.Remediations[0].ActionId : "",
                RepairedStatus = repairedPipeline.Status,
                RepairedKind = repairedPipeline.Report.ResultKind,
                RepairedClean = repairedPipeline.Report.Clean,
                RepairedNotCleanReason = repairedPipeline.Report.NotCleanReason,
                RepairedCount = repairedPipeline.Report.RepairedInputs.Count,
                RepairedTriangles = repairedPipeline.Result.TriangleCount,
                RepairedVolume = repairedVolume,
                RepairedMesh = repairedPipeline.Result
            };
        }

        /// <summary>
        /// Section 3: Compares DualContouring (ExactHermite = true vs false) on an analytic stepped CSG field,
        /// then compares classic MeshSignedDistanceGrid + MarchingCubes offsetting against certified MeshOffset
        /// and exact flat-plane MeshMiteredOffset (outward and inward) on a creased L-block.
        /// </summary>
        public static ContouringAndOffsetResult CompareContouringAndOffsets(
            double offsetDistance = 0.12,
            double dualContourCellSize = 0.14,
            double classicCellSize = 0.08)
        {
            DMesh3 lBlock = BuildCreasedLBlock();
            double inputVolume = MeshMeasurements.VolumeArea(
                lBlock, lBlock.TriangleIndices(), lBlock.GetVertex).x;

            var outerBox = new ImplicitAxisAlignedBox3d {
                AABox = new AxisAlignedBox3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(1.6, 1.0, 1.0))
            };
            var notchBox = new ImplicitAxisAlignedBox3d {
                AABox = new AxisAlignedBox3d(new Vector3d(0.85, -0.2, 0.45), new Vector3d(1.9, 1.2, 1.3))
            };
            var steppedField = new ImplicitDifference3d { A = outerBox, B = notchBox };
            AxisAlignedBox3d dcBounds = outerBox.Bounds();
            dcBounds.Expand(2.0 * dualContourCellSize);

            // <snippet:t04_sdf_and_dual_contouring>
            var dcExact = new DualContouring {
                Implicit = steppedField,
                Bounds = dcBounds,
                CellSize = dualContourCellSize,
                InsideIsLess = true,
                ExactHermite = true
            };
            dcExact.Generate();

            var dcFast = new DualContouring {
                Implicit = steppedField,
                Bounds = dcBounds,
                CellSize = dualContourCellSize,
                InsideIsLess = true,
                ExactHermite = false,
                QEFEigenTolerance = 0.1
            };
            dcFast.Generate();

            int sdfBand = (int)Math.Ceiling(offsetDistance / classicCellSize) + 2;
            var lSdf = new MeshSignedDistanceGrid(lBlock, classicCellSize) { ExactBandWidth = sdfBand };
            lSdf.Compute();
            AxisAlignedBox3d mcBounds = lBlock.CachedBounds;
            mcBounds.Expand(offsetDistance + 2.0 * classicCellSize);
            var mcOffset = new MarchingCubes {
                Implicit = new DenseGridTrilinearImplicit(lSdf),
                IsoValue = offsetDistance,
                Bounds = mcBounds,
                CubeSize = classicCellSize
            };
            mcOffset.Generate();
            // </snippet:t04_sdf_and_dual_contouring>

            DMesh3 analyticTarget = BuildAnalyticSteppedReference();

            // Compare DC QEF vertex snap accuracy at the 3-plane inner corner (0.85, 1.0, 0.45) and symmetric Hausdorff bound.
            Vector3d targetCreaseCorner = new Vector3d(0.85, 1.0, 0.45);
            double dcExactCornerErr = NearestVertexDistance(dcExact.Mesh, targetCreaseCorner);
            double dcFastCornerErr = NearestVertexDistance(dcFast.Mesh, targetCreaseCorner);
            double dcExactHausdorff = SymmetricHausdorffUpper(dcExact.Mesh, analyticTarget);
            double dcFastHausdorff = SymmetricHausdorffUpper(dcFast.Mesh, analyticTarget);

            // <snippet:t04_certified_and_mitered_offsets>
            var certifiedOffset = new MeshOffset(lBlock, offsetDistance) {
                RelativeCellSize = 0.35
            };
            bool certifiedOk = certifiedOffset.Compute();

            #pragma warning disable G3EXP005
            var miteredOutward = new MeshMiteredOffset {
                Mesh = lBlock,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = offsetDistance,
                MiterLimit = 4.0
            };
            bool outwardOk = miteredOutward.Compute();

            var miteredInward = new MeshMiteredOffset {
                Mesh = lBlock,
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = offsetDistance,
                MiterLimit = 4.0
            };
            bool inwardOk = miteredInward.Compute();
            #pragma warning restore G3EXP005
            // </snippet:t04_certified_and_mitered_offsets>

            if (!certifiedOk || certifiedOffset.Result == null)
                throw new InvalidOperationException("MeshOffset failed: " + certifiedOffset.ResultStatus);
            if (!outwardOk || miteredOutward.Result == null)
                throw new InvalidOperationException("MeshMiteredOffset outward failed: " + miteredOutward.Error);
            if (!inwardOk || miteredInward.Result == null)
                throw new InvalidOperationException("MeshMiteredOffset inward failed: " + miteredInward.Error);

            double mcOffsetVol = MeshMeasurements.VolumeArea(
                mcOffset.Mesh, mcOffset.Mesh.TriangleIndices(), mcOffset.Mesh.GetVertex).x;
            double certVol = MeshMeasurements.VolumeArea(
                certifiedOffset.Result, certifiedOffset.Result.TriangleIndices(), certifiedOffset.Result.GetVertex).x;
            double miterOutVol = MeshMeasurements.VolumeArea(
                miteredOutward.Result, miteredOutward.Result.TriangleIndices(), miteredOutward.Result.GetVertex).x;
            double miterInVol = MeshMeasurements.VolumeArea(
                miteredInward.Result, miteredInward.Result.TriangleIndices(), miteredInward.Result.GetVertex).x;

            return new ContouringAndOffsetResult {
                InputLBlock = lBlock,
                AnalyticStepTarget = analyticTarget,
                DualContourExactMesh = dcExact.Mesh,
                DualContourFastMesh = dcFast.Mesh,
                ClassicSdfOffsetMesh = mcOffset.Mesh,
                CertifiedOffsetMesh = certifiedOffset.Result,
                MiteredOutwardMesh = miteredOutward.Result,
                MiteredInwardMesh = miteredInward.Result,
                OffsetDistance = offsetDistance,
                DualContourCellSize = dualContourCellSize,
                ClassicCellSize = classicCellSize,
                AnalyticCornerErrorExact = dcExactCornerErr,
                AnalyticCornerErrorFast = dcFastCornerErr,
                DualContourExactHausdorff = dcExactHausdorff,
                DualContourFastHausdorff = dcFastHausdorff,
                DualContourExactSelfIntFree = dcExact.SelfIntersectionFree,
                DualContourExactTriangles = dcExact.Mesh.TriangleCount,
                DualContourFastTriangles = dcFast.Mesh.TriangleCount,
                InputVolume = inputVolume,
                ClassicOffsetTriangles = mcOffset.Mesh.TriangleCount,
                ClassicOffsetVolume = mcOffsetVol,
                ClassicOffsetCleanReason = MeshRobustRepair.NotCleanReason(mcOffset.Mesh),
                CertifiedStatus = certifiedOffset.ResultStatus,
                CertifiedBandValid = certifiedOffset.BandCertified,
                CertifiedSelfIntFree = certifiedOffset.SelfIntersectionFree,
                CertifiedBandDeviation = certifiedOffset.BandDeviation,
                CertifiedUsedCellSize = certifiedOffset.UsedCellSize,
                CertifiedOffsetTriangles = certifiedOffset.Result.TriangleCount,
                CertifiedOffsetVolume = certVol,
                MiteredOutwardStatus = miteredOutward.Status,
                MiteredOutwardRoundingClean = miteredOutward.RoundingClean,
                MiteredOutwardCleanReason = MeshRobustRepair.NotCleanReason(miteredOutward.Result),
                MiteredOutwardTriangles = miteredOutward.Result.TriangleCount,
                MiteredOutwardVolume = miterOutVol,
                MiteredInwardStatus = miteredInward.Status,
                MiteredInwardRoundingClean = miteredInward.RoundingClean,
                MiteredInwardCleanReason = MeshRobustRepair.NotCleanReason(miteredInward.Result),
                MiteredInwardTriangles = miteredInward.Result.TriangleCount,
                MiteredInwardVolume = miterInVol
            };
        }

        static double SymmetricHausdorffUpper(DMesh3 a, DMesh3 b)
        {
            var hd = new MeshHausdorffDistance(a, b) { Symmetric = true };
            if (!hd.Compute())
                throw new InvalidOperationException("MeshHausdorffDistance failed (empty, non-finite, or cancelled).");
            return hd.UpperBound;
        }

        static double NearestVertexDistance(DMesh3 mesh, Vector3d target)
        {
            double bestSq = double.PositiveInfinity;
            foreach (int vid in mesh.VertexIndices()) {
                double dSq = mesh.GetVertex(vid).DistanceSquared(target);
                if (dSq < bestSq)
                    bestSq = dSq;
            }
            return Math.Sqrt(bestSq);
        }

        static DMesh3 BuildAnalyticSteppedReference()
        {
            DMesh3 outer = new TrivialBox3Generator() {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(1.6, 1.0, 1.0)))
            }.Generate().MakeDMesh();
            DMesh3 notch = new TrivialBox3Generator() {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0.85, -0.2, 0.45), new Vector3d(1.9, 1.2, 1.3)))
            }.Generate().MakeDMesh();
            var op = new ExactMeshBoolean(outer, notch, ExactMeshBoolean.Operations.Difference);
            if (!op.Compute() || op.Result == null)
                throw new InvalidOperationException("Reference box build failed.");
            return op.Result;
        }
    }
}
