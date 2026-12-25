// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Compiled companion to Tutorial 3 (Then and Now: Remeshing, Quality, Adaptive Sizing, and Repair).
    /// Procedural inputs compare unconstrained remeshing against ApplySafePreset, RemeshQualityPass,
    /// RemeshCertificate, RemeshSizing, MeshAutoRepair, MeshRobustRepair, and MeshAlphaWrap.
    /// </summary>
    public static class Tutorial03RemeshingAndRepairExample
    {
        public struct CreasedRemeshComparison
        {
            public DMesh3 InputMesh;
            public DMesh3 ClassicMesh;
            public DMesh3 SafeMesh;
            public DMesh3 QualityMesh;
            public int InputTriangles;
            public int ClassicTriangles;
            public int SafeTriangles;
            public int QualityTriangles;
            public double ClassicMinAngleDeg;
            public double ClassicWorst1PctDeg;
            public int ClassicDegenerate;
            public int ClassicSelfIntersections;
            public double ClassicMaxHausdorff;
            public double SafeMinAngleDeg;
            public double SafeWorst1PctDeg;
            public int SafeSelfIntersections;
            public double QualityMinAngleDeg;
            public double QualityWorst1PctDeg;
            public int QualitySelfIntersections;
            public RemeshQualityStatus QualityStatus;
            public int QualityOpsApplied;
            public double QualityHausdorffForward;
            public double QualityHausdorffBackward;
            public bool CertificatePassed;
            public bool CertificateWithinBand;
            public MeshTopologySummary.Changes TopologyChanges;
            public bool NestingPreserved;
            public string QualityNotCleanReason;
        }

        public struct AdaptiveSizingComparison
        {
            public DMesh3 InputMesh;
            public DMesh3 UniformMesh;
            public DMesh3 AdaptiveMesh;
            public int InputTriangles;
            public int UniformTriangles;
            public int AdaptiveTriangles;
            public double UniformMinAngleDeg;
            public double UniformMaxHausdorff;
            public int UniformSelfIntersections;
            public double AdaptiveMinAngleDeg;
            public double AdaptiveMaxHausdorff;
            public int AdaptiveSelfIntersections;
            public double AdaptiveMeanFinEdge;
            public double AdaptiveMeanDomeEdge;
            public double AdaptiveMeanFlatEdge;
            public bool AdaptivePassed;
        }

        public struct RepairEscalationComparison
        {
            public DMesh3 AssemblyInput;
            public DMesh3 AssemblyAutoRepair;
            public DMesh3 AssemblyRobustRepair;
            public DMesh3 SoupInput;
            public DMesh3 SoupAutoRepair;
            public DMesh3 SoupRobustSolidify;
            public DMesh3 SoupWrapRaw;
            public DMesh3 SoupWrapSnapped;

            public int CrackedTriangles;
            public bool CrackedAutoClosed;
            public DMesh3 CrackedRobustMesh;
            public MeshRobustRepair.ResultPaths CrackedRobustPath;
            public string CrackedRobustNotClean;

            public int AssemblyAutoSelfIntersections;
            public string AssemblyAutoNotClean;
            public bool AssemblyRobustUsedExactResolve;
            public MeshRobustRepair.ResultPaths AssemblyRobustPath;
            public int AssemblyRobustSelfIntersections;
            public string AssemblyRobustNotClean;
            public double AssemblyRobustVolumeIoU;
            public double AssemblyRobustLostOutsideShare;

            public bool SoupAutoClosed;
            public int SoupAutoSelfIntersections;
            public string SoupAutoNotClean;
            public MeshRobustRepair.ResultPaths SoupSolidifyPath;
            public int SoupSolidifyTriangles;
            public string SoupSolidifyNotClean;
            public double SoupSolidifyLostOutsideShare;

            public int SoupWrapRawTriangles;
            public string SoupWrapRawNotClean;
            public double SoupWrapUsedAlpha;
            public double SoupWrapUsedOffset;
            public int SoupWrapSnappedTriangles;
            public double SoupWrapSnappedMovedShare;
            public double SoupWrapSnappedHausdorffUpper;
            public bool SoupWrapSnappedHausdorffConverged;
            public double SoupWrapSnappedMinAngleDeg;
            public string SoupWrapSnappedNotClean;
        }

        /// <summary>
        /// Builds a closed creased stepped plate with a thin vertical web (height 3.45, web thickness 0.8).
        /// </summary>
        public static DMesh3 CreateCreasedSteppedPlate(double scale = 1.0)
        {
            DMesh3 basePlate = new GridBox3Generator {
                Box = new Box3d(new Vector3d(0, 0, 0.7 * scale), new Vector3d(6.0 * scale, 2.0 * scale, 0.7 * scale)),
                EdgeVertices = 5
            }.Generate().MakeDMesh();

            DMesh3 thinWeb = new GridBox3Generator {
                Box = new Box3d(new Vector3d(0, 0, 2.1 * scale), new Vector3d(5.2 * scale, 0.4 * scale, 1.35 * scale)),
                EdgeVertices = 5
            }.Generate().MakeDMesh();

            var op = new ExactMeshBoolean(basePlate, thinWeb, ExactMeshBoolean.Operations.Union);
            if (!op.Compute() || op.Result == null)
                throw new InvalidOperationException("Failed to build creased stepped plate: " + op.Error);
            return op.Result;
        }

        /// <summary>
        /// Builds a closed solid combining a thick flat base, a curved sphere dome, and a thin vertical fin.
        /// </summary>
        public static DMesh3 CreatePlateWithFinAndBoss(double scale = 1.0)
        {
            DMesh3 slab = new GridBox3Generator {
                Box = new Box3d(new Vector3d(0, 0, 1.5 * scale), new Vector3d(6.5 * scale, 3.6 * scale, 1.5 * scale)),
                EdgeVertices = 2
            }.Generate().MakeDMesh();

            DMesh3 dome = new Sphere3Generator_NormalizedCube {
                Box = new Box3d(new Vector3d(-2.3 * scale, 0, 2.7 * scale), Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, Vector3d.One * scale),
                Radius = 1.5 * scale,
                EdgeVertices = 5
            }.Generate().MakeDMesh();

            DMesh3 fin = new GridBox3Generator {
                Box = new Box3d(new Vector3d(2.8 * scale, 0, 3.6 * scale), new Vector3d(2.2 * scale, 0.30 * scale, 1.0 * scale)),
                EdgeVertices = 2
            }.Generate().MakeDMesh();

            DMesh3 union = ExactMeshBoolean.Union(new DMesh3[] { slab, dome, fin });
            if (union == null)
                throw new InvalidOperationException("Failed to build plate-with-fin-and-boss solid.");
            return union;
        }

        /// <summary>
        /// Builds a cracked + partially flipped box for testing stage-0 repair.
        /// </summary>
        public static DMesh3 CreateCrackedFlippedBox(double scale = 1.0)
        {
            DMesh3 box = new GridBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(4.0 * scale, 2.5 * scale, 2.0 * scale)),
                EdgeVertices = 4
            }.Generate().MakeDMesh();

            int removed = 0;
            var toRemove = new List<int>();
            var toFlip = new List<int>();
            foreach (int tid in box.TriangleIndices()) {
                if (removed < 2) {
                    toRemove.Add(tid);
                    removed++;
                } else if (toFlip.Count < 4) {
                    toFlip.Add(tid);
                }
            }
            foreach (int tid in toRemove)
                box.RemoveTriangle(tid);
            foreach (int tid in toFlip)
                box.ReverseTriOrientation(tid);
            box.CompactInPlace();
            return box;
        }

        /// <summary>
        /// Builds two overlapping sharp boxes combined without boolean resolution, with 2 missing faces
        /// and flipped faces so stage-0 auto-repair alone leaves self-intersections.
        /// </summary>
        public static DMesh3 CreateBrokenAssembly(double scale = 1.0)
        {
            DMesh3 barA = new GridBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(5.0 * scale, 1.1 * scale, 1.0 * scale)),
                EdgeVertices = 4
            }.Generate().MakeDMesh();

            DMesh3 barB = new GridBox3Generator {
                Box = new Box3d(new Vector3d(0.4 * scale, 0.2 * scale, 0.2 * scale), new Vector3d(1.2 * scale, 3.6 * scale, 1.2 * scale)),
                EdgeVertices = 4
            }.Generate().MakeDMesh();

            // Remove 2 triangles and flip 4 on barB so AutoRepair has holes/flips to fix
            var del = new List<int>();
            var flip = new List<int>();
            foreach (int tid in barB.TriangleIndices()) {
                if (del.Count < 2) del.Add(tid);
                else if (flip.Count < 4) flip.Add(tid);
            }
            foreach (int tid in del)
                barB.RemoveTriangle(tid);
            foreach (int tid in flip)
                barB.ReverseTriOrientation(tid);

            DMesh3 combined = new DMesh3(barA);
            MeshEditor.Append(combined, barB);
            combined.CompactInPlace();
            return combined;
        }

        /// <summary>
        /// Builds an unwelded, non-manifold crossing triangle soup with open channels and an interior baffle
        /// so stage-0 auto-repair and exact resolve both escalate to volumetric solidify / alpha wrap.
        /// </summary>
        public static DMesh3 CreateBrokenSoup(double scale = 1.0)
        {
            DMesh3 frameA = new GridBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(4.5 * scale, 1.4 * scale, 1.1 * scale)),
                EdgeVertices = 3,
                NoSharedVertices = true
            }.Generate().MakeDMesh();

            DMesh3 frameB = new GridBox3Generator {
                Box = new Box3d(new Vector3d(0.4 * scale, 0, 0.3 * scale), new Vector3d(1.3 * scale, 3.5 * scale, 1.3 * scale)),
                EdgeVertices = 3,
                NoSharedVertices = true
            }.Generate().MakeDMesh();

            // Remove both +Z top cap and +X/-X endcaps on frameA to leave a large open channel,
            // plus an overlapping unwelded foil box baffle inside the intersection.
            var removeA = new List<int>();
            foreach (int tid in frameA.TriangleIndices()) {
                Vector3d c = frameA.GetTriCentroid(tid);
                if (c.z > 1.05 * scale || c.x > 4.4 * scale || c.x < -4.4 * scale)
                    removeA.Add(tid);
            }
            foreach (int tid in removeA)
                frameA.RemoveTriangle(tid);

            DMesh3 baffle = new GridBox3Generator {
                Box = new Box3d(new Vector3d(0, 0, 0), new Vector3d(0.05 * scale, 2.5 * scale, 1.6 * scale)),
                EdgeVertices = 2,
                NoSharedVertices = true
            }.Generate().MakeDMesh();
            // baffle is an unwelded thin foil box crossing both troughs internally.

            DMesh3 soup = new DMesh3(frameA);
            MeshEditor.Append(soup, frameB);
            MeshEditor.Append(soup, baffle);
            soup.CompactInPlace();
            return soup;
        }

        public static CreasedRemeshComparison CompareClassicVsSafeRemesh(double scale = 1.0)
        {
            DMesh3 input = CreateCreasedSteppedPlate(scale);
            double band = 0.16 * scale;
            double targetEdge = 1.15 * scale;

            // <snippet:t03-classic-remesh>
            DMesh3 classic = new DMesh3(input);
            var classicRemesh = new Remesher(classic);
            classicRemesh.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            classicRemesh.SetTargetEdgeLength(targetEdge);
            classicRemesh.MinTriangleQuality = 0;           // 1.0.324 default
            classicRemesh.PreventSelfIntersections = false; // 1.0.324 default
            classicRemesh.SeparateSweeps = false;           // 1.0.324: one walk over the edges
            classicRemesh.KeepNarrowGaps = false;           // 1.0.324: collapse to the middle of the edge
            classicRemesh.SmoothSpeedT = 0.5f;
            for (int k = 0; k < 10; ++k)
                classicRemesh.BasicRemeshPass();
            // </snippet:t03-classic-remesh>

            // <snippet:t03-safe-remesh-quality>
            DMesh3 safeMesh = new DMesh3(input);
            var safeRemesh = new Remesher(safeMesh);
            safeRemesh.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            safeRemesh.SetTargetEdgeLength(0.85 * scale);
            safeRemesh.ApplySafePreset();
            safeRemesh.MaxDeviation = band;
            MeshConstraintUtil.PreserveBoundaryAndFeatures(safeRemesh, creaseAngle: 30.0);
            safeRemesh.SmoothSpeedT = 0.5f;
            for (int k = 0; k < 6; ++k)
                safeRemesh.BasicRemeshPass();

            DMesh3 qualityMesh = new DMesh3(safeMesh);
            var qPass = new RemeshQualityPass(qualityMesh, input) {
                MaxDeviation = band,
                TwoSided = true,
                TargetMinAngleDegrees = 30.0,
                CreaseAngleDegrees = 30.0,
                Constraints = safeRemesh.Constraints
            };
            RemeshQualityResult qRes = qPass.Compute();
            RemeshCertificate cert = RemeshCertificate.Compute(input, qualityMesh, maxDeviation: band);
            // </snippet:t03-safe-remesh-quality>

            TriangleQualityStatistics classicStats = TriangleQualityStatistics.Compute(classic);
            TriangleQualityStatistics safeStats = TriangleQualityStatistics.Compute(safeMesh);
            TriangleQualityStatistics qualityStats = TriangleQualityStatistics.Compute(qualityMesh);
            int classicSi = MeshRepairMetrics.SelfIntersections(classic);
            var classicHaus = new MeshHausdorffDistance(classic, input) {
                Symmetric = true,
                CertifiedUpper = true,
                Tolerance = 0.01 * scale
            };
            double classicMaxH = classicHaus.Compute() ? classicHaus.UpperBound : double.PositiveInfinity;

            return new CreasedRemeshComparison {
                InputMesh = input,
                ClassicMesh = classic,
                SafeMesh = safeMesh,
                QualityMesh = qualityMesh,
                InputTriangles = input.TriangleCount,
                ClassicTriangles = classic.TriangleCount,
                SafeTriangles = safeMesh.TriangleCount,
                QualityTriangles = qualityMesh.TriangleCount,
                ClassicMinAngleDeg = classicStats.MinAngle.Worst,
                ClassicWorst1PctDeg = classicStats.MinAngle.Worst1Percent,
                ClassicDegenerate = classicStats.Degenerate,
                ClassicSelfIntersections = classicSi,
                ClassicMaxHausdorff = classicMaxH,
                SafeMinAngleDeg = safeStats.MinAngle.Worst,
                SafeWorst1PctDeg = safeStats.MinAngle.Worst1Percent,
                SafeSelfIntersections = MeshRepairMetrics.SelfIntersections(safeMesh),
                QualityMinAngleDeg = qualityStats.MinAngle.Worst,
                QualityWorst1PctDeg = qualityStats.MinAngle.Worst1Percent,
                QualitySelfIntersections = cert.SelfIntersectingPairs,
                QualityStatus = qRes.Status,
                QualityOpsApplied = qRes.Flips + qRes.Collapses + qRes.Splits + qRes.Relocations + qRes.CreaseInsertions + qRes.CreaseRemovals,
                QualityHausdorffForward = cert.HausdorffResultToInput,
                QualityHausdorffBackward = cert.HausdorffInputToResult,
                CertificatePassed = cert.Passed,
                CertificateWithinBand = cert.WithinBand,
                TopologyChanges = cert.TopologyChanges,
                NestingPreserved = cert.NestingPreserved,
                QualityNotCleanReason = cert.NotCleanReason
            };
        }

        public static DMesh3 RunAdaptiveRemesh(DMesh3 input, double coarseTarget, double maxCurveDev, double minEdge)
        {
            if (input == null || input.TriangleCount == 0)
                return new DMesh3();

            // <snippet:t03-adaptive-sizing>
            Func<Vector3d, double> byCurvature = RemeshSizing.FromCurvature(input, maxDeviation: maxCurveDev, minEdgeLength: minEdge);
            Func<Vector3d, double> byWall = RemeshSizing.FromWallThickness(input, fraction: 0.90, minEdgeLength: minEdge);

            DMesh3 adaptive = new DMesh3(input);
            var aRemesh = new RemesherPro(adaptive);
            aRemesh.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            aRemesh.SetTargetEdgeLength(coarseTarget);
            aRemesh.TargetEdgeLengthF = (p) => {
                double lc = byCurvature != null ? byCurvature(p) : double.NaN;
                double lw = byWall != null ? byWall(p) : double.NaN;
                if (double.IsNaN(lc)) return lw;
                if (double.IsNaN(lw)) return lc;
                return Math.Min(lc, lw);
            };
            aRemesh.ApplySafePreset();
            MeshConstraintUtil.PreserveBoundaryAndFeatures(aRemesh, creaseAngle: 30.0);
            aRemesh.FastestRemesh(3);
            // </snippet:t03-adaptive-sizing>
            return adaptive;
        }

        public static AdaptiveSizingComparison CompareUniformVsAdaptiveSizing(double scale = 1.0)
        {
            DMesh3 input = CreatePlateWithFinAndBoss(scale);
            double coarseTarget = 2.10 * scale;
            double maxCurveDev = 0.09 * scale;
            double minEdge = 0.48 * scale;
            double certBand = 0.50 * scale;

            DMesh3 uniform = new DMesh3(input);
            var uRemesh = new RemesherPro(uniform);
            uRemesh.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            uRemesh.SetTargetEdgeLength(coarseTarget);
            uRemesh.ApplySafePreset();
            MeshConstraintUtil.PreserveBoundaryAndFeatures(uRemesh, creaseAngle: 30.0);
            uRemesh.FastestRemesh(3);

            DMesh3 adaptive = RunAdaptiveRemesh(input, coarseTarget, maxCurveDev, minEdge);

            RemeshCertificate uCert = RemeshCertificate.Compute(input, uniform, maxDeviation: certBand);
            RemeshCertificate aCert = RemeshCertificate.Compute(input, adaptive, maxDeviation: certBand);
            TriangleQualityStatistics uStats = TriangleQualityStatistics.Compute(uniform);
            TriangleQualityStatistics aStats = TriangleQualityStatistics.Compute(adaptive);

            double finSum = 0, domeSum = 0, flatSum = 0;
            int finCount = 0, domeCount = 0, flatCount = 0;
            foreach (int eid in adaptive.EdgeIndices()) {
                Index2i ev = adaptive.GetEdgeV(eid);
                Vector3d a = adaptive.GetVertex(ev.a);
                Vector3d b = adaptive.GetVertex(ev.b);
                Vector3d mid = 0.5 * (a + b);
                double len = a.Distance(b);
                if (mid.x > 0.7 * scale && mid.z > 3.1 * scale) {
                    finSum += len; finCount++;
                } else if (mid.x < -0.5 * scale && mid.z > 3.1 * scale) {
                    domeSum += len; domeCount++;
                } else if (mid.z < 0.05 * scale) {
                    flatSum += len; flatCount++;
                }
            }

            return new AdaptiveSizingComparison {
                InputMesh = input,
                UniformMesh = uniform,
                AdaptiveMesh = adaptive,
                InputTriangles = input.TriangleCount,
                UniformTriangles = uniform.TriangleCount,
                AdaptiveTriangles = adaptive.TriangleCount,
                UniformMinAngleDeg = uStats.MinAngle.Worst,
                UniformMaxHausdorff = Math.Max(uCert.HausdorffResultToInput, uCert.HausdorffInputToResult),
                UniformSelfIntersections = uCert.SelfIntersectingPairs,
                AdaptiveMinAngleDeg = aStats.MinAngle.Worst,
                AdaptiveMaxHausdorff = Math.Max(aCert.HausdorffResultToInput, aCert.HausdorffInputToResult),
                AdaptiveSelfIntersections = aCert.SelfIntersectingPairs,
                AdaptiveMeanFinEdge = finCount > 0 ? finSum / finCount : 0,
                AdaptiveMeanDomeEdge = domeCount > 0 ? domeSum / domeCount : 0,
                AdaptiveMeanFlatEdge = flatCount > 0 ? flatSum / flatCount : 0,
                AdaptivePassed = aCert.Passed
            };
        }

        public static RepairEscalationComparison CompareRepairEscalation(double scale = 1.0)
        {
            // Stage 1: cracked + flipped box (stage-0 repair handles it)
            DMesh3 cracked = CreateCrackedFlippedBox(scale);
            var crackedAuto = new MeshAutoRepair(new DMesh3(cracked));
            if (!crackedAuto.Apply())
                throw new InvalidOperationException("crackedAuto failed.");
            var crackedRobust = new MeshRobustRepair(new DMesh3(cracked));
            if (!crackedRobust.Apply())
                throw new InvalidOperationException("crackedRobust failed: " + crackedRobust.ResultReason);

            // Stage 2: broken self-intersecting overlapping bars with holes + flips
            DMesh3 assemblyInput = CreateBrokenAssembly(scale);

            // <snippet:t03-repair-then-and-now>
            var autoRepair = new MeshAutoRepair(new DMesh3(assemblyInput));
            if (!autoRepair.Apply())
                throw new InvalidOperationException("autoRepair failed.");
            DMesh3 autoResult = autoRepair.Mesh;
            int autoSelfIntersections = MeshRepairMetrics.SelfIntersections(autoResult);

            var robust = new MeshRobustRepair(new DMesh3(assemblyInput)) {
                MeasureLostArea = true,
                MeasureResultVolumeIoU = true
            };
            if (!robust.Apply())
                throw new InvalidOperationException("robust failed: " + robust.ResultReason);
            DMesh3 robustResult = robust.Mesh;
            // </snippet:t03-repair-then-and-now>

            // Stage 3: open unwelded CAD soup (auto-repair fails -> robust repair solidifies; alpha wrap encloses & snaps)
            DMesh3 soupInput = CreateBrokenSoup(scale);
            var soupAuto = new MeshAutoRepair(new DMesh3(soupInput));
            if (!soupAuto.Apply())
                throw new InvalidOperationException("soupAuto failed.");

            var soupSolidify = new MeshRobustRepair(new DMesh3(soupInput)) {
                SolidifyResolution = 32,
                MeasureLostArea = true,
                WrapInput = MeshRobustRepair.InputWraps.None    // (this stage alone: by default the wrap takes its place where it filled an open space)
            };
            if (!soupSolidify.Apply())
                throw new InvalidOperationException("soupSolidify failed: " + soupSolidify.ResultReason);

            // <snippet:t03-alpha-wrap-snap>
            double diag = soupInput.CachedBounds.DiagonalLength;
            var wrapRawOp = new MeshAlphaWrap(soupInput) {
                Alpha = diag / 18.0,
                Offset = diag / 180.0,
                SnapToInput = false
            };
            if (!wrapRawOp.Compute() || wrapRawOp.Result == null)
                throw new InvalidOperationException("wrapRawOp failed: " + wrapRawOp.Status + " " + wrapRawOp.Error);

            var wrapSnapOp = new MeshAlphaWrap(soupInput) {
                Alpha = diag / 18.0,
                Offset = diag / 180.0,
                SnapToInput = true
            };
            if (!wrapSnapOp.Compute() || wrapSnapOp.Result == null)
                throw new InvalidOperationException("wrapSnapOp failed: " + wrapSnapOp.Status + " " + wrapSnapOp.Error);
            // </snippet:t03-alpha-wrap-snap>

            return new RepairEscalationComparison {
                AssemblyInput = assemblyInput,
                AssemblyAutoRepair = autoResult,
                AssemblyRobustRepair = robustResult,
                SoupInput = soupInput,
                SoupAutoRepair = soupAuto.Mesh,
                SoupRobustSolidify = soupSolidify.Mesh,
                SoupWrapRaw = wrapRawOp.Result,
                SoupWrapSnapped = wrapSnapOp.Result,

                CrackedTriangles = cracked.TriangleCount,
                CrackedAutoClosed = crackedAuto.Mesh.IsClosed(),
                CrackedRobustMesh = crackedRobust.Mesh,
                CrackedRobustPath = crackedRobust.ResultPath,
                CrackedRobustNotClean = MeshRobustRepair.NotCleanReason(crackedRobust.Mesh),

                AssemblyAutoSelfIntersections = autoSelfIntersections,
                AssemblyAutoNotClean = MeshRobustRepair.NotCleanReason(autoResult),
                AssemblyRobustUsedExactResolve = robust.UsedExactResolve,
                AssemblyRobustPath = robust.ResultPath,
                AssemblyRobustSelfIntersections = MeshRepairMetrics.SelfIntersections(robustResult),
                AssemblyRobustNotClean = MeshRobustRepair.NotCleanReason(robustResult),
                AssemblyRobustVolumeIoU = robust.ResultVolumeIoU,
                AssemblyRobustLostOutsideShare = robust.LostOutsideShare,

                SoupAutoClosed = soupAuto.Mesh.IsClosed(),
                SoupAutoSelfIntersections = MeshRepairMetrics.SelfIntersections(soupAuto.Mesh),
                SoupAutoNotClean = MeshRobustRepair.NotCleanReason(soupAuto.Mesh),
                SoupSolidifyPath = soupSolidify.ResultPath,
                SoupSolidifyTriangles = soupSolidify.Mesh.TriangleCount,
                SoupSolidifyNotClean = MeshRobustRepair.NotCleanReason(soupSolidify.Mesh),
                SoupSolidifyLostOutsideShare = soupSolidify.LostOutsideShare,

                SoupWrapRawTriangles = wrapRawOp.Result.TriangleCount,
                SoupWrapRawNotClean = MeshRobustRepair.NotCleanReason(wrapRawOp.Result),
                SoupWrapUsedAlpha = wrapRawOp.UsedAlpha,
                SoupWrapUsedOffset = wrapRawOp.UsedOffset,
                SoupWrapSnappedTriangles = wrapSnapOp.Result.TriangleCount,
                SoupWrapSnappedMovedShare = wrapSnapOp.SnapReport != null ? wrapSnapOp.SnapReport.MovedFullyShare : 0,
                SoupWrapSnappedHausdorffUpper = wrapSnapOp.SnapReport != null ? wrapSnapOp.SnapReport.HausdorffUpper : double.NaN,
                SoupWrapSnappedHausdorffConverged = wrapSnapOp.SnapReport != null && wrapSnapOp.SnapReport.HausdorffConverged,
                SoupWrapSnappedMinAngleDeg = wrapSnapOp.SnapReport != null ? wrapSnapOp.SnapReport.MinAngleDegrees : double.NaN,
                SoupWrapSnappedNotClean = MeshRobustRepair.NotCleanReason(wrapSnapOp.Result)
            };
        }
    }
}
