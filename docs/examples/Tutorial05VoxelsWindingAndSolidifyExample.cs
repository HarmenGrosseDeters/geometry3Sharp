// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Tutorial 5 ("Then and Now" — Voxels, Winding Numbers, and Solidify):
    /// compares classic 1.0.324 binary Bitmap3 + VoxelSurfaceGenerator against MeshWindingNumberSolidify
    /// on cracked self-intersecting shells, nested shells (Nonzero rule and NestingAmbiguous refusal),
    /// EmptyResult thin-plate refusal, and MeshRobustRepair.CheckInsideOut.
    /// </summary>
    public static class Tutorial05VoxelsWindingAndSolidifyExample
    {
        public sealed class VoxelVsSolidifyResult
        {
            public DMesh3 BrokenInput;
            public DMesh3 ReferenceUnion;
            public DMesh3 ClassicVoxelMesh;
            public DMesh3 SolidifyMesh;

            public double CellSize;
            public double ExpectedVolume;
            public int InputTriangles;
            public int InputBoundaryEdges;

            public int VoxelTriangles;
            public double VoxelVolume;
            public double VoxelVolumeErrorPct;
            public double VoxelHausdorffToExact;
            public bool VoxelClosed;
            public string VoxelCleanReason;

            public int SolidifyTriangles;
            public double SolidifyVolume;
            public double SolidifyVolumeErrorPct;
            public double SolidifyHausdorffToExact;
            public bool SolidifyClosed;
            public string SolidifyCleanReason;
            public int SolidifySelfIntersections;
            public bool SolidifyTopologyCertified;
            public ContouringCertificateStatus SolidifyCertificateStatus;
            public int SolidifyWindingEvaluations;
        }

        public sealed class NestedShellResult
        {
            public DMesh3 ProperInput;
            public DMesh3 ProperOutput;
            public DMesh3 AmbiguousInput;

            public double OuterVolume;
            public double InnerVolume;
            public double ExpectedHollowVolume;
            public double InnerSharePct;

            public bool ProperSucceeded;
            public int ProperFlippedByNesting;
            public double ProperVolume;
            public double ProperVolumeErrorPct;
            public string ProperCleanReason;

            public bool AmbiguousSucceeded;
            public string AmbiguousReason;
            public int AmbiguousFlippedByNesting;
        }

        public sealed class RefusalAndInsideOutResult
        {
            public DMesh3 FoilInput;
            public DMesh3 InsideOutHollowInput;
            public DMesh3 RepairedDefaultMesh;
            public DMesh3 RepairedCheckedMesh;

            public bool FoilSucceeded;
            public string FoilReason;

            public double ExpectedMirrorHollowVolume;
            public double DefaultSolidVolume;
            public bool DefaultOk;
            public double DefaultRepairedVolume;
            public bool DefaultReversedAsWhole;

            public bool CheckedOk;
            public bool CheckedReversedAsWhole;
            public double CheckedRepairedVolume;
            public string CheckedCleanReason;
        }

        /// <summary>
        /// Builds two dyadic overlapping boxes merged into a single mesh with two faces removed
        /// to introduce both an open crack and intersecting walls (exact union volume = 2.4375).
        /// </summary>
        public static DMesh3 CreateCrackedOverlappingBlocks(out DMesh3 blockA, out DMesh3 blockB)
        {
            blockA = new GridBox3Generator {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(1.5, 1.0, 1.0))),
                EdgeVertices = 4,
                NoSharedVertices = false
            }.Generate().MakeDMesh();

            blockB = new TrivialBox3Generator {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0.75, 0.25, 0.0), new Vector3d(2.25, 1.25, 1.0))),
                NoSharedVertices = false
            }.Generate().MakeDMesh();

            var broken = new DMesh3(blockA);
            MeshEditor.Append(broken, blockB);

            var toRemove = new List<int>();
            foreach (int tid in broken.TriangleIndices()) {
                Vector3d c = broken.GetTriCentroid(tid);
                if (c.x < 1e-6 && c.y > 0.25 && c.y < 0.75 && c.z > 0.25 && c.z < 0.75) {
                    toRemove.Add(tid);
                    if (toRemove.Count == 2)
                        break;
                }
            }
            if (toRemove.Count != 2)
                throw new InvalidOperationException("Expected 2 center -X triangles on blockA.");
            foreach (int tid in toRemove) {
                if (broken.RemoveTriangle(tid) != MeshResult.Ok)
                    throw new InvalidOperationException("Failed to remove triangle to create crack.");
            }
            return broken;
        }

        /// <summary> Builds nested outer [0,2]^3 and inner [0.1875, 1.8125]^3 shells (53.64% inner share). </summary>
        public static DMesh3 CreateNestedBoxes(bool innerInward)
        {
            DMesh3 outer = new GridBox3Generator {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(2.0, 2.0, 2.0))),
                EdgeVertices = 6,
                NoSharedVertices = false
            }.Generate().MakeDMesh();

            DMesh3 inner = new GridBox3Generator {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0.1875, 0.1875, 0.1875), new Vector3d(1.8125, 1.8125, 1.8125))),
                EdgeVertices = 4,
                NoSharedVertices = false
            }.Generate().MakeDMesh();

            if (innerInward)
                inner.ReverseOrientation(false);

            MeshEditor.Append(outer, inner);
            return outer;
        }

        /// <summary>
        /// Builds an inside-out hollow body: outer [-2, 2]^3 and wall-denting inner cavity [1.25, 2.25] x [-0.5, 0.5]^2,
        /// then reverses the whole scene so outer faces inward and cavity faces outward.
        /// </summary>
        public static DMesh3 CreateInsideOutHollowBody()
        {
            DMesh3 outer = new TrivialBox3Generator {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(-2.0, -2.0, -2.0), new Vector3d(2.0, 2.0, 2.0))),
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            DMesh3 cavity = new TrivialBox3Generator {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(1.25, -0.5, -0.5), new Vector3d(2.25, 0.5, 0.5))),
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            cavity.ReverseOrientation(false);
            MeshEditor.Append(outer, cavity);
            outer.ReverseOrientation(false);
            return outer;
        }

        /// <summary> Section 1: Compares classic Bitmap3 + VoxelSurfaceGenerator against MeshWindingNumberSolidify. </summary>
        public static VoxelVsSolidifyResult CompareVoxelizationVsSolidify(double cellSize = 0.1)
        {
            DMesh3 blockA, blockB;
            DMesh3 broken = CreateCrackedOverlappingBlocks(out blockA, out blockB);

            var exactRef = new ExactMeshBoolean(blockA, blockB, ExactMeshBoolean.Operations.Union) {
                SafeRounding = true
            };
            if (!exactRef.Compute() || !exactRef.RoundingClean || exactRef.Result == null)
                throw new InvalidOperationException("Reference union failed: " + exactRef.Error);
            DMesh3 refUnion = exactRef.Result;

            // <snippet:t05_classic_bitmap_voxel>
            var brokenTree = new DMeshAABBTree3(broken, autoBuild: true);
            AxisAlignedBox3d bounds = broken.CachedBounds;
            bounds.Expand(cellSize);
            Vector3d gridOrigin = bounds.Min + 0.5 * cellSize * Vector3d.One;
            int nx = (int)Math.Ceiling(bounds.Width / cellSize);
            int ny = (int)Math.Ceiling(bounds.Height / cellSize);
            int nz = (int)Math.Ceiling(bounds.Depth / cellSize);

            var bitmap = new Bitmap3(new Vector3i(nx, ny, nz));
            for (int k = 0; k < nz; ++k) {
                for (int j = 0; j < ny; ++j) {
                    for (int i = 0; i < nx; ++i) {
                        Vector3d p = gridOrigin + cellSize * new Vector3d(i, j, k);
                        if (brokenTree.WindingNumber(p) > 0.5)
                            bitmap.Set(new Vector3i(i, j, k), true);
                    }
                }
            }

            var voxGen = new VoxelSurfaceGenerator {
                Voxels = bitmap,
                SkipInteriorFaces = true,
                CapAtBoundary = true
            };
            voxGen.Generate();
            DMesh3 voxelMesh = voxGen.Meshes[0];
            MeshTransforms.Scale(voxelMesh, cellSize);
            MeshTransforms.Translate(voxelMesh, gridOrigin);
            // </snippet:t05_classic_bitmap_voxel>

            // <snippet:t05_modern_solidify>
            var solidify = new MeshWindingNumberSolidify(broken) {
                CellSize = cellSize,
                Adaptive = true,
                UseExactWinding = true,
                CleanupResult = true,
                ComputeTopologyCertificate = true
            };
            if (!solidify.Compute() || solidify.Result == null)
                throw new InvalidOperationException("Solidify failed: " + solidify.ResultReason);
            DMesh3 solidMesh = solidify.Result;
            // </snippet:t05_modern_solidify>

            double expectedVol = 2.4375;
            double voxVol = MeshMeasurements.VolumeArea(voxelMesh, voxelMesh.TriangleIndices(), voxelMesh.GetVertex).x;
            double solVol = MeshMeasurements.VolumeArea(solidMesh, solidMesh.TriangleIndices(), solidMesh.GetVertex).x;

            int boundaryEdges = 0;
            foreach (int eid in broken.EdgeIndices()) {
                if (broken.IsBoundaryEdge(eid))
                    boundaryEdges++;
            }

            int solidSelfInt = MeshRepairMetrics.SelfIntersections(solidMesh);

            return new VoxelVsSolidifyResult {
                BrokenInput = broken,
                ReferenceUnion = refUnion,
                ClassicVoxelMesh = voxelMesh,
                SolidifyMesh = solidMesh,
                CellSize = cellSize,
                ExpectedVolume = expectedVol,
                InputTriangles = broken.TriangleCount,
                InputBoundaryEdges = boundaryEdges,
                VoxelTriangles = voxelMesh.TriangleCount,
                VoxelVolume = voxVol,
                VoxelVolumeErrorPct = 100.0 * Math.Abs(voxVol - expectedVol) / expectedVol,
                VoxelHausdorffToExact = SymmetricHausdorff(voxelMesh, refUnion),
                VoxelClosed = voxelMesh.IsClosed(),
                VoxelCleanReason = MeshRobustRepair.NotCleanReason(voxelMesh),
                SolidifyTriangles = solidMesh.TriangleCount,
                SolidifyVolume = solVol,
                SolidifyVolumeErrorPct = 100.0 * Math.Abs(solVol - expectedVol) / expectedVol,
                SolidifyHausdorffToExact = SymmetricHausdorff(solidMesh, refUnion),
                SolidifyClosed = solidMesh.IsClosed(),
                SolidifyCleanReason = MeshRobustRepair.NotCleanReason(solidMesh, checkSelfIntersections: true),
                SolidifySelfIntersections = solidSelfInt,
                SolidifyTopologyCertified = solidify.TopologyCertified,
                SolidifyCertificateStatus = solidify.TopologyCertificateStatus,
                SolidifyWindingEvaluations = solidify.WindingEvaluations
            };
        }

        /// <summary> Section 2: Nested-shell winding under the Nonzero rule and fail-closed NestingAmbiguous refusal. </summary>
        public static NestedShellResult CompareNestedShellRules(double cellSize = 0.0625)
        {
            DMesh3 properInput = CreateNestedBoxes(innerInward: true);
            DMesh3 ambiguousInput = CreateNestedBoxes(innerInward: false);

            // <snippet:t05_nested_shells>
            var properSolidify = new MeshWindingNumberSolidify(properInput) {
                CellSize = cellSize,
                Adaptive = true,
                UseExactWinding = true
            };
            bool properOk = properSolidify.Compute();

            var ambiguousSolidify = new MeshWindingNumberSolidify(ambiguousInput) {
                CellSize = cellSize,
                Adaptive = true,
                UseExactWinding = true
            };
            bool ambiguousOk = ambiguousSolidify.Compute();
            // </snippet:t05_nested_shells>

            double outerVol = 8.0;
            double innerVol = 1.625 * 1.625 * 1.625; // 4.291015625
            double expectedHollow = outerVol - innerVol; // 3.708984375
            double properVol = properOk && properSolidify.Result != null
                ? MeshMeasurements.VolumeArea(properSolidify.Result, properSolidify.Result.TriangleIndices(), properSolidify.Result.GetVertex).x
                : double.NaN;

            return new NestedShellResult {
                ProperInput = properInput,
                ProperOutput = properSolidify.Result,
                AmbiguousInput = ambiguousInput,
                OuterVolume = outerVol,
                InnerVolume = innerVol,
                ExpectedHollowVolume = expectedHollow,
                InnerSharePct = 100.0 * innerVol / outerVol,
                ProperSucceeded = properOk,
                ProperFlippedByNesting = properSolidify.ComponentsFlippedByNesting,
                ProperVolume = properVol,
                ProperVolumeErrorPct = 100.0 * Math.Abs(properVol - expectedHollow) / expectedHollow,
                ProperCleanReason = properSolidify.Result != null
                    ? MeshRobustRepair.NotCleanReason(properSolidify.Result, checkSelfIntersections: true)
                    : properSolidify.ResultReason,
                AmbiguousSucceeded = ambiguousOk,
                AmbiguousReason = ambiguousSolidify.ResultReason,
                AmbiguousFlippedByNesting = ambiguousSolidify.ComponentsFlippedByNesting
            };
        }

        /// <summary> Section 3: Sub-cell foil EmptyResult refusal and CheckInsideOut mirror recovery. </summary>
        public static RefusalAndInsideOutResult VerifyRefusalsAndInsideOut()
        {
            DMesh3 foil = new TrivialBox3Generator {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(2.0, 2.0, 0.005))),
                NoSharedVertices = false
            }.Generate().MakeDMesh();

            DMesh3 invertedHollow = CreateInsideOutHollowBody();
            var defaultInputCopy = new DMesh3(invertedHollow);
            var checkedInputCopy = new DMesh3(invertedHollow);

            // <snippet:t05_refusal_and_insideout>
            var coarseSolidify = new MeshWindingNumberSolidify(foil) { CellSize = 0.25 };
            bool foilOk = coarseSolidify.Compute();
            string foilReason = coarseSolidify.ResultReason;

            var repairDefault = new MeshRobustRepair(defaultInputCopy);
            bool defaultOk = repairDefault.Apply();

            var repairChecked = new MeshRobustRepair(checkedInputCopy) { CheckInsideOut = true };
            bool checkedOk = repairChecked.Apply();
            // </snippet:t05_refusal_and_insideout>

            double defVol = MeshMeasurements.VolumeArea(
                repairDefault.Mesh, repairDefault.Mesh.TriangleIndices(), repairDefault.Mesh.GetVertex).x;
            double chkVol = MeshMeasurements.VolumeArea(
                repairChecked.Mesh, repairChecked.Mesh.TriangleIndices(), repairChecked.Mesh.GetVertex).x;

            return new RefusalAndInsideOutResult {
                FoilInput = foil,
                InsideOutHollowInput = invertedHollow,
                RepairedDefaultMesh = repairDefault.Mesh,
                RepairedCheckedMesh = repairChecked.Mesh,
                FoilSucceeded = foilOk,
                FoilReason = foilReason,
                ExpectedMirrorHollowVolume = 63.25,
                DefaultSolidVolume = 64.25,
                DefaultOk = defaultOk,
                DefaultRepairedVolume = defVol,
                DefaultReversedAsWhole = repairDefault.InputReversedAsAWhole,
                CheckedOk = checkedOk,
                CheckedReversedAsWhole = repairChecked.InputReversedAsAWhole,
                CheckedRepairedVolume = chkVol,
                CheckedCleanReason = MeshRobustRepair.NotCleanReason(repairChecked.Mesh, checkSelfIntersections: true)
            };
        }

        static double SymmetricHausdorff(DMesh3 a, DMesh3 b)
        {
            var hd = new MeshHausdorffDistance(a, b) { Symmetric = true };
            if (!hd.Compute())
                throw new InvalidOperationException("MeshHausdorffDistance failed.");
            return hd.UpperBound;
        }
    }
}
