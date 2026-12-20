// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Tutorial 6 ("Then and Now" — Implicit Modeling, Thin Shells, TPMS Lattices, and Contour Lofting):
    /// compares classic MarchingCubes on a sub-cell thin shell against TwoLevelMarchingTetrahedra,
    /// demonstrates certified uniform and spatially graded TpmsLattice bodies, and builds smooth
    /// ContourLoft / branching ContourLoftStack solids.
    /// </summary>
    public static class Tutorial06ImplicitAndLatticesExample
    {
        sealed class FuncImplicit : ImplicitFunction3d
        {
            readonly Func<Vector3d, double> fn;
            public FuncImplicit(Func<Vector3d, double> fn) { this.fn = fn; }
            public double Value(ref Vector3d pt) { return fn(pt); }
        }

        public sealed class ThinShellResult
        {
            public DMesh3 ClassicMcMesh;
            public DMesh3 TwoLevelMesh;
            public double CellSize;
            public double WallThickness;
            public double ExpectedVolume;

            public int ClassicMcTriangles;
            public int ClassicMcComponents;
            public bool ClassicMcClosed;
            public double ClassicMcVolume;
            public string ClassicMcCleanReason;

            public int TwoLevelTriangles;
            public int TwoLevelComponents;
            public bool TwoLevelClosed;
            public double TwoLevelVolume;
            public double TwoLevelVolumeErrorPct;
            public string TwoLevelCleanReason;
            public int TwoLevelSelfIntersections;
        }

        public sealed class TpmsResult
        {
            public DMesh3 GyroidSheetMesh;
            public DMesh3 GradedNetworkMesh;

            public TpmsStatus GyroidStatus;
            public int GyroidTriangles;
            public double GyroidVolume;
            public double GyroidRealizedVf;
            public double GyroidMeanThickness;
            public string GyroidCleanReason;
            public int GyroidSelfIntersections;

            public TpmsStatus GradedStatus;
            public int GradedTriangles;
            public double GradedVolume;
            public double GradedRealizedVf;
            public double GradedBottomArea;
            public double GradedTopArea;
            public string GradedCleanReason;
            public int GradedSelfIntersections;
        }

        public sealed class LoftResult
        {
            public DMesh3 FrustumMesh;
            public DMesh3 BranchingStackMesh;

            public ContourLoftStatus FrustumStatus;
            public int FrustumTriangles;
            public double FrustumVolume;
            public double ExpectedFrustumVolume;
            public double FrustumVolumeErrorPct;
            public string FrustumCleanReason;

            public ContourLoftStackStatus StackStatus;
            public int StackTriangles;
            public double StackVolume;
            public string StackCleanReason;
            /// <summary> Slab correspondence group count from <see cref="ContourLoftStackResult.Groups"/>. </summary>
            public int StackGroupCount;
            public int StackSelfIntersections;
        }

        /// <summary> Section 1: Single-field MarchingCubes vs TwoLevelMarchingTetrahedra on a sub-cell thin bowl. </summary>
        public static ThinShellResult CompareThinShellContouring(double cellSize = 0.1, double halfWidth = 0.0125)
        {
            AxisAlignedBox3d bounds = new AxisAlignedBox3d(new Vector3d(-1.23, -1.27, -1.21), new Vector3d(1.2, 1.2, 0.7));
            ImplicitFunction3d singleField = new FuncImplicit(p => Math.Max(Math.Abs(p.Length - 1.0) - halfWidth, p.z - 0.5));
            ImplicitFunction3d sphereField = new FuncImplicit(p => p.Length - 1.0);
            ImplicitFunction3d capDomain = new FuncImplicit(p => p.z - 0.5);

            // <snippet:t06_classic_mc_thin_shell>
            var mc = new MarchingCubes {
                Implicit = singleField,
                IsoValue = 0.0,
                Bounds = bounds,
                CubeSize = cellSize
            };
            mc.Generate();
            DMesh3 mcMesh = mc.Mesh;
            // </snippet:t06_classic_mc_thin_shell>

            // <snippet:t06_two_level_mt>
            var twoLevel = new TwoLevelMarchingTetrahedra {
                Field = sphereField,
                HalfWidth = halfWidth,
                Domain = capDomain,
                Bounds = bounds,
                CellSize = cellSize
            };
            twoLevel.Generate();
            DMesh3 twoLevelMesh = twoLevel.Mesh;
            // </snippet:t06_two_level_mt>

            double rOut = 1.0 + halfWidth;
            double rIn = 1.0 - halfWidth;
            double hOut = rOut + 0.5;
            double hIn = rIn + 0.5;
            double capOut = Math.PI * hOut * hOut * (3.0 * rOut - hOut) / 3.0;
            double capIn = Math.PI * hIn * hIn * (3.0 * rIn - hIn) / 3.0;
            double expectedVol = capOut - capIn;

            int mcComps = 0;
            if (mcMesh.TriangleCount > 0) {
                var mcCC = new MeshConnectedComponents(mcMesh);
                mcCC.FindConnectedT();
                mcComps = mcCC.Count;
            }
            var tlCC = new MeshConnectedComponents(twoLevelMesh);
            tlCC.FindConnectedT();
            int tlComps = tlCC.Count;

            double mcVol = mcMesh.IsClosed()
                ? MeshMeasurements.VolumeArea(mcMesh, mcMesh.TriangleIndices(), mcMesh.GetVertex).x
                : 0.0;
            double tlVol = MeshMeasurements.VolumeArea(twoLevelMesh, twoLevelMesh.TriangleIndices(), twoLevelMesh.GetVertex).x;
            int tlSelfInt = MeshRepairMetrics.SelfIntersections(twoLevelMesh);

            return new ThinShellResult {
                ClassicMcMesh = mcMesh,
                TwoLevelMesh = twoLevelMesh,
                CellSize = cellSize,
                WallThickness = 2.0 * halfWidth,
                ExpectedVolume = expectedVol,
                ClassicMcTriangles = mcMesh.TriangleCount,
                ClassicMcComponents = mcComps,
                ClassicMcClosed = mcMesh.IsClosed(),
                ClassicMcVolume = mcVol,
                ClassicMcCleanReason = mcMesh.TriangleCount == 0 ? "empty mesh" : MeshRobustRepair.NotCleanReason(mcMesh),
                TwoLevelTriangles = twoLevelMesh.TriangleCount,
                TwoLevelComponents = tlComps,
                TwoLevelClosed = twoLevelMesh.IsClosed(),
                TwoLevelVolume = tlVol,
                TwoLevelVolumeErrorPct = 100.0 * Math.Abs(tlVol - expectedVol) / expectedVol,
                TwoLevelCleanReason = MeshRobustRepair.NotCleanReason(twoLevelMesh, checkSelfIntersections: true),
                TwoLevelSelfIntersections = tlSelfInt
            };
        }

        /// <summary> Section 2: Uniform Gyroid sheet and spatially graded skeletal TpmsLattice. </summary>
        public static TpmsResult GenerateTpmsLattices(int divisions = 12)
        {
            var box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1.0, 1.0, 1.0));

            int sheetDivisions = Math.Max(divisions, 24);

            // <snippet:t06_tpms_lattices>
            var gyroidSheet = new TpmsLattice {
                Type = TpmsType.Gyroid,
                Style = TpmsStyle.Sheet,
                CellSize = 1.0,
                Divisions = sheetDivisions,
                VolumeFraction = 0.30,
                Box = box,
                VerifySelfIntersections = true
            };
            gyroidSheet.Compute();
            if (gyroidSheet.Status != TpmsStatus.Ok || gyroidSheet.Mesh == null)
                throw new InvalidOperationException("Gyroid TPMS failed: " + gyroidSheet.Status + " " + gyroidSheet.Message);

            var gradedNetwork = new TpmsLattice {
                Type = TpmsType.Gyroid,
                Style = TpmsStyle.SkeletalLow,
                CellSize = 1.0,
                Divisions = divisions,
                VolumeFractionAt = p => 0.22 + 0.32 * p.z,
                Box = box,
                VerifySelfIntersections = true
            };
            gradedNetwork.Compute();
            if (gradedNetwork.Status != TpmsStatus.Ok || gradedNetwork.Mesh == null)
                throw new InvalidOperationException("Graded TPMS failed: " + gradedNetwork.Status + " " + gradedNetwork.Message);
            // </snippet:t06_tpms_lattices>

            double gVol = MeshMeasurements.VolumeArea(
                gyroidSheet.Mesh, gyroidSheet.Mesh.TriangleIndices(), gyroidSheet.Mesh.GetVertex).x;
            double gradVol = MeshMeasurements.VolumeArea(
                gradedNetwork.Mesh, gradedNetwork.Mesh.TriangleIndices(), gradedNetwork.Mesh.GetVertex).x;

            double bottomArea = 0.0;
            double topArea = 0.0;
            foreach (int tid in gradedNetwork.Mesh.TriangleIndices()) {
                double a = gradedNetwork.Mesh.GetTriArea(tid);
                Vector3d c = gradedNetwork.Mesh.GetTriCentroid(tid);
                if (c.z < 0.5) bottomArea += a;
                else topArea += a;
            }

            return new TpmsResult {
                GyroidSheetMesh = gyroidSheet.Mesh,
                GradedNetworkMesh = gradedNetwork.Mesh,
                GyroidStatus = gyroidSheet.Status,
                GyroidTriangles = gyroidSheet.Mesh.TriangleCount,
                GyroidVolume = gVol,
                GyroidRealizedVf = gyroidSheet.RealizedVolumeFraction,
                GyroidMeanThickness = gyroidSheet.MeanWallThickness,
                GyroidCleanReason = MeshRobustRepair.NotCleanReason(gyroidSheet.Mesh, checkSelfIntersections: true),
                GyroidSelfIntersections = gyroidSheet.SelfIntersectionsFound,
                GradedStatus = gradedNetwork.Status,
                GradedTriangles = gradedNetwork.Mesh.TriangleCount,
                GradedVolume = gradVol,
                GradedRealizedVf = gradedNetwork.RealizedVolumeFraction,
                GradedBottomArea = bottomArea,
                GradedTopArea = topArea,
                GradedCleanReason = MeshRobustRepair.NotCleanReason(gradedNetwork.Mesh, checkSelfIntersections: true),
                GradedSelfIntersections = gradedNetwork.SelfIntersectionsFound
            };
        }

        /// <summary> Section 3: Minimum-area ContourLoft frustum and 1-to-2 LoweredSaddle ContourLoftStack. </summary>
        public static LoftResult LoftContoursAndBranchingStack()
        {
            List<Vector3d> Circle(double cx, double cy, double z, double r, int n)
            {
                var pts = new List<Vector3d>(n);
                for (int i = 0; i < n; ++i) {
                    double a = 2.0 * Math.PI * i / n;
                    pts.Add(new Vector3d(cx + r * Math.Cos(a), cy + r * Math.Sin(a), z));
                }
                return pts;
            }

            List<Vector3d> lower = Circle(0.0, 0.0, 0.0, 2.0, 24);
            List<Vector3d> upper = Circle(0.0, 0.0, 2.0, 1.0, 24);

            // <snippet:t06_contour_loft_stack>
            var frustumLoft = new ContourLoft {
                Cost = ContourLoftCost.MinimumArea,
                Caps = true,
                CheckSelfIntersections = true
            };
            ContourLoftResult frustum = frustumLoft.Compute(lower, upper);
            if (frustum.Status != ContourLoftStatus.Success || frustum.Mesh == null)
                throw new InvalidOperationException("ContourLoft failed: " + frustum.Status);

            var slices = new List<IList<IList<Vector3d>>> {
                new List<IList<Vector3d>> { Circle(0.0, 0.0, 0.0, 2.4, 24) },
                new List<IList<Vector3d>> {
                    Circle(-1.05, 0.0, 1.8, 0.75, 16),
                    Circle(1.05, 0.0, 1.8, 0.75, 16)
                },
                new List<IList<Vector3d>> {
                    Circle(-1.05, 0.0, 3.6, 0.55, 16),
                    Circle(1.05, 0.0, 3.6, 0.55, 16)
                }
            };
            var stackLoft = new ContourLoftStack {
                CapEnds = true,
                LoweredSaddle = true,
                CheckSelfIntersections = true
            };
            ContourLoftStackResult branch = stackLoft.Compute(slices);
            if (branch.Status != ContourLoftStackStatus.Success || branch.Mesh == null)
                throw new InvalidOperationException("ContourLoftStack failed: " + branch.Status);
            // </snippet:t06_contour_loft_stack>

            double fVol = MeshMeasurements.VolumeArea(
                frustum.Mesh, frustum.Mesh.TriangleIndices(), frustum.Mesh.GetVertex).x;
            double sVol = MeshMeasurements.VolumeArea(
                branch.Mesh, branch.Mesh.TriangleIndices(), branch.Mesh.GetVertex).x;

            // Exact regular 24-gon frustum volume for r1=2, r2=1, h=2
            double polygonAreaFactor = 0.5 * 24.0 * Math.Sin(2.0 * Math.PI / 24.0);
            double a1 = polygonAreaFactor * 4.0;
            double a2 = polygonAreaFactor * 1.0;
            double expectedFVol = (2.0 / 3.0) * (a1 + Math.Sqrt(a1 * a2) + a2);

            return new LoftResult {
                FrustumMesh = frustum.Mesh,
                BranchingStackMesh = branch.Mesh,
                FrustumStatus = frustum.Status,
                FrustumTriangles = frustum.Mesh.TriangleCount,
                FrustumVolume = fVol,
                ExpectedFrustumVolume = expectedFVol,
                FrustumVolumeErrorPct = 100.0 * Math.Abs(fVol - expectedFVol) / expectedFVol,
                FrustumCleanReason = MeshRobustRepair.NotCleanReason(frustum.Mesh, checkSelfIntersections: true),
                StackStatus = branch.Status,
                StackTriangles = branch.Mesh.TriangleCount,
                StackVolume = sVol,
                StackCleanReason = MeshRobustRepair.NotCleanReason(branch.Mesh, checkSelfIntersections: true),
                StackGroupCount = branch.Groups.Count,
                StackSelfIntersections = MeshRepairMetrics.SelfIntersections(branch.Mesh)
            };
        }
    }
}
