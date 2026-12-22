// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Tutorial 8 ("Then and Now" — Point Clouds, Ground Filtering, and Surface Reconstruction):
    /// compares classic PointAABBTree3.FastWindingNumber requiring prior oriented normals against
    /// unoriented PointCloudNormals + PointCloudSurface (including gap bridging via alpha wrap),
    /// ClothSimulationFilter terrain classification, and UTM-centered MeshAlphaWrap(points).
    /// </summary>
    public static class Tutorial08PointCloudsAndReconstructionExample
    {
        // <snippet:t08_func_implicit>
        sealed class FuncImplicit : ImplicitFunction3d
        {
            readonly Func<Vector3d, double> fn;
            public FuncImplicit(Func<Vector3d, double> fn) { this.fn = fn; }
            public double Value(ref Vector3d pt) { return fn(pt); }
        }
        // </snippet:t08_func_implicit>

        public sealed class ReconstructionResult
        {
            public List<Vector3d> CompletePoints;
            public List<Vector3d> GappedPoints;
            public DMesh3 ClassicOrientedMesh;
            public DMesh3 ModernCompleteMesh;
            public DMesh3 ModernGappedMesh;

            public int ClassicZeroNormalTriangles;
            public int ClassicOrientedTriangles;
            public double ClassicOrientedVolume;
            public string ClassicOrientedCleanReason;

            public PointCloudNormals.NormalsStatus CompleteNormalsStatus;
            public double CompleteConfidentFraction;
            public double CompleteMeanNormalDot;
            public PointCloudSurface.SurfaceStatus CompleteSurfaceStatus;
            public int CompleteTriangles;
            public double CompleteVolume;
            public double ExpectedEllipsoidVolume;
            public double CompleteVolumeErrorPct;
            public string CompleteCleanReason;
            public double CompleteUncoveredFraction;

            public PointCloudSurface.SurfaceStatus GappedSurfaceStatus;
            public int GappedTriangles;
            public bool GappedClosed;
            public string GappedCleanReason;
            public double GappedWrapAreaFraction;
            public double GappedUncoveredFraction;
        }

        public sealed class GroundFilterResult
        {
            public List<Vector3d> AllPoints;
            public bool[] ExpectedIsGround;
            public bool[] PredictedIsGround;

            public int GroundCount;
            public int ObstacleCount;
            public int TrueGroundPredicted;
            public int FalsePositives;
            public int FalseNegatives;
            public double AccuracyPct;
            public double PrecisionPct;
            public double RecallPct;
            public int Iterations;
        }

        public sealed class UtmPointWrapResult
        {
            public List<Vector3d> OriginPoints;
            public DMesh3 OriginWrapMesh;
            public DMesh3 UtmCenterOnWrapMesh;
            public DMesh3 UtmCenterOffWrapMesh;

            public Vector3d UtmShift;
            public double Alpha;
            public double Offset;

            public int OriginVertices;
            public int OriginTriangles;
            public int UtmCenterOnTriangles;
            public int UtmCenterOffTriangles;
            public double OriginVolume;
            public double UtmCenterOnVolume;
            public string OriginCleanReason;
            public string UtmCenterOnCleanReason;
            public int OriginOutsideCount;
            public int UtmCenterOnOutsideCount;
            public double MaxUtmVsOriginVertexDrift;
            public double MaxUtmCenterOffVsOriginVertexDrift;
        }

        /// <summary> Generates deterministic Fibonacci samples on an ellipsoid with axes (a, b, c). </summary>
        public static List<Vector3d> SampleEllipsoid(int count, double a, double b, double c, out List<Vector3d> outwardNormals)
        {
            var pts = new List<Vector3d>(count);
            outwardNormals = new List<Vector3d>(count);
            double golden = Math.PI * (3.0 - Math.Sqrt(5.0));
            for (int i = 0; i < count; ++i) {
                double y = 1.0 - (2.0 * i + 1.0) / count;
                double r = Math.Sqrt(Math.Max(0.0, 1.0 - y * y));
                double theta = golden * i;
                double nx = Math.Cos(theta) * r;
                double nz = Math.Sin(theta) * r;
                var unitP = new Vector3d(nx, y, nz);
                pts.Add(new Vector3d(a * unitP.x, b * unitP.y, c * unitP.z));
                outwardNormals.Add(new Vector3d(unitP.x / a, unitP.y / b, unitP.z / c).Normalized);
            }
            return pts;
        }

        /// <summary> Section 1: Classic oriented FastWindingNumber vs unoriented PointCloudNormals + PointCloudSurface. </summary>
        public static ReconstructionResult CompareFastWindingVsPointCloudSurface(int sampleCount = 400)
        {
            List<Vector3d> trueNormals;
            const double a = 1.2, b = 1.0, c = 0.9;
            List<Vector3d> pts = SampleEllipsoid(sampleCount, a, b, c, out trueNormals);

            var gappedPts = new List<Vector3d>(pts.Count);
            foreach (Vector3d p in pts) {
                if (p.z <= 0.72)
                    gappedPts.Add(p);
            }

            double avgArea = 4.0 * Math.PI * Math.Pow((Math.Pow(a * b, 1.6) + Math.Pow(a * c, 1.6) + Math.Pow(b * c, 1.6)) / 3.0, 1.0 / 1.6) / sampleCount;
            AxisAlignedBox3d mcBounds = new AxisAlignedBox3d(new Vector3d(-1.5, -1.3, -1.2), new Vector3d(1.5, 1.3, 1.2));

            // Control: calling PointAABBTree3.FastWindingNumber with missing normals yields 0 everywhere -> empty mesh
            var unorientedCloud = new DMesh3(MeshComponents.VertexNormals);
            foreach (Vector3d p in pts)
                unorientedCloud.AppendVertex(new NewVertexInfo(p, Vector3f.Zero));
            var unorientedTree = new PointAABBTree3(unorientedCloud, autoBuild: true) {
                FWNAreaEstimateF = _ => avgArea
            };
            var emptyMc = new MarchingCubes {
                Implicit = new FuncImplicit(p => 0.5 - unorientedTree.FastWindingNumber(p)),
                IsoValue = 0.0,
                Bounds = mcBounds,
                CubeSize = 0.12
            };
            emptyMc.Generate();

            // <snippet:t08_classic_fwn>
            var orientedCloud = new DMesh3(MeshComponents.VertexNormals);
            for (int i = 0; i < pts.Count; ++i)
                orientedCloud.AppendVertex(new NewVertexInfo(pts[i], (Vector3f)trueNormals[i]));

            var pointTree = new PointAABBTree3(orientedCloud, autoBuild: true) {
                FWNAreaEstimateF = _ => avgArea
            };
            var mc = new MarchingCubes {
                Implicit = new FuncImplicit(p => 0.5 - pointTree.FastWindingNumber(p)),
                IsoValue = 0.0,
                Bounds = mcBounds,
                CubeSize = 0.12
            };
            mc.Generate();
            DMesh3 classicMesh = mc.Mesh;
            // </snippet:t08_classic_fwn>

            // <snippet:t08_modern_normals_and_surface>
            var normalEst = new PointCloudNormals(pts) { Orient = true };
            if (!normalEst.Compute() || normalEst.Normals == null)
                throw new InvalidOperationException("PointCloudNormals failed: " + normalEst.Status + " " + normalEst.Error);

            var surfaceComplete = new PointCloudSurface(pts) { CubeSize = 0.12 };
            if (!surfaceComplete.Compute() || surfaceComplete.Result == null)
                throw new InvalidOperationException("PointCloudSurface failed: " + surfaceComplete.Status + " " + surfaceComplete.Error);

            var surfaceGapped = new PointCloudSurface(gappedPts) {
                CubeSize = 0.12,
                Alpha = 0.80,
                Offset = 0.08
            };
            if (!surfaceGapped.Compute() || surfaceGapped.Result == null)
                throw new InvalidOperationException("Gapped PointCloudSurface failed: " + surfaceGapped.Status + " " + surfaceGapped.Error);
            // </snippet:t08_modern_normals_and_surface>

            double dotSum = 0.0;
            for (int i = 0; i < pts.Count; ++i)
                dotSum += normalEst.Normals[i].Dot(trueNormals[i]);

            double expectedVol = (4.0 / 3.0) * Math.PI * a * b * c;
            double classicVol = MeshMeasurements.VolumeArea(classicMesh, classicMesh.TriangleIndices(), classicMesh.GetVertex).x;
            double completeVol = surfaceComplete.Result != null
                ? MeshMeasurements.VolumeArea(surfaceComplete.Result, surfaceComplete.Result.TriangleIndices(), surfaceComplete.Result.GetVertex).x
                : 0.0;

            return new ReconstructionResult {
                CompletePoints = pts,
                GappedPoints = gappedPts,
                ClassicOrientedMesh = classicMesh,
                ModernCompleteMesh = surfaceComplete.Result,
                ModernGappedMesh = surfaceGapped.Result,
                ClassicZeroNormalTriangles = emptyMc.Mesh.TriangleCount,
                ClassicOrientedTriangles = classicMesh.TriangleCount,
                ClassicOrientedVolume = classicVol,
                ClassicOrientedCleanReason = MeshRobustRepair.NotCleanReason(classicMesh),
                CompleteNormalsStatus = normalEst.Status,
                CompleteConfidentFraction = normalEst.ConfidentFraction,
                CompleteMeanNormalDot = dotSum / pts.Count,
                CompleteSurfaceStatus = surfaceComplete.Status,
                CompleteTriangles = surfaceComplete.Result != null ? surfaceComplete.Result.TriangleCount : 0,
                CompleteVolume = completeVol,
                ExpectedEllipsoidVolume = expectedVol,
                CompleteVolumeErrorPct = 100.0 * Math.Abs(completeVol - expectedVol) / expectedVol,
                CompleteCleanReason = surfaceComplete.Result != null
                    ? MeshRobustRepair.NotCleanReason(surfaceComplete.Result, checkSelfIntersections: true)
                    : surfaceComplete.Error,
                CompleteUncoveredFraction = surfaceComplete.UncoveredFraction,
                GappedSurfaceStatus = surfaceGapped.Status,
                GappedTriangles = surfaceGapped.Result != null ? surfaceGapped.Result.TriangleCount : 0,
                GappedClosed = surfaceGapped.Result != null && surfaceGapped.Result.IsClosed(),
                GappedCleanReason = surfaceGapped.Result != null
                    ? MeshRobustRepair.NotCleanReason(surfaceGapped.Result, checkSelfIntersections: true)
                    : surfaceGapped.Error,
                GappedWrapAreaFraction = surfaceGapped.WrapAreaFraction,
                GappedUncoveredFraction = surfaceGapped.UncoveredFraction
            };
        }

        /// <summary> Section 2: ClothSimulationFilter separation of rolling ground from roof and tower points. </summary>
        public static GroundFilterResult ClassifyGroundPoints()
        {
            var points = new List<Vector3d>();
            var expectedGround = new List<bool>();

            for (int j = 0; j < 15; ++j) {
                for (int i = 0; i < 15; ++i) {
                    double x = i;
                    double y = j;
                    double z = 0.35 * Math.Sin(0.35 * x) * Math.Cos(0.35 * y);
                    points.Add(new Vector3d(x, y, z));
                    expectedGround.Add(true);
                }
            }
            int groundTotal = points.Count;

            // Elevated flat building roof at z = 4.0 and adjacent tower at z = 6.0
            for (int j = 4; j <= 8; ++j) {
                for (int i = 4; i <= 8; ++i) {
                    points.Add(new Vector3d(i, j, 4.0));
                    expectedGround.Add(false);
                }
            }
            for (int j = 10; j <= 12; ++j) {
                for (int i = 10; i <= 12; ++i) {
                    points.Add(new Vector3d(i, j, 6.0));
                    expectedGround.Add(false);
                }
            }
            int obstacleTotal = points.Count - groundTotal;

            // <snippet:t08_cloth_simulation_filter>
            var csf = new ClothSimulationFilter(points) {
                ClothResolution = 1.0,
                ClassThreshold = 0.5,
                Rigidness = 2
            };
            if (!csf.Compute())
                throw new InvalidOperationException("ClothSimulationFilter failed: " + csf.Error);
            bool[] isGround = csf.IsGround;
            // </snippet:t08_cloth_simulation_filter>

            int tp = 0, fp = 0, fn = 0;
            for (int i = 0; i < points.Count; ++i) {
                if (expectedGround[i] && isGround[i]) tp++;
                else if (!expectedGround[i] && isGround[i]) fp++;
                else if (expectedGround[i] && !isGround[i]) fn++;
            }
            int correct = points.Count - fp - fn;

            return new GroundFilterResult {
                AllPoints = points,
                ExpectedIsGround = expectedGround.ToArray(),
                PredictedIsGround = isGround,
                GroundCount = groundTotal,
                ObstacleCount = obstacleTotal,
                TrueGroundPredicted = tp,
                FalsePositives = fp,
                FalseNegatives = fn,
                AccuracyPct = 100.0 * correct / points.Count,
                PrecisionPct = (tp + fp) > 0 ? 100.0 * tp / (tp + fp) : 0.0,
                RecallPct = 100.0 * tp / groundTotal,
                Iterations = csf.Iterations
            };
        }

        /// <summary> Section 3: MeshAlphaWrap(points) stability at UTM coordinates with CenterInput = true. </summary>
        public static UtmPointWrapResult WrapPointCloudAtUtm(int sampleCount = 240)
        {
            List<Vector3d> unusedNormals;
            List<Vector3d> rawPts = SampleEllipsoid(sampleCount, 2.0, 1.5, 1.2, out unusedNormals);
            var originPts = new List<Vector3d>(rawPts.Count);
            foreach (Vector3d p in rawPts) {
                originPts.Add(new Vector3d(
                    Math.Round(p.x * 1024.0) / 1024.0,
                    Math.Round(p.y * 1024.0) / 1024.0,
                    Math.Round(p.z * 1024.0) / 1024.0));
            }
            Vector3d utmShift = new Vector3d(632000.0, 5712000.0, 96.0);
            var utmPts = new List<Vector3d>(originPts.Count);
            foreach (Vector3d p in originPts)
                utmPts.Add(p + utmShift);

            const double alpha = 0.45;
            const double offset = 0.08;

            // <snippet:t08_alphawrap_pointcloud_utm>
            var wrapOrigin = new MeshAlphaWrap(originPts) {
                Alpha = alpha,
                Offset = offset,
                CenterInput = true
            };
            if (!wrapOrigin.Compute() || wrapOrigin.Result == null)
                throw new InvalidOperationException("Origin MeshAlphaWrap failed: " + wrapOrigin.Status + " " + wrapOrigin.Error);

            var wrapUtmCenterOn = new MeshAlphaWrap(utmPts) {
                Alpha = alpha,
                Offset = offset,
                CenterInput = true
            };
            if (!wrapUtmCenterOn.Compute() || wrapUtmCenterOn.Result == null)
                throw new InvalidOperationException("UTM CenterInput MeshAlphaWrap failed: " + wrapUtmCenterOn.Status + " " + wrapUtmCenterOn.Error);

            var wrapUtmCenterOff = new MeshAlphaWrap(utmPts) {
                Alpha = alpha,
                Offset = offset,
                CenterInput = false
            };
            DMesh3 utmOffMesh = wrapUtmCenterOff.Compute() ? wrapUtmCenterOff.Result : null;
            // </snippet:t08_alphawrap_pointcloud_utm>

            DMesh3 originMesh = wrapOrigin.Result;
            DMesh3 utmOnMesh = wrapUtmCenterOn.Result;

            int originOutside = CountPointsOutside(originMesh, originPts);
            int utmOnOutside = CountPointsOutside(utmOnMesh, utmPts);

            DMesh3 utmOnBack = new DMesh3(utmOnMesh);
            MeshTransforms.Translate(utmOnBack, -utmShift);
            double maxDrift = MaxNearestVertexDistance(originMesh, utmOnBack);

            double maxDriftCenterOff = double.PositiveInfinity;
            if (utmOffMesh != null) {
                DMesh3 utmOffBack = new DMesh3(utmOffMesh);
                MeshTransforms.Translate(utmOffBack, -utmShift);
                maxDriftCenterOff = MaxNearestVertexDistance(originMesh, utmOffBack);
            }

            double oVol = MeshMeasurements.VolumeArea(originMesh, originMesh.TriangleIndices(), originMesh.GetVertex).x;
            double uVol = MeshMeasurements.VolumeArea(utmOnMesh, utmOnMesh.TriangleIndices(), utmOnMesh.GetVertex).x;

            return new UtmPointWrapResult {
                OriginPoints = originPts,
                OriginWrapMesh = originMesh,
                UtmCenterOnWrapMesh = utmOnMesh,
                UtmCenterOffWrapMesh = utmOffMesh,
                UtmShift = utmShift,
                Alpha = alpha,
                Offset = offset,
                OriginVertices = originMesh.VertexCount,
                OriginTriangles = originMesh.TriangleCount,
                UtmCenterOnTriangles = utmOnMesh.TriangleCount,
                UtmCenterOffTriangles = utmOffMesh != null ? utmOffMesh.TriangleCount : 0,
                OriginVolume = oVol,
                UtmCenterOnVolume = uVol,
                OriginCleanReason = MeshRobustRepair.NotCleanReason(originMesh, checkSelfIntersections: true),
                UtmCenterOnCleanReason = MeshRobustRepair.NotCleanReason(utmOnMesh, checkSelfIntersections: true),
                OriginOutsideCount = originOutside,
                UtmCenterOnOutsideCount = utmOnOutside,
                MaxUtmVsOriginVertexDrift = maxDrift,
                MaxUtmCenterOffVsOriginVertexDrift = maxDriftCenterOff
            };
        }

        static int CountPointsOutside(DMesh3 closedMesh, IList<Vector3d> pts)
        {
            var tree = new DMeshAABBTree3(closedMesh, autoBuild: true);
            int outside = 0;
            foreach (Vector3d p in pts) {
                if (tree.WindingNumber(p) < 0.5)
                    outside++;
            }
            return outside;
        }

        static double MaxNearestVertexDistance(DMesh3 reference, DMesh3 probe)
        {
            var tree = new DMeshAABBTree3(reference, autoBuild: true);
            double maxD = 0.0;
            foreach (int vid in probe.VertexIndices()) {
                int tid = tree.FindNearestTriangle(probe.GetVertex(vid));
                DistPoint3Triangle3 dist = MeshQueries.TriangleDistance(reference, tid, probe.GetVertex(vid));
                double d = Math.Sqrt(dist.DistanceSquared);
                if (d > maxD) maxD = d;
            }
            return maxD;
        }
    }
}
