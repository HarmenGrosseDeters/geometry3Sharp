// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Tutorial 7 ("Then and Now" — DMesh3 Internals, Face Provenance, Intrinsic Triangulations, and Geodesics):
    /// demonstrates sparse-ID compaction vs. TrackFaceProvenance, extrinsic obtuse meshes vs.
    /// IntrinsicTriangulation with exact integer coordinates, and edge-graph Dijkstra vs. heat, FlipOut,
    /// PolyhedralGeodesicDistance, and MeshGeodesicBezier curves.
    /// </summary>
    public static class Tutorial07DMesh3ProvenanceAndGeodesicsExample
    {
        public sealed class ProvenanceResult
        {
            public DMesh3 BooleanMesh;
            public TriangleProvenance[] Provenance;

            public int SparseTriangleCount;
            public int SparseMaxTriangleId;
            public bool SparseIsCompact;
            public int CompactMaxTriangleId;
            public bool CompactIsCompact;

            public int BooleanTriangles;
            public int ValidProvenanceCount;
            public int FromBaseCount;
            public int FromToolReversedCount;
            public double MaxSourcePlaneDistance;
            public double BooleanVolume;
            public string BooleanCleanReason;
        }

        public sealed class IntrinsicResult
        {
            public DMesh3 InputGrid;
            public DMesh3 CommonSubdivisionMesh;

            public int InputTriangles;
            public int InputNegativeCotanEdges;
            public double InputMinAngleDeg;

            public bool HasIntegerCoordinates;
            public int IntrinsicFlips;
            public int IntrinsicBoundarySplits;
            public int IntrinsicNegativeCotanEdges;
            public double IntrinsicMinAngleDeg;
            public CommonSubdivisionStatus SubdivisionStatus;
            public int SubdivisionTriangles;
            public double InputArea;
            public double SubdivisionArea;
            public double MaxAreaError;
        }

        public sealed class GeodesicsResult
        {
            public DMesh3 CubeMesh;
            public Vector3d[] DijkstraPath;
            public Vector3d[] ExactPath;
            public Vector3d[] FlipOutPath;

            public DMesh3 DomeMesh;
            public Vector3d[] BezierPath;
            public Vector3d[] BezierControlPoints;

            public double ExactCubeAnalyticLength;
            public double DijkstraLength;
            public double DijkstraErrorPct;
            public double HeatDistance;
            public double HeatErrorPct;
            public double ExactPolyhedralDistance;
            public double ExactPolyhedralPathLength;
            public double ExactErrorPct;
            public double FlipOutLength;
            public double FlipOutErrorPct;

            public PolyhedralGeodesicStatus ExactStatus;
            public GeodesicPathStatus FlipOutStatus;
            public GeodesicPathStatus BezierStatus;
            public double BezierLength;
            public double BezierMaxSurfaceDeviation;
        }

        /// <summary> Builds a sheared 5x5 grid with obtuse diagonals (positive extrinsic negative cotan weights). </summary>
        public static DMesh3 CreateShearedPlanarGrid(int n = 4)
        {
            var mesh = new DMesh3();
            for (int j = 0; j <= n; ++j) {
                for (int i = 0; i <= n; ++i)
                    mesh.AppendVertex(new Vector3d(i + 1.0 * j, 0.75 * j, 0.0));
            }
            for (int j = 0; j < n; ++j) {
                for (int i = 0; i < n; ++i) {
                    int a = j * (n + 1) + i;
                    int b = a + 1;
                    int c = a + (n + 1);
                    int d = c + 1;
                    mesh.AppendTriangle(a, b, d);
                    mesh.AppendTriangle(a, d, c);
                }
            }
            return mesh;
        }

        /// <summary> Builds a subdivided unit cube [0,1]^3 with oriented diagonals that challenge edge-graph Dijkstra. </summary>
        public static DMesh3 CreateSubdividedUnitCube(int cellsPerEdge, out int cornerOriginVid, out int cornerOppositeVid)
        {
            DMesh3 cube = new GridBox3Generator {
                Box = new Box3d(new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One)),
                EdgeVertices = cellsPerEdge,
                NoSharedVertices = false
            }.Generate().MakeDMesh();

            cornerOriginVid = FindClosestVertex(cube, new Vector3d(0.0, 0.0, 0.0));
            cornerOppositeVid = FindClosestVertex(cube, new Vector3d(1.0, 1.0, 1.0));
            return cube;
        }

        /// <summary> Section 1: Sparse ID compaction and ExactMeshBoolean.TrackFaceProvenance. </summary>
        public static ProvenanceResult InspectInternalsAndProvenance()
        {
            DMesh3 block = new GridBox3Generator {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(2.0, 1.0, 1.0))),
                EdgeVertices = 4,
                NoSharedVertices = false
            }.Generate().MakeDMesh();

            DMesh3 cutter = new TrivialBox3Generator {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0.5, 0.25, 0.25), new Vector3d(1.5, 1.25, 1.25))),
                NoSharedVertices = false
            }.Generate().MakeDMesh();

            // <snippet:t07_dmesh3_compact_and_provenance>
            var sparse = new DMesh3(block);
            for (int tid = 0; tid < 4; ++tid)
                sparse.RemoveTriangle(tid);
            bool beforeCompact = sparse.IsCompact;
            int beforeMaxTid = sparse.MaxTriangleID;
            var compacted = new DMesh3(sparse, bCompact: true, bWantNormals: false, bWantColors: false, bWantUVs: false);

            var boolean = new ExactMeshBoolean(block, cutter, ExactMeshBoolean.Operations.Difference) {
                SafeRounding = true,
                TrackFaceProvenance = true
            };
            if (!boolean.Compute() || !boolean.RoundingClean || boolean.Result == null)
                throw new InvalidOperationException("Boolean failed: " + boolean.Error);
            DMesh3 result = boolean.Result;
            TriangleProvenance[] prov = boolean.ResultProvenance;
            // </snippet:t07_dmesh3_compact_and_provenance>

            DMesh3[] sources = new[] { block, cutter };
            int validCount = 0;
            int fromBase = 0;
            int fromToolRev = 0;
            double maxPlaneErr = 0.0;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;

            foreach (int tid in result.TriangleIndices()) {
                TriangleProvenance tp = prov[tid];
                if (!tp.IsValid)
                    continue;
                validCount++;
                if (tp.MeshIndex == 0 && !tp.Reversed)
                    fromBase++;
                else if (tp.MeshIndex == 1 && tp.Reversed)
                    fromToolRev++;

                DMesh3 src = sources[tp.MeshIndex];
                src.GetTriVertices(tp.SourceTriangle, ref a, ref b, ref c);
                Vector3d n = src.GetTriNormal(tp.SourceTriangle);
                Vector3d cent = result.GetTriCentroid(tid);
                double planeDist = Math.Abs((cent - a).Dot(n));
                if (planeDist > maxPlaneErr)
                    maxPlaneErr = planeDist;
            }

            double vol = MeshMeasurements.VolumeArea(result, result.TriangleIndices(), result.GetVertex).x;
            return new ProvenanceResult {
                BooleanMesh = result,
                Provenance = prov,
                SparseTriangleCount = sparse.TriangleCount,
                SparseMaxTriangleId = beforeMaxTid,
                SparseIsCompact = beforeCompact,
                CompactMaxTriangleId = compacted.MaxTriangleID,
                CompactIsCompact = compacted.IsCompact,
                BooleanTriangles = result.TriangleCount,
                ValidProvenanceCount = validCount,
                FromBaseCount = fromBase,
                FromToolReversedCount = fromToolRev,
                MaxSourcePlaneDistance = maxPlaneErr,
                BooleanVolume = vol,
                BooleanCleanReason = MeshRobustRepair.NotCleanReason(result, checkSelfIntersections: true)
            };
        }

        /// <summary> Section 2: Skewed extrinsic grid vs IntrinsicTriangulation with EnableIntegerCoordinates. </summary>
        public static IntrinsicResult CompareExtrinsicVsIntrinsicDelaunay()
        {
            DMesh3 grid = CreateShearedPlanarGrid(4);

            // Extrinsic cotan weights & min angle before flipping
            var extRef = new IntrinsicTriangulation(grid);
            int extNeg = 0;
            for (int h = 0; h < extRef.HalfedgeCount; ++h) {
                int twin = extRef.Twin(h);
                if (twin >= 0 && h > twin) continue;
                if (extRef.CotanWeight(h) < -1e-12)
                    extNeg++;
            }
            double extMinAngle = extRef.MinAngle() * MathUtil.Rad2Deg;

            // <snippet:t07_intrinsic_integer_coords>
            var intrinsic = new IntrinsicTriangulation(grid);
            bool integersEnabled = intrinsic.EnableIntegerCoordinates();
            IntrinsicRefinementResult refRes = intrinsic.DelaunayRefine(minAngleDegrees: 0);
            IntrinsicCommonSubdivision overlay = intrinsic.ExtractCommonSubdivision();
            DMesh3 overlayMesh = overlay.ToMesh();
            // </snippet:t07_intrinsic_integer_coords>

            double inArea = MeshMeasurements.VolumeArea(grid, grid.TriangleIndices(), grid.GetVertex).y;
            double subArea = MeshMeasurements.VolumeArea(overlayMesh, overlayMesh.TriangleIndices(), overlayMesh.GetVertex).y;

            return new IntrinsicResult {
                InputGrid = grid,
                CommonSubdivisionMesh = overlayMesh,
                InputTriangles = grid.TriangleCount,
                InputNegativeCotanEdges = extNeg,
                InputMinAngleDeg = extMinAngle,
                HasIntegerCoordinates = integersEnabled && intrinsic.HasIntegerCoordinates,
                IntrinsicFlips = refRes.Flips,
                IntrinsicBoundarySplits = refRes.BoundarySplits,
                IntrinsicNegativeCotanEdges = refRes.NegativeWeights,
                IntrinsicMinAngleDeg = intrinsic.MinAngle() * MathUtil.Rad2Deg,
                SubdivisionStatus = overlay.Status,
                SubdivisionTriangles = overlayMesh.TriangleCount,
                InputArea = inArea,
                SubdivisionArea = subArea,
                MaxAreaError = Math.Max(overlay.MaxInputAreaError, overlay.MaxIntrinsicAreaError)
            };
        }

        /// <summary> Section 3: Dijkstra, Heat method, Exact Polyhedral, FlipOut, and MeshGeodesicBezier. </summary>
        public static GeodesicsResult CompareGeodesicsAndBezier()
        {
            int vStart, vEnd;
            DMesh3 cube = CreateSubdividedUnitCube(4, out vStart, out vEnd);
            double exactAnalytic = Math.Sqrt(5.0);

            // Classic extrinsic Dijkstra along mesh edges
            double dijkDist;
            Vector3d[] dijkPath = ComputeEdgeDijkstra(cube, vStart, vEnd, out dijkDist);

            // <snippet:t07_geodesics_and_bezier>
            var heat = new MeshGeodesicDistance(cube) { IntrinsicRefine = true };
            heat.Compute(new[] { vStart });
            double heatDist = heat.Distance[vEnd];

            var exactPoly = new PolyhedralGeodesicDistance(cube);
            PolyhedralGeodesicStatus exactStatus = exactPoly.Compute(new[] { vStart });
            PolyhedralGeodesicPath exactPath = exactPoly.TracePath(vEnd);

            var flipOut = new MeshGeodesicPath(cube);
            GeodesicPathStatus flipStatus = flipOut.Compute(vStart, vEnd);
            // </snippet:t07_geodesics_and_bezier>

            var exactPts = new Vector3d[exactPath.Points.Count];
            for (int i = 0; i < exactPts.Length; ++i)
                exactPts[i] = exactPath.Points[i].Position;

            // Bezier curve on a smooth curved patch (subdivided box extruded/displaced into a parabolic hill)
            DMesh3 dome = BuildParabolicPatch(6);
            int c0 = FindClosestVertex(dome, new Vector3d(0.0, 0.0, 0.0));
            int c1 = FindClosestVertex(dome, new Vector3d(0.0, 2.0, 0.0));
            int c2 = FindClosestVertex(dome, new Vector3d(2.0, 2.0, 0.0));
            int c3 = FindClosestVertex(dome, new Vector3d(2.0, 0.0, 0.0));
            // <snippet:t07_geodesic_bezier>
            int[] ctrlVids = new[] { c0, c1, c2, c3 };
            var bezier = new MeshGeodesicBezier(dome);
            GeodesicPathStatus bezStatus = bezier.Compute(ctrlVids, 12);
            // </snippet:t07_geodesic_bezier>
            var domeTree = new DMeshAABBTree3(dome, autoBuild: true);
            double maxSurfDev = 0.0;
            foreach (Vector3d pt in bezier.Path) {
                int tid = domeTree.FindNearestTriangle(pt);
                DistPoint3Triangle3 dist = MeshQueries.TriangleDistance(dome, tid, pt);
                double d = Math.Sqrt(dist.DistanceSquared);
                if (d > maxSurfDev) maxSurfDev = d;
            }

            return new GeodesicsResult {
                CubeMesh = cube,
                DijkstraPath = dijkPath,
                ExactPath = exactPts,
                FlipOutPath = flipOut.Path.ToArray(),
                DomeMesh = dome,
                BezierPath = bezier.Path.ToArray(),
                BezierControlPoints = new[] {
                    dome.GetVertex(c0), dome.GetVertex(c1), dome.GetVertex(c2), dome.GetVertex(c3)
                },
                ExactCubeAnalyticLength = exactAnalytic,
                DijkstraLength = dijkDist,
                DijkstraErrorPct = 100.0 * Math.Abs(dijkDist - exactAnalytic) / exactAnalytic,
                HeatDistance = heatDist,
                HeatErrorPct = 100.0 * Math.Abs(heatDist - exactAnalytic) / exactAnalytic,
                ExactPolyhedralDistance = exactPoly.Distance[vEnd],
                ExactPolyhedralPathLength = exactPath.Length,
                ExactErrorPct = 100.0 * Math.Abs(exactPath.Length - exactAnalytic) / exactAnalytic,
                FlipOutLength = flipOut.Length,
                FlipOutErrorPct = 100.0 * Math.Abs(flipOut.Length - exactAnalytic) / exactAnalytic,
                ExactStatus = exactStatus,
                FlipOutStatus = flipStatus,
                BezierStatus = bezStatus,
                BezierLength = bezier.Length,
                BezierMaxSurfaceDeviation = maxSurfDev
            };
        }

        static DMesh3 BuildParabolicPatch(int n)
        {
            var mesh = new DMesh3();
            for (int j = 0; j <= n; ++j) {
                for (int i = 0; i <= n; ++i) {
                    double x = 2.0 * i / n;
                    double y = 2.0 * j / n;
                    double dx = x - 1.0;
                    double dy = y - 1.0;
                    double z = 0.45 * (1.0 - 0.5 * (dx * dx + dy * dy));
                    mesh.AppendVertex(new Vector3d(x, y, z));
                }
            }
            for (int j = 0; j < n; ++j) {
                for (int i = 0; i < n; ++i) {
                    int a = j * (n + 1) + i;
                    int b = a + 1;
                    int c = a + n + 1;
                    int d = c + 1;
                    mesh.AppendTriangle(a, b, d);
                    mesh.AppendTriangle(a, d, c);
                }
            }
            return mesh;
        }

        static int FindClosestVertex(DMesh3 mesh, Vector3d target)
        {
            int best = DMesh3.InvalidID;
            double bestD2 = double.PositiveInfinity;
            foreach (int vid in mesh.VertexIndices()) {
                double d2 = mesh.GetVertex(vid).DistanceSquared(target);
                if (d2 < bestD2) {
                    bestD2 = d2;
                    best = vid;
                }
            }
            return best;
        }

        static Vector3d[] ComputeEdgeDijkstra(DMesh3 mesh, int startVid, int endVid, out double totalLen)
        {
            int n = mesh.MaxVertexID;
            double[] dist = new double[n];
            int[] prev = new int[n];
            bool[] done = new bool[n];
            for (int i = 0; i < n; ++i) {
                dist[i] = double.PositiveInfinity;
                prev[i] = DMesh3.InvalidID;
            }
            dist[startVid] = 0.0;

            for (int step = 0; step < n; ++step) {
                int u = -1;
                double best = double.PositiveInfinity;
                foreach (int v in mesh.VertexIndices()) {
                    if (!done[v] && dist[v] < best) {
                        best = dist[v];
                        u = v;
                    }
                }
                if (u < 0 || u == endVid) break;
                done[u] = true;
                Vector3d pu = mesh.GetVertex(u);
                foreach (int nbr in mesh.VtxVerticesItr(u)) {
                    if (done[nbr]) continue;
                    double w = pu.Distance(mesh.GetVertex(nbr));
                    if (dist[u] + w < dist[nbr]) {
                        dist[nbr] = dist[u] + w;
                        prev[nbr] = u;
                    }
                }
            }

            totalLen = dist[endVid];
            var path = new List<Vector3d>();
            for (int cur = endVid; cur != DMesh3.InvalidID; cur = prev[cur])
                path.Add(mesh.GetVertex(cur));
            path.Reverse();
            return path.ToArray();
        }
    }
}
