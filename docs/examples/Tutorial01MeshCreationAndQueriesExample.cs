using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Compiled companion for Tutorial 1 ("then and now"): mesh creation, mesh file I/O, and spatial queries.
    /// Runs the same procedural UTM-offset inputs through classic 1.0.324 call patterns on the current library
    /// and newer fork routes so precision, watertightness, exact winding numbers, and batch speedups can be compared.
    /// </summary>
    public static class Tutorial01MeshCreationAndQueriesExample
    {
        public static readonly Vector3d UtmOffset = new Vector3d(500000.0, 5000000.0, 30.0);

        public sealed class InspectionReport
        {
            public int VertexCount;
            public int TriangleCount;
            public bool IsClosed;
            public bool CheckValidity;
            public string NotCleanReason;
            public double Volume;
            public double Area;
        }

        public sealed class IoFormatMetrics
        {
            public string Format;
            public long Bytes;
            public double MaxVertexError;
            public double CentroidShift;
            public bool Closed;
        }

        public sealed class WatertightReport
        {
            public int WatertightTotalRays;
            public int WatertightHits;
            public bool InsideInterior;
            public bool InsideExterior;
            public double WindingInterior;
            public double WindingExterior;
            public double WindingFace;
            public double WindingEdge;
            public double WindingCorner;
            public int TraversalCount;
            public int BruteForceCount;
        }

        public sealed class BatchComparisonReport
        {
            public int QueryCount;
            public int RayHits;
            public int InsideCount;
            public int RayMismatches;
            public int NearestMismatches;
            public int InsideMismatches;
            public int ExactWindingVsCrossingsMismatches;
            public double SerialRayMs;
            public double BatchRayMs;
            public double SerialNearestMs;
            public double BatchNearestMs;
            public double SerialInsideMs;
            public double BatchInsideCrossingsMs;
            public double BatchInsideExactWindingMs;
        }

        /// <summary>
        /// Builds a closed outward-oriented tetrahedron manually via AppendVertex / AppendTriangle.
        /// </summary>
        public static DMesh3 BuildUnitTetrahedron()
        {
            var mesh = new DMesh3();
            int a = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int b = mesh.AppendVertex(new Vector3d(1, 0, 0));
            int c = mesh.AppendVertex(new Vector3d(0, 1, 0));
            int d = mesh.AppendVertex(new Vector3d(0, 0, 1));
            mesh.AppendTriangle(a, c, b);
            mesh.AppendTriangle(a, b, d);
            mesh.AppendTriangle(a, d, c);
            mesh.AppendTriangle(b, c, d);
            return mesh;
        }

        /// <summary>
        /// Generates a closed normalized-cube sphere with outward normals and shifts it to UTM-scale coordinates.
        /// </summary>
        public static DMesh3 CreateUtmSphere(int edgeVertices = 12)
        {
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = edgeVertices }
                .Generate().MakeDMesh();
            MeshNormals.QuickCompute(sphere);
            MeshTransforms.Translate(sphere, UtmOffset);
            return sphere;
        }

        /// <summary>
        /// Runs both classic topology checks (IsClosed, CheckValidity, VolumeArea) and the solid repair check (NotCleanReason).
        /// </summary>
        public static InspectionReport InspectMesh(DMesh3 mesh)
        {
            // <snippet:inspect>
            Vector2d va = MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex);
            return new InspectionReport {
                VertexCount = mesh.VertexCount,
                TriangleCount = mesh.TriangleCount,
                IsClosed = mesh.IsClosed(),
                CheckValidity = mesh.CheckValidity(false, FailMode.ReturnOnly),
                NotCleanReason = MeshRobustRepair.NotCleanReason(mesh),
                Volume = va.x,
                Area = va.y
            };
            // </snippet:inspect>
        }

        /// <summary>
        /// Round-trips the same UTM sphere through direct binary STL (classic float32 pitfall), ASCII STL
        /// (parsed and welded in double since #1803), binary PLY (double), GLB (double node offset), and 3MF.
        /// </summary>
        public static List<IoFormatMetrics> CompareFileIo(string directory, DMesh3 mesh)
        {
            var refTree = new DMeshAABBTree3(mesh, true);
            Vector3d refCenter = mesh.GetBounds().Center;
            var results = new List<IoFormatMetrics>();

            WriteOptions binOpts = WriteOptions.Defaults;
            binOpts.bWriteBinary = true;
            binOpts.bPerVertexNormals = true;

            WriteOptions asciiOpts = WriteOptions.Defaults;
            asciiOpts.bWriteBinary = false;

            var specs = new[] {
                ("stl-binary", "sphere.bin.stl", binOpts),
                ("stl-ascii", "sphere.asc.stl", asciiOpts),
                ("ply-binary", "sphere.ply", binOpts),
                ("glb", "sphere.glb", binOpts),
                ("3mf", "sphere.3mf", WriteOptions.Defaults)
            };

            foreach (var (label, fileName, opts) in specs) {
                // <snippet:file-io>
                string path = Path.Combine(directory, fileName);
                IOWriteResult wrote = StandardMeshWriter.WriteMesh(path, mesh, opts);
                if (wrote.code != IOCode.Ok)
                    throw new IOException($"write failed ({label}): {wrote.message}");

                var builder = new DMesh3Builder();
                IOReadResult read = StandardMeshReader.ReadFile(path, ReadOptions.Defaults, builder);
                if (read.code != IOCode.Ok || builder.Meshes.Count == 0)
                    throw new IOException($"read failed ({label}): {read.message}");

                DMesh3 loaded = builder.Meshes[0];
                double maxSqr = 0.0;
                foreach (int vid in loaded.VertexIndices()) {
                    refTree.FindNearestTriangle(loaded.GetVertex(vid), out double d2);
                    if (d2 > maxSqr) maxSqr = d2;
                }
                // </snippet:file-io>

                results.Add(new IoFormatMetrics {
                    Format = label,
                    Bytes = new FileInfo(path).Length,
                    MaxVertexError = Math.Sqrt(maxSqr),
                    CentroidShift = (loaded.GetBounds().Center - refCenter).Length,
                    Closed = loaded.IsClosed()
                });
            }

            return results;
        }

        /// <summary>
        /// Verifies exact ray-edge/vertex watertightness, Simulation-of-Simplicity IsInside parity, exact WindingNumber
        /// principal values at UTM scale, and double-precision TreeTraversal (NextBoxDF) against a brute-force scan.
        /// </summary>
        public static WatertightReport VerifyWatertightQueries(DMesh3 utmSphere)
        {
            DMesh3 cube = new GridBox3Generator {
                Box = new Box3d(UtmOffset + new Vector3d(1, 1, 1), Vector3d.One),
                EdgeVertices = 5
            }.Generate().MakeDMesh();
            var cubeTree = new DMeshAABBTree3(cube, autoBuild: true);
            Vector3d center = cube.GetBounds().Center;

            // Shoot inward rays directly through every vertex and every edge midpoint of the closed box.
            int total = 0, hits = 0;
            foreach (int vid in cube.VertexIndices()) {
                Vector3d p = cube.GetVertex(vid);
                Vector3d dir = (center - p).Normalized;
                if (cubeTree.FindNearestHitTriangle(new Ray3d(p - 5.0 * dir, dir)) != DMesh3.InvalidID)
                    ++hits;
                ++total;
            }
            foreach (int eid in cube.EdgeIndices()) {
                Index2i ev = cube.GetEdgeV(eid);
                Vector3d mid = 0.5 * (cube.GetVertex(ev.a) + cube.GetVertex(ev.b));
                Vector3d dir = (center - mid).Normalized;
                if (cubeTree.FindNearestHitTriangle(new Ray3d(mid - 5.0 * dir, dir)) != DMesh3.InvalidID)
                    ++hits;
                ++total;
            }

            // Custom TreeTraversal using exact AxisAlignedBox3d (NextBoxDF) around the north pole of utmSphere.
            // <snippet:tree-traversal>
            var sphereTree = new DMeshAABBTree3(utmSphere, autoBuild: true);
            AxisAlignedBox3d sb = utmSphere.GetBounds();
            double sphereScale = 0.5 * sb.MaxDim;
            Vector3d probe = sb.Center + sphereScale * Vector3d.AxisZ;
            double radius = 0.35 * sphereScale;
            var capBox = new AxisAlignedBox3d(probe, radius);
            var visited = new HashSet<int>();
            sphereTree.DoTraversal(new DMeshAABBTree3.TreeTraversal {
                NextBoxDF = (box, depth) => box.Intersects(capBox),
                NextTriangleF = tid => {
                    if (utmSphere.GetTriBounds(tid).Intersects(capBox))
                        visited.Add(tid);
                }
            });
            // </snippet:tree-traversal>

            int brute = 0;
            foreach (int tid in utmSphere.TriangleIndices()) {
                if (utmSphere.GetTriBounds(tid).Intersects(capBox))
                    ++brute;
            }

            Vector3d facePt = center + Vector3d.AxisX;
            Vector3d edgePt = center + Vector3d.AxisX + Vector3d.AxisY;
            Vector3d cornerPt = center + new Vector3d(1, 1, 1);

            return new WatertightReport {
                WatertightTotalRays = total,
                WatertightHits = hits,
                InsideInterior = cubeTree.IsInside(center),
                InsideExterior = cubeTree.IsInside(center - 2.0 * Vector3d.AxisX),
                WindingInterior = cubeTree.WindingNumber(center),
                WindingExterior = cubeTree.WindingNumber(center - 2.0 * Vector3d.AxisX),
                WindingFace = cubeTree.WindingNumber(facePt),
                WindingEdge = cubeTree.WindingNumber(edgePt),
                WindingCorner = cubeTree.WindingNumber(cornerPt),
                TraversalCount = visited.Count,
                BruteForceCount = brute
            };
        }

        static double Median(double[] values)
        {
            double[] copy = (double[])values.Clone();
            Array.Sort(copy);
            return copy[copy.Length / 2];
        }

        /// <summary>
        /// Benchmarks serial single-query loops against MeshBatchQueries on identical rays and points,
        /// optionally running un-timed warmups and taking the median elapsed time over timedRuns iterations,
        /// and verifying bit-identical results across both routes.
        /// </summary>
        public static BatchComparisonReport CompareSingleVsBatchQueries(
            DMesh3 mesh, int queryCount, int warmupRuns = 0, int timedRuns = 1)
        {
            if (warmupRuns < 0) throw new ArgumentOutOfRangeException(nameof(warmupRuns));
            if (timedRuns < 1) throw new ArgumentOutOfRangeException(nameof(timedRuns));

            var tree = new DMeshAABBTree3(mesh, autoBuild: true);
            AxisAlignedBox3d bounds = mesh.GetBounds();
            Vector3d center = bounds.Center;
            double r = 0.5 * bounds.MaxDim;

            var rays = new Ray3d[queryCount];
            var points = new Vector3d[queryCount];
            double goldenAngle = Math.PI * (3.0 - Math.Sqrt(5.0));

            for (int i = 0; i < queryCount; ++i) {
                double y = 1.0 - 2.0 * (i + 0.5) / queryCount;
                double rad = Math.Sqrt(Math.Max(0.0, 1.0 - y * y));
                double theta = goldenAngle * i;
                var dirOut = new Vector3d(Math.Cos(theta) * rad, y, Math.Sin(theta) * rad);

                // Include ~10% misses by aiming every 10th ray outward instead of inward.
                Vector3d origin = center + 2.5 * r * dirOut;
                Vector3d rayDir = (i % 10 == 0) ? dirOut : -dirOut;
                rays[i] = new Ray3d(origin, rayDir.Normalized);

                // Half strictly inside, half outside (excluding exact surface boundary).
                double distScale = (i % 2 == 0) ? 0.45 * r : 1.35 * r;
                points[i] = center + distScale * dirOut;
            }

            var serialRays = new RayHit[queryCount];
            var serialNearest = new NearestPointResult[queryCount];
            var serialInside = new InsideStatus[queryCount];
            var batchRays = new RayHit[queryCount];
            var batchNearest = new NearestPointResult[queryCount];
            var batchInsideCross = new InsideStatus[queryCount];
            var batchInsideWinding = new InsideStatus[queryCount];

            var serialRaySamples = new double[timedRuns];
            var batchRaySamples = new double[timedRuns];
            var serialNearestSamples = new double[timedRuns];
            var batchNearestSamples = new double[timedRuns];
            var serialInsideSamples = new double[timedRuns];
            var batchInsideCrossSamples = new double[timedRuns];
            var batchInsideWindingSamples = new double[timedRuns];

            var sw = new Stopwatch();
            int totalPasses = warmupRuns + timedRuns;
            for (int pass = 0; pass < totalPasses; ++pass) {
                // Classic call pattern: sequential single calls.
                sw.Restart();
                for (int i = 0; i < queryCount; ++i) {
                    int tid = tree.FindNearestHitTriangle(rays[i]);
                    double t = double.MaxValue;
                    if (tid != DMesh3.InvalidID) {
                        IntrRay3Triangle3 hit = MeshQueries.TriangleIntersection(mesh, tid, rays[i]);
                        t = hit.RayParameter;
                    }
                    serialRays[i] = new RayHit { Triangle = tid, T = t };
                }
                double sRayMs = sw.Elapsed.TotalMilliseconds;

                sw.Restart();
                for (int i = 0; i < queryCount; ++i) {
                    int tid = tree.FindNearestTriangle(points[i]);
                    DistPoint3Triangle3 d = MeshQueries.TriangleDistance(mesh, tid, points[i]);
                    serialNearest[i] = new NearestPointResult {
                        Triangle = tid,
                        Point = d.TriangleClosest,
                        Bary = d.TriangleBaryCoords,
                        Distance = Math.Sqrt(d.DistanceSquared)
                    };
                }
                double sNearMs = sw.Elapsed.TotalMilliseconds;

                sw.Restart();
                for (int i = 0; i < queryCount; ++i)
                    serialInside[i] = tree.IsInside(points[i]) ? InsideStatus.Inside : InsideStatus.Outside;
                double sInMs = sw.Elapsed.TotalMilliseconds;

                // New route: Morton-sorted parallel MeshBatchQueries.
                // <snippet:batch-queries>
                sw.Restart();
                BatchStatus stR = MeshBatchQueries.IntersectBatch(tree, rays, batchRays);
                double bRayMs = sw.Elapsed.TotalMilliseconds;
                if (stR != BatchStatus.Ok) throw new InvalidOperationException("IntersectBatch failed: " + stR);

                sw.Restart();
                BatchStatus stN = MeshBatchQueries.NearestPointBatch(tree, points, batchNearest);
                double bNearMs = sw.Elapsed.TotalMilliseconds;
                if (stN != BatchStatus.Ok) throw new InvalidOperationException("NearestPointBatch failed: " + stN);

                sw.Restart();
                BatchStatus stC = MeshBatchQueries.IsInsideBatch(tree, points, batchInsideCross, InsideMethod.Crossings);
                double bInCrossMs = sw.Elapsed.TotalMilliseconds;
                if (stC != BatchStatus.Ok) throw new InvalidOperationException("IsInsideBatch(Crossings) failed: " + stC);

                sw.Restart();
                BatchStatus stW = MeshBatchQueries.IsInsideBatch(tree, points, batchInsideWinding, InsideMethod.ExactWindingNumber);
                double bInWindingMs = sw.Elapsed.TotalMilliseconds;
                if (stW != BatchStatus.Ok) throw new InvalidOperationException("IsInsideBatch(ExactWindingNumber) failed: " + stW);
                // </snippet:batch-queries>

                if (pass >= warmupRuns) {
                    int k = pass - warmupRuns;
                    serialRaySamples[k] = sRayMs;
                    batchRaySamples[k] = bRayMs;
                    serialNearestSamples[k] = sNearMs;
                    batchNearestSamples[k] = bNearMs;
                    serialInsideSamples[k] = sInMs;
                    batchInsideCrossSamples[k] = bInCrossMs;
                    batchInsideWindingSamples[k] = bInWindingMs;
                }
            }

            int rayMismatch = 0, nearestMismatch = 0, insideMismatch = 0, windingMismatch = 0;
            int rayHits = 0, insideCount = 0;

            for (int i = 0; i < queryCount; ++i) {
                if (serialRays[i].Triangle != DMesh3.InvalidID) ++rayHits;
                if (serialRays[i].Triangle != batchRays[i].Triangle
                    || BitConverter.DoubleToInt64Bits(serialRays[i].T) != BitConverter.DoubleToInt64Bits(batchRays[i].T))
                    ++rayMismatch;

                if (serialNearest[i].Triangle != batchNearest[i].Triangle
                    || BitConverter.DoubleToInt64Bits(serialNearest[i].Distance) != BitConverter.DoubleToInt64Bits(batchNearest[i].Distance)
                    || serialNearest[i].Point != batchNearest[i].Point
                    || serialNearest[i].Bary != batchNearest[i].Bary)
                    ++nearestMismatch;

                if (serialInside[i] == InsideStatus.Inside) ++insideCount;
                if (serialInside[i] != batchInsideCross[i]) ++insideMismatch;
                if (batchInsideCross[i] != batchInsideWinding[i]) ++windingMismatch;
            }

            return new BatchComparisonReport {
                QueryCount = queryCount,
                RayHits = rayHits,
                InsideCount = insideCount,
                RayMismatches = rayMismatch,
                NearestMismatches = nearestMismatch,
                InsideMismatches = insideMismatch,
                ExactWindingVsCrossingsMismatches = windingMismatch,
                SerialRayMs = Median(serialRaySamples),
                BatchRayMs = Median(batchRaySamples),
                SerialNearestMs = Median(serialNearestSamples),
                BatchNearestMs = Median(batchNearestSamples),
                SerialInsideMs = Median(serialInsideSamples),
                BatchInsideCrossingsMs = Median(batchInsideCrossSamples),
                BatchInsideExactWindingMs = Median(batchInsideWindingSamples)
            };
        }
    }
}
