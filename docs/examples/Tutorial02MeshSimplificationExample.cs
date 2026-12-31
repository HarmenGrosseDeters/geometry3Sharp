using System;
using System.Collections.Generic;
using System.Diagnostics;
using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Compiled companion for Tutorial 2 ("then and now"): mesh simplification with Reducer,
    /// MeshConstraints, certified one-sided/two-sided MaxDeviation, MeshEnvelope,
    /// PreventSelfIntersections, and parallel PartitionedReducer.
    /// </summary>
    public static class Tutorial02MeshSimplificationExample
    {
        public static readonly Vector3d UtmOffset = new Vector3d(500000.0, 5000000.0, 30.0);

        public sealed class UtmAndBoundaryReport
        {
            public int InputSphereTriangles;
            public int OriginReducedTriangles;
            public int UtmReducedTriangles;
            public double UtmHausdorffUpper;
            public bool UtmCheckValidity;
            public string UtmNotCleanReason;

            public int PlateInputTriangles;
            public int UnconstrainedReducedTriangles;
            public double UnconstrainedMaxBoundaryDrift;
            public int DefaultReducedTriangles;
            public double DefaultMaxBoundaryDrift;
        }

        public sealed class DeviationReport
        {
            public int InputTriangles;
            public double InputMaxZ;
            public int OneSidedTriangles;
            public double OneSidedMaxZ;
            public double OneSidedResToInUpper;
            public double OneSidedInToResUpper;
            public int OneSidedEnvelopeInside;

            public int TwoSidedTriangles;
            public double TwoSidedMaxZ;
            public double TwoSidedResToInUpper;
            public double TwoSidedInToResUpper;
            public int TwoSidedEnvelopeInside;
            public EnvelopeStatus EnvelopeStatus;
        }

        public sealed class SelfIntersectionReport
        {
            public int InputTriangles;
            public int UnsafeTriangles;
            public string UnsafeNotCleanReason;
            public int SafeTriangles;
            public string SafeNotCleanReason;
        }

        public sealed class PartitionedReport
        {
            public int InputTriangles;
            public int SerialTriangles;
            public double SerialMs;
            public int PartitionedSerialTriangles;
            public double PartitionedSerialMs;
            public int PartitionedParallelTriangles;
            public double PartitionedParallelMs;
            public bool UsedPartition;
            public int ParallelVsSerialBitMismatches;
            public string PartitionedNotCleanReason;
        }

        public static DMesh3 CreateSphere(int edgeVertices, Vector3d offset)
        {
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = edgeVertices }
                .Generate().MakeDMesh();
            MeshNormals.QuickCompute(sphere);
            if (offset != Vector3d.Zero)
                MeshTransforms.Translate(sphere, offset);
            return sphere;
        }

        /// <summary>
        /// Builds an open subdivided [0,1]^2 plate with a smooth interior bump and crisp square border.
        /// </summary>
        public static DMesh3 CreateBumpedOpenPlate(int gridN = 8)
        {
            var mesh = new DMesh3();
            int[,] vid = new int[gridN + 1, gridN + 1];
            for (int y = 0; y <= gridN; ++y) {
                for (int x = 0; x <= gridN; ++x) {
                    double u = (double)x / gridN;
                    double v = (double)y / gridN;
                    double bump = 0.15 * Math.Sin(Math.PI * u) * Math.Sin(Math.PI * v);
                    vid[x, y] = mesh.AppendVertex(new Vector3d(u, v, bump));
                }
            }
            for (int y = 0; y < gridN; ++y) {
                for (int x = 0; x < gridN; ++x) {
                    mesh.AppendTriangle(vid[x, y], vid[x + 1, y], vid[x + 1, y + 1]);
                    mesh.AppendTriangle(vid[x, y], vid[x + 1, y + 1], vid[x, y + 1]);
                }
            }
            return mesh;
        }

        /// <summary>
        /// Builds a closed [0,2]x[0,2]x[0,1] block with a narrow pyramid spike on top (z up to 1.5, base half-width 0.03).
        /// </summary>
        public static DMesh3 CreateSpikedBox()
        {
            var mesh = new DMesh3();
            // Bottom z=0 corners
            int b0 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int b1 = mesh.AppendVertex(new Vector3d(2, 0, 0));
            int b2 = mesh.AppendVertex(new Vector3d(2, 2, 0));
            int b3 = mesh.AppendVertex(new Vector3d(0, 2, 0));
            // Top z=1 corners
            int t0 = mesh.AppendVertex(new Vector3d(0, 0, 1));
            int t1 = mesh.AppendVertex(new Vector3d(2, 0, 1));
            int t2 = mesh.AppendVertex(new Vector3d(2, 2, 1));
            int t3 = mesh.AppendVertex(new Vector3d(0, 2, 1));
            // Narrow spike base centered at (1, 1, 1) with half-width r = 0.03 and apex at z = 1.5
            double r = 0.03;
            int s0 = mesh.AppendVertex(new Vector3d(1 - r, 1 - r, 1));
            int s1 = mesh.AppendVertex(new Vector3d(1 + r, 1 - r, 1));
            int s2 = mesh.AppendVertex(new Vector3d(1 + r, 1 + r, 1));
            int s3 = mesh.AppendVertex(new Vector3d(1 - r, 1 + r, 1));
            int apex = mesh.AppendVertex(new Vector3d(1, 1, 1.5));

            // Bottom
            mesh.AppendTriangle(b0, b2, b1);
            mesh.AppendTriangle(b0, b3, b2);
            // Sides
            mesh.AppendTriangle(b0, b1, t1); mesh.AppendTriangle(b0, t1, t0);
            mesh.AppendTriangle(b1, b2, t2); mesh.AppendTriangle(b1, t2, t1);
            mesh.AppendTriangle(b2, b3, t3); mesh.AppendTriangle(b2, t3, t2);
            mesh.AppendTriangle(b3, b0, t0); mesh.AppendTriangle(b3, t0, t3);
            // Top ring around spike base
            mesh.AppendTriangle(t0, t1, s1); mesh.AppendTriangle(t0, s1, s0);
            mesh.AppendTriangle(t1, t2, s2); mesh.AppendTriangle(t1, s2, s1);
            mesh.AppendTriangle(t2, t3, s3); mesh.AppendTriangle(t2, s3, s2);
            mesh.AppendTriangle(t3, t0, s0); mesh.AppendTriangle(t3, s0, s3);
            // Spike faces
            mesh.AppendTriangle(s0, s1, apex);
            mesh.AppendTriangle(s1, s2, apex);
            mesh.AppendTriangle(s2, s3, apex);
            mesh.AppendTriangle(s3, s0, apex);
            return mesh;
        }

        /// <summary>
        /// Builds a closed U-channel whose two arms are separated by a 0.02 gap with subdivided inner faces.
        /// Collapses without PreventSelfIntersections cross the narrow gap.
        /// </summary>
        public static DMesh3 CreateThinGapUChannel()
        {
            // Build 3-box U-channel directly in DMesh3: left spine [0,0.2]x[0,1], bottom arm [0.2,1]x[0,0.49], top arm [0.2,1]x[0.51,1]
            var mesh = new DMesh3();
            // Subdivide along x on both arms so Reducer has plenty of interior edges to collapse
            int nx = 4;
            // Use 2D grid of rectangles: y-bands [0, 0.49], [0.49, 0.51], [0.51, 1.0], x-bands [0, 0.2], [0.2 .. 1.0]
            double[] xs = new double[nx + 2];
            xs[0] = 0.0;
            for (int i = 0; i <= nx; ++i) xs[i + 1] = 0.2 + 0.8 * i / nx;
            double[] ys = { 0.0, 0.49, 0.51, 1.0 };

            bool IsSolidCell(int ix, int iy) => ix == 0 || iy != 1; // middle y-band [0.49,0.51] open for ix >= 1

            // Build voxel-column faces for the solid cells over z in [0, 1]
            int[,,] v = new int[xs.Length, ys.Length, 2];
            for (int iz = 0; iz < 2; ++iz)
                for (int iy = 0; iy < ys.Length; ++iy)
                    for (int ix = 0; ix < xs.Length; ++ix)
                        v[ix, iy, iz] = -1;

            int GetV(int ix, int iy, int iz)
            {
                if (v[ix, iy, iz] < 0)
                    v[ix, iy, iz] = mesh.AppendVertex(new Vector3d(xs[ix], ys[iy], iz));
                return v[ix, iy, iz];
            }

            for (int iy = 0; iy < ys.Length - 1; ++iy) {
                for (int ix = 0; ix < xs.Length - 1; ++ix) {
                    if (!IsSolidCell(ix, iy)) continue;
                    // Bottom (z=0, -z) & Top (z=1, +z)
                    mesh.AppendTriangle(GetV(ix, iy, 0), GetV(ix + 1, iy + 1, 0), GetV(ix + 1, iy, 0));
                    mesh.AppendTriangle(GetV(ix, iy, 0), GetV(ix, iy + 1, 0), GetV(ix + 1, iy + 1, 0));
                    mesh.AppendTriangle(GetV(ix, iy, 1), GetV(ix + 1, iy, 1), GetV(ix + 1, iy + 1, 1));
                    mesh.AppendTriangle(GetV(ix, iy, 1), GetV(ix + 1, iy + 1, 1), GetV(ix, iy + 1, 1));
                    // -x boundary
                    if (ix == 0 || !IsSolidCell(ix - 1, iy)) {
                        mesh.AppendTriangle(GetV(ix, iy, 0), GetV(ix, iy, 1), GetV(ix, iy + 1, 1));
                        mesh.AppendTriangle(GetV(ix, iy, 0), GetV(ix, iy + 1, 1), GetV(ix, iy + 1, 0));
                    }
                    // +x boundary
                    if (ix == xs.Length - 2 || !IsSolidCell(ix + 1, iy)) {
                        mesh.AppendTriangle(GetV(ix + 1, iy, 0), GetV(ix + 1, iy + 1, 1), GetV(ix + 1, iy, 1));
                        mesh.AppendTriangle(GetV(ix + 1, iy, 0), GetV(ix + 1, iy + 1, 0), GetV(ix + 1, iy + 1, 1));
                    }
                    // -y boundary
                    if (iy == 0 || !IsSolidCell(ix, iy - 1)) {
                        mesh.AppendTriangle(GetV(ix, iy, 0), GetV(ix + 1, iy, 1), GetV(ix, iy, 1));
                        mesh.AppendTriangle(GetV(ix, iy, 0), GetV(ix + 1, iy, 0), GetV(ix + 1, iy, 1));
                    }
                    // +y boundary
                    if (iy == ys.Length - 2 || !IsSolidCell(ix, iy + 1)) {
                        mesh.AppendTriangle(GetV(ix, iy + 1, 0), GetV(ix, iy + 1, 1), GetV(ix + 1, iy + 1, 1));
                        mesh.AppendTriangle(GetV(ix, iy + 1, 0), GetV(ix + 1, iy + 1, 1), GetV(ix + 1, iy + 1, 0));
                    }
                }
            }
            // Interlocking dip: bottom arm inner lip (y=0.49) raised to 0.508 at ends, dipped to 0.46 in middle;
            // top arm inner lip (y=0.51) dipped to 0.495 in middle. Collapsing the bottom arm's dip crosses the top arm.
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(vid);
                if (Math.Abs(p.y - 0.49) < 1e-9 && p.x > 0.25) {
                    p.y = (Math.Abs(p.x - 0.6) < 0.15) ? 0.46 : 0.508;
                    mesh.SetVertex(vid, p);
                } else if (Math.Abs(p.y - 0.51) < 1e-9 && Math.Abs(p.x - 0.6) < 0.15) {
                    p.y = 0.495;
                    mesh.SetVertex(vid, p);
                }
            }
            return mesh;
        }

        public static UtmAndBoundaryReport InspectClassicVsUtmAndBoundary()
        {
            // <snippet:utm-and-boundary>
            DMesh3 originSphere = CreateSphere(16, Vector3d.Zero);
            DMesh3 utmSphere = CreateSphere(16, UtmOffset);
            int inputTris = originSphere.TriangleCount;

            new Reducer(originSphere).ReduceToTriangleCount(500);
            new Reducer(utmSphere).ReduceToTriangleCount(500);

            var shiftedBack = new DMesh3(utmSphere);
            MeshTransforms.Translate(shiftedBack, -UtmOffset);
            var hd = new MeshHausdorffDistance(originSphere, shiftedBack) { Symmetric = true };
            hd.Compute();
            double utmHausdorff = hd.UpperBound;

            DMesh3 plateNoGuard = CreateBumpedOpenPlate(8);
            int plateInTris = plateNoGuard.TriangleCount;
            var rNoGuard = new Reducer(plateNoGuard) {
                PreserveBoundaryShape = false,
                PreventFoldOver = false,
                KeepShape = false
            };
            rNoGuard.ReduceToTriangleCount(32);

            DMesh3 plateDefault = CreateBumpedOpenPlate(8);
            var rDefault = new Reducer(plateDefault);
            rDefault.ReduceToTriangleCount(32);
            // </snippet:utm-and-boundary>

            double BoundaryDrift(DMesh3 m)
            {
                double maxDrift = 0.0;
                foreach (int eid in m.BoundaryEdgeIndices()) {
                    Index2i ev = m.GetEdgeV(eid);
                    for (int k = 0; k < 2; ++k) {
                        Vector3d p = m.GetVertex(k == 0 ? ev.a : ev.b);
                        double dx = Math.Min(Math.Abs(p.x), Math.Abs(1.0 - p.x));
                        double dy = Math.Min(Math.Abs(p.y), Math.Abs(1.0 - p.y));
                        double dEdge = Math.Min(dx, dy);
                        double d = Math.Sqrt(dEdge * dEdge + p.z * p.z);
                        if (d > maxDrift) maxDrift = d;
                    }
                }
                return maxDrift;
            }

            return new UtmAndBoundaryReport {
                InputSphereTriangles = inputTris,
                OriginReducedTriangles = originSphere.TriangleCount,
                UtmReducedTriangles = utmSphere.TriangleCount,
                UtmHausdorffUpper = utmHausdorff,
                UtmCheckValidity = utmSphere.CheckValidity(false, FailMode.ReturnOnly),
                UtmNotCleanReason = MeshRobustRepair.NotCleanReason(utmSphere, checkSelfIntersections: true),
                PlateInputTriangles = plateInTris,
                UnconstrainedReducedTriangles = plateNoGuard.TriangleCount,
                UnconstrainedMaxBoundaryDrift = BoundaryDrift(plateNoGuard),
                DefaultReducedTriangles = plateDefault.TriangleCount,
                DefaultMaxBoundaryDrift = BoundaryDrift(plateDefault)
            };
        }

        public static DeviationReport CompareOneSidedVsTwoSidedDeviation(double maxDeviation = 0.05)
        {
            // <snippet:deviation-bounds>
            DMesh3 input = CreateSpikedBox();
            double inMaxZ = input.CachedBounds.Max.z;

            DMesh3 oneSided = new DMesh3(input);
            new Reducer(oneSided) {
                MaxDeviation = maxDeviation,
                MaxDeviationTwoSided = false
            }.ReduceToTriangleCount(12);

            DMesh3 twoSided = new DMesh3(input);
            new Reducer(twoSided) {
                MaxDeviation = maxDeviation,
                MaxDeviationTwoSided = true
            }.ReduceToTriangleCount(12);
            // </snippet:deviation-bounds>

            double DirectedHausdorffUpper(DMesh3 from, DMesh3 to)
            {
                var hd = new MeshHausdorffDistance(from, to) { Symmetric = false };
                hd.Compute();
                return hd.UpperBound;
            }

            double oneResToIn = DirectedHausdorffUpper(oneSided, input);
            double oneInToRes = DirectedHausdorffUpper(input, oneSided);
            double twoResToIn = DirectedHausdorffUpper(twoSided, input);
            double twoInToRes = DirectedHausdorffUpper(input, twoSided);

            var env = new MeshEnvelope(input, maxDeviation);
            int CountInside(DMesh3 m)
            {
                int inside = 0;
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                foreach (int tid in m.TriangleIndices()) {
                    m.GetTriVertices(tid, ref a, ref b, ref c);
                    if (env.ContainsTriangle(a, b, c))
                        inside++;
                }
                return inside;
            }

            return new DeviationReport {
                InputTriangles = input.TriangleCount,
                InputMaxZ = inMaxZ,
                OneSidedTriangles = oneSided.TriangleCount,
                OneSidedMaxZ = oneSided.CachedBounds.Max.z,
                OneSidedResToInUpper = oneResToIn,
                OneSidedInToResUpper = oneInToRes,
                OneSidedEnvelopeInside = CountInside(oneSided),
                TwoSidedTriangles = twoSided.TriangleCount,
                TwoSidedMaxZ = twoSided.CachedBounds.Max.z,
                TwoSidedResToInUpper = twoResToIn,
                TwoSidedInToResUpper = twoInToRes,
                TwoSidedEnvelopeInside = CountInside(twoSided),
                EnvelopeStatus = env.Status
            };
        }

        public static SelfIntersectionReport CompareSelfIntersectionGuard()
        {
            // <snippet:self-intersection-guard>
            DMesh3 input = CreateThinGapUChannel();

            DMesh3 unsafeMesh = new DMesh3(input);
            new Reducer(unsafeMesh) {
                PreventSelfIntersections = false, CheckSelfIntersections = false, KeepShape = false,
                PreventFoldOver = false
            }.ReduceToTriangleCount(36);

            DMesh3 safeMesh = new DMesh3(input);
            new Reducer(safeMesh) {
                PreventSelfIntersections = true, KeepShape = false
            }.ReduceToTriangleCount(36);
            // </snippet:self-intersection-guard>

            return new SelfIntersectionReport {
                InputTriangles = input.TriangleCount,
                UnsafeTriangles = unsafeMesh.TriangleCount,
                UnsafeNotCleanReason = MeshRobustRepair.NotCleanReason(unsafeMesh, checkSelfIntersections: true),
                SafeTriangles = safeMesh.TriangleCount,
                SafeNotCleanReason = MeshRobustRepair.NotCleanReason(safeMesh, checkSelfIntersections: true)
            };
        }

        public static PartitionedReport CompareSerialVsPartitionedReducer(
            int edgeVertices = 44,
            double maxQuadricError = 1e-6,
            int warmupRuns = 0,
            int timedRuns = 1)
        {
            DMesh3 input = CreateSphere(edgeVertices, Vector3d.Zero);

            double[] serialSamples = new double[timedRuns];
            double[] partSerialSamples = new double[timedRuns];
            double[] partParSamples = new double[timedRuns];

            DMesh3 serialOut = null, partSerialOut = null, partParOut = null;
            bool usedPartition = false;
            var sw = new Stopwatch();

            for (int pass = 0; pass < warmupRuns + timedRuns; ++pass) {
                // <snippet:partitioned-reducer>
                serialOut = new DMesh3(input);
                sw.Restart();
                new Reducer(serialOut) { PreventSelfIntersections = true }.ReduceToMaxQuadricError(maxQuadricError);
                double sMs = sw.Elapsed.TotalMilliseconds;

                var pr1 = new PartitionedReducer {
                    MaxThreads = 1,
                    Configure = r => { r.PreventSelfIntersections = true; }
                };
                sw.Restart();
                partSerialOut = pr1.Reduce(input, maxQuadricError);
                double p1Ms = sw.Elapsed.TotalMilliseconds;

                var prN = new PartitionedReducer {
                    MaxThreads = 0,
                    Configure = r => { r.PreventSelfIntersections = true; }
                };
                sw.Restart();
                partParOut = prN.Reduce(input, maxQuadricError);
                double pNMs = sw.Elapsed.TotalMilliseconds;
                usedPartition = prN.UsedPartition;
                // </snippet:partitioned-reducer>

                if (pass >= warmupRuns) {
                    int k = pass - warmupRuns;
                    serialSamples[k] = sMs;
                    partSerialSamples[k] = p1Ms;
                    partParSamples[k] = pNMs;
                }
            }

            int mismatches = 0;
            if (partSerialOut.VertexCount != partParOut.VertexCount || partSerialOut.TriangleCount != partParOut.TriangleCount) {
                mismatches = -1;
            } else {
                foreach (int vid in partSerialOut.VertexIndices()) {
                    Vector3d a = partSerialOut.GetVertex(vid);
                    Vector3d b = partParOut.GetVertex(vid);
                    if (BitConverter.DoubleToInt64Bits(a.x) != BitConverter.DoubleToInt64Bits(b.x)
                        || BitConverter.DoubleToInt64Bits(a.y) != BitConverter.DoubleToInt64Bits(b.y)
                        || BitConverter.DoubleToInt64Bits(a.z) != BitConverter.DoubleToInt64Bits(b.z))
                        mismatches++;
                }
            }

            double Median(double[] xs)
            {
                double[] copy = (double[])xs.Clone();
                Array.Sort(copy);
                return copy[copy.Length / 2];
            }

            return new PartitionedReport {
                InputTriangles = input.TriangleCount,
                SerialTriangles = serialOut.TriangleCount,
                SerialMs = Median(serialSamples),
                PartitionedSerialTriangles = partSerialOut.TriangleCount,
                PartitionedSerialMs = Median(partSerialSamples),
                PartitionedParallelTriangles = partParOut.TriangleCount,
                PartitionedParallelMs = Median(partParSamples),
                UsedPartition = usedPartition,
                ParallelVsSerialBitMismatches = mismatches,
                PartitionedNotCleanReason = MeshRobustRepair.NotCleanReason(partParOut, checkSelfIntersections: true)
            };
        }
    }
}
