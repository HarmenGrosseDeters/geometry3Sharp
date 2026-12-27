// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// Step 3 profiling and A/B benchmark harness: FindTriangleWithin, FindNearestTriangleByClosestPoint,
// FindNearestVertex, and real user MeshHausdorffDistance (#3369).
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Runtime.CompilerServices;
using System.Threading.Tasks;
using g3;
using gs;

static partial class Program
{
    sealed class Step3ProfilingTree : DMeshAABBTree3
    {
        readonly double localBoxEps;

        public Step3ProfilingTree(DMesh3 m) : base(m, true)
        {
            localBoxEps = ComputeBoxPadding(
                mesh.TriangleCount == 0 ? Vector3d.Zero : box_centers[root_index],
                mesh.TriangleCount == 0 ? Vector3d.Zero : box_extents[root_index]);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        double BoxDistSqr(int iBox, Vector3d p)
        {
            Vector3d c = box_centers[iBox];
            Vector3d e = box_extents[iBox];
            AxisAlignedBox3d box = new AxisAlignedBox3d(ref c, e.x + localBoxEps, e.y + localBoxEps, e.z + localBoxEps);
            return box.DistanceSquared(p);
        }

        // ---- 1. FindTriangleWithin ----
        public struct WithinTrace
        {
            public int[] TriOffsets;
            public double[] TriDsqr;
            public TriCorners[] Corners;
            public long BoxChecks, TriTests, Hits;
        }

        public WithinTrace RecordWithin(Vector3d[] qs, double stopDist)
        {
            int Q = qs.Length;
            var offsets = new int[Q + 1];
            var dsqrs = new List<double>(Q * 16);
            var corners = new List<TriCorners>(Q * 16);
            long boxChecks = 0, triTests = 0, hits = 0;

            for (int q = 0; q < Q; ++q) {
                offsets[q] = dsqrs.Count;
                Vector3d p = qs[q];
                double refNear = double.MaxValue;
                bool refHit = FindTriangleWithin(p, stopDist, ref refNear, out int refTid);

                double near = double.MaxValue;
                int tid = DMesh3.InvalidID;
                bool gotHit = WalkRecordWithin(root_index, p, stopDist, ref near, ref tid, dsqrs, corners, ref boxChecks, ref triTests);
                if (gotHit != refHit || tid != refTid || BitConverter.DoubleToInt64Bits(near) != BitConverter.DoubleToInt64Bits(refNear))
                    throw new InvalidOperationException($"RecordWithin mismatch q={q}: ({gotHit},{tid},{near:R}) vs ({refHit},{refTid},{refNear:R})");
                if (gotHit) hits++;
            }
            offsets[Q] = dsqrs.Count;
            return new WithinTrace {
                TriOffsets = offsets, TriDsqr = dsqrs.ToArray(), Corners = corners.ToArray(),
                BoxChecks = boxChecks, TriTests = triTests, Hits = hits
            };
        }

        bool WalkRecordWithin(int iBox, Vector3d p, double stopDist, ref double nearestSqr, ref int tID,
            List<double> dsqrs, List<TriCorners> corners, ref long boxChecks, ref long triTests)
        {
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int num_tris = index_list[idx];
                Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
                for (int i = 1; i <= num_tris; ++i) {
                    int ti = index_list[idx + i];
                    mesh.GetTriVertices(ti, ref v0, ref v1, ref v2);
                    double dSqr = MeshQueries.TriDistanceSqr(ref v0, ref v1, ref v2, ref p);
                    dsqrs.Add(dSqr);
                    corners.Add(new TriCorners { V0 = v0, V1 = v1, V2 = v2, TriID = ti });
                    triTests++;
                    if (dSqr < nearestSqr) {
                        nearestSqr = dSqr;
                        tID = ti;
                        if (Math.Sqrt(Math.Max(0.0, dSqr)) <= stopDist)
                            return true;
                    }
                }
                return false;
            }
            int iChild1 = index_list[idx];
            if (iChild1 < 0) {
                iChild1 = (-iChild1) - 1;
                boxChecks++;
                return BoxDistSqr(iChild1, p) <= nearestSqr && WalkRecordWithin(iChild1, p, stopDist, ref nearestSqr, ref tID, dsqrs, corners, ref boxChecks, ref triTests);
            }
            iChild1 = iChild1 - 1;
            int iChild2 = index_list[idx + 1] - 1;
            boxChecks += 2;
            double d1 = BoxDistSqr(iChild1, p), d2 = BoxDistSqr(iChild2, p);
            int first = (d1 < d2) ? iChild1 : iChild2, second = (d1 < d2) ? iChild2 : iChild1;
            double df = (d1 < d2) ? d1 : d2, ds = (d1 < d2) ? d2 : d1;
            if (df < nearestSqr) {
                if (WalkRecordWithin(first, p, stopDist, ref nearestSqr, ref tID, dsqrs, corners, ref boxChecks, ref triTests))
                    return true;
                if (ds < nearestSqr)
                    return WalkRecordWithin(second, p, stopDist, ref nearestSqr, ref tID, dsqrs, corners, ref boxChecks, ref triTests);
            }
            return false;
        }

        public double WalkWithinBoxesAndRead(Vector3d[] qs, double stopDist, double[] recDsqr, out double sink)
        {
            int cursor = 0; double acc = 0;
            var sw = Stopwatch.StartNew();
            for (int q = 0; q < qs.Length; ++q) {
                double near = double.MaxValue; int tid = DMesh3.InvalidID;
                bool hit = WalkWithinBRRec(root_index, qs[q], stopDist, ref near, ref tid, recDsqr, ref cursor, ref acc);
                acc += tid + (hit ? 1 : 0);
            }
            sw.Stop();
            if (cursor != recDsqr.Length) throw new InvalidOperationException($"WithinBR cursor {cursor} != {recDsqr.Length}");
            sink = acc;
            return sw.Elapsed.TotalMilliseconds;
        }

        bool WalkWithinBRRec(int iBox, Vector3d p, double stopDist, ref double nearestSqr, ref int tID,
            double[] recDsqr, ref int cursor, ref double acc)
        {
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int num_tris = index_list[idx];
                Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
                for (int i = 1; i <= num_tris; ++i) {
                    int ti = index_list[idx + i];
                    mesh.GetTriVertices(ti, ref v0, ref v1, ref v2);
                    acc += v0.x + v1.y + v2.z;
                    double dSqr = recDsqr[cursor++];
                    if (dSqr < nearestSqr) {
                        nearestSqr = dSqr;
                        tID = ti;
                        if (Math.Sqrt(Math.Max(0.0, dSqr)) <= stopDist)
                            return true;
                    }
                }
                return false;
            }
            int iChild1 = index_list[idx];
            if (iChild1 < 0) {
                iChild1 = (-iChild1) - 1;
                return BoxDistSqr(iChild1, p) <= nearestSqr && WalkWithinBRRec(iChild1, p, stopDist, ref nearestSqr, ref tID, recDsqr, ref cursor, ref acc);
            }
            iChild1 = iChild1 - 1;
            int iChild2 = index_list[idx + 1] - 1;
            double d1 = BoxDistSqr(iChild1, p), d2 = BoxDistSqr(iChild2, p);
            int first = (d1 < d2) ? iChild1 : iChild2, second = (d1 < d2) ? iChild2 : iChild1;
            double df = (d1 < d2) ? d1 : d2, ds = (d1 < d2) ? d2 : d1;
            if (df < nearestSqr) {
                if (WalkWithinBRRec(first, p, stopDist, ref nearestSqr, ref tID, recDsqr, ref cursor, ref acc))
                    return true;
                if (ds < nearestSqr)
                    return WalkWithinBRRec(second, p, stopDist, ref nearestSqr, ref tID, recDsqr, ref cursor, ref acc);
            }
            return false;
        }

        // ---- 2. FindNearestTriangleByClosestPoint ----
        public struct ClosestTrace
        {
            public int[] TriOffsets;
            public double[] TriD;
            public TriCorners[] Corners;
            public long BoxChecks, TriTests;
        }

        public ClosestTrace RecordClosest(Vector3d[] qs)
        {
            int Q = qs.Length;
            var offsets = new int[Q + 1];
            var ds = new List<double>(Q * 32);
            var corners = new List<TriCorners>(Q * 32);
            long boxChecks = 0, triTests = 0;

            for (int q = 0; q < Q; ++q) {
                offsets[q] = ds.Count;
                Vector3d p = qs[q];
                int refTid = FindNearestTriangleByClosestPoint(p, out double refD);
                double near = double.MaxValue, nearSqr = double.MaxValue;
                int tid = DMesh3.InvalidID;
                WalkRecordClosest(root_index, ref p, ref near, ref nearSqr, ref tid, ds, corners, ref boxChecks, ref triTests);
                if (tid != refTid || BitConverter.DoubleToInt64Bits(near) != BitConverter.DoubleToInt64Bits(refD))
                    throw new InvalidOperationException($"RecordClosest mismatch q={q}: ({tid},{near:R}) vs ({refTid},{refD:R})");
            }
            offsets[Q] = ds.Count;
            return new ClosestTrace { TriOffsets = offsets, TriD = ds.ToArray(), Corners = corners.ToArray(), BoxChecks = boxChecks, TriTests = triTests };
        }

        void WalkRecordClosest(int iBox, ref Vector3d p, ref double nearest, ref double nearestSqr, ref int tID,
            List<double> ds, List<TriCorners> corners, ref long boxChecks, ref long triTests)
        {
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int num_tris = index_list[idx];
                Triangle3d tri = new Triangle3d();
                for (int i = 1; i <= num_tris; ++i) {
                    int ti = index_list[idx + i];
                    mesh.GetTriVertices(ti, ref tri.V0, ref tri.V1, ref tri.V2);
                    DistPoint3Triangle3.DistanceSqr(ref p, ref tri, out Vector3d closest, out _);
                    double d = p.Distance(closest);
                    ds.Add(d);
                    corners.Add(new TriCorners { V0 = tri.V0, V1 = tri.V1, V2 = tri.V2, TriID = ti });
                    triTests++;
                    if (d < nearest) {
                        nearest = d; nearestSqr = d * d; tID = ti;
                    } else if (tID == DMesh3.InvalidID)
                        tID = ti;
                }
            } else {
                int iChild1 = index_list[idx];
                if (iChild1 < 0) {
                    iChild1 = (-iChild1) - 1;
                    boxChecks++;
                    if (BoxDistSqr(iChild1, p) <= nearestSqr)
                        WalkRecordClosest(iChild1, ref p, ref nearest, ref nearestSqr, ref tID, ds, corners, ref boxChecks, ref triTests);
                } else {
                    iChild1 = iChild1 - 1;
                    int iChild2 = index_list[idx + 1] - 1;
                    boxChecks += 2;
                    double d1 = BoxDistSqr(iChild1, p), d2 = BoxDistSqr(iChild2, p);
                    int first = (d1 < d2) ? iChild1 : iChild2, second = (d1 < d2) ? iChild2 : iChild1;
                    double df = Math.Min(d1, d2), ds2 = (d1 < d2) ? d2 : d1;
                    if (df <= nearestSqr) {
                        WalkRecordClosest(first, ref p, ref nearest, ref nearestSqr, ref tID, ds, corners, ref boxChecks, ref triTests);
                        if (ds2 <= nearestSqr)
                            WalkRecordClosest(second, ref p, ref nearest, ref nearestSqr, ref tID, ds, corners, ref boxChecks, ref triTests);
                    }
                }
            }
        }

        public double WalkClosestBoxesAndRead(Vector3d[] qs, double[] recD, out double sink)
        {
            int cursor = 0; double acc = 0;
            var sw = Stopwatch.StartNew();
            for (int q = 0; q < qs.Length; ++q) {
                Vector3d p = qs[q];
                double near = double.MaxValue, nearSqr = double.MaxValue; int tid = DMesh3.InvalidID;
                WalkClosestBRRec(root_index, ref p, ref near, ref nearSqr, ref tid, recD, ref cursor, ref acc);
                acc += tid + near;
            }
            sw.Stop();
            if (cursor != recD.Length) throw new InvalidOperationException($"ClosestBR cursor {cursor} != {recD.Length}");
            sink = acc;
            return sw.Elapsed.TotalMilliseconds;
        }

        void WalkClosestBRRec(int iBox, ref Vector3d p, ref double nearest, ref double nearestSqr, ref int tID,
            double[] recD, ref int cursor, ref double acc)
        {
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int num_tris = index_list[idx];
                Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
                for (int i = 1; i <= num_tris; ++i) {
                    int ti = index_list[idx + i];
                    mesh.GetTriVertices(ti, ref v0, ref v1, ref v2);
                    acc += v0.x + v1.y + v2.z;
                    double d = recD[cursor++];
                    if (d < nearest) {
                        nearest = d; nearestSqr = d * d; tID = ti;
                    } else if (tID == DMesh3.InvalidID)
                        tID = ti;
                }
            } else {
                int iChild1 = index_list[idx];
                if (iChild1 < 0) {
                    iChild1 = (-iChild1) - 1;
                    if (BoxDistSqr(iChild1, p) <= nearestSqr)
                        WalkClosestBRRec(iChild1, ref p, ref nearest, ref nearestSqr, ref tID, recD, ref cursor, ref acc);
                } else {
                    iChild1 = iChild1 - 1;
                    int iChild2 = index_list[idx + 1] - 1;
                    double d1 = BoxDistSqr(iChild1, p), d2 = BoxDistSqr(iChild2, p);
                    int first = (d1 < d2) ? iChild1 : iChild2, second = (d1 < d2) ? iChild2 : iChild1;
                    double df = Math.Min(d1, d2), ds2 = (d1 < d2) ? d2 : d1;
                    if (df <= nearestSqr) {
                        WalkClosestBRRec(first, ref p, ref nearest, ref nearestSqr, ref tID, recD, ref cursor, ref acc);
                        if (ds2 <= nearestSqr)
                            WalkClosestBRRec(second, ref p, ref nearest, ref nearestSqr, ref tID, recD, ref cursor, ref acc);
                    }
                }
            }
        }

        public static double ReplayClosestDistOnly(Vector3d[] qs, int[] offsets, TriCorners[] corners, out double sink)
        {
            double acc = 0;
            var sw = Stopwatch.StartNew();
            Triangle3d tri = new Triangle3d();
            for (int q = 0; q < qs.Length; ++q) {
                Vector3d p = qs[q];
                double near = double.MaxValue;
                int tid = DMesh3.InvalidID;
                int start = offsets[q], end = offsets[q + 1];
                for (int k = start; k < end; ++k) {
                    ref TriCorners c = ref corners[k];
                    tri.V0 = c.V0; tri.V1 = c.V1; tri.V2 = c.V2;
                    DistPoint3Triangle3.DistanceSqr(ref p, ref tri, out Vector3d closest, out _);
                    double d = p.Distance(closest);
                    if (d < near) { near = d; tid = c.TriID; }
                    else if (tid == DMesh3.InvalidID) tid = c.TriID;
                }
                acc += near + tid;
            }
            sw.Stop();
            sink = acc;
            return sw.Elapsed.TotalMilliseconds;
        }

        // ---- 3. FindNearestVertex ----
        public struct VertexTrace
        {
            public int[] TriOffsets;
            public double[] CornerDsqr; // 3 per visited tri
            public TriCorners[] Corners;
            public long BoxChecks, TriTests;
        }

        public VertexTrace RecordVertex(Vector3d[] qs)
        {
            int Q = qs.Length;
            var offsets = new int[Q + 1];
            var dsqrs = new List<double>(Q * 48);
            var corners = new List<TriCorners>(Q * 16);
            long boxChecks = 0, triTests = 0;

            for (int q = 0; q < Q; ++q) {
                offsets[q] = corners.Count;
                Vector3d p = qs[q];
                int refVid = FindNearestVertex(p);
                double nearSqr = double.MaxValue;
                int vid = DMesh3.InvalidID;
                WalkRecordVertex(root_index, p, ref nearSqr, ref vid, dsqrs, corners, ref boxChecks, ref triTests);
                if (vid != refVid)
                    throw new InvalidOperationException($"RecordVertex mismatch q={q}: {vid} vs {refVid}");
            }
            offsets[Q] = corners.Count;
            return new VertexTrace { TriOffsets = offsets, CornerDsqr = dsqrs.ToArray(), Corners = corners.ToArray(), BoxChecks = boxChecks, TriTests = triTests };
        }

        void WalkRecordVertex(int iBox, Vector3d p, ref double fNearestSqr, ref int vid,
            List<double> dsqrs, List<TriCorners> corners, ref long boxChecks, ref long triTests)
        {
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int num_tris = index_list[idx];
                for (int i = 1; i <= num_tris; ++i) {
                    int ti = index_list[idx + i];
                    Vector3i tv = mesh.GetTriangle(ti);
                    Vector3d v0 = mesh.GetVertex(tv.x), v1 = mesh.GetVertex(tv.y), v2 = mesh.GetVertex(tv.z);
                    double d0 = v0.DistanceSquared(ref p);
                    double d1 = v1.DistanceSquared(ref p);
                    double d2 = v2.DistanceSquared(ref p);
                    dsqrs.Add(d0); dsqrs.Add(d1); dsqrs.Add(d2);
                    corners.Add(new TriCorners { V0 = v0, V1 = v1, V2 = v2, TriID = ti });
                    triTests++;
                    if (d0 < fNearestSqr) { fNearestSqr = d0; vid = tv.x; }
                    if (d1 < fNearestSqr) { fNearestSqr = d1; vid = tv.y; }
                    if (d2 < fNearestSqr) { fNearestSqr = d2; vid = tv.z; }
                }
            } else {
                int iChild1 = index_list[idx];
                if (iChild1 < 0) {
                    iChild1 = (-iChild1) - 1;
                    boxChecks++;
                    if (BoxDistSqr(iChild1, p) <= fNearestSqr)
                        WalkRecordVertex(iChild1, p, ref fNearestSqr, ref vid, dsqrs, corners, ref boxChecks, ref triTests);
                } else {
                    iChild1 = iChild1 - 1;
                    int iChild2 = index_list[idx + 1] - 1;
                    boxChecks += 2;
                    double d1 = BoxDistSqr(iChild1, p), d2 = BoxDistSqr(iChild2, p);
                    if (d1 < d2) {
                        if (d1 < fNearestSqr) {
                            WalkRecordVertex(iChild1, p, ref fNearestSqr, ref vid, dsqrs, corners, ref boxChecks, ref triTests);
                            if (d2 < fNearestSqr)
                                WalkRecordVertex(iChild2, p, ref fNearestSqr, ref vid, dsqrs, corners, ref boxChecks, ref triTests);
                        }
                    } else {
                        if (d2 < fNearestSqr) {
                            WalkRecordVertex(iChild2, p, ref fNearestSqr, ref vid, dsqrs, corners, ref boxChecks, ref triTests);
                            if (d1 < fNearestSqr)
                                WalkRecordVertex(iChild1, p, ref fNearestSqr, ref vid, dsqrs, corners, ref boxChecks, ref triTests);
                        }
                    }
                }
            }
        }

        public double WalkVertexBoxesAndRead(Vector3d[] qs, double[] recCornerDsqr, out double sink)
        {
            int cursor = 0; double acc = 0;
            var sw = Stopwatch.StartNew();
            for (int q = 0; q < qs.Length; ++q) {
                double nearSqr = double.MaxValue; int vid = DMesh3.InvalidID;
                WalkVertexBRRec(root_index, qs[q], ref nearSqr, ref vid, recCornerDsqr, ref cursor, ref acc);
                acc += vid;
            }
            sw.Stop();
            if (cursor != recCornerDsqr.Length) throw new InvalidOperationException($"VertexBR cursor {cursor} != {recCornerDsqr.Length}");
            sink = acc;
            return sw.Elapsed.TotalMilliseconds;
        }

        void WalkVertexBRRec(int iBox, Vector3d p, ref double fNearestSqr, ref int vid,
            double[] recDsqr, ref int cursor, ref double acc)
        {
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int num_tris = index_list[idx];
                for (int i = 1; i <= num_tris; ++i) {
                    int ti = index_list[idx + i];
                    Vector3i tv = mesh.GetTriangle(ti);
                    for (int j = 0; j < 3; ++j) {
                        Vector3d v = mesh.GetVertex(tv[j]);
                        acc += v.x;
                        double dsqr = recDsqr[cursor++];
                        if (dsqr < fNearestSqr) { fNearestSqr = dsqr; vid = tv[j]; }
                    }
                }
            } else {
                int iChild1 = index_list[idx];
                if (iChild1 < 0) {
                    iChild1 = (-iChild1) - 1;
                    if (BoxDistSqr(iChild1, p) <= fNearestSqr)
                        WalkVertexBRRec(iChild1, p, ref fNearestSqr, ref vid, recDsqr, ref cursor, ref acc);
                } else {
                    iChild1 = iChild1 - 1;
                    int iChild2 = index_list[idx + 1] - 1;
                    double d1 = BoxDistSqr(iChild1, p), d2 = BoxDistSqr(iChild2, p);
                    if (d1 < d2) {
                        if (d1 < fNearestSqr) {
                            WalkVertexBRRec(iChild1, p, ref fNearestSqr, ref vid, recDsqr, ref cursor, ref acc);
                            if (d2 < fNearestSqr)
                                WalkVertexBRRec(iChild2, p, ref fNearestSqr, ref vid, recDsqr, ref cursor, ref acc);
                        }
                    } else {
                        if (d2 < fNearestSqr) {
                            WalkVertexBRRec(iChild2, p, ref fNearestSqr, ref vid, recDsqr, ref cursor, ref acc);
                            if (d1 < fNearestSqr)
                                WalkVertexBRRec(iChild1, p, ref fNearestSqr, ref vid, recDsqr, ref cursor, ref acc);
                        }
                    }
                }
            }
        }

        public static double ReplayVertexDistOnly(Vector3d[] qs, int[] offsets, TriCorners[] corners, out double sink)
        {
            double acc = 0;
            var sw = Stopwatch.StartNew();
            for (int q = 0; q < qs.Length; ++q) {
                Vector3d p = qs[q];
                double nearSqr = double.MaxValue; int best = -1;
                int start = offsets[q], end = offsets[q + 1];
                for (int k = start; k < end; ++k) {
                    ref TriCorners c = ref corners[k];
                    double d0 = c.V0.DistanceSquared(ref p);
                    if (d0 < nearSqr) { nearSqr = d0; best = c.TriID * 3; }
                    double d1 = c.V1.DistanceSquared(ref p);
                    if (d1 < nearSqr) { nearSqr = d1; best = c.TriID * 3 + 1; }
                    double d2 = c.V2.DistanceSquared(ref p);
                    if (d2 < nearSqr) { nearSqr = d2; best = c.TriID * 3 + 2; }
                }
                acc += nearSqr + best;
            }
            sw.Stop();
            sink = acc;
            return sw.Elapsed.TotalMilliseconds;
        }
    }

    static int RunProfileStep3(string dataDir, int qCount, int rounds)
    {
        var models = LoadSelection(dataDir);
        Console.WriteLine($"# Step 3 Profile: boxes+read share for FindTriangleWithin, FindNearestTriangleByClosestPoint, FindNearestVertex ({models.Count} Thingi10K models, Q={qCount}, rounds={rounds}, 1T)");
        Console.WriteLine("| model | tris | dist | Within total us | Within boxes+read% | Within dist% | Closest total us | Closest boxes+read% | Closest dist% | Vertex total us | Vertex boxes+read% | Vertex dist% |");
        Console.WriteLine("|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|");
        Console.Out.Flush();

        var wBR = new List<double>(); var wD = new List<double>();
        var cBR = new List<double>(); var cD = new List<double>();
        var vBR = new List<double>(); var vD = new List<double>();
        double sink = 0;

        for (int mi = 0; mi < models.Count; ++mi) {
            var (id, path, _) = models[mi];
            DMesh3 mesh = StandardMeshReader.ReadMesh(path);
            var tree = new Step3ProfilingTree(mesh);
            double meanEdge = EstimateMeanEdge(mesh);
            double stopDist = 0.5 * meanEdge;
            var (qNear, qInside, qFar) = GenerateQueries(mesh, tree, qCount, 20261227 + mi * 17);

            foreach (var (label, qs) in new[] { ("near", qNear), ("inside", qInside), ("far", qFar) }) {
                var trW = tree.RecordWithin(qs, stopDist);
                var trC = tree.RecordClosest(qs);
                var trV = tree.RecordVertex(qs);

                // Warmup (>= 100 calls)
                for (int w = 0; w < 200; ++w) {
                    double n = double.MaxValue;
                    tree.FindTriangleWithin(qs[w % qs.Length], stopDist, ref n, out int t1);
                    int t2 = tree.FindNearestTriangleByClosestPoint(qs[w % qs.Length], out _);
                    int t3 = tree.FindNearestVertex(qs[w % qs.Length]);
                    sink += t1 + t2 + t3;
                }
                tree.WalkWithinBoxesAndRead(qs, stopDist, trW.TriDsqr, out _);
                ProfilingAABBTree.ReplayDistOnly(qs, trW.TriOffsets, trW.Corners, out _);
                tree.WalkClosestBoxesAndRead(qs, trC.TriD, out _);
                Step3ProfilingTree.ReplayClosestDistOnly(qs, trC.TriOffsets, trC.Corners, out _);
                tree.WalkVertexBoxesAndRead(qs, trV.CornerDsqr, out _);
                Step3ProfilingTree.ReplayVertexDistOnly(qs, trV.TriOffsets, trV.Corners, out _);

                double[] wt = new double[rounds], wbr = new double[rounds], wd = new double[rounds];
                double[] ct = new double[rounds], cbr = new double[rounds], cd = new double[rounds];
                double[] vt = new double[rounds], vbr = new double[rounds], vd = new double[rounds];

                for (int r = 0; r < rounds; ++r) {
                    var sw = Stopwatch.StartNew();
                    double s0 = 0;
                    for (int q = 0; q < qs.Length; ++q) {
                        double n = double.MaxValue;
                        bool hit = tree.FindTriangleWithin(qs[q], stopDist, ref n, out int tid);
                        s0 += tid + (hit ? 1 : 0);
                    }
                    sw.Stop(); sink += s0; wt[r] = sw.Elapsed.TotalMilliseconds;
                    wbr[r] = tree.WalkWithinBoxesAndRead(qs, stopDist, trW.TriDsqr, out double sw1); sink += sw1;
                    wd[r] = ProfilingAABBTree.ReplayDistOnly(qs, trW.TriOffsets, trW.Corners, out double sw2); sink += sw2;

                    sw.Restart(); s0 = 0;
                    for (int q = 0; q < qs.Length; ++q) {
                        int tid = tree.FindNearestTriangleByClosestPoint(qs[q], out double d);
                        s0 += tid + d;
                    }
                    sw.Stop(); sink += s0; ct[r] = sw.Elapsed.TotalMilliseconds;
                    cbr[r] = tree.WalkClosestBoxesAndRead(qs, trC.TriD, out double sc1); sink += sc1;
                    cd[r] = Step3ProfilingTree.ReplayClosestDistOnly(qs, trC.TriOffsets, trC.Corners, out double sc2); sink += sc2;

                    sw.Restart(); s0 = 0;
                    for (int q = 0; q < qs.Length; ++q)
                        s0 += tree.FindNearestVertex(qs[q]);
                    sw.Stop(); sink += s0; vt[r] = sw.Elapsed.TotalMilliseconds;
                    vbr[r] = tree.WalkVertexBoxesAndRead(qs, trV.CornerDsqr, out double sv1); sink += sv1;
                    vd[r] = Step3ProfilingTree.ReplayVertexDistOnly(qs, trV.TriOffsets, trV.Corners, out double sv2); sink += sv2;
                }

                double mwt = Median(wt), mwbr = 100.0 * Median(wbr) / mwt, mwd = 100.0 * Median(wd) / mwt;
                double mct = Median(ct), mcbr = 100.0 * Median(cbr) / mct, mcd = 100.0 * Median(cd) / mct;
                double mvt = Median(vt), mvbr = 100.0 * Median(vbr) / mvt, mvd = 100.0 * Median(vd) / mvt;

                wBR.Add(mwbr); wD.Add(mwd);
                cBR.Add(mcbr); cD.Add(mcd);
                vBR.Add(mvbr); vD.Add(mvd);

                Console.WriteLine(string.Format(Inv,
                    "| {0} | {1} | {2} | {3:F2} | {4:F1}% | {5:F1}% | {6:F2} | {7:F1}% | {8:F1}% | {9:F2} | {10:F1}% | {11:F1}% |",
                    id, mesh.TriangleCount, label,
                    mwt * 1000.0 / qs.Length, mwbr, mwd,
                    mct * 1000.0 / qs.Length, mcbr, mcd,
                    mvt * 1000.0 / qs.Length, mvbr, mvd));
                Console.Out.Flush();
            }
        }

        Console.WriteLine();
        Console.WriteLine(string.Format(Inv,
            "STEP 3 PROFILE MEDIANS (30 model*dist cases): FindTriangleWithin boxes+read={0:F1}% (dist={1:F1}%); FindNearestTriangleByClosestPoint boxes+read={2:F1}% (dist={3:F1}%); FindNearestVertex boxes+read={4:F1}% (dist={5:F1}%) (sink={6:G3})",
            Median(wBR.ToArray()), Median(wD.ToArray()),
            Median(cBR.ToArray()), Median(cD.ToArray()),
            Median(vBR.ToArray()), Median(vD.ToArray()), sink));
        return 0;
    }

    static double RunWithinBatch(DMeshAABBTree3 tree, Vector3d[] qs, double stopDist, int threads, out long hash)
    {
        var sw = Stopwatch.StartNew();
        long h = 0;
        if (threads <= 1) {
            for (int i = 0; i < qs.Length; ++i) {
                double n = double.MaxValue;
                bool hit = tree.FindTriangleWithin(qs[i], stopDist, ref n, out int tid);
                h ^= ((long)tid * 1000003L) ^ BitConverter.DoubleToInt64Bits(n) ^ (hit ? 0x55555555L : 0L);
            }
        } else {
            var partials = new long[threads];
            int len = qs.Length;
            Parallel.For(0, threads, new ParallelOptions { MaxDegreeOfParallelism = threads }, t => {
                int s = (int)((long)len * t / threads), e = (int)((long)len * (t + 1) / threads);
                long lh = 0;
                for (int i = s; i < e; ++i) {
                    double n = double.MaxValue;
                    bool hit = tree.FindTriangleWithin(qs[i], stopDist, ref n, out int tid);
                    lh ^= ((long)tid * 1000003L) ^ BitConverter.DoubleToInt64Bits(n) ^ (hit ? 0x55555555L : 0L);
                }
                partials[t] = lh;
            });
            for (int t = 0; t < threads; ++t) h ^= partials[t];
        }
        sw.Stop(); hash = h; return sw.Elapsed.TotalMilliseconds;
    }

    static double RunClosestBatch(DMeshAABBTree3 tree, Vector3d[] qs, int threads, out long hash)
    {
        var sw = Stopwatch.StartNew();
        long h = 0;
        if (threads <= 1) {
            for (int i = 0; i < qs.Length; ++i) {
                int tid = tree.FindNearestTriangleByClosestPoint(qs[i], out double d);
                h ^= ((long)tid * 1000003L) ^ BitConverter.DoubleToInt64Bits(d);
            }
        } else {
            var partials = new long[threads];
            int len = qs.Length;
            Parallel.For(0, threads, new ParallelOptions { MaxDegreeOfParallelism = threads }, t => {
                int s = (int)((long)len * t / threads), e = (int)((long)len * (t + 1) / threads);
                long lh = 0;
                for (int i = s; i < e; ++i) {
                    int tid = tree.FindNearestTriangleByClosestPoint(qs[i], out double d);
                    lh ^= ((long)tid * 1000003L) ^ BitConverter.DoubleToInt64Bits(d);
                }
                partials[t] = lh;
            });
            for (int t = 0; t < threads; ++t) h ^= partials[t];
        }
        sw.Stop(); hash = h; return sw.Elapsed.TotalMilliseconds;
    }

    static double RunVertexBatch(DMeshAABBTree3 tree, Vector3d[] qs, int threads, out long hash)
    {
        var sw = Stopwatch.StartNew();
        long h = 0;
        if (threads <= 1) {
            for (int i = 0; i < qs.Length; ++i) {
                int vid = tree.FindNearestVertex(qs[i]);
                h ^= ((long)vid * 1000003L) ^ i;
            }
        } else {
            var partials = new long[threads];
            int len = qs.Length;
            Parallel.For(0, threads, new ParallelOptions { MaxDegreeOfParallelism = threads }, t => {
                int s = (int)((long)len * t / threads), e = (int)((long)len * (t + 1) / threads);
                long lh = 0;
                for (int i = s; i < e; ++i) {
                    int vid = tree.FindNearestVertex(qs[i]);
                    lh ^= ((long)vid * 1000003L) ^ i;
                }
                partials[t] = lh;
            });
            for (int t = 0; t < threads; ++t) h ^= partials[t];
        }
        sw.Stop(); hash = h; return sw.Elapsed.TotalMilliseconds;
    }

    delegate double BatchFn(DMeshAABBTree3 tree, out long hash);

    static (double medA, double medB, double pct) InterleavedGeneric(DMeshAABBTree3 treeA, DMeshAABBTree3 treeB,
        Func<DMeshAABBTree3, (double ms, long hash)> run, int rounds, ref long sink)
    {
        // Warmup
        sink ^= run(treeA).hash ^ run(treeB).hash;
        double[] tA = new double[rounds], tB = new double[rounds];
        for (int r = 0; r < rounds; ++r) {
            long hA, hB;
            if ((r & 1) == 0) {
                (tA[r], hA) = run(treeA);
                (tB[r], hB) = run(treeB);
            } else {
                (tB[r], hB) = run(treeB);
                (tA[r], hA) = run(treeA);
            }
            if (hA != hB) throw new InvalidOperationException("Step 3 interleaved hash mismatch!");
            sink ^= hA;
        }
        double mA = Median(tA), mB = Median(tB);
        return (mA, mB, 100.0 * (mB - mA) / mA);
    }

    static int RunBenchStep3(string dataDir, int qCount, int rounds)
    {
        int halfCores = Math.Max(1, Environment.ProcessorCount / 2);
        var models = LoadSelection(dataDir);
        long sink = 0;
        long verified = 0;

        Console.WriteLine($"# Step 3 Benchmark: FindTriangleWithin, FindNearestTriangleByClosestPoint, FindNearestVertex ({models.Count} Thingi10K models, Q={qCount}, rounds={rounds}, 1T and {halfCores}T)");
        Console.WriteLine($"| model | tris | dist | Within 1T | Within ctrl | Within {halfCores}T | Closest 1T | Closest ctrl | Closest {halfCores}T | Vertex 1T | Vertex ctrl | Vertex {halfCores}T |");
        Console.WriteLine("|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|");
        Console.Out.Flush();

        var w1 = new List<double>(); var w1c = new List<double>(); var wN = new List<double>();
        var c1 = new List<double>(); var c1c = new List<double>(); var cN = new List<double>();
        var v1 = new List<double>(); var v1c = new List<double>(); var vN = new List<double>();
        var allCells = new List<(string key, double pct)>();

        for (int mi = 0; mi < models.Count; ++mi) {
            var (id, path, _) = models[mi];
            DMesh3 mesh = StandardMeshReader.ReadMesh(path);
            double meanEdge = EstimateMeanEdge(mesh);
            double stopDist = 0.5 * meanEdge;

            var treeOld1 = new DMeshAABBTree3(mesh, true) { UseFlatNearest = false };
            var treeOld2 = new DMeshAABBTree3(mesh, true) { UseFlatNearest = false };
            var treeNew = new DMeshAABBTree3(mesh, true) { UseFlatNearest = true };
            treeNew.EnsureFlatNearestBuilt();

            var (qNear, qInside, qFar) = GenerateQueries(mesh, treeOld1, qCount, 20261227 + mi * 17);

            // Bit-for-bit check across every single query and all 3 methods
            foreach (var qs in new[] { qNear, qInside, qFar }) {
                for (int q = 0; q < qs.Length; ++q) {
                    double n1 = double.MaxValue, n2 = double.MaxValue;
                    bool h1 = treeOld1.FindTriangleWithin(qs[q], stopDist, ref n1, out int wt1);
                    bool h2 = treeNew.FindTriangleWithin(qs[q], stopDist, ref n2, out int wt2);
                    if (h1 != h2 || wt1 != wt2 || BitConverter.DoubleToInt64Bits(n1) != BitConverter.DoubleToInt64Bits(n2))
                        throw new InvalidOperationException($"Within mismatch {id} q={q}");

                    int ct1 = treeOld1.FindNearestTriangleByClosestPoint(qs[q], out double cd1);
                    int ct2 = treeNew.FindNearestTriangleByClosestPoint(qs[q], out double cd2);
                    if (ct1 != ct2 || BitConverter.DoubleToInt64Bits(cd1) != BitConverter.DoubleToInt64Bits(cd2))
                        throw new InvalidOperationException($"Closest mismatch {id} q={q}");

                    int vt1 = treeOld1.FindNearestVertex(qs[q]);
                    int vt2 = treeNew.FindNearestVertex(qs[q]);
                    if (vt1 != vt2)
                        throw new InvalidOperationException($"Vertex mismatch {id} q={q}");
                    verified += 3;
                }
            }

            foreach (var (label, qs) in new[] { ("near", qNear), ("inside", qInside), ("far", qFar) }) {
                var rw1 = InterleavedGeneric(treeOld1, treeNew, t => (RunWithinBatch(t, qs, stopDist, 1, out long h), h), rounds, ref sink);
                var cw1 = InterleavedGeneric(treeOld1, treeOld2, t => (RunWithinBatch(t, qs, stopDist, 1, out long h), h), rounds, ref sink);
                var rwN = InterleavedGeneric(treeOld1, treeNew, t => (RunWithinBatch(t, qs, stopDist, halfCores, out long h), h), rounds, ref sink);

                var rc1 = InterleavedGeneric(treeOld1, treeNew, t => (RunClosestBatch(t, qs, 1, out long h), h), rounds, ref sink);
                var cc1 = InterleavedGeneric(treeOld1, treeOld2, t => (RunClosestBatch(t, qs, 1, out long h), h), rounds, ref sink);
                var rcN = InterleavedGeneric(treeOld1, treeNew, t => (RunClosestBatch(t, qs, halfCores, out long h), h), rounds, ref sink);

                var rv1 = InterleavedGeneric(treeOld1, treeNew, t => (RunVertexBatch(t, qs, 1, out long h), h), rounds, ref sink);
                var cv1 = InterleavedGeneric(treeOld1, treeOld2, t => (RunVertexBatch(t, qs, 1, out long h), h), rounds, ref sink);
                var rvN = InterleavedGeneric(treeOld1, treeNew, t => (RunVertexBatch(t, qs, halfCores, out long h), h), rounds, ref sink);

                w1.Add(rw1.pct); w1c.Add(cw1.pct); wN.Add(rwN.pct);
                c1.Add(rc1.pct); c1c.Add(cc1.pct); cN.Add(rcN.pct);
                v1.Add(rv1.pct); v1c.Add(cv1.pct); vN.Add(rvN.pct);

                allCells.Add(($"{id}/{label}/Within-1T", rw1.pct)); allCells.Add(($"{id}/{label}/Within-{halfCores}T", rwN.pct));
                allCells.Add(($"{id}/{label}/Closest-1T", rc1.pct)); allCells.Add(($"{id}/{label}/Closest-{halfCores}T", rcN.pct));
                allCells.Add(($"{id}/{label}/Vertex-1T", rv1.pct)); allCells.Add(($"{id}/{label}/Vertex-{halfCores}T", rvN.pct));

                Console.WriteLine(string.Format(Inv,
                    "| {0} | {1} | {2} | {3:+0.0;-0.0}% | {4:+0.0;-0.0}% | {5:+0.0;-0.0}% | {6:+0.0;-0.0}% | {7:+0.0;-0.0}% | {8:+0.0;-0.0}% | {9:+0.0;-0.0}% | {10:+0.0;-0.0}% | {11:+0.0;-0.0}% |",
                    id, mesh.TriangleCount, label,
                    rw1.pct, cw1.pct, rwN.pct,
                    rc1.pct, cc1.pct, rcN.pct,
                    rv1.pct, cv1.pct, rvN.pct));
                Console.Out.Flush();
            }
        }

        var worst = allCells.OrderByDescending(x => x.pct).First();
        var best = allCells.OrderBy(x => x.pct).First();
        Console.WriteLine();
        Console.WriteLine(string.Format(Inv,
            "STEP 3 BARE MEDIANS ({0:N0} bit-verified queries): Within 1T={1:+0.0;-0.0}% (ctrl {2:+0.0;-0.0}%) / {3}T={4:+0.0;-0.0}%; Closest 1T={5:+0.0;-0.0}% (ctrl {6:+0.0;-0.0}%) / {3}T={7:+0.0;-0.0}%; Vertex 1T={8:+0.0;-0.0}% (ctrl {9:+0.0;-0.0}%) / {3}T={10:+0.0;-0.0}%",
            verified, Median(w1.ToArray()), Median(w1c.ToArray()), halfCores, Median(wN.ToArray()),
            Median(c1.ToArray()), Median(c1c.ToArray()), Median(cN.ToArray()),
            Median(v1.ToArray()), Median(v1c.ToArray()), Median(vN.ToArray())));
        Console.WriteLine(string.Format(Inv,
            "EXTREMES (180 cells): best={0} ({1:+0.0;-0.0}%), worst={2} ({3:+0.0;-0.0}%) (sink={4})",
            best.key, best.pct, worst.key, worst.pct, sink));
        return 0;
    }

    static DMesh3 MakePerturbedCopy(DMesh3 mesh)
    {
        DMesh3 copy = new DMesh3(mesh, false, MeshComponents.None);
        AxisAlignedBox3d box = mesh.CachedBounds;
        double diag = box.DiagonalLength;
        double amp = 0.002 * diag;
        double freq = 6.0 / Math.Max(diag, 1e-12);
        Vector3d center = box.Center;
        foreach (int vid in copy.VertexIndices()) {
            Vector3d p = copy.GetVertex(vid);
            Vector3d u = (p - center) * freq;
            copy.SetVertex(vid, p + amp * new Vector3d(Math.Sin(u.y), Math.Cos(u.z), Math.Sin(u.x)));
        }
        return copy;
    }

    static (double ms, MeshHausdorffDistance hd) RunOneHausdorff(DMesh3 a, DMesh3 b, double relTol, bool flat)
    {
        bool prev = DMeshAABBTree3.UseFlatNearestDefault;
        DMeshAABBTree3.UseFlatNearestDefault = flat;
        try {
            var hd = new MeshHausdorffDistance(a, b) { Symmetric = true, RelativeTolerance = relTol };
            var sw = Stopwatch.StartNew();
            bool ok = hd.Compute();
            sw.Stop();
            if (!ok) throw new InvalidOperationException("MeshHausdorffDistance.Compute returned false");
            return (sw.Elapsed.TotalMilliseconds, hd);
        } finally {
            DMeshAABBTree3.UseFlatNearestDefault = prev;
        }
    }

    static int RunUsersHausdorff(string dataDir, int rounds, double relTol)
    {
        var models = LoadSelection(dataDir);
        Console.WriteLine($"# Step 3 Real User: MeshHausdorffDistance.Compute() whole run (Symmetric=true, RelativeTolerance={relTol:G3}, {models.Count} Thingi10K models, rounds={rounds})");
        Console.WriteLine("| model | tris | subdivs | conv | old ms | new ms | delta% | ctrl old-vs-old% | bit-equal |");
        Console.WriteLine("|---|---:|---:|---|---:|---:|---:|---:|---|");
        Console.Out.Flush();

        var deltas = new List<double>();
        var ctrls = new List<double>();

        for (int mi = 0; mi < models.Count; ++mi) {
            var (id, path, _) = models[mi];
            DMesh3 a = StandardMeshReader.ReadMesh(path);
            DMesh3 b = MakePerturbedCopy(a);

            // Warmup + bit-identity verification
            var wOld = RunOneHausdorff(a, b, relTol, false);
            var wNew = RunOneHausdorff(a, b, relTol, true);
            if (wOld.hd.Converged != wNew.hd.Converged
                || wOld.hd.Subdivisions != wNew.hd.Subdivisions
                || wOld.hd.WorstPointOnB != wNew.hd.WorstPointOnB
                || BitConverter.DoubleToInt64Bits(wOld.hd.LowerBound) != BitConverter.DoubleToInt64Bits(wNew.hd.LowerBound)
                || BitConverter.DoubleToInt64Bits(wOld.hd.UpperBound) != BitConverter.DoubleToInt64Bits(wNew.hd.UpperBound)
                || wOld.hd.WorstPoint != wNew.hd.WorstPoint
                || wOld.hd.WorstPointClosest != wNew.hd.WorstPointClosest) {
                throw new InvalidOperationException($"MeshHausdorffDistance bit mismatch on {id}!");
            }

            double[] tOld = new double[rounds], tNew = new double[rounds];
            for (int r = 0; r < rounds; ++r) {
                if ((r & 1) == 0) {
                    tOld[r] = RunOneHausdorff(a, b, relTol, false).ms;
                    tNew[r] = RunOneHausdorff(a, b, relTol, true).ms;
                } else {
                    tNew[r] = RunOneHausdorff(a, b, relTol, true).ms;
                    tOld[r] = RunOneHausdorff(a, b, relTol, false).ms;
                }
            }
            double[] cA = new double[rounds], cB = new double[rounds];
            for (int r = 0; r < rounds; ++r) {
                if ((r & 1) == 0) {
                    cA[r] = RunOneHausdorff(a, b, relTol, false).ms;
                    cB[r] = RunOneHausdorff(a, b, relTol, false).ms;
                } else {
                    cB[r] = RunOneHausdorff(a, b, relTol, false).ms;
                    cA[r] = RunOneHausdorff(a, b, relTol, false).ms;
                }
            }
            double mOld = Median(tOld), mNew = Median(tNew);
            double pct = 100.0 * (mNew - mOld) / mOld;
            double cpct = 100.0 * (Median(cB) - Median(cA)) / Median(cA);
            deltas.Add(pct); ctrls.Add(cpct);
            Console.WriteLine(string.Format(Inv,
                "| {0} | {1} | {2} | {3} | {4:F1} | {5:F1} | {6:+0.0;-0.0}% | {7:+0.0;-0.0}% | ok |",
                id, a.TriangleCount, wOld.hd.Subdivisions, wOld.hd.Converged ? "yes" : "no", mOld, mNew, pct, cpct));
            Console.Out.Flush();
        }
        Console.WriteLine(string.Format(Inv,
            "MeshHausdorffDistance MEDIAN: delta={0:+0.0;-0.0}% (min={1:+0.0;-0.0}%, max={2:+0.0;-0.0}%), control OLD-vs-OLD median={3:+0.0;-0.0}%",
            Median(deltas.ToArray()), deltas.Min(), deltas.Max(), Median(ctrls.ToArray())));
        return 0;
    }
}
