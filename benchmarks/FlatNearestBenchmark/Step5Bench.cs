// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// Step 5 profiling and A/B benchmark harness: FindAllIntersections, TestIntersection,
// FindNearestTriangles between two trees, and real user MeshMeshCut (#3369).
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Runtime.CompilerServices;
using g3;

static partial class Program
{
    sealed class Step5ProfilingTree : DMeshAABBTree3
    {
        readonly double localBoxEps;

        public Step5ProfilingTree(DMesh3 m) : base(m, true)
        {
            localBoxEps = ComputeBoxPadding(
                mesh.TriangleCount == 0 ? Vector3d.Zero : box_centers[root_index],
                mesh.TriangleCount == 0 ? Vector3d.Zero : box_extents[root_index]);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        AxisAlignedBox3d GetBoxD(int iBox)
        {
            Vector3d c = box_centers[iBox];
            Vector3d e = box_extents[iBox];
            return new AxisAlignedBox3d(ref c, e.x + localBoxEps, e.y + localBoxEps, e.z + localBoxEps);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        AxisAlignedBox3d GetBoxD(int iBox, Func<Vector3d, Vector3d> xform)
        {
            AxisAlignedBox3d box = GetBoxD(iBox);
            return xform != null ? BoundsUtil.Bounds(ref box, xform) : box;
        }

        public struct TriPair
        {
            public Triangle3d A, B;
            public int Ti, Tj;
        }

        // ---- 1. FindAllIntersections ----
        public struct AllIsectTrace
        {
            public byte[] Outcomes; // 0=miss, 1=hit
            public TriPair[] Pairs;
            public long BoxChecks, PairTests, Hits;
        }

        public AllIsectTrace RecordAllIsect(Step5ProfilingTree other, Func<Vector3d, Vector3d> xform)
        {
            var refRes = FindAllIntersections(other, xform);
            var outcomes = new List<byte>(4096);
            var pairs = new List<TriPair>(4096);
            long boxChecks = 0, pairTests = 0, hits = 0;
            var intr = new IntrTriangle3Triangle3(new Triangle3d(), new Triangle3d());
            int pts = 0, segs = 0;
            WalkRecordAllIsect(root_index, other, xform, other.root_index, 0, intr,
                outcomes, pairs, ref boxChecks, ref pairTests, ref hits, ref pts, ref segs);
            if (pts != refRes.Points.Count || segs != refRes.Segments.Count)
                throw new InvalidOperationException($"RecordAllIsect mismatch: ({pts},{segs}) vs ({refRes.Points.Count},{refRes.Segments.Count})");
            return new AllIsectTrace {
                Outcomes = outcomes.ToArray(), Pairs = pairs.ToArray(),
                BoxChecks = boxChecks, PairTests = pairTests, Hits = hits
            };
        }

        void WalkRecordAllIsect(int iBox, Step5ProfilingTree other, Func<Vector3d, Vector3d> xform, int oBox, int depth,
            IntrTriangle3Triangle3 intr, List<byte> outcomes, List<TriPair> pairs,
            ref long boxChecks, ref long pairTests, ref long hits, ref int pts, ref int segs)
        {
            int idx = box_to_index[iBox];
            int odx = other.box_to_index[oBox];
            if (idx < triangles_end && odx < other.triangles_end) {
                Triangle3d tri = new Triangle3d(), otri = new Triangle3d();
                int num_tris = index_list[idx], onum_tris = other.index_list[odx];
                for (int j = 1; j <= onum_tris; ++j) {
                    int tj = other.index_list[odx + j];
                    other.mesh.GetTriVertices(tj, ref otri.V0, ref otri.V1, ref otri.V2);
                    if (xform != null) { otri.V0 = xform(otri.V0); otri.V1 = xform(otri.V1); otri.V2 = xform(otri.V2); }
                    intr.Triangle0 = otri;
                    for (int i = 1; i <= num_tris; ++i) {
                        int ti = index_list[idx + i];
                        mesh.GetTriVertices(ti, ref tri.V0, ref tri.V1, ref tri.V2);
                        intr.Triangle1 = tri;
                        pairTests++;
                        pairs.Add(new TriPair { A = otri, B = tri, Ti = ti, Tj = tj });
                        if (intr.Test()) {
                            outcomes.Add(1);
                            hits++;
                            if (intr.Find() && intr.Quantity > 0) {
                                if (intr.Quantity == 1) pts++; else if (intr.Quantity == 2) segs++;
                            }
                        } else {
                            outcomes.Add(0);
                        }
                    }
                }
                return;
            }
            bool bDescendOther = (idx < triangles_end || depth % 2 == 0);
            if (bDescendOther && odx < other.triangles_end) bDescendOther = false;
            if (bDescendOther) {
                AxisAlignedBox3d bounds = GetBoxD(iBox);
                int oChild1 = other.index_list[odx];
                if (oChild1 < 0) {
                    oChild1 = (-oChild1) - 1;
                    boxChecks++;
                    if (other.GetBoxD(oChild1, xform).Intersects(bounds))
                        WalkRecordAllIsect(iBox, other, xform, oChild1, depth + 1, intr, outcomes, pairs, ref boxChecks, ref pairTests, ref hits, ref pts, ref segs);
                } else {
                    oChild1 = oChild1 - 1;
                    boxChecks += 2;
                    if (other.GetBoxD(oChild1, xform).Intersects(bounds))
                        WalkRecordAllIsect(iBox, other, xform, oChild1, depth + 1, intr, outcomes, pairs, ref boxChecks, ref pairTests, ref hits, ref pts, ref segs);
                    int oChild2 = other.index_list[odx + 1] - 1;
                    if (other.GetBoxD(oChild2, xform).Intersects(bounds))
                        WalkRecordAllIsect(iBox, other, xform, oChild2, depth + 1, intr, outcomes, pairs, ref boxChecks, ref pairTests, ref hits, ref pts, ref segs);
                }
            } else {
                AxisAlignedBox3d oBounds = other.GetBoxD(oBox, xform);
                int iChild1 = index_list[idx];
                if (iChild1 < 0) {
                    iChild1 = (-iChild1) - 1;
                    boxChecks++;
                    if (GetBoxD(iChild1).Intersects(oBounds))
                        WalkRecordAllIsect(iChild1, other, xform, oBox, depth + 1, intr, outcomes, pairs, ref boxChecks, ref pairTests, ref hits, ref pts, ref segs);
                } else {
                    iChild1 = iChild1 - 1;
                    boxChecks += 2;
                    if (GetBoxD(iChild1).Intersects(oBounds))
                        WalkRecordAllIsect(iChild1, other, xform, oBox, depth + 1, intr, outcomes, pairs, ref boxChecks, ref pairTests, ref hits, ref pts, ref segs);
                    int iChild2 = index_list[idx + 1] - 1;
                    if (GetBoxD(iChild2).Intersects(oBounds))
                        WalkRecordAllIsect(iChild2, other, xform, oBox, depth + 1, intr, outcomes, pairs, ref boxChecks, ref pairTests, ref hits, ref pts, ref segs);
                }
            }
        }

        public double WalkAllIsectBoxesAndRead(Step5ProfilingTree other, Func<Vector3d, Vector3d> xform, byte[] outcomes, out double sink)
        {
            int cursor = 0; double acc = 0;
            var sw = Stopwatch.StartNew();
            WalkAllIsectBRRec(root_index, other, xform, other.root_index, 0, outcomes, ref cursor, ref acc);
            sw.Stop();
            if (cursor != outcomes.Length) throw new InvalidOperationException($"AllIsectBR cursor {cursor} != {outcomes.Length}");
            sink = acc; return sw.Elapsed.TotalMilliseconds;
        }

        void WalkAllIsectBRRec(int iBox, Step5ProfilingTree other, Func<Vector3d, Vector3d> xform, int oBox, int depth,
            byte[] outcomes, ref int cursor, ref double acc)
        {
            int idx = box_to_index[iBox];
            int odx = other.box_to_index[oBox];
            if (idx < triangles_end && odx < other.triangles_end) {
                Triangle3d tri = new Triangle3d(), otri = new Triangle3d();
                int num_tris = index_list[idx], onum_tris = other.index_list[odx];
                for (int j = 1; j <= onum_tris; ++j) {
                    int tj = other.index_list[odx + j];
                    other.mesh.GetTriVertices(tj, ref otri.V0, ref otri.V1, ref otri.V2);
                    if (xform != null) { otri.V0 = xform(otri.V0); otri.V1 = xform(otri.V1); otri.V2 = xform(otri.V2); }
                    for (int i = 1; i <= num_tris; ++i) {
                        int ti = index_list[idx + i];
                        mesh.GetTriVertices(ti, ref tri.V0, ref tri.V1, ref tri.V2);
                        acc += otri.V0.x + tri.V0.x + outcomes[cursor++];
                    }
                }
                return;
            }
            bool bDescendOther = (idx < triangles_end || depth % 2 == 0);
            if (bDescendOther && odx < other.triangles_end) bDescendOther = false;
            if (bDescendOther) {
                AxisAlignedBox3d bounds = GetBoxD(iBox);
                int oChild1 = other.index_list[odx];
                if (oChild1 < 0) {
                    oChild1 = (-oChild1) - 1;
                    if (other.GetBoxD(oChild1, xform).Intersects(bounds))
                        WalkAllIsectBRRec(iBox, other, xform, oChild1, depth + 1, outcomes, ref cursor, ref acc);
                } else {
                    oChild1 = oChild1 - 1;
                    if (other.GetBoxD(oChild1, xform).Intersects(bounds))
                        WalkAllIsectBRRec(iBox, other, xform, oChild1, depth + 1, outcomes, ref cursor, ref acc);
                    int oChild2 = other.index_list[odx + 1] - 1;
                    if (other.GetBoxD(oChild2, xform).Intersects(bounds))
                        WalkAllIsectBRRec(iBox, other, xform, oChild2, depth + 1, outcomes, ref cursor, ref acc);
                }
            } else {
                AxisAlignedBox3d oBounds = other.GetBoxD(oBox, xform);
                int iChild1 = index_list[idx];
                if (iChild1 < 0) {
                    iChild1 = (-iChild1) - 1;
                    if (GetBoxD(iChild1).Intersects(oBounds))
                        WalkAllIsectBRRec(iChild1, other, xform, oBox, depth + 1, outcomes, ref cursor, ref acc);
                } else {
                    iChild1 = iChild1 - 1;
                    if (GetBoxD(iChild1).Intersects(oBounds))
                        WalkAllIsectBRRec(iChild1, other, xform, oBox, depth + 1, outcomes, ref cursor, ref acc);
                    int iChild2 = index_list[idx + 1] - 1;
                    if (GetBoxD(iChild2).Intersects(oBounds))
                        WalkAllIsectBRRec(iChild2, other, xform, oBox, depth + 1, outcomes, ref cursor, ref acc);
                }
            }
        }

        public static double ReplayAllIsectKernelOnly(TriPair[] pairs, out double sink)
        {
            var intr = new IntrTriangle3Triangle3(new Triangle3d(), new Triangle3d());
            double acc = 0;
            var sw = Stopwatch.StartNew();
            for (int k = 0; k < pairs.Length; ++k) {
                intr.Triangle0 = pairs[k].A;
                intr.Triangle1 = pairs[k].B;
                if (intr.Test() && intr.Find() && intr.Quantity > 0)
                    acc += intr.Points[0].x;
            }
            sw.Stop(); sink = acc; return sw.Elapsed.TotalMilliseconds;
        }

        // ---- 2. TestIntersection (near-miss) ----
        public AllIsectTrace RecordTestIsect(Step5ProfilingTree other, Func<Vector3d, Vector3d> xform)
        {
            bool refHit = TestIntersection(other, xform);
            var outcomes = new List<byte>(2048);
            var pairs = new List<TriPair>(2048);
            long boxChecks = 0, pairTests = 0, hits = 0;
            bool gotHit = WalkRecordTestIsect(root_index, other, xform, other.root_index, 0, outcomes, pairs, ref boxChecks, ref pairTests, ref hits);
            if (gotHit != refHit) throw new InvalidOperationException($"RecordTestIsect mismatch: {gotHit} vs {refHit}");
            return new AllIsectTrace { Outcomes = outcomes.ToArray(), Pairs = pairs.ToArray(), BoxChecks = boxChecks, PairTests = pairTests, Hits = hits };
        }

        bool WalkRecordTestIsect(int iBox, Step5ProfilingTree other, Func<Vector3d, Vector3d> xform, int oBox, int depth,
            List<byte> outcomes, List<TriPair> pairs, ref long boxChecks, ref long pairTests, ref long hits)
        {
            int idx = box_to_index[iBox];
            int odx = other.box_to_index[oBox];
            if (idx < triangles_end && odx < other.triangles_end) {
                Triangle3d tri = new Triangle3d(), otri = new Triangle3d();
                int num_tris = index_list[idx], onum_tris = other.index_list[odx];
                for (int j = 1; j <= onum_tris; ++j) {
                    int tj = other.index_list[odx + j];
                    other.mesh.GetTriVertices(tj, ref otri.V0, ref otri.V1, ref otri.V2);
                    if (xform != null) { otri.V0 = xform(otri.V0); otri.V1 = xform(otri.V1); otri.V2 = xform(otri.V2); }
                    for (int i = 1; i <= num_tris; ++i) {
                        int ti = index_list[idx + i];
                        mesh.GetTriVertices(ti, ref tri.V0, ref tri.V1, ref tri.V2);
                        pairTests++;
                        pairs.Add(new TriPair { A = otri, B = tri, Ti = ti, Tj = tj });
                        if (IntrTriangle3Triangle3.Intersects(ref otri, ref tri)) {
                            outcomes.Add(1); hits++; return true;
                        }
                        outcomes.Add(0);
                    }
                }
                return false;
            }
            bool bDescendOther = (idx < triangles_end || depth % 2 == 0);
            if (bDescendOther && odx < other.triangles_end) bDescendOther = false;
            if (bDescendOther) {
                AxisAlignedBox3d bounds = GetBoxD(iBox);
                int oChild1 = other.index_list[odx];
                if (oChild1 < 0) {
                    oChild1 = (-oChild1) - 1;
                    boxChecks++;
                    if (other.GetBoxD(oChild1, xform).Intersects(bounds))
                        return WalkRecordTestIsect(iBox, other, xform, oChild1, depth + 1, outcomes, pairs, ref boxChecks, ref pairTests, ref hits);
                } else {
                    oChild1 = oChild1 - 1;
                    int oChild2 = other.index_list[odx + 1] - 1;
                    bool res = false;
                    boxChecks++;
                    if (other.GetBoxD(oChild1, xform).Intersects(bounds))
                        res = WalkRecordTestIsect(iBox, other, xform, oChild1, depth + 1, outcomes, pairs, ref boxChecks, ref pairTests, ref hits);
                    if (!res) {
                        boxChecks++;
                        if (other.GetBoxD(oChild2, xform).Intersects(bounds))
                            res = WalkRecordTestIsect(iBox, other, xform, oChild2, depth + 1, outcomes, pairs, ref boxChecks, ref pairTests, ref hits);
                    }
                    return res;
                }
            } else {
                AxisAlignedBox3d oBounds = other.GetBoxD(oBox, xform);
                int iChild1 = index_list[idx];
                if (iChild1 < 0) {
                    iChild1 = (-iChild1) - 1;
                    boxChecks++;
                    if (GetBoxD(iChild1).Intersects(oBounds))
                        return WalkRecordTestIsect(iChild1, other, xform, oBox, depth + 1, outcomes, pairs, ref boxChecks, ref pairTests, ref hits);
                } else {
                    iChild1 = iChild1 - 1;
                    int iChild2 = index_list[idx + 1] - 1;
                    bool res = false;
                    boxChecks++;
                    if (GetBoxD(iChild1).Intersects(oBounds))
                        res = WalkRecordTestIsect(iChild1, other, xform, oBox, depth + 1, outcomes, pairs, ref boxChecks, ref pairTests, ref hits);
                    if (!res) {
                        boxChecks++;
                        if (GetBoxD(iChild2).Intersects(oBounds))
                            res = WalkRecordTestIsect(iChild2, other, xform, oBox, depth + 1, outcomes, pairs, ref boxChecks, ref pairTests, ref hits);
                    }
                    return res;
                }
            }
            return false;
        }

        public double WalkTestIsectBoxesAndRead(Step5ProfilingTree other, Func<Vector3d, Vector3d> xform, byte[] outcomes, out double sink)
        {
            int cursor = 0; double acc = 0;
            var sw = Stopwatch.StartNew();
            WalkTestIsectBRRec(root_index, other, xform, other.root_index, 0, outcomes, ref cursor, ref acc);
            sw.Stop();
            if (cursor != outcomes.Length) throw new InvalidOperationException($"TestIsectBR cursor {cursor} != {outcomes.Length}");
            sink = acc; return sw.Elapsed.TotalMilliseconds;
        }

        bool WalkTestIsectBRRec(int iBox, Step5ProfilingTree other, Func<Vector3d, Vector3d> xform, int oBox, int depth,
            byte[] outcomes, ref int cursor, ref double acc)
        {
            int idx = box_to_index[iBox];
            int odx = other.box_to_index[oBox];
            if (idx < triangles_end && odx < other.triangles_end) {
                Triangle3d tri = new Triangle3d(), otri = new Triangle3d();
                int num_tris = index_list[idx], onum_tris = other.index_list[odx];
                for (int j = 1; j <= onum_tris; ++j) {
                    int tj = other.index_list[odx + j];
                    other.mesh.GetTriVertices(tj, ref otri.V0, ref otri.V1, ref otri.V2);
                    if (xform != null) { otri.V0 = xform(otri.V0); otri.V1 = xform(otri.V1); otri.V2 = xform(otri.V2); }
                    for (int i = 1; i <= num_tris; ++i) {
                        int ti = index_list[idx + i];
                        mesh.GetTriVertices(ti, ref tri.V0, ref tri.V1, ref tri.V2);
                        acc += otri.V0.x + tri.V0.x;
                        if (outcomes[cursor++] != 0) return true;
                    }
                }
                return false;
            }
            bool bDescendOther = (idx < triangles_end || depth % 2 == 0);
            if (bDescendOther && odx < other.triangles_end) bDescendOther = false;
            if (bDescendOther) {
                AxisAlignedBox3d bounds = GetBoxD(iBox);
                int oChild1 = other.index_list[odx];
                if (oChild1 < 0) {
                    oChild1 = (-oChild1) - 1;
                    if (other.GetBoxD(oChild1, xform).Intersects(bounds))
                        return WalkTestIsectBRRec(iBox, other, xform, oChild1, depth + 1, outcomes, ref cursor, ref acc);
                } else {
                    oChild1 = oChild1 - 1;
                    int oChild2 = other.index_list[odx + 1] - 1;
                    bool res = false;
                    if (other.GetBoxD(oChild1, xform).Intersects(bounds))
                        res = WalkTestIsectBRRec(iBox, other, xform, oChild1, depth + 1, outcomes, ref cursor, ref acc);
                    if (!res && other.GetBoxD(oChild2, xform).Intersects(bounds))
                        res = WalkTestIsectBRRec(iBox, other, xform, oChild2, depth + 1, outcomes, ref cursor, ref acc);
                    return res;
                }
            } else {
                AxisAlignedBox3d oBounds = other.GetBoxD(oBox, xform);
                int iChild1 = index_list[idx];
                if (iChild1 < 0) {
                    iChild1 = (-iChild1) - 1;
                    if (GetBoxD(iChild1).Intersects(oBounds))
                        return WalkTestIsectBRRec(iChild1, other, xform, oBox, depth + 1, outcomes, ref cursor, ref acc);
                } else {
                    iChild1 = iChild1 - 1;
                    int iChild2 = index_list[idx + 1] - 1;
                    bool res = false;
                    if (GetBoxD(iChild1).Intersects(oBounds))
                        res = WalkTestIsectBRRec(iChild1, other, xform, oBox, depth + 1, outcomes, ref cursor, ref acc);
                    if (!res && GetBoxD(iChild2).Intersects(oBounds))
                        res = WalkTestIsectBRRec(iChild2, other, xform, oBox, depth + 1, outcomes, ref cursor, ref acc);
                    return res;
                }
            }
            return false;
        }

        public static double ReplayTestIsectKernelOnly(TriPair[] pairs, out double sink)
        {
            double acc = 0;
            var sw = Stopwatch.StartNew();
            for (int k = 0; k < pairs.Length; ++k) {
                if (IntrTriangle3Triangle3.Intersects(ref pairs[k].A, ref pairs[k].B)) acc += 1;
            }
            sw.Stop(); sink = acc; return sw.Elapsed.TotalMilliseconds;
        }

        // ---- 3. FindNearestTriangles ----
        public struct NearPairTrace
        {
            public double[] DistSqr;
            public TriPair[] Pairs;
            public long BoxChecks, PairTests;
        }

        public NearPairTrace RecordNearestPairs(Step5ProfilingTree other, Func<Vector3d, Vector3d> xform)
        {
            Index2i refPair = FindNearestTriangles(other, xform, out double refDist);
            var dsqrs = new List<double>(4096);
            var pairs = new List<TriPair>(4096);
            long boxChecks = 0, pairTests = 0;
            double nearSqr = double.MaxValue;
            Index2i gotPair = Index2i.Max;
            WalkRecordNearestPairs(root_index, other, xform, other.root_index, 0, ref nearSqr, ref gotPair, dsqrs, pairs, ref boxChecks, ref pairTests);
            double gotDist = nearSqr < double.MaxValue ? Math.Sqrt(nearSqr) : double.MaxValue;
            if (gotPair != refPair || BitConverter.DoubleToInt64Bits(gotDist) != BitConverter.DoubleToInt64Bits(refDist))
                throw new InvalidOperationException($"RecordNearestPairs mismatch: ({gotPair},{gotDist:R}) vs ({refPair},{refDist:R})");
            return new NearPairTrace { DistSqr = dsqrs.ToArray(), Pairs = pairs.ToArray(), BoxChecks = boxChecks, PairTests = pairTests };
        }

        void WalkRecordNearestPairs(int iBox, Step5ProfilingTree other, Func<Vector3d, Vector3d> xform, int oBox, int depth,
            ref double nearSqr, ref Index2i nearPair, List<double> dsqrs, List<TriPair> pairs, ref long boxChecks, ref long pairTests)
        {
            int idx = box_to_index[iBox];
            int odx = other.box_to_index[oBox];
            if (idx < triangles_end && odx < other.triangles_end) {
                Triangle3d tri = new Triangle3d(), otri = new Triangle3d();
                int num_tris = index_list[idx], onum_tris = other.index_list[odx];
                var dist = new DistTriangle3Triangle3(new Triangle3d(), new Triangle3d());
                for (int j = 1; j <= onum_tris; ++j) {
                    int tj = other.index_list[odx + j];
                    other.mesh.GetTriVertices(tj, ref otri.V0, ref otri.V1, ref otri.V2);
                    if (xform != null) { otri.V0 = xform(otri.V0); otri.V1 = xform(otri.V1); otri.V2 = xform(otri.V2); }
                    dist.Triangle0 = otri;
                    for (int i = 1; i <= num_tris; ++i) {
                        int ti = index_list[idx + i];
                        mesh.GetTriVertices(ti, ref tri.V0, ref tri.V1, ref tri.V2);
                        dist.Triangle1 = tri;
                        double d2 = dist.GetSquared();
                        dsqrs.Add(d2);
                        pairs.Add(new TriPair { A = otri, B = tri, Ti = ti, Tj = tj });
                        pairTests++;
                        if (d2 < nearSqr) { nearSqr = d2; nearPair = new Index2i(ti, tj); }
                    }
                }
                return;
            }
            bool bDescendOther = (idx < triangles_end || depth % 2 == 0);
            if (bDescendOther && odx < other.triangles_end) bDescendOther = false;
            if (bDescendOther) {
                AxisAlignedBox3d bounds = GetBoxD(iBox);
                int oChild1 = other.index_list[odx];
                if (oChild1 < 0) {
                    oChild1 = (-oChild1) - 1;
                    boxChecks++;
                    if (other.GetBoxD(oChild1, xform).DistanceSquared(ref bounds) < nearSqr)
                        WalkRecordNearestPairs(iBox, other, xform, oChild1, depth + 1, ref nearSqr, ref nearPair, dsqrs, pairs, ref boxChecks, ref pairTests);
                } else {
                    oChild1 = oChild1 - 1;
                    int oChild2 = other.index_list[odx + 1] - 1;
                    boxChecks += 2;
                    AxisAlignedBox3d b1 = other.GetBoxD(oChild1, xform), b2 = other.GetBoxD(oChild2, xform);
                    double d1 = b1.DistanceSquared(ref bounds), d2 = b2.DistanceSquared(ref bounds);
                    if (d2 < d1) {
                        if (d2 < nearSqr) WalkRecordNearestPairs(iBox, other, xform, oChild2, depth + 1, ref nearSqr, ref nearPair, dsqrs, pairs, ref boxChecks, ref pairTests);
                        if (d1 < nearSqr) WalkRecordNearestPairs(iBox, other, xform, oChild1, depth + 1, ref nearSqr, ref nearPair, dsqrs, pairs, ref boxChecks, ref pairTests);
                    } else {
                        if (d1 < nearSqr) WalkRecordNearestPairs(iBox, other, xform, oChild1, depth + 1, ref nearSqr, ref nearPair, dsqrs, pairs, ref boxChecks, ref pairTests);
                        if (d2 < nearSqr) WalkRecordNearestPairs(iBox, other, xform, oChild2, depth + 1, ref nearSqr, ref nearPair, dsqrs, pairs, ref boxChecks, ref pairTests);
                    }
                }
            } else {
                AxisAlignedBox3d oBounds = other.GetBoxD(oBox, xform);
                int iChild1 = index_list[idx];
                if (iChild1 < 0) {
                    iChild1 = (-iChild1) - 1;
                    boxChecks++;
                    if (GetBoxD(iChild1).DistanceSquared(ref oBounds) < nearSqr)
                        WalkRecordNearestPairs(iChild1, other, xform, oBox, depth + 1, ref nearSqr, ref nearPair, dsqrs, pairs, ref boxChecks, ref pairTests);
                } else {
                    iChild1 = iChild1 - 1;
                    int iChild2 = index_list[idx + 1] - 1;
                    boxChecks += 2;
                    double d1 = GetBoxD(iChild1).DistanceSquared(ref oBounds), d2 = GetBoxD(iChild2).DistanceSquared(ref oBounds);
                    if (d2 < d1) {
                        if (d2 < nearSqr) WalkRecordNearestPairs(iChild2, other, xform, oBox, depth + 1, ref nearSqr, ref nearPair, dsqrs, pairs, ref boxChecks, ref pairTests);
                        if (d1 < nearSqr) WalkRecordNearestPairs(iChild1, other, xform, oBox, depth + 1, ref nearSqr, ref nearPair, dsqrs, pairs, ref boxChecks, ref pairTests);
                    } else {
                        if (d1 < nearSqr) WalkRecordNearestPairs(iChild1, other, xform, oBox, depth + 1, ref nearSqr, ref nearPair, dsqrs, pairs, ref boxChecks, ref pairTests);
                        if (d2 < nearSqr) WalkRecordNearestPairs(iChild2, other, xform, oBox, depth + 1, ref nearSqr, ref nearPair, dsqrs, pairs, ref boxChecks, ref pairTests);
                    }
                }
            }
        }

        public double WalkNearestPairsBoxesAndRead(Step5ProfilingTree other, Func<Vector3d, Vector3d> xform, double[] recDsqr, out double sink)
        {
            int cursor = 0; double acc = 0;
            double nearSqr = double.MaxValue; Index2i nearPair = Index2i.Max;
            var sw = Stopwatch.StartNew();
            WalkNearestPairsBRRec(root_index, other, xform, other.root_index, 0, ref nearSqr, ref nearPair, recDsqr, ref cursor, ref acc);
            sw.Stop();
            if (cursor != recDsqr.Length) throw new InvalidOperationException($"NearPairsBR cursor {cursor} != {recDsqr.Length}");
            sink = acc + nearSqr; return sw.Elapsed.TotalMilliseconds;
        }

        void WalkNearestPairsBRRec(int iBox, Step5ProfilingTree other, Func<Vector3d, Vector3d> xform, int oBox, int depth,
            ref double nearSqr, ref Index2i nearPair, double[] recDsqr, ref int cursor, ref double acc)
        {
            int idx = box_to_index[iBox];
            int odx = other.box_to_index[oBox];
            if (idx < triangles_end && odx < other.triangles_end) {
                Triangle3d tri = new Triangle3d(), otri = new Triangle3d();
                int num_tris = index_list[idx], onum_tris = other.index_list[odx];
                for (int j = 1; j <= onum_tris; ++j) {
                    int tj = other.index_list[odx + j];
                    other.mesh.GetTriVertices(tj, ref otri.V0, ref otri.V1, ref otri.V2);
                    if (xform != null) { otri.V0 = xform(otri.V0); otri.V1 = xform(otri.V1); otri.V2 = xform(otri.V2); }
                    for (int i = 1; i <= num_tris; ++i) {
                        int ti = index_list[idx + i];
                        mesh.GetTriVertices(ti, ref tri.V0, ref tri.V1, ref tri.V2);
                        acc += otri.V0.x + tri.V0.x;
                        double d2 = recDsqr[cursor++];
                        if (d2 < nearSqr) { nearSqr = d2; nearPair = new Index2i(ti, tj); }
                    }
                }
                return;
            }
            bool bDescendOther = (idx < triangles_end || depth % 2 == 0);
            if (bDescendOther && odx < other.triangles_end) bDescendOther = false;
            if (bDescendOther) {
                AxisAlignedBox3d bounds = GetBoxD(iBox);
                int oChild1 = other.index_list[odx];
                if (oChild1 < 0) {
                    oChild1 = (-oChild1) - 1;
                    if (other.GetBoxD(oChild1, xform).DistanceSquared(ref bounds) < nearSqr)
                        WalkNearestPairsBRRec(iBox, other, xform, oChild1, depth + 1, ref nearSqr, ref nearPair, recDsqr, ref cursor, ref acc);
                } else {
                    oChild1 = oChild1 - 1;
                    int oChild2 = other.index_list[odx + 1] - 1;
                    double d1 = other.GetBoxD(oChild1, xform).DistanceSquared(ref bounds);
                    double d2 = other.GetBoxD(oChild2, xform).DistanceSquared(ref bounds);
                    if (d2 < d1) {
                        if (d2 < nearSqr) WalkNearestPairsBRRec(iBox, other, xform, oChild2, depth + 1, ref nearSqr, ref nearPair, recDsqr, ref cursor, ref acc);
                        if (d1 < nearSqr) WalkNearestPairsBRRec(iBox, other, xform, oChild1, depth + 1, ref nearSqr, ref nearPair, recDsqr, ref cursor, ref acc);
                    } else {
                        if (d1 < nearSqr) WalkNearestPairsBRRec(iBox, other, xform, oChild1, depth + 1, ref nearSqr, ref nearPair, recDsqr, ref cursor, ref acc);
                        if (d2 < nearSqr) WalkNearestPairsBRRec(iBox, other, xform, oChild2, depth + 1, ref nearSqr, ref nearPair, recDsqr, ref cursor, ref acc);
                    }
                }
            } else {
                AxisAlignedBox3d oBounds = other.GetBoxD(oBox, xform);
                int iChild1 = index_list[idx];
                if (iChild1 < 0) {
                    iChild1 = (-iChild1) - 1;
                    if (GetBoxD(iChild1).DistanceSquared(ref oBounds) < nearSqr)
                        WalkNearestPairsBRRec(iChild1, other, xform, oBox, depth + 1, ref nearSqr, ref nearPair, recDsqr, ref cursor, ref acc);
                } else {
                    iChild1 = iChild1 - 1;
                    int iChild2 = index_list[idx + 1] - 1;
                    double d1 = GetBoxD(iChild1).DistanceSquared(ref oBounds);
                    double d2 = GetBoxD(iChild2).DistanceSquared(ref oBounds);
                    if (d2 < d1) {
                        if (d2 < nearSqr) WalkNearestPairsBRRec(iChild2, other, xform, oBox, depth + 1, ref nearSqr, ref nearPair, recDsqr, ref cursor, ref acc);
                        if (d1 < nearSqr) WalkNearestPairsBRRec(iChild1, other, xform, oBox, depth + 1, ref nearSqr, ref nearPair, recDsqr, ref cursor, ref acc);
                    } else {
                        if (d1 < nearSqr) WalkNearestPairsBRRec(iChild1, other, xform, oBox, depth + 1, ref nearSqr, ref nearPair, recDsqr, ref cursor, ref acc);
                        if (d2 < nearSqr) WalkNearestPairsBRRec(iChild2, other, xform, oBox, depth + 1, ref nearSqr, ref nearPair, recDsqr, ref cursor, ref acc);
                    }
                }
            }
        }

        public static double ReplayNearestPairsKernelOnly(TriPair[] pairs, out double sink)
        {
            var dist = new DistTriangle3Triangle3(new Triangle3d(), new Triangle3d());
            double near = double.MaxValue;
            var sw = Stopwatch.StartNew();
            for (int k = 0; k < pairs.Length; ++k) {
                dist.Triangle0 = pairs[k].A;
                dist.Triangle1 = pairs[k].B;
                double d2 = dist.GetSquared();
                if (d2 < near) near = d2;
            }
            sw.Stop(); sink = near; return sw.Elapsed.TotalMilliseconds;
        }
    }

    static (DMesh3 overlap, DMesh3 separated, DMesh3 outerShell, Func<Vector3d, Vector3d> overlapXform) MakeStep5Partners(DMesh3 mesh)
    {
        AxisAlignedBox3d box = mesh.CachedBounds;
        Vector3d center = box.Center;
        double diag = box.DiagonalLength;
        Matrix3d rot = Matrix3d.AxisAngleD(new Vector3d(0.37, 0.82, 0.43).Normalized, 23.0);
        Vector3d shift = diag * new Vector3d(0.14, 0.08, -0.06);

        Func<Vector3d, Vector3d> xform = p => center + rot * (p - center) + shift;

        DMesh3 overlap = new DMesh3(mesh, false, MeshComponents.None);
        foreach (int v in overlap.VertexIndices())
            overlap.SetVertex(v, xform(overlap.GetVertex(v)));

        // Disjoint partner shifted past Max.x by 0.03 * diag (guaranteed non-intersecting, close enough for non-trivial search)
        DMesh3 separated = new DMesh3(overlap, false, MeshComponents.None);
        AxisAlignedBox3d obox = separated.CachedBounds;
        double dx = (box.Max.x - obox.Min.x) + 0.03 * diag;
        foreach (int v in separated.VertexIndices())
            separated.SetVertex(v, separated.GetVertex(v) + new Vector3d(dx, 0, 0));

        // Subdivided outer shell tightly enclosing mesh's bounding box (+0.5% margin):
        // 100% root-box overlap, walks deep into mesh near all 6 faces, guaranteed non-intersecting (TestIntersection == false).
        var boxGen = new GridBox3Generator {
            Box = new Box3d(center, (box.Extents + new Vector3d(0.005 * diag)) * 1.0),
            EdgeVertices = 16,
            NoSharedVertices = false,
        };
        DMesh3 outerShell = boxGen.Generate().MakeDMesh();
        return (overlap, separated, outerShell, xform);
    }

    static int RunProfileStep5(string dataDir, int rounds)
    {
        var models = LoadSelection(dataDir);
        Console.WriteLine($"# Step 5 Profile: boxes+read share for FindAllIntersections, TestIntersection (miss), FindNearestTriangles ({models.Count} Thingi10K models, rounds={rounds}, 1T)");
        Console.WriteLine("| model | tris | AllIsect ms | AllIsect pairs | AllIsect boxes+read% | AllIsect kern% | AllIsect(xform) boxes+read% | TestMiss ms | TestMiss boxes+read% | TestMiss kern% | NearPair ms | NearPair pairs | NearPair boxes+read% | NearPair kern% |");
        Console.WriteLine("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|");
        Console.Out.Flush();

        var aiBR = new List<double>(); var aiK = new List<double>(); var aiXBR = new List<double>();
        var tmBR = new List<double>(); var tmK = new List<double>();
        var npBR = new List<double>(); var npK = new List<double>();
        double sink = 0;

        for (int mi = 0; mi < models.Count; ++mi) {
            var (id, path, _) = models[mi];
            DMesh3 meshA = StandardMeshReader.ReadMesh(path);
            var (meshOverlap, meshSep, meshShell, xform) = MakeStep5Partners(meshA);

            var treeA = new Step5ProfilingTree(meshA);
            var treeOv = new Step5ProfilingTree(meshOverlap);
            var treeSep = new Step5ProfilingTree(meshSep);
            var treeShell = new Step5ProfilingTree(meshShell);

            var trAI = treeA.RecordAllIsect(treeOv, null);
            var trAIX = treeA.RecordAllIsect(treeA, xform);
            var trTM = treeA.RecordTestIsect(treeShell, null);
            var trNP = treeA.RecordNearestPairs(treeSep, null);

            // Warmup
            treeA.FindAllIntersections(treeOv);
            treeA.WalkAllIsectBoxesAndRead(treeOv, null, trAI.Outcomes, out _);
            Step5ProfilingTree.ReplayAllIsectKernelOnly(trAI.Pairs, out _);
            treeA.FindAllIntersections(treeA, xform);
            treeA.WalkAllIsectBoxesAndRead(treeA, xform, trAIX.Outcomes, out _);
            treeA.TestIntersection(treeShell);
            treeA.WalkTestIsectBoxesAndRead(treeShell, null, trTM.Outcomes, out _);
            Step5ProfilingTree.ReplayTestIsectKernelOnly(trTM.Pairs, out _);
            treeA.FindNearestTriangles(treeSep, null, out _);
            treeA.WalkNearestPairsBoxesAndRead(treeSep, null, trNP.DistSqr, out _);
            Step5ProfilingTree.ReplayNearestPairsKernelOnly(trNP.Pairs, out _);

            // Repeat fast calls enough times per round so timer > 10 ms
            int repTM = 25, repNP = 15;
            double[] aiT = new double[rounds], aiB = new double[rounds], aiKn = new double[rounds];
            double[] aixT = new double[rounds], aixB = new double[rounds];
            double[] tmT = new double[rounds], tmB = new double[rounds], tmKn = new double[rounds];
            double[] npT = new double[rounds], npB = new double[rounds], npKn = new double[rounds];

            for (int r = 0; r < rounds; ++r) {
                var sw = Stopwatch.StartNew();
                var res = treeA.FindAllIntersections(treeOv);
                sw.Stop(); sink += res.Segments.Count; aiT[r] = sw.Elapsed.TotalMilliseconds;
                aiB[r] = treeA.WalkAllIsectBoxesAndRead(treeOv, null, trAI.Outcomes, out double s1); sink += s1;
                aiKn[r] = Step5ProfilingTree.ReplayAllIsectKernelOnly(trAI.Pairs, out double s2); sink += s2;

                sw.Restart();
                var resX = treeA.FindAllIntersections(treeA, xform);
                sw.Stop(); sink += resX.Segments.Count; aixT[r] = sw.Elapsed.TotalMilliseconds;
                aixB[r] = treeA.WalkAllIsectBoxesAndRead(treeA, xform, trAIX.Outcomes, out double s3); sink += s3;

                sw.Restart();
                for (int k = 0; k < repTM; ++k) if (treeA.TestIntersection(treeShell)) sink++;
                sw.Stop(); tmT[r] = sw.Elapsed.TotalMilliseconds / repTM;
                double accB = 0, accK = 0;
                for (int k = 0; k < repTM; ++k) {
                    accB += treeA.WalkTestIsectBoxesAndRead(treeShell, null, trTM.Outcomes, out double sb); sink += sb;
                    accK += Step5ProfilingTree.ReplayTestIsectKernelOnly(trTM.Pairs, out double sk); sink += sk;
                }
                tmB[r] = accB / repTM; tmKn[r] = accK / repTM;

                sw.Restart();
                for (int k = 0; k < repNP; ++k) { treeA.FindNearestTriangles(treeSep, null, out double nd); sink += nd; }
                sw.Stop(); npT[r] = sw.Elapsed.TotalMilliseconds / repNP;
                double npAccB = 0, npAccK = 0;
                for (int k = 0; k < repNP; ++k) {
                    npAccB += treeA.WalkNearestPairsBoxesAndRead(treeSep, null, trNP.DistSqr, out double sb); sink += sb;
                    npAccK += Step5ProfilingTree.ReplayNearestPairsKernelOnly(trNP.Pairs, out double sk); sink += sk;
                }
                npB[r] = npAccB / repNP; npKn[r] = npAccK / repNP;
            }

            double maiT = Median(aiT), maiB = 100.0 * Median(aiB) / maiT, maiK = 100.0 * Median(aiKn) / maiT;
            double maixB = 100.0 * Median(aixB) / Median(aixT);
            double mtmT = Median(tmT), mtmB = 100.0 * Median(tmB) / mtmT, mtmK = 100.0 * Median(tmKn) / mtmT;
            double mnpT = Median(npT), mnpB = 100.0 * Median(npB) / mnpT, mnpK = 100.0 * Median(npKn) / mnpT;

            aiBR.Add(maiB); aiK.Add(maiK); aiXBR.Add(maixB);
            tmBR.Add(mtmB); tmK.Add(mtmK);
            npBR.Add(mnpB); npK.Add(mnpK);

            Console.WriteLine(string.Format(Inv,
                "| {0} | {1} | {2:F2} | {3} | {4:F1}% | {5:F1}% | {6:F1}% | {7:F3} | {8:F1}% | {9:F1}% | {10:F3} | {11} | {12:F1}% | {13:F1}% |",
                id, meshA.TriangleCount, maiT, trAI.PairTests, maiB, maiK, maixB,
                mtmT, mtmB, mtmK, mnpT, trNP.PairTests, mnpB, mnpK));
            Console.Out.Flush();
        }

        Console.WriteLine();
        Console.WriteLine(string.Format(Inv,
            "STEP 5 PROFILE MEDIANS (10 models): FindAllIntersections boxes+read={0:F1}% (kern={1:F1}%, xform boxes+read={2:F1}%); TestIntersection(miss) boxes+read={3:F1}% (kern={4:F1}%); FindNearestTriangles boxes+read={5:F1}% (kern={6:F1}%) (sink={7:G3})",
            Median(aiBR.ToArray()), Median(aiK.ToArray()), Median(aiXBR.ToArray()),
            Median(tmBR.ToArray()), Median(tmK.ToArray()),
            Median(npBR.ToArray()), Median(npK.ToArray()), sink));
        return 0;
    }

    static bool AreIntersectionsBitEqual(
        DMeshAABBTree3.IntersectionsQueryResult a,
        DMeshAABBTree3.IntersectionsQueryResult b,
        out string detail)
    {
        if (a.Points.Count != b.Points.Count) {
            detail = $"Points.Count {a.Points.Count} != {b.Points.Count}";
            return false;
        }
        for (int i = 0; i < a.Points.Count; ++i) {
            var pa = a.Points[i]; var pb = b.Points[i];
            if (pa.t0 != pb.t0 || pa.t1 != pb.t1 ||
                BitConverter.DoubleToInt64Bits(pa.point.x) != BitConverter.DoubleToInt64Bits(pb.point.x) ||
                BitConverter.DoubleToInt64Bits(pa.point.y) != BitConverter.DoubleToInt64Bits(pb.point.y) ||
                BitConverter.DoubleToInt64Bits(pa.point.z) != BitConverter.DoubleToInt64Bits(pb.point.z)) {
                detail = $"Points[{i}] mismatch";
                return false;
            }
        }
        if (a.Segments.Count != b.Segments.Count) {
            detail = $"Segments.Count {a.Segments.Count} != {b.Segments.Count}";
            return false;
        }
        for (int i = 0; i < a.Segments.Count; ++i) {
            var sa = a.Segments[i]; var sb = b.Segments[i];
            if (sa.t0 != sb.t0 || sa.t1 != sb.t1 ||
                BitConverter.DoubleToInt64Bits(sa.point0.x) != BitConverter.DoubleToInt64Bits(sb.point0.x) ||
                BitConverter.DoubleToInt64Bits(sa.point0.y) != BitConverter.DoubleToInt64Bits(sb.point0.y) ||
                BitConverter.DoubleToInt64Bits(sa.point0.z) != BitConverter.DoubleToInt64Bits(sb.point0.z) ||
                BitConverter.DoubleToInt64Bits(sa.point1.x) != BitConverter.DoubleToInt64Bits(sb.point1.x) ||
                BitConverter.DoubleToInt64Bits(sa.point1.y) != BitConverter.DoubleToInt64Bits(sb.point1.y) ||
                BitConverter.DoubleToInt64Bits(sa.point1.z) != BitConverter.DoubleToInt64Bits(sb.point1.z)) {
                detail = $"Segments[{i}] mismatch";
                return false;
            }
        }
        detail = null;
        return true;
    }

    static bool AreMeshesBitEqual(DMesh3 a, DMesh3 b, out string detail)
    {
        if (a.VertexCount != b.VertexCount || a.TriangleCount != b.TriangleCount ||
            a.MaxVertexID != b.MaxVertexID || a.MaxTriangleID != b.MaxTriangleID) {
            detail = $"counts ({a.VertexCount},{a.TriangleCount},{a.MaxVertexID},{a.MaxTriangleID}) != ({b.VertexCount},{b.TriangleCount},{b.MaxVertexID},{b.MaxTriangleID})";
            return false;
        }
        foreach (int vid in a.VertexIndices()) {
            if (!b.IsVertex(vid)) { detail = $"missing v{vid}"; return false; }
            Vector3d va = a.GetVertex(vid), vb = b.GetVertex(vid);
            if (BitConverter.DoubleToInt64Bits(va.x) != BitConverter.DoubleToInt64Bits(vb.x) ||
                BitConverter.DoubleToInt64Bits(va.y) != BitConverter.DoubleToInt64Bits(vb.y) ||
                BitConverter.DoubleToInt64Bits(va.z) != BitConverter.DoubleToInt64Bits(vb.z)) {
                detail = $"vertex {vid} bits differ";
                return false;
            }
        }
        foreach (int tid in a.TriangleIndices()) {
            if (!b.IsTriangle(tid) || a.GetTriangle(tid) != b.GetTriangle(tid)) {
                detail = $"tri {tid} differs";
                return false;
            }
        }
        detail = null;
        return true;
    }

    static (double pct, double ctrlPct, double oldMs, double newMs) TimeInterleaved(
        int rounds, Func<long> runOld, Func<long> runNew, Func<long> runCtrlOld, ref long sink)
    {
        double[] tOld = new double[rounds], tNew = new double[rounds];
        double[] tCA = new double[rounds], tCB = new double[rounds];
        for (int r = 0; r < rounds; ++r) {
            var sw = new Stopwatch();
            if ((r & 1) == 0) {
                sw.Restart(); sink ^= runOld(); sw.Stop(); tOld[r] = sw.Elapsed.TotalMilliseconds;
                sw.Restart(); sink ^= runNew(); sw.Stop(); tNew[r] = sw.Elapsed.TotalMilliseconds;
                sw.Restart(); sink ^= runOld(); sw.Stop(); tCA[r] = sw.Elapsed.TotalMilliseconds;
                sw.Restart(); sink ^= runCtrlOld(); sw.Stop(); tCB[r] = sw.Elapsed.TotalMilliseconds;
            } else {
                sw.Restart(); sink ^= runNew(); sw.Stop(); tNew[r] = sw.Elapsed.TotalMilliseconds;
                sw.Restart(); sink ^= runOld(); sw.Stop(); tOld[r] = sw.Elapsed.TotalMilliseconds;
                sw.Restart(); sink ^= runCtrlOld(); sw.Stop(); tCB[r] = sw.Elapsed.TotalMilliseconds;
                sw.Restart(); sink ^= runOld(); sw.Stop(); tCA[r] = sw.Elapsed.TotalMilliseconds;
            }
        }
        double mOld = Median(tOld), mNew = Median(tNew);
        double mCA = Median(tCA), mCB = Median(tCB);
        return (100.0 * (mNew - mOld) / mOld, 100.0 * (mCB - mCA) / mCA, mOld, mNew);
    }

    static int RunBenchStep5(string dataDir, int rounds)
    {
        var models = LoadSelection(dataDir);
        int halfCores = Math.Max(1, Environment.ProcessorCount / 2);
        Console.WriteLine($"# Step 5 A/B Benchmark: FindAllIntersections & TestIntersection ({models.Count} Thingi10K models, rounds={rounds}, 1T and {halfCores}T, reused flat-built trees)");
        Console.WriteLine("| model | tris | AllIsect 1T old->new (delta / ctrl) | AllIsect(xf) 1T old->new (delta / ctrl) | TestMiss 1T old->new (delta / ctrl) | TestHit 1T old->new (delta / ctrl) | TestHit(xf) 1T old->new (delta / ctrl) | AllIsect MT delta | TestMiss MT delta | bit-equal |");
        Console.WriteLine("|---|---:|---|---|---|---|---|---:|---:|---|");
        Console.Out.Flush();

        var dAI = new List<double>(); var cAI = new List<double>();
        var dAIX = new List<double>(); var cAIX = new List<double>();
        var dTM = new List<double>(); var cTM = new List<double>();
        var dTH = new List<double>(); var cTH = new List<double>();
        var dTHX = new List<double>(); var cTHX = new List<double>();
        var dAIMT = new List<double>(); var cAIMT = new List<double>();
        var dTMMT = new List<double>(); var cTMMT = new List<double>();
        long sink = 0;

        for (int mi = 0; mi < models.Count; ++mi) {
            var (id, path, _) = models[mi];
            DMesh3 meshA = StandardMeshReader.ReadMesh(path);
            var (meshOverlap, _, meshShell, xform) = MakeStep5Partners(meshA);

            var refA = new DMeshAABBTree3(meshA, true);
            var refOv = new DMeshAABBTree3(meshOverlap, true);
            var refSh = new DMeshAABBTree3(meshShell, true);

            var refA2 = new DMeshAABBTree3(meshA, true);
            var refOv2 = new DMeshAABBTree3(meshOverlap, true);
            var refSh2 = new DMeshAABBTree3(meshShell, true);

            var flatA = new DMeshAABBTree3(meshA, true) { UseFlatNearest = true }; flatA.EnsureFlatNearestBuilt();
            var flatOv = new DMeshAABBTree3(meshOverlap, true) { UseFlatNearest = true }; flatOv.EnsureFlatNearestBuilt();
            var flatSh = new DMeshAABBTree3(meshShell, true) { UseFlatNearest = true }; flatSh.EnsureFlatNearestBuilt();

            // 100% bit-identity verification across all 5 workloads
            var r1 = refA.FindAllIntersections(refOv);
            var f1 = flatA.FindAllIntersections(flatOv);
            if (!AreIntersectionsBitEqual(r1, f1, out string e1))
                throw new InvalidOperationException($"Model {id} FindAllIntersections mismatch: {e1}");

            var r2 = refA.FindAllIntersections(refA, xform);
            var f2 = flatA.FindAllIntersections(flatA, xform);
            if (!AreIntersectionsBitEqual(r2, f2, out string e2))
                throw new InvalidOperationException($"Model {id} FindAllIntersections(xform) mismatch: {e2}");

            bool rm = refA.TestIntersection(refSh), fm = flatA.TestIntersection(flatSh);
            if (rm != fm || rm)
                throw new InvalidOperationException($"Model {id} TestIntersection(miss) mismatch: {rm} vs {fm}");

            bool rh = refA.TestIntersection(refOv), fh = flatA.TestIntersection(flatOv);
            if (rh != fh || !rh)
                throw new InvalidOperationException($"Model {id} TestIntersection(hit) mismatch: {rh} vs {fh}");

            bool rhx = refA.TestIntersection(refA, xform), fhx = flatA.TestIntersection(flatA, xform);
            if (rhx != fhx || !rhx)
                throw new InvalidOperationException($"Model {id} TestIntersection(hit,xform) mismatch: {rhx} vs {fhx}");

            // Warmup (at least 100 calls for fast ops, 4 for FindAllIntersections)
            for (int w = 0; w < 4; ++w) {
                sink += refA.FindAllIntersections(refOv).Segments.Count + flatA.FindAllIntersections(flatOv).Segments.Count;
                sink += refA.FindAllIntersections(refA, xform).Segments.Count + flatA.FindAllIntersections(flatA, xform).Segments.Count;
            }
            for (int w = 0; w < 120; ++w) {
                if (refA.TestIntersection(refSh) || flatA.TestIntersection(flatSh)) sink++;
                if (refA.TestIntersection(refOv) || flatA.TestIntersection(flatOv)) sink++;
                if (refA.TestIntersection(refA, xform) || flatA.TestIntersection(flatA, xform)) sink++;
            }

            // Pick repeat counts so fast ops take >= ~15ms per round
            var swCal = Stopwatch.StartNew();
            refA.TestIntersection(refSh);
            swCal.Stop();
            int repTM = Math.Max(10, Math.Min(400, (int)(20.0 / Math.Max(0.05, swCal.Elapsed.TotalMilliseconds))));
            swCal.Restart();
            for (int k = 0; k < 50; ++k) if (refA.TestIntersection(refOv)) sink++;
            swCal.Stop();
            int repTH = Math.Max(50, Math.Min(5000, (int)(20.0 / Math.Max(0.002, swCal.Elapsed.TotalMilliseconds / 50.0))));
            swCal.Restart();
            for (int k = 0; k < 50; ++k) if (refA.TestIntersection(refA, xform)) sink++;
            swCal.Stop();
            int repTHX = Math.Max(50, Math.Min(5000, (int)(20.0 / Math.Max(0.002, swCal.Elapsed.TotalMilliseconds / 50.0))));

            var ai = TimeInterleaved(rounds,
                () => refA.FindAllIntersections(refOv).Segments.Count,
                () => flatA.FindAllIntersections(flatOv).Segments.Count,
                () => refA2.FindAllIntersections(refOv2).Segments.Count, ref sink);

            var aix = TimeInterleaved(rounds,
                () => refA.FindAllIntersections(refA, xform).Segments.Count,
                () => flatA.FindAllIntersections(flatA, xform).Segments.Count,
                () => refA2.FindAllIntersections(refA2, xform).Segments.Count, ref sink);

            var tm = TimeInterleaved(rounds,
                () => { long c = 0; for (int k = 0; k < repTM; ++k) if (refA.TestIntersection(refSh)) c++; return c; },
                () => { long c = 0; for (int k = 0; k < repTM; ++k) if (flatA.TestIntersection(flatSh)) c++; return c; },
                () => { long c = 0; for (int k = 0; k < repTM; ++k) if (refA2.TestIntersection(refSh2)) c++; return c; }, ref sink);

            var th = TimeInterleaved(rounds,
                () => { long c = 0; for (int k = 0; k < repTH; ++k) if (refA.TestIntersection(refOv)) c++; return c; },
                () => { long c = 0; for (int k = 0; k < repTH; ++k) if (flatA.TestIntersection(flatOv)) c++; return c; },
                () => { long c = 0; for (int k = 0; k < repTH; ++k) if (refA2.TestIntersection(refOv2)) c++; return c; }, ref sink);

            var thx = TimeInterleaved(rounds,
                () => { long c = 0; for (int k = 0; k < repTHX; ++k) if (refA.TestIntersection(refA, xform)) c++; return c; },
                () => { long c = 0; for (int k = 0; k < repTHX; ++k) if (flatA.TestIntersection(flatA, xform)) c++; return c; },
                () => { long c = 0; for (int k = 0; k < repTHX; ++k) if (refA2.TestIntersection(refA2, xform)) c++; return c; }, ref sink);

            // Multi-threaded concurrent tree-tree queries (halfCores threads)
            var pOpts = new System.Threading.Tasks.ParallelOptions { MaxDegreeOfParallelism = halfCores };
            int mtAIJobs = halfCores * 2;
            var aiMT = TimeInterleaved(rounds,
                () => { long c = 0; System.Threading.Tasks.Parallel.For(0, mtAIJobs, pOpts, _ => System.Threading.Interlocked.Add(ref c, refA.FindAllIntersections(refOv).Segments.Count)); return c; },
                () => { long c = 0; System.Threading.Tasks.Parallel.For(0, mtAIJobs, pOpts, _ => System.Threading.Interlocked.Add(ref c, flatA.FindAllIntersections(flatOv).Segments.Count)); return c; },
                () => { long c = 0; System.Threading.Tasks.Parallel.For(0, mtAIJobs, pOpts, _ => System.Threading.Interlocked.Add(ref c, refA2.FindAllIntersections(refOv2).Segments.Count)); return c; }, ref sink);

            int mtTMJobs = repTM * halfCores;
            var tmMT = TimeInterleaved(rounds,
                () => { long c = 0; System.Threading.Tasks.Parallel.For(0, mtTMJobs, pOpts, _ => { if (refA.TestIntersection(refSh)) System.Threading.Interlocked.Increment(ref c); }); return c; },
                () => { long c = 0; System.Threading.Tasks.Parallel.For(0, mtTMJobs, pOpts, _ => { if (flatA.TestIntersection(flatSh)) System.Threading.Interlocked.Increment(ref c); }); return c; },
                () => { long c = 0; System.Threading.Tasks.Parallel.For(0, mtTMJobs, pOpts, _ => { if (refA2.TestIntersection(refSh2)) System.Threading.Interlocked.Increment(ref c); }); return c; }, ref sink);

            dAI.Add(ai.pct); cAI.Add(ai.ctrlPct);
            dAIX.Add(aix.pct); cAIX.Add(aix.ctrlPct);
            dTM.Add(tm.pct); cTM.Add(tm.ctrlPct);
            dTH.Add(th.pct); cTH.Add(th.ctrlPct);
            dTHX.Add(thx.pct); cTHX.Add(thx.ctrlPct);
            dAIMT.Add(aiMT.pct); cAIMT.Add(aiMT.ctrlPct);
            dTMMT.Add(tmMT.pct); cTMMT.Add(tmMT.ctrlPct);

            Console.WriteLine(string.Format(Inv,
                "| {0} | {1} | {2:F2}->{3:F2}ms ({4:+0.0;-0.0}% / {5:+0.0;-0.0}%) | {6:F2}->{7:F2}ms ({8:+0.0;-0.0}% / {9:+0.0;-0.0}%) | {10:F3}->{11:F3}ms ({12:+0.0;-0.0}% / {13:+0.0;-0.0}%) | {14:F4}->{15:F4}ms ({16:+0.0;-0.0}% / {17:+0.0;-0.0}%) | {18:F4}->{19:F4}ms ({20:+0.0;-0.0}% / {21:+0.0;-0.0}%) | {22:+0.0;-0.0}% | {23:+0.0;-0.0}% | ok |",
                id, meshA.TriangleCount,
                ai.oldMs, ai.newMs, ai.pct, ai.ctrlPct,
                aix.oldMs, aix.newMs, aix.pct, aix.ctrlPct,
                tm.oldMs / repTM, tm.newMs / repTM, tm.pct, tm.ctrlPct,
                th.oldMs / repTH, th.newMs / repTH, th.pct, th.ctrlPct,
                thx.oldMs / repTHX, thx.newMs / repTHX, thx.pct, thx.ctrlPct,
                aiMT.pct, tmMT.pct));
            Console.Out.Flush();
        }

        Console.WriteLine();
        Console.WriteLine(string.Format(Inv, "MEDIANS (10 models, sink={0}):", sink));
        Console.WriteLine(string.Format(Inv, "  FindAllIntersections       1T: median={0:+0.0;-0.0}% (min={1:+0.0;-0.0}%, max={2:+0.0;-0.0}%), ctrl={3:+0.0;-0.0}%",
            Median(dAI.ToArray()), dAI.Min(), dAI.Max(), Median(cAI.ToArray())));
        Console.WriteLine(string.Format(Inv, "  FindAllIntersections(xf)   1T: median={0:+0.0;-0.0}% (min={1:+0.0;-0.0}%, max={2:+0.0;-0.0}%), ctrl={3:+0.0;-0.0}%",
            Median(dAIX.ToArray()), dAIX.Min(), dAIX.Max(), Median(cAIX.ToArray())));
        Console.WriteLine(string.Format(Inv, "  TestIntersection(miss)     1T: median={0:+0.0;-0.0}% (min={1:+0.0;-0.0}%, max={2:+0.0;-0.0}%), ctrl={3:+0.0;-0.0}%",
            Median(dTM.ToArray()), dTM.Min(), dTM.Max(), Median(cTM.ToArray())));
        Console.WriteLine(string.Format(Inv, "  TestIntersection(hit)      1T: median={0:+0.0;-0.0}% (min={1:+0.0;-0.0}%, max={2:+0.0;-0.0}%), ctrl={3:+0.0;-0.0}%",
            Median(dTH.ToArray()), dTH.Min(), dTH.Max(), Median(cTH.ToArray())));
        Console.WriteLine(string.Format(Inv, "  TestIntersection(hit,xf)   1T: median={0:+0.0;-0.0}% (min={1:+0.0;-0.0}%, max={2:+0.0;-0.0}%), ctrl={3:+0.0;-0.0}%",
            Median(dTHX.ToArray()), dTHX.Min(), dTHX.Max(), Median(cTHX.ToArray())));
        Console.WriteLine(string.Format(Inv, "  FindAllIntersections       {0}T: median={1:+0.0;-0.0}% (min={2:+0.0;-0.0}%, max={3:+0.0;-0.0}%), ctrl={4:+0.0;-0.0}%",
            halfCores, Median(dAIMT.ToArray()), dAIMT.Min(), dAIMT.Max(), Median(cAIMT.ToArray())));
        Console.WriteLine(string.Format(Inv, "  TestIntersection(miss)     {0}T: median={1:+0.0;-0.0}% (min={2:+0.0;-0.0}%, max={3:+0.0;-0.0}%), ctrl={4:+0.0;-0.0}%",
            halfCores, Median(dTMMT.ToArray()), dTMMT.Min(), dTMMT.Max(), Median(cTMMT.ToArray())));
        return 0;
    }

    static DMesh3 MakeCutPartner(DMesh3 target)
    {
        AxisAlignedBox3d box = target.CachedBounds;
        Vector3d center = box.Center + new Vector3d(box.Extents.x * 0.17, box.Extents.y * 0.11, -box.Extents.z * 0.09);
        Vector3d ext = box.Extents * 0.65;
        Matrix3d rot = Matrix3d.AxisAngleD(new Vector3d(0.41, 0.77, 0.49).Normalized, 17.3);
        DMesh3 cutter = new GridBox3Generator {
            Box = new Box3d(Vector3d.Zero, ext),
            EdgeVertices = 16,
            NoSharedVertices = false,
        }.Generate().MakeDMesh();
        foreach (int vid in cutter.VertexIndices())
            cutter.SetVertex(vid, center + rot * cutter.GetVertex(vid));
        return cutter;
    }

    static int RunUsersCut(string dataDir, int rounds)
    {
        var models = LoadSelection(dataDir);
        Console.WriteLine($"# Step 5 Real User: MeshMeshCut.Compute() whole run ({models.Count} Thingi10K models, rounds={rounds}, UseFlatNearestDefault=true lazy vs false)");
        Console.WriteLine("| model | tris | cut_tris | segs | failed | FindAllIsect ms (% of Cut) | old -> new ms | delta | ctrl | bit-equal |");
        Console.WriteLine("|---|---:|---:|---:|---:|---|---|---:|---:|---|");
        Console.Out.Flush();

        var deltas = new List<double>();
        var ctrls = new List<double>();
        var isectShares = new List<double>();
        long sink = 0;

        for (int mi = 0; mi < models.Count; ++mi) {
            var (id, path, _) = models[mi];
            DMesh3 target = StandardMeshReader.ReadMesh(path);
            DMesh3 cutter = MakeCutPartner(target);

            // Measure FindAllIntersections alone for reference
            var tTree = new DMeshAABBTree3(target, true);
            var cTree = new DMeshAABBTree3(cutter, true);
            var swI = Stopwatch.StartNew();
            var isectRes = tTree.FindAllIntersections(cTree);
            swI.Stop();
            double isectMs = swI.Elapsed.TotalMilliseconds;
            int segCount = isectRes.Segments.Count;

            // Verify bit-identity of whole MeshMeshCut.Compute()
#pragma warning disable CS0618
            DMesh3 outOld = new DMesh3(target);
            DMesh3 outNew = new DMesh3(target);
            int failedOld = 0, failedNew = 0;
            string errOld = null, errNew = null;

            DMeshAABBTree3.UseFlatNearestDefault = false;
            try {
                var cOld = new MeshMeshCut { Target = outOld, CutMesh = cutter };
                cOld.Compute();
                failedOld = cOld.FailedSegmentInsertions;
            } catch (Exception ex) {
                errOld = $"{ex.GetType().Name}: {ex.Message}";
            }

            DMeshAABBTree3.UseFlatNearestDefault = true;
            try {
                var cNew = new MeshMeshCut { Target = outNew, CutMesh = cutter };
                cNew.Compute();
                failedNew = cNew.FailedSegmentInsertions;
            } catch (Exception ex) {
                errNew = $"{ex.GetType().Name}: {ex.Message}";
            } finally {
                DMeshAABBTree3.UseFlatNearestDefault = false;
            }

            if (errOld != errNew)
                throw new InvalidOperationException($"Model {id} MeshMeshCut exception mismatch: old='{errOld}' vs new='{errNew}'");
            if (errOld != null) {
                Console.WriteLine($"| {id} | {target.TriangleCount} | {cutter.TriangleCount} | {segCount} | err | {isectMs:F2} ms | threw identically ({errOld}) | n/a | n/a | ok (same throw) |");
                Console.Out.Flush();
                continue;
            }
            string mErr = null;
            if (failedOld != failedNew || !AreMeshesBitEqual(outOld, outNew, out mErr))
                throw new InvalidOperationException($"Model {id} MeshMeshCut mismatch: failed={failedOld}/{failedNew}, {mErr}");

            // Interleaved timing rounds (OLD vs NEW + OLD vs OLD control)
            long RunOne(bool flat) {
                DMesh3 work = new DMesh3(target);
                DMeshAABBTree3.UseFlatNearestDefault = flat;
                try {
                    var cut = new MeshMeshCut { Target = work, CutMesh = cutter };
                    cut.Compute();
                    return work.TriangleCount + cut.FailedSegmentInsertions;
                } finally {
                    DMeshAABBTree3.UseFlatNearestDefault = false;
                }
            }

            // 1 warmup each
            sink += RunOne(false) + RunOne(true);

            var res = TimeInterleaved(rounds, () => RunOne(false), () => RunOne(true), () => RunOne(false), ref sink);
#pragma warning restore CS0618

            double share = 100.0 * isectMs / res.oldMs;
            deltas.Add(res.pct);
            ctrls.Add(res.ctrlPct);
            isectShares.Add(share);

            Console.WriteLine(string.Format(Inv,
                "| {0} | {1} | {2} | {3} | {4} | {5:F2} ms ({6:F1}%) | {7:F1} -> {8:F1} ms | {9:+0.0;-0.0}% | {10:+0.0;-0.0}% | ok |",
                id, target.TriangleCount, cutter.TriangleCount, segCount, failedOld,
                isectMs, share, res.oldMs, res.newMs, res.pct, res.ctrlPct));
            Console.Out.Flush();
        }

        Console.WriteLine();
        Console.WriteLine(string.Format(Inv,
            "MeshMeshCut MEDIAN ({0} completed models): delta={1:+0.0;-0.0}% (min={2:+0.0;-0.0}%, max={3:+0.0;-0.0}%), ctrl={4:+0.0;-0.0}%, FindAllIsect share median={5:F1}% (sink={6})",
            deltas.Count, Median(deltas.ToArray()), deltas.Min(), deltas.Max(), Median(ctrls.ToArray()), Median(isectShares.ToArray()), sink));
        return 0;
    }
}

