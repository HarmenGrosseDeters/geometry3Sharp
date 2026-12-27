// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// Step 4 profiling and A/B benchmark harness: FindNearestHitTriangle, FindAllHitTriangles,
// SegmentParity, and real user MeshRobustRepair (#3369).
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
    sealed class Step4ProfilingTree : DMeshAABBTree3
    {
        readonly double localBoxEps;

        public Step4ProfilingTree(DMesh3 m) : base(m, true)
        {
            localBoxEps = ComputeBoxPadding(
                mesh.TriangleCount == 0 ? Vector3d.Zero : box_centers[root_index],
                mesh.TriangleCount == 0 ? Vector3d.Zero : box_extents[root_index]);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        double BoxRayT(int iBox, Ray3d ray)
        {
            Vector3d c = box_centers[iBox];
            Vector3d e = box_extents[iBox];
            AxisAlignedBox3d box = new AxisAlignedBox3d(ref c, e.x + localBoxEps, e.y + localBoxEps, e.z + localBoxEps);
            return IntrExactBox3.RayAabbMay(ref ray.Origin, ref ray.Direction, ref box, 0, out double ray_t)
                ? ray_t : double.PositiveInfinity;
        }

        // ---- 1. FindNearestHitTriangle ----
        public struct HitTrace
        {
            public int[] TriOffsets;
            public double[] RayT; // NaN = miss, else hit rayt
            public TriCorners[] Corners;
            public long BoxChecks, TriTests;
        }

        public HitTrace RecordNearestHit(Ray3d[] rays)
        {
            int Q = rays.Length;
            var offsets = new int[Q + 1];
            var ts = new List<double>(Q * 16);
            var corners = new List<TriCorners>(Q * 16);
            long boxChecks = 0, triTests = 0;
            for (int q = 0; q < Q; ++q) {
                offsets[q] = ts.Count;
                Ray3d ray = rays[q];
                int refTid = FindNearestHitTriangle(ray);
                double nearT = double.MaxValue;
                int tid = DMesh3.InvalidID;
                Vector3d ld = ExactRayTriangle.LineDirection(ray.Origin, ray.Direction);
                WalkRecordNearestHit(root_index, ref ray, ref ld, ref nearT, ref tid, ts, corners, ref boxChecks, ref triTests);
                if (tid != refTid)
                    throw new InvalidOperationException($"RecordNearestHit mismatch q={q}: {tid} vs {refTid}");
            }
            offsets[Q] = ts.Count;
            return new HitTrace { TriOffsets = offsets, RayT = ts.ToArray(), Corners = corners.ToArray(), BoxChecks = boxChecks, TriTests = triTests };
        }

        void WalkRecordNearestHit(int iBox, ref Ray3d ray, ref Vector3d ld, ref double fNearestT, ref int tID,
            List<double> ts, List<TriCorners> corners, ref long boxChecks, ref long triTests)
        {
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int num_tris = index_list[idx];
                Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
                for (int i = 1; i <= num_tris; ++i) {
                    int ti = index_list[idx + i];
                    mesh.GetTriVertices(ti, ref v0, ref v1, ref v2);
                    bool hit = IntrRay3Triangle3.Intersects(ref ray, ref ld, ref v0, ref v1, ref v2, out double rayt);
                    ts.Add(hit ? rayt : double.NaN);
                    corners.Add(new TriCorners { V0 = v0, V1 = v1, V2 = v2, TriID = ti });
                    triTests++;
                    if (hit && (rayt < fNearestT || (rayt == fNearestT && ti < tID))) {
                        fNearestT = rayt; tID = ti;
                    }
                }
            } else {
                double e = MathUtil.ZeroTolerancef;
                int iChild1 = index_list[idx];
                if (iChild1 < 0) {
                    iChild1 = (-iChild1) - 1;
                    boxChecks++;
                    if (BoxRayT(iChild1, ray) <= fNearestT + e)
                        WalkRecordNearestHit(iChild1, ref ray, ref ld, ref fNearestT, ref tID, ts, corners, ref boxChecks, ref triTests);
                } else {
                    iChild1 = iChild1 - 1;
                    int iChild2 = index_list[idx + 1] - 1;
                    boxChecks += 2;
                    double t1 = BoxRayT(iChild1, ray), t2 = BoxRayT(iChild2, ray);
                    if (t1 < t2) {
                        if (t1 <= fNearestT + e) {
                            WalkRecordNearestHit(iChild1, ref ray, ref ld, ref fNearestT, ref tID, ts, corners, ref boxChecks, ref triTests);
                            if (t2 <= fNearestT + e)
                                WalkRecordNearestHit(iChild2, ref ray, ref ld, ref fNearestT, ref tID, ts, corners, ref boxChecks, ref triTests);
                        }
                    } else {
                        if (t2 <= fNearestT + e) {
                            WalkRecordNearestHit(iChild2, ref ray, ref ld, ref fNearestT, ref tID, ts, corners, ref boxChecks, ref triTests);
                            if (t1 <= fNearestT + e)
                                WalkRecordNearestHit(iChild1, ref ray, ref ld, ref fNearestT, ref tID, ts, corners, ref boxChecks, ref triTests);
                        }
                    }
                }
            }
        }

        public double WalkNearestHitBoxesAndRead(Ray3d[] rays, double[] recT, out double sink)
        {
            int cursor = 0; double acc = 0;
            var sw = Stopwatch.StartNew();
            for (int q = 0; q < rays.Length; ++q) {
                Ray3d ray = rays[q];
                double nearT = double.MaxValue; int tid = DMesh3.InvalidID;
                WalkNearestHitBRRec(root_index, ref ray, ref nearT, ref tid, recT, ref cursor, ref acc);
                acc += tid;
            }
            sw.Stop();
            if (cursor != recT.Length) throw new InvalidOperationException($"HitBR cursor {cursor} != {recT.Length}");
            sink = acc; return sw.Elapsed.TotalMilliseconds;
        }

        void WalkNearestHitBRRec(int iBox, ref Ray3d ray, ref double fNearestT, ref int tID,
            double[] recT, ref int cursor, ref double acc)
        {
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int num_tris = index_list[idx];
                Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
                for (int i = 1; i <= num_tris; ++i) {
                    int ti = index_list[idx + i];
                    mesh.GetTriVertices(ti, ref v0, ref v1, ref v2);
                    acc += v0.x + v1.y + v2.z;
                    double rayt = recT[cursor++];
                    if (!double.IsNaN(rayt) && (rayt < fNearestT || (rayt == fNearestT && ti < tID))) {
                        fNearestT = rayt; tID = ti;
                    }
                }
            } else {
                double e = MathUtil.ZeroTolerancef;
                int iChild1 = index_list[idx];
                if (iChild1 < 0) {
                    iChild1 = (-iChild1) - 1;
                    if (BoxRayT(iChild1, ray) <= fNearestT + e)
                        WalkNearestHitBRRec(iChild1, ref ray, ref fNearestT, ref tID, recT, ref cursor, ref acc);
                } else {
                    iChild1 = iChild1 - 1;
                    int iChild2 = index_list[idx + 1] - 1;
                    double t1 = BoxRayT(iChild1, ray), t2 = BoxRayT(iChild2, ray);
                    if (t1 < t2) {
                        if (t1 <= fNearestT + e) {
                            WalkNearestHitBRRec(iChild1, ref ray, ref fNearestT, ref tID, recT, ref cursor, ref acc);
                            if (t2 <= fNearestT + e)
                                WalkNearestHitBRRec(iChild2, ref ray, ref fNearestT, ref tID, recT, ref cursor, ref acc);
                        }
                    } else {
                        if (t2 <= fNearestT + e) {
                            WalkNearestHitBRRec(iChild2, ref ray, ref fNearestT, ref tID, recT, ref cursor, ref acc);
                            if (t1 <= fNearestT + e)
                                WalkNearestHitBRRec(iChild1, ref ray, ref fNearestT, ref tID, recT, ref cursor, ref acc);
                        }
                    }
                }
            }
        }

        public static double ReplayNearestHitKernelOnly(Ray3d[] rays, int[] offsets, TriCorners[] corners, out double sink)
        {
            double acc = 0;
            var sw = Stopwatch.StartNew();
            for (int q = 0; q < rays.Length; ++q) {
                Ray3d ray = rays[q];
                Vector3d ld = ExactRayTriangle.LineDirection(ray.Origin, ray.Direction);
                double nearT = double.MaxValue; int tid = DMesh3.InvalidID;
                int start = offsets[q], end = offsets[q + 1];
                for (int k = start; k < end; ++k) {
                    ref TriCorners c = ref corners[k];
                    if (IntrRay3Triangle3.Intersects(ref ray, ref ld, ref c.V0, ref c.V1, ref c.V2, out double rt)) {
                        if (rt < nearT || (rt == nearT && c.TriID < tid)) { nearT = rt; tid = c.TriID; }
                    }
                }
                acc += tid;
            }
            sw.Stop(); sink = acc; return sw.Elapsed.TotalMilliseconds;
        }

        // ---- 2. FindAllHitTriangles ----
        public HitTrace RecordAllHits(Ray3d[] rays)
        {
            int Q = rays.Length;
            var offsets = new int[Q + 1];
            var ts = new List<double>(Q * 32);
            var corners = new List<TriCorners>(Q * 32);
            long boxChecks = 0, triTests = 0;
            var hitsRef = new List<int>(16);
            var hitsRec = new List<int>(16);
            for (int q = 0; q < Q; ++q) {
                offsets[q] = ts.Count;
                Ray3d ray = rays[q];
                hitsRef.Clear(); hitsRec.Clear();
                int refCount = FindAllHitTriangles(ray, hitsRef);
                Vector3d ld = ExactRayTriangle.LineDirection(ray.Origin, ray.Direction);
                int gotCount = WalkRecordAllHits(root_index, hitsRec, ref ray, ref ld, double.MaxValue, ts, corners, ref boxChecks, ref triTests);
                if (gotCount != refCount || !hitsRef.SequenceEqual(hitsRec))
                    throw new InvalidOperationException($"RecordAllHits mismatch q={q}: {gotCount} vs {refCount}");
            }
            offsets[Q] = ts.Count;
            return new HitTrace { TriOffsets = offsets, RayT = ts.ToArray(), Corners = corners.ToArray(), BoxChecks = boxChecks, TriTests = triTests };
        }

        int WalkRecordAllHits(int iBox, List<int> hits, ref Ray3d ray, ref Vector3d ld, double maxDist,
            List<double> ts, List<TriCorners> corners, ref long boxChecks, ref long triTests)
        {
            int count = 0;
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int num_tris = index_list[idx];
                Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
                for (int i = 1; i <= num_tris; ++i) {
                    int ti = index_list[idx + i];
                    mesh.GetTriVertices(ti, ref v0, ref v1, ref v2);
                    bool hit = IntrRay3Triangle3.Intersects(ref ray, ref ld, ref v0, ref v1, ref v2, out double rt) && rt < maxDist;
                    ts.Add(hit ? rt : double.NaN);
                    corners.Add(new TriCorners { V0 = v0, V1 = v1, V2 = v2, TriID = ti });
                    triTests++;
                    if (hit) { hits?.Add(ti); count++; }
                }
            } else {
                double e = MathUtil.ZeroTolerancef;
                int iChild1 = index_list[idx];
                if (iChild1 < 0) {
                    iChild1 = (-iChild1) - 1;
                    boxChecks++;
                    if (BoxRayT(iChild1, ray) <= maxDist + e)
                        count += WalkRecordAllHits(iChild1, hits, ref ray, ref ld, maxDist, ts, corners, ref boxChecks, ref triTests);
                } else {
                    iChild1 = iChild1 - 1;
                    int iChild2 = index_list[idx + 1] - 1;
                    boxChecks += 2;
                    if (BoxRayT(iChild1, ray) <= maxDist + e)
                        count += WalkRecordAllHits(iChild1, hits, ref ray, ref ld, maxDist, ts, corners, ref boxChecks, ref triTests);
                    if (BoxRayT(iChild2, ray) <= maxDist + e)
                        count += WalkRecordAllHits(iChild2, hits, ref ray, ref ld, maxDist, ts, corners, ref boxChecks, ref triTests);
                }
            }
            return count;
        }

        public double WalkAllHitsBoxesAndRead(Ray3d[] rays, double[] recT, out double sink)
        {
            int cursor = 0; double acc = 0;
            var sw = Stopwatch.StartNew();
            for (int q = 0; q < rays.Length; ++q) {
                Ray3d ray = rays[q];
                acc += WalkAllHitsBRRec(root_index, ref ray, double.MaxValue, recT, ref cursor, ref acc);
            }
            sw.Stop();
            if (cursor != recT.Length) throw new InvalidOperationException($"AllHitsBR cursor {cursor} != {recT.Length}");
            sink = acc; return sw.Elapsed.TotalMilliseconds;
        }

        int WalkAllHitsBRRec(int iBox, ref Ray3d ray, double maxDist, double[] recT, ref int cursor, ref double acc)
        {
            int count = 0;
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int num_tris = index_list[idx];
                Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
                for (int i = 1; i <= num_tris; ++i) {
                    int ti = index_list[idx + i];
                    mesh.GetTriVertices(ti, ref v0, ref v1, ref v2);
                    acc += v0.x + v1.y + v2.z;
                    if (!double.IsNaN(recT[cursor++])) count++;
                }
            } else {
                double e = MathUtil.ZeroTolerancef;
                int iChild1 = index_list[idx];
                if (iChild1 < 0) {
                    iChild1 = (-iChild1) - 1;
                    if (BoxRayT(iChild1, ray) <= maxDist + e)
                        count += WalkAllHitsBRRec(iChild1, ref ray, maxDist, recT, ref cursor, ref acc);
                } else {
                    iChild1 = iChild1 - 1;
                    int iChild2 = index_list[idx + 1] - 1;
                    if (BoxRayT(iChild1, ray) <= maxDist + e)
                        count += WalkAllHitsBRRec(iChild1, ref ray, maxDist, recT, ref cursor, ref acc);
                    if (BoxRayT(iChild2, ray) <= maxDist + e)
                        count += WalkAllHitsBRRec(iChild2, ref ray, maxDist, recT, ref cursor, ref acc);
                }
            }
            return count;
        }

        public static double ReplayAllHitsKernelOnly(Ray3d[] rays, int[] offsets, TriCorners[] corners, out double sink)
        {
            double acc = 0;
            var sw = Stopwatch.StartNew();
            for (int q = 0; q < rays.Length; ++q) {
                Ray3d ray = rays[q];
                Vector3d ld = ExactRayTriangle.LineDirection(ray.Origin, ray.Direction);
                int count = 0;
                int start = offsets[q], end = offsets[q + 1];
                for (int k = start; k < end; ++k) {
                    ref TriCorners c = ref corners[k];
                    if (IntrRay3Triangle3.Intersects(ref ray, ref ld, ref c.V0, ref c.V1, ref c.V2, out double rt) && rt < double.MaxValue)
                        count++;
                }
                acc += count;
            }
            sw.Stop(); sink = acc; return sw.Elapsed.TotalMilliseconds;
        }

        // ---- 3. SegmentParity ----
        public struct SegTrace
        {
            public int[] TriOffsets;
            public sbyte[] Outcomes; // 0=miss, 1=hit, -1=undecided
            public TriCorners[] Corners;
            public long BoxChecks, TriTests;
        }

        public SegTrace RecordSegParity(Ray3d[] rays, double length)
        {
            int Q = rays.Length;
            var offsets = new int[Q + 1];
            var outcomes = new List<sbyte>(Q * 16);
            var corners = new List<TriCorners>(Q * 16);
            long boxChecks = 0, triTests = 0;
            for (int q = 0; q < Q; ++q) {
                offsets[q] = outcomes.Count;
                Ray3d ray = rays[q];
                int refP = SegmentParity(ray.Origin, ray.Direction, length);
                Vector3d ld = ExactRayTriangle.LineDirection(ray.Origin, ray.Direction);
                int gotH = WalkRecordSeg(root_index, ref ray, ref ld, length, outcomes, corners, ref boxChecks, ref triTests);
                int gotP = gotH < 0 ? -1 : (gotH & 1);
                if (gotP != refP)
                    throw new InvalidOperationException($"RecordSegParity mismatch q={q}: {gotP} vs {refP}");
            }
            offsets[Q] = outcomes.Count;
            return new SegTrace { TriOffsets = offsets, Outcomes = outcomes.ToArray(), Corners = corners.ToArray(), BoxChecks = boxChecks, TriTests = triTests };
        }

        int WalkRecordSeg(int iBox, ref Ray3d ray, ref Vector3d ld, double length,
            List<sbyte> outcomes, List<TriCorners> corners, ref long boxChecks, ref long triTests)
        {
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int hits = 0;
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                for (int i = 1; i <= index_list[idx]; ++i) {
                    int ti = index_list[idx + i];
                    mesh.GetTriVertices(ti, ref a, ref b, ref c);
                    corners.Add(new TriCorners { V0 = a, V1 = b, V2 = c, TriID = ti });
                    triTests++;
                    if (ExactRayTriangle.RayHitPerturbedDirection(ray.Origin, ld, a, b, c) == ExactRayTriangle.Miss) {
                        outcomes.Add(0); continue;
                    }
                    Vector3d n = (b - a).Cross(c - a);
                    double along = n.Dot(ray.Direction);
                    if (!(Math.Abs(along) > 1e-4 * n.Length)) { outcomes.Add(-1); return -1; }
                    if (n.Dot(a - ray.Origin) / along < length) { outcomes.Add(1); hits++; } else outcomes.Add(0);
                }
                return hits;
            }
            double reach = length + MathUtil.ZeroTolerancef;
            int child = index_list[idx];
            if (child < 0) {
                child = (-child) - 1;
                boxChecks++;
                return BoxRayT(child, ray) <= reach ? WalkRecordSeg(child, ref ray, ref ld, length, outcomes, corners, ref boxChecks, ref triTests) : 0;
            }
            int sum = 0;
            for (int k = 0; k < 2; ++k) {
                child = index_list[idx + k] - 1;
                boxChecks++;
                if (!(BoxRayT(child, ray) <= reach)) continue;
                int hits = WalkRecordSeg(child, ref ray, ref ld, length, outcomes, corners, ref boxChecks, ref triTests);
                if (hits < 0) return -1;
                sum += hits;
            }
            return sum;
        }

        public double WalkSegBoxesAndRead(Ray3d[] rays, double length, sbyte[] recOut, out double sink)
        {
            int cursor = 0; double acc = 0;
            var sw = Stopwatch.StartNew();
            for (int q = 0; q < rays.Length; ++q) {
                Ray3d ray = rays[q];
                acc += WalkSegBRRec(root_index, ref ray, length, recOut, ref cursor, ref acc);
            }
            sw.Stop();
            if (cursor != recOut.Length) throw new InvalidOperationException($"SegBR cursor {cursor} != {recOut.Length}");
            sink = acc; return sw.Elapsed.TotalMilliseconds;
        }

        int WalkSegBRRec(int iBox, ref Ray3d ray, double length, sbyte[] recOut, ref int cursor, ref double acc)
        {
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int hits = 0;
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                for (int i = 1; i <= index_list[idx]; ++i) {
                    mesh.GetTriVertices(index_list[idx + i], ref a, ref b, ref c);
                    acc += a.x + b.y + c.z;
                    sbyte o = recOut[cursor++];
                    if (o < 0) return -1;
                    if (o > 0) hits++;
                }
                return hits;
            }
            double reach = length + MathUtil.ZeroTolerancef;
            int child = index_list[idx];
            if (child < 0) {
                child = (-child) - 1;
                return BoxRayT(child, ray) <= reach ? WalkSegBRRec(child, ref ray, length, recOut, ref cursor, ref acc) : 0;
            }
            int sum = 0;
            for (int k = 0; k < 2; ++k) {
                child = index_list[idx + k] - 1;
                if (!(BoxRayT(child, ray) <= reach)) continue;
                int hits = WalkSegBRRec(child, ref ray, length, recOut, ref cursor, ref acc);
                if (hits < 0) return -1;
                sum += hits;
            }
            return sum;
        }

        public static double ReplaySegKernelOnly(Ray3d[] rays, double length, int[] offsets, TriCorners[] corners, out double sink)
        {
            double acc = 0;
            var sw = Stopwatch.StartNew();
            for (int q = 0; q < rays.Length; ++q) {
                Ray3d ray = rays[q];
                Vector3d ld = ExactRayTriangle.LineDirection(ray.Origin, ray.Direction);
                int hits = 0;
                int start = offsets[q], end = offsets[q + 1];
                for (int k = start; k < end; ++k) {
                    ref TriCorners c = ref corners[k];
                    if (ExactRayTriangle.RayHitPerturbedDirection(ray.Origin, ld, c.V0, c.V1, c.V2) == ExactRayTriangle.Miss) continue;
                    Vector3d n = (c.V1 - c.V0).Cross(c.V2 - c.V0);
                    double along = n.Dot(ray.Direction);
                    if (!(Math.Abs(along) > 1e-4 * n.Length)) { hits = -1; break; }
                    if (n.Dot(c.V0 - ray.Origin) / along < length) hits++;
                }
                acc += hits;
            }
            sw.Stop(); sink = acc; return sw.Elapsed.TotalMilliseconds;
        }
    }

    static (Ray3d[] hit, Ray3d[] inside, Ray3d[] grazing, double segLen) GenerateRays(DMesh3 mesh, DMeshAABBTree3 tree, int count, int seed)
    {
        var rng = new Random(seed);
        int[] tris = mesh.TriangleIndices().ToArray();
        AxisAlignedBox3d box = mesh.CachedBounds;
        double diag = box.DiagonalLength;
        Vector3d center = box.Center;

        Vector3d RandUnit()
        {
            while (true) {
                double x = 2 * rng.NextDouble() - 1, y = 2 * rng.NextDouble() - 1, z = 2 * rng.NextDouble() - 1;
                double l2 = x * x + y * y + z * z;
                if (l2 > 1e-6 && l2 <= 1.0) {
                    double inv = 1.0 / Math.Sqrt(l2);
                    return new Vector3d(x * inv, y * inv, z * inv);
                }
            }
        }

        // 1. Exterior rays aimed at random triangle surface points
        var hit = new Ray3d[count];
        Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
        for (int i = 0; i < count; ++i) {
            int ti = tris[rng.Next(tris.Length)];
            mesh.GetTriVertices(ti, ref v0, ref v1, ref v2);
            double r1 = Math.Sqrt(rng.NextDouble()), r2 = rng.NextDouble();
            Vector3d target = (1 - r1) * v0 + (r1 * (1 - r2)) * v1 + (r1 * r2) * v2;
            Vector3d origin = center + (1.2 + 0.8 * rng.NextDouble()) * diag * RandUnit();
            Vector3d dir = (target - origin).Normalized;
            hit[i] = new Ray3d(origin, dir, true);
        }

        // 2. Interior origins with random directions
        var (_, ptsInside, _) = GenerateQueries(mesh, tree, count, seed + 13);
        var inside = new Ray3d[count];
        for (int i = 0; i < count; ++i)
            inside[i] = new Ray3d(ptsInside[i], RandUnit(), true);

        // 3. Exterior grazing / miss rays crossing bounding sphere
        var grazing = new Ray3d[count];
        for (int i = 0; i < count; ++i) {
            Vector3d origin = center + (1.1 + 0.5 * rng.NextDouble()) * diag * RandUnit();
            Vector3d aim = center + (0.65 * diag) * RandUnit();
            Vector3d dir = (aim - origin).Normalized;
            grazing[i] = new Ray3d(origin, dir, true);
        }

        return (hit, inside, grazing, 1.5 * diag);
    }

    static int RunProfileStep4(string dataDir, int qCount, int rounds)
    {
        var models = LoadSelection(dataDir);
        Console.WriteLine($"# Step 4 Profile: boxes+read share for FindNearestHitTriangle, FindAllHitTriangles, SegmentParity ({models.Count} Thingi10K models, Q={qCount}, rounds={rounds}, 1T)");
        Console.WriteLine("| model | tris | dist | Hit total us | Hit boxes+read% | Hit kern% | All total us | All boxes+read% | All kern% | Seg total us | Seg boxes+read% | Seg kern% |");
        Console.WriteLine("|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|");
        Console.Out.Flush();

        var hBR = new List<double>(); var hK = new List<double>();
        var aBR = new List<double>(); var aK = new List<double>();
        var sBR = new List<double>(); var sK = new List<double>();
        double sink = 0;

        for (int mi = 0; mi < models.Count; ++mi) {
            var (id, path, _) = models[mi];
            DMesh3 mesh = StandardMeshReader.ReadMesh(path);
            var tree = new Step4ProfilingTree(mesh);
            var (rHit, rInside, rGrazing, segLen) = GenerateRays(mesh, tree, qCount, 20261227 + mi * 29);

            foreach (var (label, rays) in new[] { ("hit", rHit), ("inside", rInside), ("grazing", rGrazing) }) {
                var trH = tree.RecordNearestHit(rays);
                var trA = tree.RecordAllHits(rays);
                var trS = tree.RecordSegParity(rays, segLen);

                // Warmup (>= 100 calls)
                for (int w = 0; w < 200; ++w) {
                    Ray3d r = rays[w % rays.Length];
                    sink += tree.FindNearestHitTriangle(r) + tree.FindAllHitTriangles(r) + tree.SegmentParity(r.Origin, r.Direction, segLen);
                }
                tree.WalkNearestHitBoxesAndRead(rays, trH.RayT, out _);
                Step4ProfilingTree.ReplayNearestHitKernelOnly(rays, trH.TriOffsets, trH.Corners, out _);
                tree.WalkAllHitsBoxesAndRead(rays, trA.RayT, out _);
                Step4ProfilingTree.ReplayAllHitsKernelOnly(rays, trA.TriOffsets, trA.Corners, out _);
                tree.WalkSegBoxesAndRead(rays, segLen, trS.Outcomes, out _);
                Step4ProfilingTree.ReplaySegKernelOnly(rays, segLen, trS.TriOffsets, trS.Corners, out _);

                double[] ht = new double[rounds], hbr = new double[rounds], hk = new double[rounds];
                double[] at = new double[rounds], abr = new double[rounds], ak = new double[rounds];
                double[] st = new double[rounds], sbr = new double[rounds], sk = new double[rounds];

                for (int r = 0; r < rounds; ++r) {
                    var sw = Stopwatch.StartNew();
                    long s0 = 0;
                    for (int q = 0; q < rays.Length; ++q) s0 += tree.FindNearestHitTriangle(rays[q]);
                    sw.Stop(); sink += s0; ht[r] = sw.Elapsed.TotalMilliseconds;
                    hbr[r] = tree.WalkNearestHitBoxesAndRead(rays, trH.RayT, out double sh1); sink += sh1;
                    hk[r] = Step4ProfilingTree.ReplayNearestHitKernelOnly(rays, trH.TriOffsets, trH.Corners, out double sh2); sink += sh2;

                    sw.Restart(); s0 = 0;
                    for (int q = 0; q < rays.Length; ++q) s0 += tree.FindAllHitTriangles(rays[q]);
                    sw.Stop(); sink += s0; at[r] = sw.Elapsed.TotalMilliseconds;
                    abr[r] = tree.WalkAllHitsBoxesAndRead(rays, trA.RayT, out double sa1); sink += sa1;
                    ak[r] = Step4ProfilingTree.ReplayAllHitsKernelOnly(rays, trA.TriOffsets, trA.Corners, out double sa2); sink += sa2;

                    sw.Restart(); s0 = 0;
                    for (int q = 0; q < rays.Length; ++q) s0 += tree.SegmentParity(rays[q].Origin, rays[q].Direction, segLen);
                    sw.Stop(); sink += s0; st[r] = sw.Elapsed.TotalMilliseconds;
                    sbr[r] = tree.WalkSegBoxesAndRead(rays, segLen, trS.Outcomes, out double ss1); sink += ss1;
                    sk[r] = Step4ProfilingTree.ReplaySegKernelOnly(rays, segLen, trS.TriOffsets, trS.Corners, out double ss2); sink += ss2;
                }

                double mht = Median(ht), mhbr = 100.0 * Median(hbr) / mht, mhk = 100.0 * Median(hk) / mht;
                double mat = Median(at), mabr = 100.0 * Median(abr) / mat, mak = 100.0 * Median(ak) / mat;
                double mst = Median(st), msbr = 100.0 * Median(sbr) / mst, msk = 100.0 * Median(sk) / mst;

                hBR.Add(mhbr); hK.Add(mhk);
                aBR.Add(mabr); aK.Add(mak);
                sBR.Add(msbr); sK.Add(msk);

                Console.WriteLine(string.Format(Inv,
                    "| {0} | {1} | {2} | {3:F2} | {4:F1}% | {5:F1}% | {6:F2} | {7:F1}% | {8:F1}% | {9:F2} | {10:F1}% | {11:F1}% |",
                    id, mesh.TriangleCount, label,
                    mht * 1000.0 / rays.Length, mhbr, mhk,
                    mat * 1000.0 / rays.Length, mabr, mak,
                    mst * 1000.0 / rays.Length, msbr, msk));
                Console.Out.Flush();
            }
        }

        Console.WriteLine();
        Console.WriteLine(string.Format(Inv,
            "STEP 4 PROFILE MEDIANS (30 model*dist cases): FindNearestHitTriangle boxes+read={0:F1}% (kern={1:F1}%); FindAllHitTriangles boxes+read={2:F1}% (kern={3:F1}%); SegmentParity boxes+read={4:F1}% (kern={5:F1}%) (sink={6:G3})",
            Median(hBR.ToArray()), Median(hK.ToArray()),
            Median(aBR.ToArray()), Median(aK.ToArray()),
            Median(sBR.ToArray()), Median(sK.ToArray()), sink));
        return 0;
    }

    static double RunHitBatch(DMeshAABBTree3 tree, Ray3d[] rays, int threads, out long hash)
    {
        var sw = Stopwatch.StartNew();
        long h = 0;
        if (threads <= 1) {
            for (int i = 0; i < rays.Length; ++i)
                h ^= ((long)tree.FindNearestHitTriangle(rays[i]) * 1000003L) ^ i;
        } else {
            var partials = new long[threads]; int len = rays.Length;
            Parallel.For(0, threads, new ParallelOptions { MaxDegreeOfParallelism = threads }, t => {
                int s = (int)((long)len * t / threads), e = (int)((long)len * (t + 1) / threads);
                long lh = 0;
                for (int i = s; i < e; ++i)
                    lh ^= ((long)tree.FindNearestHitTriangle(rays[i]) * 1000003L) ^ i;
                partials[t] = lh;
            });
            for (int t = 0; t < threads; ++t) h ^= partials[t];
        }
        sw.Stop(); hash = h; return sw.Elapsed.TotalMilliseconds;
    }

    static double RunAllHitsBatch(DMeshAABBTree3 tree, Ray3d[] rays, int threads, out long hash)
    {
        var sw = Stopwatch.StartNew();
        long h = 0;
        if (threads <= 1) {
            var list = new List<int>(16);
            for (int i = 0; i < rays.Length; ++i) {
                list.Clear();
                int n = tree.FindAllHitTriangles(rays[i], list);
                long lh = n;
                for (int k = 0; k < list.Count; ++k) lh = lh * 31L + list[k];
                h ^= (lh * 1000003L) ^ i;
            }
        } else {
            var partials = new long[threads]; int len = rays.Length;
            Parallel.For(0, threads, new ParallelOptions { MaxDegreeOfParallelism = threads }, t => {
                int s = (int)((long)len * t / threads), e = (int)((long)len * (t + 1) / threads);
                var list = new List<int>(16);
                long th = 0;
                for (int i = s; i < e; ++i) {
                    list.Clear();
                    int n = tree.FindAllHitTriangles(rays[i], list);
                    long lh = n;
                    for (int k = 0; k < list.Count; ++k) lh = lh * 31L + list[k];
                    th ^= (lh * 1000003L) ^ i;
                }
                partials[t] = th;
            });
            for (int t = 0; t < threads; ++t) h ^= partials[t];
        }
        sw.Stop(); hash = h; return sw.Elapsed.TotalMilliseconds;
    }

    static double RunSegBatch(DMeshAABBTree3 tree, Ray3d[] rays, double segLen, int threads, out long hash)
    {
        var sw = Stopwatch.StartNew();
        long h = 0;
        if (threads <= 1) {
            for (int i = 0; i < rays.Length; ++i)
                h ^= ((long)(tree.SegmentParity(rays[i].Origin, rays[i].Direction, segLen) + 2) * 1000003L) ^ i;
        } else {
            var partials = new long[threads]; int len = rays.Length;
            Parallel.For(0, threads, new ParallelOptions { MaxDegreeOfParallelism = threads }, t => {
                int s = (int)((long)len * t / threads), e = (int)((long)len * (t + 1) / threads);
                long lh = 0;
                for (int i = s; i < e; ++i)
                    lh ^= ((long)(tree.SegmentParity(rays[i].Origin, rays[i].Direction, segLen) + 2) * 1000003L) ^ i;
                partials[t] = lh;
            });
            for (int t = 0; t < threads; ++t) h ^= partials[t];
        }
        sw.Stop(); hash = h; return sw.Elapsed.TotalMilliseconds;
    }

    static (double medA, double medB, double pct) InterleavedStep4(DMeshAABBTree3 treeA, DMeshAABBTree3 treeB,
        Func<DMeshAABBTree3, (double ms, long hash)> run, int rounds, ref long sink)
    {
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
            if (hA != hB) throw new InvalidOperationException("Step 4 interleaved hash mismatch!");
            sink ^= hA;
        }
        double mA = Median(tA), mB = Median(tB);
        return (mA, mB, 100.0 * (mB - mA) / mA);
    }

    static int RunBenchStep4(string dataDir, int qCount, int rounds)
    {
        int halfCores = Math.Max(1, Environment.ProcessorCount / 2);
        var models = LoadSelection(dataDir);
        long sink = 0, verified = 0;

        Console.WriteLine($"# Step 4 Benchmark: FindNearestHitTriangle, FindAllHitTriangles, SegmentParity ({models.Count} Thingi10K models, Q={qCount}, rounds={rounds}, 1T and {halfCores}T)");
        Console.WriteLine($"| model | tris | dist | Hit 1T | Hit ctrl | Hit {halfCores}T | All 1T | All ctrl | All {halfCores}T | Seg 1T | Seg ctrl | Seg {halfCores}T |");
        Console.WriteLine("|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|");
        Console.Out.Flush();

        var h1 = new List<double>(); var h1c = new List<double>(); var hN = new List<double>();
        var a1 = new List<double>(); var a1c = new List<double>(); var aN = new List<double>();
        var s1 = new List<double>(); var s1c = new List<double>(); var sN = new List<double>();
        var allCells = new List<(string key, double pct)>();

        var lOld = new List<int>(16);
        var lNew = new List<int>(16);

        for (int mi = 0; mi < models.Count; ++mi) {
            var (id, path, _) = models[mi];
            DMesh3 mesh = StandardMeshReader.ReadMesh(path);

            var treeOld1 = new DMeshAABBTree3(mesh, true) { UseFlatNearest = false };
            var treeOld2 = new DMeshAABBTree3(mesh, true) { UseFlatNearest = false };
            var treeNew = new DMeshAABBTree3(mesh, true) { UseFlatNearest = true };
            treeNew.EnsureFlatNearestBuilt();

            var (rHit, rInside, rGrazing, segLen) = GenerateRays(mesh, treeOld1, qCount, 20261227 + mi * 29);

            // Bit-for-bit verification across every ray and all 3 methods (incl. exact hitTriangles list order)
            foreach (var rays in new[] { rHit, rInside, rGrazing }) {
                for (int q = 0; q < rays.Length; ++q) {
                    int t1 = treeOld1.FindNearestHitTriangle(rays[q]);
                    int t2 = treeNew.FindNearestHitTriangle(rays[q]);
                    if (t1 != t2) throw new InvalidOperationException($"Hit mismatch {id} q={q}: {t1} vs {t2}");

                    lOld.Clear(); lNew.Clear();
                    int c1 = treeOld1.FindAllHitTriangles(rays[q], lOld);
                    int c2 = treeNew.FindAllHitTriangles(rays[q], lNew);
                    if (c1 != c2 || !lOld.SequenceEqual(lNew))
                        throw new InvalidOperationException($"AllHits mismatch {id} q={q}: {c1} vs {c2}");

                    int p1 = treeOld1.SegmentParity(rays[q].Origin, rays[q].Direction, segLen);
                    int p2 = treeNew.SegmentParity(rays[q].Origin, rays[q].Direction, segLen);
                    if (p1 != p2) throw new InvalidOperationException($"SegParity mismatch {id} q={q}: {p1} vs {p2}");
                    verified += 3;
                }
            }

            foreach (var (label, rays) in new[] { ("hit", rHit), ("inside", rInside), ("grazing", rGrazing) }) {
                var rh1 = InterleavedStep4(treeOld1, treeNew, t => (RunHitBatch(t, rays, 1, out long h), h), rounds, ref sink);
                var ch1 = InterleavedStep4(treeOld1, treeOld2, t => (RunHitBatch(t, rays, 1, out long h), h), rounds, ref sink);
                var rhN = InterleavedStep4(treeOld1, treeNew, t => (RunHitBatch(t, rays, halfCores, out long h), h), rounds, ref sink);

                var ra1 = InterleavedStep4(treeOld1, treeNew, t => (RunAllHitsBatch(t, rays, 1, out long h), h), rounds, ref sink);
                var ca1 = InterleavedStep4(treeOld1, treeOld2, t => (RunAllHitsBatch(t, rays, 1, out long h), h), rounds, ref sink);
                var raN = InterleavedStep4(treeOld1, treeNew, t => (RunAllHitsBatch(t, rays, halfCores, out long h), h), rounds, ref sink);

                var rs1 = InterleavedStep4(treeOld1, treeNew, t => (RunSegBatch(t, rays, segLen, 1, out long h), h), rounds, ref sink);
                var cs1 = InterleavedStep4(treeOld1, treeOld2, t => (RunSegBatch(t, rays, segLen, 1, out long h), h), rounds, ref sink);
                var rsN = InterleavedStep4(treeOld1, treeNew, t => (RunSegBatch(t, rays, segLen, halfCores, out long h), h), rounds, ref sink);

                h1.Add(rh1.pct); h1c.Add(ch1.pct); hN.Add(rhN.pct);
                a1.Add(ra1.pct); a1c.Add(ca1.pct); aN.Add(raN.pct);
                s1.Add(rs1.pct); s1c.Add(cs1.pct); sN.Add(rsN.pct);

                allCells.Add(($"{id}/{label}/Hit-1T", rh1.pct)); allCells.Add(($"{id}/{label}/Hit-{halfCores}T", rhN.pct));
                allCells.Add(($"{id}/{label}/All-1T", ra1.pct)); allCells.Add(($"{id}/{label}/All-{halfCores}T", raN.pct));
                allCells.Add(($"{id}/{label}/Seg-1T", rs1.pct)); allCells.Add(($"{id}/{label}/Seg-{halfCores}T", rsN.pct));

                Console.WriteLine(string.Format(Inv,
                    "| {0} | {1} | {2} | {3:+0.0;-0.0}% | {4:+0.0;-0.0}% | {5:+0.0;-0.0}% | {6:+0.0;-0.0}% | {7:+0.0;-0.0}% | {8:+0.0;-0.0}% | {9:+0.0;-0.0}% | {10:+0.0;-0.0}% | {11:+0.0;-0.0}% |",
                    id, mesh.TriangleCount, label,
                    rh1.pct, ch1.pct, rhN.pct,
                    ra1.pct, ca1.pct, raN.pct,
                    rs1.pct, cs1.pct, rsN.pct));
                Console.Out.Flush();
            }
        }

        var worst = allCells.OrderByDescending(x => x.pct).First();
        var best = allCells.OrderBy(x => x.pct).First();
        Console.WriteLine();
        Console.WriteLine(string.Format(Inv,
            "STEP 4 BARE MEDIANS ({0:N0} bit-verified queries): Hit 1T={1:+0.0;-0.0}% (ctrl {2:+0.0;-0.0}%) / {3}T={4:+0.0;-0.0}%; All 1T={5:+0.0;-0.0}% (ctrl {6:+0.0;-0.0}%) / {3}T={7:+0.0;-0.0}%; Seg 1T={8:+0.0;-0.0}% (ctrl {9:+0.0;-0.0}%) / {3}T={10:+0.0;-0.0}%",
            verified, Median(h1.ToArray()), Median(h1c.ToArray()), halfCores, Median(hN.ToArray()),
            Median(a1.ToArray()), Median(a1c.ToArray()), Median(aN.ToArray()),
            Median(s1.ToArray()), Median(s1c.ToArray()), Median(sN.ToArray())));
        Console.WriteLine(string.Format(Inv,
            "EXTREMES (180 cells): best={0} ({1:+0.0;-0.0}%), worst={2} ({3:+0.0;-0.0}%) (sink={4})",
            best.key, best.pct, worst.key, worst.pct, sink));
        return 0;
    }

    static DMesh3 MakeDamagedCopyForRepair(DMesh3 mesh)
    {
        DMesh3 copy = new DMesh3(mesh, false, MeshComponents.None);
        // Remove a small cluster of 8 triangles around the highest-X vertex + flip 4 triangles
        // so even clean closed Thingi10K meshes exercise real repair + verification ray/parity queries.
        int bestV = -1; double bestX = double.NegativeInfinity;
        foreach (int v in copy.VertexIndices()) {
            double x = copy.GetVertex(v).x;
            if (x > bestX) { bestX = x; bestV = v; }
        }
        var toDel = new HashSet<int>();
        if (bestV >= 0) {
            var q = new Queue<int>();
            foreach (int t in copy.VtxTrianglesItr(bestV)) { toDel.Add(t); q.Enqueue(t); }
            while (q.Count > 0 && toDel.Count < 8) {
                int cur = q.Dequeue();
                Index3i nbrs = copy.GetTriNeighbourTris(cur);
                for (int k = 0; k < 3 && toDel.Count < 8; ++k)
                    if (nbrs[k] >= 0 && toDel.Add(nbrs[k])) q.Enqueue(nbrs[k]);
            }
        }
        foreach (int t in toDel)
            if (copy.IsTriangle(t)) copy.RemoveTriangle(t, true, false);
        int flipped = 0;
        foreach (int t in copy.TriangleIndices()) {
            if (flipped++ >= 4) break;
            copy.ReverseTriOrientation(t);
        }
        return copy;
    }

    static (double ms, bool ok, string reason, DMesh3 result) RunOneRepair(DMesh3 damaged, bool flat, bool parallel)
    {
        bool prev = DMeshAABBTree3.UseFlatNearestDefault;
        DMeshAABBTree3.UseFlatNearestDefault = flat;
        try {
            DMesh3 work = new DMesh3(damaged, false, MeshComponents.None);
            var rep = new MeshRobustRepair(work);
            var sw = Stopwatch.StartNew();
            bool ok = rep.Apply();
            sw.Stop();
            return (sw.Elapsed.TotalMilliseconds, ok, rep.ResultReason ?? "", rep.Mesh);
        } finally {
            DMeshAABBTree3.UseFlatNearestDefault = prev;
        }
    }

    static int RunUsersRepair(string dataDir, int rounds, bool parallel, List<int> indices)
    {
        var models = LoadSelection(dataDir);
        Console.WriteLine($"# Step 4 Real User: MeshRobustRepair.Apply() whole run (damaged copy: 8-tri hole + 4 flipped, UseParallel={parallel}, models [{string.Join(",", indices)}], rounds={rounds})");
        Console.WriteLine("| model | tris | ok | reason | out tris | old ms | new ms | delta% | ctrl old-vs-old% | bit-equal |");
        Console.WriteLine("|---|---:|---|---|---:|---:|---:|---:|---:|---|");
        Console.Out.Flush();

        var deltas = new List<double>();
        var ctrls = new List<double>();

        foreach (int mi in indices) {
            var (id, path, _) = models[mi];
            DMesh3 orig = StandardMeshReader.ReadMesh(path);
            DMesh3 damaged = MakeDamagedCopyForRepair(orig);

            var wOld = RunOneRepair(damaged, false, parallel);
            var wNew = RunOneRepair(damaged, true, parallel);
            string diff = (wOld.ok != wNew.ok || wOld.reason != wNew.reason)
                ? $"status ({wOld.ok},{wOld.reason}) vs ({wNew.ok},{wNew.reason})"
                : MeshBitDiff(wOld.result, wNew.result);
            if (diff != "")
                throw new InvalidOperationException($"MeshRobustRepair bit mismatch on {id}: {diff}");

            double[] tOld = new double[rounds], tNew = new double[rounds];
            for (int r = 0; r < rounds; ++r) {
                if ((r & 1) == 0) {
                    tOld[r] = RunOneRepair(damaged, false, parallel).ms;
                    tNew[r] = RunOneRepair(damaged, true, parallel).ms;
                } else {
                    tNew[r] = RunOneRepair(damaged, true, parallel).ms;
                    tOld[r] = RunOneRepair(damaged, false, parallel).ms;
                }
            }
            double[] cA = new double[rounds], cB = new double[rounds];
            for (int r = 0; r < rounds; ++r) {
                if ((r & 1) == 0) {
                    cA[r] = RunOneRepair(damaged, false, parallel).ms;
                    cB[r] = RunOneRepair(damaged, false, parallel).ms;
                } else {
                    cB[r] = RunOneRepair(damaged, false, parallel).ms;
                    cA[r] = RunOneRepair(damaged, false, parallel).ms;
                }
            }
            double mOld = Median(tOld), mNew = Median(tNew);
            double pct = 100.0 * (mNew - mOld) / mOld;
            double cpct = 100.0 * (Median(cB) - Median(cA)) / Median(cA);
            deltas.Add(pct); ctrls.Add(cpct);
            Console.WriteLine(string.Format(Inv,
                "| {0} | {1} | {2} | {3} | {4} | {5:F1} | {6:F1} | {7:+0.0;-0.0}% | {8:+0.0;-0.0}% | ok |",
                id, orig.TriangleCount, wOld.ok ? "yes" : "no", string.IsNullOrEmpty(wOld.reason) ? "-" : wOld.reason,
                wOld.result?.TriangleCount ?? 0, mOld, mNew, pct, cpct));
            Console.Out.Flush();
        }
        Console.WriteLine(string.Format(Inv,
            "MeshRobustRepair MEDIAN: delta={0:+0.0;-0.0}% (min={1:+0.0;-0.0}%, max={2:+0.0;-0.0}%), control OLD-vs-OLD median={3:+0.0;-0.0}%",
            Median(deltas.ToArray()), deltas.Min(), deltas.Max(), Median(ctrls.ToArray())));
        return 0;
    }
}
