// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;

// Convex hull: the double-filtered orientation kernel and the face records
namespace g3
{
    public partial class ConvexHull3
    {
        internal sealed class BudgetExceededException : Exception
        {
            public BudgetExceededException(string message) : base(message) { }
        }

        internal interface IHullKernel
        {
            int Count { get; }
            long Orient3dCalls { get; }
            long BigIntCalls { get; }
            bool HasCachedFarthest { get; }
            bool IsPreSorted { get; }
            bool IsBefore(int a, int b);
            void SortCompactVertices(int[] indices, int count, double[] keys);
            Vector3d GetScaled(int p);
            int Orient3d(int a, int b, int c, int d);
            int SelectInitialSimplex(out int i0, out int i1, out int i2, out int i3);
            // The plane of a face and the side of a point against it: the sign of Orient3d(a, b, c, p), counted as one call.
            void MakePlane(int a, int b, int c, out FacePlane plane);
            void MakePlanePts(Vector3d pa, Vector3d pb, Vector3d pc, out FacePlane plane);
            int SidePt(ref FacePlane plane, int a, int b, int c, int p, Vector3d q, out double score);
            // The farthest of the points head, next[head], ... (-1 ends), all of them strictly outside of the face; ties: canonical IsBefore.
            int PickFarthestPoint(ref FacePlane plane, int fa, int fb, int fc, int head, int[] next);
        }

        // Plane of a face in doubles: n . (p - a) has the sign of Orient3d(a, b, c, p) where it is larger than Bound in absolute value.
        internal struct FacePlane
        {
            public double Nx, Ny, Nz, Ax, Ay, Az, Bound;
        }

        // Error of n . (p - a) in doubles, u = 2^-53, m1 and m2 the largest components of b - a and c - a, E = extent (the largest
        // component of p - a): each component of n has two products with three rounding errors each and one subtraction, 8 u m1 m2;
        // over the three terms that is 24 u m1 m2 E, the differences p - a add 6 u, the products 6 u and the two sums 10 u, together
        // 46 u m1 m2 E up to second-order terms. Bound is 64 u m1 m2 E. Underflow is an absolute error of a few 2^-1074 (the
        // scaled coordinates are below 1), below 18 u m1 m2 E if m1 m2 E > 1e-280; otherwise every test is exact.
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void makeFacePlane(Vector3d pa, Vector3d pb, Vector3d pc, double extent, out FacePlane plane)
        {
            double ux = pb.x - pa.x, uy = pb.y - pa.y, uz = pb.z - pa.z;
            double vx = pc.x - pa.x, vy = pc.y - pa.y, vz = pc.z - pa.z;
            plane.Ax = pa.x; plane.Ay = pa.y; plane.Az = pa.z;
            plane.Nx = uy * vz - uz * vy;
            plane.Ny = uz * vx - ux * vz;
            plane.Nz = ux * vy - uy * vx;
            double m1 = Math.Max(Math.Abs(ux), Math.Max(Math.Abs(uy), Math.Abs(uz)));
            double m2 = Math.Max(Math.Abs(vx), Math.Max(Math.Abs(vy), Math.Abs(vz)));
            double size = m1 * m2 * extent;
            plane.Bound = size > 1e-280 ? 64.0 * ExactPredicates.Epsilon * size : double.PositiveInfinity;
        }

        internal struct DoubleKernel : IHullKernel
        {
            readonly Vector3d[] pts;
            readonly int[] origIdx;
            readonly int count;
            readonly Vector3d[] scaled;
            readonly double extent;
            readonly bool preSorted;
            readonly int initI0;
            readonly int initI1;
            readonly long maxOrient3dCalls;
            readonly CancellationToken ct;
            long orient3dCalls;

            public int Count => count;
            public long Orient3dCalls => orient3dCalls;
            public long BigIntCalls => 0;
            public bool HasCachedFarthest => true;
            public bool IsPreSorted => preSorted;

            public DoubleKernel(Vector3d[] uniqueSortedPts, long maxOrient3dCalls, CancellationToken ct)
            {
                double maxAbs = 0.0;
                for (int i = 0; i < uniqueSortedPts.Length; ++i) {
                    Vector3d v = uniqueSortedPts[i];
                    double ax = Math.Abs(v.x), ay = Math.Abs(v.y), az = Math.Abs(v.z);
                    if (ax > maxAbs) maxAbs = ax;
                    if (ay > maxAbs) maxAbs = ay;
                    if (az > maxAbs) maxAbs = az;
                }
                int eScale = int.MinValue;
                updateMaxTopExp(maxAbs, ref eScale);
                if (eScale == int.MinValue)
                    eScale = 0;
                this = new DoubleKernel(uniqueSortedPts, null, uniqueSortedPts.Length, null, eScale, true, maxOrient3dCalls, ct);
            }

            internal DoubleKernel(
                Vector3d[] pts,
                int[] origIdx,
                int count,
                Vector3d[] scaledBuf,
                int eScale,
                bool preSorted,
                long maxOrient3dCalls,
                CancellationToken ct)
            {
                this.pts = pts;
                this.origIdx = origIdx;
                this.count = count;
                this.preSorted = preSorted;
                this.maxOrient3dCalls = maxOrient3dCalls;
                this.ct = ct;
                orient3dCalls = 0;

                // Scale heuristics by 2^-eScale so |scaled| < 1.0 (zero overflow and exact 2^k scaling invariance).
                scaled = scaledBuf != null && scaledBuf.Length >= count ? scaledBuf : new Vector3d[count];
                if (count == 0) {
                    extent = 0.0;
                    initI0 = 0;
                    initI1 = 0;
                    return;
                }

                bool fastScale = eScale >= -1023 && eScale <= 1022;
                double invScale = fastScale ? ExactPoint3.ScaleB(1.0, -eScale) : 0.0;
                if (preSorted) {
                    initI0 = 0;
                    initI1 = count - 1;
                    double minX = double.PositiveInfinity, maxX = double.NegativeInfinity;
                    double minY = double.PositiveInfinity, maxY = double.NegativeInfinity;
                    double minZ = double.PositiveInfinity, maxZ = double.NegativeInfinity;
                    if (fastScale) {
                        for (int i = 0; i < count; ++i) {
                            Vector3d v = pts[i];
                            double sx = v.x * invScale;
                            double sy = v.y * invScale;
                            double sz = v.z * invScale;
                            scaled[i] = new Vector3d(sx, sy, sz);
                            if (sx < minX) minX = sx; if (sx > maxX) maxX = sx;
                            if (sy < minY) minY = sy; if (sy > maxY) maxY = sy;
                            if (sz < minZ) minZ = sz; if (sz > maxZ) maxZ = sz;
                        }
                    } else {
                        for (int i = 0; i < count; ++i) {
                            Vector3d s = scaleVector(pts[i], -eScale);
                            scaled[i] = s;
                            if (s.x < minX) minX = s.x; if (s.x > maxX) maxX = s.x;
                            if (s.y < minY) minY = s.y; if (s.y > maxY) maxY = s.y;
                            if (s.z < minZ) minZ = s.z; if (s.z > maxZ) maxZ = s.z;
                        }
                    }
                    extent = Math.Max(maxX - minX, Math.Max(maxY - minY, maxZ - minZ));
                    return;
                }

                // Unsorted path: fuse exact lex min/max (initI0/initI1) search into the scaling pass.
                Vector3d v0 = pts[0];
                Vector3d s0 = fastScale
                    ? new Vector3d(v0.x * invScale, v0.y * invScale, v0.z * invScale)
                    : scaleVector(v0, -eScale);
                scaled[0] = s0;
                double uMinX = s0.x, uMaxX = s0.x, uMinY = s0.y, uMaxY = s0.y, uMinZ = s0.z, uMaxZ = s0.z;
                Vector3d pMin = v0, pMax = v0;
                int minIdx = 0, maxIdx = 0;
                if (fastScale) {
                    for (int i = 1; i < count; ++i) {
                        if ((i & 1023) == 0)
                            ct.ThrowIfCancellationRequested();
                        Vector3d v = pts[i];
                        if (v.x < pMin.x || (v.x == pMin.x && isBeforeMin(v, i, pMin, minIdx, origIdx))) {
                            pMin = v;
                            minIdx = i;
                        }
                        if (v.x > pMax.x || (v.x == pMax.x && isBetterMax(v, i, pMax, maxIdx, origIdx))) {
                            pMax = v;
                            maxIdx = i;
                        }
                        double sx = v.x * invScale;
                        double sy = v.y * invScale;
                        double sz = v.z * invScale;
                        scaled[i] = new Vector3d(sx, sy, sz);
                        if (sx < uMinX) uMinX = sx; if (sx > uMaxX) uMaxX = sx;
                        if (sy < uMinY) uMinY = sy; if (sy > uMaxY) uMaxY = sy;
                        if (sz < uMinZ) uMinZ = sz; if (sz > uMaxZ) uMaxZ = sz;
                    }
                } else {
                    for (int i = 1; i < count; ++i) {
                        if ((i & 1023) == 0)
                            ct.ThrowIfCancellationRequested();
                        Vector3d v = pts[i];
                        if (v.x < pMin.x || (v.x == pMin.x && isBeforeMin(v, i, pMin, minIdx, origIdx))) {
                            pMin = v;
                            minIdx = i;
                        }
                        if (v.x > pMax.x || (v.x == pMax.x && isBetterMax(v, i, pMax, maxIdx, origIdx))) {
                            pMax = v;
                            maxIdx = i;
                        }
                        Vector3d s = scaleVector(v, -eScale);
                        scaled[i] = s;
                        if (s.x < uMinX) uMinX = s.x; if (s.x > uMaxX) uMaxX = s.x;
                        if (s.y < uMinY) uMinY = s.y; if (s.y > uMaxY) uMaxY = s.y;
                        if (s.z < uMinZ) uMinZ = s.z; if (s.z > uMaxZ) uMaxZ = s.z;
                    }
                }
                initI0 = minIdx;
                initI1 = maxIdx;
                extent = Math.Max(uMaxX - uMinX, Math.Max(uMaxY - uMinY, uMaxZ - uMinZ));
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public Vector3d GetScaled(int p) => scaled[p];

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public bool IsBefore(int a, int b)
            {
                if (preSorted)
                    return a < b;
                int c = compareVectorExact(pts[a], pts[b]);
                if (c != 0)
                    return c < 0;
                return origIdx != null ? origIdx[a] < origIdx[b] : a < b;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            static bool isBeforeMin(Vector3d p, int i, Vector3d cur, int curIdx, int[] origIdx)
            {
                int c = p.y.CompareTo(cur.y);
                if (c != 0) return c < 0;
                c = p.z.CompareTo(cur.z);
                if (c != 0) return c < 0;
                return origIdx != null ? origIdx[i] < origIdx[curIdx] : i < curIdx;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            static bool isBetterMax(Vector3d p, int i, Vector3d cur, int curIdx, int[] origIdx)
            {
                int c = p.y.CompareTo(cur.y);
                if (c != 0) return c > 0;
                c = p.z.CompareTo(cur.z);
                if (c != 0) return c > 0;
                return origIdx != null ? origIdx[i] < origIdx[curIdx] : i < curIdx;
            }

            public void SortCompactVertices(int[] indices, int vCount, double[] keys)
            {
                if (preSorted || vCount <= 1)
                    return;
                if (vCount <= 32) {
                    for (int i = 1; i < vCount; ++i) {
                        int key = indices[i];
                        int j = i - 1;
                        while (j >= 0 && IsBefore(key, indices[j])) {
                            indices[j + 1] = indices[j];
                            j--;
                        }
                        indices[j + 1] = key;
                    }
                    return;
                }

                for (int i = 0; i < vCount; ++i)
                    keys[i] = pts[indices[i]].x;
                Array.Sort(keys, indices, 0, vCount);
                for (int i = 0; i < vCount; ) {
                    int end = i + 1;
                    while (end < vCount && keys[end] == keys[i])
                        end++;
                    int runLen = end - i;
                    if (runLen == 2) {
                        if (IsBefore(indices[i + 1], indices[i])) {
                            int tmp = indices[i];
                            indices[i] = indices[i + 1];
                            indices[i + 1] = tmp;
                        }
                    } else if (runLen <= 16) {
                        for (int p = i + 1; p < end; ++p) {
                            int key = indices[p];
                            int q = p - 1;
                            while (q >= i && IsBefore(key, indices[q])) {
                                indices[q + 1] = indices[q];
                                q--;
                            }
                            indices[q + 1] = key;
                        }
                    } else {
                        Array.Sort(indices, i, runLen, new CompactVertexComparer(pts, origIdx));
                    }
                    i = end;
                }
            }

            readonly struct CompactVertexComparer : IComparer<int>
            {
                readonly Vector3d[] pts;
                readonly int[] origIdx;

                public CompactVertexComparer(Vector3d[] pts, int[] origIdx)
                {
                    this.pts = pts;
                    this.origIdx = origIdx;
                }

                [MethodImpl(MethodImplOptions.AggressiveInlining)]
                public int Compare(int a, int b)
                {
                    int c = compareVectorExact(pts[a], pts[b]);
                    if (c != 0) return c;
                    return origIdx != null ? origIdx[a].CompareTo(origIdx[b]) : a.CompareTo(b);
                }
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            void countCall()
            {
                orient3dCalls++;
                if (maxOrient3dCalls > 0 && orient3dCalls > maxOrient3dCalls)
                    throw new BudgetExceededException("Orient3d call count exceeded MaxOrient3dCalls " + maxOrient3dCalls);
            }

            public int Orient3d(int a, int b, int c, int d)
            {
                countCall();
                return ExactPredicates.Orient3d(pts[a], pts[b], pts[c], pts[d]);
            }

            bool isNonCollinear(int a, int b, int c)
            {
                Vector3d pa = pts[a];
                Vector3d pb = pts[b];
                Vector3d pc = pts[c];
                return ExactPredicates.Orient2d(new Vector2d(pa.x, pa.y), new Vector2d(pb.x, pb.y), new Vector2d(pc.x, pc.y)) != 0
                    || ExactPredicates.Orient2d(new Vector2d(pa.y, pa.z), new Vector2d(pb.y, pb.z), new Vector2d(pc.y, pc.z)) != 0
                    || ExactPredicates.Orient2d(new Vector2d(pa.z, pa.x), new Vector2d(pb.z, pb.x), new Vector2d(pc.z, pc.x)) != 0;
            }

            public int SelectInitialSimplex(out int i0, out int i1, out int i2, out int i3)
            {
                int n = count;
                i0 = initI0;
                i1 = initI1;
                i2 = -1;
                i3 = -1;
                if (n <= 1)
                    return 0;

                if (preSorted) {
                    // Points are canonically sorted, so i0 = 0 and i1 = n - 1 are distinct exact extremes.
                    Vector3d ps0 = scaled[i0];
                    Vector3d pe01 = scaled[i1] - ps0;
                    double pBestArea2 = -1.0;
                    for (int i = 0; i < n; ++i) {
                        if ((i & 255) == 0)
                            ct.ThrowIfCancellationRequested();
                        if (i == i0 || i == i1) continue;
                        Vector3d cross = pe01.Cross(scaled[i] - ps0);
                        double a2 = cross.LengthSquared;
                        if (a2 > pBestArea2 && isNonCollinear(i0, i1, i)) {
                            pBestArea2 = a2;
                            i2 = i;
                        }
                    }
                    if (i2 < 0)
                        return 1;

                    Vector3d pn012 = pe01.Cross(scaled[i2] - ps0);
                    double pBestVol = -1.0;
                    for (int i = 0; i < n; ++i) {
                        if ((i & 255) == 0)
                            ct.ThrowIfCancellationRequested();
                        if (i == i0 || i == i1 || i == i2) continue;
                        double vol = Math.Abs(pn012.Dot(scaled[i] - ps0));
                        if (vol > pBestVol && Orient3d(i0, i1, i2, i) != 0) {
                            pBestVol = vol;
                            i3 = i;
                        }
                    }
                    if (i3 < 0)
                        return 2;

                    if (Orient3d(i0, i1, i2, i3) > 0) {
                        int tmp = i1; i1 = i2; i2 = tmp;
                    }
                    return 3;
                }

                // Unsorted path: initI0 / initI1 were computed during the scaling pass.
                if (compareVectorExact(pts[i0], pts[i1]) == 0)
                    return 0;

                Vector3d s0 = scaled[i0];
                Vector3d e01 = scaled[i1] - s0;
                double e01x = e01.x, e01y = e01.y, e01z = e01.z;
                double bestArea2 = -1.0;
                int cand2 = -1;
                for (int i = 0; i < n; ++i) {
                    if ((i & 1023) == 0)
                        ct.ThrowIfCancellationRequested();
                    if (i == i0 || i == i1) continue;
                    Vector3d s = scaled[i];
                    double dx = s.x - s0.x, dy = s.y - s0.y, dz = s.z - s0.z;
                    double cx = e01y * dz - e01z * dy;
                    double cy = e01z * dx - e01x * dz;
                    double cz = e01x * dy - e01y * dx;
                    double a2 = cx * cx + cy * cy + cz * cz;
                    if (a2 > bestArea2 || (a2 == bestArea2 && (cand2 < 0 || IsBefore(i, cand2)))) {
                        bestArea2 = a2;
                        cand2 = i;
                    }
                }
                if (cand2 >= 0 && isNonCollinear(i0, i1, cand2)) {
                    i2 = cand2;
                } else {
                    bestArea2 = -1.0;
                    for (int i = 0; i < n; ++i) {
                        if ((i & 255) == 0)
                            ct.ThrowIfCancellationRequested();
                        if (i == i0 || i == i1 || i == cand2) continue;
                        Vector3d s = scaled[i];
                        double dx = s.x - s0.x, dy = s.y - s0.y, dz = s.z - s0.z;
                        double cx = e01y * dz - e01z * dy;
                        double cy = e01z * dx - e01x * dz;
                        double cz = e01x * dy - e01y * dx;
                        double a2 = cx * cx + cy * cy + cz * cz;
                        if ((a2 > bestArea2 || (a2 == bestArea2 && (i2 < 0 || IsBefore(i, i2)))) && isNonCollinear(i0, i1, i)) {
                            bestArea2 = a2;
                            i2 = i;
                        }
                    }
                    if (i2 < 0)
                        return 1;
                }

                Vector3d n012 = e01.Cross(scaled[i2] - s0);
                double nx = n012.x, ny = n012.y, nz = n012.z;
                double bestVol = -1.0;
                int cand3 = -1;
                for (int i = 0; i < n; ++i) {
                    if ((i & 1023) == 0)
                        ct.ThrowIfCancellationRequested();
                    if (i == i0 || i == i1 || i == i2) continue;
                    Vector3d s = scaled[i];
                    double vol = Math.Abs(nx * (s.x - s0.x) + ny * (s.y - s0.y) + nz * (s.z - s0.z));
                    if (vol > bestVol || (vol == bestVol && (cand3 < 0 || IsBefore(i, cand3)))) {
                        bestVol = vol;
                        cand3 = i;
                    }
                }
                int s3 = 0;
                if (cand3 >= 0) {
                    s3 = Orient3d(i0, i1, i2, cand3);
                    if (s3 != 0)
                        i3 = cand3;
                }
                if (i3 < 0) {
                    bestVol = -1.0;
                    for (int i = 0; i < n; ++i) {
                        if ((i & 255) == 0)
                            ct.ThrowIfCancellationRequested();
                        if (i == i0 || i == i1 || i == i2 || i == cand3) continue;
                        Vector3d s = scaled[i];
                        double vol = Math.Abs(nx * (s.x - s0.x) + ny * (s.y - s0.y) + nz * (s.z - s0.z));
                        if (vol > bestVol || (vol == bestVol && (i3 < 0 || IsBefore(i, i3)))) {
                            int sgn = Orient3d(i0, i1, i2, i);
                            if (sgn != 0) {
                                bestVol = vol;
                                i3 = i;
                                s3 = sgn;
                            }
                        }
                    }
                    if (i3 < 0)
                        return 2;
                }

                if (s3 > 0) {
                    int tmp = i1; i1 = i2; i2 = tmp;
                }
                return 3;
            }

            public void MakePlane(int a, int b, int c, out FacePlane plane)
            {
                makeFacePlane(scaled[a], scaled[b], scaled[c], extent, out plane);
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void MakePlanePts(Vector3d pa, Vector3d pb, Vector3d pc, out FacePlane plane)
            {
                makeFacePlane(pa, pb, pc, extent, out plane);
            }

            // Direct face-side entry point retained for unit testing (SideOfAFace_EqualsOrient3d).
            public int Side(ref FacePlane plane, int a, int b, int c, int p)
            {
                return SidePt(ref plane, a, b, c, p, scaled[p], out _);
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public int SidePt(ref FacePlane plane, int a, int b, int c, int p, Vector3d q, out double score)
            {
                double d = plane.Nx * (q.x - plane.Ax) + plane.Ny * (q.y - plane.Ay) + plane.Nz * (q.z - plane.Az);
                if (d < -plane.Bound) {
                    countCall();
                    score = 0.0;
                    return -1;
                }
                if (d > plane.Bound) {
                    countCall();
                    score = d;
                    return 1;
                }
                int s = Orient3d(a, b, c, p);
                score = d > 0.0 ? d : 0.0;
                return s;
            }

            // Required by IHullKernel (used by GridIntKernel where HasCachedFarthest is false);
            // unreachable for DoubleKernel because RunQuickhull tracks the cached farthest point per face.
            public int PickFarthestPoint(ref FacePlane plane, int fa, int fb, int fc, int head, int[] next)
            {
                throw new InvalidOperationException("DoubleKernel tracks cached farthest points; PickFarthestPoint is unreachable.");
            }
        }

        // Cache-aligned 104-byte AoS face record: Plane + VisibleStamp + FaceGen fit in the first 64-byte cache line
        // so visibility flood-fill, horizon checks, face creation, and coplanar BFS hit 1-2 lines instead of 10 arrays.
        // Half-edges are encoded as (face << 2) | edge (edge in 0..2).
        // FaceGen > 0 means alive at generation FaceGen; FaceGen < 0 means dead (last generation -FaceGen).
        struct HullFace
        {
            public FacePlane Plane;      // 56 B
            public int VisibleStamp;     // 4 B  (visibility step in Quickhull; reused as PatchOf >= patchBase in merge)
            public int FaceGen;          // 4 B  (> 0 alive, < 0 dead)
            public int C0, C1, C2;       // 12 B
            public int T0, T1, T2;       // 12 B ((twinFace << 2) | twinEdge)
            public int FirstPoint;       // 4 B  (-1: no point outside)
            public int BestPoint;        // 4 B  (cached farthest outside point)
            public double BestDist;      // 8 B  (cached farthest outside score)

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void SetTwin(int e, int twin)
            {
                if (e == 0) T0 = twin;
                else if (e == 1) T1 = twin;
                else T2 = twin;
            }
        }

        struct HorizonSlot
        {
            public int Stamp;
            public int NextVert;
            public int Twin;
        }
    }
}
