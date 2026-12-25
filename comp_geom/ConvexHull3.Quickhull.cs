// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;

// Convex hull: Quickhull with conflict lists, coplanar face merging and canonical order
namespace g3
{
    public partial class ConvexHull3
    {
        internal static Index3i RotateTriMin(Index3i f)
        {
            if (f.a <= f.b && f.a <= f.c) return f;
            if (f.b <= f.a && f.b <= f.c) return new Index3i(f.b, f.c, f.a);
            return new Index3i(f.c, f.a, f.b);
        }

        // The faces of a hull under construction, packed as an AoS HullFace[] pool with per-point conflict lists.
        // Kept per thread so small hulls allocate nothing. Dead face slots are reused above ReuseFaceThreshold to keep
        // peak memory near 2R faces on large hulls; FaceGen packed into ActiveQueue skips stale entries while keeping
        // exact FIFO order. New-cone arrays keep OrphanReassign L1-hot even when recycled slots are non-contiguous.
        sealed class HullFaces
        {
            const int MaxKeptFaces = 1 << 15;
            internal const int ReuseFaceThreshold = 512;
            [ThreadStatic] static HullFaces kept;

            public int Count;
            public HullFace[] Faces = new HullFace[64];

            public int[] FreeFaces = new int[64];
            public int FreeCount;

            public int[] NextPoint = new int[64];
            public HorizonSlot[] Horizon = new HorizonSlot[64];
            public int[] VertexMap = new int[64];
            public int[] CompactScratch = new int[64];
            public int[] BucketCounts = new int[65];
            public double[] SortKeys = new double[64];

            public int[] NewFaces = new int[32];
            public FacePlane[] NewPlanes = new FacePlane[32];
            public int[] NewCorners = new int[3 * 32];
            public int[] NewFirst = new int[32];
            public int[] NewBestPt = new int[32];
            public double[] NewBestDist = new double[32];

            public readonly Queue<long> ActiveQueue = new Queue<long>(64);
            public readonly List<int> VisibleList = new List<int>(64);
            public readonly List<int> PatchFaces = new List<int>(32);
            public readonly List<Index3i> TriFacets = new List<Index3i>(64);
            public readonly List<int[]> PolyFacets = new List<int[]>(16);
            public readonly List<int> LoopA = new List<int>(32);
            public readonly List<int> LoopB = new List<int>(32);

            public static HullFaces Take(int points)
            {
                HullFaces f = kept ?? new HullFaces();
                kept = null;
                f.Count = 0;
                f.FreeCount = 0;
                f.ActiveQueue.Clear();
                f.VisibleList.Clear();
                f.PatchFaces.Clear();
                f.TriFacets.Clear();
                f.PolyFacets.Clear();
                f.LoopA.Clear();
                f.LoopB.Clear();
                if (f.NextPoint.Length < points) {
                    int cap = 2 * points;
                    if (cap < 64) cap = 64;
                    f.NextPoint = new int[cap];
                    f.Horizon = new HorizonSlot[cap];
                    f.VertexMap = new int[cap];
                    f.CompactScratch = new int[cap];
                } else {
                    Array.Clear(f.Horizon, 0, points);
                }
                return f;
            }

            public void Return()
            {
                PolyFacets.Clear();
                ActiveQueue.Clear();
                if (Faces.Length <= MaxKeptFaces && NextPoint.Length <= MaxKeptFaces &&
                    FreeFaces.Length <= MaxKeptFaces && TriFacets.Capacity <= MaxKeptFaces &&
                    NewFaces.Length <= MaxKeptFaces && BucketCounts.Length <= MaxKeptFaces &&
                    SortKeys.Length <= MaxKeptFaces)
                    kept = this;
            }

            public int[] EnsureNewFaces(int m)
            {
                if (NewFaces.Length < m) {
                    int cap = NewFaces.Length;
                    while (cap < m) cap <<= 1;
                    NewFaces = new int[cap];
                    NewPlanes = new FacePlane[cap];
                    NewCorners = new int[3 * cap];
                    NewFirst = new int[cap];
                    NewBestPt = new int[cap];
                    NewBestDist = new double[cap];
                }
                return NewFaces;
            }

            public int[] EnsureBucket(int size)
            {
                if (BucketCounts.Length < size) {
                    int cap = BucketCounts.Length;
                    while (cap < size) cap <<= 1;
                    BucketCounts = new int[cap];
                }
                Array.Clear(BucketCounts, 0, size);
                return BucketCounts;
            }

            public double[] EnsureSortKeys(int size)
            {
                if (SortKeys.Length < size) {
                    int cap = SortKeys.Length;
                    while (cap < size) cap <<= 1;
                    SortKeys = new double[cap];
                }
                return SortKeys;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            int allocSlot()
            {
                int f;
                if (FreeCount > 0) {
                    f = FreeFaces[--FreeCount];
                    Faces[f].FaceGen = -Faces[f].FaceGen + 1;
                } else {
                    f = Count++;
                    if (f == Faces.Length)
                        Array.Resize(ref Faces, 2 * f);
                    Faces[f].FaceGen = 1;
                }
                return f;
            }

            public int Add<TKernel>(ref TKernel kernel, int a, int b, int c) where TKernel : struct, IHullKernel
            {
                int f = allocSlot();
                ref HullFace face = ref Faces[f];
                face.C0 = a; face.C1 = b; face.C2 = c;
                face.FirstPoint = -1;
                face.BestPoint = -1;
                face.BestDist = -1.0;
                face.VisibleStamp = 0;
                kernel.MakePlane(a, b, c, out face.Plane);
                return f;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public int AddPts<TKernel>(ref TKernel kernel, int a, int b, int c, Vector3d pa, Vector3d pb, Vector3d pc) where TKernel : struct, IHullKernel
            {
                int f = allocSlot();
                ref HullFace face = ref Faces[f];
                face.C0 = a; face.C1 = b; face.C2 = c;
                face.FirstPoint = -1;
                face.BestPoint = -1;
                face.BestDist = -1.0;
                face.VisibleStamp = 0;
                kernel.MakePlanePts(pa, pb, pc, out face.Plane);
                return f;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void Free(int f)
            {
                if (FreeCount == FreeFaces.Length)
                    Array.Resize(ref FreeFaces, 2 * FreeFaces.Length);
                FreeFaces[FreeCount++] = f;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void Link(int halfEdge, int twin)
            {
                Faces[halfEdge >> 2].SetTwin(halfEdge & 3, twin);
                Faces[twin >> 2].SetTwin(twin & 3, halfEdge);
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void AddPoint<TKernel>(ref TKernel kernel, ref HullFace face, int p, double score, bool trackFarthest) where TKernel : struct, IHullKernel
            {
                NextPoint[p] = face.FirstPoint;
                face.FirstPoint = p;
                if (trackFarthest) {
                    double best = face.BestDist;
                    if (score > best || (score == best && kernel.IsBefore(p, face.BestPoint))) {
                        face.BestDist = score;
                        face.BestPoint = p;
                    }
                }
            }
        }

        internal sealed class RawHull
        {
            public int Dimension;
            public int[] CompactToInput;
            public Index3i[] Triangles;
            public int[][] Facets;
        }

        // Exact 3D Quickhull with conflict lists (Barber, Dobkin & Huhdanpaa 1996),
        // shared by DoubleKernel and GridIntKernel. Canonical order is maintained via kernel.IsBefore
        // and surviving vertices are sorted at output so large point sets avoid full O(N log N) pre-sorting.
        internal static RawHull RunQuickhull<TKernel>(
            ref TKernel kernel,
            bool mergeCoplanarFaces,
            CancellationToken ct,
            bool materializeTriFacets = true)
            where TKernel : struct, IHullKernel
        {
            int n = kernel.Count;
            int dim = kernel.SelectInitialSimplex(out int i0, out int i1, out int i2, out int i3);
            if (dim < 3) {
                return new RawHull {
                    Dimension = dim,
                    CompactToInput = EmptyInts,
                    Triangles = EmptyTris,
                    Facets = EmptyFacets
                };
            }

            HullFaces faces = HullFaces.Take(n);
            try {
                bool cachedFarthest = kernel.HasCachedFarthest;
                faces.Add(ref kernel, i0, i1, i2);
                faces.Add(ref kernel, i0, i3, i1);
                faces.Add(ref kernel, i1, i3, i2);
                faces.Add(ref kernel, i2, i3, i0);
                faces.Link((0 << 2) | 0, (1 << 2) | 2);
                faces.Link((0 << 2) | 1, (2 << 2) | 2);
                faces.Link((0 << 2) | 2, (3 << 2) | 2);
                faces.Link((1 << 2) | 0, (3 << 2) | 1);
                faces.Link((1 << 2) | 1, (2 << 2) | 0);
                faces.Link((2 << 2) | 1, (3 << 2) | 0);

                HullFace[] faceArr = faces.Faces;
                for (int pi = 0; pi < n; ++pi) {
                    if ((pi & 255) == 0)
                        ct.ThrowIfCancellationRequested();
                    if (pi == i0 || pi == i1 || pi == i2 || pi == i3) continue;
                    Vector3d qp = kernel.GetScaled(pi);
                    for (int f = 0; f < 4; ++f) {
                        ref HullFace face = ref faceArr[f];
                        if (kernel.SidePt(ref face.Plane, face.C0, face.C1, face.C2, pi, qp, out double score) > 0) {
                            faces.AddPoint(ref kernel, ref face, pi, score, cachedFarthest);
                            break;
                        }
                    }
                }

                Queue<long> activeWithOutside = faces.ActiveQueue;
                for (int f = 0; f < 4; ++f) {
                    if (faceArr[f].FirstPoint >= 0)
                        activeWithOutside.Enqueue(((long)faceArr[f].FaceGen << 32) | (uint)f);
                }

                List<int> visibleList = faces.VisibleList;
                int[] nextPoint = faces.NextPoint;
                HorizonSlot[] horizon = faces.Horizon;
                int step = 0;

                while (activeWithOutside.Count > 0) {
                    ct.ThrowIfCancellationRequested();
                    long entry = activeWithOutside.Dequeue();
                    int seed = (int)(uint)entry;
                    int gen = (int)(entry >> 32);
                    ref HullFace seedFace = ref faceArr[seed];
                    if (seedFace.FaceGen != gen || seedFace.FirstPoint < 0)
                        continue;

                    int apex = cachedFarthest
                        ? seedFace.BestPoint
                        : kernel.PickFarthestPoint(ref seedFace.Plane,
                            seedFace.C0, seedFace.C1, seedFace.C2, seedFace.FirstPoint, nextPoint);

                    // Flood-fill all faces strictly visible from apex (visibleList is also the queue).
                    ++step;
                    visibleList.Clear();
                    visibleList.Add(seed);
                    seedFace.VisibleStamp = step;
                    Vector3d qApex = kernel.GetScaled(apex);
                    for (int k = 0; k < visibleList.Count; ++k) {
                        int f = visibleList[k];
                        int t0 = faceArr[f].T0, t1 = faceArr[f].T1, t2 = faceArr[f].T2;
                        {
                            int nf = t0 >> 2;
                            ref HullFace nface = ref faceArr[nf];
                            if (nface.VisibleStamp != step && kernel.SidePt(ref nface.Plane, nface.C0, nface.C1, nface.C2, apex, qApex, out _) > 0) {
                                nface.VisibleStamp = step;
                                visibleList.Add(nf);
                            }
                        }
                        {
                            int nf = t1 >> 2;
                            ref HullFace nface = ref faceArr[nf];
                            if (nface.VisibleStamp != step && kernel.SidePt(ref nface.Plane, nface.C0, nface.C1, nface.C2, apex, qApex, out _) > 0) {
                                nface.VisibleStamp = step;
                                visibleList.Add(nf);
                            }
                        }
                        {
                            int nf = t2 >> 2;
                            ref HullFace nface = ref faceArr[nf];
                            if (nface.VisibleStamp != step && kernel.SidePt(ref nface.Plane, nface.C0, nface.C1, nface.C2, apex, qApex, out _) > 0) {
                                nface.VisibleStamp = step;
                                visibleList.Add(nf);
                            }
                        }
                    }

                    // Collect horizon edges (u -> v) whose twin is not visible, storing v and twin directly per u.
                    int start = -1;
                    int m = 0;
                    for (int k = 0; k < visibleList.Count; ++k) {
                        int f = visibleList[k];
                        ref HullFace vf = ref faceArr[f];
                        int c0 = vf.C0, c1 = vf.C1, c2 = vf.C2;
                        int t0 = vf.T0, t1 = vf.T1, t2 = vf.T2;
                        if (faceArr[t0 >> 2].VisibleStamp != step) {
                            if (horizon[c0].Stamp == step)
                                throw new InvalidOperationException("ConvexHull3: non-simple horizon loop");
                            horizon[c0].Stamp = step;
                            horizon[c0].NextVert = c1;
                            horizon[c0].Twin = t0;
                            m++;
                            if (start < 0 || kernel.IsBefore(c0, start))
                                start = c0;
                        }
                        if (faceArr[t1 >> 2].VisibleStamp != step) {
                            if (horizon[c1].Stamp == step)
                                throw new InvalidOperationException("ConvexHull3: non-simple horizon loop");
                            horizon[c1].Stamp = step;
                            horizon[c1].NextVert = c2;
                            horizon[c1].Twin = t1;
                            m++;
                            if (start < 0 || kernel.IsBefore(c1, start))
                                start = c1;
                        }
                        if (faceArr[t2 >> 2].VisibleStamp != step) {
                            if (horizon[c2].Stamp == step)
                                throw new InvalidOperationException("ConvexHull3: non-simple horizon loop");
                            horizon[c2].Stamp = step;
                            horizon[c2].NextVert = c0;
                            horizon[c2].Twin = t2;
                            m++;
                            if (start < 0 || kernel.IsBefore(c2, start))
                                start = c2;
                        }
                    }
                    if (m < 3)
                        throw new InvalidOperationException("ConvexHull3: horizon loop has fewer than 3 edges");

                    // One new face per horizon edge, in loop order; mirror into dense L1-hot cone arrays.
                    int[] newFaces = faces.EnsureNewFaces(m);
                    FacePlane[] newPlanes = faces.NewPlanes;
                    int[] newCorners = faces.NewCorners;
                    int[] newFirst = faces.NewFirst;
                    int[] newBestPt = faces.NewBestPt;
                    double[] newBestDist = faces.NewBestDist;
                    int cur = start;
                    Vector3d pCur = kernel.GetScaled(cur);
                    for (int k = 0; k < m; ++k) {
                        HorizonSlot hs = horizon[cur];
                        if (hs.Stamp != step)
                            throw new InvalidOperationException("ConvexHull3: broken horizon loop");
                        int v = hs.NextVert;
                        int twin = hs.Twin;
                        Vector3d pNext = kernel.GetScaled(v);
                        int f = faces.AddPts(ref kernel, cur, v, apex, pCur, pNext, qApex);
                        faceArr = faces.Faces;
                        newFaces[k] = f;
                        newPlanes[k] = faceArr[f].Plane;
                        int k3 = 3 * k;
                        newCorners[k3] = cur;
                        newCorners[k3 + 1] = v;
                        newCorners[k3 + 2] = apex;
                        newFirst[k] = -1;
                        newBestPt[k] = -1;
                        newBestDist[k] = -1.0;
                        faceArr[f].T0 = twin;
                        faceArr[twin >> 2].SetTwin(twin & 3, f << 2);
                        if (k > 0) {
                            int prevF = newFaces[k - 1];
                            faceArr[prevF].T1 = (f << 2) | 2;
                            faceArr[f].T2 = (prevF << 2) | 1;
                        }
                        cur = v;
                        pCur = pNext;
                    }
                    if (cur != start)
                        throw new InvalidOperationException("ConvexHull3: horizon did not close into one cycle");
                    {
                        int lastF = newFaces[m - 1];
                        int firstF = newFaces[0];
                        faceArr[lastF].T1 = (firstF << 2) | 2;
                        faceArr[firstF].T2 = (lastF << 2) | 1;
                    }

                    // The points of the removed faces go to the first new face they are outside of.
                    int moved = 0;
                    for (int k = 0; k < visibleList.Count; ++k) {
                        int dead = visibleList[k];
                        ref HullFace df = ref faceArr[dead];
                        df.FaceGen = -df.FaceGen;
                        int pi = df.FirstPoint;
                        df.FirstPoint = -1;
                        for (int next; pi >= 0; pi = next) {
                            next = nextPoint[pi];
                            if (pi == apex) continue;
                            if ((++moved & 255) == 0)
                                ct.ThrowIfCancellationRequested();
                            Vector3d qp = kernel.GetScaled(pi);
                            for (int j = 0; j < m; ++j) {
                                int j3 = 3 * j;
                                if (kernel.SidePt(ref newPlanes[j], newCorners[j3], newCorners[j3 + 1], newCorners[j3 + 2], pi, qp, out double score) > 0) {
                                    nextPoint[pi] = newFirst[j];
                                    newFirst[j] = pi;
                                    if (cachedFarthest) {
                                        double best = newBestDist[j];
                                        if (score > best || (score == best && kernel.IsBefore(pi, newBestPt[j]))) {
                                            newBestDist[j] = score;
                                            newBestPt[j] = pi;
                                        }
                                    }
                                    break;
                                }
                            }
                        }
                    }
                    if (faces.Count >= HullFaces.ReuseFaceThreshold) {
                        for (int k = 0; k < visibleList.Count; ++k)
                            faces.Free(visibleList[k]);
                    }
                    for (int j = 0; j < m; ++j) {
                        int first = newFirst[j];
                        if (first >= 0) {
                            int f = newFaces[j];
                            ref HullFace nf = ref faceArr[f];
                            nf.FirstPoint = first;
                            if (cachedFarthest) {
                                nf.BestPoint = newBestPt[j];
                                nf.BestDist = newBestDist[j];
                            }
                            activeWithOutside.Enqueue(((long)nf.FaceGen << 32) | (uint)f);
                        }
                    }
                }

                return mergeCoplanarAndCanonicalize(ref kernel, faces, step, i0, i1, i2, i3, mergeCoplanarFaces, materializeTriFacets, ct);
            } finally {
                faces.Return();
            }
        }

        static RawHull mergeCoplanarAndCanonicalize<TKernel>(
            ref TKernel kernel,
            HullFaces faces,
            int lastStep,
            int i0, int i1, int i2, int i3,
            bool mergeCoplanarFaces,
            bool materializeTriFacets,
            CancellationToken ct)
            where TKernel : struct, IHullKernel
        {
            int fCount = faces.Count;
            int nPts = kernel.Count;
            HullFace[] faceArr = faces.Faces;
            List<Index3i> triFacets = faces.TriFacets;
            List<int[]> polyFacets = faces.PolyFacets;
            triFacets.Clear();
            polyFacets.Clear();

            if (mergeCoplanarFaces) {
                // Reuse HullFace.VisibleStamp as PatchOf with offset patchBase = lastStep + 1 (zero clear on normal hulls).
                int patchBase = lastStep + 1;
                if ((long)patchBase + fCount >= int.MaxValue) {
                    for (int i = 0; i < fCount; ++i)
                        faceArr[i].VisibleStamp = 0;
                    patchBase = 1;
                }
                HorizonSlot[] horizon = faces.Horizon;
                int patchStep = lastStep;
                if ((long)patchStep + fCount >= int.MaxValue) {
                    Array.Clear(horizon, 0, nPts);
                    patchStep = 0;
                }

                List<int> patchFaces = faces.PatchFaces;
                List<int> loop = faces.LoopA;
                List<int> kept = faces.LoopB;
                int[] refCandidates = new int[4] { i0, i1, i2, i3 };

                for (int i = 0; i < fCount; ++i) {
                    if ((i & 255) == 0)
                        ct.ThrowIfCancellationRequested();
                    ref HullFace seedFace = ref faceArr[i];
                    if (seedFace.FaceGen <= 0 || seedFace.VisibleStamp >= patchBase) continue;

                    // BFS across twin edges whose opposite vertex is exactly coplanar with the seed triangle.
                    int patchId = patchBase + i;
                    int sc0 = seedFace.C0, sc1 = seedFace.C1, sc2 = seedFace.C2;
                    patchFaces.Clear();
                    seedFace.VisibleStamp = patchId;
                    patchFaces.Add(i);
                    for (int k = 0; k < patchFaces.Count; ++k) {
                        if ((k & 255) == 0)
                            ct.ThrowIfCancellationRequested();
                        int f = patchFaces[k];
                        int t0 = faceArr[f].T0, t1 = faceArr[f].T1, t2 = faceArr[f].T2;
                        {
                            int nf = t0 >> 2;
                            ref HullFace nface = ref faceArr[nf];
                            if (nface.VisibleStamp < patchBase) {
                                int ne = t0 & 3;
                                int opp = ne == 0 ? nface.C2 : (ne == 1 ? nface.C0 : nface.C1);
                                if (kernel.SidePt(ref seedFace.Plane, sc0, sc1, sc2, opp, kernel.GetScaled(opp), out _) == 0) {
                                    nface.VisibleStamp = patchId;
                                    patchFaces.Add(nf);
                                }
                            }
                        }
                        {
                            int nf = t1 >> 2;
                            ref HullFace nface = ref faceArr[nf];
                            if (nface.VisibleStamp < patchBase) {
                                int ne = t1 & 3;
                                int opp = ne == 0 ? nface.C2 : (ne == 1 ? nface.C0 : nface.C1);
                                if (kernel.SidePt(ref seedFace.Plane, sc0, sc1, sc2, opp, kernel.GetScaled(opp), out _) == 0) {
                                    nface.VisibleStamp = patchId;
                                    patchFaces.Add(nf);
                                }
                            }
                        }
                        {
                            int nf = t2 >> 2;
                            ref HullFace nface = ref faceArr[nf];
                            if (nface.VisibleStamp < patchBase) {
                                int ne = t2 & 3;
                                int opp = ne == 0 ? nface.C2 : (ne == 1 ? nface.C0 : nface.C1);
                                if (kernel.SidePt(ref seedFace.Plane, sc0, sc1, sc2, opp, kernel.GetScaled(opp), out _) == 0) {
                                    nface.VisibleStamp = patchId;
                                    patchFaces.Add(nf);
                                }
                            }
                        }
                    }
                    if (patchFaces.Count == 1) {
                        triFacets.Add(new Index3i(sc0, sc1, sc2));
                        continue;
                    }

                    // The boundary of the patch: the edges whose twin is outside of it.
                    ++patchStep;
                    int edgeCount = 0;
                    int firstU = int.MaxValue;
                    for (int k = 0; k < patchFaces.Count; ++k) {
                        int f = patchFaces[k];
                        ref HullFace pf = ref faceArr[f];
                        int c0 = pf.C0, c1 = pf.C1, c2 = pf.C2;
                        if (faceArr[pf.T0 >> 2].VisibleStamp != patchId) {
                            if (horizon[c0].Stamp == patchStep)
                                throw new InvalidOperationException("ConvexHull3: coplanar facet boundary is not a simple loop");
                            horizon[c0].Stamp = patchStep;
                            horizon[c0].NextVert = c1;
                            edgeCount++;
                            if (c0 < firstU) firstU = c0;
                        }
                        if (faceArr[pf.T1 >> 2].VisibleStamp != patchId) {
                            if (horizon[c1].Stamp == patchStep)
                                throw new InvalidOperationException("ConvexHull3: coplanar facet boundary is not a simple loop");
                            horizon[c1].Stamp = patchStep;
                            horizon[c1].NextVert = c2;
                            edgeCount++;
                            if (c1 < firstU) firstU = c1;
                        }
                        if (faceArr[pf.T2 >> 2].VisibleStamp != patchId) {
                            if (horizon[c2].Stamp == patchStep)
                                throw new InvalidOperationException("ConvexHull3: coplanar facet boundary is not a simple loop");
                            horizon[c2].Stamp = patchStep;
                            horizon[c2].NextVert = c0;
                            edgeCount++;
                            if (c2 < firstU) firstU = c2;
                        }
                    }
                    if (edgeCount < 3)
                        throw new InvalidOperationException("ConvexHull3: coplanar facet boundary has fewer than 3 vertices");

                    loop.Clear();
                    int cur = firstU;
                    for (int k = 0; k < edgeCount; ++k) {
                        loop.Add(cur);
                        if (horizon[cur].Stamp != patchStep)
                            throw new InvalidOperationException("ConvexHull3: broken coplanar facet loop");
                        cur = horizon[cur].NextVert;
                    }
                    if (cur != firstU)
                        throw new InvalidOperationException("ConvexHull3: coplanar facet boundary has multiple loops");

                    // Pick an initial simplex vertex strictly behind the facet plane so Orient3d(prev, curr, next, refVert) == 0 iff collinear.
                    int refVert = -1;
                    for (int r = 0; r < 4; ++r) {
                        int rc = refCandidates[r];
                        if (kernel.SidePt(ref seedFace.Plane, sc0, sc1, sc2, rc, kernel.GetScaled(rc), out _) < 0) {
                            refVert = rc;
                            break;
                        }
                    }
                    if (refVert < 0)
                        throw new InvalidOperationException("ConvexHull3: failed to locate off-plane reference vertex");

                    bool dropped;
                    do {
                        ct.ThrowIfCancellationRequested();
                        dropped = false;
                        if (loop.Count <= 3) break;
                        int count = loop.Count;
                        kept.Clear();
                        for (int k = 0; k < count; ++k) {
                            int prev = loop[(k + count - 1) % count];
                            int curr = loop[k];
                            int next = loop[(k + 1) % count];
                            if (kernel.Orient3d(prev, curr, next, refVert) == 0) {
                                dropped = true;
                                continue;
                            }
                            kept.Add(curr);
                        }
                        if (kept.Count >= 3) {
                            List<int> tmp = loop;
                            loop = kept;
                            kept = tmp;
                        } else {
                            dropped = false;
                        }
                    } while (dropped);

                    if (loop.Count == 3)
                        triFacets.Add(new Index3i(loop[0], loop[1], loop[2]));
                    else
                        polyFacets.Add(loop.ToArray());
                }
            } else {
                for (int i = 0; i < fCount; ++i) {
                    ref HullFace face = ref faceArr[i];
                    if (face.FaceGen <= 0) continue;
                    triFacets.Add(new Index3i(face.C0, face.C1, face.C2));
                }
            }

            // Collect unique surviving input indices in ascending canonical order.
            int[] map = faces.VertexMap;
            int[] compactBuf = faces.CompactScratch;
            Array.Clear(map, 0, nPts);
            int triCount = triFacets.Count;
            int polyCount = polyFacets.Count;
            int vCount = 0;
            if (kernel.IsPreSorted) {
                for (int i = 0; i < triCount; ++i) {
                    Index3i t = triFacets[i];
                    map[t.a] = 1;
                    map[t.b] = 1;
                    map[t.c] = 1;
                }
                for (int i = 0; i < polyCount; ++i) {
                    int[] lp = polyFacets[i];
                    for (int k = 0; k < lp.Length; ++k)
                        map[lp[k]] = 1;
                }
                for (int i = 0; i < nPts; ++i) {
                    if (map[i] != 0) {
                        map[i] = vCount;
                        compactBuf[vCount++] = i;
                    }
                }
            } else {
                for (int i = 0; i < triCount; ++i) {
                    Index3i t = triFacets[i];
                    if (map[t.a] == 0) { map[t.a] = 1; compactBuf[vCount++] = t.a; }
                    if (map[t.b] == 0) { map[t.b] = 1; compactBuf[vCount++] = t.b; }
                    if (map[t.c] == 0) { map[t.c] = 1; compactBuf[vCount++] = t.c; }
                }
                for (int i = 0; i < polyCount; ++i) {
                    int[] lp = polyFacets[i];
                    for (int k = 0; k < lp.Length; ++k) {
                        int v = lp[k];
                        if (map[v] == 0) { map[v] = 1; compactBuf[vCount++] = v; }
                    }
                }
                kernel.SortCompactVertices(compactBuf, vCount, faces.EnsureSortKeys(vCount));
                for (int c = 0; c < vCount; ++c)
                    map[compactBuf[c]] = c;
            }
            var compactToInput = new int[vCount];
            Array.Copy(compactBuf, compactToInput, vCount);

            // Fast path when every facet is a triangle: fuse remap + bucket counting into one pass.
            if (polyCount == 0) {
                Index3i[] triArr;
                if (triCount <= 32) {
                    triArr = new Index3i[triCount];
                    for (int i = 0; i < triCount; ++i) {
                        Index3i t = triFacets[i];
                        triArr[i] = RotateTriMin(new Index3i(map[t.a], map[t.b], map[t.c]));
                    }
                    Array.Sort(triArr, default(TriComparer));
                } else {
                    int[] counts = faces.EnsureBucket(vCount + 1);
                    for (int i = 0; i < triCount; ++i) {
                        Index3i t = triFacets[i];
                        Index3i rt = RotateTriMin(new Index3i(map[t.a], map[t.b], map[t.c]));
                        triFacets[i] = rt;
                        counts[rt.a + 1]++;
                    }
                    triArr = bucketSortTrisPreCounted(triFacets, vCount, counts, faces);
                }

                int[][] facets = null;
                if (materializeTriFacets) {
                    facets = new int[triCount][];
                    for (int i = 0; i < triCount; ++i) {
                        Index3i t = triArr[i];
                        facets[i] = new int[3] { t.a, t.b, t.c };
                    }
                }
                return new RawHull {
                    Dimension = 3,
                    CompactToInput = compactToInput,
                    Triangles = triArr,
                    Facets = facets
                };
            }

            int totalFacets = triCount + polyCount;
            var allFacets = new int[totalFacets][];
            for (int i = 0; i < triCount; ++i) {
                Index3i t = triFacets[i];
                Index3i rt = RotateTriMin(new Index3i(map[t.a], map[t.b], map[t.c]));
                triFacets[i] = rt;
                allFacets[i] = new int[3] { rt.a, rt.b, rt.c };
            }
            for (int i = 0; i < polyCount; ++i) {
                int[] lp = polyFacets[i];
                int count = lp.Length;
                int minIdx = 0;
                int minVert = map[lp[0]];
                for (int k = 1; k < count; ++k) {
                    int mv = map[lp[k]];
                    if (mv < minVert) {
                        minVert = mv;
                        minIdx = k;
                    }
                }
                var fArr = new int[count];
                for (int k = 0; k < count; ++k)
                    fArr[k] = map[lp[(minIdx + k) % count]];
                allFacets[triCount + i] = fArr;

                int v0 = fArr[0];
                for (int k = 1; k < count - 1; ++k)
                    triFacets.Add(RotateTriMin(new Index3i(v0, fArr[k], fArr[k + 1])));
            }

            Index3i[] allTris = bucketSortTris(triFacets, vCount, faces);
            if (totalFacets <= 32)
                Array.Sort(allFacets, default(FacetArrayComparer));
            else
                allFacets = bucketSortFacets(allFacets, vCount, faces);

            return new RawHull {
                Dimension = 3,
                CompactToInput = compactToInput,
                Triangles = allTris,
                Facets = allFacets
            };
        }

        // O(V + F) 1-pass bucket sort by rotated minimum vertex rt.a (0 <= rt.a < vCount), then exact (b, c) order per bucket.
        static Index3i[] bucketSortTris(List<Index3i> tris, int vCount, HullFaces faces)
        {
            int triCount = tris.Count;
            if (triCount <= 32) {
                var triArr = new Index3i[triCount];
                for (int i = 0; i < triCount; ++i)
                    triArr[i] = tris[i];
                Array.Sort(triArr, default(TriComparer));
                return triArr;
            }
            int[] counts = faces.EnsureBucket(vCount + 1);
            for (int i = 0; i < triCount; ++i)
                counts[tris[i].a + 1]++;
            return bucketSortTrisPreCounted(tris, vCount, counts, faces);
        }

        static Index3i[] bucketSortTrisPreCounted(List<Index3i> tris, int vCount, int[] counts, HullFaces faces)
        {
            int triCount = tris.Count;
            for (int v = 1; v <= vCount; ++v)
                counts[v] += counts[v - 1];

            int[] writePos = faces.CompactScratch;
            Array.Copy(counts, writePos, vCount);
            var triArr = new Index3i[triCount];
            for (int i = 0; i < triCount; ++i) {
                Index3i rt = tris[i];
                triArr[writePos[rt.a]++] = rt;
            }

            for (int v = 0; v < vCount; ++v) {
                int s = counts[v], e = counts[v + 1];
                int len = e - s;
                if (len == 2) {
                    Index3i x = triArr[s], y = triArr[s + 1];
                    if (x.b > y.b || (x.b == y.b && x.c > y.c)) {
                        triArr[s] = y;
                        triArr[s + 1] = x;
                    }
                } else if (len > 2) {
                    if (len <= 16) {
                        for (int p = s + 1; p < e; ++p) {
                            Index3i key = triArr[p];
                            int q = p - 1;
                            while (q >= s && (triArr[q].b > key.b || (triArr[q].b == key.b && triArr[q].c > key.c))) {
                                triArr[q + 1] = triArr[q];
                                q--;
                            }
                            triArr[q + 1] = key;
                        }
                    } else {
                        Array.Sort(triArr, s, len, default(TriComparer));
                    }
                }
            }
            return triArr;
        }

        static int[][] bucketSortFacets(int[][] facets, int vCount, HullFaces faces)
        {
            int total = facets.Length;
            int[] counts = faces.EnsureBucket(vCount + 1);
            for (int i = 0; i < total; ++i)
                counts[facets[i][0] + 1]++;
            for (int v = 1; v <= vCount; ++v)
                counts[v] += counts[v - 1];

            int[] writePos = faces.CompactScratch;
            Array.Copy(counts, writePos, vCount);
            var sorted = new int[total][];
            for (int i = 0; i < total; ++i) {
                int[] f = facets[i];
                sorted[writePos[f[0]]++] = f;
            }

            for (int v = 0; v < vCount; ++v) {
                int s = counts[v], e = counts[v + 1];
                int len = e - s;
                if (len == 2) {
                    if (default(FacetArrayComparer).Compare(sorted[s], sorted[s + 1]) > 0) {
                        int[] tmp = sorted[s];
                        sorted[s] = sorted[s + 1];
                        sorted[s + 1] = tmp;
                    }
                } else if (len > 2) {
                    Array.Sort(sorted, s, len, default(FacetArrayComparer));
                }
            }
            return sorted;
        }

        readonly struct FacetArrayComparer : IComparer<int[]>
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public int Compare(int[] a, int[] b)
            {
                int len = a.Length < b.Length ? a.Length : b.Length;
                for (int i = 0; i < len; ++i) {
                    int c = a[i].CompareTo(b[i]);
                    if (c != 0) return c;
                }
                return a.Length.CompareTo(b.Length);
            }
        }

        readonly struct TriComparer : IComparer<Index3i>
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public int Compare(Index3i x, Index3i y)
            {
                int c = x.a.CompareTo(y.a);
                if (c != 0) return c;
                c = x.b.CompareTo(y.b);
                if (c != 0) return c;
                return x.c.CompareTo(y.c);
            }
        }
    }
}
