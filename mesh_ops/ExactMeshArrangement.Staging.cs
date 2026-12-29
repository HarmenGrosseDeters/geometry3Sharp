// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

namespace g3
{
    // #4570 Cure 2, part (a): thread-local staging for intersect() / intersect_coplanar() / clip_into(),
    // flushed per disjoint triangle bucket in parallel after the pair loop (no per-pair locks or Interlocked).
    internal partial class ExactMeshArrangement
    {
        // Progressive chunked list (SOH-only: 64 -> 256 -> 1024 -> 4096, never resizes or copies elements).
        internal sealed class PagedList<T> where T : struct
        {
            const int InitialCap = 64;
            const int MaxCap = 4096;

            T[][] chunks;
            int chunkCount;
            int lastCount;
            int total;

            public int Count { get { return total; } }
            public int ChunkCount { get { return chunkCount; } }

            public T[] GetChunk(int index, out int len)
            {
                len = (index == chunkCount - 1) ? lastCount : chunks[index].Length;
                return chunks[index];
            }

            [MethodImpl(JitHints.Optimize | MethodImplOptions.AggressiveInlining)]
            public void Add(T item)
            {
                if (chunkCount == 0) {
                    chunks = new T[4][];
                    chunks[0] = new T[InitialCap];
                    chunkCount = 1;
                    lastCount = 0;
                }
                T[] cur = chunks[chunkCount - 1];
                if (lastCount == cur.Length) {
                    int nextCap = Math.Min(MaxCap, cur.Length * 4);
                    if (chunkCount == chunks.Length)
                        Array.Resize(ref chunks, chunks.Length * 2);
                    cur = new T[nextCap];
                    chunks[chunkCount++] = cur;
                    lastCount = 0;
                }
                cur[lastCount++] = item;
                total++;
            }
        }

        // (Line & 3) == 0 marks a non-coplanar segment (also adds partner Line >> 2 and crossMesh bit if cross-mesh).
        // (Line & 3) in {1, 2, 3} marks a coplanar clip_into segment (no partner).
        internal readonly struct StagedSeg
        {
            public readonly int Tri, P, Q, Line;
            public StagedSeg(int tri, int p, int q, int line) { Tri = tri; P = p; Q = q; Line = line; }
        }

        internal readonly struct StagedPt
        {
            public readonly int Tri, Point;
            public StagedPt(int tri, int point) { Tri = tri; Point = point; }
        }

        internal readonly struct StagedCopl
        {
            public readonly int Tri, Other;
            public StagedCopl(int tri, int other) { Tri = tri; Other = other; }
        }

        internal readonly struct StagedCross
        {
            public readonly int Tri, OtherMesh;
            public StagedCross(int tri, int otherMesh) { Tri = tri; OtherMesh = otherMesh; }
        }

        internal sealed class IntersectWorker
        {
            public readonly KeyCache Cache;
            public readonly bool DirectNoLock;
            public readonly bool StageWrites;
            public readonly int StrideShift;
            public readonly int NumBuckets;

            public PagedList<StagedSeg>[] Segs;
            public PagedList<StagedPt>[] Pts;
            public PagedList<StagedCopl>[] Copls;
            public PagedList<StagedCross>[] Cross;

            public int IntersectingPairs;
            public int PreDecidedPairs;
            public int PrefilterRejected;
            public int PrefilterChecked;

            public IntersectWorker(int keyCacheSize, bool directNoLock = false, bool stageWrites = false, int numBuckets = 0, int strideShift = 0)
            {
                Cache = keyCacheSize > 0 ? new KeyCache(keyCacheSize) : null;
                DirectNoLock = directNoLock;
                StageWrites = stageWrites;
                NumBuckets = numBuckets;
                StrideShift = strideShift;
                if (stageWrites) {
                    Segs = new PagedList<StagedSeg>[numBuckets];
                    Pts = new PagedList<StagedPt>[numBuckets];
                    Copls = new PagedList<StagedCopl>[numBuckets];
                    Cross = new PagedList<StagedCross>[numBuckets];
                }
            }

            [MethodImpl(JitHints.Optimize | MethodImplOptions.AggressiveInlining)]
            public void AddSeg(int tri, int p, int q, int line)
            {
                int b = tri >> StrideShift;
                PagedList<StagedSeg> list = Segs[b];
                if (list == null)
                    Segs[b] = list = new PagedList<StagedSeg>();
                list.Add(new StagedSeg(tri, p, q, line));
            }

            [MethodImpl(JitHints.Optimize | MethodImplOptions.AggressiveInlining)]
            public void AddPt(int tri, int pt)
            {
                int b = tri >> StrideShift;
                PagedList<StagedPt> list = Pts[b];
                if (list == null)
                    Pts[b] = list = new PagedList<StagedPt>();
                list.Add(new StagedPt(tri, pt));
            }

            [MethodImpl(JitHints.Optimize | MethodImplOptions.AggressiveInlining)]
            public void AddCopl(int tri, int other)
            {
                int b = tri >> StrideShift;
                PagedList<StagedCopl> list = Copls[b];
                if (list == null)
                    Copls[b] = list = new PagedList<StagedCopl>();
                list.Add(new StagedCopl(tri, other));
            }

            [MethodImpl(JitHints.Optimize | MethodImplOptions.AggressiveInlining)]
            public void AddCross(int tri, int otherMesh)
            {
                int b = tri >> StrideShift;
                PagedList<StagedCross> list = Cross[b];
                if (list == null)
                    Cross[b] = list = new PagedList<StagedCross>();
                list.Add(new StagedCross(tri, otherMesh));
            }
        }

        // Flush staged writes per disjoint triangle bucket [lo, hi) in parallel, sizing Lists exactly.
        // Each triangle bucket is written exclusively by one task and worker bucket references are released immediately.
        [MethodImpl(JitHints.Optimize)]
        void flush_staged_intersections(List<IntersectWorker> workers, int numBuckets, int strideShift)
        {
            int workerCount = workers.Count;
            int triCount = Triangles.Count;
            if (workerCount == 0 || triCount == 0)
                return;

            gParallel.ForRange(numBuckets, [MethodImpl(JitHints.Optimize)] (int b) => {
                int lo = b << strideShift;
                int hi = Math.Min(triCount, lo + (1 << strideShift));
                int span = hi - lo;
                if (span <= 0)
                    return;

                bool anySeg = false, anyPt = false, anyCopl = false, anyCross = false;
                for (int w = 0; w < workerCount; ++w) {
                    IntersectWorker iw = workers[w];
                    if (iw.Segs[b] != null) anySeg = true;
                    if (iw.Pts[b] != null) anyPt = true;
                    if (iw.Copls[b] != null) anyCopl = true;
                    if (iw.Cross[b] != null) anyCross = true;
                }
                if (!anySeg && !anyPt && !anyCopl && !anyCross)
                    return;

                int[] segCnt = anySeg ? new int[span] : null;
                int[] partnerCnt = anySeg ? new int[span] : null;
                int[] coplCnt = anyCopl ? new int[span] : null;

                if (anySeg) {
                    for (int w = 0; w < workerCount; ++w) {
                        PagedList<StagedSeg> list = workers[w].Segs[b];
                        if (list == null) continue;
                        int chunks = list.ChunkCount;
                        for (int ci = 0; ci < chunks; ++ci) {
                            StagedSeg[] arr = list.GetChunk(ci, out int len);
                            for (int i = 0; i < len; ++i) {
                                int idx = arr[i].Tri - lo;
                                segCnt[idx]++;
                                if ((arr[i].Line & 3) == 0)
                                    partnerCnt[idx]++;
                            }
                        }
                    }
                    for (int k = 0; k < span; ++k) {
                        int sc = segCnt[k];
                        if (sc == 0) continue;
                        int ti = lo + k;
                        InputTriangle.Touch t = triTouch[ti] ?? (triTouch[ti] = new InputTriangle.Touch());
                        if (t.Segments == null)
                            t.Segments = new List<Segment>(sc);
                        else if (t.Segments.Capacity < t.Segments.Count + sc)
                            t.Segments.Capacity = t.Segments.Count + sc;
                        int pc = partnerCnt[k];
                        if (pc > 0) {
                            if (t.Partners == null)
                                t.Partners = new List<int>(pc);
                            else if (t.Partners.Capacity < t.Partners.Count + pc)
                                t.Partners.Capacity = t.Partners.Count + pc;
                        }
                    }
                    ulong[] cm = crossMeshMask;
                    for (int w = 0; w < workerCount; ++w) {
                        IntersectWorker iw = workers[w];
                        PagedList<StagedSeg> list = iw.Segs[b];
                        if (list == null) continue;
                        int chunks = list.ChunkCount;
                        for (int ci = 0; ci < chunks; ++ci) {
                            StagedSeg[] arr = list.GetChunk(ci, out int len);
                            for (int i = 0; i < len; ++i) {
                                StagedSeg s = arr[i];
                                InputTriangle.Touch t = triTouch[s.Tri];
                                t.Segments.Add(new Segment(s.P, s.Q, s.Line));
                                if ((s.Line & 3) == 0) {
                                    int other = s.Line >> 2;
                                    t.Partners.Add(other);
                                    if (cm != null) {
                                        int om = triMesh[other];
                                        if (triMesh[s.Tri] != om)
                                            cm[s.Tri] |= 1UL << om;
                                    }
                                }
                            }
                        }
                        iw.Segs[b] = null;
                    }
                }

                if (anyPt) {
                    for (int w = 0; w < workerCount; ++w) {
                        IntersectWorker iw = workers[w];
                        PagedList<StagedPt> list = iw.Pts[b];
                        if (list == null) continue;
                        int chunks = list.ChunkCount;
                        for (int ci = 0; ci < chunks; ++ci) {
                            StagedPt[] arr = list.GetChunk(ci, out int len);
                            for (int i = 0; i < len; ++i) {
                                StagedPt p = arr[i];
                                InputTriangle.Touch t = triTouch[p.Tri] ?? (triTouch[p.Tri] = new InputTriangle.Touch());
                                (t.Points ?? (t.Points = new HashSet<int>())).Add(p.Point);
                            }
                        }
                        iw.Pts[b] = null;
                    }
                }

                if (anyCopl) {
                    for (int w = 0; w < workerCount; ++w) {
                        PagedList<StagedCopl> list = workers[w].Copls[b];
                        if (list == null) continue;
                        int chunks = list.ChunkCount;
                        for (int ci = 0; ci < chunks; ++ci) {
                            StagedCopl[] arr = list.GetChunk(ci, out int len);
                            for (int i = 0; i < len; ++i)
                                coplCnt[arr[i].Tri - lo]++;
                        }
                    }
                    for (int k = 0; k < span; ++k) {
                        int cc = coplCnt[k];
                        if (cc == 0) continue;
                        int ti = lo + k;
                        InputTriangle.Touch t = triTouch[ti] ?? (triTouch[ti] = new InputTriangle.Touch());
                        if (t.Coplanar == null)
                            t.Coplanar = new List<int>(cc);
                        else if (t.Coplanar.Capacity < t.Coplanar.Count + cc)
                            t.Coplanar.Capacity = t.Coplanar.Count + cc;
                    }
                    for (int w = 0; w < workerCount; ++w) {
                        IntersectWorker iw = workers[w];
                        PagedList<StagedCopl> list = iw.Copls[b];
                        if (list == null) continue;
                        int chunks = list.ChunkCount;
                        for (int ci = 0; ci < chunks; ++ci) {
                            StagedCopl[] arr = list.GetChunk(ci, out int len);
                            for (int i = 0; i < len; ++i) {
                                StagedCopl c = arr[i];
                                triTouch[c.Tri].Coplanar.Add(c.Other);
                            }
                        }
                        iw.Copls[b] = null;
                    }
                }

                if (anyCross) {
                    ulong[] cm = crossMeshMask;
                    for (int w = 0; w < workerCount; ++w) {
                        IntersectWorker iw = workers[w];
                        PagedList<StagedCross> list = iw.Cross[b];
                        if (list == null) continue;
                        int chunks = list.ChunkCount;
                        for (int ci = 0; ci < chunks; ++ci) {
                            StagedCross[] arr = list.GetChunk(ci, out int len);
                            for (int i = 0; i < len; ++i) {
                                StagedCross x = arr[i];
                                cm[x.Tri] |= 1UL << x.OtherMesh;
                            }
                        }
                        iw.Cross[b] = null;
                    }
                }
            });
        }
    }
}
