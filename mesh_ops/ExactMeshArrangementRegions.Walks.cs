using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    // certifying the plane entries and the triangle-plane and plane-plane walks
    internal partial class ExactMeshArrangement
    {
        sealed class PlaneMeshEntry
        {
            public int Mesh;
            public List<int> Tris;
            public bool Embedded;
            public bool NeedsIndex;
            public CoplanarEmbeddingResult Embedding;
            public CoplanarRegionIndex Index;
            public AxisAlignedBox3d Box;
        }

        static PlaneMeshEntry find_plane_mesh(List<PlaneMeshEntry> entries, int mesh)
        {
            int lo = 0, hi = entries.Count - 1;
            while (lo <= hi) {
                int mid = lo + ((hi - lo) >> 1);
                int cm = entries[mid].Mesh;
                if (cm == mesh) return entries[mid];
                if (cm < mesh) lo = mid + 1;
                else hi = mid - 1;
            }
            return null;
        }

        readonly struct CertEntryJob
        {
            public readonly int Plane;
            public readonly PlaneMeshEntry Entry;
            public readonly bool SingleOnPlane;

            public CertEntryJob(int plane, PlaneMeshEntry entry, bool singleOnPlane)
            {
                Plane = plane;
                Entry = entry;
                SingleOnPlane = singleOnPlane;
            }
        }

        struct CertEntryResult
        {
            public bool Embedded;
            public bool Isolated;
            public CoplanarEmbeddingResult Embedding;
            public CoplanarRegionIndex Index;
        }

        sealed class WalkChunkResult
        {
            public List<long> Pairs;
            public List<Index2i> Cuts;
            public List<Index2i> ExtraPts;
            public List<Index2i> ExtraCrossTouches;
            public List<Index2i> ExtraPointTouches;
            public int Self;
            public int ExtraInter;
        }

        sealed class PlanePlaneWorkerScratch
        {
            public readonly CoplanarWalkScratch WalkA = new CoplanarWalkScratch();
            public readonly CoplanarWalkScratch WalkB = new CoplanarWalkScratch();
            public readonly List<int> ActiveA = new List<int>(8);
            public readonly List<int> ActiveB = new List<int>(8);
            public readonly List<LineSweepEvent> EvList = new List<LineSweepEvent>(32);
            public LineSweepEvent[] EvArr;
            public LineSweepEvent[] EvBuf;
        }

        const int SmallIsolatedMeshMaxTris = 16;
        const int SmallFaceCertSkip = 24;
        const int LargeNonFanMinTris = 64;

        int stage5ParallelDispatches;
        internal int Stage5ParallelDispatches { get { return UsedLinearCoplanarPairs ? stage5ParallelDispatches : 0; } }
        /// <summary>
        /// Maximum product of plane-mesh triangle counts for non-coplanar Proxy-vs-Proxy pairs to expand directly
        /// into leaf pairs via handle_pair instead of scheduling a WalkSegmentInto plane-plane walk (0 disables expansion).
        /// </summary>
        internal int SmallProxyPairExpand = 512;
        int smallProxyPairsExpanded;
        internal int SmallProxyPairsExpanded { get { return UsedLinearCoplanarPairs ? smallProxyPairsExpanded : 0; } }
        int stage5EntriesCertified;
        /// <summary>
        /// Number of (mesh, plane) entries submitted to Theorem E1 certification in Step 4a.
        /// Intentionally stays set after a <c>return false</c> legacy fallback (cleared only on the next
        /// <c>Compute()</c> via <c>reset_stage5_diagnostics()</c>).
        /// </summary>
        internal int Stage5EntriesCertified { get { return stage5EntriesCertified; } }
        int stage5IndicesBuilt;
        /// <summary>
        /// Number of certified entries for which Step 4b lazily built a <see cref="CoplanarRegionIndex"/>.
        /// Intentionally stays set after a <c>return false</c> legacy fallback (cleared only on the next
        /// <c>Compute()</c> via <c>reset_stage5_diagnostics()</c>).
        /// </summary>
        internal int Stage5IndicesBuilt { get { return stage5IndicesBuilt; } }
        int stage5MeshesSkippedIsolated;
        /// <summary>
        /// Number of small isolated meshes skipped in Step 2 by the multi-mesh broad-phase pre-filter.
        /// Intentionally stays set after a <c>return false</c> legacy fallback (for example,
        /// <c>DisjointSheets1024</c> relies on observing this counter when every mesh skips and Stage 5
        /// falls back to legacy; cleared only on the next <c>Compute()</c> via <c>reset_stage5_diagnostics()</c>).
        /// </summary>
        internal int Stage5MeshesSkippedIsolated { get { return stage5MeshesSkippedIsolated; } }
        int stage5SingleMeshPlanesSkipped;
        /// <summary>
        /// Number of single-mesh candidate planes skipped in Step 4a (large non-fan planes or small outer
        /// faces whose bounding box hits no other mesh). Intentionally stays set after a <c>return false</c>
        /// legacy fallback (cleared only on the next <c>Compute()</c> via <c>reset_stage5_diagnostics()</c>).
        /// </summary>
        internal int Stage5SingleMeshPlanesSkipped { get { return stage5SingleMeshPlanesSkipped; } }
        int stage5LocalizedPlanesSkipped;
        /// <summary>
        /// Number of 2-mesh candidate planes skipped in Step 4a by the localized non-fan overlap heuristic.
        /// Intentionally stays set after a <c>return false</c> legacy fallback (cleared only on the next
        /// <c>Compute()</c> via <c>reset_stage5_diagnostics()</c>).
        /// </summary>
        internal int Stage5LocalizedPlanesSkipped { get { return stage5LocalizedPlanesSkipped; } }
        /// <summary>Test hook: forces the first lazy CoplanarRegionIndex.TryBuild to fail (return null), exercising the legacy fallback.</summary>
        internal bool ForceLazyIndexFailureForTests;
        /// <summary>Test hook: reverses the lazy CoplanarRegionIndex build list before executing Step 4b to verify build-order independence.</summary>
        internal bool ReverseLazyIndexBuildOrderForTests;
        /// <summary>Sorted non-coplanar cut-triangle lists per active plane (populated only when KeepCandidatePairs is true).</summary>
        internal int[][] ActivePlaneCutLists;

        void reset_stage5_diagnostics()
        {
            stage5ParallelDispatches = 0;
            smallProxyPairsExpanded = 0;
            stage5EntriesCertified = 0;
            stage5IndicesBuilt = 0;
            stage5MeshesSkippedIsolated = 0;
            stage5SingleMeshPlanesSkipped = 0;
            stage5LocalizedPlanesSkipped = 0;
            PathChoiceEarlyExit = PathChoiceFallback = PathChoiceFallbackHub = false;
            PathChoiceCandidatePlanes = PathChoiceSelectedPlanes = PathChoiceSelectedTriangles = 0;
            ActivePlaneCutLists = null;
        }

        void certify_plane_entries_parallel(
            List<CertEntryJob> jobs,
            CertEntryResult[] results,
            CoplanarPlaneRef[] planeRefs,
            List<AxisAlignedBox3d>[] boxes,
            int[] localIdx,
            bool[] meshHasNeighbor,
            int[] meshActiveTris,
            int[] compParent,
            int[] compSize,
            bool[] isProxied)
        {
            void run_one(int j)
            {
                CertEntryJob job = jobs[j];
                PlaneMeshEntry entry = job.Entry;
                if (planeRefs == null) {
                    if (ForceLazyIndexFailureForTests && j == 0)
                        return;
                    results[j] = new CertEntryResult { Index = CoplanarRegionIndex.TryBuild(this, entry.Embedding, isProxied) };
                    return;
                }
                int m = entry.Mesh;
                List<int> tris = entry.Tris;
                AxisAlignedBox3d pbox = AxisAlignedBox3d.Empty;
                for (int i = 0; i < tris.Count; ++i)
                    pbox.Contain(boxes[m][localIdx[tris[i]]]);
                entry.Box = pbox;

                CoplanarEmbeddingResult emb = ExactMeshCoplanarPlane.CertifyEmbedding(this, planeRefs[job.Plane], tris, PreserveTriangleGroups);
                if (emb.IsEmbedded == false)
                    return;

                // An isolated single-plane mesh alone on plane p with a certified planar embedding has zero
                // self-intersections (Theorem E1), zero triangles off plane p, zero overlapping other meshes,
                // and plane p can never become active -> no 2D index or proxy needed.
                if (job.SingleOnPlane && meshHasNeighbor[m] == false && tris.Count == meshActiveTris[m]) {
                    results[j] = new CertEntryResult { Embedded = true, Isolated = true };
                    return;
                }

                for (int i = 0; i < tris.Count; ++i) {
                    int ti = tris[i];
                    if (compSize[compParent[ti]] >= LinearProxyMinSize)
                        isProxied[ti] = true;
                }
                results[j] = new CertEntryResult { Embedded = true, Isolated = false, Embedding = emb };
            }

            if (jobs.Count >= 4) {
                stage5ParallelDispatches++;
                gParallel.ForRange(jobs.Count, run_one);
            } else {
                for (int j = 0; j < jobs.Count; ++j)
                    run_one(j);
            }
        }

        WalkChunkResult[] run_tri_plane_walks_parallel(
            List<TriPlaneKey> walkTriPlane,
            CoplanarPlaneRef[] planeRefs,
            List<PlaneMeshEntry>[] planeEntries,
            List<AxisAlignedBox3d>[] boxes,
            int[] localIdx,
            int[] triPlane,
            bool[] isProxied)
        {
            const int ChunkSize = 16;
            int n = walkTriPlane.Count;
            int nChunks = (n + ChunkSize - 1) / ChunkSize;
            var chunkResults = new WalkChunkResult[nChunks];

            void run_chunk(int c, CoplanarWalkScratch walkScratch)
            {
                int start = c * ChunkSize;
                int end = start + ChunkSize;
                if (end > n) end = n;
                List<long> localPairs = null;
                List<Index2i> localCuts = null;
                List<Index2i> localExtraPts = null;
                List<Index2i> localExtraCrossTouches = null;
                List<Index2i> localExtraPointTouches = null;
                int localSelf = 0, localExtraInter = 0;

                for (int i = start; i < end; ++i) {
                    TriPlaneKey k = walkTriPlane[i];
                    int wi = k.Tri, ma = k.Mesh, pIdx = k.Plane;
                    InputTriangle W = Triangles[wi];
                    bool sameMesh = W.Mesh == ma;
                    CoplanarPlaneRef pr = planeRefs[pIdx];
                    InputTriangle refT = pr.RefTri;
                    Vector3d r0 = input_vertex(refT, 0), r1 = input_vertex(refT, 1), r2 = input_vertex(refT, 2);
                    int[] sW = {
                        ExactPredicates.Orient3d(r0, r1, r2, input_vertex(W, 0)),
                        ExactPredicates.Orient3d(r0, r1, r2, input_vertex(W, 1)),
                        ExactPredicates.Orient3d(r0, r1, r2, input_vertex(W, 2))
                    };
                    if ((sW[0] > 0 && sW[1] > 0 && sW[2] > 0) || (sW[0] < 0 && sW[1] < 0 && sW[2] < 0))
                        continue;
                    List<int> pts = plane_points(W, sW, 4 * pr.RefTriIndex);
                    int pa = pts[0], pb = pts.Count > 1 ? pts[pts.Count - 1] : pa;
                    AxisAlignedBox3d boxW = boxes[W.Mesh][localIdx[wi]];
                    find_plane_mesh(planeEntries[pIdx], ma).Index.WalkSegmentInto(pa, pb, in boxW, walkScratch, needVertexEvents: true);

                    int wPlane = triPlane[wi];
                    bool anyHitOnPlane = false;
                    List<int> vis = walkScratch.VisitedList;
                    for (int j = 0; j < vis.Count; ++j) {
                        int ti = vis[j];
                        if (isProxied[ti] == false)
                            continue;
                        if (sameMesh) {
                            if (touch_only(Triangles[ti], W))
                                continue;
                            int lo = ti < wi ? ti : wi, hi = ti < wi ? wi : ti;
                            (localPairs ?? (localPairs = new List<long>())).Add(((long)lo << 32) | (uint)hi);
                            localSelf++;
                            anyHitOnPlane = true;
                            if (wPlane >= 0) (localCuts ?? (localCuts = new List<Index2i>())).Add(new Index2i(wPlane, ti));
                        } else {
                            (localPairs ?? (localPairs = new List<long>())).Add(ma < W.Mesh ? (((long)ti << 32) | (uint)wi) : (((long)wi << 32) | (uint)ti));
                            anyHitOnPlane = true;
                            if (wPlane >= 0) (localCuts ?? (localCuts = new List<Index2i>())).Add(new Index2i(wPlane, ti));
                        }
                    }
                    if (anyHitOnPlane)
                        (localCuts ?? (localCuts = new List<Index2i>())).Add(new Index2i(pIdx, wi));

                    List<CoplanarWalkVertexEvent> vevs = walkScratch.Events;
                    for (int j = 0; j < vevs.Count; ++j) {
                        CoplanarWalkVertexEvent ev = vevs[j];
                        int nCornerOnly = ev.DegreeProxied - ev.VisitedProxied;
                        if (nCornerOnly <= 0)
                            continue;
                        int v = ev.Vertex;
                        bool isCornerOfW = has_corner(W, v);
                        if (sameMesh) {
                            if (isCornerOfW == false) {
                                localSelf += nCornerOnly;
                                localExtraInter += nCornerOnly;
                                (localExtraPts ?? (localExtraPts = new List<Index2i>())).Add(new Index2i(wi, v));
                                (localCuts ?? (localCuts = new List<Index2i>())).Add(new Index2i(pIdx, wi));
                            }
                        } else {
                            localExtraInter += nCornerOnly;
                            if (isCornerOfW == false)
                                (localExtraPts ?? (localExtraPts = new List<Index2i>())).Add(new Index2i(wi, v));
                            if (crossMeshMask != null) {
                                (localExtraCrossTouches ?? (localExtraCrossTouches = new List<Index2i>())).Add(new Index2i(wi, ma));
                                (localExtraPointTouches ?? (localExtraPointTouches = new List<Index2i>())).Add(new Index2i(v, W.Mesh));
                            }
                            (localCuts ?? (localCuts = new List<Index2i>())).Add(new Index2i(pIdx, wi));
                        }
                    }
                }
                // Allocation-only elision: an empty chunk merges as a no-op (localSelf and localExtraInter imply Pairs or Cuts).
                // Stryker disable once Statement
                if (localPairs != null || localCuts != null || localExtraPts != null || localExtraCrossTouches != null || localExtraPointTouches != null) {
                    chunkResults[c] = new WalkChunkResult {
                        Pairs = localPairs,
                        Cuts = localCuts,
                        ExtraPts = localExtraPts,
                        ExtraCrossTouches = localExtraCrossTouches,
                        ExtraPointTouches = localExtraPointTouches,
                        Self = localSelf,
                        ExtraInter = localExtraInter
                    };
                }
            }

            if (nChunks > 1) {
                stage5ParallelDispatches++;
                gParallel.ForRange(nChunks, () => new CoplanarWalkScratch(), run_chunk);
            } else {
                run_chunk(0, new CoplanarWalkScratch());
            }
            return chunkResults;
        }

        WalkChunkResult[] run_plane_plane_walks_parallel(
            List<PlanePlaneTask> walkPlanePlane,
            CoplanarPlaneRef[] planeRefs,
            List<PlaneMeshEntry>[] planeEntries,
            bool[] isProxied)
        {
            const int ChunkSize = 16;
            int n = walkPlanePlane.Count;
            int nChunks = (n + ChunkSize - 1) / ChunkSize;
            var chunkResults = new WalkChunkResult[nChunks];

            void run_chunk(int c, PlanePlaneWorkerScratch ws)
            {
                int start = c * ChunkSize;
                int end = start + ChunkSize;
                if (end > n) end = n;
                List<long> localPairs = null;
                List<Index2i> localCuts = null;
                List<Index2i> localExtraPts = null;
                List<Index2i> localExtraCrossTouches = null;
                List<Index2i> localExtraPointTouches = null;
                int localSelf = 0, localExtraInter = 0;
                List<int> activeA = ws.ActiveA, activeB = ws.ActiveB;
                List<LineSweepEvent> evList = ws.EvList;

                for (int i = start; i < end; ++i) {
                    PlanePlaneTask task = walkPlanePlane[i];
                    int ma = task.Key.MeshA, pAIdx = task.Key.PlaneA, mb = task.Key.MeshB, pBIdx = task.Key.PlaneB;
                    bool sameMesh = ma == mb;
                    CoplanarPlaneRef prA = planeRefs[pAIdx], prB = planeRefs[pBIdx];
                    Plane pA = prA.RefTri.P, pB = prB.RefTri.P;
                    var d = new Direction(pA.B * pB.C - pA.C * pB.B, pA.C * pB.A - pA.A * pB.C, pA.A * pB.B - pA.B * pB.A);
                    if (d.X.IsZero && d.Y.IsZero && d.Z.IsZero)
                        continue;
                    int segA, segB;
                    if (clip_line_to_box(in pA, in pB, in d, in task.QueryBox, out segA, out segB) == false)
                        continue;

                    find_plane_mesh(planeEntries[pAIdx], ma).Index.WalkSegmentInto(segA, segB, in task.QueryBox, ws.WalkA, needVertexEvents: true);
                    find_plane_mesh(planeEntries[pBIdx], mb).Index.WalkSegmentInto(segA, segB, in task.QueryBox, ws.WalkB, needVertexEvents: true);
                    List<int> visA = ws.WalkA.VisitedList, visB = ws.WalkB.VisitedList;
                    List<CoplanarWalkVertexEvent> evA = ws.WalkA.Events, evB = ws.WalkB.Events;
                    if ((visA.Count == 0 && evA.Count == 0)
                        || (visB.Count == 0 && evB.Count == 0))
                        continue;

                    evList.Clear();
                    InputTriangle refA = prA.RefTri, refB = prB.RefTri;
                    Vector3d a0 = input_vertex(refA, 0), a1 = input_vertex(refA, 1), a2 = input_vertex(refA, 2);
                    Vector3d b0 = input_vertex(refB, 0), b1 = input_vertex(refB, 1), b2 = input_vertex(refB, 2);

                    for (int j = 0; j < visA.Count; ++j) {
                        int ti = visA[j];
                        if (isProxied[ti] == false)
                            continue;
                        InputTriangle T = Triangles[ti];
                        int[] sT = {
                            ExactPredicates.Orient3d(b0, b1, b2, input_vertex(T, 0)),
                            ExactPredicates.Orient3d(b0, b1, b2, input_vertex(T, 1)),
                            ExactPredicates.Orient3d(b0, b1, b2, input_vertex(T, 2))
                        };
                        List<int> pts = plane_points(T, sT, 4 * prB.RefTriIndex);
                        int lo, hi;
                        min_max(pts, in d, out lo, out hi);
                        evList.Add(new LineSweepEvent { PointId = lo, Kind = 0, Index = ti });
                        evList.Add(new LineSweepEvent { PointId = hi, Kind = 4, Index = ti });
                    }
                    for (int j = 0; j < visB.Count; ++j) {
                        int ui = visB[j];
                        if (isProxied[ui] == false)
                            continue;
                        InputTriangle U = Triangles[ui];
                        int[] sU = {
                            ExactPredicates.Orient3d(a0, a1, a2, input_vertex(U, 0)),
                            ExactPredicates.Orient3d(a0, a1, a2, input_vertex(U, 1)),
                            ExactPredicates.Orient3d(a0, a1, a2, input_vertex(U, 2))
                        };
                        List<int> pts = plane_points(U, sU, 4 * prA.RefTriIndex);
                        int lo, hi;
                        min_max(pts, in d, out lo, out hi);
                        evList.Add(new LineSweepEvent { PointId = lo, Kind = 1, Index = ui });
                        evList.Add(new LineSweepEvent { PointId = hi, Kind = 5, Index = ui });
                    }
                    for (int j = 0; j < evA.Count; ++j) {
                        CoplanarWalkVertexEvent ev = evA[j];
                        int cA = ev.DegreeProxied - ev.VisitedProxied;
                        if (cA > 0)
                            evList.Add(new LineSweepEvent { PointId = ev.Vertex, Kind = 2, Index = cA });
                    }
                    for (int j = 0; j < evB.Count; ++j) {
                        CoplanarWalkVertexEvent ev = evB[j];
                        int cB = ev.DegreeProxied - ev.VisitedProxied;
                        if (cB > 0)
                            evList.Add(new LineSweepEvent { PointId = ev.Vertex, Kind = 3, Index = cB });
                    }

                    int evCount = evList.Count;
                    if (evCount < 2)
                        continue;
                    if (ws.EvArr == null || ws.EvArr.Length < evCount) {
                        int cap = Math.Max(evCount, ws.EvArr == null ? 32 : ws.EvArr.Length * 2);
                        ws.EvArr = new LineSweepEvent[cap];
                        ws.EvBuf = new LineSweepEvent[cap];
                    }
                    LineSweepEvent[] evArr = ws.EvArr;
                    for (int j = 0; j < evCount; ++j)
                        evArr[j] = evList[j];
                    merge_sort_line_events(evArr, ws.EvBuf, 0, evCount, in d);

                    activeA.Clear();
                    activeB.Clear();
                    int lastPointA = -1, lastCountA = 0;

                    for (int j = 0; j < evCount; ++j) {
                        LineSweepEvent ev = evArr[j];
                        switch (ev.Kind) {
                            case 0: {
                                int ti = ev.Index;
                                for (int b = 0; b < activeB.Count; ++b) {
                                    int ui = activeB[b];
                                    if (sameMesh) {
                                        if (touch_only(Triangles[ti], Triangles[ui]))
                                            continue;
                                        int lo = ti < ui ? ti : ui, hi = ti < ui ? ui : ti;
                                        (localPairs ?? (localPairs = new List<long>())).Add(((long)lo << 32) | (uint)hi);
                                        localSelf++;
                                    } else {
                                        (localPairs ?? (localPairs = new List<long>())).Add(((long)ti << 32) | (uint)ui);
                                    }
                                    (localCuts ?? (localCuts = new List<Index2i>())).Add(new Index2i(pAIdx, ui));
                                    localCuts.Add(new Index2i(pBIdx, ti));
                                }
                                activeA.Add(ti);
                                break;
                            }
                            case 1: {
                                int ui = ev.Index;
                                for (int a = 0; a < activeA.Count; ++a) {
                                    int ti = activeA[a];
                                    if (sameMesh) {
                                        if (touch_only(Triangles[ti], Triangles[ui]))
                                            continue;
                                        int lo = ti < ui ? ti : ui, hi = ti < ui ? ui : ti;
                                        (localPairs ?? (localPairs = new List<long>())).Add(((long)lo << 32) | (uint)hi);
                                        localSelf++;
                                    } else {
                                        (localPairs ?? (localPairs = new List<long>())).Add(((long)ti << 32) | (uint)ui);
                                    }
                                    (localCuts ?? (localCuts = new List<Index2i>())).Add(new Index2i(pAIdx, ui));
                                    localCuts.Add(new Index2i(pBIdx, ti));
                                }
                                activeB.Add(ui);
                                break;
                            }
                            case 2: {
                                int vA = ev.PointId, cA = ev.Index;
                                lastPointA = vA;
                                lastCountA = cA;
                                for (int b = 0; b < activeB.Count; ++b) {
                                    int ui = activeB[b];
                                    bool isCornerOfU = has_corner(Triangles[ui], vA);
                                    if (sameMesh) {
                                        if (isCornerOfU == false) {
                                            localSelf += cA;
                                            localExtraInter += cA;
                                            (localExtraPts ?? (localExtraPts = new List<Index2i>())).Add(new Index2i(ui, vA));
                                            (localCuts ?? (localCuts = new List<Index2i>())).Add(new Index2i(pAIdx, ui));
                                        }
                                    } else {
                                        localExtraInter += cA;
                                        if (isCornerOfU == false)
                                            (localExtraPts ?? (localExtraPts = new List<Index2i>())).Add(new Index2i(ui, vA));
                                        if (crossMeshMask != null) {
                                            (localExtraCrossTouches ?? (localExtraCrossTouches = new List<Index2i>())).Add(new Index2i(ui, ma));
                                            (localExtraPointTouches ?? (localExtraPointTouches = new List<Index2i>())).Add(new Index2i(vA, mb));
                                        }
                                        (localCuts ?? (localCuts = new List<Index2i>())).Add(new Index2i(pAIdx, ui));
                                    }
                                }
                                break;
                            }
                            case 3: {
                                int vB = ev.PointId, cB = ev.Index;
                                for (int a = 0; a < activeA.Count; ++a) {
                                    int ti = activeA[a];
                                    bool isCornerOfT = has_corner(Triangles[ti], vB);
                                    if (sameMesh) {
                                        if (isCornerOfT == false) {
                                            localSelf += cB;
                                            localExtraInter += cB;
                                            (localExtraPts ?? (localExtraPts = new List<Index2i>())).Add(new Index2i(ti, vB));
                                            (localCuts ?? (localCuts = new List<Index2i>())).Add(new Index2i(pBIdx, ti));
                                        }
                                    } else {
                                        localExtraInter += cB;
                                        if (isCornerOfT == false)
                                            (localExtraPts ?? (localExtraPts = new List<Index2i>())).Add(new Index2i(ti, vB));
                                        if (crossMeshMask != null) {
                                            (localExtraCrossTouches ?? (localExtraCrossTouches = new List<Index2i>())).Add(new Index2i(ti, mb));
                                            (localExtraPointTouches ?? (localExtraPointTouches = new List<Index2i>())).Add(new Index2i(vB, ma));
                                        }
                                        (localCuts ?? (localCuts = new List<Index2i>())).Add(new Index2i(pBIdx, ti));
                                    }
                                }
                                if (lastCountA > 0 && compare_along(in d, lastPointA, vB) == 0 && sameMesh == false)
                                    localExtraInter += lastCountA * cB;
                                break;
                            }
                            case 4:
                                activeA.Remove(ev.Index);
                                break;
                            case 5:
                                activeB.Remove(ev.Index);
                                break;
                        }
                    }
                }
                // Allocation-only elision: an empty chunk merges as a no-op (localSelf implies Pairs or Cuts; localExtraInter can be non-zero alone on vertex-vertex touches).
                // Stryker disable once Statement
                if (localPairs != null || localCuts != null || localExtraPts != null || localExtraCrossTouches != null || localExtraPointTouches != null || localExtraInter != 0) {
                    chunkResults[c] = new WalkChunkResult {
                        Pairs = localPairs,
                        Cuts = localCuts,
                        ExtraPts = localExtraPts,
                        ExtraCrossTouches = localExtraCrossTouches,
                        ExtraPointTouches = localExtraPointTouches,
                        Self = localSelf,
                        ExtraInter = localExtraInter
                    };
                }
            }

            if (nChunks > 1) {
                stage5ParallelDispatches++;
                gParallel.ForRange(nChunks, () => new PlanePlaneWorkerScratch(), run_chunk);
            } else {
                run_chunk(0, new PlanePlaneWorkerScratch());
            }
            return chunkResults;
        }
    }
}
