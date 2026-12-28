using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    // the passes over the active coplanar planes
    internal partial class ExactMeshArrangement
    {
        // ---- Stage 5 Commit 3: Step 8 Passes 2A, 2B, 2C and ActiveCoplanarData ----

        struct RealCoplanarSeg
        {
            public int P, Q;
            public int Line;
            public int OwnerTri;
            public int OwnerMesh;
            public bool IsNonCoplanar;
            public AxisAlignedBox3d Box;
        }

        struct SegCarrier
        {
            public int Tri;
            public int P, Q;
        }

        static AxisAlignedBox3d edge_input_box(InputTriangle t, int k)
        {
            Vector3d a = k == 0 ? t.V0 : (k == 1 ? t.V1 : t.V2);
            Vector3d b = k == 0 ? t.V1 : (k == 1 ? t.V2 : t.V0);
            return new AxisAlignedBox3d(
                new Vector3d(linear_min_d(a.x, b.x), linear_min_d(a.y, b.y), linear_min_d(a.z, b.z)),
                new Vector3d(linear_max_d(a.x, b.x), linear_max_d(a.y, b.y), linear_max_d(a.z, b.z)));
        }

        [MethodImpl(JitHints.Optimize | MethodImplOptions.AggressiveInlining)]
        static bool boxes_overlap_3d(in AxisAlignedBox3d a, in AxisAlignedBox3d b)
        {
            return a.Min.x <= b.Max.x && b.Min.x <= a.Max.x
                && a.Min.y <= b.Max.y && b.Min.y <= a.Max.y
                && a.Min.z <= b.Max.z && b.Min.z <= a.Max.z;
        }

        internal static void MergeSortInts(List<int> a, int[] buf, int lo, int hi)
        {
            if (hi - lo <= 1)
                return;
            int mid = lo + ((hi - lo) >> 1);
            MergeSortInts(a, buf, lo, mid);
            MergeSortInts(a, buf, mid, hi);
            int i = lo, j = mid, k = lo;
            while (i < mid && j < hi) {
                if (a[i] <= a[j]) buf[k++] = a[i++];
                else buf[k++] = a[j++];
            }
            while (i < mid) buf[k++] = a[i++];
            while (j < hi) buf[k++] = a[j++];
            for (int p = lo; p < hi; ++p) a[p] = buf[p];
        }

        void merge_sort_points_along(int[] pts, int[] buf, int lo, int hi, in Direction d)
        {
            if (hi - lo <= 1)
                return;
            int mid = lo + ((hi - lo) >> 1);
            merge_sort_points_along(pts, buf, lo, mid, in d);
            merge_sort_points_along(pts, buf, mid, hi, in d);
            int i = lo, j = mid, k = lo;
            while (i < mid && j < hi) {
                int c = compare_along(in d, pts[i], pts[j]);
                if (c < 0 || (c == 0 && pts[i] <= pts[j]))
                    buf[k++] = pts[i++];
                else
                    buf[k++] = pts[j++];
            }
            while (i < mid) buf[k++] = pts[i++];
            while (j < hi) buf[k++] = pts[j++];
            for (int p = lo; p < hi; ++p) pts[p] = buf[p];
        }

        // Exact closed-triangle clip of segment [p, q] (on line) into triangle t (identical geometry to clip_into).
        bool clip_segment_to_tri(InputTriangle t, int p, int q, int line, bool isNonCoplanar, out int lo, out int hi, out bool isSeg)
        {
            lo = -1; hi = -1; isSeg = false;
            var cands = new List<int>(4);
            if (inside(t, p)) cands.Add(p);
            if (inside(t, q)) cands.Add(q);
            Direction d = line_direction(t, PlaneOf(line));
            for (int k = 0; k < 3; ++k) {
                int ci = t.Corners[k], cj = t.Corners[(k + 1) % 3];
                int o1 = Orient(t, p, q, ci), o2 = Orient(t, p, q, cj);
                if (o1 == 0 && between(in d, p, q, ci))
                    cands.Add(ci);
                if (o1 * o2 < 0) {
                    int o3 = Orient(t, ci, cj, p), o4 = Orient(t, ci, cj, q);
                    if (o3 * o4 < 0) {
                        cands.Add(isNonCoplanar
                            ? EdgePlanePointImplicit(ci, cj, line)
                            : SegmentsPointImplicit(p, q, ci, cj, t.Axis));
                    }
                }
            }
            if (cands.Count == 0)
                return false;
            min_max(cands, in d, out lo, out hi);
            isSeg = compare_along(in d, lo, hi) != 0;
            return true;
        }

        static bool axis_bounds_finite(double lo, double hi)
        {
            double s = lo + hi;
            return double.IsNaN(lo) == false && double.IsInfinity(lo) == false
                && double.IsNaN(hi) == false && double.IsInfinity(hi) == false
                && double.IsNaN(s) == false && double.IsInfinity(s) == false;
        }

        bool tri_grid_box(InputTriangle t, out AxisAlignedBox3d gbox)
        {
            double x0 = double.PositiveInfinity, y0 = double.PositiveInfinity, z0 = double.PositiveInfinity;
            double x1 = double.NegativeInfinity, y1 = double.NegativeInfinity, z1 = double.NegativeInfinity;
            Index3i c = t.Corners;
            for (int k = 0; k < 3; ++k) {
                int id = c[k];
                Vector3d v = Approx(id);
                double e = ApproxError(id), lo, hi;
                ExactMeshBoolean.widened(v.x, e, out lo, out hi); x0 = linear_min_d(x0, lo); x1 = linear_max_d(x1, hi);
                ExactMeshBoolean.widened(v.y, e, out lo, out hi); y0 = linear_min_d(y0, lo); y1 = linear_max_d(y1, hi);
                ExactMeshBoolean.widened(v.z, e, out lo, out hi); z0 = linear_min_d(z0, lo); z1 = linear_max_d(z1, hi);
            }
            gbox = new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1));
            return axis_bounds_finite(x0, x1) && axis_bounds_finite(y0, y1) && axis_bounds_finite(z0, z1);
        }

        // Defensive widening via ExactMeshBoolean.widened matches piece_box/tri_grid_box (input triangle corners
        // have ApproxError == 0, so an unwidened mutant on these corners is benign).
        bool tris_grid_box(List<int> tris, out AxisAlignedBox3d gbox)
        {
            double x0 = double.PositiveInfinity, y0 = double.PositiveInfinity, z0 = double.PositiveInfinity;
            double x1 = double.NegativeInfinity, y1 = double.NegativeInfinity, z1 = double.NegativeInfinity;
            for (int i = 0; i < tris.Count; ++i) {
                Index3i c = triCorners[tris[i]];
                for (int k = 0; k < 3; ++k) {
                    int id = c[k];
                    Vector3d v = Approx(id);
                    double e = ApproxError(id), lo, hi;
                    ExactMeshBoolean.widened(v.x, e, out lo, out hi); x0 = linear_min_d(x0, lo); x1 = linear_max_d(x1, hi);
                    ExactMeshBoolean.widened(v.y, e, out lo, out hi); y0 = linear_min_d(y0, lo); y1 = linear_max_d(y1, hi);
                    ExactMeshBoolean.widened(v.z, e, out lo, out hi); z0 = linear_min_d(z0, lo); z1 = linear_max_d(z1, hi);
                }
            }
            gbox = new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1));
            return axis_bounds_finite(x0, x1) && axis_bounds_finite(y0, y1) && axis_bounds_finite(z0, z1);
        }

        readonly struct TriSegWrite
        {
            public readonly int Tri;
            public readonly Segment Seg;

            public TriSegWrite(int tri, Segment seg)
            {
                Tri = tri;
                Seg = seg;
            }
        }

        sealed class PassChunkResult
        {
            public List<TriSegWrite> Segs;
            public List<Index2i> Pts;
        }

        sealed class PassWorkerScratch
        {
            public readonly CoplanarWalkScratch Walk = new CoplanarWalkScratch();
            public readonly List<int> SplitPts = new List<int>(16);
            public readonly List<SegCarrier> Carriers = new List<SegCarrier>(16);
            public readonly List<int> CertHits = new List<int>(16);
            public int[] CertHitsBuf;
            public readonly List<int> TmpHits = new List<int>(16);
            public int[] SpArr;
            public int[] SpBuf;
        }

        readonly struct Pass2CTask
        {
            public readonly int Vertex;
            public readonly int MeshB;
            public readonly bool CheckNonEmb;

            public Pass2CTask(int vertex, int meshB, bool checkNonEmb)
            {
                Vertex = vertex;
                MeshB = meshB;
                CheckNonEmb = checkNonEmb;
            }
        }

        sealed class Pass2CWorkerScratch
        {
            public readonly List<int> CertHits = new List<int>(16);
            public int[] CertHitsBuf;
            public readonly List<int> TmpHits = new List<int>(16);
        }

        PassChunkResult[] run_pass2ab_parallel(
            List<RealCoplanarSeg> realSegs,
            List<PlaneMeshEntry> certEntries,
            TriangleBoxTree certInputTree,
            TriangleBoxTree nonEmbInputTree,
            List<int> nonEmbTris,
            bool[] triCertified)
        {
            const int ChunkSize = 16;
            int n = realSegs.Count;
            int nChunks = (n + ChunkSize - 1) / ChunkSize;
            var chunkResults = new PassChunkResult[nChunks];

            void run_chunk(int c, PassWorkerScratch ws)
            {
                int start = c * ChunkSize;
                int end = start + ChunkSize;
                if (end > n) end = n;
                List<TriSegWrite> localSegs = null;
                List<Index2i> localPts = null;
                List<int> splitPts = ws.SplitPts;
                List<SegCarrier> carriers = ws.Carriers;
                List<int> certHits = ws.CertHits;
                List<int> tmpHits = ws.TmpHits;

                void walk_cert_entry(in RealCoplanarSeg seg, int ci)
                {
                    PlaneMeshEntry entry = certEntries[ci];
                    int m = entry.Mesh;
                    if (seg.IsNonCoplanar == false && m == seg.OwnerMesh)
                        return;
                    entry.Index.WalkSegmentInto(seg.P, seg.Q, in seg.Box, ws.Walk, needVertexEvents: false);
                    List<int> vis = ws.Walk.VisitedList;
                    for (int j = 0; j < vis.Count; ++j) {
                        int ti = vis[j];
                        InputTriangle T = Triangles[ti];
                        if (seg.IsNonCoplanar == false) {
                            if (PreDecideCoplanar && meets_only_at_shared(T, Triangles[seg.OwnerTri]))
                                continue;
                            int lo, hi; bool isSeg;
                            if (clip_segment_to_tri(T, seg.P, seg.Q, seg.Line, false, out lo, out hi, out isSeg) == false)
                                continue;
                            splitPts.Add(lo);
                            if (isSeg) {
                                splitPts.Add(hi);
                                (localSegs ?? (localSegs = new List<TriSegWrite>())).Add(new TriSegWrite(ti, new Segment(lo, hi, seg.Line)));
                                carriers.Add(new SegCarrier { Tri = ti, P = lo, Q = hi });
                            } else {
                                (localPts ?? (localPts = new List<Index2i>())).Add(new Index2i(ti, lo));
                            }
                        } else {
                            bool sameMesh = m == seg.OwnerMesh;
                            if (sameMesh && touch_only(T, Triangles[seg.OwnerTri]) && !shares_edge(T, Triangles[seg.OwnerTri]))
                                continue;   // (a shared edge is not skipped: #3165)
                            int lo, hi; bool isSeg;
                            if (clip_segment_to_tri(T, seg.P, seg.Q, seg.Line, true, out lo, out hi, out isSeg) == false)
                                continue;
                            splitPts.Add(lo);
                            if (isSeg) {
                                splitPts.Add(hi);
                                carriers.Add(new SegCarrier { Tri = ti, P = lo, Q = hi });
                            }
                        }
                    }
                }

                for (int si = start; si < end; ++si) {
                    RealCoplanarSeg s = realSegs[si];
                    splitPts.Clear();
                    carriers.Clear();

                    // N-S3: register owner coplanar triangle as carrier so it receives split points from other layers' flat edges.
                    if (s.IsNonCoplanar == false)
                        carriers.Add(new SegCarrier { Tri = s.OwnerTri, P = s.P, Q = s.Q });

                    // Walk s across every certified E(m, p) whose box meets s.Box (including m == OwnerMesh for non-coplanar cuts, B4).
                    if (certInputTree != null) {
                        certHits.Clear();
                        certInputTree.Query(s.Box, certHits);
                        if (certHits.Count > 1) {
                            if (ws.CertHitsBuf == null || ws.CertHitsBuf.Length < certHits.Count)
                                ws.CertHitsBuf = new int[Math.Max(certHits.Count, ws.CertHitsBuf == null ? 16 : ws.CertHitsBuf.Length * 2)];
                            MergeSortInts(certHits, ws.CertHitsBuf, 0, certHits.Count);
                        }
                        for (int h = 0; h < certHits.Count; ++h)
                            walk_cert_entry(in s, certHits[h]);
                    } else {
                        for (int ci = 0; ci < certEntries.Count; ++ci) {
                            if (boxes_overlap_3d(in certEntries[ci].Box, in s.Box))
                                walk_cert_entry(in s, ci);
                        }
                    }

                    // Against S_nonemb(p): clip coplanar sides from certified meshes into S_nonemb(p), and collect carriers/splitPts.
                    if (nonEmbInputTree != null) {
                        tmpHits.Clear();
                        nonEmbInputTree.Query(s.Box, tmpHits);
                        bool ownerCertified = s.IsNonCoplanar == false && triCertified[s.OwnerTri];
                        for (int j = 0; j < tmpHits.Count; ++j) {
                            int ui = nonEmbTris[tmpHits[j]];
                            if (ui == s.OwnerTri)
                                continue;
                            InputTriangle U = Triangles[ui];
                            if (s.IsNonCoplanar == false) {
                                if (triMesh[ui] == s.OwnerMesh) {
                                    if (touch_only(U, Triangles[s.OwnerTri]))
                                        continue;
                                } else if (PreDecideCoplanar && meets_only_at_shared(U, Triangles[s.OwnerTri])) {
                                    continue;
                                }
                                int lo, hi; bool isSeg;
                                if (clip_segment_to_tri(U, s.P, s.Q, s.Line, false, out lo, out hi, out isSeg) == false)
                                    continue;
                                splitPts.Add(lo);
                                if (isSeg) {
                                    splitPts.Add(hi);
                                    if (ownerCertified)
                                        (localSegs ?? (localSegs = new List<TriSegWrite>())).Add(new TriSegWrite(ui, new Segment(lo, hi, s.Line)));
                                    carriers.Add(new SegCarrier { Tri = ui, P = lo, Q = hi });
                                } else if (ownerCertified) {
                                    (localPts ?? (localPts = new List<Index2i>())).Add(new Index2i(ui, lo));
                                }
                            } else {
                                if (triMesh[ui] == s.OwnerMesh && touch_only(U, Triangles[s.OwnerTri]) && !shares_edge(U, Triangles[s.OwnerTri]))
                                    continue;   // (a shared edge is not skipped: #3165, the same rule as the carrier walk above; no input found where it matters here, 872 variants and 6000 random lattice cases give identical output)
                                int lo, hi; bool isSeg;
                                if (clip_segment_to_tri(U, s.P, s.Q, s.Line, true, out lo, out hi, out isSeg) == false)
                                    continue;
                                splitPts.Add(lo);
                                if (isSeg) {
                                    splitPts.Add(hi);
                                    carriers.Add(new SegCarrier { Tri = ui, P = lo, Q = hi });
                                }
                            }
                        }
                    }

                    // Pass 2B: sort & deduplicate splitPts along s's direction d, and distribute to all carriers of s.
                    if (splitPts.Count == 0 || carriers.Count == 0)
                        continue;
                    ExactPoint3 ep = Exact(s.P), eq = Exact(s.Q);
                    var ds = new Direction(
                        eq.X * ep.W - ep.X * eq.W,
                        eq.Y * ep.W - ep.Y * eq.W,
                        eq.Z * ep.W - ep.Z * eq.W);
                    int nSp = splitPts.Count;
                    if (ws.SpArr == null || ws.SpArr.Length < nSp) {
                        int cap = Math.Max(nSp, ws.SpArr == null ? 16 : ws.SpArr.Length * 2);
                        ws.SpArr = new int[cap];
                        ws.SpBuf = new int[cap];
                    }
                    int[] spArr = ws.SpArr;
                    for (int j = 0; j < nSp; ++j) spArr[j] = splitPts[j];
                    if (nSp > 1)
                        merge_sort_points_along(spArr, ws.SpBuf, 0, nSp, in ds);
                    int uCount = 1;
                    for (int j = 1; j < nSp; ++j) {
                        if (compare_along(in ds, spArr[uCount - 1], spArr[j]) != 0)
                            spArr[uCount++] = spArr[j];
                    }
                    for (int j = 0; j < carriers.Count; ++j) {
                        SegCarrier cr = carriers[j];
                        int cLo = cr.P, cHi = cr.Q;
                        if (compare_along(in ds, cLo, cHi) > 0) {
                            int tmp = cLo; cLo = cHi; cHi = tmp;
                        }
                        int loIdx = 0, hiIdx = uCount;
                        while (loIdx < hiIdx) {
                            int mid = loIdx + ((hiIdx - loIdx) >> 1);
                            if (compare_along(in ds, spArr[mid], cLo) < 0)
                                loIdx = mid + 1;
                            else
                                hiIdx = mid;
                        }
                        while (loIdx < uCount && compare_along(in ds, spArr[loIdx], cHi) <= 0) {
                            (localPts ?? (localPts = new List<Index2i>())).Add(new Index2i(cr.Tri, spArr[loIdx]));
                            loIdx++;
                        }
                    }
                }

                // Allocation-only elision: an empty chunk merges as a no-op.
                // Stryker disable once Statement
                if (localSegs != null || localPts != null) {
                    chunkResults[c] = new PassChunkResult {
                        Segs = localSegs,
                        Pts = localPts
                    };
                }
            }

            if (nChunks > 1) {
                stage5ParallelDispatches++;
                gParallel.ForRange(nChunks, () => new PassWorkerScratch(), run_chunk);
            } else {
                run_chunk(0, new PassWorkerScratch());
            }
            return chunkResults;
        }

        List<Index2i>[] run_pass2c_parallel(
            List<Pass2CTask> tasks,
            List<PlaneMeshEntry> certEntries,
            List<int> certMeshes,
            List<CoplanarTrapMap> certMaps,
            TriangleBoxTree certInputTree,
            TriangleBoxTree nonEmbInputTree,
            List<int> nonEmbTris)
        {
            const int ChunkSize = 32;
            int n = tasks.Count;
            int nChunks = (n + ChunkSize - 1) / ChunkSize;
            var chunkPts = new List<Index2i>[nChunks];

            bool is_shared_flat_edge(int ta, int tb)
            {
                byte fma = flatMask[ta];
                if (fma == 0)
                    return false;
                Index3i ca = triCorners[ta];
                Index3i cb = triCorners[tb];
                for (int k = 0; k < 3; ++k) {
                    if ((fma & (1 << k)) == 0)
                        continue;
                    int ea = ca[k], eb = ca[(k + 1) % 3];
                    bool hasA = ea == cb.a || ea == cb.b || ea == cb.c;
                    bool hasB = eb == cb.a || eb == cb.b || eb == cb.c;
                    if (hasA && hasB)
                        return true;
                }
                return false;
            }

            void run_chunk(int c, Pass2CWorkerScratch ws)
            {
                int start = c * ChunkSize;
                int end = start + ChunkSize;
                if (end > n) end = n;
                List<Index2i> localPts = null;
                List<int> certHits = ws.CertHits;
                List<int> tmpHits = ws.TmpHits;

                for (int i = start; i < end; ++i) {
                    Pass2CTask t = tasks[i];
                    int v = t.Vertex, mB = t.MeshB;
                    Vector3d vp = inputCoords[v];
                    var vBox = new AxisAlignedBox3d(vp, vp);

                    if (certInputTree != null) {
                        certHits.Clear();
                        certInputTree.Query(vBox, certHits);
                        if (certHits.Count > 1) {
                            if (ws.CertHitsBuf == null || ws.CertHitsBuf.Length < certHits.Count)
                                ws.CertHitsBuf = new int[Math.Max(certHits.Count, ws.CertHitsBuf == null ? 16 : ws.CertHitsBuf.Length * 2)];
                            MergeSortInts(certHits, ws.CertHitsBuf, 0, certHits.Count);
                        }
                        for (int h = 0; h < certHits.Count; ++h) {
                            int ca = certHits[h];
                            if (certMeshes[ca] == mB)
                                continue;
                            TrapLocation loc = certMaps[ca].Locate(this, v);
                            if (loc.Kind == TrapLocationKind.Edge && loc.TriA >= 0 && loc.TriB >= 0 && is_shared_flat_edge(loc.TriA, loc.TriB)) {
                                (localPts ?? (localPts = new List<Index2i>())).Add(new Index2i(loc.TriA, v));
                                localPts.Add(new Index2i(loc.TriB, v));
                            }
                        }
                    } else {
                        for (int ca = 0; ca < certEntries.Count; ++ca) {
                            if (certMeshes[ca] == mB)
                                continue;
                            if (boxes_overlap_3d(in certEntries[ca].Box, in vBox) == false)
                                continue;
                            TrapLocation loc = certMaps[ca].Locate(this, v);
                            if (loc.Kind == TrapLocationKind.Edge && loc.TriA >= 0 && loc.TriB >= 0 && is_shared_flat_edge(loc.TriA, loc.TriB)) {
                                (localPts ?? (localPts = new List<Index2i>())).Add(new Index2i(loc.TriA, v));
                                localPts.Add(new Index2i(loc.TriB, v));
                            }
                        }
                    }

                    if (t.CheckNonEmb && nonEmbInputTree != null) {
                        tmpHits.Clear();
                        nonEmbInputTree.Query(vBox, tmpHits);
                        for (int j = 0; j < tmpHits.Count; ++j) {
                            int ui = nonEmbTris[tmpHits[j]];
                            if (triMesh[ui] == mB || regionClipped[RegionOf[ui]] == false)
                                continue;
                            byte fm = flatMask[ui];
                            if (fm == 0)
                                continue;
                            InputTriangle U = Triangles[ui];
                            Index3i uc = U.Corners;
                            for (int k = 0; k < 3; ++k) {
                                if ((fm & (1 << k)) == 0)
                                    continue;
                                int a = uc[k], b = uc[(k + 1) % 3];
                                if (v != a && v != b && Orient(U, a, b, v) == 0) {
                                    Direction de = line_direction(U, PlaneOf(4 * ui + 1 + k));
                                    if (between(in de, a, b, v))
                                        (localPts ?? (localPts = new List<Index2i>())).Add(new Index2i(ui, v));
                                }
                            }
                        }
                    }
                }

                chunkPts[c] = localPts;
            }

            if (nChunks > 1) {
                stage5ParallelDispatches++;
                gParallel.ForRange(nChunks, () => new Pass2CWorkerScratch(), run_chunk);
            } else {
                run_chunk(0, new Pass2CWorkerScratch());
            }
            return chunkPts;
        }

        void run_active_coplanar_passes(LinearCoplanarState st)
        {
            int nT = Triangles.Count;
            var triActivePlane = new int[nT];
            for (int ti = 0; ti < nT; ++ti) triActivePlane[ti] = -1;
            ActivePlaneState[] activePlanes = st.ActivePlanes;
            var lookups = new ActivePlaneLookup[activePlanes.Length];
            if (KeepCandidatePairs)
                ActivePlaneCutLists = new int[activePlanes.Length][];

            for (int apIdx = 0; apIdx < activePlanes.Length; ++apIdx) {
                ActivePlaneState ps = activePlanes[apIdx];
                CoplanarPlaneRef pr = ps.Ref;
                PlaneMeshEntry[] entries = ps.Entries;

                // Partition meshes on active plane into certified vs non-embedded (S_nonemb(p)).
                var certEntries = new List<PlaneMeshEntry>();
                var certMeshes = new List<int>();
                var certMaps = new List<CoplanarTrapMap>();
                var certEmbs = new List<CoplanarEmbeddingResult>();
                var certInputBoxes = new List<AxisAlignedBox3d>();
                var certGridBoxes = new List<AxisAlignedBox3d>();
                var certGridIndices = new List<int>();
                var certFallback = new List<int>();
                var nonEmbTris = new List<int>();
                var nonEmbInputBoxes = new List<AxisAlignedBox3d>();
                var nonEmbGridTris = new List<int>();
                var nonEmbGridBoxes = new List<AxisAlignedBox3d>();
                var nonEmbFallback = new List<int>();

                for (int ei = 0; ei < entries.Length; ++ei) {
                    PlaneMeshEntry entry = entries[ei];
                    int m = entry.Mesh;
                    List<int> tris = entry.Tris;
                    for (int i = 0; i < tris.Count; ++i)
                        triActivePlane[tris[i]] = apIdx;
                    if (entry.Embedded) {
                        int ci = certEntries.Count;
                        CoplanarRegionIndex idx = entry.Index;
                        certEntries.Add(entry);
                        certMeshes.Add(m);
                        certMaps.Add(idx.TrapMap);
                        certEmbs.Add(idx.Embedding);
                        certInputBoxes.Add(entry.Box);
                        AxisAlignedBox3d cgbox;
                        if (tris_grid_box(tris, out cgbox)) {
                            certGridBoxes.Add(cgbox);
                            certGridIndices.Add(ci);
                        } else {
                            certFallback.Add(ci);
                        }
                    } else {
                        for (int i = 0; i < tris.Count; ++i) {
                            int ti = tris[i];
                            nonEmbTris.Add(ti);
                            nonEmbInputBoxes.Add(st.Boxes[m][st.LocalIdx[ti]]);
                            AxisAlignedBox3d gbox;
                            if (tri_grid_box(Triangles[ti], out gbox)) {
                                nonEmbGridTris.Add(ti);
                                nonEmbGridBoxes.Add(gbox);
                            } else {
                                nonEmbFallback.Add(ti);
                            }
                        }
                    }
                }

                TriangleBoxTree certInputTree = certEntries.Count > 8 ? new TriangleBoxTree(certInputBoxes) : null;
                TriangleBoxTree certGridTree = certGridBoxes.Count > 8 ? new TriangleBoxTree(certGridBoxes) : null;
                TriangleBoxTree nonEmbInputTree = nonEmbTris.Count > 0 ? new TriangleBoxTree(nonEmbInputBoxes) : null;
                TriangleBoxTree nonEmbGridTree = nonEmbGridTris.Count > 0 ? new TriangleBoxTree(nonEmbGridBoxes) : null;
                lookups[apIdx] = new ActivePlaneLookup {
                    CertifiedMeshes = certMeshes.ToArray(),
                    CertifiedMaps = certMaps.ToArray(),
                    CertifiedEmbs = certEmbs.ToArray(),
                    CertifiedGridBoxes = certGridBoxes.Count > 0 ? certGridBoxes.ToArray() : null,
                    CertifiedGridIndices = certGridIndices.Count > 0 ? certGridIndices.ToArray() : null,
                    CertifiedGridTree = certGridTree,
                    CertifiedFallback = certFallback.Count > 0 ? certFallback.ToArray() : null,
                    NonEmbTris = nonEmbGridTris.ToArray(),
                    NonEmbGridTree = nonEmbGridTree,
                    NonEmbFallback = nonEmbFallback.Count > 0 ? nonEmbFallback.ToArray() : null
                };

                // Build B(p): per-owner-side real segments (non-flat sides of certified E(m,p), real sides of S_nonemb(p),
                // and deduplicated non-coplanar cuts W ∩ Pi including same-mesh self-cuts).
                var realSegs = new List<RealCoplanarSeg>();

                for (int ci = 0; ci < certEntries.Count; ++ci) {
                    PlaneMeshEntry entry = certEntries[ci];
                    int m = entry.Mesh;
                    List<int> tris = entry.Tris;
                    for (int i = 0; i < tris.Count; ++i) {
                        int ti = tris[i];
                        byte fm = flatMask[ti];
                        InputTriangle T = Triangles[ti];
                        Index3i c = T.Corners;
                        for (int k = 0; k < 3; ++k) {
                            if ((fm & (1 << k)) != 0)
                                continue; // flat edge: NEVER enters B(p) (B2)
                            realSegs.Add(new RealCoplanarSeg {
                                P = c[k], Q = c[(k + 1) % 3],
                                Line = 4 * ti + 1 + k,
                                OwnerTri = ti, OwnerMesh = m,
                                IsNonCoplanar = false,
                                Box = edge_input_box(T, k)
                            });
                        }
                    }
                }

                for (int i = 0; i < nonEmbTris.Count; ++i) {
                    int ui = nonEmbTris[i];
                    bool embSub = regionClipped[RegionOf[ui]];
                    byte fm = flatMask[ui];
                    InputTriangle U = Triangles[ui];
                    Index3i c = U.Corners;
                    int mu = triMesh[ui];
                    for (int k = 0; k < 3; ++k) {
                        if (embSub && (fm & (1 << k)) != 0)
                            continue;
                        realSegs.Add(new RealCoplanarSeg {
                            P = c[k], Q = c[(k + 1) % 3],
                            Line = 4 * ui + 1 + k,
                            OwnerTri = ui, OwnerMesh = mu,
                            IsNonCoplanar = false,
                            Box = edge_input_box(U, k)
                        });
                    }
                }

                List<int> cutList = ps.Cuts;
                if (cutList != null && cutList.Count > 0) {
                    if (cutList.Count > 1)
                        MergeSortInts(cutList, new int[cutList.Count], 0, cutList.Count);
                    List<int> effectiveCuts = KeepCandidatePairs ? new List<int>(cutList.Count) : null;
                    InputTriangle refT = pr.RefTri;
                    Vector3d r0 = input_vertex(refT, 0), r1 = input_vertex(refT, 1), r2 = input_vertex(refT, 2);
                    for (int i = 0; i < cutList.Count; ++i) {
                        int wi = cutList[i];
                        InputTriangle W = Triangles[wi];
                        int[] sW = {
                            ExactPredicates.Orient3d(r0, r1, r2, input_vertex(W, 0)),
                            ExactPredicates.Orient3d(r0, r1, r2, input_vertex(W, 1)),
                            ExactPredicates.Orient3d(r0, r1, r2, input_vertex(W, 2))
                        };
                        if ((sW[0] > 0 && sW[1] > 0 && sW[2] > 0) || (sW[0] < 0 && sW[1] < 0 && sW[2] < 0))
                            continue;
                        if (sW[0] == 0 && sW[1] == 0 && sW[2] == 0)
                            continue;
                        List<int> pts = plane_points(W, sW, 4 * pr.RefTriIndex);
                        int pa = pts[0], pb = pts.Count > 1 ? pts[pts.Count - 1] : pa;
                        if (pr.LexCompare(this, pa, pb) == 0)
                            continue; // single-point non-coplanar touch already handled in Step 6
                        if (effectiveCuts != null)
                            effectiveCuts.Add(wi);
                        realSegs.Add(new RealCoplanarSeg {
                            P = pa, Q = pb,
                            Line = 4 * wi,
                            OwnerTri = wi, OwnerMesh = W.Mesh,
                            IsNonCoplanar = true,
                            Box = st.Boxes[W.Mesh][st.LocalIdx[wi]]
                        });
                    }
                    if (effectiveCuts != null && effectiveCuts.Count > 0)
                        ActivePlaneCutLists[apIdx] = effectiveCuts.ToArray();
                }

                // Pass 2A + Pass 2B: walk each s in B(p) in parallel chunks, then commit segments/points serially in ascending order.
                if (realSegs.Count > 0) {
                    PassChunkResult[] passChunks = run_pass2ab_parallel(
                        realSegs, certEntries, certInputTree, nonEmbInputTree, nonEmbTris, st.TriCertified);
                    for (int c = 0; c < passChunks.Length; ++c) {
                        PassChunkResult cr = passChunks[c];
                        if (cr == null)
                            continue;
                        if (cr.Segs != null) {
                            for (int j = 0; j < cr.Segs.Count; ++j)
                                Triangles[cr.Segs[j].Tri].AddSegment(cr.Segs[j].Seg);
                        }
                        if (cr.Pts != null) {
                            for (int j = 0; j < cr.Pts.Count; ++j)
                                Triangles[cr.Pts[j].a].AddPoint(cr.Pts[j].b);
                        }
                    }
                }

                // Pass 2C: interior-vertex flat-edge touch pass (exact match to clip_into line 2899).
                // Collect interior vertices serially, locate in parallel chunks, and commit AddPoint serially in ascending order.
                var pass2cTasks = new List<Pass2CTask>();
                var vertList = new List<int>();
                for (int ci = 0; ci < certEntries.Count; ++ci) {
                    int mB = certMeshes[ci];
                    CoplanarEmbeddingResult embB = certEmbs[ci];
                    var nonFlatVerts = new HashSet<int>();
                    var allVerts = new HashSet<int>();
                    vertList.Clear();
                    for (int e = 0; e < embB.Edges.Count; ++e) {
                        CoplanarEdge ce = embB.Edges[e];
                        if (allVerts.Add(ce.P)) vertList.Add(ce.P);
                        if (allVerts.Add(ce.Q)) vertList.Add(ce.Q);
                        if (ce.IsFlat == false) {
                            nonFlatVerts.Add(ce.P);
                            nonFlatVerts.Add(ce.Q);
                        }
                    }
                    for (int vi = 0; vi < vertList.Count; ++vi) {
                        int v = vertList[vi];
                        if (nonFlatVerts.Contains(v))
                            continue; // boundary/non-flat vertex is already an endpoint of a segment in B(p)
                        pass2cTasks.Add(new Pass2CTask(v, mB, true));
                    }
                }

                // Symmetrically, interior vertices of regionClipped == true sub-regions inside S_nonemb(p) against certified TrapMaps.
                if (nonEmbTris.Count > 0 && certEntries.Count > 0) {
                    var nonEmbMeshes = new HashSet<int>();
                    var nonEmbMeshList = new List<int>();
                    for (int i = 0; i < nonEmbTris.Count; ++i) {
                        int mB = triMesh[nonEmbTris[i]];
                        if (nonEmbMeshes.Add(mB))
                            nonEmbMeshList.Add(mB);
                    }
                    for (int mi = 0; mi < nonEmbMeshList.Count; ++mi) {
                        int mB = nonEmbMeshList[mi];
                        var nonFlatVerts = new HashSet<int>();
                        var allVerts = new HashSet<int>();
                        vertList.Clear();
                        for (int i = 0; i < nonEmbTris.Count; ++i) {
                            int ui = nonEmbTris[i];
                            if (triMesh[ui] != mB)
                                continue;
                            bool embSub = regionClipped[RegionOf[ui]];
                            byte fm = flatMask[ui];
                            Index3i uc = triCorners[ui];
                            for (int k = 0; k < 3; ++k) {
                                int a = uc[k], b = uc[(k + 1) % 3];
                                if (allVerts.Add(a)) vertList.Add(a);
                                if (embSub == false || (fm & (1 << k)) == 0) {
                                    nonFlatVerts.Add(a);
                                    nonFlatVerts.Add(b);
                                }
                            }
                        }
                        for (int vi = 0; vi < vertList.Count; ++vi) {
                            int v = vertList[vi];
                            if (nonFlatVerts.Contains(v))
                                continue;
                            pass2cTasks.Add(new Pass2CTask(v, mB, false));
                        }
                    }
                }

                if (pass2cTasks.Count > 0) {
                    List<Index2i>[] pass2cChunks = run_pass2c_parallel(
                        pass2cTasks, certEntries, certMeshes, certMaps, certInputTree, nonEmbInputTree, nonEmbTris);
                    for (int c = 0; c < pass2cChunks.Length; ++c) {
                        List<Index2i> pts = pass2cChunks[c];
                        if (pts == null)
                            continue;
                        for (int j = 0; j < pts.Count; ++j)
                            Triangles[pts[j].a].AddPoint(pts[j].b);
                    }
                }
            }

            if (lookups.Length > 0) {
                activeCoplanar = new ActiveCoplanarData {
                    TriActivePlane = triActivePlane,
                    Planes = lookups
                };
            }
            if (crossMeshMask != null) {
                for (int apIdx = 0; apIdx < activePlanes.Length; ++apIdx) {
                    PlaneMeshEntry[] entries = activePlanes[apIdx].Entries;
                    ulong planeMask = 0;
                    for (int ei = 0; ei < entries.Length; ++ei)
                        if (entries[ei].Mesh < 64)
                            planeMask |= 1UL << entries[ei].Mesh;
                    if ((planeMask & (planeMask - 1)) == 0)
                        continue;
                    for (int ei = 0; ei < entries.Length; ++ei) {
                        int m = entries[ei].Mesh;
                        ulong other = planeMask & ~(1UL << m);
                        List<int> tris = entries[ei].Tris;
                        for (int i = 0; i < tris.Count; ++i)
                            crossMeshMask[tris[i]] |= other;
                    }
                }
            }
        }
    }
}
