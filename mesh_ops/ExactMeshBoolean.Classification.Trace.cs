// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    public partial class ExactMeshBoolean
    {
        double antipodal_input_winding(int ti, int mesh, Vector3d[] segments, out double usedBound)
        {
            OpenRegionCullEvaluations++;
            usedBound = -1;
            var t = arr.Triangles[ti];
            ExactPoint3 a = arr.Exact(t.Corners[0]), b = arr.Exact(t.Corners[1]), c = arr.Exact(t.Corners[2]);
            BigInteger wbc = b.W * c.W, wac = a.W * c.W, wab = a.W * b.W;
            ExactPoint3 cp = ExactPoint3.CreateUnreduced(
                a.X * wbc + b.X * wac + c.X * wab,
                a.Y * wbc + b.Y * wac + c.Y * wab,
                a.Z * wbc + b.Z * wac + c.Z * wab,
                3 * a.W * wbc);
            var center = new Center(cp);
            center.Input = arr.ToInputVector(cp);
            FarPoints far = antipodalFar[mesh];
            Vector3d p = center.GridDouble(far.Shift);
            double pm = Math.Abs(p.x) + Math.Abs(p.y) + Math.Abs(p.z);
            if (far.Shift > 0)
                segments = far.Segments;
            for (int attempt = 0; attempt < 20; ++attempt) {
                int j;
                int chi = front_crossings(-(ti + 2), mesh, arr.Trees[mesh], null, null, center, false, far, out j, 200 * attempt, sourceTriangle: ti);
                Vector3d x1 = -(far.Scaled[j] - p).Normalized;
                if (far.Tree != null) {
                    double wh, bh, fb;
                    if (antipodal_tree_value(p, pm, x1, chi, far.Segments, far.Tree, AntipodalTheta, 0, 0, out wh, out bh, out fb) == 0 && tree_decides(wh, bh, fb)) {
                        usedBound = bh;
                        return wh;
                    }
                }
                double w, bound;
                int status = antipodal_value(p, pm, x1, chi, segments, out w, out bound);
                if (status == 1)
                    break;
                if (status == 0) {
                    double snapped = snap_half(w, bound);
                    if (snapped != w)
                        break;
                    usedBound = bound;
                    return w;
                }
                if (attempt == 0 && AntipodalEarlyExit && far.Tree == null) {
                    bool wideImpossible;
                    double minBound = antipodal_min_bound(p, pm, segments, out wideImpossible);
                    if (wideImpossible || minBound > 1e-6)
                        break;
                }
            }
            return 0.5;
        }

        // open_winding with L1: the open meshes decided for piece i's patch take the patch's value, the first piece of a
        // patch its values evaluated there; the others as open_winding
        [MethodImpl(JitHints.Optimize)]
        int[] open_winding(int i, List<int> stack, List<int> openMeshes, PatchOpen po, Traced tr)
        {
            List<int> sparse = null;
            Center center = null;
            int k = po != null ? po.Patch[i] : -1;
            for (int j = 0; j < openMeshes.Count; ++j) {
                int m = openMeshes[j];
                int wm;
                if (k >= 0 && po.Value[k] != null && po.Value[k][j] != NotEvaluated && (po.First[k] == i || po.Decided[j][i])) {
                    wm = po.Value[k][j];
                    if (VerifyPerPatchOpenWinding && po.First[k] != i) {
                        int own = threshold_generalized(open_value(i, m, stack, ref center));
                        if (own != wm)
                            System.Threading.Interlocked.Increment(ref PerPatchMismatches);
                    }
                } else if (tr != null && tr.Has[j] != null && tr.Has[j][i]) {
                    wm = tr.Value[j][i];
                } else
                    wm = threshold_generalized(open_value(i, m, stack, ref center));
                if (wm != 0) {
                    if (sparse == null)
                        sparse = new List<int>();
                    sparse.Add(m);
                    sparse.Add(wm);
                }
            }
            return sparse == null ? noWinding : sparse.ToArray();
        }

        // the generalized winding number of open mesh m in front of piece i, as open_winding evaluates it (center: the
        // exact centroid, computed once per piece for the Antipodal meshes)
        double open_value(int i, int m, List<int> stack, ref Center center)
        {
            Vector3d[] segments;
            if (antipodalSegments.TryGetValue(m, out segments)) {
                if (center == null) {
                    center = new Center(centroid_point(arr.Output[i], false));
                    center.Input = arr.ToInputVector(center.P);
                }
                return antipodal_front_winding(i, m, stack, segments, center);
            }
            return front_generalized_winding(i, m, stack);
        }

        // the nonzero thresholded generalized winding numbers of the open meshes in front of piece i (pairs mesh,
        // winding number), as patch_winding takes them
        [MethodImpl(JitHints.Optimize)]
        int[] open_winding(int i, List<int> stack, List<int> openMeshes)
        {
            List<int> sparse = null;
            Center center = null;
            foreach (int m in openMeshes) {
                Vector3d[] segments;
                double w;
                if (antipodalSegments.TryGetValue(m, out segments)) {
                    // (the exact centroid once per piece, for all meshes on this path)
                    if (center == null) {
                        center = new Center(centroid_point(arr.Output[i], false));
                        center.Input = arr.ToInputVector(center.P);
                    }
                    w = antipodal_front_winding(i, m, stack, segments, center);
                } else
                    w = front_generalized_winding(i, m, stack);
                int wm = threshold_generalized(w);
                if (wm != 0) {
                    if (sparse == null)
                        sparse = new List<int>();
                    sparse.Add(m);
                    sparse.Add(wm);
                }
            }
            return sparse == null ? noWinding : sparse.ToArray();
        }

        // L2: per open mesh (in the order of openMeshes, Antipodal ones only) and piece: the thresholded winding number
        // where it was found by tracing (Has)
        sealed class Traced
        {
            public int[][] Value;
            public bool[][] Has;
        }

        // the boundary segments as exact grid points (the input coordinates are integers on the grid)
        ExactPoint3[] antipodal_exact(Vector3d[] segments)
        {
            var e = new ExactPoint3[segments.Length];
            for (int k = 0; k < segments.Length; ++k)
                e[k] = ExactPoint3.Create(arr.GridValue(segments[k].x, 0), arr.GridValue(segments[k].y, 1), arr.GridValue(segments[k].z, 2), BigInteger.One);
            return e;
        }

        struct AdjEdge
        {
            public int Piece;
            public byte KFrom;
            public byte KTo;
            public bool Safe;
        }

        struct CrossStep
        {
            public int P;
            public int Q;
            public byte KP;
            public byte KQ;
            public bool Safe;
        }

        /// <summary>
        /// L2 (docs/design/EXACT_BOOLEAN_TAIL_55928.md, section 3). For an open mesh M on the Antipodal path and a far
        /// point R outside the box of all meshes, the generalized winding number just in front of a piece is
        /// w = chi_R + Omega_R / (4 pi): chi_R the signed crossings of the segment from the point (displaced to the
        /// piece's front side) to R, Omega_R the boundary sum with x1 the direction away from R (antipodal_value). For two
        /// pieces p, q, the closed polygon p -> q -> R -> p crosses M as often (signed) as M's boundary pierces the triangle
        /// (p, q, R) (the linking number of the polygon with the boundary), so
        ///     chi_R(q) = chi_R(p) - I(p -> q) + N(p, q, R)
        /// with I the signed crossings of the short segment and N the signed pierces, both exact. Within each input
        /// triangle (its pieces are consecutive in the output and adjacent across their edges), the first piece is
        /// evaluated with its own ray (antipodal_front_winding) and the others, in breadth-first order across their
        /// edges, with the far point of the piece they are reached from: each value is that of an Antipodal evaluation
        /// with that ray, with the same error bound and snap. A degenerate test (a segment through an edge or vertex, a
        /// boundary segment touching the triangle) or a ray without a value within the bound falls back to the piece's
        /// own evaluation, which then carries its ray on. Pieces decided per patch (L1) are traced through but not
        /// evaluated. Deterministic: the input triangles are independent, each traced serially in a fixed order.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        Traced trace_open_winding(List<int> openMeshes, List<int>[] stack, bool[] representative, PatchOpen po)
        {
            byte[] safeEdge = safeSurfaceEdges;
            List<ExactMeshArrangement.OutputTriangle> output = arr.Output;
            int n = output.Count, no = openMeshes.Count;
            var tr = new Traced() { Value = new int[no][], Has = new bool[no][] };
            for (int j = 0; j < no; ++j)
                if (antipodalSegments.ContainsKey(openMeshes[j])) {
                    tr.Value[j] = new int[n];
                    tr.Has[j] = new bool[n];
                }
            var blocks = new List<int>();
            for (int i = 0; i < n; ++i)
                if (i == 0 || output[i].Source != output[i - 1].Source)
                    blocks.Add(i);
            blocks.Add(n);
            // (the clusters of blocks, each traced serially; the pieces' indices within their cluster)
            List<int>[] clusters = trace_clusters(blocks);
            var loc = new int[n];
            var sizes = new int[clusters.Length];
            for (int c = 0; c < clusters.Length; ++c)
                foreach (int b in clusters[c])
                    for (int i = blocks[b]; i < blocks[b + 1]; ++i)
                        loc[i] = sizes[c]++;
            tracedClusters = clusters.Length;
            // (the largest clusters first: one is traced serially, so a large one started last would run alone)
            var order = new int[clusters.Length];
            for (int c = 0; c < order.Length; ++c) {
                order[c] = c;
                sizes[c] = -sizes[c];
            }
            Array.Sort(sizes, order);
            long traced = 0, direct = 0, carried = 0, mismatches = 0, crossSteps = 0, crossFallbacks = 0, crossCandidates = 0, status1RaySkipped = 0;
            var surfaceCarriedPer = safeEdge != null ? new long[order.Length][] : null;
            var surfaceReplayedPer = safeEdge != null ? new long[order.Length] : null;
            var margins = VerifyTracedOpenWinding ? new List<double>() : null;
            var bb = new BoundaryBound[no];
            for (int j = 0; j < no; ++j)
                if (tr.Has[j] != null) {
                    bb[j] = boundary_bound(antipodalSegments[openMeshes[j]]);
                    if (TracedAcrossEdges)
                        prepare_projections(openMeshes[j]);
                }
            gParallel.ForRange(order.Length, (oc) => {
                List<int> cb = clusters[order[oc]];
                int len = -sizes[oc];
                if (len < 2 || Cancellation.IsCancellationRequested)
                    return;
                var pcs = new int[len];
                {
                    int x = 0;
                    foreach (int b in cb)
                        for (int i = blocks[b]; i < blocks[b + 1]; ++i)
                            pcs[x++] = i;
                }
                // the pieces' adjacency across their edges, in piece order (within the cluster, also across its blocks)
                var adj = new List<AdjEdge>[len];
                var at = new Dictionary<long, long>(EdgeKeyComparer.Instance);
                foreach (int i in pcs) {
                    adj[loc[i]] = new List<AdjEdge>(3);
                    var ot = output[i];
                    for (int k = 0; k < 3; ++k) {
                        long e = k == 0 ? ExactMeshArrangement.EdgeKey(ot.A, ot.B) : k == 1 ? ExactMeshArrangement.EdgeKey(ot.B, ot.C) : ExactMeshArrangement.EdgeKey(ot.C, ot.A);
                        long packed;
                        if (at.TryGetValue(e, out packed)) {
                            int o = (int)(packed >> 2);
                            byte ko = (byte)(packed & 3);
                            bool safe = safeEdge != null && safeEdge[3 * i + k] != 0;
                            adj[loc[i]].Add(new AdjEdge { Piece = o, KFrom = (byte)k, KTo = ko, Safe = safe });
                            adj[loc[o]].Add(new AdjEdge { Piece = i, KFrom = ko, KTo = (byte)k, Safe = safe });
                        } else
                            at[e] = ((long)i << 2) | (uint)k;
                    }
                }
                var centers = new Center[len];
                // (one local frame per input triangle: its corners, far points and boundary ends cached)
                var frames = new Dictionary<int, LocalFrame>();
                Func<int, LocalFrame> frameOf = (i) => {
                    int src = output[i].Source;
                    LocalFrame fr;
                    if (frames.TryGetValue(src, out fr) == false)
                        frames[src] = fr = new LocalFrame(this, arr.Triangles[src]);
                    return fr;
                };
                Func<int, Center> center = (i) => centers[loc[i]] ?? (centers[loc[i]] = new Center(this, output[i], frameOf(i)));
                // (T5: a block of few pieces reached by a step from another input triangle takes that one's frame where its
                // corners lie near the origin, so that the step needs no second centroid and the corners are converted once;
                // the frame's origin only sets the filters' precision, which the error bounds carry; a heuristic)
                var blockSize = new Dictionary<int, int>();
                foreach (int b in cb)
                    blockSize[output[blocks[b]].Source] = blocks[b + 1] - blocks[b];
                Action<int, int> shareFrame = (p, q) => {
                    int sq = output[q].Source;
                    if (frames.ContainsKey(sq) || blockSize[sq] > TraceCrossMaxPieces)
                        return;
                    LocalFrame fp = frameOf(p);
                    var tq = arr.Triangles[sq];
                    double diam = 0, dist = 0;
                    for (int k = 0; k < 3; ++k) {
                        Vector3d a = corner_double(tq.Corners[k]), c = corner_double(tq.Corners[(k + 1) % 3]);
                        diam = MathUtil.MaxExact(diam, max_abs(a - c));
                        dist = MathUtil.MaxExact(dist, max_abs(a - fp.Origin));
                    }
                    if (dist <= 16 * diam)
                        frames[sq] = fp;
                };
                // (whether input triangle u lies exactly in input triangle t's plane, per pair, where a test needs it: T5's
                // zero of the pierce test, and a centroid's side of a plane its own triangle lies in)
                var sides = new Dictionary<long, int>(EdgeKeyComparer.Instance);
                Func<int, int, int> interiorSide = (t, u) => {
                    long key = ((long)t << 32) | (uint)u;
                    int c;
                    if (sides.TryGetValue(key, out c) == false)
                        sides[key] = c = interior_side(arr.Triangles[t], arr.Triangles[u], arr);
                    return c;
                };
                Func<int, int, bool> samePlane = (t, u) => interiorSide(t, u) == 0;
                // (#1047: local_side's sides where its filter fails, memoized per active BFS piece and recycled once
                // the piece leaves both queue and crossQueue: same hit/miss behavior as a cluster-wide dictionary with
                // L1-sized per-piece tables and O(frontier) memory instead of O(pieces * meshes))
                var pieceMemo = MemoTracedSides ? new PieceSideCache[len] : null;
                var memoPool = MemoTracedSides ? new Stack<PieceSideCache>() : null;
                var pending = MemoTracedSides ? new int[len] : null;
                var chi = new int[len];
                var far = new int[len];
                var thr = new int[len];         // the threshold of a piece where known (its own value, or carried)
                var rem = new double[len];      // its margin left for carrying the threshold on (<= 0: none)
                var seen = new bool[len];
                var queue = new Queue<int>();
                var crossQueue = new Queue<CrossStep>();
                var boxes = new double[6 * len];
                var hasBox = new bool[len];
                bool useSurface = safeEdge != null;
                var hasChi = useSurface ? new bool[len] : null;
                var stepParent = useSurface ? new int[len] : null;
                var edgeDists = useSurface ? new double[3 * len] : null;
                if (useSurface)
                    for (int idx = 0; idx < len; ++idx)
                        edgeDists[3 * idx] = -1;
                var pieceGrad = useSurface ? new double[len] : null;
                var replayChain = useSurface ? new List<int>(64) : null;
                var mySurfaceCarried = useSurface ? new long[no] : null;
                long mySurfaceReplayed = 0;
                for (int j = 0; j < no; ++j) {
                    if (tr.Has[j] == null)
                        continue;
                    int m = openMeshes[j];
                    Vector3d[] segments = antipodalSegments[m];
                    bool useSurfaceJ = useSurface && segments.Length / 2 <= SurfaceCarryMaxBoundarySegments;
                    long mySurfaceCarriedJ = 0;
                    Array.Clear(seen, 0, len);
                    if (useSurfaceJ)
                        for (int idx = 0; idx < len; ++idx)
                            pieceGrad[idx] = -1;
                    // (the triangles of m that the segments between an input triangle's centroids can cross: those whose
                    // boxes meet the input triangle's, in a grid of those boxes in the triangle's plane)
                    var grids = new Dictionary<int, CrossingGrid>();
                    Func<int, CrossingGrid> grid = (i) => {
                        int src = output[i].Source;
                        CrossingGrid gr;
                        if (grids.TryGetValue(src, out gr) == false)
                            grids[src] = gr = new CrossingGrid(this, arr.Triangles[src], m);
                        return gr;
                    };
                    // (per far point: the boundary segments that can pierce a triangle of two of an input triangle's centroids
                    // and the far point, those meeting the tetrahedron of the input triangle and the far point; for a step
                    // between two input triangles, the hull of both and the far point)
                    // (per far point, keyed by the pair of input triangles)
                    var pierceCandidates = new Dictionary<long, int[]>[antipodalFar[m].R.Length];
                    Func<int, int, int, int[]> candidates = (p, q, f) => {
                        int sp = output[p].Source, sq = output[q].Source;
                        int lo = Math.Min(sp, sq), hi = Math.Max(sp, sq);
                        long key = ((long)lo << 32) | (uint)hi;
                        var byPair = pierceCandidates[f] ?? (pierceCandidates[f] = new Dictionary<long, int[]>(EdgeKeyComparer.Instance));
                        int[] c;
                        if (byPair.TryGetValue(key, out c) == false)
                            byPair[key] = c = sp == sq ? pierce_candidates(arr.Triangles[sp], m, f) : pierce_candidates(arr.Triangles[lo], arr.Triangles[hi], m, f);
                        return c;
                    };
                    // (T5: the boundary's terms split at the box of the cluster's pieces, when first needed)
                    ClusterBound cbj = null;
                    Func<ClusterBound> clusterBound = () => ensure_cluster_bound(ref cbj, pcs, boxes, useSurfaceJ ? edgeDists : null, hasBox, loc, bb[j]);
                    for (int x = 0; x < len; ++x) {
                        int r = pcs[x];
                        if (seen[loc[r]])
                            continue;
                        // a reference: its own ray
                        seen[loc[r]] = true;
                        direct_reference(r, m, j, stack, segments, center(r), representative, po, tr, chi, far, thr, rem, loc, ref direct);
                        if (useSurfaceJ) {
                            hasChi[loc[r]] = true;
                            stepParent[loc[r]] = -1;
                        }
                        queue.Enqueue(r);
                        if (pending != null)
                            pending[loc[r]] = 1;
                        // (T5: the pieces of a block first, across its own edges, by its partners' grid; a step into another
                        // block only when the queue of the blocks entered so far is empty, in the order the steps were found)
                        while (queue.Count > 0 || crossQueue.Count > 0) {
                            int p, only = -1;
                            bool onlySafe = false;
                            byte onlyKP = 0, onlyKQ = 0;
                            if (queue.Count > 0)
                                p = queue.Dequeue();
                            else {
                                CrossStep cs = crossQueue.Dequeue();
                                p = cs.P;
                                only = cs.Q;
                                onlyKP = cs.KP;
                                onlyKQ = cs.KQ;
                                onlySafe = cs.Safe;
                                if (seen[loc[only]]) {
                                    if (pending != null && --pending[loc[p]] == 0)
                                        release_side_memo(pieceMemo, memoPool, loc[p]);
                                    continue;
                                }
                            }
                            List<AdjEdge> neighbours = adj[loc[p]];
                            for (int ni = 0; ni < (only >= 0 ? 1 : neighbours.Count); ++ni) {
                                int q = only >= 0 ? only : neighbours[ni].Piece;
                                byte kp = only >= 0 ? onlyKP : neighbours[ni].KFrom;
                                byte kq = only >= 0 ? onlyKQ : neighbours[ni].KTo;
                                bool isSafe = only >= 0 ? onlySafe : neighbours[ni].Safe;
                                if (seen[loc[q]])
                                    continue;
                                if (only < 0 && output[q].Source != output[p].Source) {
                                    // (only into a block of few pieces: a larger one takes its own reference, whose ray
                                    // serves all its pieces, cheaper than a step's box-tree candidates in a dense region)
                                    if (blockSize[output[q].Source] <= TraceCrossMaxPieces) {
                                        crossQueue.Enqueue(new CrossStep { P = p, Q = q, KP = kp, KQ = kq, Safe = isSafe });
                                        if (pending != null)
                                            pending[loc[p]]++;
                                    }
                                    continue;
                                }
                                seen[loc[q]] = true;
                                queue.Enqueue(q);
                                if (pending != null)
                                    pending[loc[q]] = 1;
                                bool wanted = representative[q] && decided_per_patch(po, q, j) == false;
                                // (#2409 lever 1, strict lazy-chi: across a safe interior edge, crossed == 0 along the
                                // two-segment surface path [c_p, m_e] U [m_e, c_q], so where p's margin covers the
                                // Biot-Savart bound along that path we carry thr without running carried_crossings, and
                                // defer chi to be materialized from the nearest materialized ancestor only if a later
                                // step needs it)
                                if (useSurfaceJ && isSafe && far[loc[p]] >= 0 && rem[loc[p]] > 0) {
                                    double sStep = surface_step_bound(p, kp, q, kq, pcs, boxes, edgeDists, hasBox, pieceGrad, loc, bb[j], ref cbj);
                                    if (rem[loc[p]] - sStep > 0) {
                                        far[loc[q]] = far[loc[p]];
                                        thr[loc[q]] = thr[loc[p]];
                                        rem[loc[q]] = rem[loc[p]] - sStep;
                                        hasChi[loc[q]] = false;
                                        stepParent[loc[q]] = p;
                                        mySurfaceCarriedJ++;
                                        if (wanted) {
                                            tr.Value[j][q] = thr[loc[q]];
                                            tr.Has[j][q] = true;
                                            System.Threading.Interlocked.Increment(ref carried);
                                            if (VerifyTracedOpenWinding) {
                                                var vc = new Center(centroid_point(output[q], false));
                                                vc.Input = arr.ToInputVector(vc.P);
                                                verify_traced(q, m, j, stack, segments, vc, tr, ref mismatches, margins);
                                            }
                                        }
                                        continue;
                                    }
                                }
                                int cur = p;
                                int replayCount = 0;
                                if (useSurfaceJ && hasChi[loc[p]] == false) {
                                    replayChain.Clear();
                                    while (hasChi[loc[cur]] == false) {
                                        replayChain.Add(cur);
                                        cur = stepParent[loc[cur]];
                                    }
                                    replayCount = replayChain.Count;
                                }
                                for (int stepIdx = replayCount; stepIdx >= 0; --stepIdx) {
                                    bool isReplay = stepIdx > 0;
                                    int sp = isReplay ? cur : p;
                                    int sq = isReplay ? replayChain[stepIdx - 1] : q;
                                    if (isReplay) {
                                        cur = sq;
                                        mySurfaceReplayed++;
                                    } else if (replayCount > 0 && isSafe && far[loc[p]] >= 0 && rem[loc[p]] > 0) {
                                        double sStep = surface_step_bound(p, kp, q, kq, pcs, boxes, edgeDists, hasBox, pieceGrad, loc, bb[j], ref cbj);
                                        if (rem[loc[p]] - sStep > 0) {
                                            far[loc[q]] = far[loc[p]];
                                            thr[loc[q]] = thr[loc[p]];
                                            rem[loc[q]] = rem[loc[p]] - sStep;
                                            hasChi[loc[q]] = false;
                                            stepParent[loc[q]] = p;
                                            mySurfaceCarriedJ++;
                                            if (wanted) {
                                                tr.Value[j][q] = thr[loc[q]];
                                                tr.Has[j][q] = true;
                                                System.Threading.Interlocked.Increment(ref carried);
                                                if (VerifyTracedOpenWinding) {
                                                    var vc = new Center(centroid_point(output[q], false));
                                                    vc.Input = arr.ToInputVector(vc.P);
                                                    verify_traced(q, m, j, stack, segments, vc, tr, ref mismatches, margins);
                                                }
                                            }
                                            break;
                                        }
                                    }
                                    if (useSurfaceJ) {
                                        hasChi[loc[sq]] = true;
                                        stepParent[loc[sq]] = -1;
                                    }
                                    int f = far[loc[sp]], delta = 0, crossed = 0;
                                    // (T5: a step into another input triangle, in sp's frame with sq's centroid from its corners there,
                                    // M's crossing candidates from its box tree; design note section 4)
                                    bool cross = output[sq].Source != output[sp].Source;
                                    if (cross && TraceShareFrames)
                                        shareFrame(sp, sq);
                                    Center cpq = cross && frameOf(sq) != frameOf(sp) ? new Center(this, output[sq], frameOf(sp), center(sq)) : center(sq);
                                    PieceSideCache mp = pieceMemo != null ? pieceMemo[loc[sp]] : null;
                                    PieceSideCache mq = pieceMemo != null ? pieceMemo[loc[sq]] : null;
                                    bool stepped = f >= 0 && carried_crossings(sp, sq, m, f, center(sp), cpq, cross ? null : grid(sp), candidates(sp, sq, f), frameOf(sp),
                                        cross == false || samePlane(output[sp].Source, output[sq].Source), interiorSide, ref mp, ref mq, memoPool, out delta, out crossed, ref crossCandidates);
                                    if (pieceMemo != null) {
                                        pieceMemo[loc[sp]] = mp;
                                        pieceMemo[loc[sq]] = mq;
                                        if (isReplay) {
                                            if (pending[loc[sp]] == 0)
                                                release_side_memo(pieceMemo, memoPool, loc[sp]);
                                            if (pending[loc[sq]] == 0)
                                                release_side_memo(pieceMemo, memoPool, loc[sq]);
                                        }
                                    }
                                    if (cross) {
                                        System.Threading.Interlocked.Increment(ref crossSteps);
                                        if (stepped == false)
                                            System.Threading.Interlocked.Increment(ref crossFallbacks);
                                    }
                                    if (stepped) {
                                        chi[loc[sq]] = chi[loc[sp]] + delta;
                                        far[loc[sq]] = f;
                                        // the threshold carried from sp where the bound of the change along the segment keeps it
                                        // within sp's margin: w(sq) = w(sp) - crossed + (a continuous change at most the bound)
                                        if (rem[loc[sp]] > 0) {
                                            double step = carry_bound(sp, sq, center(sp), cpq, boxes, hasBox, loc, bb[j], clusterBound());
                                            if (rem[loc[sp]] - step > 0) {
                                                rem[loc[sq]] = rem[loc[sp]] - step;
                                                thr[loc[sq]] = thr[loc[sp]] - crossed;
                                                if (isReplay == false && wanted) {
                                                    tr.Value[j][sq] = thr[loc[sq]];
                                                    tr.Has[j][sq] = true;
                                                    System.Threading.Interlocked.Increment(ref carried);
                                                    verify_traced(sq, m, j, stack, segments, center(sq), tr, ref mismatches, margins);
                                                }
                                                continue;
                                            }
                                        }
                                        rem[loc[sq]] = -1;
                                        bool wantedStep = isReplay ? (representative[sq] && decided_per_patch(po, sq, j) == false) : wanted;
                                        if (wantedStep == false)
                                            continue;
                                        double w = 0, bound = 0, ge;
                                        Center cq = center(sq);
                                        // (the boundary sum at the centroid's approximation: its error, sqrt(3) times the bound
                                        // per coordinate, enters the terms' errors, and the direction to the far point's)
                                        Vector3d g = cq.Approx(out ge);
                                        // (#719: at the mesh's scale, exact: a power of two, and an approximation too large for
                                        // doubles is infinite at any scale, the evaluation then at the exact centroid)
                                        FarPoints farM = antipodalFar[m];
                                        Vector3d[] segs = segments;
                                        if (farM.Shift > 0) {
                                            g *= farM.Scale;
                                            ge *= farM.Scale;
                                            segs = farM.Segments;
                                        }
                                        double pm = Math.Abs(g.x) + Math.Abs(g.y) + Math.Abs(g.z);
                                        Vector3d toFar = farM.Scaled[f] - g;
                                        Vector3d x1 = -toFar.Normalized;
                                        double pointError = 1.7320508075688774 * ge * (1 + 1e-15);
                                        // (a value at the approximation, with a bound up to 1e-4, is taken only where it gives
                                        // what the evaluation at the exact centroid with this ray gives: that one's bound is
                                        // within a factor 1.001 of roundingBound, the bound without the approximation's error
                                        // (the displacement changes each distance and each term's conditioning by at most the
                                        // relative amounts the full bound's terms already carry, below pi 1e-4), so with
                                        // roundingBound <= 0.99e-6 it gives a value, w_ref, within 1.001 roundingBound of the true
                                        // one, and w is within bound of it. If |w - h| > bound + 2.002 roundingBound for the
                                        // nearest half-integer h, then |w_ref - h| exceeds w_ref's bound (it does not snap), w
                                        // does not snap either, and no half-integer lies between w and w_ref: the same
                                        // threshold. Else the exact centroid, rare)
                                        double roundingBound;
                                        // (lever 1: the hierarchical sum first, taken where its interval decides the threshold of the
                                        // full sum at the exact centroid, design note section 2; else as before)
                                        int status = -1;
                                        if (farM.Tree != null) {
                                            double wh, bh;
                                            double fb;
                                            if (antipodal_tree_value(g, pm, x1, chi[loc[sq]], segs, farM.Tree, AntipodalTheta, pointError,
                                                    2 * pointError / toFar.Length, out wh, out bh, out fb) == 0 && tree_decides(wh, bh, fb)) {
                                                w = wh;
                                                bound = bh;
                                                status = 0;
                                                System.Threading.Interlocked.Increment(ref hierUsed);
                                            } else
                                                System.Threading.Interlocked.Increment(ref hierFallbacks);
                                        }
                                        if (status < 0) {
                                        status = antipodal_value(g, pm, x1, chi[loc[sq]], segs, out w, out bound, out roundingBound,
                                            pointError, 2 * pointError / toFar.Length, 1e-4);
                                        if (status == 0 && !(Math.Abs(w - (Math.Floor(w) + 0.5)) > bound + 2.002 * roundingBound && roundingBound <= 0.99e-6))
                                            status = 2;
                                        }
                                        if (status != 0) {
                                            // (no value within the bound at the approximation, or undecided there: at the exact
                                            // centroid, as an Antipodal evaluation with this ray computes it)
                                            g = cq.GridDouble(farM.Shift);
                                            pm = Math.Abs(g.x) + Math.Abs(g.y) + Math.Abs(g.z);
                                            x1 = -(farM.Scaled[f] - g).Normalized;
                                            status = antipodal_value(g, pm, x1, chi[loc[sq]], segs, out w, out bound);
                                        }
                                        // (#1587 / #2371 PR 3: status 1 at the exact centroid means a segment k1 triggers
                                        // !(tol < 0.01) or ab.Length <= tol, which depends only on (g, pm, segs) and never
                                        // on the ray x1 or chi. Thus direct_reference's antipodal_front_winding cannot
                                        // succeed via antipodal_tree_value (tree_term / fullBound rejects k1), the 20-ray
                                        // loop, or the wide-bound loop, and always reaches the rim branch with usedChi = 0,
                                        // usedFar = -1, usedBound = -1. Resolve the rim branch directly without casting
                                        // the redundant front_crossings ray, while keeping far[loc[sq]] = -1 and
                                        // chi[loc[sq]] = 0 so downstream BFS stays bit-identical to direct_reference.)
                                        if (status == 0) {
                                            double value = snap_half(w, bound);
                                            if (value != w)
                                                System.Threading.Interlocked.Increment(ref antipodalSnapped);
                                            thr[loc[sq]] = threshold_generalized(value);
                                            rem[loc[sq]] = value == w ? Math.Abs(w - (Math.Floor(w) + 0.5)) - bound - 2e-6 : -1;
                                            if (isReplay == false) {
                                                tr.Value[j][sq] = thr[loc[sq]];
                                                tr.Has[j][sq] = true;
                                                System.Threading.Interlocked.Increment(ref traced);
                                                verify_traced(sq, m, j, stack, segments, cq, tr, ref mismatches, margins);
                                            }
                                            continue;
                                        }
                                        if (status == 1) {
                                            System.Threading.Interlocked.Increment(ref antipodalUndecided);
                                            System.Threading.Interlocked.Increment(ref antipodalUnresolved);
                                            double rimW = 0.5;
                                            if (UnresolvedByFastWinding) {
                                                System.Threading.Interlocked.Increment(ref antipodalFastWinding);
                                                rimW = front_generalized_winding(sq, m, stack[sq]);
                                            }
                                            chi[loc[sq]] = 0;
                                            far[loc[sq]] = -1;
                                            thr[loc[sq]] = threshold_generalized(rimW);
                                            if (isReplay == false) {
                                                tr.Value[j][sq] = thr[loc[sq]];
                                                tr.Has[j][sq] = true;
                                            }
                                            System.Threading.Interlocked.Increment(ref direct);
                                            System.Threading.Interlocked.Increment(ref status1RaySkipped);
                                            continue;
                                        }
                                    }
                                    // (a degenerate test, or no value within the bound with this ray: the piece's own ray)
                                    direct_reference(sq, m, j, stack, segments, center(sq), isReplay ? null : representative, po, tr, chi, far, thr, rem, loc, ref direct);
                                }
                            }
                            if (pending != null && --pending[loc[p]] == 0)
                                release_side_memo(pieceMemo, memoPool, loc[p]);
                        }
                    }
                    if (useSurface)
                        mySurfaceCarried[j] = mySurfaceCarriedJ;
                }
                if (useSurface) {
                    surfaceCarriedPer[oc] = mySurfaceCarried;
                    surfaceReplayedPer[oc] = mySurfaceReplayed;
                }
            });
            tracedCount = traced;
            tracedDirect = direct;
            tracedCarried = carried;
            tracedCrossSteps = crossSteps;
            tracedCrossFallbacks = crossFallbacks;
            tracedCrossCandidates = crossCandidates;
            TracedStatus1RaySkipped = status1RaySkipped;
            if (surfaceCarriedPer != null) {
                long sc = 0, sr = 0;
                var perMesh = new long[arr.Meshes.Count];
                for (int oc = 0; oc < order.Length; ++oc) {
                    sr += surfaceReplayedPer[oc];
                    long[] row = surfaceCarriedPer[oc];
                    if (row != null) {
                        for (int j = 0; j < no; ++j) {
                            long v = row[j];
                            sc += v;
                            perMesh[openMeshes[j]] += v;
                        }
                    }
                }
                TracedSurfaceCarried = sc;
                TracedSurfaceReplayed = sr;
                TracedSurfaceCarriedPerMesh = perMesh;
            }
            TracedMismatches = mismatches;
            TracedMismatchMargins = margins;
            return tr;
        }

        // #1047: return a retired BFS piece's side memo to the cluster pool (dropping oversized tables so they are not pinned)
        static void release_side_memo(PieceSideCache[] pieceMemo, Stack<PieceSideCache> memoPool, int lp)
        {
            PieceSideCache c = pieceMemo[lp];
            if (c != null) {
                pieceMemo[lp] = null;
                if (c.Capacity <= 1024) {
                    c.Clear();
                    memoPool.Push(c);
                }
            }
        }

        // whether L1 decided open mesh j for piece i (or i is its patch's first piece, evaluated there)
        static bool decided_per_patch(PatchOpen po, int i, int j)
        {
            if (po == null || po.Decided[j] == null)
                return false;
            int k = po.Patch[i];
            return po.Decided[j][i] || (k >= 0 && po.First[k] == i && po.Value[k] != null && po.Value[k][j] != NotEvaluated);
        }

        // L2: piece i evaluated with its own ray, its crossings and far point recorded for the pieces traced from it
        void direct_reference(int i, int m, int j, List<int>[] stack, Vector3d[] segments, Center c, bool[] representative, PatchOpen po,
            Traced tr, int[] chi, int[] far, int[] thr, double[] rem, int[] loc, ref long direct)
        {
            double bound;
            int x, f;
            double w = antipodal_front_winding(i, m, stack[i], segments, c, out bound, out x, out f);
            chi[loc[i]] = x;
            far[loc[i]] = f;
            thr[loc[i]] = threshold_generalized(w);
            rem[loc[i]] = bound >= 0 ? Math.Abs(w - (Math.Floor(w) + 0.5)) - bound - 2e-6 : -1;
            System.Threading.Interlocked.Increment(ref direct);
            if (representative != null && representative[i] && decided_per_patch(po, i, j) == false) {
                tr.Value[j][i] = thr[loc[i]];
                tr.Has[j][i] = true;
            }
        }

        [MethodImpl(JitHints.Optimize)]
        ClusterBound ensure_cluster_bound(ref ClusterBound cbj, int[] pcs, double[] boxes, double[] edgeDists, bool[] hasBox, int[] loc, BoundaryBound b)
        {
            if (b.NodeCount != null)
                return null;
            if (cbj == null && TracedAcrossEdges) {
                var cbox = new[] { double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity,
                    double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity };
                foreach (int i in pcs) {
                    if (edgeDists != null)
                        ensure_piece_box_and_dists(i, boxes, edgeDists, hasBox, loc);
                    else
                        piece_box(i, boxes, hasBox, loc);
                    for (int k = 0; k < 3; ++k) {
                        cbox[k] = MathUtil.MinExact(cbox[k], boxes[6 * loc[i] + k]);
                        cbox[k + 3] = MathUtil.MaxExact(cbox[k + 3], boxes[6 * loc[i] + k + 3]);
                    }
                }
                cbj = cluster_bound(cbox, b);
            }
            return cbj;
        }

        [MethodImpl(JitHints.Optimize)]
        double piece_grad_bound(int pi, int[] pcs, double[] boxes, double[] edgeDists, bool[] hasBox, double[] pieceGrad, int[] loc, BoundaryBound b, ref ClusterBound cbj)
        {
            int lpi = loc[pi];
            double g = pieceGrad[lpi];
            if (g >= 0)
                return g;
            ensure_piece_box_and_dists(pi, boxes, edgeDists, hasBox, loc);
            g = gradient_bound(boxes, 6 * lpi, b, ensure_cluster_bound(ref cbj, pcs, boxes, edgeDists, hasBox, loc, b));
            pieceGrad[lpi] = g;
            return g;
        }

        // #2409 lever 1: Biot-Savart upper bound of |w_M^+(c_q) - w_M^+(c_p)| along the two-segment surface path
        // [c_p, m_e] U [m_e, c_q] across a safe interior edge e (local edge kp of p, kq of q): G(box(p)) * |m_e - c_p| +
        // G(box(q)) * |c_q - m_e|, multiplied by (1 + 1e-12) to cover the final addition and rounding.
        [MethodImpl(JitHints.Optimize)]
        double surface_step_bound(int p, byte kp, int q, byte kq, int[] pcs, double[] boxes, double[] edgeDists, bool[] hasBox, double[] pieceGrad, int[] loc, BoundaryBound b, ref ClusterBound cbj)
        {
            double gp = piece_grad_bound(p, pcs, boxes, edgeDists, hasBox, pieceGrad, loc, b, ref cbj);
            double gq = piece_grad_bound(q, pcs, boxes, edgeDists, hasBox, pieceGrad, loc, b, ref cbj);
            return (gp * edgeDists[3 * loc[p] + kp] + gq * edgeDists[3 * loc[q] + kq]) * (1 + 1e-12);
        }

        /// <summary>
        /// #2409 lever 1: upper bound on the Euclidean distance |m_e - c_p| from a piece's centroid c_p = (P_u + P_v + P_w) / 3
        /// to the midpoint m_e = (P_u + P_v) / 2 of its edge (P_u, P_v), where u, v, w are the grid approximations (arr.Approx)
        /// with per-coordinate error sum err = e_u + e_v + e_w.
        /// Derivation: m_e - c_p = V / 6 with V = (P_u - P_w) + (P_v - P_w). Let V_a = (u - w) + (v - w) and
        /// d = fl(fl(u - w) + fl(v - w)). Then:
        ///   |V - V_a|_2 &lt;= sqrt(3) * (e_u + e_v + 2 e_w) &lt;= 2 sqrt(3) * err / (1 - u)^2 &lt; 3.5 * err;
        ///   |V_a - d|_2 &lt;= |V_a - d|_1 &lt;= u (2 + u) K_true &lt;= 2.0001u K_c &lt; (4u) K_c, where K_c = (|u|_1 + |v|_1) + 2 |w|_1
        ///     (deepest term 4 roundings: K_true &lt;= K_c (1 + 4.0001u), and 4u = 2^-51 is exact);
        ///   |d|_2 &lt;= d.Length (1 + 4u).
        /// Together |V|_2 &lt;= (d.Length + 3.5 err + 4u K_c) (1 + 4u). The two sums, division by 6.0 (exact), product with
        /// Factor(k), and caller's product gp * result round down by at most (1 - u)^5: (1 - u)^5 f &gt;= 1 + 4u needs
        /// f &gt;= 1 + 9.0001u, so k = 14 (n = 9, c = 5, matching carry_length). NaN (e.g. Inf + (-Inf)) maps to +infinity.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static double midpoint_to_centroid_bound(Vector3d u, Vector3d v, Vector3d w, double err)
        {
            Vector3d d = (u - w) + (v - w);
            double k = (Math.Abs(u.x) + Math.Abs(u.y) + Math.Abs(u.z))
                + (Math.Abs(v.x) + Math.Abs(v.y) + Math.Abs(v.z))
                + 2 * (Math.Abs(w.x) + Math.Abs(w.y) + Math.Abs(w.z));
            double res = (((d.Length + 3.5 * err) + k * (4 * U)) / 6.0) * Factor(14);
            return double.IsNaN(res) ? double.PositiveInfinity : res;
        }

        // tests (VerifyTracedOpenWinding): piece q's own evaluation against its traced threshold
        void verify_traced(int q, int m, int j, List<int>[] stack, Vector3d[] segments, Center c, Traced tr, ref long mismatches, List<double> margins)
        {
            if (VerifyTracedOpenWinding == false)
                return;
            double ownBound;
            double own = antipodal_front_winding(q, m, stack[q], segments, c, out ownBound);
            if (threshold_generalized(own) != tr.Value[j][q]) {
                System.Threading.Interlocked.Increment(ref mismatches);
                // (-1: the piece's own evaluation is undecided or snapped, so either threshold is the Antipodal Method's)
                lock (margins)
                    margins.Add(ownBound < 0 ? -1 : Math.Abs(own - (Math.Floor(own) + 0.5)));
            }
        }

        /// <summary>
        /// L2: a bound of the change of open mesh's winding number along the segment between the centroids of p and q,
        /// apart from its jumps where the segment crosses the mesh: the segment lies in the box of the two pieces (their
        /// corners' approximations widened by their error bounds), where |grad w| is at most G (the Biot-Savart bound of
        /// L1, piece_cost), times its length; +infinity where that box comes within 1e-3 of the coordinates' size of a
        /// boundary segment
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        double carry_bound(int p, int q, Center cp, Center cq, double[] boxes, bool[] hasBox, int[] loc, BoundaryBound b, ClusterBound cb = null)
        {
            // (lever 4: one box per thread, every entry written below; gradient_bound only reads it)
            double[] box = carryBox ?? (carryBox = new double[6]);
            piece_box(p, boxes, hasBox, loc);
            piece_box(q, boxes, hasBox, loc);
            for (int k = 0; k < 3; ++k) {
                box[k] = MathUtil.MinExact(boxes[6 * loc[p] + k], boxes[6 * loc[q] + k]);
                box[k + 3] = MathUtil.MaxExact(boxes[6 * loc[p] + k + 3], boxes[6 * loc[q] + k + 3]);
            }
            // (the distance in the local frame: its errors are relative to the input triangle, not to the model)
            double ep, eq;
            Vector3d gp = cp.Local(out ep), gq = cq.Local(out eq);
            double length = carry_length(gp, gq, ep, eq);
            if (double.IsNaN(length))
                return double.PositiveInfinity;
            return gradient_bound(box, b, cb) * length;
        }

        /// <summary>
        /// An upper bound of the distance of the exact points whose approximations are gp and gq, off by at most ep and eq per
        /// coordinate (carry_bound, #1350), times the product with G that the caller takes. Derivation: |c_p - c_q| &lt;= |gp -
        /// gq| + sqrt(3) (ep + eq), and the computed distance D_c has |gp - gq| &lt;= D_c (1 + 4u) (n = 4, as in boundary_bound),
        /// with D_c &lt;= K (1 + 4u), K = |gp|_1 + |gq|_1, so D_c (1 + 4u) &lt;= D_c + 4u K (1 + 4u); K_true &lt;= K_c (1 + 4u) (5
        /// roundings, the deepest term 3) and W = K_c 2^-51 is exact: 4u K (1 + 4u) &lt;= W (1 + 8u). Q = fl(sqrt3_c fl(ep + eq))
        /// with sqrt3_c = 1.7320508075688774 > sqrt(3): sqrt(3) (ep + eq) &lt;= Q (1 + 3u). Together |c_p - c_q| &lt;= (D_c + Q + W) (1
        /// + 8u), the sum S = fl(fl(D_c + Q) + W) >= (D_c + Q + W) (1 - u)^2, so |c_p - c_q| &lt;= S (1 + 10.0001u). The result
        /// fl(S f) and then the caller's fl(G * result) round down by u each: f (1 - u)^2 >= 1 + 10.0001u needs f >= 1 +
        /// 12.0002u, so k = 14 (n = 10, c = 4). Before: (D_c + sqrt3_c (ep + eq) + 1e-15 K_c) (1 + 1e-12). No underflow
        /// is assumed (the centroids of pieces of input triangles are far from 2^-1000 of the model)
        /// </summary>
        internal static double carry_length(Vector3d gp, Vector3d gq, double ep, double eq)
        {
            double k = (Math.Abs(gp.x) + Math.Abs(gp.y) + Math.Abs(gp.z)) + (Math.Abs(gq.x) + Math.Abs(gq.y) + Math.Abs(gq.z));
            return ((gp.Distance(gq) + 1.7320508075688774 * (ep + eq)) + k * (4 * U)) * Factor(14);
        }

        [ThreadStatic] static double[] carryBox;

        // the box of piece i (grid coordinates, the corners' approximations widened by their error bounds), cached
        void piece_box(int i, double[] boxes, bool[] hasBox, int[] loc)
        {
            if (hasBox[loc[i]])
                return;
            var ot = arr.Output[i];
            Vector3d pa = arr.Approx(ot.A), pb = arr.Approx(ot.B), pc = arr.Approx(ot.C);
            double err = arr.ApproxError(ot.A) + arr.ApproxError(ot.B) + arr.ApproxError(ot.C);
            for (int k = 0; k < 3; ++k) {
                boxes[6 * loc[i] + k] = MathUtil.MinExact(pa[k], MathUtil.MinExact(pb[k], pc[k])) - err;
                boxes[6 * loc[i] + k + 3] = MathUtil.MaxExact(pa[k], MathUtil.MaxExact(pb[k], pc[k])) + err;
            }
            hasBox[loc[i]] = true;
        }

        // #2409 lever 1: populate both boxes[6*li..] and edgeDists[3*li..] for piece i (also handles pieces whose box
        // was already cached by piece_box before their first surface-carry query)
        void ensure_piece_box_and_dists(int i, double[] boxes, double[] edgeDists, bool[] hasBox, int[] loc)
        {
            int li = loc[i];
            if (hasBox[li] && edgeDists[3 * li] >= 0)
                return;
            var ot = arr.Output[i];
            Vector3d pa = arr.Approx(ot.A), pb = arr.Approx(ot.B), pc = arr.Approx(ot.C);
            double err = arr.ApproxError(ot.A) + arr.ApproxError(ot.B) + arr.ApproxError(ot.C);
            if (hasBox[li] == false) {
                for (int k = 0; k < 3; ++k) {
                    boxes[6 * li + k] = MathUtil.MinExact(pa[k], MathUtil.MinExact(pb[k], pc[k])) - err;
                    boxes[6 * li + k + 3] = MathUtil.MaxExact(pa[k], MathUtil.MaxExact(pb[k], pc[k])) + err;
                }
                hasBox[li] = true;
            }
            edgeDists[3 * li] = midpoint_to_centroid_bound(pa, pb, pc, err);
            edgeDists[3 * li + 1] = midpoint_to_centroid_bound(pb, pc, pa, err);
            edgeDists[3 * li + 2] = midpoint_to_centroid_bound(pc, pa, pb, err);
        }

        /// <summary>
        /// G for a box (L1/L2): a conservative upper bound of the Biot-Savart gradient magnitude |grad w| on the box;
        /// +infinity where the box comes within 1e-3 of the coordinates' size of a boundary segment.
        ///
        /// Conservative bound proof for the BoundaryBound BVH path (c == null &amp;&amp; b.NodeCount != null, #2409):
        /// Let S = {0 .. ns - 1} be the boundary segments with exact lengths |X_t - Y_t| &lt;= L_t = b.Lengths[t] (#1350).
        /// 1. Partition: the DFS starts at root 0 (covering S) and only pops a node k to either accept k as one term
        ///    (when d_k &gt;= near and 0.5 * diag_k &lt;= d_k), descend into its two disjoint children, or (at a leaf) sum its
        ///    individual segments. If any leaf segment has !(d_t &gt;= near) the bound is +infinity (sound). Otherwise, the
        ///    accepted items form a partition T_1, ..., T_m of S into m &gt;= 1 disjoint non-empty subsets of sizes c_j &gt;= 1
        ///    with sum_j c_j = ns.
        /// 2. Box containment and distance monotonicity: NodeBoxes[k] is built bottom-up with MathUtil.MinExact / MaxExact
        ///    over b.Boxes[t] for t in S_k (exact, zero rounding). Because IEEE-754 subtraction, MaxExact, squaring,
        ///    addition, Sqrt and scaled_norm are monotone non-decreasing on [0, +inf), box_distance(Q, NodeBoxes[k]) &lt;=
        ///    box_distance(Q, Boxes[t]) bit-for-bit, so d_k = fl(box_distance(Q, NodeBoxes[k]) - slack) &lt;= d_t for every
        ///    t in S_k. Thus d_k &gt;= near implies d_t &gt;= near &gt; 0 and d_k &lt;= d_true(x, s_t) for every x in Q and t in S_k.
        /// 3. Per-subset Biot-Savart bound: for every t in T_j, |grad w_t(x)| &lt;= min(L_t / (4 pi d_j^2), 1 / (2 pi d_j)).
        ///    Summing over t in T_j and using superadditivity of min gives
        ///    sum_{t in T_j} |grad w_t(x)| &lt;= min((sum_{t in T_j} L_t) / (4 pi d_j^2), c_j / (2 pi d_j)).
        /// 4. IEEE-754 summation rounding depth: by induction on the binary tree, a leaf sums c_k &lt;= 4 non-negative
        ///    Lengths[t] with &lt;= c_k - 1 additions; an interior node adds NodeLen[L] + NodeLen[R] at depth
        ///    1 + max(c_L - 1, c_R - 1) &lt;= c_L + c_R - 1 = c_k - 1. Because non-negative IEEE-754 addition never underflows
        ///    (subnormal + subnormal is exact; normal sums lose &lt;= u), sum_{t in T_j} L_t &lt;= NodeLen[k_j] / (1 - u)^(c_j - 1)
        ///    (if NodeLen overflows to +inf, far_term returns the count bound c_j / (2 pi d_j), still sound).
        ///    Each far_term loses at most 3 roundings (subnormal quotients add 2 eps &gt;= 1.33 eps + 0.5 eps margin; overflow
        ///    uses far_term_overflow with Factor(6) + 4 eps), and the final m-term sum g loses at most m - 1 roundings
        ///    (subnormal partial sums are exact). For every j in {1 .. m}, since c_1 + ... + c_m = ns and c_i &gt;= 1:
        ///      (c_j - 1) + 3 + (m - 1) = (c_j + m - 1) + 2 &lt;= ns + 2 &lt; ns + 3.
        ///    Thus every segment's true contribution has total rounding depth at most ns + 2, strictly covered by
        ///    b.SumFactor = SumTermsFactor(ns) (which proves ns + 3 roundings plus the final product for ns &lt;= 2^26 and
        ///    returns +infinity above 2^26).
        /// 5. Stack bound &amp; NaN/Inf safety: spatial splits stop at depth 24 and halve thereafter, so max tree depth is
        ///    &lt;= 24 + ceil(log2(ns / 4)) &lt;= 53 and DFS stack height &lt;= 54 &lt; 64. If diag or dk is NaN or +inf (diag &gt; MaxValue),
        ///    the acceptance check fails and descends to leaves where !(dt &gt;= near) returns +infinity.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static double gradient_bound(double[] box, BoundaryBound b, ClusterBound c = null)
        {
            return gradient_bound(box, 0, b, c);
        }

        [MethodImpl(JitHints.Optimize)]
        internal static double gradient_bound(double[] box, int offset, BoundaryBound b, ClusterBound c = null)
        {
            double s = b.Size;
            for (int q = 0; q < 6; ++q)
                s = MathUtil.MaxExact(s, 3 * Math.Abs(box[offset + q]));
            double near = 1e-3 * s, slack = 1e-12 * s;
            double g;
            if (c == null && b.NodeCount != null) {
                int[] stk = gradBvhStack ?? (gradBvhStack = new int[64]);
                int sp = 0;
                stk[sp++] = 0;
                g = 0;
                double[] nBoxes = b.NodeBoxes, nLen = b.NodeLen, nDiag = b.NodeDiag;
                int[] nLeft = b.NodeLeft, nRight = b.NodeRight, nLo = b.NodeLo, nCount = b.NodeCount, order = b.Order;
                double[] segBoxes = b.Boxes, segLengths = b.Lengths;
                while (sp > 0) {
                    int k = stk[--sp];
                    double dk = box_distance(box, offset, nBoxes, 6 * k) - slack;
                    double diag = nDiag[k];
                    if (dk >= near && dk <= double.MaxValue && diag <= double.MaxValue && BoundaryBvhAlpha * diag <= dk) {
                        g += far_term(nLen[k], nCount[k], dk);
                    } else if (nLeft[k] >= 0) {
                        stk[sp++] = nRight[k];
                        stk[sp++] = nLeft[k];
                    } else {
                        int start = nLo[k], end = start + nCount[k];
                        for (int ii = start; ii < end; ++ii) {
                            int t = order[ii];
                            double dt = box_distance(box, offset, segBoxes, 6 * t) - slack;
                            if (!(dt >= near && dt <= double.MaxValue)) {
                                g = double.PositiveInfinity;
                                sp = 0;
                                break;
                            }
                            g += far_term(segLengths[t], 1, dt);
                        }
                    }
                    if (double.IsInfinity(g))
                        break;
                }
                return sum_bound(g, b);
            }
            double d = box_distance(box, offset, b.All, 0) - slack;
            if (d >= near) {
                int ns = b.Lengths.Length;
                g = far_term(b.Total, ns, d);
            } else if (c == null) {
                g = 0;
                for (int t = 0; t < b.Lengths.Length && double.IsInfinity(g) == false; ++t) {
                    double dt = box_distance(box, offset, b.Boxes, 6 * t) - slack;
                    g = dt >= near ? g + far_term(b.Lengths[t], 1, dt) : double.PositiveInfinity;
                }
            } else {
                // (T5: the far segments' terms at the cluster's box, the near ones at this box)
                g = c.Far;
                foreach (int t in c.Near) {
                    double dt = box_distance(box, offset, b.Boxes, 6 * t) - slack;
                    g = dt >= near ? g + far_term(b.Lengths[t], 1, dt) : double.PositiveInfinity;
                    if (double.IsInfinity(g))
                        break;
                }
            }
            // g is a sum of at most ns terms (all, the far part of the cluster and the near ones, or the single term of the
            // total): the factor of SumTermsFactor covers its roundings and the terms' (it replaces (1 + 1e-12), which is
            // below ns u from ns = 9007 on)
            return sum_bound(g, b);
        }

        /// <summary>
        /// T5: gradient_bound for the boxes inside a cluster's box C, with the boundary segments split once per cluster. A
        /// segment at distance at least C's near (1e-3 s_C) from C contributes its term at that distance, which bounds its term
        /// at any box inside C: the distance there is at least as large, and that box's s, near and slack are at most C's
        /// (s grows with the box's coordinates, which lie within C's). Those terms are summed once (Far); the others (Near)
        /// per box, as in gradient_bound. The bound is larger than the per-segment sum, never smaller. Far is the raw sum
        /// (without the factor of SumTermsFactor): gradient_bound multiplies the whole chain, Far plus the near terms, once
        /// </summary>
        internal sealed class ClusterBound
        {
            public double Far;
            public int[] Near;
        }
        [MethodImpl(JitHints.Optimize)]
        internal static ClusterBound cluster_bound(double[] cbox, BoundaryBound b)
        {
            double s = b.Size;
            for (int q = 0; q < 6; ++q)
                s = MathUtil.MaxExact(s, 3 * Math.Abs(cbox[q]));
            double near = 1e-3 * s, slack = 1e-12 * s;
            var c = new ClusterBound();
            var list = new List<int>();
            for (int t = 0; t < b.Lengths.Length; ++t) {
                double dt = box_distance(cbox, 0, b.Boxes, 6 * t) - slack;
                if (dt >= near)
                    c.Far += far_term(b.Lengths[t], 1, dt);
                else
                    list.Add(t);
            }
            c.Near = list.ToArray();
            return c;
        }

        /// <summary>
        /// L2: the boundary segments of mesh m that can pierce a triangle of two points of input triangle t and far point f:
        /// those not wholly outside a face of the tetrahedron of t's corners and the far point (pierce_prefilter)
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        // T5: for a step between the adjacent input triangles t1 and t2, the boundary segments not wholly outside a supporting
        // plane of the hull of both and the far point: the triangle of the two centroids and the far point lies in it
        int[] pierce_candidates(ExactMeshArrangement.InputTriangle t1, ExactMeshArrangement.InputTriangle t2, int m, int f)
        {
            var ids = new List<int>(6) { t1.Corners[0], t1.Corners[1], t1.Corners[2] };
            for (int k = 0; k < 3; ++k)
                if (ids.Contains(t2.Corners[k]) == false)
                    ids.Add(t2.Corners[k]);
            var v = new Vector3d[ids.Count + 1];
            for (int k = 0; k < ids.Count; ++k)
                v[k] = corner_double(ids[k]);
            v[ids.Count] = antipodalFar[m].Grid[f];
            return pierce_prefilter_projected(v, m, f);
        }

        // the prefilter on the segments whose projection from the far point meets that of the corners v[0 .. n - 2]
        // (SegmentProjection; v[n - 1] is the far point)
        int[] pierce_prefilter_projected(Vector3d[] v, int m, int f)
        {
            // (the tables are made per open mesh before the parallel tracing, prepare_projections; read only here)
            SegmentProjection[] all = segmentProjections[m];
            double[] gl = segmentL1[m];
            SegmentProjection pr = System.Threading.Volatile.Read(ref all[f]);
            if (pr == null) {
                // (two threads may build the same one, which is deterministic; the first stored is kept)
                System.Threading.Interlocked.CompareExchange(ref all[f], new SegmentProjection(antipodalSegments[m], antipodalFar[m].Grid[f]), null);
                pr = all[f];
            }
            // (the corners without the far point, v's last entry)
            return pierce_prefilter(v, antipodalSegments[m], gl, pr.Query(v, v.Length - 1));
        }
        void prepare_projections(int m)
        {
            if (segmentProjections.ContainsKey(m))
                return;
            segmentProjections[m] = new SegmentProjection[antipodalFar[m].R.Length];
            segmentL1[m] = SegmentProjection.L1(antipodalSegments[m]);
        }
        readonly Dictionary<int, SegmentProjection[]> segmentProjections = new Dictionary<int, SegmentProjection[]>();
        readonly Dictionary<int, double[]> segmentL1 = new Dictionary<int, double[]>();

        /// <summary>
        /// T5: the crossing of a step's segment with one of the pieces' own input triangles U (design note 4.5): a0, b0 the
        /// sides of U's plane of the step's ends (0 for the end in U, or an end whose triangle lies in U's plane), nP, nQ the
        /// signs of the dot products of the ends' own triangles' normals with U's. An end in the plane counts on the side
        /// its piece's normal points to, as in the general test of carried_crossings; both ends in the plane on different
        /// sides (a flap folded onto U with the opposite orientation, review of #675) is degenerate (2). Else the segment
        /// meets U's plane only at the end in U, an interior point of U: a crossing (+-1, the second end's side) exactly
        /// where the displaced ends lie on different sides, 0 where not
        /// </summary>
        internal static int own_triangle_crossing(int a0, int b0, int nP, int nQ)
        {
            int ae = a0 != 0 ? a0 : nP, be = b0 != 0 ? b0 : nQ;
            if (ae == 0 || be == 0 || (a0 == 0 && b0 == 0 && ae != be))
                return 2;
            return ae != be ? be : 0;
        }

        /// <summary>
        /// T5: the side of t1's plane (the sign of its plane equation, as the exact stage of local_side) on which every point
        /// of t2's relative interior lies, from the sides of t2's corners (input points): 0 if all lie in the plane, +1 or -1
        /// if none lies on the other side (an interior point is a combination of the corners with positive weights), 2 if
        /// they lie on both sides (a corner shared with t1 lies in its plane; the others by plane_side_filtered on the corner's
        /// exact double, else exactly). A piece's centroid lies in its input triangle's relative interior: pieces have positive
        /// area (ExactMeshArrangement outputs no zero-area triangles) and lie in the triangle
        /// </summary>
        internal static int interior_side(ExactMeshArrangement.InputTriangle t1, ExactMeshArrangement.InputTriangle t2, ExactMeshArrangement arr)
        {
            bool pos = false, neg = false;
            for (int k = 0; k < 3; ++k) {
                int c = t2.Corners[k];
                // (a shared corner lies in the plane; else the filter on the corner's exact double where there is one)
                if (c == t1.Corners[0] || c == t1.Corners[1] || c == t1.Corners[2])
                    continue;
                Vector3d xd;
                int sk = arr.TryExactDouble(c, out xd) ? plane_side_filtered(t1.PlaneApprox, xd.x, xd.y, xd.z) : 2;
                if (sk == 2) {
                    ExactPoint3 X = arr.Exact(c);
                    sk = ExactLimbSigns.PlaneSide(t1.P.A, t1.P.B, t1.P.C, t1.P.D, X.X, X.Y, X.Z, X.W);
                }
                pos |= sk > 0;
                neg |= sk < 0;
            }
            return pos && neg ? 2 : pos ? 1 : neg ? -1 : 0;
        }

        /// <summary>
        /// T5: the segment between two centroids in input coordinates, from their grid approximations g (absolute error e per
        /// coordinate), and a pad that covers the exact centroids (design note 4.1): input = (g + c) 2^s with c the grid's
        /// centre (an integer) and s ScaleExp. fl(g_k + fl(c_k)) is within e + 2^-52 |c_k| + u (|g_k| + |c_k|) (1 + 2^-52) of the
        /// exact g_k + c_k (c's conversion taken as relative 2^-52, the addition's rounding u = 2^-53), below e + 3.4e-16
        /// (|g_k| + |c_k|); the scaling by 2^s is exact outside the subnormal range, which 1e-300 covers. false for NaN or
        /// infinite values (tiny or huge coordinates)
        /// </summary>
        internal bool input_segment(Vector3d gp, double ep, Vector3d gq, double eq, out Vector3d ip, out Vector3d iq, out double pad)
        {
            double e = 0;
            ip = iq = Vector3d.Zero;
            for (int k = 0; k < 3; ++k) {
                double c = ExactPoint3.ToDoubleNearest(arr.Center[k]);
                ip[k] = ExactPoint3.ScaleB(gp[k] + c, arr.ScaleExp);
                iq[k] = ExactPoint3.ScaleB(gq[k] + c, arr.ScaleExp);
                e = MathUtil.MaxExact(e, MathUtil.MaxExact(ep + 3.4e-16 * (Math.Abs(gp[k]) + Math.Abs(c)), eq + 3.4e-16 * (Math.Abs(gq[k]) + Math.Abs(c))));
            }
            pad = 1.01 * ExactPoint3.ScaleB(e, arr.ScaleExp) + 1e-300;
            double all = ip.x + ip.y + ip.z + iq.x + iq.y + iq.z + pad;
            return double.IsNaN(all) == false && double.IsInfinity(all) == false;
        }

        /// <summary>
        /// T5: the blocks (the pieces of one input triangle) in clusters, each traced serially: a breadth-first search over
        /// the blocks' adjacency (input triangles of one mesh with an input edge in common), started at the lowest block not
        /// yet in a cluster, closed once the cluster holds TraceClusterPieces pieces (the blocks queued then are released).
        /// A serial pass over the output, so the clusters do not depend on threads. Without TracedAcrossEdges, one block
        /// per cluster
        /// </summary>
        List<int>[] trace_clusters(List<int> blocks)
        {
            int nb = blocks.Count - 1;
            var output = arr.Output;
            var result = new List<int>[TracedAcrossEdges ? 0 : nb];
            if (TracedAcrossEdges == false) {
                for (int b = 0; b < nb; ++b)
                    result[b] = new List<int>(1) { b };
                return result;
            }
            var adj = new List<int>[nb];
            var at = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            for (int b = 0; b < nb; ++b) {
                adj[b] = new List<int>(3);
                var t = arr.Triangles[output[blocks[b]].Source];
                for (int e = 0; e < 3; ++e) {
                    long key = ExactMeshArrangement.EdgeKey(t.Corners[e], t.Corners[(e + 1) % 3]);
                    int o;
                    if (at.TryGetValue(key, out o)) {
                        if (output[blocks[o]].Mesh == output[blocks[b]].Mesh) {
                            adj[o].Add(b);
                            adj[b].Add(o);
                        }
                    } else
                        at[key] = b;
                }
            }
            var clusters = new List<List<int>>();
            var assigned = new bool[nb];
            var queue = new Queue<int>();
            for (int b0 = 0; b0 < nb; ++b0) {
                if (assigned[b0])
                    continue;
                var c = new List<int>();
                int size = 0;
                assigned[b0] = true;
                queue.Enqueue(b0);
                while (queue.Count > 0) {
                    int b = queue.Dequeue();
                    c.Add(b);
                    size += blocks[b + 1] - blocks[b];
                    if (size >= TraceClusterPieces)
                        break;
                    foreach (int o in adj[b])
                        if (assigned[o] == false) {
                            assigned[o] = true;
                            queue.Enqueue(o);
                        }
                }
                while (queue.Count > 0)
                    assigned[queue.Dequeue()] = false;
                clusters.Add(c);
            }
            return clusters.ToArray();
        }

        int[] pierce_candidates(ExactMeshArrangement.InputTriangle t, int m, int f)
        {
            Vector3d r = antipodalFar[m].Grid[f];
            Vector3d[] v = { corner_double(t.Corners[0]), corner_double(t.Corners[1]), corner_double(t.Corners[2]), r };
            return TracedAcrossEdges ? pierce_prefilter_projected(v, m, f) : pierce_prefilter(v, antipodalSegments[m]);
        }

        /// <summary>
        /// T5: the boundary segments of an open mesh seen from one of its far points R, for the candidates of the pierce
        /// test (design note 4.2): a segment that meets the hull of some triangles and R lies on rays from R through the hull
        /// of the triangles, so its central projection from R meets the projection of their corners' hull. The projection
        /// is onto the plane x_k = const for the axis k along which R is farthest from the box of all meshes (every point
        /// of the box then has x_k - R_k of one sign and far from 0, so the projection maps segments to segments and
        /// hulls to hulls): (x_i - R_i, x_j - R_j) / (x_k - R_k). Each point is a double within e_x = 2.3e-16 max_k |x_k| per
        /// coordinate of the exact one (R's too); a quotient n / d with n, d computed within dn = e_x + e_R + u |n|,
        /// dd = e_x + e_R + u |d| is within (dn + |n / d| dd) / (|d| - dd) + u |n / d| of the exact one, and the projected
        /// boxes are widened by 1.01 times that. A segment's box and the query's box then contain the exact projections,
        /// so a segment whose box misses the query's cannot meet the hull. Where |d| &lt;= 2 dd, it invalidates the
        /// projection (never in practice: R is 4000 extents away), and then every segment is a candidate
        /// </summary>
        internal sealed class SegmentProjection
        {
            const double u = 1.1102230246251565e-16;
            readonly int i, j, k;
            readonly int sk;                // the sign of x_k - R_k at the first segment end; every point must have it
            readonly Vector3d r;
            readonly double er;
            public readonly bool Valid = true;
            // the cells: a uniform grid over the projected boxes, each cell the segments (indices s) whose box meets it
            readonly double x0, y0, cw, ch;
            readonly int nx, ny;
            readonly int[] start, items;
            readonly double[] box;          // per segment its projected box (min x, y, max x, y), widened by the errors
            public readonly int Count;
            static readonly int[] None = new int[0];
            /// <summary> the axis k of the projection (tests) </summary>
            public int Axis { get { return k; } }

            public static double[] L1(Vector3d[] g)
            {
                // (|g[k]|_1, and their maximum last)
                var gl = new double[g.Length + 1];
                for (int q = 0; q < g.Length; ++q) {
                    gl[q] = l1(g[q]);
                    gl[g.Length] = MathUtil.MaxExact(gl[g.Length], gl[q]);
                }
                return gl;
            }

            public SegmentProjection(Vector3d[] g, Vector3d r)
            {
                this.r = r;
                er = 2.3e-16 * max_abs(r);
                k = Math.Abs(r.x) >= Math.Abs(r.y) && Math.Abs(r.x) >= Math.Abs(r.z) ? 0 : Math.Abs(r.y) >= Math.Abs(r.z) ? 1 : 2;
                i = (k + 1) % 3; j = (k + 2) % 3;
                Count = g.Length / 2;
                // (#719: sign, not Math.Sign, which throws on the NaN of an infinite grid double; the projection is then
                // invalid, every segment a candidate)
                sk = Count > 0 ? sign(g[0][k] - r[k]) : 0;
                box = new double[4 * Count];
                double bx0 = double.PositiveInfinity, by0 = double.PositiveInfinity, bx1 = double.NegativeInfinity, by1 = double.NegativeInfinity;
                for (int s = 0; s < Count && Valid; ++s) {
                    double ax, ay, ae, bxx, byy, be;
                    bool va = Project(g[2 * s], out ax, out ay, out ae), vb = Project(g[2 * s + 1], out bxx, out byy, out be);
                    Valid = va && vb;
                    box[4 * s] = MathUtil.MinExact(ax - ae, bxx - be);
                    box[4 * s + 1] = MathUtil.MinExact(ay - ae, byy - be);
                    box[4 * s + 2] = MathUtil.MaxExact(ax + ae, bxx + be);
                    box[4 * s + 3] = MathUtil.MaxExact(ay + ae, byy + be);
                    bx0 = MathUtil.MinExact(bx0, box[4 * s]); by0 = MathUtil.MinExact(by0, box[4 * s + 1]);
                    bx1 = MathUtil.MaxExact(bx1, box[4 * s + 2]); by1 = MathUtil.MaxExact(by1, box[4 * s + 3]);
                }
                if (Valid == false || Count == 0) {
                    Valid = false;
                    return;
                }
                int side = Math.Max(1, (int)Math.Sqrt(Count / 2.0));
                nx = ny = side;
                x0 = bx0; y0 = by0;
                cw = MathUtil.MaxExact((bx1 - bx0) / nx, 1e-300);
                ch = MathUtil.MaxExact((by1 - by0) / ny, 1e-300);
                var counts = new int[nx * ny + 1];
                for (int pass = 0; pass < 2; ++pass) {
                    if (pass == 1) {
                        start = new int[nx * ny + 1];
                        for (int c = 0; c < nx * ny; ++c)
                            start[c + 1] = start[c] + counts[c];
                        items = new int[start[nx * ny]];
                        Array.Clear(counts, 0, counts.Length);
                    }
                    for (int s = 0; s < Count; ++s) {
                        int cx0, cy0, cx1, cy1;
                        Cells(box[4 * s], box[4 * s + 1], box[4 * s + 2], box[4 * s + 3], out cx0, out cy0, out cx1, out cy1);
                        for (int cy = cy0; cy <= cy1; ++cy)
                            for (int cx = cx0; cx <= cx1; ++cx) {
                                int c = cy * nx + cx;
                                if (pass == 1)
                                    items[start[c] + counts[c]] = 2 * s;
                                counts[c]++;
                            }
                    }
                }
            }

            void Cells(double ax, double ay, double bx, double by, out int cx0, out int cy0, out int cx1, out int cy1)
            {
                cx0 = clamp((ax - x0) / cw, nx); cx1 = clamp((bx - x0) / cw, nx);
                cy0 = clamp((ay - y0) / ch, ny); cy1 = clamp((by - y0) / ch, ny);
            }
            // (a cell index; the cells only sort the boxes, so rounding here costs no soundness: every box is in every
            // cell its clamped range covers, and a query visits the cells of its own clamped range, with the exact box test)
            // (Math.Sign without its exception for NaN, which gives 0)
            static int sign(double v) { return v > 0 ? 1 : v < 0 ? -1 : 0; }
            static int clamp(double t, int n)
            {
                if (double.IsNaN(t) || t < 0) return 0;
                return t >= n - 1 ? n - 1 : (int)t;
            }

            // the projection of x with its error bound (false where x_k - R_k is not certainly away from 0)
            public bool Project(Vector3d x, out double px, out double py, out double pe)
            {
                double ex = 2.3e-16 * max_abs(x);
                double d = x[k] - r[k], ni = x[i] - r[i], nj = x[j] - r[j];
                double dd = ex + er + u * Math.Abs(d);
                px = ni / d; py = nj / d;
                double di = ex + er + u * Math.Abs(ni), dj = ex + er + u * Math.Abs(nj);
                double ad = Math.Abs(d) - dd;
                // (all points on one side of the plane x_k = R_k: else the projection does not map hulls to hulls)
                if (sign(d) != sk) {
                    pe = double.NaN;
                    return false;
                }
                pe = 1.01 * MathUtil.MaxExact((di + Math.Abs(px) * dd) / ad + u * Math.Abs(px), (dj + Math.Abs(py) * dd) / ad + u * Math.Abs(py)) + 1e-300;
                return Math.Abs(d) > 2 * dd && double.IsNaN(pe + px + py) == false && double.IsInfinity(pe + px + py) == false;
            }

            /// <summary> the segments (indices s, ascending) whose projected box meets that of the points v; null: all </summary>
            public int[] Query(Vector3d[] v) { return Query(v, v.Length); }
            // (the first count points of v: lever 4, the caller's array without a copy)
            public int[] Query(Vector3d[] v, int count)
            {
                if (Valid == false)
                    return null;
                double ax = double.PositiveInfinity, ay = double.PositiveInfinity, bx = double.NegativeInfinity, by = double.NegativeInfinity;
                for (int k = 0; k < count; ++k) {
                    double px, py, pe;
                    if (Project(v[k], out px, out py, out pe) == false)
                        return null;
                    ax = MathUtil.MinExact(ax, px - pe); ay = MathUtil.MinExact(ay, py - pe);
                    bx = MathUtil.MaxExact(bx, px + pe); by = MathUtil.MaxExact(by, py + pe);
                }
                int cx0, cy0, cx1, cy1;
                Cells(ax, ay, bx, by, out cx0, out cy0, out cx1, out cy1);
                List<int> found = null;
                for (int cy = cy0; cy <= cy1; ++cy)
                    for (int cx = cx0; cx <= cx1; ++cx) {
                        int c = cy * nx + cx;
                        for (int q = start[c]; q < start[c + 1]; ++q) {
                            int t = items[q] / 2;
                            if (box[4 * t] <= bx && box[4 * t + 2] >= ax && box[4 * t + 1] <= by && box[4 * t + 3] >= ay)
                                (found ?? (found = new List<int>())).Add(items[q]);
                        }
                    }
                if (found == null)
                    return None;
                found.Sort();
                var result = new List<int>(found.Count);
                for (int q = 0; q < found.Count; ++q)
                    if (q == 0 || found[q] != found[q - 1])
                        result.Add(found[q]);
                return result.ToArray();
            }
        }

        /// <summary>
        /// The segments g[s], g[s + 1] (s even) not wholly outside a supporting plane of the hull of v (the tetrahedron
        /// v[0..3], or for a cross step of T5 the hull of two input triangles and the far point), as the indices s: a
        /// segment with both ends strictly outside one such plane cannot meet the hull, nor a triangle in it. A plane
        /// through three points of v supports the hull where every other point is certified on one side of it (as the
        /// fourth vertex's guard below); for four points those are the tetrahedron's faces, in the former order.
        /// Every point is a double within e_x = 2.3e-16 max_k |x_k| per coordinate of the exact one (the exact value
        /// rounded once). A face a, b, c's test is certified against the exact points (u = 2^-53):
        /// - the rows d1 = b - a, d2 = c - a are within ε1 = e_a + e_b + u max_k (|a_k| + |b_k|) (and ε2) per coordinate
        ///   of the exact rows; m1 = max_k |d1_k|, M1 = m1 + ε1 bound the computed and the exact one;
        /// - a component of n = d1 x d2 is within dn = 2 (ε1 M2 + M1 ε2) + 7 u m1 m2 of the exact normal's: two products,
        ///   each within ε1 M2 + M1 ε2 of the exact one, and the roundings of the two products and the subtraction;
        /// - so for a point x, n . x - n . a is within err(x) = (|x|_1 + |a|_1) (dn + 7e-16 |n|_1) of N . (X - A): the
        ///   normal's error against |x - a|_1, the points' error on |N|_1 &lt;= |n|_1 + 3 dn (e_x + e_a &lt;=
        ///   2.3e-16 (|x|_1 + |a|_1)), and the roundings of the two dot products and their difference (at most 4.5e-16
        ///   |n|_1 (|x|_1 + |a|_1)); dn's own share of the points' term is in the factor 1.01.
        /// A point is outside a face if n . x - n . a exceeds 1.01 err(x) plus the margin 1e-9 S |n|_1 kept from before (S
        /// the largest |x|_1 of all points). This does not shrink with |n| for a sliver face (an angle below about 1e-10),
        /// where the margin alone left out segments that pierce (review of #633). A face whose fourth vertex is on its
        /// plane within the same bound is not used: its normal's orientation is not certain.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal static int[] pierce_prefilter(Vector3d[] v, Vector3d[] g)
        {
            return pierce_prefilter(v, g, SegmentProjection.L1(g), null);
        }

        // the same on the segments `subset` only (ascending, null: all), with gl[k] = |g[k]|_1 (and S still over all of g,
        // so that the margin, and the list, are those of the whole set)
        [MethodImpl(JitHints.Optimize)]
        internal static int[] pierce_prefilter(Vector3d[] v, Vector3d[] g, double[] gl, int[] subset)
        {
            const double u = 1.1102230246251565e-16;
            if (subset != null && subset.Length == 0)
                return subset;
            double size = gl[gl.Length - 1];
            foreach (Vector3d x in v)
                size = MathUtil.MaxExact(size, l1(x));
            // (the tetrahedron's faces in their former order, so that n = 4 gives the same planes bit for bit; else every
            // triple, each a supporting plane where all other points are certified on one side of it)
            var faces = new List<int[]>();
            if (v.Length == 4)
                faces.AddRange(new[] { new[] { 0, 1, 2 }, new[] { 0, 1, 3 }, new[] { 1, 2, 3 }, new[] { 2, 0, 3 } });
            else
                for (int i = 0; i < v.Length; ++i)
                    for (int j = i + 1; j < v.Length; ++j)
                        for (int k = j + 1; k < v.Length; ++k)
                            faces.Add(new[] { i, j, k });
            int nf = faces.Count;
            var normal = new Vector3d[nf];
            var offset = new double[nf];
            var slope = new double[nf];      // err(x) = slope (|x|_1 + |a|_1)
            var al = new double[nf];
            var margin = new double[nf];
            var usable = new bool[nf];
            for (int k = 0; k < nf; ++k) {
                int[] f = faces[k];
                Vector3d a = v[f[0]], b = v[f[1]], c = v[f[2]];
                Vector3d d1 = b - a, d2 = c - a;
                Vector3d n = d1.Cross(d2);
                double ea = 2.3e-16 * max_abs(a), eb = 2.3e-16 * max_abs(b), ec = 2.3e-16 * max_abs(c);
                double e1 = ea + eb + u * max_sum(a, b), e2 = ea + ec + u * max_sum(a, c);
                double m1 = max_abs(d1), m2 = max_abs(d2);
                double dn = 2 * (e1 * (m2 + e2) + (m1 + e1) * e2) + 7 * u * m1 * m2;
                double n1 = l1(n);
                slope[k] = 1.01 * (dn + 7e-16 * n1);
                al[k] = l1(a);
                margin[k] = 1e-9 * size * n1 + 1e-300;
                // (another point on the face's plane within the bound, or points on both sides: the plane does not support
                // the hull, or its normal's orientation is not certain)
                usable[k] = slope[k] < double.MaxValue && margin[k] < double.MaxValue;
                int sign = 0;
                for (int o = 0; o < v.Length && usable[k]; ++o) {
                    if (o == f[0] || o == f[1] || o == f[2])
                        continue;
                    double side = n.Dot(v[o]) - n.Dot(a);
                    int so = side > 0 ? 1 : -1;
                    usable[k] = Math.Abs(side) > slope[k] * (l1(v[o]) + al[k]) + margin[k] && (sign == 0 || so == sign);
                    sign = so;
                }
                if (sign > 0)
                    n = -n;
                normal[k] = n;
                offset[k] = n.Dot(a);
            }
            var list = new List<int>();
            int count = subset == null ? g.Length / 2 : subset.Length;
            for (int si = 0; si < count; ++si) {
                int s = subset == null ? 2 * si : subset[si];
                bool outside = false;
                for (int k = 0; k < nf && outside == false; ++k)
                    outside = usable[k] && normal[k].Dot(g[s]) - offset[k] > slope[k] * (gl[s] + al[k]) + margin[k]
                        && normal[k].Dot(g[s + 1]) - offset[k] > slope[k] * (gl[s + 1] + al[k]) + margin[k];
                if (outside == false)
                    list.Add(s);
            }
            return list.ToArray();
        }

        static double l1(Vector3d x) { return Math.Abs(x.x) + Math.Abs(x.y) + Math.Abs(x.z); }
        static double max_abs(Vector3d x) { return MathUtil.MaxExact(Math.Abs(x.x), MathUtil.MaxExact(Math.Abs(x.y), Math.Abs(x.z))); }
        static double max_sum(Vector3d x, Vector3d y) { return MathUtil.MaxExact(Math.Abs(x.x) + Math.Abs(y.x), MathUtil.MaxExact(Math.Abs(x.y) + Math.Abs(y.y), Math.Abs(x.z) + Math.Abs(y.z))); }

        /// <summary>
        /// L2: coordinates relative to an origin (an input triangle's first corner, an integer grid point), as doubles: each
        /// the exact difference rounded once (relative error at most 2^-53, or NaN below TinyCoordinate, grid_coord). The
        /// filters of orient3d are translation-invariant in exact arithmetic, so they decide on these the same signs as
        /// on the grid coordinates, but the pieces of a dense region, far smaller than the model, keep their relative
        /// precision. Cached per point id, far point and boundary segment end.
        /// </summary>
        internal sealed class LocalFrame
        {
            readonly ExactMeshBoolean b;
            BigInteger ox, oy, oz;
            bool hasOriginBig;
            readonly int originFixedRef;
            readonly Dictionary<int, Vector3d> corners = new Dictionary<int, Vector3d>();
            readonly Dictionary<long, Vector3d> others = new Dictionary<long, Vector3d>(EdgeKeyComparer.Instance);
            readonly Dictionary<long, bool> inPlane = new Dictionary<long, bool>(EdgeKeyComparer.Instance);
            readonly ExactMeshArrangement.InputTriangle triangle;

            readonly Vector3d od;           // the origin as doubles
            public Vector3d Origin { get { return od; } }
            readonly bool odIsExact;        // od is the origin exactly (lever 4: Corner's fast path)
            readonly double odError;        // their absolute error (0 where they are exact)

            public LocalFrame(ExactMeshBoolean b, ExactMeshArrangement.InputTriangle triangle)
            {
                this.b = b;
                this.triangle = triangle;
                int r = b.arr.ExactRef(triangle.Corners[0]);
                if (r > 0) {
                    ref FixedPoint3 fo = ref b.arr.FixedPoint(r);
                    // (an input point: an integer grid point)
                    if (fo.WIsOne == false)
                        throw new InvalidOperationException("ExactMeshBoolean: the origin of a local frame is not a grid point");
                    originFixedRef = r;
                    if (fo.IsDouble) {
                        od = fo.D;
                        odIsExact = true;
                    } else {
                        ExactPoint3 o = b.arr.Exact(triangle.Corners[0]);
                        ox = o.X; oy = o.Y; oz = o.Z;
                        hasOriginBig = true;
                        od = new Vector3d(ExactPoint3.ToDoubleNearest(ox), ExactPoint3.ToDoubleNearest(oy), ExactPoint3.ToDoubleNearest(oz));
                        odIsExact = false;
                    }
                } else {
                    originFixedRef = 0;
                    ExactPoint3 o = b.arr.Exact(triangle.Corners[0]);
                    // (an input point: an integer grid point)
                    if (o.W.IsOne == false)
                        throw new InvalidOperationException("ExactMeshBoolean: the origin of a local frame is not a grid point");
                    ox = o.X; oy = o.Y; oz = o.Z;
                    hasOriginBig = true;
                    od = new Vector3d(ExactPoint3.ToDoubleNearest(ox), ExactPoint3.ToDoubleNearest(oy), ExactPoint3.ToDoubleNearest(oz));
                    Vector3d oe;
                    odIsExact = FixedPoint3.DoubleOf(o, out oe) && oe.x == od.x && oe.y == od.y && oe.z == od.z;
                }
                odError = 0;
                for (int k = 0; k < 3; ++k)
                    odError = MathUtil.MaxExact(odError, 2.3e-16 * Math.Abs(od[k]));
            }

            /// <summary>
            /// a point given by local doubles with an absolute error bound per coordinate, in grid coordinates (+ the origin),
            /// and the bound of the result's error per coordinate: that one, the origin's rounding (charged as relative 2^-52; ExactPoint3.ToDoubleNearest
            /// rounds to nearest, at most 2^-53, #2261) and the addition's
            /// (2^-53 of the magnitudes)
            /// </summary>
            public Vector3d ToGrid(Vector3d l, double error, out double gridError)
            {
                Vector3d g = l + od;
                double m = 0;
                for (int k = 0; k < 3; ++k)
                    m = MathUtil.MaxExact(m, Math.Abs(l[k]) + Math.Abs(od[k]));
                gridError = (error + odError) * (1 + 1e-15) + 1.2e-16 * m;
                return g;
            }

            /// <summary> the error bound per coordinate of a point given by Point (each the exact value rounded once) </summary>
            public static double PointError(Vector3d l)
            {
                return 2.3e-16 * MathUtil.MaxExact(Math.Abs(l.x), MathUtil.MaxExact(Math.Abs(l.y), Math.Abs(l.z)));
            }

            public Vector3d Point(ExactPoint3 p)
            {
                if (hasOriginBig == false) {
                    ExactPoint3 o = b.arr.Exact(triangle.Corners[0]);
                    ox = o.X; oy = o.Y; oz = o.Z;
                    hasOriginBig = true;
                }
                return new Vector3d(grid_coord(p.X - ox * p.W, p.W), grid_coord(p.Y - oy * p.W, p.W), grid_coord(p.Z - oz * p.W, p.W));
            }

            public Vector3d Corner(int id)
            {
                Vector3d v;
                if (corners.TryGetValue(id, out v) == false)
                    corners[id] = v = corner_point(id);
                return v;
            }

            // Point(Exact(id)), without the exact point where the point and the origin are integers with double
            // coordinates and each difference is a double (lever 4), or on stack limbs via FixedArith.LocalCoord
            // where both are fixed-width points (#1047, bit-identical to Point(Exact(id)) without BigInteger allocations)
            [MethodImpl(JitHints.Optimize)]
            internal Vector3d corner_point(int id)
            {
                int r = b.arr.ExactRef(id);
                if (r > 0) {
                    ref FixedPoint3 fp = ref b.arr.FixedPoint(r);
                    if (odIsExact && fp.IsDouble) {
                        double x, y, z;
                        if (exact_difference(fp.D.x, od.x, out x) && exact_difference(fp.D.y, od.y, out y) && exact_difference(fp.D.z, od.z, out z))
                            return new Vector3d(grid_coord_of(x), grid_coord_of(y), grid_coord_of(z));
                    }
                    if (originFixedRef > 0) {
                        double x, y, z;
                        FixedArith.LocalCoord(ref fp, ref b.arr.FixedPoint(originFixedRef), out x, out y, out z);
                        return new Vector3d(grid_coord_of(x), grid_coord_of(y), grid_coord_of(z));
                    }
                } else {
                    Vector3d d;
                    if (odIsExact && b.arr.TryExactDouble(id, out d)) {
                        double x, y, z;
                        if (exact_difference(d.x, od.x, out x) && exact_difference(d.y, od.y, out y) && exact_difference(d.z, od.z, out z))
                            return new Vector3d(grid_coord_of(x), grid_coord_of(y), grid_coord_of(z));
                    }
                }
                return Point(b.arr.Exact(id));
            }

            // a - b, true iff the double is the exact difference (TwoSum's error term is 0; a, b finite)
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            internal static bool exact_difference(double a, double b, out double s)
            {
                s = a - b;
                double bv = a - s, av = s + bv;
                return double.IsInfinity(s) == false && (a - av) + (bv - b) == 0;
            }

            // grid_coord of an exact double: NaN for a nonzero value below TinyCoordinate
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            internal static double grid_coord_of(double r)
            {
                return (r != 0 && !(Math.Abs(r) >= TinyCoordinate)) ? double.NaN : r;
            }

            // the far point f of mesh m (key 2 m + 1 + 4 f... as a long), the end k of a boundary segment of mesh m
            public Vector3d Far(int m, int f)
            {
                long key = ((long)m << 40) | ((long)1 << 39) | (uint)f;
                Vector3d v;
                if (others.TryGetValue(key, out v) == false)
                    others[key] = v = Point(b.antipodalFar[m].R[f]);
                return v;
            }

            /// <summary>
            /// both ends of boundary segment t of mesh m (ends t, t + 1) in the plane of the frame's triangle (or of tri), exactly: then
            /// orient3d of them with any two points of the triangle is 0 (all four in one plane), without arithmetic on
            /// those points. Cached
            /// </summary>
            public bool InPlane(int m, int t)
            {
                return InPlane(m, t, triangle, inPlane);
            }
            // (T5: a frame shared by several input triangles, for the plane of one of them, ti)
            readonly Dictionary<int, Dictionary<long, bool>> inPlaneOf = new Dictionary<int, Dictionary<long, bool>>();
            public bool InPlane(int m, int t, ExactMeshArrangement.InputTriangle tri, int ti)
            {
                Dictionary<long, bool> cache;
                if (inPlaneOf.TryGetValue(ti, out cache) == false)
                    inPlaneOf[ti] = cache = new Dictionary<long, bool>(EdgeKeyComparer.Instance);
                return InPlane(m, t, tri, cache);
            }
            bool InPlane(int m, int t, ExactMeshArrangement.InputTriangle tri, Dictionary<long, bool> cache)
            {
                long key = ((long)m << 40) | (uint)t;
                bool v;
                if (cache.TryGetValue(key, out v) == false) {
                    ExactPoint3[] e = b.antipodalExact[m];
                    var P = tri.P;
                    v = (P.A * e[t].X + P.B * e[t].Y + P.C * e[t].Z - P.D * e[t].W).IsZero
                        && (P.A * e[t + 1].X + P.B * e[t + 1].Y + P.C * e[t + 1].Z - P.D * e[t + 1].W).IsZero;
                    cache[key] = v;
                }
                return v;
            }

            public Vector3d BoundaryEnd(int m, int k)
            {
                long key = ((long)m << 40) | (uint)k;
                Vector3d v;
                if (others.TryGetValue(key, out v) == false)
                    others[key] = v = Point(b.antipodalExact[m][k]);
                return v;
            }
        }

        /// <summary>
        /// L2: the triangles of mesh m that a segment between two points of input triangle t can cross. A triangle crossed
        /// there meets t along a segment through the crossing point, so it is one of t's Partners (the triangles that met
        /// t along a segment in the arrangement; not the triangles named by t's Segments, which keep one of several equal
        /// segments), and the crossing point lies in its box and t's. The candidates are t's partners of mesh m, in a
        /// uniform grid of their boxes clipped to t's box, in the projection that drops t's axis; a query returns those
        /// whose clipped boxes meet the segment's box (widened by the rounding of its ends), each once.
        /// </summary>
        internal sealed class CrossingGrid
        {
            readonly int i, j;
            readonly double x0, y0, cw, ch;
            readonly int nx, ny;
            readonly List<int>[] cells;
            readonly int[] tri;
            readonly double[] box;      // per candidate: min i, min j, max i, max j
            readonly int[] stamp;
            int query;
            // #2409 B1: per candidate k, fp[6k..6k+5] = (x, y of the two footprint centres, half-extents rx, ry): the 2D segment
            // U ∩ plane(t) lies within the segment of the centres padded by (rx, ry); fp[6k] is NaN where there is no footprint
            // (corners on or near the plane, near-parallel or coplanar U: the clipped box alone decides); pl[4k..4k+3] = U.PlaneApprox
            // (the plane guard of footprint_dropped). Null with CrossingFootprint off
            readonly double[] fp, pl;
            // (scratch of build_footprint, one candidate at a time)
            readonly Vector3d[] scratchC = new Vector3d[3];
            readonly double[] scratchCe = new double[3], scratchG = new double[3], scratchGe = new double[3];
            readonly int[] scratchSg = new int[3];

            public CrossingGrid(ExactMeshBoolean b, ExactMeshArrangement.InputTriangle t, int m)
            {
                ExactMeshArrangement arr = b.arr;
                i = (t.Axis + 1) % 3; j = (t.Axis + 2) % 3;
                // (grid coordinates: the corners' approximations widened by their error bounds contain the exact corners)
                double[] tb = corner_box(arr, t);
                // (in a fixed order: the partners are found in parallel, sorted here)
                var partners = new List<int>(t.Partners);
                partners.Sort();
                var ids = new List<int>();
                var boxes = new List<double>();
                int last = -1;
                foreach (int u in partners) {
                    if (u == last)
                        continue;
                    last = u;
                    var U = arr.Triangles[u];
                    if (U.Degenerate || U.Mesh != m)
                        continue;
                    double[] ub = corner_box(arr, U);
                    ids.Add(u);
                    boxes.Add(MathUtil.MaxExact(ub[i], tb[i])); boxes.Add(MathUtil.MaxExact(ub[j], tb[j]));
                    boxes.Add(MathUtil.MinExact(ub[i + 3], tb[i + 3])); boxes.Add(MathUtil.MinExact(ub[j + 3], tb[j + 3]));
                }
                tri = ids.ToArray();
                box = boxes.ToArray();
                stamp = new int[tri.Length];
                if (b.CrossingFootprint && b.DisableFilters == false) {
                    fp = new double[6 * tri.Length];
                    pl = new double[4 * tri.Length];
                    for (int k = 0; k < tri.Length; ++k)
                        build_footprint(arr, t, arr.Triangles[tri[k]], fp, 6 * k, pl, 4 * k);
                }
                int n = tri.Length;
                int side = Math.Max(1, (int)Math.Sqrt(n));
                nx = ny = side;
                x0 = tb[i]; y0 = tb[j];
                cw = (tb[i + 3] - tb[i]) / nx; ch = (tb[j + 3] - tb[j]) / ny;
                if (!(cw > 0) || !(ch > 0) || n == 0) {
                    nx = ny = 1;
                    cw = ch = double.PositiveInfinity;
                }
                cells = new List<int>[nx * ny];
                for (int k = 0; k < n; ++k)
                    for (int cx = cell(box[4 * k], x0, cw, nx); cx <= cell(box[4 * k + 2], x0, cw, nx); ++cx)
                        for (int cy = cell(box[4 * k + 1], y0, ch, ny); cy <= cell(box[4 * k + 3], y0, ch, ny); ++cy)
                            (cells[cx * ny + cy] ?? (cells[cx * ny + cy] = new List<int>())).Add(k);
            }

            // the box of a triangle's corners in grid coordinates (min x, y, z, max x, y, z), widened by their error bounds
            static double[] corner_box(ExactMeshArrangement arr, ExactMeshArrangement.InputTriangle t)
            {
                var r = new[] { double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity, double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity };
                for (int k = 0; k < 3; ++k) {
                    Vector3d a = arr.Approx(t.Corners[k]);
                    double e = arr.ApproxError(t.Corners[k]) * (1 + 1e-15);
                    for (int q = 0; q < 3; ++q) {
                        r[q] = MathUtil.MinExact(r[q], a[q] - e);
                        r[q + 3] = MathUtil.MaxExact(r[q + 3], a[q] + e);
                    }
                }
                return r;
            }

            internal static int cell(double v, double v0, double w, int count)
            {
                if (double.IsInfinity(w))
                    return 0;
                double c = Math.Floor((v - v0) / w);
                return !(c >= 0) ? 0 : c >= count ? count - 1 : (int)c;      // (NaN: 0 on every runtime, #804)
            }

            // the exact-bound distance of corner c of U to plane(t) (sign of A x + B y + C z - D, as plane_side_abs): the computed
            // value g, and eps with |exact - g| <= eps for the exact corner within e of c per coordinate
            static double plane_dist(double[] pa, Vector3d c, double e, out double eps)
            {
                double a = pa[0] * c.x, b = pa[1] * c.y, cc = pa[2] * c.z, d = pa[3];
                double mag = Math.Abs(a) + Math.Abs(b) + Math.Abs(cc) + Math.Abs(d);
                // (as plane_side_abs: below this magnitude 1e-14 mag does not bound the roundings; no footprint)
                eps = (mag < 1e-290) ? double.PositiveInfinity : 1e-14 * mag + (Math.Abs(pa[0]) + Math.Abs(pa[1]) + Math.Abs(pa[2])) * e * (1 + 1e-12);
                return a + b + cc - d;
            }

            // one end of the footprint: on the edge a-b (a the corner alone on its side of plane(t), |g| the distances), where the
            // parameter s = |ga| / (|ga| + |gb|) of the exact point lies in [lo, hi] from the distances' error bounds; the centre and
            // half-extents in the projection (i, j) of a box that holds every point (1 - s) a + s b with the exact corners within
            // ea, eb of the approximations
            internal void foot_end(Vector3d ca, Vector3d cb, double ga, double gb, double ea, double eb, double ua, double ub, out double cx, out double cy, out double rx, out double ry)
            {
                double alo = ga - ea, ahi = ga + ea, blo = gb - eb, bhi = gb + eb;
                double lo = alo / (alo + bhi), hi = ahi / (ahi + blo);
                lo = MathUtil.MaxExact(0.0, lo * (1 - 1e-12)); hi = MathUtil.MinExact(1.0, hi * (1 + 1e-12));
                double e = MathUtil.MaxExact(ua, ub);
                double x0 = ca[i] + lo * (cb[i] - ca[i]), x1 = ca[i] + hi * (cb[i] - ca[i]);
                double y0 = ca[j] + lo * (cb[j] - ca[j]), y1 = ca[j] + hi * (cb[j] - ca[j]);
                double mx = 1e-14 * (Math.Abs(ca[i]) + Math.Abs(cb[i])), my = 1e-14 * (Math.Abs(ca[j]) + Math.Abs(cb[j]));
                cx = (x0 + x1) / 2; cy = (y0 + y1) / 2;
                rx = Math.Abs(x1 - x0) / 2 + e + mx; ry = Math.Abs(y1 - y0) / 2 + e + my;
            }

            // #2409 B1: the footprint of U in plane(t), where the signs of its corners' distances to plane(t) are certain (more than
            // twice their error bound) and not all alike: the segment between the points of the two edges at the corner alone on
            // its side. Otherwise fp[o] = NaN: no footprint
            void build_footprint(ExactMeshArrangement arr, ExactMeshArrangement.InputTriangle t, ExactMeshArrangement.InputTriangle U, double[] f, int o, double[] pls, int po)
            {
                f[o] = double.NaN;
                double[] ua = U.PlaneApprox;
                for (int q = 0; q < 4; ++q)
                    pls[po + q] = ua[q];
                double[] pt = t.PlaneApprox;
                Vector3d[] c = scratchC;
                double[] ce = scratchCe, g = scratchG, ge = scratchGe;
                int[] sg = scratchSg;
                for (int k = 0; k < 3; ++k) {
                    c[k] = arr.Approx(U.Corners[k]);
                    ce[k] = arr.ApproxError(U.Corners[k]) * (1 + 1e-15);
                    g[k] = plane_dist(pt, c[k], ce[k], out ge[k]);
                    if (!(Math.Abs(g[k]) > 2 * ge[k]) || !(Math.Abs(g[k]) < double.MaxValue) || !(ge[k] < double.MaxValue))
                        return;
                    sg[k] = g[k] > 0 ? 1 : -1;
                }
                int a;
                if (sg[0] == sg[1] && sg[1] == sg[2])
                    return;
                a = sg[1] == sg[2] ? 0 : sg[0] == sg[2] ? 1 : 2;
                int b1 = (a + 1) % 3, b2 = (a + 2) % 3;
                double ax1, ay1, rx1, ry1, ax2, ay2, rx2, ry2;
                foot_end(c[a], c[b1], Math.Abs(g[a]), Math.Abs(g[b1]), ge[a], ge[b1], ce[a], ce[b1], out ax1, out ay1, out rx1, out ry1);
                foot_end(c[a], c[b2], Math.Abs(g[a]), Math.Abs(g[b2]), ge[a], ge[b2], ce[a], ce[b2], out ax2, out ay2, out rx2, out ry2);
                double rx = MathUtil.MaxExact(rx1, rx2), ry = MathUtil.MaxExact(ry1, ry2);
                if (!(Math.Abs(ax1) < double.MaxValue && Math.Abs(ay1) < double.MaxValue && Math.Abs(ax2) < double.MaxValue && Math.Abs(ay2) < double.MaxValue
                    && rx < double.MaxValue && ry < double.MaxValue))
                    return;
                f[o] = ax1; f[o + 1] = ay1; f[o + 2] = ax2; f[o + 3] = ay2; f[o + 4] = rx; f[o + 5] = ry;
            }

            // true where the footprint of candidate k provably misses the query box [ax, bx] x [ay, by]: the segment of the centres,
            // padded by (rx, ry), against the box (the separating axes of the box and of the segment's line, with a margin for
            // the roundings); false (keep) where the footprint is missing or a value is not finite
            internal bool footprint_misses(int k, double ax, double ay, double bx, double by)
            {
                int o = 6 * k;
                double c1x = fp[o], c1y = fp[o + 1], c2x = fp[o + 2], c2y = fp[o + 3], rx = fp[o + 4], ry = fp[o + 5];
                if (c1x != c1x)
                    return false;
                if (MathUtil.MinExact(c1x, c2x) - rx > bx || MathUtil.MaxExact(c1x, c2x) + rx < ax
                    || MathUtil.MinExact(c1y, c2y) - ry > by || MathUtil.MaxExact(c1y, c2y) + ry < ay)
                    return true;
                double dx = c2x - c1x, dy = c2y - c1y;
                double mx = (ax + bx) / 2, my = (ay + by) / 2, hx = (bx - ax) / 2, hy = (by - ay) / 2;
                double cr = dx * (my - c1y) - dy * (mx - c1x);
                double reach = (hx + rx) * Math.Abs(dy) + (hy + ry) * Math.Abs(dx);
                double s = Math.Abs(mx) + Math.Abs(my) + Math.Abs(c1x) + Math.Abs(c1y) + Math.Abs(c2x) + Math.Abs(c2y) + hx + hy + rx + ry;
                double tol = 1e-12 * (Math.Abs(dx) + Math.Abs(dy)) * s;
                return Math.Abs(cr) > reach + tol;
            }

            // #2409 B1: arms the footprint filter for the next Query (p and q within ep and eq of the exact centroids per
            // coordinate, for the plane guard): the grid belongs to one thread's cluster, and Query disarms it
            public void ArmFootprint(double ep, double eq)
            {
                armed = fp != null;
                armedEp = ep; armedEq = eq;
            }
            bool armed;
            double armedEp, armedEq;
            // the candidates of the last armed Query that the footprint dropped and that it passed (the box test passed both)
            public int LastDropped, LastPassed;

            // f(triangle) for each candidate of the segment p-q (grid coordinates, each within error of the exact point); armed
            // (ArmFootprint): without the candidates whose footprint U ∩ plane(t) misses the query box, unless a centroid may lie
            // in U's plane (where visit counts a degenerate step without a crossing: the plane guard)
            public void Query<TV>(Vector3d p, Vector3d q, double error, ref TV f) where TV : struct, TriangleBoxTree.IIndexVisitor
            {
                bool useFp = armed;
                armed = false;
                LastDropped = LastPassed = 0;
                if (tri.Length == 0)
                    return;
                double pad = error * (1 + 1e-12) + 1e-15 * (Math.Abs(p[i]) + Math.Abs(p[j]) + Math.Abs(q[i]) + Math.Abs(q[j])) + 1e-300;
                double ax = MathUtil.MinExact(p[i], q[i]) - pad, ay = MathUtil.MinExact(p[j], q[j]) - pad, bx = MathUtil.MaxExact(p[i], q[i]) + pad, by = MathUtil.MaxExact(p[j], q[j]) + pad;
                useFp = useFp && Math.Abs(ax) < double.MaxValue && Math.Abs(ay) < double.MaxValue && Math.Abs(bx) < double.MaxValue && Math.Abs(by) < double.MaxValue;
                ++query;
                for (int cx = cell(ax, x0, cw, nx); cx <= cell(bx, x0, cw, nx); ++cx)
                    for (int cy = cell(ay, y0, ch, ny); cy <= cell(by, y0, ch, ny); ++cy) {
                        List<int> c = cells[cx * ny + cy];
                        if (c == null)
                            continue;
                        foreach (int k in c) {
                            if (stamp[k] == query || box[4 * k] > bx || box[4 * k + 2] < ax || box[4 * k + 1] > by || box[4 * k + 3] < ay)
                                continue;
                            stamp[k] = query;
                            if (useFp && footprint_misses(k, ax, ay, bx, by)
                                && plane_side_abs(pl, 4 * k, p, armedEp) != 2 && plane_side_abs(pl, 4 * k, q, armedEq) != 2) {
                                ++LastDropped;
                                continue;
                            }
                            ++LastPassed;
                            f.Visit(tri[k]);
                        }
                    }
            }
        }

        /// <summary>
        /// Compact open-addressed per-piece memo of exact plane sides (ui -&gt; -1 / 0 / +1) for trace_open_winding (#1047).
        /// Each occupied slot packs ((ulong)(uint)(side + 2) &lt;&lt; 32) | (uint)ui; 0 denotes an empty slot (side + 2 is 1..3).
        /// Starts at 16 slots (128 bytes, two L1 cache lines) and is pooled per cluster as BFS pieces retire.
        /// </summary>
        internal sealed class PieceSideCache
        {
            ulong[] entries = new ulong[16];
            int count;

            public int Capacity { get { return entries.Length; } }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            static int hash(uint k, int mask)
            {
                unchecked {
                    uint h = k * 0x9E3779B1u;
                    return (int)(h ^ (h >> 16)) & mask;
                }
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public bool TryGet(int ui, out int side, out int slot)
            {
                ulong[] e = entries;
                int mask = e.Length - 1;
                uint k = (uint)ui;
                int s = hash(k, mask);
                while (true) {
                    ulong v = e[s];
                    if (v == 0) {
                        side = 0;
                        slot = s;
                        return false;
                    }
                    if ((uint)v == k) {
                        side = (int)(v >> 32) - 2;
                        slot = s;
                        return true;
                    }
                    s = (s + 1) & mask;
                }
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void PutAt(int ui, int side, int slot)
            {
                ulong[] e = entries;
                if (count + 1 > e.Length - (e.Length >> 2)) {
                    grow_and_insert(ui, side);
                    return;
                }
                e[slot] = ((ulong)(uint)(side + 2) << 32) | (uint)ui;
                count++;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void Put(int ui, int side)
            {
                ulong[] e = entries;
                if (count + 1 > e.Length - (e.Length >> 2)) {
                    grow_and_insert(ui, side);
                    return;
                }
                int mask = e.Length - 1;
                uint k = (uint)ui;
                int s = hash(k, mask);
                while (e[s] != 0)
                    s = (s + 1) & mask;
                e[s] = ((ulong)(uint)(side + 2) << 32) | k;
                count++;
            }

            [MethodImpl(JitHints.Optimize)]
            void grow_and_insert(int ui, int side)
            {
                ulong[] old = entries;
                int newCap = old.Length * 2;
                ulong[] next = new ulong[newCap];
                int mask = newCap - 1;
                for (int i = 0; i < old.Length; ++i) {
                    ulong v = old[i];
                    if (v == 0)
                        continue;
                    int s = hash((uint)v, mask);
                    while (next[s] != 0)
                        s = (s + 1) & mask;
                    next[s] = v;
                }
                uint k = (uint)ui;
                int ins = hash(k, mask);
                while (next[ins] != 0)
                    ins = (ins + 1) & mask;
                next[ins] = ((ulong)(uint)(side + 2) << 32) | k;
                entries = next;
                count++;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void Clear()
            {
                if (count > 0) {
                    Array.Clear(entries, 0, entries.Length);
                    count = 0;
                }
            }
        }

        // carried_crossings' test of one candidate triangle (lever 4: a struct, so that a call allocates no closure and no
        // delegates; the same tests in the same order as the lambda it replaces)
        struct CrossVisit : TriangleBoxTree.IIndexVisitor
        {
            public ExactMeshBoolean B;
            public ExactMeshArrangement.InputTriangle Sp, Sq;
            public int SrcP, SrcQ;
            public Func<int, int, int> InteriorSide;
            public bool Prefilter;          // the box tree's candidates (no crossing grid): the plane prefilter first
            public Vector3d Xp, Xq, Gp, Gq;
            public double Ap, Aq, Lp, Lq;
            public LocalFrame Frame;
            public Center Cp, Cq;
            public PieceSideCache CacheP, CacheQ;   // per-piece local_side memos (null until first filter miss)
            public Stack<PieceSideCache> MemoPool;  // cluster pool (null when MemoTracedSides is false)
            public int Crossings;
            public bool Degenerate;
            // (the box tree's queries: k indexes Tris, degenerate triangles are skipped, Found counts the others)
            public List<int> Tris;
            public long Found;

            [MethodImpl(JitHints.Optimize)]
            public void Visit(int k)
            {
                if (Tris == null) {
                    visit(k);
                    return;
                }
                if (B.arr.Triangles[Tris[k]].Degenerate)
                    return;
                ++Found;
                visit(Tris[k]);
            }

            [MethodImpl(JitHints.Optimize)]
            void visit(int ui)
            {
                if (Degenerate) return;
                if (SrcP != SrcQ && (ui == SrcP || ui == SrcQ)) {
                    // (T5: the pieces' own input triangles, met by a step between them where they are triangles of M. The
                    // centroid in U lies in its plane; the other's side of that plane is that of its triangle's interior.
                    // Where that is decided, the segment meets U's plane only at the end in U, an interior point of U:
                    // a crossing exactly where the displaced ends lie on different sides, as the general test finds it)
                    int a0 = ui == SrcP ? 0 : InteriorSide(ui, SrcP), b0 = ui == SrcQ ? 0 : InteriorSide(ui, SrcQ);
                    if (a0 != 2 && b0 != 2) {
                        // (an end in U's plane: the side its own piece's normal points to, as in the general test; both
                        // in the plane on different sides, a flap folded onto U with the opposite orientation (review of
                        // #675): degenerate)
                        // (lever 4: each sign only where own_triangle_crossing reads it, an end in U's plane; on stack limbs)
                        var U0 = B.arr.Triangles[ui];
                        int own = own_triangle_crossing(a0, b0,
                            a0 != 0 ? 0 : ExactLimbSigns.Dot(Sp.NX, Sp.NY, Sp.NZ, U0.NX, U0.NY, U0.NZ),
                            b0 != 0 ? 0 : ExactLimbSigns.Dot(Sq.NX, Sq.NY, Sq.NZ, U0.NX, U0.NY, U0.NZ));
                        if (own == 2)
                            Degenerate = true;
                        else
                            Crossings += own;
                        return;
                    }
                }
                if (Prefilter) {
                    // (T5: the box tree's candidates around the step's corners, most with both centroids strictly on one
                    // side of their plane: no crossing and no degenerate case, decided on the grid approximations with
                    // their absolute errors before the corners are converted into the frame)
                    double[] pa = B.arr.Triangles[ui].PlaneApprox;
                    int sa = plane_side_abs(pa, Xp, Ap);
                    if (sa != 2 && sa == plane_side_abs(pa, Xq, Aq))
                        return;
                }
                var U = B.arr.Triangles[ui];
                int c0 = U.Corners[0], c1 = U.Corners[1], c2 = U.Corners[2];
                Vector3d d0 = Frame.Corner(c0), d1 = Frame.Corner(c1), d2 = Frame.Corner(c2);
                double e0 = LocalFrame.PointError(d0), e1 = LocalFrame.PointError(d1), e2 = LocalFrame.PointError(d2);
                int a = B.local_side(U, ui, SrcP, InteriorSide, Cp, ref d0, ref d1, ref d2, ref Gp, e0, e1, e2, Lp, ref CacheP, MemoPool),
                    b = B.local_side(U, ui, SrcQ, InteriorSide, Cq, ref d0, ref d1, ref d2, ref Gq, e0, e1, e2, Lq, ref CacheQ, MemoPool);
                // (a centroid in the plane: the side its piece's front points to)
                int ae = a != 0 ? a : ExactLimbSigns.Dot(Sp.NX, Sp.NY, Sp.NZ, U.NX, U.NY, U.NZ);
                int be = b != 0 ? b : ExactLimbSigns.Dot(Sq.NX, Sq.NY, Sq.NZ, U.NX, U.NY, U.NZ);
                if (ae == 0 || be == 0) { Degenerate = true; return; }
                if (ae == be) return;
                // (both centroids in the plane, on different sides of it: where the displaced segment crosses it is not
                // determined here)
                if (a == 0 && b == 0) { Degenerate = true; return; }
                int o0 = B.DisableFilters ? 2 : orient3d_filtered_err(ref Gp, ref Gq, ref d0, ref d1, Lp, Lq, e0, e1);
                int o1 = B.DisableFilters ? 2 : orient3d_filtered_err(ref Gp, ref Gq, ref d1, ref d2, Lp, Lq, e1, e2);
                int o2 = B.DisableFilters ? 2 : orient3d_filtered_err(ref Gp, ref Gq, ref d2, ref d0, Lp, Lq, e2, e0);
                if (o0 == 2 || o1 == 2 || o2 == 2) {
                    ExactPoint3 x0 = B.arr.Exact(c0), x1 = B.arr.Exact(c1), x2 = B.arr.Exact(c2);
                    if (o0 == 2) o0 = orient3d_exact(Cp.P, Cq.P, x0, x1);
                    if (o1 == 2) o1 = orient3d_exact(Cp.P, Cq.P, x1, x2);
                    if (o2 == 2) o2 = orient3d_exact(Cp.P, Cq.P, x2, x0);
                }
                if (o0 == 0 || o1 == 0 || o2 == 0) {
                    if ((o0 >= 0 && o1 >= 0 && o2 >= 0) || (o0 <= 0 && o1 <= 0 && o2 <= 0))
                        Degenerate = true;
                    return;
                }
                if (o0 == o1 && o1 == o2)
                    Crossings += be;
            }
        }
    }
}
