// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;
using g3.CoreMathPort;

namespace g3
{
    // sifting: replacing two neighbouring Steiner points by one
    public sealed partial class QualityMesh2
    {
        internal sealed partial class Refiner
        {
            /// <summary> the (2,1) move skips cavities with more boundary vertices than this (as the removal caps the star degree) </summary>
            const int MaxSiftDegree = 64;
            bool siftAborted;
            string siftAbortReason;

            void Abort(string reason) { siftAborted = true; siftAbortReason = reason; ++SiftMismatchForTests; }

            /// <summary> tests only (per thread): sifts whose triangulation was not reproduced exactly by the deletions and the insertion (expected 0) </summary>
            [ThreadStatic] internal static int SiftMismatchForTests;
            /// <summary> tests only (per thread): sifts won by the worst-triangle placement push, by the general Delaunay pocket fallback, or via the 4-way interior-diagonal pocket split </summary>
            [ThreadStatic] internal static int SiftPushWinsForTests, SiftPocketWinsForTests, SiftPocketEdgeSplitForTests;

            sealed class SiftPocketScratch
            {
                internal readonly Vector2d[] Pts = new Vector2d[MaxSiftDegree + 1];
                internal readonly Vector2d[] Loc = new Vector2d[MaxSiftDegree];
                internal readonly int[] RawRing = new int[MaxSiftDegree], RawOuterEdge = new int[MaxSiftDegree];
                internal readonly int[] VTris = new int[MaxSiftDegree + 4], WTris = new int[MaxSiftDegree + 4];
                internal readonly int[] OuterH = new int[MaxSiftDegree], OuterSeg = new int[MaxSiftDegree];
                internal readonly int[] BaseV = new int[3 * MaxSiftDegree], BaseH = new int[3 * MaxSiftDegree];
                internal readonly int[] TV = new int[3 * MaxSiftDegree], TH = new int[3 * MaxSiftDegree];
                internal readonly int[] BNext = new int[MaxSiftDegree], BPrev = new int[MaxSiftDegree], BEdge = new int[MaxSiftDegree];
            }

            readonly List<int> siftRing = new List<int>(), siftNeighbours = new List<int>();
            readonly List<Vector2d> siftCandidates = new List<Vector2d>();

            /// <summary>
            /// The (2,1) move of <see cref="QualityMesh2.CoarseningRounds"/> ("Delaunay sifting": M. A. Abdelkader, S. A. Mitchell,
            /// M. S. Ebeida, <i>Steiner point reduction in planar Delaunay meshes</i>, CG:YRF 2014): two adjacent free Steiner vertices v
            /// and w are replaced by one point q of their cavity (the triangles at v or w) when the retriangulation of the cavity with q
            /// meets every active bound: every triangle positively oriented, at least <see cref="QualityMesh2.MinAngle"/> and at most
            /// <see cref="QualityMesh2.MaxAngle"/>, within the area bound, no subsegment of the boundary encroached (unless locked),
            /// interior edges strictly Delaunay and boundary edges locally Delaunay against the triangles outside (across segments only in
            /// the conforming mode). Five fixed candidates (boundary centroid, midpoint of vw, cavity ODT point, and midpoints between
            /// centroid and the other two) are tried first on a pure fan from q; the best smallest fan angle wins, ties to the earlier.
            /// If all five fail on orientation or minimum angle (not area or boundary), a 5-step worst-triangle push in the 2^-ex frame
            /// searches for a better fan point. If a candidate met every per-triangle bound but failed an inner fan edge's Delaunay test,
            /// an exact general Delaunay pocket (ear-clipping, point insertion, Lawson flips) is checked so non-fan cavities with ear
            /// triangles can still succeed. The move is made by deleting v and w and inserting q, and every triangle of the made cavity
            /// is verified to reproduce the checked triangulation. Pairs are taken in vertex-index order in a 2^k-scaled frame at v.
            /// Not on the snap grid; cavities of more than 64 boundary vertices are skipped. Returns the number of vertices removed.
            /// </summary>
            int SiftPass()
            {
                if (grid != null) return 0;
                if (SpecEnabled(k.VertexCount - firstSteiner, SpecPassKind.Sift)) return SpecPass(SpecPassKind.Sift, null);
                return SiftPassSerial();
            }

            int SiftPassSerial()
            {
                int sifted = 0, checkedCount = 0;
                for (int v = firstSteiner; v < k.VertexCount; ++v) {
                    if ((++checkedCount & 255) == 0) b.cancel.ThrowIfCancellationRequested();
                    if (siftAborted) return sifted;
                    if (v == k.Infinite || !TakeDirty(v, DirtySift)) continue;
                    ++CoarseningTriesForTests;
                    if (SiftVertex(v)) ++sifted;
                }
                return sifted;
            }

            /// <summary> checks that v is a free interior Steiner vertex while collecting its star half-edges in one pass </summary>
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            bool CollectFreeStarEdges(int v, List<int> edges)
            {
                edges.Clear();
                var seg = k.Seg;
                foreach (int e in k.Star(v)) {
                    int t = e / 3;
                    if (k.IsGhost(t) || !InDomain(t) || seg[e] >= 0 || seg[Prev(e)] >= 0) return false;
                    edges.Add(e);
                }
                return edges.Count > 0;
            }

            /// <summary> the (2,1) moves of v, after the frontier took it: the first neighbour w &gt; v that succeeds; true when a move was made </summary>
            bool SiftVertex(int v)
            {
                var ring = siftRing; var cands = siftCandidates; var nbrs = siftNeighbours;
                if (!CollectFreeStarEdges(v, nbrs)) return false;
                for (int ni = 0; ni < nbrs.Count; ++ni) {
                    int eVW = nbrs[ni];
                    int w = k.V[Next(eVW)];
                    if (w <= v) continue;
                    if (TrySift(v, w, eVW, ring, cands, serialWorker.Pocket)) {
                        if (specActive) NoteSlotChanges();
                        FlushChanges(-1);
                        if (specActive) k.Dirty.Clear();
                        return true;
                    }
                    if (siftAborted) return false;
                }
                return false;
            }

            /// <summary>
            /// Evaluates a pure fan from <paramref name="q"/> to the <paramref name="rn"/> cavity boundary vertices in <paramref name="s"/>.
            /// Returns 1 if valid (setting <paramref name="minS2"/>), 2 if per-triangle bounds passed up to an inner fan edge failing
            /// strict Delaunay (a general Delaunay pocket may rescue it), 3 if orientation or minimum angle failed (a placement push may
            /// rescue it), or 0 if unusable, maximum angle, area, encroachment, or outside Delaunay failed.
            /// </summary>
            [MethodImpl(JitHints.Optimize)]
            int EvalSiftFan(SiftPocketScratch s, int rn, Vector2d q, double? regionMaxArea, out double minS2)
            {
                minS2 = double.MaxValue;
                if (!Usable(q)) return 0;
                var pts = s.Pts; var outerH = s.OuterH; var outerSeg = s.OuterSeg;
                // (orientation keeps q in the cavity's kernel and guarantees CCW (ppr, pa, q) for every InCircle call below;
                // orientation and min-angle failures are candidates for the placement push)
                for (int i = 0; i < rn; ++i) {
                    int nextI = i + 1 < rn ? i + 1 : 0;
                    if (ExactPredicates.Orient2d(pts[i], pts[nextI], q) <= 0) return 3;
                }
                for (int i = 0; i < rn; ++i) {
                    int nextI = i + 1 < rn ? i + 1 : 0;
                    int prevI = i > 0 ? i - 1 : rn - 1;
                    var pa = pts[i]; var pc = pts[nextI]; var ppr = pts[prevI];
                    double qx = pc.x - pa.x, qy = pc.y - pa.y, rx = q.x - pa.x, ry = q.y - pa.y;
                    int ex; double localArea, a2sq, maxProd;
                    if (qx == 0 && qy == 0 && rx == 0 && ry == 0) {
                        ex = 0; localArea = 0; a2sq = 0; maxProd = 1;
                    } else {
                        ex = ScaleOf(qx, qy, rx, ry);
                        double inv = Pow2OrZero(-ex);
                        double q0x, q0y, r0x, r0y;
                        if (inv != 0.0) { q0x = qx * inv; q0y = qy * inv; r0x = rx * inv; r0y = ry * inv; }
                        else { q0x = ExactPoint3.ScaleB(qx, -ex); q0y = ExactPoint3.ScaleB(qy, -ex); r0x = ExactPoint3.ScaleB(rx, -ex); r0y = ExactPoint3.ScaleB(ry, -ex); }
                        localArea = 0.5 * (q0x * r0y - q0y * r0x);
                        double area2 = 2.0 * localArea;
                        if (!(area2 > 0)) { a2sq = 0; maxProd = 1; }
                        else {
                            double dx = r0x - q0x, dy = r0y - q0y;
                            double lq = q0x * q0x + q0y * q0y;
                            double lr = r0x * r0x + r0y * r0y;
                            double ld = dx * dx + dy * dy;
                            double p0 = lq * lr, p1 = ld * lq, p2 = lr * ld;
                            maxProd = p0 >= p1 ? (p0 >= p2 ? p0 : p2) : (p1 >= p2 ? p1 : p2);
                            a2sq = area2 * area2;
                        }
                    }
                    // Defer the division a2sq / maxProd until after area/InCircle/outside checks unless near sin2Min (or subnormal rhs).
                    if (options.MinAngle > 0 && FanAngleBelowMin(a2sq, maxProd, sin2Min)) return 3;
                    if (hasMax && maxRefine.AnyCornerAbove(pa, pc, q)) return 0;
                    if (regionMaxArea != null && ExceedsScaledAreaFromLocal(localArea, ex, regionMaxArea.Value)) return 0;
                    // the fan's inner edge q-a between (pr, a, q) and (a, c, q), strictly Delaunay: a tie or failure may be rescued by a general pocket
                    if (ExactPredicates.InCircle(ppr, pa, q, pc) >= 0) return 2;
                    // the boundary edge a-c against the triangle outside it
                    int oe = outerH[i], ot = oe / 3, segId = outerSeg[i];
                    bool outsideIn = !k.IsGhost(ot) && ExactPredicates.InCircle(pa, pc, q, k.Point(k.V[Prev(oe)])) > 0;
                    if (segId >= 0) {
                        if (!LockedSeg(segId) && EncroachesOn(pa, pc, q)) return 0;
                        if (options.Conforming && outsideIn) return 0;
                    } else if (outsideIn) return 0;
                    double s2 = a2sq / maxProd;
                    if (s2 < minS2) minS2 = s2;
                }
                return 1;
            }

            /// <summary>
            /// Computes the exact constrained Delaunay triangulation of the <paramref name="rn"/>-gon cavity in <paramref name="s"/> with
            /// interior vertex <paramref name="q"/> (ear-clipping, point location, Lawson flips), requires every interior edge to be
            /// strictly Delaunay (so deletion + insertion reproduces the exact pocket), and checks every triangle against all active
            /// bounds and boundary constraints. On success, the <paramref name="rn"/> pocket triangles are in <c>s.TV[0..3*rn-1]</c>
            /// (local vertex index <paramref name="rn"/> denotes <paramref name="q"/>). Read-only on the kernel and on this object.
            /// </summary>
            bool EvalSiftPocket(SiftPocketScratch s, int rn, Vector2d q, double? regionMaxArea, out double minS2, out bool usedEdgeSplit)
            {
                minS2 = double.MaxValue; usedEdgeSplit = false;
                if (!Usable(q) || rn < 4) return false;
                var pts = s.Pts;
                pts[rn] = q;
                int m0 = rn - 2;
                var baseV = s.BaseV; var baseH = s.BaseH;
                var bNext = s.BNext; var bPrev = s.BPrev; var bEdge = s.BEdge;
                for (int i = 0; i < rn; ++i) { bNext[i] = (i + 1) % rn; bPrev[i] = (i + rn - 1) % rn; bEdge[i] = -i - 1; }
                int rem = rn, bCur = 0, bBuilt = 0, bStall = 0;
                while (rem > 3) {
                    int ip = bPrev[bCur], ic = bCur, inx = bNext[bCur];
                    bool isEar = ExactPredicates.Orient2d(pts[ip], pts[ic], pts[inx]) > 0;
                    if (isEar) {
                        for (int scan = bNext[inx]; scan != ip; scan = bNext[scan]) {
                            if (ExactPredicates.Orient2d(pts[ip], pts[ic], pts[scan]) >= 0
                                && ExactPredicates.Orient2d(pts[ic], pts[inx], pts[scan]) >= 0
                                && ExactPredicates.Orient2d(pts[inx], pts[ip], pts[scan]) >= 0) { isEar = false; break; }
                        }
                    }
                    if (!isEar) {
                        bCur = inx;
                        if (++bStall > rem) return false;
                        continue;
                    }
                    bStall = 0;
                    int e0 = 3 * bBuilt;
                    baseV[e0] = ip; baseV[e0 + 1] = ic; baseV[e0 + 2] = inx;
                    int h0 = bEdge[ip], h1 = bEdge[ic];
                    baseH[e0] = h0; if (h0 >= 0) baseH[h0] = e0;
                    baseH[e0 + 1] = h1; if (h1 >= 0) baseH[h1] = e0 + 1;
                    baseH[e0 + 2] = -1;
                    bEdge[ip] = e0 + 2;
                    bNext[ip] = inx; bPrev[inx] = ip;
                    bCur = inx; --rem; ++bBuilt;
                }
                {
                    int ip = bPrev[bCur], ic = bCur, inx = bNext[bCur];
                    if (ExactPredicates.Orient2d(pts[ip], pts[ic], pts[inx]) <= 0) return false;
                    int e0 = 3 * bBuilt;
                    baseV[e0] = ip; baseV[e0 + 1] = ic; baseV[e0 + 2] = inx;
                    int h0 = bEdge[ip], h1 = bEdge[ic], h2 = bEdge[inx];
                    baseH[e0] = h0; if (h0 >= 0) baseH[h0] = e0;
                    baseH[e0 + 1] = h1; if (h1 >= 0) baseH[h1] = e0 + 1;
                    baseH[e0 + 2] = h2; if (h2 >= 0) baseH[h2] = e0 + 2;
                }

                // Locate q inside the base triangulation (strictly interior or on an interior diagonal; never on the boundary or a vertex)
                int hit = -1, hitEdge = -1;
                for (int t = 0; t < m0; ++t) {
                    int a = baseV[3 * t], c = baseV[3 * t + 1], d = baseV[3 * t + 2];
                    double o0 = ExactPredicates.Orient2d(pts[a], pts[c], q);
                    if (o0 < 0) continue;
                    double o1 = ExactPredicates.Orient2d(pts[c], pts[d], q);
                    if (o1 < 0) continue;
                    double o2 = ExactPredicates.Orient2d(pts[d], pts[a], q);
                    if (o2 < 0) continue;
                    if (o0 == 0 && baseH[3 * t] < 0) return false;
                    if (o1 == 0 && baseH[3 * t + 1] < 0) return false;
                    if (o2 == 0 && baseH[3 * t + 2] < 0) return false;
                    if ((o0 == 0 ? 1 : 0) + (o1 == 0 ? 1 : 0) + (o2 == 0 ? 1 : 0) > 1) return false;
                    hit = t;
                    if (o0 == 0) hitEdge = 3 * t;
                    else if (o1 == 0) hitEdge = 3 * t + 1;
                    else if (o2 == 0) hitEdge = 3 * t + 2;
                    break;
                }
                if (hit < 0) return false;

                var tV = s.TV; var tH = s.TH;
                Array.Copy(baseV, tV, 3 * m0);
                Array.Copy(baseH, tH, 3 * m0);
                if (hitEdge < 0) {
                    int a = tV[3 * hit], c = tV[3 * hit + 1], d = tV[3 * hit + 2];
                    int ha = tH[3 * hit], hc = tH[3 * hit + 1], hd = tH[3 * hit + 2];
                    int t0 = hit, t1 = m0, t2 = m0 + 1;
                    tV[3 * t0] = a; tV[3 * t0 + 1] = c; tV[3 * t0 + 2] = rn;
                    tV[3 * t1] = c; tV[3 * t1 + 1] = d; tV[3 * t1 + 2] = rn;
                    tV[3 * t2] = d; tV[3 * t2 + 1] = a; tV[3 * t2 + 2] = rn;
                    tH[3 * t0] = ha; if (ha >= 0) tH[ha] = 3 * t0;
                    tH[3 * t1] = hc; if (hc >= 0) tH[hc] = 3 * t1;
                    tH[3 * t2] = hd; if (hd >= 0) tH[hd] = 3 * t2;
                    tH[3 * t0 + 1] = 3 * t1 + 2; tH[3 * t1 + 2] = 3 * t0 + 1;
                    tH[3 * t1 + 1] = 3 * t2 + 2; tH[3 * t2 + 2] = 3 * t1 + 1;
                    tH[3 * t2 + 1] = 3 * t0 + 2; tH[3 * t0 + 2] = 3 * t2 + 1;
                } else {
                    int eA = hitEdge, eB = tH[eA];
                    int tA = eA / 3, tB = eB / 3;
                    int a = tV[eA], c = tV[Next(eA)], dA = tV[Prev(eA)], dB = tV[Prev(eB)];
                    int hA1 = tH[Next(eA)], hA2 = tH[Prev(eA)], hB1 = tH[Next(eB)], hB2 = tH[Prev(eB)];
                    int t0 = tA, t1 = tB, t2 = m0, t3 = m0 + 1;
                    tV[3 * t0] = dA; tV[3 * t0 + 1] = a; tV[3 * t0 + 2] = rn;
                    tV[3 * t1] = c;  tV[3 * t1 + 1] = dA; tV[3 * t1 + 2] = rn;
                    tV[3 * t2] = dB; tV[3 * t2 + 1] = c; tV[3 * t2 + 2] = rn;
                    tV[3 * t3] = a;  tV[3 * t3 + 1] = dB; tV[3 * t3 + 2] = rn;
                    tH[3 * t0] = hA2; if (hA2 >= 0) tH[hA2] = 3 * t0;
                    tH[3 * t1] = hA1; if (hA1 >= 0) tH[hA1] = 3 * t1;
                    tH[3 * t2] = hB2; if (hB2 >= 0) tH[hB2] = 3 * t2;
                    tH[3 * t3] = hB1; if (hB1 >= 0) tH[hB1] = 3 * t3;
                    tH[3 * t0 + 1] = 3 * t3 + 2; tH[3 * t3 + 2] = 3 * t0 + 1;
                    tH[3 * t3 + 1] = 3 * t2 + 2; tH[3 * t2 + 2] = 3 * t3 + 1;
                    tH[3 * t2 + 1] = 3 * t1 + 2; tH[3 * t1 + 2] = 3 * t2 + 1;
                    tH[3 * t1 + 1] = 3 * t0 + 2; tH[3 * t0 + 2] = 3 * t1 + 1;
                }

                // Lawson flips on interior edges until locally Delaunay
                bool flipped; int guard = 0;
                do {
                    flipped = false;
                    if (++guard > rn * rn) return false;
                    for (int e = 0; e < 3 * rn; ++e) {
                        int f = tH[e];
                        if (f < 0 || e > f) continue;
                        int en = Next(e), ep = Prev(e), fn = Next(f), fp = Prev(f);
                        int a = tV[e], c = tV[en], p1 = tV[ep], p2 = tV[fp];
                        if (ExactPredicates.InCircle(pts[a], pts[c], pts[p1], pts[p2]) <= 0) continue;
                        int h_en = tH[en], h_ep = tH[ep], h_fn = tH[fn], h_fp = tH[fp];
                        int ta = e / 3, tb = f / 3;
                        tV[3 * ta] = p1; tV[3 * ta + 1] = a; tV[3 * ta + 2] = p2;
                        tV[3 * tb] = p2; tV[3 * tb + 1] = c; tV[3 * tb + 2] = p1;
                        tH[3 * ta] = h_ep; if (h_ep >= 0) tH[h_ep] = 3 * ta;
                        tH[3 * ta + 1] = h_fn; if (h_fn >= 0) tH[h_fn] = 3 * ta + 1;
                        tH[3 * ta + 2] = 3 * tb + 2;
                        tH[3 * tb] = h_fp; if (h_fp >= 0) tH[h_fp] = 3 * tb;
                        tH[3 * tb + 1] = h_en; if (h_en >= 0) tH[h_en] = 3 * tb + 1;
                        tH[3 * tb + 2] = 3 * ta + 2;
                        flipped = true;
                    }
                } while (flipped);

                // Strictly Delaunay on every interior edge (no cocircular tie ambiguity when committed)
                for (int e = 0; e < 3 * rn; ++e) {
                    int f = tH[e];
                    if (f < 0 || e > f) continue;
                    if (ExactPredicates.InCircle(pts[tV[e]], pts[tV[Next(e)]], pts[tV[Prev(e)]], pts[tV[Prev(f)]]) >= 0) return false;
                }

                // Every pocket triangle must keep all active bounds and every boundary edge must stay Delaunay / unencroached
                var outerH = s.OuterH; var outerSeg = s.OuterSeg;
                for (int i = 0; i < rn; ++i) {
                    var pa = pts[tV[3 * i]]; var pc = pts[tV[3 * i + 1]]; var pd = pts[tV[3 * i + 2]];
                    if (!NewTriangleWithinBounds(pa, pc, pd, regionMaxArea, out double s2)) return false;
                    if (s2 < minS2) minS2 = s2;
                    for (int j = 0; j < 3; ++j) {
                        int lh = tH[3 * i + j];
                        if (lh >= 0) continue;
                        int bi = -lh - 1;
                        int oe = outerH[bi], ot = oe / 3, segId = outerSeg[bi];
                        var pu = pts[tV[3 * i + j]]; var pw = pts[tV[3 * i + (j + 1) % 3]]; var pApex = pts[tV[3 * i + (j + 2) % 3]];
                        bool outsideIn = !k.IsGhost(ot) && ExactPredicates.InCircle(pu, pw, pApex, k.Point(k.V[Prev(oe)])) > 0;
                        if (segId >= 0) {
                            if (!LockedSeg(segId) && EncroachesOn(pu, pw, pApex)) return false;
                            if (options.Conforming && outsideIn) return false;
                        } else if (outsideIn) return false;
                    }
                }
                usedEdgeSplit = hitEdge >= 0;
                return true;
            }

            bool TrySift(int v, int w, int eVW, List<int> ring, List<Vector2d> cands, SiftPocketScratch sp)
            {
                if (!EvaluateSift(v, w, eVW, ring, cands, sp, out Vector2d best, out double? regionMaxArea, out byte winKind)) return false;
                if (specActive) { SpecMarkStar(v); SpecMarkStar(w); }
                if (winKind == 1) ++SiftPushWinsForTests;
                else if (winKind >= 2) { ++SiftPocketWinsForTests; if (winKind == 3) ++SiftPocketEdgeSplitForTests; }
                // (both are free and inside the domain: the deletions are not expected to refuse; if one does, or the made triangulation is not the
                // checked one, the coarsening stops for this run with a diagnostic: never going on silently after a broken invariant)
                if (!k.DeleteVertex(v)) { Abort("a free Steiner vertex could not be deleted"); return false; }
                if (!k.DeleteVertex(w)) { Abort("the second vertex of a (2,1) move could not be deleted"); return true; }
                { int fe = k.FindEdge(ring[0], ring[1]); if (fe >= 0) k.LocateHint(fe / 3); }
                int qv = k.InsertPoint(best.x, best.y);
                if (b.heights != null) b.SetHeightOnReference(qv);
                int rn = ring.Count;
                if (winKind < 2) {
                    int deg = 0;
                    foreach (int e in k.Star(qv)) {
                        ++deg;
                        // the made fan, checked again with every per-triangle bound (angles, maximum angle, area)
                        if (!NewTriangleWithinBounds(k.Point(k.V[e]), k.Point(k.V[Next(e)]), k.Point(k.V[Prev(e)]), regionMaxArea, out _)) { Abort("a triangle of a (2,1) move broke a bound"); return true; }
                    }
                    if (deg != rn) { Abort("a (2,1) move made another fan than the checked one"); return true; }
                } else {
                    // verify every triangle of the checked general Delaunay pocket (including ear triangles not incident to qv)
                    var tV = sp.TV;
                    for (int i = 0; i < rn; ++i) {
                        int a = tV[3 * i] == rn ? qv : ring[tV[3 * i]];
                        int c = tV[3 * i + 1] == rn ? qv : ring[tV[3 * i + 1]];
                        int d = tV[3 * i + 2] == rn ? qv : ring[tV[3 * i + 2]];
                        int fe = k.FindEdge(a, c);
                        if (fe < 0 || k.V[Prev(fe)] != d) { Abort("a (2,1) move made another triangulation than the checked one"); return true; }
                        if (!NewTriangleWithinBounds(k.Point(a), k.Point(c), k.Point(d), regionMaxArea, out _)) { Abort("a triangle of a (2,1) move broke a bound"); return true; }
                    }
                }
                return true;
            }

            /// <summary>
            /// The evaluation of the (2,1) move of v and w: read-only on the kernel and on this object (it writes only the scratch
            /// collections it is given, so threads with their own scratch may run it at the same time on an unchanged mesh). True when a
            /// candidate point <paramref name="best"/> meets every bound (<paramref name="winKind"/>: 0 fixed fan, 1 pushed fan,
            /// 2 general pocket 3-way split, 3 general pocket 4-way interior edge split).
            /// </summary>
            [MethodImpl(JitHints.Optimize)]
            bool EvaluateSift(int v, int w, int eVW, List<int> ring, List<Vector2d> cands, SiftPocketScratch sp, out Vector2d best, out double? regionMaxArea, out byte winKind)
            {
                best = default; regionMaxArea = null; winKind = 0;
                if (w == k.Infinite) return false;
                var H = k.H; var V = k.V; var Tag = k.Tag; var Seg = k.Seg;
                Debug.Assert(V[eVW] == v && V[Next(eVW)] == w);
                int fWV = H[eVW];
                if (fWV < 0) return false;
                // Fused FreeSteiner(w) check on the two shared triangles tL and tR (v is already verified free, so tL/tR are in-domain non-ghost and Seg[eVW]/Seg[fWV] < 0).
                int stopW = Next(eVW), prevFWV = Prev(fWV);
                if (Seg[stopW] >= 0 || Seg[prevFWV] >= 0) return false;
                int tL = eVW / 3, tR = fWV / 3;
                int tag = Tag[tL];
                if (Tag[tR] != tag) return false;

                // Direct CCW star walk around v (skipping tL and tR) then around w (skipping tR and tL):
                // concatenates the two outer boundary chains head-to-tail into rawRing[0..rn-1] with zero HashSet/Dictionary work,
                // while recording vTris/wTris and their canonical Star(v)/Star(w) start offsets for exact bit-identical ODT summation.
                var vTris = sp.VTris; var wTris = sp.WTris;
                var rawRing = sp.RawRing; var rawOuterEdge = sp.RawOuterEdge;
                int startV = k.LeavingEdge(v), vStartIdx = 0, vDeg = 0;
                vTris[vDeg++] = tL;
                int rn = 0;
                int stopV = Next(fWV);
                for (int e = H[Prev(eVW)]; e != stopV; e = H[Prev(e)]) {
                    if (e < 0 || vDeg > MaxSiftDegree + 2 || rn >= MaxSiftDegree) return false;
                    int t = e / 3;
                    if (Tag[t] != tag) return false;
                    if (e == startV) vStartIdx = vDeg;
                    vTris[vDeg++] = t;
                    int oe = Next(e);
                    int a = V[oe];
                    if (a == v || a == w) return false;
                    rawRing[rn] = a;
                    rawOuterEdge[rn] = oe;
                    ++rn;
                }
                if (stopV == startV) vStartIdx = vDeg;
                vTris[vDeg++] = tR;

                int startW = k.LeavingEdge(w), wStartIdx = 0, wDeg = 0;
                for (int e = H[prevFWV]; e != stopW; e = H[Prev(e)]) {
                    if (e < 0 || wDeg > MaxSiftDegree + 2 || rn >= MaxSiftDegree) return false;
                    int t = e / 3;
                    // Fused FreeSteiner(w) check across the rest of Star(w): non-ghost, same domain tag (>= 0), no constrained edge at w.
                    if (k.IsGhost(t) || Tag[t] != tag || Seg[e] >= 0 || Seg[Prev(e)] >= 0) return false;
                    if (e == startW) wStartIdx = wDeg;
                    wTris[wDeg++] = t;
                    int oe = Next(e);
                    int a = V[oe];
                    if (a == v || a == w) return false;
                    rawRing[rn] = a;
                    rawOuterEdge[rn] = oe;
                    ++rn;
                }
                if (rn < 3) return false;

                // Reject self-touching boundary (duplicate ring vertex) and locate canonical minimum ring vertex.
                int minPos = 0, minV = rawRing[0];
                for (int i = 0; i < rn; ++i) {
                    int ri = rawRing[i];
                    if (ri < minV) { minV = ri; minPos = i; }
                    for (int j = i + 1; j < rn; ++j)
                        if (rawRing[j] == ri) return false;
                }

                regionMaxArea = options.MaxArea;
                if (tag > 0) { var ra = b.input.Regions[tag - 1].MaxArea; if (ra != null) regionMaxArea = regionMaxArea == null ? ra : Math.Min(regionMaxArea.Value, ra.Value); }

                // Rotate ring to start at minV and compute the 2^-ex scaling frame at v.
                ring.Clear();
                var pv = k.Point(v);
                var pts = sp.Pts; var outerH = sp.OuterH; var outerSeg = sp.OuterSeg;
                int ex = int.MinValue;
                for (int i = 0; i < rn; ++i) {
                    int src = minPos + i;
                    if (src >= rn) src -= rn;
                    int ri = rawRing[src];
                    ring.Add(ri);
                    var pi = k.Point(ri);
                    pts[i] = pi;
                    int e1 = ScaleOf(pi.x - pv.x, pi.y - pv.y, 0, 0);
                    if (e1 > ex) ex = e1;
                    int oe0 = rawOuterEdge[src];
                    outerH[i] = H[oe0];
                    outerSeg[i] = Seg[oe0];
                }

                double invEx = Pow2OrZero(-ex);
                var lr = sp.Loc;
                double cenX = 0, cenY = 0;
                for (int i = 0; i < rn; ++i) {
                    double dx = pts[i].x - pv.x, dy = pts[i].y - pv.y;
                    double lx, ly;
                    if (invEx != 0.0) { lx = dx * invEx; ly = dy * invEx; }
                    else { lx = ExactPoint3.ScaleB(dx, -ex); ly = ExactPoint3.ScaleB(dy, -ex); }
                    lr[i] = new Vector2d(lx, ly);
                    cenX += lx; cenY += ly;
                }

                var cen = new Vector2d(cenX / rn, cenY / rn);
                var pw = k.Point(w);
                var mid = new Vector2d(
                    (invEx != 0.0 ? (pw.x - pv.x) * invEx : ExactPoint3.ScaleB(pw.x - pv.x, -ex)) * 0.5,
                    (invEx != 0.0 ? (pw.y - pv.y) * invEx : ExactPoint3.ScaleB(pw.y - pv.y, -ex)) * 0.5);
                cands.Clear();
                cands.Add(cen); cands.Add(mid);

                // Cavity ODT point in exact canonical Star(v) + Star(w) triangle order.
                double sa = 0, scX = 0, scY = 0;
                void AccumOdtTri(int t)
                {
                    var pA = k.Point(V[3 * t]); var pB = k.Point(V[3 * t + 1]); var pC = k.Point(V[3 * t + 2]);
                    double ax, ay, bx, by, cx0, cy0;
                    if (invEx != 0.0) {
                        ax = (pA.x - pv.x) * invEx; ay = (pA.y - pv.y) * invEx;
                        bx = (pB.x - pv.x) * invEx; by = (pB.y - pv.y) * invEx;
                        cx0 = (pC.x - pv.x) * invEx; cy0 = (pC.y - pv.y) * invEx;
                    } else {
                        ax = ExactPoint3.ScaleB(pA.x - pv.x, -ex); ay = ExactPoint3.ScaleB(pA.y - pv.y, -ex);
                        bx = ExactPoint3.ScaleB(pB.x - pv.x, -ex); by = ExactPoint3.ScaleB(pB.y - pv.y, -ex);
                        cx0 = ExactPoint3.ScaleB(pC.x - pv.x, -ex); cy0 = ExactPoint3.ScaleB(pC.y - pv.y, -ex);
                    }
                    double qx = bx - ax, qy = by - ay, rx = cx0 - ax, ry = cy0 - ay;
                    if (!TryLocalCircumcentreOffset(qx, qy, rx, ry, out double ccx, out double ccy)) return;
                    double ar = Math.Abs(qx * ry - qy * rx);
                    sa += ar;
                    scX += (ax + ccx) * ar;
                    scY += (ay + ccy) * ar;
                }
                for (int i = 0; i < vDeg; ++i) {
                    int idx = vStartIdx + i;
                    if (idx >= vDeg) idx -= vDeg;
                    AccumOdtTri(vTris[idx]);
                }
                for (int i = 0; i < wDeg; ++i) {
                    int idx = wStartIdx + i;
                    if (idx >= wDeg) idx -= wDeg;
                    AccumOdtTri(wTris[idx]);
                }
                // O(1) area pigeonhole reject: rn replacement triangles cannot all stay within regionMaxArea if the cavity's area exceeds rn * regionMaxArea.
                // Applied verbatim on sa after the canonical ODT loop so the reject matches master bit-for-bit on every input (including obtuse slivers).
                if (regionMaxArea != null && sa > 0) {
                    double scaledArea = ScaleBFast(regionMaxArea.Value, -2 * ex);
                    if (scaledArea > 0 && !double.IsInfinity(scaledArea) && sa > 2.0 * rn * scaledArea * 1.01) return false;
                }
                if (sa > 0) { var odt = new Vector2d(scX / sa, scY / sa); cands.Add(odt); cands.Add((odt + cen) * 0.5); }
                cands.Add((cen + mid) * 0.5);

                // 1. Evaluate the 5 fixed candidates on the fast pure-fan path (best smallest fan angle wins, ties to earlier)
                double fwdEx = Pow2OrZero(ex);
                double bestS2 = -1;
                Vector2d pocketCand = default; bool hasPocketCand = false;
                bool sawAngleOrOrient = false, sawAreaOrBound = false;
                for (int ci = 0; ci < cands.Count; ++ci) {
                    var c = cands[ci];
                    var q = fwdEx != 0.0
                        ? new Vector2d(pv.x + c.x * fwdEx, pv.y + c.y * fwdEx)
                        : new Vector2d(pv.x + ExactPoint3.ScaleB(c.x, ex), pv.y + ExactPoint3.ScaleB(c.y, ex));
                    int fr = EvalSiftFan(sp, rn, q, regionMaxArea, out double ms);
                    if (fr == 1) { if (ms > bestS2) { bestS2 = ms; best = q; } }
                    else if (fr == 2) { if (!hasPocketCand) { pocketCand = q; hasPocketCand = true; } }
                    else if (fr == 3) sawAngleOrOrient = true;
                    else sawAreaOrBound = true;
                }

                // 2. If all 5 failed on angle or orientation (and none hit area/maxAngle/boundary), run a 5-step worst-triangle push in the 2^-ex frame
                if (bestS2 < 0 && sawAngleOrOrient && !sawAreaOrBound && rn >= 4 && (options.MinAngle <= 0 || rn * options.MinAngle < 360.0)) {
                    const double halfSqrt3 = 0.8660254037844386;
                    double ScoreWorst(Vector2d p, out int worstIdx)
                    {
                        double ms = double.MaxValue; worstIdx = 0;
                        for (int i = 0; i < rn; ++i) {
                            int nextI = i + 1 < rn ? i + 1 : 0;
                            var A = lr[i]; var C = lr[nextI];
                            double cr = (C.x - A.x) * (p.y - A.y) - (C.y - A.y) * (p.x - A.x);
                            double s2 = cr <= 0 ? cr - 1.0 : TriMinSin2(A, C, p);
                            if (s2 < ms) { ms = s2; worstIdx = i; }
                        }
                        return ms;
                    }
                    Vector2d cur = cands[0]; double curS = ScoreWorst(cur, out int wi);
                    double sMid = ScoreWorst(cands[1], out int wMid);
                    if (sMid > curS) { curS = sMid; cur = cands[1]; wi = wMid; }
                    double alpha = 0.25;
                    for (int iter = 0; iter < 5; ++iter) {
                        int nextWi = wi + 1 < rn ? wi + 1 : 0;
                        var A = lr[wi]; var C = lr[nextWi];
                        double ex2 = C.x - A.x, ey2 = C.y - A.y;
                        double tx = 0.5 * (A.x + C.x) - halfSqrt3 * ey2;
                        double ty = 0.5 * (A.y + C.y) + halfSqrt3 * ex2;
                        var np = new Vector2d(cur.x + alpha * (tx - cur.x), cur.y + alpha * (ty - cur.y));
                        double ns = ScoreWorst(np, out int nwi);
                        if (ns > curS) { curS = ns; cur = np; wi = nwi; }
                        else alpha *= 0.5;
                    }
                    if (curS > 0 && (options.MinAngle <= 0 || curS >= sin2Min * 0.99)) {
                        var pushed = fwdEx != 0.0
                            ? new Vector2d(pv.x + cur.x * fwdEx, pv.y + cur.y * fwdEx)
                            : new Vector2d(pv.x + ExactPoint3.ScaleB(cur.x, ex), pv.y + ExactPoint3.ScaleB(cur.y, ex));
                        int fr = EvalSiftFan(sp, rn, pushed, regionMaxArea, out double ms);
                        if (fr == 1) { bestS2 = ms; best = pushed; winKind = 1; }
                        else if (fr == 2) { pocketCand = pushed; hasPocketCand = true; }
                    }
                }

                // 3. General Delaunay pocket fallback when a candidate passed per-triangle bounds and failed an inner fan edge's Delaunay test
                if (bestS2 < 0 && hasPocketCand && rn >= 4) {
                    if (EvalSiftPocket(sp, rn, pocketCand, regionMaxArea, out double ms, out bool usedEdgeSplit)) {
                        bestS2 = ms; best = pocketCand; winKind = usedEdgeSplit ? (byte)3 : (byte)2;
                    }
                }
                return bestS2 >= 0;
            }
        }
    }
}
