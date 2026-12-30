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
    // smoothing and relocation of Steiner points
    public sealed partial class QualityMesh2
    {
        internal sealed partial class Refiner
        {
            /// <summary>
            /// Post-refinement Steiner-point smoothing (spec O15, F-64/c): moves free interior Steiner vertices
            /// in deterministic index order using offset coordinates (exact precision at 2^20 and UTM offsets)
            /// and accepts a move only when it strictly improves the star's minimum angle while preserving exact
            /// orientation, Delaunay/conforming invariants, area/size bounds, and snap-grid rules.
            /// </summary>
            void SmoothSteiner()
            {
                const double halfSqrt3 = 0.8660254037844386;
                var star = new List<int>(16);
                var targetDx = new double[3];
                var targetDy = new double[3];
                double[] alphas = { 1.0, 0.5, 0.25 };
                int checkedCount = 0;

                for (int pass = 0; pass < options.SmoothingPasses; ++pass) {
                    b.cancel.ThrowIfCancellationRequested();
                    int moved = 0;
                    for (int v = firstSteiner; v < k.VertexCount; ++v) {
                        if ((++checkedCount & 255) == 0) b.cancel.ThrowIfCancellationRequested();
                        if (v == k.Infinite) continue;

                        star.Clear();
                        bool free = true;
                        foreach (int e in k.Star(v)) {
                            int t = e / 3;
                            if (k.IsGhost(t) || !InDomain(t) || k.Seg[e] >= 0 || k.Seg[Prev(e)] >= 0) {
                                free = false;
                                break;
                            }
                            star.Add(e);
                        }
                        if (!free || star.Count < 3) continue;

                        var oldPos = k.Point(v);
                        int deg = star.Count;
                        double oldMinSin2 = double.MaxValue;
                        int worstIdx = 0;
                        int oldBelow = 0;
                        double sumDx = 0, sumDy = 0;
                        double sumCcDx = 0, sumCcDy = 0;
                        int ccCount = 0;

                        for (int i = 0; i < deg; ++i) {
                            int e = star[i];
                            int t = e / 3;
                            var pu = k.Point(k.V[Next(e)]);
                            var pw = k.Point(k.V[Prev(e)]);
                            double s2 = TriMinSin2ForTriangle(t, v, oldPos);
                            if (s2 < oldMinSin2) { oldMinSin2 = s2; worstIdx = i; }
                            if (options.MinAngle > 0 && s2 < sin2Min) ++oldBelow;

                            double dux = pu.x - oldPos.x, duy = pu.y - oldPos.y;
                            double dwx = pw.x - oldPos.x, dwy = pw.y - oldPos.y;
                            sumDx += dux;
                            sumDy += duy;

                            // Scaled local circumcentre offset (overflow/underflow-free, 2^k scale invariant).
                            if (TryLocalCircumcentreOffset(dux, duy, dwx, dwy, out double ccDx, out double ccDy)) {
                                sumCcDx += ccDx;
                                sumCcDy += ccDy;
                                ++ccCount;
                            }
                        }

                        // Store target offsets directly (no +oldPos/-oldPos round-trip) for full precision at 2^20 / UTM.
                        int targetCount = 0;
                        // Target 0: Laplacian link centroid offset
                        targetDx[targetCount] = sumDx / deg;
                        targetDy[targetCount] = sumDy / deg;
                        ++targetCount;
                        // Target 1: Average circumcentre offset of incident triangles
                        if (ccCount > 0) {
                            targetDx[targetCount] = sumCcDx / ccCount;
                            targetDy[targetCount] = sumCcDy / ccCount;
                            ++targetCount;
                        }
                        // Target 2: Equilateral apex offset across the worst triangle's link edge
                        {
                            int we = star[worstIdx];
                            var pu = k.Point(k.V[Next(we)]);
                            var pw = k.Point(k.V[Prev(we)]);
                            double dux = pu.x - oldPos.x, duy = pu.y - oldPos.y;
                            double dwx = pw.x - oldPos.x, dwy = pw.y - oldPos.y;
                            double ex = dwx - dux, ey = dwy - duy;
                            targetDx[targetCount] = 0.5 * (dux + dwx) - halfSqrt3 * ey;
                            targetDy[targetCount] = 0.5 * (duy + dwy) + halfSqrt3 * ex;
                            ++targetCount;
                        }

                        double bestMinSin2 = oldMinSin2 * (1.0 + 1e-12);
                        Vector2d bestPos = oldPos;
                        bool hasBest = false;

                        for (int ti = 0; ti < targetCount; ++ti) {
                            double tdx = targetDx[ti];
                            double tdy = targetDy[ti];
                            for (int ai = 0; ai < alphas.Length; ++ai) {
                                double a = alphas[ai];
                                var cand = new Vector2d(oldPos.x + a * tdx, oldPos.y + a * tdy);
                                if (!Usable(cand)) continue;
                                if (grid != null) {
                                    if (!RoundableOnGrid(grid, cand)) continue;
                                    cand = grid.Round(cand);
                                }
                                cand = new Vector2d(cand.x == 0 ? 0.0 : cand.x, cand.y == 0 ? 0.0 : cand.y);
                                if (cand == oldPos) continue;
                                if (CanMoveSteiner(v, oldPos, cand, star, oldBelow, bestMinSin2, out double candMinSin2)) {
                                    bestMinSin2 = candMinSin2;
                                    bestPos = cand;
                                    hasBest = true;
                                }
                            }
                        }

                        if (hasBest) {
                            k.Pts[v] = bestPos;
                            if (grid != null) {
                                while (pixels.Count <= v) pixels.Add((long.MinValue, long.MinValue));
                                pixels[v] = (grid.Pixel(bestPos.x), grid.Pixel(bestPos.y));
                            }
                            if (b.heights != null) b.SetHeightOnReference(v);
                            ++moved;
                        }
                    }
                    if (moved == 0) break;
                }
            }

            /// <summary> at most this many passes of <see cref="RelocateForMaxAngle"/> (a work bound: each pass visits every free Steiner vertex
            /// once; the passes stop earlier when one moves nothing) </summary>
            internal const int MaxAngleRelocationPasses = 16;
            /// <summary> tests only (per thread): the passes of <see cref="RelocateForMaxAngle"/> to run, instead of the constant </summary>
            [ThreadStatic] internal static int? RelocationPassesForTests;
            /// <summary> tests only (per thread): vertices moved by <see cref="RelocateForMaxAngle"/>, summed over the runs </summary>
            [ThreadStatic] internal static int RelocatedForTests;
            /// <summary> tests only (per thread): candidate positions evaluated by <see cref="RelocateForMaxAngle"/>, summed over the runs </summary>
            [ThreadStatic] internal static long RelocationEvaluationsForTests;
            /// <summary>
            /// The relocation leaves stars of more triangles than this alone: a candidate's evaluation costs O(degree) and a star has
            /// O(degree) candidates, so the cap keeps a pass linear in the mesh (review of PR 2: a fan of 1897 triangles at a Steiner-limited
            /// run took 72 s). Refinement with an angle bound makes stars of about 6 triangles; 32 leaves room for the graded ones
            /// </summary>
            internal const int MaxRelocationDegree = 32;
            /// <summary> tests only (per thread): the degree cap to use instead of <see cref="MaxRelocationDegree"/> </summary>
            [ThreadStatic] internal static int? MaxRelocationDegreeForTests;
            readonly List<int> relocStar = new List<int>(16);
            readonly List<int> relocAbove = new List<int>(16);
            readonly List<Vector2d> relocCandidates = new List<Vector2d>(24);

            /// <summary>
            /// Between the two phases of the maximum angle (<see cref="maxPhase"/>): every free Steiner vertex (<see cref="FreeSteiner"/>:
            /// made by refinement, no constraint and no hull edge at it; input vertices and vertices on constraints never move) whose star
            /// has a triangle above the maximum angle moves, in vertex-index order, to the candidate that lowers the largest angle of its star most: the
            /// centroid of its link, the area-weighted mean of its triangles' circumcentres (the ODT point, L. Chen, J. Xu 2004; over the triangles whose circumcentre
            /// lies within 4 times the triangle's own scale (a power of two), so the flattest ones may be left out) and, for each
            /// star triangle, the apex of the equilateral triangle over its link edge, each at the steps 1, 1/2, 1/4 towards it (ties to
            /// the earlier). A move is made only if it lowers that largest angle (judged by rounded cosines: a guide, not a proof) and <see cref="CanMoveSteiner"/> accepts it (orientation,
            /// the minimum angle kept or not lowered, no triangle newly above the maximum angle, area, encroachment, Delaunay: the exact
            /// checks of every move). The moves need not settle by themselves (a neighbour's move can raise a star's angle again):
            /// the passes stop when one moves nothing, or after <see cref="MaxAngleRelocationPasses"/> (cut there, more obtuse triangles are
            /// left to the second phase: the result stays correct). The offsets are taken in a frame scaled by a power of two per star: an
            /// input scaled by 2^k moves by 2^k times the same offsets. Not on the snap grid (the moves would need rounding), not after the
            /// Steiner limit stopped the first phase, not in stars of more than <see cref="MaxRelocationDegree"/> triangles: a candidate's
            /// test costs O(degree) and a star has O(degree) candidates, so a pass costs at most a constant per vertex.
            /// The idea of moving vertices to lower the largest angle: H. Erten, A. Ungor, ISVD 2009 (paper only).
            /// </summary>
            void RelocateForMaxAngle()
            {
                // (not on the snap grid: the moves would need rounding; not after the Steiner limit stopped the first phase: its stars
                // can have thousands of triangles, and the second phase stops at once anyway)
                if (grid != null || b.SteinerLimitReached) return;
                int passes = RelocationPassesForTests ?? MaxAngleRelocationPasses;
                for (int pass = 0; pass < passes; ++pass) {
                    b.cancel.ThrowIfCancellationRequested();
                    if (RelocationPass() == 0) break;
                }
            }

            /// <summary> the smallest cosine of the corners of v's star with v at p (the cosine of its largest angle), in the frame
            /// scaled by 2^-ex around p </summary>
            double StarLargestAngleCos(Vector2d p, List<int> star, int ex)
            {
                double minCos = 1;
                for (int i = 0; i < star.Count; ++i) {
                    int e = star[i];
                    var u = ScaleB(k.Point(k.V[Next(e)]) - p, -ex); var w = ScaleB(k.Point(k.V[Prev(e)]) - p, -ex);
                    var o = Vector2d.Zero;
                    minCos = Math.Min(minCos, CornerCos(o, u, w));
                    minCos = Math.Min(minCos, CornerCos(u, w, o));
                    minCos = Math.Min(minCos, CornerCos(w, o, u));
                }
                return minCos;
            }

            static double CornerCos(Vector2d a, Vector2d b, Vector2d c)
            {
                var d1 = b - a; var d2 = c - a;
                double l = Math.Sqrt(d1.LengthSquared * d2.LengthSquared);
                return l > 0 ? d1.Dot(d2) / l : -1;
            }

            int RelocationPass()
            {
                var star = relocStar; var cands = relocCandidates;
                int moved = 0, checkedCount = 0, degreeCap = MaxRelocationDegreeForTests ?? MaxRelocationDegree;
                for (int v = firstSteiner; v < k.VertexCount; ++v) {
                    if ((++checkedCount & 255) == 0) b.cancel.ThrowIfCancellationRequested();
                    if (v == k.Infinite || !FreeSteiner(v)) continue;
                    star.Clear();
                    foreach (int e in k.Star(v)) { star.Add(e); if (star.Count > degreeCap) break; }
                    if (star.Count < 3 || star.Count > degreeCap) continue;
                    var p0 = k.Point(v);
                    int ex = int.MinValue;
                    for (int i = 0; i < star.Count; ++i) {
                        var u = k.Point(k.V[Next(star[i])]) - p0;
                        ex = Math.Max(ex, ScaleOf(u.x, u.y, 0, 0));
                    }
                    // only stars with a triangle above the maximum angle (a bound no triangle reaches changes nothing)
                    var aboveTri = relocAbove; aboveTri.Clear();
                    for (int i = 0; i < star.Count; ++i) {
                        int e = star[i];
                        if (maxRefine.AnyCornerAbove(p0, k.Point(k.V[Next(e)]), k.Point(k.V[Prev(e)]))) aboveTri.Add(i);
                    }
                    if (aboveTri.Count == 0) continue;
                    double old = StarLargestAngleCos(p0, star, ex);
                    double oldMinSin2 = double.MaxValue; int oldBelow = 0;
                    for (int i = 0; i < star.Count; ++i) {
                        double s2 = TriMinSin2ForTriangle(star[i] / 3, v, p0);
                        oldMinSin2 = Math.Min(oldMinSin2, s2);
                        if (options.MinAngle > 0 && s2 < sin2Min) ++oldBelow;
                    }
                    // the candidates as offsets from p0 in the frame scaled by 2^-ex
                    cands.Clear();
                    Vector2d cen = Vector2d.Zero, sc = Vector2d.Zero; double sa = 0;
                    for (int i = 0; i < star.Count; ++i) {
                        var u = ScaleB(k.Point(k.V[Next(star[i])]) - p0, -ex); var w = ScaleB(k.Point(k.V[Prev(star[i])]) - p0, -ex);
                        cen += u;
                        if (TryLocalCircumcentreOffset(u.x, u.y, w.x, w.y, out double cx, out double cy)) {
                            double a = Math.Abs(u.x * w.y - u.y * w.x);
                            sa += a; sc += new Vector2d(cx, cy) * a;
                        }
                    }
                    cands.Add(cen / star.Count);
                    if (sa > 0) cands.Add(sc / sa);
                    // (the apexes over every link edge: taking only those of the triangles above the bound cost 25 to 38 % more
                    // triangles on the pinned graded inputs; the degree cap bounds the work instead)
                    for (int i = 0; i < star.Count; ++i) {
                        var u = ScaleB(k.Point(k.V[Next(star[i])]) - p0, -ex); var w = ScaleB(k.Point(k.V[Prev(star[i])]) - p0, -ex);
                        var m = (u + w) * 0.5; var d = w - u; var n = new Vector2d(-d.y, d.x);
                        // (towards p0's side of uw: the apex of the equilateral triangle on that side)
                        if (n.Dot(-m) < 0) n = -n;
                        double nl = n.Length;
                        if (nl > 0) cands.Add(m + n * (0.8660254037844386 * d.Length / nl));
                    }
                    double best = old; Vector2d bestPos = p0;
                    double required = options.MinAngle > 0 ? Math.Min(oldMinSin2, sin2Min) : oldMinSin2;
                    for (int ci = 0; ci < cands.Count; ++ci)
                        for (double step = 1; step >= 0.25; step *= 0.5) {
                            var off = cands[ci] * step;
                            var c = new Vector2d(p0.x + ExactPoint3.ScaleB(off.x, ex), p0.y + ExactPoint3.ScaleB(off.y, ex));
                            if (!Usable(c) || c == p0) continue;
                            ++RelocationEvaluationsForTests;
                            double nc = StarLargestAngleCos(c, star, ex);
                            if (!(nc > best)) continue;
                            if (!CanMoveSteiner(v, p0, c, star, oldBelow, required, out _)) continue;
                            best = nc; bestPos = c;
                        }
                    if (bestPos == p0) continue;
                    k.Pts[v] = bestPos;
                    if (b.heights != null) b.SetHeightOnReference(v);
                    // (the star's triangles changed shape, same vertex sets: a refusal of the first phase is no longer final)
                    for (int i = 0; i < star.Count; ++i) exempt.Remove(TriangleKey(star[i] / 3));
                    ++moved; ++RelocatedForTests;
                }
                return moved;
            }

            /// <summary>
            /// One optimal-Delaunay-triangulation smoothing pass (<see cref="QualityMesh2.CoarseningRounds"/>; L. Chen, J. Xu 2004): every
            /// free Steiner vertex, in vertex-index order, moves towards the area-weighted mean of its triangles' circumcentres, by the
            /// first of the steps 1, 1/2, 1/4 that <see cref="CanMoveSteiner"/> accepts with the star's smallest angle kept above the
            /// minimum-angle bound (or not lowered where it is already below it). The offsets are taken in a frame scaled by a power of
            /// two (the star's largest offset to unit size), so an input scaled by 2^k moves by 2^k times the same offset. Returns the
            /// number of vertices moved.
            /// </summary>
            int OdtSmooth()
            {
                if (SpecEnabled(k.VertexCount - firstSteiner, SpecPassKind.Odt)) return SpecPass(SpecPassKind.Odt, null);
                int moved = 0, checkedCount = 0;
                for (int v = firstSteiner; v < k.VertexCount; ++v) {
                    if ((++checkedCount & 255) == 0) b.cancel.ThrowIfCancellationRequested();
                    if (v == k.Infinite || !TakeDirty(v, DirtyOdt)) continue;
                    ++CoarseningTriesForTests;
                    if (OdtTry(v)) ++moved;
                }
                return moved;
            }

            /// <summary> the smoothing of v, serial: evaluated and, when a step passes, made; true when v moved </summary>
            bool OdtTry(int v)
            {
                if (OdtEvaluate(v, serialWorker, out Vector2d cand) != SpecMove) return false;
                OdtApply(v, cand);
                return true;
            }

            /// <summary> moves v to <paramref name="cand"/> (a position <see cref="OdtEvaluate"/> accepted for the current mesh) </summary>
            void OdtApply(int v, Vector2d cand)
            {
                k.Pts[v] = cand;
                if (grid != null) {
                    while (pixels.Count <= v) pixels.Add((long.MinValue, long.MinValue));
                    pixels[v] = (grid.Pixel(cand.x), grid.Pixel(cand.y));
                }
                if (b.heights != null) b.SetHeightOnReference(v);
                if (specActive) SpecMarkStar(v);
                FlushChanges(v);
            }

            /// <summary>
            /// The smoothing step of v on the current mesh, without a write to the kernel or to this object (only the buffers of
            /// <paramref name="sw"/>): <see cref="SpecSkip"/> when v is not free, <see cref="SpecFailed"/> when no step is accepted,
            /// <see cref="SpecMove"/> with the position in <paramref name="result"/>
            /// </summary>
            [MethodImpl(JitHints.Optimize)]
            byte OdtEvaluate(int v, SpecWorker sw, out Vector2d result)
            {
                result = default;
                var star = sw.OdtStar; star.Clear();
                var off = sw.OdtOff;
                bool free = true;
                foreach (int e in k.Star(v)) {
                    int t = e / 3;
                    if (k.IsGhost(t) || !InDomain(t) || k.Seg[e] >= 0 || k.Seg[Prev(e)] >= 0) { free = false; break; }
                    star.Add(e);
                }
                if (!free || star.Count < 3) return SpecSkip;
                var oldPos = k.Point(v);
                int deg = star.Count, ex = int.MinValue, oldBelow = 0;
                double oldMinSin2 = double.MaxValue;
                off.Clear();
                for (int i = 0; i < deg; ++i) {
                    int e = star[i];
                    var pu = k.Point(k.V[Next(e)]); var pw = k.Point(k.V[Prev(e)]);
                    off.Add((pu.x - oldPos.x, pu.y - oldPos.y, pw.x - oldPos.x, pw.y - oldPos.y));
                    ex = Math.Max(ex, ScaleOf(pu.x - oldPos.x, pu.y - oldPos.y, pw.x - oldPos.x, pw.y - oldPos.y));
                    double s2 = TriMinSin2ForTriangle(e / 3, v, oldPos);
                    if (s2 < oldMinSin2) oldMinSin2 = s2;
                    if (options.MinAngle > 0 && s2 < sin2Min) ++oldBelow;
                }
                double sumA = 0, sumX = 0, sumY = 0;
                double invEx = Pow2OrZero(-ex);
                bool ok = true;
                for (int i = 0; i < deg && ok; ++i) {
                    var (ux, uy, wx, wy) = off[i];
                    if (invEx != 0.0) { ux *= invEx; uy *= invEx; wx *= invEx; wy *= invEx; }
                    else { ux = ExactPoint3.ScaleB(ux, -ex); uy = ExactPoint3.ScaleB(uy, -ex); wx = ExactPoint3.ScaleB(wx, -ex); wy = ExactPoint3.ScaleB(wy, -ex); }
                    if (!TryLocalCircumcentreOffset(ux, uy, wx, wy, out double cx, out double cy)) { ok = false; break; }
                    double a = Math.Abs(ux * wy - uy * wx);
                    sumA += a; sumX += a * cx; sumY += a * cy;
                }
                if (!ok || !(sumA > 0)) return SpecFailed;
                double tx = ScaleBFast(sumX / sumA, ex), ty = ScaleBFast(sumY / sumA, ex);
                // (the threshold of CanMoveSteiner is strict: a star above the bound stays above it, one below it gets no worse)
                double required = options.MinAngle > 0 ? Math.Min(oldMinSin2, sin2Min) : oldMinSin2;
                for (double step = 1; step >= 0.25; step *= 0.5) {
                    var cand = new Vector2d(oldPos.x + step * tx, oldPos.y + step * ty);
                    if (!Usable(cand)) continue;
                    if (grid != null) {
                        if (!RoundableOnGrid(grid, cand)) continue;
                        cand = grid.Round(cand);
                    }
                    cand = new Vector2d(cand.x == 0 ? 0.0 : cand.x, cand.y == 0 ? 0.0 : cand.y);
                    if (cand == oldPos) continue;
                    if (!CanMoveSteiner(v, oldPos, cand, star, oldBelow, required, out _)) continue;
                    result = cand;
                    return SpecMove;
                }
                return SpecFailed;
            }

            /// <summary>
            /// A triangle (a, b, c) that a removal (O14) or a (2,1) move of the coarsening would create keeps every per-triangle bound:
            /// positively oriented, its smallest angle not below <see cref="QualityMesh2.MinAngle"/> (sin2: its sin^2), no corner above
            /// <see cref="QualityMesh2.MaxAngle"/>, within the area bound
            /// </summary>
            bool NewTriangleWithinBounds(Vector2d a, Vector2d b, Vector2d c, double? maxArea, out double sin2)
            {
                sin2 = 0;
                if (ExactPredicates.Orient2d(a, b, c) <= 0) return false;
                sin2 = TriMinSin2Local(a, b, c, out int ex, out double localArea);
                if (options.MinAngle > 0 && sin2 < sin2Min) return false;
                if (hasMax && maxRefine.AnyCornerAbove(a, b, c)) return false;
                return maxArea == null || !ExceedsScaledAreaFromLocal(localArea, ex, maxArea.Value);
            }

            bool FreeSteiner(int v)
            {
                bool any = false;
                foreach (int e in k.Star(v)) {
                    int t = e / 3;
                    if (k.IsGhost(t) || !InDomain(t) || k.Seg[e] >= 0 || k.Seg[Prev(e)] >= 0) return false;
                    any = true;
                }
                return any;
            }


            double TriMinSin2ForTriangle(int t, int v, Vector2d pos)
            {
                int v0 = k.V[3 * t], v1 = k.V[3 * t + 1], v2 = k.V[3 * t + 2];
                return TriMinSin2(v0 == v ? pos : k.Point(v0), v1 == v ? pos : k.Point(v1), v2 == v ? pos : k.Point(v2));
            }

            [MethodImpl(JitHints.Optimize)]
            bool CanMoveSteiner(int v, Vector2d oldPos, Vector2d cand, List<int> star, int oldBelow, double minRequiredSin2, out double candMinSin2)
            {
                candMinSin2 = 0;
                int deg = star.Count;
                double minS2 = double.MaxValue;
                int newBelow = 0;

                // 1. Exact positive orientation, angle improvement, and area/size preservation on every triangle in star
                double? regionMaxArea = options.MaxArea;
                int tag = k.Tag[star[0] / 3];
                if (tag > 0) {
                    var ra = b.input.Regions[tag - 1].MaxArea;
                    if (ra != null) regionMaxArea = regionMaxArea == null ? ra : Math.Min(regionMaxArea.Value, ra.Value);
                }

                long candPx = 0, candPy = 0;
                if (grid != null) {
                    candPx = grid.Pixel(cand.x);
                    candPy = grid.Pixel(cand.y);
                }

                for (int i = 0; i < deg; ++i) {
                    int e = star[i];
                    int t = e / 3;
                    int u = k.V[Next(e)];
                    int w = k.V[Prev(e)];
                    var pu = k.Point(u);
                    var pw = k.Point(w);

                    if (ExactPredicates.Orient2d(cand, pu, pw) <= 0) return false;
                    // a move may not make a triangle exceed MaxAngle that did not
                    if (hasMax && maxRefine.AnyCornerAbove(cand, pu, pw) && !maxRefine.AnyCornerAbove(oldPos, pu, pw)) return false;
                    double s2 = TriMinSin2ForTriangle(t, v, cand);
                    if (s2 <= minRequiredSin2) return false;
                    if (s2 < minS2) minS2 = s2;
                    if (options.MinAngle > 0 && s2 < sin2Min) {
                        if (exempt.Contains(TriangleKey(t))) return false;
                        ++newBelow;
                        if (newBelow > oldBelow) return false;
                        // Preserve oracle small-angle / grid-floor exemptions if a triangle remains below MinAngle.
                        if (TriMinSin2ForTriangle(t, v, oldPos) >= sin2Min) return false;
                        if (grid != null && BelowFloor(t) && !PairWithinGridFloor(candPx, candPy, u, w)) return false;
                        if (ShortestEdgeCorner(cand, pu, pw) != ShortestEdgeCorner(oldPos, pu, pw)) return false;
                    }

                    double? triMaxArea = regionMaxArea;
                    if (triangleAreas != null) {
                        var ta = triangleAreas.At(cand, pu, pw);
                        if (ta != null) triMaxArea = triMaxArea == null ? ta : Math.Min(triMaxArea.Value, ta.Value);
                    }
                    if (triMaxArea != null && ExceedsScaledArea(cand, pu, pw, triMaxArea.Value)) {
                        double? oldMaxArea = regionMaxArea;
                        if (triangleAreas != null) {
                            var taOld = triangleAreas.At(oldPos, pu, pw);
                            if (taOld != null) oldMaxArea = oldMaxArea == null ? taOld : Math.Min(oldMaxArea.Value, taOld.Value);
                        }
                        if (oldMaxArea == null
                            || !ExceedsScaledArea(oldPos, pu, pw, oldMaxArea.Value)
                            || CompareScaledTriArea(cand, pu, pw, oldPos, pu, pw) > 0)
                            return false;
                    }

                    if (options.SizeFunction != null) {
                        var gc = new Vector2d(cand.x + ((pu.x - cand.x) + (pw.x - cand.x)) / 3.0, cand.y + ((pu.y - cand.y) + (pw.y - cand.y)) / 3.0);
                        double hNew = options.SizeFunction(gc.x, gc.y);
                        if (double.IsNaN(hNew) || hNew <= 0) return false;
                        if (ExceedsScaledSize(cand, pu, pw, hNew)) {
                            var oldGc = new Vector2d(oldPos.x + ((pu.x - oldPos.x) + (pw.x - oldPos.x)) / 3.0, oldPos.y + ((pu.y - oldPos.y) + (pw.y - oldPos.y)) / 3.0);
                            double hOld = options.SizeFunction(oldGc.x, oldGc.y);
                            if (double.IsNaN(hOld) || hOld <= 0
                                || !ExceedsScaledSize(oldPos, pu, pw, hOld)
                                || CompareScaledTriLongestEdge(cand, pu, pw, oldPos, pu, pw) > 0)
                                return false;
                        }
                    }
                }

                // 2. Grid pixel collision and constraint-crossing checks (snap rounding invariant + Q17).
                // Seed TrianglesNear from the star triangle containing cand (guaranteed in star since step 1 verified strict star kernel)
                // and pad by a full pixel width so non-dyadic grids never miss a grazing triangle.
                if (grid != null) {
                    int tCand = star[0] / 3;
                    for (int i = 0; i < deg; ++i) {
                        int e = star[i];
                        var pu = k.Point(k.V[Next(e)]);
                        var pw = k.Point(k.V[Prev(e)]);
                        if (ExactPredicates.Orient2d(oldPos, pu, cand) >= 0 && ExactPredicates.Orient2d(pw, oldPos, cand) >= 0) {
                            tCand = e / 3;
                            break;
                        }
                    }
                    double pad = grid.W;
                    foreach (int nt in TrianglesNear(tCand, cand.x - pad, cand.y - pad, cand.x + pad, cand.y + pad)) {
                        for (int j = 0; j < 3; ++j) {
                            int ne = 3 * nt + j;
                            int nv = k.V[ne];
                            if (nv != v && nv != k.Infinite) {
                                var (px, py) = PixelOf(nv);
                                if (px == candPx && py == candPy) return false;
                            }
                            if (k.Seg[ne] >= 0 && grid.CrossesInterior(k.Point(k.V[ne]), k.Point(k.V[Next(ne)]), candPx, candPy))
                                return false;
                        }
                    }
                }

                // 3. Exact local Delaunay on every spoke edge and link edge (Lawson's Delaunay Lemma => global Delaunay)
                for (int i = 0; i < deg; ++i) {
                    int e = star[i];
                    int u = k.V[Next(e)];
                    int w = k.V[Prev(e)];
                    var pu = k.Point(u);
                    var pw = k.Point(w);

                    // Spoke edge e (v -> u), twin f (u -> v), opposite vertex w2 = V[Prev(f)]
                    int f = k.H[e];
                    int w2 = k.V[Prev(f)];
                    if (w2 != k.Infinite) {
                        var pw2 = k.Point(w2);
                        if (ExactPredicates.InCircle(cand, pu, pw, pw2) > 0) return false;
                    }

                    // Link edge le (u -> w)
                    int le = Next(e);
                    int twin = k.H[le];
                    int nt = twin / 3;
                    if (k.Seg[le] < 0) {
                        if (!k.IsGhost(nt)) {
                            int opp = k.V[Prev(twin)];
                            var popp = k.Point(opp);
                            if (ExactPredicates.InCircle(cand, pu, pw, popp) > 0) return false;
                        }
                    } else {
                        // Constrained link edge: never introduce encroachment on unlocked edges, and preserve conforming Delaunay
                        // across all constrained edges (unconditionally on unlocked edges so off-segment excuses cannot be amplified).
                        bool locked = Locked(le);
                        if (!locked && !EncroachesOn(pu, pw, oldPos) && EncroachesOn(pu, pw, cand)) return false;
                        if (options.Conforming && !k.IsGhost(nt)) {
                            int opp = k.V[Prev(twin)];
                            var popp = k.Point(opp);
                            if (ExactPredicates.InCircle(cand, pu, pw, popp) > 0
                                && (!locked || ExactPredicates.InCircle(oldPos, pu, pw, popp) <= 0))
                                return false;
                        }
                    }
                }

                candMinSin2 = minS2;
                return true;
            }
        }
    }
}
