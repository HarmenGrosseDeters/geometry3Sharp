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
    // refinement on the snap grid
    public sealed partial class QualityMesh2
    {
        internal sealed partial class Refiner
        {
            bool PairWithinGridFloor(long cx, long cy, int u, int w)
            {
                double fl = FloorPixelsForBenchmarks ?? 2;
                double f2 = fl * fl;
                var (ux, uy) = PixelOf(u);
                var (wx, wy) = PixelOf(w);
                double d1x = cx - ux, d1y = cy - uy;
                if (d1x * d1x + d1y * d1y <= f2) return true;
                double d2x = cx - wx, d2y = cy - wy;
                if (d2x * d2x + d2y * d2y <= f2) return true;
                double d3x = ux - wx, d3y = uy - wy;
                return d3x * d3x + d3y * d3y <= f2;
            }

            /// <summary>
            /// benchmarks and tests only (Meshing2Benchmark gridcounts, and QualityMesh2OptimizationTests to read the stale empty (-1)
            /// vertex-source cache state below the 2-pixel grid angle floor): the floor in pixels instead of two, 0 for none, to measure
            /// what the floor saves (MESHING2D_SNAP.md section 3g, item 6). Per thread, like the tag check switch
            /// </summary>
            [ThreadStatic] internal static double? FloorPixelsForBenchmarks;

            /// <summary> the shortest edge of t is at most two pixels (the angle floor on the grid, MESHING2D_SNAP.md section 3g) </summary>
            bool BelowFloor(int t)
            {
                // every vertex is a pixel centre: the edge lengths in pixels are exact from the pixel indices (doubles of k w round, so a
                // lattice edge of two pixels may differ from 2 w by a hair; review of #277)
                double f = FloorPixelsForBenchmarks ?? 2;
                for (int j = 0; j < 3; ++j) {
                    var (ax, ay) = PixelOf(k.V[3 * t + j]); var (bx, by) = PixelOf(k.V[3 * t + (j + 1) % 3]);
                    double dx = ax - bx, dy = ay - by;
                    if (dx * dx + dy * dy <= f * f) return true;
                }
                return false;
            }

            /// <summary> the pixel indices of vertex v, cached per refiner: refinement never moves a vertex after inserting it and
            /// never reuses an id, and SmoothSteiner updates pixels[v] whenever it relocates a free Steiner vertex, so the cache stays
            /// valid; the exact index is costly (most of the mesher's time on the Herne tiles).
            /// long.MinValue marks an entry not computed yet (an index of -2^63 would only be recomputed each time) </summary>
            (long x, long y) PixelOf(int v)
            {
                while (pixels.Count <= v) pixels.Add((long.MinValue, long.MinValue));
                if (pixels[v].x == long.MinValue) {
                    var p = k.Point(v);
                    long x = grid.Pixel(p.x), y = grid.Pixel(p.y);
                    pixels[v] = (x, y);
                }
                return pixels[v];
            }
            readonly List<(long x, long y)> pixels = new List<(long x, long y)>();

            /// <summary> a constrained edge crosses the open pixel of grid point c (c lies in triangle at): a vertex there would sit within half a
            /// pixel of a constraint (D14) </summary>
            bool ConstraintInPixel(int at, Vector2d c)
            {
                long kx = grid.Pixel(c.x), ky = grid.Pixel(c.y);
                double h = grid.W / 2;
                double x0 = c.x - h, y0 = c.y - h, x1 = c.x + h, y1 = c.y + h;
                double pad = 1.5 * grid.W;
                double qMinX = c.x - pad, qMaxX = c.x + pad, qMinY = c.y - pad, qMaxY = c.y + pad;
                if (nearMark.Length < k.TriangleSlots) Array.Resize(ref nearMark, Math.Max(k.TriangleSlots, 2 * nearMark.Length));
                int gen = NextGeneration(ref nearGen, nearMark);
                var stack = nearStack; stack.Clear();
                nearMark[at] = gen;
                stack.Push(at);
                while (stack.Count > 0) {
                    int t = stack.Pop();
                    if (k.IsGhost(t)) {
                        if (t == at) {
                            for (int j = 0; j < 3; ++j) {
                                int t2 = k.H[3 * t + j] / 3;
                                if (nearMark[t2] != gen) { nearMark[t2] = gen; stack.Push(t2); }
                            }
                        }
                        continue;
                    }
                    int tb = 3 * t;
                    int v0 = k.V[tb], v1 = k.V[tb + 1], v2 = k.V[tb + 2];
                    var p0 = k.Pts[v0]; var p1 = k.Pts[v1]; var p2 = k.Pts[v2];
                    double px0 = p0.x, py0 = p0.y, px1 = p1.x, py1 = p1.y, px2 = p2.x, py2 = p2.y;
                    double lx = Math.Min(px0, Math.Min(px1, px2)), hx = Math.Max(px0, Math.Max(px1, px2));
                    if (hx < x0 || lx > x1) continue;
                    double ly = Math.Min(py0, Math.Min(py1, py2)), hy = Math.Max(py0, Math.Max(py1, py2));
                    if (hy < y0 || ly > y1) continue;
                    for (int j = 0; j < 3; ++j) {
                        int e = tb + j;
                        if (k.Seg[e] >= 0) {
                            var a = k.Point(k.V[e]); var bPt = k.Point(k.V[Next(e)]);
                            if (Math.Max(a.x, bPt.x) >= qMinX && Math.Min(a.x, bPt.x) <= qMaxX
                                && Math.Max(a.y, bPt.y) >= qMinY && Math.Min(a.y, bPt.y) <= qMaxY
                                && grid.CrossesInterior(a, bPt, kx, ky)) return true;
                        }
                    }
                    for (int j = 0; j < 3; ++j) {
                        int t2 = k.H[tb + j] / 3;
                        if (nearMark[t2] != gen) { nearMark[t2] = gen; stack.Push(t2); }
                    }
                }
                return false;
            }

            /// <summary>
            /// The real triangles whose bounding box meets the box, found from triangle t0 across all edges. t0 may be a ghost (the outer
            /// side of a hull edge): the search then starts from its real neighbour (a ghost start found nothing, so a grid split of a
            /// hull edge was not checked against the constraints near it, and its pieces crossed another chain at an unrounded vertex;
            /// found with the Herne tiles at snap 0.01). Reuses <see cref="nearResult"/>; callers must finish reading it before the next call.
            /// </summary>
            List<int> TrianglesNear(int t0, double x0, double y0, double x1, double y1)
            {
                var result = nearResult; result.Clear();
                if (nearMark.Length < k.TriangleSlots) Array.Resize(ref nearMark, Math.Max(k.TriangleSlots, 2 * nearMark.Length));
                int gen = NextGeneration(ref nearGen, nearMark);
                var stack = nearStack; stack.Clear();
                nearMark[t0] = gen;
                stack.Push(t0);
                while (stack.Count > 0) {
                    int t = stack.Pop();
                    if (k.IsGhost(t)) {
                        if (t == t0) {
                            for (int j = 0; j < 3; ++j) {
                                int t2 = k.H[3 * t + j] / 3;
                                if (nearMark[t2] != gen) { nearMark[t2] = gen; stack.Push(t2); }
                            }
                        }
                        continue;
                    }
                    int tb = 3 * t;
                    int v0 = k.V[tb], v1 = k.V[tb + 1], v2 = k.V[tb + 2];
                    var p0 = k.Pts[v0]; var p1 = k.Pts[v1]; var p2 = k.Pts[v2];
                    double px0 = p0.x, py0 = p0.y, px1 = p1.x, py1 = p1.y, px2 = p2.x, py2 = p2.y;
                    double lx = Math.Min(px0, Math.Min(px1, px2)), hx = Math.Max(px0, Math.Max(px1, px2));
                    if (hx < x0 || lx > x1) continue;
                    double ly = Math.Min(py0, Math.Min(py1, py2)), hy = Math.Max(py0, Math.Max(py1, py2));
                    if (hy < y0 || ly > y1) continue;
                    result.Add(t);
                    for (int j = 0; j < 3; ++j) {
                        int t2 = k.H[tb + j] / 3;
                        if (nearMark[t2] != gen) { nearMark[t2] = gen; stack.Push(t2); }
                    }
                }
                return result;
            }
            int[] nearMark = new int[0];
            int nearGen;
            readonly Stack<int> nearStack = new Stack<int>();
            readonly List<int> nearResult = new List<int>();
            int[] validVertMark = new int[0];
            int validVertGen;
            readonly List<(Vector2d a, Vector2d b)> gridOriginsBuf = new List<(Vector2d a, Vector2d b)>();
            readonly List<(double d, Vector2d c, long px, long py)> gridCandidatesBuf = new List<(double d, Vector2d c, long px, long py)>();
            readonly List<(double d, Vector2d c, long px, long py)> gridWiderBuf = new List<(double d, Vector2d c, long px, long py)>();
            readonly HashSet<(long, long)> gridSeenPixelsBuf = new HashSet<(long, long)>();
            IReadOnlyList<(Vector2d a, Vector2d b)>[] cachedOriginLists = new IReadOnlyList<(Vector2d a, Vector2d b)>[0];
            static readonly Comparison<(double d, Vector2d c, long px, long py)> CandidateDistOrder = (a, c) =>
                a.d != c.d ? a.d.CompareTo(c.d) : a.c.x != c.c.x ? a.c.x.CompareTo(c.c.x) : a.c.y.CompareTo(c.c.y);

            IReadOnlyList<(Vector2d a, Vector2d b)> OriginListOf(int si)
            {
                if (si >= cachedOriginLists.Length) Array.Resize(ref cachedOriginLists, Math.Max(si + 1, Math.Max(16, 2 * cachedOriginLists.Length)));
                var all = cachedOriginLists[si];
                if (all == null) {
                    var ss = b.sources[si];
                    all = snap.Origins(new Vector2d(ss.AX, ss.AY), new Vector2d(ss.BX, ss.BY));
                    if (all.Count == 0) all = new[] { (new Vector2d(ss.AX, ss.AY), new Vector2d(ss.BX, ss.BY)) };
                    cachedOriginLists[si] = all;
                }
                return all;
            }

            /// <summary>
            /// The split point of constrained edge u-w on the grid (MESHING2D_SNAP.md section 3g): the point at the given fraction between
            /// u and w is taken on the input segment the edge comes from (O12), and its pixel's centre is used if it is valid; else the
            /// neighbouring pixels of the input segment's envelope between u and w, nearest first. Valid: no constraint crosses its pixel,
            /// and the new edges u-q, q-w cross no vertex's pixel and no other constraint. A vertex already at q is fine: the chain is
            /// then routed through it, as snap rounding routes a segment through every hot pixel of its envelope (a Steiner point there
            /// would otherwise block the split and leave the subsegment encroached; found by the fuzz test).
            /// </summary>
            bool GridSplitPoint(int e, Vector2d pu, Vector2d pw, List<int> src, double fraction, out Vector2d q)
            {
                q = default(Vector2d);
                // the input segments of all sources of the piece (snapped chains of several input segments can share it): the split point
                // must lie in every one's envelope, so that no chain leaves its own (found by the fuzz test)
                var origins = gridOriginsBuf; origins.Clear();
                for (int sIdx = 0; sIdx < src.Count; ++sIdx) {
                    var all = OriginListOf(src[sIdx]);
                    for (int oi = 0; oi < all.Count; ++oi) {
                        var o = all[oi];
                        if (!origins.Contains(o)) origins.Add(o);
                    }
                }
                int originCount = origins.Count;
                Vector2d A = origins[0].a, B = origins[0].b;
                bool InAllEnvelopes(long px, long py, bool own)
                {
                    for (int i = own ? 0 : 1; i < originCount; ++i)
                        if (!grid.CrossesInterior(origins[i].a, origins[i].b, px, py) && !OnPixelCentre(origins[i], px, py)) return false;
                    return true;
                }
                var dir = B - A;
                int es = ScaleOf(dir.x, dir.y, 0, 0);
                var dirs = ScaleB(dir, -es); double l2 = dirs.LengthSquared;
                if (!(l2 > 0)) return false;
                double Along(Vector2d p) => ScaleB(p - A, -es).Dot(dirs) / l2;
                double tu = Along(pu), tw = Along(pw), lo = Math.Min(tu, tw), hi = Math.Max(tu, tw);
                var target = A + dir * (tu + (tw - tu) * fraction);
                long kx = grid.Pixel(target.x), ky = grid.Pixel(target.y);
                var candidates = gridCandidatesBuf; candidates.Clear();
                for (long dx = -1; dx <= 1; ++dx)
                    for (long dy = -1; dy <= 1; ++dy) {
                        long cx = kx + dx, cy = ky + dy;
                        var c = new Vector2d(grid.Centre(cx), grid.Centre(cy));
                        double tc = Along(c);
                        if (!(tc > lo && tc < hi)) continue;
                        if ((dx != 0 || dy != 0) && !grid.CrossesInterior(A, B, cx, cy)) continue;
                        if (originCount > 1 && !InAllEnvelopes(cx, cy, false)) continue;
                        candidates.Add((ScaleB(c - target, -es).LengthSquared, c, cx, cy));
                    }
                if (candidates.Count > 1) candidates.Sort(CandidateDistOrder);
                for (int ci = 0; ci < candidates.Count; ++ci) {
                    var cand = candidates[ci];
                    if (cand.c != pu && cand.c != pw && ValidGridSplit(e, pu, pw, cand.c, cand.px, cand.py)) { q = cand.c; return true; }
                }
                // none next to the target (vertices crowd it): the other pixels of the envelope between u and w, nearest to the target
                // first, sampled every half pixel along the input segment (at most 256 samples; found by the fuzz test on a long subsegment)
                var seenPixels = gridSeenPixelsBuf; seenPixels.Clear();
                for (long dx = -1; dx <= 1; ++dx) for (long dy = -1; dy <= 1; ++dy) seenPixels.Add((kx + dx, ky + dy));
                var wider = gridWiderBuf; wider.Clear();
                double span = Math.Abs(tw - tu) * Math.Sqrt(dir.LengthSquared);
                int samples = MathUtil.ToIntSaturating(Math.Min(256, Math.Max(2, Math.Ceiling(2 * span / grid.W))));
                for (int i = 1; i < samples; ++i) {
                    var sp = A + dir * (tu + (tw - tu) * i / samples);
                    long sx = grid.Pixel(sp.x), sy = grid.Pixel(sp.y);
                    for (long dx = -1; dx <= 1; ++dx)
                        for (long dy = -1; dy <= 1; ++dy) {
                            long cx = sx + dx, cy = sy + dy;
                            if (!seenPixels.Add((cx, cy))) continue;
                            var c = new Vector2d(grid.Centre(cx), grid.Centre(cy));
                            double tc = Along(c);
                            if (!(tc > lo && tc < hi) || !grid.CrossesInterior(A, B, cx, cy) || (originCount > 1 && !InAllEnvelopes(cx, cy, false))) continue;
                            wider.Add((ScaleB(c - target, -es).LengthSquared, c, cx, cy));
                        }
                }
                if (wider.Count > 1) wider.Sort(CandidateDistOrder);
                for (int wi = 0; wi < wider.Count; ++wi) {
                    var cand = wider[wi];
                    if (cand.c != pu && cand.c != pw && ValidGridSplit(e, pu, pw, cand.c, cand.px, cand.py)) { q = cand.c; return true; }
                }
                return false;
            }

            /// <summary> the input segment passes through the centre of pixel (px, py) (a degenerate envelope contact, eg along a grid line) </summary>
            bool OnPixelCentre((Vector2d a, Vector2d b) o, long px, long py)
            {
                var c = new Vector2d(grid.Centre(px), grid.Centre(py));
                return ExactPredicates.Orient2d(o.a, o.b, c) == 0 && c.x >= Math.Min(o.a.x, o.b.x) && c.x <= Math.Max(o.a.x, o.b.x) && c.y >= Math.Min(o.a.y, o.b.y) && c.y <= Math.Max(o.a.y, o.b.y);
            }

            bool ValidGridSplit(int e, Vector2d pu, Vector2d pw, Vector2d q, long qx, long qy)
            {
                double h = grid.W;
                double uqMinX = Math.Min(pu.x, q.x), uqMaxX = Math.Max(pu.x, q.x), uqMinY = Math.Min(pu.y, q.y), uqMaxY = Math.Max(pu.y, q.y);
                double qwMinX = Math.Min(q.x, pw.x), qwMaxX = Math.Max(q.x, pw.x), qwMinY = Math.Min(q.y, pw.y), qwMaxY = Math.Max(q.y, pw.y);
                double x0 = Math.Min(uqMinX, qwMinX) - h, y0 = Math.Min(uqMinY, qwMinY) - h;
                double x1 = Math.Max(uqMaxX, qwMaxX) + h, y1 = Math.Max(uqMaxY, qwMaxY) + h;
                double uqPadMinX = uqMinX - h, uqPadMaxX = uqMaxX + h, uqPadMinY = uqMinY - h, uqPadMaxY = uqMaxY + h;
                double qwPadMinX = qwMinX - h, qwPadMaxX = qwMaxX + h, qwPadMinY = qwMinY - h, qwPadMaxY = qwMaxY + h;
                double qPadMinX = q.x - h, qPadMaxX = q.x + h, qPadMinY = q.y - h, qPadMaxY = q.y + h;
                var near = TrianglesNear(e / 3, x0, y0, x1, y1);
                if (validVertMark.Length < k.VertexCount) Array.Resize(ref validVertMark, Math.Max(k.VertexCount, Math.Max(16, 2 * validVertMark.Length)));
                int vGen = NextGeneration(ref validVertGen, validVertMark);
                int heTwin = k.H[e], segE = k.Seg[e];
                for (int ni = 0; ni < near.Count; ++ni) {
                    int tb = 3 * near[ni];
                    for (int j = 0; j < 3; ++j) {
                        int f = tb + j, v = k.V[f];
                        var pv = k.Point(v);
                        if (validVertMark[v] != vGen) {
                            validVertMark[v] = vGen;
                            if (pv != pu && pv != pw && pv != q) {
                                bool nearUq = pv.x >= uqPadMinX && pv.x <= uqPadMaxX && pv.y >= uqPadMinY && pv.y <= uqPadMaxY;
                                bool nearQw = pv.x >= qwPadMinX && pv.x <= qwPadMaxX && pv.y >= qwPadMinY && pv.y <= qwPadMaxY;
                                if (nearUq || nearQw) {
                                    var (vx, vy) = PixelOf(v);
                                    if ((nearUq && grid.CrossesInterior(pu, q, vx, vy)) || (nearQw && grid.CrossesInterior(q, pw, vx, vy))) return false;
                                }
                            }
                        }
                        int segF = k.Seg[f];
                        if (segF < 0 || f == e || f == heTwin) continue;
                        int vNext = k.V[Next(f)];
                        var a = pv; var c = k.Point(vNext);
                        double acMinX = Math.Min(a.x, c.x), acMaxX = Math.Max(a.x, c.x), acMinY = Math.Min(a.y, c.y), acMaxY = Math.Max(a.y, c.y);
                        // (a constraint ending at a vertex already at q leaves its pixel there: not a crossing)
                        if (a != q && c != q && acMaxX >= qPadMinX && acMinX <= qPadMaxX && acMaxY >= qPadMinY && acMinY <= qPadMaxY
                            && grid.CrossesInterior(a, c, qx, qy)) return false;
                        if (acMaxX >= uqMinX && acMinX <= uqMaxX && acMaxY >= uqMinY && acMinY <= uqMaxY && ProperCross(pu, q, a, c)) return false;
                        if (acMaxX >= qwMinX && acMinX <= qwMaxX && acMaxY >= qwMinY && acMinY <= qwMaxY && ProperCross(q, pw, a, c)) return false;
                        // a vertex of refinement already at q reroutes the piece through it: neither new piece may run along a
                        // constraint of another chain, or the two chains coincide there and the part between them collapses, which the
                        // rounding of the input keeps (owner decision 2026-11-03 on Q17; found with the zigzag of Q17 and a fuzz of star
                        // polygons: a spike's tip). Through a vertex of the snapped input (a hot pixel of an input point, a crossing or
                        // the restore step) the chains coincide in the rounding of the input itself: snap rounding routes both through it
                        if (keepChainsApart && ((a == q && v >= firstSteiner && (c == pu || c == pw)) || (c == q && vNext >= firstSteiner && (a == pu || a == pw)))) return false;
                        // nor may the piece pass through a vertex of refinement that another chain already runs through: the two chains
                        // would meet in that vertex (a pinch), where the rounding of the input keeps them apart (owner decision
                        // 2026-11-03 on Q17, strict). Every pinch measured came this way: one chain's split made the vertex, another
                        // chain's split later chose it (star polygon fuzz, Herne)
                        if (keepPinchFree && ((a == q && v >= firstSteiner) || (c == q && vNext >= firstSteiner)) && !SharesSource(segF, segE)) return false;
                    }
                }
                return true;
            }

            /// <summary> the constraints c and d share an input source (one chain, or chains that share the edge) </summary>
            bool SharesSource(int c, int d)
            {
                var sc = k.Sources[c];
                var sd = k.Sources[d];
                for (int i = 0; i < sc.Count; ++i) if (sd.Contains(sc[i])) return true;
                return false;
            }

            static bool ProperCross(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
            {
                if (a == c || a == d || b == c || b == d) return false;
                int o1 = ExactPredicates.Orient2d(a, b, c), o2 = ExactPredicates.Orient2d(a, b, d);
                int o3 = ExactPredicates.Orient2d(c, d, a), o4 = ExactPredicates.Orient2d(c, d, b);
                return o1 * o2 < 0 && o3 * o4 < 0;
            }
        }
    }
}
