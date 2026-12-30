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
    // splitting triangles and subsegments, the walk and the free-vertex deletion
    public sealed partial class QualityMesh2
    {
        internal sealed partial class Refiner
        {
            // ------------------------------------------------------------ splitting

            /// <summary>
            /// Fallback split point for a bad triangle t whose default split point walked into or landed on a locked constrained edge (spec O8, O9):
            /// - Bad by area or size function: t's centroid in the scale-free Local frame (strictly inside t, reduces area by 1/3
            ///   without crossing constraints or splitting locked edges; F-25, F-31).
            /// - Bad by angle only: if blocked is one of t's own edges and t is strictly obtuse opposite it, no interior point
            ///   on t's side can improve the angle (inscribed angle theorem), so return false. Otherwise search valid petal candidates
            ///   and bisector pullback points strictly before blocked, requiring insertion radius at least 1.05 * |pq| (B > 1 packing
            ///   floor prevents creeping towards locked segments).
            /// </summary>
            bool TryLockedFallback(int t, int blocked, Vector2d cc, out Vector2d picked, out int at)
            {
                picked = default(Vector2d); at = -1;
                var a0 = Local(t, out var q0, out var r0, out int ex);
                if (BadBySize(t)) {
                    var gLocal = (q0 + r0) * (1.0 / 3.0);
                    var g = new Vector2d(a0.x + ExactPoint3.ScaleB(gLocal.x, ex), a0.y + ExactPoint3.ScaleB(gLocal.y, ex));
                    if (RoundableOnGrid(grid, g)) {
                        if (grid != null) g = grid.Round(g);
                        int gAt = Walk(t, g, out int blk);
                        if (blk < 0 && !OnConstrainedEdge(gAt, g)) {
                            picked = g; at = gAt;
                            return true;
                        }
                    }
                }
                if (!BadByAngle(t)) return false;
                if (blocked / 3 == t && DotSign(k.Point(k.V[blocked]), k.Point(k.V[Next(blocked)]), k.Point(k.V[Next(Next(blocked))])) < 0) return false;
                var corners = new[] { Vector2d.Zero, q0, r0 };
                int j = 0; double shortest = double.MaxValue;
                for (int i = 0; i < 3; ++i) { double l = (corners[(i + 2) % 3] - corners[(i + 1) % 3]).LengthSquared; if (l < shortest) { shortest = l; j = i; } }
                if (!(shortest > 0)) return false;
                Vector2d m = (corners[(j + 1) % 3] + corners[(j + 2) % 3]) * 0.5;
                Vector2d ccLocal = ScaleB(cc - a0, -ex);
                double dcc = (ccLocal - m).Length;
                if (!(dcc > 0) || double.IsInfinity(dcc)) return false;
                Vector2d dir = (ccLocal - m) / dcc;
                var candidates = candidateBuffer; candidates.Clear();
                var mWorld = new Vector2d(a0.x + ExactPoint3.ScaleB(m.x, ex), a0.y + ExactPoint3.ScaleB(m.y, ex));
                var buRaw = k.Point(k.V[blocked]) - mWorld;
                var edgeRaw = k.Point(k.V[Next(blocked)]) - k.Point(k.V[blocked]);
                int exBu = ScaleOf(buRaw.x, buRaw.y, 0, 0), exEdge = ScaleOf(edgeRaw.x, edgeRaw.y, 0, 0);
                Vector2d buUnit = ScaleB(buRaw, -exBu), edgeUnit = ScaleB(edgeRaw, -exEdge);
                double denom = dir.x * edgeUnit.y - dir.y * edgeUnit.x;
                if (Math.Abs(denom) > 0) {
                    double tHit = ExactPoint3.ScaleB((buUnit.x * edgeUnit.y - buUnit.y * edgeUnit.x) / denom, exBu - ex);
                    if (tHit > 0 && tHit <= dcc * (1 + 1e-12)) {
                        double tSpan = Math.Min(tHit, dcc);
                        foreach (double frac in new[] { 0.5, 0.75, 0.875 }) {
                            var l = m + dir * (tSpan * frac);
                            candidates.Add(new Vector2d(a0.x + ExactPoint3.ScaleB(l.x, ex), a0.y + ExactPoint3.ScaleB(l.y, ex)));
                        }
                    }
                }
                if (petal) PetalCandidates(t, a0, ex, m, dir, Math.Sqrt(shortest), candidates);
                double floor = shortest * (1.05 * 1.05), bestRadius = -1;
                int bestScore = int.MinValue;
                bool found = false;
                var seen = seenBuffer; seen.Clear();
                EnsureMarks();
                NextGeneration(ref badGen, badMark);
                for (int i = 0; i < candidates.Count; ++i) {
                    var p = candidates[i];
                    if (!RoundableOnGrid(grid, p)) continue;
                    if (grid != null) p = grid.Round(p);
                    if (seen.Contains(p)) continue;
                    seen.Add(p);
                    if (!Score(t, p, ex, bestScore, out int candAt, out int score, out double radius)) continue;
                    if (radius < floor) continue;
                    if (!(score > bestScore || (score == bestScore && radius > bestRadius))) continue;
                    if (!Insertable(candAt, p) || OnConstrainedEdge(candAt, p)) continue;
                    bestScore = score; bestRadius = radius; picked = p; at = candAt; found = true;
                }
                return found;
            }

            ConstrainedTriangulation2Result SplitTriangle(int t, bool tryOffCentre = true)
            {
                if (inserted >= limit && !probing) { b.SteinerLimitReached = true; return null; }
                if (!Circumcentre(t, out var cc)) { exempt.Add(TriangleKey(t)); Note(10); return null; }
                var c = cc;
                // on the grid the point is the centre of the circumcentre's pixel, decided exactly (rounded at insertion, never moved later)
                Vector2d oc = default(Vector2d);
                bool off = tryOffCentre && OffCentre(t, out oc);
                ccPixelKnown = false;
                // (a chosen point takes the path of an off-centre: rounded again, a no-op, and if the kernel refuses it after all, the
                // triangle is tried once more without the choice; counted apart)
                bool chosen = false;
                bool verified = false;
                int bestAt = -1;
                Vector2d picked = default(Vector2d);
                if (bestCandidate && tryOffCentre && (!hasMax || BadByAngle(t)) && BestCandidate(t, c, off, oc, out picked, out bestAt, out verified)) { off = true; oc = picked; chosen = true; }
                // a triangle bad by its largest angle only: a point on the Voronoi edges near it whose whole cavity meets both angle
                // bounds, if there is one (MaxAngleCandidate); refused later, the triangle is tried again with the circumcentre
                bool voronoi = false;
                // (!BadBySize: a triangle too big keeps its point, which the insertion-radius argument covers. Without a size function
                // the size refinement ends before the maximum angle counts and the relocation grows no triangle over the bounds; with
                // one, the fan triangles of a second-phase insertion can be too big and too obtuse at once (review of PR 2,
                // SizeFunction_SizeBadObtuseTriangles_KeepTheCircumcentre))
                if (!chosen && tryOffCentre && hasMax && grid == null && !BadByAngle(t) && !BadBySize(t) && BadByMaxAngle(t) && MaxAngleCandidate(t, cc, out var vx)) { c = vx; off = false; voronoi = true; }
                else if (chosen) c = picked;
                else if (off) c = grid != null ? grid.Round(oc) : oc;
                else if (grid != null && !CircumcentrePixel(t, out c)) { exempt.Add(TriangleKey(t)); Note(10); return null; }
                // walk from t towards c; a constrained edge on the way is split instead (it is encroached, or c is outside)
                // when BestCandidate verified the point, Score already ran Walk(t, c) with blocked < 0 returning bestAt,
                // and Insertable already verified !HasEncroachedByPoint(bestAt, c) and !ConstraintInPixel(bestAt, c).
                // For a non-chosen default winner (best == 0), BestCandidate skips OnConstrainedEdge, so still check LockedEdgeAt.
                int at, blocked;
                if (verified) {
                    at = bestAt;
                    blocked = !chosen && anyLocked ? LockedEdgeAt(at, c) : -1;
                } else {
                    at = Walk(t, c, out blocked);
                    if (blocked < 0 && anyLocked) blocked = LockedEdgeAt(at, c);
                }
                if (blocked >= 0) {
                    if (k.Seg[blocked] < 0) { exempt.Add(TriangleKey(t)); Note(11); return null; }   // (the domain is bounded by constraints: not expected)
                    if (Locked(blocked)) {
                        if (TryLockedFallback(t, blocked, cc, out var fb, out int fbAt)) {
                            c = fb; at = fbAt; off = false; chosen = false; verified = false;
                        } else {
                            exempt.Add(TriangleKey(t)); Note(11); return null;
                        }
                    } else if (unsplittable.Contains(Key(k.V[blocked], k.V[Next(blocked)]))) {
                        exempt.Add(TriangleKey(t)); Note(11); return null;
                    } else {
                        splitCause = 1;
                        // t may survive the split (the new vertex can lie outside its circumcircle): look at it again, as after an
                        // encroachment split (found by lenses on the earcut water corpus input)
                        triangles.Enqueue(t);
                        return SplitSegment(blocked);
                    }
                }
                if (!verified) {
                    // c would encroach a subsegment of its cavity: split those instead (Ruppert; Shewchuk 2002)
                    var encroached = EncroachedByPoint(at, c);
                    if (encroached.Count > 0) {
                        // split one now (the others go to the queue, to be split if still encroached), then try t again
                        int first = encroached[0];
                        for (int i = 1; i < encroached.Count; ++i) segments.Enqueue(Key(k.V[encroached[i]], k.V[Next(encroached[i])]));
                        long key = Key(k.V[first], k.V[Next(first)]), tKey = TriangleKey(t);
                        triangles.Enqueue(t);
                        splitCause = 2;
                        var failure = SplitSegment(first);
                        if (failure != null) return failure;
                        // a piece that cannot be split stays, and t is tried again (it is queued): the encroachment of an unsplittable
                        // subsegment no longer stops its point (EncroachedByPoint skips such pieces), on the grid and off it. Off the grid t was
                        // given up here until the near-contact fan of #542 left a triangle below a T-junction whose off-centre lay in the
                        // diametral circle of an O11-unsplittable piece, a case the oracle's O11 exemptions (a circumcentre behind such a
                        // piece) do not excuse
                        return null;
                    }
                    // (a refused off-centre falls back to the circumcentre's pixel once before t counts as grid-blocked; review)
                    if (grid != null && ConstraintInPixel(at, c)) { if (off) return SplitTriangle(t, false); exempt.Add(TriangleKey(t)); ++GridBlocked; return null; }
                }
                if (probing && inserted >= limit) { b.SteinerLimitReached = true; return null; }     // (WorkRemains: there is a point to insert)
                int before = k.VertexCount;
                if (CheckTagsForTests) lastOperation = "circumcentre of triangle " + t + " at (" + c.x.ToString("R") + ", " + c.y.ToString("R") + ")";
                // (the walk above found the triangle that holds c: the kernel's point location starts there instead of at the last
                // insertion, which the worst-first order puts anywhere in the mesh; profiled: 85 steps per location on Herne)
                k.LocateHint(at);
                long walked = k.WalkSteps;
                k.InsertPoint(c.x, c.y);
                WalkStepsForTests += k.WalkSteps - walked; ++LocationsForTests;
                // Stryker disable once Statement: a fit MaxAngleCandidate point is no existing vertex (its fan would have a degenerate
                // triangle, which the fit test refuses), so the kernel does not refuse it; the retry with the circumcentre is a guard only
                if (k.VertexCount == before && voronoi) { k.Dirty.Clear(); return SplitTriangle(t, false); }
                if (k.VertexCount == before) { k.Dirty.Clear(); if (off) return SplitTriangle(t, false); exempt.Add(TriangleKey(t)); if (grid != null) ++GridBlocked; else Note(12); return null; }
                ++inserted;
                if (CountsForBenchmarks != null) { int slot = chosen ? 7 : off ? 4 : 3; if (slot < CountsForBenchmarks.Length) ++CountsForBenchmarks[slot]; }
                if (b.heights != null) b.SetHeightOnReference(k.VertexCount - 1);
                Collect();
                return null;
            }

            /// <summary> visibility walk from t to the triangle containing c; blocked is the first constrained edge crossed, or -1 </summary>
            int Walk(int t, Vector2d c, out int blocked)
            {
                blocked = -1;
                int entry = -1;
                long guard = 4L * k.TriangleSlots + 16;
                for (long step = 0; step < guard; ++step) {
                    int moved = -1;
                    for (int j = 0; j < 3; ++j) {
                        int e = 3 * t + (int)((step + j) % 3);
                        if (e == entry) continue;
                        if (ExactPredicates.Orient2d(k.Point(k.V[e]), k.Point(k.V[Next(e)]), c) < 0) { moved = e; break; }
                    }
                    if (moved < 0) return t;
                    if (k.Seg[moved] >= 0) { blocked = moved; return t; }
                    entry = k.H[moved];
                    t = entry / 3;
                    if (k.IsGhost(t) || !InDomain(t)) { blocked = moved; return t; }   // (not reached: the domain is bounded by constraints)
                }
                blocked = -1;
                return t;
            }

            readonly List<int> encResult = new List<int>();
            readonly Stack<int> encStack = new Stack<int>();
            int[] encMark = new int[0];
            int encGen;

            /// <summary> true if c's cavity has at least one unlocked, splittable constrained edge whose diametral circle contains c </summary>
            bool HasEncroachedByPoint(int t0, Vector2d c)
            {
                if (encMark.Length < k.TriangleSlots) Array.Resize(ref encMark, Math.Max(k.TriangleSlots, 2 * encMark.Length));
                int gen = NextGeneration(ref encGen, encMark);
                var stack = encStack; stack.Clear();
                encMark[t0] = gen;
                stack.Push(t0);
                while (stack.Count > 0) {
                    int t = stack.Pop();
                    for (int j = 0; j < 3; ++j) {
                        int e = 3 * t + j;
                        if (k.Seg[e] >= 0) {
                            if (!Locked(e) && !unsplittable.Contains(Key(k.V[e], k.V[Next(e)])) && EncroachesOn(k.Point(k.V[e]), k.Point(k.V[Next(e)]), c)) return true;
                            continue;
                        }
                        int t2 = k.H[e] / 3;
                        if (k.IsGhost(t2) || encMark[t2] == gen) continue;
                        var p = k.Point(k.V[3 * t2]); var q = k.Point(k.V[3 * t2 + 1]); var r = k.Point(k.V[3 * t2 + 2]);
                        if (ExactPredicates.InCircle(p, q, r, c) > 0) { encMark[t2] = gen; stack.Push(t2); }
                    }
                }
                return false;
            }

            /// <summary> the unlocked constrained edges on the boundary of c's cavity whose diametral circle contains c (reused buffer; consumed before next call) </summary>
            List<int> EncroachedByPoint(int t0, Vector2d c)
            {
                var result = encResult; result.Clear();
                if (encMark.Length < k.TriangleSlots) Array.Resize(ref encMark, Math.Max(k.TriangleSlots, 2 * encMark.Length));
                int gen = NextGeneration(ref encGen, encMark);
                var stack = encStack; stack.Clear();
                encMark[t0] = gen;
                stack.Push(t0);
                while (stack.Count > 0) {
                    int t = stack.Pop();
                    for (int j = 0; j < 3; ++j) {
                        int e = 3 * t + j;
                        if (k.Seg[e] >= 0) {
                            if (!Locked(e) && !unsplittable.Contains(Key(k.V[e], k.V[Next(e)])) && EncroachesOn(k.Point(k.V[e]), k.Point(k.V[Next(e)]), c)) result.Add(e);
                            continue;
                        }
                        int t2 = k.H[e] / 3;
                        if (k.IsGhost(t2) || encMark[t2] == gen) continue;
                        var p = k.Point(k.V[3 * t2]); var q = k.Point(k.V[3 * t2 + 1]); var r = k.Point(k.V[3 * t2 + 2]);
                        if (ExactPredicates.InCircle(p, q, r, c) > 0) { encMark[t2] = gen; stack.Push(t2); }
                    }
                }
                return result;
            }

            readonly List<int> liftedSourcesBuf = new List<int>();

            /// <summary>
            /// The exponent below which a piece's split point must lie exactly on its source: the piece's larger coordinate difference
            /// (<see cref="ScaleOf"/>) is below 2^-1026. The computed point A + dir * tt is off the line by its last two roundings, each at
            /// most half a unit in the last place of the result: relative to the coordinates in the normal range, but at least half the
            /// subnormal step 2^-1074 below it, whatever the coordinates. From 2^-1026 on that absolute part is at most 2^-49 of the piece,
            /// so the error is as small against the piece as a relative rounding; below, at 2^-1054 say, it is 2^-21 of it and the point
            /// lies visibly off the segment. (A piece below 2^-1026 between normal coordinates near 2^-1000, whose rounding is relative to
            /// the coordinates, is refused too: conservative, the mesh stays valid, only its refinement there is weaker.)
            /// </summary>
            internal const int MinRoundedSplitExponent = -1026;

            /// <summary> p lies exactly on segment ab (the piece's source), strictly between u and w (the piece's ends, on ab or rounded
            /// next to it at a crossing) along the coordinate in which they differ most; comparisons and exact predicates only, no products
            /// that could underflow </summary>
            internal static bool ExactlyWithin(Vector2d a, Vector2d b, Vector2d u, Vector2d w, Vector2d p)
            {
                if (ExactPredicates.Orient2d(a, b, p) != 0) return false;
                return Math.Abs(w.x - u.x) >= Math.Abs(w.y - u.y) ? p.x > Math.Min(u.x, w.x) && p.x < Math.Max(u.x, w.x)
                    : p.y > Math.Min(u.y, w.y) && p.y < Math.Max(u.y, w.y);
            }

            /// <summary>
            /// Splits the constrained edge e: at its midpoint, or, next to an input vertex, at the power of two from it closest to the
            /// middle (concentric shells). The point is computed on the first input segment of the piece, so repeated splits do not drift.
            /// </summary>
            ConstrainedTriangulation2Result SplitSegment(int e)
            {
                int u = k.V[e], w = k.V[Next(e)];
                var src = k.Sources[k.Seg[e]];
                var pu = k.Point(u); var pw = k.Point(w);
                // lengths and projections in a scale by a power of two (no underflow; the same bits at any 2^k)
                var duw = pw - pu;
                int ex = ScaleOf(duw.x, duw.y, 0, 0);
                double length = ScaleB(duw, -ex).Length;
                double fraction = 0.5;
                // concentric shells around the vertices that existed before refinement (input points and crossings): where segments
                // meet at a small angle, their splits then lie on common circles and do not encroach each other (Shewchuk 2002)
                bool uInput = ExistedBeforeRefinement(u), wInput = ExistedBeforeRefinement(w);
                if (uInput != wInput && length > 0) {
                    // the power of two nearest to half the length, from the bits (no Log or Pow: their last bit may differ by runtime)
                    ExactPoint3.Decompose(length / 2, out var mant, out int em);
                    double lower = ExactPoint3.ScaleB(1, (int)(em + ExactPoint3.BitLength(mant) - 1)), d = length / 2 - lower < 2 * lower - length / 2 ? lower : 2 * lower;
                    if (d > length / 3 && d < 2 * length / 3) fraction = uInput ? d / length : 1 - d / length;
                }
                Vector2d p;
                var s = b.sources[src[0]];
                if (grid != null) {
                    if (!GridSplitPoint(e, pu, pw, src.ToList(), fraction, out p)) { unsplittable.Add(Key(u, w)); ++GridUnsplittable; return null; }
                }
                else {
                    var A = new Vector2d(s.AX, s.AY); var B = new Vector2d(s.BX, s.BY);
                    var dir = B - A;
                    int es = ScaleOf(dir.x, dir.y, 0, 0);
                    var dirs = ScaleB(dir, -es); double l2 = dirs.LengthSquared;
                    double tu = l2 > 0 ? ScaleB(pu - A, -es).Dot(dirs) / l2 : 0, tw = l2 > 0 ? ScaleB(pw - A, -es).Dot(dirs) / l2 : 0;
                    double tt = tu + (tw - tu) * fraction;
                    p = A + dir * tt;
                    // a piece whose larger coordinate difference is below 2^-1026 (MinRoundedSplitExponent): the rounding of its point
                    // includes up to half the subnormal step 2^-1074, which is no longer small against the piece (2^-21 of it at 2^-1054), so
                    // the point may lie off the segment by far more than a relative error: outside the domain on the hull, off its source on
                    // a constraint (found with the reference comparison: m1/subnormal-32 with an angle bound). Only a point exactly on the
                    // source, strictly between the piece's ends, is used; otherwise the piece is not split
                    if (ex < MinRoundedSplitExponent && !ExactlyWithin(A, B, pu, pw, p)) { unsplittable.Add(Key(u, w)); Note(13); return null; }
                }
                // (On the hull a point that rounds to the outside extends the triangulation's hull by a sliver, and Lawson's flips remove
                // the old hull edge; a point moved inwards instead would leave a sliver at an unconstrained hull edge.)
                if ((p.x == pu.x && p.y == pu.y) || (p.x == pw.x && p.y == pw.y) || double.IsNaN(p.x) || double.IsNaN(p.y)) {
                    unsplittable.Add(Key(u, w)); Note(14);
                    return null;
                }
                // a split point within the tolerance of another constraint would merge the two chains there (O11: nearly coincident
                // lines count as one), cutting off the region between them, eg the tip of a narrow wedge at a small input angle with its
                // input vertex (found with the corpus run, earcut's water): the piece stays as it is
                // (on the grid the exact checks of ValidGridSplit take its place: no other constraint in q's pixel, no crossing, and a
                // vertex already at q, possibly the end of another constraint, is a vertex the chains may share, as hot pixels are)
                if (grid == null && b.NearOtherSource(p.x, p.y, src)) { unsplittable.Add(Key(u, w)); Note(15); return null; }
                if (inserted >= limit) { b.SteinerLimitReached = true; return null; }
                // with lenses, Chew's deletion before the bisection (Shewchuk 2002, section 6.4): the free vertices in the diametral circle
                // that see its midpoint go; the piece itself is unchanged, its half-edge is found again (deletion renumbers triangles)
                if (lenses && deleteInCircle && DeleteFreeInCircle(e, pu, pw, p) > 0) {
                    e = k.FindEdge(u, w);
                    if (e < 0 || k.Seg[e] < 0) return b.Fail(Triangulation2FailureKind.RefinementLimit, p, "a subsegment was lost by the deletion before its split");
                }
                ++splits;
                if (CheckTagsForTests) lastOperation = "split of " + u + "=(" + pu.x.ToString("R") + ", " + pu.y.ToString("R") + ")-" + w + "=(" + pw.x.ToString("R") + ", " + pw.y.ToString("R") + ") (sources " + string.Join(",", src.Select(z => z + ":(" + b.sources[z].AX + "," + b.sources[z].AY + ")-(" + b.sources[z].BX + "," + b.sources[z].BY + ") ring " + b.sources[z].Ring)) + ") at (" + p.x.ToString("R") + ", " + p.y.ToString("R") + ") left " + TagOf(e / 3) + " right " + TagOf(k.H[e] / 3);
                liftedSourcesBuf.Clear();
                liftedSourcesBuf.AddRange(src);
                var lifted = new LiftedPiece { Sources = liftedSourcesBuf, U = pu, W = pw, Left = TagOf(e / 3), Right = TagOf(k.H[e] / 3) };
                var sources = k.Unconstrain(e);
                InvalidateVertexSources(u);
                InvalidateVertexSources(w);
                // without its constraint the edge may not be Delaunay: restore that first, Lawson's insertion assumes it (as at crossings)
                k.RestoreDelaunayEdge(e);
                int before = k.VertexCount;
                { int fe = k.FindEdge(u, w); k.LocateHint(fe >= 0 ? fe / 3 : e / 3); }
                long walked = k.WalkSteps;
                int q = k.InsertPoint(p.x, p.y);
                InvalidateVertexSources(q);
                SegmentWalkStepsForTests += k.WalkSteps - walked; ++SegmentLocationsForTests;
                bool reroute = k.VertexCount == before && q != u && q != w;
                if (k.VertexCount > before) {
                    ++inserted;
                    if (CountsForBenchmarks != null) ++CountsForBenchmarks[splitCause];
                    if (b.heights != null) b.SetHeight(q, u, w);
                } else if (grid == null || q == u || q == w) { unsplittable.Add(Key(u, w)); Note(14); }   // no new vertex: no progress from splitting this piece
                var pending = pendingPieces; pending.Clear();
                pending.Push(new ConstrainedDelaunayMesh2.Builder.Piece { U = q, W = w, Sources = sources });
                pending.Push(new ConstrainedDelaunayMesh2.Builder.Piece { U = u, W = q, Sources = new List<int>(sources) });
                long guard = 0;
                while (pending.Count > 0) {
                    if (++guard > 100000) return b.Fail(Triangulation2FailureKind.NodingLimit, p, "a segment split did not settle");
                    var piece = pending.Pop();
                    InvalidateVertexSources(piece.U);
                    InvalidateVertexSources(piece.W);
                    var failure = b.InsertPiece(piece, pending);
                    if (failure != null) return failure;
                }
                // a split point that is a vertex already (on the grid, the vertex of another constraint, as ValidGridSplit allows)
                // reroutes the piece through it without necessarily rewriting a triangle: the triangles between the old piece and the
                // new chain change sides, and Collect retags only what is dirty, so they are marked (found with the grid fuzz with
                // holes: a hole edge rerouted through a segment's vertex inside the hole kept a domain triangle tagged as hole)
                if (reroute) { ++ReroutesForTests; if (!MarkSwept(k, u, w, sources)) for (int t = 0; t < k.TriangleSlots; ++t) k.Dirty.Add(t); }
                foreach (int dt in k.Dirty) {
                    if (dt < 0 || dt >= k.TriangleSlots) continue;
                    int tb = 3 * dt;
                    InvalidateVertexSources(k.V[tb]);
                    InvalidateVertexSources(k.V[tb + 1]);
                    InvalidateVertexSources(k.V[tb + 2]);
                }
                Collect(lifted);
                return null;
            }

            /// <summary> tests only: point-location walk steps and locations of the refiner's insertions in triangles and on subsegments,
            /// summed over runs on this thread (counted in every run: two additions per insertion) </summary>
            [ThreadStatic] internal static long WalkStepsForTests, LocationsForTests, SegmentWalkStepsForTests, SegmentLocationsForTests;

            /// <summary> tests and benchmarks only: free vertices deleted before bisections (lenses), summed over runs on this thread
            /// (counted in every run: one addition per deletion) </summary>
            [ThreadStatic] internal static long DeletedForTests;
            /// <summary> tests only (per thread): after every deletion pass, check it against a brute force over all triangles (slow) </summary>
            [ThreadStatic] internal static bool CheckDeletionForTests;
            /// <summary> tests and benchmarks only (per thread): Chew's deletion with lenses on or off (null: the default, on) </summary>
            [ThreadStatic] internal static bool? DeleteInCircleForBenchmarks;
            readonly bool deleteInCircle;

            /// <summary>
            /// Chew's deletion with lenses (Chew 1993; Shewchuk 2002, section 6.4, "Terminator Chew": "all free vertices that are inside the
            /// diametral circle of s and visible from the midpoint of s are deleted before s is bisected"): deletes every vertex made by
            /// refinement (not one of the input, its crossings or snap rounding's hot pixels: those come before firstSteiner) that lies in
            /// the open diametral circle of the subsegment e = pu pw, sees its midpoint (no other constrained edge meets the segment
            /// between them, closed: a touch blocks too), and is not on a constraint (DeleteVertex refuses those, so a vertex a chain is
            /// routed through stays). The split point p itself, if a vertex is there already (a reroute on the grid), stays. Called once
            /// the split point is found and the Steiner limit allows the split: a split refused before that deletes nothing. The midpoint
            /// is (pu + pw) / 2 rounded in doubles. The circle is local: the triangles are searched from e across unconstrained edges that
            /// come within twice the radius of the midpoint, in a frame centred on it and scaled by a power of two (no underflow at small
            /// scales; the margin is far above the rounding of these distances, and searching more only costs time: what is deleted is
            /// decided exactly). Returns the number deleted.
            /// </summary>
            int[] delTriMark = new int[0], delVertMark = new int[0];
            int delTriGen, delVertGen;
            readonly Stack<int> delStack = new Stack<int>();
            readonly List<(Vector2d a, Vector2d c)> delBlockers = new List<(Vector2d a, Vector2d c)>();
            readonly List<int> delCandidates = new List<int>();
            readonly List<int> delDoomed = new List<int>();

            int DeleteFreeInCircle(int e, Vector2d pu, Vector2d pw, Vector2d p)
            {
                var m = (pu + pw) * 0.5;
                var duw = pw - pu;
                int ex = ScaleOf(duw.x, duw.y, 0, 0);
                // (twice the radius: (2 |uw| / 2)^2 in the scaled frame)
                double reach2 = ScaleB(duw, -ex).LengthSquared;
                bool MeetsCircle(Vector2d a, Vector2d c)
                {
                    var sa = ScaleB(a - m, -ex); var d = ScaleB(c - a, -ex); double l2 = d.LengthSquared;
                    double t = l2 > 0 ? Math.Max(0, Math.Min(1, -sa.Dot(d) / l2)) : 0;
                    return (sa + d * t).LengthSquared <= reach2;
                }
                if (delTriMark.Length < k.TriangleSlots) Array.Resize(ref delTriMark, Math.Max(k.TriangleSlots, Math.Max(16, 2 * delTriMark.Length)));
                int tGen = NextGeneration(ref delTriGen, delTriMark);
                if (delVertMark.Length < k.VertexCount) Array.Resize(ref delVertMark, Math.Max(k.VertexCount, Math.Max(16, 2 * delVertMark.Length)));
                int vGen = NextGeneration(ref delVertGen, delVertMark);
                var stack = delStack; stack.Clear();
                int tE = e / 3, tH = k.H[e] / 3;
                if (!k.IsGhost(tE)) { delTriMark[tE] = tGen; stack.Push(tE); }
                if (!k.IsGhost(tH) && delTriMark[tH] != tGen) { delTriMark[tH] = tGen; stack.Push(tH); }
                var blockers = delBlockers; blockers.Clear();
                var candidates = delCandidates; candidates.Clear();
                int heTwin = k.H[e];
                while (stack.Count > 0) {
                    int t = stack.Pop();
                    int tb = 3 * t;
                    for (int j = 0; j < 3; ++j) {
                        int f = tb + j, v = k.V[f];
                        if (v >= firstSteiner && v != k.Infinite && delVertMark[v] != vGen) {
                            delVertMark[v] = vGen;
                            candidates.Add(v);
                        }
                        var a = k.Point(v); var c = k.Point(k.V[Next(f)]);
                        if (k.Seg[f] >= 0) {
                            if (f != e && f != heTwin) blockers.Add((a, c));
                            continue;
                        }
                        int t2 = k.H[f] / 3;
                        if (k.IsGhost(t2) || delTriMark[t2] == tGen || !MeetsCircle(a, c)) continue;
                        delTriMark[t2] = tGen; stack.Push(t2);
                    }
                }
                if (candidates.Count > 1) candidates.Sort();
                var doomed = delDoomed; doomed.Clear();
                for (int ci = 0; ci < candidates.Count; ++ci) {
                    int v = candidates[ci];
                    if (k.Point(v) != p && InCircleAndVisible(pu, pw, k.Point(v), blockers)) doomed.Add(v);
                }
                if (CheckDeletionForTests) CheckDeletion(e, pu, pw, p, doomed, true);
                int deleted = 0;
                for (int di = 0; di < doomed.Count; ++di) if (k.DeleteVertex(doomed[di])) ++deleted;
                DeletedForTests += deleted;
                if (CheckTagsForTests && deleted > 0) lastOperation = "deletion of " + deleted + " free vertices before the split of " + k.V[e] + "-" + k.V[Next(e)];
                if (CheckDeletionForTests) CheckDeletion(-1, pu, pw, p, doomed, false);
                return deleted;
            }

            /// <summary>
            /// tests only: the deletion pass against a brute force over every triangle and every constrained edge. Before the deletion,
            /// each vertex to be deleted lies in the open diametral circle of pu pw, sees its midpoint and is a free vertex; after it, no
            /// free vertex (made by refinement, in triangles of one tag only, none of them a ghost, on no constrained edge) other than one at
            /// p is left in the circle that sees the midpoint
            /// </summary>
            void CheckDeletion(int e, Vector2d pu, Vector2d pw, Vector2d p, List<int> doomed, bool before)
            {
                var all = new List<(Vector2d a, Vector2d c)>();
                var free = new Dictionary<int, bool>();
                var tagOf = new Dictionary<int, int>();
                for (int t = 0; t < k.TriangleSlots; ++t) {
                    bool ghost = k.IsGhost(t);
                    for (int j = 0; j < 3; ++j) {
                        int f = 3 * t + j, v = k.V[f];
                        if (v == k.Infinite) continue;
                        if (k.V[Next(f)] != k.Infinite && k.Seg[f] >= 0) {
                            var a = k.Point(v); var c = k.Point(k.V[Next(f)]);
                            // (the piece being split is no obstacle to its own midpoint)
                            if (!((a == pu && c == pw) || (a == pw && c == pu))) all.Add((a, c));
                        }
                        bool ok = !ghost && k.Seg[f] < 0 && k.Seg[3 * t + (j + 2) % 3] < 0 && v >= firstSteiner;
                        if (!ghost) { if (!tagOf.TryGetValue(v, out int tag)) tagOf[v] = k.Tag[t]; else if (tag != k.Tag[t]) ok = false; }
                        free[v] = free.TryGetValue(v, out bool was) ? was && ok : ok;
                    }
                }
                if (before) {
                    foreach (int v in doomed)
                        if (!InCircleAndVisible(pu, pw, k.Point(v), all) || !free.TryGetValue(v, out bool f) || !f)
                            throw new InvalidOperationException("deletion: vertex " + v + " at " + k.Point(v) + " is not a free vertex in the circle that sees the midpoint");
                    return;
                }
                foreach (var pair in free)
                    if (pair.Value && k.Point(pair.Key) != p && InCircleAndVisible(pu, pw, k.Point(pair.Key), all))
                        throw new InvalidOperationException("deletion: free vertex " + pair.Key + " at " + k.Point(pair.Key) + " is left in the circle of " + pu + " " + pw + " and sees its midpoint");
            }

            /// <summary> v lies in the open diametral circle of pu pw (exact) and sees its midpoint: the segment between them meets none of
            /// the blocking constrained edges, closed (exact orientations; the midpoint is (pu + pw) / 2 rounded in doubles, as the search's) </summary>
            internal static bool InCircleAndVisible(Vector2d pu, Vector2d pw, Vector2d v, List<(Vector2d a, Vector2d c)> blockers)
            {
                if (DotSign(pu, pw, v) >= 0) return false;
                var m = (pu + pw) * 0.5;
                foreach (var (a, c) in blockers) if (SegmentsMeet(m, v, a, c)) return false;
                return true;
            }

            /// <summary> the closed segments ab and cd share a point (exact orientations) </summary>
            internal static bool SegmentsMeet(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
            {
                int o1 = Math.Sign(ExactPredicates.Orient2d(a, b, c)), o2 = Math.Sign(ExactPredicates.Orient2d(a, b, d));
                int o3 = Math.Sign(ExactPredicates.Orient2d(c, d, a)), o4 = Math.Sign(ExactPredicates.Orient2d(c, d, b));
                if (o1 * o2 > 0 || o3 * o4 > 0) return false;
                if (o1 != 0 || o2 != 0 || o3 != 0 || o4 != 0) return true;
                // collinear: the boxes overlap
                return Math.Max(Math.Min(a.x, b.x), Math.Min(c.x, d.x)) <= Math.Min(Math.Max(a.x, b.x), Math.Max(c.x, d.x))
                    && Math.Max(Math.Min(a.y, b.y), Math.Min(c.y, d.y)) <= Math.Min(Math.Max(a.y, b.y), Math.Max(c.y, d.y));
            }

            /// <summary>
            /// marks dirty the triangles between a lifted piece u w and the chain from u to w that replaced it: every triangle inside
            /// the convex hull of the chain that is connected, inside it, to a triangle at a chain edge. The region between the piece
            /// and the chain lies inside that hull; each part of it is bounded by chain edges and by triangles across the line u w,
            /// which the flips that removed the edge u w rewrote (they are dirty already), so each part touches a chain edge and is
            /// reached. Marking more than the region is harmless: Collect retags a dirty triangle from the pieces and its unchanged
            /// neighbours. False when the chain is not found (not seen; the caller then marks everything).
            /// </summary>
            internal static bool MarkSwept(DelaunayKernel2 k, int u, int w, List<int> sources)
            {
                var pu = k.Point(u); var pw = k.Point(w);
                // the chain: constrained edges carrying the piece's sources, each step to a vertex between u and w along u w (exact)
                var chain = new List<int> { u };
                int prev = -1, c = u;
                while (c != w) {
                    int next = -1;
                    foreach (int h in k.Star(c)) {
                        if (k.Seg[h] < 0) continue;
                        int x = k.V[Next(h)];
                        if (x == prev || !sources.All(k.Sources[k.Seg[h]].Contains)) continue;
                        if (x == w) { next = w; break; }
                        var px = k.Point(x);
                        if (next < 0 && DotSign(px, pw, pu) > 0 && DotSign(px, pu, pw) > 0) next = x;
                    }
                    if (next < 0 || chain.Count > k.VertexCount) return false;
                    chain.Add(next); prev = c; c = next;
                }
                // its convex hull, counter-clockwise (Andrew's monotone chain, exact orientations)
                var pts = chain.Select(k.Point).Distinct().OrderBy(p => p.x).ThenBy(p => p.y).ToList();
                var hull = new List<Vector2d>();
                foreach (var pass in new[] { pts, Enumerable.Reverse(pts).ToList() }) {
                    int start = hull.Count;
                    foreach (var p in pass) {
                        while (hull.Count >= start + 2 && ExactPredicates.Orient2d(hull[hull.Count - 2], hull[hull.Count - 1], p) <= 0) hull.RemoveAt(hull.Count - 1);
                        hull.Add(p);
                    }
                    hull.RemoveAt(hull.Count - 1);
                }
                if (hull.Count < 3) return true;   // the chain lies on the line u w: no region between the two
                bool Inside(int v)
                {
                    var x = k.Point(v);
                    for (int i = 0; i < hull.Count; ++i) if (ExactPredicates.Orient2d(hull[i], hull[(i + 1) % hull.Count], x) < 0) return false;
                    return true;
                }
                bool InRegion(int t) => !k.IsGhost(t) && Inside(k.V[3 * t]) && Inside(k.V[3 * t + 1]) && Inside(k.V[3 * t + 2]);
                var seen = new HashSet<int>();
                var stack = new Stack<int>();
                for (int i = 0; i + 1 < chain.Count; ++i) {
                    int h = k.FindEdge(chain[i], chain[i + 1]);
                    foreach (int t in new[] { h / 3, k.H[h] / 3 }) if (InRegion(t) && seen.Add(t)) stack.Push(t);
                }
                while (stack.Count > 0) {
                    int t = stack.Pop();
                    k.Dirty.Add(t);
                    for (int j = 0; j < 3; ++j) { int t2 = k.H[3 * t + j] / 3; if (InRegion(t2) && seen.Add(t2)) stack.Push(t2); }
                }
                return true;
            }
        }
    }
}
