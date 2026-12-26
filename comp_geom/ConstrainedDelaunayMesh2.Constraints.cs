// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;

// Constrained Delaunay builder: inserting constraint segments, noding within the tolerance and exact intersections
namespace g3
{
    public partial class ConstrainedDelaunayMesh2
    {
        internal partial class Builder
        {
            internal struct Piece
            {
                internal int U, W;
                /// <summary> used when <see cref="Sources"/> is null (the common single-source case; avoids a List allocation per piece) </summary>
                internal int SingleSource;
                internal List<int> Sources;
            }

            static List<int> CopyList(List<int> src)
            {
                int count = src.Count;
                var copy = new List<int>(count);
                for (int i = 0; i < count; ++i) copy.Add(src[i]);
                return copy;
            }

            ConstrainedTriangulation2Result InsertConstraints()
            {
                // the input constraints' ids (ConstrainedMesh2.SubsegmentSources): the segments, then the edges of the rings, then
                // those of the region rings, each in input order
                var rings = input.Rings;
                var regions = input.Regions;
                var segs = input.Segments;
                int ringCount = rings != null ? rings.Count : 0;
                int regionCount = regions != null ? regions.Count : 0;
                int segmentCount = segs != null ? segs.Count : 0;
                int estEdges = segmentCount;
                for (int r = 0; r < ringCount; ++r) estEdges += rings[r].Vertices.Length;
                for (int g = 0; g < regionCount; ++g) if (regions[g].Ring != null) estEdges += regions[g].Ring.Length;
                int preloadedCount = PreloadedSources != null ? PreloadedSources.Length : 0;
                if (sources.Capacity < estEdges + preloadedCount)
                    sources.Capacity = estEdges + preloadedCount;
                int nextRingEdge = segmentCount;
                // rings: outer and hole rings, then region rings, each with an id
                ringIsHole = new bool[ringCount + regionCount];
                for (int r = 0; r < ringCount; ++r) {
                    var ring = rings[r];
                    if (ring.Hole) { ringIsHole[r] = true; ++holeRings; } else ++outerRings;
                    var vs = ring.Vertices;
                    int vl = vs.Length;
                    for (int i = 0; i < vl; ++i) {
                        int a = vs[i], b = vs[i + 1 < vl ? i + 1 : 0];
                        sources.AddAttached(KV(a), KV(b), r, ring.Marker, ring.Locked, false, nextRingEdge++);
                    }
                }
                for (int g = 0; g < regionCount; ++g) {
                    var vs = regions[g].Ring;
                    if (vs == null) continue;
                    ++regionRings;
                    int vl = vs.Length;
                    for (int i = 0; i < vl; ++i) {
                        int a = vs[i], b = vs[i + 1 < vl ? i + 1 : 0];
                        sources.AddAttached(KV(a), KV(b), ringCount + g, 0, false, false, nextRingEdge++);
                    }
                }
                int preloadOffset = sources.Count;
                if (PreloadedSources != null) {
                    for (int i = 0; i < PreloadedSources.Length; ++i) {
                        var ps = PreloadedSources[i];
                        ps.Ring = -1;
                        ps.VA = ps.VA >= 0 && ps.VA < n ? KV(ps.VA) : -1;
                        ps.VB = ps.VB >= 0 && ps.VB < n ? KV(ps.VB) : -1;
                        sources.Add(ps);
                    }
                }
                int segSourceStart = sources.Count;
                if (segs != null) {
                    for (int si = 0; si < segmentCount; ++si) {
                        if (SegmentSourceIds != null && si < SegmentSourceIds.Count && SegmentSourceIds[si] != null)
                            continue;
                        var s = segs[si];
                        bool extraHull = si >= ExtraHullFrom;
                        // the snapped chains of the hull edges of a hull domain (QualityMesh2 on a grid): hull sources
                        bool hull = (si >= HullSegmentsFrom && si < HullSegmentsTo) || extraHull;
                        sources.AddAttached(KV(s.A), KV(s.B), -1, s.Marker, s.Locked, hull, extraHull ? -1 : si);
                    }
                }
                // Each crossing of two input segments makes at most one vertex, so more new vertices than pairs of sources mean the
                // rounded crossings feed on each other. Collinear overlaps can split k overlapping intervals on one line O(k^2) times
                // without creating vertices (#1400), while every split strictly shortens the piece (exact collinearity or Shortens).
                // So a runaway can occur only via repeated Cross calls without progress, or an unbounded run of splits without finishing
                // a piece (a LIFO split chain of a single piece visits each vertex at most once).
                // Because pending is a pure LIFO stack (InsertPiece, Split and Cross only Push onto it and never inspect it), streaming
                // each initial piece (in the order chosen below) and draining its splits/crossings before moving to the next initial piece executes
                // the exact same InsertPiece sequence without buffering O(estEdges) pieces in work and pending.
                long m = sources.Count, vertexLimit = m * (m - 1) / 2 + 2 * m + 1000, steps = 0;
                nodingCrosses = 0; nodingConsecutiveSplits = 0;
                var pending = new Stack<Piece>(16);
                ConstrainedTriangulation2Result Drain(Piece initial)
                {
                    pending.Push(initial);
                    while (pending.Count > 0) {
                        if ((++steps & 255) == 0) cancel.ThrowIfCancellationRequested();
                        long made = k.VertexCount - (k.N + 1);
                        long crossLimit = 64L * (m + n + made) + 100000;
                        long splitRunLimit = 2L * (n + made) + 1000;
                        if (made > vertexLimit || nodingCrosses > crossLimit || nodingConsecutiveSplits > splitRunLimit)
                            return Fail(Triangulation2FailureKind.NodingLimit, null, "noding did not settle: " + made + " vertices made in " + steps + " steps");
                        var piece = pending.Pop();
                        if (StallNodingModeForTests == 1) { ++nodingConsecutiveSplits; pending.Push(piece); continue; }
                        if (StallNodingModeForTests == 2) { ++nodingCrosses; nodingConsecutiveSplits = 0; pending.Push(piece); continue; }
                        var failure = InsertPiece(piece, pending);
                        if (failure != null) return failure;
                    }
                    return null;
                }
                // In input order until the insertions have crossed more edges than an ordinary input ever does; the rest then in random
                // order (#4024). A ring with long parallel sides in their order along it, eg a sheared comb, inserts every side into a
                // region that still holds all the points beyond it: n^2 / 8 crossed edges. In random order the expected number is
                // O(n log^2 k) for k segments that do not cross (Agarwal, Arge and Yi, Theorem 10 in J. R. Shewchuk, B. C. Brown, Fast
                // segment insertion and incremental construction of constrained Delaunay triangulations, 2015). The budget counts
                // edges, so every run switches at the same segment.
                crossedEdges = 0;
                LastSegmentsInRandomOrderOnThisThread = 0;
                List<Piece> rest = null;
                foreach (Piece initial in InitialPieces(preloadOffset, segSourceStart)) {
                    if (rest != null) { rest.Add(initial); continue; }
                    var failure = Drain(initial);
                    if (failure != null) return failure;
                    if (crossedEdges > CrossedEdgeBudget(m + n + k.VertexCount - (k.N + 1)))
                        rest = new List<Piece>();
                }
                if (rest != null) {
                    LastSegmentsInRandomOrderOnThisThread = rest.Count;
                    for (int i = rest.Count - 1; i >= 0; --i) {
                        int j = (int)(DelaunayKernel2.Mix((ulong)i) % (ulong)(i + 1));
                        Piece next = rest[j];
                        rest[j] = rest[i];
                        var failure = Drain(next);
                        if (failure != null) return failure;
                    }
                }
                LastCrossedEdgesOnThisThread = crossedEdges;
                return null;
            }

            /// <summary> the edges the insertions may cross before the remaining segments are inserted in random order; size: input
            /// points, segments and the vertices made so far </summary>
            internal static long CrossedEdgeBudget(long size) => CrossedEdgeBudgetForTests != 0 ? CrossedEdgeBudgetForTests : 200000 + 4 * size;

            long crossedEdges;      // (edges crossed by the walks of InsertPiece, also of those that ended in a split)

            /// <summary> tests only: another budget (0: the default; long.MaxValue: input order throughout; -1: random order after the first segment) </summary>
            [ThreadStatic] internal static long CrossedEdgeBudgetForTests;
            /// <summary> for tests: the edges crossed by the last run, and the segments it inserted in random order </summary>
            [ThreadStatic] internal static long LastCrossedEdgesOnThisThread;
            [ThreadStatic] internal static int LastSegmentsInRandomOrderOnThisThread;

            // the input constraints as pieces, in input order: the edges of the rings and region rings, then the segments (a preloaded source counts through the segments that name it)
            IEnumerable<Piece> InitialPieces(int preloadOffset, int segSourceStart)
            {
                var compact = sources.Items;
                for (int srcId = 0; srcId < preloadOffset; ++srcId) {
                    var cs = compact[srcId];
                    if (cs.VA != cs.VB)
                        yield return new Piece { U = cs.VA, W = cs.VB, SingleSource = srcId };
                }
                var segs = input.Segments;
                int segmentCount = segs != null ? segs.Count : 0;
                int segSrcId = segSourceStart;
                for (int si = 0; si < segmentCount; ++si) {
                    if (SegmentSourceIds != null && si < SegmentSourceIds.Count && SegmentSourceIds[si] != null) {
                        var s = segs[si];
                        int u = KV(s.A), w = KV(s.B);
                        if (u == w) continue;
                        var ids = SegmentSourceIds[si];
                        if (ids.Length == 1) {
                            yield return new Piece { U = u, W = w, SingleSource = preloadOffset + ids[0] };
                        } else {
                            var list = new List<int>(ids.Length);
                            for (int j = 0; j < ids.Length; ++j) list.Add(preloadOffset + ids[j]);
                            yield return new Piece { U = u, W = w, Sources = list };
                        }
                    } else {
                        int srcId = segSrcId++;
                        var cs = compact[srcId];
                        if (cs.VA != cs.VB)
                            yield return new Piece { U = cs.VA, W = cs.VB, SingleSource = srcId };
                    }
                }
            }

            /// <summary> for tests: the pieces this thread has walked from their other end (<see cref="DelaunayKernel2.IsHub"/>) </summary>
            [ThreadStatic] internal static long SegmentsFromTheOtherEndOnThisThread;

            long nodingCrosses, nodingConsecutiveSplits;
            /// <summary> tests only: 1 = simulate an endless split run, 2 = simulate endless crossings; verifies NodingLimit still stops runaways </summary>
            [ThreadStatic] internal static int StallNodingModeForTests;

            /// <summary> v is within the tolerance of the open segment u-w and of every source of the piece </summary>
            bool Near(int v, int u, int w, Piece piece)
            {
                if (!(scaledTolerance > 0)) return false;
                var pv = k.Pts[v]; var pu = k.Pts[u]; var pw = k.Pts[w];
                double px = pv.x, py = pv.y;
                if (!WithinTolerance(px, py, pu.x, pu.y, pw.x, pw.y)) return false;
                return NearSources(px, py, piece);
            }

            bool NearSources(double px, double py, Piece piece)
            {
                if (piece.Sources == null) {
                    sources.GetCoords(piece.SingleSource, out double ax, out double ay, out double bx, out double by);
                    return WithinTolerance(px, py, ax, ay, bx, by);
                }
                var src = piece.Sources;
                for (int i = 0; i < src.Count; ++i) {
                    sources.GetCoords(src[i], out double ax, out double ay, out double bx, out double by);
                    if (!WithinTolerance(px, py, ax, ay, bx, by)) return false;
                }
                return true;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            bool WithinPieceTolerance(double px, double py, double ux, double uy, double uwDx, double uwDy, double uwL2, double tol2)
            {
                double qx = Scaled(px - ux), qy = Scaled(py - uy);
                double t = (qx * uwDx + qy * uwDy) / uwL2;
                if (!(t > 0 && t < 1)) return false;
                double cx = t * uwDx - qx, cy = t * uwDy - qy;
                return cx * cx + cy * cy <= tol2;
            }

            /// <summary>
            /// splitting piece u-w at v (a vertex within the tolerance of it, not on it) leaves two pieces each strictly shorter than u-w:
            /// the condition for a tolerance split to make progress. Without it, two vertices within the tolerance of each other's piece,
            /// where refinement has made pieces about as short as the tolerance, split the piece at each other in turn for ever (the order
            /// along a piece is not reliable in doubles at that scale; found with ext/cdt/island at 32 and 34 degrees, constrained mode:
            /// NodingLimit "a segment split did not settle"). Squared lengths in scaled units: deterministic, so the length of the piece
            /// being inserted strictly decreases along every chain of such splits. All three tolerance splits (the existing edge, the
            /// start triangle, the walk) use it; the exact splits (a vertex on u-w) shorten anyway.
            /// </summary>
            bool Shortens(int v, int u, int w)
            {
                double uw = ScaledLen2(u, w);
                // strictly: the termination argument needs the length to decrease (with <= a part could be as long as u-w)
                return ScaledLen2(u, v) < uw && ScaledLen2(v, w) < uw;
            }

            double ScaledLen2(int a, int b)
            {
                var pa = k.Pts[a]; var pb = k.Pts[b];
                double dx = Scaled(pa.x - pb.x), dy = Scaled(pa.y - pb.y);
                return dx * dx + dy * dy;
            }

            /// <summary> vertices v and u are within the tolerance of each other </summary>
            bool NearPoint(int v, int u)
            {
                var pv = k.Pts[v]; var pu = k.Pts[u];
                double dx = Scaled(pv.x - pu.x), dy = Scaled(pv.y - pu.y);
                return dx * dx + dy * dy <= scaledTolerance * scaledTolerance;
            }

            int shift;
            double scaledTolerance;

            // Exact IEEE-754 power-of-two scaling: multiplying any binary64 by a normal power of two 2^shift (-1022 <= shift <= 1023)
            // matches ExactPoint3.ScaleB(d, shift) bit-for-bit on all normals, subnormals, signed zeros, infinities, and NaNs.
            internal static double ScaleFactorForShift(int shift)
                => QualityMesh2.Refiner.Pow2OrZero(shift);

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            internal static double ScaleWithFactor(double d, int shift, double scaleFactor)
                => scaleFactor != 0.0 ? d * scaleFactor : ExactPoint3.ScaleB(d, shift);

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            double Scaled(double d) => ScaleWithFactor(d, shift, scaleFactor);

            /// <summary> squared distance of p to segment a-b in scaled units; inside: the projection falls in the open segment </summary>
            double ScaledDist2(double px, double py, double ax, double ay, double bx, double by, out bool inside)
            {
                double dx = Scaled(bx - ax), dy = Scaled(by - ay), qx = Scaled(px - ax), qy = Scaled(py - ay);
                double l2 = dx * dx + dy * dy;
                inside = false;
                if (!(l2 > 0)) return qx * qx + qy * qy;
                double t = (qx * dx + qy * dy) / l2;
                inside = t > 0 && t < 1;
                t = Math.Max(0, Math.Min(1, t));
                double cx = t * dx - qx, cy = t * dy - qy;
                return cx * cx + cy * cy;
            }

            /// <summary> an end of one closed segment lies within the automatic tolerance of the other closed segment (in scaled units,
            /// as InsertPiece and MergeNearPoints decide): the two chains share a vertex there, at that end (returned) </summary>
            internal bool EndWithinTolerance(Source s, Source o, out Vector2d end)
            {
                end = default(Vector2d);
                if (!(scaledTolerance > 0)) return false;
                double t2 = scaledTolerance * scaledTolerance;
                if (ScaledDist2(s.AX, s.AY, o.AX, o.AY, o.BX, o.BY, out _) <= t2) { end = new Vector2d(s.AX, s.AY); return true; }
                if (ScaledDist2(s.BX, s.BY, o.AX, o.AY, o.BX, o.BY, out _) <= t2) { end = new Vector2d(s.BX, s.BY); return true; }
                if (ScaledDist2(o.AX, o.AY, s.AX, s.AY, s.BX, s.BY, out _) <= t2) { end = new Vector2d(o.AX, o.AY); return true; }
                if (ScaledDist2(o.BX, o.BY, s.AX, s.AY, s.BX, s.BY, out _) <= t2) { end = new Vector2d(o.BX, o.BY); return true; }
                return false;
            }

            bool WithinTolerance(double px, double py, double ax, double ay, double bx, double by)
            {
                double d2 = ScaledDist2(px, py, ax, ay, bx, by, out bool inside);
                return inside && d2 <= scaledTolerance * scaledTolerance;
            }

            void Split(int v, Piece piece, Stack<Piece> pending)
            {
                ++nodingConsecutiveSplits;
                if (piece.Sources == null) {
                    pending.Push(new Piece { U = v, W = piece.W, SingleSource = piece.SingleSource });
                    pending.Push(new Piece { U = piece.U, W = v, SingleSource = piece.SingleSource });
                } else {
                    pending.Push(new Piece { U = v, W = piece.W, Sources = piece.Sources });
                    pending.Push(new Piece { U = piece.U, W = v, Sources = CopyList(piece.Sources) });
                }
            }

            [MethodImpl(JitHints.Optimize)]
            internal ConstrainedTriangulation2Result InsertPiece(Piece piece, Stack<Piece> pending)
            {
                int u = piece.U, w = piece.W;
                if (u == w) { nodingConsecutiveSplits = 0; return null; }
                // the edge or the first triangle is found by going round u: start at the other end when this one has very many edges
                // and that one has not, or n segments from one point take time n^2 (#4069)
                if (k.IsHub(u) && !k.IsHub(w)) {
                    piece.U = w; piece.W = u;
                    u = piece.U; w = piece.W;
                    ++SegmentsFromTheOtherEndOnThisThread;
                }
                int existing = k.FindEdge(u, w);
                if (existing >= 0) {
                    if (k.Seg[existing] < 0) {
                        // a vertex within the tolerance of the piece becomes a vertex of it (O11) also when the edge exists already: such
                        // a vertex is the apex of a triangle at the edge (anything that close to the edge is in that triangle). Found with
                        // the corpus run (delaunator's issue43: points 5e-15 inside a hull edge, which refinement then split towards
                        // them down to the last bit)
                        for (int si = 0; si < 2; ++si) {
                            int side = si == 0 ? existing : k.H[existing];
                            int apex = k.V[Next(Next(side))];
                            // (not one within the tolerance of an end: in a cluster of such points the order along the piece is not
                            // reliable in doubles, and splits could go back and forth)
                            if (apex != k.Infinite && Near(apex, u, w, piece) && !NearPoint(apex, u) && !NearPoint(apex, w) && Shortens(apex, u, w)) { Split(apex, piece, pending); return null; }
                        }
                        k.SetConstraint(existing, piece.Sources == null ? k.NewConstraint(piece.SingleSource) : k.NewConstraint(piece.Sources));
                    }
                    else {
                        // a union: one input segment covers each piece once, so a source already there is the same piece again
                        // (re-inserted by a split), not a second cover; appending it made the lists grow without bound (found with M3)
                        int seg = k.Seg[existing];
                        if (piece.Sources == null) {
                            k.AddConstraintSource(seg, piece.SingleSource);
                        } else {
                            var ps = piece.Sources;
                            for (int i = 0; i < ps.Count; ++i) k.AddConstraintSource(seg, ps[i]);
                        }
                    }
                    nodingConsecutiveSplits = 0;
                    return null;
                }
                // the triangle at u whose wedge holds the direction to w; consecutive real CCW star triangles share spoke b_i == a_{i+1}
                var V = k.V; var H = k.H; var Seg = k.Seg; var Pts = k.Pts;
                int inf = k.Infinite;
                var pu = Pts[u]; var pw = Pts[w];
                int h = -1;
                int start = k.LeavingEdge(u);
                if (start >= 0) {
                    int e = start;
                    bool hasPrev = false;
                    int prevO = 0;
                    #if DEBUG
                    int prevV = -1;
                    #endif
                    do {
                        int t = (int)((uint)e / 3u), tb = 3 * t, r = e - tb;
                        int e1 = r == 2 ? tb : e + 1;
                        int e2 = r == 0 ? tb + 2 : e - 1;
                        int nextE = H[e2];
                        int a = V[e1], b = V[e2];
                        if ((u == inf) | (a == inf) | (b == inf)) {
                            hasPrev = false;
                        } else {
                            int oa;
                            if (hasPrev) {
                                #if DEBUG
                                Debug.Assert(a == prevV);
                                #endif
                                oa = prevO;
                            } else {
                                oa = ExactPredicates.Orient2d(pu, pw, Pts[a]);
                            }
                            int ob = ExactPredicates.Orient2d(pu, pw, Pts[b]);
                            if (oa == 0 && Ahead(pu, pw, Pts[a])) { Split(a, piece, pending); return null; }
                            if (ob == 0 && Ahead(pu, pw, Pts[b])) { Split(b, piece, pending); return null; }
                            if (oa < 0 && ob > 0) { h = e1; break; }
                            prevO = ob;
                            hasPrev = true;
                            #if DEBUG
                            prevV = b;
                            #endif
                        }
                        e = nextE;
                    } while (e != start);
                }
                if (h < 0) throw new InvalidOperationException("ConstrainedDelaunayMesh2: no triangle at a segment's end point");
                double uwDx = 0, uwDy = 0, uwL2 = 0, tol2 = 0;
                bool checkTol = false;
                if (scaledTolerance > 0) {
                    uwDx = Scaled(pw.x - pu.x);
                    uwDy = Scaled(pw.y - pu.y);
                    uwL2 = uwDx * uwDx + uwDy * uwDy;
                    tol2 = scaledTolerance * scaledTolerance;
                    checkTol = uwL2 > 0;
                }
                if (checkTol) {
                    int ht = (int)((uint)h / 3u), htb = 3 * ht;
                    int h1 = h - htb == 2 ? htb : h + 1;
                    int a = V[h], b = V[h1];
                    // (the tolerance splits here and in the walk shorten too, as in the existing-edge case: otherwise u-v and v-w could
                    // bring back u-w by the same mutual nearness; the exact splits, collinear or ov == 0, need no such guard)
                    var pa = Pts[a];
                    if (WithinPieceTolerance(pa.x, pa.y, pu.x, pu.y, uwDx, uwDy, uwL2, tol2) && NearSources(pa.x, pa.y, piece) && Shortens(a, u, w)) { Split(a, piece, pending); return null; }
                    var pb = Pts[b];
                    if (WithinPieceTolerance(pb.x, pb.y, pu.x, pu.y, uwDx, uwDy, uwL2, tol2) && NearSources(pb.x, pb.y, piece) && Shortens(b, u, w)) { Split(b, piece, pending); return null; }
                }
                var crossed = crossedHalfEdges;
                crossed.Clear();
                while (true) {
                    if (Seg[h] >= 0) { crossedEdges += crossed.Count; return Cross(piece, h, pending); }
                    crossed.Add(h);
                    int g = H[h];
                    int gt = (int)((uint)g / 3u), gtb = 3 * gt, gr = g - gtb;
                    int g1 = gr == 2 ? gtb : g + 1;
                    int g2 = gr == 0 ? gtb + 2 : g - 1;
                    int v = V[g2];
                    if (v == w) break;
                    var pv = Pts[v];
                    int ov = ExactPredicates.Orient2d(pu, pw, pv);
                    if (ov == 0 || (checkTol && WithinPieceTolerance(pv.x, pv.y, pu.x, pu.y, uwDx, uwDy, uwL2, tol2) && NearSources(pv.x, pv.y, piece) && Shortens(v, u, w))) {
                        crossedEdges += crossed.Count;
                        Split(v, piece, pending);
                        return null;
                    }
                    h = ov > 0 ? g1 : g2;
                }
                crossedEdges += crossed.Count;
                int edge = k.RecoverEdge(u, w, crossed);
                k.SetConstraint(edge, piece.Sources == null ? k.NewConstraint(piece.SingleSource) : k.NewConstraint(piece.Sources));
                nodingConsecutiveSplits = 0;
                return null;
            }

            static int Next(int e) => e % 3 == 2 ? e - 2 : e + 1;

            /// <summary> a, collinear with u-w, lies on the side of u towards w (exact: coordinate comparisons) </summary>
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            static bool Ahead(Vector2d pu, Vector2d pw, Vector2d pa)
            {
                if (pw.x != pu.x) return (pw.x > pu.x) == (pa.x > pu.x) && pa.x != pu.x;
                return (pw.y > pu.y) == (pa.y > pu.y) && pa.y != pu.y;
            }

            /// <summary> for tests &amp; profiling: crossing calls, exact BigInteger fallbacks, and flag to force the exact path </summary>
            internal long WorkIntersectionCalls, WorkIntersectionFallbacks;
            internal bool ForceIntersectionFallback, DisableCrossHintForTests;
            internal uint WalkStateSeedForTests;

            /// <summary> the piece crosses the constrained edge of half-edge h: split both at the rounded crossing </summary>
            ConstrainedTriangulation2Result Cross(Piece piece, int h, Stack<Piece> pending)
            {
                ++nodingCrosses;
                nodingConsecutiveSplits = 0;
                int u = piece.U, w = piece.W, r = k.V[h], l = k.V[Next(h)];
                ++WorkIntersectionCalls;
                Vector2d pa = k.Point(u), pb = k.Point(w), pc = k.Point(r), pd = k.Point(l);
                Vector2d x;
                if (ForceIntersectionFallback || !TryIntersectionFast(pa, pb, pc, pd, out x)) {
                    ++WorkIntersectionFallbacks;
                    x = IntersectionExact(pa, pb, pc, pd);
                }
                if (!resolve) return Fail(Triangulation2FailureKind.CrossingConstraints, x, "constraints cross and ResolveCrossings is off");
                var other = k.Sources[k.Seg[h]];
                int before = k.VertexCount, p;
                // At a vertex with very many edges x splits r-l where it is, and both halves stay constrained. Taking the constraint off
                // first and recovering the halves afterwards costs as many flips and crossed edges as r-l is non-Delaunay: n of each
                // for each of n lines from one point that another segment crosses (#4141). Elsewhere that costs little, and the old
                // way is kept: with vertices within the tolerance of a half, the two ways can end in different meshes
                bool inPlace = !UnconstrainBeforeSplitForTests && (k.IsHub(r) || k.IsHub(l))
                    && k.CanSplitEdgeAt(h, x.x, x.y) && ClearOfTheLine(h, r, l) && NearVertexInTriangle(x, h / 3, piece, other) < 0;
                if (inPlace) {
                    p = k.InsertPointLocated(x.x, x.y, h / 3, h);
                    ++CrossingsSplitInPlaceOnThisThread;
                } else {
                    other = k.UnconstrainSlice(h);
                    // without its constraint the edge r-l may not be Delaunay: restore that before inserting, since Lawson's insertion
                    // assumes a constrained Delaunay triangulation (review of M2: a non-Delaunay edge survived otherwise)
                    k.RestoreDelaunayEdge(h);
                    // Locate x once starting from the triangle h / 3 just unconstrained, canonicalizing interior shared edges to
                    // min(e, H[e]) so neither NearVertexInTriangle nor SplitEdge depends on hint or walkState (owner decision 2026-12-07).
                    int startHint = DisableCrossHintForTests ? -1 : h / 3;
                    int located = k.LocatePointFromCanonical(x.x, x.y, startHint, out int exact, out int onEdge);
                    // a vertex within the tolerance of the crossing and of every source of both pieces takes its place (O11): three segments
                    // through one point that is not a double would otherwise leave a triangle a few ulps wide (found with M3)
                    p = exact >= 0 ? exact : NearVertexInTriangle(x, located, piece, other);
                    if (p < 0) p = k.InsertPointLocated(x.x, x.y, located, onEdge);
                }
                if (k.VertexCount > before) SetCrossingHeight(p, piece, other);
                if (other.Count == 1) {
                    int o0 = other[0];
                    pending.Push(new Piece { U = r, W = p, SingleSource = o0 });
                    pending.Push(new Piece { U = p, W = l, SingleSource = o0 });
                } else {
                    var otherList = other.ToList();
                    pending.Push(new Piece { U = r, W = p, Sources = otherList });
                    pending.Push(new Piece { U = p, W = l, Sources = CopyList(otherList) });
                }
                if (piece.Sources == null) {
                    pending.Push(new Piece { U = p, W = w, SingleSource = piece.SingleSource });
                    pending.Push(new Piece { U = u, W = p, SingleSource = piece.SingleSource });
                } else {
                    pending.Push(new Piece { U = p, W = w, Sources = piece.Sources });
                    pending.Push(new Piece { U = u, W = p, Sources = CopyList(piece.Sources) });
                }
                return null;
            }

            /// <summary>
            /// both vertices across the edge h = r-l (no ghosts: <see cref="DelaunayKernel2.CanSplitEdgeAt"/>) are far from its line: nothing lies along the edge within reach of the tolerance,
            /// which then has no part in how the crossing is inserted
            /// </summary>
            bool ClearOfTheLine(int h, int r, int l)
            {
                var pr = k.Pts[r]; var pl = k.Pts[l];
                double dx = Scaled(pl.x - pr.x), dy = Scaled(pl.y - pr.y), limit = 1024 * scaledTolerance;
                for (int side = 0; side < 2; ++side) {
                    int apex = k.V[Next(Next(side == 0 ? h : k.H[h]))];
                    var pa = k.Pts[apex];
                    double c = dx * Scaled(pa.y - pr.y) - dy * Scaled(pa.x - pr.x);
                    if (c * c <= limit * limit * (dx * dx + dy * dy)) return false;
                }
                return true;
            }

            /// <summary> tests only: take the constraint off every crossed edge before the crossing is inserted </summary>
            [ThreadStatic] internal static bool UnconstrainBeforeSplitForTests;
            /// <summary> for tests: the crossed edges this thread has split in place </summary>
            [ThreadStatic] internal static long CrossingsSplitInPlaceOnThisThread;

            int NearVertexInTriangle(Vector2d x, int t, Piece piece, DelaunayKernel2.ConstraintSourceSlice c)
            {
                if (!(scaledTolerance > 0)) return -1;
                double tol2 = scaledTolerance * scaledTolerance;
                int best = -1; double bestD = double.MaxValue;
                // the corners of the containing triangle and of its neighbours (t checked first to match exact tie-break order)
                for (int pass = 0; pass < 4; ++pass) {
                    int s0 = pass == 0 ? t : k.H[3 * t + (pass - 1)] / 3;
                    for (int i = 0; i < 3; ++i) {
                        int v = k.V[3 * s0 + i];
                        if (v == k.Infinite) continue;
                        var pv = k.Pts[v];
                        double vx = pv.x, vy = pv.y;
                        double dx = Scaled(vx - x.x), dy = Scaled(vy - x.y), d = dx * dx + dy * dy;
                        if (d > tol2 || d >= bestD) continue;
                        bool all = true;
                        if (piece.Sources == null) {
                            sources.GetCoords(piece.SingleSource, out double ax, out double ay, out double bx, out double by);
                            if (ScaledDist2(vx, vy, ax, ay, bx, by, out _) > tol2) all = false;
                        } else {
                            var a = piece.Sources;
                            for (int ai = 0; ai < a.Count; ++ai) {
                                sources.GetCoords(a[ai], out double ax, out double ay, out double bx, out double by);
                                if (ScaledDist2(vx, vy, ax, ay, bx, by, out _) > tol2) { all = false; break; }
                            }
                        }
                        if (all) {
                            int cc = c.Count;
                            for (int ci = 0; ci < cc; ++ci) {
                                sources.GetCoords(c[ci], out double ax, out double ay, out double bx, out double by);
                                if (ScaledDist2(vx, vy, ax, ay, bx, by, out _) > tol2) { all = false; break; }
                            }
                        }
                        if (all) { best = v; bestD = d; }
                    }
                }
                return best;
            }

            /// <summary>
            /// The crossing of segments a-b and c-d (not parallel), computed exactly and rounded to a double point.
            /// Uses a certified double-word filter (<see cref="TryIntersectionFast"/>; docs/internal/design/CDT_M2_INTERSECTION_FILTER.md)
            /// and falls back to <see cref="IntersectionExact"/> (<see cref="BigInteger"/> + <see cref="RatioToDouble"/>) whenever
            /// the rounding cannot be certified. Output is bit-identical to <see cref="IntersectionExact"/> on every input.
            /// </summary>
            internal static Vector2d Intersection(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
            {
                return TryIntersectionFast(a, b, c, d, out Vector2d fast) ? fast : IntersectionExact(a, b, c, d);
            }

            /// <summary>
            /// Certified double-word fast path for <see cref="Intersection"/> (no FMA, no float, zero allocations).
            /// Returns true only when both coordinates are certified by <see cref="DoubleWord.RoundsTo"/> to equal
            /// <see cref="RatioToDouble"/> bit-for-bit (docs/internal/design/CDT_M2_INTERSECTION_FILTER.md).
            /// </summary>
            internal static bool TryIntersectionFast(Vector2d a, Vector2d b, Vector2d c, Vector2d d, out Vector2d result)
            {
                DoubleWord abx = DoubleWord.Diff(b.x, a.x);
                DoubleWord aby = DoubleWord.Diff(b.y, a.y);
                DoubleWord cdx = DoubleWord.Diff(d.x, c.x);
                DoubleWord cdy = DoubleWord.Diff(d.y, c.y);
                DoubleWord den = abx * cdy - aby * cdx;
                DoubleWord acx = DoubleWord.Diff(c.x, a.x);
                DoubleWord acy = DoubleWord.Diff(c.y, a.y);
                DoubleWord num = acx * cdy - acy * cdx;
                DoubleWord t = DoubleWord.Div(num, den);
                if (!t.IsValid) { result = default(Vector2d); return false; }
                DoubleWord x = DoubleWord.Of(a.x) + t * abx;
                DoubleWord y = DoubleWord.Of(a.y) + t * aby;
                if (x.RoundsTo(out double rx) && y.RoundsTo(out double ry)) {
                    result = new Vector2d(rx, ry);
                    return true;
                }
                result = default(Vector2d);
                return false;
            }

            /// <summary>
            /// Exact BigInteger fallback for <see cref="Intersection"/>: every double is an integer times a power of two,
            /// so with a common exponent the crossing is a ratio of integers rounded via <see cref="RatioToDouble"/>.
            /// </summary>
            internal static Vector2d IntersectionExact(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
            {
                ExactPoint3.Decompose(a.x, out var m0, out int e0);
                ExactPoint3.Decompose(a.y, out var m1, out int e1);
                ExactPoint3.Decompose(b.x, out var m2, out int e2);
                ExactPoint3.Decompose(b.y, out var m3, out int e3);
                ExactPoint3.Decompose(c.x, out var m4, out int e4);
                ExactPoint3.Decompose(c.y, out var m5, out int e5);
                ExactPoint3.Decompose(d.x, out var m6, out int e6);
                ExactPoint3.Decompose(d.y, out var m7, out int e7);
                int emin = int.MaxValue;
                if (!m0.IsZero && e0 < emin) emin = e0;
                if (!m1.IsZero && e1 < emin) emin = e1;
                if (!m2.IsZero && e2 < emin) emin = e2;
                if (!m3.IsZero && e3 < emin) emin = e3;
                if (!m4.IsZero && e4 < emin) emin = e4;
                if (!m5.IsZero && e5 < emin) emin = e5;
                if (!m6.IsZero && e6 < emin) emin = e6;
                if (!m7.IsZero && e7 < emin) emin = e7;
                if (emin == int.MaxValue) emin = 0;
                BigInteger ax = m0.IsZero ? BigInteger.Zero : m0 << (e0 - emin);
                BigInteger ay = m1.IsZero ? BigInteger.Zero : m1 << (e1 - emin);
                BigInteger bx = m2.IsZero ? BigInteger.Zero : m2 << (e2 - emin);
                BigInteger by = m3.IsZero ? BigInteger.Zero : m3 << (e3 - emin);
                BigInteger cx = m4.IsZero ? BigInteger.Zero : m4 << (e4 - emin);
                BigInteger cy = m5.IsZero ? BigInteger.Zero : m5 << (e5 - emin);
                BigInteger dx = m6.IsZero ? BigInteger.Zero : m6 << (e6 - emin);
                BigInteger dy = m7.IsZero ? BigInteger.Zero : m7 << (e7 - emin);
                // t = cross(c - a, d - c) / cross(b - a, d - c)
                BigInteger den = (bx - ax) * (dy - cy) - (by - ay) * (dx - cx);
                BigInteger num = (cx - ax) * (dy - cy) - (cy - ay) * (dx - cx);
                if (den.Sign < 0) { den = -den; num = -num; }
                BigInteger xn = ax * den + num * (bx - ax), yn = ay * den + num * (by - ay);
                return new Vector2d(RatioToDouble(xn, den, emin), RatioToDouble(yn, den, emin));
            }

            /// <summary>
            /// num / den * 2^scale (den > 0) rounded to nearest, ties to even, in integer arithmetic only: no conversion of a large
            /// BigInteger to double, whose rounding may differ between runtimes. Below the normal range a second rounding to the
            /// subnormal grid follows: the result is then within one unit in the last place, not always the nearest.
            /// </summary>
            internal static double RatioToDouble(BigInteger num, BigInteger den, int scale)
            {
                if (num.IsZero) return 0;
                bool negative = num.Sign < 0;
                if (negative) num = -num;
                long shift = 55 - (ExactPoint3.BitLength(num) - ExactPoint3.BitLength(den));
                BigInteger q = shift >= 0 ? BigInteger.DivRem(num << (int)shift, den, out BigInteger rem) : BigInteger.DivRem(num, den << (int)-shift, out rem);
                // q has 55 or 56 bits; keep 53, round with the dropped bits and the remainder as sticky
                int drop = (int)ExactPoint3.BitLength(q) - 53;
                BigInteger kept = q >> drop, dropped = q - (kept << drop), half = BigInteger.One << (drop - 1);
                int c = dropped.CompareTo(half);
                if (c > 0 || (c == 0 && !rem.IsZero) || (c == 0 && !kept.IsEven)) kept += 1;
                double mantissa = (double)(long)kept;   // exact: at most 2^53
                double r = ExactPoint3.ScaleB(mantissa, (int)(scale - shift + drop));
                return negative ? -r : r;
            }

            sealed class IntArrayComparer : IEqualityComparer<int[]>
            {
                internal static readonly IntArrayComparer Instance = new IntArrayComparer();
                public bool Equals(int[] a, int[] b)
                {
                    if (ReferenceEquals(a, b)) return true;
                    if (a == null || b == null || a.Length != b.Length) return false;
                    for (int i = 0; i < a.Length; ++i) if (a[i] != b[i]) return false;
                    return true;
                }
                public int GetHashCode(int[] a)
                {
                    if (a == null) return 0;
                    unchecked {
                        uint h = 2166136261u;
                        for (int i = 0; i < a.Length; ++i) h = (h ^ (uint)a[i]) * 16777619u;
                        return (int)h;
                    }
                }
            }
        }
    }
}
