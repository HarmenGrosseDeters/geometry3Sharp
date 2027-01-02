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
    // the domain of the refinement: hull, carving, region tags and dropped input
    public sealed partial class QualityMesh2
    {
        internal sealed partial class Refiner
        {
            static int Next(int e) => e % 3 == 2 ? e - 2 : e + 1;
            static long Key(int a, int c) => a < c ? ((long)a << 32) | (uint)c : ((long)c << 32) | (uint)a;

            /// <summary> vertex v lies on a hull chain: one of its constrained edges carries a hull source </summary>
            bool OnHullChain(int v)
            {
                foreach (int e in k.Star(v)) {
                    if (k.Seg[e] < 0) continue;
                    foreach (int src in k.Sources[k.Seg[e]]) if (b.sources[src].Hull) return true;
                }
                return false;
            }

            bool InDomain(int t) => k.Tag[t] >= 0 && !k.IsGhost(t);

            /// <summary> per vertex: in a triangle of the domain </summary>
            bool[] DomainVertices()
            {
                var result = new bool[k.VertexCount];
                for (int t = 0; t < k.TriangleSlots; ++t)
                    if (InDomain(t)) for (int j = 0; j < 3; ++j) result[k.V[3 * t + j]] = true;
                return result;
            }

            /// <summary>
            /// No silent deletion: a part of the domain narrower than the automatic tolerance can vanish in refinement (a sliver tail of a
            /// hull domain whose sides merged: the hull flood or the carve takes its triangles, and its input points and segments end up in
            /// no triangle; the oracle excuses a part whose twice area is at most tube times perimeter, OracleReport.VanishedPoints /
            /// VanishedSegments). Reported here: the input points in the domain before refinement and in no triangle after it, and the
            /// input segments with such an end point (a segment that only crosses a vanished part and keeps both ends is not named). The
            /// mesh is unchanged. (Off the snap grid; on it, the
            /// "snap grid:" diagnostics report collapsed and pinched parts.)
            /// </summary>
            void ReportDropped(bool[] domainBefore)
            {
                var domainAfter = DomainVertices();
                var points = new List<int>();
                for (int i = 0; i < b.n; ++i) {
                    int v = b.KV(i);
                    if (v < domainBefore.Length && domainBefore[v] && !domainAfter[v]) points.Add(i);
                }
                var droppedPoint = new HashSet<int>(points);
                var segments = new List<int>();
                var input = b.input.Segments ?? new List<Mesh2Segment>();
                for (int si = 0; si < input.Count; ++si) {
                    if (droppedPoint.Contains(input[si].A) || droppedPoint.Contains(input[si].B))
                        segments.Add(si);
                }
                if (points.Count == 0 && segments.Count == 0) return;
                b.DroppedInputPoints = points.ToArray();
                b.DroppedInputSegments = segments.ToArray();
                string List(List<int> ids) => ids.Count <= 20 ? string.Join(", ", ids) : string.Join(", ", ids.Take(20)) + ", ...";
                b.diagnostics.Add(points.Count + " input points are in no triangle (and " + segments.Count + " input segments end at one): their part of the domain is "
                    + "narrower than the automatic tolerance and vanished in refinement (points " + List(points) + "; segments " + List(segments) + ")");
            }

            /// <summary>
            /// the input segments (no ring, no hull source) with a constrained edge that has no domain triangle on either side and lies on
            /// the domain's boundary (the edge also carries a ring or hull source): a part that collapsed onto its boundary. A free
            /// segment outside the domain shares no edge with the boundary along that piece and does not count.
            /// </summary>
            HashSet<int> SegmentsWithoutArea()
            {
                var result = new HashSet<int>();
                int domainRings = b.outerRings + b.holeRings;
                for (int e = 0; e < 3 * k.TriangleSlots; ++e) {
                    int f = k.H[e];
                    if (f < e || k.Seg[e] < 0 || InDomain(e / 3) || InDomain(f / 3)) continue;
                    var srcs = k.Sources[k.Seg[e]];
                    if (!srcs.Any(src => b.sources[src].Hull || b.sources[src].Ring >= 0 && b.sources[src].Ring < domainRings)) continue;
                    foreach (int src in srcs) if (b.sources[src].Ring < 0 && !b.sources[src].Hull) result.Add(src);
                }
                return result;
            }

            /// <summary> test hook: constraints lifted and vertices deleted by carves, summed over runs on this thread </summary>
            [ThreadStatic] internal static long LiftedForTests, CarvedForTests;

            /// <summary>
            /// Removes what lies outside the domain before refinement (spec Q7: a hole removes everything inside its ring; O2: the
            /// output's triangles are judged against the output's vertices). A constraint with the outside on both
            /// sides is lifted if it is a piece of free segments (rings stay), and the triangulation made constrained Delaunay again across
            /// it; then every made vertex (a crossing, a hot pixel centre that snap rounding added) whose triangles all lie outside is
            /// deleted. Input points stay. Left in place, such content
            /// was split by the conforming queue, encroached on the domain's segments and blocked split points on the grid (T15),
            /// though nothing of it reaches the output.
            /// </summary>
            void CarveOutside()
            {
                var lifted = new List<long>();
                for (int e = 0; e < 3 * k.TriangleSlots; ++e) {
                    int f = k.H[e];
                    if (f < e || k.Seg[e] < 0) continue;
                    int t = e / 3, u = f / 3;
                    if (k.IsGhost(t) || k.IsGhost(u) || k.Tag[t] >= 0 || k.Tag[u] >= 0) continue;
                    // only pieces of free segments: a ring's edges stay, also where both sides are outside (a hole reaching beyond the
                    // outer ring, D5), so that ring parity (InsideFromScratch, the tag check) still sees every ring
                    if (k.Sources[k.Seg[e]].Any(src => b.sources[src].Ring >= 0)) continue;
                    k.UnconstrainSlice(e);
                    lifted.Add(Key(k.V[e], k.V[Next(e)]));
                }
                if (lifted.Count == 0) return;
                LiftedForTests += lifted.Count;
                k.RestoreDelaunay(lifted);
                // made vertices: those of the constrained phase, and on the grid the hot pixel centres snap rounding appended (input
                // points stay); DeleteVertex refuses a vertex on a constraint, on the hull, or with a triangle inside the domain
                int firstMadeInput = snap?.InputCount ?? int.MaxValue;
                for (int v = firstMadeInput == int.MaxValue ? k.N + 1 : 0; v < k.VertexCount; ++v)
                    if (v != k.Infinite && OutsideOnly(v) && k.DeleteVertex(v, firstMadeInput)) ++CarvedForTests;
            }

            bool OutsideOnly(int v)
            {
                bool any = false;
                foreach (int e in k.Star(v)) {
                    int t = e / 3;
                    if (k.IsGhost(t) || k.Tag[t] >= 0) return false;
                    any = true;
                }
                return any;
            }

            bool HasRegionArea()
            {
                foreach (var r in b.input.Regions ?? new List<Mesh2Region>()) if (r != null && r.MaxArea != null) return true;
                return false;
            }

            /// <summary> Minimum exposed-edge length-to-altitude ratio for peeling an exterior hull-strip triangle on retry after PointLimit (decision D13). </summary>
            internal const int HullSliverRatio = 2000;

            bool AllHullSources(int e)
            {
                int c = k.Seg[e];
                if (c < 0) return false;
                var srcs = k.Sources[c];
                if (srcs.Count == 0) return false;
                var items = b.sources.Items;
                for (int i = 0; i < srcs.Count; ++i)
                    if (!items[srcs[i]].Hull) return false;
                return true;
            }

            static void DecomposeTriangle(Vector2d u, Vector2d w, Vector2d v,
                out BigInteger bx, out BigInteger by, out BigInteger cx, out BigInteger cy, out int emin)
            {
                ExactPoint3.Decompose(u.x, out BigInteger m0, out int e0);
                ExactPoint3.Decompose(u.y, out BigInteger m1, out int e1);
                ExactPoint3.Decompose(w.x, out BigInteger m2, out int e2);
                ExactPoint3.Decompose(w.y, out BigInteger m3, out int e3);
                ExactPoint3.Decompose(v.x, out BigInteger m4, out int e4);
                ExactPoint3.Decompose(v.y, out BigInteger m5, out int e5);
                emin = int.MaxValue;
                if (!m0.IsZero && e0 < emin) emin = e0;
                if (!m1.IsZero && e1 < emin) emin = e1;
                if (!m2.IsZero && e2 < emin) emin = e2;
                if (!m3.IsZero && e3 < emin) emin = e3;
                if (!m4.IsZero && e4 < emin) emin = e4;
                if (!m5.IsZero && e5 < emin) emin = e5;
                if (emin == int.MaxValue) { bx = by = cx = cy = BigInteger.Zero; emin = 0; return; }
                BigInteger ux = m0.IsZero ? BigInteger.Zero : m0 << (e0 - emin);
                BigInteger uy = m1.IsZero ? BigInteger.Zero : m1 << (e1 - emin);
                BigInteger wx = m2.IsZero ? BigInteger.Zero : m2 << (e2 - emin);
                BigInteger wy = m3.IsZero ? BigInteger.Zero : m3 << (e3 - emin);
                BigInteger vx = m4.IsZero ? BigInteger.Zero : m4 << (e4 - emin);
                BigInteger vy = m5.IsZero ? BigInteger.Zero : m5 << (e5 - emin);
                bx = wx - ux; by = wy - uy;
                cx = vx - ux; cy = vy - uy;
            }

            static void AddExactTriangleArea2(Vector2d u, Vector2d w, Vector2d v, ref BigInteger sum2, ref int sumExp)
            {
                DecomposeTriangle(u, w, v, out BigInteger bx, out BigInteger by, out BigInteger cx, out BigInteger cy, out int emin);
                BigInteger det = bx * cy - by * cx;
                if (det.Sign <= 0) return;
                int exp2 = 2 * emin;
                if (sum2.IsZero) {
                    sum2 = det;
                    sumExp = exp2;
                } else if (exp2 >= sumExp) {
                    sum2 += det << (exp2 - sumExp);
                } else {
                    sum2 = (sum2 << (sumExp - exp2)) + det;
                    sumExp = exp2;
                }
            }

            /// <summary>
            /// Exact, <c>2^k</c>-scale-invariant test for whether counter-clockwise triangle <c>(u, w, v)</c> with exposed outer base
            /// <c>u -&gt; w</c> is a hull strip sliver: the perpendicular foot of <c>v</c> lies on the closed segment <c>[u, w]</c>
            /// and <c>|w - u| / h &gt;= HullSliverRatio</c>, i.e. <c>|w - u|^2 &gt;= HullSliverRatio * ((w - u) x (v - u))</c> with
            /// strictly positive area. Fast floating-point filter with a conservative <c>2^-40</c> margin, then exact <see cref="BigInteger"/>.
            /// </summary>
            internal static bool IsHullSliver(Vector2d u, Vector2d w, Vector2d v)
            {
                if (DotSign(v, w, u) < 0 || DotSign(v, u, w) < 0) return false;
                double dx = w.x - u.x, dy = w.y - u.y, vx = v.x - u.x, vy = v.y - u.y;
                double maxAbs = Math.Max(Math.Max(Math.Abs(dx), Math.Abs(dy)), Math.Max(Math.Abs(vx), Math.Abs(vy)));
                if (maxAbs < 1e68) {
                    double lhs = dx * dx + dy * dy;
                    double p1 = dx * vy, p2 = dy * vx;
                    double det = p1 - p2;
                    double detMag = Math.Abs(p1) + Math.Abs(p2);
                    double rhs = HullSliverRatio * det;
                    double scale = lhs + HullSliverRatio * detMag;
                    if (scale > 1e-280 && Math.Abs(lhs - rhs) > scale * (1.0 / (1L << 40)) && det > detMag * (1.0 / (1L << 40)))
                        return lhs > rhs;
                }
                DecomposeTriangle(u, w, v, out BigInteger bx, out BigInteger by, out BigInteger cx, out BigInteger cy, out _);
                BigInteger detExact = bx * cy - by * cx;
                if (detExact.Sign <= 0) return false;
                BigInteger len2Exact = bx * bx + by * by;
                return len2Exact >= (BigInteger)HullSliverRatio * detExact;
            }

            void PeelHullSlivers(bool fromClassify, out bool[] peeled, out int peeledCount, out double peeledArea)
            {
                peeled = null;
                peeledCount = 0;
                peeledArea = 0;
                bool hasRealConstraint = false;
                for (int e = 0; e < 3 * k.TriangleSlots; ++e) {
                    if (k.Seg[e] >= 0 && (!fromClassify || !AllHullSources(e))) { hasRealConstraint = true; break; }
                }
                if (!hasRealConstraint) return;

                var domDeg = new int[k.VertexCount];
                for (int t = 0; t < k.TriangleSlots; ++t) {
                    if (!InDomain(t)) continue;
                    ++domDeg[k.V[3 * t]]; ++domDeg[k.V[3 * t + 1]]; ++domDeg[k.V[3 * t + 2]];
                }
                bool[] outsideFromGhost = null;
                if (fromClassify) {
                    outsideFromGhost = new bool[k.TriangleSlots];
                    var ogq = new Queue<int>();
                    for (int t = 0; t < k.TriangleSlots; ++t) {
                        if (k.IsGhost(t)) { outsideFromGhost[t] = true; ogq.Enqueue(t); }
                    }
                    while (ogq.Count > 0) {
                        int t = ogq.Dequeue();
                        for (int j = 0; j < 3; ++j) {
                            int e = 3 * t + j;
                            if (k.Seg[e] >= 0 && (!AllHullSources(e) || Locked(e))) continue;
                            int t2 = k.H[e] / 3;
                            if (outsideFromGhost[t2] || InDomain(t2)) continue;
                            outsideFromGhost[t2] = true;
                            ogq.Enqueue(t2);
                        }
                    }
                }

                var pq = new Queue<(int e, int hu, int hw)>();
                for (int t = 0; t < k.TriangleSlots; ++t) {
                    if (!InDomain(t)) continue;
                    for (int j = 0; j < 3; ++j) {
                        int e = 3 * t + j;
                        int nb = k.H[e] / 3;
                        if (fromClassify) {
                            if (outsideFromGhost[nb] && (k.Seg[e] < 0 || (AllHullSources(e) && !Locked(e)))) pq.Enqueue((e, k.V[e], k.V[Next(e)]));
                        } else {
                            if (k.Seg[e] < 0 && k.IsGhost(nb)) pq.Enqueue((e, k.V[e], k.V[Next(e)]));
                        }
                    }
                }
                if (pq.Count == 0) return;

                peeled = new bool[k.TriangleSlots];
                BigInteger area2Num = BigInteger.Zero;
                int area2Exp = 0;
                while (pq.Count > 0) {
                    var (e, hu, hw) = pq.Dequeue();
                    int t = e / 3;
                    if (!InDomain(t)) continue;
                    if (fromClassify) {
                        if (k.Seg[e] >= 0 && (!AllHullSources(e) || Locked(e))) continue;
                    } else {
                        if (k.Seg[e] >= 0) continue;
                    }
                    int nb = k.H[e] / 3;
                    if (fromClassify) {
                        if (!outsideFromGhost[nb] && !peeled[nb]) continue;
                    } else {
                        if (!k.IsGhost(nb) && !peeled[nb]) continue;
                    }
                    int u = k.V[e], w = k.V[Next(e)], v = k.V[Next(Next(e))];
                    // Never drop any input or crossing vertex from the domain
                    if (domDeg[u] <= 1 || domDeg[w] <= 1 || domDeg[v] <= 1) continue;
                    // Never leave an input segment without an adjacent domain triangle (protects open outlines)
                    int e1 = Next(e), e2 = Next(e1);
                    bool seg1 = k.Seg[e1] >= 0 && (!fromClassify || !AllHullSources(e1) || Locked(e1));
                    bool seg2 = k.Seg[e2] >= 0 && (!fromClassify || !AllHullSources(e2) || Locked(e2));
                    if (seg1 && !InDomain(k.H[e1] / 3)) continue;
                    if (seg2 && !InDomain(k.H[e2] / 3)) continue;
                    var pu = k.Point(u); var pw = k.Point(w); var pv = k.Point(v);
                    if (!IsHullSliver(pu, pw, pv)) continue;
                    if ((u != hu || w != hw) && !IsHullSliver(k.Point(hu), k.Point(hw), pv)) continue;

                    peeled[t] = true;
                    k.Tag[t] = -1;
                    ++peeledCount;
                    AddExactTriangleArea2(pu, pw, pv, ref area2Num, ref area2Exp);
                    --domDeg[u]; --domDeg[w]; --domDeg[v];
                    if (fromClassify) {
                        if (k.Seg[e] >= 0) k.UnconstrainSlice(e);
                        if (!seg1 && k.Seg[e1] >= 0 && !InDomain(k.H[e1] / 3)) k.UnconstrainSlice(e1);
                        if (!seg2 && k.Seg[e2] >= 0 && !InDomain(k.H[e2] / 3)) k.UnconstrainSlice(e2);
                    }
                    if (!seg1) { int f1 = k.H[e1]; if (InDomain(f1 / 3)) pq.Enqueue((f1, hu, hw)); }
                    if (!seg2) { int f2 = k.H[e2]; if (InDomain(f2 / 3)) pq.Enqueue((f2, hu, hw)); }
                }
                if (peeledCount > 0)
                    peeledArea = ConstrainedDelaunayMesh2.Builder.RatioToDouble(area2Num, BigInteger.One, area2Exp - 1);
            }

            /// <summary> without outer rings the hull is the boundary (D13): its edges become constraints, so it does not grow </summary>
            ConstrainedTriangulation2Result ConstrainHull()
            {
                bool fromClassify = b.ClassifyTriangle != null;
                if (b.outerRings > 0 || b.OuterRingsCollapsed) return null;
                if (fromClassify && !peelHullSlivers) return null;

                bool[] peeled = null;
                int peeledCount = 0;
                double peeledArea = 0;
                if (peelHullSlivers && !b.HullFromSegments) {
                    PeelHullSlivers(fromClassify, out peeled, out peeledCount, out peeledArea);
                    if (peeledCount == 0) return null;
                    b.PeeledHullTriangleCount = peeledCount;
                    b.PeeledHullArea = peeledArea;
                    b.diagnostics.Add(
                        "hull slivers peeled: " + peeledCount.ToString(System.Globalization.CultureInfo.InvariantCulture)
                        + " exterior triangle" + (peeledCount == 1 ? "" : "s")
                        + " (area " + peeledArea.ToString("R", System.Globalization.CultureInfo.InvariantCulture)
                        + ") removed before retry after hitting the Steiner limit; pass closed outlines as Mesh2Ring to avoid hull slivers");
                }

                var pieces = new List<ConstrainedDelaunayMesh2.Builder.Piece>();
                // (on the grid the hull edges came in as snapped segments, hull sources already: only the flood below)
                for (int t = 0; t < k.TriangleSlots && !b.HullFromSegments; ++t) {
                    bool isOut = peeledCount == 0 ? k.IsGhost(t) : (fromClassify ? peeled[t] : (k.IsGhost(t) || peeled[t]));
                    if (!isOut) continue;
                    for (int j = 0; j < 3; ++j) {
                        int e = 3 * t + j;
                        if (k.V[e] == k.Infinite || k.V[Next(e)] == k.Infinite || k.Seg[e] >= 0) continue;
                        if (peeledCount > 0 && !InDomain(k.H[e] / 3)) continue;
                        // each hull edge its own source with its coordinates, so that splits are computed on the original edge
                        // e runs along the ghost, the domain on its right: stored reversed, the domain is on the left of A -> B
                        int a0 = k.V[Next(e)], b0 = k.V[e];
                        var pa0 = k.Pts[a0]; var pb0 = k.Pts[b0];
                        b.sources.Add(new ConstrainedDelaunayMesh2.Source { Ring = -1, Hull = true, AX = pa0.x, AY = pa0.y, BX = pb0.x, BY = pb0.y, VA = a0, VB = b0, Input = -1 });
                        pieces.Add(new ConstrainedDelaunayMesh2.Builder.Piece { U = a0, W = b0, Sources = new List<int> { b.sources.Count - 1 } });
                    }
                }
                // through the builder's piece insertion: a vertex within the tolerance of a hull edge becomes a vertex of the boundary
                // (O11; a point a few ulps inside a hull edge would otherwise encroach it for ever)
                var pending = new Stack<ConstrainedDelaunayMesh2.Builder.Piece>();
                long guard = 0;
                foreach (var piece in pieces) {
                    pending.Push(piece);
                    while (pending.Count > 0) {
                        if (++guard > 100000 + 16L * pieces.Count) return b.Fail(Triangulation2FailureKind.NodingLimit, null, "the hull edges did not settle");
                        var failure = b.InsertPiece(pending.Pop(), pending);
                        if (failure != null) return failure;
                    }
                }
                // what lies between such a boundary chain and the old hull edge is outside: reachable from a ghost without crossing a constraint
                var queue = new Queue<int>();
                if (peeledCount > 0) {
                    var seenFlood = new bool[k.TriangleSlots];
                    for (int t = 0; t < k.TriangleSlots; ++t) {
                        if (k.IsGhost(t)) { seenFlood[t] = true; queue.Enqueue(t); }
                    }
                    while (queue.Count > 0) {
                        int t = queue.Dequeue();
                        for (int j = 0; j < 3; ++j) {
                            int e = 3 * t + j;
                            if (k.Seg[e] >= 0) continue;
                            int t2 = k.H[e] / 3;
                            if (seenFlood[t2]) continue;
                            seenFlood[t2] = true;
                            k.Tag[t2] = -1;
                            queue.Enqueue(t2);
                        }
                    }
                } else {
                    for (int t = 0; t < k.TriangleSlots; ++t) if (k.IsGhost(t)) queue.Enqueue(t);
                    while (queue.Count > 0) {
                        int t = queue.Dequeue();
                        for (int j = 0; j < 3; ++j) {
                            int e = 3 * t + j;
                            if (k.Seg[e] >= 0) continue;
                            int t2 = k.H[e] / 3;
                            if (k.IsGhost(t2) || k.Tag[t2] < 0) continue;
                            k.Tag[t2] = -1;
                            queue.Enqueue(t2);
                        }
                    }
                }
                return null;
            }

            /// <summary>
            /// the triangles of the domain, and the constrained edges that may be encroached: of the domain, and with Conforming of every
            /// triangle, since there a vertex anywhere encroaches (Encroached), and a constraint inside a hole that is encroached and left
            /// as it is hides a vertex across the hole from the domain's edges (found with the grid fuzz with holes: a segment inside a
            /// hole, between a hole edge and a vertex on the opposite hole edge, left the domain not Delaunay across the hole)
            /// </summary>
            void QueueAll()
            {
                for (int t = 0; t < k.TriangleSlots; ++t) {
                    if (InDomain(t)) triangles.Enqueue(t);
                    if (options.Conforming ? !k.IsGhost(t) : InDomain(t)) QueueEdges(t);
                }
            }

            void QueueEdges(int t)
            {
                for (int j = 0; j < 3; ++j) {
                    int e = 3 * t + j;
                    if (k.Seg[e] >= 0) segments.Enqueue(Key(k.V[e], k.V[Next(e)]));
                }
            }

            /// <summary> the piece a split lifted: its sources, its ends, and the tags on its left and right before the split </summary>
            struct LiftedPiece
            {
                internal List<int> Sources;
                internal Vector2d U, W;
                internal int Left, Right;
            }

            int TagOf(int t) => k.IsGhost(t) ? -1 : k.Tag[t];

            /// <summary> the tag the triangle of half-edge h takes from the lifted piece, if h lies on it; int.MinValue otherwise </summary>
            int TagFromPiece(int h, LiftedPiece? lifted)
            {
                if (lifted == null || k.Seg[h] < 0) return int.MinValue;
                var piece = lifted.Value;
                // only an edge with exactly the piece's sources: one that also carries another constraint (a split point that rounded
                // onto a constraint through the same end, at a tiny angle) closed the wedge between them, and its sides need not have
                // the tags the piece's sides had (found with the corpus run, earcut's water-huge)
                var own = k.Sources[k.Seg[h]];
                if (own.Count != piece.Sources.Count) return int.MinValue;
                foreach (int s in own) if (!piece.Sources.Contains(s)) return int.MinValue;
                // on the lifted piece: both ends between its ends (the pieces of a split lie on it, the other pieces of its source do not)
                // (in a scale by a power of two: the squares do not underflow at small magnitudes)
                var d0 = piece.W - piece.U;
                int ex = ScaleOf(d0.x, d0.y, 0, 0);
                var d = ScaleB(d0, -ex); double l2 = d.LengthSquared;
                var a = ScaleB(k.Point(k.V[h]) - piece.U, -ex); var c = ScaleB(k.Point(k.V[Next(h)]) - piece.U, -ex);
                double ta = a.Dot(d), tc = c.Dot(d);
                double slack = l2 * 1e-9;
                if (ta < -slack || tc < -slack || ta > l2 + slack || tc > l2 + slack) return int.MinValue;
                return (c - a).Dot(d) > 0 ? piece.Left : piece.Right;
            }

            /// <summary>
            /// tests only: after operations compare the tags with domain membership computed from scratch (slow). Per thread, so
            /// that a test switching it on does not reach meshers that other tests run in parallel (refinement runs on the calling thread)
            /// </summary>
            [ThreadStatic] internal static bool CheckTagsForTests;
            /// <summary> tests only: splits that rerouted a piece through a vertex already there (counted per thread) </summary>
            [ThreadStatic] internal static long ReroutesForTests;
            string lastOperation;
            long operations;

            // tests only: the check recomputes the domain from scratch, so it is quadratic in the number of operations when it runs after
            // each one. On meshes of this many triangles or more it runs after operations 1, 2, 4, 8, ... and at the end of refinement (a wrong tag that heals between two checks goes unseen there; smaller meshes are checked after every operation)
            const int DenseCheckBelowTriangles = 2000;

            void CheckTags()
            {
                ++operations;
                if (!CheckTagsForTests || (b.input.HoleSeeds?.Count ?? 0) > 0 || b.ClassifyTriangle != null) return;
                if (k.TriangleSlots >= DenseCheckBelowTriangles && (operations & (operations - 1)) != 0) return;
                CheckTagsNow();
            }

            void CheckTagsNow()
            {
                if (!CheckTagsForTests || (b.input.HoleSeeds?.Count ?? 0) > 0 || b.ClassifyTriangle != null) return;
                var inside = b.InsideFromScratch();
                // The rule "a ghost neighbour counts as outside" in Collect reads -1 and not the ghost's stored tag, because every ghost's tag
                // is -1; with that invariant the two are the same (so are ignoring the ghost, since the sliver is also tagged from the sides
                // of the lifted piece: both mutants survive the tag tests, evidence in the PR #447). A change that breaks it fails here.
                for (int t = 0; t < inside.Length; ++t)
                    if (k.IsGhost(t) && k.Tag[t] != -1)
                        throw new InvalidOperationException("tag of ghost triangle " + t + " is " + k.Tag[t] + ", not -1, after operation " + operations + ": " + lastOperation);
                for (int t = 0; t < inside.Length; ++t)
                    if (!k.IsGhost(t) && (k.Tag[t] >= 0) != inside[t])
                        throw new InvalidOperationException("tag of triangle " + t + " (" + string.Join(" ", new[] { k.V[3 * t], k.V[3 * t + 1], k.V[3 * t + 2] }.Select(q => q + "=(" + k.Pts[q].x.ToString("R") + ", " + k.Pts[q].y.ToString("R") + ")")) + ") is " + k.Tag[t]
                            + ", inside " + inside[t] + ", edges constrained " + k.Seg[3 * t] + " " + k.Seg[3 * t + 1] + " " + k.Seg[3 * t + 2]
                            + ", neighbour tags " + TagOf(k.H[3 * t] / 3) + " " + TagOf(k.H[3 * t + 1] / 3) + " " + TagOf(k.H[3 * t + 2] / 3)
                            + ", after operation " + operations + ": " + lastOperation);
            }

            int[] collectMark = new int[0], collectPrevTag = new int[0];
            int collectGen;
            readonly List<int> collectDirty = new List<int>();
            readonly Queue<int> collectQueue = new Queue<int>();

            /// <summary> after an insertion: the rewritten triangles may be bad, their constrained edges encroached </summary>
            void Collect(LiftedPiece? lifted = null)
            {
                // Tags change only across constraints. A split briefly lifts the constraint of the piece it splits, and the flips around
                // it may then cross the boundary, so the rewritten triangles take their tags anew: from the unchanged triangles they are
                // joined to by unconstrained edges (a breadth-first search into the rewritten region), and from the sides of the
                // pieces of the lifted piece, which keep the tags its sides had (a small hole or region enclosed by constraints has no
                // unchanged neighbour through an unconstrained edge; found by the review of M3). Any other rewritten triangle keeps its tag.
                int slots = k.TriangleSlots;
                if (collectMark.Length < slots) {
                    int cap = Math.Max(slots, 2 * collectMark.Length);
                    Array.Resize(ref collectMark, cap);
                    Array.Resize(ref collectPrevTag, cap);
                }
                int gen = NextGeneration(ref collectGen, collectMark);
                var dirty = collectDirty; dirty.Clear();
                var kDirty = k.Dirty;
                // (a slot a deletion freed after it was written is past the end now)
                for (int di = 0; di < kDirty.Count; ++di) {
                    int t = kDirty[di];
                    if (t >= slots || k.IsGhost(t) || collectMark[t] == gen) continue;
                    collectMark[t] = gen;
                    collectPrevTag[t] = k.Tag[t];
                    k.Tag[t] = int.MinValue;
                    dirty.Add(t);
                }
                var queue = collectQueue; queue.Clear();
                for (int di = 0; di < dirty.Count; ++di) {
                    int t = dirty[di];
                    for (int j = 0; j < 3; ++j) {
                        int e = 3 * t + j;
                        int fromPiece = TagFromPiece(e, lifted);
                        if (fromPiece != int.MinValue) {
                            if (k.Tag[t] == int.MinValue) { k.Tag[t] = fromPiece; queue.Enqueue(t); }
                            continue;
                        }
                        if (k.Seg[e] >= 0) continue;
                        int t2 = k.H[e] / 3;
                        if (k.Tag[t2] == int.MinValue) continue;
                        // a ghost counts as an unchanged neighbour outside: a sliver left between a rerouted boundary piece and the old,
                        // now unconstrained hull edge is outside the domain (found with M3, F-39)
                        int tag = k.IsGhost(t2) ? -1 : k.Tag[t2];
                        if (k.Tag[t] == int.MinValue) { k.Tag[t] = tag; queue.Enqueue(t); }
                    }
                }
                while (queue.Count > 0) {
                    int t = queue.Dequeue();
                    for (int j = 0; j < 3; ++j) {
                        int e = 3 * t + j;
                        if (k.Seg[e] >= 0) continue;
                        int t2 = k.H[e] / 3;
                        if (k.IsGhost(t2) || k.Tag[t2] != int.MinValue) continue;
                        k.Tag[t2] = k.Tag[t];
                        queue.Enqueue(t2);
                    }
                }
                for (int di = 0; di < dirty.Count; ++di) {
                    int t = dirty[di];
                    if (k.Tag[t] == int.MinValue) k.Tag[t] = collectPrevTag[t];
                }
                CheckTags();
                for (int di = 0; di < kDirty.Count; ++di) {
                    int t = kDirty[di];
                    if (t >= slots || k.IsGhost(t)) continue;
                    triangles.Enqueue(t);
                    QueueEdges(t);
                }
                kDirty.Clear();
            }
        }
    }
}
