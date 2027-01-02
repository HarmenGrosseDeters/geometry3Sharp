using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;

namespace Meshing2Acceptance
{
    public static partial class Oracle
    {
        sealed partial class Run
        {
            bool peeledHullActive;
            HashSet<long> peeledBoundaryEdges;
            List<(Pt a, Pt b)> peeledHullChords;

            /// <summary>
            /// Validates the peeled-hull report fields on <see cref="Mesh2Output"/>. Returns <c>true</c> iff peeling is active and
            /// permitted (M3, hull domain, off the snap grid, not at Steiner limit, with input constraints); when <c>false</c>, all
            /// existing strict coverage rules apply unchanged.
            /// </summary>
            bool CheckPeeledHullFlags()
            {
                if (o.PeeledHullTriangleCount < 0 || !Finite(o.PeeledHullArea) || o.PeeledHullArea < 0
                    || (o.PeeledHullTriangleCount == 0 && o.PeeledHullArea != 0)) {
                    r.Add(Violation.StatusInconsistent, "invalid peeled hull report: count " + o.PeeledHullTriangleCount + ", area " + o.PeeledHullArea);
                    return false;
                }
                if (o.PeeledHullTriangleCount == 0) return false;
                if (e.Milestone != Milestone.M3) {
                    r.Add(Violation.StatusInconsistent, "peeled hull triangles reported outside quality meshing");
                    return false;
                }
                if (!domain.IsHull) {
                    r.Add(Violation.StatusInconsistent, "peeled hull triangles reported on a domain with outer rings");
                    return false;
                }
                if (input.SnapTolerance > 0) {
                    r.Add(Violation.StatusInconsistent, "peeled hull triangles reported on a snap-grid run");
                    return false;
                }
                if (o.SteinerLimitReached) {
                    r.Add(Violation.StatusInconsistent, "peeled hull triangles reported together with SteinerLimitReached");
                    return false;
                }
                if (sources.Count == 0) {
                    r.Add(Violation.StatusInconsistent, "peeled hull triangles reported without input constraints");
                    return false;
                }
                return true;
            }

            readonly struct DirectedBoundaryEdge
            {
                public readonly int A, B;
                public DirectedBoundaryEdge(int a, int b) { A = a; B = b; }
            }

            readonly struct PocketEdge
            {
                public readonly int From, To;
                public readonly bool IsHullArc;
                /// <summary>Keys of the mesh boundary edges this edge stands for (more than one when refinement split it).</summary>
                public readonly long[] MeshEdgeKeys;
                public readonly int MeshA, MeshB;
                public PocketEdge(int from, int to, bool isHullArc, long[] meshEdgeKeys, int meshA, int meshB)
                {
                    From = from; To = to; IsHullArc = isHullArc; MeshEdgeKeys = meshEdgeKeys; MeshA = meshA; MeshB = meshB;
                }
            }

            /// <summary>An edge between two consecutive ORIGINAL vertices (input points or crossings) of an outer mesh boundary cycle.</summary>
            readonly struct OriginalEdge
            {
                public readonly int A, B;
                public readonly long[] Keys;
                public OriginalEdge(int a, int b, long[] keys) { A = a; B = b; Keys = keys; }
            }

            readonly struct HullEvent
            {
                public readonly Pt Point;
                public readonly int EdgeIndex;
                public readonly Q ParamT;
                public readonly int Delta; // +1 leaving hull into off-hull chain, -1 returning to hull
                public HullEvent(Pt point, int edgeIndex, Q paramT, int delta)
                {
                    Point = point; EdgeIndex = edgeIndex; ParamT = paramT; Delta = delta;
                }
            }

            static Q CrossVec(Pt o0, Pt a, Pt b)
                => (a.Qx - o0.Qx) * (b.Qy - o0.Qy) - (a.Qy - o0.Qy) * (b.Qx - o0.Qx);

            static Q DotVec(Pt o0, Pt a, Pt b)
                => (a.Qx - o0.Qx) * (b.Qx - o0.Qx) + (a.Qy - o0.Qy) * (b.Qy - o0.Qy);

            static bool ForwardDot(Pt sA, Pt sB, Pt pA, Pt pB)
                => ((pB.Qx - pA.Qx) * (sB.Qx - sA.Qx) + (pB.Qy - pA.Qy) * (sB.Qy - sA.Qy)).Sign > 0;

            /// <summary>
            /// Exact angular comparison of outgoing directions <paramref name="c1"/> and <paramref name="c2"/> around
            /// <paramref name="pivot"/> sweeping counter-clockwise (when <paramref name="ccw"/> is true) or clockwise (when false)
            /// starting from the reference direction <c>pivot -&gt; prev</c>. Returns negative if <paramref name="c1"/> comes first.
            /// </summary>
            static int CompareTurnOrder(Pt pivot, Pt prev, Pt c1, Pt c2, bool ccw)
            {
                int Half(Pt c)
                {
                    int cr = CrossVec(pivot, prev, c).Sign;
                    if (ccw) {
                        if (cr > 0) return 0;
                        if (cr < 0) return 1;
                        return DotVec(pivot, prev, c).Sign < 0 ? 0 : 1;
                    } else {
                        if (cr < 0) return 0;
                        if (cr > 0) return 1;
                        return DotVec(pivot, prev, c).Sign < 0 ? 0 : 1;
                    }
                }
                int h1 = Half(c1), h2 = Half(c2);
                if (h1 != h2) return h1.CompareTo(h2);
                int c12 = CrossVec(pivot, c1, c2).Sign;
                return ccw ? -c12 : c12;
            }

            static Q PolygonArea2(IReadOnlyList<Pt> poly)
            {
                if (poly.Count < 3) return Q.Zero;
                Pt o0 = poly[0];
                Q sum = Q.Zero;
                for (int i = 1; i + 1 < poly.Count; ++i)
                    sum += Exact.Area2(o0, poly[i], poly[i + 1]);
                return sum;
            }

            List<List<DirectedBoundaryEdge>> DecomposeMeshBoundaryCycles()
            {
                var outAdj = new Dictionary<int, List<int>>();
                var dirEdges = new List<DirectedBoundaryEdge>();
                foreach (var pair in edges) {
                    if (pair.Value.Count != 1) continue;
                    int a = pair.Value[0].a, b = pair.Value[0].b;
                    int idx = dirEdges.Count;
                    dirEdges.Add(new DirectedBoundaryEdge(a, b));
                    if (!outAdj.TryGetValue(a, out var list)) outAdj.Add(a, list = new List<int>());
                    list.Add(idx);
                }
                var used = new bool[dirEdges.Count];
                var cycles = new List<List<DirectedBoundaryEdge>>();
                for (int i = 0; i < dirEdges.Count; ++i) {
                    if (used[i]) continue;
                    var cycle = new List<DirectedBoundaryEdge>();
                    int cur = i;
                    while (!used[cur]) {
                        used[cur] = true;
                        var de = dirEdges[cur];
                        cycle.Add(de);
                        if (!outAdj.TryGetValue(de.B, out var outs)) break;
                        int next = -1;
                        for (int k = 0; k < outs.Count; ++k) {
                            int cand = outs[k];
                            if (next < 0) { next = cand; continue; }
                            // Mesh is on the LEFT of a->b; sweeping CCW from b->a traces the outside (right) face boundary cleanly across pinch vertices.
                            if (CompareTurnOrder(v[de.B], v[de.A], v[dirEdges[cand].B], v[dirEdges[next].B], ccw: true) < 0)
                                next = cand;
                        }
                        if (next < 0) break;
                        cur = next;
                    }
                    if (cycle.Count >= 3 && cycle[0].A == cycle[cycle.Count - 1].B)
                        cycles.Add(cycle);
                    else
                        r.Add(Violation.AreaMismatch, "mesh boundary edges did not close into valid cycles");
                }
                return cycles;
            }

            /// <summary>
            /// Canonical position <c>(edgeIndex, paramT)</c> of point <paramref name="p"/> along the CCW convex hull <paramref name="hull"/>,
            /// with <c>paramT in [0, 1)</c> (a projection at <c>t = 1</c> normalizes to <c>((edgeIndex + 1) % m, 0)</c>).
            /// </summary>
            static void LocateOnHull(Pt[] hull, Pt p, out int edgeIndex, out Q paramT)
            {
                int m = hull.Length;
                int bestEdge = 0;
                Q bestD2 = Exact.Dist2ToSegment(hull[0], hull[1 % m], p);
                for (int i = 1; i < m; ++i) {
                    Q d2 = Exact.Dist2ToSegment(hull[i], hull[(i + 1) % m], p);
                    if (d2 < bestD2) { bestD2 = d2; bestEdge = i; }
                }
                Pt ha = hull[bestEdge], hb = hull[(bestEdge + 1) % m];
                Q dx = hb.Qx - ha.Qx, dy = hb.Qy - ha.Qy;
                Q len2 = dx * dx + dy * dy;
                Q t = len2.Sign == 0 ? Q.Zero : ((p.Qx - ha.Qx) * dx + (p.Qy - ha.Qy) * dy) / len2;
                if (t.Sign <= 0) { edgeIndex = bestEdge; paramT = Q.Zero; }
                else if (t >= Q.One) { edgeIndex = (bestEdge + 1) % m; paramT = Q.Zero; }
                else { edgeIndex = bestEdge; paramT = t; }
            }

            static int CompareHullPosition(int e1, Q t1, int e2, Q t2)
            {
                int c = e1.CompareTo(e2);
                return c != 0 ? c : t1.CompareTo(t2);
            }

            /// <summary>
            /// Exact verification of peeled hull strips (decision D13): reconstructs the missing region <c>Hull \ Mesh</c>
            /// independently from the convex hull and the output mesh boundary, verifies that its area equals the reported
            /// <see cref="Mesh2Output.PeeledHullArea"/> (without widening the boundary tolerance), that every peeled pocket opens onto
            /// an uncovered stretch of the convex hull outside the shape, and that no input segment enters the interior of any pocket.
            /// </summary>
            void VerifyPeeledHull(Q perimeter)
            {
                peeledBoundaryEdges = new HashSet<long>(EdgeKeys.Instance);
                peeledHullChords = new List<(Pt, Pt)>();

                if (domain.Outers.Count != 1 || domain.Outers[0].Length < 3) {
                    r.Add(Violation.AreaMismatch, "peeled hull check requires a single non-degenerate convex hull outer ring");
                    return;
                }
                Pt[] hull = domain.Outers[0];
                int m = hull.Length;
                Q hullArea2 = PolygonArea2(hull);

                var cycles = DecomposeMeshBoundaryCycles();
                var outerCycles = new List<List<DirectedBoundaryEdge>>();
                Q outerCyclesArea2 = Q.Zero;
                foreach (var c in cycles) {
                    var poly = new Pt[c.Count];
                    for (int i = 0; i < c.Count; ++i) poly[i] = v[c[i].A];
                    Q a2 = PolygonArea2(poly);
                    if (a2.Sign > 0) {
                        outerCycles.Add(c);
                        outerCyclesArea2 += a2;
                    }
                }

                Q reported2 = Q.FromDouble(o.PeeledHullArea) * 2;
                Q ulpSlack = reported2 * new Q(1, BigInteger.One << 50) + SubnormalStep * 4;
                // Pinned rule: the reported area is the exact area of the peeled pockets (spanned by original vertices only),
                // rounded once to double, so only the rounding slack of that one conversion is allowed.
                // A crossing vertex of two input segments is stored rounded to a double, while the library's area uses the exact crossing:
                // every such ring vertex may move the twice-area by at most 2^-50 * max|coordinate| * (L1 perimeter of its ring). Rings
                // made of input points only get no such slack, so a 1e-9 relative error on a strip 2e-8 deep is still rejected.
                Q crossSlack2 = Q.Zero;
                bool ExactAreaMatches(Q actual2) => Q.Abs(actual2 - reported2) <= ulpSlack + crossSlack2;
                // Completeness cross-check, NOT the reported value: besides the verified pockets the mesh must miss no area, within
                // the tolerance the rule without peeling uses (moved points) or the tube of the hull, whichever is larger.
                Q hullMove2 = Q.Max(moved2, tube2);
                bool CompleteWithin(Q missing2, Q expected2)
                {
                    Q diff = Q.Abs(missing2 - expected2);
                    return diff * diff <= hullMove2 * perimeter * perimeter;
                }

                var distinctInputs = new HashSet<Pt>(inPts);

                var candidateSourcesGrid = !e.Reference ? (sourceGridForZones ?? (sourceGridForZones = new BoxGrid(sBox, sources.Count))) : null;

                // Reduce every outer mesh boundary cycle to its ORIGINAL vertices (input points, crossings of two input segments).
                // Steiner points between two original vertices must lie within the tube of the chord joining them.
                var originalCycles = new List<List<OriginalEdge>>();
                foreach (var c in outerCycles) {
                    var idx = new List<int>();
                    for (int i = 0; i < c.Count; ++i)
                        if (IsInputPoint(v[c[i].A]) || IsCrossingVertex(v[c[i].A], candidateSourcesGrid)) idx.Add(i);
                    if (idx.Count < 3) {
                        r.Add(Violation.AreaMismatch, "outer mesh component has fewer than 3 input or crossing points on its border");
                        continue;
                    }
                    var oc = new List<OriginalEdge>();
                    for (int q = 0; q < idx.Count; ++q) {
                        int i0 = idx[q], i1 = idx[(q + 1) % idx.Count];
                        int len = ((i1 - i0) % c.Count + c.Count) % c.Count;
                        if (len == 0) len = c.Count;
                        var keys = new long[len];
                        int a0 = c[i0].A, b0 = c[(i0 + len - 1) % c.Count].B;
                        for (int t = 0; t < len; ++t) {
                            var de = c[(i0 + t) % c.Count];
                            keys[t] = Key(de.A, de.B);
                            if (t > 0 && !Exact.Dist2ToSegmentAtMost(v[a0], v[b0], v[de.A], tube2))
                                r.Add(Violation.AreaMismatch, "border vertex " + v[de.A] + " is neither an input point, a crossing, nor on the chord between its neighbours");
                        }
                        oc.Add(new OriginalEdge(a0, b0, keys));
                    }
                    originalCycles.Add(oc);
                }

                // Collect off-hull boundary edges and build the directed pocket-boundary graph G
                // (reversed off-hull edges + uncovered CCW hull arcs; pocket interior lies on the LEFT of every edge in G).
                var nodeIds = new Dictionary<Pt, int>();
                var nodePts = new List<Pt>();
                int NodeOf(Pt p)
                {
                    if (!nodeIds.TryGetValue(p, out int id)) {
                        id = nodePts.Count;
                        nodePts.Add(p);
                        nodeIds.Add(p, id);
                    }
                    return id;
                }

                var graphEdges = new List<PocketEdge>();
                var events = new List<HullEvent>();
                int offHullCount = 0;   // mesh boundary edges off the hull

                foreach (var oc in originalCycles) {
                    int startIdx = -1;
                    for (int i = 0; i < oc.Count; ++i)
                        if (OnHullVertexOriginal(oc[i].A)) { startIdx = i; break; }
                    if (startIdx < 0) {
                        r.Add(Violation.AreaMismatch, "outer mesh component has no vertex on the convex hull");
                        continue;
                    }
                    for (int step = 0; step < oc.Count; ++step) {
                        var de = oc[(startIdx + step) % oc.Count];
                        if (OnHullEdgeForwardOriginal(de.A, de.B)) continue;
                        offHullCount += de.Keys.Length;
                        int nb = NodeOf(v[de.B]), na = NodeOf(v[de.A]);
                        if (nb != na)
                            graphEdges.Add(new PocketEdge(nb, na, isHullArc: false, meshEdgeKeys: de.Keys, meshA: de.A, meshB: de.B));
                        if (OnHullVertexOriginal(de.A)) {
                            LocateOnHull(hull, v[de.A], out int ei, out Q pt);
                            events.Add(new HullEvent(v[de.A], ei, pt, +1));
                        }
                        if (OnHullVertexOriginal(de.B)) {
                            LocateOnHull(hull, v[de.B], out int ei, out Q pt);
                            events.Add(new HullEvent(v[de.B], ei, pt, -1));
                        }
                    }
                }

                // Crossing vertices on the hull cannot be placed exactly (they are stored rounded), so a triangle between a hull edge and
                // such a vertex may be peeled without leaving a pocket the checker can see. Only these "ambiguous" vertices relax the
                // count (by at most one triangle each plus one per input point exactly on the hull edge) and the area (by at most
                // tube * perimeter each); without one the count and area are exact.
                int ambiguous = 0;
                for (int vi = 0; vi < v.Length; ++vi) {
                    if (IsInputPoint(v[vi]) || !OnHullPoint(v[vi])) continue;
                    if (IsCrossingVertex(v[vi], candidateSourcesGrid)) ++ambiguous;
                }
                int ambiguousCountSlack = 0;
                if (ambiguous > 0) {
                    ambiguousCountSlack = ambiguous;
                    foreach (var ip in distinctInputs) if (OnHullPointOriginal(ip)) ++ambiguousCountSlack;
                    crossSlack2 += new Q(ambiguous, BigInteger.One) * tube * perimeter;
                }
                string CountText(int expected) => "peeled pockets need " + expected + " triangles"
                    + (ambiguousCountSlack > 0 ? " (up to " + (expected + ambiguousCountSlack) + " with " + ambiguous + " rounded crossing vertex(es) on the hull)" : "")
                    + ", reported count is " + o.PeeledHullTriangleCount;
                bool CountMatches(int expected) => o.PeeledHullTriangleCount >= expected && o.PeeledHullTriangleCount <= expected + ambiguousCountSlack;

                Q missingOuterArea2 = hullArea2 - outerCyclesArea2;
                if (offHullCount == 0) {
                    // No visible pocket: nothing may be reported as peeled, except degenerate strips at rounded crossing vertices on the hull.
                    if (!CountMatches(0)) r.Add(Violation.AreaMismatch, CountText(0));
                    if (!ExactAreaMatches(Q.Zero)) r.Add(Violation.AreaMismatch, "no peeled pocket found, but the reported peeled twice-area is " + reported2);
                    if (!CompleteWithin(missingOuterArea2, Q.Zero))
                        r.Add(Violation.AreaMismatch, "peeled outer missing twice-area is " + missingOuterArea2 + " but no pocket was found");
                    return;
                }

                if (events.Count == 0 || (events.Count & 1) != 0) {
                    r.Add(Violation.AreaMismatch, "peeled boundary chains do not meet the convex hull cleanly (" + events.Count + " events)");
                    return;
                }

                // Order events CCW around the hull; at equal hull position, Arrive (-1) precedes Leave (+1).
                events.Sort((a, b) => {
                    int c = CompareHullPosition(a.EdgeIndex, a.ParamT, b.EdgeIndex, b.ParamT);
                    return c != 0 ? c : a.Delta.CompareTo(b.Delta);
                });

                int bal = 0, minBal = int.MaxValue, minIdx = -1;
                for (int i = 0; i < events.Count; ++i) {
                    bal += events[i].Delta;
                    if (bal < minBal) { minBal = bal; minIdx = i; }
                }
                if (bal != 0) {
                    r.Add(Violation.AreaMismatch, "unbalanced peeled hull leave/arrive events (" + bal + ")");
                    return;
                }

                void AddHullArc(HullEvent from, HullEvent to)
                {
                    Pt cur = from.Point;
                    int eA = from.EdgeIndex, eB = to.EdgeIndex;
                    Q tA = from.ParamT, tB = to.ParamT;
                    if (!(eA == eB && tA < tB)) {
                        int ci = (eA + 1) % m;
                        while (ci != eB) {
                            Pt corner = hull[ci];
                            if (!cur.Equals(corner)) {
                                graphEdges.Add(new PocketEdge(NodeOf(cur), NodeOf(corner), isHullArc: true, meshEdgeKeys: null, meshA: -1, meshB: -1));
                                cur = corner;
                            }
                            ci = (ci + 1) % m;
                        }
                        if (tB.Sign > 0) {
                            Pt corner = hull[eB];
                            if (!cur.Equals(corner) && !corner.Equals(to.Point)) {
                                graphEdges.Add(new PocketEdge(NodeOf(cur), NodeOf(corner), isHullArc: true, meshEdgeKeys: null, meshA: -1, meshB: -1));
                                cur = corner;
                            }
                        }
                    }
                    if (!cur.Equals(to.Point))
                        graphEdges.Add(new PocketEdge(NodeOf(cur), NodeOf(to.Point), isHullArc: true, meshEdgeKeys: null, meshA: -1, meshB: -1));
                }

                int startEv = (minIdx + 1) % events.Count;
                int depth = 0;
                HullEvent openStart = default;
                for (int step = 0; step < events.Count; ++step) {
                    var ev = events[(startEv + step) % events.Count];
                    if (ev.Delta > 0) {
                        if (depth != 0) {
                            r.Add(Violation.AreaMismatch, "peeled hull boundary intervals overlap on the convex hull");
                            return;
                        }
                        depth = 1;
                        openStart = ev;
                    } else {
                        if (depth != 1) {
                            r.Add(Violation.AreaMismatch, "peeled hull boundary intervals do not alternate on the convex hull");
                            return;
                        }
                        depth = 0;
                        AddHullArc(openStart, ev);
                    }
                }

                // Decompose G into simple CCW pocket cycles (sweeping CW from incoming direction keeps pocket interior on the LEFT).
                var gOut = new Dictionary<int, List<int>>();
                for (int i = 0; i < graphEdges.Count; ++i) {
                    int f = graphEdges[i].From;
                    if (!gOut.TryGetValue(f, out var list)) gOut.Add(f, list = new List<int>());
                    list.Add(i);
                }
                var gUsed = new bool[graphEdges.Count];
                Q verifiedPocketArea2 = Q.Zero;
                int expectedPeeledCount = 0;
                for (int i = 0; i < graphEdges.Count; ++i) {
                    if (gUsed[i]) continue;
                    var pocket = new List<PocketEdge>();
                    int cur = i;
                    while (!gUsed[cur]) {
                        gUsed[cur] = true;
                        var pe = graphEdges[cur];
                        pocket.Add(pe);
                        if (!gOut.TryGetValue(pe.To, out var outs)) break;
                        int next = -1;
                        for (int k = 0; k < outs.Count; ++k) {
                            int cand = outs[k];
                            if (next < 0) { next = cand; continue; }
                            if (CompareTurnOrder(nodePts[pe.To], nodePts[pe.From], nodePts[graphEdges[cand].To], nodePts[graphEdges[next].To], ccw: false) < 0)
                                next = cand;
                        }
                        if (next < 0) break;
                        cur = next;
                    }
                    if (pocket.Count < 3 || pocket[0].From != pocket[pocket.Count - 1].To) {
                        r.Add(Violation.AreaMismatch, "peeled missing region did not close into a valid polygon");
                        continue;
                    }
                    var ring = new Pt[pocket.Count];
                    for (int k = 0; k < pocket.Count; ++k) ring[k] = nodePts[pocket[k].From];
                    Q pArea2 = PolygonArea2(ring);
                    if (pArea2.Sign < 0) {
                        r.Add(Violation.AreaMismatch, "peeled pocket has negative signed area " + pArea2);
                        continue;
                    }
                    if (pArea2.Sign == 0) continue;

                    // 1. Pocket must open onto an uncovered stretch of the convex hull (not sealed off by input segments => lies outside the shape).
                    bool hasOpenHullArc = false;
                    for (int k = 0; k < pocket.Count; ++k) {
                        if (!pocket[k].IsHullArc) continue;
                        if (HullArcHasUncoveredStretch(nodePts[pocket[k].From], nodePts[pocket[k].To], candidateSourcesGrid)) {
                            hasOpenHullArc = true;
                            break;
                        }
                    }
                    if (!hasOpenHullArc) {
                        r.Add(Violation.AreaMismatch, "peeled region of twice-area " + pArea2 + " is sealed off by input segments and does not lie outside the shape");
                        continue;
                    }

                    // 2. Pocket must touch no input segment except along its border (no input segment enters its open interior).
                    if (!PocketFreeOfInteriorInputSegments(ring, candidateSourcesGrid, out int badSourceId, out Pt badPoint)) {
                        r.Add(Violation.AreaMismatch, "peeled region contains interior of input segment " + badSourceId + " at " + badPoint);
                        continue;
                    }

                    // 3. Independent proof that the pocket is a thin strip by the documented rule, from original vertices only.
                    if (!VerifyPocketIsThinStrip(ring, hull, out Q exactArea2, out int pocketTriangles, out string thinFail)) {
                        r.Add(Violation.AreaMismatch, "peeled region of twice-area " + pArea2 + " is not a thin hull strip: " + thinFail);
                        continue;
                    }
                    // Input points lying exactly inside a hull-arc edge of the pocket are vertices of its base: each adds one triangle.
                    for (int k = 0; k < pocket.Count; ++k) {
                        if (!pocket[k].IsHullArc) continue;
                        Pt ha = nodePts[pocket[k].From], hb = nodePts[pocket[k].To];
                        Q hlen2 = (hb.Qx - ha.Qx) * (hb.Qx - ha.Qx) + (hb.Qy - ha.Qy) * (hb.Qy - ha.Qy);
                        foreach (var ip in distinctInputs) {
                            if (CrossVec(ha, hb, ip).Sign != 0) continue;
                            Q hd = DotVec(ha, hb, ip);
                            if (hd.Sign > 0 && hd < hlen2) ++pocketTriangles;
                        }
                    }
                    {
                        int crossings = 0; Q maxC = Q.Zero, l1 = Q.Zero;
                        for (int k = 0; k < ring.Length; ++k) {
                            if (!IsInputPoint(ring[k])) ++crossings;
                            maxC = Q.Max(maxC, Q.Max(Q.Abs(ring[k].Qx), Q.Abs(ring[k].Qy)));
                            var nx = ring[(k + 1) % ring.Length];
                            l1 += Q.Abs(nx.Qx - ring[k].Qx) + Q.Abs(nx.Qy - ring[k].Qy);
                        }
                        if (crossings > 0) crossSlack2 += new Q(crossings, BigInteger.One << 50) * maxC * l1;
                    }
                    expectedPeeledCount += pocketTriangles;
                    verifiedPocketArea2 += exactArea2;
                    for (int k = 0; k < pocket.Count; ++k)
                        if (!pocket[k].IsHullArc) foreach (long mk in pocket[k].MeshEdgeKeys) peeledBoundaryEdges.Add(mk);
                    CollectPeeledHullChords(pocket, nodePts);
                }

                if (peeledBoundaryEdges.Count != offHullCount)
                    r.Add(Violation.AreaMismatch, "only " + peeledBoundaryEdges.Count + " of " + offHullCount + " off-hull boundary edges belong to verified exterior peeled pockets");
                if (!ExactAreaMatches(verifiedPocketArea2))
                    r.Add(Violation.AreaMismatch, "sum of verified peeled pocket twice-areas is " + verifiedPocketArea2 + ", reported peeled twice-area is " + reported2);
                if (!CountMatches(expectedPeeledCount))
                    r.Add(Violation.AreaMismatch, CountText(expectedPeeledCount));
                if (!CompleteWithin(missingOuterArea2, verifiedPocketArea2))
                    r.Add(Violation.AreaMismatch, "peeled outer missing twice-area is " + missingOuterArea2 + ", the verified pockets have " + verifiedPocketArea2);
                if (effectiveSeeds.Count == 0) {
                    Q totalMissing2 = domain.Area * 2 - r.Area2;
                    if (!CompleteWithin(totalMissing2, verifiedPocketArea2))
                        r.Add(Violation.AreaMismatch, "twice the missing mesh area is " + totalMissing2 + ", the verified pockets have " + verifiedPocketArea2);
                }
            }

            /// <summary>The documented strip rule (decision D13): an exterior triangle is peeled only if its base, a convex hull edge,
            /// is at least <see cref="HullSliverRatio"/> times longer than its height and the foot of the height lies on that edge.
            /// The checker applies it to every off-hull corner of a pocket, against every hull edge, in exact arithmetic.</summary>
            const int HullSliverRatio = 2000;

            bool OnHullPoint(Pt p)
                => DomainEdgesNear(p, tube2).Any(s => Exact.Dist2ToSegmentAtMost(s.a, s.b, p, tube2));

            static bool IsThinAgainstHullEdge(Pt u, Pt w, Pt p)
            {
                Q dx = w.Qx - u.Qx, dy = w.Qy - u.Qy;
                Q len2 = dx * dx + dy * dy;
                if (len2.Sign == 0) return false;
                Q dot = DotVec(u, w, p);
                if (dot.Sign < 0 || dot > len2) return false;   // foot not on the edge
                Q cr = Q.Abs(CrossVec(u, w, p));
                return len2 >= cr * HullSliverRatio;
            }

            bool IsCrossingVertex(Pt p, BoxGrid grid)
            {
                var cand = QuerySourcesInSegmentBox(p, p, grid);
                int first = -1;
                for (int i = 0; i < cand.Count; ++i) {
                    var s = sources[cand[i]];
                    if (s.a.Equals(s.b) || !WithinTube(s, p)) continue;
                    if (first < 0) { first = cand[i]; continue; }
                    var f = sources[first];
                    Q cr = (f.b.Qx - f.a.Qx) * (s.b.Qy - s.a.Qy) - (f.b.Qy - f.a.Qy) * (s.b.Qx - s.a.Qx);
                    if (cr.Sign != 0) return true;
                }
                return false;
            }

            /// <summary>
            /// Works out, without any library value, the peeled strip behind one missing pocket. Every vertex of the pocket ring is an
            /// original vertex (input point or crossing), so the exact ring area is the strip's area and the ring has
            /// <c>n - 2</c> triangles. Every corner off the hull must satisfy the strip rule against some convex hull edge.
            /// </summary>
            bool VerifyPocketIsThinStrip(Pt[] ring, Pt[] hull, out Q exactArea2, out int triangleCount, out string fail)
            {
                exactArea2 = Q.Zero; triangleCount = 0; fail = null;
                for (int a = 0; a < ring.Length; ++a) {
                    Pt p = ring[a];
                    if (OnHullPointOriginal(p)) continue;
                    bool thin = false;
                    for (int h = 0; h < hull.Length && !thin; ++h)
                        thin = IsThinAgainstHullEdge(hull[h], hull[(h + 1) % hull.Length], p);
                    if (!thin) { fail = "corner " + p + " is farther from every convex hull edge than length / " + HullSliverRatio; return false; }
                }
                exactArea2 = PolygonArea2(ring);
                triangleCount = ring.Length - 2;
                return true;
            }

            /// <summary>On the convex hull: exactly for input points (which stay where they are), within the tube for crossings (rounded).</summary>
            bool OnHullPointOriginal(Pt p)
            {
                bool exact = IsInputPoint(p);
                Pt[] hull = domain.Outers[0];
                for (int i = 0; i < hull.Length; ++i) {
                    Pt u = hull[i], w = hull[(i + 1) % hull.Length];
                    if (exact) {
                        if (Exact.Orient(u, w, p) != 0) continue;
                        Q dot = DotVec(u, w, p);
                        Q len2 = DotVec(u, w, w);
                        if (dot.Sign >= 0 && dot <= len2) return true;
                    } else if (Exact.Dist2ToSegmentAtMost(u, w, p, tube2)) return true;
                }
                return false;
            }

            bool OnHullVertexOriginal(int id) => OnHullPointOriginal(v[id]);

            bool OnHullEdgeForwardOriginal(int a, int b)
            {
                Pt[] hull = domain.Outers[0];
                for (int i = 0; i < hull.Length; ++i) {
                    Pt u = hull[i], w = hull[(i + 1) % hull.Length];
                    if (OnHullSegmentOriginal(u, w, v[a]) && OnHullSegmentOriginal(u, w, v[b]) && ForwardDot(u, w, v[a], v[b]))
                        return true;
                }
                return false;   // exact on purpose: the tolerant merged-corner rule would hide strips thinner than the tube
            }

            bool OnHullSegmentOriginal(Pt u, Pt w, Pt p)
            {
                if (!IsInputPoint(p)) return Exact.Dist2ToSegmentAtMost(u, w, p, tube2);
                if (Exact.Orient(u, w, p) != 0) return false;
                Q dot = DotVec(u, w, p);
                return dot.Sign >= 0 && dot <= DotVec(u, w, w);
            }

            /// <summary>
            /// Exact 1D interval coverage of hull arc <c>u -&gt; w</c> by input segments lying exactly on the line through <c>u</c> and <c>w</c>.
            /// Returns <c>true</c> iff there is an uncovered open sub-interval.
            /// </summary>
            // Note (review 4841, point 9): the earlier tolerance version of this test wrongly called 3 of 253 sections "sealed off" at
            // coordinates near 5e5 with strips about 1e-6 deep, because segments lying within the tube of the hull edge counted as covering it.
            // It erred on the safe side (a false reject, never a false accept). The test is exact now for input points, so that case is gone.
            // Where an arc end is a rounded crossing vertex, it is the rounded coordinates that are tested; a reject there is still safe.
            bool HullArcHasUncoveredStretch(Pt u, Pt w, BoxGrid grid)
            {
                // Exact: input segments are exact, so an input segment covers a stretch of the hull edge only if both of its ends
                // lie exactly on the line through u and w (a segment 1 ulp inside the hull covers nothing: a pocket may open next to it).
                Q dx = w.Qx - u.Qx, dy = w.Qy - u.Qy;
                Q len2 = dx * dx + dy * dy;
                if (len2.Sign == 0) return false;

                var candidates = QuerySourcesInSegmentBox(u, w, grid);
                var covered = new List<(Q a, Q b)>();
                for (int ci = 0; ci < candidates.Count; ++ci) {
                    var s = sources[candidates[ci]];
                    if (Exact.Orient(u, w, s.a) != 0 || Exact.Orient(u, w, s.b) != 0) continue;
                    Q ta = ((s.a.Qx - u.Qx) * dx + (s.a.Qy - u.Qy) * dy) / len2;
                    Q tb = ((s.b.Qx - u.Qx) * dx + (s.b.Qy - u.Qy) * dy) / len2;
                    Q lo = Q.Max(Q.Zero, Q.Min(ta, tb));
                    Q hi = Q.Min(Q.One, Q.Max(ta, tb));
                    if (hi > lo) covered.Add((lo, hi));
                }
                if (covered.Count == 0) return true;
                covered.Sort((p, q) => { int c = p.a.CompareTo(q.a); return c != 0 ? c : p.b.CompareTo(q.b); });
                Q reach = Q.Zero;
                for (int i = 0; i < covered.Count; ++i) {
                    if (covered[i].a > reach) return true;
                    if (covered[i].b > reach) reach = covered[i].b;
                }
                return reach < Q.One;
            }

            List<int> QuerySourcesInSegmentBox(Pt a, Pt b, BoxGrid grid)
            {
                if (grid != null && tube2.Bounds(out _, out double t2h) && !double.IsInfinity(t2h)
                    && BoxOf(a, b, Math.Sqrt(t2h) * (1 + 1e-9) + 1e-300, out double x0, out double x1, out double y0, out double y1))
                    return grid.Query(x0, x1, y0, y1);
                var all = new List<int>(sources.Count);
                for (int i = 0; i < sources.Count; ++i) all.Add(i);
                return all;
            }

            List<int> QuerySourcesInPolygonBox(Pt[] ring, BoxGrid grid)
            {
                if (grid != null && tube2.Bounds(out _, out double t2h) && !double.IsInfinity(t2h)) {
                    double pad = Math.Sqrt(t2h) * (1 + 1e-9) + 1e-300;
                    double x0 = double.PositiveInfinity, x1 = double.NegativeInfinity, y0 = double.PositiveInfinity, y1 = double.NegativeInfinity;
                    bool ok = true;
                    for (int i = 0; i < ring.Length; ++i) {
                        if (!ring[i].Bounds(false, out double xl, out double xh) || !ring[i].Bounds(true, out double yl, out double yh)) { ok = false; break; }
                        if (xl < x0) x0 = xl; if (xh > x1) x1 = xh;
                        if (yl < y0) y0 = yl; if (yh > y1) y1 = yh;
                    }
                    if (ok) return grid.Query(x0 - pad, x1 + pad, y0 - pad, y1 + pad);
                }
                var all = new List<int>(sources.Count);
                for (int i = 0; i < sources.Count; ++i) all.Add(i);
                return all;
            }

            /// <summary>
            /// Verifies that no input segment enters the open interior of peeled pocket <paramref name="ring"/> beyond <see cref="tube2"/>.
            /// </summary>
            bool PocketFreeOfInteriorInputSegments(Pt[] ring, BoxGrid grid, out int badSourceId, out Pt badPoint)
            {
                badSourceId = -1;
                badPoint = default;
                int n = ring.Length;
                var candidates = QuerySourcesInPolygonBox(ring, grid);
                Q half = new Q(1, 2);
                var splits = new List<Q>();

                for (int ci = 0; ci < candidates.Count; ++ci) {
                    var s = sources[candidates[ci]];
                    if (s.a.Equals(s.b)) continue;
                    Q sdx = s.b.Qx - s.a.Qx, sdy = s.b.Qy - s.a.Qy;
                    Q slen2 = sdx * sdx + sdy * sdy;
                    splits.Clear();
                    splits.Add(Q.Zero);
                    splits.Add(Q.One);

                    for (int i = 0; i < n; ++i) {
                        Pt qa = ring[i], qb = ring[(i + 1) % n];
                        if (Exact.ProperCross(s.a, s.b, qa, qb)) {
                            Q da = Exact.Area2(qa, qb, s.a);
                            Q db = Exact.Area2(qa, qb, s.b);
                            Q denom = da - db;
                            if (denom.Sign != 0) {
                                Q t = da / denom;
                                if (t.Sign > 0 && t < Q.One) splits.Add(t);
                            }
                        }
                        if (Exact.Orient(s.a, s.b, qa) == 0) {
                            Q t = ((qa.Qx - s.a.Qx) * sdx + (qa.Qy - s.a.Qy) * sdy) / slen2;
                            if (t.Sign > 0 && t < Q.One) splits.Add(t);
                        }
                    }

                    splits.Sort();
                    for (int j = 0; j + 1 < splits.Count; ++j) {
                        if (splits[j] == splits[j + 1]) continue;
                        Q tm = (splits[j] + splits[j + 1]) * half;
                        var mid = new Pt(s.a.Qx + tm * sdx, s.a.Qy + tm * sdy);
                        if (Domain.InRing(ring, mid, !e.Reference) != Where.Inside) continue;
                        bool nearBorder = false;
                        for (int i = 0; i < n; ++i) {
                            if (Exact.Dist2ToSegmentAtMost(ring[i], ring[(i + 1) % n], mid, tube2)) { nearBorder = true; break; }
                        }
                        if (!nearBorder) {
                            badSourceId = s.sourceId;
                            badPoint = mid;
                            return false;
                        }
                    }
                }
                return true;
            }

            /// <summary>
            /// Extracts maximal collinear-within-tube chains of non-source mesh boundary edges bordering a verified peeled pocket,
            /// so <see cref="HullSources"/> knows the synthetic hull chords that refinement constrained after peeling.
            /// </summary>
            void CollectPeeledHullChords(List<PocketEdge> pocket, List<Pt> nodePts)
            {
                int n = pocket.Count;
                var isSynthetic = new bool[n];
                for (int k = 0; k < n; ++k) {
                    var pe = pocket[k];
                    if (pe.IsHullArc) continue;
                    isSynthetic[k] = !SourceCovers(pe.MeshA, pe.MeshB);
                }
                int start = 0;
                for (int k = 0; k < n; ++k) if (!isSynthetic[k]) { start = k; break; }
                int idx = 0;
                while (idx < n) {
                    int k = (start + idx) % n;
                    if (!isSynthetic[k]) { ++idx; continue; }
                    // Collect a maximal contiguous run of synthetic boundary edges (stored reversed in pocket: From -> To).
                    var chainPts = new List<Pt> { nodePts[pocket[k].From], nodePts[pocket[k].To] };
                    ++idx;
                    while (idx < n) {
                        int kn = (start + idx) % n;
                        if (!isSynthetic[kn]) break;
                        chainPts.Add(nodePts[pocket[kn].To]);
                        ++idx;
                    }
                    // Partition chainPts into maximal straight chords whose intermediate vertices stay within tube2.
                    int c0 = 0;
                    while (c0 + 1 < chainPts.Count) {
                        int c1 = c0 + 1;
                        while (c1 + 1 < chainPts.Count) {
                            int nextC1 = c1 + 1;
                            Pt pa = chainPts[c0], pb = chainPts[nextC1];
                            bool fits = !pa.Equals(pb);
                            for (int mid = c0 + 1; fits && mid < nextC1; ++mid) {
                                if (!Exact.Dist2ToSegmentAtMost(pa, pb, chainPts[mid], tube2)
                                    || !ForwardDot(pa, pb, chainPts[mid - 1], chainPts[mid]))
                                    fits = false;
                            }
                            if (!fits) break;
                            c1 = nextC1;
                        }
                        if (!chainPts[c0].Equals(chainPts[c1]))
                            peeledHullChords.Add((chainPts[c1], chainPts[c0])); // restored to CCW mesh orientation
                        c0 = c1;
                    }
                }
            }
        }
    }
}
