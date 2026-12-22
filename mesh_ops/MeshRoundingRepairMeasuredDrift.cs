// The measured drift of MeshRoundingRepair (#2641): the last stage of Apply, only where defects are left. Design and proof:
// docs/design/SAFE_ROUNDING_D1_DRIFT.md section 9. Prior art: the Hausdorff distance to the original mesh tracked through a
// simplification (Klein, Liebich, Strasser 1996, "Mesh reduction with error control"), see section 8 there; no code taken over.
using System;
using System.Collections.Generic;

namespace g3
{
    public partial class MeshRoundingRepair
    {
        // for tests: no measured drift on this thread (the repairs made by the boolean, which a test cannot set)
        [ThreadStatic] internal static bool NoMeasuredDriftOnThisThread;
        /// <summary> (for tests) rounds of the measured-drift stage in which the records were replaced by measured ones </summary>
        internal int MeasuredDriftRounds;
        /// <summary> (for tests) parts of triangles measured by the stage in the last Apply </summary>
        internal long MeasuredDriftParts;
        /// <summary> (for tests) vertices and triangles the stage has passed over in the last Apply, per round once for all components </summary>
        internal long MeasuredDriftScanned;
        /// <summary> (for tests) the stage has ended for its own limits: its evaluations or pair tests, or the parts of a measurement, or it has left out a component with too many defects </summary>
        internal bool MeasuredDriftStopped;
        /// <summary> (for tests) the stage's own evaluations and pair tests are divided by this </summary>
        internal long MeasuredEffortDivisor = 1;
        /// <summary> (for tests) the parts of all measurements of a round </summary>
        internal long MeasuredPartsPerRound = MaxPartsPerRound;
        // the components (componentOf) that remove_tiny_components has taken a part of: their surface at the start is not the one to
        // measure against any more, so they are left out
        readonly HashSet<int> removedFrom = new HashSet<int>();
        [ThreadStatic] internal static bool MeasureAfterRemovalOnThisThread;

        // DIAGNOSTIC BRANCH ONLY: the cap t = (v, a, b), v at the long edge a-b, and the triangle (b, a, d) across it: what the flip a-b -> v-d would make,
        // and which chains of up to 3 flips near it leave no degenerate triangle there. No coordinates
        List<string> ExplainCap(int t)
        {
            var inv = System.Globalization.CultureInfo.InvariantCulture;
            string f(double x) { return x.ToString("G4", inv); }
            var lines = new List<string>();
            Index3i tv = Mesh.GetTriangle(t);
            double L = maxLength_of(tv.a), eps = areaEps_of(tv.a);
            int kv = 0; double longest = -1;
            for (int k = 0; k < 3; ++k) {
                double len = pos(tv[(k + 1) % 3]).Distance(pos(tv[(k + 2) % 3]));
                if (len > longest) { longest = len; kv = k; }
            }
            int v = tv[kv], a = tv[(kv + 1) % 3], b = tv[(kv + 2) % 3];
            int eid = Mesh.FindEdge(a, b);
            Index2i et = Mesh.GetEdgeT(eid), ov = Mesh.GetEdgeOpposingV(eid);
            int n = et.a == t ? et.b : et.a, d = ov.a == v ? ov.b : ov.a;
            Vector3d A = pos(a), B = pos(b), dir = (B - A).Normalized;
            double along(int x) { return (pos(x) - A).Dot(dir) / longest; }
            double off(int x) { Vector3d w = pos(x) - A; return (w - w.Dot(dir) * dir).Length / L; }
            double area(int x, int y, int z) { return 0.5 * (pos(y) - pos(x)).Cross(pos(z) - pos(x)).Length / eps; }
            double angle(int x, int y, int z, int nt) { Vector3d c = (pos(y) - pos(x)).Cross(pos(z) - pos(x)).Normalized; return Vector3d.AngleD(c, Mesh.GetTriNormal(nt)); }
            lines.Add(string.Format(inv, "cap long={0} v_along={1} v_off={2} | across: d_along={3} d_off={4} val_d={5} d_fixed={6} area={7} bad={8} | flip: edge_v_d={9} areas={10},{11} turn={12},{13} | locked={14}",
                f(longest / L), f(along(v)), f(off(v)), f(along(d)), f(off(d)), Mesh.GetVtxEdgeCount(d), is_fixed(d), f(area(b, a, d)), is_bad(n),
                Mesh.FindEdge(v, d) >= 0, f(area(v, d, b)), f(area(d, v, a)), f(angle(v, d, b, n)), f(angle(d, v, a, n)), has_locks && locked(a, b)));
            var near = new SortedSet<int>();
            foreach (int x in new[] { v, a, b, d })
                foreach (int y in Mesh.VtxVerticesItr(x)) near.Add(y);
            near.Add(v); near.Add(a); near.Add(b); near.Add(d);
            foreach (int x in near)
                if (off(x) < 1 && along(x) > -0.1 && along(x) < 1.1)
                    lines.Add("  on the line: " + (x == v ? "v" : x == a ? "a" : x == b ? "b" : x == d ? "d" : "other") + " along=" + f(along(x)) + " off=" + f(off(x)) + " val=" + Mesh.GetVtxEdgeCount(x) + " fixed=" + is_fixed(x)
                        + " edge_to_v=" + (Mesh.FindEdge(x, v) >= 0) + " edge_to_d=" + (Mesh.FindEdge(x, d) >= 0));
            foreach (int x in new[] { v, d }) {
                var star = new List<string>();
                foreach (int s in Mesh.VtxTrianglesItr(x))
                    star.Add((is_bad(s) ? "bad:" : "") + f(Vector3d.AngleD(Mesh.GetTriNormal(s), Mesh.GetTriNormal(n))) + "deg/" + f(Mesh.GetTriArea(s) / eps));
                lines.Add("  star of " + (x == v ? "v" : "d") + " (angle to the triangle across / area): " + string.Join(" ", star));
            }
            // chains of flips (the triangles followed by their vertices: a flip and its undo may swap the ids of the two)
            var m = new DMesh3(Mesh);
            bool bad(DMesh3 mm, Index3i q)
            {
                var T = new Triangle3d(mm.GetVertex(q.a), mm.GetVertex(q.b), mm.GetVertex(q.c));
                return 0.5 * (T.V1 - T.V0).Cross(T.V2 - T.V0).Length < eps || ExactTriangleIntersection.IsDegenerate(ref T);
            }
            int start = degenerate_triangles().Count, tried = 0, found = 0;
            var results = new List<(int, int, double, int, string)>();
            var path = new List<string>();
            var seen = new HashSet<string>();
            void go(int depth, double moved, List<Index3i> region, int badBefore)
            {
                var edges = new SortedSet<int>();
                foreach (Index3i q in region) {
                    int x = m.FindTriangle(q.a, q.b, q.c);
                    if (x < 0) { lines.Add("  (lost a triangle)"); return; }
                    Index3i te = m.GetTriEdges(x);
                    for (int k = 0; k < 3; ++k) edges.Add(te[k]);
                }
                foreach (int e in edges) {
                    if (tried >= 40000 || m.IsBoundaryEdge(e)) continue;
                    Index2i ev = m.GetEdgeV(e), eo = m.GetEdgeOpposingV(e), es = m.GetEdgeT(e);
                    if (m.FindEdge(eo.a, eo.b) >= 0) continue;
                    double move = 2 * segments_distance(m.GetVertex(ev.a), m.GetVertex(ev.b), m.GetVertex(eo.a), m.GetVertex(eo.b));
                    if (moved + move > L) continue;
                    tried++;
                    Index3i o0 = m.GetTriangle(es.a), o1 = m.GetTriangle(es.b);
                    if (m.FlipEdge(e, out DMesh3.EdgeFlipInfo info) != MeshResult.Ok) continue;
                    Index3i n0 = m.GetTriangle(es.a), n1 = m.GetTriangle(es.b);
                    int badNow = badBefore - (bad(m, o0) ? 1 : 0) - (bad(m, o1) ? 1 : 0) + (bad(m, n0) ? 1 : 0) + (bad(m, n1) ? 1 : 0);
                    var next = new List<Index3i>();
                    bool same(Index3i p, Index3i q) { var A3 = new[] { p.a, p.b, p.c }; var B3 = new[] { q.a, q.b, q.c }; Array.Sort(A3); Array.Sort(B3); return A3[0] == B3[0] && A3[1] == B3[1] && A3[2] == B3[2]; }
                    foreach (Index3i q in region)
                        if (same(q, o0) == false && same(q, o1) == false) next.Add(q);
                    next.Add(n0); next.Add(n1);
                    path.Add(f(move / L));
                    if (badNow < start) {
                        var names = new List<string>();
                        foreach (Index3i q in next) { var A3 = new[] { q.a, q.b, q.c }; Array.Sort(A3); names.Add(A3[0] + "." + A3[1] + "." + A3[2]); }
                        names.Sort(StringComparer.Ordinal);
                        found++;
                        if (seen.Add(string.Join(" ", names)) && results.Count < 16) {
                            var check = new MeshRoundingRepair(new DMesh3(m)) { SharedPositionsTouch = SharedPositionsTouch, MaxDisplacement = MaxDisplacement, DegenerateArea = DegenerateArea, FixedVertexF = FixedVertexF,
                                PointIdF = PointIdF, ExactVertexF = ExactVertexF, FixedWhereCoarse = FixedWhereCoarse, UlpFactor = UlpFactor, MaxPasses = 0, MaxPairTests = MaxPairTests };
                            check.Apply();
                            double turn = 0;
                            foreach (Index3i q in new[] { n0, n1 }) { int x = m.FindTriangle(q.a, q.b, q.c); turn = Math.Max(turn, Vector3d.AngleD(m.GetTriNormal(x), Mesh.GetTriNormal(n))); }
                            results.Add((check.InitialIntersections, check.InitialDegenerate, moved + move, depth, string.Join(",", path) + " expected_deg=" + badNow + " turn=" + f(turn)));
                        }
                    } else if (depth < 4 && badNow <= start + 1)
                        go(depth + 1, moved + move, next, badNow);
                    path.RemoveAt(path.Count - 1);
                    if (m.FlipEdge(e, out info) != MeshResult.Ok) { m = new DMesh3(Mesh); lines.Add("  (undo failed)"); return; }
                }
            }
            go(1, 0, new List<Index3i> { Mesh.GetTriangle(t) }, start);
            lines.Add("  flip chains: tried=" + tried + " without a degenerate triangle=" + found + " (degenerate at the start " + start + ")");
            foreach (var r in results)
                lines.Add(string.Format(inv, "    flips={0} moves={1} total={2} then intersections={3} degenerate={4}", r.Item4, r.Item5, f(r.Item3 / L), r.Item1, r.Item2));
            return lines;
        }

        // DIAGNOSTIC BRANCH ONLY (never merged): the shape of each degenerate triangle left, in units of its bound; no coordinates
        internal List<string> DescribeLeft()
        {
            var inv = System.Globalization.CultureInfo.InvariantCulture;
            string f(double x) { return x.ToString("G4", inv); }
            var lines = new List<string>();
            lines.Add(string.Format(inv, "deg={0} int={1} rounds={2} stopped={3} removals={4} removed_components={5} joint={6} limit={7} parts={8} flip_chains={9}",
                RemainingDegenerate, RemainingIntersections, MeasuredDriftRounds, MeasuredDriftStopped, VertexRemovals, RemovedComponents, JointMoves, EvaluationLimitReached, MeasuredDriftParts, FlipChains));
            foreach (int t in degenerate_triangles()) {
                Index3i tv = Mesh.GetTriangle(t);
                double L = maxLength_of(tv.a);
                var s = new System.Text.StringBuilder("tri comp_removed_from=" + removedFrom.Contains(componentOf[tv.a]) + " area_over_eps=" + f(Mesh.GetTriArea(t) / areaEps_of(tv.a)));
                for (int k = 0; k < 3; ++k) {
                    int v = tv[k], a = tv[(k + 1) % 3], b = tv[(k + 2) % 3], e = Mesh.FindEdge(v, a);
                    Vector3d p = pos(v);
                    int bad = 0;
                    foreach (int x in Mesh.VtxTrianglesItr(v))
                        if (is_bad(x)) bad++;
                    Index2i et = Mesh.GetEdgeT(e);
                    double toSegment = Math.Sqrt(new Segment3d(pos(a), pos(b)).DistanceSquared(p));
                    s.Append(string.Format(inv, " | v{0} val={1} fixed={2} room={3} bad={4} to_opposite={5} edge={6} fold={7}", k, Mesh.GetVtxEdgeCount(v), is_fixed(v),
                        f(room_at(v) / L), bad, f(toSegment / L), f(p.Distance(pos(a)) / L), f(Vector3d.AngleD(Mesh.GetTriNormal(et.a), Mesh.GetTriNormal(et.b)))));
                }
                lines.Add(s.ToString());
            }
            if (Diagnostics != null)
                lines.AddRange(Diagnostics.Lines());
            foreach (int t in degenerate_triangles())
                lines.AddRange(ExplainCap(t));
            return lines;
        }

        // the rounds of the stage; it ends earlier when a round leaves as many defects as it found
        const int MaxMeasuredRounds = 4;
        // more triangles with a defect than this in one component are not the case of a few needles whose neighbourhood has used up its bound: the
        // component is not measured (the cost grows with the number of places)
        const int MaxMeasuredDefects = 64;
        // the records of the triangles at the vertices within this many bounds of a corner of a defect are measured again
        const double MeasuredReach = 4;
        /// <summary> (internal, for tests) a part is not split any more once its distance is at most this fraction of the bound (or close to the
        /// largest distance found at a corner, NearSurface.Distance) </summary>
        internal double MeasuredTarget = 1.0 / 4;
        // the parts one triangle is split into at most, and the parts of one round: what is left unsplit keeps its larger bound
        const int MaxPartsPerTriangle = 4096, MaxPartsPerRound = 1 << 16;

        // The carried bounds add up displacements: a vertex that slides along a flat crease uses up the bound although the surface
        // has not moved, and at a needle in a corner nothing is left for the contraction that would remove it. Where defects are
        // left, the distance between the surface now and the surface at the start is measured around them, in both directions, the
        // records there are replaced by the measured ones (measure_drift), and the passes and searches run again. The bound itself is
        // the same. A result without a defect before this stage is the same with it, bit for bit
        void measured_stage(ref List<Index2i> pairs, ref List<int> bad)
        {
            // (a repair at its effort limit is over: no records would help it)
            if (EvaluationLimitReached)
                return;
            long evaluationsBefore = maxEvaluations, pairsBefore = pairBudget;
            for (int round = 0; round < MaxMeasuredRounds && (bad.Count > 0 || pairs.Count > 0) && EvaluationLimitReached == false; ++round) {
                int defects = bad.Count + pairs.Count;
                if (measure_drift(bad, pairs) == false)
                    break;
                MeasuredDriftRounds++;
                // (a budget of its own, for the defects that are left)
                maxEvaluations = evaluations + (10000 + (long)MaxEvaluationsPerDefect * defects) / MeasuredEffortDivisor;
                pairBudget = pairTests + part_pair_budget(pairs, bad) / 4 / MeasuredEffortDivisor;
                repair_passes(ref pairs, ref bad);
                for (int k = 0; k < MaxSearchRounds && (bad.Count > 0 || pairs.Count > 0) && stopped == false && position_search(bad, pairs) > 0; ++k) {
                    bad = degenerate_triangles();
                    pairs = intersecting_pairs();
                    repair_passes(ref pairs, ref bad);
                }
                if (JointSearch && NoJointSearchOnThisThread == false && bad.Count > 0 && stopped == false)
                    joint_stage(ref pairs, ref bad);
                if (bad.Count + pairs.Count >= defects)
                    break;
            }
            // (its limit is not the repair's: the edits before it ended by themselves, and what EvaluationLimitReached says is said of them)
            maxEvaluations = evaluationsBefore;
            pairBudget = pairsBefore;
            MeasuredDriftStopped |= EvaluationLimitReached;
            EvaluationLimitReached = StoppedByPairTests = false;
        }

        // replaces the records around the defects by measured ones, component by component; true if any was replaced
        bool measure_drift(List<int> bad, List<Index2i> pairs)
        {
            if (snapshotTaken == false)
                return false;       // (nothing was edited: every record is already exact)
            var corners = new SortedDictionary<int, List<int>>();
            var defects = new HashSet<int>();
            var count = new Dictionary<int, int>();
            void add(int t)
            {
                if (Mesh.IsTriangle(t) == false || defects.Add(t) == false)
                    return;
                Index3i tv = Mesh.GetTriangle(t);
                int comp = componentOf[tv.a];
                if (corners.TryGetValue(comp, out List<int> list) == false) {
                    corners[comp] = list = new List<int>();
                    count[comp] = 0;
                }
                count[comp]++;
                list.Add(tv.a); list.Add(tv.b); list.Add(tv.c);
            }
            foreach (int t in bad)
                add(t);
            foreach (Index2i p in pairs) {
                add(p.a); add(p.b);
            }
            // (one pass over the mesh for all components: a pass each would cost the number of components times the mesh)
            var surfaces = new Dictionary<int, Surface>();
            foreach (KeyValuePair<int, int> c in count)
                if (c.Value > MaxMeasuredDefects)
                    MeasuredDriftStopped = true;
                else if (removedFrom.Contains(c.Key) == false || MeasureAfterRemovalOnThisThread)
                    surfaces[c.Key] = new Surface();
            if (surfaces.Count == 0)
                return false;
            foreach (int v in Mesh.VertexIndices()) {
                MeasuredDriftScanned++;
                if (surfaces.TryGetValue(componentOf[v], out Surface s))
                    s.Vertices.Add(v);
            }
            foreach (int t in Mesh.TriangleIndices()) {
                MeasuredDriftScanned++;
                if (surfaces.TryGetValue(componentOf[Mesh.GetTriangle(t).a], out Surface s))
                    s.Now.Add(t);
            }
            for (int t = 0; 3 * t < snapTriangles.Length; ++t) {
                MeasuredDriftScanned++;
                if (snapTriangles[3 * t] >= 0 && surfaces.TryGetValue(componentOf[snapTriangles[3 * t]], out Surface s))
                    s.Start.Add(t);
            }
            bool any = false;
            long parts = MeasuredPartsPerRound;
            foreach (KeyValuePair<int, List<int>> c in corners)
                if (surfaces.TryGetValue(c.Key, out Surface s))
                    any |= measure_component(c.Key, s, c.Value, ref parts);
            MeasuredDriftParts += MeasuredPartsPerRound - parts;
            return any;
        }

        // the vertices and triangles of one component now, and its triangles at the start (ids of the snapshot)
        sealed class Surface
        {
            public readonly List<int> Vertices = new List<int>(), Now = new List<int>(), Start = new List<int>();
        }

        // The records of the triangles R and ghosts G near the defects (corners: their vertices) of component comp are replaced. With S0
        // the surface at the start (the snapshot) and S the surface now, both of this component:
        // (1) every triangle t of R gets its corners now as anchors, and carries c(t) >= the largest distance of a point of t from S0;
        // (2) the points of S0 that only a replaced record vouched for lie within that record's carried bound of its anchors'
        //     triangle, so in the box around it: each part of S0 that meets such a box is measured against S, and the triangle of S
        //     it is close to carries at least that distance (a triangle outside R: with its corners now as anchors and at least its
        //     own bound, which vouches for all that its old record did).
        // So both halves of the invariant of the class comment hold with the new records, and G is no longer needed. False, with nothing
        // changed, if a measured distance is not within the bound (the parts ran out before it was measured finely enough)
        bool measure_component(int comp, Surface surface, List<int> corners, ref long parts)
        {
            double bound = maxLengthC[comp];
            if (!(bound > 0) || double.IsInfinity(bound))
                return false;
            double target = MeasuredTarget * bound;
            var region = new List<int>();
            var inRegion = new HashSet<int>();
            var ghosts = new List<Ghost>();
            var inGhosts = new HashSet<Ghost>();
            double reach2 = MeasuredReach * bound * MeasuredReach * bound;
            foreach (int v in surface.Vertices) {
                Vector3d p = Mesh.GetVertex(v);
                bool near = false;
                for (int i = 0; i < corners.Count && near == false; ++i)
                    near = corners[i] == v || p.DistanceSquared(Mesh.GetVertex(corners[i])) <= reach2;
                if (near == false)
                    continue;
                foreach (int t in Mesh.VtxTrianglesItr(v))
                    if (inRegion.Add(t))
                        region.Add(t);
                if (ghostsAt.TryGetValue(v, out List<Ghost> list))
                    foreach (Ghost g in list)
                        if (g.lost == false && inGhosts.Add(g))
                            ghosts.Add(g);
            }
            // the replaced records: what they vouched for (lost), and where the other surface can be close to it (around)
            var lost = new BoxList();
            var around = new BoxList();
            var measure = new List<int>();
            var bounds = new List<double>();
            foreach (int t in region) {
                triangle_corners(t, out Vector3d a, out Vector3d b, out Vector3d c);
                double old = triangle_bound(t, a, b, c);
                if (old == 0)
                    continue;       // (its corners were never moved, or it is a retriangulation in one plane: the record is exact)
                measure.Add(t);
                bounds.Add(old);
                AxisAlignedBox3d box = around_triangle(refAnchor[3 * t], refAnchor[3 * t + 1], refAnchor[3 * t + 2], refCarry[t]);
                lost.Add(box);
                box.Contain(a); box.Contain(b); box.Contain(c);
                box.Expand(bound);
                around.Add(box);
            }
            foreach (Ghost g in ghosts) {
                AxisAlignedBox3d box = around_triangle(g.a0, g.a1, g.a2, g.carry);
                lost.Add(box);
                box.Expand(bound);
                around.Add(box);
            }
            if (lost.Count == 0)
                return false;
            var start = new NearSurface();
            foreach (int t in surface.Start)
                start.AddIfNear(around, t, snap_position(snapTriangles[3 * t]), snap_position(snapTriangles[3 * t + 1]), snap_position(snapTriangles[3 * t + 2]));
            var now = new NearSurface();
            foreach (int t in surface.Now) {
                triangle_corners(t, out Vector3d a, out Vector3d b, out Vector3d c);
                now.AddIfNear(around, t, a, b, c);
            }
            if (start.Count == 0 || now.Count == 0)
                return false;
            start.Build();
            now.Build();
            var carry = new SortedDictionary<int, double>();
            // (1): the measured distance, or the old bound where that is smaller (it is one too)
            for (int i = 0; i < measure.Count; ++i) {
                triangle_corners(measure[i], out Vector3d a, out Vector3d b, out Vector3d c);
                carry[measure[i]] = bounds[i] <= target ? bounds[i] : Math.Min(bounds[i], start.Distance(a, b, c, target, bound, null, null, ref parts));
            }
            // (2)
            var close = new Dictionary<int, double>();
            bool within = true;
            for (int i = 0; i < start.Count && within; ++i) {
                start.Corners(i, out Vector3d a, out Vector3d b, out Vector3d c);
                if (lost.Meets(a, b, c))
                    within = now.Distance(a, b, c, target, bound, lost, close, ref parts) <= bound;
            }
            MeasuredDriftStopped |= start.Stopped || now.Stopped;
            if (within == false)
                return false;
            foreach (KeyValuePair<int, double> e in close) {
                if (carry.TryGetValue(e.Key, out double own) == false) {
                    triangle_corners(e.Key, out Vector3d a, out Vector3d b, out Vector3d c);
                    own = triangle_bound(e.Key, a, b, c);
                }
                carry[e.Key] = Math.Max(own, e.Value);
            }
            foreach (KeyValuePair<int, double> e in carry)
                if (!(e.Value <= bound))
                    return false;
            foreach (KeyValuePair<int, double> e in carry) {
                set_reference(e.Key, e.Value);
                MaxDrift = Math.Max(MaxDrift, e.Value);
            }
            foreach (Ghost g in ghosts) {
                g.lost = true;
                ghost_unlist(g);
                GhostsLost++;
            }
            return true;
        }

        // for tests (Script): the records of the whole neighbourhood of v replaced by measured ones
        bool measure_at(int v)
        {
            return Mesh.IsVertex(v) && measure_drift(new List<int>(Mesh.VtxTrianglesItr(v)).GetRange(0, 1), new List<Index2i>());
        }

        // for tests: the largest bound of a triangle or ghost now, from the records of the last Apply (MaxDrift is the largest one it ever had)
        internal double LargestBound()
        {
            double most = 0;
            foreach (var record in Records())
                most = Math.Max(most, record.bound);
            return most;
        }

        // for tests: the records now, per triangle and ghost the anchors, the carried bound and the bound
        internal List<(Vector3d a, Vector3d b, Vector3d c, double carry, double bound)> Records()
        {
            var list = new List<(Vector3d, Vector3d, Vector3d, double, double)>();
            foreach (int t in Mesh.TriangleIndices()) {
                triangle_corners(t, out Vector3d a, out Vector3d b, out Vector3d c);
                list.Add((refAnchor[3 * t], refAnchor[3 * t + 1], refAnchor[3 * t + 2], refCarry[t], triangle_bound(t, a, b, c)));
            }
            foreach (KeyValuePair<int, List<Ghost>> e in ghostsAt)
                foreach (Ghost g in e.Value)
                    list.Add((g.a0, g.a1, g.a2, g.carry, ghost_bound(g, -1, -1, Vector3d.Zero)));
            return list;
        }

        void triangle_corners(int t, out Vector3d a, out Vector3d b, out Vector3d c)
        {
            Index3i tv = Mesh.GetTriangle(t);
            a = Mesh.GetVertex(tv.a); b = Mesh.GetVertex(tv.b); c = Mesh.GetVertex(tv.c);
        }

        Vector3d snap_position(int v)
        {
            return new Vector3d(snapPositions[3 * v], snapPositions[3 * v + 1], snapPositions[3 * v + 2]);
        }

        // the box of the triangle, wider by r and by the rounding of the distances (2^-48 of the largest coordinate)
        static AxisAlignedBox3d around_triangle(Vector3d a, Vector3d b, Vector3d c, double r)
        {
            var box = new AxisAlignedBox3d(a);
            box.Contain(b); box.Contain(c);
            box.Expand(r + 3.5527136788005009e-15 * (Math.Max(a.MaxAbs, Math.Max(b.MaxAbs, c.MaxAbs)) + r));
            return box;
        }

        // boxes, and whether a triangle's box meets one of them (closed)
        internal sealed class BoxList
        {
            readonly List<AxisAlignedBox3d> boxes = new List<AxisAlignedBox3d>();
            AxisAlignedBox3d all = AxisAlignedBox3d.Empty;

            public int Count { get { return boxes.Count; } }

            public void Add(AxisAlignedBox3d box)
            {
                boxes.Add(box);
                all.Contain(box);
            }

            public bool Meets(Vector3d a, Vector3d b, Vector3d c)
            {
                var box = new AxisAlignedBox3d(a);
                box.Contain(b); box.Contain(c);
                if (all.Intersects(box) == false)
                    return false;
                for (int i = 0; i < boxes.Count; ++i)
                    if (boxes[i].Intersects(box))
                        return true;
                return false;
            }
        }

        // the triangles of a surface near the defects, and an upper bound of the distance of every point of a triangle from them
        internal sealed class NearSurface
        {
            readonly List<int> ids = new List<int>();
            readonly List<Vector3d> points = new List<Vector3d>();
            DMeshAABBTree3 tree;
            // the parts of the triangle being measured: a binary heap, the largest distance first (the part made first on a tie)
            readonly List<Part> heap = new List<Part>();

            struct Part
            {
                public Vector3d A, B, C;
                public double Far;
                public int Near, Made, Depth;
            }

            public int Count { get { return ids.Count; } }
            // the parts (of a triangle or of the round) ran out before the bound was close enough
            public bool Stopped;

            public void AddIfNear(BoxList around, int id, Vector3d a, Vector3d b, Vector3d c)
            {
                if (around.Meets(a, b, c) == false)
                    return;
                ids.Add(id);
                points.Add(a); points.Add(b); points.Add(c);
            }

            public void Corners(int i, out Vector3d a, out Vector3d b, out Vector3d c)
            {
                a = points[3 * i]; b = points[3 * i + 1]; c = points[3 * i + 2];
            }

            public void Build()
            {
                // (every triangle with its own three vertices: the surface may be no manifold here, and only distances are asked for)
                var mesh = new DMesh3(false);
                for (int i = 0; i < ids.Count; ++i)
                    mesh.AppendTriangle(mesh.AppendVertex(points[3 * i]), mesh.AppendVertex(points[3 * i + 1]), mesh.AppendVertex(points[3 * i + 2]));
                tree = new DMeshAABBTree3(mesh, true);
            }

            // The distance from a convex set is a convex function, so over a triangle it is largest at a corner: the largest distance of
            // the corners of a part from one triangle of the surface bounds the distance of all its points. The part with the largest
            // bound is split until it is at most target, or close to the largest distance found at a corner (no split gets below that: it is
            // the distance itself; close: a quarter of the way to its double or to limit), or the parts run out. So the largest bound left is
            // an upper bound at any time. only: parts whose box meets none of these boxes are left out (distance 0). close: per
            // triangle of the surface (by id) the largest distance of a part that it is the near triangle of
            public double Distance(Vector3d a, Vector3d b, Vector3d c, double target, double limit, BoxList only, Dictionary<int, double> close, ref long parts)
            {
                heap.Clear();
                int made = 0;
                double least = 0;
                push(a, b, c, only, 0, ref made, ref least);
                double enough = target;
                for (; ; ) {
                    if (least < limit)
                        enough = Math.Max(target, least + 0.25 * Math.Min(least, limit - least));
                    if (heap[0].Far <= enough || least >= limit)
                        break;
                    if (made >= MaxPartsPerTriangle || parts <= 0) {
                        Stopped = true;
                        break;
                    }
                    Part p = pop();
                    split_edge(ref p, enough, out int k, out Vector3d m);
                    if (k == 0) {
                        push(p.A, m, p.C, only, p.Depth + 1, ref made, ref least); push(m, p.B, p.C, only, p.Depth + 1, ref made, ref least);
                    } else if (k == 1) {
                        push(p.A, p.B, m, only, p.Depth + 1, ref made, ref least); push(p.A, m, p.C, only, p.Depth + 1, ref made, ref least);
                    } else {
                        push(p.A, p.B, m, only, p.Depth + 1, ref made, ref least); push(m, p.B, p.C, only, p.Depth + 1, ref made, ref least);
                    }
                    parts -= 2;
                }
                if (close != null)
                    foreach (Part p in heap)
                        if (p.Near >= 0) {
                            close.TryGetValue(ids[p.Near], out double far);
                            close[ids[p.Near]] = Math.Max(far, p.Far);
                        }
                return heap[0].Far;
            }

            // Where a part is split: on edge k (AB, BC, CA) at m. Where one end of an edge is within target of the near triangle and the
            // other is not, at the last point found within it (the distance is convex along the edge: a bisection), so that a part that
            // overlaps several triangles is cut along their sides, not down to the size of target; else, and at every third depth (so that every part gets small), in the middle of the longest edge
            void split_edge(ref Part p, double target, out int k, out Vector3d m)
            {
                double ab = p.A.DistanceSquared(p.B), bc = p.B.DistanceSquared(p.C), ca = p.C.DistanceSquared(p.A);
                k = (ab >= bc && ab >= ca) ? 0 : (bc >= ca) ? 1 : 2;
                m = 0.5 * (k == 0 ? p.A + p.B : k == 1 ? p.B + p.C : p.C + p.A);
                if (p.Near < 0 || p.Depth % 3 == 2)
                    return;
                double da = distance(p.Near, p.A), db = distance(p.Near, p.B), dc = distance(p.Near, p.C);
                double best = 0;
                for (int e = 0; e < 3; ++e) {
                    Vector3d u = e == 0 ? p.A : e == 1 ? p.B : p.C, v = e == 0 ? p.B : e == 1 ? p.C : p.A;
                    double du = e == 0 ? da : e == 1 ? db : dc, dv = e == 0 ? db : e == 1 ? dc : da;
                    if (du <= target == dv <= target)
                        continue;
                    if (du > target) {
                        Vector3d w = u; u = v; v = w;
                    }
                    double lo = 0, hi = 1;
                    for (int i = 0; i < 12; ++i) {
                        double h = 0.5 * (lo + hi);
                        if (distance(p.Near, u + h * (v - u)) <= target) lo = h; else hi = h;
                    }
                    // (the edge with the longest piece within target; a piece below 1/16 of the edge does not get on)
                    double piece = lo * u.Distance(v);
                    if (lo >= 1.0 / 16 && piece > best) {
                        best = piece;
                        k = e;
                        m = u + lo * (v - u);
                    }
                }
            }

            void push(Vector3d a, Vector3d b, Vector3d c, BoxList only, int depth, ref int made, ref double least)
            {
                var part = new Part { A = a, B = b, C = c, Far = 0, Near = -1, Made = made++, Depth = depth };
                if (only == null || only.Meets(a, b, c)) {
                    part.Far = double.PositiveInfinity;
                    for (int k = 0; k < 4; ++k) {
                        // (a choice only: any triangle of the surface gives a bound)
                        int t = tree.FindNearestTriangle(k == 0 ? (a + b + c) / 3 : k == 1 ? a : k == 2 ? b : c);
                        if (t < 0)
                            continue;
                        if (k > 0) {
                            // (a corner in none of the boxes says nothing: the surface near it may not be in the tree)
                            Vector3d p = k == 1 ? a : k == 2 ? b : c;
                            if (only == null || only.Meets(p, p, p))
                                least = Math.Max(least, distance(t, p));
                        }
                        if (t == part.Near)
                            continue;
                        double da = distance(t, a), db = distance(t, b), dc = distance(t, c), far = Math.Max(da, Math.Max(db, dc));
                        if (far < part.Far) {
                            part.Far = far;
                            part.Near = t;
                        }
                    }
                }
                heap.Add(part);
                for (int i = heap.Count - 1; i > 0 && before(heap[i], heap[(i - 1) / 2]); i = (i - 1) / 2)
                    swap(i, (i - 1) / 2);
            }

            Part pop()
            {
                Part top = heap[0];
                heap[0] = heap[heap.Count - 1];
                heap.RemoveAt(heap.Count - 1);
                for (int i = 0; ; ) {
                    int k = 2 * i + 1;
                    if (k >= heap.Count)
                        break;
                    if (k + 1 < heap.Count && before(heap[k + 1], heap[k]))
                        ++k;
                    if (before(heap[k], heap[i]) == false)
                        break;
                    swap(i, k);
                    i = k;
                }
                return top;
            }

            static bool before(Part x, Part y)
            {
                return x.Far > y.Far || (x.Far == y.Far && x.Made < y.Made);
            }

            void swap(int i, int k)
            {
                Part p = heap[i]; heap[i] = heap[k]; heap[k] = p;
            }

            // the distance of p from a point of triangle t (its nearest point as the distance query gives it, with its barycentric
            // coordinates put into the triangle), so never below the distance from the triangle but for the rounding of a few operations;
            // infinite if it is not a number
            double distance(int t, Vector3d p)
            {
                Vector3d a = points[3 * t], b = points[3 * t + 1], c = points[3 * t + 2];
                var query = new DistPoint3Triangle3(p, new Triangle3d(a, b, c));
                query.GetSquared();
                double u = MathUtil.Clamp(query.TriangleBaryCoords.y, 0, 1), v = MathUtil.Clamp(query.TriangleBaryCoords.z, 0, 1 - u);
                double d = p.Distance(a + u * (b - a) + v * (c - a));
                return d >= 0 ? d : double.PositiveInfinity;
            }
        }
    }
}
