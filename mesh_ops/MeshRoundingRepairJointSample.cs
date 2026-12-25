using System;
using System.Collections.Generic;

namespace g3
{
    // the joint sample stage: docs/internal/design/SAFE_ROUNDING.md section 9.5
    public partial class MeshRoundingRepair
    {
        /// <summary>defects that the joint sample stage removed (ConflictSearch): several vertices around the defect, moved at once</summary>
        public int JointSampleRepairs;
        /// <summary>the vertices those repairs moved (also in Moves)</summary>
        public int JointSampleMoves;
        internal long JointSampleProposals;
        /// <summary>
        /// for what every other stage leaves (crossings, degenerate triangles, contacts the rounding made): the joint sample once more, where points at open edges
        /// and edges of more than two triangles may move too, all copies of a point together. false by default: without it no vertex at an open edge moves
        /// </summary>
        public bool MovePointsAtOpenEdges = false;
        /// <summary> the work limit of MovePointsAtOpenEdges: exact pair tests (with the box neighbours, as MaxPairTests) of that stage at most </summary>
        public long OpenEdgeMaxPairTests = 12500000;
        // more defects than this are not tried (a tangle: none of the known ones with more than 97 was ever cured), and the proposals per defect, in rounds over all of them
        internal const int OpenEdgeMaxDefects = 1000;
        static readonly int[] OpenEdgeRounds = { 512, 8192 };
        internal int JointSampleLastTry = -1;
        // whether the stage runs where degenerate triangles are left but no crossing and no contact. ExactMeshBoolean sets it to false with
        // RoundingRetryOrders: its other edit orders answer that case, and a call that they answer keeps its result
        internal bool JointSampleDegenerateOnly = true;
        // for tests: the repair without the stage
        [ThreadStatic] internal static bool NoJointSampleOnThisThread;

        // the proposals per defect and for the whole stage, and the most vertices of one proposal. A repair that exists was found by 0.5 to 4 % of the
        // proposals (section 9.5); more vertices do not raise that share
        internal int JointSampleTries = 8192, JointSampleFirstTries = 512;
        internal long JointSampleBudget = 50000;
        // a pair that a separating axis proves apart is charged as a test here (#2764): the sample ends at the same proposal as with every test made. With this it is charged
        // as a box neighbour, as in the edits, and the sample goes on for longer (2.3 times the pairs on noisy sheets): the last run of a refused offset only
        internal bool JointSampleLong = false;
        internal const int JointSampleVertices = 8;
        internal const int JointSamplePairTestsDivisor = 4;

        // the proposal: positions of a few vertices over the mesh, which does not change; the triangles at them
        readonly Dictionary<int, Vector3d> sampleAt = new Dictionary<int, Vector3d>();
        readonly HashSet<int> sampleTris = new HashSet<int>();
        readonly List<int> sampleOrder = new List<int>();
        readonly List<int> sampleNear = new List<int>();
        readonly HashSet<long> sampleCross = new HashSet<long>(EdgeKeyComparer.Instance);
        long samplePairTestsEnd;

        // a fixed sequence (no seed from outside): the same input gives the same result, also scaled by 2^k (the proposals are the room of a vertex
        // times numbers of the sequence)
        ulong sampleState;
        int sample_next(int n)
        {
            sampleState = sampleState * 6364136223846793005UL + 1442695040888963407UL;
            return (int)((sampleState >> 33) % (ulong)n);
        }

        Vector3d sample_pos(int v)
        {
            Vector3d p;
            return sampleAt.TryGetValue(v, out p) ? p : Mesh.GetVertex(v);
        }

        // the second run of the stage (MovePointsAtOpenEdges, section 9.8): the unit of a proposal is a point, all vertices of one position and one exact point,
        // and one at an open edge or between two fans may move too. An edge of more than two triangles is stored as several open edges, whose copies
        // stay together this way. sampleUnit: the smallest vertex of the point of a moved vertex
        bool samplePoints;
        readonly Dictionary<int, int> sampleUnit = new Dictionary<int, int>();
        readonly List<int> sampleCopies = new List<int>();

        // the vertices of v's point (samplePoints), in id order; v alone without copies
        void sample_copies(int v, List<int> copies)
        {
            copies.Clear();
            List<int> list;
            if (samplePoints && atPosition != null && atPosition.TryGetValue(key(Mesh.GetVertex(v)), out list) && list.Count > 1) {
                int id = PointIdF != null ? PointIdF(v) : -1;
                foreach (int u in list)
                    if (u == v || (Mesh.GetVtxEdgeCount(u) > 0 && (PointIdF == null || (id >= 0 && PointIdF(u) == id))))
                        copies.Add(u);
                copies.Sort();
            } else {
                copies.Add(v);
            }
        }

        // (samplePoints) the balls that a point must stay in: around the anchors of its corners in its triangles and ghosts, with what their carried bounds leave
        struct SampleBall { public Vector3d Centre; public double Radius; }

        void sample_add_balls(int v, List<SampleBall> balls)
        {
            double most = maxLength_of(v);
            foreach (int t in Mesh.VtxTrianglesItr(v)) {
                Index3i tv = Mesh.GetTriangle(t);
                balls.Add(new SampleBall() { Centre = refAnchor[3 * t + (tv.a == v ? 0 : tv.b == v ? 1 : 2)], Radius = most - refCarry[t] });
            }
            List<Ghost> list;
            if (ghostsAt.TryGetValue(v, out list))
                foreach (Ghost g in list)
                    if (g.lost == false) {
                        if (g.at.a == v) balls.Add(new SampleBall() { Centre = g.a0, Radius = most - g.carry });
                        if (g.at.b == v) balls.Add(new SampleBall() { Centre = g.a1, Radius = most - g.carry });
                        if (g.at.c == v) balls.Add(new SampleBall() { Centre = g.a2, Radius = most - g.carry });
                    }
        }

        // p pulled into the balls, a few times into the one it is farthest out of (sample_valid checks the bound, so a point that stays outside is refused)
        const int SamplePulls = 8;
        static Vector3d sample_pull(Vector3d p, List<SampleBall> balls)
        {
            for (int k = 0; k < SamplePulls; ++k) {
                double most = 0, dist = 0;
                int far = -1;
                for (int i = 0; i < balls.Count; ++i) {
                    double d = p.Distance(balls[i].Centre), over = d - balls[i].Radius;
                    if (over > most) { most = over; far = i; dist = d; }
                }
                if (far < 0)
                    break;
                p = balls[far].Centre + balls[far].Radius * (1 - 1.0 / (1 << 20)) / dist * (p - balls[far].Centre);
            }
            return p;
        }

        // (a vertex of no known exact point that shares its position stays: which of the others are its copies is not known)
        bool sample_movable(int v)
        {
            return samplePoints ? hard_fixed(v) == false && (PointIdF == null || PointIdF(v) >= 0 || atPosition[key(Mesh.GetVertex(v))].Count == 1) : conflict_movable(v);
        }

        Triangle3d sample_triangle(Index3i t) { return new Triangle3d(sample_pos(t.a), sample_pos(t.b), sample_pos(t.c)); }

        // canonical for the proposal: a moved point is alone at its position (sample_valid refuses an occupied one)
        int sample_canonical(int v)
        {
            int unit;
            if (sampleUnit.TryGetValue(v, out unit))
                return unit;
            if (atPosition == null)
                return v;
            int best = v;
            List<int> list;
            if (atPosition.TryGetValue(key(Mesh.GetVertex(v)), out list))
                foreach (int u in list)
                    if (u < best && sampleAt.ContainsKey(u) == false)
                        best = u;
            return best;
        }

        Index3i sample_canonical(Index3i t) { return new Index3i(sample_canonical(t.a), sample_canonical(t.b), sample_canonical(t.c)); }

        // the cheap tests: no moved vertex on another one, every triangle and ghost within the drift bound, and no more than mostBad degenerate
        // triangles at the moved vertices. No test of the orientation: a triangle turns over only if it is not higher than twice the largest move of
        // its corners (the height changes by at most twice that move, and is 0 on the way), and those may turn in every edit (improves)
        bool sample_valid(int mostBad)
        {
            if (atPosition != null)
                foreach (int v in sampleOrder) {
                    Vector3d p = key(sampleAt[v]);
                    List<int> there;
                    if (atPosition.TryGetValue(p, out there))
                        foreach (int u in there)
                            if (sampleAt.ContainsKey(u) == false)
                                return false;
                    foreach (int u in sampleOrder)
                        if (sampleUnit[u] != sampleUnit[v] && key(sampleAt[u]) == p)
                            return false;
                }
            int bad = 0;
            foreach (int t in sampleTris) {
                Index3i tv = Mesh.GetTriangle(t);
                Triangle3d T = sample_triangle(tv);
                if (!(triangle_bound(t, T.V0, T.V1, T.V2) <= maxLength_of(tv.a)))
                    return false;
                if ((0.5 * (T.V1 - T.V0).Cross(T.V2 - T.V0).Length < areaEps_of(tv.a) || ExactTriangleIntersection.IsDegenerate(ref T)) && ++bad > mostBad)
                    return false;
            }
            sampleBad = bad;
            foreach (int v in sampleOrder) {
                List<Ghost> list;
                if (ghostsAt.TryGetValue(v, out list))
                    foreach (Ghost g in list)
                        if (g.lost == false && !(g.carry + Math.Max(sample_pos(g.at.a).Distance(g.a0), Math.Max(sample_pos(g.at.b).Distance(g.a1), sample_pos(g.at.c).Distance(g.a2))) <= maxLength_of(v)))
                            return false;
            }
            return true;
        }
        int sampleBad;

        // do the triangles at the moved vertices make at most most crossings (each pair once)
        bool sample_crossings(int most)
        {
            sampleCross.Clear();
            farOf = -1;
            foreach (int r in sampleTris) {
                Index3i t = Mesh.GetTriangle(r);
                Triangle3d T = sample_triangle(t);
                if (ExactTriangleIntersection.IsDegenerate(ref T))
                    continue;
                var b = new AxisAlignedBox3d(T.V0);
                b.Contain(T.V1); b.Contain(T.V2);
                // (the moved triangles are listed by their boxes in the mesh: they are taken out and each pair of two of them is tested once)
                near(b, sampleNear);
                sampleNear.RemoveAll(sampleTris.Contains);
                foreach (int x in sampleTris)
                    if (x > r)
                        sampleNear.Add(x);
                Index3i ct = sample_canonical(t);
                foreach (int x in sampleNear) {
                    Index3i u = Mesh.GetTriangle(x);
                    Triangle3d U = sample_triangle(u);
                    if (ExactTriangleIntersection.IsDegenerate(ref U))
                        continue;
                    // (within a proposal too: the pairs of a hub's triangles grow with their square)
                    if (pairTests >= samplePairTestsEnd)
                        return false;
                    if (far_apart(r, ref T, ref U)) {
                        enumeratedNeighbours += JointSampleLong ? 1 : NeighbourWeight;
                        if (check && TriangleTriangleFilter.IntersectsBeyondShared(ct, ref T, sample_canonical(u), ref U))
                            throw new InvalidOperationException("MeshRoundingRepair check: a separating axis for two triangles that intersect");
                        continue;
                    }
                    ExactPairTests++;
                    if (TriangleTriangleFilter.IntersectsBeyondShared(ct, ref T, sample_canonical(u), ref U) == false)
                        continue;
                    if (sampleCross.Add(LockedKey(r, x)) && sampleCross.Count > most)
                        return false;
                }
            }
            return true;
        }

        // (samplePoints) the contact edges of closed parts at each triangle, and those that are crossed now: a proposal may leave no more of them (section 9.3; in an
        // open part they may cross in the exact result too)
        readonly Dictionary<int, List<ContactEdge>> sampleContacts = new Dictionary<int, List<ContactEdge>>();
        readonly HashSet<ContactEdge> sampleCrossedNow = new HashSet<ContactEdge>();
        readonly HashSet<ContactEdge> sampleSeen = new HashSet<ContactEdge>();
        readonly Dictionary<Vector3d, Vector3d> samplePlaces = new Dictionary<Vector3d, Vector3d>();

        List<ContactEdge> sample_find_contacts()
        {
            sampleContacts.Clear();
            sampleCrossedNow.Clear();
            var crossed = new List<ContactEdge>();
            List<ContactEdge> edges = contact_edges();
            if (edges.Count == 0)
                return crossed;
            var none = new Vector3d(double.NaN, double.NaN, double.NaN);
            HashSet<int> open = triangles_of_open_parts();
            foreach (ContactEdge e in edges) {
                if (e.Tris.Exists(open.Contains))
                    continue;
                foreach (int t in e.Tris) {
                    List<ContactEdge> at;
                    if (sampleContacts.TryGetValue(t, out at) == false)
                        sampleContacts[t] = at = new List<ContactEdge>();
                    at.Add(e);
                }
                if (has_flat_triangle(e) == false && is_crossed(e, none, none)) {
                    sampleCrossedNow.Add(e);
                    crossed.Add(e);
                }
            }
            crossed.Sort(compare_edges);
            return crossed;
        }

        // how many contact edges at the moved triangles are crossed now, and with the proposal (now - after; false if after is more)
        bool sample_uncrosses(out int gain)
        {
            gain = 0;
            if (sampleContacts.Count == 0)
                return true;
            sampleSeen.Clear();
            samplePlaces.Clear();
            foreach (int v in sampleOrder)
                samplePlaces[key(Mesh.GetVertex(v))] = sampleAt[v];
            int after = 0, now = 0;
            foreach (int t in sampleTris) {
                List<ContactEdge> at;
                if (sampleContacts.TryGetValue(t, out at) == false)
                    continue;
                foreach (ContactEdge e in at)
                    if (sampleSeen.Add(e)) {
                        ExactPairTests++;
                        if (sampleCrossedNow.Contains(e))
                            now++;
                        if (is_crossed(e, Vector3d.Zero, Vector3d.Zero, samplePlaces))
                            after++;
                    }
            }
            gain = now - after;
            return gain >= 0;
        }

        // for tests, after Apply: is this proposal within the cheap tests, with at most mostBad degenerate triangles; and its crossings with the rest
        // (pairTestsMost: the pair tests it may take)
        internal bool SampleForTests(IEnumerable<KeyValuePair<int, Vector3d>> at, int mostBad, int mostCross, long pairTestsMost = long.MaxValue / 2)
        {
            sample_clear();
            foreach (KeyValuePair<int, Vector3d> a in at) {
                sampleOrder.Add(a.Key);
                sampleUnit[a.Key] = a.Key;
                sampleAt[a.Key] = a.Value;
                foreach (int t in Mesh.VtxTrianglesItr(a.Key))
                    sampleTris.Add(t);
            }
            sync_near();
            samplePairTestsEnd = pairTests + pairTestsMost;
            bool ok = sample_valid(mostBad) && sample_crossings(mostCross);
            sample_clear();
            return ok;
        }
        internal double GhostsBoundForTests(int v, Vector3d p) { return ghosts_bound(v, v, -1, p); }
        internal double TrianglesBoundForTests(int v, Vector3d p)
        {
            double most = 0;
            foreach (int t in Mesh.VtxTrianglesItr(v)) {
                Index3i c = Mesh.GetTriangle(t);
                most = Math.Max(most, triangle_bound(t, c.a == v ? p : Mesh.GetVertex(c.a), c.b == v ? p : Mesh.GetVertex(c.b), c.c == v ? p : Mesh.GetVertex(c.c)));
            }
            return most;
        }

        // for tests, after Apply: this stage alone on the mesh as it is; the crossings left
        internal int JointSampleForTests()
        {
            sync_near();
            List<Index2i> pairs = intersecting_pairs();
            List<int> bad = degenerate_triangles();
            joint_sample_stage(ref pairs, ref bad);
            return pairs.Count;
        }

        void sample_clear() { sampleAt.Clear(); sampleTris.Clear(); sampleOrder.Clear(); sampleUnit.Clear(); }

        // proposals at one defect (corners: of its triangles): one of its corners and up to JointSampleVertices - 1 more
        // vertices of it and its neighbours, each moved by its room over 2^j times a point of the cube [-0.5, 0.5]^3. The first proposal that leaves fewer
        // defects, and no kind of defect more, is made
        // (contact: the corners are the vertices of a contact the rounding made, which a move of one of its points removes: as many other defects may stay)
        bool sample_defect(List<int> corners, Dictionary<int, List<int>> crossed, HashSet<int> bad, int from, int to, bool contact = false)
        {
            sampleState = (ulong)from + 1;
            var starts = new List<int>();
            var ring = new List<int>();
            var room = new Dictionary<int, double>();
            var seen = new HashSet<int>();
            var chosen = new List<int>();
            var balls = samplePoints ? new Dictionary<int, List<SampleBall>>() : null;
            void add(int v, bool start)
            {
                sample_copies(v, sampleCopies);
                v = sampleCopies[0];
                if (seen.Add(v) == false || sampleCopies.TrueForAll(sample_movable) == false)
                    return;
                double r;
                if (samplePoints) {
                    // (the size of the smallest ball, not what is left from here: a point at the end of its room can still go back)
                    var b = new List<SampleBall>();
                    foreach (int u in sampleCopies)
                        sample_add_balls(u, b);
                    r = double.MaxValue;
                    foreach (SampleBall ball in b)
                        r = Math.Min(r, ball.Radius);
                    balls[v] = b;
                } else {
                    r = room_at(v);
                }
                if (!(r > 0))
                    return;
                room[v] = r;
                ring.Add(v);
                if (start)
                    starts.Add(v);
            }
            foreach (int c in corners)
                add(c, true);
            if (starts.Count == 0)
                return false;
            foreach (int c in corners) {
                sample_copies(c, sampleCopies);
                foreach (int u in sampleCopies.ToArray())
                    foreach (int n in Mesh.VtxVerticesItr(u))
                        add(n, false);
            }
            ring.Sort(conflict_order);
            int most = Math.Min(JointSampleVertices, ring.Count);
            for (int i = from; i < to && (samplePoints || JointSampleProposals < JointSampleBudget) && pairTests < samplePairTestsEnd; ++i) {
                int k = most < 2 ? 1 : 2 + i % (most - 1);
                sample_clear();
                chosen.Clear();
                chosen.Add(starts[sample_next(starts.Count)]);
                while (chosen.Count < k) {
                    int v = ring[sample_next(ring.Count)];
                    if (chosen.Contains(v) == false)
                        chosen.Add(v);
                }
                foreach (int v in chosen) {
                    double s = room[v] / (1 << sample_next(SearchSizes)) / (1 << 20);
                    int x = sample_next(1 << 20), y = sample_next(1 << 20), z = sample_next(1 << 20);
                    Vector3d p = Mesh.GetVertex(v) + s * new Vector3d(x - (1 << 19), y - (1 << 19), z - (1 << 19));
                    if (samplePoints)
                        p = sample_pull(p, balls[v]);
                    sample_copies(v, sampleCopies);
                    foreach (int u in sampleCopies) {
                        sampleOrder.Add(u);
                        sampleUnit[u] = v;
                        sampleAt[u] = p;
                        foreach (int t in Mesh.VtxTrianglesItr(u))
                            sampleTris.Add(t);
                    }
                }
                JointSampleProposals++;
                // (the defects of the moved triangles now: the proposal must leave fewer)
                int oldCross = 0, oldBad = 0;
                foreach (int t in sampleTris) {
                    List<int> with;
                    if (crossed.TryGetValue(t, out with))
                        foreach (int x in with)
                            if (x > t || sampleTris.Contains(x) == false)
                                oldCross++;
                    if (bad.Contains(t))
                        oldBad++;
                }
                if (sample_valid(oldBad) == false)
                    continue;
                int uncrossed = 0;
                if (samplePoints && sample_uncrosses(out uncrossed) == false)
                    continue;
                int mostCross = Math.Min(oldCross, oldCross + oldBad + uncrossed - sampleBad - (contact ? 0 : 1));
                if (mostCross < 0 || sample_crossings(mostCross) == false)
                    continue;
                // (not over a separate part, and none to the wrong side of the surface: all moves as one step, #3463)
                if (moves_to_wrong_side(sampleAt, sampleTris))
                    continue;
                sample_commit();
                JointSampleLastTry = i;
                return true;
            }
            sample_clear();
            return false;
        }

        // the proposal into the mesh, vertex by vertex. The bound of a triangle and of a ghost is the largest distance of its corners from their
        // references: it holds before and after all moves (sample_valid), so it holds after each of them
        void sample_commit()
        {
            foreach (int v in sampleOrder) {
                Vector3d p = sampleAt[v];
                if (p == Mesh.GetVertex(v))
                    continue;
                begin_edit();
                foreach (int t in Mesh.VtxTrianglesItr(v)) {
                    removed.Add(t);
                    added.Add(Mesh.GetTriangle(t));
                    addedFrom.Add(removed.Count - 1);
                }
                movedV = v; movedPos = p;
                bool within = within_bound(proposed_drift(p.Distance(Mesh.GetVertex(v))), maxLength_of(v));
                movedV = -1;
                if (within == false)
                    throw new InvalidOperationException("MeshRoundingRepair: a joint sample left the drift bound");
                // (no record of improves for this edit: the partner lists are dropped)
                recordPending = false;
                set_vertex(v, p);
                foreach (int t in Mesh.VtxTrianglesItr(v))
                    mark_dirty(t);
                touched.Add(v);
                commit_drift();
                Moves++;
                JointSampleMoves++;
            }
            JointSampleRepairs++;
            sample_clear();
        }

        // rounds over the defects that are left, until none can be repaired; every repair lowers their number. A defect whose search failed is searched
        // again only after a repair
        void joint_sample_stage(ref List<Index2i> pairs, ref List<int> bad)
        {
            // (a budget of its own, as the measured stage: the steps before may have used up the repair's)
            samplePairTestsEnd = pairTests + (samplePoints ? OpenEdgeMaxPairTests : part_pair_budget(pairs, bad) / JointSamplePairTestsDivisor);
            int[] rounds = samplePoints ? OpenEdgeRounds : new[] { Math.Min(JointSampleFirstTries, JointSampleTries), JointSampleTries };
            var insideOut = new Dictionary<int, bool>();
            bool any = true;
            while (any) {
                any = false;
                sync_near();
                // (the triangles that each triangle crosses)
                var crossed = new Dictionary<int, List<int>>();
                foreach (Index2i p in pairs)
                    for (int k = 0; k < 2; ++k) {
                        int t = k == 0 ? p.a : p.b;
                        List<int> with;
                        if (crossed.TryGetValue(t, out with) == false)
                            crossed[t] = with = new List<int>();
                        with.Add(k == 0 ? p.b : p.a);
                    }
                var badSet = new HashSet<int>(bad);
                List<ContactEdge> crossedEdges = samplePoints ? sample_find_contacts() : null;
                // (first a few proposals at every defect: two defects at one place often go with a repair at one of them)
                for (int pass = 0; pass < rounds.Length && any == false; ++pass) {
                    int from = pass == 0 ? 0 : samplePoints ? rounds[pass - 1] : JointSampleFirstTries, to = rounds[pass];
                    foreach (int t in bad)
                        if (any == false && in_inside_out_component(t, insideOut) == false)
                            any = sample_defect(sample_corners(t, t), crossed, badSet, from, to);
                    foreach (Index2i p in pairs)
                        if (any == false && in_inside_out_component(p.a, insideOut) == false && in_inside_out_component(p.b, insideOut) == false)
                            any = sample_defect(sample_corners(p.a, p.b), crossed, badSet, from, to);
                    if (samplePoints && any == false && PointIdF != null && atPosition != null)
                        foreach (List<int> g in false_contacts())
                            if (any == false)
                                any = sample_defect(g, crossed, badSet, from, to, true);
                    if (sampleCrossedContacts)
                        foreach (ContactEdge e in crossedEdges)
                            if (any == false)
                                any = sample_defect(sample_corners(e.Tris), crossed, badSet, from, to);
                }
                if (samplePoints && any == false && walk_stage(pairs, bad, crossedEdges))
                    any = true;
                if (any) {
                    pairs = intersecting_pairs();
                    bad = degenerate_triangles();
                }
            }
        }

        // the stage once more with whole points, for what is left after every other stage
        // (crossedContacts: the crossed contact edges are defects to remove as well)
        bool sampleCrossedContacts;
        void open_edge_stage(ref List<Index2i> pairs, ref List<int> bad, bool crossedContacts)
        {
            if ((long)pairs.Count + bad.Count > OpenEdgeMaxDefects)
                return;
            samplePoints = true;
            sampleCrossedContacts = crossedContacts;
            try {
                if (bad.Count > 0 && remove_point_triangles(bad)) {
                    pairs = intersecting_pairs();
                    bad = degenerate_triangles();
                }
                joint_sample_stage(ref pairs, ref bad);
            } finally {
                samplePoints = sampleCrossedContacts = false;
                sampleContacts.Clear();
                sampleCrossedNow.Clear();
                sampleSeen.Clear();
            }
        }

        List<int> sample_corners(int a, int b) { return sample_corners(new List<int>() { a, b }); }

        List<int> sample_corners(List<int> tris)
        {
            var corners = new List<int>(6);
            foreach (int t in tris) {
                Index3i tv = Mesh.GetTriangle(t);
                for (int k = 0; k < 3; ++k)
                    if (corners.Contains(tv[k]) == false)
                        corners.Add(tv[k]);
            }
            corners.Sort(conflict_order);
            return corners;
        }
    }
}
