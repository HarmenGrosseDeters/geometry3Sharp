using System;
using System.Collections.Generic;

namespace g3
{
    // the cure for what every other stage leaves, with the points at open edges free (#3913): docs/internal/design/SAFE_ROUNDING.md section 9.8. The joint sample
    // (MeshRoundingRepairJointSample.cs) once more with whole points, then a walk of points (MeshRoundingRepair.PointWalk.cs)
    public partial class MeshRoundingRepair
    {
        /// <summary>
        /// a last stage for what every other one leaves (crossings, degenerate triangles, contacts the rounding made, crossed contacts): it moves whole points,
        /// also those at open edges and at edges of more than two triangles, all copies of a point together, within the same bound as every edit. Without
        /// it (false, the default) no stage moves a vertex at an open edge. Last it takes out triangles with two corners at one exact point (PointIdF), which no move
        /// cures, and joins their neighbours: the surface stays the same, no edge gets open, and a vertex can get a copy. A result that is clean without it is the same with it, bit for bit; one
        /// that is not can become clean, or stay unclean with fewer defects, and the rims of an open mesh can then have moved by up to the bound
        /// </summary>
        public bool MovePointsAtOpenEdges = false;
        /// <summary> the work limit of that stage (MovePointsAtOpenEdges): exact pair tests, with the box neighbours as in MaxPairTests, on top of that limit </summary>
        public long OpenEdgeMaxPairTests = 300000;
        /// <summary> what of OpenEdgeMaxPairTests the last Apply used; 0 if the stage did not run </summary>
        public long OpenEdgePairTests { get; private set; }

        // more defects than this are not tried: a tangle (of the known cures none started with more than 97). The proposals per defect, in rounds over all of them
        internal int OpenEdgeMaxDefects = 1000;
        static readonly int[] OpenEdgeRounds = { 512, 8192 };
        // for crossed contacts: what 512 proposals do not find, the walk found in half of the work
        static readonly int[] CrossedContactRounds = { 512 };
        // a proposal of the sample and a step of the walk cost one test per so many triangles that they move, also when they are refused before any pair test
        const int OpenEdgeTrianglesPerTest = 2;

        // whether the crossed contact edges are defects to remove as well, or only not to be made
        bool sampleCrossedContacts;

        // #4491: a caller that has other steps for what this repair leaves gets their case untouched: as many degenerate triangles and nothing else (0: no such step), sheets
        // crossed in an edge and no crossing or contact. The stage does not run then. OpenEdgesLeftToOthers: that was so, and it is not too much for the stage
        internal int LeaveDegenerateToOthers = 0;
        internal bool LeaveCrossedToOthers = false;
        internal bool OpenEdgesLeftToOthers { get { return openEdgesLeft && RemainingDegenerate <= OpenEdgeMaxDefects; } }
        bool openEdgesLeft;
        // whether open_edges was not left to others: its results stand, also where sheets are crossed after it
        internal bool openEdgesTried;
        internal int removedBeforeOpenEdges, disparityBeforeOpenEdges, pairsBeforeOpenEdges, badBeforeOpenEdges, contactsBeforeOpenEdges;

        // The stage left more defects of some kind than there were before it. Sheets crossed in an edge are only looked for where no crossing and no contact is left, so
        // one that it separates can bring them to light; the same for a part removed after it
        internal bool OpenEdgesLeftAnotherKind
        {
            get {
                return openEdgesTried && IsClean == false && (crossed_left() > 0 || RemovedResolvable > removedBeforeOpenEdges || ScaleDisparity > disparityBeforeOpenEdges
                    || RemainingIntersections > pairsBeforeOpenEdges || RemainingDegenerate > badBeforeOpenEdges || RemainingFalseContacts > contactsBeforeOpenEdges);
            }
        }

        bool moves_open_edges() { return MovePointsAtOpenEdges && openEdgesLeft == false; }

        bool left_to_others(List<Index2i> pairs, List<int> bad)
        {
            if ((LeaveDegenerateToOthers <= 0 && LeaveCrossedToOthers == false) || pairs.Count > 0 || has_false_contacts())
                return false;
            if (bad.Count <= LeaveDegenerateToOthers)
                return true;
            if (LeaveCrossedToOthers == false || PointIdF == null)
                return false;
            // (counted only: the stage that repairs them comes later)
            contact_order_stage(false);
            return InitialCrossedContacts > 0;
        }

        bool has_false_contacts() { return PointIdF != null && atPosition != null && false_contacts().Count > 0; }

        // the stage; for a crossing or a contact first the searches of ConflictSearch where they were off (one or two vertices, finer steps): they need little and clear some that
        // cost this stage much. With hundreds of defects the one of several vertices together (joint_sample_stage) can take most of the time and repair next to nothing: with more
        // than this many defects it gives up after this many pair tests without a repair. (The conflict stage is cheap and has a limit on wasted proposals already.) (#4491)
        internal int PatientSearchMostDefects = 100;
        internal long GiveUpPairTests = 500000;
        // (0: never)
        long giveUpAfter;
        // (for tests: how often it gave up)
        internal int SearchesGivenUp;

        // the end of a search's work: end, or sooner without a repair from here on
        long give_up_at(long end) { return giveUpAfter > 0 ? Math.Min(end, pairTests + giveUpAfter) : end; }

        void open_edges(ref List<Index2i> pairs, ref List<int> bad)
        {
            if (left_to_others(pairs, bad)) {
                openEdgesLeft = true;
                return;
            }
            openEdgesTried = true;
            removedBeforeOpenEdges = RemovedResolvable;
            disparityBeforeOpenEdges = ScaleDisparity;
            pairsBeforeOpenEdges = pairs.Count;
            badBeforeOpenEdges = bad.Count;
            contactsBeforeOpenEdges = PointIdF != null && atPosition != null ? false_contacts().Count : 0;
            if ((long)pairs.Count + bad.Count > OpenEdgeMaxDefects)
                return;
            Vector3d[] from = positions_now();
            if (ConflictSearch == false && NoConflictSearchOnThisThread == false && stopped == false && (pairs.Count > 0 || has_false_contacts())) {
                bool many = pairs.Count + bad.Count + contactsBeforeOpenEdges > PatientSearchMostDefects;
                conflict_stage(ref pairs, ref bad);
                giveUpAfter = many ? GiveUpPairTests : 0;
                if (NoJointSampleOnThisThread == false && stopped == false && (pairs.Count > 0 || has_false_contacts()))
                    joint_sample_stage(ref pairs, ref bad);
                giveUpAfter = 0;
            }
            if (pairs.Count > 0 || bad.Count > 0 || has_false_contacts())
                open_edge_stage(ref pairs, ref bad, false);
            smallest_moves(from, ref pairs, ref bad);
        }

        void open_edge_stage(ref List<Index2i> pairs, ref List<int> bad, bool crossedContacts)
        {
            if ((long)pairs.Count + bad.Count > OpenEdgeMaxDefects)
                return;
            Vector3d[] from = crossedContacts && moves_open_edges() ? positions_now() : null;
            long before = pairTests;
            samplePoints = true;
            sampleCrossedContacts = crossedContacts;
            try {
                pointTriangles.UnionWith(bad.FindAll(is_point_triangle));
                joint_sample_stage(ref pairs, ref bad);
            } finally {
                samplePoints = sampleCrossedContacts = false;
                sampleContacts.Clear();
                sampleCrossedNow.Clear();
                sampleSeen.Clear();
                pointTriangles.Clear();
                // (the stages after it keep what was left for them)
                OpenEdgePairTests += pairTests - before;
                pairBudget += pairTests - before;
            }
            if (from != null)
                smallest_moves(from, ref pairs, ref bad);
        }

        // this stage runs, not the joint sample of single vertices: the unit of a proposal is a point, that is all vertices of one position and one exact point, and
        // one at an open edge or between two fans may move too. An edge of more than two triangles is stored as several open edges, whose copies stay together this way
        bool samplePoints;
        // of a moved vertex the smallest vertex of its point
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

        // the cure of crossed contacts (CureCrossedContacts): two sheets turned past each other by the last place, which small moves turn back
        bool sample_small_first() { return sampleCrossedContacts && moves_open_edges() == false; }

        // how often the largest room can be halved, beyond the sizes of the search, until a move is below the last place of the coordinates
        const int SmallFirstMostLevels = 40;
        int levels_to_ulp(List<int> points, Dictionary<int, double> room)
        {
            double largest = 0, r = 0;
            foreach (int v in points) {
                largest = Math.Max(largest, largest_of(Mesh.GetVertex(v)));
                r = Math.Max(r, room[v]);
            }
            double last = ulp(largest);
            int levels = 0;
            for (double s = r / (1 << SearchSizes); levels < SmallFirstMostLevels && s >= last; s /= 2)
                ++levels;
            return levels;
        }

        static double smallest_ball(List<SampleBall> balls)
        {
            double r = double.MaxValue;
            foreach (SampleBall b in balls)
                r = Math.Min(r, b.Radius);
            return r;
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

        // (a point stays where one of the vertices at its position has no known exact point: that one could be a copy of it)
        bool sample_movable(int v)
        {
            return samplePoints ? hard_fixed(v) == false && known_point(v) : conflict_movable(v);
        }

        bool known_point(int v)
        {
            if (PointIdF == null || atPosition == null)
                return true;
            List<int> at = atPosition[key(Mesh.GetVertex(v))];
            foreach (int u in at)
                if (at.Count > 1 && PointIdF(u) < 0 && Mesh.GetVtxEdgeCount(u) > 0)
                    return false;
            return true;
        }

        // (samplePoints) the contact edges of closed parts at each triangle, and those that are crossed now: a proposal may leave no more of them (section 9.3; in an
        // open part they may cross in the exact result too)
        readonly Dictionary<int, List<ContactEdge>> sampleContacts = new Dictionary<int, List<ContactEdge>>();
        readonly HashSet<ContactEdge> sampleCrossedNow = new HashSet<ContactEdge>();
        readonly HashSet<ContactEdge> sampleSeen = new HashSet<ContactEdge>();
        readonly Dictionary<Vector3d, Vector3d> samplePlaces = new Dictionary<Vector3d, Vector3d>();

        // (the triangles of open parts, over the whole mesh: they stay the same while only points move, so a stage finds them once and not after each of its repairs)
        HashSet<int> sampleOpenParts;

        List<ContactEdge> sample_find_contacts()
        {
            sampleContacts.Clear();
            sampleCrossedNow.Clear();
            var crossed = new List<ContactEdge>();
            // (a search over the whole mesh after each repair: on open models it took half of the time of the cure)
            HashSet<int> open = sampleOpenParts = sampleOpenParts ?? triangles_of_open_parts();
            List<ContactEdge> edges = contact_edges(open);
            if (CheckOnThisThread && open.SetEquals(triangles_of_open_parts()) == false)
                throw new InvalidOperationException("MeshRoundingRepair: the open parts changed within a stage");
            if (CheckOnThisThread && edges.FindAll(e => e.Tris.Exists(open.Contains) == false).Count != contact_edges().FindAll(e => e.Tris.Exists(open.Contains) == false).Count)
                throw new InvalidOperationException("MeshRoundingRepair: a contact edge of closed parts was passed over");
            if (edges.Count == 0)
                return crossed;
            var none = new Vector3d(double.NaN, double.NaN, double.NaN);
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

        // degenerate triangles with two corners at one point: they have no area wherever the points go, so no search takes them for its defect. (Two sheets touch there. To
        // take the triangle out leaves two fans at a vertex, and in most real cases a seam holds the two corners together)
        readonly HashSet<int> pointTriangles = new HashSet<int>();

        bool is_point_triangle(int t)
        {
            Index3i tv = Mesh.GetTriangle(t);
            for (int k = 0; k < 3; ++k) {
                sample_copies(tv[k], sampleCopies);
                if (sampleCopies.Contains(tv[(k + 1) % 3]))
                    return true;
            }
            return false;
        }
    }
}
