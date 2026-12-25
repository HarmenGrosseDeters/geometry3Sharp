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
        /// it (false, the default) no stage moves a vertex at an open edge. A result that is clean without it is the same with it, bit for bit; one
        /// that is not can become clean, or stay unclean with fewer defects, and the rims of an open mesh can then have moved by up to the bound
        /// </summary>
        public bool MovePointsAtOpenEdges = false;
        /// <summary> the work limit of that stage (MovePointsAtOpenEdges): exact pair tests, with the box neighbours as in MaxPairTests, on top of that limit </summary>
        public long OpenEdgeMaxPairTests = 12500000;
        /// <summary> what of OpenEdgeMaxPairTests the last Apply used; 0 if the stage did not run </summary>
        public long OpenEdgePairTests { get; private set; }

        // more defects than this are not tried: a tangle (of the known cures none started with more than 97). The proposals per defect, in rounds over all of them
        internal int OpenEdgeMaxDefects = 1000;
        static readonly int[] OpenEdgeRounds = { 512, 8192 };

        // whether the crossed contact edges are defects to remove as well, or only not to be made
        bool sampleCrossedContacts;

        void open_edge_stage(ref List<Index2i> pairs, ref List<int> bad, bool crossedContacts)
        {
            if ((long)pairs.Count + bad.Count > OpenEdgeMaxDefects || OpenEdgePairTests >= OpenEdgeMaxPairTests)
                return;
            long before = pairTests;
            samplePoints = true;
            sampleCrossedContacts = crossedContacts;
            try {
                if (bad.Count > 0 && remove_point_triangles(bad)) {
                    pairs = intersecting_pairs();
                    bad = degenerate_triangles();
                }
                pointTriangles.UnionWith(bad.FindAll(t => point_edge(t) >= 0));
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
        }

        // the unit of a proposal is a point, all vertices of one position and one exact point,
        // and one at an open edge or between two fans may move too. An edge of more than two triangles is stored as several open edges, whose copies
        // stay together this way. samplePoints: this stage runs, not the joint sample of single vertices. sampleUnit: the smallest vertex of the point of a moved vertex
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

        // (a vertex of no known exact point that shares its position stays: which of the others are its copies is not known)
        bool sample_movable(int v)
        {
            return samplePoints ? hard_fixed(v) == false && (PointIdF == null || PointIdF(v) >= 0 || atPosition[key(Mesh.GetVertex(v))].Count == 1) : conflict_movable(v);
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

        /// <summary>triangles that MovePointsAtOpenEdges took out of open parts: two of their corners were copies of one point, so they were only an edge</summary>
        public int PointTrianglesRemoved;

        // a degenerate triangle with two corners at one exact point is only the edge from that point to its third corner, and no move of whole points can
        // change that. In an open part it goes, if another triangle has that edge (the surface as a set of points stays as it is); in a closed part the
        // passes contract its edge of length 0
        bool remove_point_triangles(List<int> bad)
        {
            bool any = false;
            HashSet<int> open = null;
            var pair = new List<int>();
            var gone = new List<Index4i>();
            foreach (int t in bad) {
                if (Mesh.IsTriangle(t) == false)
                    continue;
                // (with the one across the edge without length, if there is one: that is that edge contracted)
                pair.Clear();
                gone.Clear();
                pair.Add(t);
                int k = point_edge(t);
                if (k < 0)
                    continue;
                int with = Mesh.GetTriNeighbourTris(t)[k];
                if (with != DMesh3.InvalidID && point_edge(with) >= 0)
                    pair.Add(with);
                if (open == null)
                    open = triangles_of_open_parts();
                foreach (int x in pair) {
                    Index4i o;
                    if (open.Contains(x) && covered(x, out o))
                        gone.Add(o);
                }
                if (gone.Count < pair.Count || splits_a_vertex(pair))
                    continue;
                foreach (Index4i o in gone)
                    take_out(o.a, o.b, o.c, o.d);
                any = true;
            }
            return any;
        }

        // those that remove_point_triangles leaves have no area wherever the points go: no search takes them for its defect
        readonly HashSet<int> pointTriangles = new HashSet<int>();

        // the corner k of t whose edge to the next one joins two copies of one point, or -1
        int point_edge(int t)
        {
            Index3i tv = Mesh.GetTriangle(t);
            for (int k = 0; k < 3; ++k) {
                sample_copies(tv[k], sampleCopies);
                if (sampleCopies.Contains(tv[(k + 1) % 3]))
                    return k;
            }
            return -1;
        }

        // whether another triangle has the edge that t is without its area (o: t, its corner, and the vertices of that edge)
        bool covered(int t, out Index4i o)
        {
            Index3i tv = Mesh.GetTriangle(t);
            int k = point_edge(t), a = tv[k], b = tv[(k + 1) % 3], c = tv[(k + 2) % 3];
            o = new Index4i(t, k, -1, -1);
            if (locked(a, b) || locked(b, c) || locked(c, a))
                return false;
            sample_copies(a, sampleCopies);
            int[] at = sampleCopies.ToArray();
            sample_copies(c, sampleCopies);
            foreach (int u in at)
                foreach (int w in sampleCopies) {
                    int e = Mesh.FindEdge(u, w);
                    if (e == DMesh3.InvalidID)
                        continue;
                    Index2i et = Mesh.GetEdgeT(e);
                    if (is_other(et.a, t, at) || is_other(et.b, t, at)) {
                        o.c = u;
                        o.d = w;
                        return true;
                    }
                }
            return false;
        }

        // a triangle other than t that has at most one corner in the point
        bool is_other(int x, int t, int[] point)
        {
            if (x == DMesh3.InvalidID || x == t)
                return false;
            Index3i tv = Mesh.GetTriangle(x);
            int at = 0;
            for (int k = 0; k < 3; ++k)
                if (Array.IndexOf(point, tv[k]) >= 0)
                    at++;
            return at == 1;
        }

        // without the triangles the others at one of their corners would be more fans than now
        bool splits_a_vertex(List<int> tris)
        {
            foreach (int t in tris) {
                Index3i tv = Mesh.GetTriangle(t);
                for (int k = 0; k < 3; ++k)
                    if (fans(tv[k], tris) > Math.Max(1, fans(tv[k], none)))
                        return true;
            }
            return false;
        }

        static readonly List<int> none = new List<int>();

        // the triangles at v, except some, in groups joined by edges
        int fans(int v, List<int> except)
        {
            var left = new List<int>();
            foreach (int t in Mesh.VtxTrianglesItr(v))
                if (except.Contains(t) == false)
                    left.Add(t);
            int n = 0;
            var next = new Stack<int>();
            while (left.Count > 0) {
                ++n;
                next.Push(left[left.Count - 1]);
                left.RemoveAt(left.Count - 1);
                while (next.Count > 0) {
                    int t = next.Pop();
                    Index3i tv = Mesh.GetTriangle(t), te = Mesh.GetTriEdges(t);
                    for (int k = 0; k < 3; ++k) {
                        if (tv[k] != v && tv[(k + 1) % 3] != v)
                            continue;
                        Index2i et = Mesh.GetEdgeT(te[k]);
                        int other = et.a == t ? et.b : et.a;
                        if (other != DMesh3.InvalidID && left.Remove(other))
                            next.Push(other);
                    }
                }
            }
            return n;
        }

        // t (corners k and k + 1 at the point of a, k + 2 at that of c) out of the mesh: a ghost on the edge a-c, which stays
        void take_out(int t, int k, int a, int c)
        {
            Index3i tv = Mesh.GetTriangle(t), at = Index3i.Zero;
            at[k] = at[(k + 1) % 3] = a;
            at[(k + 2) % 3] = c;
            var g = new Ghost { at = at, a0 = refAnchor[3 * t], a1 = refAnchor[3 * t + 1], a2 = refAnchor[3 * t + 2], carry = refCarry[t] };
            list_ghost(a, g);
            list_ghost(c, g);
            var before = new Vector3d[3];
            for (int j = 0; j < 3; ++j)
                before[j] = Mesh.GetVertex(tv[j]);
            remove_triangle(t, true);
            for (int j = 0; j < 3; ++j) {
                int v = tv[j];
                if (Mesh.IsVertex(v))
                    continue;
                position_remove(v, before[j]);
                // (its ghosts: at the copy that stays)
                int to = j == (k + 2) % 3 ? c : a;
                List<Ghost> list;
                if (ghostsAt.TryGetValue(v, out list)) {
                    ghostsAt.Remove(v);
                    foreach (Ghost h in list) {
                        h.at = new Index3i(h.at.a == v ? to : h.at.a, h.at.b == v ? to : h.at.b, h.at.c == v ? to : h.at.c);
                        list_ghost(to, h);
                    }
                }
            }
            PointTrianglesRemoved++;
        }

        void list_ghost(int v, Ghost g)
        {
            List<Ghost> list;
            if (ghostsAt.TryGetValue(v, out list) == false)
                ghostsAt[v] = list = new List<Ghost>();
            if (list.Contains(g) == false)
                list.Add(g);
        }
    }
}
