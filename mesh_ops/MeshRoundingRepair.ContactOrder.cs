using System;
using System.Collections.Generic;

namespace g3
{
    // Crossed contacts (#3379, docs/design/SAFE_ROUNDING.md section 9.3). Where the exact solid touches itself along an edge, the edge is in the mesh
    // twice or more, at equal positions, and around it inside and outside alternate. The rounding, or an edit of the repair, can turn two nearly
    // coplanar triangles there past each other: the two sheets then cross in the edge itself. No two triangles meet beyond what they share, so the
    // pair test cannot see it; the order around the edge can.
    public partial class MeshRoundingRepair
    {
        /// <summary>
        /// with SharedPositionsTouch and the exact points of the vertices known (ExactMeshBoolean), in a result that is clean otherwise: the edges
        /// where the solid touches itself around which inside and outside do not alternate, before and after the stage that repairs them. Two
        /// sheets cross in such an edge, so there is a thin zone near it where the winding number is neither 0 nor 1. IsClean does not look at
        /// it: a result with some left is within the bound of the displacement, and it is what every version before this count returned
        /// </summary>
        public int InitialCrossedContacts, RemainingCrossedContacts;

        /// <summary> of the Moves: those that put the order around a contact edge right (a position with two vertices, moved together, counts once) </summary>
        public int ContactOrderMoves;

        // for tests: Apply without the stage on this thread (the edges are counted)
        [ThreadStatic] internal static bool NoContactOrderOnThisThread;

        // the evaluations of the stage per crossed edge it starts with
        const int ContactOrderEvaluationsPerEdge = 1024;

        // an edge of two or more sheets: its ends (the smaller position first) and its triangles
        sealed class ContactEdge
        {
            public Vector3d A, B;
            public List<int> Tris = new List<int>(4);
        }

        // the edges, by position, that more than two triangles share, in the order of their positions; not those of an open sheet's rim (the
        // triangles do not run through it equally often in both directions)
        List<ContactEdge> contact_edges()
        {
            var at = new Dictionary<KeyValuePair<Vector3d, Vector3d>, ContactEdge>();
            foreach (KeyValuePair<Vector3d, List<int>> e in atPosition) {
                if (e.Value.Count < 2)
                    continue;
                foreach (int v in e.Value)
                    foreach (int eid in Mesh.VtxEdgesItr(v)) {
                        Index2i ev = Mesh.GetEdgeV(eid);
                        Vector3d q = key(Mesh.GetVertex(ev.a == v ? ev.b : ev.a));
                        // (one end alone may have several vertices: the two edges meet at the other end. Where both have, each edge once, from the smaller end)
                        bool smaller = compare_positions(e.Key, q) < 0;
                        if (q == e.Key || (smaller == false && atPosition[q].Count > 1))
                            continue;
                        var k = smaller ? new KeyValuePair<Vector3d, Vector3d>(e.Key, q) : new KeyValuePair<Vector3d, Vector3d>(q, e.Key);
                        ContactEdge c;
                        if (at.TryGetValue(k, out c) == false)
                            at[k] = c = new ContactEdge() { A = k.Key, B = k.Value };
                        Index2i et = Mesh.GetEdgeT(eid);
                        c.Tris.Add(et.a);
                        if (et.b != DMesh3.InvalidID)
                            c.Tris.Add(et.b);
                    }
            }
            var result = new List<ContactEdge>();
            foreach (ContactEdge c in at.Values) {
                if (c.Tris.Count <= 2)
                    continue;
                int sum = 0;
                foreach (int t in c.Tris) {
                    int far, direction;
                    around(c, t, out far, out direction);
                    sum += direction;
                }
                if (sum == 0)
                    result.Add(c);
            }
            result.Sort((x, y) => { int c = compare_positions(x.A, y.A); return c != 0 ? c : compare_positions(x.B, y.B); });
            return result;
        }

        static int compare_positions(Vector3d a, Vector3d b)
        {
            int c = a.x.CompareTo(b.x);
            if (c == 0) c = a.y.CompareTo(b.y);
            return c != 0 ? c : a.z.CompareTo(b.z);
        }

        // the corner of t that is not on the edge, and whether t runs through the edge from A to B (1) or back (-1)
        void around(ContactEdge e, int t, out int far, out int direction)
        {
            Index3i tv = Mesh.GetTriangle(t);
            for (int k = 0; k < 3; ++k) {
                Vector3d p = key(Mesh.GetVertex(tv[k])), q = key(Mesh.GetVertex(tv[(k + 1) % 3]));
                bool forward = p == e.A && q == e.B;
                if (forward || (p == e.B && q == e.A)) {
                    far = tv[(k + 2) % 3];
                    direction = forward ? 1 : -1;
                    return;
                }
            }
            throw new InvalidOperationException("MeshRoundingRepair: a triangle is not at its contact edge");
        }

        // do inside and outside not alternate around e, with the vertices at the position from at the position to (exact)? Triangles in one
        // half-plane count together: sheets that lie on each other cross nowhere
        bool is_crossed(ContactEdge e, Vector3d from, Vector3d to)
        {
            Vector3d a = e.A == from ? to : e.A, b = e.B == from ? to : e.B;
            int n = e.Tris.Count;
            var far = new Vector3d[n];
            var direction = new int[n];
            var order = new List<int>(n);
            for (int i = 0; i < n; ++i) {
                int v;
                around(e, e.Tris[i], out v, out direction[i]);
                far[i] = Mesh.GetVertex(v);
                if (key(far[i]) == from)
                    far[i] = to;
                order.Add(i);
            }
            // (part 0: the half-plane of the first triangle, 1: the half turn after it, 2: opposite, 3: the half turn back)
            var part = new int[n];
            for (int i = 1; i < n; ++i) {
                double side = ExactPredicates.Orient3d(a, b, far[0], far[i]);
                part[i] = side > 0 ? 1 : side < 0 ? 3 : same_side(a, b, far[0], far[i]) ? 0 : 2;
            }
            Comparison<int> compare = (i, j) => {
                if (part[i] != part[j])
                    return part[i].CompareTo(part[j]);
                if ((part[i] & 1) == 0)
                    return 0;
                double side = ExactPredicates.Orient3d(a, b, far[i], far[j]);
                return side > 0 ? -1 : side < 0 ? 1 : 0;
            };
            order.Sort(compare);
            int winding = 0, low = int.MaxValue, high = int.MinValue;
            for (int i = 0; i < n; ) {
                int first = order[i];
                for (; i < n && compare(first, order[i]) == 0; ++i)
                    winding += direction[order[i]];
                low = Math.Min(low, winding);
                high = Math.Max(high, winding);
            }
            return high - low > 1;
        }

        // p and q in one plane with the line a b, neither on it: are they on the same side of it (in a projection that keeps them off the line)
        static bool same_side(Vector3d a, Vector3d b, Vector3d p, Vector3d q)
        {
            for (int k = 0; k < 3; ++k) {
                double s = ExactPredicates.Orient2d(drop(a, k), drop(b, k), drop(p, k)), t = ExactPredicates.Orient2d(drop(a, k), drop(b, k), drop(q, k));
                if (s != 0 && t != 0)
                    return s > 0 == t > 0;
            }
            return true;
        }

        // count the crossed edges, and for each move one position near it: a corner of its triangles, or an end of it (where two vertices are, both
        // together, so that the contact stays), from a few units in the last place up to the bound, along the 26 directions of the position search.
        // A move is proposed only if it lowers the number of crossed edges, and made only if improves accepts it like every edit: within the
        // drift, no intersection, no degenerate triangle, no other contact. So the count falls with every move, and nothing else gets worse
        void contact_order_stage()
        {
            List<ContactEdge> edges = contact_edges(), crossed = crossed_edges(edges);
            InitialCrossedContacts = RemainingCrossedContacts = crossed.Count;
            if (crossed.Count == 0 || MaxPasses <= 0 || NoContactOrderOnThisThread)
                return;
            if (tree == null)
                rebuild_tree();
            long evaluationsEnd = Math.Min(maxEvaluations, evaluations + (long)ContactOrderEvaluationsPerEdge * crossed.Count);
            long pairTestsEnd = pairBudget - (pairBudget >> 4);
            for (bool again = true; again && crossed.Count > 0; ) {
                again = false;
                foreach (ContactEdge e in crossed)
                    if (uncross(e, edges, evaluationsEnd, pairTestsEnd)) {
                        ContactOrderMoves++;
                        again = true;
                        break;
                    }
                if (again) {
                    edges = contact_edges();
                    crossed = crossed_edges(edges);
                }
            }
            RemainingCrossedContacts = crossed.Count;
        }

        List<ContactEdge> crossed_edges(List<ContactEdge> edges)
        {
            var none = new Vector3d(double.NaN, double.NaN, double.NaN);
            return edges.FindAll(e => is_crossed(e, none, none));
        }

        bool uncross(ContactEdge e, List<ContactEdge> edges, long evaluationsEnd, long pairTestsEnd)
        {
            var corners = new List<int>();
            foreach (int t in e.Tris) {
                Index3i tv = Mesh.GetTriangle(t);
                for (int k = 0; k < 3; ++k)
                    if (corners.Exists(v => key(Mesh.GetVertex(v)) == key(Mesh.GetVertex(tv[k]))) == false)
                        corners.Add(tv[k]);
            }
            corners.Sort(conflict_order);
            foreach (int v in corners) {
                Vector3d p = Mesh.GetVertex(v), from = key(p);
                List<int> here = atPosition[from];
                if (here.Count > 2 || here.TrueForAll(conflict_movable) == false)
                    continue;
                int u = here[0], w = here.Count == 2 ? here[1] : -1;
                // (the bound of an edit is that of its first vertex: the smaller one, where the two are in different components)
                if (w >= 0 && maxLength_of(w) < maxLength_of(u)) {
                    int swap = u; u = w; w = swap;
                }
                // the contact edges that a move of this position changes, and how many of them are crossed now
                var near = edges.FindAll(c => c.A == from || c.B == from || c.Tris.Exists(t => has_corner_at(t, from)));
                int before = near.FindAll(c => is_crossed(c, from, from)).Count;
                double largest = Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z))), bound = maxLength_of(u);
                double s0 = largest > 0 ? ulp(largest) : ulp(bound);
                if (!(s0 > 0))
                    continue;
                double rejected = SmallestRejectedDrift;
                for (double s = s0; s <= bound; s *= 4)
                    foreach (Vector3d d in SearchDirections) {
                        if (stopped || evaluations >= evaluationsEnd || pairTests >= pairTestsEnd)
                            return false;
                        Vector3d to = p + s * d;
                        if (key(to) == from || atPosition.ContainsKey(key(to)) || near.FindAll(c => is_crossed(c, from, to)).Count >= before)
                            continue;
                        if (w < 0 ? try_move(u, to, true) : try_move_together(u, w, to))
                            return true;
                        SmallestRejectedDrift = rejected;
                    }
            }
            return false;
        }

        bool has_corner_at(int t, Vector3d p)
        {
            Index3i tv = Mesh.GetTriangle(t);
            return key(Mesh.GetVertex(tv.a)) == p || key(Mesh.GetVertex(tv.b)) == p || key(Mesh.GetVertex(tv.c)) == p;
        }

        // the two vertices at one position, moved to another as one edit (the contact stays)
        bool try_move_together(int u, int w, Vector3d p)
        {
            movedTogether = true;
            try {
                return try_move_pair(u, p, w, p, true);
            } finally {
                movedTogether = false;
            }
        }

        // the two vertices of the proposed joint move are at one position and stay together (try_move_together)
        bool movedTogether;
    }
}
