using System;
using System.Collections.Generic;

namespace g3
{
    // Crossed contacts (#3379, docs/internal/design/SAFE_ROUNDING.md section 9.3). Where the exact solid touches itself along an edge, the edge is in the mesh
    // twice or more, at equal positions, and around it inside and outside alternate. The rounding, or an edit of the repair, can turn two nearly
    // coplanar triangles there past each other: the two sheets then cross in the edge itself. No two triangles meet beyond what they share, so the
    // pair test cannot see it; the order around the edge can.
    public partial class MeshRoundingRepair
    {
        /// <summary>
        /// with SharedPositionsTouch and the exact points of the vertices known (ExactMeshBoolean), in a result without crossings and without contacts
        /// made by the rounding: the edges where the solid touches itself around which inside and outside do not alternate, before and after the
        /// stage that repairs them. Two sheets cross in such an edge, so there is a thin zone near it where the winding number is neither 0 nor 1:
        /// a self-intersection that no test of two triangles sees, so IsClean is false while one is left. Where degenerate triangles are left the
        /// edges are only counted. Nor does one count against IsClean at an open part of the mesh, or where the target of an imprint crosses itself that way:
        /// there the sheets can cross in the exact result as well. In a result with crossings or contacts of the rounding left both are 0: nothing was looked at
        /// </summary>
        public int InitialCrossedContacts, RemainingCrossedContacts;

        /// <summary> of the Moves: those that put the order around a contact edge right (a position with two vertices, moved together, counts once) </summary>
        public int ContactOrderMoves;

        // sheets of the exact result may cross in a contact edge, because those of the input do (ExactMeshImprint)
        internal bool SheetsMayCross;
        // of the RemainingCrossedContacts: those with a triangle of an open part. Such a part has no inside, so it may cross the other sheet in the exact
        // result too
        internal int CrossedAtOpenParts;
        // the crossed edges left that are a defect
        internal int crossed_left() { return SheetsMayCross ? 0 : RemainingCrossedContacts - CrossedAtOpenParts; }

        // does a mesh as it is have crossed contact edges (not those at a triangle without any area)?
        internal static bool HasCrossedContacts(DMesh3 mesh)
        {
            var r = new MeshRoundingRepair(mesh);
            r.index_positions();
            var none = new Vector3d(double.NaN, double.NaN, double.NaN);
            return r.contact_edges().Exists(e => r.has_flat_triangle(e) == false && r.is_crossed(e, none, none));
        }

        /// <summary>
        /// whether crossed contacts of closed parts that the moves of single positions leave (RemainingCrossedContacts) are removed by moving several points around them at
        /// once, each its own way, within the bound of every edit: the search of MovePointsAtOpenEdges, small moves first, without the points at open edges. A result
        /// without such an edge left is the same with it, bit for bit. Set by ExactMeshBoolean
        /// </summary>
        internal bool CureCrossedContacts = false;
        // whether that also runs where degenerate triangles are left beside the crossed edges (else only counted). Not where another edit order may answer them (ExactMeshBoolean)
        internal bool CureCrossedBesideDegenerate = false;
        // the work limit of that cure: exact pair tests, as OpenEdgeMaxPairTests
        internal long CrossedContactMaxPairTests = 2000000;
        // whether the walk of points follows the sample there: ExactMeshBoolean first tries repairs that cross nothing, which cost less and move less
        internal bool CrossedContactWalk = false;

        // the middle of the first crossed edge left
        Vector3d crossedContactAt;

        // for tests: Apply without the stage on this thread (the edges are counted)
        [ThreadStatic] internal static bool NoContactOrderOnThisThread;

        // the evaluations of the stage per crossed edge it starts with; for tests: another number on this thread (0: this one)
        const int ContactOrderEvaluationsPerEdge = 1024;
        [ThreadStatic] internal static int ContactOrderEvaluationsOnThisThread;
        // for tests: search every position again after every move on this thread (the same result with more work)
        [ThreadStatic] internal static bool ContactOrderSearchAllOnThisThread;

        // the edges tested by the stage (is_crossed), those of the count before it not included. Each one counts as a pair test of the budget
        internal long ContactOrderTests;

        // an edge of two or more sheets: its ends (the smaller position first) and its triangles
        sealed class ContactEdge
        {
            public Vector3d A, B;
            public List<int> Tris = new List<int>(4);
        }

        // the edges, by position, that more than two triangles share; not those of an open sheet's rim (the
        // triangles do not run through it equally often in both directions)
        // (open: triangles of whole parts connected by edges. Edges with such a triangle are not wanted, so a position with only those is passed over)
        List<ContactEdge> contact_edges(HashSet<int> open = null)
        {
            // (a tuple, not a KeyValuePair: the default hash of a KeyValuePair of two points reads the first one only, so all edges at
            // one point shared a hash and a point with thousands of edges made this quadratic)
            var at = new Dictionary<(Vector3d, Vector3d), ContactEdge>();
            foreach (KeyValuePair<Vector3d, List<int>> e in atPosition) {
                if (e.Value.Count < 2 || (open != null && e.Value.TrueForAll(v => all_in(v, open))))
                    continue;
                foreach (int v in e.Value)
                    foreach (int eid in Mesh.VtxEdgesItr(v)) {
                        Index2i ev = Mesh.GetEdgeV(eid);
                        Vector3d q = key(Mesh.GetVertex(ev.a == v ? ev.b : ev.a));
                        // (one end alone may have several vertices: the two edges meet at the other end. Where both have, each edge once, from the smaller end)
                        bool smaller = compare_positions(e.Key, q) < 0;
                        if (q == e.Key || (smaller == false && atPosition[q].Count > 1))
                            continue;
                        var k = smaller ? (e.Key, q) : (q, e.Key);
                        ContactEdge c;
                        if (at.TryGetValue(k, out c) == false)
                            at[k] = c = new ContactEdge() { A = k.Item1, B = k.Item2 };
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
            return result;
        }

        // are all triangles at v in this set
        bool all_in(int v, HashSet<int> set)
        {
            foreach (int t in Mesh.VtxTrianglesItr(v))
                if (set.Contains(t) == false)
                    return false;
            return true;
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
        bool is_crossed(ContactEdge e, Vector3d from, Vector3d to) { return is_crossed(e, from, to, null); }

        // (places, where given instead of from and to: the new positions by the old ones)
        bool is_crossed(ContactEdge e, Vector3d from, Vector3d to, Dictionary<Vector3d, Vector3d> places)
        {
            Vector3d a, b;
            if (places == null) {
                a = e.A == from ? to : e.A;
                b = e.B == from ? to : e.B;
            } else {
                if (places.TryGetValue(e.A, out a) == false) a = e.A;
                if (places.TryGetValue(e.B, out b) == false) b = e.B;
            }
            int n = e.Tris.Count;
            var far = new Vector3d[n];
            var direction = new int[n];
            for (int i = 0; i < n; ++i) {
                int v;
                around(e, e.Tris[i], out v, out direction[i]);
                far[i] = Mesh.GetVertex(v);
                Vector3d q;
                if (places == null) {
                    if (key(far[i]) == from)
                        far[i] = to;
                } else if (places.TryGetValue(key(far[i]), out q)) {
                    far[i] = q;
                }
            }
            return is_crossed(a, b, far, direction);
        }

        // the triangles around the edge a b by their far corners and directions
        static bool is_crossed(Vector3d a, Vector3d b, Vector3d[] far, int[] direction)
        {
            int n = far.Length;
            var order = new List<int>(n);
            for (int i = 0; i < n; ++i)
                order.Add(i);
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

        /// <summary>
        /// no edit that crosses the sheets in an edge where the solid touches itself. Off in the first repair, where such an edit can be a step to a clean result (and which
        /// is as it was before); on where ExactMeshBoolean repairs again what the first one left crossed
        /// </summary>
        internal bool RefuseCrossingEdits = false;

        // would the proposed edit leave more crossed contact edges than there are now, among the edges of the triangles that it removes and adds? One at a triangle without
        // area is not counted, before and after
        bool crosses_a_contact()
        {
            var before = new List<Triangle3d>();
            var after = new List<Triangle3d>();
            foreach (int t in removed)
                before.Add(stored_triangle(t));
            foreach (Index3i v in added)
                after.Add(triangle_after(v));
            var seen = new HashSet<int>(removed);
            // per edge the triangles there that stay, those that go and those that come. Each point is visited once, so the work is that of the triangles around the edit, also at a hub
            var edges = new Dictionary<(Vector3d, Vector3d), List<Triangle3d>[]>();
            var ends = new List<Vector3d>();
            foreach (List<Triangle3d> list in new[] { before, after })
                foreach (Triangle3d t in list)
                    for (int k = 0; k < 3; ++k) {
                        (Vector3d, Vector3d) e = edge_key(t, k);
                        if (e.Item1 == e.Item2)
                            continue;
                        List<Triangle3d>[] at;
                        if (edges.TryGetValue(e, out at) == false) {
                            edges[e] = at = new[] { new List<Triangle3d>(), new List<Triangle3d>(), new List<Triangle3d>() };
                            ends.Add(e.Item1);
                        }
                        at[list == before ? 1 : 2].Add(t);
                    }
            var visited = new HashSet<Vector3d>();
            foreach (Vector3d p in ends) {
                List<int> there;
                if (visited.Add(p) == false || atPosition.TryGetValue(p, out there) == false)
                    continue;
                foreach (int v in there)
                    foreach (int t in Mesh.VtxTrianglesItr(v)) {
                        if (seen.Add(t) == false)
                            continue;
                        Triangle3d T = stored_triangle(t);
                        List<Triangle3d>[] at;
                        for (int k = 0; k < 3; ++k)
                            if (edges.TryGetValue(edge_key(T, k), out at))
                                at[0].Add(T);
                    }
            }
            int more = 0;
            foreach (KeyValuePair<(Vector3d, Vector3d), List<Triangle3d>[]> e in edges)
                more += (is_crossed(e.Key.Item1, e.Key.Item2, e.Value[0], e.Value[2]) ? 1 : 0) - (is_crossed(e.Key.Item1, e.Key.Item2, e.Value[0], e.Value[1]) ? 1 : 0);
            return more > 0;
        }

        Triangle3d stored_triangle(int t)
        {
            Index3i v = Mesh.GetTriangle(t);
            return new Triangle3d(Mesh.GetVertex(v.a), Mesh.GetVertex(v.b), Mesh.GetVertex(v.c));
        }

        // the edge k of t by its positions, the smaller one first
        static (Vector3d, Vector3d) edge_key(Triangle3d t, int k)
        {
            Vector3d p = key(t[k]), q = key(t[(k + 1) % 3]);
            return compare_positions(p, q) < 0 ? (p, q) : (q, p);
        }

        // the edge a b with those of the triangles of both lists that have it: more than two, as often in both directions, and none without area
        internal static bool is_crossed(Vector3d a, Vector3d b, List<Triangle3d> kept, List<Triangle3d> others)
        {
            var far = new List<Vector3d>();
            var direction = new List<int>();
            int sum = 0;
            foreach (List<Triangle3d> list in new[] { kept, others })
                foreach (Triangle3d t in list)
                    for (int k = 0; k < 3; ++k) {
                        Vector3d p = key(t[k]), q = key(t[(k + 1) % 3]);
                        bool forward = p == a && q == b;
                        if (forward == false && (p != b || q != a))
                            continue;
                        far.Add(t[(k + 2) % 3]);
                        direction.Add(forward ? 1 : -1);
                        sum += forward ? 1 : -1;
                    }
            return far.Count > 2 && sum == 0 && far.Exists(p => on_line(a, b, p)) == false && is_crossed(a, b, far.ToArray(), direction.ToArray());
        }

        static bool on_line(Vector3d a, Vector3d b, Vector3d p)
        {
            for (int k = 0; k < 3; ++k)
                if (ExactPredicates.Orient2d(drop(a, k), drop(b, k), drop(p, k)) != 0)
                    return false;
            return true;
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

        // is a corner of one of its triangles on the line of e?
        bool has_flat_triangle(ContactEdge e)
        {
            foreach (int t in e.Tris) {
                int v, direction;
                around(e, t, out v, out direction);
                if (on_line(e.A, e.B, Mesh.GetVertex(v)))
                    return true;
            }
            return false;
        }

        static int compare_edges(ContactEdge x, ContactEdge y)
        {
            int c = compare_positions(x.A, y.A);
            return c != 0 ? c : compare_positions(x.B, y.B);
        }

        // count the crossed edges, and for each move one position near it: a corner of its triangles, or an end of it (where two vertices are, both
        // together, so that the contact stays), from a few units in the last place up to the bound, along the 26 directions of the position search, and for
        // what is left then along the normals of the triangles at the contact edges.
        // A move is proposed only if it lowers the number of crossed edges, and made only if improves accepts it like every edit: within the
        // drift, no intersection, no degenerate triangle, no other contact. So the count falls with every move, and nothing else gets worse.
        // move false: only count, without the edges at a triangle without any area (its side of the edge is not defined).
        // A move changes no triangle and no contact, only one position: the edges with a corner there are looked at again, no others. A position that
        // no move from it could help is searched again only after a move that reaches the space its search looked at; elsewhere the answer is the same
        void contact_order_stage(bool move)
        {
            ContactOrderTests = 0;
            List<ContactEdge> edges = contact_edges();
            var none = new Vector3d(double.NaN, double.NaN, double.NaN);
            // (in the order of their positions, which is that of the edges)
            var crossed = new SortedSet<ContactEdge>(Comparer<ContactEdge>.Create(compare_edges));
            foreach (ContactEdge e in edges)
                if ((move || has_flat_triangle(e) == false) && is_crossed(e, none, none))
                    crossed.Add(e);
            InitialCrossedContacts = crossed.Count;
            RemainingCrossedContacts = 0;
            if (crossed.Count == 0)
                return;
            count_left(crossed);
            if (move == false || MaxPasses <= 0 || NoContactOrderOnThisThread)
                return;
            if (tree == null)
                rebuild_tree();
            var at = new Dictionary<Vector3d, List<ContactEdge>>();
            foreach (ContactEdge e in edges)
                foreach (Vector3d p in corners_of(e)) {
                    List<ContactEdge> list;
                    if (at.TryGetValue(p, out list) == false)
                        at[p] = list = new List<ContactEdge>();
                    list.Add(e);
                }
            int perEdge = ContactOrderEvaluationsOnThisThread > 0 ? ContactOrderEvaluationsOnThisThread : ContactOrderEvaluationsPerEdge;
            long evaluationsEnd = Math.Min(maxEvaluations, evaluations + (long)perEdge * crossed.Count);
            long pairTestsEnd = pairBudget - (pairBudget >> 4);
            // the crossed edges with every position at them searched, and the positions searched, with the space the answer depends on
            var left = new HashSet<ContactEdge>();
            var searched = new Dictionary<Vector3d, AxisAlignedBox3d>();
            var again = new List<Vector3d>();
            // (the 26 directions first; for what is left then, those across the sheets: a sheet pair that is not turned like the axes can leave
            // no room for the others)
            foreach (bool across in new[] { false, true }) {
                if (across) {
                    crossed.UnionWith(left);
                    left.Clear();
                    searched.Clear();
                    evaluationsEnd = Math.Min(maxEvaluations, evaluations + (long)perEdge * crossed.Count);
                }
                while (crossed.Count > 0) {
                    ContactEdge e = crossed.Min;
                    Vector3d from, to;
                    if (uncross(e, across, at, searched, evaluationsEnd, pairTestsEnd, out from, out to) == false) {
                        if (stopped || evaluations >= evaluationsEnd || pairTests >= pairTestsEnd)
                            break;
                        crossed.Remove(e);
                        left.Add(e);
                        continue;
                    }
                    ContactOrderMoves++;
                    // the edges at the position: out of the set while their ends change
                    List<ContactEdge> moved = at[from];
                    at.Remove(from);
                    at[to] = moved;
                    foreach (ContactEdge c in moved)
                        if (crossed.Remove(c) == false)
                            left.Remove(c);
                    foreach (ContactEdge c in moved) {
                        if (c.A == from) c.A = to;
                        if (c.B == from) c.B = to;
                        if (compare_positions(c.A, c.B) > 0) {
                            Vector3d swap = c.A; c.A = c.B; c.B = swap;
                        }
                        ContactOrderTests++;
                        if (is_crossed(c, none, none))
                            crossed.Add(c);
                    }
                    var changed = new AxisAlignedBox3d(from);
                    contain_stars(ref changed, to);
                    again.Clear();
                    foreach (KeyValuePair<Vector3d, AxisAlignedBox3d> p in searched)
                        if (p.Value.Intersects(changed) || ContactOrderSearchAllOnThisThread)
                            again.Add(p.Key);
                    foreach (Vector3d p in again) {
                        searched.Remove(p);
                        List<ContactEdge> there;
                        if (at.TryGetValue(p, out there))
                            foreach (ContactEdge c in there)
                                if (left.Remove(c))
                                    crossed.Add(c);
                    }
                }
            }
            crossed.UnionWith(left);
            count_left(crossed);
        }

        // the counts of the crossed edges left, and the place of the first one that is a defect
        void count_left(SortedSet<ContactEdge> crossed)
        {
            RemainingCrossedContacts = crossed.Count;
            CrossedAtOpenParts = 0;
            HashSet<int> open = crossed.Count > 0 ? triangles_of_open_parts() : null;
            bool located = false;
            foreach (ContactEdge e in crossed) {
                if (e.Tris.Exists(t => open.Contains(t)))
                    CrossedAtOpenParts++;
                else if (located == false) {
                    crossedContactAt = 0.5 * (e.A + e.B);
                    located = true;
                }
            }
        }

        // the triangles of the parts (connected by edges) that have a boundary
        HashSet<int> triangles_of_open_parts()
        {
            var open = new HashSet<int>();
            var stack = new Stack<int>();
            foreach (int e in Mesh.BoundaryEdgeIndices()) {
                int t = Mesh.GetEdgeT(e).a;
                if (open.Add(t))
                    stack.Push(t);
            }
            while (stack.Count > 0) {
                Index3i next = Mesh.GetTriNeighbourTris(stack.Pop());
                for (int k = 0; k < 3; ++k)
                    if (next[k] != DMesh3.InvalidID && open.Add(next[k]))
                        stack.Push(next[k]);
            }
            return open;
        }

        // the positions of the corners of the triangles at e, each once
        List<Vector3d> corners_of(ContactEdge e)
        {
            var result = new List<Vector3d>();
            foreach (int t in e.Tris) {
                Index3i tv = Mesh.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    Vector3d p = key(Mesh.GetVertex(tv[k]));
                    if (result.Contains(p) == false)
                        result.Add(p);
                }
            }
            return result;
        }

        // the triangles at the vertices at position p
        void contain_stars(ref AxisAlignedBox3d b, Vector3d p)
        {
            foreach (int v in atPosition[p])
                foreach (int t in Mesh.VtxTrianglesItr(v))
                    b.Contain(box(Mesh.GetTriangle(t)));
        }

        // what the search for a move of position p depends on: the triangles there and at the contact edges there, as far as a move takes them. (A
        // move elsewhere changes no triangle that meets one of these: none of the edges is crossed differently, and improves finds the same
        // neighbours)
        AxisAlignedBox3d space_of(Vector3d p, List<ContactEdge> near, double bound)
        {
            var b = new AxisAlignedBox3d(p);
            contain_stars(ref b, p);
            foreach (ContactEdge c in near)
                foreach (int t in c.Tris)
                    b.Contain(box(Mesh.GetTriangle(t)));
            b.Expand(2 * bound);
            return b;
        }

        // the normals of the triangles at the edges, in both directions, each once
        List<Vector3d> directions_across(List<ContactEdge> edges)
        {
            var result = new List<Vector3d>();
            foreach (ContactEdge c in edges)
                foreach (int t in c.Tris) {
                    Index3i tv = Mesh.GetTriangle(t);
                    Vector3d a = Mesh.GetVertex(tv.a), u = Mesh.GetVertex(tv.b) - a, w = Mesh.GetVertex(tv.c) - a;
                    // (each side by its largest coordinate: the same bits at every scale 2^k, and no overflow)
                    double lu = largest_of(u), lw = largest_of(w);
                    Vector3d n = lu > 0 && lw > 0 ? (u / lu).Cross(w / lw) : Vector3d.Zero;
                    double ln = largest_of(n);
                    if (!(ln > 0))
                        continue;
                    n /= ln;
                    n /= n.Length;
                    if (result.Exists(d => Math.Abs(d.Dot(n)) > 1 - 1e-12))
                        continue;
                    result.Add(n);
                    result.Add(-n);
                }
            return result;
        }

        static double largest_of(Vector3d v) { return Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z))); }

        // one move that lowers the number of crossed edges at a corner of e: the position moved, and where to. across: along the normals of
        // the triangles at the contact edges there, else along the 26 directions
        bool uncross(ContactEdge e, bool across, Dictionary<Vector3d, List<ContactEdge>> at, Dictionary<Vector3d, AxisAlignedBox3d> searched,
            long evaluationsEnd, long pairTestsEnd, out Vector3d from, out Vector3d to)
        {
            from = to = Vector3d.Zero;
            var corners = new List<int>();
            foreach (int t in e.Tris) {
                Index3i tv = Mesh.GetTriangle(t);
                for (int k = 0; k < 3; ++k)
                    if (corners.Exists(v => key(Mesh.GetVertex(v)) == key(Mesh.GetVertex(tv[k]))) == false)
                        corners.Add(tv[k]);
            }
            corners.Sort(conflict_order);
            foreach (int v in corners) {
                Vector3d p = Mesh.GetVertex(v);
                from = key(p);
                if (searched.ContainsKey(from))
                    continue;
                List<int> here = atPosition[from];
                if (here.Count > 2 || here.TrueForAll(conflict_movable) == false)
                    continue;
                int u = here[0], w = here.Count == 2 ? here[1] : -1;
                // (the bound of an edit is that of its first vertex: the smaller one, where the two are in different components)
                if (w >= 0 && maxLength_of(w) < maxLength_of(u)) {
                    int swap = u; u = w; w = swap;
                }
                // the contact edges that a move of this position changes, and how many of them are crossed now
                List<ContactEdge> near = at[from];
                int before = crossed_at(near, from, from, near.Count + 1);
                double largest = Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z))), bound = maxLength_of(u);
                double s0 = largest > 0 ? ulp(largest) : ulp(bound);
                if (!(s0 > 0))
                    continue;
                double rejected = SmallestRejectedDrift;
                IList<Vector3d> directions = across ? directions_across(near) : (IList<Vector3d>)SearchDirections;
                for (double s = s0; s <= bound; s *= 4)
                    foreach (Vector3d d in directions) {
                        if (stopped || evaluations >= evaluationsEnd || pairTests >= pairTestsEnd)
                            return false;
                        Vector3d q = p + s * d;
                        to = key(q);
                        if (to == from || atPosition.ContainsKey(to) || crossed_at(near, from, q, before) >= before)
                            continue;
                        if (w < 0 ? try_move(u, q, true) : try_move_together(u, w, q))
                            return true;
                        SmallestRejectedDrift = rejected;
                    }
                searched[from] = space_of(from, near, bound);
            }
            return false;
        }

        // how many of the edges are crossed with the position from moved to to (up to enough of them)
        int crossed_at(List<ContactEdge> edges, Vector3d from, Vector3d to, int enough)
        {
            int count = 0;
            foreach (ContactEdge c in edges) {
                ContactOrderTests++;
                scanUnits += scan_weight();
                if (is_crossed(c, from, to) && ++count >= enough)
                    break;
            }
            return count;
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
