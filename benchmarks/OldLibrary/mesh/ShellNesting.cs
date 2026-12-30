using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// Which closed components of a mesh without self-intersections lie inside which others. Compared before and after a remesh pass by vertex id,
    /// it finds a part that passed completely through another one (a nested shell that left the outer one, a cavity that left its solid), which leaves
    /// no crossing. Two parts beside each other that swap their places are not found, and neither are open sheets: they have no inside.
    /// </summary>
    internal sealed class ShellNesting
    {
        readonly int[] partOfVertex;       // per vertex id: its closed component; -1: none, or several (parts that touch at a vertex id)
        readonly int parts;
        readonly HashSet<Index2i> inside = new HashSet<Index2i>();     // (a, b): component a lies inside component b

        ShellNesting(int vertices, int parts)
        {
            partOfVertex = new int[vertices];
            for (int v = 0; v < vertices; ++v)
                partOfVertex[v] = -1;
            this.parts = parts;
        }

        public int PairCount => inside.Count;

        /// <summary> the number of closed components (0 or 1 for a connected mesh) </summary>
        public int PartCount => parts;

        public static ShellNesting Of(DMesh3 mesh)
        {
            var find = new MeshConnectedComponents(mesh);
            find.FindConnectedT();
            var shells = new List<int[]>();
            if (find.Components.Count > 1)
                foreach (MeshConnectedComponents.Component c in find.Components)
                    if (is_closed(mesh, c.Indices))
                        shells.Add(c.Indices);
            var result = new ShellNesting(mesh.MaxVertexID, shells.Count);
            if (shells.Count < 2)
                return result;
            const int Several = -2;
            var bounds = new AxisAlignedBox3d[shells.Count];
            for (int i = 0; i < shells.Count; ++i) {
                bounds[i] = AxisAlignedBox3d.Empty;
                foreach (int t in shells[i]) {
                    Index3i v = mesh.GetTriangle(t);
                    for (int k = 0; k < 3; ++k) {
                        int part = result.partOfVertex[v[k]];
                        result.partOfVertex[v[k]] = part == -1 || part == i ? i : Several;
                        bounds[i].Contain(mesh.GetVertex(v[k]));
                    }
                }
            }
            foreach (KeyValuePair<int, List<int>> outer in boxes_inside(bounds)) {
                var shell = new RayCrossings(mesh, shells[outer.Key]);
                foreach (int a in outer.Value)
                    if (result.lies_inside(mesh, a, shells[a], shell))
                        result.inside.Add(new Index2i(a, outer.Key));
            }
            for (int v = 0; v < result.partOfVertex.Length; ++v)
                result.partOfVertex[v] = Math.Max(result.partOfVertex[v], -1);
            return result;
        }

        // per box that has others in it: those (only they can be inside that part). A sweep along the axis where the fewest boxes overlap, so parts in a
        // row, a plate or a grid cost far less than all pairs
        static SortedDictionary<int, List<int>> boxes_inside(AxisAlignedBox3d[] bounds)
        {
            int n = bounds.Length, axis = 0;
            long fewest = long.MaxValue;
            int[] order = null;
            for (int k = 0; k < 3; ++k) {
                var starts = new double[n]; var ends = new double[n]; var ids = new int[n];
                for (int i = 0; i < n; ++i) { starts[i] = bounds[i].Min[k]; ends[i] = bounds[i].Max[k]; ids[i] = i; }
                Array.Sort(starts, ids);
                Array.Sort(ends);
                long overlaps = 0;
                for (int i = 0, ended = 0; i < n; ++i) {
                    while (ended < n && ends[ended] < starts[i]) ended++;
                    overlaps += i - ended;
                }
                if (overlaps < fewest) { fewest = overlaps; axis = k; order = ids; }
            }
            var found = new SortedDictionary<int, List<int>>();
            void add(int outer, int inner) {
                if (contains(ref bounds[outer], ref bounds[inner]) == false) return;
                if (found.TryGetValue(outer, out List<int> list) == false)
                    found[outer] = list = new List<int>();
                list.Add(inner);
            }
            var open = new List<int>();
            foreach (int i in order) {
                double start = bounds[i].Min[axis];
                int kept = 0;
                for (int k = 0; k < open.Count; ++k) {
                    int o = open[k];
                    if (bounds[o].Max[axis] >= start) {
                        open[kept++] = o;
                        add(o, i);
                        add(i, o);      // (boxes that start at the same place)
                    }
                }
                open.RemoveRange(kept, open.Count - kept);
                open.Add(i);
            }
            return found;
        }

        // is component a inside the shell? Without crossings any point of a decides that is not on the shell (parts can touch, at a vertex id they share or
        // only by position): a vertex of a alone, or else the middle of a triangle
        bool lies_inside(DMesh3 mesh, int a, int[] triangles, RayCrossings shell)
        {
            int winding;
            foreach (int t in triangles) {
                Index3i v = mesh.GetTriangle(t);
                for (int k = 0; k < 3; ++k)
                    if (partOfVertex[v[k]] == a && shell.Winding(mesh.GetVertex(v[k]), out winding))
                        return winding != 0;
            }
            shell.Winding(mesh.GetTriCentroid(triangles[0]), out winding);
            return winding != 0;
        }

        /// <summary>
        /// The winding number of one component around points: the signed crossings of the ray from the point in +x, from a box tree of the component. The
        /// signs are exact; a ray through an edge or a vertex counts as the one from a point moved by (0, e, e^2) with e > 0 as small as needed.
        /// </summary>
        sealed class RayCrossings
        {
            readonly DMesh3 shell;
            readonly DMeshAABBTree3 tree;
            readonly DMeshAABBTree3.TreeTraversal traversal;
            Vector3d p;
            int winding;
            bool onShell;

            public RayCrossings(DMesh3 mesh, int[] triangles)
            {
                shell = new DMesh3();
                var ids = new Dictionary<int, int>();
                int id(int v) { if (ids.TryGetValue(v, out int w) == false) ids[v] = w = shell.AppendVertex(mesh.GetVertex(v)); return w; }
                foreach (int t in triangles) {
                    Index3i v = mesh.GetTriangle(t);
                    shell.AppendTriangle(id(v.a), id(v.b), id(v.c));
                }
                tree = new DMeshAABBTree3(shell, true);
                traversal = new DMeshAABBTree3.TreeTraversal {
                    NextBoxDF = (b, depth) => b.Max.x >= p.x && b.Min.y <= p.y && b.Max.y >= p.y && b.Min.z <= p.z && b.Max.z >= p.z,
                    NextTriangleF = count
                };
            }

            /// <summary> the winding number of the component around q; false if q is on it (then the number says nothing) </summary>
            public bool Winding(Vector3d q, out int number)
            {
                p = q;
                winding = 0;
                onShell = false;
                tree.DoTraversal(traversal);
                number = winding;
                return onShell == false;
            }

            void count(int t)
            {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                shell.GetTriVertices(t, ref a, ref b, ref c);
                winding += RayCrossing(ref a, ref b, ref c, ref p);
                onShell |= IsOnTriangle(ref a, ref b, ref c, ref p);
            }
        }

        /// <summary>
        /// The signed crossing (0, 1 or -1) of the ray from p in +x with the triangle a b c, exact; a ray through an edge or a vertex counts as the one from a
        /// point moved by (0, e, e^2) with e > 0 as small as needed
        /// </summary>
        internal static int RayCrossing(ref Vector3d a, ref Vector3d b, ref Vector3d c, ref Vector3d p)
        {
            int s = side(ref a, ref b, ref p);
            if (s == 0 || side(ref b, ref c, ref p) != s || side(ref c, ref a, ref p) != s)
                return 0;
            // (seen from +x the triangle turns by s, so its normal points to s x)
            return s * ExactPredicates.Orient3d(a, b, c, p) < 0 ? s : 0;
        }

        /// <summary>
        /// is p on the triangle a b c (its edges and corners included)? Exact, also for a triangle without area. (The moved ray of RayCrossing does not
        /// tell: at an edge where the surface turns back in the yz plane it can miss the triangles on both sides)
        /// </summary>
        internal static bool IsOnTriangle(ref Vector3d a, ref Vector3d b, ref Vector3d c, ref Vector3d p)
        {
            for (int k = 0; k < 3; ++k)
                if (p[k] < Math.Min(a[k], Math.Min(b[k], c[k])) || p[k] > Math.Max(a[k], Math.Max(b[k], c[k])))
                    return false;
            if (ExactPredicates.Orient3d(a, b, c, p) != 0)
                return false;
            // (in the plane: p is outside exactly if it is on different sides of two edges in one of the three projections. One that shows the triangle as a
            // line shows p on that line)
            for (int k = 0; k < 3; ++k) {
                int i = (k + 1) % 3, j = (k + 2) % 3;
                var A = new Vector2d(a[i], a[j]); var B = new Vector2d(b[i], b[j]); var C = new Vector2d(c[i], c[j]); var P = new Vector2d(p[i], p[j]);
                int ab = ExactPredicates.Orient2d(A, B, P), bc = ExactPredicates.Orient2d(B, C, P), ca = ExactPredicates.Orient2d(C, A, P);
                if (Math.Min(ab, Math.Min(bc, ca)) < 0 && Math.Max(ab, Math.Max(bc, ca)) > 0)
                    return false;
            }
            return true;
        }

        // the side of the edge u v in the yz plane on which the moved p lies (0 only for u and v at the same point there)
        static int side(ref Vector3d u, ref Vector3d v, ref Vector3d p)
        {
            int s = ExactPredicates.Orient2d(new Vector2d(u.y, u.z), new Vector2d(v.y, v.z), new Vector2d(p.y, p.z));
            return s != 0 ? s : v.z != u.z ? (v.z < u.z ? 1 : -1) : v.y.CompareTo(u.y);
        }

        internal static bool is_closed(DMesh3 mesh, int[] triangles)
        {
            foreach (int t in triangles) {
                Index3i n = mesh.GetTriNeighbourTris(t);
                if (n.a == DMesh3.InvalidID || n.b == DMesh3.InvalidID || n.c == DMesh3.InvalidID)
                    return false;
            }
            return true;
        }

        static bool contains(ref AxisAlignedBox3d outer, ref AxisAlignedBox3d inner)
        {
            return outer.Min.x <= inner.Min.x && outer.Min.y <= inner.Min.y && outer.Min.z <= inner.Min.z
                && outer.Max.x >= inner.Max.x && outer.Max.y >= inner.Max.y && outer.Max.z >= inner.Max.z;
        }

        /// <summary>
        /// for meshes without common vertex ids: true if there are as many components with the same number of others around and inside them (two components that
        /// take each other's place are not found)
        /// </summary>
        public bool SameCountsAs(ShellNesting other)
        {
            if (inside.Count != other.inside.Count || parts != other.parts)
                return false;
            List<Index2i> a = counts(), b = other.counts();
            for (int i = 0; i < a.Count; ++i)
                if (a[i] != b[i])
                    return false;
            return true;
        }

        List<Index2i> counts()
        {
            var around = new Index2i[parts];
            foreach (Index2i ab in inside) {
                around[ab.a].a++;
                around[ab.b].b++;
            }
            var sorted = new List<Index2i>(around);
            sorted.Sort((x, y) => x.a != y.a ? x.a.CompareTo(y.a) : x.b.CompareTo(y.b));
            return sorted;
        }

        /// <summary>
        /// true if the components that are in both states lie inside each other as before. A component is the one of before that most of its vertices
        /// (by id) belonged to; the ids in removed were removed in between and do not vote (they can be in use again on another component)
        /// </summary>
        public bool SameAs(ShellNesting before, bool[] removed)
        {
            if (inside.Count == 0 && before.inside.Count == 0)
                return true;
            var votes = new Dictionary<Index2i, int>();
            int n = Math.Min(partOfVertex.Length, before.partOfVertex.Length);
            for (int v = 0; v < n; ++v) {
                int now = partOfVertex[v], was = before.partOfVertex[v];
                if (now < 0 || was < 0 || (removed != null && v < removed.Length && removed[v]))
                    continue;
                var key = new Index2i(now, was);
                votes.TryGetValue(key, out int count);
                votes[key] = count + 1;
            }
            var wasPart = new int[parts];
            var most = new int[parts];
            for (int i = 0; i < parts; ++i)
                wasPart[i] = -1;
            foreach (KeyValuePair<Index2i, int> kv in votes)
                if (kv.Value > most[kv.Key.a] || (kv.Value == most[kv.Key.a] && kv.Key.b < wasPart[kv.Key.a])) {
                    most[kv.Key.a] = kv.Value;
                    wasPart[kv.Key.a] = kv.Key.b;
                }
            var nowParts = new Dictionary<int, List<int>>();
            for (int a = 0; a < parts; ++a)
                if (wasPart[a] >= 0) {
                    if (nowParts.TryGetValue(wasPart[a], out List<int> list) == false)
                        nowParts[wasPart[a]] = list = new List<int>();
                    list.Add(a);
                }
            foreach (Index2i ab in inside)
                if (wasPart[ab.a] >= 0 && wasPart[ab.b] >= 0 && before.inside.Contains(new Index2i(wasPart[ab.a], wasPart[ab.b])) == false)
                    return false;
            foreach (Index2i ab in before.inside)
                if (nowParts.TryGetValue(ab.a, out List<int> inner) && nowParts.TryGetValue(ab.b, out List<int> outer))
                    foreach (int a in inner)
                        foreach (int b in outer)
                            if (inside.Contains(new Index2i(a, b)) == false)
                                return false;
            return true;
        }
    }
}
