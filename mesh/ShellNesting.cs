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
            if (any_contained(bounds, mesh.TriangleCount)) {
                var rays = new RayCrossings(mesh, shells);
                for (int a = 0; a < shells.Count; ++a)
                    foreach (int b in rays.Around(result.point_of(mesh, a, shells[a]), a))
                        result.inside.Add(new Index2i(a, b));
            }
            for (int v = 0; v < result.partOfVertex.Length; ++v)
                result.partOfVertex[v] = Math.Max(result.partOfVertex[v], -1);
            return result;
        }

        // some box lies in another one (else no part is inside another). With many parts true without a look: the pairs would cost more than the rays
        static bool any_contained(AxisAlignedBox3d[] bounds, int triangles)
        {
            if ((long)bounds.Length * bounds.Length > triangles)
                return true;
            for (int a = 0; a < bounds.Length; ++a)
                for (int b = 0; b < bounds.Length; ++b)
                    if (a != b && contains(ref bounds[b], ref bounds[a]))
                        return true;
            return false;
        }

        // a point of component a that is on no other one. Without crossings any of them decides, but parts can touch at a vertex id they share, where the
        // moved ray starts on one or the other side of the other part. So a vertex of a alone, or else the middle of a triangle
        Vector3d point_of(DMesh3 mesh, int a, int[] triangles)
        {
            foreach (int t in triangles) {
                Index3i v = mesh.GetTriangle(t);
                for (int k = 0; k < 3; ++k)
                    if (partOfVertex[v[k]] == a)
                        return mesh.GetVertex(v[k]);
            }
            return mesh.GetTriCentroid(triangles[0]);
        }

        /// <summary>
        /// The components with a nonzero winding number around a point: the signed crossings of the ray from it in +x, counted per component in one
        /// traversal of a box tree of the whole mesh, so the cost does not grow with the size of the components. The signs are exact; a ray
        /// through an edge or a vertex counts as the one from a point moved by (0, e, e^2) with e > 0 as small as needed.
        /// </summary>
        sealed class RayCrossings
        {
            readonly DMesh3 mesh;
            readonly int[] partOfTriangle;
            readonly DMeshAABBTree3 tree;
            readonly DMeshAABBTree3.TreeTraversal traversal;
            readonly Dictionary<int, int> winding = new Dictionary<int, int>();
            Vector3d p;
            int self;

            public RayCrossings(DMesh3 mesh, List<int[]> shells)
            {
                this.mesh = mesh;
                partOfTriangle = new int[mesh.MaxTriangleID];
                for (int t = 0; t < partOfTriangle.Length; ++t)
                    partOfTriangle[t] = -1;
                for (int i = 0; i < shells.Count; ++i)
                    foreach (int t in shells[i])
                        partOfTriangle[t] = i;
                tree = new DMeshAABBTree3(mesh, true);
                traversal = new DMeshAABBTree3.TreeTraversal {
                    NextBoxDF = (b, depth) => b.Max.x >= p.x && b.Min.y <= p.y && b.Max.y >= p.y && b.Min.z <= p.z && b.Max.z >= p.z,
                    NextTriangleF = count
                };
            }

            /// <summary> the components other than self around q (a point on none of them) </summary>
            public IEnumerable<int> Around(Vector3d q, int self)
            {
                p = q;
                this.self = self;
                winding.Clear();
                tree.DoTraversal(traversal);
                foreach (KeyValuePair<int, int> w in winding)
                    if (w.Value != 0)
                        yield return w.Key;
            }

            void count(int t)
            {
                int part = partOfTriangle[t];
                if (part < 0 || part == self)
                    return;
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                mesh.GetTriVertices(t, ref a, ref b, ref c);
                int s = side(ref a, ref b);
                if (side(ref b, ref c) != s || side(ref c, ref a) != s)
                    return;
                // (seen from +x the triangle turns by s, so its normal points to s x)
                if (s * ExactPredicates.Orient3d(a, b, c, p) >= 0)
                    return;
                winding.TryGetValue(part, out int w);
                winding[part] = w + s;
            }

            // the side of the edge u v in the yz plane on which the moved p lies (0 only for u and v at the same point there)
            int side(ref Vector3d u, ref Vector3d v)
            {
                int s = ExactPredicates.Orient2d(new Vector2d(u.y, u.z), new Vector2d(v.y, v.z), new Vector2d(p.y, p.z));
                return s != 0 ? s : v.z != u.z ? (v.z < u.z ? 1 : -1) : v.y.CompareTo(u.y);
            }
        }

        static bool is_closed(DMesh3 mesh, int[] triangles)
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
