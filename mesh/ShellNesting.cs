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
        readonly int[] partOfVertex;       // per vertex id: its closed component, or -1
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
            var bounds = new AxisAlignedBox3d[shells.Count];
            for (int i = 0; i < shells.Count; ++i) {
                bounds[i] = AxisAlignedBox3d.Empty;
                foreach (int t in shells[i]) {
                    Index3i v = mesh.GetTriangle(t);
                    for (int k = 0; k < 3; ++k) {
                        result.partOfVertex[v[k]] = i;
                        bounds[i].Contain(mesh.GetVertex(v[k]));
                    }
                }
            }
            for (int a = 0; a < shells.Count; ++a)
                for (int b = 0; b < shells.Count; ++b) {
                    if (a == b || !contains(ref bounds[b], ref bounds[a]))
                        continue;
                    // (no crossings: any point of a decides)
                    Vector3d p = mesh.GetVertex(mesh.GetTriangle(shells[a][0]).a);
                    double sum = 0;
                    foreach (int t in shells[b])
                        sum += mesh.GetTriSolidAngle(t, ref p);
                    if (Math.Abs(sum) > MathUtil.TwoPI)
                        result.inside.Add(new Index2i(a, b));
                }
            return result;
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
            for (int a = 0; a < parts; ++a)
                for (int b = 0; b < parts; ++b)
                    if (a != b && wasPart[a] >= 0 && wasPart[b] >= 0
                            && inside.Contains(new Index2i(a, b)) != before.inside.Contains(new Index2i(wasPart[a], wasPart[b])))
                        return false;
            return true;
        }
    }
}
