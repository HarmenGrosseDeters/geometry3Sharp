using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// Triangles that a file stores more than once: the same three corner positions, bit for bit. A second copy adds nothing to the surface, but it takes
    /// the edges of the first one: welding the triangles then leaves out the real neighbours (an edge has room for two), and a copy that faces the other way
    /// cancels the winding number of the face it lies on. MeshRobustRepair drops the copies before it reads the input.
    ///
    /// - Copies that face the same way: all but one are dropped.
    /// - Copies that face both ways: they can be a sheet without thickness, or the face where two solids touch, and then stay. They are dropped to one only
    ///   where the surface around them needs exactly one: over a connected group of such triangles every edge has two different triangles, and the group ends
    ///   at triangles that are stored once.
    ///
    /// The copy that shares the most edges with its neighbours is kept, else the first one.
    /// </summary>
    internal static class MeshRobustRepairRepeats
    {
        /// <summary> does Drop have anything to look at? (two triangles of equal corners, or of an equal hash) </summary>
        public static bool HasRepeats(DMesh3 mesh) { return HasEqualKeys(mesh); }

        /// <summary> drops the repeated triangles of mesh, returns how many (0: mesh is not touched). sameWayOnly: copies that face both ways stay </summary>
        public static int Drop(DMesh3 mesh, bool sameWayOnly = false)
        {
            if (HasEqualKeys(mesh) == false)
                return 0;

            // vertices of equal position have one id
            var ids = new Dictionary<Vector3d, int>();
            var pos = new int[mesh.MaxVertexID];
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = Position(mesh, vid);
                if (ids.TryGetValue(p, out int id) == false)
                    ids[p] = id = ids.Count;
                pos[vid] = id;
            }

            var first = new Dictionary<Index3i, int>();      // (sorted corners: index into groups)
            var groups = new List<Group>();
            bool repeated = false, bothWays = false;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                int a = pos[t.a], b = pos[t.b], c = pos[t.c];
                if (a == b || b == c || c == a)
                    continue;        // (no area: the cleanups' matter)
                Index3i key = Sorted(a, b, c, out bool even);
                if (first.TryGetValue(key, out int gi) == false) {
                    first[key] = gi = groups.Count;
                    groups.Add(new Group { Corners = key, Even = -1, Odd = -1 });
                }
                Group g = groups[gi];
                ref int kept = ref (even ? ref g.Even : ref g.Odd);
                if (kept >= 0) {
                    repeated = true;
                    (g.Drop ??= new List<int>()).Add(Neighbours(mesh, tid) > Neighbours(mesh, kept) ? kept : tid);
                    if (g.Drop[g.Drop.Count - 1] == kept)
                        kept = tid;
                } else {
                    kept = tid;
                }
                groups[gi] = g;
                bothWays |= g.Even >= 0 && g.Odd >= 0;
            }
            if (bothWays && sameWayOnly == false)
                repeated |= DropOpposite(mesh, groups);
            if (repeated == false)
                return 0;
            int dropped = 0;
            foreach (Group g in groups)
                if (g.Drop != null)
                    foreach (int tid in g.Drop)
                        if (mesh.RemoveTriangle(tid) == MeshResult.Ok)
                            ++dropped;
            return dropped;
        }

        struct Group
        {
            public Index3i Corners;
            public int Even, Odd;         // the copy kept for each way it faces, -1: none
            public List<int> Drop;
        }

        // the groups that face both ways: see the class comment
        static bool DropOpposite(DMesh3 mesh, List<Group> groups)
        {
            var edges = new Dictionary<Index2i, List<int>>();
            for (int i = 0; i < groups.Count; ++i)
                for (int j = 0; j < 3; ++j) {
                    Index2i e = Edge(groups[i].Corners, j);
                    if (edges.TryGetValue(e, out List<int> on) == false)
                        edges[e] = on = new List<int>(2);
                    on.Add(i);
                }
            bool any = false;
            var seen = new bool[groups.Count];
            var patch = new List<int>();
            for (int s = 0; s < groups.Count; ++s) {
                if (seen[s] || groups[s].Even < 0 || groups[s].Odd < 0)
                    continue;
                patch.Clear();
                patch.Add(s);
                seen[s] = true;
                bool surface = true, ends = false;
                for (int k = 0; k < patch.Count; ++k)
                    for (int j = 0; j < 3; ++j) {
                        List<int> on = edges[Edge(groups[patch[k]].Corners, j)];
                        surface &= on.Count == 2;
                        foreach (int o in on) {
                            bool both = groups[o].Even >= 0 && groups[o].Odd >= 0;
                            ends |= both == false;
                            if (both && seen[o] == false) {
                                seen[o] = true;
                                patch.Add(o);
                            }
                        }
                    }
                if ((surface && ends) == false)
                    continue;
                any = true;
                foreach (int i in patch) {
                    Group g = groups[i];
                    int ne = Neighbours(mesh, g.Even), no = Neighbours(mesh, g.Odd);
                    bool dropOdd = ne != no ? ne > no : g.Even < g.Odd;
                    (g.Drop ??= new List<int>()).Add(dropOdd ? g.Odd : g.Even);
                    groups[i] = g;
                }
            }
            return any;
        }

        // are there two triangles with the same key (an order-free hash of the corner positions)? Almost every mesh has none and ends here
        static bool HasEqualKeys(DMesh3 mesh)
        {
            var h = new ulong[mesh.MaxVertexID];
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = Position(mesh, vid);
                h[vid] = Mix(Mix(Mix((ulong)BitConverter.DoubleToInt64Bits(p.x)) ^ (ulong)BitConverter.DoubleToInt64Bits(p.y)) ^ (ulong)BitConverter.DoubleToInt64Bits(p.z));
            }
            var keys = new ulong[mesh.TriangleCount];
            int n = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                keys[n++] = unchecked(h[t.a] + h[t.b] + h[t.c]);
            }
            Array.Sort(keys);
            for (int i = 1; i < n; ++i)
                if (keys[i] == keys[i - 1])
                    return true;
            return false;
        }

        static ulong Mix(ulong x)
        {
            unchecked {
                x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9UL;
                x = (x ^ (x >> 27)) * 0x94d049bb133111ebUL;
                return (x ^ (x >> 31)) + 0x9e3779b97f4a7c15UL;
            }
        }

        // (+ 0.0: -0.0 and 0.0 are one position)
        static Vector3d Position(DMesh3 mesh, int vid)
        {
            Vector3d p = mesh.GetVertex(vid);
            return new Vector3d(p.x + 0.0, p.y + 0.0, p.z + 0.0);
        }

        static int Neighbours(DMesh3 mesh, int tid)
        {
            Index3i nbr = mesh.GetTriNeighbourTris(tid);
            return (nbr.a >= 0 ? 1 : 0) + (nbr.b >= 0 ? 1 : 0) + (nbr.c >= 0 ? 1 : 0);
        }

        static Index2i Edge(Index3i sorted, int j)
        {
            return j == 0 ? new Index2i(sorted.a, sorted.b) : j == 1 ? new Index2i(sorted.b, sorted.c) : new Index2i(sorted.a, sorted.c);
        }

        // the corners in ascending order; even: a rotation of (a, b, c)
        static Index3i Sorted(int a, int b, int c, out bool even)
        {
            even = true;
            if (a > b) { int x = a; a = b; b = x; even = !even; }
            if (b > c) { int x = b; b = c; c = x; even = !even; }
            if (a > b) { int x = a; a = b; b = x; even = !even; }
            return new Index3i(a, b, c);
        }
    }
}
