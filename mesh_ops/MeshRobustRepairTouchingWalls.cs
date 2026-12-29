using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// The reading of an input for its hollow spaces where walls touch along edges (#4098): a hollow space that has an edge in common with the outside, or with another one. Four or more triangles meet
    /// there, and the welded reading may join the wall of the space with the outer wall, so that no shell of its own is left and nobody asks for the space. Here the sides that face
    /// each other across an empty wedge are joined: the walls of one space, or the outer wall with itself.
    /// </summary>
    internal static class MeshRobustRepairTouchingWalls
    {
        /// <summary> the triangles of m with the walls at such edges taken apart (compact, in m's order), or null if m has no such edge </summary>
        public static DMesh3 Separated(DMesh3 m)
        {
            // (the reading keeps corners of its own for a triangle that fits nowhere: by position)
            var at = new Dictionary<Vector3d, int>();
            var place = new int[m.MaxVertexID];
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                if (at.TryGetValue(p, out place[v]) == false)
                    at[p] = place[v] = v;
            }
            var ids = new List<int>(m.TriangleIndices());
            // per edge (smaller place first) its triangles, as 3 * index in ids + their side
            var on = new Dictionary<Index2i, List<int>>();
            for (int i = 0; i < ids.Count; ++i) {
                Index3i t = m.GetTriangle(ids[i]);
                for (int j = 0; j < 3; ++j) {
                    int a = place[t[j]], b = place[t[(j + 1) % 3]];
                    if (a == b)
                        continue;
                    var e = new Index2i(Math.Min(a, b), Math.Max(a, b));
                    if (on.TryGetValue(e, out List<int> list) == false)
                        on[e] = list = new List<int>(2);
                    list.Add(3 * i + j);
                }
            }
            var root = new int[3 * ids.Count];
            for (int c = 0; c < root.Length; ++c)
                root[c] = c;
            int find(int c) { while (root[c] != c) c = root[c] = root[root[c]]; return c; }
            void join(int c, int d)
            {
                c = find(c);
                d = find(d);
                root[Math.Max(c, d)] = Math.Min(c, d);
            }
            // (they run along the edge in opposite directions: the start of one is the end of the other)
            void join_sides(int s, int u)
            {
                join(s, 3 * (u / 3) + (u % 3 + 1) % 3);
                join(u, 3 * (s / 3) + (s % 3 + 1) % 3);
            }
            bool along(int s, Index2i e) { return place[m.GetTriangle(ids[s / 3])[s % 3]] == e.a; }

            // (null: no clear order)
            int[] around(Index2i e, List<int> sides)
            {
                var walls = new List<DoubledPartChambers.Wall>(sides.Count);
                foreach (int s in sides)
                    walls.Add(new DoubledPartChambers.Wall { Third = m.GetVertex(m.GetTriangle(ids[s / 3])[(s % 3 + 2) % 3]), Along = along(s, e) });
                return DoubledPartChambers.Around(m.GetVertex(e.a), m.GetVertex(e.b), walls);
            }

            // are there two sides that lie on each other and run against each other, and beside such pairs only two more that run against each other?
            bool sheets(Index2i e, List<int> sides)
            {
                var rest = new List<int>(sides);
                for (int i = 0; i < rest.Count; ++i) {
                    int k = rest.FindIndex(i + 1, s => along(s, e) != along(rest[i], e) && around(e, new List<int> { rest[i], s }) == null);
                    if (k < 0)
                        continue;
                    rest.RemoveAt(k);
                    rest.RemoveAt(i--);
                }
                return rest.Count < sides.Count && (rest.Count == 0 || (rest.Count == 2 && along(rest[0], e) != along(rest[1], e)));
            }

            bool apartAnywhere = false;
            foreach (KeyValuePair<Index2i, List<int>> edge in on) {
                List<int> sides = edge.Value;
                int[] order = sides.Count < 4 ? null : around(edge.Key, sides);
                // (a wall without a thickness, two sides that lie on each other and run against each other, eg with a space on either side of it, and else at most two: they stay apart, and hang
                // together over their other edges)
                if (order == null && sides.Count >= 4 && sheets(edge.Key, sides)) {
                    apartAnywhere = true;
                    continue;
                }
                // (solid and empty in turn. Else walls of parts that cross each other, or a loose triangle, meet there: as m has them)
                bool inTurn = order != null;
                for (int i = 0; inTurn && i < order.Length; ++i)
                    inTurn = along(sides[order[i]], edge.Key) != along(sides[order[(i + 1) % order.Length]], edge.Key);
                if (inTurn) {
                    apartAnywhere = true;
                    // (the front of one, then the front of the next: the space between them is empty)
                    for (int i = 0; i < order.Length; ++i)
                        if (along(sides[order[i]], edge.Key))
                            join_sides(sides[order[i]], sides[order[(i + 1) % order.Length]]);
                    continue;
                }
                for (int i = 0; i < sides.Count; ++i)
                    for (int k = 0; k < i; ++k)
                        if ((sides.Count == 2 || m.GetTriEdge(ids[sides[i] / 3], sides[i] % 3) == m.GetTriEdge(ids[sides[k] / 3], sides[k] % 3)) && along(sides[i], edge.Key) != along(sides[k], edge.Key))
                            join_sides(sides[i], sides[k]);
            }
            if (apartAnywhere == false)
                return null;

            var apart = new DMesh3(false, false, false, false);
            var vertex = new int[root.Length];
            for (int i = 0; i < vertex.Length; ++i)
                vertex[i] = -1;
            for (int i = 0; i < ids.Count; ++i) {
                Index3i t = m.GetTriangle(ids[i]), n = Index3i.Zero;
                for (int k = 0; k < 3; ++k) {
                    int r = find(3 * i + k);
                    if (vertex[r] < 0)
                        vertex[r] = apart.AppendVertex(m.GetVertex(t[k]));
                    n[k] = vertex[r];
                }
                if (n.a == n.b || n.b == n.c || n.c == n.a || apart.AppendTriangle(n) < 0)
                    apart.AppendTriangle(apart.AppendVertex(m.GetVertex(t.a)), apart.AppendVertex(m.GetVertex(t.b)), apart.AppendVertex(m.GetVertex(t.c)));
            }
            return apart;
        }
    }
}
