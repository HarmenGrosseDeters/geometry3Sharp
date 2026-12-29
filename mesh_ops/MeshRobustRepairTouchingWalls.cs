using System;
using System.Collections.Generic;
using System.Linq;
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
        /// <summary> welded with the closed walls that touch at such edges as shells of their own (compact), or null if there is no such edge or welded shows all closed walls that face a space.
        /// m: the same triangles as welded, and those that welded leaves out </summary>
        public static DMesh3 Separated(DMesh3 m, DMesh3 welded)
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

            // the order around the edge where sides lie on each other: pairs that run against each other (a wall without a thickness), and beside them only two more, or null. The two of a pair stand in
            // the order that gives solid and empty in turn
            int[] with_sheets(Index2i e, List<int> sides)
            {
                var rest = new List<int>();         // (indices in sides)
                var partner = new Dictionary<int, int>();
                for (int i = 0; i < sides.Count; ++i) {
                    int k = rest.FindIndex(r => partner.ContainsKey(r) == false && along(sides[r], e) != along(sides[i], e) && around(e, new List<int> { sides[r], sides[i] }) == null);
                    if (k >= 0) partner[rest[k]] = i;
                    else rest.Add(i);
                }
                if (partner.Count == 0 || rest.Count != partner.Count + 2)
                    return null;
                int[] order = around(e, rest.ConvertAll(r => sides[r]));
                if (order == null)
                    return null;
                int start = Array.FindIndex(order, o => partner.ContainsKey(rest[o]) == false);
                var all = new List<int>(sides.Count);
                for (int i = 0; i < order.Length; ++i) {
                    int one = rest[order[(start + i) % order.Length]];
                    if (partner.TryGetValue(one, out int two) == false)
                        all.Add(one);
                    else if (along(sides[one], e) != along(sides[all[all.Count - 1]], e))
                        all.AddRange(new[] { one, two });
                    else
                        all.AddRange(new[] { two, one });
                }
                return all.ToArray();
            }

            bool apartAnywhere = false;
            foreach (KeyValuePair<Index2i, List<int>> edge in on) {
                List<int> sides = edge.Value;
                int[] order = sides.Count < 4 ? null : around(edge.Key, sides) ?? with_sheets(edge.Key, sides);
                // (solid and empty in turn? Else walls of parts that cross each other, or a loose triangle, meet there: as m has them)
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

            int[] wall = closed_walls(m, ids, place, find, out List<int> walls, out double[] volume);
            return with_walls(m, welded, ids, place, find, wall, walls, volume);
        }

        // welded, with the closed walls of m that are no component of it in place of their triangles; null if none of them faces the space in it. (The rest stays as welded has it, eg a torn wall with
        // loose triangles at its edges: apart from each other its pieces would look like spaces of their own)
        static DMesh3 with_walls(DMesh3 m, DMesh3 welded, List<int> ids, int[] place, Func<int, int> find, int[] wall, List<int> walls, double[] volume)
        {
            var comps = new MeshConnectedComponents(welded);
            comps.FindConnectedT();
            // (by position, turned to start at the first corner: two sides that lie on each other are two entries)
            var at = new Dictionary<Vector3d, int>();
            foreach (int v in m.VertexIndices())
                at[m.GetVertex(v)] = place[v];
            var known = new Dictionary<Index3i, Queue<(int Triangle, int Part)>>();
            for (int c = 0; c < comps.Count; ++c)
                foreach (int t in comps[c].Indices) {
                    Index3i n = welded.GetTriangle(t);
                    if (at.TryGetValue(welded.GetVertex(n.a), out int x) == false || at.TryGetValue(welded.GetVertex(n.b), out int y) == false || at.TryGetValue(welded.GetVertex(n.c), out int z) == false)
                        continue;
                    Index3i key = from_first(new Index3i(x, y, z));
                    if (known.TryGetValue(key, out Queue<(int, int)> list) == false)
                        known[key] = list = new Queue<(int, int)>();
                    list.Enqueue((t, c));
                }
            var trianglesOf = new Dictionary<int, List<int>>();
            for (int i = 0; i < ids.Count; ++i)
                if (wall[i] >= 0) {
                    if (trianglesOf.TryGetValue(wall[i], out List<int> list) == false)
                        trianglesOf[wall[i]] = list = new List<int>();
                    list.Add(i);
                }
            var replaced = new HashSet<int>();
            var added = new List<int>();
            bool inward = false;
            foreach (int w in walls) {
                var found = new List<(int Triangle, int Part)>();
                foreach (int i in trianglesOf[w]) {
                    Index3i t = m.GetTriangle(ids[i]), key = from_first(new Index3i(place[t.a], place[t.b], place[t.c]));
                    // (welded may run the other way round there)
                    if ((known.TryGetValue(key, out Queue<(int, int)> list) && list.Count > 0) || (known.TryGetValue(from_first(new Index3i(key.a, key.c, key.b)), out list) && list.Count > 0))
                        found.Add(list.Dequeue());
                }
                if (found.Count == trianglesOf[w].Count && found.TrueForAll(f => f.Part == found[0].Part) && comps[found[0].Part].Indices.Length == found.Count)
                    continue;
                // (one that runs outward, eg a body with the space in it and a strip between the two, must not take a space away that welded shows)
                if (volume[w] >= 0 && found.Select(f => f.Part).GroupBy(part => part).Any(g => g.Count() == comps[g.Key].Indices.Length && closed_inward(welded, comps[g.Key].Indices)))
                    continue;
                inward |= volume[w] < 0;
                foreach ((int t, int _) in found)
                    replaced.Add(t);
                added.AddRange(trianglesOf[w]);
            }
            if (inward == false)
                return null;

            var apart = new DMesh3(false, false, false, false);
            int[] ofVertex = none(welded.MaxVertexID), ofCorner = none(3 * ids.Count);
            foreach (int t in welded.TriangleIndices())
                if (replaced.Contains(t) == false) {
                    Index3i n = welded.GetTriangle(t);
                    append(apart, welded, n, ref ofVertex[n.a], ref ofVertex[n.b], ref ofVertex[n.c]);
                }
            added.Sort();
            foreach (int i in added)
                append(apart, m, m.GetTriangle(ids[i]), ref ofCorner[find(3 * i)], ref ofCorner[find(3 * i + 1)], ref ofCorner[find(3 * i + 2)]);
            return apart;
        }
        static int[] none(int count)
        {
            var a = new int[count];
            for (int i = 0; i < count; ++i)
                a[i] = -1;
            return a;
        }
        static bool closed_inward(DMesh3 m, int[] triangles)
        {
            double volume = 0;
            Vector3d origin = m.GetVertex(m.GetTriangle(triangles[0]).a);
            foreach (int t in triangles) {
                Index3i n = m.GetTriangle(t), e = m.GetTriEdges(t);
                if (m.IsBoundaryEdge(e.a) || m.IsBoundaryEdge(e.b) || m.IsBoundaryEdge(e.c))
                    return false;
                volume += (m.GetVertex(n.a) - origin).Dot((m.GetVertex(n.b) - origin).Cross(m.GetVertex(n.c) - origin));
            }
            return volume < 0;
        }
        static Index3i from_first(Index3i t)
        {
            return t.a < t.b && t.a < t.c ? t : t.b < t.c ? new Index3i(t.b, t.c, t.a) : new Index3i(t.c, t.a, t.b);
        }
        // the triangle t of from, with the vertices a, b, c of to (-1: not there yet), or with corners of its own where it does not fit
        static void append(DMesh3 to, DMesh3 from, Index3i t, ref int a, ref int b, ref int c)
        {
            if (a < 0) a = to.AppendVertex(from.GetVertex(t.a));
            if (b < 0) b = to.AppendVertex(from.GetVertex(t.b));
            if (c < 0) c = to.AppendVertex(from.GetVertex(t.c));
            if (a == b || b == c || c == a || to.AppendTriangle(a, b, c) < 0)
                to.AppendTriangle(to.AppendVertex(from.GetVertex(t.a)), to.AppendVertex(from.GetVertex(t.b)), to.AppendVertex(from.GetVertex(t.c)));
        }

        // per triangle of ids the wall it belongs to (joined over corners of the same root), if that is closed, so that every edge has as many sides of it one way as the other, else -1.
        // walls: these; volume: per wall (6 times what it encloses), below 0 if it faces the space in it
        static int[] closed_walls(DMesh3 m, List<int> ids, int[] place, Func<int, int> find, out List<int> walls, out double[] volume)
        {
            var wall = new int[ids.Count];
            var ofRoot = new Dictionary<int, int>();
            for (int i = 0; i < wall.Length; ++i)
                wall[i] = i;
            int first(int i) { while (wall[i] != i) i = wall[i] = wall[wall[i]]; return i; }
            for (int i = 0; i < ids.Count; ++i)
                for (int k = 0; k < 3; ++k) {
                    int r = find(3 * i + k);
                    if (ofRoot.TryGetValue(r, out int other) == false) {
                        ofRoot[r] = i;
                        continue;
                    }
                    int a = first(i), b = first(other);
                    wall[Math.Max(a, b)] = Math.Min(a, b);
                }
            var balance = new Dictionary<Index3i, int>();
            volume = new double[ids.Count];
            Vector3d origin = m.GetVertex(m.GetTriangle(ids[0]).a);
            for (int i = 0; i < ids.Count; ++i) {
                Index3i t = m.GetTriangle(ids[i]);
                int w = first(i);
                for (int j = 0; j < 3; ++j) {
                    int a = place[t[j]], b = place[t[(j + 1) % 3]];
                    if (a == b)
                        continue;
                    var e = new Index3i(w, Math.Min(a, b), Math.Max(a, b));
                    balance.TryGetValue(e, out int n);
                    balance[e] = n + (a < b ? 1 : -1);
                }
                volume[w] += (m.GetVertex(t.a) - origin).Dot((m.GetVertex(t.b) - origin).Cross(m.GetVertex(t.c) - origin));
            }
            var open = new bool[ids.Count];
            foreach (KeyValuePair<Index3i, int> e in balance)
                if (e.Value != 0)
                    open[e.Key.a] = true;
            walls = new List<int>();
            var of = new int[ids.Count];
            for (int i = 0; i < ids.Count; ++i) {
                of[i] = open[first(i)] ? -1 : first(i);
                if (of[i] == i)
                    walls.Add(i);
            }
            return of;
        }
    }
}
