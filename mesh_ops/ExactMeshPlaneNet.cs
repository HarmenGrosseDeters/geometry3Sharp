// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading;

namespace g3
{
    /// <summary>
    /// Replaces the triangles of a closed 2-cycle that lie in one plane, normal to an axis or along one, by a net triangulation of the same 2-chain, so
    /// that a boolean does not have to cut stacks of coplanar triangles (the caps and the wall strips of a sweep) against each other.
    ///
    /// Why nothing changes: let C be the chain of the plane's triangles and C' the new one. Both lie in the plane and have the same boundary, edge for
    /// edge, so C' - C is a closed chain in a plane and its winding number is 0 at every point off the plane. The winding number of the cycle is then
    /// the same at every point off the plane, whatever was rounded on the way: the crossings that the 2D triangulation rounds only move
    /// edges inside the plane, and each input edge is joined to its rounded chain by slivers of the plane. That the boundaries are equal is
    /// checked with integers (<see cref="net"/>); a plane that fails the check, or gains nothing, keeps its triangles.
    ///
    /// A triangle that the chain covers n times is in the result once, with the weight n (<see cref="Weights"/>). As n copies the net could be more work
    /// than the triangles it replaces: the cells of deep stacks of oblique edges are small, and every copy is cut and compared with the others.
    ///
    /// In a plane along an axis that is normal to none (the wall of a prism that moves along the prism) a rounded crossing leaves the plane. There the
    /// net has only the vertices that are given, which is enough for walls between the same two lines along the axis: their edges along the axis meet
    /// at vertices and parallel edges do not cross. If edges cross elsewhere, the plane keeps its triangles.
    /// </summary>
    internal sealed class ExactMeshPlaneNet
    {
        /// <summary> planes with fewer triangles are left alone </summary>
        public int MinTriangles = 16;
        /// <summary>
        /// a plane keeps its triangles if more than one in so many triangles of its net is a sliver with an area (0: no limit). Such slivers come from rounded crossings:
        /// the straight edges of the walls miss the rounded edges of the net by almost nothing and cut the triangles and slivers there into tiny pieces, which costs
        /// more than the net saves. Measured on random prisms: up to 12.5 % slivers the net was faster in the median, from about 14 % on slower
        /// </summary>
        public int MinTrianglesPerSliver = 8;
        public CancellationToken Cancellation = default(CancellationToken);

        /// <summary> per vertex of the result: it is at none of the input's vertices (null if no plane was replaced) </summary>
        public bool[] AddedVertices;
        /// <summary> per triangle of the result, how often it counts (null if no plane was replaced): the result is closed with these numbers </summary>
        public int[] Weights;
        public int Planes, PlanesReplaced, PlanesFailed, PlanesTooOblique, TrianglesBefore, TrianglesAfter, Slivers;

        /// <summary> adds the counts of another net (the batches of one sweep) </summary>
        public void AddCounts(ExactMeshPlaneNet o)
        {
            Planes += o.Planes; PlanesReplaced += o.PlanesReplaced; PlanesFailed += o.PlanesFailed; PlanesTooOblique += o.PlanesTooOblique;
            TrianglesBefore += o.TrianglesBefore; TrianglesAfter += o.TrianglesAfter; Slivers += o.Slivers;
        }

        List<Vector3d> pos;
        Dictionary<Vector3d, int> index;
        // the coordinates in the plane are ax and ay; axis is the third one, constant unless slanted (a plane along ax that is normal to no axis)
        int axis, ax, ay;
        bool slanted;

        int point(Vector3d p)
        {
            int i;
            if (index.TryGetValue(p, out i) == false) {
                index[p] = i = pos.Count;
                pos.Add(p);
            }
            return i;
        }

        /// <summary> the cycle with its planes replaced (triangles with three vertices of their own); the same mesh if no plane was replaced </summary>
        public DMesh3 Apply(DMesh3 cycle)
        {
            pos = new List<Vector3d>();
            index = new Dictionary<Vector3d, int>();
            try {
                var tris = new List<Index3i>(cycle.TriangleCount);
                foreach (int t in cycle.TriangleIndices()) {
                    Index3i v = cycle.GetTriangle(t);
                    tris.Add(new Index3i(point(cycle.GetVertex(v.a)), point(cycle.GetVertex(v.b)), point(cycle.GetVertex(v.c))));
                }
                int given = pos.Count;
                // the planes in the order of their first triangle
                var planeOf = new Dictionary<(int, double), int>();
                var wallOf = new Dictionary<(int, Vector2d, Vector2d), int>();
                var planes = new List<List<int>>();
                var axes = new List<int>();
                for (int i = 0; i < tris.Count; ++i) {
                    Vector3d a = pos[tris[i].a], b = pos[tris[i].b], c = pos[tris[i].c];
                    int p = -1;
                    for (int k = 0; k < 3 && p < 0; ++k) {
                        if (a[k] != b[k] || a[k] != c[k]) continue;
                        if (planeOf.TryGetValue((k, a[k]), out p) == false) {
                            planeOf[(k, a[k])] = p = planes.Count;
                            planes.Add(new List<int>());
                            axes.Add(k);
                        }
                    }
                    for (int k = 0; k < 3 && p < 0; ++k) {
                        Vector2d from, to;
                        if (seen_along(k, a, b, c, out from, out to) == false) continue;
                        if (wallOf.TryGetValue((k, from, to), out p) == false) {
                            wallOf[(k, from, to)] = p = planes.Count;
                            planes.Add(new List<int>());
                            axes.Add(3 + k);
                        }
                    }
                    if (p >= 0) planes[p].Add(i);
                }
                var gone = new bool[tris.Count];
                var added = new List<(Index3i t, int often)>();
                for (int p = 0; p < planes.Count; ++p) {
                    if (planes[p].Count < MinTriangles) continue;
                    Cancellation.ThrowIfCancellationRequested();
                    Planes++;
                    var chain = new List<Index3i>(planes[p].Count);
                    foreach (int i in planes[p]) chain.Add(tris[i]);
                    slanted = axes[p] >= 3;
                    axis = slanted ? (axes[p] + 2) % 3 : axes[p];
                    ax = (axis + 1) % 3; ay = (axis + 2) % 3;
                    List<(Index3i t, int often)> r = net(chain);
                    if (r == null) continue;
                    PlanesReplaced++;
                    TrianglesBefore += chain.Count; TrianglesAfter += r.Count;
                    foreach (int i in planes[p]) gone[i] = true;
                    added.AddRange(r);
                }
                if (PlanesReplaced == 0) return cycle;
                var result = DMesh3.WithoutNormals();
                for (int i = 0; i < tris.Count; ++i)
                    if (gone[i] == false) append(result, tris[i]);
                foreach (var t in added) append(result, t.t);
                AddedVertices = new bool[result.MaxVertexID];
                Weights = new int[result.MaxTriangleID];
                int kept = result.TriangleCount - added.Count;
                for (int i = 0; i < kept; ++i) Weights[i] = 1;
                for (int i = 0; i < added.Count; ++i) {
                    Weights[kept + i] = added[i].often;
                    for (int k = 0; k < 3; ++k) AddedVertices[3 * (kept + i) + k] = added[i].t[k] >= given;
                }
                return result;
            } finally {
                pos = null;
                index = null;
            }
        }

        // the triangle is in a plane along axis k: seen along k it is the segment from - to
        static bool seen_along(int k, Vector3d a, Vector3d b, Vector3d c, out Vector2d from, out Vector2d to)
        {
            int x = (k + 1) % 3, y = (k + 2) % 3;
            Vector2d p = new Vector2d(a[x], a[y]), q = new Vector2d(b[x], b[y]), r = new Vector2d(c[x], c[y]);
            from = p; to = p;
            if (ExactPredicates.Orient2d(p, q, r) != 0) return false;
            foreach (Vector2d v in new[] { q, r }) {
                if (v.x < from.x || (v.x == from.x && v.y < from.y)) from = v;
                if (v.x > to.x || (v.x == to.x && v.y > to.y)) to = v;
            }
            return true;
        }

        void append(DMesh3 m, Index3i t)
        {
            m.AppendTriangle(m.AppendVertex(pos[t.a]), m.AppendVertex(pos[t.b]), m.AppendVertex(pos[t.c]));
        }

        Vector2d uv(int i) { return new Vector2d(pos[i][ax], pos[i][ay]); }

        double area(Index3i t) { return 0.5 * Math.Abs((uv(t.b) - uv(t.a)).DotPerp(uv(t.c) - uv(t.a))); }

        static void add(List<(int a, int b)> keys, Dictionary<(int, int), int> count, int a, int b)
        {
            if (a == b) return;
            bool turn = a > b;
            var k = turn ? (b, a) : (a, b);
            int c;
            if (count.TryGetValue(k, out c) == false) keys.Add(k);
            count[k] = c + (turn ? -1 : 1);
        }

        // the net triangulation of a plane's chain, or null
        List<(Index3i t, int often)> net(List<Index3i> chain)
        {
            // the boundary of the chain: how often its edges are run from the smaller to the larger vertex, minus the other way
            var keys = new List<(int a, int b)>();
            var bound = new Dictionary<(int, int), int>();
            double before = 0;
            foreach (Index3i t in chain) {
                before += area(t);
                add(keys, bound, t.a, t.b); add(keys, bound, t.b, t.c); add(keys, bound, t.c, t.a);
            }
            var input = new ConstrainedMesh2Input();
            var vertex = new Dictionary<int, int>();
            var ids = new List<int>();
            var edges = new List<(int a, int b, int n)>();
            foreach (var k in keys) {
                if (bound[k] == 0) continue;
                edges.Add((k.a, k.b, bound[k]));
                for (int e = 0; e < 2; ++e) {
                    int v = e == 0 ? k.a : k.b;
                    if (vertex.ContainsKey(v)) continue;
                    vertex[v] = ids.Count; ids.Add(v); input.Points.Add(uv(v));
                }
                input.Segments.Add(new Mesh2Segment(vertex[k.a], vertex[k.b], edges.Count));
            }
            var result = new List<(Index3i t, int often)>();
            if (edges.Count == 0) return result;
            if (edges.Count < 3) return failed();
            ConstrainedTriangulation2Result cdt = new ConstrainedDelaunayMesh2().Compute(input, Cancellation);
            ConstrainedMesh2 mesh = cdt.Mesh;
            if (mesh == null) return failed();
            var at = new int[mesh.Vertices.Count];
            for (int i = 0; i < at.Length; ++i) {
                if (i < ids.Count) { at[i] = ids[i]; continue; }
                Vector3d p = Vector3d.Zero;
                if (slanted) return failed();       // (rounded, the point is not in the plane)
                p[axis] = pos[chain[0].a][axis]; p[ax] = mesh.Vertices[i].x; p[ay] = mesh.Vertices[i].y;
                at[i] = point(p);
            }
            // each input edge as a chain of the triangulation's edges; the edge minus that chain is the boundary of slivers
            var pieces = new Dictionary<int, List<Index2i>>();
            foreach (Mesh2Subsegment s in mesh.Subsegments)
                foreach (int m in s.Markers) {
                    List<Index2i> l;
                    if (pieces.TryGetValue(m, out l) == false) pieces[m] = l = new List<Index2i>();
                    l.Add(new Index2i(s.A, s.B));
                }
            var jumpKeys = new List<(int a, int b)>();
            var jump = new Dictionary<(int, int), (int n, bool found)>();
            var path = new List<int>();
            for (int i = 0; i < edges.Count; ++i) {
                var e = edges[i];
                int from = mesh.InputToVertex[vertex[e.a]], to = mesh.InputToVertex[vertex[e.b]];
                path.Clear();
                path.Add(e.a);
                if (at[from] != e.a) path.Add(at[from]);
                if (from != to) {
                    List<Index2i> l;
                    if (pieces.TryGetValue(i + 1, out l) == false || walk(l, from, to, at, path, jumpKeys, jump, e.n) == false) return failed();
                }
                if (at[to] != e.b) path.Add(e.b);
                add_slivers(path, 0, path.Count - 1, e.n, result);
            }
            int slivers = result.Count, withArea = 0;
            foreach (var s in result) {
                Vector2d a = uv(s.t.a), b = uv(s.t.b), c = uv(s.t.c);
                if (ExactPredicates.Orient2d(a, b, c) != 0) withArea++;
            }
            // how often the chains cover each triangle: 0 outside, and across an edge it changes by what runs along the edge
            int nt = mesh.Triangles.Count;
            var cover = new int[nt];
            var seen = new bool[nt];
            var stack = new Stack<int>();
            for (int pass = 0; pass < 2; ++pass)
                for (int s = 0; s < nt; ++s) {
                    if (seen[s] && pass == 0) continue;
                    if (pass == 0) {
                        int border = -1;
                        for (int k = 0; k < 3; ++k) if (mesh.Neighbours[s][(k + 2) % 3] < 0) border = k;
                        if (border < 0) continue;
                        cover[s] = across(mesh.Triangles[s], border, jump);
                        seen[s] = true; stack.Push(s);
                        while (stack.Count > 0) {
                            int t = stack.Pop();
                            for (int k = 0; k < 3; ++k) {
                                int o = mesh.Neighbours[t][(k + 2) % 3];
                                if (o < 0 || seen[o]) continue;
                                cover[o] = cover[t] - across(mesh.Triangles[t], k, jump);
                                seen[o] = true; stack.Push(o);
                            }
                        }
                    } else {
                        // (the check: every edge has the change it must have, so the boundary of the new chain is the old boundary)
                        if (seen[s] == false) return failed();
                        for (int k = 0; k < 3; ++k) {
                            int o = mesh.Neighbours[s][(k + 2) % 3];
                            if (cover[s] - (o < 0 ? 0 : cover[o]) != across(mesh.Triangles[s], k, jump)) return failed();
                            count(mesh.Triangles[s], k, jump);
                        }
                    }
                }
            foreach (var k in jumpKeys)
                if (jump[k].found == false && jump[k].n != 0) return failed();      // (an edge that is not in the triangulation)
            double after = 0;
            int layers = 0;
            for (int t = 0; t < nt; ++t) {
                int n = cover[t];
                Index3i v = mesh.Triangles[t], w = new Index3i(at[v.a], at[v.b], at[v.c]);
                if (n != 0) result.Add((n > 0 ? w : new Index3i(w.a, w.c, w.b), Math.Abs(n)));
                after += area(w) * Math.Abs(n);
                layers = Math.Max(layers, Math.Abs(n));
            }
            // (one layer that covers as much as before: the triangles did not overlap)
            if (layers <= 1 && after >= before * (1 - 1e-6)) return null;
            if ((long)MinTrianglesPerSliver * withArea > result.Count) {
                PlanesTooOblique++;
                return null;
            }
            Slivers += slivers;
            return result;
        }

        // (the plane keeps its triangles)
        List<(Index3i t, int often)> failed()
        {
            PlanesFailed++;
            return null;
        }

        static int across(Index3i t, int k, Dictionary<(int, int), (int n, bool found)> jump)
        {
            int a = t[k], b = t[(k + 1) % 3];
            (int n, bool found) c;
            jump.TryGetValue(a < b ? (a, b) : (b, a), out c);
            return a < b ? c.n : -c.n;
        }

        static void count(Index3i t, int k, Dictionary<(int, int), (int n, bool found)> jump)
        {
            int a = t[k], b = t[(k + 1) % 3];
            var key = a < b ? (a, b) : (b, a);
            (int n, bool found) c;
            if (jump.TryGetValue(key, out c)) jump[key] = (c.n, true);
        }

        // the pieces of one input edge from vertex from to vertex to: appended to path, and counted in jump
        static bool walk(List<Index2i> l, int from, int to, int[] at, List<int> path, List<(int a, int b)> jumpKeys, Dictionary<(int, int), (int n, bool found)> jump, int n)
        {
            var next = new Dictionary<int, Index2i>();
            foreach (Index2i s in l)
                for (int e = 0; e < 2; ++e) {
                    int a = e == 0 ? s.a : s.b, b = e == 0 ? s.b : s.a;
                    Index2i nb;
                    if (next.TryGetValue(a, out nb) == false) next[a] = new Index2i(b, -1);
                    else if (nb.b < 0) next[a] = new Index2i(nb.a, b);
                    else return false;
                }
            int prev = -1, cur = from, steps = 0;
            while (cur != to) {
                Index2i nb;
                if (next.TryGetValue(cur, out nb) == false || ++steps > l.Count) return false;
                int o = nb.a == prev ? nb.b : nb.a;
                if (o < 0 || (prev < 0 && nb.b >= 0)) return false;
                bool turn = cur > o;
                var k = turn ? (o, cur) : (cur, o);
                (int n, bool found) c;
                if (jump.TryGetValue(k, out c) == false) jumpKeys.Add(k);
                jump[k] = (c.n + (turn ? -n : n), false);
                prev = cur; cur = o;
                path.Add(at[cur]);
            }
            return steps == l.Count;
        }

        // the straight edge path[i] -> path[j] is the chain path[i], ..., path[j] plus the boundary of these triangles (which count n times; halves, so that
        // few of them are long)
        void add_slivers(List<int> path, int i, int j, int n, List<(Index3i t, int often)> result)
        {
            if (j - i < 2 || n == 0) return;
            int m = (i + j) / 2;
            var t = new Index3i(path[i], path[j], path[m]);
            if (t.a != t.b && t.b != t.c && t.c != t.a)
                result.Add((n > 0 ? t : new Index3i(t.a, t.c, t.b), Math.Abs(n)));
            add_slivers(path, i, m, n, result);
            add_slivers(path, m, j, n, result);
        }
    }
}
