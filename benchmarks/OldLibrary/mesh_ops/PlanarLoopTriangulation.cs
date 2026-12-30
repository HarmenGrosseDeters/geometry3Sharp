using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    // Triangulation of a flat boundary loop with the vertices of the loop only: the constrained Delaunay triangulation in the plane of the loop (Lee and Lin 1986),
    // made by ExactTriangulation2 on the projected vertices. For loops too long for LiepaHoleFill, whose time grows with the cube of the number of vertices (#4081).
    // The triangles are not checked against the mesh; that is up to the caller.
    internal static class PlanarLoopTriangulation
    {
        // largest distance of a vertex from the plane of the loop, as a part of its extent, for which the loop counts as flat
        internal const double Flatness = 0.01;

        // The triangles of the fill, n - 2 for a loop of n vertices in boundary orientation (as EdgeLoop.FromMesh and MeshBoundaryLoops give it).
        // null: a vertex is not finite, the loop is not flat, or it touches or crosses itself in its plane,
        // or every way to swap an edge that the mesh has already is blocked
        public static List<Index3i> Triangulate(DMesh3 mesh, int[] loop)
        {
            int n = loop.Length;
            if (n < 3) return null;
            // the fill has the edges of the loop the other way round
            var V = (int[])loop.Clone();
            Array.Reverse(V);

            // shifted and scaled by a power of two, so that scaling the mesh by one gives the same triangles
            Vector3d origin = mesh.GetVertex(V[0]);
            var P = new Vector3d[n];
            double extent = 0;
            for (int i = 0; i < n; ++i) {
                P[i] = mesh.GetVertex(V[i]) - origin;
                if (P[i].IsFinite == false) return null;
                extent = Math.Max(extent, P[i].MaxAbs);
            }
            if (!(extent > 0)) return null;
            double scale = LiepaHoleFill.pow2_inv(extent);
            for (int i = 0; i < n; ++i) P[i] *= scale;

            Vector3d normal = Vector3d.Zero;
            for (int i = 0; i < n; ++i) normal += P[i].Cross(P[(i + 1) % n]);
            if (!(normal.Normalize() > 0)) return null;
            Vector3d ex = (Math.Abs(normal.x) < 0.6) ? Vector3d.AxisX : Vector3d.AxisY;
            ex -= ex.Dot(normal) * normal;
            ex.Normalize();
            Vector3d ey = normal.Cross(ex);

            var q = new Vector2d[n + 3];
            double lo = double.MaxValue, hi = -double.MaxValue;
            for (int i = 0; i < n; ++i) {
                q[i] = new Vector2d(P[i].Dot(ex), P[i].Dot(ey));
                double h = P[i].Dot(normal);
                lo = Math.Min(lo, h); hi = Math.Max(hi, h);
            }
            if (hi - lo > Flatness * extent * scale) return null;
            // (every vertex is within 4 of the first one)
            q[n] = new Vector2d(-64, -64); q[n + 1] = new Vector2d(64, -64); q[n + 2] = new Vector2d(0, 64);

            var cdt = new ExactTriangulation2(n, n + 1, n + 2,
                (a, b, c) => ExactPredicates.Orient2d(q[a], q[b], q[c]),
                (a, b, c, d) => ExactPredicates.InCircle(q[a], q[b], q[c], q[d]), n);
            try {
                for (int i = 0; i < n; ++i) cdt.InsertPoint(i);
                for (int i = 0; i < n; ++i) cdt.InsertConstraint(i, (i + 1) % n);
                cdt.MakeDelaunay();
            } catch (InvalidOperationException) {
                return null;        // two vertices at one place, or an edge through a vertex or another edge
            }

            List<Index3i> tris = inside(cdt, n);
            if (tris == null) return null;
            if (swap_edges(tris, q, n, (a, b) => mesh.FindEdge(V[a], V[b]) != DMesh3.InvalidID) == false) return null;
            for (int i = 0; i < tris.Count; ++i)
                tris[i] = new Index3i(V[tris[i].a], V[tris[i].b], V[tris[i].c]);
            return tris;
        }

        // A fill of a flat loop with new vertices: a lattice of equilateral triangles of the given edge length in the plane of the loop, kept half an edge
        // away from it, and the constrained Delaunay triangulation of the loop and those points (the way PlanarFillMesher fills a grid). For large flat
        // holes, where remeshing to that length takes tens of seconds (#4081). points: the new vertices; in triangles the corner n + i is points[i],
        // below n a vertex of the loop by its place in it, turned as EdgeLoop gives it for a fill. null: the loop is not flat to a tenth of the edge
        // length, a vertex is not finite, the loop touches or crosses itself in its plane, or the fill would have more than maxTriangles
        public static List<Index3i> Mesh(DMesh3 mesh, int[] loop, double spacing, int maxTriangles, out List<Vector3d> points)
        {
            points = null;
            int n = loop.Length;
            if (n < 3 || !(spacing > 0)) return null;
            Vector3d origin = mesh.GetVertex(loop[n - 1]);
            var P = new Vector3d[n];
            double extent = 0;
            for (int i = 0; i < n; ++i) {
                P[i] = mesh.GetVertex(loop[n - 1 - i]) - origin;       // (the fill has the edges of the loop the other way round)
                if (P[i].IsFinite == false) return null;
                extent = Math.Max(extent, P[i].MaxAbs);
            }
            if (!(extent > 0)) return null;
            double scale = LiepaHoleFill.pow2_inv(extent), L = spacing * scale;
            for (int i = 0; i < n; ++i) P[i] *= scale;
            Vector3d normal = Vector3d.Zero;
            for (int i = 0; i < n; ++i) normal += P[i].Cross(P[(i + 1) % n]);
            double area = 0.5 * normal.Length;
            if (!(normal.Normalize() > 0)) return null;
            // (an equilateral triangle of side L has the area sqrt(3) / 4 L^2)
            if (!(area < maxTriangles * 0.25 * MathUtil.SqrtThree * L * L)) return null;
            Vector3d ex = (Math.Abs(normal.x) < 0.6) ? Vector3d.AxisX : Vector3d.AxisY;
            ex -= ex.Dot(normal) * normal;
            ex.Normalize();
            Vector3d ey = normal.Cross(ex);
            var q = new Vector2d[n];
            double lo = double.MaxValue, hi = -double.MaxValue, height = 0;
            AxisAlignedBox2d box = AxisAlignedBox2d.Empty;
            for (int i = 0; i < n; ++i) {
                q[i] = new Vector2d(P[i].Dot(ex), P[i].Dot(ey));
                box.Contain(q[i]);
                double h = P[i].Dot(normal);
                lo = Math.Min(lo, h); hi = Math.Max(hi, h);
                height += h / n;
            }
            if (!(hi - lo <= 0.1 * L)) return null;

            // the lattice: rows L sqrt(3) / 2 apart, every other one shifted by half an edge
            double row = 0.5 * MathUtil.SqrtThree * L, clear = 0.5 * L;
            int rows = (int)(box.Height / row) + 1;
            var crossings = new List<double>[rows];
            var near = new HashSet<long>(EdgeKeyComparer.Instance);
            var inside = new List<Vector2d>();
            double x_of(int r, int c) { return box.Min.x + (c + 0.5 * (r & 1)) * L; }
            for (int r = 0; r < rows; ++r) crossings[r] = new List<double>();
            for (int i = 0; i < n; ++i) {
                Vector2d a = q[i], b = q[(i + 1) % n];
                var segment = new Segment2d(a, b);
                int r0 = Math.Max(0, (int)((Math.Min(a.y, b.y) - clear - box.Min.y) / row));
                int r1 = Math.Min(rows - 1, (int)((Math.Max(a.y, b.y) + clear - box.Min.y) / row) + 1);
                for (int r = r0; r <= r1; ++r) {
                    double y = box.Min.y + (r + 0.5) * row;
                    if ((a.y <= y) != (b.y <= y))
                        crossings[r].Add(a.x + (y - a.y) / (b.y - a.y) * (b.x - a.x));
                    int c0 = (int)((Math.Min(a.x, b.x) - clear - box.Min.x) / L) - 1, c1 = (int)((Math.Max(a.x, b.x) + clear - box.Min.x) / L) + 1;
                    for (int c = Math.Max(0, c0); c <= c1; ++c)
                        if (segment.DistanceSquared(new Vector2d(x_of(r, c), y)) <= clear * clear)
                            near.Add(((long)r << 32) | (uint)c);
                }
            }
            for (int r = 0; r < rows; ++r) {
                List<double> at = crossings[r];
                at.Sort();
                double y = box.Min.y + (r + 0.5) * row;
                for (int k = 0; k + 1 < at.Count; k += 2)
                    for (int c = Math.Max(0, (int)((at[k] - box.Min.x) / L) - 1); x_of(r, c) < at[k + 1]; ++c)
                        if (x_of(r, c) > at[k] && !near.Contains(((long)r << 32) | (uint)c))
                            inside.Add(new Vector2d(x_of(r, c), y));
            }

            var input = new ConstrainedMesh2Input();
            var ring = new int[n];
            for (int i = 0; i < n; ++i) { input.Points.Add(q[i]); ring[i] = i; }
            foreach (Vector2d v in inside) input.Points.Add(v);
            input.Rings.Add(new Mesh2Ring(ring, false));
            ConstrainedTriangulation2Result result = new ConstrainedDelaunayMesh2().Compute(input);
            ConstrainedMesh2 cdt = result.Mesh;
            if (result.Status == Triangulation2Status.Failed || cdt == null) return null;
            // every corner of the result has to be one of the points given, and each of the loop its own
            var of = new int[cdt.Vertices.Count];
            for (int i = 0; i < of.Length; ++i) of[i] = -1;
            for (int i = 0; i < input.Points.Count; ++i) {
                int v = cdt.InputToVertex[i];
                if (v < 0 || of[v] >= 0) return null;
                of[v] = i;
            }
            var tris = new List<Index3i>(cdt.Triangles.Count);
            foreach (Index3i t in cdt.Triangles) {
                Index3i ids = Index3i.Zero;
                for (int k = 0; k < 3; ++k) {
                    int i = of[t[k]];
                    if (i < 0) return null;
                    ids[k] = i < n ? n - 1 - i : i;
                }
                tris.Add(ids);
            }
            points = new List<Vector3d>(inside.Count);
            foreach (Vector2d v in inside)
                points.Add(origin + (v.x * ex + v.y * ey + height * normal) / scale);
            return tris;
        }

        static long key(int a, int b) { return ((long)a << 32) | (uint)b; }

        // the triangles on the left of the loop 0, 1, ... n - 1
        static List<Index3i> inside(ExactTriangulation2 cdt, int n)
        {
            var all = new List<Index3i>(cdt.Triangles());
            var of = new Dictionary<long, int>(3 * all.Count, EdgeKeyComparer.Instance);
            for (int t = 0; t < all.Count; ++t)
                for (int k = 0; k < 3; ++k) of[key(all[t][k], all[t][(k + 1) % 3])] = t;
            int start;
            if (of.TryGetValue(key(0, 1), out start) == false) return null;
            var seen = new bool[all.Count];
            var stack = new Stack<int>();
            stack.Push(start); seen[start] = true;
            var res = new List<Index3i>(n - 2);
            while (stack.Count > 0) {
                Index3i t = all[stack.Pop()];
                if (t.a >= n || t.b >= n || t.c >= n) return null;
                res.Add(t);
                for (int k = 0; k < 3; ++k) {
                    int a = t[k], b = t[(k + 1) % 3], other;
                    if (b == (a + 1) % n) continue;         // (an edge of the loop)
                    if (of.TryGetValue(key(b, a), out other) == false) return null;
                    if (seen[other] == false) { seen[other] = true; stack.Push(other); }
                }
            }
            return res.Count == n - 2 ? res : null;
        }

        // Swap edges of the Delaunay triangulation that make a poor fill of a mesh:
        // - an edge the mesh has already (of a triangle beside the loop with two edges on it): it cannot have two more triangles
        // - the longest edge of a triangle without a height worth the name. Three vertices on a nearly straight stretch of the loop make one, which is the Delaunay
        //   one where the next vertex across is far. Swapped where that makes the smaller of the two triangles larger
        // false: an edge of the mesh is left
        internal const double ThinHeight = 0.02;        // of the longest edge
        static bool swap_edges(List<Index3i> tris, Vector2d[] q, int n, Func<int, int, bool> taken)
        {
            Func<int, int, int, double> area = (a, b, c) => (q[b].x - q[a].x) * (q[c].y - q[a].y) - (q[b].y - q[a].y) * (q[c].x - q[a].x);
            var of = new Dictionary<long, int>(3 * tris.Count, EdgeKeyComparer.Instance);
            var todo = new Queue<int>();
            for (int t = 0; t < tris.Count; ++t) {
                for (int k = 0; k < 3; ++k) of[key(tris[t][k], tris[t][(k + 1) % 3])] = t;
                todo.Enqueue(t);
            }
            Func<int, int, bool> blocked = (a, b) => b != (a + 1) % n && a != (b + 1) % n && taken(a, b);
            bool clean = true;
            // (a swap removes an edge of the mesh, or makes the smaller area larger, so it cannot run in circles; the limit is for areas lost in rounding)
            for (int swaps = 0; todo.Count > 0; ) {
                int t = todo.Dequeue();
                Index3i f = tris[t];
                int j = -1, longest = 0;
                for (int k = 0; k < 3; ++k) {
                    if (blocked(f[k], f[(k + 1) % 3])) j = k;
                    if (q[f[k]].DistanceSquared(q[f[(k + 1) % 3]]) > q[f[longest]].DistanceSquared(q[f[(longest + 1) % 3]])) longest = k;
                }
                bool must = j >= 0;
                if (!must) j = longest;
                int a = f[j], b = f[(j + 1) % 3], c = f[(j + 2) % 3];
                double small = area(a, b, c);
                if (!must && (b == (a + 1) % n || small >= ThinHeight * q[a].DistanceSquared(q[b]))) continue;
                int other = of[key(b, a)];
                Index3i g = tris[other];
                int d = (g.a != a && g.a != b) ? g.a : (g.b != a && g.b != b) ? g.b : g.c;
                bool possible = swaps < 4 * n && blocked(c, d) == false
                    && ExactPredicates.Orient2d(q[a], q[d], q[c]) > 0 && ExactPredicates.Orient2d(q[d], q[b], q[c]) > 0;
                if (!possible) { clean &= !must; continue; }
                if (!must && !(Math.Min(area(a, d, c), area(d, b, c)) > Math.Min(small, area(b, a, d)))) continue;
                of.Remove(key(a, b)); of.Remove(key(b, a));
                tris[t] = new Index3i(a, d, c); tris[other] = new Index3i(d, b, c);
                foreach (int u in new[] { t, other }) {
                    for (int k = 0; k < 3; ++k) of[key(tris[u][k], tris[u][(k + 1) % 3])] = u;
                    todo.Enqueue(u);
                }
                ++swaps;
            }
            return clean;
        }
    }
}
