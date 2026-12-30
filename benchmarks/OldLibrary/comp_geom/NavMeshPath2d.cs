// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary> Outcome of <see cref="NavMeshPath2d"/>. </summary>
    public enum NavPathStatus
    {
        Success,
        /// <summary> The start point is not inside the walkable domain. </summary>
        StartOutside,
        /// <summary> The end point is not inside the walkable domain. </summary>
        EndOutside,
        /// <summary> Start and end are in the domain but no corridor of triangles joins them (constraints or holes in between). </summary>
        NoPath,
        /// <summary> <see cref="NavMeshPath2d.StringPull"/>: the triangles are not a chain of neighbours across unconstrained edges, turn back to the triangle before, or do not hold the end points. </summary>
        InvalidCorridor
    }

    /// <summary> A path through a navigation mesh. </summary>
    public sealed class NavPathResult
    {
        public NavPathStatus Status { get; }
        public bool Ok => Status == NavPathStatus.Success;
        /// <summary> The shortest path inside <see cref="Corridor"/>: the start, the corners (vertices of the mesh) and the end (at least two points: the same point twice if start and end are equal); no corner lies on the straight segment between its neighbours. </summary>
        public IReadOnlyList<Vector2d> Path { get; }
        /// <summary> The triangles of the corridor, from the start's triangle to the end's. </summary>
        public IReadOnlyList<int> Corridor { get; }
        /// <summary> Length of <see cref="Path"/>. </summary>
        public double Length { get; }

        internal NavPathResult(NavPathStatus status, IReadOnlyList<Vector2d> path, IReadOnlyList<int> corridor)
        {
            Status = status; Path = path ?? new Vector2d[0]; Corridor = corridor ?? new int[0];
            double len = 0;
            for (int i = 1; i < Path.Count; ++i) len += (Path[i] - Path[i - 1]).Length;
            Length = len;
        }
    }

    /// <summary>
    /// Shortest paths inside the domain of a <see cref="ConstrainedMesh2"/> (walls and holes are its boundary and constraint edges): a
    /// corridor of triangles by A* over the triangle neighbours (cost: distance between triangle centroids, ties by triangle id), then the
    /// funnel algorithm (string pulling; the funnel is due to Lee and Preparata) over the portals of the corridor with exact orientation tests.
    /// The path is the shortest path inside the found corridor, not necessarily the globally shortest one: the corridor comes from a
    /// centroid-based search. Corners are vertices of the mesh. A query point on an edge or vertex (also on a wall, or where two areas
    /// touch in one vertex) can start into any triangle that holds it. Lengths are computed with squares: for coordinates below about
    /// 1e-150 they underflow, <see cref="NavPathResult.Length"/> reads 0 and the corridor choice can differ. Agents with a radius: shrink the walkable area first (for example with
    /// <c>Clipper2Polygons.Offset</c> by minus the radius) and mesh that. One instance can answer many queries; it is not thread safe.
    /// </summary>
    public sealed class NavMeshPath2d
    {
        readonly ConstrainedMesh2 mesh;
        readonly HashSet<long> constrained = new HashSet<long>(EdgeKeyComparer.Instance);
        readonly Vector2d[] centroid;
        readonly List<int>[] star;      // triangles at each vertex

        public NavMeshPath2d(ConstrainedMesh2 mesh)
        {
            this.mesh = mesh ?? throw new ArgumentNullException(nameof(mesh));
            foreach (Mesh2Subsegment s in mesh.Subsegments) constrained.Add(Key(s.A, s.B));
            centroid = new Vector2d[mesh.Triangles.Count];
            star = new List<int>[mesh.Vertices.Count];
            for (int t = 0; t < centroid.Length; ++t)
            {
                Index3i tr = mesh.Triangles[t];
                for (int k = 0; k < 3; ++k) (star[tr[k]] ?? (star[tr[k]] = new List<int>())).Add(t);
                centroid[t] = (mesh.Vertices[tr.a] + mesh.Vertices[tr.b] + mesh.Vertices[tr.c]) / 3.0;
            }
        }

        static long Key(int a, int b) => a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;

        /// <summary> The shortest path from <paramref name="from"/> to <paramref name="to"/> (both inside the domain). </summary>
        public NavPathResult Find(Vector2d from, Vector2d to)
        {
            if (!mesh.TryLocate(from, out int ts)) return new NavPathResult(NavPathStatus.StartOutside, null, null);
            if (!mesh.TryLocate(to, out int te)) return new NavPathResult(NavPathStatus.EndOutside, null, null);
            var corridor = Corridor(Holding(ts, from), Holding(te, to), from, to);
            if (corridor == null) return new NavPathResult(NavPathStatus.NoPath, null, null);
            return Pull(corridor, from, to);
        }

        /// <summary> The shortest path inside a given corridor (a chain of neighbouring triangles across unconstrained edges). </summary>
        public NavPathResult StringPull(IReadOnlyList<int> corridor, Vector2d from, Vector2d to)
        {
            if (corridor == null || corridor.Count == 0) return new NavPathResult(NavPathStatus.InvalidCorridor, null, null);
            var list = new List<int>(corridor);
            foreach (int t in list) if (t < 0 || t >= mesh.Triangles.Count) return new NavPathResult(NavPathStatus.InvalidCorridor, null, null);
            if (!Inside(list[0], from) || !Inside(list[list.Count - 1], to)) return new NavPathResult(NavPathStatus.InvalidCorridor, null, null);
            for (int i = 0; i + 1 < list.Count; ++i)
                if (!SharedEdge(list[i], list[i + 1], out _, out _) || (i > 0 && list[i - 1] == list[i + 1])) return new NavPathResult(NavPathStatus.InvalidCorridor, null, null);
            return Pull(list, from, to);
        }

        bool Inside(int t, Vector2d p)
        {
            Index3i tr = mesh.Triangles[t];
            for (int k = 0; k < 3; ++k)
                if (ExactPredicates.Orient2d(mesh.Vertices[tr[k]], mesh.Vertices[tr[(k + 1) % 3]], p) < 0) return false;
            return true;
        }

        /// <summary> All triangles that hold p, given one of them: the star of a vertex at p, both sides of an edge through p, or t alone. </summary>
        IReadOnlyList<int> Holding(int t, Vector2d p)
        {
            Index3i tr = mesh.Triangles[t];
            for (int k = 0; k < 3; ++k)
                if (mesh.Vertices[tr[k]] == p) return star[tr[k]];
            for (int k = 0; k < 3; ++k)
            {
                int n = mesh.Neighbours[t][k];
                if (n >= 0 && ExactPredicates.Orient2d(mesh.Vertices[tr[(k + 1) % 3]], mesh.Vertices[tr[(k + 2) % 3]], p) == 0) return new[] { t, n };
            }
            return new[] { t };
        }

        /// <summary> The edge across which t leads to n (false if they are not neighbours or the edge is a constraint); left and right as seen leaving t. </summary>
        bool SharedEdge(int t, int n, out int left, out int right)
        {
            left = right = -1;
            Index3i nb = mesh.Neighbours[t];
            Index3i tr = mesh.Triangles[t];
            for (int k = 0; k < 3; ++k)
            {
                if (nb[k] != n) continue;
                int b = tr[(k + 1) % 3], c = tr[(k + 2) % 3];
                if (constrained.Contains(Key(b, c))) return false;
                right = b; left = c; // leaving a counter-clockwise triangle across edge b->c, c is on the left
                return true;
            }
            return false;
        }

        List<int> Corridor(IReadOnlyList<int> starts, IReadOnlyList<int> goals, Vector2d from, Vector2d to)
        {
            var goal = new HashSet<int>(goals);
            int common = int.MaxValue;
            foreach (int s in starts) if (goal.Contains(s)) common = Math.Min(common, s);
            if (common < int.MaxValue) return new List<int> { common };
            int nt = mesh.Triangles.Count;
            var g = new double[nt];
            var parent = new int[nt];
            var closed = new bool[nt];
            for (int i = 0; i < nt; ++i) { g[i] = double.PositiveInfinity; parent[i] = -1; }
            var open = new SortedSet<(double f, int id)>();
            foreach (int s in starts)
            {
                g[s] = (centroid[s] - from).Length;
                open.Add((g[s] + (centroid[s] - to).Length, s));
            }
            while (open.Count > 0)
            {
                var top = open.Min; open.Remove(top);
                int t = top.id;
                if (closed[t]) continue;
                closed[t] = true;
                if (goal.Contains(t))
                {
                    var path = new List<int>();
                    for (int c = t; c >= 0; c = parent[c]) path.Add(c);
                    path.Reverse();
                    return path;
                }
                for (int k = 0; k < 3; ++k)
                {
                    int n = mesh.Neighbours[t][k];
                    if (n < 0 || closed[n] || !SharedEdge(t, n, out _, out _)) continue;
                    double ng = g[t] + (centroid[t] - centroid[n]).Length;
                    if (ng < g[n])
                    {
                        g[n] = ng; parent[n] = t;
                        open.Add((ng + (centroid[n] - to).Length, n));
                    }
                }
            }
            return null;
        }

        NavPathResult Pull(List<int> full, Vector2d from, Vector2d to)
        {
            // A query point on a portal edge (the funnel would be flat there) is already in the next triangle: drop that portal.
            int lo = 0, hi = full.Count - 1;
            while (lo < hi && SharedEdge(full[lo], full[lo + 1], out int l0, out int r0) && OnSegment(mesh.Vertices[l0], mesh.Vertices[r0], from)) ++lo;
            while (hi > lo && SharedEdge(full[hi - 1], full[hi], out int l1, out int r1) && OnSegment(mesh.Vertices[l1], mesh.Vertices[r1], to)) --hi;
            var corridor = full.GetRange(lo, hi - lo + 1);
            NavPathResult inner = PullCorridor(corridor, from, to);
            return new NavPathResult(NavPathStatus.Success, inner.Path, full);
        }

        static bool OnSegment(Vector2d a, Vector2d b, Vector2d p) =>
            ExactPredicates.Orient2d(a, b, p) == 0 && Math.Min(a.x, b.x) <= p.x && p.x <= Math.Max(a.x, b.x) && Math.Min(a.y, b.y) <= p.y && p.y <= Math.Max(a.y, b.y);

        NavPathResult PullCorridor(List<int> corridor, Vector2d from, Vector2d to)
        {
            int n = corridor.Count; // portals 0..n: the start, n - 1 edges, the end
            var pl = new Vector2d[n + 1];
            var pr = new Vector2d[n + 1];
            pl[0] = pr[0] = from;
            for (int i = 0; i + 1 < corridor.Count; ++i)
            {
                SharedEdge(corridor[i], corridor[i + 1], out int l, out int r);
                pl[i + 1] = mesh.Vertices[l];
                pr[i + 1] = mesh.Vertices[r];
            }
            pl[n] = pr[n] = to;
            var path = new List<Vector2d> { from };

            Vector2d apex = from, left = from, right = from;
            int apexIndex = 0, leftIndex = 0, rightIndex = 0;
            for (int i = 1; i <= n; ++i)
            {
                Vector2d l = pl[i], r = pr[i];
                // tighten the right side
                if (ExactPredicates.Orient2d(apex, right, r) >= 0)
                {
                    if (apex == right || ExactPredicates.Orient2d(apex, left, r) < 0) { right = r; rightIndex = i; }
                    else
                    {
                        path.Add(left); apex = left; apexIndex = leftIndex;
                        left = apex; right = apex; leftIndex = rightIndex = apexIndex;
                        i = apexIndex; continue;
                    }
                }
                // tighten the left side
                if (ExactPredicates.Orient2d(apex, left, l) <= 0)
                {
                    if (apex == left || ExactPredicates.Orient2d(apex, right, l) > 0) { left = l; leftIndex = i; }
                    else
                    {
                        path.Add(right); apex = right; apexIndex = rightIndex;
                        left = apex; right = apex; leftIndex = rightIndex = apexIndex;
                        i = apexIndex; continue;
                    }
                }
            }
            path.Add(to);

            // drop repeated points and interior points on the segment between their neighbours
            var clean = new List<Vector2d>();
            foreach (Vector2d p in path)
            {
                if (clean.Count > 0 && clean[clean.Count - 1] == p) continue;
                while (clean.Count >= 2 && ExactPredicates.Orient2d(clean[clean.Count - 2], clean[clean.Count - 1], p) == 0 && Between(clean[clean.Count - 2], clean[clean.Count - 1], p))
                    clean.RemoveAt(clean.Count - 1);
                clean.Add(p);
            }
            // (a path from a point to itself has a start and an end too)
            if (clean.Count == 1) clean.Add(to);
            return new NavPathResult(NavPathStatus.Success, clean, corridor);
        }

        // for collinear a, b, c with b != a: c lies beyond b (compared per coordinate: a dot product underflows at small scales)
        static bool Between(Vector2d a, Vector2d b, Vector2d c) =>
            a.x != b.x ? (b.x > a.x ? c.x > b.x : c.x < b.x) : (b.y > a.y ? c.y > b.y : c.y < b.y);
    }
}
