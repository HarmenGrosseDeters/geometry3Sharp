// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary> Outcome of <see cref="ConvexPartition2d"/>. </summary>
    public enum ConvexPartition2dStatus
    {
        /// <summary> At least one convex piece. </summary>
        Success,
        /// <summary> The domain has no triangle (empty or degenerate polygon). </summary>
        Empty,
        /// <summary> The polygon could not be triangulated; see <see cref="ConvexPartition2dResult.Detail"/>. </summary>
        TriangulationFailed
    }

    /// <summary> Options of <see cref="ConvexPartition2d"/>. </summary>
    public sealed class ConvexPartition2dOptions
    {
        /// <summary>
        /// False (default): a vertex of a piece that lies exactly on the segment between its two neighbours is dropped, so
        /// every piece is strictly convex. The neighbouring piece may keep that vertex (a T junction). True: pieces keep
        /// every mesh vertex, so the partition stays conforming (all pieces share their end points).
        /// </summary>
        public bool KeepCollinearVertices = false;
    }

    /// <summary> The convex pieces of a polygon and where they came from. </summary>
    public sealed class ConvexPartition2dResult
    {
        public ConvexPartition2dStatus Status { get; }
        /// <summary> Why the triangulation failed (empty on success). </summary>
        public string Detail { get; }
        /// <summary> Counter-clockwise convex pieces, in a deterministic order (by the lowest triangle that the piece contains). </summary>
        public IReadOnlyList<Polygon2d> Pieces { get; }
        /// <summary> For each piece, the vertex ids of the triangulation (<see cref="ConstrainedMesh2.Vertices"/>) of its corners, in order. </summary>
        public IReadOnlyList<int[]> PieceVertices { get; }
        /// <summary> The mesh the partition was made from (null if the triangulation failed). </summary>
        public ConstrainedMesh2 Mesh { get; }
        /// <summary> Number of triangulation diagonals that remain as piece borders. </summary>
        public int RemainingDiagonals { get; }
        public bool Ok => Status == ConvexPartition2dStatus.Success;

        internal ConvexPartition2dResult(ConvexPartition2dStatus status, string detail, IReadOnlyList<Polygon2d> pieces,
            IReadOnlyList<int[]> pieceVertices, ConstrainedMesh2 mesh, int remainingDiagonals)
        {
            Status = status; Detail = detail ?? ""; Pieces = pieces; PieceVertices = pieceVertices; Mesh = mesh; RemainingDiagonals = remainingDiagonals;
        }
    }

    /// <summary>
    /// Convex partition of a polygon with holes by the algorithm of Hertel and Mehlhorn: triangulate (constrained Delaunay),
    /// then drop every diagonal whose removal leaves a convex angle (at most 180 degrees) at both of its end points. The
    /// pieces are convex and tile the polygon exactly: they are unions of the triangles of one triangulation, so no point
    /// is constructed. All decisions are exact orientation tests, so the result does not depend on the scale or position of
    /// the input beyond what the triangulation depends on.
    /// Quality: each reflex vertex (interior angle above 180 degrees; vertices of holes included) has at most two essential
    /// diagonals, so for a polygon with h holes there are at most 2r - h + 1 pieces (for a mesh without interior vertices
    /// and without interior constraints; those are not covered by the bound), which is at most four times the optimum
    /// for a simple polygon (the paper states the bound for simple polygons; the bound with holes is derived from Euler's formula).
    /// The result is not minimal and depends on the triangulation and on the order in which diagonals are tried (by ascending
    /// end vertex ids). The same input gives the same result; listing its points in another order can give another partition.
    /// Not the 3D <see cref="MeshConvexDecomposition"/>.
    /// </summary>
    public static class ConvexPartition2d
    {
        /// <summary> Partition of <paramref name="polygon"/> (outer ring and holes; either orientation). </summary>
        public static ConvexPartition2dResult HertelMehlhorn(GeneralPolygon2d polygon, ConvexPartition2dOptions options = null)
        {
            if (polygon == null) throw new ArgumentNullException(nameof(polygon));
            var input = new ConstrainedMesh2Input();
            AddRing(input, polygon.Outer, false);
            foreach (Polygon2d h in polygon.Holes) AddRing(input, h, true);
            if (input.Rings.Count == 0 || input.Rings[0].Hole)
                return new ConvexPartition2dResult(ConvexPartition2dStatus.Empty, "", new Polygon2d[0], new int[0][], null, 0);
            var tri = new ConstrainedDelaunayMesh2().Compute(input);
            if (tri.Status == Triangulation2Status.Failed)
                return new ConvexPartition2dResult(ConvexPartition2dStatus.TriangulationFailed, tri.FailureKind + ": " + tri.FailureDetail,
                    new Polygon2d[0], new int[0][], null, 0);
            return HertelMehlhorn(tri.Mesh, options);
        }

        static void AddRing(ConstrainedMesh2Input input, Polygon2d ring, bool hole)
        {
            if (ring == null || ring.VertexCount < 3) return;
            var ids = new int[ring.VertexCount];
            for (int i = 0; i < ids.Length; ++i) { ids[i] = input.Points.Count; input.Points.Add(ring[i]); }
            input.Rings.Add(new Mesh2Ring(ids, hole));
        }

        /// <summary>
        /// Partition of the domain of <paramref name="mesh"/>. The edges of its constraints (<see cref="ConstrainedMesh2.Subsegments"/>)
        /// are never removed, so a constraint inside the domain splits pieces.
        /// </summary>
        public static ConvexPartition2dResult HertelMehlhorn(ConstrainedMesh2 mesh, ConvexPartition2dOptions options = null)
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            options = options ?? new ConvexPartition2dOptions();
            int nt = mesh.Triangles.Count;
            if (nt == 0)
                return new ConvexPartition2dResult(ConvexPartition2dStatus.Empty, "", new Polygon2d[0], new int[0][], mesh, 0);

            // half edge 3t+k runs from Triangles[t][k] to Triangles[t][(k+1)%3]; its twin is across Neighbours[t][(k+2)%3]
            var from = new int[3 * nt];
            var next = new int[3 * nt];
            var prev = new int[3 * nt];
            var twin = new int[3 * nt];
            var alive = new bool[3 * nt];
            for (int t = 0; t < nt; ++t)
            {
                Index3i tr = mesh.Triangles[t];
                for (int k = 0; k < 3; ++k)
                {
                    int h = 3 * t + k;
                    from[h] = tr[k];
                    next[h] = 3 * t + (k + 1) % 3;
                    prev[h] = 3 * t + (k + 2) % 3;
                    alive[h] = true;
                    twin[h] = -1;
                }
            }

            var constrained = new HashSet<long>(EdgeKeyComparer.Instance);
            foreach (Mesh2Subsegment s in mesh.Subsegments) constrained.Add(Key(s.A, s.B));

            var diagonals = new List<(long key, int h)>();
            for (int t = 0; t < nt; ++t)
            {
                Index3i tr = mesh.Triangles[t];
                Index3i nb = mesh.Neighbours[t];
                for (int k = 0; k < 3; ++k)
                {
                    int n = nb[(k + 2) % 3];
                    if (n < 0) continue;
                    int h = 3 * t + k;
                    int a = tr[k], b = tr[(k + 1) % 3];
                    int g = -1;
                    Index3i tn = mesh.Triangles[n];
                    for (int j = 0; j < 3; ++j)
                        if (tn[j] == b && tn[(j + 1) % 3] == a) { g = 3 * n + j; break; }
                    if (g < 0) throw new InvalidOperationException("ConvexPartition2d: neighbour without the reversed edge");
                    twin[h] = g;
                    if (constrained.Contains(Key(a, b))) continue;
                    if (h < g) diagonals.Add((Key(a, b), h)); // each diagonal once, by its lower half edge
                }
            }
            diagonals.Sort((x, y) => x.key != y.key ? x.key.CompareTo(y.key) : x.h.CompareTo(y.h));

            var parent = new int[nt];
            for (int t = 0; t < nt; ++t) parent[t] = t;
            int Find(int x) { while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; }

            Vector2d P(int vertexId) => mesh.Vertices[vertexId];
            int remaining = 0;
            foreach (var d in diagonals)
            {
                int h = d.h, g = twin[h];
                int rh = Find(h / 3), rg = Find(g / 3);
                if (rh == rg) { ++remaining; continue; } // a second diagonal between the same two pieces would enclose a hole
                int u = from[h], v = from[g];
                // after removal the corner at u is (from[prev h], u, to[next g]) and at v (from[prev g], v, to[next h])
                int a = from[prev[h]], dd = EndOf(next[g], next, from);
                int w = from[prev[g]], x = EndOf(next[h], next, from);
                if (!ConvexCorner(P(a), P(u), P(dd)) || !ConvexCorner(P(w), P(v), P(x))) { ++remaining; continue; }
                int ph = prev[h], nh = next[h], pg = prev[g], ng = next[g];
                next[ph] = ng; prev[ng] = ph;
                next[pg] = nh; prev[nh] = pg;
                alive[h] = false; alive[g] = false;
                parent[rh] = rg;
            }

            var pieces = new List<Polygon2d>();
            var pieceVerts = new List<int[]>();
            var seen = new bool[3 * nt];
            for (int h0 = 0; h0 < 3 * nt; ++h0)
            {
                if (!alive[h0] || seen[h0]) continue;
                var ids = new List<int>();
                int h = h0;
                do { seen[h] = true; ids.Add(from[h]); h = next[h]; } while (h != h0);
                if (!options.KeepCollinearVertices) DropCollinear(ids, mesh);
                if (ids.Count < 3) continue;
                var poly = new Polygon2d();
                foreach (int id in ids) poly.AppendVertex(mesh.Vertices[id]);
                pieces.Add(poly);
                pieceVerts.Add(ids.ToArray());
            }
            return new ConvexPartition2dResult(ConvexPartition2dStatus.Success, "", pieces, pieceVerts, mesh, remaining);
        }

        /// <summary>
        /// True if the angle at <paramref name="u"/> on the way a, u, c is at most 180 degrees: a left turn, or straight on.
        /// A zero turn that goes back the way it came is a 360 degree corner (the diagonal would be left dangling).
        /// </summary>
        static bool ConvexCorner(Vector2d a, Vector2d u, Vector2d c)
        {
            int o = ExactPredicates.Orient2d(a, u, c);
            if (o != 0) return o > 0;
            return a.x != u.x ? (u.x > a.x ? c.x > u.x : c.x < u.x) : (u.y > a.y ? c.y > u.y : c.y < u.y);
        }

        static int EndOf(int halfEdge, int[] next, int[] from) => from[next[halfEdge]];

        static void DropCollinear(List<int> ids, ConstrainedMesh2 mesh)
        {
            bool changed = true;
            while (changed && ids.Count > 3)
            {
                changed = false;
                for (int i = 0; i < ids.Count && ids.Count > 3; ++i)
                {
                    int a = ids[(i + ids.Count - 1) % ids.Count], b = ids[i], c = ids[(i + 1) % ids.Count];
                    if (ExactPredicates.Orient2d(mesh.Vertices[a], mesh.Vertices[b], mesh.Vertices[c]) == 0)
                    {
                        ids.RemoveAt(i); --i; changed = true;
                    }
                }
            }
        }

        static long Key(int a, int b) => a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;
    }
}
