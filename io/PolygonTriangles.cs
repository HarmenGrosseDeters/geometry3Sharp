using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// How the OBJ, OFF and PLY readers split a face with more than three corners: the fan from the first corner, unless a
    /// triangle of that fan faces against the polygon (a corner points inwards), where the fan leaves the face and overlaps
    /// itself. Then ears are cut in the plane of the polygon (<see cref="DPolyMesh.TriangulateFace(int, List{Index3i})"/>);
    /// a polygon with more than <see cref="DPolyMesh.MaxEarClipVertices"/> corners, for which ear clipping is too slow, gets
    /// its constrained Delaunay triangulation (<see cref="ConstrainedDelaunayMesh2"/>).
    /// </summary>
    static class PolygonTriangles
    {
        // a fan triangle counts as facing against the polygon below this share of the polygon's area: less is rounding of
        // collinear corners, whose triangles stay those of the fan
        const double FlipTolerance = 1e-10;

        /// <summary>
        /// The triangles of the polygon with these corners, as indices into corners, in the orientation of the polygon;
        /// null if the fan (0, k, k+1) is to be used. overlaps is true if the fan is used although one of its triangles
        /// faces against the polygon (no other split either: a self-intersecting outline).
        /// </summary>
        public static List<Index3i> Ears(IReadOnlyList<Vector3d> corners, out bool overlaps)
        {
            overlaps = false;
            int n = corners.Count;
            if (n < 4)
                return null;

            // twice the area vector (Newell), summed from corner 0
            Vector3d p0 = corners[0], normal = Vector3d.Zero;
            for (int k = 1; k + 1 < n; ++k)
                normal += (corners[k] - p0).Cross(corners[k + 1] - p0);
            double limit = -FlipTolerance * normal.LengthSquared;

            bool flipped = false;
            for (int k = 1; k + 1 < n && flipped == false; ++k)
                flipped = (corners[k] - p0).Cross(corners[k + 1] - p0).Dot(normal) < limit;
            if (flipped == false)
                return null;

            overlaps = true;
            List<Index3i> triangles;
            if (n > DPolyMesh.MaxEarClipVertices) {
                triangles = Delaunay(corners, normal);
                if (triangles == null)
                    return null;
            } else {
                var polygon = new DPolyMesh(n, 1, n);
                int[] face = new int[n];
                for (int k = 0; k < n; ++k)
                    face[k] = polygon.AppendVertex(corners[k]);
                polygon.AppendFace(face);
                triangles = new List<Index3i>(n - 2);
                polygon.TriangulateFace(0, triangles);
            }
            foreach (Index3i t in triangles) {
                Vector3d a = corners[t.a];
                if ((corners[t.b] - a).Cross(corners[t.c] - a).Dot(normal) < limit)
                    return null;
            }
            overlaps = false;
            return triangles;
        }

        // The constrained Delaunay triangulation of the polygon in the plane of its normal, as n - 2 triangles of corner
        // indices, or null if the outline has none (it crosses itself, or comes closer to itself than the tolerance of the
        // triangulation, 2^-41 of its size). An outline may run along an edge twice, there and back: that is how files write
        // a face with holes. The triangulation has one vertex where such an outline has two corners, so each triangle corner
        // is given to the outline corner whose sector it lies in.
        static List<Index3i> Delaunay(IReadOnlyList<Vector3d> corners, Vector3d normal)
        {
            // (a corner at the position of the one before it is an ear without area, cut first)
            int n = corners.Count;
            var triangles = new List<Index3i>(n - 2);
            var ring = new List<int>(n);
            for (int k = 0; k < n; ++k) {
                if (ring.Count > 0 && corners[k] == corners[ring[ring.Count - 1]])
                    triangles.Add(new Index3i(ring[ring.Count - 1], k, (k + 1) % n));
                else
                    ring.Add(k);
            }
            while (ring.Count > 3 && corners[ring[ring.Count - 1]] == corners[0]) {
                triangles.Add(new Index3i(ring[ring.Count - 2], ring[ring.Count - 1], 0));
                ring.RemoveAt(ring.Count - 1);
            }
            int m = ring.Count;
            if (m < 3)
                return null;

            // relative to the first corner: the tolerance follows the largest coordinate
            Vector3d u = Vector3d.Zero, w = Vector3d.Zero;
            normal.Normalize(0);
            Vector3d.MakePerpVectors(ref normal, out u, out w);
            var input = new ConstrainedMesh2Input();
            var outline = new int[m];
            for (int k = 0; k < m; ++k) {
                Vector3d d = corners[ring[k]] - corners[0];
                input.Points.Add(new Vector2d(d.Dot(u), d.Dot(w)));
                outline[k] = k;
            }
            input.Rings.Add(new Mesh2Ring(outline));
            ConstrainedTriangulation2Result result = new ConstrainedDelaunayMesh2() { ResolveCrossings = false }.Compute(input);
            ConstrainedMesh2 mesh = result.Mesh;
            if (result.Status == Triangulation2Status.Failed || mesh == null || mesh.TriangleCount != m - 2)
                return null;

            // side 3t + j runs from corner j of triangle t to the next one
            var side = new Dictionary<Index2i, int>(3 * (m - 2));
            for (int t = 0; t < m - 2; ++t) {
                Index3i v = mesh.Triangles[t];
                for (int j = 0; j < 3; ++j)
                    side[new Index2i(v[j], v[(j + 1) % 3])] = 3 * t + j;
            }
            var edges = new HashSet<Index2i>();
            for (int k = 0; k < m; ++k)
                if (edges.Add(new Index2i(mesh.InputToVertex[k], mesh.InputToVertex[(k + 1) % m])) == false)
                    return null;

            // the sector of corner k: from the outline edge that leaves it, triangle by triangle, to the one that arrives
            var cornerOf = new int[3 * (m - 2)];
            for (int i = 0; i < cornerOf.Length; ++i)
                cornerOf[i] = -1;
            for (int k = 0; k < m; ++k) {
                int a = mesh.InputToVertex[k], b = mesh.InputToVertex[(k + 1) % m];
                while (true) {
                    if (side.TryGetValue(new Index2i(a, b), out int s) == false || cornerOf[s] >= 0)
                        return null;
                    cornerOf[s] = ring[k];
                    b = mesh.Triangles[s / 3][(s % 3 + 2) % 3];
                    if (edges.Contains(new Index2i(b, a)))
                        break;
                }
            }
            for (int t = 0; t < m - 2; ++t) {
                var c = new Index3i(cornerOf[3 * t], cornerOf[3 * t + 1], cornerOf[3 * t + 2]);
                if (c.a < 0 || c.b < 0 || c.c < 0)
                    return null;
                triangles.Add(c);
            }
            return triangles;
        }
    }
}
