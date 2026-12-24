using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// How the OBJ, OFF and PLY readers split a face with more than three corners: the fan from the first corner, unless a
    /// triangle of that fan faces against the polygon (a corner points inwards), where the fan leaves the face and overlaps
    /// itself. Then ears are cut in the plane of the polygon (<see cref="DPolyMesh.TriangulateFace(int, List{Index3i})"/>).
    /// </summary>
    static class PolygonTriangles
    {
        // a fan triangle counts as facing against the polygon below this share of the polygon's area: less is rounding of
        // collinear corners, whose triangles stay those of the fan
        const double FlipTolerance = 1e-10;

        /// <summary>
        /// The triangles of the polygon with these corners, as indices into corners, in the orientation of the polygon;
        /// null if the fan (0, k, k+1) is to be used. overlaps is true if the fan is used although one of its triangles
        /// faces against the polygon (no ears either: a self-intersecting outline, or too many corners).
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
            if (n > DPolyMesh.MaxEarClipVertices)
                return null;
            var polygon = new DPolyMesh(n, 1, n);
            int[] face = new int[n];
            for (int k = 0; k < n; ++k)
                face[k] = polygon.AppendVertex(corners[k]);
            polygon.AppendFace(face);
            var triangles = new List<Index3i>(n - 2);
            polygon.TriangulateFace(0, triangles);
            foreach (Index3i t in triangles) {
                Vector3d a = corners[t.a];
                if ((corners[t.b] - a).Cross(corners[t.c] - a).Dot(normal) < limit)
                    return null;
            }
            overlaps = false;
            return triangles;
        }
    }
}
