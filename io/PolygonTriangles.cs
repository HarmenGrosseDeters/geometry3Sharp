using System;
using System.Collections.Generic;
using System.Globalization;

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

        // a face counts as not flat when a corner lies off the mean plane by more than FlatTolerance of the face's width (the
        // smaller extent of a long face), and by more than FlatFloor of its radius (rounded coordinates of a thin face)
        const double FlatTolerance = 1e-2;
        const double FlatFloor = 1e-4;

        /// <summary>
        /// The faces of one read that are not flat: their number and the largest distance of a corner from the mean plane of
        /// its face (through the corners' centre, normal to the area vector). The readers only report it, the triangles of
        /// such a face depend on how it is split.
        /// </summary>
        public struct NotFlatFaces
        {
            public int Count;
            public double MaxDistance;

            public void Add(IReadOnlyList<Vector3d> corners)
            {
                double distance = OffPlane(corners);
                if (distance > 0) {
                    ++Count;
                    MaxDistance = Math.Max(MaxDistance, distance);
                }
            }

            /// <summary> the warning of a read, after the reader's name </summary>
            public string Message => string.Format(CultureInfo.InvariantCulture,
                "{0} faces with more than three corners are not flat (largest distance of a corner from its face's mean plane: {1:G3}); their triangles depend on how they are split",
                Count, MaxDistance);
        }

        /// <summary>
        /// The largest distance of a corner from the mean plane of the polygon if it is more than 1/100 of the polygon's
        /// width (area over diameter) and 1/10,000 of its radius, else 0; also 0 for fewer than four corners and for a
        /// polygon without area (it has no plane).
        /// </summary>
        public static double OffPlane(IReadOnlyList<Vector3d> corners)
        {
            int n = corners.Count;
            if (n < 4)
                return 0;
            Vector3d p0 = corners[0], sum = Vector3d.Zero;
            for (int k = 1; k < n; ++k)
                sum += corners[k] - p0;
            Vector3d center = p0 + sum / n;
            // (in units of the largest coordinate difference: no overflow, and the same decision at every 2^k scale)
            double size = 0;
            for (int k = 0; k < n; ++k)
                size = Math.Max(size, (corners[k] - center).MaxAbs);
            if (!(size > 0 && size <= double.MaxValue))
                return 0;
            Vector3d normal = Vector3d.Zero;
            double radius = 0;
            Vector3d previous = (corners[n - 1] - center) / size;
            for (int k = 0; k < n; ++k) {
                Vector3d q = (corners[k] - center) / size;
                normal += previous.Cross(q);
                radius = Math.Max(radius, q.Length);
                previous = q;
            }
            double length = normal.Length;
            if (!(length > 1e-8 * radius * radius))
                return 0;
            normal /= length;
            double largest = 0;
            for (int k = 0; k < n; ++k)
                largest = Math.Max(largest, Math.Abs(((corners[k] - center) / size).Dot(normal)));
            // (length is twice the area: for a square the width is the radius, for a long face its short side)
            double width = length / (4 * radius);
            return largest > FlatTolerance * width && largest > FlatFloor * radius ? largest * size : 0;
        }

        /// <summary>
        /// The triangles of the polygon with these corners, as indices into corners, in the orientation of the polygon;
        /// null if the fan (0, k, k+1) is to be used. overlaps is true if the fan is used although one of its triangles
        /// faces against the polygon (no other split either: the outline crosses itself, or one with more than
        /// <see cref="DPolyMesh.MaxEarClipVertices"/> corners touches itself; see Delaunay).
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
        // indices, or null if it has none with a vertex per corner: the outline crosses itself, or touches itself (within the
        // tolerance of the triangulation, 2^-41 of its size) other than along the edge to a
        // hole or an inward slit. An outline may run along an edge twice, there and back: that is how files write
        // a face with holes. The triangulation has one vertex where such an outline has two corners, so each triangle corner
        // is given to the outline corner whose sector it lies in.
        static List<Index3i> Delaunay(IReadOnlyList<Vector3d> corners, Vector3d normal)
        {
            // in the plane, relative to the first corner: the tolerance follows the largest coordinate
            int n = corners.Count;
            normal.Normalize(0);
            Vector3d.MakePerpVectors(ref normal, out Vector3d u, out Vector3d w);
            var points = new Vector2d[n];
            double size = 0, largest = 0;
            for (int k = 0; k < n; ++k) {
                Vector3d d = corners[k] - corners[0];
                points[k] = new Vector2d(d.Dot(u), d.Dot(w));
                size = Math.Max(size, Math.Max(Math.Abs(points[k].x), Math.Abs(points[k].y)));
                largest = Math.Max(largest, corners[k].MaxAbs);
            }
            if (!(size <= DelaunayMesh2.CoordinateLimit))
                return null;

            // (a corner that the triangulation would merge with the one before it, eg the end of an arc computed twice, is
            // an ear without area, cut first; far from the origin a few rounding steps of the coordinates are more than the
            // tolerance of the triangulation)
            double merge = Math.Max(2 * ConstrainedDelaunayMesh2.AutoToleranceFactor * size, largest / (1L << 50));
            var triangles = new List<Index3i>(n - 2);
            var ring = new List<int>(n);
            for (int k = 0; k < n; ++k) {
                if (ring.Count > 0 && points[k].Distance(points[ring[ring.Count - 1]]) <= merge)
                    triangles.Add(new Index3i(ring[ring.Count - 1], k, (k + 1) % n));
                else
                    ring.Add(k);
            }
            while (ring.Count > 3 && points[ring[ring.Count - 1]].Distance(points[0]) <= merge) {
                triangles.Add(new Index3i(ring[ring.Count - 2], ring[ring.Count - 1], 0));
                ring.RemoveAt(ring.Count - 1);
            }
            int m = ring.Count;
            if (m < 3)
                return null;

            var input = new ConstrainedMesh2Input();
            var outline = new int[m];
            for (int k = 0; k < m; ++k) {
                input.Points.Add(points[ring[k]]);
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
