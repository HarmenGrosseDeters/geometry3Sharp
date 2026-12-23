using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// The rule of <see cref="MeshRobustRepair.LeaveOutLooseSheets"/> (#3499): which separable parts of an input (MeshRobustRepairLostParts) are flat open
    /// sheets that bound no solid. All of it must hold; a part that is not surely a sheet is none, so the repair keeps its refusal:
    ///   1. open, and flat: every vertex within Flatness of the part's diagonal of the plane of its largest triangle;
    ///   2. one layer: seen along the normal, no sample of a triangle is covered by another triangle of the part. The boundary of a solid covers every point at
    ///      least twice, however thin it is and whatever its cracks and orientations are. Exact copies of a triangle enclose nothing and count once;
    ///   3. nothing close in front of it: on either side at most NearBlocked of the view (weighted by the cosine) is blocked within the part's diagonal. The two
    ///      faces of a wall that are parts of their own fail here;
    ///   4. it closes off no space: on either side at most FarBlocked of the view is blocked at any distance. A panel of a body with gaps around it fails here.
    /// The orientation of the triangles is not used. Every length is relative to the part, so a 2^k scaled input gives the same answer. Serial, deterministic
    /// </summary>
    internal static class MeshRobustRepairLooseSheets
    {
        internal const double Flatness = 1e-3;
        internal const double NearBlocked = 0.25;
        internal const double FarBlocked = 0.8;
        internal const int LayerSubdivisions = 4;
        internal const int ViewPoints = 16;
        internal const int ViewDirections = 64;
        /// <summary> parts with more triangles than this are not judged (no sheet) </summary>
        internal const int MaxTriangles = 1 << 16;

        /// <summary> why a part is no sheet: "" if it is one </summary>
        internal static string NotASheet(DMesh3 mesh, DMeshAABBTree3 tree, MeshRobustRepairLostParts.Part part)
        {
            List<int> tris = part.Triangles;
            double size = part.Diagonal;
            if (part.Open == false)
                return "closed";
            if (tris.Count > MaxTriangles)
                return "too many triangles";
            // the exact copies of a triangle count once (the same three positions in any order)
            var kept = new List<int>();
            var known = new HashSet<Corners>();
            int largest = -1;
            double largestArea = 0;
            foreach (int t in tris) {
                Vector3d a = Vector3d.Zero, b = a, c = a;
                mesh.GetTriVertices(t, ref a, ref b, ref c);
                if (known.Add(new Corners(a, b, c)) == false)
                    continue;
                double area = mesh.GetTriArea(t);
                if (!(area > 0))
                    continue;
                kept.Add(t);
                if (area > largestArea) {
                    largestArea = area;
                    largest = t;
                }
            }
            if (largest < 0)
                return "no area";
            Vector3d normal = mesh.GetTriNormal(largest), origin = mesh.GetTriVertex(largest, 0);
            if (!(normal.LengthSquared > 0.5))
                return "no area";
            foreach (int t in tris)
                for (int k = 0; k < 3; ++k)
                    if (!(Math.Abs((mesh.GetTriVertex(t, k) - origin).Dot(normal)) <= Flatness * size))
                        return "not flat";

            Vector3d u = Vector3d.Zero, v = Vector3d.Zero;
            Vector3d.GenerateComplementBasis(ref u, ref v, normal);
            if (one_layer(mesh, kept, origin, u, v, 1 / size) == false)
                return "layers";

            // the view from points of the largest triangles
            kept.Sort((s, t) => { int c = mesh.GetTriArea(t).CompareTo(mesh.GetTriArea(s)); return c != 0 ? c : s.CompareTo(t); });
            Vector3d[] directions = view_directions();
            var own = new HashSet<int>(tris);
            int stride = Math.Max(1, kept.Count / ViewPoints);
            for (int i = 0, points = 0; i < kept.Count && points < ViewPoints; i += stride, ++points) {
                Vector3d p = mesh.GetTriCentroid(kept[i]);
                for (int side = -1; side <= 1; side += 2) {
                    int near = 0, far = 0;
                    foreach (Vector3d d in directions) {
                        var ray = new Ray3d(p, (d.x * u + d.y * v + side * d.z * normal).Normalized, true);
                        double distance = first_hit(mesh, tree, ray, own);
                        if (distance < double.PositiveInfinity)
                            far++;
                        if (distance <= size)
                            near++;
                    }
                    if (near > NearBlocked * directions.Length)
                        return "faces something near";
                    if (far > FarBlocked * directions.Length)
                        return "closes off a space";
                }
            }
            return "";
        }

        // the distance along the ray to the first triangle that is not of the part, infinite without one
        static double first_hit(DMesh3 mesh, DMeshAABBTree3 tree, Ray3d ray, HashSet<int> own)
        {
            tree.TriangleFilterF = (t) => own.Contains(t) == false;
            try {
                int hit = tree.FindNearestHitTriangle(ray);
                if (hit == DMesh3.InvalidID)
                    return double.PositiveInfinity;
                var cross = new IntrRay3Triangle3(ray, new Triangle3d(mesh.GetTriVertex(hit, 0), mesh.GetTriVertex(hit, 1), mesh.GetTriVertex(hit, 2)));
                return cross.Find() ? cross.RayParameter : 0;
            } finally {
                tree.TriangleFilterF = null;
            }
        }

        // every triangle's samples, projected along the normal, are covered by that triangle alone
        static bool one_layer(DMesh3 mesh, List<int> tris, Vector3d origin, Vector3d u, Vector3d v, double scale)
        {
            var flat = new DMesh3();
            foreach (int t in tris) {
                int at = -1;
                for (int k = 0; k < 3; ++k) {
                    Vector3d q = scale * (mesh.GetTriVertex(t, k) - origin);
                    at = flat.AppendVertex(new Vector3d(q.Dot(u), q.Dot(v), 0));
                }
                flat.AppendTriangle(at - 2, at - 1, at);
            }
            var tree = new DMeshAABBTree3(flat, true);
            var hits = new List<int>();
            foreach (int t in flat.TriangleIndices()) {
                foreach (Vector3d p in MeshRobustRepairLostArea.SamplePoints(flat.GetTriVertex(t, 0), flat.GetTriVertex(t, 1), flat.GetTriVertex(t, 2), LayerSubdivisions)) {
                    hits.Clear();
                    tree.FindAllHitTriangles(new Ray3d(new Vector3d(p.x, p.y, -1), Vector3d.AxisZ, true), hits);
                    foreach (int other in hits)
                        if (other != t)
                            return false;
                }
            }
            return true;
        }

        // directions of the half space z > 0, as dense as the cosine to z (Fibonacci spiral on the unit disc, lifted)
        static Vector3d[] view_directions()
        {
            var into = new Vector3d[ViewDirections];
            for (int i = 0; i < into.Length; ++i) {
                double r2 = (i + 0.5) / into.Length, angle = i * Math.PI * (3 - Math.Sqrt(5)), r = Math.Sqrt(r2);
                into[i] = new Vector3d(r * Math.Cos(angle), r * Math.Sin(angle), Math.Sqrt(1 - r2));
            }
            return into;
        }

        // the three corners of a triangle in sorted order
        struct Corners : IEquatable<Corners>
        {
            readonly Vector3d a, b, c;
            public Corners(Vector3d p, Vector3d q, Vector3d r)
            {
                if (p.CompareTo(q) > 0) { Vector3d t = p; p = q; q = t; }
                if (q.CompareTo(r) > 0) { Vector3d t = q; q = r; r = t; }
                if (p.CompareTo(q) > 0) { Vector3d t = p; p = q; q = t; }
                a = p; b = q; c = r;
            }
            public bool Equals(Corners o) { return a.Equals(o.a) && b.Equals(o.b) && c.Equals(o.c); }
            public override bool Equals(object o) { return o is Corners && Equals((Corners)o); }
            public override int GetHashCode() { return a.GetHashCode() ^ (b.GetHashCode() * 31) ^ (c.GetHashCode() * 961); }
        }

        /// <summary>
        /// The triangles of the parts of the input that the result does not reach, if every one of these parts is a sheet; null if one is not, or none is lost.
        /// count: how many parts
        /// </summary>
        internal static List<int> LostSheets(DMesh3 input, DMesh3 result, out int count, Func<bool> cancel = null)
        {
            count = 0;
            List<MeshRobustRepairLostParts.Part> parts = MeshRobustRepairLostParts.Parts(input, out string skipped, true);
            if (parts == null)
                return null;
            List<MeshRobustRepairLostParts.Part> lost = MeshRobustRepairLostParts.AllLost(parts, result);
            if (lost.Count == 0)
                return null;
            var tree = new DMeshAABBTree3(input, true);
            var triangles = new List<int>();
            foreach (MeshRobustRepairLostParts.Part part in lost) {
                if ((cancel != null && cancel()) || NotASheet(input, tree, part) != "")
                    return null;
                triangles.AddRange(part.Triangles);
            }
            count = lost.Count;
            triangles.Sort();
            return triangles;
        }
    }
}
