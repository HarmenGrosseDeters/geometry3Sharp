// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// Winding numbers of a mesh of many small closed polyhedra that overlap (those of a mitered offset). A closed polyhedron adds nothing outside its box, so only those around the point
    /// are asked, a convex one by its planes. (The error bound of the fast sum over all of them adds up to more than 1 where hundreds overlap, and the full sum takes about 0.1 ms.)
    /// Thread safe.
    /// </summary>
    internal sealed class PolyhedraWinding
    {
        sealed class Part
        {
            public Vector3d[] Corners;      // (three per triangle)
            public Vector3d[] Normals;      // (null: not convex)
            public double Tolerance;
        }
        readonly List<Part> parts = new List<Part>();
        readonly TriangleBoxTree boxes;
        readonly bool allConvex = true;
        // the parts that are not closed by themselves, as one mesh
        readonly DMeshAABBTree3 open;

        internal PolyhedraWinding(DMesh3 polyhedra)
        {
            var components = new MeshConnectedComponents(polyhedra);
            components.FindConnectedT();
            var partBoxes = new List<AxisAlignedBox3d>();
            var rest = new List<int>();
            foreach (MeshConnectedComponents.Component component in components) {
                if (Array.Exists(component.Indices, polyhedra.IsBoundaryTriangle)) {
                    rest.AddRange(component.Indices);
                    continue;
                }
                var part = new Part() { Corners = new Vector3d[3 * component.Indices.Length] };
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                for (int i = 0; i < component.Indices.Length; ++i) {
                    polyhedra.GetTriVertices(component.Indices[i], ref part.Corners[3 * i], ref part.Corners[3 * i + 1], ref part.Corners[3 * i + 2]);
                    for (int k = 0; k < 3; ++k)
                        box.Contain(part.Corners[3 * i + k]);
                }
                part.Tolerance = 1e-9 * (box.MaxDim + Math.Max(box.Min.MaxAbs, box.Max.MaxAbs));
                part.Normals = convex_normals(part);
                allConvex = allConvex && part.Normals != null;
                parts.Add(part);
                partBoxes.Add(box);
            }
            boxes = new TriangleBoxTree(partBoxes);
            if (rest.Count > 0)
                open = DistanceCore.WindingTree(new DSubmesh3(polyhedra, rest).SubMesh);
        }

        // the unit normals (zero for a triangle without area) if no corner is in front of a plane by more than the tolerance
        static Vector3d[] convex_normals(Part part)
        {
            Vector3d[] corners = part.Corners;
            var normals = new Vector3d[corners.Length / 3];
            bool any = false;
            for (int i = 0; i < normals.Length; ++i) {
                Vector3d a = corners[3 * i], n = (corners[3 * i + 1] - a).Cross(corners[3 * i + 2] - a);
                if (n.Normalize(0) == 0)
                    continue;
                foreach (Vector3d p in corners)
                    if (!((p - a).Dot(n) <= part.Tolerance))
                        return null;
                normals[i] = n;
                any = true;
            }
            return any ? normals : null;
        }

        /// <summary> whether the winding number of all of them is above 0 </summary>
        internal bool Contains(Vector3d p)
        {
            // (the open ones first: where all others are convex, from there on it only grows. In fractions: on a face of a part that is not convex its angles may give a half)
            double sum = open == null ? 0 : DistanceCore.Winding(open, p);
            boxes.Query(new AxisAlignedBox3d(p), (i) => {
                if (allConvex == false || sum < 0.75)
                    sum += winding(parts[i], p);
            });
            return sum > 0.5;
        }

        static double winding(Part part, Vector3d p)
        {
            if (part.Normals != null) {
                // A point on a face, within the rounding, counts as in the part. In the common face of two of them it must not be in none, and the solid angles there can turn by a full sphere
                for (int i = 0; i < part.Normals.Length; ++i) {
                    if (part.Normals[i] == Vector3d.Zero)
                        continue;
                    double side = (p - part.Corners[3 * i]).Dot(part.Normals[i]);
                    if (side > 2 * part.Tolerance)
                        return 0;
                }
                return 1;
            }
            double sum = 0;
            for (int i = 0; i < part.Corners.Length; i += 3)
                sum += MathUtil.TriSolidAngle(part.Corners[i], part.Corners[i + 1], part.Corners[i + 2], ref p);
            return sum / MathUtil.FourPI;
        }
    }
}
