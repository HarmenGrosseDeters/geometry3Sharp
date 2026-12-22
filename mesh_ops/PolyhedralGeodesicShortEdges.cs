using System;
using System.Collections.Generic;
using g3;

namespace g3
{
    public sealed partial class PolyhedralGeodesicDistance
    {
        /// <summary>
        /// An opt-in preparation for meshes whose needle triangles make Compute slow or end WindowLimit (marching cubes output, #3306): a copy of
        /// mesh in which edges of at most maxLength are collapsed and triangles of height at most maxLength are flipped away, where that is possible.
        /// Run Compute on the copy and read the distance of a vertex v of mesh at vertexMap[v] (-1 for an unused id). NearestSource and TracePath
        /// of that run refer to the copy.
        ///
        /// Collapses are in edge id order. One is not done if it would break the topology, create a triangle without area, or put a merged vertex
        /// farther than maxLength from the vertex that stays. A flat triangle is flipped only if it has a neighbour across its longest edge, neither
        /// of the two came from a flip, and both new triangles are higher than maxLength. So short edges and flat triangles can remain.
        ///
        /// maxShift bounds how far the surface moved (Hausdorff distance, up to rounding): the largest distance a vertex was merged over, plus
        /// maxLength if a triangle was flipped; at most 2 maxLength. It is not a bound on the change of a geodesic distance, which can add up over
        /// many merged spots on a path. maxLength is absolute, eg 1e-6 of the largest extent. mesh is not changed.
        /// </summary>
        /// <exception cref="ArgumentNullException">mesh is null</exception>
        /// <exception cref="ArgumentOutOfRangeException">maxLength is negative or not finite</exception>
        public static DMesh3 MergeShortEdges(DMesh3 mesh, double maxLength, out int[] vertexMap, out double maxShift)
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            if (!(maxLength >= 0 && maxLength < double.PositiveInfinity)) throw new ArgumentOutOfRangeException(nameof(maxLength));
            var copy = new DMesh3(mesh);
            // every geometric test at unit scale (a power of two, so exact), as Compute does: squares and cubes of lengths stay in range
            // (ScaleB, not a libm power: the class is documented as not reaching the platform's libm, and it stays finite for subnormal edges)
            int exp = gs.IntrinsicTriangulation.EdgeExponent(mesh);
            double h = ExactPoint3.ScaleB(maxLength, -exp);
            var into = new int[mesh.MaxVertexID];
            for (int v = 0; v < into.Length; ++v) into[v] = v;
            var radius = new double[mesh.MaxVertexID];      // no vertex merged into v is farther from v than this
            for (bool again = true; again;) {
                again = false;
                for (int e = 0; e < copy.MaxEdgeID; ++e) {
                    if (!copy.IsEdge(e)) continue;
                    Index2i ev = copy.GetEdgeV(e);
                    double length = (At(copy, ev.a, exp) - At(copy, ev.b, exp)).Length;
                    if (!(length <= h)) continue;
                    if (TryCollapse(copy, ev.a, ev.b, length, h, exp, radius)) { into[ev.b] = ev.a; again = true; }
                    else if (TryCollapse(copy, ev.b, ev.a, length, h, exp, radius)) { into[ev.a] = ev.b; again = true; }
                }
            }
            // flat triangles (three longer edges): flipping the longest edge changes the surface by at most the height. A triangle made by a flip
            // is not touched again, so the changes do not add up, and every new one is higher than h
            var made = new HashSet<int>();
            foreach (int t in new List<int>(copy.TriangleIndices())) {
                if (made.Contains(t)) continue;
                Index3i tri = copy.GetTriangle(t);
                Vector3d a = At(copy, tri.a, exp), b = At(copy, tri.b, exp), c = At(copy, tri.c, exp);
                if (!IsFlat(a, b, c, h)) continue;
                double ab = (b - a).Length, bc = (c - b).Length, ca = (a - c).Length, longest = Math.Max(ab, Math.Max(bc, ca));
                Index3i te = copy.GetTriEdges(t);
                int e = ab == longest ? te.a : bc == longest ? te.b : te.c;
                Index2i ends = copy.GetEdgeV(e), sides = copy.GetEdgeT(e), apexes = copy.GetEdgeOpposingV(e);
                if (sides.b == DMesh3.InvalidID || made.Contains(sides.a) || made.Contains(sides.b)) continue;
                Vector3d p = At(copy, ends.a, exp), q = At(copy, ends.b, exp), r = At(copy, apexes.a, exp), s = At(copy, apexes.b, exp);
                if (IsFlat(r, s, p, h) || IsFlat(r, s, q, h)) continue;
                if (copy.FlipEdge(e, out _) != MeshResult.Ok) continue;
                made.Add(sides.a); made.Add(sides.b);
            }
            maxShift = 0;
            vertexMap = new int[mesh.MaxVertexID];
            for (int v = 0; v < vertexMap.Length; ++v) {
                if (!mesh.IsVertex(v)) { vertexMap[v] = -1; continue; }
                int r = v;
                while (into[r] != r) r = into[r] = into[into[r]];
                vertexMap[v] = r;
                maxShift = Math.Max(maxShift, (At(mesh, v, exp) - At(copy, r, exp)).Length);
            }
            maxShift = ExactPoint3.ScaleB(maxShift, exp);
            if (made.Count > 0) maxShift += maxLength;
            return copy;
        }

        static bool TryCollapse(DMesh3 mesh, int keep, int drop, double length, double h, int exp, double[] radius)
        {
            double reach = Math.Max(radius[keep], radius[drop] + length);
            if (reach > h) return false;
            Vector3d to = At(mesh, keep, exp);
            foreach (int t in mesh.VtxTrianglesItr(drop)) {
                Index3i tri = mesh.GetTriangle(t);
                if (tri.a == keep || tri.b == keep || tri.c == keep) continue;     // (removed by the collapse)
                Vector3d a = tri.a == drop ? to : At(mesh, tri.a, exp), b = tri.b == drop ? to : At(mesh, tri.b, exp),
                    c = tri.c == drop ? to : At(mesh, tri.c, exp);
                // (without area, or within rounding of it: Compute refuses such a mesh)
                double longest = Math.Max((b - a).Length, Math.Max((c - b).Length, (a - c).Length));
                if (!((b - a).Cross(c - a).Length > 1e-14 * longest * longest)) return false;
            }
            if (mesh.CollapseEdge(keep, drop, out _) != MeshResult.Ok) return false;
            radius[keep] = reach;
            return true;
        }

        static Vector3d At(DMesh3 mesh, int v, int exp)
        {
            Vector3d p = mesh.GetVertex(v);
            return new Vector3d(ExactPoint3.ScaleB(p.x, -exp), ExactPoint3.ScaleB(p.y, -exp), ExactPoint3.ScaleB(p.z, -exp));
        }

        // the height of abc over its longest edge is at most h
        static bool IsFlat(Vector3d a, Vector3d b, Vector3d c, double h)
        {
            double longest = Math.Max((b - a).Length, Math.Max((c - b).Length, (a - c).Length));
            return (b - a).Cross(c - a).Length <= h * longest;
        }
    }
}
