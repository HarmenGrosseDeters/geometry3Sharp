using System;
using System.Collections.Generic;
using g3;

namespace g3
{
    public sealed partial class PolyhedralGeodesicDistance
    {
        /// <summary>
        /// An opt-in preparation for meshes whose needle triangles make Compute slow or end WindowLimit (marching cubes output, #3306): a copy of
        /// mesh with every edge of at most maxLength collapsed and every remaining triangle of height at most maxLength flipped away. Run Compute on
        /// the copy, and read the distance of a vertex v of mesh at vertexMap[v] (the copy keeps the vertex ids of the survivors).
        /// The surface moves by at most about maxShift (the largest distance a vertex was merged over, or maxLength after a flip), so distances on
        /// the copy differ from those on mesh by about that for each merged spot a path passes: an estimate, not a proven bound. A collapse or flip
        /// that would make the mesh non-manifold, or a boundary edge's flip, is not done. maxLength is absolute, eg 1e-6 of the largest extent.
        /// Returns a new mesh; mesh is not changed.
        /// </summary>
        /// <exception cref="ArgumentNullException">mesh is null</exception>
        /// <exception cref="ArgumentOutOfRangeException">maxLength is negative or not finite</exception>
        public static DMesh3 MergeShortEdges(DMesh3 mesh, double maxLength, out int[] vertexMap, out double maxShift)
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            if (!(maxLength >= 0 && maxLength < double.PositiveInfinity)) throw new ArgumentOutOfRangeException(nameof(maxLength));
            var copy = new DMesh3(mesh);
            var into = new int[mesh.MaxVertexID];
            for (int v = 0; v < into.Length; ++v) into[v] = v;
            // collapses in edge id order, repeated while one is done (a collapse can shorten a neighbouring edge)
            for (bool again = true; again;) {
                again = false;
                for (int e = 0; e < copy.MaxEdgeID; ++e) {
                    if (!copy.IsEdge(e)) continue;
                    Index2i ev = copy.GetEdgeV(e);
                    if (!((copy.GetVertex(ev.a) - copy.GetVertex(ev.b)).Length <= maxLength)) continue;
                    // (CollapseEdge refuses what would break the topology; its conditions do not depend on which end is kept)
                    if (copy.CollapseEdge(ev.a, ev.b, out _) != MeshResult.Ok) continue;
                    into[ev.b] = ev.a;
                    again = true;
                }
            }
            // flat triangles (three longer edges): the longest edge is flipped, which changes the surface by at most the height
            bool flipped = false;
            var flat = new List<int>();
            for (int pass = 0; pass < 3; ++pass) {
                flat.Clear();
                foreach (int t in copy.TriangleIndices()) if (LongestEdgeOfFlat(copy, t, maxLength) >= 0) flat.Add(t);
                bool any = false;
                foreach (int t in flat) {
                    int e = LongestEdgeOfFlat(copy, t, maxLength);      // (a flip before may have changed t)
                    if (e >= 0 && copy.FlipEdge(e, out _) == MeshResult.Ok) any = flipped = true;
                }
                if (!any) break;
            }
            maxShift = flipped ? maxLength : 0;
            vertexMap = new int[mesh.MaxVertexID];
            for (int v = 0; v < vertexMap.Length; ++v) {
                if (!mesh.IsVertex(v)) { vertexMap[v] = -1; continue; }
                int r = v;
                while (into[r] != r) r = into[r] = into[into[r]];
                vertexMap[v] = r;
                maxShift = Math.Max(maxShift, (mesh.GetVertex(v) - copy.GetVertex(r)).Length);
            }
            return copy;
        }

        // the longest edge of t if t's height over it is at most h, else -1
        static int LongestEdgeOfFlat(DMesh3 mesh, int t, double h)
        {
            Index3i tri = mesh.GetTriangle(t);
            Vector3d a = mesh.GetVertex(tri.a), b = mesh.GetVertex(tri.b), c = mesh.GetVertex(tri.c);
            double ab = (b - a).Length, bc = (c - b).Length, ca = (a - c).Length, longest = Math.Max(ab, Math.Max(bc, ca));
            if (!((b - a).Cross(c - a).Length <= h * longest)) return -1;
            Index3i e = mesh.GetTriEdges(t);
            return ab == longest ? e.a : bc == longest ? e.b : e.c;
        }
    }
}
