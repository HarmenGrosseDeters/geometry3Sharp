// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using g3;

namespace gs
{
    /// <summary>
    /// How far a tet mesh is from the surface it was made from (#2964). TetStatus.Success of MeshTetrahedralization says that
    /// the tets are valid, not that they follow the input: they fill the alpha wrap, which lies outside the input by about one offset
    /// and bridges what is narrower than alpha. On a thin slab (6000 x 6000 x 70) the defaults give about 41 % more volume.
    /// Measure says how much it is for one result. Where the drift is the offset shell, as on that slab, a larger RelativeOffset makes it
    /// smaller (2400 instead of 600: about 10 %); RelativeAlpha and MaxSurfaceDeviation act on bridged concavities, not on the offset.
    /// </summary>
    public sealed class TetMeshFidelity
    {
        /// <summary>
        /// (volume of the tets - volume enclosed by the input) / volume enclosed by the input. The latter is the signed volume (the sum
        /// over all triangles), which is the solid's volume only for shells that do not overlap or nest, apart from cavities oriented
        /// inward: overlapping, nested equally oriented or oppositely oriented separate shells give a wrong reference. NaN if the input is
        /// not closed (by shared vertices), not consistently oriented or has a signed volume of 0. A cavity filled by
        /// FillEnclosedCavities counts as drift. Like the distances, meant for coordinates whose squares and cubes are normal numbers.
        /// </summary>
        public double VolumeDrift { get; private set; }
        /// <summary> the largest distance of a boundary vertex of the tet mesh to the input surface </summary>
        public double MaxBoundaryVertexToInput { get; private set; }
        /// <summary>
        /// the largest distance of an input vertex to the boundary of the tet mesh. Vertices only: a concave region the wrap bridges
        /// without an input vertex in it does not show here (MeshDeviation measures the surfaces themselves)
        /// </summary>
        public double MaxInputVertexToBoundary { get; private set; }

        /// <summary> measures result against input (the mesh given to MeshTetrahedralization); neither is changed </summary>
        public static TetMeshFidelity Measure(TetMesh3 result, DMesh3 input)
        {
            if (result == null) throw new ArgumentNullException(nameof(result));
            if (input == null) throw new ArgumentNullException(nameof(input));
            var fidelity = new TetMeshFidelity {
                VolumeDrift = double.NaN, MaxBoundaryVertexToInput = double.NaN, MaxInputVertexToBoundary = double.NaN
            };
            DMesh3 boundary = result.ToSurfaceMesh();
            if (input.TriangleCount == 0 || boundary.TriangleCount == 0 || result.Tets.Count == 0)
                return fidelity;
            fidelity.MaxBoundaryVertexToInput = max_vertex_distance(boundary, input);
            fidelity.MaxInputVertexToBoundary = max_vertex_distance(input, boundary);
            if (input.IsClosed() && MeshRepairMetrics.InconsistentlyOrientedEdges(input) == 0) {
                // (relative to a vertex, so that coordinates far from the origin cancel)
                Vector3d o = result.Vertices[result.Tets[0].a];
                double tets = 0, enclosed = 0;
                foreach (Index4i t in result.Tets) {
                    Vector3d a = result.Vertices[t.a];
                    tets += (result.Vertices[t.b] - a).Dot((result.Vertices[t.c] - a).Cross(result.Vertices[t.d] - a));
                }
                Vector3d p = Vector3d.Zero, q = Vector3d.Zero, r = Vector3d.Zero;
                foreach (int tid in input.TriangleIndices()) {
                    input.GetTriVertices(tid, ref p, ref q, ref r);
                    enclosed += (p - o).Dot((q - o).Cross(r - o));
                }
                double volume = Math.Abs(enclosed);
                if (volume > 0)
                    fidelity.VolumeDrift = (Math.Abs(tets) - volume) / volume;
            }
            return fidelity;
        }

        // the largest distance of a vertex of a triangle of from to the surface of to
        static double max_vertex_distance(DMesh3 from, DMesh3 to)
        {
            var tree = new DMeshAABBTree3(to, autoBuild: true);
            double max = 0;
            foreach (int vid in from.VertexIndices()) {
                if (from.GetVtxTriangleCount(vid) == 0) continue;
                Vector3d v = from.GetVertex(vid);
                int tid = tree.FindNearestTriangleByClosestPoint(v, out double distance);
                if (tid == DMesh3.InvalidID)
                    return double.NaN;
                if (distance > max) max = distance;
            }
            return max;
        }
    }
}
