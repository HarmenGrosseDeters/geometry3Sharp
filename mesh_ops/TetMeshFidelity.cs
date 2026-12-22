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
        /// <summary>
        /// the volume error for a limit (MeshTetrahedralization.MaxVolumeError), 0.05 for 5 %: |VolumeDrift| where the signed volume is the input's volume (closed,
        /// consistently oriented, one component), else ExcessVolume. NaN until MeasureVolumeError ran (only with a limit: it can cost a winding number tree)
        /// </summary>
        public double VolumeError { get; private set; } = double.NaN;
        /// <summary>
        /// the volume of the tets outside the input over the volume inside, by the winding number of the input at VolumeSamples points spread evenly over the tets: defined
        /// for open, overlapping and nested inputs too, but it does not see volume that is missing. Standard error about 0.004 at 0.05. An input that encloses nothing
        /// (a single sheet) gives a very large value. NaN if not measured
        /// </summary>
        public double ExcessVolume { get; private set; } = double.NaN;
        internal const int VolumeSamples = 4000;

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

        /// <summary> sets VolumeError, and ExcessVolume where the signed volume does not say it (see there); result and input as given to Measure </summary>
        internal void MeasureVolumeError(TetMesh3 result, DMesh3 input)
        {
            var parts = new MeshConnectedComponents(input); parts.FindConnectedT();
            if (!double.IsNaN(VolumeDrift) && parts.Count == 1) { VolumeError = Math.Abs(VolumeDrift); return; }
            VolumeError = ExcessVolume = excess_volume(result, input);
        }

        static double volume6(TetMesh3 m, Index4i t)
        {
            Vector3d a = m.Vertices[t.a];
            return Math.Abs((m.Vertices[t.b] - a).Dot((m.Vertices[t.c] - a).Cross(m.Vertices[t.d] - a)));
        }

        // systematic samples in the volume of the tets (equal steps of the running volume), the place in the tet by a low-discrepancy sequence: no random numbers, no threads
        static double excess_volume(TetMesh3 m, DMesh3 input)
        {
            if (m.Tets.Count == 0 || input.TriangleCount == 0) return double.NaN;
            var tree = new DMeshAABBTree3(input, autoBuild: true);
            double total = 0, sum = 0; int next = 0, outside = 0;
            foreach (Index4i t in m.Tets) total += volume6(m, t);
            if (!(total > 0)) return double.NaN;
            foreach (Index4i t in m.Tets) {
                sum += volume6(m, t);
                for (; next < VolumeSamples && (next + 0.5) * total <= sum * VolumeSamples; ++next) {
                    // three numbers in [0, 1) (steps: powers of the inverse of the root of x^4 = x + 1), sorted: the gaps are uniform barycentric coordinates
                    double x = fraction(0.5 + 0.8191725133961645 * next), y = fraction(0.5 + 0.6710436067037893 * next), z = fraction(0.5 + 0.5497004779019703 * next);
                    double lo = Math.Min(x, Math.Min(y, z)), hi = Math.Max(x, Math.Max(y, z)), mid = Math.Max(Math.Min(x, y), Math.Min(Math.Max(x, y), z));
                    Vector3d p = m.Vertices[t.a] * lo + m.Vertices[t.b] * (mid - lo) + m.Vertices[t.c] * (hi - mid) + m.Vertices[t.d] * (1 - hi);
                    if (Math.Abs(tree.FastWindingNumber(p)) < 0.5) ++outside;
                }
            }
            return outside / Math.Max(1.0, next - outside);
        }
        static double fraction(double x) { return x - Math.Floor(x); }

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
