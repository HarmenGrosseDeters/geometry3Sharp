// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using g3;

namespace gs
{
    /// <summary>
    /// How much of the input a remesh result has lost. A remesher without kept features and borders eats thin walls away from their
    /// edges; the result is often still closed, manifold and free of crossings, so no check of the result alone can see it.
    ///   - SurfaceLost: every point of the input surface, not only samples, has to be shown to lie within one target edge length of the result
    ///     (TriangleDeviationBounds.IsWithin, up to the rounding of its distance queries); else the result is marked;
    ///   - InputDistanceFound: the largest distance from the input to the result that was found, a lower bound: at the vertices
    ///     of the input, or to within 0.05 target edge lengths of the largest one if the result is marked for its distance;
    ///   - VolumeRatio: volume of the result / volume of the input, for closed meshes. A wall can lose much of its volume while each point of
    ///     its surface stays near the result.
    /// Changes neither mesh. Scale invariant (2^k scales: the same ratio and flag, 2^k times the distance, bit for bit).
    /// </summary>
    public struct RemeshLoss
    {
        /// <summary> SurfaceLost if the volume of a closed mesh or part, or the area of an open part, changes by more than this fraction of the input's </summary>
        public const double MaxVolumeChange = 0.25;

        /// <summary> a point of the input is at least this far from the result (infinite: empty result; NaN: could not be computed) </summary>
        public double InputDistanceFound;
        /// <summary> volume of the result / volume of the input; NaN if one of them is not closed or the input has no volume </summary>
        public double VolumeRatio;
        /// <summary>
        /// (GuardedRemesh only; Compute cannot tell which part of the result comes from which part of the input) connected parts of the input whose
        /// volume (closed parts) or area (open parts) changed by more than MaxVolumeChange: a small part beside large ones hardly changes VolumeRatio. SurfaceLost is set if there is one
        /// </summary>
        public int PartsLost;
        /// <summary>
        /// (GuardedRemesh only) connected parts that could not be compared: without a volume (closed) or an area (open), all vertices shared with other parts, or a change
        /// of a part that crosses itself in the input, whose volume means little (unless less than 5 % of it is left: that is lost). No reason for SurfaceLost
        /// </summary>
        public int PartsNotMeasured;
        /// <summary> (GuardedRemesh only) volume of the result / volume of the input for the part where it changed most; NaN if no part was compared </summary>
        public double WorstPartVolumeRatio;
        /// <summary> (GuardedRemesh only) area of the result / area of the input for the open part where it changed most; NaN if there is no open part </summary>
        public double WorstPartAreaRatio;
        /// <summary>
        /// the result is not shown to keep the input: a point of the input can be farther than one target edge length from it (or that could not be
        /// computed), or the volume of a closed input or of one of its closed parts, or the area of an open part, changed by more than MaxVolumeChange. False says that no point of the input is farther than
        /// one edge length from the result; it does not say that a part much smaller than the edge length is still there, eg a thin fin of a
        /// part. From Compute, a small part beside large ones is judged by the distance only (PartsLost)
        /// </summary>
        public bool SurfaceLost;

        /// <summary> compares result with input; targetEdgeLength: the one of the remesh (finite, above 0) </summary>
        public static RemeshLoss Compute(DMesh3 input, DMesh3 result, double targetEdgeLength)
        {
            if (input == null) throw new ArgumentNullException(nameof(input));
            if (result == null) throw new ArgumentNullException(nameof(result));
            if (!(targetEdgeLength > 0) || double.IsInfinity(targetEdgeLength))
                throw new ArgumentOutOfRangeException(nameof(targetEdgeLength), "must be finite and > 0");
            var loss = new RemeshLoss { InputDistanceFound = 0, VolumeRatio = double.NaN, WorstPartVolumeRatio = double.NaN, WorstPartAreaRatio = double.NaN };
            if (input.TriangleCount == 0)
                return loss;
            if (result.TriangleCount == 0) {
                loss.InputDistanceFound = double.PositiveInfinity;
                loss.SurfaceLost = true;
            } else if (finite(input) == false || finite(result) == false) {
                loss.InputDistanceFound = double.NaN;
                loss.SurfaceLost = true;
            } else {
                var tree = new DMeshAABBTree3(result, true);
                if (within(input, tree, targetEdgeLength, out double largest)) {
                    loss.InputDistanceFound = largest;
                } else {
                    // rare, so the exact answer may cost more: how far it is, and whether only the depth of the subdivision ran out
                    var distance = new MeshHausdorffDistance(input, result) { Symmetric = false, Tolerance = 0.05 * targetEdgeLength, SpatialB = tree, PatchBound = false };
                    bool ok = distance.Compute();
                    loss.InputDistanceFound = ok ? distance.LowerBound : double.NaN;
                    loss.SurfaceLost = !ok || !(distance.UpperBound <= targetEdgeLength);
                }
            }
            if (input.IsClosed() && result.IsClosed()) {
                double size = input.CachedBounds.MaxDim, before = volume(input, input.CachedBounds.Center);
                if (Math.Abs(before) > 1e-12 * size * size * size)
                    loss.VolumeRatio = volume(result, input.CachedBounds.Center) / before;
            }
            if (Math.Abs(loss.VolumeRatio - 1) > MaxVolumeChange)
                loss.SurfaceLost = true;
            return loss;
        }

        static bool finite(DMesh3 mesh)
        {
            foreach (Index3i t in mesh.Triangles())
                if (!mesh.GetVertex(t.a).IsFinite || !mesh.GetVertex(t.b).IsFinite || !mesh.GetVertex(t.c).IsFinite)
                    return false;
            return true;
        }

        // is every point of input within limit of the tree's mesh? largest: the largest distance of the vertices of input seen (all of them if true)
        static bool within(DMesh3 input, DMeshAABBTree3 tree, double limit, out double largest)
        {
            largest = 0;
            var distance = new double[input.MaxVertexID];
            foreach (int v in input.VertexIndices()) {
                if (input.GetVtxEdgeCount(v) == 0)
                    continue;
                Vector3d p = input.GetVertex(v);
                distance[v] = Math.Sqrt(MeshQueries.TriDistanceSqr(tree.Mesh, tree.FindNearestTriangle(p), p));
                largest = Math.Max(largest, distance[v]);
            }
            if (!(largest <= limit))
                return false;
            var bounds = new TriangleDeviationBounds(tree.Mesh);
            foreach (Index3i t in input.Triangles()) {
                Vector3d a = input.GetVertex(t.a), b = input.GetVertex(t.b), c = input.GetVertex(t.c);
                // every point of the triangle is within the covering radius of a corner: this settles triangles smaller than the limit
                double radius = TriangleDeviationBounds.covering_radius(a.Distance(b), b.Distance(c), c.Distance(a));
                if (Math.Max(distance[t.a], Math.Max(distance[t.b], distance[t.c])) + radius <= limit)
                    continue;
                // 12 levels: edges up to about 4000 times the limit
                if (bounds.IsWithin(tree, a, b, c, limit, 12) == false)
                    return false;
            }
            return true;
        }

        // measured from a point of the mesh, so that a mesh far from the origin keeps its digits
        static double volume(DMesh3 mesh, Vector3d origin)
        {
            double sum = 0;
            foreach (Index3i t in mesh.Triangles()) {
                Vector3d a = mesh.GetVertex(t.a) - origin, b = mesh.GetVertex(t.b) - origin, c = mesh.GetVertex(t.c) - origin;
                sum += a.Dot(b.Cross(c));
            }
            return sum / 6;
        }
    }
}
