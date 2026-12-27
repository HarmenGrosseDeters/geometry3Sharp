using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// Specks of the grid step of MeshRobustRepair (#4098): beside the rim of a hole the winding number of an open surface crosses 1/2 in spots of about a cell, and the contour closes
    /// around each of them. These bodies stand for nothing in the input.
    ///
    /// A body of the result is a speck if
    /// - it is at most MaxCells cells across, and not the largest one;
    /// - the input's surface that it lies on (the triangles nearest to its vertices and to the centres of its triangles, within a cell) is one side of a sheet: all of it faces the same way, to
    ///   less than a right angle from its mean direction. A piece of something solid, eg of a thin wire or plate that the grid broke up, has surface that faces the other way as well;
    /// - none of that surface belongs to a separate part of the input that is not larger than the body by more than two cells.
    ///
    /// The other triangles are not touched. Serial; sums, products and nearest-triangle queries only, so the decision is the same for an input scaled by 2^k.
    /// </summary>
    internal static class MeshRobustRepairSpecks
    {
        /// <summary> the diagonal in cells up to which a body can be a speck (seen: up to 11) </summary>
        internal const double MaxCells = 16;

        /// <summary> removes the specks of result, which the grid made from input with the given cell size, and returns how many. Cancelled: those found until then </summary>
        internal static int Drop(DMesh3 result, DMesh3 input, double cell, Func<bool> cancelF)
        {
            if (!(cell > 0) || double.IsInfinity(cell) || result.TriangleCount == 0 || input.TriangleCount == 0)
                return 0;
            var bodies = new MeshConnectedComponents(result);
            bodies.FindConnectedT();
            if (bodies.Count < 2)
                return 0;
            var size = new double[bodies.Count];
            var order = new List<int>();
            int largest = 0;
            for (int b = 0; b < bodies.Count; ++b) {
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                foreach (int t in bodies[b].Indices)
                    box.Contain(result.GetTriBounds(t));
                size[b] = MeshRobustRepairLostParts.diagonal(box);
                if (size[b] > size[largest])
                    largest = b;
            }
            for (int b = 0; b < bodies.Count; ++b)
                if (b != largest && size[b] <= MaxCells * cell)
                    order.Add(b);
            if (order.Count == 0)
                return 0;

            double[] partSize = PartSizes(input);
            var tree = new DMeshAABBTree3(input, true);
            int count = 0;
            foreach (int b in order) {
                if (cancelF())
                    break;
                if (is_speck(bodies[b].Indices, size[b]) == false)
                    continue;
                ++count;
                foreach (int t in bodies[b].Indices)
                    result.RemoveTriangle(t);
            }
            return count;

            bool is_speck(int[] triangles, double diagonal)
            {
                var on = new HashSet<int>();        // the triangles of the input that the body lies on
                foreach (int t in triangles) {
                    Index3i tv = result.GetTriangle(t);
                    add(on, result.GetTriCentroid(t));
                    for (int j = 0; j < 3; ++j)
                        add(on, result.GetVertex(tv[j]));
                }
                Vector3d mean = Vector3d.Zero;
                foreach (int t in on) {
                    if (partSize[t] <= diagonal + 2 * cell)
                        return false;
                    mean += input.GetTriNormal(t);
                }
                foreach (int t in on) {
                    Vector3d n = input.GetTriNormal(t);
                    if (n != Vector3d.Zero && !(n.Dot(mean) > 0))
                        return false;
                }
                return true;
            }

            void add(HashSet<int> on, Vector3d p)
            {
                int t = tree.FindNearestTriangle(p);
                if (Math.Sqrt(MeshQueries.TriangleDistance(input, t, p).GetSquared()) <= cell)
                    on.Add(t);
            }
        }

        // per triangle the diagonal of the box of its part: the triangles that are connected over corners of equal position (the file may store them with corners of their own)
        static double[] PartSizes(DMesh3 mesh)
        {
            var parent = new int[mesh.MaxVertexID];
            var at = new Dictionary<Vector3d, int>();
            int find(int i) { while (parent[i] != i) i = parent[i] = parent[parent[i]]; return i; }
            foreach (int v in mesh.VertexIndices()) {
                Vector3d p = MeshRobustRepairRepeats.Position(mesh, v);
                if (at.TryGetValue(p, out int first) == false)
                    at[p] = first = v;
                parent[v] = first;
            }
            foreach (int t in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(t);
                parent[find(tv.b)] = find(tv.a);
                parent[find(tv.c)] = find(tv.a);
            }
            var box = new Dictionary<int, AxisAlignedBox3d>();
            foreach (int t in mesh.TriangleIndices()) {
                int part = find(mesh.GetTriangle(t).a);
                if (box.TryGetValue(part, out AxisAlignedBox3d b) == false)
                    b = AxisAlignedBox3d.Empty;
                b.Contain(mesh.GetTriBounds(t));
                box[part] = b;
            }
            var sizes = new double[mesh.MaxTriangleID];
            foreach (int t in mesh.TriangleIndices())
                sizes[t] = MeshRobustRepairLostParts.diagonal(box[find(mesh.GetTriangle(t).a)]);
            return sizes;
        }
    }
}
