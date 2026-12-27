using System;
using System.Collections.Generic;
using System.Linq;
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
    /// - none of that surface belongs to a separate part of the input that is not larger than the body by more than two cells;
    /// - the winding number in it, of the input, of a file that it was made from or of a part that the body lies on, is not clear: below 1 - Clear, in a file also its absolute value
    ///   (a part of it can be inside out, and the grid got it turned); for a small hollow space that of the input and of the files, more than Clear from 0. Specks stand where it
    ///   crosses 1/2; where the input clearly has solid the body is a piece of that solid, eg a corner of a closed part that the grid broke off, whose sides all face within a right angle of their mean
    ///   direction;
    /// - the bodies that are no candidates (the largest one and those above MaxCells) show each of these parts: at least half of its area has one of them within two cells. What lies on another
    ///   part is what the grid kept of it, eg the flat body that it closes over a shallow open piece of the file.
    ///
    /// The other triangles are not touched. Serial; sums, products, winding numbers and nearest-triangle queries only, so the decision is the same for an input scaled by 2^k.
    /// </summary>
    internal static class MeshRobustRepairSpecks
    {
        /// <summary> the diagonal in cells up to which a body can be a speck (seen: up to 11) </summary>
        internal const double MaxCells = 16;
        /// <summary> a point is clearly solid in the input from a winding number of 1 - Clear on, and clearly empty up to Clear from 0 </summary>
        internal const double Clear = 0.25;
        // a body is asked at up to 2 * MaxPoints points, a triangle of the input at up to MaxSplit * MaxSplit points
        const int MaxSplit = 8, MaxPoints = 32;

        /// <summary> removes the specks of result, which the grid made from input with the given cell size, and returns how many. files: the readings of the file that input was made from. A repair can have lost
        /// a side of a part, or a reading turned one, and the grid closes only pieces of it then. Cancelled: those found until then </summary>
        internal static int Drop(DMesh3 result, DMesh3 input, DMesh3[] files, double cell, Func<bool> cancelF)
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

            int[] part = Parts(input, out List<List<int>> parts, out double[] partSize);
            var tree = new DMeshAABBTree3(input, true);
            var trees = new List<DMeshAABBTree3> { tree };      // (of the input and of the files, made when they are asked)
            DMeshAABBTree3 kept = null;             // (of the bodies that are no candidates)
            var shown = new Dictionary<int, bool>();
            var alone = new Dictionary<int, DMeshAABBTree3>();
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
                    if (partSize[part[t]] <= diagonal + 2 * cell)
                        return false;
                    mean += input.GetTriNormal(t);
                }
                foreach (int t in on) {
                    Vector3d n = input.GetTriNormal(t);
                    if (n != Vector3d.Zero && !(n.Dot(mean) > 0))
                        return false;
                }
                if (is_in_the_input(triangles, on))
                    return false;
                foreach (int t in on) {
                    if (shown.TryGetValue(part[t], out bool isShown) == false)
                        shown[part[t]] = isShown = is_shown(parts[part[t]]);
                    if (isShown == false)
                        return false;
                }
                return true;
            }

            // does the input, or for a solid body one of the parts that it lies on (another, open one can cover it up), clearly have it: solid where it is solid and empty where it is a hollow space, at
            // more than half of the points in it that are asked, its centre and those halfway from there to its triangles?
            bool is_in_the_input(int[] triangles, HashSet<int> on)
            {
                Vector3d centre = Vector3d.Zero;
                foreach (int t in triangles)
                    centre += result.GetTriCentroid(t);
                centre /= triangles.Length;
                var own = new DMeshAABBTree3(new DSubmesh3(result, triangles).SubMesh, true);
                int step = Math.Max(1, triangles.Length / MaxPoints);
                var points = new List<Vector3d>();
                double inside = 0;
                ask(centre);
                for (int i = 0; i < triangles.Length; i += step)
                    ask(0.5 * (centre + result.GetTriCentroid(triangles[i])));
                for (int k = 0; k <= files.Length; ++k) {
                    if (k == trees.Count)
                        trees.Add(new DMeshAABBTree3(files[k - 1], true));
                    DMeshAABBTree3 its = trees[k];
                    if (its.Mesh.TriangleCount > 0 && (inside > 0 ? most(p => (k == 0 ? its.FastWindingNumber(p) : Math.Abs(its.FastWindingNumber(p))) >= 1 - Clear) : most(p => Math.Abs(its.FastWindingNumber(p)) <= Clear)))
                        return true;
                }
                if (inside <= 0)
                    return false;
                if (parts.Count == 1)
                    return false;
                foreach (int k in new SortedSet<int>(on.Select(t => part[t]))) {
                    if (alone.TryGetValue(k, out DMeshAABBTree3 its) == false)
                        alone[k] = its = new DMeshAABBTree3(new DSubmesh3(input, parts[k]).SubMesh, true);
                    if (most(p => its.FastWindingNumber(p) >= 1 - Clear))
                        return true;
                }
                return false;

                void ask(Vector3d p)
                {
                    double w = own.FastWindingNumber(p);
                    if (Math.Abs(w) < 0.5)
                        return;
                    points.Add(p);
                    inside += w;
                }
                bool most(Func<Vector3d, bool> yes)
                {
                    return 2 * points.Count(yes) > points.Count;
                }
            }

            // do the bodies that are no candidates have at least half of the area of these triangles of the input within two cells?
            bool is_shown(List<int> triangles)
            {
                if (kept == null) {
                    var candidates = new HashSet<int>(order);
                    var others = new List<int>();
                    for (int b = 0; b < bodies.Count; ++b)
                        if (candidates.Contains(b) == false)
                            others.AddRange(bodies[b].Indices);
                    kept = new DMeshAABBTree3(new DSubmesh3(result, others).SubMesh, true);
                }
                double all = 0, near = 0;
                Vector3d a = Vector3d.Zero, b0 = Vector3d.Zero, c = Vector3d.Zero;
                for (int i = 0; i < triangles.Count; ++i) {
                    if (i % 1024 == 1023 && cancelF())
                        return false;
                    input.GetTriVertices(triangles[i], ref a, ref b0, ref c);
                    // (the centres of n * n equal triangles, so that a long triangle, which can be on both sides of the limit, counts by its share)
                    double longest = Math.Sqrt(Math.Max((b0 - a).LengthSquared, Math.Max((c - b0).LengthSquared, (a - c).LengthSquared)));
                    int n = (int)Math.Min(MaxSplit, Math.Ceiling(longest / (4 * cell)));
                    double share = MathUtil.Area(a, b0, c) / (n * n);
                    for (int j = 0; j < n; ++j)
                        for (int k = 0; k < 2 * (n - j) - 1; ++k) {
                            double u = (j + (k % 2 == 0 ? 1 : 2) / 3.0) / n, v = (k / 2 + (k % 2 == 0 ? 1 : 2) / 3.0) / n;
                            all += share;
                            if (kept.FindNearestTriangle(a + u * (b0 - a) + v * (c - a), 2 * cell) != DMesh3.InvalidID)
                                near += share;
                        }
                }
                return 2 * near >= all;
            }

            void add(HashSet<int> on, Vector3d p)
            {
                int t = tree.FindNearestTriangle(p);
                if (Math.Sqrt(MeshQueries.TriangleDistance(input, t, p).GetSquared()) <= cell)
                    on.Add(t);
            }
        }

        // the parts of the mesh, triangles that are connected over corners of equal position (the file may store them with corners of their own): per triangle the number of its part, per part its
        // triangles and the diagonal of its box
        static int[] Parts(DMesh3 mesh, out List<List<int>> parts, out double[] sizes)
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
            var number = new Dictionary<int, int>();
            var part = new int[mesh.MaxTriangleID];
            var boxes = new List<AxisAlignedBox3d>();
            parts = new List<List<int>>();
            foreach (int t in mesh.TriangleIndices()) {
                int root = find(mesh.GetTriangle(t).a);
                if (number.TryGetValue(root, out int k) == false) {
                    number[root] = k = parts.Count;
                    parts.Add(new List<int>());
                    boxes.Add(AxisAlignedBox3d.Empty);
                }
                part[t] = k;
                parts[k].Add(t);
                AxisAlignedBox3d box = boxes[k];
                box.Contain(mesh.GetTriBounds(t));
                boxes[k] = box;
            }
            sizes = new double[parts.Count];
            for (int k = 0; k < sizes.Length; ++k)
                sizes[k] = MeshRobustRepairLostParts.diagonal(boxes[k]);
            return part;
        }
    }
}
