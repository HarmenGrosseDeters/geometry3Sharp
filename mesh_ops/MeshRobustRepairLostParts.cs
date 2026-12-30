using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// The final lost-part check of <see cref="MeshRobustRepair"/> (F1 of docs/design/ROBUST_REPAIR_SCALE_FREE_STUDY.md, owner 2026-11-17):
    /// the input is split into separable parts, components linked when their bounding boxes, each padded by 1e-3 of its own diagonal, meet
    /// (closed and open components alike). A part is lost when no triangle of the result lies within a quarter of the part's own diagonal of
    /// any of its sampled vertices. Every part is judged against its own size, not against the scene or the largest component, so a small part far
    /// from a large one (which the scene-relative cleanups, the rounding's tiny test and the lost-part check relative to the largest component
    /// let go) is seen. Inputs with one part are not checked (the check is about parts lying apart), nor parts of fewer than MinTriangles
    /// triangles (stray triangles the repair removes on purpose) or without extent, nor inputs with more than MaxComponents components
    /// (triangle soups). No parallel loop; the samples and the order are deterministic (vertex ids, components in the order of their first
    /// triangle). Run in the working frame of Apply() where it has one (not with RepairF, NoWorkingFrame, ToleranceModes.Absolute or an input
    /// that cannot be scaled exactly): there the decision is the same for 2^k scaled inputs by construction.
    /// </summary>
    internal static class MeshRobustRepairLostParts
    {
        internal const int MaxComponents = 4096;
        internal const int MinTriangles = 4;
        internal const int SamplesPerPart = 64;
        /// <summary> padding of each component's box, a fraction of its own diagonal </summary>
        internal const double BoxPadding = 1e-3;
        /// <summary> a part is present if the result has a triangle closer than this fraction of the part's diagonal to one of its samples </summary>
        internal const double PresentDistance = 0.25;

        internal sealed class Part
        {
            public double Diagonal;
            public Vector3d[] Samples;
            public AxisAlignedBox3d Bounds;
            /// <summary> the part's triangles (ids of the input) </summary>
            public List<int> Triangles;
        }

        // the boxes of the components, those with a vertex at the same place taken as one; componentOf (by vertex) is changed to them
        static List<AxisAlignedBox3d> join_at_corners(DMesh3 input, List<AxisAlignedBox3d> boxes, int[] componentOf)
        {
            var parent = new int[boxes.Count];
            for (int i = 0; i < parent.Length; ++i) parent[i] = i;
            Func<int, int> find = (i) => { while (parent[i] != i) { parent[i] = parent[parent[i]]; i = parent[i]; } return i; };
            var at = new Dictionary<Vector3d, int>();
            foreach (int t in input.TriangleIndices()) {
                Index3i tri = input.GetTriangle(t);
                for (int j = 0; j < 3; ++j) {
                    Vector3d p = input.GetVertex(tri[j]) + Vector3d.Zero;     // (-0 and 0 are the same place)
                    int c = find(componentOf[tri[j]]);
                    if (at.TryGetValue(p, out int other) == false) {
                        at[p] = c;
                        continue;
                    }
                    int o = find(other);
                    if (o != c)
                        parent[Math.Max(o, c)] = Math.Min(o, c);
                }
            }
            var joined = new List<AxisAlignedBox3d>();
            var id = new int[parent.Length];
            for (int i = 0; i < parent.Length; ++i) {
                int root = find(i);     // (the smallest of its components: it comes first)
                if (root == i) {
                    id[i] = joined.Count;
                    joined.Add(boxes[i]);
                } else {
                    id[i] = id[root];
                    AxisAlignedBox3d box = joined[id[i]];
                    box.Contain(boxes[i]);
                    joined[id[i]] = box;
                }
            }
            for (int v = 0; v < componentOf.Length; ++v)
                if (componentOf[v] >= 0)
                    componentOf[v] = id[componentOf[v]];
            return joined;
        }

        /// <summary>
        /// The parts of the input that the check judges (taken before the repair, which changes the mesh in place); null if the input
        /// has fewer than two parts or more than MaxComponents components
        /// </summary>
        public static List<Part> Parts(DMesh3 input)
        {
            string skipped;
            return Parts(input, out skipped);
        }

        /// <summary> Parts, and why there are none: "" if there are parts, else "empty", "one part", "too many components" or "no part judged" </summary>
        public static List<Part> Parts(DMesh3 input, out string skipped)
        {
            return Parts(input, false, out skipped);
        }

        /// <summary> joinCorners: above MaxComponents, components with a corner at the same place are one (a file of loose triangles) </summary>
        internal static List<Part> Parts(DMesh3 input, bool joinCorners, out string skipped)
        {
            skipped = "empty";
            if (input.TriangleCount == 0)
                return null;
            int[] componentOf;
            List<AxisAlignedBox3d> boxes = MeshRepairMetrics.ComponentBoxes(input, out componentOf);
            if (joinCorners && boxes.Count > MaxComponents)
                boxes = join_at_corners(input, boxes, componentOf);
            int n = boxes.Count;
            skipped = n > MaxComponents ? "too many components" : "one part";
            if (n < 2 || n > MaxComponents)
                return null;
            var padded = new AxisAlignedBox3d[n];
            for (int i = 0; i < n; ++i) {
                double d = BoxPadding * diagonal(boxes[i]);
                padded[i] = new AxisAlignedBox3d(boxes[i].Min - new Vector3d(d, d, d), boxes[i].Max + new Vector3d(d, d, d));
            }
            // union-find over the components, pairs found by a sweep along x (sorted by the padded minimum, ties by index)
            var parent = new int[n];
            for (int i = 0; i < n; ++i) parent[i] = i;
            Func<int, int> find = (i) => { while (parent[i] != i) { parent[i] = parent[parent[i]]; i = parent[i]; } return i; };
            var order = new int[n];
            for (int i = 0; i < n; ++i) order[i] = i;
            Array.Sort(order, (a, b) => { int c = padded[a].Min.x.CompareTo(padded[b].Min.x); return c != 0 ? c : a.CompareTo(b); });
            for (int ii = 0; ii < n; ++ii) {
                int i = order[ii];
                for (int jj = ii + 1; jj < n && padded[order[jj]].Min.x <= padded[i].Max.x; ++jj) {
                    int j = order[jj];
                    if (meets(padded[i], padded[j])) {
                        int a = find(i), b = find(j);
                        if (a != b) parent[Math.Max(a, b)] = Math.Min(a, b);
                    }
                }
            }
            // the parts: their triangles' vertices (in id order) and boxes
            var partOf = new Dictionary<int, int>();
            var partBoxes = new List<AxisAlignedBox3d>();
            var partTris = new List<int>();
            var partVerts = new List<List<int>>();
            var partIds = new List<List<int>>();
            var seen = new bool[input.MaxVertexID];
            foreach (int t in input.TriangleIndices()) {
                Index3i tv = input.GetTriangle(t);
                int r = find(componentOf[tv.a]), p;
                if (partOf.TryGetValue(r, out p) == false) {
                    partOf[r] = p = partBoxes.Count;
                    partBoxes.Add(AxisAlignedBox3d.Empty);
                    partTris.Add(0);
                    partVerts.Add(new List<int>());
                    partIds.Add(new List<int>());
                }
                AxisAlignedBox3d b = partBoxes[p];
                partTris[p]++;
                partIds[p].Add(t);
                for (int k = 0; k < 3; ++k) {
                    b.Contain(input.GetVertex(tv[k]));
                    if (seen[tv[k]] == false) {
                        seen[tv[k]] = true;
                        partVerts[p].Add(tv[k]);
                    }
                }
                partBoxes[p] = b;
            }
            skipped = "one part";
            if (partBoxes.Count < 2)
                return null;
            var parts = new List<Part>();
            for (int p = 0; p < partBoxes.Count; ++p) {
                double diag = diagonal(partBoxes[p]);
                if (partTris[p] < MinTriangles || !(diag > 0) || double.IsInfinity(diag))
                    continue;
                List<int> vs = partVerts[p];
                vs.Sort();
                int stride = Math.Max(1, (vs.Count + SamplesPerPart - 1) / SamplesPerPart);
                var samples = new List<Vector3d>();
                for (int k = 0; k < vs.Count; k += stride)
                    samples.Add(input.GetVertex(vs[k]));
                parts.Add(new Part() { Diagonal = diag, Samples = samples.ToArray(), Bounds = partBoxes[p], Triangles = partIds[p] });
            }
            skipped = parts.Count > 0 ? "" : "no part judged";
            return parts.Count > 0 ? parts : null;
        }

        /// <summary> true if a part has no triangle of the result within PresentDistance of its own diagonal of any of its samples </summary>
        public static bool AnyLost(List<Part> parts, DMesh3 result)
        {
            return FirstLost(parts, result) != null;
        }

        /// <summary> the first part (in the order of its first triangle) that the result does not reach (see AnyLost); null if none </summary>
        /// <param name="except"> parts that may be missing </param>
        public static Part FirstLost(List<Part> parts, DMesh3 result, Func<Part, bool> except = null)
        {
            if (parts == null || parts.Count == 0)
                return null;
            if (result.TriangleCount == 0)
                return except == null ? parts[0] : parts.Find(p => except(p) == false);
            var tree = new DMeshAABBTree3(result, true);
            foreach (Part part in parts)
                if (present(part, tree) == false && (except == null || except(part) == false))
                    return part;
            return null;
        }

        /// <summary> every part that the result does not reach (see AnyLost), in the order of their first triangles; empty if none </summary>
        public static List<Part> AllLost(List<Part> parts, DMesh3 result)
        {
            if (parts == null)
                return new List<Part>();
            DMeshAABBTree3 tree = result.TriangleCount > 0 ? new DMeshAABBTree3(result, true) : null;
            return parts.FindAll(part => tree == null || present(part, tree) == false);
        }

        static bool present(Part part, DMeshAABBTree3 tree)
        {
            double reach = PresentDistance * part.Diagonal;
            // (nothing farther matters: the search stops there, a little beyond for its rounding; not where the square leaves the range)
            double limit = reach > 1e-140 && reach < 1e140 ? 1.001 * reach : double.MaxValue;
            foreach (Vector3d p in part.Samples) {
                // (the distance itself, not its square against reach^2: for a part far below the largest that square underflows)
                double dsq;
                if (tree.FindNearestTriangle(p, out dsq, limit) != DMesh3.InvalidID && Math.Sqrt(dsq) < reach)
                    return true;
            }
            return false;
        }

        // the box's diagonal without the underflow (and overflow) of the squares: scaled by the largest extent (AxisAlignedBox3d.DiagonalLength
        // is 0 for a box below about 2^-537, where the parts of a scene of 2^400 lie in the working frame)
        internal static double diagonal(AxisAlignedBox3d b)
        {
            double ex = b.Max.x - b.Min.x, ey = b.Max.y - b.Min.y, ez = b.Max.z - b.Min.z;
            double m = Math.Max(ex, Math.Max(ey, ez));
            if (!(m > 0) || double.IsInfinity(m))
                return m > 0 ? m : 0;
            ex /= m; ey /= m; ez /= m;
            return m * Math.Sqrt(ex * ex + ey * ey + ez * ez);
        }

        static bool meets(AxisAlignedBox3d a, AxisAlignedBox3d b)
        {
            return a.Max.x >= b.Min.x && b.Max.x >= a.Min.x && a.Max.y >= b.Min.y && b.Max.y >= a.Min.y && a.Max.z >= b.Min.z && b.Max.z >= a.Min.z;
        }
    }
}
