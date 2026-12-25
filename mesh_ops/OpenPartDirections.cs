using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    /// <summary>
    /// Which parts of a mesh face the other way than the mesh as a whole (for WindingContouring.OrientedCopy, #3930)? The whole is turned by the sign of its volume. That is wrong for one of
    /// two open parts beside each other if only one is inside out: it would keep the winding number -1 inside and be read as empty.
    ///
    /// A part (a component connected by edges) is told apart from the whole only if its own direction is clear:
    ///  - it is closed or nearly closed: just inside its surface its own winding number is above 0.75 in size at most of the points looked at (as for MeshPostRepairCleanup's open bodies);
    ///  - at the same points the winding number of the other parts is within 0.25 of 0 (the part stands alone: an open one is turned if it is inside out) or of 1 (it lies in a solid and
    ///    stays: it can be the wall of a hollow).
    /// What lies inside such an open part is turned or kept with it, so its hollows stay hollows; an open part in such a hollow that is inside out then is turned once more.
    /// Everything else follows the whole: sheets, pieces of a cracked shell, soups, parts whose triangles disagree. So a mesh in which no clear part contradicts the whole is read exactly as by the whole alone.
    /// </summary>
    internal class OpenPartDirections
    {
        const double NearlyClosed = 0.75, Near = 0.25;

        readonly DMesh3 mesh;
        readonly List<int[]> parts;
        readonly bool[] open;
        readonly DMeshAABBTree3[] trees;

        OpenPartDirections(DMesh3 mesh)
        {
            this.mesh = mesh;
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            parts = comps.Components.Select(c => c.Indices).ToList();
            open = new bool[parts.Count];
            for (int i = 0; i < parts.Count; ++i)
                open[i] = parts[i].Any(t => { Index3i te = mesh.GetTriEdges(t); return mesh.IsBoundaryEdge(te.a) || mesh.IsBoundaryEdge(te.b) || mesh.IsBoundaryEdge(te.c); });
            trees = new DMeshAABBTree3[parts.Count];
        }

        /// <summary> the parts of mesh (its closed parts oriented by their nesting already) to be turned if the whole is not (whole false), or to be kept if it is (whole true) </summary>
        public static List<int[]> AgainstTheWhole(DMesh3 mesh, bool whole)
        {
            var none = new List<int[]>();
            bool anyOpen = false;
            foreach (int e in mesh.BoundaryEdgeIndices()) { anyOpen = true; break; }
            if (anyOpen == false)
                return none;
            var d = new OpenPartDirections(mesh);
            if (d.parts.Count < 2)
                return none;
            // (cheap, and the usual end: no open part looks inside out)
            if (whole == false && Enumerable.Range(0, d.parts.Count).Any(i => d.open[i] && d.volume_area(i).x < 0) == false)
                return none;
            return d.find(whole);
        }

        // volume and area of a part, seen from the middle of its surface (for an open part not the volume of a solid, but close to it if little is missing)
        Vector2d volume_area(int i)
        {
            Vector3d middle = Vector3d.Zero;
            double area = 0;
            Vector3d first = mesh.GetVertex(mesh.GetTriangle(parts[i][0]).a);      // (sums near the part, so that its place costs no digits)
            foreach (int t in parts[i]) {
                double a = mesh.GetTriArea(t);
                area += a;
                middle += a * (mesh.GetTriCentroid(t) - first);
            }
            if (!(area > 0))
                return Vector2d.Zero;
            middle = first + middle / area;
            return MeshMeasurements.VolumeArea(mesh, parts[i], (vid) => mesh.GetVertex(vid) - middle);
        }

        DMeshAABBTree3 tree_of(int i)
        {
            return trees[i] ?? (trees[i] = new DMeshAABBTree3(new DSubmesh3(mesh, parts[i]).SubMesh, true));
        }

        static bool most(List<Vector3d> points, Func<Vector3d, bool> f) { return 2 * points.Count(f) > points.Count; }

        // the winding number of part i at p: summed up for a small part (a tree of its own takes 0.2 MB, also for one triangle)
        double winding_of(int i, Vector3d p)
        {
            if (parts[i].Length > 256)
                return tree_of(i).FastWindingNumber(p);
            double sum = 0;
            foreach (int t in parts[i]) {
                Index3i tv = mesh.GetTriangle(t);
                sum += MathUtil.TriSolidAngle(mesh.GetVertex(tv.a), mesh.GetVertex(tv.b), mesh.GetVertex(tv.c), ref p);
            }
            return sum / (4 * Math.PI);
        }

        List<int[]> find(bool whole)
        {
            int n = parts.Count;
            AxisAlignedBox3d[] boxes = parts.Select(c => {
                var box = AxisAlignedBox3d.Empty;
                foreach (int t in c) box.Contain(mesh.GetTriBounds(t));
                return box;
            }).ToArray();

            // the direction of each part by itself: 1 outward, -1 inside out, 0 not clear; and points just inside it
            var sign = new int[n];
            var inside = new List<Vector3d>[n];
            for (int i = 0; i < n; ++i) {
                Vector2d va = volume_area(i);
                double depth = Math.Min(1e-4 * boxes[i].DiagonalLength, 0.25 * Math.Abs(va.x) / va.y);
                if (!(depth > 0))
                    continue;
                bool inward = va.x < 0;
                List<Vector3d> points = MeshPostRepairCleanup.interior_samples(mesh, parts[i], inward, depth);
                if (most(points, p => (inward ? -1 : 1) * winding_of(i, p) > NearlyClosed)) {
                    sign[i] = inward ? -1 : 1;
                    inside[i] = points;
                }
            }
            if (whole == false && Enumerable.Range(0, n).Any(i => open[i] && sign[i] < 0) == false)
                return new List<int[]>();

            // all parts in one tree: what surrounds a part is asked of the whole, without the part itself (an open part also has a winding number outside its box)
            var all = new DMeshAABBTree3(mesh, true);

            // the outermost open part around each part. (Of two parts that enclose each other, one body stored twice, the larger box or else the first is the outer one)
            var around = MeshPostRepairCleanup.enclosing_boxes(boxes.ToList());
            int[] order = Enumerable.Range(0, n).OrderByDescending(i => boxes[i].DiagonalLength).ThenBy(i => i).ToArray();
            var rank = new int[n];
            for (int k = 0; k < n; ++k) rank[order[k]] = k;
            var outer = new int[n];
            for (int i = 0; i < n; ++i) {
                outer[i] = i;
                if (sign[i] == 0)
                    continue;
                foreach (int j in around[i])
                    if (open[j] && sign[j] != 0 && rank[j] < rank[outer[i]] && most(inside[i], p => Math.Abs(winding_of(j, p)) > NearlyClosed))
                        outer[i] = j;
            }

            var within = new List<int>[n];
            for (int i = 0; i < n; ++i)
                if (outer[i] != i)
                    (within[outer[i]] ?? (within[outer[i]] = new List<int>())).Add(i);
            var turn = new bool[n];
            foreach (int i in order) {          // (a part after the one it lies in)
                bool alone = outer[i] == i;
                turn[i] = alone ? whole : turn[outer[i]];
                if (sign[i] != 0) {
                    // (as given; parts that lie in this one are no surroundings of it)
                    int part = i;
                    Func<Vector3d, double> others = p => {
                        double w = all.FastWindingNumber(p) - winding_of(part, p);
                        if (within[part] != null)
                            foreach (int j in within[part])
                                w -= winding_of(j, p);
                        return w;
                    };
                    double[] at = inside[i].Select(others).ToArray();
                    bool free = 2 * at.Count(w => Math.Abs(w) < Near) > at.Length, inSolid = 2 * at.Count(w => Math.Abs(w - 1) < Near) > at.Length;
                    if (alone && (free || inSolid))
                        turn[i] = free && open[i] && sign[i] < 0;       // (closed parts have their direction already)
                    else if (alone == false && free && open[i] && sign[i] * (turn[i] ? -1 : 1) < 0)
                        turn[i] = !turn[i];
                }
            }
            var result = new List<int[]>();
            for (int i = 0; i < n; ++i)
                if (sign[i] != 0 && turn[i] != whole)
                    result.Add(parts[i]);
            return result;
        }
    }
}
