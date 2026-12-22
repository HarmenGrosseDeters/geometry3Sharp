// PROBE (#3248): inside-out open parts of the input, for the reference solid of MeshRobustRepair's volume checks
using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    internal static class MeshRobustRepairOpenParts
    {
        /// <summary> a part is nearly closed where its own winding number is above this in size just inside its surface (the value of OpenBodies.Encloses) </summary>
        internal const double NearlyClosed = 0.75;
        /// <summary> triangles tested per part: the largest ones, by area, then by id </summary>
        internal const int MaxSamples = 256;

        internal sealed class Counts { public int Open, Outward, Inward, Neither, Enclosed, Reversed; public double InwardArea, NeitherArea, OutwardArea; }

        /// <summary>
        /// A copy of m in which each open component that is inside out on its own and stands alone is reversed, with everything it encloses (so an
        /// assembly is mirrored as a whole and a cavity stays one); null if there is none. A component is inside out on its own if its own winding number is below
        /// -NearlyClosed just in front of more than half of its area, and stands alone unless the winding number of all other components is above 0.5
        /// in size at more than half of those points (a cavity with a cracked wall keeps its orientation). A patch (an open sheet, a piece of an unwelded body) does not
        /// enclose anything on its own and is left as it is. Closed components are not judged here (MeshPostRepairCleanup.OrientationFlips does that afterwards)
        /// </summary>
        internal static DMesh3 Reversed(DMesh3 m, Counts counts = null)
        {
            var comps = new MeshConnectedComponents(m);
            comps.FindConnectedT();
            if (comps.Count < 2)
                return null;            // (one component: OrientedCopy turns the whole)
            var parts = comps.Components.Select(c => c.Indices).ToList();
            DMeshAABBTree3 all = null;
            var reverse = new bool[parts.Count];
            bool any = false;
            var boxes = new AxisAlignedBox3d[parts.Count];
            for (int i = 0; i < parts.Count; ++i) {
                boxes[i] = AxisAlignedBox3d.Empty;
                foreach (int t in parts[i]) boxes[i].Contain(m.GetTriBounds(t));
            }
            for (int i = 0; i < parts.Count; ++i) {
                int[] part = parts[i];
                bool open = part.Any(t => { Index3i te = m.GetTriEdges(t); return m.IsBoundaryEdge(te.a) || m.IsBoundaryEdge(te.b) || m.IsBoundaryEdge(te.c); });
                if (open == false)
                    continue;
                if (counts != null) counts.Open++;
                double partArea = part.Sum(t => m.GetTriArea(t));
                var own = new DMeshAABBTree3(new DSubmesh3(m, part).SubMesh, true);
                List<(Vector3d front, Vector3d back, double area)> pts = samples(m, part, 1e-6 * boxes[i].DiagonalLength);
                double total = pts.Sum(p => p.area);
                double inward = pts.Where(p => own.FastWindingNumber(p.front) < -NearlyClosed).Sum(p => p.area);
                if (!(inward > 0.5 * total)) {
                    if (counts != null) {
                        if (pts.Where(p => own.FastWindingNumber(p.back) > NearlyClosed).Sum(p => p.area) > 0.5 * total) { counts.Outward++; counts.OutwardArea += partArea; }
                        else { counts.Neither++; counts.NeitherArea += partArea; }
                    }
                    continue;
                }
                if (counts != null) { counts.Inward++; counts.InwardArea += partArea; }
                if (all == null)
                    all = new DMeshAABBTree3(m, true);
                double enclosed = pts.Where(p => Math.Abs(all.FastWindingNumber(p.front) - own.FastWindingNumber(p.front)) > 0.5).Sum(p => p.area);
                if (enclosed > 0.5 * total) {
                    if (counts != null) counts.Enclosed++;
                    continue;
                }
                reverse[i] = any = true;
                for (int j = 0; j < parts.Count; ++j) {
                    if (j == i || reverse[j] || boxes[i].Contains(boxes[j]) == false)
                        continue;
                    var inner = samples(m, parts[j], 0);
                    double inside = inner.Where(p => Math.Abs(own.FastWindingNumber(p.front)) > NearlyClosed).Sum(p => p.area);
                    if (inside > 0.5 * inner.Sum(p => p.area))
                        reverse[j] = true;
                }
            }
            if (any == false)
                return null;
            var copy = new DMesh3(m);
            for (int i = 0; i < parts.Count; ++i)
                if (reverse[i]) {
                    if (counts != null) counts.Reversed++;
                    foreach (int t in parts[i]) copy.ReverseTriOrientation(t);
                }
            return copy;
        }

        // the largest triangles of the part, a point just in front of and just behind the centroid of each
        static List<(Vector3d front, Vector3d back, double area)> samples(DMesh3 m, int[] part, double offset)
        {
            var result = new List<(Vector3d, Vector3d, double)>();
            foreach (var s in part.Select(t => (t, area: m.GetTriArea(t))).Where(s => s.area > 0).OrderByDescending(s => s.area).ThenBy(s => s.t).Take(MaxSamples)) {
                Vector3d c = m.GetTriCentroid(s.t), n = m.GetTriNormal(s.t);
                result.Add((c + offset * n, c - offset * n, s.area));
            }
            return result;
        }
    }
}
