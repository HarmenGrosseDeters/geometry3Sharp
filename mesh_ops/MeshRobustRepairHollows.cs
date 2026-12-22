using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// The hollow-space report of <see cref="MeshRobustRepair"/> (#3248): the shells of the input that lie inside its solid and whose inside the result fills.
    /// A shell (a connected component, closed or with holes) is judged at sampled points of its box that it encloses and that lie in the solid without it. Where the
    /// shell runs against the solid the winding number of all is 0: a hollow space. Where it runs the same way it is 2: a wall with the wrong orientation, or a body
    /// modelled inside another, which the input does not say. Points where a winding number does not decide (between 1/4 and 3/4 off a whole number of shells, near a
    /// hole of the input) do not count, and a shell of which more than a fifth lies outside the others is a part that overlaps them, not one inside. A report, no judgment of the result. Deterministic (fixed seed per shell, no sum across threads).
    /// </summary>
    internal static class MeshRobustRepairHollows
    {
        internal const int MaxShells = 1000;
        const int Points = 32, MinPoints = 8, Tries = 2048;

        /// <summary> false if no component of mesh lies in the box of another: Count is then 0 and 0. Cheap (components and boxes) </summary>
        public static bool HasInnerShell(DMesh3 mesh)
        {
            return mesh.TriangleCount > 0 && inner_shells(mesh, out _, out _).Count > 0;
        }

        static List<int> inner_shells(DMesh3 mesh, out MeshConnectedComponents comps, out AxisAlignedBox3d[] boxes)
        {
            comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            boxes = new AxisAlignedBox3d[comps.Count];
            for (int i = 0; i < boxes.Length; ++i) {
                boxes[i] = AxisAlignedBox3d.Empty;
                foreach (int t in comps[i].Indices)
                    boxes[i].Contain(mesh.GetTriBounds(t));
            }
            return inside_another(boxes);
        }

        /// <summary> filled: hollow spaces of reading (the oriented input) that result fills; unclear: filled shells that run the same way as the solid around them </summary>
        public static void Count(DMesh3 reading, DMesh3 result, out int filled, out int unclear, bool parallel = true)
        {
            filled = unclear = 0;
            if (reading.TriangleCount == 0 || result.TriangleCount == 0)
                return;
            List<int> inner = inner_shells(reading, out MeshConnectedComponents comps, out AxisAlignedBox3d[] boxes);
            if (inner.Count == 0)
                return;
            // (the winding numbers are built here: the queries below run in parallel)
            var tree = new DMeshAABBTree3(reading, true);
            tree.FastWindingNumber(Vector3d.Zero);
            Func<Vector3d, bool> solid = MeshRepairMetrics.SolidInside(result);
            var verdict = new int[inner.Count];
            Action<int> judge = (k) => {
                var shell = new DSubmesh3(reading, comps[inner[k]].Indices).SubMesh;
                var own = new DMeshAABBTree3(shell, true);
                AxisAlignedBox3d box = boxes[inner[k]];
                var rnd = new Random(1 + 7919 * k);
                int hollow = 0, hollowFilled = 0, same = 0, sameFilled = 0, outside = 0;
                for (int i = 0; i < Tries && hollow < Points && same < Points && (i < 512 || hollow + same > 0); ++i) {
                    var p = box.Min + new Vector3d(rnd.NextDouble() * box.Width, rnd.NextDouble() * box.Height, rnd.NextDouble() * box.Depth);
                    double w = own.FastWindingNumber(p);
                    if (Math.Abs(w) < 0.75)
                        continue;
                    double all = tree.FastWindingNumber(p), rest = all - w;
                    if (Math.Abs(rest) < 0.75) {
                        ++outside;
                        continue;
                    }
                    if (Math.Abs(all) <= 0.25) {
                        ++hollow;
                        if (solid(p)) ++hollowFilled;
                    } else if (w * rest > 0) {
                        ++same;
                        if (solid(p)) ++sameFilled;
                    }
                }
                if (hollow >= MinPoints && 4 * outside <= hollow && 2 * hollowFilled > hollow)
                    verdict[k] = 1;
                else if (same >= MinPoints && 4 * outside <= same && 2 * sameFilled > same)
                    verdict[k] = 2;
            };
            if (parallel)
                gParallel.ForEach(Interval1i.Range(inner.Count), judge);
            else
                gParallel.ForEach_Sequential(Interval1i.Range(inner.Count), judge);
            foreach (int v in verdict) {
                if (v == 1) ++filled;
                if (v == 2) ++unclear;
            }
        }

        // the components whose box lies in that of another (of the larger diagonal first, at most MaxShells); a sweep along x over the boxes by their minimum
        static List<int> inside_another(AxisAlignedBox3d[] boxes)
        {
            int n = boxes.Length;
            var order = new int[n];
            for (int i = 0; i < n; ++i) order[i] = i;
            // (at equal minimum the wider box first, so that every box that may contain another comes before it, or shares its minimum and maximum)
            Array.Sort(order, (a, b) => {
                int c = boxes[a].Min.x.CompareTo(boxes[b].Min.x);
                if (c == 0) c = boxes[b].Max.x.CompareTo(boxes[a].Max.x);
                return c != 0 ? c : a.CompareTo(b);
            });
            var found = new List<int>();
            var active = new List<int>();
            for (int i = 0; i < n; ++i) {
                AxisAlignedBox3d b = boxes[order[i]];
                active.RemoveAll(o => boxes[o].Max.x < b.Min.x);
                if (b.Volume > 0 && active.Exists(o => boxes[o].Contains(b)))
                    found.Add(order[i]);
                active.Add(order[i]);
            }
            found.Sort((a, b) => {
                int c = MeshRobustRepairLostParts.diagonal(boxes[b]).CompareTo(MeshRobustRepairLostParts.diagonal(boxes[a]));
                return c != 0 ? c : a.CompareTo(b);
            });
            if (found.Count > MaxShells)
                found.RemoveRange(MaxShells, found.Count - MaxShells);
            return found;
        }
    }
}
