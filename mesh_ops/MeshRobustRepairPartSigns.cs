using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    /// <summary>
    /// The nonzero rule of <see cref="MeshRobustRepair.ResolveOpenInputs"/>, for each connected part on its own (#3248): a part that crosses itself, eg a figure eight, runs the
    /// other way round in one lobe, and both lobes are solid. The sum of all parts cannot tell that: where two cavities overlap it is negative too, and empty. So each part has a
    /// sign, +1 for a body and -1 for the wall of a cavity, and counts with its sign times the absolute value of its own winding number; solid is where the sum is positive.
    /// The sign is where the part lies: a part inside the solid of the others that runs against it somewhere is a cavity. The parts whose own winding number has the other sign
    /// than theirs at a sampled point are kept here, all others count as they are. Deterministic (fixed seed per part, no sum across threads).
    /// </summary>
    internal sealed class MeshRobustRepairPartSigns
    {
        internal const int MaxParts = 1000;
        const int Points = 64, MinPoints = 8, Tries = 2048;
        // (winding numbers of an open mesh between these do not decide, as in MeshRepairMetrics)
        const double Outside = 0.25, Inside = 0.75;

        internal sealed class Part
        {
            public int[] Triangles;
            public int Sign;                // 0: not known, the part is too thin or too open for a decided point
            public bool Uncertain;          // Sign -1, but the others are solid at less than 90 % of its points if the negative ones count: it may as well be a body in a cavity
            public bool RunsBothWays;       // its winding number has the other sign than Sign somewhere
            public DMeshAABBTree3 Tree;
            public AxisAlignedBox3d Box;
        }

        readonly Part[] turned;
        readonly Dictionary<int, Part> byTriangle = new Dictionary<int, Part>();

        internal MeshRobustRepairPartSigns(DMesh3 mesh, DMeshAABBTree3 tree)
        {
            turned = Judge(mesh, tree).Where(p => p.RunsBothWays).ToArray();
            foreach (Part p in turned)
                byTriangle[p.Triangles[0]] = p;
        }

        /// <summary> the winding number of the whole at p with each part counted by its sign; all: the plain one </summary>
        internal double Winding(Vector3d p, double all)
        {
            foreach (Part part in turned) {
                double w = part.Tree.FastWindingNumber(p);
                all += part.Sign * Math.Abs(w) - w;
            }
            return all;
        }
        /// <summary> what the connected part that starts with this triangle adds to Winding, for its own winding number w </summary>
        internal double Counted(int firstTriangle, double w)
        {
            return byTriangle.TryGetValue(firstTriangle, out Part p) ? p.Sign * Math.Abs(w) : w;
        }

        /// <summary> is a part of mesh that crosses itself, and is not certainly the wall of a cavity, empty in result where it is solid in other? Judged at points that it encloses </summary>
        internal static bool EmptiesALoop(DMesh3 mesh, DMesh3 result, DMesh3 other)
        {
            Part[] loops = Judge(mesh, new DMeshAABBTree3(mesh, true)).Where(p => p.RunsBothWays && (p.Sign > 0 || p.Uncertain)).ToArray();
            if (loops.Length == 0)
                return false;
            var inResult = new DMeshAABBTree3(result, true);
            var inOther = new DMeshAABBTree3(other, true);
            for (int k = 0; k < loops.Length; ++k) {
                Part part = loops[k];
                var rnd = new Random(1 + 7919 * k);
                int emptied = 0;
                for (int i = 0; i < Tries; ++i) {
                    var p = part.Box.Min + new Vector3d(rnd.NextDouble() * part.Box.Width, rnd.NextDouble() * part.Box.Height, rnd.NextDouble() * part.Box.Depth);
                    if (Math.Abs(part.Tree.FastWindingNumber(p)) >= Inside && inResult.FastWindingNumber(p) <= Outside && inOther.FastWindingNumber(p) >= Inside && ++emptied >= MinPoints)
                        return true;
                }
            }
            return false;
        }

        /// <summary>
        /// true if result is solid in a hollow of mesh that lies in a lobe that runs the other way round: a part within such a lobe that runs against it (at 90 % of its points) is the
        /// wall of a hollow, but it has the sign of a body, so the nonzero rule fills it. Judged where the winding number of the whole is 0; false if there is no such part
        /// </summary>
        internal static bool FillsAHollowOfATurnedLobe(DMesh3 mesh, DMesh3 result, Func<bool> cancelF)
        {
            var tree = new DMeshAABBTree3(mesh, true);
            List<Part> parts = Judge(mesh, tree);
            var both = parts.Where(p => p.Sign > 0 && p.RunsBothWays).ToList();
            if (both.Count == 0)
                return false;
            DMeshAABBTree3 solid = null;
            for (int k = 0; k < parts.Count; ++k) {
                Part part = parts[k];
                if (cancelF())
                    return true;
                if (part.Sign <= 0 || part.RunsBothWays)
                    continue;
                var rnd = new Random(1 + 7919 * k);
                int inside = 0, against = 0, empty = 0, filled = 0;
                for (int i = 0; i < Tries && inside < Points; ++i) {
                    var p = part.Box.Min + new Vector3d(rnd.NextDouble() * part.Box.Width, rnd.NextDouble() * part.Box.Height, rnd.NextDouble() * part.Box.Depth);
                    if (part.Tree.FastWindingNumber(p) < Inside)
                        continue;
                    ++inside;
                    if (both.Exists(o => o.Box.Contains(p) && o.Tree.FastWindingNumber(p) <= -Inside) == false)
                        continue;
                    ++against;
                    if (Math.Abs(tree.FastWindingNumber(p)) > Outside)
                        continue;
                    ++empty;
                    solid = solid ?? new DMeshAABBTree3(result, true);
                    if (solid.FastWindingNumber(p) > 0.5)
                        ++filled;
                }
                if (inside >= MinPoints && against >= 0.9 * inside && 10 * filled > empty)
                    return true;
            }
            return false;
        }

        /// <summary> the signs of the connected parts of mesh, the largest boxes first, at most MaxParts and none below MinComponentDiagonal of the largest; tree: winding numbers of mesh </summary>
        internal static List<Part> Judge(DMesh3 mesh, DMeshAABBTree3 tree)
        {
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            var parts = new List<Part>();
            foreach (var comp in comps.Components) {
                var box = AxisAlignedBox3d.Empty;
                foreach (int t in comp.Indices)
                    box.Contain(mesh.GetTriBounds(t));
                parts.Add(new Part { Triangles = comp.Indices, Box = box });
            }
            if (parts.Count == 0)
                return parts;
            double min = MeshRepairMetrics.MinComponentDiagonal * parts.Max(p => MeshRobustRepairLostParts.diagonal(p.Box));
            parts = parts.Where(p => p.Box.Volume > 0 && MeshRobustRepairLostParts.diagonal(p.Box) >= min)
                .OrderByDescending(p => MeshRobustRepairLostParts.diagonal(p.Box)).Take(MaxParts).ToList();
            tree.FastWindingNumber(Vector3d.Zero);      // (built before the parallel queries, as those of the parts)
            gParallel.ForEach(Interval1i.Range(parts.Count), (k) => {
                parts[k].Tree = new DMeshAABBTree3(new DSubmesh3(mesh, parts[k].Triangles).SubMesh, true);
                parts[k].Tree.FastWindingNumber(Vector3d.Zero);
            });
            gParallel.ForEach(Interval1i.Range(parts.Count), (k) => {
                Part part = parts[k];
                var rnd = new Random(1 + 7919 * k);
                int within = 0, apart = 0, certain = 0, positive = 0, negative = 0;
                for (int i = 0; i < Tries && positive + negative < Points; ++i) {
                    var p = part.Box.Min + new Vector3d(rnd.NextDouble() * part.Box.Width, rnd.NextDouble() * part.Box.Height, rnd.NextDouble() * part.Box.Depth);
                    double w = part.Tree.FastWindingNumber(p);
                    if (Math.Abs(w) < Inside)
                        continue;
                    if (w > 0) ++positive; else ++negative;
                    // the others without those that are negative here: another cavity does not take away the solid that this one lies in
                    double others = tree.FastWindingNumber(p) - w;
                    if (others >= Inside) ++certain;
                    foreach (Part o in parts)
                        if (o != part && o.Box.Contains(p)) {
                            double v = o.Tree.FastWindingNumber(p);
                            if (v <= -0.5)
                                others -= v;
                        }
                    if (others >= Inside) ++within;
                    else if (others <= Outside) ++apart;
                }
                if (positive + negative < MinPoints)
                    return;
                part.Sign = within > apart && negative > 0 ? -1 : 1;
                part.Uncertain = part.Sign < 0 && positive > 0 && certain < 0.9 * (positive + negative);
                part.RunsBothWays = part.Sign > 0 ? negative > 0 : positive > 0;
            });
            return parts;
        }
    }
}
