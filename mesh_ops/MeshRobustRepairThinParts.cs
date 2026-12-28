using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    // Thin gaps, plates and pins that the repair stage narrowed (#4098). Its cleanups collapse triangles that are small for the whole mesh, and the two sides of a gap of 1e-5 of the model then meet
    // here and there. The volume check does not see that: such a gap is 1e-5 of the solid. So the volume of each thin part is compared with its own.
    // Where one has not kept it, the input itself is resolved. An input with an open part has no exact result: there the thin parts of the input go into the repaired mesh, in the place of what became of them
    public partial class MeshRobustRepair
    {
        /// <summary> a closed component is thin if its thickness (of a slab: 2 V / A) is less than this share of its diagonal </summary>
        internal const double ThinPart = 0.01;

        internal static int ThinSeen, ThinTaken;    // (measuring branch only)
        // of a cluster (apply_clusters): the box of all of them
        AxisAlignedBox3d? wholeScene;

        internal static bool thin_part_changed(DMesh3 input, DMesh3 repaired) => thin_parts_changed(input, repaired) != null;

        // the boxes of the thin closed components of the input that have not kept their volume in the repaired mesh, to CleanedVolumeChange; null if there is none. Asked of all components in such a box,
        // on both sides (one can lie in another)
        static List<AxisAlignedBox3d> thin_parts_changed(DMesh3 input, DMesh3 repaired)
        {
            Solids given = Solids.Of(input);
            return changed_thin(given, repaired)?.ConvertAll(c => around(given.Boxes[c]));
        }

        static AxisAlignedBox3d around(AxisAlignedBox3d box)
        {
            box.Expand(MeshRobustRepairLostParts.BoxPadding * box.DiagonalLength);
            return box;
        }

        static List<int> changed_thin(Solids given, DMesh3 repaired)
        {
            List<int> changed = null;
            Solids there = null;
            for (int c = 0; c < given.Boxes.Count; ++c) {
                double diagonal = given.Boxes[c].DiagonalLength;
                if (!(given.Volumes[c] > 0) || !(2 * given.Volumes[c] < ThinPart * diagonal * given.Areas[c]))
                    continue;
                there = there ?? Solids.Of(repaired);
                AxisAlignedBox3d box = around(given.Boxes[c]);
                if (Math.Abs(there.VolumeIn(box) - given.VolumeIn(box)) > CleanedVolumeChange * given.Volumes[c])
                    (changed = changed ?? new List<int>()).Add(c);
            }
            return changed;
        }

        /// <summary>
        /// MarkLostSurface: the number of thin closed parts of the input (thickness below 1 % of their size) that the result has not kept: more than 5 % of the points in the middle of such a plate or pin are not solid any more, or
        /// of a thin gap are solid now. Eg a pin so thin that its ends are too small for a clean mesh of the whole size comes out pointed. Above 0, ResultLosses has OuterSurface or NarrowSpace.
        /// Asked where the result keeps the triangles of the input (ResultPaths Repair and ExactResolve), else -1
        /// </summary>
        public int ThinPartsChanged { get; private set; } = -1;

        // After everything that asks ResultLosses for a decision: it only describes the result. A cancel ends the mark only
        void mark_thin_parts(DMesh3 given)
        {
            int lost, filled;
            if (thin_parts_not_kept(given, Mesh, CancelF, out lost, out filled)) {
                ThinPartsChanged = lost + filled;
                ResultLosses |= (lost > 0 ? Losses.OuterSurface : Losses.None) | (filled > 0 ? Losses.NarrowSpace : Losses.None);
            }
            end_phase("thin_parts");
        }

        // The volume alone would name parts that overlap others: they count twice in the input. So points in the middle of such a part are asked in both meshes. False if cancelled
        internal static bool thin_parts_not_kept(DMesh3 input, DMesh3 result, Func<bool> cancelF, out int lost, out int filled)
        {
            lost = filled = 0;
            if (cancelF())
                return false;
            Solids given = Solids.Of(input);
            List<int> changed = changed_thin(given, result);
            if (changed == null)
                return true;
            var which = new HashSet<int>(changed);
            MeshRobustRepairPartSamples samples = MeshRobustRepairPartSamples.Take(components(input, given, which.Contains), cancelF);
            int[] before = samples?.Kept(input, cancelF), after = before == null ? null : samples.Kept(result, cancelF);
            if (after == null)
                return false;
            for (int i = 0; i < after.Length; ++i) {
                double margin = MeshRobustRepairPartSamples.Margin * samples.Count[i];
                if (before[i] - after[i] > margin)
                    ++lost;
                else if (after[i] - before[i] > margin)
                    ++filled;
            }
            return true;
        }

        // Is kept at least as near to the input as repaired, by the points in the middle of the thin parts that the repair stage changed? (volumes by component would call a part lost that was joined with
        // the body it touches). False if cancelled
        bool nearer_in_points(DMesh3 input, DMesh3 kept, DMesh3 repaired)
        {
            Solids given = Solids.Of(input);
            var which = new HashSet<int>(changed_thin(given, repaired));
            MeshRobustRepairPartSamples samples = MeshRobustRepairPartSamples.Take(components(input, given, which.Contains), CancelF);
            int[] before = samples?.Kept(input, CancelF), a = before == null ? null : samples.Kept(kept, CancelF), b = a == null ? null : samples.Kept(repaired, CancelF);
            if (b == null)
                return false;
            int byKept = 0, byRepaired = 0;
            for (int i = 0; i < before.Length; ++i) {
                byKept += Math.Abs(a[i] - before[i]);
                byRepaired += Math.Abs(b[i] - before[i]);
            }
            return byKept <= byRepaired;
        }

        // The repaired mesh with all components of the input in these boxes in the place of its own there. A box with an open one is left as it is: what the repair stage made of that would go too. Null if
        // no box is left
        internal static DMesh3 with_parts_as_given(DMesh3 repaired, DMesh3 input, List<AxisAlignedBox3d> boxes)
        {
            Solids given = Solids.Of(input), there = Solids.Of(repaired);
            var from = new HashSet<int>();
            var replaced = new HashSet<int>();
            foreach (AxisAlignedBox3d box in boxes) {
                List<int> own = given.In(box);
                if (own.Exists(c => given.Open[c]))
                    continue;
                from.UnionWith(own);
                replaced.UnionWith(there.In(box));
            }
            if (from.Count == 0)
                return null;
            var mesh = new DMesh3();
            MeshEditor.Append(mesh, components(repaired, there, c => replaced.Contains(c) == false));
            MeshEditor.Append(mesh, components(input, given, from.Contains));
            return mesh;
        }

        static DMesh3 components(DMesh3 mesh, Solids of, Func<int, bool> which)
        {
            var triangles = new List<int>();
            foreach (int t in mesh.TriangleIndices())
                if (which(of.ComponentOf[mesh.GetTriangle(t).a]))
                    triangles.Add(t);
            return new DSubmesh3(mesh, triangles).SubMesh;
        }

        // the components of a mesh: their boxes, the size of their volumes (0: not closed) and their areas
        sealed class Solids
        {
            public List<AxisAlignedBox3d> Boxes;
            public double[] Volumes, Areas;
            public bool[] Open;
            public int[] ComponentOf;       // by vertex
            int axis;           // the one along which the boxes are spread most
            int[] order;        // the components by the start of their boxes along it
            double[] starts;

            public static Solids Of(DMesh3 mesh)
            {
                int[] componentOf;
                var s = new Solids { Boxes = MeshRepairMetrics.ComponentBoxes(mesh, out componentOf) };
                s.ComponentOf = componentOf;
                int n = s.Boxes.Count;
                s.Volumes = new double[n];
                s.Areas = new double[n];
                bool[] open = s.Open = new bool[n];
                foreach (int e in mesh.BoundaryEdgeIndices())
                    open[componentOf[mesh.GetEdgeV(e).a]] = true;
                foreach (int t in mesh.TriangleIndices()) {
                    Index3i tri = mesh.GetTriangle(t);
                    int c = componentOf[tri.a];
                    Vector3d o = s.Boxes[c].Center, p = mesh.GetVertex(tri.a) - o, q = mesh.GetVertex(tri.b) - o, r = mesh.GetVertex(tri.c) - o;
                    s.Volumes[c] += p.Dot(q.Cross(r)) / 6;
                    s.Areas[c] += mesh.GetTriArea(t);
                }
                var minima = AxisAlignedBox3d.Empty;
                for (int c = 0; c < n; ++c) {
                    s.Volumes[c] = open[c] ? 0 : Math.Abs(s.Volumes[c]);
                    minima.Contain(s.Boxes[c].Min);
                }
                Vector3d spread = minima.Diagonal;
                s.axis = spread.x >= spread.y && spread.x >= spread.z ? 0 : spread.y >= spread.z ? 1 : 2;
                s.order = new int[n];
                s.starts = new double[n];
                for (int c = 0; c < n; ++c) {
                    s.order[c] = c;
                    s.starts[c] = s.Boxes[c].Min[s.axis];
                }
                // (equal starts by their number, so that the sum has one order)
                Array.Sort(s.order, (a, b) => s.starts[a] != s.starts[b] ? s.starts[a].CompareTo(s.starts[b]) : a.CompareTo(b));
                Array.Sort(s.starts);       // (only now: the comparison above reads it by component)
                return s;
            }

            // the components whose boxes are in around, in a fixed order
            public List<int> In(AxisAlignedBox3d around)
            {
                int k = Array.BinarySearch(starts, around.Min[axis]);
                if (k < 0)
                    k = ~k;
                while (k > 0 && starts[k - 1] >= around.Min[axis])
                    --k;
                var found = new List<int>();
                for (; k < order.Length && starts[k] <= around.Max[axis]; ++k)
                    if (around.Contains(Boxes[order[k]]))
                        found.Add(order[k]);
                return found;
            }

            // of the closed ones among them
            public double VolumeIn(AxisAlignedBox3d around)
            {
                double volume = 0;
                foreach (int c in In(around))
                    volume += Volumes[c];
                return volume;
            }
        }

        // the exact result with the thin parts of the input that the repaired mesh has not kept, null if it has kept all, or if there is no such result. ofReference: it is that of the input itself
        DMesh3 with_thin_parts_kept(DMesh3 reference, DMesh3 repaired, out bool ofReference)
        {
            ofReference = false;
            if (!(MinVolumeIoU > 0) || CancelF())
                return null;
            List<AxisAlignedBox3d> changed = thin_parts_changed(reference, repaired);
            if (changed == null)
                return null;
            // (an open input has no exact result: there only these parts go back)
            System.Threading.Interlocked.Increment(ref ThinSeen);
            DMesh3 asGiven = reference.CachedIsClosed ? reference : with_parts_as_given(repaired, reference, changed);
            DMesh3 kept = asGiven != null ? resolved_as_given(asGiven, reference) : null;
            // (of a cluster, a very thin part as given can be too thin for the whole: that would cost the repair by clusters)
            if (kept == null || (wholeScene.HasValue && has_degenerate_triangles(kept, wholeScene.Value)))
                return null;
            // (a pin as given can lose more in the exact step than in the repair: its ends are too small for the whole scene)
            if (nearer_in_points(reference, kept, repaired) == false)
                return null;
            System.Threading.Interlocked.Increment(ref ThinTaken);
            ofReference = asGiven == reference;
            return kept;
        }

        // the exact result of the input itself, or of the repaired mesh with its thin parts, or null, with the report of the one before
        internal DMesh3 resolved_as_given(DMesh3 asGiven, DMesh3 reference)
        {
            var before = (MeshRobustRepair)MemberwiseClone();
            DMesh3 res = resolve_exactly(asGiven, reference, false);
            if (res == null) {
                ExactResolveReason = before.ExactResolveReason;
                ExactResolveRounding = before.ExactResolveRounding;
                SeparatedRounding = before.SeparatedRounding;
                raisedResult = before.raisedResult;
                notClosedFrom = before.notClosedFrom;
                RepairVolumeIoU = before.RepairVolumeIoU;
                GenusBefore = before.GenusBefore;
                GenusAfter = before.GenusAfter;
            }
            return res;
        }
    }
}
