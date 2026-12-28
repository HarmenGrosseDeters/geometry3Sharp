using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    // Thin gaps, plates and pins that the repair stage narrowed (#4098). Its cleanups collapse triangles that are small for the whole mesh, and the two sides of a gap of 1e-5 of the model then meet
    // here and there. The volume check does not see that: such a gap is 1e-5 of the solid. So the volume of each thin part is compared with its own.
    // Not where a part of the input is open: the input itself has no exact result then
    public partial class MeshRobustRepair
    {
        /// <summary> a closed component is thin if its thickness (of a slab: 2 V / A) is less than this share of its diagonal </summary>
        internal const double ThinPart = 0.01;

        // whether a thin closed component of the input has not kept its volume in the repaired mesh, to CleanedVolumeChange. Asked of all components in its box, on both sides (one can lie in another)
        internal static int ThinSeen, ThinTaken;    // (measuring branch only)
        internal static bool thin_part_changed(DMesh3 input, DMesh3 repaired)
        {
            Solids given = Solids.Of(input), there = null;
            for (int c = 0; c < given.Boxes.Count; ++c) {
                double diagonal = given.Boxes[c].DiagonalLength;
                if (!(given.Volumes[c] > 0) || !(2 * given.Volumes[c] < ThinPart * diagonal * given.Areas[c]))
                    continue;
                there = there ?? Solids.Of(repaired);
                AxisAlignedBox3d around = given.Boxes[c];
                around.Expand(MeshRobustRepairLostParts.BoxPadding * diagonal);
                if (Math.Abs(there.VolumeIn(around) - given.VolumeIn(around)) > CleanedVolumeChange * given.Volumes[c])
                    return true;
            }
            return false;
        }

        // the components of a mesh: their boxes, the size of their volumes (0: not closed) and their areas
        sealed class Solids
        {
            public List<AxisAlignedBox3d> Boxes;
            public double[] Volumes, Areas;
            int axis;           // the one along which the boxes are spread most
            int[] order;        // the components by the start of their boxes along it
            double[] starts;

            public static Solids Of(DMesh3 mesh)
            {
                int[] componentOf;
                var s = new Solids { Boxes = MeshRepairMetrics.ComponentBoxes(mesh, out componentOf) };
                int n = s.Boxes.Count;
                s.Volumes = new double[n];
                s.Areas = new double[n];
                var open = new bool[n];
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

            // of the closed components whose boxes are in around
            public double VolumeIn(AxisAlignedBox3d around)
            {
                int k = Array.BinarySearch(starts, around.Min[axis]);
                if (k < 0)
                    k = ~k;
                while (k > 0 && starts[k - 1] >= around.Min[axis])
                    --k;
                double volume = 0;
                for (; k < order.Length && starts[k] <= around.Max[axis]; ++k)
                    if (around.Contains(Boxes[order[k]]))
                        volume += Volumes[order[k]];
                return volume;
            }
        }

        // the exact result of the input itself, or null, with the report of the one before
        internal DMesh3 resolved_input(DMesh3 reference)
        {
            var before = (MeshRobustRepair)MemberwiseClone();
            DMesh3 res = resolve_exactly(reference, reference, false);
            if (res == null) {
                ExactResolveReason = before.ExactResolveReason;
                ExactResolveRounding = before.ExactResolveRounding;
                SeparatedRounding = before.SeparatedRounding;
                raisedResult = before.raisedResult;
                RepairVolumeIoU = before.RepairVolumeIoU;
                GenusBefore = before.GenusBefore;
                GenusAfter = before.GenusAfter;
            }
            return res;
        }
    }
}
