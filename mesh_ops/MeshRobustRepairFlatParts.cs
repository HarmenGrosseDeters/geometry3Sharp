using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    // Separate parts of the input of which the result has only a flat remnant (#4386). The lengths of the stages go by the largest part, so the triangles of a small part whose cracks are wider than
    // the distance at which corners are joined are deleted as loose ones, and what is left of it is closed flat. The check for lost parts (MeshRobustRepairLostParts) asks only whether anything of the
    // part is there. Such a part is repaired by itself, with lengths that go by its own size, and takes the place of the remnant
    public partial class MeshRobustRepair
    {
        /// <summary> a part is looked at if the result has less than this share of its volume </summary>
        internal const double FlatPartVolume = 0.5;
        /// <summary> and replaced if the result has less than this share of the points in the middle of its walls (MeshRobustRepairPartSamples) </summary>
        internal const double FlatPartKept = 0.5;
        /// <summary> by a repaired one that has at least this share of them </summary>
        internal const double FlatPartRepaired = 0.9;
        /// <summary> and whose volume differs from that of the part at most by this factor (a part with a wide opening is no solid of its own, and one stored twice is not judged) </summary>
        internal const double FlatPartVolumeFactor = 1.25;

        /// <summary> (tests) Apply() without this step </summary>
        internal bool NoFlatPartsReplaced;

        // Mesh with the parts of given in the place of their flat remnants; the same mesh if there are none, or if the whole would not be clean. missing: also parts of which nothing is left
        // (in the completion: put_back_lost_parts takes loose triangles beside cracks for a sheet, as their open edges are long)
        void replace_flat_parts(List<MeshRobustRepairLostParts.Part> parts, DMesh3 given, bool missing)
        {
            if (Mesh.TriangleCount == 0)
                return;
            int[] componentOf;
            List<AxisAlignedBox3d> boxes = MeshRepairMetrics.ComponentBoxes(Mesh, out componentOf);
            var triangles = new List<int>[boxes.Count];
            foreach (int t in Mesh.TriangleIndices()) {
                int c = componentOf[Mesh.GetTriangle(t).a];
                (triangles[c] = triangles[c] ?? new List<int>()).Add(t);
            }
            var remnants = new List<int>();
            var solids = new List<DMesh3>();
            foreach (KeyValuePair<AxisAlignedBox3d, List<int>> part in nested_parts(parts)) {
                if (CancelF())
                    return;
                double diagonal = MeshRobustRepairLostParts.diagonal(part.Key);
                AxisAlignedBox3d around = padded(part.Key);
                // (what is not in the box of the part alone is no remnant of it)
                List<int> own = components_in(around, boxes), ids = part.Value.FindAll(given.IsTriangle);
                if (own == null || (own.Count == 0 && missing == false))
                    continue;
                double volume = Math.Abs(volume_about(given, ids, part.Key.Center)), left = 0;
                foreach (int c in own)
                    left += volume_about(Mesh, triangles[c], part.Key.Center);
                if (!(Math.Abs(left) < FlatPartVolume * volume))
                    continue;
                DMesh3 piece = new DSubmesh3(given, ids).SubMesh, remnant = null;
                if (own.Count > 0)
                    remnant = new DSubmesh3(Mesh, own.SelectMany(c => triangles[c])).SubMesh;
                DMesh3 solid = solid_of_flat_part(piece, remnant, part.Key.Center, diagonal, volume, MeshRepairMetrics.TriangleBounds(given));
                if (solid == null || around.Contains(MeshRepairMetrics.TriangleBounds(solid)) == false)
                    continue;
                solids.Add(solid);
                foreach (int c in own)
                    remnants.AddRange(triangles[c]);
            }
            if (solids.Count == 0)
                return;
            var whole = new DMesh3(Mesh);
            foreach (int t in remnants)
                whole.RemoveTriangle(t);
            foreach (DMesh3 solid in solids)
                MeshEditor.Append(whole, solid);
            if (CancelF() || not_clean_reason(whole, CheckSelfIntersections) != "")
                return;
            Mesh = new DMesh3(whole, true);
            LostPartsPutBack += solids.Count;
        }

        // The parts whose boxes meet as one: the box and the triangles. The walls of a hollow space in a box of loose triangles are a part of their own, as they meet none of its sides, but
        // without them it would come back filled
        static List<KeyValuePair<AxisAlignedBox3d, List<int>>> nested_parts(List<MeshRobustRepairLostParts.Part> parts)
        {
            var bounds = parts.ConvertAll(p => p.Bounds);
            var triangles = parts.ConvertAll(p => p.Triangles);
            for (bool joined = true; joined;) {
                int count;
                int[] group = MeshRobustRepairSolidifyGuard.group(bounds, MeshRobustRepairLostParts.BoxPadding, out count, MeshRepairMetrics.MaxPartPairs);
                joined = group != null && count < bounds.Count;
                if (joined == false)
                    break;
                var to = new Dictionary<int, int>();
                var b = new List<AxisAlignedBox3d>();
                var t = new List<List<int>>();
                for (int i = 0; i < bounds.Count; ++i) {
                    int k;
                    if (to.TryGetValue(group[i], out k) == false) {
                        to[group[i]] = k = b.Count;
                        b.Add(AxisAlignedBox3d.Empty);
                        t.Add(new List<int>());
                    }
                    AxisAlignedBox3d box = b[k];
                    box.Contain(bounds[i]);
                    b[k] = box;
                    t[k].AddRange(triangles[i]);
                }
                bounds = b;
                triangles = t;
            }
            var made = new List<KeyValuePair<AxisAlignedBox3d, List<int>>>();
            for (int i = 0; i < bounds.Count; ++i)
                made.Add(new KeyValuePair<AxisAlignedBox3d, List<int>>(bounds[i], triangles[i]));
            return made;
        }

        // the part repaired by itself, or null if the remnant has most of its solid, or the repaired one does not
        DMesh3 solid_of_flat_part(DMesh3 piece, DMesh3 remnant, Vector3d center, double diagonal, double volume, AxisAlignedBox3d scene)
        {
            MeshRobustRepairPartSamples samples = MeshRobustRepairPartSamples.Take(about(piece, center), CancelF);
            int points = sum(samples?.Count);
            // (a sheet has no solid, and a bowl only a part of one)
            if (points == 0 || points < FlatPartRepaired * samples.Asked || CancelF())
                return null;
            if (remnant != null && (sum(samples.Kept(about(remnant, center), CancelF)) >= FlatPartKept * points || CancelF()))
                return null;
            DMesh3 solid = separate_solid(piece, scene, diagonal);
            if (solid == null || CancelF() || sum(samples.Kept(about(solid, center), CancelF)) < FlatPartRepaired * points)
                return null;
            double made = volume_about(solid, solid.TriangleIndices(), center);
            return made <= FlatPartVolumeFactor * volume && volume <= FlatPartVolumeFactor * made ? solid : null;
        }

        // (the sample points start 1e-9 of the part beside its surface, which far from the origin is below the resolution of the coordinates)
        static DMesh3 about(DMesh3 mesh, Vector3d center)
        {
            var m = new DMesh3(mesh);
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, m.GetVertex(v) - center);
            return m;
        }

        static int sum(int[] counts)
        {
            int n = 0;
            foreach (int c in counts ?? new int[0])
                n += c;
            return n;
        }

        static AxisAlignedBox3d padded(AxisAlignedBox3d box)
        {
            double pad = MeshRobustRepairLostParts.BoxPadding * MeshRobustRepairLostParts.diagonal(box);
            return new AxisAlignedBox3d(box.Min - pad * Vector3d.One, box.Max + pad * Vector3d.One);
        }

        // the components inside of the box; null if one crosses its side
        static List<int> components_in(AxisAlignedBox3d around, List<AxisAlignedBox3d> boxes)
        {
            var own = new List<int>();
            for (int c = 0; c < boxes.Count; ++c) {
                if (around.Contains(boxes[c]))
                    own.Add(c);
                else if (around.Intersects(boxes[c]))
                    return null;
            }
            return own;
        }

        // (about a point of the part: far from the origin the products of the coordinates lose the volume)
        static double volume_about(DMesh3 mesh, IEnumerable<int> triangles, Vector3d o)
        {
            double sum = 0;
            foreach (int t in triangles)
                sum += (mesh.GetTriVertex(t, 0) - o).Dot((mesh.GetTriVertex(t, 1) - o).Cross(mesh.GetTriVertex(t, 2) - o));
            return sum / 6;
        }
    }
}
