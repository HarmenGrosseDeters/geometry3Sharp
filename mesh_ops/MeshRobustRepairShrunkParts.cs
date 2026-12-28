using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    // MarkLostSurface: separate parts of the input of which the result has only a remnant (#4386). The lengths of the stages go by the largest part, so the triangles of a small part whose cracks are
    // wider than the distance at which corners are joined can be deleted as loose ones, and what is left of it is closed flat. The check for lost parts (MeshRobustRepairLostParts) asks only whether
    // anything of the part is there, and its surface is too small a share of the whole for the other marks
    public partial class MeshRobustRepair
    {
        /// <summary>
        /// MarkLostSurface: the number of separate parts of the input (components whose boxes meet are one part) of which the result has only a remnant, eg a small box beside a far larger body that came
        /// out flat: less than ShrunkPartShare of the part's volume, and of the points in the middle of its walls that are solid in the input. Above 0, ResultLosses has Body. -1 if not measured.
        /// Sheets and open bowls are no such parts, and a part whose box meets another part of the result is not asked
        /// </summary>
        public int PartsShrunk { get; private set; } = -1;
        /// <summary> PartsShrunk: a part of which the result has less than this share counts </summary>
        public const double ShrunkPartShare = 0.75;
        // (a part is asked if at least this share of the points on its surface has solid beside it: of a closed part nearly all have)
        internal const double SolidPartShare = 0.9;

        // After everything that asks ResultLosses for a decision: it only describes the result. A cancel ends the mark only
        void mark_shrunk_parts(DMesh3 given)
        {
            PartsShrunk = shrunk_parts(given, Mesh, CancelF);
            if (PartsShrunk > 0)
                ResultLosses |= Losses.Body;
            end_phase("shrunk_parts");
        }

        /// <summary> PartsShrunk; -1 if cancelled </summary>
        internal static int shrunk_parts(DMesh3 given, DMesh3 result, Func<bool> cancelF)
        {
            List<MeshRobustRepairLostParts.Part> parts = MeshRobustRepairLostParts.Parts(given);
            if (parts == null || result.TriangleCount == 0)
                return 0;
            List<AxisAlignedBox3d> boxes = MeshRepairMetrics.ComponentBoxes(result, out int[] componentOf);
            var triangles = new List<int>[boxes.Count];
            foreach (int t in result.TriangleIndices()) {
                int c = componentOf[result.GetTriangle(t).a];
                (triangles[c] = triangles[c] ?? new List<int>()).Add(t);
            }
            int shrunk = 0;
            foreach (KeyValuePair<AxisAlignedBox3d, List<int>> part in nested_parts(parts)) {
                if (cancelF())
                    return -1;
                double pad = MeshRobustRepairLostParts.BoxPadding * MeshRobustRepairLostParts.diagonal(part.Key);
                var around = new AxisAlignedBox3d(part.Key.Min - pad * Vector3d.One, part.Key.Max + pad * Vector3d.One);
                List<int> own = components_in(around, boxes);
                if (own == null)
                    continue;
                // (the file can have the part inside out, the result has not)
                double volume = Math.Abs(volume_about(given, part.Value, part.Key.Center)), left = 0;
                foreach (int c in own)
                    left += volume_about(result, triangles[c], part.Key.Center);
                if (left < ShrunkPartShare * volume && lacks_solid(given, part.Value, result, own.SelectMany(c => triangles[c]), part.Key.Center, cancelF))
                    ++shrunk;
            }
            return cancelF() ? -1 : shrunk;
        }

        // The volume alone can be wrong: bodies that overlap count twice in the file and once in the result, and a surface with a hole has a volume too
        static bool lacks_solid(DMesh3 given, List<int> part, DMesh3 result, IEnumerable<int> remnant, Vector3d center, Func<bool> cancelF)
        {
            MeshRobustRepairPartSamples samples = MeshRobustRepairPartSamples.Take(about(given, part, center), cancelF);
            int points = samples == null ? 0 : samples.Count.Sum();
            if (points == 0 || points < SolidPartShare * samples.Asked)
                return false;
            int[] kept = samples.Kept(about(result, remnant, center), cancelF);
            return kept != null && kept.Sum() < ShrunkPartShare * points;
        }

        // these triangles, moved to the origin (the sample points start 1e-9 of the part beside its surface, which far from the origin is below the resolution of the coordinates)
        static DMesh3 about(DMesh3 mesh, IEnumerable<int> triangles, Vector3d center)
        {
            DMesh3 m = new DSubmesh3(mesh, triangles).SubMesh;
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, m.GetVertex(v) - center);
            return m;
        }

        // The parts whose boxes meet as one: the box and the triangles. The walls of a hollow space in a box of loose triangles are a part of their own, as they meet none of its sides
        static List<KeyValuePair<AxisAlignedBox3d, List<int>>> nested_parts(List<MeshRobustRepairLostParts.Part> parts)
        {
            List<KeyValuePair<AxisAlignedBox3d, List<int>>> made = parts.ConvertAll(p => new KeyValuePair<AxisAlignedBox3d, List<int>>(p.Bounds, p.Triangles));
            while (true) {
                int[] group = MeshRobustRepairSolidifyGuard.group(made.ConvertAll(p => p.Key), MeshRobustRepairLostParts.BoxPadding, out int count, MeshRepairMetrics.MaxPartPairs);
                if (group == null || count == made.Count)
                    return made;
                var joined = new Dictionary<int, KeyValuePair<AxisAlignedBox3d, List<int>>>();
                var order = new List<int>();
                for (int i = 0; i < made.Count; ++i) {
                    if (joined.TryGetValue(group[i], out var to) == false) {
                        order.Add(group[i]);
                        to = new KeyValuePair<AxisAlignedBox3d, List<int>>(AxisAlignedBox3d.Empty, new List<int>());
                    }
                    AxisAlignedBox3d box = to.Key;
                    box.Contain(made[i].Key);
                    to.Value.AddRange(made[i].Value);
                    joined[group[i]] = new KeyValuePair<AxisAlignedBox3d, List<int>>(box, to.Value);
                }
                made = order.ConvertAll(g => joined[g]);
            }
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
