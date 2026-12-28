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

        /// <summary> in the completion each part must have at least this share of its points in the result, else the refusal stays </summary>
        internal const double AllPartsKept = 0.97;
        /// <summary> walls thinner than this, by the diagonal of the part, are asked for only where it has few others (the two copies of a part that is stored twice), and a gap is no hollow space </summary>
        internal const double ThinWall = 0.02;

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
                double volume = Math.Abs(volume_about(given, ids, part.Key.Center)), left = 0;      // (the file can have the part inside out, the result has not)
                foreach (int c in own)
                    left += volume_about(Mesh, triangles[c], part.Key.Center);
                if (!(left < FlatPartVolume * volume))
                    continue;
                DMesh3 piece = new DSubmesh3(given, ids).SubMesh, remnant = null;
                if (own.Count > 0)
                    remnant = new DSubmesh3(Mesh, own.SelectMany(c => triangles[c])).SubMesh;
                DMesh3 solid = solid_of_flat_part(piece, remnant, part.Key.Center, diagonal, MeshRepairMetrics.TriangleBounds(given));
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
                MeshEditor.AppendKeepingNormals(whole, solid);
            if (CancelF() || not_clean_reason(whole, CheckSelfIntersections) != "")
                return;
            // (the completion turns a refusal into a success: only with every part there. Else one that the refusal did not name would be missing without a mark)
            if (missing && keeps_all_parts(parts, given, whole) == false)
                return;
            Mesh = new DMesh3(whole, true);
            LostPartsPutBack += solids.Count;
        }

        // whether result is solid at most points in the middle of the walls of each part of given (of a part without a solid, eg a sheet, there are none; of one that is stored twice with different
        // cracks, some are between the two), has no hollow space of a part filled, and no solid inside another; false if cancelled
        internal bool keeps_all_parts(List<MeshRobustRepairLostParts.Part> parts, DMesh3 given, DMesh3 result)
        {
            int[] componentOf;
            List<AxisAlignedBox3d> boxes = MeshRepairMetrics.ComponentBoxes(result, out componentOf);
            var triangles = new List<int>[boxes.Count];
            foreach (int t in result.TriangleIndices()) {
                int c = componentOf[result.GetTriangle(t).a];
                (triangles[c] = triangles[c] ?? new List<int>()).Add(t);
            }
            foreach (KeyValuePair<AxisAlignedBox3d, List<int>> part in nested_parts(parts)) {
                List<int> ids = part.Value.FindAll(given.IsTriangle);
                if (ids.Count == 0)
                    continue;
                DMesh3 piece = about(new DSubmesh3(given, ids).SubMesh, part.Key.Center);
                MeshRobustRepairPartSamples samples = MeshRobustRepairPartSamples.Take(piece, CancelF);
                AxisAlignedBox3d around = padded(part.Key);
                var near = new List<int>();
                for (int c = 0; c < boxes.Count; ++c)
                    if (triangles[c] != null && boxes[c].Intersects(around))
                        near.AddRange(triangles[c]);
                DMesh3 there = about(new DSubmesh3(result, near).SubMesh, part.Key.Center);
                if (samples == null || samples.AllKept(there, AllPartsKept, ThinWall, CancelF) == false)
                    return false;
                double diagonal = MeshRobustRepairLostParts.diagonal(part.Key);
                if (fills_space(piece, there, diagonal) || solid_in_solid(there, diagonal))
                    return false;
            }
            return true;
        }

        // Whether a component of the result lies in the solid of another: outside its sides is solid then, but for those that lie against the inside of the other. A body that touches another has that at
        // some sides too: more than a third of the area counts. Asked at up to 256 triangles of each
        static bool solid_in_solid(DMesh3 result, double diagonal)
        {
            int[] componentOf;
            var triangles = new List<int>[MeshRepairMetrics.ComponentBoxes(result, out componentOf).Count];
            foreach (int t in result.TriangleIndices()) {
                int c = componentOf[result.GetTriangle(t).a];
                (triangles[c] = triangles[c] ?? new List<int>()).Add(t);
            }
            var tree = new DMeshAABBTree3(result, true);
            return Array.Exists(triangles, ids => {
                int asked = Math.Min(256, ids.Count);
                double inside = 0, area = 0;
                for (int k = 0; k < asked; ++k) {
                    int t = ids[(int)((long)k * ids.Count / asked)];
                    double a = result.GetTriArea(t);
                    area += a;
                    if (Math.Abs(tree.WindingNumber(result.GetTriCentroid(t) + 1e-7 * diagonal * result.GetTriNormal(t))) > 0.5)
                        inside += a;
                }
                return 3 * inside > area;
            });
        }

        // Whether result is solid in the middle between walls of the part that face each other across empty space (more than 2 % of its size apart: not in a crack or between parts that touch).
        // Asked beside up to MeshRobustRepairPartSamples.MaxPerPart triangles; true if cancelled
        bool fills_space(DMesh3 part, DMesh3 result, double diagonal)
        {
            var tree = new DMeshAABBTree3(part, true);
            var resultTree = new DMeshAABBTree3(result, true);
            int[] ids = part.TriangleIndices().ToArray();
            int asked = Math.Min(ids.Length, MeshRobustRepairPartSamples.MaxPerPart), free = 0, filled = 0;
            for (int k = 0; k < asked; ++k) {
                if (CancelF())
                    return true;
                int t = ids[(int)((long)k * ids.Length / asked)];
                Vector3d normal = part.GetTriNormal(t), from = part.GetTriCentroid(t);
                if (!(normal.LengthSquared > 0.5))
                    continue;
                for (int side = -1; side <= 1; side += 2) {
                    var ray = new Ray3d(from + 1e-9 * diagonal * side * normal, side * normal, true);
                    int hit = tree.FindNearestHitTriangle(ray);
                    if (hit == DMesh3.InvalidID)
                        continue;
                    var cross = new IntrRay3Triangle3(ray, new Triangle3d(part.GetTriVertex(hit, 0), part.GetTriVertex(hit, 1), part.GetTriVertex(hit, 2)));
                    if (cross.Find() == false || !(cross.RayParameter > ThinWall * diagonal))
                        continue;
                    Vector3d middle = ray.PointAt(0.5 * cross.RayParameter);
                    if (Math.Abs(tree.WindingNumber(middle)) > 0.1)
                        continue;
                    ++free;
                    if (Math.Abs(resultTree.WindingNumber(middle)) > 0.5)
                        ++filled;
                }
            }
            return filled > (1 - FlatPartRepaired) * free;
        }

        // The parts whose boxes meet as one: the box and the triangles. The walls of a hollow space in a box of loose triangles are a part of their own, as they meet none of its sides, but
        // without them it would come back filled
        internal static List<KeyValuePair<AxisAlignedBox3d, List<int>>> nested_parts(List<MeshRobustRepairLostParts.Part> parts)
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
        DMesh3 solid_of_flat_part(DMesh3 piece, DMesh3 remnant, Vector3d center, double diagonal, AxisAlignedBox3d scene)
        {
            MeshRobustRepairPartSamples samples = MeshRobustRepairPartSamples.Take(about(piece, center), CancelF);
            int points = sum(samples?.Count);
            // (a sheet has no solid, and a bowl only a part of one)
            if (points == 0 || points < FlatPartRepaired * samples.Asked || CancelF())
                return null;
            if (remnant != null && (sum(samples.Kept(about(remnant, center), CancelF)) >= FlatPartKept * points || CancelF()))
                return null;
            DMesh3 solid = separate_solid(piece, scene, diagonal);
            if (solid == null || CancelF())
                return null;
            CompletionTestHook?.Invoke("flat", solid);
            return sum(samples.Kept(about(solid, center), CancelF)) >= FlatPartRepaired * points && CancelF() == false ? solid : null;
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
