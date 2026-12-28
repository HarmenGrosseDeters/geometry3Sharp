using System;
using System.Collections.Generic;

namespace g3
{
    // What lay inside of a part that remove_tiny_components removes (#3609, docs/internal/design/SAFE_ROUNDING.md section 9.7): without the outer wall of a thin hollow
    // solid the wall of its hollow space bounds nothing and is an inside-out part, although it was in the right place and no edit came near it.
    public partial class MeshRoundingRepair
    {
        // for tests: remove_tiny_components without that step on this thread
        [ThreadStatic] internal static bool KeepEnclosedPartsOnThisThread;

        // adds the closed components that are in the right place now, and on the wrong side without those of remove. One after the other, the largest
        // volume first: what lies inside of it can be right again without it (a solid in the hollow space of a removed plate). The boxes only save time.
        // (called where the repair found something, so the tree is built)
        void add_enclosed_parts(List<int[]> remove, List<RemovedComponentInfo> infos)
        {
            if (KeepEnclosedPartsOnThisThread || remove.Count == 0 || Mesh.IsClosed() == false)
                return;
            var gone = new HashSet<int>();
            var boxes = new List<AxisAlignedBox3d>();
            AxisAlignedBox3d all = AxisAlignedBox3d.Empty;
            foreach (int[] comp in remove) {
                gone.UnionWith(comp);
                AxisAlignedBox3d box = box_of(comp);
                boxes.Add(box);
                all.Contain(box);
            }
            List<int[]> inside = null;
            for (int c = 0; c + 1 < lastCompStart.Length; ++c) {
                int first = lastCompStart[c], count = lastCompStart[c + 1] - first;
                if (gone.Contains(lastCompTris[first]) || lies_in(all, first, count) == false || boxes.Exists(b => lies_in(b, first, count)) == false)
                    continue;
                var tris = new int[count];
                Array.Copy(lastCompTris, first, tris, 0, count);
                (inside ?? (inside = new List<int[]>())).Add(tris);
            }
            if (inside == null)
                return;
            var found = new List<RemovedComponentInfo>();
            foreach (int[] tris in inside)
                found.Add(info_of(tris, RemovalReasons.EnclosingPartRemoved, out _, out _));
            // (stable: components of equal volume in their order)
            var order = new int[inside.Count];
            for (int i = 0; i < order.Length; ++i)
                order[i] = i;
            Array.Sort(order, (i, j) => {
                int byVolume = Math.Abs(found[j].Volume).CompareTo(Math.Abs(found[i].Volume));
                return byVolume != 0 ? byVolume : i.CompareTo(j);
            });
            foreach (int i in order)
                if (is_misplaced(inside[i], gone) && is_misplaced(inside[i], null) == false) {
                    remove.Add(inside[i]);
                    infos.Add(found[i]);
                    gone.UnionWith(inside[i]);
                }
        }

        AxisAlignedBox3d box_of(int[] tris)
        {
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            foreach (int t in tris) {
                Index3i tv = Mesh.GetTriangle(t);
                box.Contain(Mesh.GetVertex(tv.a)); box.Contain(Mesh.GetVertex(tv.b)); box.Contain(Mesh.GetVertex(tv.c));
            }
            return box;
        }

        // whether the component (count triangles of lastCompTris from first) lies in the box: most end at their first corner
        bool lies_in(AxisAlignedBox3d box, int first, int count)
        {
            for (int k = first; k < first + count; ++k) {
                Index3i tv = Mesh.GetTriangle(lastCompTris[k]);
                if (box.Contains(Mesh.GetVertex(tv.a)) == false || box.Contains(Mesh.GetVertex(tv.b)) == false || box.Contains(Mesh.GetVertex(tv.c)) == false)
                    return false;
            }
            return true;
        }
    }
}
