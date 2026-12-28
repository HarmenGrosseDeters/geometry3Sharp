using System;
using System.Collections.Generic;

namespace g3
{
    // Parts that the rounding of the coordinates alone puts on the wrong side of the surface (#3463, docs/internal/design/SAFE_ROUNDING.md section 9.6). A closed part
    // thinner than the unit in the last place, right beside the surface, can end up on its other side, or turned over, although no triangles meet and none is
    // degenerate: the repair finds nothing to do, and the result overlaps itself. The coordinates cannot hold such a part, so it is removed.
    public partial class MeshRoundingRepair
    {
        /// <summary>
        /// the mesh is the rounded boundary of a solid (each solid part lies outside of the others, each hollow space inside of one): a closed part that is
        /// not where it belongs, and thinner than ResolutionUlps units in the last place, is removed. Only where the mesh is closed
        /// </summary>
        internal bool RemoveMisplacedParts;

        // for tests: Apply without that step on this thread
        [ThreadStatic] internal static bool KeepMisplacedPartsOnThisThread;

        // called with no intersecting pair and no crossed contact left. Returns the number of triangles removed
        int remove_misplaced_parts()
        {
            // (an edit can separate a part from its component)
            if ((maxLengthC.Length < 2 && touched.Count == 0) || Mesh.IsClosed() == false)
                return 0;
            List<int[]> thin = null;
            List<RemovedComponentInfo> infos = null;
            foreach (List<int> comp in components_unless_clearly_kept()) {
                if (comp == null || lastClearlyKept)
                    continue;
                RemovedComponentInfo info = below_resolution(comp);
                if (info == null)
                    continue;
                (thin ?? (thin = new List<int[]>())).Add(comp.ToArray());
                (infos ?? (infos = new List<RemovedComponentInfo>())).Add(info);
            }
            if (thin == null)
                return 0;
            // (nothing to repair was found: no tree was built)
            if (tree == null)
                rebuild_tree();
            // (each one judged against all the others: without the ones that go, the winding number at another one is nearer to 0 or 1, but the
            // answer is the same)
            var remove = new List<int[]>();
            var removeInfos = new List<RemovedComponentInfo>();
            int triangles = 0;
            for (int i = 0; i < thin.Count; ++i)
                if (is_misplaced(thin[i], null)) {
                    remove.Add(thin[i]);
                    removeInfos.Add(infos[i]);
                    triangles += thin[i].Length;
                }
            // (never all of the mesh)
            if (triangles == 0 || triangles == Mesh.TriangleCount)
                return 0;
            return remove_components(remove, removeInfos);
        }

        // what is reported of a component if it is thinner than ResolutionUlps units in the last place, else null
        RemovedComponentInfo below_resolution(List<int> comp)
        {
            RemovedComponentInfo info = info_of(comp, RemovalReasons.WrongSide, out double largest, out double tripleNorms);
            return numerically_zero_volume(Mesh, comp, info.Volume, info.Area, largest, tripleNorms, ResolutionUlps) ? info : null;
        }

        RemovedComponentInfo info_of(IReadOnlyList<int> comp, RemovalReasons reason, out double largest, out double tripleNorms)
        {
            double area = 0, volume = 0;
            largest = tripleNorms = 0;
            AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
            Vector3d o = Mesh.GetVertex(Mesh.GetTriangle(comp[0]).a);
            foreach (int t in comp) {
                Index3i tv = Mesh.GetTriangle(t);
                Vector3d a = Mesh.GetVertex(tv.a), b = Mesh.GetVertex(tv.b), c = Mesh.GetVertex(tv.c);
                bounds.Contain(a); bounds.Contain(b); bounds.Contain(c);
                area += 0.5 * (b - a).Cross(c - a).Length;
                volume += (a - o).Dot((b - o).Cross(c - o)) / 6;
                tripleNorms += (a - o).Length * (b - o).Length * (c - o).Length;
                largest = Math.Max(largest, Math.Max(a.MaxAbs, Math.Max(b.MaxAbs, c.MaxAbs)));
            }
            return removed_info(comp.Count, area, volume, largest, bounds, reason);
        }

        // a solid part (positive volume) belongs where the winding number of the rest is 0 or less, a hollow space where it is 1 or more: is no corner
        // there, and one certainly elsewhere? A corner on the surface tells nothing; if all lie there, the middles of the triangles are asked.
        // The rest: without the triangles of gone, if there are any
        bool is_misplaced(int[] tris, HashSet<int> gone)
        {
            int sign = gs.MeshPostRepairCleanup.volume_sign(Mesh, tris);
            if (sign == 0)
                return false;
            int n;
            bool known = false;
            var own = new HashSet<int>(tris);
            var seen = new HashSet<int>();
            foreach (int t in tris) {
                Index3i tv = Mesh.GetTriangle(t);
                for (int k = 0; k < 3; ++k)
                    if (seen.Add(tv[k]) && winding_without(own, gone, Mesh.GetVertex(tv[k]), out n)) {
                        if (sign > 0 ? n <= 0 : n > 0)
                            return false;
                        known = true;
                    }
            }
            if (known)
                return true;
            foreach (int t in tris)
                if (winding_without(own, gone, Mesh.GetTriCentroid(t), out n)) {
                    if (sign > 0 ? n <= 0 : n > 0)
                        return false;
                    known = true;
                }
            return known;
        }

        // the winding number at p of all triangles but those of own and gone. False if p may lie on one of them
        bool winding_without(HashSet<int> own, HashSet<int> gone, Vector3d p, out int winding)
        {
            var above = new AxisAlignedBox3d(p);
            above.Max.z = double.MaxValue;
            near_stored(above);
            winding = 0;
            foreach (int t in sweptNear) {
                Index3i tv = Mesh.GetTriangle(t);
                if (own.Contains(t) == false && (gone == null || gone.Contains(t) == false) && AddCrossing(p, Mesh.GetVertex(tv.a), Mesh.GetVertex(tv.b), Mesh.GetVertex(tv.c), ref winding) == false)
                    return false;
            }
            return true;
        }
    }
}
