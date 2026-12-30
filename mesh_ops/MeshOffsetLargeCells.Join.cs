using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    // Cells around a missing place made small in a finished contour: only the part that this changes is contoured again (MeshOffset.LargerCells, #3201)
    internal partial class LargeCellContour
    {
        // (besides those that are)
        internal void KeepSmall(IEnumerable<Vector3i> cells, int rings)
        {
            var at = new HashSet<Vector3i>(cells);
            if (SmallCells == null) SmallCells = new HashSet<long>[MaxCoarseLevel + 1];
            for (int k = 1; k <= MaxCoarseLevel; ++k) {
                var set = SmallCells[k] = SmallCells[k] ?? new HashSet<long>(EdgeKeyComparer.Instance);
                foreach (Vector3i c in at) {
                    int x0 = Math.Max(0, c.x - rings) >> k, y0 = Math.Max(0, c.y - rings) >> k, z0 = Math.Max(0, c.z - rings) >> k;
                    for (int l = z0; l <= (c.z + rings) >> k; ++l) for (int j = y0; j <= (c.y + rings) >> k; ++j) for (int i = x0; i <= (c.x + rings) >> k; ++i) set.Add(OctreeKey.Pack3(i, j, l));
                }
            }
        }

        // The same with the cells of SmallCells small: only the part that this changes is contoured, and joined to the mesh of first where the two are equal. known: the deviation of the
        // triangles that stay (-1 for the others); changed: the cells that touch the triangles that go. null: the parts do not fit
        internal Stage SmallerStage(Stage first, DMesh3 mesh, SlabAABBTree tree, double d, double h, double near, Vector3d origin, out double[] known, HashSet<Vector3i> changed, Action<string> phase)
        {
            known = null;
            AdaptiveOctree grid = first.Grid;
            grid.Changed = new HashSet<Vector3i>();
            double ad = Math.Abs(d), tauSlab = Math.Min(near, Math.Min(0.5 * h, 0.25 * ad)), maxInside = 0;
            bool tooLarge;
            SettleOctree(grid, tree, d, ad, h, first.Signs, first.Fields, SmallCells, ref maxInside, out tooLarge);
            phase("larger-grid");
            if (CancelF() || tooLarge) return null;
            // a cell next to a changed one gets another vertex; the triangles at those are made again, from a part wide enough to be right there
            HashSet<Vector3i> replaced = Widened(grid.Changed, 1);
            grid.Changed = null;
            for (int attempt = 0; attempt < MaxWider; ++attempt) {
                bool wider;
                Stage stage = JoinedStage(first, replaced, mesh, tree, d, h, tauSlab, origin, out known, changed, phase, out wider);
                if (stage != null || !wider || CancelF()) return stage;
            }
            return null;
        }
        const int MaxWider = 3;

        // the triangles of first with a vertex in the blocks replaced by those of a new contour there. wider: the two did not fit at the seam, and the blocks there are now among them
        Stage JoinedStage(Stage first, HashSet<Vector3i> replaced, DMesh3 mesh, SlabAABBTree tree, double d, double h, double tauSlab, Vector3d origin, out double[] known, HashSet<Vector3i> changed,
            Action<string> phase, out bool wider)
        {
            known = null; wider = false;
            AdaptiveOctree grid = first.Grid;
            double ad = Math.Abs(d);
            HashSet<Vector3i> contoured = Widened(replaced, 3);
            var stage = new Stage { Grid = grid, Signs = first.Signs, Fields = first.Fields };
            List<TriCertMeta> meta;
            DMesh3 part = ContourOctree(mesh, tree, grid, d, ad, h, tauSlab, first.Signs, first.Fields, out meta, out NonManifoldTriangles, out SelfIntersectionFree, contoured);
            phase("larger-contour");
            if (CancelF() || part == null || NonManifoldTriangles > 0 || !SelfIntersectionFree) return null;

            double size = h * (1 << BlockLevel);
            Func<Vector3d, bool> inside = (p) => replaced.Contains(new Vector3i((int)Math.Floor((p.x - origin.x) / size), (int)Math.Floor((p.y - origin.y) / size), (int)Math.Floor((p.z - origin.z) / size)));
            DMesh3 old = first.Mesh;
            var gone = new bool[old.MaxVertexID];
            Action<int> look = (v) => { gone[v] = old.IsVertex(v) && inside(old.GetVertex(v)); };
            if (UseParallel) gParallel.ForIndex(gone.Length, look);
            else for (int v = 0; v < gone.Length; ++v) look(v);
            var joined = new DMesh3();
            joined.ReserveCapacity(old.VertexCount, old.TriangleCount);
            var map = new int[old.MaxVertexID];
            var seam = new Dictionary<Vector3d, int>();
            for (int v = 0; v < map.Length; ++v) map[v] = -1;
            var stays = new List<double>();
            var bad = new HashSet<int>(first.Bad);
            bool allKnown = first.Bad.Count == first.Uncertified;
            stage.Meta = new List<TriCertMeta>();
            foreach (int t in old.TriangleIndices()) {
                Index3i v = old.GetTriangle(t);
                if (gone[v.a] || gone[v.b] || gone[v.c]) {
                    for (int k = 0; k < 3; ++k) if (!gone[v[k]]) seam[old.GetVertex(v[k])] = v[k];
                    AxisAlignedBox3d box = old.GetTriBounds(t);
                    for (int l = At(box.Min.z, origin.z, h); l <= At(box.Max.z, origin.z, h); ++l) for (int j = At(box.Min.y, origin.y, h); j <= At(box.Max.y, origin.y, h); ++j)
                        for (int i = At(box.Min.x, origin.x, h); i <= At(box.Max.x, origin.x, h); ++i) changed.Add(new Vector3i(i, j, l));
                    continue;
                }
                for (int k = 0; k < 3; ++k) if (map[v[k]] < 0) map[v[k]] = joined.AppendVertex(old.GetVertex(v[k]));
                if (joined.AppendTriangle(map[v.a], map[v.b], map[v.c]) < 0) return null;
                stays.Add(allKnown && !bad.Contains(t) ? first.PerTriangle[t] : -1);
                stage.Meta.Add(t < first.Meta.Count ? first.Meta[t] : default(TriCertMeta));
            }
            var ids = new int[part.MaxVertexID];
            for (int v = 0; v < ids.Length; ++v) ids[v] = -1;
            foreach (int t in part.TriangleIndices()) {
                Index3i v = part.GetTriangle(t);
                if (!inside(part.GetVertex(v.a)) && !inside(part.GetVertex(v.b)) && !inside(part.GetVertex(v.c))) continue;
                for (int k = 0; k < 3; ++k) {
                    int o;
                    Vector3d p = part.GetVertex(v[k]);
                    if (ids[v[k]] < 0) ids[v[k]] = seam.TryGetValue(p, out o) && map[o] >= 0 ? map[o] : joined.AppendVertex(p);
                }
                if (joined.AppendTriangle(ids[v.a], ids[v.b], ids[v.c]) < 0) return null;
                stays.Add(-1);
                stage.Meta.Add(t < meta.Count ? meta[t] : default(TriCertMeta));
            }
            stage.Mesh = joined;
            known = stays.ToArray();
            phase("larger-join");
            var open = new HashSet<Vector3i>();
            foreach (int v in joined.VertexIndices()) {
                if (!joined.IsBoundaryVertex(v) && !joined.IsBowtieVertex(v)) continue;
                Vector3d p = joined.GetVertex(v);
                open.Add(new Vector3i(At(p.x, origin.x, size), At(p.y, origin.y, size), At(p.z, origin.z, size)));
            }
            if (open.Count > 0) {
                int before = replaced.Count;
                replaced.UnionWith(Widened(open, 1));
                wider = replaced.Count > before;
                return null;
            }
            // (each of the two crosses nothing in itself, but near the seam they need not be the same)
            HashSet<Vector3i> near2 = Widened(replaced, 1);
            var zone = new DMesh3(MeshComponents.None);
            var zoneIds = new Dictionary<int, int>();
            foreach (int t in joined.TriangleIndices()) {
                if (!Reaches(joined.GetTriBounds(t), near2, origin, size)) continue;
                Index3i v = joined.GetTriangle(t);
                zone.AppendTriangle(MapVert(joined, zone, zoneIds, v.a), MapVert(joined, zone, zoneIds, v.b), MapVert(joined, zone, zoneIds, v.c));
            }
            bool crosses = MeshRepairMetrics.HasSelfIntersections(zone);
            phase("larger-join");
            return crosses ? null : stage;
        }
        static int At(double x, double from, double h) { return (int)Math.Floor((x - from) / h); }

        static bool Reaches(AxisAlignedBox3d box, HashSet<Vector3i> blocks, Vector3d origin, double size)
        {
            for (int l = At(box.Min.z, origin.z, size); l <= At(box.Max.z, origin.z, size); ++l) for (int j = At(box.Min.y, origin.y, size); j <= At(box.Max.y, origin.y, size); ++j)
                for (int i = At(box.Min.x, origin.x, size); i <= At(box.Max.x, origin.x, size); ++i) if (blocks.Contains(new Vector3i(i, j, l))) return true;
            return false;
        }

        static HashSet<Vector3i> Widened(HashSet<Vector3i> blocks, int by)
        {
            var wide = new HashSet<Vector3i>();
            foreach (Vector3i b in blocks) for (int l = -by; l <= by; ++l) for (int j = -by; j <= by; ++j) for (int i = -by; i <= by; ++i) wide.Add(new Vector3i(b.x + i, b.y + j, b.z + l));
            return wide;
        }
    }
}
