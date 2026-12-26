using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    // One contour on a given grid with cells of several sizes, its certificate and the check for missing surface: what MeshOffset.LargerCells puts in place of its first contour (#3201)
    internal partial class LargeCellContour
    {
        internal sealed class Stage
        {
            public DMesh3 Mesh; public AdaptiveOctree Grid; public Dictionary<long, sbyte> Signs; public Dictionary<long, double> Fields;
            public double Deviation; public int Uncertified; public double[] PerTriangle; public List<int> Bad = new List<int>();
            // about as many as with one cell size
            public long TrianglesOfOneSize() { long n = 0; for (int k = 0; k <= Grid.MaxLevel; ++k) n += 2L * Grid.ByLevel[k].Count << (2 * k); return n; }
            public MeshOffset.Cover Cover; public DMesh3 BadMesh; public List<TriCertMeta> Meta;
        }

        // the cells of the grid by those of a grid of one size; above MaxCellShare the larger cells save less than they cost
        internal double CellShare, MaxCellShare = double.MaxValue;

        // null: not on this grid (or cancelled)
        internal Stage ContourStage(DMesh3 mesh, SlabAABBTree tree, double d, double h, Vector3d origin, int nx, int ny, int nz, double tol, double near, Action<string> phase)
        {
            double ad = Math.Abs(d), tauSlab = Math.Min(near, Math.Min(0.5 * h, 0.25 * ad));
            int kStop = MaxCoarseLevel;
            double[] deltas = SlabDeltas(h, near, tauSlab, ref kStop);
            var signs = new Dictionary<long, sbyte>(EdgeKeyComparer.Instance);
            var fields = new Dictionary<long, double>(EdgeKeyComparer.Instance);
            double maxInside; bool nothingKept, tooLarge;
            AdaptiveOctree grid = BuildCertifiedOctree(mesh, tree, d, ad, h, origin, nx, ny, nz, tauSlab, kStop, deltas, signs, fields, out maxInside, out nothingKept, out tooLarge);
            phase("larger-grid");
            if (CancelF() || tooLarge) return null;
            var stage = new Stage { Grid = grid, Signs = signs, Fields = fields };
            long leaves = 0;
            for (int k = 0; k <= grid.MaxLevel; ++k) leaves += grid.ByLevel[k].Count;
            CellShare = 2.0 * leaves / Math.Max(1, stage.TrianglesOfOneSize());
            if (SmallCells == null && CellShare > MaxCellShare) return null;
            List<TriCertMeta> meta;
            stage.Mesh = ContourOctree(mesh, tree, grid, d, ad, h, tauSlab, signs, fields, out meta, out NonManifoldTriangles, out SelfIntersectionFree);
            phase("larger-contour");
            stage.Meta = meta;
            return CancelF() || stage.Mesh == null || stage.Mesh.TriangleCount == 0 || NonManifoldTriangles > 0 || !SelfIntersectionFree ? null : stage;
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

        internal bool CertifyStage(Stage stage, DMesh3 mesh, SlabAABBTree tree, double d, double tol, double near, Action<string> phase, double[] known = null)
        {
            DMesh3 bad;
            double band = near * (1 - 1.0 / 1024);      // (a little below the tolerance, so that the proof of the check has room between the two)
            stage.PerTriangle = new double[stage.Mesh.MaxTriangleID];
            stage.Deviation = CertifyAdaptiveBand(mesh, tree, stage.Mesh, stage.Meta, d, band, band, out stage.Uncertified, out bad, stage.PerTriangle, stage.Bad, known);
            phase("band");
            stage.BadMesh = bad;
            return !CancelF();
        }

        internal bool CheckStage(Stage stage, DMesh3 mesh, SlabAABBTree tree, double d, double h, double near, Action<string> phase)
        {
            double band = near * (1 - 1.0 / 1024);
            bool known = stage.Deviation >= 0 && !double.IsInfinity(stage.Deviation) && (stage.BadMesh == null || stage.BadMesh.TriangleCount == stage.Uncertified);
            var badTree = stage.BadMesh == null ? null : new DMeshAABBTree3(stage.BadMesh, true);
            stage.Cover = MeshOffset.cover_offset(mesh, tree, stage.Mesh, d, h, near, UseParallel, CancelF,
                crossing: !known ? null : (Func<DMeshAABBTree3, MeshOffset.CrossingProof>)((resultTree) => { var c = new MeshOffset.CrossingProof(tree, resultTree, badTree, d, near, band); return c.Usable ? c : null; }));
            phase("missing");
            return !CancelF();
        }
    }
}
