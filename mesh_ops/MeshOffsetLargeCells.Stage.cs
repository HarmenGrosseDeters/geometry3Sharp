using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    // One contour on a given grid with cells of several sizes, its certificate and the check for missing surface: an option of MeshOffset puts it in place of its first contour (#3201)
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

        const int MostMadeSmall = 100, RingsMadeSmall = 4;
        internal int ContouredAgain;      // (tests)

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
            // (a few polygons did not fit, eg where two larger cells touch along one edge only: once more with small cells there)
            if (NonManifoldTriangles > 0 && NotManifoldAt.Count <= MostMadeSmall && !CancelF()) {
                KeepSmall(NotManifoldAt.ToArray(), RingsMadeSmall);
                SettleOctree(grid, tree, d, ad, h, signs, fields, SmallCells, ref maxInside, out tooLarge);
                if (CancelF() || tooLarge) return null;
                ++ContouredAgain;
                stage.Mesh = ContourOctree(mesh, tree, grid, d, ad, h, tauSlab, signs, fields, out meta, out NonManifoldTriangles, out SelfIntersectionFree);
            }
            phase("larger-contour");
            stage.Meta = meta;
            // (closed: the proof of the check needs it. With cells above |d| / 2, which MeshOffset refuses, polygons can be missing at thin parts)
            return CancelF() || stage.Mesh == null || stage.Mesh.TriangleCount == 0 || NonManifoldTriangles > 0 || !SelfIntersectionFree || !stage.Mesh.IsClosed() ? null : stage;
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
