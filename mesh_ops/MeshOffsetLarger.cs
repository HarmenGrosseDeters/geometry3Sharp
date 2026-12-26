using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    // The first contour with larger cells where the offset surface is nearly flat (#3201)
    public partial class MeshOffset
    {
        /// <summary> Larger cells (up to four times the size) where the offset surface is nearly flat, so fewer triangles and less time; the certificate, the check for missing surface and its
        /// repair are the same. Where the larger cells do not work the whole grid is used as without them. Off by default </summary>
        public bool LargerCells = false;
        /// <summary> the result comes from the grid with larger cells </summary>
        public bool UsedLargerCells { get; private set; }
        internal string LargerReason = "";      // why not
        internal string LargerTimes = "";
        bool largerPath;
        const int SmallRings = 10;              // cells around a missing place that stay small: the refined ones grow by a few, and the join needs LocalContoured more

        // false: nothing is decided, the grid of one cell size is used
        bool attempt_larger(DMesh3 mesh, MeshOffsetAdaptivePrototype.SlabAABBTree tree, double d, double h, Vector3d origin, double nxd, double nyd, double nzd, Vector3d refPt, bool recentred,
            double size, double sInv, Action<string> phase)
        {
            LargerReason = "";
            if (gridAttempt > 0) { LargerReason = "way back"; return false; }
            if (tree == null || !(Math.Max(nxd, Math.Max(nyd, nzd)) <= Math.Min(SparseMaxAxis, MeshOffsetAdaptivePrototype.OctreeKey.MaxAxis))) { LargerReason = "grid"; return false; }
            int nx = (int)nxd, ny = (int)nyd, nz = (int)nzd;
            double ad = Math.Abs(d), tol = BandTolerance > 0 ? Math.Min(BandTolerance / sInv, double.MaxValue) : 0.5 * h, wayBack = 0;
            if (recentred) {      // (as below)
                double m = Math.Max(Math.Abs(refPt.x), Math.Max(Math.Abs(refPt.y), Math.Abs(refPt.z))) + 2 * size + ad;
                wayBack = Math.Sqrt(3) * Pow2(Exponent(m) - 52);
            }
            double near = Math.Max(0.5 * tol, tol - wayBack);
            var maker = new MeshOffsetAdaptivePrototype(mesh, d) { UseParallel = UseParallel, CancelF = CancelF, MaxStoredNodes = MaxStoredNodes, MaxBandSplitDepth = MaxBandSplitDepth };
            var stage = maker.ContourStage(mesh, tree, d, h, origin, nx, ny, nz, tol, near, phase);
            LargerTimes = string.Join(" ", maker.PhaseMilliseconds.Select(k => k.Key + " " + k.Value));
            if (stage == null) { LargerReason = "contour"; return false; }
            if (!maker.CertifyStage(stage, mesh, tree, d, tol, near, phase)) return false;
            if (RefineUncertified && !suppressRefine && stage.Uncertified > 0) { LargerReason = "uncertified"; return false; }      // (its repair needs the grid of one size)
            bool check = CheckMissingSurface;
            if (check && !maker.CheckStage(stage, mesh, tree, d, h, near, phase)) return false;

            DMesh3 result = stage.Mesh; double dev = stage.Deviation; int unc = stage.Uncertified; Cover cover = stage.Cover, first = cover;
            NonManifoldTriangles = 0; SelfIntersectionFree = true; UsedSparseGrid = true; missingRefineCells = 0; missingWork = new_missing_work();
            largerPath = true;
            try {
                if (check && RepairsMissing && !suppressRefine && !suppressMissing && cover.Bound > near) {
                    maker.KeepSmall(cover.Missing.Concat(cover.Open).Select(y => cell_at(y, origin, h)), SmallRings);
                    stage = maker.ContourStage(mesh, tree, d, h, origin, nx, ny, nz, tol, near, phase);
                    LargerTimes += " | " + string.Join(" ", maker.PhaseMilliseconds.Select(k => k.Key + " " + k.Value));
                    if (stage == null) { LargerReason = "contour with small cells"; return false; }
                    if (!maker.CertifyStage(stage, mesh, tree, d, tol, near, phase) || !maker.CheckStage(stage, mesh, tree, d, h, near, phase)) return false;
                    result = stage.Mesh; dev = stage.Deviation; unc = stage.Uncertified; cover = first = stage.Cover;
                    double cap = ad + 2 * h;
                    Func<Vector3i, double> value = values_on_demand(tree, d, cap, origin, h, nx, ny, nz);
                    var contour = contour_on_grid(tree, d, cap, origin, h, nx, ny, nz);
                    var local = new LocalBase { Coarse = result, CoarseBad = stage.Bad, CoarseDev = stage.PerTriangle, CoarseFree = true, OnlyPart = true, Cells = maker.SmallCrossed(stage),
                        Contour = (part) => contour(h, value, 1, part) };
                    List<Vector3i> region = null;
                    repair_missing(null, local, value, origin, h, contour, tree, mesh, d, h, tol, near, ref result, ref cover, ref region, ref dev, ref unc);
                    if (RefineRejectReason == "seam") { LargerReason = "join"; return false; }
                    if (CancelF()) RefineRejectReason = Cut;
                    phase("refinemissing");
                }
            } finally { largerPath = false; }
            if (check) set_cover(cover, first.Thin, result, h, wayBack, tol, sInv);
            wayBackBroke = false;
            way_back(result, dev, unc, wayBack, tol, refPt, sInv, recentred, phase);
            if (wayBackBroke) { wayBackBroke = false; LargerReason = "way back"; return false; }
            UsedLargerCells = true;
            return true;
        }

        // the field at the nodes of the grid as build_sparse_band and the dense grid have it, worked out where it is asked for
        Func<Vector3i, double> values_on_demand(DMeshAABBTree3 tree, double d, double cap, Vector3d origin, double h, int nx, int ny, int nz)
        {
            var known = new ConcurrentDictionary<Vector3i, double>();
            return (n) => {
                if (n.x < 0 || n.y < 0 || n.z < 0 || n.x >= nx || n.y >= ny || n.z >= nz) return -cap;
                double f;
                if (known.TryGetValue(n, out f)) return f;
                var p = new Vector3d(origin.x + h * n.x, origin.y + h * n.y, origin.z + h * n.z);
                double sq;
                int t = tree.FindNearestTriangle(p, out sq, cap);
                double u = t == DMesh3.InvalidID ? cap : Math.Min(Math.Sqrt(sq), cap);
                f = d - (u > 1.5 * h && tree.IsInside(p) ? -u : u);      // (nearer to the input the sign does not matter)
                known[n] = f;
                return f;
            };
        }
    }

    public partial class MeshOffsetAdaptivePrototype
    {
        // the small cells with a sign change among their corners
        internal List<Vector3i> SmallCrossed(Stage stage)
        {
            var cells = new List<Vector3i>();
            foreach (OctreeLeaf leaf in stage.Grid.ByLevel[0].Values) {
                int inside = 0;
                bool all = true;
                for (int q = 0; q < 8 && all; ++q) {
                    sbyte sign;
                    all = stage.Signs.TryGetValue(OctreeKey.Pack3(leaf.I + (q & 1), leaf.J + ((q >> 1) & 1), leaf.L + (q >> 2)), out sign);
                    if (sign > 0) ++inside;
                }
                if (!all || (inside > 0 && inside < 8)) cells.Add(new Vector3i(leaf.I, leaf.J, leaf.L));
            }
            cells.Sort((a, b) => a.z != b.z ? a.z.CompareTo(b.z) : a.y != b.y ? a.y.CompareTo(b.y) : a.x.CompareTo(b.x));
            return cells;
        }
    }
}
