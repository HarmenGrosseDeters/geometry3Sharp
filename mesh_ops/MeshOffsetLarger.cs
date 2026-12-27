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
        /// repair are the same. Where the larger cells do not work, or would not pay because the offset leaves parts thinner than two cells, the whole grid is used as without them. Off by default </summary>
        public bool LargerCells = false;
        /// <summary> the result comes from the grid with larger cells </summary>
        public bool UsedLargerCells { get; private set; }
        internal string LargerReason = "";      // (tests) why not
        internal LargeCellContour LargerMaker;  // (tests) of the last run
        internal int LargerJoined, LargerWholeAgain, LargerMadeSmall;      // (tests) contours with small cells around a missing place: only the part that changes, or the whole
        internal bool LargerWholeForTests;
        internal Action<LargeCellContour> LargerMakerForTests;
        internal Action<LargeCellContour.Stage> LargerFirstForTests;      // changes the first contour
        internal Action<LargeCellContour.Stage, double[], Func<Vector3d, bool>> LargerSmallerForTests;      // changes a contour with more small cells, with the deviations that are known of it (null: none), and where it is checked again (known after it)
        internal Action<DMesh3, DMesh3, Func<Vector3d, bool>> LargerRoundForTests;    // a round of the repair: the mesh before it, that of the round, and where the check looks again
        internal double MaxLargerShare = 0.7;   // of the cells of a grid of one size. Real models have 0.2 to 0.56 where larger cells pay, 0.8 where they don't
        bool largerPath;
        const int SmallRings = 10;              // cells around a missing place that become small: the join needs LocalContoured + 1, and the refined ones grow by a few

        // false: nothing is decided, the grid of one cell size is used
        bool attempt_larger(DMesh3 mesh, LargeCellContour.SlabAABBTree tree, double d, double h, Vector3d origin, double nxd, double nyd, double nzd, Vector3d refPt, bool recentred,
            double size, double sInv, Action<string> phase)
        {
            LargerReason = ""; LargerJoined = LargerWholeAgain = LargerMadeSmall = 0;
            if (gridAttempt > 0) { LargerReason = "way back"; return false; }
            if (tree == null || !(Math.Max(nxd, Math.Max(nyd, nzd)) <= Math.Min(SparseMaxAxis, LargeCellContour.OctreeKey.MaxAxis))) { LargerReason = "grid"; return false; }
            int nx = (int)nxd, ny = (int)nyd, nz = (int)nzd;
            double ad = Math.Abs(d), tol = BandTolerance > 0 ? Math.Min(BandTolerance / sInv, double.MaxValue) : 0.5 * h, wayBack = 0;
            if (recentred) {      // (as below)
                double m = Math.Max(Math.Abs(refPt.x), Math.Max(Math.Abs(refPt.y), Math.Abs(refPt.z))) + 2 * size + ad;
                wayBack = Math.Sqrt(3) * Pow2(Exponent(m) - 52);
            }
            double near = Math.Max(0.5 * tol, tol - wayBack);
            if (CheckMissingSurface && RepairsMissing && !suppressRefine && !suppressMissing && !LargerDespiteThinParts && LeavesThinParts(mesh, tree, d, h, UseParallel)) { LargerReason = "thin parts"; return false; }
            var maker = new LargeCellContour { UseParallel = UseParallel, CancelF = CancelF, MaxStoredNodes = MaxStoredNodes, MaxBandSplitDepth = MaxBandSplitDepth, MaxCellShare = MaxLargerShare };
            LargerMaker = maker;
            LargerMakerForTests?.Invoke(maker);
            var stage = maker.ContourStage(mesh, tree, d, h, origin, nx, ny, nz, tol, near, phase);
            if (stage == null) { LargerReason = maker.CellShare > MaxLargerShare ? "too few larger cells" : "contour"; return false; }
            LargerFirstForTests?.Invoke(stage);
            if (!maker.CertifyStage(stage, mesh, tree, d, tol, near, phase)) return false;
            if (RefineUncertified && !suppressRefine && stage.Uncertified > 0) { LargerReason = "uncertified"; return false; }      // (its repair needs the grid of one size)
            bool check = CheckMissingSurface;
            if (check && !maker.CheckStage(stage, mesh, tree, d, h, near, phase)) return false;

            DMesh3 result = stage.Mesh; double dev = stage.Deviation; int unc = stage.Uncertified; Cover cover = stage.Cover, first = cover;
            NonManifoldTriangles = 0; SelfIntersectionFree = true; UsedSparseGrid = true; missingRefineCells = 0; missingWork = new_missing_work();
            largerPath = true;
            try {
                if (check && RepairsMissing && !suppressRefine && !suppressMissing && (cover.Bound > near || stage.Uncertified > 0)) {
                    var around = new HashSet<Vector3i>();      // what the checks so far don't hold for
                    double cap = ad + 2 * h;
                    Func<Vector3i, double> value = values_on_demand(tree, d, cap, origin, h, nx, ny, nz);
                    var contour = contour_on_grid(tree, d, cap, origin, h, nx, ny, nz);
                    var local = new LocalBase { CoarseFree = true, OnlyPart = true, Unchecked = true, Contour = (part) => contour(h, value, 1, part) };
                    int reach = (int)Math.Ceiling((Math.Max(h, 1.5 * tol) + tol) / h - 1e-9) + 1;
                    // the cells around these small, in a new contour of what this changes
                    Func<List<Vector3i>, bool> smaller = (cells) => {
                        maker.KeepSmall(cells, SmallRings);
                        var before = stage;
                        var changed = new HashSet<Vector3i>();
                        double[] known;
                        stage = maker.SmallerStage(before, mesh, tree, d, h, near, origin, out known, changed, phase);
                        if (LargerWholeForTests) stage = null;
                        if (CancelF()) return false;
                        if (stage == null) {      // (the whole again)
                            ++LargerWholeAgain;
                            stage = maker.ContourStage(mesh, tree, d, h, origin, nx, ny, nz, tol, near, phase);
                            if (stage == null) { LargerReason = "contour with small cells"; return false; }
                            known = known_deviations(before, stage.Mesh, origin, h, changed);
                        } else ++LargerJoined;
                        LargerSmallerForTests?.Invoke(stage, known, (y) => around.Contains(cell_at(y, origin, h)));
                        if (!maker.CertifyStage(stage, mesh, tree, d, tol, near, phase, known)) return false;      // (only the new triangles are measured)
                        foreach (Vector3i c in changed)
                            for (int l = -reach; l <= reach; ++l) for (int j = -reach; j <= reach; ++j) for (int i = -reach; i <= reach; ++i) around.Add(new Vector3i(c.x + i, c.y + j, c.z + l));
                        local.Coarse = stage.Mesh; local.CoarseBad = stage.Bad; local.CoarseDev = stage.PerTriangle; local.Cells = maker.SmallCrossed(stage);
                        return true;
                    };
                    var places = cover.Missing.Concat(cover.Open).Select(y => cell_at(y, origin, h)).ToList();
                    // (and around the triangles without a certificate, else the few that stay give the whole result away at the end)
                    foreach (int t in stage.Bad)
                        for (int k = 0; k < 3; ++k) places.Add(cell_at(stage.Mesh.GetTriVertex(t, k), origin, h));
                    var start = stage;
                    bool made = smaller(places);
                    if (!made && !CancelF()) return false;
                    if (!made) stage = start;      // (cancelled in between)
                    foreach (Vector3i c in places)
                        for (int l = -reach; l <= reach; ++l) for (int j = -reach; j <= reach; ++j) for (int i = -reach; i <= reach; ++i) around.Add(new Vector3i(c.x + i, c.y + j, c.z + l));
                    // (most of what is missing is brought back by the first round, which checks it then: so what changed here is checked after that round, with it)
                    local.Owed = (now, done) =>
                        cover_offset(mesh, tree, now, d, h, near, UseParallel, CancelF, (y) => around.Contains(cell_at(y, origin, h)) && (done == null || !done(y)));
                    result = stage.Mesh; dev = stage.Deviation; unc = stage.Uncertified;
                    SeamsRejected = 0;
                    // (a round also goes to places that lacked nothing, eg those of triangles that are not certified)
                    local.MakeSmall = (List<Vector3i> cells, out bool changed) => {
                        List<Vector3i> large = maker.NearLarger(stage, cells, LocalContoured + 1);
                        changed = large.Count > 0;
                        if (!changed) return true;
                        if (!local.Unchecked) around.Clear();
                        ++LargerMadeSmall;
                        if (!smaller(large)) return false;
                        local.Unchecked = local.SinceResult = true;
                        return true;
                    };
                    List<Vector3i> region = null;
                    bool lacks = cover.Bound > near;
                    if (!lacks && made) {      // (only triangles without a certificate: the small cells around them can miss what the larger ones had)
                        cover = local.Owed(result, null);
                        local.Unchecked = false;
                    }
                    repair_missing(null, local, value, origin, h, contour, tree, mesh, d, h, tol, near, ref result, ref cover, ref region, ref dev, ref unc, lacks);
                    if (CancelF()) {      // (as on the ordinary grid: the result so far, that of the last round that was kept, or the first contour with its check)
                        if (MissingRefineFactor <= 1) { result = start.Mesh; dev = start.Deviation; unc = start.Uncertified; cover = first; NonManifoldTriangles = 0; SelfIntersectionFree = true; }
                        RefineRejectReason = Cut;
                    } else if (RefineRejectReason == "seam" || (SeamsRejected > 0 && cover.Bound > near)) { LargerReason = "join"; return false; }
                    phase("refinemissing");
                }
            } finally { largerPath = false; }
            // (cells made small for the repair can miss a thin part that the larger ones had, and the repair then follows it from ring to ring until its limit. The grid of one size can be complete there:
            // what it completes must not be lost)
            if (check && RepairsMissing && !suppressRefine && !suppressMissing && RefineRejectReason != Cut) {
                if (!(cover.Bound + wayBack <= tol)) { LargerReason = "incomplete"; return false; }
            }
            if (unc > 0 && RefineRejectReason != Cut && ((RefineUncertified && !suppressRefine) || ExtraCertifyDepth > 0 || !BadAsInTheOrdinaryGrid(maker, stage, origin, h))) { LargerReason = "uncertified"; return false; }
            // (thin parts that an earlier mesh showed: each is measured against the result, as in MeshOffset)
            if (check) {
                cover.AddThin(first);
                set_cover(cover, cover.Thin, result, h, wayBack, tol, sInv);
            }
            wayBackBroke = false;
            way_back(result, dev, unc, wayBack, tol, refPt, sInv, recentred, phase);
            if (wayBackBroke) { wayBackBroke = false; LargerReason = "way back"; return false; }
            UsedLargerCells = true;
            return true;
        }

        // Are the triangles without a certificate all where only small cells are, as far around as a repair looks? The grid of one size has the same cells and the same values there, so the same
        // triangles, and its repair does the same with them: it gives no certificate either (unless ExtraCertifyDepth asks for more levels or RefineUncertified for finer cells there, which this
        // path does not use)
        internal static bool BadAsInTheOrdinaryGrid(LargeCellContour maker, LargeCellContour.Stage stage, Vector3d origin, double h)
        {
            if (stage.Bad.Count != stage.Uncertified || stage.Bad.Count == 0) return false;       // (not known which)
            var cells = new HashSet<Vector3i>();
            foreach (int t in stage.Bad) for (int k = 0; k < 3; ++k) cells.Add(cell_at(stage.Mesh.GetTriVertex(t, k), origin, h));
            return maker.NearLarger(stage, new List<Vector3i>(cells), LocalContoured + 1).Count == 0;
        }

        // the deviation of the triangles of a later contour that are also in the first one (-1: not in it, or not certified), and the cells that touch the triangles that are not in the later one
        internal static double[] known_deviations(LargeCellContour.Stage first, DMesh3 later, Vector3d origin, double h, HashSet<Vector3i> changed)
        {
            var known = new double[later.MaxTriangleID];
            for (int t = 0; t < known.Length; ++t) known[t] = -1;
            var at = new Dictionary<Vector3d, int>(later.VertexCount);
            foreach (int v in later.VertexIndices()) at[later.GetVertex(v)] = v;
            var same = new int[first.Mesh.MaxVertexID];
            foreach (int v in first.Mesh.VertexIndices()) if (!at.TryGetValue(first.Mesh.GetVertex(v), out same[v])) same[v] = -1;
            var bad = new HashSet<int>(first.Bad);
            bool allKnown = first.Bad.Count == first.Uncertified;
            foreach (int t in first.Mesh.TriangleIndices()) {
                Index3i v = first.Mesh.GetTriangle(t);
                int a = same[v.a], b = same[v.b], c = same[v.c], id = a >= 0 && b >= 0 && c >= 0 ? later.FindTriangle(a, b, c) : DMesh3.InvalidID;
                if (id != DMesh3.InvalidID) { if (allKnown && !bad.Contains(t)) known[id] = first.PerTriangle[t]; continue; }
                AxisAlignedBox3d box = first.Mesh.GetTriBounds(t);
                Vector3i lo = cell_at(box.Min, origin, h), hi = cell_at(box.Max, origin, h);
                for (int l = lo.z; l <= hi.z; ++l) for (int j = lo.y; j <= hi.y; ++j) for (int i = lo.x; i <= hi.x; ++i) changed.Add(new Vector3i(i, j, l));
            }
            return known;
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

    internal partial class LargeCellContour
    {
        // of these cells, the ones with a larger cell within so many cells
        internal List<Vector3i> NearLarger(Stage stage, List<Vector3i> cells, int rings)
        {
            AdaptiveOctree grid = stage.Grid;
            var found = new List<Vector3i>();
            foreach (Vector3i c in cells) {
                bool near = false;
                for (int k = 1; k <= grid.MaxLevel && !near; ++k) {
                    if (grid.ByLevel[k].Count == 0) continue;
                    for (int l = Math.Max(0, c.z - rings) >> k; l <= (c.z + rings) >> k && !near; ++l) for (int j = Math.Max(0, c.y - rings) >> k; j <= (c.y + rings) >> k && !near; ++j)
                        for (int i = Math.Max(0, c.x - rings) >> k; i <= (c.x + rings) >> k && !near; ++i) {
                            OctreeLeaf leaf;
                            near = grid.ByLevel[k].TryGetValue(OctreeKey.Pack3(i, j, l), out leaf) && leaf.Kind != LeafKind.Empty;
                        }
                }
                if (near) found.Add(c);
            }
            return found;
        }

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
