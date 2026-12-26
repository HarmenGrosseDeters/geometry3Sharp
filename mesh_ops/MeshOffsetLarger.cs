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
        internal double MaxLargerShare = 0.7;
        internal string LargerTimes = ""; internal int LargerWholeAgain;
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
            var maker = new MeshOffsetAdaptivePrototype(mesh, d) { UseParallel = UseParallel, CancelF = CancelF, MaxStoredNodes = MaxStoredNodes, MaxBandSplitDepth = MaxBandSplitDepth, MaxCellShare = MaxLargerShare };
            var stage = maker.ContourStage(mesh, tree, d, h, origin, nx, ny, nz, tol, near, phase);
            LargerTimes = string.Join(" ", maker.PhaseMilliseconds.Select(k => k.Key + " " + k.Value));
            LargerTimes += " share " + maker.CellShare.ToString("F2");
            if (stage == null) { LargerReason = maker.CellShare > MaxLargerShare ? "too few larger cells" : "contour"; return false; }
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
                    var before = stage;
                    var changed = new HashSet<Vector3i>();
                    double[] known;
                    stage = maker.SmallerStage(before, mesh, tree, d, h, near, origin, out known, changed, phase);
                    if (CancelF()) return false;
                    if (stage == null) {      // (the whole again)
                        ++LargerWholeAgain; LargerTimes += " again: " + maker.JoinReason;
                        stage = maker.ContourStage(mesh, tree, d, h, origin, nx, ny, nz, tol, near, phase);
                        if (stage == null) { LargerReason = "contour with small cells"; return false; }
                        known = known_deviations(before, stage.Mesh, origin, h, changed);
                    }
                    // only the new triangles are measured, and only what the changed ones covered is checked again
                    if (!maker.CertifyStage(stage, mesh, tree, d, tol, near, phase, known)) return false;
                    foreach (Vector3d y in cover.Missing.Concat(cover.Open)) changed.Add(cell_at(y, origin, h));
                    int reach = (int)Math.Ceiling((Math.Max(h, 1.5 * tol) + tol) / h - 1e-9) + 1;
                    var around = new HashSet<Vector3i>();
                    foreach (Vector3i c in changed)
                        for (int l = -reach; l <= reach; ++l) for (int j = -reach; j <= reach; ++j) for (int i = -reach; i <= reach; ++i) around.Add(new Vector3i(c.x + i, c.y + j, c.z + l));
                    cover = cover_offset(mesh, tree, stage.Mesh, d, h, near, UseParallel, CancelF, (y) => around.Contains(cell_at(y, origin, h)));
                    phase("missing-again");
                    if (CancelF()) return false;
                    result = stage.Mesh; dev = stage.Deviation; unc = stage.Uncertified;
                    double cap = ad + 2 * h;
                    Func<Vector3i, double> value = values_on_demand(tree, d, cap, origin, h, nx, ny, nz);
                    var contour = contour_on_grid(tree, d, cap, origin, h, nx, ny, nz);
                    var local = new LocalBase { Coarse = result, CoarseBad = stage.Bad, CoarseDev = stage.PerTriangle, CoarseFree = true, OnlyPart = true, Cells = maker.SmallCrossed(stage),
                        Contour = (part) => contour(h, value, 1, part) };
                    List<Vector3i> region = null;
                    trianglesOfOneSize = stage.TrianglesOfOneSize();      // (the work limit counts as on a grid of one cell size)
                    repair_missing(null, local, value, origin, h, contour, tree, mesh, d, h, tol, near, ref result, ref cover, ref region, ref dev, ref unc);
                    if (RefineRejectReason == "seam") { LargerReason = "join"; return false; }
                    if (CancelF()) RefineRejectReason = Cut;
                    phase("refinemissing");
                }
            } finally { largerPath = false; trianglesOfOneSize = 0; }
            if (check) set_cover(cover, first.Thin, result, h, wayBack, tol, sInv);
            wayBackBroke = false;
            way_back(result, dev, unc, wayBack, tol, refPt, sInv, recentred, phase);
            if (wayBackBroke) { wayBackBroke = false; LargerReason = "way back"; return false; }
            UsedLargerCells = true;
            return true;
        }

        long trianglesOfOneSize;

        // the deviation of the triangles of a later contour that are also in the first one (-1: not in it, or not certified), and the cells that touch the triangles that are not in the later one
        static double[] known_deviations(MeshOffsetAdaptivePrototype.Stage first, DMesh3 later, Vector3d origin, double h, HashSet<Vector3i> changed)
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

        // small cells that the surface comes near or passes through although no corner around them shows it: there a part of it may be missing
        internal List<Vector3i> Suspects(AdaptiveOctree grid, Dictionary<long, sbyte> signs, Dictionary<long, double> fields, double nearCells)
        {
            var leaves = grid.ByLevel[0].Values.ToArray();
            var found = new bool[leaves.Length];
            double near = nearCells * grid.H;
            Action<int> look = (n) => {
                OctreeLeaf leaf = leaves[n];
                if (leaf.Kind != LeafKind.Fine) return;
                int side = 0;
                double least = double.MaxValue;
                for (int q = 0; q < 8; ++q) {
                    long key = OctreeKey.Pack3(leaf.I + (q & 1), leaf.J + ((q >> 1) & 1), leaf.L + (q >> 2));
                    sbyte sign; double f;
                    if (!signs.TryGetValue(key, out sign)) continue;
                    if (side == 0) side = sign; else if (side != sign) return;
                    if (fields.TryGetValue(key, out f)) least = Math.Min(least, Math.Abs(f));
                }
                if (!(least < near)) return;
                for (int l = -SuspectRing; l <= 1 + SuspectRing; ++l) for (int j = -SuspectRing; j <= 1 + SuspectRing; ++j) for (int i = -SuspectRing; i <= 1 + SuspectRing; ++i) {
                    if (leaf.I + i < 0 || leaf.J + j < 0 || leaf.L + l < 0) continue;
                    sbyte sign;
                    if (signs.TryGetValue(OctreeKey.Pack3(leaf.I + i, leaf.J + j, leaf.L + l), out sign) && sign != side) return;
                }
                found[n] = true;
            };
            if (UseParallel && leaves.Length > 1000) gParallel.ForIndex(leaves.Length, look);
            else for (int n = 0; n < leaves.Length; ++n) look(n);
            var cells = new List<Vector3i>();
            for (int n = 0; n < leaves.Length; ++n) if (found[n]) cells.Add(new Vector3i(leaves[n].I, leaves[n].J, leaves[n].L));
            return cells;
        }
        internal static int SuspectRing = 1;
    }
}
