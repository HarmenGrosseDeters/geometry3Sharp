using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using g3;

namespace gs
{
    // (#2623) The other side of the band: the band certificate proves that the result is near the offset surface, not that the offset surface is near the result.
    // A part (or a gap) thinner than about a cell has no grid node in it and is left out without a trace. A cover of the offset surface by patches finds
    // it, and the cells around it can be contoured finer (the refinement of cells by topology is that of Zint et al., "Feature-Preserving Offset Mesh Generation
    // from Topology-Adapted Octrees", CGF 42(5), 2023; paper only: here the patches choose the cells, not a disk test).
    public partial class MeshOffset
    {
        /// <summary>
        /// Proves that the offset surface is near the result (BandDeviation is the other direction) and sets MissingBound, SurfaceComplete, MissingPoints and
        /// MissingDistance. The offset surface is covered by small patches at |Distance| over the input's faces, edges and vertices, each of them proven near the result,
        /// proven to hold no offset surface, or found missing. Off: less time, but nothing is repaired (RefineMissingSurface needs it) and BandCertified stays false, as a
        /// missing part would go unseen.
        /// </summary>
        public bool CheckMissingSurface = true;
        /// <summary>
        /// Default true: where the check finds missing surface, the cells around it are contoured again at half the cell, then at half of that only around
        /// what is still missing, and so on down to a sixty-fourth. A
        /// result is kept only if it is closed and manifold, no worse in SelfIntersectionFree and degenerate triangles, its BandDeviation is within the tolerance or
        /// no larger than before, and MissingBound is lower (or as high with less missing). Changes the output only where SurfaceComplete is
        /// false without it, and takes 2 to 3 times the time there in total, limited by MaxMissingRefineCells. Needs CheckMissingSurface: without it nothing is repaired. A part can still stay missing (thinner than the finest cells, or over a limit on their number): see SurfaceComplete.
        /// </summary>
        public bool RefineMissingSurface = true;
        /// <summary>
        /// Limit on the work of RefineMissingSurface, in contoured cells: the finer cells that hold a part of the surface, over all rounds, and a share of the result's size for each
        /// round. A round that would exceed it is not contoured: the result is that of the rounds before, with what is still missing reported (SurfaceComplete) and RefineRejectReason
        /// "work limit". The default mostly takes 10 to 40 s, for single models over a minute, on a 4-core machine at the default BandTolerance. A tighter one makes the certificate and the check of
        /// each cell far more costly: their work is counted beside the cells and has a limit of its own, so the repair takes up to about five times as long, and at a tight
        /// tolerance it may stop with fewer rounds (raise the limit for more). It counts work, not time, so the same input gives the same result everywhere, unless the
        /// memory runs out: then the result before the repair is returned (RefineRejectReason "out of memory").
        /// It counts from 0 again for each grid that Compute() tries (another grid shift far from the origin, FallbackToFinerCell, AllowCoarserCell), and far from the origin once more on the same grid
        /// where the first repair crosses itself after the way back. 0 or less: no limit
        /// </summary>
        public long MaxMissingRefineCells = 1000000;
        long missingRefineCells;      // spent, of the grid in work
        internal long MissingRefineCells { get { return missingRefineCells; } }
        // The time of a round is that of its cells at a usual tolerance. A tight one makes the certificate ask thousands of distances for each cell and the check split its patches further, so
        // the repair counts these too, beside the cells, as distances. 128 distances, or 32 patches, take about as long as a cell; the limit is four times that for each cell the repair may contour:
        // ten real models at a tenth of a cell used up to 3.4 of the 4 before the limit on the cells or on the finest cell stopped them, and those that became complete up to 1.8 (#3894). A plain box
        // at a hundredth of a cell would use 22. So the repair takes up to about five times the time the limit on the cells allows
        internal const int DistancesPerCell = 512, DistancesPerPatch = 4;
        internal BandWork missingWork;         // what is left of it, in distances (null: no limit)
        internal long MissingWorkLeft { get { return missingWork != null ? missingWork.Left : long.MaxValue; } }
        internal long MissingWorkForTests = -1;      // (tests) from 0 on: this much, whatever the limit on the cells is
        BandWork new_missing_work()
        {
            if (MissingWorkForTests >= 0) return new BandWork { Left = MissingWorkForTests };
            return MaxMissingRefineCells > 0 && MaxMissingRefineCells < long.MaxValue / DistancesPerCell ? new BandWork { Left = MaxMissingRefineCells * DistancesPerCell } : null;
        }
        // the check of a repaired result: it has the patches that are left, and one for each first one; above that it proves less (MaxCoverPatches), and no further round starts
        internal Cover cover_again(DMesh3 input, DMeshAABBTree3 tree, DMesh3 result, double d, double h, double near, Func<Vector3d, bool> nearby)
        {
            if (missingWork == null) return cover_offset(input, tree, result, d, h, near, UseParallel, CancelF, nearby);
            Cover cover = cover_offset(input, tree, result, d, h, near, UseParallel, CancelF, nearby, mostPatches: Math.Min(MaxCoverPatches, missingWork.Left / DistancesPerPatch));
            missingWork.Left -= DistancesPerPatch * (cover.Patches + cover.ThinPatches);
            return cover;
        }
        // cells of the finer grid that take the time of a round for each triangle of the result, whose mesh is copied, joined and checked
        const int TrianglesPerCell = 32;
        // Cells half as large: a surface crosses about 4 times as many of them (4.3 to 6.4 times in the rounds of 5 real models: a new round also has the cells of what was missing), but a
        // thread thinner than the cells only 2 times. So a kept round with cells enough for 3 times as many to be over the limit is the last one only if a sample of its cells says
        // so too, with a quarter to spare: the search for the cells of the next would only find that out. A forecast, not a proof; what is left is reported as at the limit
        const int ExpectedGrowth = 3, ForecastSample = 16, LeastSample = 64;
        internal bool ForeseeWork = true;                       // (tests) false: always search
        internal int RoundsForeseen { get; private set; }       // rounds given up without a search
        // the finer cells of one round: about 2 KB of memory for each in the contour, against 430 bytes for a stored node of the first grid
        long MaxFineCells { get { return MaxStoredNodes / 4; } }
        bool over_work_limit(long cells) { return MaxMissingRefineCells > 0 && (missingRefineCells + cells > MaxMissingRefineCells || (missingWork != null && missingWork.Left <= 0)); }
        static bool at_limit(string reason) { return reason == "node limit" || reason == "work limit"; }
        bool RepairsMissing { get { return CheckMissingSurface && RefineMissingSurface; } }
        /// <summary> with CheckMissingSurface: the patches tested (0: not tested) </summary>
        public int OffsetPointsChecked { get; private set; }
        /// <summary> with CheckMissingSurface: points of the offset surface farther than the band tolerance from Result, some per cell; above 0, a part of the offset surface is missing in Result </summary>
        public int MissingPoints { get; private set; }
        /// <summary> with CheckMissingSurface: largest distance of such a point from Result, in mesh units, if above the band tolerance, else 0 </summary>
        public double MissingDistance { get; private set; }
        /// <summary> with CheckMissingSurface: proven, every point of the offset surface is within MissingBound of Result, in mesh units (left out: the end of a part where it is thinner than about 0.02 cells, up to a cell long, see MissingThinDistance); infinite if not checked </summary>
        public double MissingBound { get; private set; } = double.PositiveInfinity;
        /// <summary> with CheckMissingSurface: MissingBound is within the band tolerance, so no part of the offset surface is missing in Result (except as MissingThinPoints says) </summary>
        public bool SurfaceComplete { get; private set; }
        /// <summary> with CheckMissingSurface: points of parts (or gaps) of the offset thinner than about 0.02 cells that are farther than the band tolerance from Result, some per
        /// cell, not counted in MissingPoints. No refinement finds such a part, only a much smaller cell. Mostly it is the last bit of the tip of a wedge, up to a cell long,
        /// and SurfaceComplete stays true. A part that is farther than that (MissingThinDistance), such as a thin sheet, makes it false. Parts thinner than 0.0001 cells
        /// count as no part: a wall of exactly 2 |Distance| leaves a sheet without volume </summary>
        public int MissingThinPoints { get; private set; }
        /// <summary> with CheckMissingSurface: largest distance of the MissingThinPoints from Result, in mesh units (0: none). MissingBound holds for these parts too if it is more than a cell above the band tolerance </summary>
        public double MissingThinDistance { get; private set; }
        internal int OpenPatches { get; private set; }
        /// <summary> with RefineMissingSurface: how many times finer than UsedCellSize the cells around the missing surface are in Result (1: not refined, up to 64) </summary>
        public int MissingRefineFactor { get; private set; } = 1;

        // a part (or gap) counts from this depth on (in cells): a wall of exactly 2 |d| leaves a sheet without volume, which no solid can have
        const double MissingMinDepth = 0.02;
        // a thinner part is not refined for, but it is reported (MissingThinPoints), from this depth on (in cells): below it is the rounding of the input's coordinates
        const double ThinMinDepth = 1e-4;
        // the smallest patch (in cells), below half that depth so that a sheet without volume is proven empty; and that of a patch nearer to the result than the
        // tolerance, which smaller ones can still prove
        const double MissingMinRadius = 1.0 / 128, NearMinRadius = MissingMinRadius / 8;
        // the share: patches of a block for each of its first ones (of half a cell; about one is usual), and the smallest radius (in cells) once it is used up
        const int PatchesPerFirst = 1024;
        const double CappedMinRadius = 1.0 / 16;
        // The patches of the whole search: once this many are used, and one for each first one, the blocks that follow split only down to CappedMinRadius. The blocks are searched in
        // turns, and the count is taken between them. A usual result needs under one for each first one; where much surface is missing or just at the tolerance over long rims it can
        // be a hundred times as many (a mesh of needles: 700 million patches, 16 minutes)
        internal const long MaxCoverPatches = 32000000;
        const int MostTurns = 64, LeastBlocksPerTurn = 64;
        // open patches of a block that are all kept; of further ones those a quarter of a cell from the last (they only choose the cells of RefineMissingSurface)
        const int KeptOpen = 4096;

        // The cover of the offset surface. Every point y of it has a nearest input point p at |d|, inside a face, inside an edge or at a vertex, and y - p is
        // normal to the input there. So the shifted faces, the arcs swept along the edges and the parts of the spheres at the vertices hold all of it. Each is cut
        // into patches; a patch lies in the ball of radius r at its centre. With the distance to the input and to the result 1-Lipschitz, a patch
        //   - is covered, if the result is within tol - r of the centre,
        //   - holds no point of the offset surface (with a part of depth behind it), if the input is too near at the centre, by more than r, or one triangle is too near
        //     at all of its corners (all_near),
        //   - is missing, if its centre is a point of the offset surface farther than tol from the result,
        // and is split otherwise, down to a radius of MissingMinRadius cells, or NearMinRadius (open: neither proven near nor known to be missing). The number of patches
        // grows with 1 / tol^2: a block that has used its share splits only down to CappedMinRadius from there on, and what is not proven then stays open, within the bound.
        internal sealed class Cover
        {
            public List<Vector3d> Missing = new List<Vector3d>();
            public double Largest, Bound;       // the largest distance of a point known to be missing; every point of the offset surface is within Bound of the result
            public List<Vector3d> Open = new List<Vector3d>();
            public long Patches, ThinPatches;
            public long HintHits;      // (nearest searches that the triangle found last answered)
            public int CappedBlocks;            // searched after MaxCoverPatches were used
            public List<ThinPatch> Thin = new List<ThinPatch>();        // points of parts thinner than MissingMinDepth that are not in this result
            // the cover of other places of the same result
            public void Add(Cover o)
            {
                Missing.AddRange(o.Missing); Open.AddRange(o.Open); Thin.AddRange(o.Thin);
                Largest = Math.Max(Largest, o.Largest); Bound = Math.Max(Bound, o.Bound);
                Patches += o.Patches; ThinPatches += o.ThinPatches; HintHits += o.HintHits; CappedBlocks += o.CappedBlocks;
            }
            // the points that an earlier check found as well: the check after a round only looks around the refined cells, and only there it sees the thin end of a part that was missing as a whole before
            // (each is measured against the result in the end, see thin_missing)
            public void AddThin(Cover earlier)
            {
                var at = new HashSet<Vector3d>(Thin.Select(t => t.At));
                foreach (ThinPatch t in earlier.Thin) if (at.Add(t.At)) Thin.Add(t);
            }
            // a lower bound, or (the farthest part still missing) about the same with fewer patches left
            public bool BetterThan(Cover o, double h)
            {
                double less = o.Bound - Bound;
                return Math.Abs(less) > 0.01 * h ? less > 0 : Missing.Count + Open.Count < o.Missing.Count + o.Open.Count;
            }
        }

        internal struct ThinPatch { public Vector3d At; public double Radius; }

        // what is known of a patch from the larger one that it is a piece of
        [Flags]
        internal enum Known { Nothing = 0, Side = 1, Thin = 2 }      // Side: its side of the input is the asked one; Thin: no part of depth step is behind it

        internal sealed class PatchSearch
        {
            readonly DMeshAABBTree3 input, result;
            readonly double d, ad, h, tol, step, slack;
            readonly bool side;
            public readonly List<Vector3d> Missing = new List<Vector3d>();
            public double Largest, Bound;
            public readonly List<Vector3d> Open = new List<Vector3d>();
            public long Patches;
            public readonly List<ThinPatch> Thin = new List<ThinPatch>();
            long thinPatches;
            public long ThinPatches { get { return thinPatches; } }
            public Func<Vector3d, bool> Nearby;      // (if set: only the patches there are searched, the others are known to be covered)
            public CrossingProof Crossing;           // (if set: large pieces are proven at once from the band certificate)
            public bool Cancelled;
            public bool UseHint = true;
            public long HintHits;
            int hint = DMesh3.InvalidID;     // (the input triangle found last: the next patch is mostly beside it)
            readonly long limit;
            public long ThinLimit;                   // patches of thin_open; what is not decided then counts as missing
            readonly Func<bool> cancelF;

            public PatchSearch(DMeshAABBTree3 input, DMeshAABBTree3 result, double d, double h, double tol, long limit, Func<bool> cancelF)
            {
                this.limit = ThinLimit = limit; this.cancelF = cancelF;
                this.input = input; this.result = result; this.d = d; this.h = h; this.tol = tol;
                ad = Math.Abs(d); step = MissingMinDepth * h; slack = 1e-11 * (1 + ad); side = d < 0; Bound = tol;
            }

            // the ball of radius size + error at y = p + ad n; onPatch: p is a point of the element; known: from the ball it lies in, tested before. true: split
            // (splitting makes only size smaller: the stops are for size, the bounds for the whole radius)
            bool open(Vector3d p, Vector3d n, double size, double error, bool onPatch, ref Known known)
            {
                if (Cancelled) return false;
                if ((known & Known.Thin) != 0) return thin_open(p, n, size, error, onPatch, ref known);
                bool sided = (known & Known.Side) != 0;
                Vector3d y = p + ad * n;
                if (Nearby != null && !sided && !Nearby(y)) return false;
                if ((++Patches & 1023) == 0 && cancelF()) { Cancelled = true; return false; }
                bool capped = Patches > limit;
                double r = size + error + slack;
                if (covered(y, r, error)) return false;
                double deep = ad + 0.5 * step, r2 = r * (1 + step / ad);
                Vector3d y2 = p + (ad + step) * n;
                // (no part of that depth, but a thinner one can be there, also only near the rim of a patch larger than it: a cube of 0.001 cells left inside a box went unseen)
                double sq;
                // (the triangle found last is that near already: a search would find one too, and the patch goes the same way)
                if (deep > r2 && UseHint && hint != DMesh3.InvalidID && MeshQueries.TriDistanceSqr(input.Mesh, hint, y2) < (deep - r2) * (deep - r2)) {
                    ++HintHits;
                    return thin_open(p, n, size, error, onPatch, ref known);
                }
                int at2 = input.FindNearestTriangle(y2, out sq, deep);      // (asked once, up to the larger distance: all_near below needs it too)
                if (at2 != DMesh3.InvalidID) hint = at2;
                if (deep > r2 && at2 != DMesh3.InvalidID && sq < (deep - r2) * (deep - r2))
                    return thin_open(p, n, size, error, onPatch, ref known);
                // (also over a face the point can be on the other side: where a part touches or comes very near this one, inside that part)
                // (that the input is not nearer to y2 than deep - r2 leaves the ball of a patch below a quarter of |d| free of it: its parts are on the side of its centre)
                if (!sided && r < 0.25 * ad) {
                    if (input.IsInside(y) != side) return false;
                    sided = true; known |= Known.Side;
                }
                bool last = size <= (capped ? CappedMinRadius * h : Math.Min(MissingMinRadius * h, tol / 16));
                // the whole patch is too near to one triangle: y2 (no depth behind the offset surface), or y (nothing of it is on that surface)
                if (at2 != DMesh3.InvalidID && all_near(at2, step, deep, error)) return thin_open(p, n, size, error, onPatch, ref known);
                int at = input.FindNearestTriangle(y, ad * (1 - 1e-9));
                if (at != DMesh3.InvalidID && all_near(at, 0, ad, error)) return false;
                bool real = onPatch && sided && at == DMesh3.InvalidID && at2 == DMesh3.InvalidID;
                // (small and beside a larger gap: what it is changes neither the bound nor the answer)
                bool settled = !real && !last && size <= h / 16 && Largest > 0;
                if (!real && !last && !settled) return true;
                result.FindNearestTriangle(y, out sq);
                double away = Math.Sqrt(sq);
                if (settled && away + r > Largest) return true;
                // (nearer than the tolerance, but not by r: smaller patches can still prove it)
                if (last && !capped && away < tol && size > NearMinRadius * h) return true;
                if (real && away > tol * (1 + 1e-9)) {
                    // (the rest of a large patch may be farther or nearer: it is split down to half a cell first, so that a missing part has about one point per cell)
                    if (size > 0.75 * h) return true;
                    Missing.Add(y); Largest = Math.Max(Largest, away); Bound = Math.Max(Bound, away + r);
                    return false;
                }
                if (!last && !settled) return true;
                if (Open.Count < KeptOpen || y.DistanceSquared(Open[Open.Count - 1]) > 0.0625 * h * h) Open.Add(y);
                Bound = Math.Max(Bound, away + r);
                return false;
            }

            // A patch without a part of depth step behind it. A thinner part is no reason to refine the cells (it has no node in them either), but it is offset surface, and it is
            // reported where it is not in the result (a sheet of 4 m and 0.004 cells went unseen, #2623). A sheet without volume (ThinMinDepth) is none
            bool thin_open(Vector3d p, Vector3d n, double size, double error, bool onPatch, ref Known known)
            {
                known |= Known.Thin;
                Vector3d y = p + ad * n;
                double r = size + error + slack, tiny = ThinMinDepth * h;
                double sq;
                if (UseHint && hint != DMesh3.InvalidID && Math.Sqrt(MeshQueries.TriDistanceSqr(input.Mesh, hint, y)) < ad - r) { ++HintHits; return false; }
                // (before the search in the input: it is the cheaper of the two, and both only drop the patch)
                if (covered(y, r, error)) return false;
                int at = input.FindNearestTriangle(y, out sq, ad);
                if (at != DMesh3.InvalidID) hint = at;
                if (at != DMesh3.InvalidID && Math.Sqrt(sq) < ad - r) return false;
                double below = ad * (1 - 1e-9);
                if (!(sq < below * below)) at = DMesh3.InvalidID;      // (at |d| up to rounding: the point is on the offset surface)
                if ((++thinPatches & 1023) == 0 && cancelF()) { Cancelled = true; return false; }
                if (at != DMesh3.InvalidID && all_near(at, 0, ad, error)) return false;
                int behind = input.FindNearestTriangle(p + (ad + tiny) * n, ad + 0.5 * tiny);
                if (behind != DMesh3.InvalidID && all_near(behind, tiny, ad + 0.5 * tiny, error)) return false;
                bool last = size <= MissingMinRadius * h, capped = thinPatches > ThinLimit;
                if (capped || (onPatch && at == DMesh3.InvalidID && behind == DMesh3.InvalidID && (last || size <= 0.75 * h))) {
                    // (y is no nearer to the input than ad - r, so the ball is free of it: as in open)
                    if ((known & Known.Side) == 0 && r < 0.25 * ad) {
                        if (input.IsInside(y) != side) return false;
                        known |= Known.Side;
                    }
                    // (out of work: a patch that is not decided counts as missing where it is far from the result)
                    if (capped || (known & Known.Side) != 0) {
                        result.FindNearestTriangle(y, out sq);
                        if (Math.Sqrt(sq) > tol * (1 + 1e-9)) { Thin.Add(new ThinPatch { At = y, Radius = r }); return false; }
                    }
                }
                if (!last) return !capped;
                if (capped) return false;
                // the smallest patch (narrower than about a 32nd of a cell), and what lies over it is not at its centre: decided over the whole patch
                Vector3d q;
                if (!part_near(y, r, tiny, out q) || input.IsInside(q) != side) return false;
                result.FindNearestTriangle(q, out sq);
                if (Math.Sqrt(sq) > tol * (1 + 1e-9)) { Thin.Add(new ThinPatch { At = q, Radius = r }); }
                return false;
            }

            // Is there a point deeper than |d| + tiny in the box of half size r at y? at: the offset surface beside it. No single triangle need be near all of the box (the axis of
            // a bar of 2 |d|, where four faces meet), so several are taken together: beside a point q at distance D the distance is at most D + n (x - q) (n: away from the nearest
            // point; exact over a face, at an edge or vertex up to |x - q|^2 / 2D), and the largest value under all these planes is a linear program in x and the value t. It is
            // solved from its dual, which gives a valid upper bound after every step: the planes of the basis are weighted so that their directions, with the sides of the box, cancel
            const int PartSteps = 40;
            bool part_near(Vector3d y, double r, double tiny, out Vector3d at)
            {
                at = y;
                double[,] col = new double[4, 4];            // (a row: a plane (n, 1) or a side of the box (+-e, 0))
                double[] cost = new double[4];
                Vector3d x = Vector3d.Zero, foot;
                for (int step = 0; ; ++step) {
                    Vector3d q = y + x;
                    double[] c = new double[4];
                    double value, over = Math.Max(Math.Abs(x.x), Math.Max(Math.Abs(x.y), Math.Abs(x.z)));
                    if (over > r * (1 + 1e-9)) {
                        int k = Math.Abs(x.x) == over ? 0 : Math.Abs(x.y) == over ? 1 : 2;
                        c[k] = x[k] > 0 ? -1 : 1; value = r;
                    } else {
                        double depth = depth_at(q, out foot);
                        Vector3d n = (q - foot).Normalized;
                        if (depth > ad + tiny) { at = foot + ad * n; return true; }
                        c[0] = n.x; c[1] = n.y; c[2] = n.z; c[3] = 1; value = depth - ad - n.Dot(x);
                    }
                    if (step == PartSteps) return true;           // (not decided, never seen: it is reported)
                    if (step == 0) {
                        for (int k = 0; k < 3; ++k) { col[k, k] = c[k] > 0 ? -1 : 1; cost[k] = r; col[3, k] = c[k]; }
                        col[3, 3] = 1; cost[3] = value;
                    } else {
                        double[] weight = solve4(col, new double[] { 0, 0, 0, 1 }, true), w = solve4(col, c, true);
                        int leave = -1; double least = double.MaxValue;
                        for (int k = 0; k < 4; ++k)
                            if (w[k] > 1e-12 && Math.Max(0, weight[k]) / w[k] < least) { least = Math.Max(0, weight[k]) / w[k]; leave = k; }
                        if (leave < 0) return true;
                        for (int k = 0; k < 4; ++k) col[leave, k] = c[k];
                        cost[leave] = value;
                    }
                    // cost = row (-x, t)
                    double[] z = solve4(col, cost, false);
                    if (z[3] <= tiny) return false;           // (no point of the box is deeper)
                    if (!MathUtil.IsFinite(z[0] + z[1] + z[2] + z[3])) return true;
                    x = new Vector3d(-z[0], -z[1], -z[2]);
                }
            }

            double depth_at(Vector3d q, out Vector3d foot)
            {
                double sq;
                int t = input.FindNearestTriangle(q, out sq);
                DistPoint3Triangle3 dist = MeshQueries.TriangleDistance(input.Mesh, t, q);
                foot = dist.TriangleClosest;
                return Math.Sqrt(sq);
            }

            // rows w = b (columns: false) or w rows = b (columns: true)
            static double[] solve4(double[,] rows, double[] b, bool columns)
            {
                double[,] m = new double[4, 5];
                for (int i = 0; i < 4; ++i) { for (int j = 0; j < 4; ++j) m[i, j] = columns ? rows[j, i] : rows[i, j]; m[i, 4] = b[i]; }
                for (int i = 0; i < 4; ++i) {
                    int best = i;
                    for (int k = i + 1; k < 4; ++k) if (Math.Abs(m[k, i]) > Math.Abs(m[best, i])) best = k;
                    for (int j = i; j < 5; ++j) { double t = m[i, j]; m[i, j] = m[best, j]; m[best, j] = t; }
                    for (int k = 0; k < 4; ++k) {
                        if (k == i || m[k, i] == 0) continue;
                        double f = m[k, i] / m[i, i];
                        for (int j = i; j < 5; ++j) m[k, j] -= f * m[i, j];
                    }
                }
                return new double[] { m[0, 4] / m[0, 0], m[1, 4] / m[1, 1], m[2, 4] / m[2, 2], m[3, 4] / m[3, 3] };
            }

            // The patch in work: the points of the input under its corners, the directions there, and how far it bulges out of the hull of the corners at |d|.
            // The distance to a triangle is a convex function, so over the hull it is largest at a corner. Where a face runs nearly parallel to the patch, that decides
            // it at once; the 1-Lipschitz bound of its radius would split all of it down to the smallest patches (a wavy sheet: 100 million of them)
            readonly Vector3d[] under = new Vector3d[4], dir = new Vector3d[4];
            double bulge;
            void corners(Vector3d f0, Vector3d f1, Vector3d f2, Vector3d f3, Vector3d d0, Vector3d d1, Vector3d d2, Vector3d d3, double bulges)
            {
                under[0] = f0; under[1] = f1; under[2] = f2; under[3] = f3; dir[0] = d0; dir[1] = d1; dir[2] = d2; dir[3] = d3; bulge = bulges;
            }

            // a large piece is settled at once: proven to be near the result, or no point of it is on the offset surface (one triangle is nearer to all of it than |d|, as in open).
            // Its rectangle: x0 .. x1, y0 .. y1 along u and v from a, over a face with the normal n; its middle must be on the face
            public bool SettledFace(Vector3d a, Vector3d u, Vector3d v, Vector3d n, double x0, double x1, double y0, double y1, double error)
            {
                Vector3d p = a + 0.5 * (x0 + x1) * u + 0.5 * (y0 + y1) * v;
                double dx = x1 - x0, dy = y1 - y0;
                if (Crossing.Face(p, n, 0.5 * Math.Sqrt(dx * dx + dy * dy), error)) return true;
                corners(a + x0 * u + y0 * v, a + x1 * u + y0 * v, a + x0 * u + y1 * v, a + x1 * u + y1 * v, n, n, n, n, 0);
                return none_here(error);
            }

            // the same over the edge a + s e, s0 .. s1, with the directions d0 to d1, angle apart
            public bool SettledEdge(Vector3d a, Vector3d e, double s0, double s1, Vector3d d0, Vector3d d1, double angle, double error)
            {
                Vector3d p = a + 0.5 * (s0 + s1) * e;
                if (Crossing.Edge(p, e, 0.5 * (s1 - s0), d0, d1, angle, error)) return true;
                if (!(angle < 0.5 * Math.PI)) return false;
                Vector3d p0 = a + s0 * e, p1 = a + s1 * e;
                corners(p0, p1, p0, p1, d0, d0, d1, d1, arc_bulge(ad, angle));
                return none_here(error);
            }

            // (the triangle that was in the way of the proof is the likely one)
            bool none_here(double error)
            {
                return Crossing.Blocker != DMesh3.InvalidID && all_near(Crossing.Blocker, 0, ad, error);
            }

            public bool WholePatches = true;

            // the result is nearer than tol to every point of the patch in work: its ball of radius r at y is, or one triangle of the result is near to all of its corners.
            // (The ball alone needs r below tol also where the result is exactly right, so half the tolerance meant four times the patches, #3894)
            bool covered(Vector3d y, double r, double error)
            {
                if (!WholePatches) return r < tol && result.FindNearestTriangle(y, tol - r) != DMesh3.InvalidID;
                double sq;
                int near = result.FindNearestTriangle(y, out sq, tol);
                if (near == DMesh3.InvalidID) return false;
                if (r < tol && sq < (tol - r) * (tol - r)) return true;
                return hull_near(result.Mesh, near, under, dir, ad, bulge, tol - error - slack);
            }

            // every point of the patch, moved out by up, is nearer to the triangle than dist
            bool all_near(int tid, double up, double dist, double error)
            {
                return hull_near(input.Mesh, tid, under, dir, ad + up, (1 + up / ad) * bulge, dist - (1 + up / ad) * error - slack);
            }

            // the triangle a b c with ab its longest side; u, v: the axes along ab and to c; the rectangle x0 .. x1, y0 .. y1 in them
            public void Face(Vector3d a, Vector3d u, Vector3d v, Vector3d n, double lab, double foot, double height, double x0, double x1, double y0, double y1, double error, Known known = Known.Nothing)
            {
                // the triangle is widest at the rectangle's lower side
                double w0 = y0 / height, left = w0 * foot, right = lab - w0 * (lab - foot);
                if (x1 < left - slack || x0 > right + slack) return;
                x0 = Math.Max(x0, left); x1 = Math.Min(x1, right);
                if (!(x1 >= x0)) { double m = 0.5 * (x0 + x1); x0 = x1 = m; }
                double x = 0.5 * (x0 + x1), y = 0.5 * (y0 + y1), wx = y / height;
                bool on = x >= wx * foot && x <= lab - wx * (lab - foot);
                double dx = x1 - x0, dy = y1 - y0;
                corners(a + x0 * u + y0 * v, a + x1 * u + y0 * v, a + x0 * u + y1 * v, a + x1 * u + y1 * v, n, n, n, n, 0);
                if (!open(a + x * u + y * v, n, 0.5 * Math.Sqrt(dx * dx + dy * dy), error, on, ref known)) return;
                if (dx >= 2 * dy) { Face(a, u, v, n, lab, foot, height, x0, x, y0, y1, error, known); Face(a, u, v, n, lab, foot, height, x, x1, y0, y1, error, known); return; }
                if (dy >= 2 * dx) { Face(a, u, v, n, lab, foot, height, x0, x1, y0, y, error, known); Face(a, u, v, n, lab, foot, height, x0, x1, y, y1, error, known); return; }
                Face(a, u, v, n, lab, foot, height, x0, x, y0, y, error, known); Face(a, u, v, n, lab, foot, height, x, x1, y0, y, error, known);
                Face(a, u, v, n, lab, foot, height, x0, x, y, y1, error, known); Face(a, u, v, n, lab, foot, height, x, x1, y, y1, error, known);
            }

            // the arc from n towards b (both unit, normal to the edge), t0 .. t1 in angle, along the edge a + s e, s0 .. s1
            public void Edge(Vector3d a, Vector3d e, Vector3d n, Vector3d b, double s0, double s1, double t0, double t1, double error, Known known = Known.Nothing)
            {
                double s = 0.5 * (s0 + s1), t = 0.5 * (t0 + t1), ds = s1 - s0, dt = ad * (t1 - t0);
                Vector3d p0 = a + s0 * e, p1 = a + s1 * e, d0 = Math.Cos(t0) * n + Math.Sin(t0) * b, d1 = Math.Cos(t1) * n + Math.Sin(t1) * b;
                corners(p0, p1, p0, p1, d0, d0, d1, d1, arc_bulge(ad, t1 - t0));
                if (!open(a + s * e, Math.Cos(t) * n + Math.Sin(t) * b, 0.5 * Math.Sqrt(ds * ds + dt * dt), error, true, ref known)) return;
                if (ds >= dt) { Edge(a, e, n, b, s0, s, t0, t1, error, known); Edge(a, e, n, b, s, s1, t0, t1, error, known); }
                else { Edge(a, e, n, b, s0, s1, t0, t, error, known); Edge(a, e, n, b, s0, s1, t, t1, error, known); }
            }

            // The directions at vertex c, all together: those with no positive part along a spoke form a convex cone, the hull of its extreme rays, which are normal to two spokes each.
            // Settled if there is none, or if their small part of the sphere is near one point of the result or on the wrong side
            const int MostConeSpokes = 12;
            readonly List<Vector3d> rays = new List<Vector3d>();
            public bool SettledVertex(Vector3d c, List<Vector3d> spokes)
            {
                if (spokes.Count > MostConeSpokes) return false;
                rays.Clear();
                Vector3d sum = Vector3d.Zero;
                bool pair = false;
                for (int i = 0; i < spokes.Count; ++i)
                    for (int j = i + 1; j < spokes.Count; ++j) {
                        Vector3d x = spokes[i].Cross(spokes[j]);
                        double len = x.Length;
                        if (len < 1e-10) continue;      // (the same line: the pairs of either with the others give the rays, up to this angle)
                        if (len < 1e-4) return false;   // (the direction is not known well enough)
                        pair = true;
                        x /= len;
                        bool up = true, down = true;
                        for (int k = 0; k < spokes.Count && (up || down); ++k) {
                            double along = x.Dot(spokes[k]);
                            if (along > 1e-9) up = false;
                            if (along < -1e-9) down = false;
                        }
                        if (up) { rays.Add(x); sum += x; }
                        if (down) { rays.Add(-x); sum -= x; }
                    }
                if (!pair) return false;
                if (rays.Count == 0) return true;
                double length = sum.Length;
                if (!(length > 0.5)) return false;
                Vector3d m = sum / length;
                double least = 1;
                foreach (Vector3d x in rays) least = Math.Min(least, m.Dot(x));
                if (!(least > 0.5)) return false;       // (within a right angle around m the hull of the rays holds no direction farther from m than they are)
                double r = ad * (Math.Sqrt(2 * Math.Max(0, 1 - least)) + 1e-7) + slack;
                Vector3d y = c + ad * m;
                if (r < tol && result.FindNearestTriangle(y, tol - r) != DMesh3.InvalidID) return true;
                return r < 0.5 * ad && input.FindNearestTriangle(y, r) == DMesh3.InvalidID && input.IsInside(y) != side;
            }

            // the spherical triangle p q r of the directions at vertex c; spokes: the unit directions of its edges. v is nearest only for directions with no positive part along a spoke
            public void Vertex(Vector3d c, List<Vector3d> spokes, Vector3d p, Vector3d q, Vector3d r, Known known = Known.Nothing)
            {
                Vector3d m = (p + q + r).Normalized;
                double radius = Math.Sqrt(Math.Max(m.DistanceSquared(p), Math.Max(m.DistanceSquared(q), m.DistanceSquared(r))));   // (of a spherical triangle smaller than an octant, in chords: its corners are its farthest points)
                bool on = true;
                foreach (Vector3d s in spokes) {
                    double along = m.Dot(s);
                    if (along > radius + 1e-12) return;
                    if (along > 0) on = false;
                }
                if (Crossing != null && on && radius < 1 && ad * radius > 0.5 * h && clear_of(spokes, m, radius) && Crossing.Vertex(c, m, radius)) return;
                if (ad * radius <= 1.5 * tol || ad * radius <= h) {
                    corners(c, c, c, c, p, q, r, r, cap_bulge(ad, radius));
                    if (!open(c, m, ad * radius, 0, on, ref known)) return;
                }
                Vector3d pq = (p + q).Normalized, qr = (q + r).Normalized, rp = (r + p).Normalized;
                Vertex(c, spokes, p, pq, rp, known); Vertex(c, spokes, pq, q, qr, known); Vertex(c, spokes, rp, qr, r, known); Vertex(c, spokes, pq, qr, rp, known);
            }
        }

        // no direction within the chord radius of m has a positive part along a spoke
        static bool clear_of(List<Vector3d> spokes, Vector3d m, double radius)
        {
            foreach (Vector3d s in spokes)
                if (m.Dot(s) + radius > 0) return false;
            return true;
        }

        // how far an arc of this angle, and a cap whose points have directions within the chord radius of its middle, lie at most outside of the hull of their corners at |d|
        internal static double arc_bulge(double ad, double angle) { return ad * angle * angle / 8; }
        internal static double cap_bulge(double ad, double radius) { return 0.5 * ad * radius * radius; }

        // every point within bulge of the hull of the four points under[i] + reach dir[i] is nearer to the triangle than dist
        internal static bool hull_near(DMesh3 mesh, int tid, Vector3d[] under, Vector3d[] dir, double reach, double bulge, double dist)
        {
            dist -= bulge;
            if (!(dist > 0)) return false;
            for (int i = 0; i < 4; ++i)
                if (!(MeshQueries.TriDistanceSqr(mesh, tid, under[i] + reach * dir[i]) < dist * dist)) return false;
            return true;
        }

        // the unit normal of a triangle with the bound of its rounding error; false: too thin for a normal that is good enough at the distance ad with cells of size h
        // (a needle: every point of it is within width of its longest side, which sweeps a full circle)
        internal static bool unit_normal(DMesh3 mesh, int tid, double ad, double h, out Vector3d n, out double error, out double width)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            mesh.GetTriVertices(tid, ref a, ref b, ref c);
            Vector3d ab = b - a, ac = c - a;
            n = ab.Cross(ac);
            double len = n.Length, size = ab.Length * ac.Length;
            error = len > 0 ? 1e-15 * size / len : 1;       // (the cross product is off by a few 2^-53 of |ab| |ac|; the differences by one rounding each)
            double longest = Math.Max(Math.Max(ab.Length, ac.Length), (c - b).Length);
            width = longest > 0 ? (len + 1e-15 * size) / longest : 0;
            if (!(error < 1e-3) || face_error(error, ad, longest) > NeedleError * h) { error = 1; return false; }
            n = n / len;
            return true;
        }

        // the error of a point at the distance ad over a triangle, from that of its normal; also the gap of a flat edge to the next face (cover_edge)
        static double face_error(double error, double ad, double longest) { return 3 * error * (ad + 2 * longest) + 1e-15 * longest + 1e-14 * ad; }
        const double NeedleError = 1.0 / 2048;      // (in cells: small against the smallest patch)

        const double WholePatchBelow = 0.45;
        /// <summary> (tests) true: the check for missing surface asks for the ball around a patch only, as before #3894 </summary>
        [ThreadStatic] internal static bool BallsOnlyForTests;
        /// <summary> (tests) true: the check for missing surface searches the input for every patch, on the calls of this thread </summary>
        [ThreadStatic] internal static bool NoNearestHintForTests;

        internal static Cover cover_offset(DMesh3 input, DMeshAABBTree3 tree, DMesh3 result, double d, double h, double tol, bool parallel, Func<bool> cancelF, Func<Vector3d, bool> nearby = null, double block = 512, long thinLimit = -1, long mostPatches = MaxCoverPatches, Func<DMeshAABBTree3, CrossingProof> crossing = null)
        {
            double ad = Math.Abs(d), sign = d < 0 ? -1 : 1;
            var resultTree = new DMeshAABBTree3(result, true);
            var tids = new List<int>(input.TriangleIndices());
            var eids = new List<int>(input.EdgeIndices());
            var vids = new List<int>(input.VertexIndices());
            int nt = tids.Count, ne = eids.Count, nv = vids.Count;
            // blocks of about equal work, whatever the number of threads: elements, and of a large one some of its rows of patches
            var items = new List<PatchRows>();
            var starts = new List<int>();
            double load = block, first = 0;
            for (int i = 0; i < nt + ne + nv; ++i) {
                double rows, cols;
                if (i < nt) face_rows(input, tids[i], h, out rows, out cols);
                else if (i < nt + ne) edge_rows(input, eids[i - nt], h, out rows, out cols);
                else { rows = 1; cols = 8; }
                for (double r = 0; r < rows; ) {
                    if (load >= block) { starts.Add(items.Count); load = 0; }
                    double n = Math.Min(rows - r, Math.Max(1, Math.Ceiling((block - load) / cols)));
                    items.Add(new PatchRows { Element = i, From = r, To = r + n });
                    load += n * cols; r += n; first += n * cols;
                }
            }
            int blocks = starts.Count;
            starts.Add(items.Count);
            var done = new PatchSearch[blocks];
            long limit = (long)(PatchesPerFirst * Math.Max(block, 512));
            // (a first patch, half a cell wide, is mostly within the ball at the default tolerance, half a cell: asking for its corners as well gains nothing there)
            bool whole = tol < WholePatchBelow * h && !BallsOnlyForTests, useHint = !NoNearestHintForTests;
            int cappedFrom = turns_of(blocks);      // the first turn that is
            Action<int, int> one = (blk, turn) => {
                if (done[blk] != null && turn < cappedFrom) return;      // (done already, not capped)
                if (cancelF()) return;
                var s = new PatchSearch(tree, resultTree, d, h, tol, turn >= cappedFrom ? 0 : limit, cancelF) { Nearby = nearby, UseHint = useHint, ThinLimit = limit, WholePatches = whole, Crossing = crossing != null ? crossing(resultTree) : null };
                if (thinLimit >= 0) s.ThinLimit = thinLimit;
                for (int k = starts[blk]; k < starts[blk + 1]; ++k) {
                    PatchRows w = items[k];
                    if (w.Element < nt) cover_face(input, tids[w.Element], sign, ad, h, w.From, w.To, s);
                    else if (w.Element < nt + ne) cover_edge(input, eids[w.Element - nt], sign, ad, h, w.From, w.To, s);
                    else cover_vertex(input, vids[w.Element - nt - ne], s);
                }
                if (!s.Cancelled) done[blk] = s;
            };
            // (which blocks are capped depends on the turns before, all of them done, so not on the threads)
            int turns = turns_of(blocks), capped = 0;
            double used = 0, most = Math.Max(mostPatches, first);
            // first all of them at once (no thread waits at the end of a turn), as long as the limit is not reached: the same blocks are capped as below, none
            if (parallel && turns > 1) {
                long together = 0;
                gParallel.ForEach(Interval1i.Range(blocks), (k) => {
                    int blk = blocks - 1 - k;      // (the edges before the faces: a block of a long edge can take a second, and would run alone at the end)
                    if (System.Threading.Interlocked.Read(ref together) > most) return;
                    one(blk, 0);
                    if (done[blk] != null) System.Threading.Interlocked.Add(ref together, done[blk].Patches);
                });
                if (together <= most) turns = 0;
            }
            for (int turn = 0; turn < turns; ++turn) {
                int inTurn = (blocks - turn + turns - 1) / turns, t = turn;
                if (parallel) gParallel.ForEach(Interval1i.Range(inTurn), (i) => one(t + i * turns, t));
                else for (int i = 0; i < inTurn; ++i) one(t + i * turns, t);
                if (turn >= cappedFrom) capped += inTurn;
                else {
                    for (int blk = turn; blk < blocks; blk += turns) if (done[blk] != null) used += done[blk].Patches;
                    if (used > most) cappedFrom = turn + 1;
                }
            }
            var all = new Cover { Bound = tol, CappedBlocks = capped };
            foreach (PatchSearch s in done) {
                if (s == null) { all.Bound = double.PositiveInfinity; continue; }      // (cancelled)
                all.Missing.AddRange(s.Missing); all.Largest = Math.Max(all.Largest, s.Largest); all.Bound = Math.Max(all.Bound, s.Bound);
                all.Open.AddRange(s.Open); all.Patches += s.Patches; all.ThinPatches += s.ThinPatches; all.HintHits += s.HintHits; all.Thin.AddRange(s.Thin);
            }
            CoverPatchesForTests += all.Patches + all.ThinPatches;
            return all;
        }
        /// <summary> (tests) the patches that cover_offset tested, called on this thread, since it was last reset </summary>
        [ThreadStatic] internal static long CoverPatchesForTests;

        static int turns_of(int blocks) { return Math.Max(1, Math.Min(MostTurns, blocks / LeastBlocksPerTurn)); }

        // those of the points that are farther than tol from the result (a refined one can hold more of the surface than the one they were found with); largest: how far.
        // bound: raised if one is more than a cell farther, so it is not only the end of a tip
        static int thin_missing(List<ThinPatch> thin, DMesh3 result, double tol, double h, out double largest, ref double bound)
        {
            largest = 0;
            if (thin.Count == 0) return 0;
            var tree = new DMeshAABBTree3(result, true);
            int n = 0;
            double reach = 0;
            foreach (ThinPatch t in thin) {
                double sq;
                tree.FindNearestTriangle(t.At, out sq);
                double away = Math.Sqrt(sq);
                if (!(away > tol * (1 + 1e-9))) continue;
                n++; largest = Math.Max(largest, away); reach = Math.Max(reach, away + t.Radius);
            }
            if (largest > tol + h) bound = Math.Max(bound, reach);
            return n;
        }

        struct PatchRows { public int Element; public double From, To; }

        // the rows of patches of half a cell over a face, up from its longest side; cols: patches in the first
        static void face_rows(DMesh3 input, int tid, double h, out double rows, out double cols)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            input.GetTriVertices(tid, ref a, ref b, ref c);
            double longest = Math.Max((b - a).Length, Math.Max((c - b).Length, (a - c).Length)), area2 = (b - a).Cross(c - a).Length;
            rows = longest > 0 ? Math.Max(1, Math.Ceiling(area2 / longest / (0.5 * h))) : 1; cols = Math.Max(1, Math.Ceiling(longest / (0.5 * h)));
        }
        // the rows along an edge; cols: at most this many patches around it
        static void edge_rows(DMesh3 input, int eid, double h, out double rows, out double cols)
        {
            Index2i ev = input.GetEdgeV(eid);
            rows = Math.Max(1, Math.Ceiling(input.GetVertex(ev.a).Distance(input.GetVertex(ev.b)) / (0.5 * h))); cols = 8;
        }

        static void cover_face(DMesh3 input, int tid, double sign, double ad, double h, double from, double to, PatchSearch search)
        {
            Vector3d n; double error, width;
            if (!unit_normal(input, tid, ad, h, out n, out error, out width)) return;        // (a needle: its longest side does it)
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            input.GetTriVertices(tid, ref a, ref b, ref c);
            double lab = (b - a).Length, lbc = (c - b).Length, lca = (a - c).Length;
            if (lbc >= lab && lbc >= lca) { Vector3d t = a; a = b; b = c; c = t; lab = lbc; }
            else if (lca >= lab && lca >= lbc) { Vector3d t = a; a = c; c = b; b = t; lab = lca; }
            Vector3d u = (b - a) / lab, v = n.Cross(u);
            if (v.Dot(c - a) < 0) v = -v;
            double foot = (c - a).Dot(u), height = (c - a).Dot(v), side = 0.5 * h;
            if (!(height > 0)) return;
            double err = face_error(error, ad, lab);
            double rows, cols;
            face_rows(input, tid, h, out rows, out cols);
            Vector3d sn = sign * n;
            if (search.Crossing == null) {
                for (double r = from; r < to; ++r) {
                    double y0 = height * r / rows, y1 = height * (r + 1) / rows, left = y0 / height * foot, right = lab - y0 / height * (lab - foot);
                    cols = Math.Max(1, Math.Ceiling((right - left) / side));
                    for (double q = 0; q < cols; ++q)
                        search.Face(a, u, v, sn, lab, foot, height, left + (right - left) * q / cols, left + (right - left) * (q + 1) / cols, y0, y1, err);
                }
                return;
            }
            // (the proof counts at the middle of the piece, which has to be a point of the triangle: beside the slanted sides of a row it need not be. That of whole rows is)
            bool middleIsOn(double x0, double x1, double y0, double y1)
            {
                double x = 0.5 * (x0 + x1), w = 0.5 * (y0 + y1) / height;
                return x >= w * foot && x <= lab - w * (lab - foot);
            }
            void visitCols(double y0, double y1, double left, double right, double nCols, long q0, long q1)
            {
                double x0 = left + (right - left) * q0 / nCols;
                double x1 = left + (right - left) * q1 / nCols;
                if (q1 - q0 > 1) {
                    if (middleIsOn(x0, x1, y0, y1) && search.SettledFace(a, u, v, sn, x0, x1, y0, y1, err)) return;
                    long qm = (q0 + q1) >> 1;
                    visitCols(y0, y1, left, right, nCols, q0, qm);
                    visitCols(y0, y1, left, right, nCols, qm, q1);
                    return;
                }
                search.Face(a, u, v, sn, lab, foot, height, x0, x1, y0, y1, err);
            }
            void visitRows(long r0, long r1)
            {
                double y0 = height * r0 / rows, y1 = height * r1 / rows;
                if (r1 - r0 > 1) {
                    double w0 = y0 / height, w1 = y1 / height;
                    double xLo = Math.Min(w0 * foot, w1 * foot);
                    double xHi = Math.Max(lab - w0 * (lab - foot), lab - w1 * (lab - foot));
                    if (search.SettledFace(a, u, v, sn, xLo, xHi, y0, y1, err)) return;
                    long rm = (r0 + r1) >> 1;
                    visitRows(r0, rm);
                    visitRows(rm, r1);
                    return;
                }
                double left = y0 / height * foot, right = lab - y0 / height * (lab - foot);
                long nCols = (long)Math.Max(1, Math.Ceiling((right - left) / side));
                visitCols(y0, y1, left, right, nCols, 0, nCols);
            }
            if ((long)to > (long)from) visitRows((long)from, (long)to);
        }

        static void cover_edge(DMesh3 input, int eid, double sign, double ad, double h, double from, double to, PatchSearch search)
        {
            Index2i ev = input.GetEdgeV(eid), et = input.GetEdgeT(eid);
            Vector3d a = input.GetVertex(ev.a), b = input.GetVertex(ev.b), e = b - a;
            double len = e.Length;
            if (!(len > 0)) return;
            e = e / len;
            Vector3d n0, n1; double e0, e1, w0, w1, t0 = 0, t1;
            bool two = et.b != DMesh3.InvalidID;
            bool ok = unit_normal(input, et.a, ad, h, out n0, out e0, out w0);
            bool ok1 = unit_normal(input, two ? et.b : et.a, ad, h, out n1, out e1, out w1);
            double needle = Math.Max(ok ? 0 : w0, ok1 ? 0 : w1);
            ok = ok && ok1 && two;
            Vector3d c;
            double err;
            if (ok) {
                // from the first face's normal towards the direction out of that face
                n0 = sign * n0; n1 = sign * n1;
                int o = IndexUtil.find_tri_other_vtx(ev.a, ev.b, input.GetTriangle(et.a));
                Vector3d into = input.GetVertex(o) - a;
                c = e.Cross(n0).Normalized;
                if (c.Dot(into) > 0) c = -c;
                double y = n1.Dot(c), x = n1.Dot(n0);
                err = 2 * (e0 + e1) + 1e-14;
                if (y < -err) return;           // reflex on this side: every direction between is nearer to a face
                t1 = Math.Atan2(Math.Max(y, 0), x);
                if (t1 <= err) return;          // flat: the closed face patches hold it, up to the slack of their radius
                err = ad * err;
            } else {
                // no usable normal: the full circle
                Vector3d.MakePerpVectors(ref e, out n0, out c);
                t1 = 2 * Math.PI; err = needle;
            }
            double rows, cols, arcs = Math.Max(1, Math.Ceiling(ad * (t1 - t0) / (0.5 * h)));
            edge_rows(input, eid, h, out rows, out cols);
            double eErr = err + 1e-15 * len;
            if (search.Crossing == null) {
                for (double i = from; i < to; ++i)
                    for (double j = 0; j < arcs; ++j)
                        search.Edge(a, e, n0, c, len * i / rows, len * (i + 1) / rows, t1 * j / arcs, t1 * (j + 1) / arcs, eErr);
                return;
            }
            Vector3d dirEnd = Math.Cos(t1) * n0 + Math.Sin(t1) * c;
            void visitEdge(long i0, long i1)
            {
                double s0 = len * i0 / rows, s1 = len * i1 / rows;
                if ((i1 - i0) * arcs > 1 && search.SettledEdge(a, e, s0, s1, n0, dirEnd, t1, eErr)) return;
                if (i1 - i0 > 1) {
                    long im = (i0 + i1) >> 1;
                    visitEdge(i0, im);
                    visitEdge(im, i1);
                    return;
                }
                for (double j = 0; j < arcs; ++j)
                    search.Edge(a, e, n0, c, s0, s1, t1 * j / arcs, t1 * (j + 1) / arcs, eErr);
            }
            if ((long)to > (long)from) visitEdge((long)from, (long)to);
        }

        static void cover_vertex(DMesh3 input, int vid, PatchSearch search)
        {
            Vector3d c = input.GetVertex(vid);
            var spokes = new List<Vector3d>();
            foreach (int w in input.VtxVerticesItr(vid)) {
                Vector3d s = input.GetVertex(w) - c;
                double len = s.Length;
                if (len > 0) spokes.Add(s / len);
            }
            if (spokes.Count == 0 || (search.Crossing != null && search.SettledVertex(c, spokes))) return;
            for (int o = 0; o < 8; ++o)
                search.Vertex(c, spokes, new Vector3d((o & 1) == 0 ? 1 : -1, 0, 0), new Vector3d(0, (o & 2) == 0 ? 1 : -1, 0), new Vector3d(0, 0, (o & 4) == 0 ? 1 : -1));
        }

        // the cells of the triangles that were not certified in a rejected round, with the 26 around each: they join the finer ones when it is repeated
        internal sealed class RejectedCells
        {
            // (after the finest factor no other round needs what is left of the work limit. A repeat contours only its new cells, and the limit still ends it. A real model needed the fourth, #3894)
            const int MaxRepeats = 3, MaxFinestRepeats = 8;
            internal const int MaxWayCells = 1 << 20;       // (the way of about 1,000 cells through a grid of 300: beyond it the way ends early)
            int wayFrom, wayCount;
            readonly HashSet<long> keys = new HashSet<long>(EdgeKeyComparer.Instance);
            readonly List<Vector3i> all = new List<Vector3i>(), last = new List<Vector3i>();
            readonly Vector3i end;
            int factor, repeats, uncertified; double deviation; bool followed;
            // end: the last cells that hold a part of the contour
            public RejectedCells(Vector3i end) { this.end = end; }

            // adds bad, and gives all of the cells back in it; true: some are new, so that the round at the factor F is worth repeating. unc and dev: the uncertified triangles and
            // the deviation of the rejected round. Both the same as before: the border of the finer cells only moved along a straight edge or a thin part that looks the same
            // everywhere, and would do so at each repeat. Then once the cells along that way up to its end, and no more repeats if that is no better
            public bool Add(List<Vector3i> bad, int F, int unc, double dev)
            {
                if (F != factor) { factor = F; repeats = 0; followed = false; wayCount = 0; }
                bool same = repeats > 0 && unc == uncertified && Math.Abs(dev - deviation) <= 1e-6 * dev && bad.Count == last.Count, stop = same && followed;
                uncertified = unc; deviation = dev;
                if (stop) {     // (the way was no help: without its cells, the rounds at the finer factors have more of the limit on their number)
                    for (int i = wayFrom; i < wayFrom + wayCount; ++i) keys.Remove(pack(all[i].x, all[i].y, all[i].z));
                    all.RemoveRange(wayFrom, wayCount);
                    wayCount = 0;
                }
                int before = all.Count;
                foreach (Vector3i c in bad) around(c);
                if (same && !stop) {
                    wayFrom = all.Count;
                    for (int i = 0; i < bad.Count && all.Count - wayFrom < MaxWayCells; ++i) {
                        Vector3i way = bad[i] - last[i];
                        int m = Math.Max(Math.Abs(way.x), Math.Max(Math.Abs(way.y), Math.Abs(way.z)));
                        if (m == 0) continue;
                        var c = bad[i];
                        for (int t = 1; c.x >= 0 && c.y >= 0 && c.z >= 0 && c.x <= end.x && c.y <= end.y && c.z <= end.z && all.Count - wayFrom < MaxWayCells; ++t) {
                            c = new Vector3i(bad[i].x + (int)Math.Round((double)t * way.x / m), bad[i].y + (int)Math.Round((double)t * way.y / m), bad[i].z + (int)Math.Round((double)t * way.z / m));
                            around(c);
                        }
                    }
                    wayCount = all.Count - wayFrom;
                    followed = true;
                }
                last.Clear(); last.AddRange(bad);
                bad.Clear(); bad.AddRange(all);
                return all.Count > before && ++repeats <= (F >= FinestRound ? MaxFinestRepeats : MaxRepeats) && !stop;
            }
            void around(Vector3i c)
            {
                for (int q = 0; q < 27; ++q) {
                    var o = new Vector3i(c.x - 1 + q % 3, c.y - 1 + (q / 3) % 3, c.z - 1 + q / 9);
                    if (o.x >= 0 && o.y >= 0 && o.z >= 0 && keys.Add(pack(o.x, o.y, o.z))) all.Add(o);
                }
            }
        }
        internal int SeamsRejected;
        const int MaxWiderParts = 4;
        int rejectedUnc; double rejectedDev;      // of the last round rejected as "bound not lower"

        // One contour with the cells around the missing points (and those of prior) at h / F; null: rejected. The region grows through every coarse face that the
        // finer surface crosses where the coarse grid sees no crossing, so that the transition to the coarse cells joins the same surface on both sides.
        // previous: a round at the same factor on the same grid whose cells are all among those of this one (kept or rejected): only what the new cells change is contoured
        DMesh3 refine_missing(DualContouring dc, LocalBase local, Func<Vector3i, double> nodeValue, Vector3d origin, double h, DMeshAABBTree3 tree, DMesh3 input, DMesh3 first,
            List<Vector3d> missing, List<Vector3i> badCells, double d, double tol, int F, ref List<Vector3i> region, ref double dev, ref int unc, ref bool free, out Func<Vector3d, bool> nearby, MissingRound round, MissingRound previous = null)
        {
            nearby = null;
            if (ForeseeWork && previous != null && region != null && ReferenceEquals(region, previous.Cells) && F == 2 * previous.F
                && over_work_limit(first.TriangleCount / TrianglesPerCell + ExpectedGrowth * (long)previous.FineCells.Count)
                && over_work_limit(first.TriangleCount / TrianglesPerCell + 3 * sampled_fine_cells(previous.Cells, tree, fine_node_value(tree, nodeValue, origin, h, d, F), origin, h, Math.Abs(d), F) / 4)) {
                RefineRejectReason = "work limit"; ++RoundsForeseen;
                return null;
            }
            double ad = Math.Abs(d), hf = h / F;
            int log2F = log2(F);
            Func<Vector3i, double> fine = fine_node_value(tree, nodeValue, origin, h, d, F);
            var keys = new HashSet<long>(EdgeKeyComparer.Instance);
            var cells = new List<Vector3i>();
            Action<int, int, int> add = (i, j, l) => {
                if (i < 0 || j < 0 || l < 0) return;
                if (keys.Add(pack(i, j, l))) cells.Add(new Vector3i(i, j, l));
            };
            bool repeated = previous != null && previous.Mesh != null && previous.F == F, redo = repeated && ReuseRounds;
            if (repeated) foreach (Vector3i c in previous.Cells) add(c.x, c.y, c.z);
            int known = redo ? cells.Count : 0;
            if (region != null) foreach (Vector3i c in region) add(c.x, c.y, c.z);
            foreach (Vector3d y in missing) {
                Vector3i c = cell_at(y, origin, h);
                int a = round.Around;
                for (int i = -a; i <= a; ++i) for (int j = -a; j <= a; ++j) for (int l = -a; l <= a; ++l) add(c.x + i, c.y + j, c.z + l);
            }
            foreach (Vector3i c in badCells) add(c.x, c.y, c.z);
            var fineCells = new List<Vector3i>();
            if (round.FineCells != null) { cells = round.Cells; fineCells = round.FineCells; }      // (known from the call before)
            if (round.OnlyCells && !round.Always && cells.Count > LargeGap && !worthwhile(round, cells, missing, tree, fine, origin, h, ad, F)) return null;
            // the cells in layers: each layer in parallel, its finds and the cells it adds in the order of its cells (cells grows)
            long evaluations = 0;
            if (redo) fineCells.AddRange(previous.FineCells);
            int knownFine = redo ? fineCells.Count : 0;
            long perRound = first.TriangleCount / TrianglesPerCell;
            for (int from = round.FineCells != null ? cells.Count : known; from < cells.Count; ) {
                if (CancelF()) return null;
                int start = from, n = Math.Min(cells.Count - from, 4096);
                from += n;
                var found = new List<Vector3i>[n];
                var grow = new int[n];
                Action<int> one = (i) => {
                    Vector3i c = cells[start + i];
                    var own = new List<Vector3i>();
                    long count = 0;
                    crossed_fine_cells(tree, fine, origin, h, ad, new Vector3i(F * c.x, F * c.y, F * c.z), F, F, own, ref count);
                    Interlocked.Add(ref evaluations, count);
                    if (own.Count == 0) return;
                    found[i] = own;
                    for (int f = 0; f < 6; ++f)
                        if (hidden_crossing(nodeValue, fine, own, c, f >> 1, f & 1, F)) grow[i] |= 1 << f;
                };
                if (UseParallel) gParallel.ForEach(Interval1i.Range(n), one);
                else for (int i = 0; i < n; ++i) one(i);
                // (time: the evaluations; memory: about 2 KB for each cell of the contour, against 430 bytes for a stored node of the first grid)
                if (evaluations > 8.0 * MaxStoredNodes || fineCells.Count > (round.Limit > 0 ? round.Limit : MaxFineCells)) { RefineRejectReason = "node limit"; return null; }
                if (over_work_limit(perRound + fineCells.Count - knownFine)) { RefineRejectReason = "work limit"; return null; }
                for (int i = 0; i < n; ++i) {
                    if (found[i] == null) continue;
                    fineCells.AddRange(found[i]);
                    for (int f = 0; f < 6; ++f)
                        if ((grow[i] & (1 << f)) != 0) {
                            Vector3i o = cells[start + i];
                            o[f >> 1] += (f & 1) == 0 ? -1 : 1;
                            add(o.x, o.y, o.z);
                        }
                }
            }
            round.Cells = cells; round.FineCells = fineCells; round.Fine = fine;
            if (round.OnlyCells) return null;
            if (local != null && local.MakeSmall != null) {
                bool changed;
                if (!local.MakeSmall(cells, out changed)) { if (!CancelF()) { RefineRejectReason = "seam"; ++SeamsRejected; } return null; }
                if (changed) { redo = false; known = knownFine = 0; }      // (the round before is on other cells)
            }
            // no fine cell crossed at any missing point: still too coarse for the part, and the contour would be the one before
            bool any = round.Always || redo;
            var crossed = new HashSet<long>(EdgeKeyComparer.Instance);
            if (!any) foreach (Vector3i c in fineCells) crossed.Add(pack(c.x, c.y, c.z));
            for (int i = 0; i < missing.Count && !any; ++i) {
                Vector3d y = missing[i];
                int fi = (int)Math.Floor((y.x - origin.x) / hf), fj = (int)Math.Floor((y.y - origin.y) / hf), fl = (int)Math.Floor((y.z - origin.z) / hf);
                for (int q = 0; q < 27 && !any; ++q) {
                    int ci = fi - 1 + q % 3, cj = fj - 1 + (q / 3) % 3, cl = fl - 1 + q / 9;
                    any = ci >= 0 && cj >= 0 && cl >= 0 && crossed.Contains(pack(ci, cj, cl));
                }
            }
            if (!any) return null;
            Comparison<Vector3i> order = (a, b) => a.z != b.z ? a.z.CompareTo(b.z) : (a.y != b.y ? a.y.CompareTo(b.y) : a.x.CompareTo(b.x));
            List<Vector3i> newCells = redo ? cells.GetRange(known, cells.Count - known) : null;
            sort_from(cells, known, order); sort_from(fineCells, knownFine, order);
            int unc2 = 0; double dev2 = 0;
            var bad = new List<Vector3d>();
            RefineRejectReason = "";
            round.F = F;
            if (over_work_limit(perRound + fineCells.Count - knownFine)) { RefineRejectReason = "work limit"; return null; }
            missingRefineCells += perRound + fineCells.Count - knownFine;
            DMesh3 joined = null;
            bool free2 = local != null && local.CoarseFree;
            if (redo && local != null) {
                var from = new LocalBase { Coarse = previous.Mesh, CoarseBad = previous.Bad, CoarseDev = previous.Dev, CoarseFree = previous.Free, Previous = previous, Cells = local.Cells, OnlyPart = local.OnlyPart, Contour = local.Contour,
                    Finest = local.Finest, Steps = local.Steps, Per = local.Per };
                for (int attempt = 0; attempt < 2 && joined == null && (attempt == 0 || from.Misfit.Count > 0); ++attempt) {
                    foreach (Vector3i c in from.Misfit) if (c.x >= 0 && c.y >= 0 && c.z >= 0) newCells.Add(c);
                    RefineRejectReason = ""; bad.Clear(); dev2 = 0; unc2 = 0;
                    joined = refine_local(from, origin, h, tree, input, first, local.Steps ? holding(newCells, fineCells, F) : newCells, cells, fineCells, fine, d, tol, F, ref dev2, ref unc2, bad, out nearby, round);
                    if (CancelF() || at_limit(RefineRejectReason)) return null;
                }
                if (joined != null) { free2 = true; ++ReusedRounds; }
                else {      // (the parts do not fit, or a triangle is flat: as without the round before)
                    RefineRejectReason = ""; bad.Clear(); dev2 = 0; unc2 = 0;
                    if (over_work_limit(knownFine)) { RefineRejectReason = "work limit"; return null; }
                    missingRefineCells += knownFine;
                }
            }
            if (joined == null) {
                bool onlyPart = local != null && local.OnlyPart;      // (there is no contour of the whole: where the two parts split a quad along different diagonals, the part is taken wider)
                List<Vector3i> replaced = local != null && local.Steps ? holding(cells, fineCells, F) : cells;      // (an empty cell changes no triangle; its missing points are checked again all the same)
                for (int attempt = 0; joined == null && attempt < (onlyPart ? MaxWiderParts : 1); ++attempt) {
                    if (attempt > 0) {
                        if (local.Misfit.Count == 0) break;
                        if (attempt == 1) replaced = new List<Vector3i>(cells);
                        foreach (Vector3i c in local.Misfit) if (c.x >= 0 && c.y >= 0 && c.z >= 0) replaced.Add(c);
                        RefineRejectReason = ""; bad.Clear(); dev2 = 0; unc2 = 0;
                    }
                    if (onlyPart) local.Misfit.Clear();
                    bool changed;
                    if (attempt > 0 && local.MakeSmall != null && (!local.MakeSmall(replaced, out changed) || CancelF())) break;
                    joined = refine_local(local, origin, h, tree, input, first, replaced, cells, fineCells, fine, d, tol, F, ref dev2, ref unc2, bad, out nearby, round);
                    if (CancelF() || at_limit(RefineRejectReason)) return null;
                }
            }
            if (CancelF() || RefineRejectReason != "") return null;
            if (joined != null) {
                round.Mesh = joined; round.Free = free2; round.Nearby = nearby;
                next_cells(bad, origin, h, badCells);
                if (!(dev2 <= Math.Max(tol, dev))) { RefineRejectReason = "bound not lower"; rejectedUnc = unc2; rejectedDev = dev2; return null; }
                dev = dev2; unc = unc2; region = cells; free = free2;
                return joined;
            }
            if (dc == null) { RefineRejectReason = "seam"; ++SeamsRejected; return null; }      // (the finest cells: only as a part)
            long whole = first.TriangleCount / 2;      // (the contour of the whole grid)
            if (over_work_limit(whole)) { RefineRejectReason = "work limit"; return null; }
            missingRefineCells += whole;
            dc.SetRefinement(F, cells, fineCells, fine);
            if (!dc.IndicesFit()) { RefineRejectReason = "node limit"; return null; }
            dc.Generate();
            DMesh3 second = dc.Mesh;
            if (CancelF() || second == null) return null;
            collapse_flat(second, 0);
            string reject = refined_reject_reason(dc, first, second, SelfIntersectionFree);
            if (reject != "") { RefineRejectReason = reject; return null; }
            var badTids = new List<int>();
            dev2 = band_deviation(input, tree, second, d, tol, MaxBandSplitDepth, UseParallel, out unc2, badTids, ExtraCertifyDepth, CancelF, round.Dev = new double[second.MaxTriangleID], 0, missingWork);
            if (missingWork != null && missingWork.Over) { RefineRejectReason = "work limit"; return null; }
            round.Bad = badTids; round.Mesh = second; round.Free = dc.SelfIntersectionFree;
            add_corners(second, badTids, bad);
            next_cells(bad, origin, h, badCells);
            if (!(dev2 <= Math.Max(tol, dev))) { RefineRejectReason = "bound not lower"; rejectedUnc = unc2; rejectedDev = dev2; return null; }
            dev = dev2; unc = unc2; region = cells; free = dc.SelfIntersectionFree;
            return second;
        }

        // the cells that one of the finer cells lies in, in their order
        static List<Vector3i> holding(List<Vector3i> cells, List<Vector3i> fineCells, int F)
        {
            var held = new HashSet<long>(EdgeKeyComparer.Instance);
            foreach (Vector3i c in fineCells) held.Add(pack(c.x / F, c.y / F, c.z / F));
            return cells.FindAll(c => held.Contains(pack(c.x, c.y, c.z)));
        }

        // about how many finer cells the surface crosses in these cells, from every sixteenth of them (all of a few)
        long sampled_fine_cells(List<Vector3i> cells, DMeshAABBTree3 tree, Func<Vector3i, double> fine, Vector3d origin, double h, double ad, int F)
        {
            int step = MathUtil.Clamp(cells.Count / LeastSample, 1, ForecastSample), n = (cells.Count + step - 1) / step;
            long found = 0;
            Action<int> one = (i) => {
                if (CancelF()) return;
                Vector3i c = cells[i * step];
                var own = new List<Vector3i>();
                long count = 0;
                crossed_fine_cells(tree, fine, origin, h, ad, new Vector3i(F * c.x, F * c.y, F * c.z), F, F, own, ref count);
                Interlocked.Add(ref found, own.Count);
            };
            if (UseParallel) gParallel.ForEach(Interval1i.Range(n), one);
            else for (int i = 0; i < n; ++i) one(i);
            return found * step;
        }

        // the part of list from there on, sorted into the sorted part before it
        static void sort_from(List<Vector3i> list, int from, Comparison<Vector3i> order)
        {
            if (from == 0) { list.Sort(order); return; }
            if (from == list.Count) return;
            List<Vector3i> added = list.GetRange(from, list.Count - from);
            added.Sort(order);
            for (int i = from - 1, j = added.Count - 1, to = list.Count - 1; j >= 0; --to)
                list[to] = i >= 0 && order(list[i], added[j]) > 0 ? list[i--] : added[j--];
        }

        // A flat triangle (below twice the area that NotCleanReason calls degenerate) with a short edge: one or two in a million of the finest ones, and small groups at the edge of a
        // tip, where the vertices of several cells come together. An edge is collapsed where that leaves fewer flat triangles and nothing crosses. Only among the triangles
        // from tid from on; where it is not possible the triangle stays, and the round is rejected
        internal static int collapse_flat(DMesh3 mesh, int from)
        {
            double diag = mesh.GetBounds().DiagonalLength, floor = 2e-12 * diag * diag;
            var queue = new Queue<int>(mesh.TriangleIndices().Where(t => t >= from && mesh.GetTriArea(t) < floor));
            int collapsed = 0;
            if (queue.Count == 0) return 0;
            var near = new TrianglesNear(mesh);
            while (queue.Count > 0) {
                int t = queue.Dequeue();
                if (!mesh.IsTriangle(t) || !(mesh.GetTriArea(t) < floor)) continue;
                Index3i v = mesh.GetTriangle(t);
                foreach (int k in new[] { 0, 1, 2 }.OrderBy(i => mesh.GetVertex(v[i]).DistanceSquared(mesh.GetVertex(v[(i + 1) % 3])))) {
                    int a = v[k], b = v[(k + 1) % 3];
                    int kept = collapse_into(mesh, a, b, from, floor, near) ? a : collapse_into(mesh, b, a, from, floor, near) ? b : DMesh3.InvalidID;
                    if (kept == DMesh3.InvalidID) continue;
                    ++collapsed;
                    // (one more try for those around it: each collapse leaves fewer, so this ends)
                    foreach (int n in mesh.VtxTrianglesItr(kept)) if (mesh.GetTriArea(n) < floor) queue.Enqueue(n);
                    break;
                }
            }
            return collapsed;
        }

        // the triangles whose box may touch a given one, while some are collapsed: from a tree over the mesh as it was, and all those that changed
        sealed class TrianglesNear
        {
            readonly DMesh3 mesh; readonly DMeshAABBTree3 tree;
            public readonly HashSet<int> Moved = new HashSet<int>();
            public TrianglesNear(DMesh3 m) { mesh = m; tree = new DMeshAABBTree3(new DMesh3(m), true); }
            public List<int> Find(AxisAlignedBox3d box)
            {
                var found = new List<int>(Moved.Where(t => mesh.IsTriangle(t) && touch(box, mesh.GetTriBounds(t))));
                tree.DoTraversal(new DMeshAABBTree3.TreeTraversal {
                    NextBoxDF = (b, depth) => touch(box, b),
                    NextTriangleF = (t) => { if (mesh.IsTriangle(t) && !Moved.Contains(t) && touch(box, mesh.GetTriBounds(t))) found.Add(t); }
                });
                found.Sort();
                return found;
            }
            // (not Intersects, which is false where they only touch: a triangle in the plane of a side of the box)
            static bool touch(AxisAlignedBox3d a, AxisAlignedBox3d b)
            {
                return a.Min.x <= b.Max.x && b.Min.x <= a.Max.x && a.Min.y <= b.Max.y && b.Min.y <= a.Max.y && a.Min.z <= b.Max.z && b.Min.z <= a.Max.z;
            }
        }

        // moves the triangles of vertex gone to vertex keep, if fewer of them are flat then
        static bool collapse_into(DMesh3 mesh, int keep, int gone, int from, double floor, TrianglesNear near)
        {
            Vector3d p = mesh.GetVertex(keep);
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            int flat = 0;
            foreach (int t in mesh.VtxTrianglesItr(gone)) {
                if (t < from) return false;
                Index3i v = mesh.GetTriangle(t);
                if (mesh.GetTriArea(t) < floor) --flat;
                if (v.a == keep || v.b == keep || v.c == keep) continue;
                Vector3d a = v.a == gone ? p : mesh.GetVertex(v.a), b = v.b == gone ? p : mesh.GetVertex(v.b), c = v.c == gone ? p : mesh.GetVertex(v.c);
                if (0.5 * (b - a).Cross(c - a).Length < floor) ++flat;
                box.Contain(a); box.Contain(b); box.Contain(c);
            }
            if (flat >= 0) return false;
            // the triangles near the moved ones, with these in their new place: nothing may cross there
            var part = DMesh3.WithoutNormals();
            var map = new Dictionary<int, int>();
            foreach (int t in near.Find(box).Union(mesh.VtxTrianglesItr(gone)).ToList()) {
                Index3i v = mesh.GetTriangle(t);
                for (int i = 0; i < 3; ++i) if (v[i] == gone) v[i] = keep;
                if (v.a == v.b || v.b == v.c || v.c == v.a) continue;
                for (int i = 0; i < 3; ++i) {
                    int id;
                    if (!map.TryGetValue(v[i], out id)) map[v[i]] = id = part.AppendVertex(mesh.GetVertex(v[i]));
                    v[i] = id;
                }
                if (part.AppendTriangle(v) < 0) return false;
            }
            if (MeshRepairMetrics.HasSelfIntersections(part)) return false;
            DMesh3.EdgeCollapseInfo info;
            if (mesh.CollapseEdge(keep, gone, out info) != MeshResult.Ok) return false;
            near.Moved.UnionWith(mesh.VtxTrianglesItr(keep));
            return true;
        }

        static void add_corners(DMesh3 mesh, List<int> tids, List<Vector3d> corners)
        {
            foreach (int tid in tids) {
                Index3i t = mesh.GetTriangle(tid);
                for (int k = 0; k < 3; ++k) corners.Add(mesh.GetVertex(t[k]));
            }
        }
        // the cells of the corners of triangles that are not certified: they join the next, finer region
        static void next_cells(List<Vector3d> corners, Vector3d origin, double h, List<Vector3i> cells)
        {
            cells.Clear();
            foreach (Vector3d v in corners) {
                Vector3i c = cell_at(v, origin, h);
                if (cells.Count == 0 || cells[cells.Count - 1] != c) cells.Add(c);
            }
        }
        static Vector3i cell_at(Vector3d v, Vector3d origin, double h) { return new Vector3i((int)Math.Floor((v.x - origin.x) / h), (int)Math.Floor((v.y - origin.y) / h), (int)Math.Floor((v.z - origin.z) / h)); }

        // the fine cells of the cube of size^3 fine cells at lo with a sign change; F = d - sd is 1-Lipschitz, so a cube whose centre is farther from the offset surface than its half diagonal has none
        internal static void crossed_fine_cells(DMeshAABBTree3 tree, Func<Vector3i, double> fine, Vector3d origin, double h, double ad, Vector3i lo, int size, int F, List<Vector3i> found, ref long evaluations)
        {
            double hf = h / F;
            if (size > 1) {
                double half = 0.5 * size;
                var c = new Vector3d(origin.x + hf * (lo.x + half), origin.y + hf * (lo.y + half), origin.z + hf * (lo.z + half));
                double r = 0.8661 * size * hf, sq;
                ++evaluations;
                int t = tree.FindNearestTriangle(c, out sq, ad + 1.01 * r);
                if (t == DMesh3.InvalidID || Math.Sqrt(sq) < ad - r) return;
                int s = size / 2;
                for (int o = 0; o < 8; ++o)
                    crossed_fine_cells(tree, fine, origin, h, ad, new Vector3i(lo.x + s * (o & 1), lo.y + s * ((o >> 1) & 1), lo.z + s * ((o >> 2) & 1)), s, F, found, ref evaluations);
                return;
            }
            bool any = false, all = true;
            for (int q = 0; q < 8; ++q) {
                bool ins = fine(new Vector3i(lo.x + (q & 1), lo.y + ((q >> 1) & 1), lo.z + ((q >> 2) & 1))) > 0;
                any |= ins; all &= ins;
            }
            evaluations += 2;
            if (any && !all) found.Add(lo);
        }

        // does the finer surface cross the face of coarse cell c where the coarse grid cannot see it: a sign change on a face whose four corners agree, or two on one of its edges
        internal static bool hidden_crossing(Func<Vector3i, double> coarse, Func<Vector3i, double> fine, List<Vector3i> fineCells, Vector3i c, int axis, int side, int F)
        {
            int u = (axis + 1) % 3, v = (axis + 2) % 3, plane = F * (c[axis] + side);
            int inside = 0;
            for (int q = 0; q < 4; ++q) {
                Vector3i n = c;
                n[axis] += side; n[u] += q & 1; n[v] += q >> 1;
                if (coarse(n) > 0) ++inside;
            }
            bool uniform = inside == 0 || inside == 4;
            if (uniform) {
                for (int i = 0; i < fineCells.Count; ++i) {
                    Vector3i f = fineCells[i];
                    if (f[axis] + side != plane) continue;
                    for (int q = 0; q < 4; ++q) {
                        Vector3i n = f;
                        n[axis] = plane; n[u] += q & 1; n[v] += q >> 1;
                        if ((fine(n) > 0) != (inside == 4)) return true;
                    }
                }
                return false;
            }
            for (int e = 0; e < 4; ++e) {
                int along = e < 2 ? u : v, other = e < 2 ? v : u, changes = 0;
                bool last = false;
                for (int k = 0; k <= F; ++k) {
                    Vector3i n = new Vector3i(F * c.x, F * c.y, F * c.z);
                    n[axis] = plane; n[along] += k; n[other] += (e & 1) * F;
                    bool ins = fine(n) > 0;
                    if (k > 0 && ins != last) ++changes;
                    last = ins;
                }
                if (changes > 1) return true;
            }
            return false;
        }
    }
}
