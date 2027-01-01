// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using g3;

namespace gs
{
    public partial class MeshAlphaWrap
    {
        // ---- post-processing ----

        // ---- refinement at non-manifold spots ----

        // The paper's carving gives an immersed, not an embedded, surface: it can pinch at edges and vertices (Section 8).
        // The manifold step (make_manifold) moves outside cells inside until the surface is a 2-manifold, which puts
        // their facets on the result. These were never gates: circumradius above alpha (they were carved through such
        // facets), so no angle bound, and the result moves farther out (MeshRepair-400 wrap cases and an 800 mesh
        // Thingi10K sample: every result triangle below the angle bound came from them). Here, each outside cell the
        // manifold step would move inside (found by a trial run on a copy of the labels) gets a Steiner point on the offset
        // surface, and the refinement continues; its new cells are carved through gates as usual. Most pinches disappear
        // within a few rounds; the manifold step handles the rest. The points keep the separation of the class doc:
        //   - the projection of the cell's circumcenter onto the offset surface, if it lies at least
        //     min(offset, alpha - offset) inside the circumsphere (depth in floating point, inside exactly);
        //   - otherwise the first crossing of the offset surface on the dual edge of a facet towards an inside cell, if that
        //     facet's circumradius is at least that much: the point is the center of an empty ball through the facet's
        //     vertices, at least as large as the facet's circumcircle.
        // Terminates: at most MaxNonManifoldRounds rounds (SkipNearFacets: MaxNonManifoldRoundsNear), each inserts at least one point (or, with
        // SkipNearFacets, marks a new grid cell for the full rule) or ends the loop.
        /// <summary>
        /// (tests) the pinch refinement before the quality refinement ends without the full trial that confirms a local trial
        /// which found nothing (Alpha Wrap 3.0 lever 4): the pinch refinement after the quality refinement runs then (also
        /// without quality points) and confirms with a full trial, whose labels the manifold step reuses as before. The result
        /// differs from the confirmed run only where that skipped trial would have found a spot the local trials missed
        /// (Counts confirm_skipped; a spot found later is refined after the quality points instead of before). If the quality
        /// refinement ends at MaxSteinerPoints (PointLimitReached), the second pass does not run: such a spot is then left to
        /// the final manifold step, as every spot is after the point limit (no point could be inserted for it); where the
        /// skipped trial would have found nothing, the final manifold step gives the labels it would have kept
        /// </summary>
        internal bool SkipFirstConfirm = true;
        bool skippedConfirm;

        WrapStatus refine_non_manifold(bool confirm = true)
        {
            long rounds = 0, points = 0, cells = 0, skipped = 0, pulled = 0;
            var pinch = new List<int>();
            var stamps = new List<int>();
            WrapStatus status = WrapStatus.Success;
            for (int round = 0; round < (SkipNearFacets ? MaxNonManifoldRoundsNear : MaxNonManifoldRounds) && status == WrapStatus.Success; ++round) {
                if (cancelled())
                    return WrapStatus.Cancelled;
                long tt = Stopwatch.GetTimestamp();
                WrapStatus trial = cells_moved_by_manifold_step(pinch, out bool local);
                ticksTrial += Stopwatch.GetTimestamp() - tt;
                if (trial == WrapStatus.Cancelled)
                    return trial;
                if (trial == WrapStatus.Success && pinch.Count > 0 && local) localFound++;
                // (a local trial that found nothing is confirmed by a full one: a local trial can miss a spot, see
                // LocalPinchTrials, and the refinement would stop with it left to the manifold step. If the full trial moves
                // nothing either, its labels are kept as usual)
                if (trial == WrapStatus.Success && pinch.Count == 0 && local && !confirm) {
                    // (the labels the confirming trial would have kept when it moved nothing: the pockets removed, see
                    // cells_moved_by_manifold_step; the quality refinement sees those)
                    skippedConfirm = true;
                    add_count("confirm_skipped", 1);
                    remove_pockets();
                } else if (trial == WrapStatus.Success && pinch.Count == 0 && local) {
                    confirmTrials++;
                    tt = Stopwatch.GetTimestamp();
                    trial = cells_moved_by_manifold_step(pinch, out local, true);
                    ticksTrial += Stopwatch.GetTimestamp() - tt;
                    if (trial == WrapStatus.Cancelled)
                        return trial;
                    if (pinch.Count > 0) confirmFound++;
                }
                // (a failing manifold step fails again after the refinement and reports it)
                if (trial != WrapStatus.Success || pinch.Count == 0)
                    break;
                cells += pinch.Count;
                stamps.Clear();
                foreach (int c in pinch)
                    stamps.Add(dt.CellStamp(c));
                int inserted = 0;
                bool marked = false;
                for (int k = 0; k < pinch.Count; ++k) {
                    int c = pinch[k];
                    // (an earlier point of this round can have replaced the cell, or carving relabelled it)
                    if (!dt.IsCell(c) || dt.CellStamp(c) != stamps[k] || label[c] != Outside)
                        continue;
                    if (steiner >= MaxSteinerPoints) {
                        status = WrapStatus.PointLimitReached;
                        break;
                    }
                    if (pinch_point(c, out Vector3d p) && insert_steiner(p, c, 3)) {
                        inserted++;
                        if (lastPinchPulled) pulled++;
                    }
                    else {
                        skipped++;
                        // (SkipNearFacets: the cell can be large, and the manifold step would fill it with a flat bridge)
                        if (SkipNearFacets && dt.IsCell(c)) marked |= mark_full_rule(c);
                    }
                }
                points += inserted;
                if (inserted == 0 && !marked)
                    break;
                if (marked) push_full_rule_gates();
                rounds++;
                WrapStatus refined = refine_and_carve();
                if (refined != WrapStatus.Success)
                    status = refined;
                if (status != WrapStatus.Success)
                    break;
            }
            // (totals: the pinch refinement runs again after the quality refinement)
            add_count("pinch_rounds", rounds);
            add_count("pinch_points", points);
            add_count("pinch_cells", cells);
            // cells without a qualifying point (or whose point the triangulation rejected): left to the manifold step
            add_count("pinch_skipped", skipped);
            // (PullPinchPoints: the inserted points of those, not on the offset surface)
            if (PullPinchPoints) add_count("pinch_pulled_points", pulled);
            return status;
        }

        void add_count(string name, long value)
        {
            Counts.TryGetValue(name, out long before);
            Counts[name] = before + value;
        }

        // ---- quality refinement of the result facets (RefineMinAngleDegrees) ----

        // cells created or carved since the last round (null: not tracked)
        List<int> touched;

        // is the smallest angle of facet i of cell c below RefineMinAngleDegrees? sin(min angle) = shortest edge / (2 R)
        // (scale free; a degenerate facet, R infinite or NaN, counts as bad)
        bool poor_facet(int c, int i, double sinMin)
        {
            Index3i f = dt.FacetVertices(c, i);
            Vector3d a = dt.GetVertex(f.a), b = dt.GetVertex(f.b), d = dt.GetVertex(f.c);
            double e = Math.Min(a.Distance(b), Math.Min(b.Distance(d), d.Distance(a)));
            return !(e >= 2 * facet_radius(c, i) * sinMin);
        }

        // the result facets (inside cell, facet to an outside cell) of the cells in `cells` (all cells if null) that are poor
        void poor_facets(List<int> cells, double sinMin, List<int> outCells, List<int> outFacets)
        {
            outCells.Clear(); outFacets.Clear();
            // (a facet is reached from its inside and its outside cell, and a cell can be in the list twice: each facet
            // once, in the order first reached)
            var seen = new HashSet<long>(EdgeKeyComparer.Instance);
            Action<int, int> add = (m, i) => {
                if (seen.Add(4L * m + i) && poor_facet(m, i, sinMin) && !stays_near(m, i)) { outCells.Add(m); outFacets.Add(i); }
            };
            Action<int> visit = (c) => {
                if (!dt.IsCell(c)) return;
                if (label[c] == Inside) {
                    for (int i = 0; i < 4; ++i)
                        if (label_of(dt.Neighbour(c, i)) == Outside) add(c, i);
                } else {
                    for (int j = 0; j < 4; ++j) {
                        int m = dt.Neighbour(c, j);
                        if (m < 0 || label[m] != Inside) continue;
                        add(m, dt.FacetTo(m, c));
                    }
                }
            };
            if (cells == null) {
                foreach (int c in dt.CellIndices())
                    if (label[c] == Inside) visit(c);
            } else {
                foreach (int c in cells) visit(c);
            }
        }

        // Rounds of: the poor result facets get a Steiner point (quality_point), then the refinement and carving continue.
        // The first round looks at every result facet, the later ones at the facets of the cells created or carved since.
        // Terminates: at most MaxQualityRounds rounds; each inserts a point or ends the loop.
        WrapStatus refine_quality()
        {
            double sinMin = Math.Sin(RefineMinAngleDegrees * MathUtil.Deg2Rad);
            long rounds = 0, points = 0, facets = 0, skipped = 0;
            var cs = new List<int>(); var fs = new List<int>(); var stamps = new List<int>();
            List<int> scan = null;
            WrapStatus status = WrapStatus.Success;
            for (int round = 0; round < MaxQualityRounds; ++round) {
                if (cancelled()) { status = WrapStatus.Cancelled; break; }
                poor_facets(scan, sinMin, cs, fs);
                if (cs.Count == 0) break;
                facets += cs.Count;
                stamps.Clear();
                foreach (int c in cs) stamps.Add(dt.CellStamp(c));
                touched = new List<int>();
                int inserted = 0;
                for (int k = 0; k < cs.Count && status == WrapStatus.Success; ++k) {
                    int c = cs[k], i = fs[k];
                    // (an earlier point of this round can have replaced the cell)
                    if (!dt.IsCell(c) || dt.CellStamp(c) != stamps[k] || label[c] != Inside || label_of(dt.Neighbour(c, i)) != Outside)
                        continue;
                    if (steiner >= MaxSteinerPoints) { status = WrapStatus.PointLimitReached; break; }
                    if (quality_point(c, i, out Vector3d p) && insert_steiner(p, c, 4)) inserted++;
                    else skipped++;
                }
                points += inserted;
                if (inserted > 0) rounds++;
                // (also after the point limit: the cells of this round's points are carved as far as no further point is
                // needed, as refine_non_manifold does; the status stays PointLimitReached unless cancelled)
                if (inserted > 0 && (status == WrapStatus.Success || status == WrapStatus.PointLimitReached)) {
                    WrapStatus carve = refine_and_carve();
                    if (status == WrapStatus.Success || carve == WrapStatus.Cancelled) status = carve;
                }
                scan = touched;
                touched = null;
                if (inserted == 0 || status != WrapStatus.Success) break;
            }
            touched = null;
            // (refine_and_carve sets it; a limit reached in this loop ends it before)
            Counts["steiner_points"] = steiner;
            Counts["quality_rounds"] = rounds;
            Counts["quality_points"] = points;
            Counts["quality_facets"] = facets;
            // poor facets without a qualifying point (or whose point the triangulation rejected): they stay
            Counts["quality_skipped"] = skipped;
            return status;
        }

        // a Steiner point for the poor result facet i of the inside cell c, false if none keeps the separation:
        //   - the first crossing of its dual Voronoi edge with the offset surface (the center of its surface Delaunay ball:
        //     an empty ball through its vertices), if that ball's radius is at least min(offset, alpha - offset);
        //   - otherwise the projection of c's circumcenter onto the offset surface, if it lies at least that deep inside
        //     c's circumsphere (depth in floating point, inside exactly; as pinch_point).
        bool quality_point(int c, int i, out Vector3d p)
        {
            double sep = Math.Min(offset, alpha - offset);
            dual_edge(c, i, out Vector3d from, out Vector3d to);
            // (the ball's radius is at least the facet's circumradius R, and a facet below 30 degrees has R > its shortest
            // edge >= the separation: implied for RefineMinAngleDegrees up to 30, checked for larger values)
            if (rule_intersection(from, to, out p))
                return p.Distance(dt.GetVertex(dt.FacetVertices(c, i).a)) >= sep;
            Vector3d cc = circumcenter(c);
            if (!(MathUtil.IsFinite(cc.x) && MathUtil.IsFinite(cc.y) && MathUtil.IsFinite(cc.z)))
                return false;
            double r = cc.Distance(dt.GetVertex(dt.CellVertex(c, 0)));
            return project_to_offset(c, i, cc, out p) && cc.Distance(p) <= r - sep && dt.InCircumsphere(c, p) > 0;
        }

        // true while the labels are those of a successful make_manifold run without changes since (see
        // cells_moved_by_manifold_step); cleared by every insertion and carving: refine_non_manifold stops after such a
        // trial, but the quality refinement (RefineMinAngleDegrees) inserts and carves after it)
        bool labelsManifold;

        /// <summary>
        /// (Alpha Wrap 2.0 WP3 lever 4b) the trial runs of the manifold step after the first one start only from the vertices
        /// whose star changed since the last trial (the cells inserted or carved since; an insertion's new cells have every
        /// vertex of the cells it replaced) and those that trial found non-manifold, instead of every vertex on the result.
        /// The step processes them in another order, so it can pick other cells, and the refinement other points: not
        /// bit-identical (T1, 100 Thingi10K meshes: 6 differ, by at most 0.2 % triangles and 0.06 degrees of p01). A local
        /// trial can also miss a spot (the outer remove_pockets of a trial fills or reopens pockets, which changes stars away
        /// from the changed cells), so its labels are never kept, and a local trial that finds nothing is confirmed by a full
        /// trial before the refinement stops (Counts local_trials_confirmed, and local_trials_missed when the full one found
        /// something). The labels of that full trial are reused when it moved nothing (ReuseTrialLabels); otherwise the
        /// final manifold step is the full one. The guarantees come from that final step, as before
        /// </summary>
        internal bool LocalPinchTrials = true;
        // cells created or carved since the last trial (null before the first trial of a Compute), the vertices of the cells
        // the last trial moved, the number of local trials
        List<int> changedSinceTrial;
        readonly List<int> lastTrialVertices = new List<int>();
        long localTrials, localFound, confirmTrials, confirmFound;
        /// <summary> (tests) false: the manifold step runs again after a trial that moved nothing (the same result) </summary>
        internal bool ReuseTrialLabels = true;

        // the outside cells that remove_pockets and make_manifold would move inside, without the pockets (enclosed outside
        // regions, whose facets do not reach the result); the labels and counts are restored
        WrapStatus cells_moved_by_manifold_step(List<int> moved, out bool local, bool full = false)
        {
            moved.Clear();
            int n = dt.MaxCellID;
            byte[] saved = new byte[n];
            Array.Copy(label, saved, n);
            var savedCounts = new Dictionary<string, long>(Counts);
            remove_pockets();
            byte[] afterPockets = new byte[n];
            Array.Copy(label, afterPockets, n);
            // (LocalPinchTrials, after a first trial: only the vertices whose star changed since the last trial, or that the
            // last trial found non-manifold, can be non-manifold: the other ones were manifold there and kept their stars)
            List<int> seeds = null;
            if (LocalPinchTrials && changedSinceTrial != null && !full) {
                seeds = new List<int>(lastTrialVertices);
                foreach (int c in changedSinceTrial)
                    if (dt.IsCell(c))
                        for (int j = 0; j < 4; ++j) seeds.Add(dt.CellVertex(c, j));
                localTrials++;
            }
            local = seeds != null;
            WrapStatus status = make_manifold(seeds);
            foreach (int c in dt.CellIndices())
                if (afterPockets[c] == Outside && label[c] == Inside) moved.Add(c);
            lastTrialVertices.Clear();
            foreach (int c in moved)
                for (int j = 0; j < 4; ++j) lastTrialVertices.Add(dt.CellVertex(c, j));
            changedSinceTrial = new List<int>();
            // nothing moved in a full trial: make_manifold changed no label, so the labels and counts are those that
            // remove_pockets and make_manifold give after the refinement: kept (labelsManifold, until a later insertion or
            // carving)
            // (only a full trial: a local one need not have seen every vertex)
            if (status == WrapStatus.Success && moved.Count == 0 && ReuseTrialLabels && seeds == null) {
                labelsManifold = true;
                return status;
            }
            Array.Copy(saved, label, n);
            Counts.Clear();
            foreach (var kv in savedCounts)
                Counts[kv.Key] = kv.Value;
            return status;
        }

        // a Steiner point for the outside cell c at a pinch (see refine_non_manifold), false if neither candidate qualifies
        // (the last pinch_point returned a pulled point: refine_non_manifold counts it once it is inserted)
        bool lastPinchPulled;

        bool pinch_point(int c, out Vector3d p)
        {
            lastPinchPulled = false;
            double depth = Math.Min(offset, alpha - offset);
            Vector3d cc = circumcenter(c);
            if (MathUtil.IsFinite(cc.x) && MathUtil.IsFinite(cc.y) && MathUtil.IsFinite(cc.z)) {
                double r = cc.Distance(dt.GetVertex(dt.CellVertex(c, 0)));
                if (project_to_offset(c, 0, cc, out p) && cc.Distance(p) <= r - depth && dt.InCircumsphere(c, p) > 0)
                    return true;
            }
            for (int j = 0; j < 4; ++j) {
                int m = dt.Neighbour(c, j);
                if (m < 0 || label[m] != Inside)
                    continue;
                int f = dt.FacetTo(m, c);
                if (!(facet_radius(m, f) >= depth))
                    continue;
                dual_edge(m, f, out Vector3d from, out Vector3d to);
                if (rule_intersection(from, to, out p))
                    return true;
            }
            // PullPinchPoints: the projected center pulled back towards the center until it lies the depth inside the
            // circumsphere, if that point is at most PullMaxOffsets offsets from the input (see the option)
            if (PullPinchPoints && pulled_pinch_point(c, cc, depth, out p)) {
                lastPinchPulled = true;
                return true;
            }
            // on the retry only, a cell with a box corner (flat input: the huge cells above and below a plane of Steiner points) that neither
            // candidate qualifies for: the projected center only has to lie strictly inside the circumsphere (exactly), without
            // the depth. The point can be closer to a vertex than the separation, but the manifold step would move the
            // cell inside and put the box corner on the result, which fails the wrap
            if (forceRefineNonManifold && has_corner(c) && MathUtil.IsFinite(cc.x) && MathUtil.IsFinite(cc.y) && MathUtil.IsFinite(cc.z)
                && project_to_offset(c, 0, cc, out p) && dt.InCircumsphere(c, p) > 0) {
                add_count("pinch_corner_points", 1);
                return true;
            }
            p = Vector3d.Zero;
            return false;
        }


        // the point x = cc + (q - cc) (r - depth) / |q - cc| on the segment from the circumcenter cc of the outside cell c (radius r)
        // to the point q of the offset surface closest to cc, used where q lies less than the depth inside the circumsphere:
        //   - separation: the circumsphere is empty, so every vertex is at least r from cc, and at least r - |x - cc| = depth
        //     from x (in floating point, as the depth test of the first candidate: cc is rounded, for a sliver by more than an
        //     ulp, so r is the smallest distance from cc to the cell's four vertices; x inside the sphere exactly);
        //   - offset: where d(cc) > offset (an outside cell's circumcenter normally is: a gate whose dual edge crosses the offset
        //     surface gets a rule 1 point instead), the distance to the input falls linearly along the segment towards the closest
        //     input point, so d(x) = d(cc) - (r - depth) > d(q) = offset. Not assumed: d(x) is checked;
        //   - band: x is used only if offset <= d(x) <= PullMaxOffsets * offset.
        bool pulled_pinch_point(int c, Vector3d cc, double depth, out Vector3d p)
        {
            p = Vector3d.Zero;
            if (!(MathUtil.IsFinite(cc.x) && MathUtil.IsFinite(cc.y) && MathUtil.IsFinite(cc.z)))
                return false;
            double r = double.MaxValue;
            for (int j = 0; j < 4; ++j)
                r = Math.Min(r, cc.Distance(dt.GetVertex(dt.CellVertex(c, j))));
            if (!(r > depth) || !project_to_offset(c, 0, cc, out Vector3d q))
                return false;
            double len = cc.Distance(q);
            // (len <= r - depth: q itself qualified, the first candidate; that test failed when it gets here, unless InCircumsphere
            // rejected q, and then x would be q)
            if (!(len > r - depth))
                return false;
            Vector3d x = cc + (q - cc) * ((r - depth) / len);
            if (!(dt.InCircumsphere(c, x) > 0))
                return false;
            double dx = oracle.Distance(x);
            if (!(dx >= offset && dx <= PullMaxOffsets * offset))
                return false;
            p = x;
            return true;
        }
    }
}
