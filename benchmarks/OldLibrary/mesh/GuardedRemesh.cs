using System;
using System.Collections.Generic;
using gs;

namespace g3
{
    /// <summary> How GuardedRemesh.Run ended. </summary>
    public enum GuardedRemeshStatus
    {
        /// <summary> the run without the guard left no self-intersection and no closed part moved into or out of another one (or the input intersects itself, and only the latter): its result is kept (no extra cost but the check) </summary>
        Unguarded,
        /// <summary> the run without the guard left a self-intersection that the input did not have, or moved a closed part into or out of another one: the input was remeshed again with PreventSelfIntersections, that result is kept </summary>
        GuardedRerun,
        /// <summary> the run without the guard left a self-intersection, or moved a part, but the result has more triangles than MaxRerunTriangles: the unguarded result is kept, with that fault </summary>
        TooLargeForRerun,
        /// <summary> the input already had self-intersections: a guard cannot remove them, so the unguarded result is kept </summary>
        InputIntersecting,
        /// <summary> the unguarded result has a crossing, the guarded rerun used more than maxRerunWork exact pair tests (Remesher.GuardWork) and was stopped, and the region reruns found no result without crossings (they do not run for a moved part alone): the unguarded result is kept, with its crossings or its moved part </summary>
        RerunBudgetExceeded,
        /// <summary> the guarded rerun exceeded the budget, a rerun with the guard only near the crossings of the unguarded result gave a result without self-intersections: that result is kept. If the unguarded result had a closed part moved into or out of another one and no region rerun cured that, the kept result can have it too </summary>
        GuardedRegionRerun
    }

    /// <summary> Counters of the run whose result GuardedRemesh.Run kept </summary>
    public struct GuardedRemeshReport
    {
        /// <summary> Remesher.SelfIntersectionsRejected of the kept run </summary>
        public int SelfIntersectionsRejected;
        /// <summary> Remesher.InvertingPassesRejected of the kept run </summary>
        public int InvertingPassesRejected;
        /// <summary> Remesher.InvertingPartsHeld of the kept run: closed parts that stayed as they were from some pass on, because remeshing turned them inside out </summary>
        public int InvertingPartsHeld;
        /// <summary> the result is the input (same vertices and triangles), eg because every pass was undone (InvertingPassesRejected) or nothing had to be done </summary>
        public bool Unchanged;
        /// <summary> the kept run had the area floor on, because the first run left a degenerate triangle </summary>
        public bool AreaFloorUsed;
        /// <summary> with redoCollapsedParts: closed input parts that the kept result still loses, turns inside out or shrinks below half their volume (else 0) </summary>
        public int CollapsedParts;
        /// <summary> with redoCollapsedParts: the finer runs whose result replaced the one before (else 0) </summary>
        public int PartRedoRounds;
        /// <summary>
        /// what the kept result has lost of the input (RemeshLoss, with the target edge length MaxEdgeLength / 1.33). Loss.SurfaceLost marks results that are
        /// clean but no longer the input's shape, eg a thin wall eaten away from its edges because the remesher of make keeps no features.
        /// A remesher without a largest edge length (MaxEdgeLength infinite or 0, eg collapses only) gives no length to judge by: SurfaceLost is set
        /// and both numbers are NaN; call RemeshLoss.Compute with a length of your own.
        /// The numbers per part follow the vertex ids, so the run must not renumber the vertices (eg compact the mesh)
        /// </summary>
        public RemeshLoss Loss;
    }

    /// <summary>
    /// Remeshing with the self-intersection guard only where it is needed ("option C"): run the remesher without
    /// PreventSelfIntersections, test the result exactly (MeshRepairMetrics.SelfIntersections, about 6 % of the time of the run
    /// on Thingi10K), and only if it has a crossing that the input did not have, or a closed part
    /// moved into or out of another one (which leaves no crossing), remesh the input again with the guard.
    /// The first result is free of crossings on 57 % of the Thingi10K models (default recipe, creases 30 degrees, projection) and on 99 % of the ABC models.
    /// The guard on everywhere costs about 5 to 8 times the time of the run without it, and less than one operation in a thousand needs it. The rerun
    /// therefore tests the whole mesh after each pass and repeats a pass that made crossings with the guard near them (Remesher.CheckedPasses): no pass
    /// ends with a crossing or with a closed part on another side of another one. Its result is not the one PreventSelfIntersections
    /// gives. The rerun of a subclass of Remesher has the guard on everywhere, as PreventSelfIntersections.
    /// The rerun is stopped at a work budget (DefaultMaxRerunWork: exact pair tests, the same on every run; 40 of 3129 Thingi10K models took more
    /// than 20 s with the guard always on, 2 with the budget); a size limit (maxRerunTriangles) is optional.
    /// A rerun that the budget stopped is followed by up to MaxRegionRounds region reruns: the guard only tests against the mesh near the crossing
    /// pairs seen so far (those of the unguarded result, then also those each region rerun left), which is a fraction of the work. A region rerun is
    /// kept only if it has no self-intersection (tested exactly), is clean (MeshRobustRepair.NotCleanReason) and lies at most MaxEdgeLength farther
    /// from the input than the unguarded result; its result is not the one PreventSelfIntersections gives. Else the unguarded result is kept.
    /// If the final result of this has a degenerate triangle that the input did not have, the whole procedure is done again with
    /// Remesher.MinTriangleAreaRelative = 1e-12. That result replaces the first only if it has no degenerate triangle, no defect that neither the
    /// input nor the first result has, lies at most MaxEdgeLength farther from the input than the first, and has no crossings if the first has none.
    /// </summary>
    public static partial class GuardedRemesh
    {
        /// <summary>
        /// Default of the work budget of the rerun: exact triangle pair tests of its edge operations (Remesher.GuardWork), the 95th percentile of the
        /// reruns on 3129 Thingi10K models at the CLI recipe: 97.5 % of the models clean, 2 in 3129 over 20 s in the
        /// simulation, 7 of the 68 stopped reruns of the validation took 20 to 26 s. The budget is a count, not a time: the same on every run for the same input numbering. It is not independent of the triangle ids: a remesher visits
        /// edges in id order, so another numbering is another remesh, and within an operation the tests stop at the first crossing, which the grid reports in an order that follows the ids.
        /// Counting every candidate would remove the second effect but raises the count (+39 % on the folded-tube test) and so moves the calibration below.
        /// </summary>
        public const long DefaultMaxRerunWork = 19416710;

        /// <summary> the degenerate area of MeshRobustRepair.NotCleanReason, relative to the squared diagonal </summary>
        const double DegenerateAreaRelative = 1e-12;

        /// <summary> region reruns after a rerun that exceeded the budget (each one adds the crossings it left to the region) </summary>
        const int MaxRegionRounds = 4;

        /// <summary> no region rerun for more crossing pairs than this: the region would be most of the mesh, and every query walks the boxes </summary>
        const int MaxRegionPairs = 2000;

        /// <summary>
        /// Runs <paramref name="run"/> on a Remesher that <paramref name="make"/> builds for <paramref name="mesh"/> (in place, as
        /// the Remesher itself does), then, if needed, again on a copy of the input with the guard. make must create the remesher
        /// with its settings and constraints (projection target, MeshConstraintUtil, ...) for the mesh it gets, and must not set
        /// PreventSelfIntersections (Run sets it: false for the first run, true for the rerun); run does the passes
        /// (SetTargetEdgeLength, BasicRemeshPass calls, ...). Both may be called several times (rerun with the guard, region reruns, and all of
        /// these again with the area floor), each with a mesh equal to the input each time.
        /// With a rerun, the contents of <paramref name="mesh"/> are replaced by the guarded result.
        /// </summary>
        /// <param name="maxRerunTriangles">no rerun if the unguarded result has more triangles than this (0 or less: no size limit; the work budget DefaultMaxRerunWork applies unless the overload with maxRerunWork is used)</param>
        public static GuardedRemeshStatus Run(DMesh3 mesh, Func<DMesh3, Remesher> make, Action<Remesher> run, int maxRerunTriangles = 0)
        {
            return Run(mesh, make, run, maxRerunTriangles, DefaultMaxRerunWork, out long _);
        }

        /// <summary>
        /// As above, with a work budget for the rerun: it is stopped as soon as Remesher.GuardWork (the exact triangle pair tests of its edge operations, the
        /// same on every run) exceeds <paramref name="maxRerunWork"/> (0 or less: no budget), the result of the first run is kept and the status is
        /// RerunBudgetExceeded. The stop is at an edge, so the result depends on the work and not on the clock. <paramref name="rerunWork"/> is the
        /// GuardWork of the rerun (0 if there was none; the region reruns are not in it, they share a second budget of
        /// <paramref name="maxRerunWork"/>). The rerun's own Progress (set by make) is replaced while a budget is given.
        /// </summary>
        public static GuardedRemeshStatus Run(DMesh3 mesh, Func<DMesh3, Remesher> make, Action<Remesher> run, int maxRerunTriangles, long maxRerunWork, out long rerunWork)
        {
            return run_kept(mesh, make, run, maxRerunTriangles, maxRerunWork, out rerunWork, out Remesher _);
        }

        static bool same_mesh(DMesh3 a, DMesh3 b)
        {
            if (a.VertexCount != b.VertexCount || a.TriangleCount != b.TriangleCount || a.MaxVertexID != b.MaxVertexID || a.MaxTriangleID != b.MaxTriangleID)
                return false;
            foreach (int v in a.VertexIndices())
                if (b.IsVertex(v) == false || a.GetVertex(v) != b.GetVertex(v))
                    return false;
            foreach (int t in a.TriangleIndices())
                if (b.IsTriangle(t) == false || a.GetTriangle(t) != b.GetTriangle(t))
                    return false;
            return true;
        }

        // a remesher without a largest edge length (collapses only: infinite, or 0) gives no length to judge by: not shown to be kept
        static RemeshLoss loss_of(DMesh3 original, DMesh3 mesh, double length)
        {
            if (length > 0 && !double.IsInfinity(length))
                return RemeshLoss.Compute(original, mesh, length);
            return new RemeshLoss { InputDistanceFound = double.NaN, VolumeRatio = double.NaN, WorstPartVolumeRatio = double.NaN, WorstPartAreaRatio = double.NaN, SurfaceLost = true };
        }

        /// <summary> As above; <paramref name="report"/> holds the counters of the run whose result mesh holds </summary>
        public static GuardedRemeshStatus Run(DMesh3 mesh, Func<DMesh3, Remesher> make, Action<Remesher> run, int maxRerunTriangles, long maxRerunWork, out long rerunWork, out GuardedRemeshReport report)
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            DMesh3 original = new DMesh3(mesh);
            if (make == null) throw new ArgumentNullException(nameof(make));
            var parts = new ClosedParts(original);
            Remesher tracked(DMesh3 m) {
                Remesher r = make(m);
                parts.Track(r, new double[0]);
                return r;
            }
            GuardedRemeshStatus status = run_kept(mesh, tracked, run, maxRerunTriangles, maxRerunWork, out rerunWork, out Remesher kept, out bool floorRepeatKept);
            RemeshLoss loss = loss_of(original, mesh, kept.MaxEdgeLength / 1.33);
            parts.AddTo(ref loss, original, mesh, kept.PartOfVertex);
            report = new GuardedRemeshReport {
                SelfIntersectionsRejected = kept.SelfIntersectionsRejected,
                InvertingPassesRejected = kept.InvertingPassesRejected,
                InvertingPartsHeld = kept.InvertingPartsHeld,
                Unchanged = same_mesh(original, mesh),
                AreaFloorUsed = floorRepeatKept,
                Loss = loss
            };
            return status;
        }

        // as Run; kept is the remesher of the run whose result mesh holds
        internal static GuardedRemeshStatus run_kept(DMesh3 mesh, Func<DMesh3, Remesher> make, Action<Remesher> run, int maxRerunTriangles, long maxRerunWork, out long rerunWork, out Remesher kept)
        {
            return run_kept(mesh, make, run, maxRerunTriangles, maxRerunWork, out rerunWork, out kept, out bool _);
        }

        static GuardedRemeshStatus run_kept(DMesh3 mesh, Func<DMesh3, Remesher> make, Action<Remesher> run, int maxRerunTriangles, long maxRerunWork, out long rerunWork, out Remesher kept, out bool floorRepeatKept)
        {
            floorRepeatKept = false;
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            if (make == null) throw new ArgumentNullException(nameof(make));
            if (run == null) throw new ArgumentNullException(nameof(run));
            DMesh3 original = new DMesh3(mesh);
            GuardedRemeshStatus status = run_guarded(mesh, original, make, run, maxRerunTriangles, maxRerunWork, out rerunWork, out kept);

            // degenerate triangles that the input did not have: the guard cannot remove them, the area floor can. Do the whole procedure again
            // with it (only after the procedure without it, so a result that is not degenerate stays as it is)
            if (!MeshRobustRepair.HasDegenerateTriangles(mesh) || MeshRobustRepair.HasDegenerateTriangles(original))
                return status;
            Func<DMesh3, Remesher> floored = m => {
                Remesher f = make(m);
                f.MinTriangleAreaRelative = Math.Max(f.MinTriangleAreaRelative, DegenerateAreaRelative);
                return f;
            };
            DMesh3 next = new DMesh3(original);
            GuardedRemeshStatus nextStatus = run_guarded(next, original, floored, run, maxRerunTriangles, maxRerunWork, out long nextWork, out Remesher nextKept);
            // it replaces the first result only if it is no worse: no new crossings, no further defect, not much farther from the input
            if (MeshRobustRepair.HasDegenerateTriangles(next)
                    || (MeshRepairMetrics.HasSelfIntersections(next) && !MeshRepairMetrics.HasSelfIntersections(mesh))
                    || !no_worse(next, mesh, original, MeshRobustRepair.FindDefects(original, false) | MeshRobustRepair.FindDefects(mesh, false), nextKept.MaxEdgeLength))
                return status;
            mesh.Copy(next);
            kept = nextKept;
            rerunWork = nextWork;
            floorRepeatKept = true;
            return nextStatus;
        }

        // an unguarded run of mesh, then the reruns that remove its crossings
        static GuardedRemeshStatus run_guarded(DMesh3 mesh, DMesh3 original, Func<DMesh3, Remesher> make, Action<Remesher> run,
            int maxRerunTriangles, long maxRerunWork, out long rerunWork, out Remesher kept)
        {
            Remesher r = make(mesh);
            r.PreventSelfIntersections = false;
            run(r);
            kept = r;
            return remove_crossings(mesh, original, make, run, maxRerunTriangles, maxRerunWork, out rerunWork, ref kept);
        }

        // mesh holds the result of an unguarded run; replaces it by a result without crossings if a rerun finds one
        static GuardedRemeshStatus remove_crossings(DMesh3 mesh, DMesh3 original, Func<DMesh3, Remesher> make, Action<Remesher> run,
            int maxRerunTriangles, long maxRerunWork, out long rerunWork, ref Remesher kept)
        {
            rerunWork = 0;
            bool crossing = MeshRepairMetrics.HasSelfIntersections(mesh);
            if (!crossing && !parts_changed_places(original, mesh))
                return GuardedRemeshStatus.Unguarded;
            if (MeshRepairMetrics.HasSelfIntersections(original))
                // (with crossings in the input, which part lies inside which is not defined)
                return crossing ? GuardedRemeshStatus.InputIntersecting : GuardedRemeshStatus.Unguarded;
            if (maxRerunTriangles > 0 && mesh.TriangleCount > maxRerunTriangles)
                return GuardedRemeshStatus.TooLargeForRerun;
            DMesh3 again = new DMesh3(original);
            Remesher r2 = make(again);
            r2.PreventSelfIntersections = true;
            r2.CheckedPasses = r2.GetType() == typeof(Remesher);      // (a subclass can keep state that a repeated pass would not restore)
            if (maxRerunWork > 0)
                r2.Progress = new ProgressCancel(() => r2.GuardWork > maxRerunWork);
            run(r2);
            rerunWork = r2.GuardWork;
            if (maxRerunWork > 0 && r2.GuardWork > maxRerunWork) {
                // (the edge length of the first remesher after its run: run may be what sets it)
                if (RegionRerun(mesh, original, make, run, maxRerunWork, kept.MaxEdgeLength, ref kept))
                    return GuardedRemeshStatus.GuardedRegionRerun;
                return GuardedRemeshStatus.RerunBudgetExceeded;
            }
            mesh.Copy(again);
            kept = r2;
            return GuardedRemeshStatus.GuardedRerun;
        }

        // a closed part passed completely through another one, which leaves no crossing: as many closed parts as before, but not as many of them
        // inside each other. (A part that is gone is RemeshLoss's to report.)
        static bool parts_changed_places(DMesh3 original, DMesh3 mesh)
        {
            ShellNesting after = ShellNesting.Of(mesh), before = ShellNesting.Of(original);
            return after.PartCount == before.PartCount && !after.SameCountsAs(before);
        }

        // next may replace the result "replaced" only if it has no defect outside allowed (every defect, not only the first: on an
        // open input a second one would hide behind "not closed") and lies at most one edge length farther from the input, both ways
        static bool no_worse(DMesh3 next, DMesh3 replaced, DMesh3 original, MeshRobustRepair.Defects allowed, double maxEdge)
        {
            MeshRobustRepair.Defects defects = MeshRobustRepair.FindDefects(next, false);
            if ((defects & ~allowed) != 0)
                return false;
            double d = distance(original, next, maxEdge);
            return d <= maxEdge || d <= distance(original, replaced, maxEdge) + maxEdge;
        }

        static double distance(DMesh3 a, DMesh3 b, double maxEdge)
        {
            var hausdorff = new MeshHausdorffDistance(a, b) { Tolerance = 0.25 * maxEdge, PatchBound = false };
            hausdorff.Compute();
            return hausdorff.UpperBound;
        }

        // one box per crossing pair: the bounds of both triangles, expanded
        internal static void AddCrossingBoxes(List<AxisAlignedBox3d> boxes, DMesh3 mesh, List<Index2i> pairs, double expand)
        {
            foreach (Index2i pair in pairs) {
                AxisAlignedBox3d box = mesh.GetTriBounds(pair.a);
                box.Contain(mesh.GetTriBounds(pair.b));
                box.Expand(expand);
                boxes.Add(box);
            }
        }

        // mesh: the unguarded result (with crossings), replaced only by a result without any. A result in which a part changed places is
        // followed by a round that also guards the small closed parts; it is kept only if the unguarded result has such a part too
        internal static bool RegionRerun(DMesh3 mesh, DMesh3 original, Func<DMesh3, Remesher> make, Action<Remesher> run, long maxWork, double maxEdge, ref Remesher kept)
        {
            var boxes = new List<AxisAlignedBox3d>();
            DMesh3 crossing = mesh, moved = null;
            Remesher movedBy = null;
            long used = 0;
            for (int round = 0; round < MaxRegionRounds; ++round) {
                // (null: the last round left no crossing, the region grows by the boxes of the small parts instead)
                List<Index2i> pairs = null;
                if (crossing != null) {
                    pairs = MeshRepairMetrics.SelfIntersectionPairsAtMost(crossing, MaxRegionPairs - boxes.Count);
                    if (pairs.Count == 0 || boxes.Count + pairs.Count > MaxRegionPairs)
                        break;
                }
                DMesh3 next = new DMesh3(original);
                Remesher r = make(next);
                r.PreventSelfIntersections = true;
                if (crossing != null)
                    AddCrossingBoxes(boxes, crossing, pairs, maxEdge);
                r.GuardBoxes = boxes;
                r.Progress = new ProgressCancel(() => used + r.GuardWork > maxWork);
                run(r);
                used += r.GuardWork;
                if (used > maxWork)
                    break;
                if (!MeshRepairMetrics.HasSelfIntersections(next)) {
                    // free of crossings is not enough: a part can have shrunk away
                    if (!no_worse(next, mesh, original, MeshRobustRepair.FindDefects(original, false), maxEdge))
                        break;
                    if (!parts_changed_places(original, next)) {
                        mesh.Copy(next);
                        kept = r;
                        return true;
                    }
                    bool again = moved == null;
                    moved = next;
                    movedBy = r;
                    if (!again)
                        break;
                    add_small_part_boxes(boxes, original, maxEdge);
                    crossing = null;
                    continue;
                }
                crossing = next;
            }
            // (without crossings and with a moved part is better than with both)
            if (moved != null && parts_changed_places(original, mesh)) {
                mesh.Copy(moved);
                kept = movedBy;
                return true;
            }
            return false;
        }

        // one box per closed part of at most two edge lengths: its bounds, widened by one. Those are the parts that fit through a gap the
        // remesher does not resolve
        static void add_small_part_boxes(List<AxisAlignedBox3d> boxes, DMesh3 mesh, double maxEdge)
        {
            var find = new MeshConnectedComponents(mesh);
            find.FindConnectedT();
            foreach (MeshConnectedComponents.Component c in find.Components) {
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                foreach (int t in c.Indices)
                    box.Contain(mesh.GetTriBounds(t));
                if (box.MaxDim <= 2 * maxEdge && ShellNesting.is_closed(mesh, c.Indices)) {
                    box.Expand(maxEdge);
                    boxes.Add(box);
                }
            }
        }
    }
}
