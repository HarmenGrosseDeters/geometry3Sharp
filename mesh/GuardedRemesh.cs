using System;
using System.Collections.Generic;
using gs;

namespace g3
{
    /// <summary> How GuardedRemesh.Run ended. </summary>
    public enum GuardedRemeshStatus
    {
        /// <summary> the run without the guard left no self-intersection: its result is kept (no extra cost but one check) </summary>
        Unguarded,
        /// <summary> the run without the guard left a self-intersection that the input did not have: the input was remeshed again with PreventSelfIntersections, that result is kept </summary>
        GuardedRerun,
        /// <summary> the run without the guard left a self-intersection, but the result has more triangles than MaxRerunTriangles: the unguarded result is kept (it has self-intersections) </summary>
        TooLargeForRerun,
        /// <summary> the input already had self-intersections: a guard cannot remove them, so the unguarded result is kept </summary>
        InputIntersecting,
        /// <summary> the unguarded result has a crossing, the guarded rerun used more than maxRerunWork exact pair tests (Remesher.GuardWork) and was stopped, and the region reruns found no result without crossings: the unguarded result is kept (it has self-intersections) </summary>
        RerunBudgetExceeded,
        /// <summary> the guarded rerun exceeded the budget, a rerun with the guard only near the crossings of the unguarded result gave a result without self-intersections: that result is kept </summary>
        GuardedRegionRerun
    }

    /// <summary>
    /// Remeshing with the self-intersection guard only where it is needed (issue #2664, "option C"): run the remesher without
    /// PreventSelfIntersections, test the result exactly (MeshRepairMetrics.SelfIntersections, about 6 % of the time of the run
    /// on Thingi10K), and only if it has a crossing that the input did not have, remesh the input again with the guard.
    /// The guard costs about 5 to 8 times the time of the run without it (benchmarks/RealDataModulesThingi, remesh module); on the
    /// Thingi10K models most results are clean without it only in 57 % (default recipe, creases 30 degrees, projection), on ABC
    /// models in 99 %. The result of a rerun is the result PreventSelfIntersections gives: bit-identical to a Remesher with the guard on.
    /// The rerun is stopped at a work budget (DefaultMaxRerunWork: exact pair tests, the same on every run; 40 of 3129 Thingi10K models took more
    /// than 20 s with the guard always on, 2 with the budget); a size limit (maxRerunTriangles) is optional.
    /// A rerun that the budget stopped is followed by up to MaxRegionRounds region reruns: the guard only tests against the mesh near the crossing
    /// pairs seen so far (those of the unguarded result, then also those each region rerun left), which is a fraction of the work. A region rerun is
    /// kept only if it has no self-intersection (tested exactly), is clean (MeshRobustRepair.NotCleanReason) and lies at most MaxEdgeLength farther
    /// from the input than the unguarded result; its result is not the one PreventSelfIntersections gives. Else the unguarded result is kept.
    /// </summary>
    public static class GuardedRemesh
    {
        /// <summary> MEASUREMENT BRANCH ONLY: the region rounds of the last run and why they ended </summary>
        public static string RegionDiag = "";
        /// <summary>
        /// Default of the work budget of the rerun: exact triangle pair tests of its edge operations (Remesher.GuardWork), the 95th percentile of the
        /// reruns on 3129 Thingi10K models at the CLI recipe (owner 2026-12-14, issue #2664): 97.5 % of the models clean, 2 in 3129 over 20 s in the
        /// simulation, 7 of the 68 stopped reruns of the validation took 20 to 26 s. The budget is a count, not a time: the same on every run for the same input numbering. It is not independent of the triangle ids: a remesher visits
        /// edges in id order, so another numbering is another remesh, and within an operation the tests stop at the first crossing, which the grid reports in an order that follows the ids.
        /// Counting every candidate would remove the second effect but raises the count (+39 % on the folded-tube test) and so moves the calibration below.
        /// </summary>
        public const long DefaultMaxRerunWork = 19416710;

        /// <summary> region reruns after a rerun that exceeded the budget (each one adds the crossings it left to the region) </summary>
        const int MaxRegionRounds = 4;

        /// <summary> no region rerun for more crossing pairs than this: the region would be most of the mesh, and every query walks the boxes </summary>
        const int MaxRegionPairs = 2000;

        /// <summary>
        /// Runs <paramref name="run"/> on a Remesher that <paramref name="make"/> builds for <paramref name="mesh"/> (in place, as
        /// the Remesher itself does), then, if needed, again on a copy of the input with the guard. make must create the remesher
        /// with its settings and constraints (projection target, MeshConstraintUtil, ...) for the mesh it gets, and must not set
        /// PreventSelfIntersections (Run sets it: false for the first run, true for the rerun); run does the passes
        /// (SetTargetEdgeLength, BasicRemeshPass calls, ...). Both are called once or twice, after a budget stop up to MaxRegionRounds more
        /// times, with a mesh equal to the input each time.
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
            rerunWork = 0;
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            if (make == null) throw new ArgumentNullException(nameof(make));
            if (run == null) throw new ArgumentNullException(nameof(run));
            DMesh3 original = new DMesh3(mesh);
            Remesher r = make(mesh);
            r.PreventSelfIntersections = false;
            run(r);
            if (!MeshRepairMetrics.HasSelfIntersections(mesh))
                return GuardedRemeshStatus.Unguarded;
            if (MeshRepairMetrics.HasSelfIntersections(original))
                return GuardedRemeshStatus.InputIntersecting;
            if (maxRerunTriangles > 0 && mesh.TriangleCount > maxRerunTriangles)
                return GuardedRemeshStatus.TooLargeForRerun;
            DMesh3 again = new DMesh3(original);
            Remesher r2 = make(again);
            r2.PreventSelfIntersections = true;
            if (maxRerunWork > 0)
                r2.Progress = new ProgressCancel(() => r2.GuardWork > maxRerunWork);
            run(r2);
            rerunWork = r2.GuardWork;
            if (maxRerunWork > 0 && r2.GuardWork > maxRerunWork) {
                // (the edge length of the first remesher after its run: run may be what sets it)
                if (RegionRerun(mesh, original, make, run, maxRerunWork, r.MaxEdgeLength))
                    return GuardedRemeshStatus.GuardedRegionRerun;
                return GuardedRemeshStatus.RerunBudgetExceeded;
            }
            mesh.Copy(again);
            return GuardedRemeshStatus.GuardedRerun;
        }

        // a region result replaces the unguarded one only if it is clean (or has no defect the input does not have) and lies at most one
        // edge length farther from the input, both ways
        static bool region_result_is_good(DMesh3 next, DMesh3 unguarded, DMesh3 original, double maxEdge)
        {
            // (every defect, not only the first: on an open input a second one would hide behind "not closed")
            MeshRobustRepair.Defects defects = MeshRobustRepair.FindDefects(next, false);
            if (defects != MeshRobustRepair.Defects.None && (defects & ~MeshRobustRepair.FindDefects(original, false)) != 0)
                return false;
            double d = distance(original, next, maxEdge);
            return d <= maxEdge || d <= distance(original, unguarded, maxEdge) + maxEdge;
        }

        static double distance(DMesh3 a, DMesh3 b, double maxEdge)
        {
            var hausdorff = new MeshHausdorffDistance(a, b) { Tolerance = 0.25 * maxEdge };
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

        // mesh: the unguarded result (with crossings), replaced only by a result without any
        internal static bool RegionRerun(DMesh3 mesh, DMesh3 original, Func<DMesh3, Remesher> make, Action<Remesher> run, long maxWork, double maxEdge)
        {
            var boxes = new List<AxisAlignedBox3d>();
            RegionDiag = "";
            string end = "rounds";
            DMesh3 crossing = mesh;
            long used = 0;
            for (int round = 0; round < MaxRegionRounds; ++round) {
                List<Index2i> pairs = MeshRepairMetrics.SelfIntersectionPairsAtMost(crossing, MaxRegionPairs - boxes.Count);
                if (pairs.Count == 0 || boxes.Count + pairs.Count > MaxRegionPairs)
                    { end = pairs.Count == 0 ? "nopairs" : "toomany"; break; }
                DMesh3 next = new DMesh3(original);
                Remesher r = make(next);
                r.PreventSelfIntersections = true;
                AddCrossingBoxes(boxes, crossing, pairs, maxEdge);
                r.GuardBoxes = boxes;
                r.Progress = new ProgressCancel(() => used + r.GuardWork > maxWork);
                run(r);
                used += r.GuardWork;
                RegionDiag += $"{pairs.Count}:{used} ";
                if (used > maxWork)
                    { end = "budget"; break; }
                if (!MeshRepairMetrics.HasSelfIntersections(next)) {
                    // free of crossings is not enough: a part can have shrunk away
                    if (!region_result_is_good(next, mesh, original, maxEdge))
                        { end = $"refused defects[{MeshRobustRepair.FindDefects(next, false)}] d {distance(original, next, maxEdge) / maxEdge:F2}"; break; }
                    RegionDiag += "kept";
                    mesh.Copy(next);
                    return true;
                }
                crossing = next;
            }
            RegionDiag += end;
            return false;
        }
    }
}
