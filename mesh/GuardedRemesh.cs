using System;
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
        /// <summary> the unguarded result has a crossing, but the guarded rerun used more than maxRerunWork exact pair tests (Remesher.GuardWork) and was stopped: the unguarded result is kept (it has self-intersections) </summary>
        RerunBudgetExceeded
    }

    /// <summary>
    /// Remeshing with the self-intersection guard only where it is needed (issue #2664, "option C"): run the remesher without
    /// PreventSelfIntersections, test the result exactly (MeshRepairMetrics.SelfIntersections, about 6 % of the time of the run
    /// on Thingi10K), and only if it has a crossing that the input did not have, remesh the input again with the guard.
    /// The guard costs about 5 to 8 times the time of the run without it (benchmarks/RealDataModulesThingi, remesh module); on the
    /// Thingi10K models most results are clean without it only in 57 % (default recipe, creases 30 degrees, projection), on ABC
    /// models in 99 %. The result of a rerun is the result PreventSelfIntersections gives: bit-identical to a Remesher with the guard on.
    /// The rerun is stopped at a work budget (DefaultMaxRerunWork: exact pair tests, the same on every run; 40 of 3129 Thingi10K models took more
    /// than 20 s with the guard always on, 2 with the budget) and the unguarded result is kept; a size limit (maxRerunTriangles) is optional.
    /// </summary>
    public static class GuardedRemesh
    {
        /// <summary>
        /// Default of the work budget of the rerun: exact triangle pair tests of its edge operations (Remesher.GuardWork), the 95th percentile of the
        /// reruns on 3129 Thingi10K models at the CLI recipe (owner 2026-12-14, issue #2664): 97.5 % of the models clean, 2 in 3129 over 20 s in the
        /// simulation, 7 of the 68 stopped reruns of the validation took 20 to 26 s. The budget is a count, not a time: the same on every run for the same input numbering. It is not independent of the triangle ids: a remesher visits
        /// edges in id order, so another numbering is another remesh, and within an operation the tests stop at the first crossing, which the grid reports in an order that follows the ids.
        /// Counting every candidate would remove the second effect but raises the count (+39 % on the folded-tube test) and so moves the calibration below.
        /// </summary>
        public const long DefaultMaxRerunWork = 19416710;

        /// <summary>
        /// Runs <paramref name="run"/> on a Remesher that <paramref name="make"/> builds for <paramref name="mesh"/> (in place, as
        /// the Remesher itself does), then, if needed, again on a copy of the input with the guard. make must create the remesher
        /// with its settings and constraints (projection target, MeshConstraintUtil, ...) for the mesh it gets, and must not set
        /// PreventSelfIntersections (Run sets it: false for the first run, true for the rerun); run does the passes
        /// (SetTargetEdgeLength, BasicRemeshPass calls, ...). Both are called once or twice, with a mesh equal to the input each time.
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
        /// GuardWork of the rerun (0 if there was none). The rerun's own Progress (set by make) is replaced while a budget is given.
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
            if (maxRerunWork > 0 && r2.GuardWork > maxRerunWork)
                return GuardedRemeshStatus.RerunBudgetExceeded;
            mesh.Copy(again);
            return GuardedRemeshStatus.GuardedRerun;
        }
    }
}
