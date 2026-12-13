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
    /// Above MaxRerunTriangles result triangles no rerun is made (the time of the guard grows faster than linearly in the
    /// tail, 40 of 3129 Thingi10K models took more than 20 s with it): the unguarded result is kept and the status says so.
    /// </summary>
    public static class GuardedRemesh
    {
        /// <summary> Default of the size limit: result triangles of the unguarded run above which no guarded rerun is made. </summary>
        public const int DefaultMaxRerunTriangles = 25000;

        /// <summary>
        /// Runs <paramref name="run"/> on a Remesher that <paramref name="make"/> builds for <paramref name="mesh"/> (in place, as
        /// the Remesher itself does), then, if needed, again on a copy of the input with the guard. make must create the remesher
        /// with its settings and constraints (projection target, MeshConstraintUtil, ...) for the mesh it gets, and must not set
        /// PreventSelfIntersections (Run sets it: false for the first run, true for the rerun); run does the passes
        /// (SetTargetEdgeLength, BasicRemeshPass calls, ...). Both are called once or twice, with a mesh equal to the input each time.
        /// With a rerun, the contents of <paramref name="mesh"/> are replaced by the guarded result.
        /// </summary>
        /// <param name="maxRerunTriangles">no rerun if the unguarded result has more triangles than this (0 or less: always rerun)</param>
        public static GuardedRemeshStatus Run(DMesh3 mesh, Func<DMesh3, Remesher> make, Action<Remesher> run, int maxRerunTriangles = DefaultMaxRerunTriangles)
        {
            return Run(mesh, make, run, maxRerunTriangles, 0, out long _);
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
