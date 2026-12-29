using System;
using System.Collections.Generic;
using System.Threading;
using System.Threading.Tasks;
using gs;

namespace g3
{
    /// <summary> What Reducer.CheckSelfIntersections found about the result of the last reduction (see Reducer.CheckStatus) </summary>
    public enum ReducerCheckStatus
    {
        /// <summary> no check ran (see Reducer.CheckSelfIntersections), or a cancel came before it ended </summary>
        NotChecked,
        /// <summary> the result has no self-intersection </summary>
        Clean,
        /// <summary> the first result had more crossing pairs than the input; the input was reduced again with
        /// PreventSelfIntersections, and that result has none </summary>
        Repeated,
        /// <summary> the result has self-intersections (Reducer.CrossingPairsLeft). The result did not have more crossing pairs
        /// than the input, the guarded repeat left some too, or both have more than the check counts. They need not be the
        /// input's own: new crossings can be there where old ones vanished </summary>
        CrossingsLeft
    }

    public partial class Reducer
    {
        /// <summary>
        /// If true (default), ReduceToTriangleCount, ReduceToVertexCount, ReduceToEdgeLength and ReduceToMaxQuadricError check
        /// their result for self-intersections (exact tests, as MeshRepairMetrics.HasSelfIntersections; with
        /// PairCoincidentVertices, vertices at one position count as one). Only where the result has more crossing pairs than
        /// the input is the mesh restored and reduced again with PreventSelfIntersections = true; that result is kept, bit for
        /// bit the one of a reducer with the option set. The repeat costs a slow reduction and may end with more triangles
        /// than the target. A result that passes the check is the one without the check, bit for bit.
        /// CheckStatus says what was found.
        /// Not checked (CheckStatus = NotChecked): with PreventSelfIntersections already set, FastCollapsePass, a subclass
        /// (unless it overrides SupportsCheckRepeat), a localized replay, and a second or later reduction on one instance with
        /// MaxDeviationTwoSided. Parts that move into or out of each other without a crossing are not found (with the option
        /// PreventSelfIntersections they are refused). A mesh with a NaN or infinite coordinate is not checked either.
        /// </summary>
        public bool CheckSelfIntersections = true;

        /// <summary> what the check found about the result of the last reduction </summary>
        public ReducerCheckStatus CheckStatus { get; private set; }

        /// <summary> the crossing triangle pairs of the result (CheckStatus = CrossingsLeft), else 0. Pairs are counted up to
        /// 100,000: the value 100,001 means more than that </summary>
        public int CrossingPairsLeft { get; private set; }

        /// <summary> (tests) where the count of crossing pairs stops: their number can grow with the square of the triangles </summary>
        internal int CrossingPairsLimit = 100000;

        /// <summary>
        /// May the check restore the mesh and reduce it a second time on this instance? True for Reducer itself. A subclass
        /// whose hooks keep state of their own has to reset it for the second run, or leave this false.
        /// </summary>
        protected virtual bool SupportsCheckRepeat { get { return GetType() == typeof(Reducer); } }

        bool check_applies()
        {
            return CheckSelfIntersections && !PreventSelfIntersections && SupportsCheckRepeat && KeepClearOf == null
                && LocalizedSelfIntersectionVertices == null && ReplayLog == null
                // (the coverage of an earlier two-sided reduction changes with the run and cannot be restored)
                && !(two_sided_active && reverseCoverage != null);
        }

        void reduce_and_check()
        {
            var original = new DMesh3(mesh);
            MeshConstraints constraintsBefore = constraints == null ? null : constraints.Copy();
            bool hadReference = deviationTarget != null;

            reduce_once(true);
            // (the exact tests need finite coordinates)
            if (Cancelled() || !all_finite(mesh))
                return;
            if (!crosses(mesh)) {
                if (!Cancelled())
                    CheckStatus = ReducerCheckStatus.Clean;
                return;
            }
            int found = crossing_pairs(mesh);
            if (Cancelled())
                return;
            // (repeated only if the input has fewer pairs than the result; above the limit for both, nothing is known)
            if (crosses_at_least(original, found)) {
                report_left(found);
                return;
            }
            if (Cancelled())
                return;

            // reduce the input again with the guard, in the caller's mesh
            var first = new DMesh3(mesh);
            MeshConstraints constraintsFirst = constraints == null ? null : constraints.Copy();
            List<Index2i> logFirst = collapseLog;
            List<Vector3d> positionsFirst = collapsePositions;
            double errorFirst = LargestErrorEstimate;
            mesh.Copy(original);
            if (constraints != null)
                constraints.CopyFrom(constraintsBefore);
            var referenceFirst = (deviationTarget, deviationBounds, reverseCoverage);
            if (!hadReference)
                drop_deviation_reference();
            StageProgressReporter stages = CreateProgressReporter();
            if (stages != null)
                stages.BeginStage("repeat with the self-intersection guard", 0);
            PreventSelfIntersections = true;
            try {
                reduce_once(false);
            } finally {
                PreventSelfIntersections = false;
            }
            if (Cancelled()) {
                // (a half-done repeat is worth less than the finished first run)
                mesh.Copy(first);
                if (constraints != null)
                    constraints.CopyFrom(constraintsFirst);
                collapseLog = logFirst;
                collapsePositions = positionsFirst;
                LargestErrorEstimate = errorFirst;
                // (a later reduction goes on from the first run's deviation state)
                (deviationTarget, deviationBounds, reverseCoverage) = referenceFirst;
                if (reverseCoverage != null)
                    reverseCoverage.Stamp = mesh.ShapeTimestamp;
                return;
            }
            if (crosses(mesh))
                report_left(crossing_pairs(mesh));
            else if (!Cancelled())
                CheckStatus = ReducerCheckStatus.Repeated;
        }

        static bool all_finite(DMesh3 m)
        {
            foreach (int v in m.VertexIndices())
                if (!m.GetVertex(v).IsFinite)
                    return false;
            return true;
        }

        void report_left(int pairs)
        {
            if (Cancelled())
                return;
            CrossingPairsLeft = pairs;
            CheckStatus = ReducerCheckStatus.CrossingsLeft;
        }

        bool crosses(DMesh3 m)
        {
            // (HasSelfIntersections: a count that stops at the first pair)
            return crossing_pairs(m, 0) > 0;
        }

        // the crossing pairs, or CrossingPairsLimit + 1 if there are more (the count stops there)
        int crossing_pairs(DMesh3 m, int limit)
        {
            int n = count_cancellable(cancel => PairCoincidentVertices ? MeshRepairMetrics.SelfIntersectionsByPosition(m, limit, cancel)
                : MeshRepairMetrics.SelfIntersectionPairsAtMost(m, limit, cancel).Count);
            return Math.Min(n, limit + 1);
        }

        // the count can take seconds (its pair tests can grow with the square of the triangles). With a ProgressCancel it runs on a
        // thread of its own and this one asks: the caller's cancel function may belong to the caller's thread. A cancelled count
        // is worth nothing, and Cancelled() stays true: the callers ask it before they use the number
        int count_cancellable(Func<CancellationToken, int> count)
        {
            if (Progress == null)
                return count(CancellationToken.None);
            if (Cancelled())
                return 0;
            using (var source = new CancellationTokenSource()) {
                bool serial = gParallel.SerialOnThisThread;
                Task<int> run = Task.Factory.StartNew(() => { gParallel.SerialOnThisThread = serial; return count(source.Token); },
                    CancellationToken.None, TaskCreationOptions.LongRunning, TaskScheduler.Default);
                try {
                    while (!((IAsyncResult)run).AsyncWaitHandle.WaitOne(20) && !Cancelled()) { }
                } finally {
                    // (also if the cancel function throws: the count must not go on reading the mesh)
                    if (!run.IsCompleted) source.Cancel();
                    ((IAsyncResult)run).AsyncWaitHandle.WaitOne();
                }
                return run.GetAwaiter().GetResult();
            }
        }

        int crossing_pairs(DMesh3 m)
        {
            return crossing_pairs(m, CrossingPairsLimit);
        }

        bool crosses_at_least(DMesh3 m, int pairs)
        {
            return crossing_pairs(m, pairs - 1) >= pairs;
        }
    }
}
