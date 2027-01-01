using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace g3
{
	public partial class Reducer
	{
        internal StageProgressReporter activeProgress;

        /// <summary>
        /// Run the reduction with the current target mode (normally called by the ReduceTo... functions).
        /// Quadrics are recomputed from the current mesh on each call.
        /// </summary>
        public virtual void DoReduce()
        {
            NonFiniteVertices = 0;
            CheckStatus = ReducerCheckStatus.NotChecked;
            CrossingPairsLeft = 0;
            ShapeStatus = ReducerShapeStatus.NotChecked;
            ShapeWarning = null;
            reset_patch_status();
            largestError = 0;
            inputSamples = null;
            TargetReached = true;
            if (mesh.TriangleCount == 0)    // badness if we don't catch this...
                return;
            count_non_finite();
            List<Vector3d> samples = input_samples();
            if (keep_shape_applies())
                reduce_and_keep_shape();
            else
                reduce_once_checked(null, true);
            inputSamples = samples;
            inputSamplesStamp = mesh.ShapeTimestamp;
            TargetReached = count_reached();
        }

        /// <summary>
        /// Output: the number of vertices with a coordinate that is NaN or infinite, as the last ReduceTo... or FastCollapsePass
        /// found them before it started. The reduction goes on around them; above 0 the mesh is not usable as it is.
        /// </summary>
        public int NonFiniteVertices;

        /// <summary>
        /// Output: how far the last ReduceTo... moved the surface, as an estimate in the units of the mesh. It is the larger of two values: the largest root
        /// mean square distance of a new vertex to the planes of the original triangles it stands for, and the largest distance of up to 2,000 original
        /// vertices (evenly by id) to the result. On real models the true largest distance was up to 3 times as large in three of four results, and over
        /// 6 times in one of ten: a small spot can be missed, eg one result triangle that cuts across a curve. It can also be several times too large (up to 8 times on
        /// models of many parts), as the planes go on beyond their triangles. A large value is a reason to look, a small one no proof; measure it with
        /// MeshHausdorffDistance. A value of some percent of the model's size means that whole parts have lost their shape, which happens when TargetReached is false or the target is close to the fewest triangles the mesh can have.
        /// The distances are measured when the value is read for the first time, so read it before you change the mesh. NaN if they can't be measured: the
        /// mesh was changed before the first read, no triangle is left, or the input had vertices that are not finite. 0 after FastCollapsePass.
        /// </summary>
        public double LargestErrorEstimate { get { lock (measureLock) { measure_input_samples(); return largestError; } } }
        readonly object measureLock = new object();     // (two first reads at the same time)

        /// <summary>
        /// Output: did the last ReduceToTriangleCount or ReduceToVertexCount get down to its count? If not, the count was too small for the shape (ShapeStatus = KeptByRepeat, see KeepShape), or some parts can't have fewer triangles (a closed part keeps at least 4), and
        /// the result is the last one with an error to the planes (see LargestErrorEstimate) at or below 1 % of the diagonal of the mesh, or one with 1.25 times the fewest triangles (vertices) it can be reduced to if that is less.
        /// Going on would cost the large parts their shape and miss the count all the same. So it can have more triangles than the result for a larger count that is reached: check this before the result is used as the next level of detail.
        /// With MaxDeviation, and in a derived class, it is the one with the fewest.
        /// True after the other ReduceTo... functions.
        /// </summary>
        public bool TargetReached { get; private set; } = true;

        // the quadric's trace is the weight of its planes (their normals have length 1)
        void note_error(int vid)
        {
            QuadricError q = vertQuadrics[vid];
            double e = error_estimate(ref q, mesh.GetVertex(vid));
            if (e > largestError)       // (not for a NaN: no planes, or an error below zero by rounding)
                largestError = e;
        }

        double largestError;                  // the largest distance to the planes (note_error), later also to the measured vertices
        internal int ErrorSamples = 2000;   // the most vertices of the input that LargestErrorEstimate measures; 0: none
        List<Vector3d> inputSamples;        // still to measure, null if done
        int inputSamplesStamp;              // ShapeTimestamp of the result they belong to

        // vertices of the input, evenly by id
        List<Vector3d> input_samples()
        {
            if (ErrorSamples <= 0)
                return null;
            var samples = new List<Vector3d>();
            int step = (mesh.VertexCount + ErrorSamples - 1) / ErrorSamples, i = 0;
            foreach (int vid in mesh.VertexIndices()) {
                if (i++ % step == 0 && mesh.GetVtxEdgeCount(vid) > 0)
                    samples.Add(mesh.GetVertex(vid));
            }
            return samples;
        }

        // The errors to the planes don't see a surface that draws back along its own planes (#4641), these distances do; they miss small parts
        // of a large mesh, which the planes see. So the larger of both counts. On small meshes this takes up to a sixth of the reduction's time,
        // so it is done when the value is read.
        void measure_input_samples()
        {
            List<Vector3d> samples = inputSamples;
            if (samples == null)
                return;
            if (mesh.TriangleCount == 0 || mesh.ShapeTimestamp != inputSamplesStamp || NonFiniteVertices > 0) {
                largestError = double.NaN;      // (not the errors to the planes alone: they can be far too low)
                inputSamples = null;
                return;
            }
            var tree = new DMeshAABBTree3(mesh, true);
            foreach (Vector3d v in samples) {
                // (stops at the first triangle no farther than the largest distance so far)
                double sqr = double.MaxValue;
                if (tree.FindTriangleWithin(v, largestError, ref sqr, out int tid) == false && tid != DMesh3.InvalidID)
                    largestError = Math.Max(largestError, Math.Sqrt(sqr));
            }
            inputSamples = null;        // (last: if the tree throws, the next read tries again)
        }

        double error_estimate(ref QuadricError q, Vector3d p)
        {
            double weight = q.Axx + q.Ayy + q.Azz;
            return Math.Sqrt(evaluate(ref q, p) / weight) / quadricScale;
        }

        // an edge whose best point is too far outside goes back into the queue with the best point on itself, which never is
        void queue_with_point_on_edge(int eid)
        {
            Index2i ev = mesh.GetEdgeV(eid);
            QuadricError q = EdgeQuadrics[eid].q;
            Vector3d onEdge = best_on_edge(ref q, ev.a, ev.b);
            EdgeQuadrics[eid] = new QEdge(eid, ref q, ref onEdge);
            EdgeQueue.Insert(eid, queue_priority(eid, evaluate(ref q, onEdge)));
        }

        void count_non_finite()
        {
            int n = 0;
            foreach (int vid in mesh.VertexIndices()) {
                if (mesh.GetVertex(vid).IsFinite == false)
                    n++;
            }
            NonFiniteVertices = n;
        }

        // one reduction, as DoReduce before the check; report: the stages go to Progress
        void reduce_once(bool report)
        {
            largestError = 0;
            volumeChange = volumeChangeAtStart;
            partChange = partChangeAtStart == null ? null : (double[])partChangeAtStart.Clone();

            ensure_vertex_pairs();      // (first: it may throw, before any state of the pass is begun)
            StageProgressReporter prevProgress = activeProgress;
            activeProgress = report ? prevProgress ?? CreateProgressReporter() : null;
            try {
            begin_pass();
            start_collapse_log();
            bool replayed = ReplayLog != null && can_replay();
            if (replayed) {
                begin_setup();
                replay_log();
                end_setup();
                if (Cancelled())
                    return;
            }
            init_localized_masks();

            begin_setup();
            bool patches = use_patches();
            ensure_deviation_reference();
            if (patches == false) {
                ensure_triangle_grid();
                ensure_parts();
            }
            ensure_obstacle_deg_cache();
            if (patches) {
                patchCancelled = false;
                patchCaller = Environment.CurrentManagedThreadId;
                setup_in_parallel();
            } else if (replayed == false) {
                Precompute();
                ensure_reference_normals();
                if (Cancelled())
                    return;
                InitializeVertexQuadrics();
            }
            if (Cancelled())
                return;
            begin_step_back();
            if (patches) {
                if (reduce_in_patches_checked() == false)
                    return;
                if (ReduceMode == TargetModes.TriangleCount && mesh.TriangleCount <= TargetCount) {
                    end_setup();
                    Reproject();
                    end_pass();
                    return;
                }
                // (what is left: a few collapses, or those at the borders of the last patches)
                ensure_triangle_grid();
                ensure_parts();
            }
            InitializeQueue();
            if (Cancelled())
                return;
            end_setup();

            begin_ops();

            begin_collapse();
            StageProgressReporter rep = activeProgress;
            int collapseTotal = 0;
            int collapseStart = 0;
            bool determinateCollapse = false;
            if (rep != null) {
                if (ReduceMode == TargetModes.VertexCount) {
                    collapseStart = mesh.VertexCount;
                    collapseTotal = Math.Max(0, collapseStart - TargetCount);
                    determinateCollapse = collapseTotal > 0;
                } else if (ReduceMode == TargetModes.TriangleCount) {
                    collapseStart = mesh.TriangleCount;
                    collapseTotal = Math.Max(0, collapseStart - TargetCount);
                    determinateCollapse = collapseTotal > 0;
                }
                rep.BeginStage("collapse", determinateCollapse ? collapseTotal : 0);
                if (Cancelled())
                    return;
            }
            int collapsedOps = 0;
            bowtieState = new sbyte[mesh.MaxVertexID];
            bowtieStamp = mesh.ShapeTimestamp;
            try {
            while (EdgeQueue.Count > 0) {

                // termination criteria
                if ( ReduceMode == TargetModes.VertexCount ) {
                    if (mesh.VertexCount <= TargetCount)
                        break;
                } else if ( ReduceMode == TargetModes.MaxQuadricError ) {
                    // Inspect the whole rounded bucket; the final position is checked in double below.
                    if (EdgeQueue.FirstPriority > priority(frame_error_limit(MaxQuadricError)))
                        break;
                } else {
                    if (mesh.TriangleCount <= TargetCount)
                        break;
                }

                COUNT_ITERATIONS++;
                int eid = EdgeQueue.Dequeue();
                if (!mesh.IsEdge(eid))
                    continue;
                if (Cancelled())
                    return;

                Index2i ends = mesh.GetEdgeV(eid);
                int vKept;
                ProcessResult result;
                enforceQuadricBudget = ReduceMode == TargetModes.MaxQuadricError;
                // (a subclass sees the reason of a refusal)
                askMeshFirst = MeshRefusalFirst && GetType() == typeof(Reducer);
                try {
                    result = CollapseEdge(eid, EdgeQuadrics[eid].collapse_pt, out vKept);
                } finally {
                    enforceQuadricBudget = false;
                    askMeshFirst = false;
                }
                if (result == ProcessResult.Ignored_TooFarOutside) {
                    queue_with_point_on_edge(eid);
                } else if (result == ProcessResult.Ok_Collapsed) {
                    if (pairKept2 >= 0) {
                        // an edge and its twin edge: each kept vertex gets the quadrics of its own sheet
                        vertQuadrics[vKept] = new QuadricError(ref vertQuadrics[vKept], ref vertQuadrics[pairRemoved1]);
                        vertQuadrics[pairKept2] = new QuadricError(ref vertQuadrics[pairKept2], ref vertQuadrics[pairRemoved2]);
                        int kept2 = pairKept2;
                        pairKept2 = -1;
                        note_error(vKept);
                        note_error(kept2);
                        log_for_step_back(vKept, pairRemoved1, kept2, pairRemoved2);
                        UpdateNeighbours(vKept);
                        UpdateNeighbours(kept2);
                    } else {
                        vertQuadrics[vKept] = EdgeQuadrics[eid].q;
                        note_error(vKept);
                        log_for_step_back(vKept, ends.a == vKept ? ends.b : ends.a, -1, -1);
                        UpdateNeighbours(vKept);
                        // (the quadric of an edge at the twin includes this vertex's: its edges are stale now)
                        if (pairTwin != null && pairTwin[vKept] >= 0)
                            UpdateNeighbours(pairTwin[vKept]);
                    }
                    if (rep != null) {
                        collapsedOps++;
                        if (determinateCollapse) {
                            int cur = ReduceMode == TargetModes.VertexCount ? mesh.VertexCount : mesh.TriangleCount;
                            rep.ReportUnits("collapse", Math.Max(0, collapseStart - cur), collapseTotal);
                        } else {
                            rep.ReportIndeterminate("collapse", collapsedOps);
                        }
                        if (Cancelled())
                            return;
                    }
                }
            }
            } finally {
                bowtieState = null;
            }
            if (rep != null && determinateCollapse)
                rep.CompleteStage("collapse", collapseTotal);
            end_collapse();
            end_ops();

            if (Cancelled())
                return;

            step_back_if_missed();
            Reproject();

            end_pass();
            } finally {
                end_step_back();
                patchCaller = 0;
                activeProgress = prevProgress;
            }
        }



        /// <summary>
        /// Collapse edges in order of increasing quadric error until mesh.TriangleCount &lt;= nCount (at least 1),
        /// or no allowed collapse is left. Modifies the mesh in place.
        /// </summary>
        public virtual void ReduceToTriangleCount(int nCount)
        {
            ReduceMode = TargetModes.TriangleCount;
            TargetCount = Math.Max(1,nCount);
            MinEdgeLength = double.MaxValue;
            DoReduce();
        }

        /// <summary>
        /// Collapse edges in order of increasing quadric error until mesh.VertexCount &lt;= nCount (at least 3),
        /// or no allowed collapse is left. Modifies the mesh in place.
        /// </summary>
        public virtual void ReduceToVertexCount(int nCount)
        {
            ReduceMode = TargetModes.VertexCount;
            TargetCount = Math.Max(3,nCount);
            MinEdgeLength = double.MaxValue;
            DoReduce();
        }

        /// <summary>
        /// Collapse edges in float-priority order, accepting only final collapse positions whose double
        /// quadric error is at most maxError (including constraint and inline projection adjustments).
        /// Errors are area-weighted squared distances (units length^4), or plain sums of squared distances
        /// to the original triangle planes if AreaWeightedQuadrics is false. AfterRefinement projection
        /// is a separate post-process and is not covered by this budget.
        /// </summary>
        public virtual void ReduceToMaxQuadricError(double maxError)
        {
            ReduceMode = TargetModes.MaxQuadricError;
            TargetCount = 1;
            MinEdgeLength = double.MaxValue;
            MaxQuadricError = maxError;
            DoReduce();
        }


        /// <summary>
        /// Collapse edges shorter than minEdgeLen, in order of increasing quadric error (edges longer than
        /// minEdgeLen are never collapsed), until no such edge is left in the queue. Modifies the mesh in place.
        /// A NaN length accepts no collapses.
        /// </summary>
        public virtual void ReduceToEdgeLength(double minEdgeLen)
        {
            ReduceMode = TargetModes.MinEdgeLength;
            TargetCount = 1;
            MinEdgeLength = minEdgeLen;
            DoReduce();
        }











        /// <summary>
        /// Quick pass without quadrics: collapse interior (non-boundary) edges shorter than fMinEdgeLength (and those of length 0) to
        /// their midpoint, iterating over all edges up to nRounds times (stops early when nothing collapses).
        /// Constraints, flip checks, MaxDeviation (with MaxDeviationTwoSided) and PreventSelfIntersections still apply. Pass
        /// MeshIsClosedHint = true to skip the boundary scan for a closed mesh. A NaN length accepts no collapses.
        /// </summary>
        public virtual void FastCollapsePass(double fMinEdgeLength, int nRounds = 1, bool MeshIsClosedHint = false)
        {
            NonFiniteVertices = 0;
            // (this pass is not checked: nothing of an earlier reduction is left standing)
            CheckStatus = ReducerCheckStatus.NotChecked;
            CrossingPairsLeft = 0;
            ShapeStatus = ReducerShapeStatus.NotChecked;
            ShapeWarning = null;
            reset_patch_status();
            largestError = 0;
            inputSamples = null;
            TargetReached = true;
            if (mesh.TriangleCount == 0)    // badness if we don't catch this...
                return;
            count_non_finite();

            ensure_vertex_pairs();
            StageProgressReporter prevProgress = activeProgress;
            activeProgress = prevProgress ?? CreateProgressReporter();
            try {
            start_collapse_log();
            init_localized_masks();
            MinEdgeLength = fMinEdgeLength;
            double min_sqr = MinEdgeLength * MinEdgeLength;
            ensure_deviation_reference();
            ensure_triangle_grid();
            ensure_parts();
            ensure_obstacle_deg_cache();

            // we don't collapse on the boundary
            HaveBoundary = false;

            begin_pass();

            begin_setup();
            Precompute(MeshIsClosedHint);
            ensure_reference_normals();
            if (Cancelled())
                return;
            end_setup();

            begin_ops();

            begin_collapse();

            int N = mesh.MaxEdgeID;
            int num_last_pass = 0;
            StageProgressReporter rep = activeProgress;
            int totalSteps = (rep != null && nRounds > 0 && N > 0 && (long)nRounds * N <= int.MaxValue) ? nRounds * N : 0;
            if (rep != null) {
                rep.BeginStage("collapse", totalSteps);
                if (Cancelled())
                    return;
            }
            bowtieState = new sbyte[mesh.MaxVertexID];
            bowtieStamp = mesh.ShapeTimestamp;
            try {
            for (int ri = 0; ri < nRounds; ++ri) {
                num_last_pass = 0;

                Vector3d va = Vector3d.Zero, vb = Vector3d.Zero;
                for (int eid = 0; eid < N; ++eid) {
                    if (rep != null) {
                        if (totalSteps > 0)
                            rep.ReportUnits("collapse", ri * N + eid + 1, totalSteps);
                        else
                            rep.ReportIndeterminate("collapse", num_last_pass);
                        if (Cancelled())
                            return;
                    }
                    if (!mesh.IsEdge(eid))
                        continue;
                    if (mesh.IsBoundaryEdge(eid))
                        continue;
                    if (Cancelled())
                        return;

                    mesh.GetEdgeV(eid, ref va, ref vb);
                    double len_sqr = va.DistanceSquared(ref vb);
                    if (len_sqr > min_sqr || (len_sqr == min_sqr && len_sqr > 0 && !double.IsInfinity(len_sqr)))     // (both squares can overflow or underflow)
                        continue;

                    COUNT_ITERATIONS++;

                    Vector3d midpoint = va * 0.5 + vb * 0.5;
                    int vKept;
                    ProcessResult result = CollapseEdge(eid, midpoint, out vKept);
                    if (result != ProcessResult.Ok_Collapsed && FastCollapseEndpointFallback && (ri == 0 || !FastCollapseFallbackFirstRoundOnly)
                        && (result == ProcessResult.Ignored_CreatesFlip || result == ProcessResult.Ignored_ExceedsDeviation || result == ProcessResult.Ignored_CreatesIntersection))
                        result = collapse_onto_end(eid, midpoint, out vKept);
                    if (result == ProcessResult.Ok_Collapsed) {
                        ++num_last_pass;
                    }
                }

                if (num_last_pass == 0)     // converged
                    break;
            }
            } finally {
                bowtieState = null;
            }
            if (rep != null && totalSteps > 0)
                rep.CompleteStage("collapse", totalSteps);
            end_collapse();
            end_ops();

            if (Cancelled())
                return;

            Reproject();

            end_pass();
            } finally {
                activeProgress = prevProgress;
            }
        }











        protected QuadricError[] vertQuadrics;

        // copy of the input for MaxDeviation
        protected DMeshAABBTree3 deviationTarget;
        protected TriangleDeviationBounds deviationBounds;

        /// <summary> the surface MaxDeviation is measured from (default: the mesh at the first reduction) </summary>
        public void SetDeviationReference(DMesh3 reference)
        {
            deviationTarget = new DMeshAABBTree3(new DMesh3(reference), true);
            deviationBounds = new TriangleDeviationBounds(deviationTarget.Mesh) { PatchBound = DeviationPatchBound, PatchTouchingEdges = DeviationPatchBound, PatchMinTargetSize = DeviationPatchBound ? 1 : 0 };
            reverseCoverage = null;     // (the reverse direction refers to the mesh at its start: MaxDeviationTwoSided then refuses)
        }

        // as before the first reduction with MaxDeviation on a mesh without a reference of its own (the check's repeat)
        void drop_deviation_reference()
        {
            deviationTarget = null;
            deviationBounds = null;
            reverseCoverage = null;
        }

        /// <summary> (internal) has a MaxDeviation reference been set (SetDeviationReference)? </summary>
        internal bool HasDeviationReference => deviationTarget != null;

        /// <summary>
        /// (internal) the MaxDeviation reference as a built tree, only read, so several Reducers share it (the slabs of a
        /// PartitionedReduction and its last pass all measure from the same original mesh); the tree's mesh must not change. flatRegions:
        /// FlatRegions.For(its mesh, MaxDeviation), found on first use (null: each Reducer finds its own)
        /// </summary>
        internal void SetDeviationReference(DMeshAABBTree3 reference, Lazy<FlatRegions> flatRegions = null)
        {
            deviationTarget = reference;
            deviationBounds = new TriangleDeviationBounds(reference.Mesh) { PatchBound = DeviationPatchBound, PatchTouchingEdges = DeviationPatchBound, PatchMinTargetSize = DeviationPatchBound ? 1 : 0, SharedFlatRegions = flatRegions };
        }

        // current triangles by grid cell, for PreventSelfIntersections
        protected TriangleHashGrid triangleGrid;
        /// <summary>
        /// (tests, benchmarks) the cell size of the self-intersection grid in mean edge lengths of the mesh at the
        /// start. The check's answers do not depend on it (only which candidates a query visits), so the reduction
        /// is the same bit for bit; larger cells mean fewer cells per query and per update (see
        /// the reducer profile in docs/internal/roadmap/alpha-wrap-and-repair.md)
        /// </summary>
        internal double GridCellEdgeLengths = 3.0;
        /// <summary> (tests) false: IsBowtieVertex on every collapse instead of the per-vertex states; the same answers </summary>
        internal bool CacheBowtieStates = true;
        protected HashSet<int> gridRingTris = new HashSet<int>();
        AxisAlignedBox3d[] gridNewBoxes = new AxisAlignedBox3d[16];
        // the projected edges of the new triangles of the collapse being checked (filled with gridNewBoxes in
        // collapse_creates_intersection, read only by its grid query, si_candidate)
        TriangleTriangleFilter.ProjectedEdges[] gridNewEdges = new TriangleTriangleFilter.ProjectedEdges[16];

        // PairCoincidentVertices, per vertex (null if off): the one other vertex at its position (-1 none; -2 three or more at the
        // position, or two that are the ends of an edge); and the smallest vertex id at its position, which names the position in the
        // self-intersection check (two triangles with a vertex of one position share it)
        int[] pairTwin;
        int[] pairCanon;
        // after a collapse of an edge with its twin edge: the kept vertex of the twin edge and the removed vertices (DoReduce adds
        // the quadrics); -1 if the last collapse was none
        int pairKept2 = -1, pairRemoved1 = -1, pairRemoved2 = -1;
        /// <summary> (tests, benchmarks) the edges collapsed together with their twin edge (PairCoincidentVertices), summed over all reductions of this instance </summary>
        internal long PairedCollapses;
	}
}
