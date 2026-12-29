using System;
using System.Collections.Generic;
using System.Collections;
using System.Diagnostics;

namespace g3 {
	public partial class Remesher
    {
        /// <summary> sets NonFiniteVertices; true if there are any (the pass is skipped) </summary>
        protected bool has_non_finite_vertices()
        {
            DVector<double> verts = mesh.VerticesBuffer;
            RefCountVector refs = mesh.VerticesRefCounts;
            int n = 0, NV = mesh.MaxVertexID;
            for (int vid = 0; vid < NV; ++vid) {
                if (refs.isValidUnsafe(vid) && (MathUtil.IsFinite(verts[3 * vid]) && MathUtil.IsFinite(verts[3 * vid + 1]) && MathUtil.IsFinite(verts[3 * vid + 2])) == false)
                    n++;
            }
            NonFiniteVertices = n;
            return n > 0;
        }

		/// <summary> smoothing step per pass, in [0,1]: each vertex moves this fraction towards its smoothed position </summary>
		public double SmoothSpeedT = 0.1f;
		/// <summary> weights of the smoothing: uniform (one-ring centroid), cotangent or mean-value </summary>
		public enum SmoothTypes {
			Uniform, Cotan, MeanValue
		};
		/// <summary> smoothing weights used if CustomSmoothF is not set </summary>
		public SmoothTypes SmoothType = SmoothTypes.Uniform;

        /// <summary> this overrides default smoothing if provided: (mesh, vertex id, SmoothSpeedT) -> new position </summary>
        public Func<DMesh3, int, double, Vector3d> CustomSmoothF;

        
        // Sometimes we need to have very granular control over what happens to
        // specific vertices. This function allows client to specify such behavior.
        // Somewhat redundant w/ VertexConstraints, but simpler to code.
        /// <summary> per-vertex overrides returned by VertexControlF </summary>
        [Flags] public enum VertexControl
        {
            AllowAll = 0,
            NoSmooth = 1,
            NoProject = 2,
            NoMovement = NoSmooth | NoProject
        }
        /// <summary> optional per-vertex control (vertex id -> allowed movement); null = allow all </summary>
        public Func<int, VertexControl> VertexControlF;


        // other options

        // [RMS] this is a debugging aid, will break to debugger if these edges are touched, in debug builds
        public List<int> DebugEdges = new List<int>();

        /// <summary> if a projection target is set, we can project onto it in different ways </summary>
        public enum TargetProjectionMode
        {
            NoProjection,           // disable projection
            AfterRefinement,        // do all projection after the refine/smooth pass
            Inline                  // project after each vertex update. Better results but more
                                    // expensive because eg we might create a vertex with
                                    // split, then project, then smooth, then project again.
        }
        /// <summary> when vertices are projected onto the projection target. Default AfterRefinement </summary>
        public TargetProjectionMode ProjectionMode = TargetProjectionMode.AfterRefinement;

        // this just lets us write more concise tests below
        bool EnableInlineProjection { get { return ProjectionMode == TargetProjectionMode.Inline; } }

        /// <summary> enable parallel projection. Only applied in AfterRefinement mode </summary>
        public bool EnableParallelProjection = true;

        /// <summary>
        /// Enable parallel smoothing (default true). With EnableSmoothInPlace this produces slightly different
        /// results across runs (order side-effects); with the default buffered smoothing the positions are
        /// computed from the previous pass.
        /// </summary>
        public bool EnableParallelSmooth = true;

        /// <summary>
        /// if smoothing is done in-place, we don't need an extra buffer, but also 
        /// there will some randomness introduced in results. Probably worse. Default false
        /// </summary>
        public bool EnableSmoothInPlace = false;

		/// <summary> remesh mesh m in place </summary>
		public Remesher(DMesh3 m) : base(m)
        {
		}
        protected Remesher()        // for subclasses that extend our behavior
        {
        }



        /// <summary> the surface vertices are projected onto, or null </summary>
        public IProjectionTarget ProjectionTarget {
            get { return this.target; }
        }
        /// <summary>
        /// Set the surface the vertices are projected onto (see ProjectionMode), typically
        /// MeshProjectionTarget.Auto(copy of the input mesh) to stay on the original shape. Null disables projection.
        /// </summary>
        public void SetProjectionTarget(IProjectionTarget target)
        {
            this.target = target;
        }

        
        /// <summary>
        /// Set min/max edge-lengths to sane values for given target edge length:
        /// MinEdgeLength = 0.66 * fLength, MaxEdgeLength = 1.33 * fLength
        /// </summary>
        public void SetTargetEdgeLength(double fLength)
        {
            // from Botsch paper
            //MinEdgeLength = fLength * (4.0/5.0);
            //MaxEdgeLength = fLength * (4.0/3.0);
            // much nicer!! makes sense as when we split, edges are both > min !
            MinEdgeLength = fLength * 0.66;
            MaxEdgeLength = fLength * 1.33;
        }


        public bool ENABLE_PROFILING = false;


        // glboal mesh info that, if known, lets us avoid work in remesh
        bool MeshIsClosed = false;

        /// <summary>
        /// we can vastly speed things up if we precompute some invariants. 
        /// You need to re-run this if you are changing the mesh externally
        /// between remesh passes, otherwise you will get weird results.
        /// But you will probably still come out ahead, computation-time-wise.
        /// Optional: BasicRemeshPass() detects a closed mesh (no boundary edges, which skips boundary-vertex checks in
        /// the flip test) at the start of each pass by itself, so calling this changes no result.
        /// </summary>
        public virtual void Precompute()
        {
            detect_closed_mesh();
        }

        // if we know mesh is closed, we can skip is-boundary checks, which makes
        // the flip-valence tests much faster! (The result is the same either way: no vertex of a closed mesh is a
        // boundary vertex, and splits, flips and collapses keep it closed.)
        protected void detect_closed_mesh()
        {
            MeshIsClosed = true;
            foreach (int eid in mesh.EdgeIndices()) {
                if (mesh.IsBoundaryEdge(eid)) {
                    MeshIsClosed = false;
                    break;
                }
            }
        }



        /// <summary>
        /// Number of edges that were modified in previous Remesh pass.
        /// If this number gets small relative to edge count, you have probably converged (ish)
        /// </summary>
        public int ModifiedEdgesLastPass = 0;





        /// <summary>
        /// Linear edge-refinement pass, followed by smoothing and projection
        /// - Edges are processed in prime-modulo-order to break symmetry
        /// - smoothing is done in parallel if EnableParallelSmooth = true
        /// - Projection pass if ProjectionMode == AfterRefinement
        /// - number of modified edges returned in ModifiedEdgesLastPass
        /// Modifies the mesh in place; returns early (leaving a valid mesh) if Progress is cancelled,
        /// and does nothing for an empty mesh.
        /// </summary>
		public virtual void BasicRemeshPass() {
            if (mesh.TriangleCount == 0)    // badness if we don't catch this...
                return;
            if (has_non_finite_vertices())
                return;

            if (checked_pass())
                return;

            holdAttempts = 0;       // (a cancelled repeat leaves it above 0)
            while (basic_pass()) { }        // (RejectInvertingPasses: again without the parts that it turned inside out)
        }

        internal StageProgressReporter activeProgress;

        // one attempt of BasicRemeshPass; true: it was undone and has to be repeated (hold_inverting_parts)
        bool basic_pass()
        {
            StageProgressReporter prevProgress = activeProgress;
            activeProgress = prevProgress ?? CreateProgressReporter();
            try {
            begin_pass();
            if (MaxDeviation > 0)
                ensure_deviation_reference();       // the default reference: the mesh before the pass changes it
            detect_closed_mesh();       // (the mesh may have been changed since the last pass)
            object inversionGuard = begin_inversion_guard();

            // Iterate over all edges in the mesh at start of pass.
            // Some may be removed, so we skip those.
            // However, some old eid's may also be re-used, so we will touch
            // some new edges. Can't see how we could efficiently prevent this.
            //
            begin_ops();

            ModifiedEdgesLastPass = 0;
            bool completed = true;
            if (skipEdges) {
            } else if (SeparateSweeps) {
                try {
                    begin_sizing();
                    foreach (Operations op in new[] { Operations.Split, Operations.Collapse, Operations.Flip }) {
                        sweepOperations = op;
                        if (completed)
                            completed = process_edges();
                    }
                } finally { sweepOperations = Operations.All; end_sizing(); }
            } else {
                completed = process_edges();
            }
            if (completed == false)
                return false;
            end_ops();

            if (Cancelled())
                return false;

            beforeSmoothing = null;
            begin_smooth();
            if (EnableSmoothing && SmoothSpeedT > 0) {
                if (EnableSmoothInPlace && !(MaxDeviation > 0))     // (MaxDeviation: buffered, so the moves are checked)
                    FullSmoothPass_InPlace(EnableParallelSmooth);
                else
                    FullSmoothPass_Buffer(EnableParallelSmooth);
                DoDebugChecks();
            }
            end_smooth();

            if (Cancelled())
                return false;

            begin_project();
            if (target != null && ProjectionMode == TargetProjectionMode.AfterRefinement) {
                FullProjectionPass();
                DoDebugChecks();
            }
            end_project();

            if (Cancelled())
                return false;

            end_inversion_guard(inversionGuard);
            end_pass();
            return repeatPass;
            } finally {
                activeProgress = prevProgress;
            }
		}

        [Flags]
        enum Operations { Split = 1, Collapse = 2, Flip = 4, All = 7 }
        // the operations ProcessEdge may do (SeparateSweeps: one kind at a time)
        Operations sweepOperations = Operations.All;

        string current_edges_stage()
        {
            switch (sweepOperations) {
                case Operations.Split: return "edges:split";
                case Operations.Collapse: return "edges:collapse";
                case Operations.Flip: return "edges:flip";
                default: return "edges";
            }
        }

        // PROTOTYPE: which edges have anything to do is found in parallel; one core visits those, and the ones near an edit, in the usual order
        internal bool TestAhead = false; internal static long AheadVisited, AheadTotal; internal static double AheadTestS, AheadLoopS;
        bool may_change(int e)
        {
            EdgeConstraint k = constraints == null ? EdgeConstraint.Unconstrained : constraints.GetEdgeConstraint(e);
            if (k.NoModifications) return false;
            Index2i ev = mesh.GetEdgeV(e), et = mesh.GetEdgeT(e);
            Vector3d A = mesh.GetVertex(ev.a), B = mesh.GetVertex(ev.b); double l2 = A.DistanceSquared(B);
            if (sweepOperations == Operations.Flip) {
                if (et.b == DMesh3.InvalidID || !k.CanFlip) return false;
                Index2i ov = mesh.GetEdgeOpposingV(e);
                int err(int v, int d) { if (!MeshIsClosed && mesh.IsBoundaryVertex(v)) return Math.Abs(d); int n = mesh.GetVtxEdgeCount(v); return Math.Abs(n + d - 6); }
                if (err(ev.a, -1) + err(ev.b, -1) + err(ov.a, 1) + err(ov.b, 1) < err(ev.a, 0) + err(ev.b, 0) + err(ov.a, 0) + err(ov.b, 0)) return true;
                return flip_removes_degenerate(ref A, ref B, ov.a, ov.b) || (MinTriangleQuality > 0 && flip_improves_poor(ref A, ref B, ov.a, ov.b));
            }
            edge_lengths(e, ref A, ref B, l2, k, out double lo, out double hi);
            return sweepOperations == Operations.Collapse ? k.CanCollapse && l2 < lo * lo : k.CanSplit && l2 > hi * hi;
        }
        bool process_edges_ahead(int cur)
        {
            long t = Stopwatch.GetTimestamp(); int n = mesh.MaxEdgeID; var act = new bool[n]; bool done = false;
            System.Threading.Tasks.Parallel.For(0, 64, q => { for (int e = (int)((long)n * q / 64), z = (int)((long)n * (q + 1) / 64); e < z; ++e) if (mesh.IsEdge(e)) act[e] = may_change(e); });
            AheadTestS += sec(ref t);
            void mark(int v) { if (v < 0 || !mesh.IsVertex(v)) return; foreach (int x in mesh.VtxEdgesFast(v)) if (x < n) act[x] = true; foreach (int x in mesh.VtxTrianglesFast(v)) { Index3i te = mesh.GetTriEdges(x); for (int j = 0; j < 3; ++j) if (te[j] < n) act[te[j]] = true; } }
            do {
                AheadTotal++;
                if (act[cur] && mesh.IsEdge(cur)) {
                    AheadVisited++;
                    Index2i ev = mesh.GetEdgeV(cur), ov = mesh.GetEdgeOpposingV(cur);
                    ProcessResult r = ProcessEdge(cur);
                    if (r == ProcessResult.Ok_Collapsed || r == ProcessResult.Ok_Flipped || r == ProcessResult.Ok_Split) { ModifiedEdgesLastPass++; mark(ev.a); mark(ev.b); mark(ov.a); mark(ov.b); if (mesh.IsEdge(cur)) { Index2i e2 = mesh.GetEdgeV(cur); mark(e2.a); mark(e2.b); } }
                }
                cur = next_edge(cur, out done);
            } while (!done);
            AheadLoopS += sec(ref t);
            return true;
        }

        internal static double VisitAgainFrom = 2;
        bool still_far_too_long(int eid) { Index2i ev = mesh.GetEdgeV(eid); double limit = VisitAgainFrom * MaxEdgeLength; return mesh.GetVertex(ev.a).DistanceSquared(mesh.GetVertex(ev.b)) > limit * limit; }

        // ProcessEdge for every edge of the mesh; false: cancelled
        bool process_edges()
        {
            StageProgressReporter rep = activeProgress;
            int cur_eid = start_edges();
            if (rep == null && TestAhead && sweepOperations != Operations.All) return process_edges_ahead(cur_eid);
            if (rep == null) {
                bool done = false;
                do {
                    if (mesh.IsEdge(cur_eid)) {
                        ProcessResult result = ProcessEdge(cur_eid);
                        if (result == ProcessResult.Ok_Collapsed || result == ProcessResult.Ok_Flipped || result == ProcessResult.Ok_Split)
                            ModifiedEdgesLastPass++;
                    }
                    if (Cancelled())        // expensive to check every iter?
                        return false;
                    cur_eid = next_edge(cur_eid, out done);
                } while (done == false);
                if (visitNewEdges && sweepOperations == Operations.Split)
                    for (int eid = nMaxEdgeID, last = mesh.MaxEdgeID; eid < last; ++eid)
                        if (mesh.IsEdge(eid) && still_far_too_long(eid) && ProcessEdge(eid) == ProcessResult.Ok_Split)
                            ModifiedEdgesLastPass++;
                return true;
            }

            string stage = current_edges_stage();
            int total = progress_edge_count();
            rep.BeginStage(stage, total);
            if (Cancelled())
                return false;

            int visited = 0;
            bool doneRep = false;
            do {
                if (mesh.IsEdge(cur_eid)) {
                    ProcessResult result = ProcessEdge(cur_eid);
                    if (result == ProcessResult.Ok_Collapsed || result == ProcessResult.Ok_Flipped || result == ProcessResult.Ok_Split)
                        ModifiedEdgesLastPass++;
                }
                visited++;
                rep.ReportUnits(stage, visited, total);
                if (Cancelled())        // expensive to check every iter?
                    return false;
                cur_eid = next_edge(cur_eid, out doneRep);
            } while (doneRep == false);

            rep.CompleteStage(stage, total);
            return true;
        }
    }
}
