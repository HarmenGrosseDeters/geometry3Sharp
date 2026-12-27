using System;
using System.Collections.Generic;
using System.Collections;
using System.Diagnostics;

namespace g3 {
	public partial class Remesher
    {
        /// <summary>
        /// True if moving vertex vID to newPos flips one of its (not flat) triangles, or leaves one below
        /// MinTriangleQuality and below the worst quality around vID before the move.
        /// </summary>
        protected bool move_degrades(int vID, Vector3d newPos, bool flipsOnly = false, double floor = -1)
        {
            double qOld = double.MaxValue, qNew = double.MaxValue;
            Vector3d ring = Vector3d.Zero;      // the summed normals of the triangles that are not flat
            bool anyFlat = false, crossed = false;
            foreach (int tid in mesh.VtxTrianglesFast(vID)) {
                Index3i t = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);
                Vector3d n0 = (b - a).Cross(c - a);
                double q0 = TriangleQuality(ref a, ref b, ref c);
                qOld = Math.Min(qOld, q0);
                if (t.a == vID) a = newPos; else if (t.b == vID) b = newPos; else c = newPos;
                Vector3d n1 = (b - a).Cross(c - a);
                if (q0 >= DegenerateFlipQuality) {
                    if (!(n0.Dot(n1) > 0))
                        return true;
                    ring += n0;
                } else
                    anyFlat = true;
                double q1 = TriangleQuality(ref a, ref b, ref c);
                qNew = Math.Min(qNew, q1);
                if (floor >= 0 && q0 >= floor && q1 < floor)
                    crossed = true;     // (floor given: a projection move; see guarded_projection)
            }
            // a flat triangle has no orientation to keep (the move may be the one that repairs it), but if it does not
            // stay flat it must face the way its neighbours around vID did, not fold over
            if (anyFlat && folds_flat_triangle(vID, newPos, ref ring))
                return true;
            if (flipsOnly)
                return false;
            if (floor >= 0)
                return crossed;     // a projection move: no triangle may go from the floor or above to below it (a sliver that is one already is not held back)
            return qNew < MinTriangleQuality && qNew < qOld;
        }

        // moving vID to newPos turns one of its flat triangles into one facing against ring. With SeparateSweeps also if it stays flat but faced the way of
        // ring before (#3395: beside a long fixed edge such triangles turned over and overlapped the next ones)
        bool folds_flat_triangle(int vID, Vector3d newPos, ref Vector3d ring)
        {
            foreach (int tid in mesh.VtxTrianglesFast(vID)) {
                Index3i t = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);
                if (TriangleQuality(ref a, ref b, ref c) >= DegenerateFlipQuality)
                    continue;
                bool faced = SeparateSweeps && (b - a).Cross(c - a).Dot(ring) > 0;
                if (t.a == vID) a = newPos; else if (t.b == vID) b = newPos; else c = newPos;
                if (!faced && TriangleQuality(ref a, ref b, ref c) < DegenerateFlipQuality)
                    continue;       // still flat: not worse
                if (!((b - a).Cross(c - a).Dot(ring) > 0))
                    return true;
            }
            return false;
        }

        /// <summary> the default of ProjectionQualityFloor </summary>
        public const double DefaultProjectionQualityFloor = 1e-9;

        /// <summary>
        /// With MinTriangleQuality: a projection move is refused, or taken as a smaller step, when it takes a triangle from this quality or above
        /// to below it (TriangleQuality: 1 equilateral, about 1.7 x width / length for a needle). Default 1e-9 (DefaultProjectionQualityFloor): a
        /// floor for near-degenerate moves only (one move took a triangle from 0.9 to 1e-14). On the 20 Thingi10K meshes of the
        /// Remesh2Reference benchmark (safe preset, 1 x and 2 x) the lowest quality an ordinary projection move reaches is 3.3e-7, and only one
        /// move, from 6e-4 to 7e-16, is refused; a floor of 1e-3 changed 10 of the 40 results. A triangle that is below the floor already is not
        /// held back. The effective floor is the smaller of this and MinTriangleQuality; 0 (or a negative or NaN value) switches the check off, so
        /// a projection move is checked for flips only, as before the issue. Without MinTriangleQuality it has no effect
        /// </summary>
        public double ProjectionQualityFloor = DefaultProjectionQualityFloor;

        // the floor in force: the smaller of ProjectionQualityFloor and MinTriangleQuality; 0 (no quality check) if either is not positive (or NaN)
        double effective_projection_floor()
        {
            return (MinTriangleQuality > 0 && ProjectionQualityFloor > 0) ? Math.Min(MinTriangleQuality, ProjectionQualityFloor) : 0;
        }

        /// <summary>
        /// PreventNormalFlips / MinTriangleQuality: the projection of vertex vID from cur towards projected, or the largest of the
        /// half, quarter and eighth of that step that flips none of its triangles and, with MinTriangleQuality, leaves none below
        /// ProjectionQualityFloor (or MinTriangleQuality if that is smaller) that was at or above it before the move
        /// (a single projection move took a triangle of quality 0.93 to 1e-14, the flip test alone accepted it;
        /// the floor is a sliver floor, not MinTriangleQuality itself: a projection has to follow the surface, and the floor of
        /// 0.2 left twin boxes with a worse remesh); cur if none does (then OnVertexMoveRejected). The next pass gets closer.
        /// </summary>
        protected Vector3d guarded_projection(int vID, Vector3d cur, Vector3d projected)
        {
            double t = 1;
            for (int k = 0; k < 4; ++k, t *= 0.5) {
                Vector3d p = (k == 0) ? projected : Vector3d.Lerp(cur, projected, t);
                if (move_degrades(vID, p, flipsOnly: !(MinTriangleQuality > 0), floor: effective_projection_floor()) == false)
                    return p;
            }
            OnVertexMoveRejected(vID);
            return cur;
        }

        /// <summary> called (possibly in parallel) when MinTriangleQuality rejects a smoothing or projection move of vID </summary>
        protected virtual void OnVertexMoveRejected(int vID)
        {
        }

        // used by collapse-edge to get projected position for new vertex
        protected virtual Vector3d get_projected_collapse_position(int vid, Vector3d vNewPos)
        {
            if (constraints != null) {
                VertexConstraint vc = constraints.GetVertexConstraint(vid);
                if (vc.Target != null) 
                    return vc.Target.Project(vNewPos, vid);
                if (vc.Fixed)
                    return vNewPos;
            }
            // no constraint applied, so if we have a target surface, project to that
            if ( EnableInlineProjection && target != null ) {
                if (VertexControlF == null || (VertexControlF(vid) & VertexControl.NoProject) == 0)
                    return target.Project(vNewPos, vid);
            }
            return vNewPos;
        }







        internal int progress_vertex_count(IEnumerable<int> verts)
        {
            if (verts is ICollection<int> col)
                return col.Count;
            return mesh.VertexCount;
        }

		protected virtual void FullSmoothPass_InPlace(bool bParallel) {
            Func<DMesh3, int, double, Vector3d> smoothFunc = smoothing_function();

            Action<int> smooth = (vID) => {
                bool bModified = false;
                Vector3d vSmoothed = ComputeSmoothedVertexPos(vID, smoothFunc, out bModified);
                if ( bModified )
                    mesh.SetVertex(vID, vSmoothed);
            };

            StageProgressReporter rep = activeProgress;
            if (rep == null) {
                if (bParallel) {
                    gParallel.ForEachSmall<int>(smooth_vertices(), smooth);
                } else {
                    foreach ( int vID in smooth_vertices() )
                        smooth(vID);
                }
                return;
            }

            IEnumerable<int> verts = smooth_vertices();
            int total = progress_vertex_count(verts);
            rep.BeginStage("smooth", total);
            if (Cancelled())
                return;

            int done = 0;
            if (bParallel) {
                gParallel.ForEachSmall<int>(verts, (vID) => {
                    if (Cancelled())
                        return;
                    smooth(vID);
                    rep.ReportParallelStep("smooth", ref done, total);
                });
            } else {
                foreach (int vID in verts) {
                    if (Cancelled())
                        return;
                    smooth(vID);
                    rep.ReportUnits("smooth", ++done, total);
                }
            }
            if (!Cancelled())
                rep.CompleteStage("smooth", total);
		}




        protected virtual void FullSmoothPass_Buffer(bool bParallel)
        {
            InitializeVertexBufferForPass();

            Func<DMesh3, int, double, Vector3d> smoothFunc = smoothing_function();

            Action<int> smooth = (vID) => {
                bool bModified = false;
                Vector3d vSmoothed = ComputeSmoothedVertexPos(vID, smoothFunc, out bModified);
                if (bModified) {
                    vModifiedV[vID] = true;
                    vBufferV[vID] = vSmoothed;
                }
            };

            StageProgressReporter rep = activeProgress;
            if (rep == null) {
                if (bParallel) {
                    gParallel.ForEachSmall<int>(smooth_vertices(), smooth);
                } else {
                    foreach (int vID in smooth_vertices())
                        smooth(vID);
                }

                remember_before_smoothing();
                ApplyVertexBuffer(bParallel);
                return;
            }

            IEnumerable<int> verts = smooth_vertices();
            int total = progress_vertex_count(verts);
            rep.BeginStage("smooth", total);
            if (Cancelled())
                return;

            int done = 0;
            if (bParallel) {
                gParallel.ForEachSmall<int>(verts, (vID) => {
                    if (Cancelled())
                        return;
                    smooth(vID);
                    rep.ReportParallelStep("smooth", ref done, total);
                });
            } else {
                foreach (int vID in verts) {
                    if (Cancelled())
                        return;
                    smooth(vID);
                    rep.ReportUnits("smooth", ++done, total);
                }
            }

            if (Cancelled())
                return;

            remember_before_smoothing();
            ApplyVertexBuffer(bParallel);
            rep.CompleteStage("smooth", total);
        }



        protected DVector<Vector3d> vBufferV = new DVector<Vector3d>();
        // bool[], not BitArray: the parallel passes set flags of different vertices concurrently, and a
        // BitArray packs 32 flags into one int, so those writes race (read-modify-write) and lose flags
        protected bool[] vModifiedV = new bool[4096];

        // MinTriangleQuality: each buffered move was checked against the old positions of its neighbours, but neighbours
        // move together: revert the moves of every (not flat) triangle that the buffered positions flip, until none
        // does. In triangle id order, so the result does not depend on the thread timing.
        internal void revert_flipping_moves()
        {
            bool changed = true;
            while (changed) {
                changed = false;
                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i t = mesh.GetTriangle(tid);
                    if (!(vModifiedV[t.a] || vModifiedV[t.b] || vModifiedV[t.c]))
                        continue;
                    Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);
                    Vector3d na = vModifiedV[t.a] ? vBufferV[t.a] : a, nb = vModifiedV[t.b] ? vBufferV[t.b] : b, nc = vModifiedV[t.c] ? vBufferV[t.c] : c;
                    Vector3d n0 = (b - a).Cross(c - a);
                    if (TriangleQuality(ref a, ref b, ref c) < DegenerateFlipQuality) {
                        // flat before: if it does not stay flat, it must face the way its (not flat) neighbours did; with SeparateSweeps also if it
                        // stays flat, but faced that way before (see folds_flat_triangle)
                        bool staysFlat = TriangleQuality(ref na, ref nb, ref nc) < DegenerateFlipQuality;
                        if (staysFlat && !SeparateSweeps)
                            continue;
                        Vector3d own = n0;
                        n0 = Vector3d.Zero;
                        Index3i nbrs = mesh.GetTriNeighbourTris(tid);
                        for (int k = 0; k < 3; ++k) {
                            if (nbrs[k] == DMesh3.InvalidID) continue;
                            Vector3d p = Vector3d.Zero, q = Vector3d.Zero, r = Vector3d.Zero;
                            mesh.GetTriVertices(nbrs[k], ref p, ref q, ref r);
                            if (TriangleQuality(ref p, ref q, ref r) >= DegenerateFlipQuality)
                                n0 += (q - p).Cross(r - p);
                        }
                        if (staysFlat && !(own.Dot(n0) > 0))
                            continue;
                    }
                    // (only a flip is reverted here: a sliver that the moves together leave, each passed alone, is a known gap of issue #2303,
                    // rare: 7.4e-5 of the moves of a procedural case, 0 of 3000 random trials; reverting it as well made 1043471 worse, see the issue)
                    if ((nb - na).Cross(nc - na).Dot(n0) > 0)
                        continue;
                    foreach (int v in new[] { t.a, t.b, t.c })
                        if (vModifiedV[v]) {
                            vModifiedV[v] = false;
                            OnVertexMoveRejected(v);
                        }
                    changed = true;
                }
            }
        }

        // PreventSelfIntersections: smoothing and projection are two checked passes. A smoothing step inwards was accepted and the
        // projection back was refused next to another sheet, pass after pass, so thin double sheets shrank (issue #3329). A vertex
        // whose projection is refused goes back to its position before the smoothing (that move is checked as any other).
        // Null outside the span from a smoothing pass to the projection pass of the same iteration
        private protected Dictionary<int, Vector3d> beforeSmoothing;

        // called with the smoothing moves in the buffer, before they are applied
        private protected void remember_before_smoothing()
        {
            if (!PreventSelfIntersections || target == null || ProjectionMode != TargetProjectionMode.AfterRefinement)
                return;
            beforeSmoothing = new Dictionary<int, Vector3d>();
            foreach (int vid in mesh.VertexIndices())
                if (vModifiedV[vid])
                    beforeSmoothing[vid] = mesh.GetVertex(vid);
        }

        // ApplyVertexBuffer for the projection moves in the buffer, then the way back for the refused ones
        private protected void apply_projection_buffer(bool bParallel)
        {
            if (beforeSmoothing == null) {
                ApplyVertexBuffer(bParallel);
                return;
            }
            // (only projections that are not rounding noise next to the smoothing step: a tangential step on a flat face
            // projects back to itself up to the last bits, which depend on the frame)
            var tried = new List<int>();
            foreach (int vid in mesh.VertexIndices())
                if (vModifiedV[vid] && beforeSmoothing.TryGetValue(vid, out Vector3d was)
                        && (vBufferV[vid] - mesh.GetVertex(vid)).LengthSquared > 1e-12 * (mesh.GetVertex(vid) - was).LengthSquared)
                    tried.Add(vid);
            ApplyVertexBuffer(bParallel);
            tried.RemoveAll(vid => vModifiedV[vid]);        // (the ones ApplyVertexBuffer reverted stay)
            if (tried.Count > 0) {
                InitializeVertexBufferForPass();
                foreach (int vid in tried) {
                    vModifiedV[vid] = true;
                    vBufferV[vid] = beforeSmoothing[vid];
                }
                ApplyVertexBuffer(bParallel);
            }
            beforeSmoothing = null;
        }

        protected virtual void InitializeVertexBufferForPass()
        {
            if (vBufferV.size < mesh.MaxVertexID)
                vBufferV.resize(mesh.MaxVertexID + mesh.MaxVertexID / 5);
            if (vModifiedV.Length < mesh.MaxVertexID) {
                vModifiedV = new bool[2 * mesh.MaxVertexID];
            } else {
                Array.Clear(vModifiedV, 0, vModifiedV.Length);
            }
        }

        protected virtual void ApplyVertexBuffer(bool bParallel)
        {
            if (MaxDeviation > 0)
                ensure_deviation_reference();
            if (PreventNormalFlips || MinTriangleQuality > 0)
                revert_flipping_moves();
            if (MaxDeviation > 0) {
                // (reverts only: the two checks alternate until neither reverts, each on the mix the other left)
                while (revert_band_leaving_moves(bParallel) > 0 && (PreventNormalFlips || MinTriangleQuality > 0)) {
                    int before = count_moved();
                    revert_flipping_moves();
                    if (count_moved() == before) break;
                }
            }
            if (PreventSelfIntersections) {
                apply_moves_without_intersections(bParallel);
                return;
            }
            // [TODO] can probably use block-parallel here...
            if (bParallel) {
                gParallel.BlockStartEndSmall(0, mesh.MaxVertexID-1, (a,b) => {
                    for (int vid = a; vid <= b; vid++) {
                        if (vModifiedV[vid])
                            Mesh.SetVertex(vid, vBufferV[vid]);
                    }
                });
            } else {
                foreach (int vid in mesh.VertexIndices()) {
                    if (vModifiedV[vid])
                        Mesh.SetVertex(vid, vBufferV[vid]);
                }
            }
        }




        // farther from its curve than rounding (the threshold is relative to the edge length)
        bool off_its_curve(int vID, IProjectionTarget curve)
        {
            Vector3d p = Mesh.GetVertex(vID);
            return (curve.Project(p, vID) - p).LengthSquared > 1e-6 * MaxEdgeLength * MaxEdgeLength;
        }

        /// <summary>
        /// This computes smoothed positions w/ proper constraints/etc.
        /// Does not modify mesh.
        /// </summary>
        protected virtual Vector3d ComputeSmoothedVertexPos(int vID, Func<DMesh3, int, double, Vector3d> smoothFunc, out bool bModified)
        {
            bModified = false;
            VertexConstraint vConstraint = VertexConstraint.Unconstrained;
            get_vertex_constraint(vID, ref vConstraint);
            if (vConstraint.Fixed)
                return Mesh.GetVertex(vID);
            VertexControl vControl = (VertexControlF == null) ? VertexControl.AllowAll : VertexControlF(vID);
            if ( (vControl & VertexControl.NoSmooth) != 0 )
                return Mesh.GetVertex(vID);

            Vector3d vSmoothed;
            int nCurve = 0;
            Vector3d curveSum = Vector3d.Zero;
            if (MinTriangleQuality > 0 && vConstraint.Target != null && constraints != null) {
                // along the curve: towards the neighbours across the edges constrained to the same target
                foreach (int eid in mesh.VtxEdgesFast(vID)) {
                    if (constraints.GetEdgeConstraint(eid).Target != vConstraint.Target)
                        continue;
                    Index2i ev = mesh.GetEdgeV(eid);
                    curveSum += mesh.GetVertex(ev.a == vID ? ev.b : ev.a);
                    nCurve++;
                }
            }
            if (nCurve == 2)
                vSmoothed = Vector3d.Lerp(Mesh.GetVertex(vID), 0.5 * curveSum, SmoothSpeedT);
            else if (nCurve > 2 || (nCurve == 1 && MinTriangleQuality > 0))
                return Mesh.GetVertex(vID);         // a junction or the end of a curve
            else
                vSmoothed = smoothFunc(mesh, vID, SmoothSpeedT);
            Debug.Assert(vSmoothed.IsFinite);     // this will really catch a lot of bugs...

            // project onto either vtx constraint target, or surface target
            if (vConstraint.Target != null) {
                vSmoothed = vConstraint.Target.Project(vSmoothed, vID);
            } else if (EnableInlineProjection && target != null) {
                if ( (vControl & VertexControl.NoProject) == 0)
                    vSmoothed = target.Project(vSmoothed, vID);
            }

            // (MinTriangleQuality: flips and quality; PreventNormalFlips alone: flips only)
            if ((MinTriangleQuality > 0 || PreventNormalFlips) && move_degrades(vID, vSmoothed, flipsOnly: !(MinTriangleQuality > 0))) {
                // PreventSelfIntersections: a vertex that a split left off its constraint curve (the guard refused its projection) only
                // gets back by this move. A part of the step, as a projection takes it (issue #3329)
                if (PreventSelfIntersections && vConstraint.Target != null && off_its_curve(vID, vConstraint.Target)) {
                    Vector3d cur = Mesh.GetVertex(vID);
                    for (double step = 0.5; step >= 0.125; step *= 0.5) {
                        Vector3d part = Vector3d.Lerp(cur, vSmoothed, step);
                        if (!move_degrades(vID, part, flipsOnly: !(MinTriangleQuality > 0))) {
                            bModified = true;
                            return part;
                        }
                    }
                }
                OnVertexMoveRejected(vID);
                return Mesh.GetVertex(vID);
            }
            bModified = true;
            return vSmoothed;
        }





        // Project vertices onto projection target. 
        // We can do projection in parallel if we have .net 
        protected virtual void FullProjectionPass()
        {
            StageProgressReporter rep = activeProgress;
            if (PreventNormalFlips || MinTriangleQuality > 0 || PreventSelfIntersections || MaxDeviation > 0) {
                // each move is checked against the positions before the pass: buffered, so the result does not
                // depend on the order (or thread timing) in which the vertices are projected
                InitializeVertexBufferForPass();
                Action<int> projectBuffered = (vID) => {
                    if (vertex_is_constrained(vID))
                        return;
                    if (VertexControlF != null && (VertexControlF(vID) & VertexControl.NoProject) != 0)
                        return;
                    Vector3d cur = mesh.GetVertex(vID);
                    Vector3d projected = target.Project(cur, vID);
                    if (PreventNormalFlips || MinTriangleQuality > 0)
                        projected = guarded_projection(vID, cur, projected);
                    if (projected == cur)
                        return;
                    vModifiedV[vID] = true;
                    vBufferV[vID] = projected;
                };
                if (rep == null) {
                    if (EnableParallelProjection)
                        gParallel.ForEachSmall<int>(project_vertices(), projectBuffered);
                    else
                        foreach (int vid in project_vertices())
                            projectBuffered(vid);
                    apply_projection_buffer(EnableParallelProjection);
                    return;
                }
                IEnumerable<int> verts = project_vertices();
                int total = progress_vertex_count(verts);
                rep.BeginStage("project", total);
                if (Cancelled())
                    return;
                int done = 0;
                if (EnableParallelProjection) {
                    gParallel.ForEachSmall<int>(verts, (vID) => {
                        if (Cancelled())
                            return;
                        projectBuffered(vID);
                        rep.ReportParallelStep("project", ref done, total);
                    });
                } else {
                    foreach (int vid in verts) {
                        if (Cancelled())
                            return;
                        projectBuffered(vid);
                        rep.ReportUnits("project", ++done, total);
                    }
                }
                if (Cancelled())
                    return;
                apply_projection_buffer(EnableParallelProjection);
                rep.CompleteStage("project", total);
                return;
            }
            Action<int> project = (vID) => {
                if (vertex_is_constrained(vID))
                    return;
                if (VertexControlF != null && (VertexControlF(vID) & VertexControl.NoProject) != 0)
                    return;
                Vector3d curpos = mesh.GetVertex(vID);
                Vector3d projected = target.Project(curpos, vID);
                mesh.SetVertex(vID, projected);
            };

            if (rep == null) {
                if (EnableParallelProjection) {
                    gParallel.ForEachSmall<int>(project_vertices(), project);
                } else {
                    foreach (int vid in project_vertices())
                        project(vid);
                }
                return;
            }

            IEnumerable<int> projVerts = project_vertices();
            int projTotal = progress_vertex_count(projVerts);
            rep.BeginStage("project", projTotal);
            if (Cancelled())
                return;
            int projDone = 0;
            if (EnableParallelProjection) {
                gParallel.ForEachSmall<int>(projVerts, (vID) => {
                    if (Cancelled())
                        return;
                    project(vID);
                    rep.ReportParallelStep("project", ref projDone, projTotal);
                });
            } else {
                foreach (int vid in projVerts) {
                    if (Cancelled())
                        return;
                    project(vid);
                    rep.ReportUnits("project", ++projDone, projTotal);
                }
            }
            if (!Cancelled())
                rep.CompleteStage("project", projTotal);
        }
    }
}
