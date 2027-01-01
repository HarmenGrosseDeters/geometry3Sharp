using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace g3
{
	public partial class Reducer
	{
        protected bool HaveBoundary;
        protected bool[] IsBoundaryVtxCache;
        protected virtual void Precompute(bool bMeshIsClosed = false)
        {
            HaveBoundary = false;
            IsBoundaryVtxCache = new bool[mesh.MaxVertexID];
            if (bMeshIsClosed == false) {
                int maxE = mesh.MaxEdgeID;
                for (int eid = 0; eid < maxE; ++eid) {
                    if (mesh.IsEdge(eid) && mesh.IsBoundaryEdge(eid)) {
                        Index2i ev = mesh.GetEdgeV(eid);
                        IsBoundaryVtxCache[ev.a] = true;
                        IsBoundaryVtxCache[ev.b] = true;
                        HaveBoundary = true;
                    }
                }
            }
        }
        protected bool IsBoundaryV(int vid)
        {
            return IsBoundaryVtxCache[vid];
        }





        // subclasses can override these to implement custom behavior...

        protected virtual void OnEdgeCollapse(int edgeID, int va, int vb, DMesh3.EdgeCollapseInfo collapseInfo)
        {
            // this is for subclasses...
        }




        // start_edges() and next_edge() control the iteration over edges that will be refined.
        // Default here is to iterate over entire mesh.
        // Subclasses can override these two functions to restrict the affected edges (eg EdgeLoopRemesher)


        // We are using a modulo-index loop to break symmetry/pathological conditions. 
        int nPrime = 31337;     // any prime coprime to MaxEdgeID will do...
        int nMaxEdgeID;
        protected virtual int start_edges() {
            nMaxEdgeID = mesh.MaxEdgeID;
            nPrime = MathUtil.ModuloIterationStep(nMaxEdgeID);
            return 0;
        }

        protected virtual int next_edge(int cur_eid, out bool bDone) {
            int new_eid = (cur_eid + nPrime) % nMaxEdgeID;
            bDone = (new_eid == 0);
            return new_eid;
        }



        protected virtual IEnumerable<int> project_vertices()
        {
            return mesh.VertexIndices();
        }




        // during a reduction: per vertex, whether it is a bowtie vertex (0 not known yet, 1 no, 2 yes). That depends
        // only on the triangles at the vertex, and a collapse changes only those at the kept vertex and its
        // neighbours (the triangles that had a or b, whose other corners are now all neighbours of the kept
        // vertex), so forget_bowtie_states resets exactly those; the answers are those of IsBowtieVertex. (In
        // practice DMesh3.CollapseEdge's neighbourhood test refuses the collapses that would change a state; the
        // resets do not rely on it.) null outside DoReduce and FastCollapsePass: the mesh can change in between.
        // bowtieStamp is the mesh's ShapeTimestamp after the last reset: any other edit while the states are live (eg a
        // subclass that changes the mesh in OnEdgeCollapse) differs from it, and then all states are forgotten
        sbyte[] bowtieState;
        int bowtieStamp;

        bool is_bowtie(int vid)
        {
            if (bowtieState == null || CacheBowtieStates == false || vid < 0 || vid >= bowtieState.Length)
                return mesh.IsBowtieVertex(vid);
            // (CollapseEdge asks this before every collapse, with no edit in between, so an edit by someone else is seen
            // before forget_bowtie_states records the stamp after the collapse)
            if (mesh.ShapeTimestamp != bowtieStamp) {
                Array.Clear(bowtieState, 0, bowtieState.Length);
                bowtieStamp = mesh.ShapeTimestamp;
            }
            sbyte state = bowtieState[vid];
            if (state == 0) {
                state = mesh.IsBowtieVertex(vid) ? (sbyte)2 : (sbyte)1;
                bowtieState[vid] = state;
            }
            return state == 2;
        }

        void forget_bowtie_states(int vKeep, int vRemoved)
        {
            if (bowtieState == null)
                return;
            forget_bowtie_state(vKeep);
            forget_bowtie_state(vRemoved);
            foreach (int v in mesh.VtxVerticesFast(vKeep))
                forget_bowtie_state(v);
            bowtieStamp = mesh.ShapeTimestamp;
        }

        // the collapse of edge eid (just refused at its midpoint) onto one of its ends: the end of the larger angle defect first (ties: the
        // first), then, with FastCollapseFallbackBothEnds, the other. CollapseEdge repeats every check for the end position
        ProcessResult collapse_onto_end(int eid, Vector3d midpoint, out int vKept)
        {
            Index2i ev = mesh.GetEdgeV(eid);
            // (a difference below the rounding noise of a flat vertex is a tie: the first end)
            bool aFirst = angle_defect(ev.a) >= angle_defect(ev.b) - 1e-9;
            int first = aFirst ? ev.a : ev.b, second = aFirst ? ev.b : ev.a;
            ProcessResult result;
            try {
                forceKeep = first;
                result = CollapseEdge(eid, midpoint, out vKept);
                if (result != ProcessResult.Ok_Collapsed && result != ProcessResult.Failed_NotAnEdge && FastCollapseFallbackBothEnds) {
                    forceKeep = second;
                    result = CollapseEdge(eid, midpoint, out vKept);
                }
            } finally {
                forceKeep = -1;
            }
            return result;
        }

        // |2 pi - sum of the corner angles at v|: large at a spike tip or a sharp ridge, 0 on a flat interior vertex. Scale invariant
        static double angle_defect_of(DMesh3 mesh, int v)
        {
            double sum = 0;
            foreach (int t in mesh.VtxTrianglesFast(v)) {
                Index3i tv = mesh.GetTriangle(t);
                int k = tv.a == v ? 0 : (tv.b == v ? 1 : 2);
                Vector3d p = mesh.GetVertex(tv[k]), q = mesh.GetVertex(tv[(k + 1) % 3]), r = mesh.GetVertex(tv[(k + 2) % 3]);
                Vector3d e1 = q - p, e2 = r - p;
                // (the edges are not unit vectors, so not AngleR; divided by their largest component, which keeps cross and dot in range
                // at any scale, and gives the same bits at every power of two scale)
                double big = Math.Max(Math.Max(Math.Max(Math.Abs(e1.x), Math.Abs(e1.y)), Math.Max(Math.Abs(e1.z), Math.Abs(e2.x))), Math.Max(Math.Abs(e2.y), Math.Abs(e2.z)));
                if (!(big > 0) || double.IsInfinity(big))
                    continue;
                e1 /= big; e2 /= big;
                sum += Math.Atan2(e1.Cross(e2).Length, e1.Dot(e2));
            }
            return Math.Abs(2 * Math.PI - sum);
        }
        internal static double AngleDefect(DMesh3 mesh, int v) { return angle_defect_of(mesh, v); }
        double angle_defect(int v) { return angle_defect_of(mesh, v); }

        // the end vertex CollapseEdge must keep (collapse onto it); -1: free (FastCollapseEndpointFallback)
        int forceKeep = -1;

        void forget_bowtie_state(int vid)
        {
            if (vid >= 0 && vid < bowtieState.Length)
                bowtieState[vid] = 0;
        }

		protected enum ProcessResult {
			Ok_Collapsed = 0,
			Ignored_CannotCollapse = 1,
            Ignored_EdgeIsFullyConstrained = 2,
			Ignored_EdgeTooLong = 3,
			Ignored_Constrained = 4,
			Ignored_CreatesFlip = 5,
			Failed_OpNotSuccessful = 6,
			Failed_NotAnEdge = 7,
			Ignored_ExceedsDeviation = 8,
			Ignored_CreatesIntersection = 9,
            Ignored_ExceedsQuadricError = 10,
            Ignored_TooFarOutside = 11
		};

		protected virtual ProcessResult CollapseEdge(int edgeID, Vector3d vNewPos, out int collapseToV) 
		{
			collapseToV = DMesh3.InvalidID;
            pairKept2 = -1;
            // (fail closed: a pass of a subclass that skipped ensure_deviation_reference would collapse without the check)
            if (two_sided_asked == true && two_sided_active && reverseCoverage == null)
                throw new InvalidOperationException("Reducer.MaxDeviationTwoSided: a collapse without the reverse coverage (a pass that skipped ensure_deviation_reference)");
            RuntimeDebugCheck(edgeID);

            EdgeConstraint constraint =
                (constraints == null) ? EdgeConstraint.Unconstrained : constraints.GetEdgeConstraint(edgeID);
            if (constraint.NoModifications)
                return ProcessResult.Ignored_EdgeIsFullyConstrained;
			if (constraint.CanCollapse == false)
				return ProcessResult.Ignored_EdgeIsFullyConstrained;
			

			// look up verts and tris for this edge
			int a = 0, b = 0, t0 = 0, t1 = 0;
			if ( mesh.GetEdge(edgeID, ref a, ref b, ref t0, ref t1) == false )
				return ProcessResult.Failed_NotAnEdge;
			bool bIsBoundaryEdge = (t1 == DMesh3.InvalidID);
            if (is_flat_triangle(t0) || is_flat_triangle(t1))
                return ProcessResult.Ignored_Constrained;
            if (seamVertices > 0 && collapse_touches_seam(a, b))
                return ProcessResult.Ignored_Constrained;

			// look up 'other' verts c (from t0) and d (from t1, if it exists)
			Index3i T0tv = mesh.GetTriangle(t0);
			int c = IndexUtil.find_tri_other_vtx(a, b, T0tv);
			Index3i T1tv = (bIsBoundaryEdge) ? DMesh3.InvalidTriangle : mesh.GetTriangle(t1);
			int d = (bIsBoundaryEdge) ? DMesh3.InvalidID : IndexUtil.find_tri_other_vtx( a, b, T1tv );
            if (seamVertices > 0 && collapse_fails_in_whole_mesh(a, b, c, d))
                return ProcessResult.Ignored_Constrained;

			Vector3d vA = mesh.GetVertex(a);
			Vector3d vB = mesh.GetVertex(b);
			double edge_len_sqr = (vA-vB).LengthSquared;
			// (a NaN limit compares false with everything: without the test it would accept every collapse)
			if (edge_len_sqr > MinEdgeLength * MinEdgeLength || double.IsNaN(MinEdgeLength))
				return ProcessResult.Ignored_EdgeTooLong;

            Vector3d vWanted = vNewPos;
            begin_collapse();

            // check if we should collapse, and also find which vertex we should collapse to,
            // in cases where we have constraints/etc
            int collapse_to = -1;
            bool bCanCollapse = can_collapse_constraints(edgeID, a, b, c, d, t0, t1, out collapse_to);
			if (bCanCollapse == false)
				return ProcessResult.Ignored_Constrained;
            int checkedGone = collapse_to == a ? b : a;

            // if we have a boundary, we want to collapse to boundary
            if (PreserveBoundaryShape && HaveBoundary) {
                if (collapse_to != -1) {
                    if (( IsBoundaryV(b) && collapse_to != b) ||
                         ( IsBoundaryV(a) && collapse_to != a))
                        return ProcessResult.Ignored_Constrained;
                }
                bool ba = IsBoundaryV(a), bb = IsBoundaryV(b);
                if (ba && bb && (a < seamVertices || b < seamVertices))
                    collapse_to = a < seamVertices ? a : b;     // (a patch: its border stays)
                else if (ba && bb)
                    collapse_to = (vNewPos.DistanceSquared(vA) < vNewPos.DistanceSquared(vB)) ? a : b;  // as chosen in OptimalPoint()
                else if (bb)
                    collapse_to = b;
                else if (ba)
                    collapse_to = a;
            }

            // a bowtie vertex (fans of triangles that meet only there) is kept in place and never removed: moving it
            // drags the other fans along, and removing it attaches them to a vertex of this fan (the fans merge).
            // The queue priority of such an edge is still that of the free optimum: the forced
            // position is only checked here (flip test), not costed
            bool bowA = is_bowtie(a), bowB = is_bowtie(b);
            if (bowA || bowB) {
                if (bowA && bowB)
                    return ProcessResult.Ignored_Constrained;
                int bowtie = bowA ? a : b;
                if (collapse_to != -1 && collapse_to != bowtie)
                    return ProcessResult.Ignored_Constrained;
                collapse_to = bowtie;
            }

            // optimization: if edge cd exists, we cannot collapse or flip. look that up here?
            //  funcs will do it internally...
            //  (or maybe we can collapse if cd exists? edge-collapse doesn't check for it explicitly...)
            ProcessResult retVal = ProcessResult.Failed_OpNotSuccessful;

            // PairCoincidentVertices: an edge with an end that has twin vertices (at its position) is collapsed with its twin edge,
            // or onto that end, or not at all (see the option)
            int twinEdge = -1, ta = -1, tb = -1, tT0 = -1, tT1 = -1;
            if (pairTwin != null && (pairTwin[a] != -1 || pairTwin[b] != -1)) {
                if (pairTwin[a] == -1 || pairTwin[b] == -1) {
                    int fixedEnd = pairTwin[a] == -1 ? b : a;
                    if (collapse_to != -1 && collapse_to != fixedEnd)
                        return ProcessResult.Ignored_Constrained;
                    collapse_to = fixedEnd;
                } else {
                    if (pair_edge_collapsible(edgeID, a, b, collapse_to, bIsBoundaryEdge, out twinEdge) == false)
                        return ProcessResult.Ignored_CannotCollapse;
                    ta = pairTwin[a]; tb = pairTwin[b];
                    Index2i tt = mesh.GetEdgeT(twinEdge);
                    tT0 = tt.a; tT1 = tt.b;
                    if (is_flat_triangle(tT0) || is_flat_triangle(tT1))
                        return ProcessResult.Ignored_Constrained;
                }
            }

            // FastCollapseEndpointFallback: onto the given end, if nothing else fixed the other one
            if (forceKeep != -1) {
                if (collapse_to != -1 && collapse_to != forceKeep)
                    return ProcessResult.Ignored_Constrained;
                collapse_to = forceKeep;
                // (a twin edge was validated for the collapse onto b only)
                if (twinEdge >= 0)
                    return ProcessResult.Ignored_CannotCollapse;
            }

            // the constraint check assumed which vertex goes (a, unless it chose to keep a). The boundary, a bowtie or forceKeep
            // may have chosen the other one since: its two other edges must be unconstrained too
            int gone = collapse_to == a ? b : a;
            if (constraints != null && gone != checkedGone) {
                if (c != DMesh3.InvalidID && constraints.GetEdgeConstraint(mesh.FindEdgeFromTri(gone, c, t0)).IsUnconstrained == false)
                    return ProcessResult.Ignored_Constrained;
                if (d != DMesh3.InvalidID && constraints.GetEdgeConstraint(mesh.FindEdgeFromTri(gone, d, t1)).IsUnconstrained == false)
                    return ProcessResult.Ignored_Constrained;
            }

            int iKeep = b, iCollapse = a;

            // if either vtx is fixed, collapse to that position
            if ( collapse_to == b ) {
                vNewPos = vB;
            } else if ( collapse_to == a ) {
                iKeep = a; iCollapse = b;
                vNewPos = vA;
            } else
                vNewPos = get_projected_collapse_position(iKeep, vNewPos);

            if (patchErrorLimit < double.PositiveInfinity && error_estimate(ref EdgeQuadrics[edgeID].q, vNewPos) > patchErrorLimit) {
                retVal = ProcessResult.Ignored_Constrained;
                goto skip_to_end;
            }

            // Constraints can change the queued optimum, so certify the point that will actually be kept.
            if (enforceQuadricBudget) {
                double limit = frame_error_limit(MaxQuadricError);
                if (iKeep < seamVertices)
                    limit = seam_error_limit(iKeep, limit);
                if (!(evaluate(ref EdgeQuadrics[edgeID].q, vNewPos) <= limit)) {
                    retVal = ProcessResult.Ignored_ExceedsQuadricError;
                    goto skip_to_end;
                }
            }

            // check if this collapse will create a normal flip. Also checks
            // for invalid collapse nbrhood, since we are doing one-ring iter anyway.
            // [TODO] could we skip this one-ring check in CollapseEdge? pass in hints?
            // (with PreventFoldOver in one pass with its check; without it, as before)
            // (the twin edge, if there is one, is checked like the edge, for the same new position: the two one-rings do not meet)
            bool checkSiHere = PreventSelfIntersections && (localSiVerts == null || is_marked(localSiVerts, a, b, twinEdge >= 0 ? ta : -1, tb));
            for (int side = 0; side < (twinEdge >= 0 ? 2 : 1); ++side) {
                int sa = side == 0 ? a : ta, sb = side == 0 ? b : tb, s0 = side == 0 ? t0 : tT0, s1 = side == 0 ? t1 : tT1;
                begin_quality_check(sa, sb, s0, s1);
                if (refNormals != null && FusedFoldCheck) {
                    if (collapse_creates_flip_invalid_or_fold(sa, sb, ref vNewPos, s0, s1) || collapse_creates_flip_invalid_or_fold(sb, sa, ref vNewPos, s0, s1)) {
                        retVal = ProcessResult.Ignored_CreatesFlip;
                        goto skip_to_end;
                    }
                } else {
                    if (collapse_creates_flip_or_invalid(sa, sb, ref vNewPos, s0, s1) || collapse_creates_flip_or_invalid(sb, sa, ref vNewPos, s0, s1)) {
                        retVal = ProcessResult.Ignored_CreatesFlip;
                        goto skip_to_end;
                    }
                    if (refNormals != null && (collapse_turns_from_reference(sa, sb, ref vNewPos, s0, s1) || collapse_turns_from_reference(sb, sa, ref vNewPos, s0, s1))) {
                        retVal = ProcessResult.Ignored_CreatesFlip;
                        goto skip_to_end;
                    }
                }
                if ((PreventFoldOver || PreventSelfIntersections) && s1 != DMesh3.InvalidID && collapse_inverts_closed_shell_to_tet(sa, sb, s0, s1, ref vNewPos)) {
                    retVal = ProcessResult.Ignored_CreatesFlip;
                    goto skip_to_end;
                }
                // (before the deviation test, which costs far more for the large stars this refuses, #3738. The order changes no result: a
                // blocked collapse is blocked for every position, so a second try at an end of the edge would be refused too)
                if (side == 0 && (checkSiHere || (PreventSelfIntersections && KeepClearOf != null))
                    && collapse_blocked_by_valence(a, b, t1, twinEdge >= 0 ? ta : -1, tb, tT1)) {
                    retVal = ProcessResult.Ignored_CannotCollapse;
                    goto skip_to_end;
                }
                // (the distance checks and the check for self-intersections cost far more than the mesh's own tests of the neighbourhood,
                // and what these refuse is not collapsed whatever the other checks say, #4171. Not where the answer would be "too far
                // outside", which queues the edge again, nor while the step-back copy can still be taken before a refused collapse)
                if (side == 0 && askMeshFirst && (MaxDeviation > 0 || SampleDeviation > 0 || checkSiHere)
                    && (stepBackMesh != null || double.IsInfinity(stepBackLimit))
                    && MeshAcceptsCollapse(mesh, iKeep, iCollapse) == false
                    && !(collapse_to == -1 && too_far_outside(vWanted, vA, vB))) {
                    ++RefusedByMeshFirst;
                    goto skip_to_end;
                }
                if (volumeLimit < double.PositiveInfinity && collapse_changes_volume_too_far(sa, sb, vNewPos)) {
                    retVal = ProcessResult.Ignored_ExceedsDeviation;
                    goto skip_to_end;
                }
                bool checkDevHere = (localDevVerts == null) || is_marked(localDevVerts, sa, sb, -1, -1);
                if (checkDevHere && SampleDeviation > 0 && SampleReference != null && collapse_samples_far(sa, sb, vNewPos)) {
                    retVal = ProcessResult.Ignored_ExceedsDeviation;
                    goto skip_to_end;
                }
                if (checkDevHere && MaxDeviation > 0 && collapse_within_deviation(sa, sb, vNewPos) == false) {
                    retVal = ProcessResult.Ignored_ExceedsDeviation;
                    goto skip_to_end;
                }
            }
            newRingBoxValid = false;
            if (checkSiHere) {
                if (twinEdge >= 0 ? collapse_creates_intersection(a, b, iKeep, vNewPos, ta, tb, iKeep == b ? tb : ta) : collapse_creates_intersection(a, b, iKeep, vNewPos)) {
                    retVal = ProcessResult.Ignored_CreatesIntersection;
                    goto skip_to_end;
                }
            } else if (PreventSelfIntersections && KeepClearOf != null) {
                if (collapse_meets_obstacle_only(a, b, iKeep, vNewPos)) {
                    retVal = ProcessResult.Ignored_CreatesIntersection;
                    goto skip_to_end;
                }
            }
            // (a whole part on the other side of the surface leaves no crossing)
            if (parts != null && (collapse_jumps_part(a, b, vNewPos) || (twinEdge >= 0 && collapse_jumps_part(ta, tb, vNewPos)))) {
                PartJumpsRefused++;
                retVal = ProcessResult.Ignored_CreatesIntersection;
                goto skip_to_end;
            }
            // (last: the most expensive check)
            bool twoSided = two_sided_active && reverseCoverage != null;
            if (twoSided && reverseCoverage.Check(mesh, a, b, t0, t1, vNewPos, MaxDeviationDepth) == false) {
                retVal = ProcessResult.Ignored_ExceedsDeviation;
                goto skip_to_end;
            }

            // (after all other checks: only a collapse that would be done gets another point, see DoReduce)
            if (collapse_to == -1 && too_far_outside(vWanted, vA, vB)) {
                retVal = ProcessResult.Ignored_TooFarOutside;
                goto skip_to_end;
            }

            bool touchLocalGrid = false;
            if (localSiVerts != null && triangleGrid != null) {
                touchLocalGrid = checkSiHere || ring_touches_local_si(a, b, ref vNewPos, twinEdge >= 0 ? ta : -1, tb);
                if (touchLocalGrid && !checkSiHere) {
                    gridRingTris.Clear();
                    foreach (int tid in mesh.VtxTrianglesFast(a)) gridRingTris.Add(tid);
                    foreach (int tid in mesh.VtxTrianglesFast(b)) gridRingTris.Add(tid);
                    if (twinEdge >= 0) {
                        foreach (int tid in mesh.VtxTrianglesFast(ta)) gridRingTris.Add(tid);
                        foreach (int tid in mesh.VtxTrianglesFast(tb)) gridRingTris.Add(tid);
                    }
                }
            }

            // lots of cases where we cannot collapse, but we should just let
            // mesh sort that out, right?
            COUNT_COLLAPSES++;
            hold_before_large_error(edgeID, iKeep, iCollapse, twinEdge < 0 ? -1 : iKeep == b ? tb : ta, twinEdge < 0 ? -1 : iKeep == b ? ta : tb, vNewPos);
			DMesh3.EdgeCollapseInfo collapseInfo;
			MeshResult result = mesh.CollapseEdge(iKeep, iCollapse, out collapseInfo);
			if ( result == MeshResult.Ok ) {
				collapseToV = iKeep;
				mesh.SetVertex(iKeep, vNewPos);
                if (volumeLimit < double.PositiveInfinity)
                    add_volume_change();
                if (collapseLog != null) {
                    collapseLog.Add(new Index2i(iKeep, iCollapse));
                    collapsePositions.Add(vNewPos);
                }
                if (localSiVerts != null && (uint)iCollapse < (uint)localSiVerts.Length && localSiVerts[iCollapse] && (uint)iKeep < (uint)localSiVerts.Length)
                    localSiVerts[iKeep] = true;
                if (localDevVerts != null && (uint)iCollapse < (uint)localDevVerts.Length && localDevVerts[iCollapse] && (uint)iKeep < (uint)localDevVerts.Length)
                    localDevVerts[iKeep] = true;
                if (twoSided)
                    reverseCoverage.Commit(mesh, a, b);
                forget_bowtie_states(iKeep, iCollapse);
                if (refNormals != null) {
                    refNormals[iKeep] += refNormals[iCollapse];
                    refLengths[iKeep] += refLengths[iCollapse];
                }
                DMesh3.EdgeCollapseInfo info2 = new DMesh3.EdgeCollapseInfo();
                int pairKeep2 = -1, pairCollapse2 = -1;
                if (twinEdge >= 0) {
                    // (checked before: the twin edge's neighbourhood is that of the edge's twins, which the edit above did not touch)
                    int iKeep2 = iKeep == b ? tb : ta, iCollapse2 = iKeep == b ? ta : tb;
                    pairKeep2 = iKeep2; pairCollapse2 = iCollapse2;
                    if (mesh.CollapseEdge(iKeep2, iCollapse2, out info2) != MeshResult.Ok)
                        throw new InvalidOperationException("Reducer.PairCoincidentVertices: the twin edge could not be collapsed after the edge (internal error)");
                    mesh.SetVertex(iKeep2, vNewPos);
                    if (collapseLog != null) {
                        collapseLog.Add(new Index2i(iKeep2, iCollapse2));
                        collapsePositions.Add(vNewPos);
                    }
                    if (localSiVerts != null && (uint)iCollapse2 < (uint)localSiVerts.Length && localSiVerts[iCollapse2] && (uint)iKeep2 < (uint)localSiVerts.Length)
                        localSiVerts[iKeep2] = true;
                    if (localDevVerts != null && (uint)iCollapse2 < (uint)localDevVerts.Length && localDevVerts[iCollapse2] && (uint)iKeep2 < (uint)localDevVerts.Length)
                        localDevVerts[iKeep2] = true;
                    forget_bowtie_states(iKeep2, iCollapse2);
                    if (refNormals != null) {
                        refNormals[iKeep2] += refNormals[iCollapse2];
                        refLengths[iKeep2] += refLengths[iCollapse2];
                    }
                    pairKept2 = iKeep2; pairRemoved1 = iCollapse; pairRemoved2 = iCollapse2;
                    PairedCollapses++;
                    if (triangleGrid != null) {
                        if (localSiVerts != null) {
                            if (touchLocalGrid) update_triangle_grid_local(iKeep, iKeep2);
                        } else
                            update_triangle_grid_pair(iKeep, iKeep2);
                    }
                } else if (triangleGrid != null) {
                    if (localSiVerts != null) {
                        if (touchLocalGrid) update_triangle_grid_local(iKeep, -1);
                    } else
                        update_triangle_grid(iKeep);
                }
                if (parts != null) {
                    parts.AfterCollapse(iKeep, t0, t1);
                    if (twinEdge >= 0)
                        parts.AfterCollapse(pairKeep2, tT0, tT1);
                }
                if (constraints != null) {
                    constraints.ClearEdgeConstraint(edgeID);
                    constraints.ClearEdgeConstraint(collapseInfo.eRemoved0);
                    if ( collapseInfo.eRemoved1 != DMesh3.InvalidID )
                        constraints.ClearEdgeConstraint(collapseInfo.eRemoved1);
                    constraints.ClearVertexConstraint(iCollapse);
                }
                OnEdgeCollapse(edgeID, iKeep, iCollapse, collapseInfo);
                if (twinEdge >= 0)
                    OnEdgeCollapse(twinEdge, pairKeep2, pairCollapse2, info2);
                DoDebugChecks();

				retVal = ProcessResult.Ok_Collapsed;
			}

skip_to_end:
            end_collapse();
			return retVal;
		}





        // PairCoincidentVertices: may edge (a, b), both ends with one twin vertex, be collapsed with its twin edge? Its twin edge exists, no
        // end is a bowtie or boundary vertex or has a position forced (collapseTo), the two one-rings are independent (no end next to
        // an end of the twin edge), and the mesh accepts both collapses. With these, the twin edge's collapse is the same after the
        // edge's: its neighbourhood does not change
        bool pair_edge_collapsible(int edgeID, int a, int b, int collapseTo, bool boundaryEdge, out int twinEdge)
        {
            twinEdge = -1;
            int ta = pairTwin[a], tb = pairTwin[b];
            if (ta < 0 || tb < 0 || collapseTo != -1 || boundaryEdge)
                return false;
            int e2 = mesh.FindEdge(ta, tb);
            if (e2 == DMesh3.InvalidID || e2 == edgeID || mesh.IsBoundaryEdge(e2))
                return false;
            if (HaveBoundary && (IsBoundaryV(a) || IsBoundaryV(b) || IsBoundaryV(ta) || IsBoundaryV(tb)))
                return false;
            if (mesh.FindEdge(a, ta) != DMesh3.InvalidID || mesh.FindEdge(a, tb) != DMesh3.InvalidID
                || mesh.FindEdge(b, ta) != DMesh3.InvalidID || mesh.FindEdge(b, tb) != DMesh3.InvalidID)
                return false;
            if (is_bowtie(ta) || is_bowtie(tb))
                return false;
            // (the edge goes to b, the twin edge to tb, as in CollapseEdge: ids only, the geometry is the same either way)
            if (MeshAcceptsCollapse(mesh, b, a) == false || MeshAcceptsCollapse(mesh, tb, ta) == false)
                return false;
            twinEdge = e2;
            return true;
        }

        /// <summary>
        /// (tests) PairCoincidentVertices: would edge eid be collapsed together with its twin edge as far as the structure goes (both ends have
        /// one twin, the twin edge exists, the one-rings are independent, no bowtie or boundary end, the mesh accepts both collapses)?
        /// Takes the positions as they are now
        /// </summary>
        internal bool PairStructureAllows(int eid)
        {
            ensure_vertex_pairs();
            Index2i ev = mesh.GetEdgeV(eid);
            int e2;
            if (pairTwin == null || pairTwin[ev.a] < 0 || pairTwin[ev.b] < 0)
                return false;
            return pair_edge_collapsible(eid, ev.a, ev.b, -1, mesh.IsBoundaryEdge(eid), out e2);
        }

        /// <summary> (tests) "" if every edge in the queue has the quadric a fresh computation gives (PairCoincidentVertices: with its twin edge's), else the first difference </summary>
        internal string QueueQuadricDifference()
        {
            foreach (int eid in mesh.EdgeIndices()) {
                if (EdgeQueue == null || EdgeQueue.Contains(eid) == false)
                    continue;
                Index2i ev = mesh.GetEdgeV(eid);
                QuadricError q = edge_quadric(ev.a, ev.b), have = EdgeQuadrics[eid].q;
                if (q.Axx != have.Axx || q.Axy != have.Axy || q.Axz != have.Axz || q.Ayy != have.Ayy || q.Ayz != have.Ayz || q.Azz != have.Azz
                    || q.bx != have.bx || q.by != have.by || q.bz != have.bz || q.c != have.c)
                    return "edge " + eid + " has a stale quadric";
            }
            return "";
        }

        /// <summary> (tests) "" if the self-intersection grid holds exactly the mesh's triangles, each with its current box, else the first difference </summary>
        internal string TriangleGridDifference()
        {
            if (triangleGrid == null)
                return "no grid";
            if (triangleGrid.Count != mesh.TriangleCount)
                return "the grid holds " + triangleGrid.Count + " triangles, the mesh " + mesh.TriangleCount;
            foreach (int tid in mesh.TriangleIndices()) {
                AxisAlignedBox3d box;
                if (triangleGrid.TryGetBox(tid, out box) == false)
                    return "triangle " + tid + " is not in the grid";
                AxisAlignedBox3d now = tri_box(tid);
                if (box.Min != now.Min || box.Max != now.Max)
                    return "triangle " + tid + " has a stale box";
            }
            return "";
        }

        // after two collapses (an edge and its twin edge): the grid without the triangles of both one-rings, with those around both kept vertices
        void update_triangle_grid_pair(int vKeep, int vKeep2)
        {
            foreach (int tid in gridRingTris)
                triangleGrid.Remove(tid);
            foreach (int tid in mesh.VtxTrianglesFast(vKeep))
                triangleGrid.Insert(tid, tri_box(tid));
            foreach (int tid in mesh.VtxTrianglesFast(vKeep2))
                triangleGrid.Insert(tid, tri_box(tid));
        }

        protected void project_vertex(int vID, IProjectionTarget targetIn)
        {
            Vector3d curpos = mesh.GetVertex(vID);
            Vector3d projected = targetIn.Project(curpos, vID);
            mesh.SetVertex(vID, projected);
        }

        // used by collapse-edge to get projected position for new vertex
        protected Vector3d get_projected_collapse_position(int vid, Vector3d vNewPos)
        {
            if (constraints != null) {
                VertexConstraint vc = constraints.GetVertexConstraint(vid);
                if (vc.Target != null) 
                    return vc.Target.Project(vNewPos, vertexOf == null ? vid : vertexOf[vid]);
                if (vc.Fixed)
                    return vNewPos;
            }

            // we don't need to do inline projection to target surface here because we 
            // already did it in OptimalPoint()

            return vNewPos;
        }




        // we can do projection in parallel if we have .net 
        protected virtual void FullProjectionPass()
        {
            Action<int> project = (vID) => {
                if (vertex_is_constrained(vID) || is_flat_vertex(vID))
                    return;
                // (as at a collapse: with PreserveBoundaryShape a boundary vertex stays where it is)
                if (PreserveBoundaryShape && HaveBoundary && IsBoundaryV(vID))
                    return;
                Vector3d curpos = mesh.GetVertex(vID);
                Vector3d projected = target.Project(curpos, vID);
                mesh.SetVertex(vID, projected);
            };

            StageProgressReporter rep = activeProgress;
            if (!PreventSelfIntersections) {
                if (run_vertex_stage(rep, "project", project_vertices(), true, project, out int projTotal) && rep != null)
                    rep.CompleteStage("project", projTotal);
                return;
            }

            // the projection moves vertices without the check of a collapse: move all, then take back the moved vertices of every
            // pair of triangles that intersects now and did not before, and of every move that carried the surface past a separate
            // part (which leaves no intersection), until there is none of either
            var before = new DMesh3(mesh);
            if (!run_vertex_stage(rep, "project", project_vertices(), true, project, out int total)) {
                mesh.Copy(before);
                return;
            }
            bool moved(int v) {
                Vector3d old = before.GetVertex(v), now = mesh.GetVertex(v);
                return old.x != now.x || old.y != now.y || old.z != now.z;
            }
            PartSides sides = PreventPartJumps ? PartSides.Of(mesh) : null;
            var back = new List<int>();
            while (true) {
                if (rep != null && Cancelled()) {
                    mesh.Copy(before);
                    return;
                }
                back.Clear();
                foreach (Index2i pair in gs.MeshRepairMetrics.NewSelfIntersectionPairs(before, mesh)) {
                    for (int side = 0; side < 2; ++side) {
                        Index3i tri = mesh.GetTriangle(side == 0 ? pair.a : pair.b);
                        for (int k = 0; k < 3; ++k)
                            if (moved(tri[k]))
                                back.Add(tri[k]);
                    }
                }
                if (back.Count == 0 && sides != null)
                    find_parts_passed(sides, before, moved, back);
                if (back.Count == 0)
                    break;
                foreach (int v in back)
                    mesh.SetVertex(v, before.GetVertex(v));
            }
            if (rep != null)
                rep.CompleteStage("project", total);
        }
	}
}
