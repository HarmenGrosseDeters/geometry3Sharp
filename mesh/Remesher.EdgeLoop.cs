using System;
using System.Collections.Generic;
using System.Collections;
using System.Diagnostics;

namespace g3 {
	public partial class Remesher
    {
        protected virtual void OnEdgeSplit(int edgeID, int va, int vb, DMesh3.EdgeSplitInfo splitInfo)
        {
            // this is for subclasses...
        }

        protected virtual void OnEdgeCollapse(int edgeID, int va, int vb, DMesh3.EdgeCollapseInfo collapseInfo)
        {
            // this is for subclasses...
        }




        // start_edges() and next_edge() control the iteration over edges that will be refined.
        // Default here is to iterate over entire mesh.
        // Subclasses can override these two functions to restrict the affected edges (eg EdgeLoopRemesher)


        // We are using a modulo-index loop to break symmetry/pathological conditions. 
        // For example in a highly tessellated minimal cylinder, if the top/bottom loops have
        // sequential edge IDs, and all edges are < min edge length, then we can easily end
        // up successively collapsing each tiny edge, and eroding away the entire mesh!
        // By using modulo-index loop we jump around and hence this is unlikely to happen.
        int nPrime = 31337;     // any prime coprime to MaxEdgeID will do...
        int nMaxEdgeID;
        protected virtual int start_edges()
        {
            nMaxEdgeID = mesh.MaxEdgeID;
            nPrime = MathUtil.ModuloIterationStep(nMaxEdgeID);
            return 0;
        }

        protected virtual int next_edge(int cur_eid, out bool bDone)
        {
            int new_eid = (cur_eid + nPrime) % nMaxEdgeID;
            bDone = (new_eid == 0);
            return new_eid;
        }

        internal virtual int progress_edge_count()
        {
            return nMaxEdgeID;
        }


        protected virtual IEnumerable<int> smooth_vertices()
        {
            return mesh.VertexIndices();
        }
        protected virtual IEnumerable<int> project_vertices()
        {
            return mesh.VertexIndices();
        }




		protected enum ProcessResult {
			Ok_Collapsed,
			Ok_Flipped,
			Ok_Split,
			Ignored_EdgeIsFine,
            Ignored_EdgeIsFullyConstrained,
			Failed_OpNotSuccessful,
			Failed_NotAnEdge
		};

		protected virtual ProcessResult ProcessEdge(int edgeID) 
		{
            RuntimeDebugCheck(edgeID);
            if (MaxDeviation > 0)
                ensure_deviation_reference();       // (the default reference: the mesh before this edge's operations)

            EdgeConstraint constraint =
                (constraints == null) ? EdgeConstraint.Unconstrained : constraints.GetEdgeConstraint(edgeID);
            if (constraint.NoModifications)
                return ProcessResult.Ignored_EdgeIsFullyConstrained;

			// look up verts and tris for this edge
			int a = 0, b = 0, t0 = 0, t1 = 0;
			if ( mesh.GetEdge(edgeID, ref a, ref b, ref t0, ref t1) == false )
				return ProcessResult.Failed_NotAnEdge;
            if (vertex_is_held(a) || vertex_is_held(b))
                return ProcessResult.Ignored_EdgeIsFullyConstrained;
			bool bIsBoundaryEdge = (t1 == DMesh3.InvalidID);
            if (PreventSelfIntersections)
                ensure_triangle_grid();

            // look up 'other' verts c (from t0) and d (from t1, if it exists)
            Index2i ov = mesh.GetEdgeOpposingV(edgeID);
            int c = ov.a, d = ov.b;

			Vector3d vA = mesh.GetVertex(a);
			Vector3d vB = mesh.GetVertex(b);
            double edge_len_sqr = vA.DistanceSquared(vB);
            double minEdgeLen, maxEdgeLen;
            edge_lengths(edgeID, ref vA, ref vB, edge_len_sqr, constraint, out minEdgeLen, out maxEdgeLen);
            if (PartEdgeLength != null)
                cap_by_part(a, b, ref minEdgeLen, ref maxEdgeLen);

            begin_collapse();

            // check if we should collapse, and also find which vertex we should collapse to,
            // in cases where we have constraints/etc
            int collapse_to = -1;
            bool bCanCollapse = EnableCollapses && (sweepOperations & Operations.Collapse) != 0
                                && constraint.CanCollapse
                                && edge_len_sqr < minEdgeLen*minEdgeLen
                                && can_collapse_constraints(edgeID, a, b, c, d, t0, t1, out collapse_to);

			// optimization: if edge cd exists, we cannot collapse or flip. look that up here?
			//  funcs will do it internally...
			//  (or maybe we can collapse if cd exists? edge-collapse doesn't check for it explicitly...)

			// if edge length is too short, we want to collapse it
			bool bTriedCollapse = false;
			if ( bCanCollapse ) {
                bool nearTested = false;        // (collapse_stays_near for the collapse as it is chosen now)

                int iKeep = b, iCollapse = a;
                Vector3d vNewPos = (vA + vB) * 0.5;

                // if either vtx is fixed, collapse to that position
                if ( collapse_to == b ) {
                    vNewPos = vB;
                } else if ( collapse_to == a ) {
                    iKeep = a; iCollapse = b;
                    vNewPos = vA;
                } else if (KeepNarrowGaps) {
                    if (FixedEnd) {     // RUN BRANCH ONLY: as before
                        vNewPos = vB;
                        nearTested = collapse_stays_near(a, b, ref vB, maxEdgeLen);
                        if (nearTested == false && collapse_stays_near(b, a, ref vA, maxEdgeLen) == false)
                            goto abort_collapse;
                        if (GapRulesAtBends && on_knife_edge(mesh, a) && on_knife_edge(mesh, b) == false) {
                            iKeep = a; iCollapse = b;
                            vNewPos = vA; nearTested = false;
                        }
                        goto end_chosen;
                    }
                    // either end may go. Where both collapses are allowed, the end stays whose edges come out shorter. (With one fixed end to stay, a short edge
                    // would be left wherever that collapse is refused, although the other one is allowed.) By a clear margin: in an even mesh both are often equal,
                    // and the last digits would choose
                    bool aCanGo = collapse_stays_near(a, b, ref vB, maxEdgeLen), bCanGo = collapse_stays_near(b, a, ref vA, maxEdgeLen);
                    if (aCanGo == false && bCanGo == false)
                        goto abort_collapse;
                    bool keepA = false;
                    if (GapRulesAtBends) {
                        keepA = aCanGo == false || (bCanGo && longest_edge_after(b, a, ref vA) < 0.999999 * longest_edge_after(a, b, ref vB));
                        // a corner stays before a crease, a crease before the faces beside it. (The turn of
                        // the triangles does not see it all: a tall triangle turns little when its short side moves off the crease)
                        int creasesA = creases_at(mesh, a), creasesB = creases_at(mesh, b);
                        if (creasesA != creasesB)
                            keepA = creasesA > creasesB;
                        else if (creasesA > 0 && (CreaseMode & 2) != 0 && aCanGo && bCanGo) {
                            double goneA = crease_cut(a, b), goneB = crease_cut(b, a);
                            if (Math.Abs(goneA - goneB) > 1e-6 * MinEdgeLength) keepA = goneB < goneA;
                        }
                        if ((CreaseMode & 1) != 0 && (keepA ? creasesB : creasesA) > 0 && (Way == 0 || bends_one_way(keepA ? b : a))) {
                            if (crease_cut(keepA ? b : a, keepA ? a : b) > CreasePart * minEdgeLen)
                                goto abort_collapse;
                        }
                    }
                    if (keepA) {
                        iKeep = a; iCollapse = b;
                    }
                    vNewPos = keepA ? vA : vB;
                    nearTested = keepA ? bCanGo : aCanGo;
                } else
                    vNewPos = get_projected_collapse_position(iKeep, vNewPos);
                end_chosen:

                // a vertex on an open border stays before one inside, and a corner of the border before the rest of it
                if (KeepOpenBorders && MeshIsClosed == false) {
                    int borderA = border_rank(a), borderB = border_rank(b);
                    if (collapse_to == a || collapse_to == b) {
                        // (a constraint chose the end: it must not take the border away)
                        if ((iCollapse == a ? borderA : borderB) > (mesh.IsBoundaryVertex(iKeep) ? 1 : 0))
                            goto abort_collapse;
                    } else if (borderA > borderB) {
                        if (iKeep != a)
                            nearTested = false;
                        iKeep = a; iCollapse = b;
                        vNewPos = vA;
                    } else if (borderB > 0 && (borderB > borderA || KeepNarrowGaps == false)) {
                        if (iKeep != b)
                            nearTested = false;
                        iKeep = b; iCollapse = a;
                        vNewPos = vB;
                    }
                    if (FixedEnd == false && LimitCut && bIsBoundaryEdge && KeepNarrowGaps && (iCollapse == a ? borderA : borderB) > 0 && border_cut(iCollapse, iKeep) > 0.2 * minEdgeLen)
                        goto abort_collapse;
                    // (the border may be cut short across a corner, but not through another piece of border there)
                    if (bIsBoundaryEdge && (iCollapse == a ? borderA : borderB) > 0 && border_would_cross(iCollapse, iKeep))
                        goto abort_collapse;
                }

                if (nearTested == false && collapse_stays_near(iCollapse, iKeep, ref vNewPos, maxEdgeLen) == false)
                    goto abort_collapse;

                // a collapse must not create a flat triangle (eg two vertices of a straight feature curve joined
                // over a third one on it)
                // (it reads the triangles around the edge once, for the tests after it too)
                if ((PreventNormalFlips || MinTriangleQuality > 0) && collapse_creates_flat(a, b, ref vNewPos, t0, t1))
                    goto abort_collapse;

                // if new position would flip normal of one of the existing triangles
                // either one-ring, don't allow it
                if (PreventNormalFlips || MinTriangleQuality > 0) {
                    bool withLimits = MinCollapseTriangleQuality > 0 || MinCollapseTriangleArea > 0;
                    if (withLimits ? collapse_creates_flip_or_invalid(a, b, ref vNewPos, t0, t1) || collapse_creates_flip_or_invalid(b, a, ref vNewPos, t0, t1)
                                   : collapse_flips_in_ring(a, b, ref vNewPos, t0, t1)) {
                        goto abort_collapse;
                    }
                }

                // ... or would turn one away from the surface around the edge (the test above compares a triangle
                // only with itself, so turns add up over operations, issue #1441)
                if ((PreventNormalFlips || MinTriangleQuality > 0) && collapse_turns_from_ring(a, b, ref vNewPos, t0, t1, true))
                    goto abort_collapse;

                if (MinTriangleQuality > 0 && collapse_creates_feature_fold(a, b, iKeep, vNewPos, t0, t1))
                    goto abort_collapse;

                if (FixedEnd == false && KeepNarrowGaps && GapRulesAtBends && PreventSelfIntersections == false && collapse_folds_over_neighbours(iCollapse, iKeep, ref vNewPos))
                    goto abort_collapse;

                if (PreventSelfIntersections && collapse_creates_intersection(a, b, iKeep, vNewPos)) {
                    SelfIntersectionsRejected++;
                    goto abort_collapse;
                }

                // ... or would leave a separate part of the mesh on the other side of the surface, without a crossing (issue #3708)
                if (PreventSelfIntersections && parts != null && parts.CollapseJumps(a, b, vNewPos, newRingBoxValid ? newRingBox : (AxisAlignedBox3d?)null)) {
                    PartJumpsRefused++;
                    goto abort_collapse;
                }

                if (MaxDeviation > 0 && collapse_leaves_band(a, b, vNewPos)) {
                    DeviationRejected++;
                    goto abort_collapse;
                }

                // TODO be smart about picking b (keep vtx). 
                //    - swap if one is bdry vtx, for example?
                // lots of cases where we cannot collapse, but we should just let
                // mesh sort that out, right?
                COUNT_COLLAPSES++;
				DMesh3.EdgeCollapseInfo collapseInfo;
				MeshResult result = mesh.CollapseEdge(iKeep, iCollapse, out collapseInfo);
				if ( result == MeshResult.Ok ) {
					mesh.SetVertex(iKeep, vNewPos);
                    forget_folds_back(iKeep);
                    if (guardRemovedVertices != null && iCollapse < guardRemovedVertices.Length)
                        guardRemovedVertices[iCollapse] = true;
                    if (checkedRemovedVertices != null && iCollapse < checkedRemovedVertices.Length)
                        checkedRemovedVertices[iCollapse] = true;
                    if (PartOfVertex != null && iCollapse < PartOfVertex.Length)
                        PartOfVertex[iCollapse] = -1;      // (the id can come back as any other vertex)
                    if (PreventSelfIntersections)
                        update_triangle_grid_after_collapse(iKeep, t0, t1);
                    if (constraints != null) {
                        constraints.ClearEdgeConstraint(edgeID);
                        constraints.ClearEdgeConstraint(collapseInfo.eRemoved0);
                        if ( collapseInfo.eRemoved1 != DMesh3.InvalidID )
                            constraints.ClearEdgeConstraint(collapseInfo.eRemoved1);
                        constraints.ClearVertexConstraint(iCollapse);
                    }
                    OnEdgeCollapse(edgeID, iKeep, iCollapse, collapseInfo);
                    DoDebugChecks();

					return ProcessResult.Ok_Collapsed;
				} else 
					bTriedCollapse = true;
			}
            abort_collapse:

            end_collapse();
            begin_flip();

			// if this is not a boundary edge, maybe we want to flip
			bool bTriedFlip = false;
			if ( EnableFlips && (sweepOperations & Operations.Flip) != 0 && constraint.CanFlip && bIsBoundaryEdge == false ) {

                // can we do this more efficiently somehow?
                bool a_is_boundary_vtx = (MeshIsClosed) ? false : (bIsBoundaryEdge || mesh.IsBoundaryVertex(a));
				bool b_is_boundary_vtx = (MeshIsClosed) ? false : (bIsBoundaryEdge || mesh.IsBoundaryVertex(b));
				bool c_is_boundary_vtx = (MeshIsClosed) ? false : mesh.IsBoundaryVertex(c);
				bool d_is_boundary_vtx = (MeshIsClosed) ? false :  mesh.IsBoundaryVertex(d);
				int valence_a = mesh.GetVtxEdgeCount(a), valence_b = mesh.GetVtxEdgeCount(b);
				int valence_c = mesh.GetVtxEdgeCount(c), valence_d = mesh.GetVtxEdgeCount(d);
				int valence_a_target = (a_is_boundary_vtx) ? valence_a : 6;
				int valence_b_target = (b_is_boundary_vtx) ? valence_b : 6;
				int valence_c_target = (c_is_boundary_vtx) ? valence_c : 6;
				int valence_d_target = (d_is_boundary_vtx) ? valence_d : 6;


				// if total valence error improves by flip, we want to do it
				int curr_err = Math.Abs(valence_a-valence_a_target) + Math.Abs(valence_b-valence_b_target)
				                   + Math.Abs(valence_c-valence_c_target) + Math.Abs(valence_d-valence_d_target);
				int flip_err = Math.Abs((valence_a-1)-valence_a_target) + Math.Abs((valence_b-1)-valence_b_target)
				                   + Math.Abs((valence_c+1)-valence_c_target) + Math.Abs((valence_d+1)-valence_d_target);

                bool bTryFlip = flip_err < curr_err;
                if (bTryFlip && (PreventNormalFlips || MinTriangleQuality > 0) && flip_inverts_normals(a, b, c, d, t0))
                    bTryFlip = false;
                // ... or if a new triangle turns away from the surface around the edge (issue #1441). The flips below, for a
                // degenerate or poor triangle, keep their own tests against the better old triangle: with the ring check
                // on them too the spheres of the issue gave the same counts and 20 Thingi10K meshes 2272 instead of 1962
                // self-intersecting pairs (benchmarks/RemeshQualityBenchmark)
                if (bTryFlip && (PreventNormalFlips || MinTriangleQuality > 0) && flip_turns_from_ring(a, b, c, d, t0))
                    bTryFlip = false;
                // not for the valence if it creates a degenerate triangle (it would undo the flip below)
                if (bTryFlip && flip_creates_degenerate(ref vA, ref vB, c, d))
                    bTryFlip = false;
                // a degenerate triangle on this edge (eg c or d slid onto it along a constrained curve, where
                // no edge is short enough to collapse): flip it away if that gives two proper triangles
                if (bTryFlip == false && flip_removes_degenerate(ref vA, ref vB, c, d))
                    bTryFlip = true;
                // a poor triangle on this edge (eg a cap with its obtuse corner opposite it)
                if (bTryFlip == false && MinTriangleQuality > 0 && flip_improves_poor(ref vA, ref vB, c, d))
                    bTryFlip = true;

                if (bTryFlip && MinTriangleQuality > 0 && flip_creates_feature_fold(a, b, c, d, t0, t1, maxEdgeLen))
                    bTryFlip = false;

                if (bTryFlip && KeepNarrowGaps && GapRulesAtBends && flip_turns_triangle(a, b, c, d))
                    bTryFlip = false;

                if (bTryFlip && FixedEnd == false && KeepNarrowGaps && GapRulesAtBends && PreventSelfIntersections == false && flip_folds_over_neighbours(a, b, c, d, t0, t1))
                    bTryFlip = false;

                if (bTryFlip && MinCollapseTriangleArea > 0 && flip_area_rejects(ref vA, ref vB, c, d))
                    bTryFlip = false;

                if (bTryFlip && PreventSelfIntersections && flip_creates_intersection(a, b, c, d, t0, t1)) {
                    SelfIntersectionsRejected++;
                    bTryFlip = false;
                }

                if (bTryFlip && PreventSelfIntersections && parts != null && parts.FlipJumps(a, b, c, d)) {
                    PartJumpsRefused++;
                    bTryFlip = false;
                }

                if (bTryFlip && MaxDeviation > 0 && flip_leaves_band(a, b, c, d)) {
                    DeviationRejected++;
                    bTryFlip = false;
                }

                if (bTryFlip) {
                    DMesh3.EdgeFlipInfo flipInfo;
                    COUNT_FLIPS++;
					MeshResult result = mesh.FlipEdge(edgeID, out flipInfo);
					if ( result == MeshResult.Ok ) {
                        forget_folds_back(a); forget_folds_back(b); forget_folds_back(c); forget_folds_back(d);
                        if (PreventSelfIntersections)
                            update_triangle_grid(t0, t1);
                        DoDebugChecks();
						return ProcessResult.Ok_Flipped;
					} else 
						bTriedFlip = true;

				}
			}

            end_flip();
            begin_split();

			// if edge length is too long, we want to split it
			bool bTriedSplit = false;
			if ( EnableSplits && (sweepOperations & Operations.Split) != 0 && constraint.CanSplit && edge_len_sqr > maxEdgeLen*maxEdgeLen
                    && (PreventCoincidentSplits == false || split_midpoint_is_new(ref vA, ref vB, c, d))
                    && (!(SeparateSweeps && MinTriangleQuality > 0) || (split_flattens_at_fixed_edge(a, b, t0) || split_flattens_at_fixed_edge(a, b, t1)) == false)
                    && (!(MinTriangleQuality > 0) || has_flat_neighbour(ref vA, ref vB, c, d) == false)
                    && (PreventSelfIntersections == false || split_creates_intersection_counted(a, b, c, d, t0, t1) == false) ) {
                // (MaxDeviation: the split itself needs no check: its halves lie in the old triangles, up to the rounding of
                // the midpoint, so they are within the band wherever those are; the projection of the new vertex is checked)

				DMesh3.EdgeSplitInfo splitInfo;
                COUNT_SPLITS++;
				MeshResult result = mesh.SplitEdge(edgeID, out splitInfo);
				if ( result == MeshResult.Ok ) {
                    if (PartOfVertex != null)
                        set_part_of_split(splitInfo.vNew, a, b, c);
                    forget_folds_back(splitInfo.vNew);
                    Vector3d vMid = mesh.GetVertex(splitInfo.vNew);
                    update_after_split(edgeID, a, b, ref splitInfo);
                    if (PreventSelfIntersections)
                        check_split_vertex(splitInfo.vNew, vMid);
                    if (MaxDeviation > 0)
                        check_split_vertex_band(splitInfo.vNew, vMid);
                    if (bIsBoundaryEdge)
                        add_border_vertex(splitInfo.vNew);
                    OnEdgeSplit(edgeID, a, b, splitInfo);
                    DoDebugChecks();
					return ProcessResult.Ok_Split;
				} else
					bTriedSplit = true;
			}

            end_split();


			if ( bTriedFlip || bTriedSplit || bTriedCollapse )
				return ProcessResult.Failed_OpNotSuccessful;
			else
				return ProcessResult.Ignored_EdgeIsFine;
		}



        // (SeparateSweeps) triangle t of edge ab has an edge that is longer than ab and may not be split (eg a coarse fixed border), and the midpoint of ab
        // is so close to it that the triangle over it is poor (MinTriangleQuality). The edges beside such an edge stay too long however often they are split,
        // and each split halves the distance to it, until the triangles over it are flat
        internal bool split_flattens_at_fixed_edge(int a, int b, int t, int depth = 0)
        {
            if (constraints == null || t == DMesh3.InvalidID)
                return false;
            Vector3d vA = mesh.GetVertex(a), vB = mesh.GetVertex(b), mid = 0.5 * (vA + vB);
            Index3i edges = mesh.GetTriEdges(t);
            for (int k = 0; k < 3; ++k) {
                bool canSplit = constraints.GetEdgeConstraint(edges[k]).CanSplit;
                if (canSplit && !(GradeFromFixedEdges && depth < GradeDepth))
                    continue;       // (ab itself, too)
                Index2i ev = mesh.GetEdgeV(edges[k]);
                Vector3d p = mesh.GetVertex(ev.a), q = mesh.GetVertex(ev.b);
                if (!(p.DistanceSquared(q) > vA.DistanceSquared(vB) && TriangleQuality(ref p, ref q, ref mid) < MinTriangleQuality))
                    continue;       // (ab itself, too)
                if (canSplit) {
                    Index2i et = mesh.GetEdgeT(edges[k]);
                    if (split_flattens_at_fixed_edge(ev.a, ev.b, et.a == t ? et.b : et.a, depth + 1) == false)
                        continue;
                }
                return true;
            }
            return false;
        }

        // An edge whose split is refused beside a fixed edge stays long too, and splits in the triangle on its other side only flatten that one, pass
        // after pass. With this it counts as a fixed edge there, and so on for the next edges: the edges get longer towards the fixed one, and its
        // neighbourhood keeps good triangles. The edges compared grow from step to step; GradeDepth bounds the steps
        internal bool GradeFromFixedEdges = false;
        const int GradeDepth = 32;

        // the longest edge that v's neighbours have after the collapse of v onto its neighbour other, at p (squared)
        public static int Way = int.Parse(Environment.GetEnvironmentVariable("RR_WAY") ?? "1");
        bool bends_one_way(int vid)
        {
            int convex = 0, concave = 0;
            foreach (int eid in mesh.VtxEdgesFast(vid)) { int bend = bent_edge_side(mesh, eid, CosCrease, out _); if (bend > 0) convex++; else if (bend < 0) concave++; }
            return convex == 0 || concave == 0;
        }
        static double to_piece(Vector3d q, Vector3d end, Vector3d p) { Vector3d d = end - q; double l = d.LengthSquared, u = l > 0 ? MathUtil.Clamp((p - q).Dot(d) / l, 0, 1) : 0; return (q + u * d).DistanceSquared(p); }
        public static int CreaseMode = int.Parse(Environment.GetEnvironmentVariable("RR_CREASE") ?? "1");
        public static double CreasePart = double.Parse(Environment.GetEnvironmentVariable("RR_PART") ?? "0.2", System.Globalization.CultureInfo.InvariantCulture);
        double crease_cut(int gone, int keep)
        {
            Vector3d p = mesh.GetVertex(gone), end = mesh.GetVertex(keep);
            double cut = 0;
            foreach (int eid in mesh.VtxEdgesFast(gone)) {
                if (bent_edge_side(mesh, eid, CosCrease, out _) == 0) continue;
                Index2i ev = mesh.GetEdgeV(eid);
                int w = ev.a == gone ? ev.b : ev.a;
                if (w != keep) cut = Math.Max(cut, to_piece(mesh.GetVertex(w), end, p));
            }
            return Math.Sqrt(cut);
        }
        public static bool FixedEnd, LimitCut = true;
        double longest_edge_after(int v, int other, ref Vector3d p)
        {
            double longest = 0;
            foreach (int nbr in mesh.VtxVerticesFast(v)) {
                if (nbr != other)
                    longest = Math.Max(longest, mesh.GetVertex(nbr).DistanceSquared(p));
            }
            return longest;
        }

        // (SeparateSweeps) an edge of the vertex that a collapse of ab leaves at vNewPos would be longer than maxEdgeLen
        bool collapse_creates_long_edge(int a, int b, ref Vector3d vNewPos, double maxEdgeLen)
        {
            double max2 = maxEdgeLen * maxEdgeLen;
            foreach (int v in mesh.VtxVerticesFast(a))
                if (v != b && mesh.GetVertex(v).DistanceSquared(vNewPos) > max2)
                    return true;
            foreach (int v in mesh.VtxVerticesFast(b))
                if (v != a && mesh.GetVertex(v).DistanceSquared(vNewPos) > max2)
                    return true;
            return false;
        }

        // After we split an edge, we have created a new edge and a new vertex.
        // The edge needs to inherit the constraint on the other pre-existing edge that we kept.
        // In addition, if the edge vertices were both constrained, then we /might/
        // want to also constrain this new vertex, possibly project to constraint target. 
        /// <summary>
        /// Refuse a split whose midpoint, in doubles, is the position of an end of the edge or of an opposite vertex (default false: the split
        /// is made, as in 1.0.324, and leaves a zero-length edge that later collapses may or may not remove). Near a cap (the opposite vertex
        /// within rounding of the middle of the edge, eg 1e-3 m edges at coordinates of 5.7e6 m, an ulp of 1e-9) the midpoint rounds onto it,
        /// and the split leaves a zero-length interior edge and two triangles of zero area that no later pass removes. The refused
        /// edge is tried again in the next pass, after flips and collapses. TerrainSafetyLines sets it.
        /// </summary>
        internal bool PreventCoincidentSplits = false;

        // (#1921) the midpoint of the edge, in doubles (as DMesh3.SplitEdge), is the position of a vertex that the split would put an edge to:
        // an end of the edge or an opposite vertex. Near a cap (the opposite vertex c within rounding of the midpoint, eg 1e-3 long edges at
        // coordinates of 5.7e6, where an ulp is 1e-9) it rounds onto c, and the split would leave a zero-length edge and two triangles of zero
        // area that no later pass removes. The split is refused then (the edge is tried again in the next pass, after flips and collapses)
        bool split_midpoint_is_new(ref Vector3d vA, ref Vector3d vB, int c, int d)
        {
            Vector3d vM = Vector3d.Lerp(vA, vB, 0.5);
            if (vM == vA || vM == vB)
                return false;
            if (c != DMesh3.InvalidID && mesh.GetVertex(c) == vM)
                return false;
            if (d != DMesh3.InvalidID && mesh.GetVertex(d) == vM)
                return false;
            return true;
        }

        protected virtual void update_after_split(int edgeID, int va, int vb, ref DMesh3.EdgeSplitInfo splitInfo)
        {
            Vector3d vMidBefore = mesh.GetVertex(splitInfo.vNew);
            update_after_split_core(edgeID, va, vb, ref splitInfo);
            // MinTriangleQuality: the projection of the new vertex (onto the constraint curve or the target) must not leave a triangle around it without extent
            // (#2664: on creased inputs the projected vertex landed on a neighbour or on the line of two, 14 births in 125067); then the vertex stays at the
            // midpoint, where the split itself left the triangles of the halves of the old ones
            if (MinTriangleQuality > 0 && ring_has_flat_triangle(splitInfo.vNew))
                mesh.SetVertex(splitInfo.vNew, vMidBefore);
        }

        bool ring_has_flat_triangle(int vID)
        {
            foreach (int tid in mesh.VtxTrianglesFast(vID)) {
                Index3i t = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);
                if (TriangleQuality(ref a, ref b, ref c) < DegenerateFlipQuality)
                    return true;
            }
            return false;
        }

        void update_after_split_core(int edgeID, int va, int vb, ref DMesh3.EdgeSplitInfo splitInfo)
        {
            bool bPositionFixed = false;
            if (constraints != null && constraints.HasEdgeConstraint(edgeID)) {
                // inherit edge constraint
                constraints.SetOrUpdateEdgeConstraint(splitInfo.eNewBN, constraints.GetEdgeConstraint(edgeID));

                // [RMS] update vertex constraints. Note that there is some ambiguity here.
                //   Both verts being constrained doesn't inherently mean that the edge is on
                //   a constraint, that's why these checks are only applied if edge is constrained.
                //   But constrained edge doesn't necessarily mean we want to inherit vert constraints!!
                //
                //   although, pretty safe to assume that we would at least disable flips
                //   if both vertices are constrained to same line/curve. So, maybe this makes sense...
                //
                //   (perhaps edge constraint should be explicitly tagged to resolve this ambiguity??)

                // vert inherits Fixed if both orig edge verts Fixed, and both tagged with same SetID
                VertexConstraint ca = constraints.GetVertexConstraint(va);
                VertexConstraint cb = constraints.GetVertexConstraint(vb);
                if (ca.Fixed && cb.Fixed) {
                    int nSetID = (ca.FixedSetID >= 0 && ca.FixedSetID == cb.FixedSetID) ?      // set ids start at 0, as in MeshRefinerBase
                        ca.FixedSetID : VertexConstraint.InvalidSetID;
                    constraints.SetOrUpdateVertexConstraint(splitInfo.vNew,
                        new VertexConstraint(true, nSetID));
                    bPositionFixed = true;
                }

                // vert inherits Target if:
                //  1) both source verts and edge have same Target, and is same as edge target
                //  2) either vert has same target as edge, and other vert is fixed
                if ( ca.Target != null || cb.Target != null ) {
                    IProjectionTarget edge_target = constraints.GetEdgeConstraint(edgeID).Target;
                    IProjectionTarget set_target = null;
                    if (ca.Target == cb.Target && ca.Target == edge_target)
                        set_target = edge_target;
                    else if (ca.Target == edge_target && cb.Fixed)
                        set_target = edge_target;
                    else if (cb.Target == edge_target && ca.Fixed)
                        set_target = edge_target;
                    if ( set_target != null ) {
                        constraints.SetOrUpdateVertexConstraint(splitInfo.vNew,
                            new VertexConstraint(set_target));
                        project_vertex(splitInfo.vNew, set_target);
                        bPositionFixed = true;
                    }
                }
            }

            if ( EnableInlineProjection && bPositionFixed == false && target != null ) {
                project_vertex(splitInfo.vNew, target);
            }
        }


        protected virtual void project_vertex(int vID, IProjectionTarget targetIn)
        {
            Vector3d curpos = mesh.GetVertex(vID);
            Vector3d projected = targetIn.Project(curpos, vID);
            mesh.SetVertex(vID, projected);
        }
    }
}
