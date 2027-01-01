using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace g3
{
	public partial class Reducer
	{
        // internal class for priority queue
        protected struct QEdge { 
			public int eid;
			public QuadricError q;
			public Vector3d collapse_pt;

			public QEdge(int edge_id, ref QuadricError qin, ref Vector3d pt) {
				eid = edge_id;
				q = qin;
				collapse_pt = pt;
			}
		}

        protected QEdge[] EdgeQuadrics;
        protected IndexPriorityQueue EdgeQueue;

        // The queue's priorities are floats, and a quadric error is a squared length (times an area with AreaWeightedQuadrics): it overflows to
        // +infinity above a mesh extent of about 2^32 (area weighted; 2^64 otherwise), where every edge then has the same priority and the
        // order is that of the ids, and it underflows below about 2^-32 (R14, F5). The errors are multiplied by a power of two for the queue, chosen
        // from the median of the initial errors (so that a 2^k scale of the mesh gives the same priorities bit for bit); the cast of a float moves
        // exactly by a power of two, so the order is the old one wherever the floats did not overflow or underflow. Set by InitializeQueue, fixed for a run.
        protected double PriorityScale = 1;

        internal float priority(double err)
        {
            return (float)(err * PriorityScale);
        }

        // An error is a sum of squares: below zero it is only rounding, and means 0. In a flat area nearly all errors are such rounding, because the best point is the
        // minimum of the rounded sum, and the vertex that has swallowed the most has the largest sums and so the lowest values. Taken by those values it is chosen again
        // and again, up to a star of 26,000 edges, and each collapse there walks through all of them: minutes instead of seconds (#4644). So errors of 0 or less are
        // one and the same, before all others, and among them the edge whose vertices have the fewest edges goes first; that spreads the collapses over the flat area
        internal virtual float queue_priority(int eid, double err)
        {
            if (!(err <= 0))
                return priority(err);
            Index2i ev = mesh.GetEdgeV(eid);
            return -1.0f / (mesh.GetVtxEdgeCount(ev.a) + mesh.GetVtxEdgeCount(ev.b));
        }

        // 2^-e for the median of the positive finite errors in [2^e, 2^(e+1)); 1 if there is none
        static double priority_scale_for(double[] errors)
        {
            var positive = new List<double>(errors.Length);
            foreach (double e in errors)
                if (e > 0 && e <= double.MaxValue)
                    positive.Add(e);
            if (positive.Count == 0)
                return 1;
            positive.Sort();
            double median = positive[positive.Count / 2];
            if (median < 1e-290 || median > 1e290)
                return 1;
            return pow2(-exponent_of(median));
        }

		protected virtual void InitializeQueue()
		{
			int NE = mesh.EdgeCount;
            int MaxEID = mesh.MaxEdgeID;

            EdgeQuadrics = new QEdge[MaxEID];
            EdgeQueue = new IndexPriorityQueue(MaxEID);
            double[] errors = new double[MaxEID];

            StageProgressReporter rep = activeProgress;
            int done = 0;
            if (rep != null) {
                rep.BeginStage("queue", MaxEID);
                if (Cancelled())
                    return;
            }

            bool[] onTarget = constraints != null ? new bool[MaxEID] : null;

            // vertex quadrics can be computed in parallel
            gParallel.BlockStartEndSmall(0, MaxEID-1, (start_eid, end_eid) => {
                if (rep != null && Cancelled())
                    return;
                for (int eid = start_eid; eid <= end_eid; eid++) {
                    if (is_queued(eid)) {
                        Index2i ev = mesh.GetEdgeV(eid);
                        if (onTarget != null && both_on_one_target(ev.a, ev.b)) {
                            onTarget[eid] = true;
                            continue;
                        }
                        QuadricError Q = edge_quadric(ev.a, ev.b);
                        Vector3d opt = OptimalPoint(eid, ref Q, ev.a, ev.b);
                        errors[eid] = evaluate(ref Q, opt);
                        EdgeQuadrics[eid] = new QEdge(eid, ref Q, ref opt);
                    }
                }
                if (rep != null)
                    rep.ReportParallelAdd("queue", ref done, end_eid - start_eid + 1, MaxEID);
            });
            if (rep != null && Cancelled())
                return;

            // (these ask the caller's target: on this thread and in the order of the ids, since a target may keep a state)
            for (int eid = 0; onTarget != null && eid < MaxEID; ++eid) {
                if (onTarget[eid] == false)
                    continue;
                Index2i ev = mesh.GetEdgeV(eid);
                QuadricError Q = edge_quadric(ev.a, ev.b);
                Vector3d opt = OptimalPoint(eid, ref Q, ev.a, ev.b);
                errors[eid] = evaluate(ref Q, opt);
                EdgeQuadrics[eid] = new QEdge(eid, ref Q, ref opt);
            }

            PriorityScale = priority_scale_for(errors);
            float[] edgeErrors = new float[MaxEID];
            for (int i = 0; i < MaxEID; ++i)
                edgeErrors[i] = is_queued(i) ? queue_priority(i, errors[i]) : 0;

            // sorted pq insert is faster, so sort edge errors array and index map
            int[] indices = new int[MaxEID];
            for (int i = 0; i < MaxEID; ++i)
                indices[i] = i;
            Array.Sort(edgeErrors, indices);

            // now do inserts
            for ( int i = 0; i < edgeErrors.Length; ++i ) {
                int eid = indices[i];
                if (is_queued(eid)) {
                    QEdge edge = EdgeQuadrics[eid];
                    EdgeQueue.Insert(edge.eid, edgeErrors[i]);
                }
            }
            if (rep != null)
                rep.CompleteStage("queue", MaxEID);

            /* 
            // previous code that does unsorted insert. This is marginally slower, but
            // might get even slower on larger meshes? have only tried up to about 350k.
            // (still, this function is not the bottleneck...)
            int cur_eid = start_edges();
            bool done = false;
            do {
                if (mesh.IsEdge(cur_eid)) {
                    QEdge edge = EdgeQuadrics[cur_eid];
                    double err = errList[cur_eid];
                    EdgeQueue.Enqueue(cur_eid, (float)err);
                }
                cur_eid = next_edge(cur_eid, out done);
            } while (done == false);
            */
        }


        // return point that minimizes quadric error for edge [ea,eb]
        protected Vector3d OptimalPoint(int eid, ref QuadricError q, int ea, int eb) {

            // if we would like to preserve boundary, we need to know that here
            // so that we properly score these edges
            // Boundary vertices must stay where they are, so the collapse keeps one of them. If both are
            // boundary vertices, use the one with lower error; CollapseEdge() keeps the same one.
            if (HaveBoundary && PreserveBoundaryShape) {
                bool ba = IsBoundaryV(ea), bb = IsBoundaryV(eb);
                if (ba && bb && (ea < seamVertices || eb < seamVertices)) {
                    return mesh.GetVertex(ea < seamVertices ? ea : eb);     // (a patch: its border stays)
                } else if (ba && bb) {
                    Vector3d pa = mesh.GetVertex(ea), pb = mesh.GetVertex(eb);
                    return (evaluate(ref q, pa) <= evaluate(ref q, pb)) ? pa : pb;
                } else if (ba) {
                    return mesh.GetVertex(ea);
                } else if (bb) {
                    return mesh.GetVertex(eb);
                }
            }

            // the same for constraints: the error has to be that of the point CollapseEdge() will use, else an edge that would pull a crease to a fixed vertex
            // inside a flat face counts as free
            if (constraints != null && CostConstrainedPoint) {
                VertexConstraint ca = constraints.GetVertexConstraint(ea), cb = constraints.GetVertexConstraint(eb);
                if (ca.Fixed != cb.Fixed)
                    return mesh.GetVertex(ca.Fixed ? ea : eb);
                if (ca.Fixed == false && ca.Target != cb.Target && (ca.Target == null || cb.Target == null))
                    return mesh.GetVertex(ca.Target != null ? ea : eb);
                if (both_on_one_target(ea, eb))
                    return ca.Target.Project(free_optimum(ref q, ea, eb), vertexOf == null ? eb : vertexOf[eb]);      // (the collapse puts the best point onto it)
            }
            return free_optimum(ref q, ea, eb);
        }

        // the caller's target is asked for the point of such an edge, so never from several threads
        bool both_on_one_target(int ea, int eb)
        {
            if (constraints == null || CostConstrainedPoint == false)
                return false;
            VertexConstraint ca = constraints.GetVertexConstraint(ea), cb = constraints.GetVertexConstraint(eb);
            return ca.Target != null && ca.Target == cb.Target && ca.Fixed == false && cb.Fixed == false;
        }

        /// <summary> false: edges with a constrained end are ranked by the point they would have without it, the old rule (tests, and PartitionedReduction for its own cuts) </summary>
        internal bool CostConstrainedPoint = true;

        Vector3d free_optimum(ref QuadricError q, int ea, int eb)
        {
			if (MinimizeQuadricPositionError == false) {
				return project(mesh.GetVertex(ea) * 0.5 + mesh.GetVertex(eb) * 0.5);
			} else {
                Vector3d result = Vector3d.Zero;
                Vector3d mid = (mesh.GetVertex(ea) * 0.5 + mesh.GetVertex(eb) * 0.5 - quadricOrigin) * quadricScale;
                if (q.OptimalPoint(ref result, mid, QuadricRegularization))
                    return project(result * (1.0 / quadricScale) + quadricOrigin);

                return best_on_edge(ref q, ea, eb);     // (degenerate matrix)
			}
		}

        // the end or the midpoint of an edge that has the lowest quadric error
        Vector3d best_on_edge(ref QuadricError q, int ea, int eb)
        {
				// (could do line search here...)
				Vector3d va = mesh.GetVertex(ea);
				Vector3d vb = mesh.GetVertex(eb);
				Vector3d c = project(va * 0.5 + vb * 0.5);
				double fa = evaluate(ref q, va);
				double fb = evaluate(ref q, vb);
				double fc = evaluate(ref q, c);
				double m = MathUtil.Min(fa, fb, fc);
				if (m == fa) return va;
				else if (m == fb) return vb;
				return c;
        }

        /// <summary> (tests) without the limit of too_far_outside, the old rule </summary>
        internal bool LimitOptimalPoint = true;

        // The quadric measures the distance to planes, not to triangles. Where the planes are nearly parallel, or belong to sheets that cross each other, they can meet
        // far outside the mesh at almost no error (#4622), so no collapse may put a vertex outside the box of the mesh by more than a tenth of its diagonal; the edge gets
        // the best point on itself instead. This is asked of a collapse that would be done, not of each queued point: a point beside a flattish face is often far
        // away, never used, and right for the order of the queue
        bool too_far_outside(Vector3d p, Vector3d a, Vector3d b)
        {
            if (LimitOptimalPoint == false || (EnableInlineProjection && target != null))
                return false;
            // (the target of a constraint can have taken the ends of the edge out of the box: between them is never too far)
            AxisAlignedBox3d box = reachBox;
            box.Contain(a);
            box.Contain(b);
            return p.x < box.Min.x || p.y < box.Min.y || p.z < box.Min.z || p.x > box.Max.x || p.y > box.Max.y || p.z > box.Max.z;
        }

        // the box of the mesh before the reduction, larger by a tenth of its diagonal on each side
        private protected void set_reach_box()
        {
            if (ReachNothing) {
                reachBox = new AxisAlignedBox3d(mesh.CachedBounds.Center);
                return;
            }
            reachBox = mesh.CachedBounds;
            reachBox.Expand(0.1 * (reachBox.Diagonal * quadricScale).Length / quadricScale);
        }
        AxisAlignedBox3d reachBox = AxisAlignedBox3d.Infinite;
        /// <summary> (tests) the box that an optimal point must lie in holds only the two ends of its edge, so that many are too far outside </summary>
        internal bool ReachNothing;

        Vector3d project(Vector3d pos) {
            if (EnableInlineProjection && target != null) {
                return target.Project(pos);
            }
            return pos;
        }





		// update queue weight for each edge in vertex one-ring
		protected virtual void UpdateNeighbours(int vid) 
		{
			foreach (int eid in mesh.VtxEdgesFast(vid)) {
				Index2i nev = mesh.GetEdgeV(eid);
				QuadricError Q = edge_quadric(nev.a, nev.b);
				Vector3d opt = OptimalPoint(eid, ref Q, nev.a, nev.b);
				double err = evaluate(ref Q, opt);
                EdgeQuadrics[eid] = new QEdge(eid, ref Q, ref opt);
				if ( EdgeQueue.Contains(eid) ) {
					EdgeQueue.Update(eid, queue_priority(eid, err));
				} else {
					EdgeQueue.Insert(eid, queue_priority(eid, err));
				}
			}			
		}


		protected virtual void Reproject() {
			begin_project();
			if (target != null && ProjectionMode == TargetProjectionMode.AfterRefinement) {
				FullProjectionPass();
				DoDebugChecks();
			}
			end_project();			
		}
	}
}
