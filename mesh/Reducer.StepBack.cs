using System;
using System.Collections.Generic;

namespace g3
{
	public partial class Reducer
	{
        // A count that can't be reached (#4686). Many small parts keep their last triangles whatever is asked (a closed one 4, a net of bars most of what it has), so the queue goes on
        // with what is left, the large parts, until these are down to a few triangles too: a ground of 8,192 triangles became one. Nothing is gained by that, the count is
        // missed all the same, and the last few percent of the triangles are worth most of the shape. So a run that misses its count goes back to where the
        // shape began to go: before the first collapse with an error above StepBackError, but to no more than StepBackTriangles times the count it got down to

        /// <summary> the error (largestError, to the planes) that a run may reach if it misses its count, as a share of the diagonal of the mesh; 0: any, the old rule (tests) </summary>
        internal double StepBackError = 0.01;
        /// <summary> how many times the fewest triangles (or vertices) a run that misses its count may keep </summary>
        internal double StepBackTriangles = 1.25;

        // the mesh before the first collapse with a large error, and the collapses since then
        DMesh3 stepBackMesh;
        MeshConstraints stepBackConstraints;
        double stepBackEstimate, stepBackLimit = double.PositiveInfinity;     // (infinity: the rule is off)
        List<StepBackCollapse> stepBackLog;
        internal bool HoldsStepBackCopy { get { return stepBackMesh != null || stepBackLog != null; } }     // (tests)

        struct StepBackCollapse
        {
            public int Keep, Gone, Keep2, Gone2;    // (Keep2, Gone2: the twin edge of PairCoincidentVertices, or -1)
            public Vector3d Position;
            public double Estimate;     // largestError after it
        }

        void begin_step_back()
        {
            // (the box of the triangles: a vertex that none uses may lie anywhere. A distance limit holds the shape itself, and there a missed count is the usual end. A subclass may keep a state of its own per collapse)
            bool applies = (ReduceMode == TargetModes.TriangleCount || ReduceMode == TargetModes.VertexCount) && StepBackError > 0 && GetType() == typeof(Reducer)
                && !(MaxDeviation > 0) && !(SampleDeviation > 0) && ReplayLog == null;
            stepBackLimit = applies ? StepBackError * ((gs.MeshRepairMetrics.TriangleBounds(mesh).Diagonal * quadricScale).Length / quadricScale) : double.PositiveInfinity;
        }

        // just before a collapse, after all its checks: the errors asked here are the ones note_error finds after it (the queue's point is not always the one that is used)
        void hold_before_large_error(int eid, int keep, int gone, int keep2, int gone2, Vector3d position)
        {
            if (stepBackMesh != null || double.IsInfinity(stepBackLimit))
                return;
            bool large;
            if (keep2 < 0) {
                QuadricError q = EdgeQuadrics[eid].q;
                large = error_estimate(ref q, position) > stepBackLimit;
            } else {
                QuadricError q = new QuadricError(ref vertQuadrics[keep], ref vertQuadrics[gone]), q2 = new QuadricError(ref vertQuadrics[keep2], ref vertQuadrics[gone2]);
                large = error_estimate(ref q, position) > stepBackLimit || error_estimate(ref q2, position) > stepBackLimit;
            }
            if (large == false)
                return;
            stepBackMesh = new DMesh3(mesh);
            stepBackConstraints = constraints == null ? null : constraints.Copy();
            stepBackEstimate = largestError;
            stepBackLog = new List<StepBackCollapse>();
        }

        void log_for_step_back(int keep, int gone, int keep2, int gone2)
        {
            if (stepBackLog != null)
                stepBackLog.Add(new StepBackCollapse() { Keep = keep, Gone = gone, Keep2 = keep2, Gone2 = gone2, Position = mesh.GetVertex(keep), Estimate = largestError });
        }

        // after the last collapse
        void step_back_if_missed()
        {
            DMesh3 m = stepBackMesh;
            bool vertices = ReduceMode == TargetModes.VertexCount;
            int reached = vertices ? mesh.VertexCount : mesh.TriangleCount;
            if (m != null && reached > TargetCount) {
                double most = StepBackTriangles * reached;
                int applied = 0;
                while (applied < stepBackLog.Count && ((vertices ? m.VertexCount : m.TriangleCount) > most || stepBackLog[applied].Estimate <= stepBackLimit)) {
                    StepBackCollapse c = stepBackLog[applied++];
                    repeat_collapse(m, stepBackConstraints, c.Keep, c.Gone, c.Position);
                    if (c.Keep2 >= 0)
                        repeat_collapse(m, stepBackConstraints, c.Keep2, c.Gone2, c.Position);
                    stepBackEstimate = c.Estimate;
                }
                if (applied < stepBackLog.Count) {
                    if (collapseLog != null) {
                        int back = 0;
                        for (int i = applied; i < stepBackLog.Count; ++i)
                            back += stepBackLog[i].Keep2 >= 0 ? 2 : 1;
                        collapseLog.RemoveRange(collapseLog.Count - back, back);
                        collapsePositions.RemoveRange(collapsePositions.Count - back, back);
                    }
                    mesh.Copy(m);
                    if (constraints != null)
                        constraints.CopyFrom(stepBackConstraints);
                    largestError = stepBackEstimate;
                }
            }
        }

        // (also after a cancel: the copy must not stay for the next run)
        void end_step_back()
        {
            stepBackMesh = null; stepBackConstraints = null; stepBackLog = null;
            stepBackLimit = double.PositiveInfinity;
        }

        // a collapse that was done on the same mesh before, as at the end of CollapseEdge (no edge or vertex is added in a reduction, so the ids are the same)
        static void repeat_collapse(DMesh3 m, MeshConstraints cons, int keep, int gone, Vector3d position)
        {
            int eid = m.FindEdge(keep, gone);
            DMesh3.EdgeCollapseInfo info;
            if (m.CollapseEdge(keep, gone, out info) != MeshResult.Ok)
                throw new InvalidOperationException("Reducer: a collapse could not be repeated (internal error)");
            m.SetVertex(keep, position);
            if (cons == null)
                return;
            cons.ClearEdgeConstraint(eid);
            cons.ClearEdgeConstraint(info.eRemoved0);
            if (info.eRemoved1 != DMesh3.InvalidID)
                cons.ClearEdgeConstraint(info.eRemoved1);
            cons.ClearVertexConstraint(gone);
        }
	}
}
