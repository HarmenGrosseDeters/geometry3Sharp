using System;
using System.Collections.Generic;
using System.Collections;
using System.Diagnostics;

namespace g3 {
	public partial class Remesher
    {
        [Conditional("DEBUG")] 
        void RuntimeDebugCheck(int eid)
        {
            if (DebugEdges.Contains(eid))
                System.Diagnostics.Debugger.Break();
        }


        public bool ENABLE_DEBUG_CHECKS = false;
        protected virtual void DoDebugChecks()
        {
            if (ENABLE_DEBUG_CHECKS == false)
                return;

            DebugCheckVertexConstraints();

            // [RMS] keeping this for now, is useful in testing that we are preserving group boundaries
            //foreach ( int eid in mesh.EdgeIndices() ) {
            //    if (mesh.IsGroupBoundaryEdge(eid))
            //        if (constraints.GetEdgeConstraint(eid).CanFlip) {
            //            Util.gBreakToDebugger();
            //            throw new Exception("fuck");
            //        }
            //}
            //foreach ( int vid in mesh.VertexIndices() ) {
            //    if (mesh.IsGroupBoundaryVertex(vid))
            //        if (constraints.GetVertexConstraint(vid).Target == null)
            //            Util.gBreakToDebugger();
            //}
        }

        void DebugCheckVertexConstraints()
        {
            if (constraints == null)
                return;

            foreach ( KeyValuePair<int,VertexConstraint> vc in constraints.VertexConstraintsItr() ) {
                int vid = vc.Key;
                if (vc.Value.Target != null) {
                    Vector3d curpos = mesh.GetVertex(vid);
                    Vector3d projected = vc.Value.Target.Project(curpos, vid);
                    if (curpos.DistanceSquared(projected) > 0.0001f)
                        Util.gBreakToDebugger();
                }
            }
        }




        //
        // profiling functions, turn on ENABLE_PROFILING to see output in console
        // 
        int COUNT_SPLITS, COUNT_COLLAPSES, COUNT_FLIPS;
        Stopwatch AllOpsW, SmoothW, ProjectW, FlipW, SplitW, CollapseW;

        protected virtual void begin_pass() {
            // PROBE ONLY: the flip and the collapse floor switched separately
            ProbeFlipArea = ProbeFlip ? min_area_from_bounds(MinTriangleAreaRelative) : 0;
            MinCollapseTriangleArea = ProbeCollapse ? min_area_from_bounds(MinTriangleAreaRelative) : 0;
            if ( ENABLE_PROFILING ) {
                COUNT_SPLITS = COUNT_COLLAPSES = COUNT_FLIPS = 0;
                AllOpsW = new Stopwatch();
                SmoothW = new Stopwatch();
                ProjectW = new Stopwatch();
                FlipW = new Stopwatch();
                SplitW = new Stopwatch();
                CollapseW = new Stopwatch();
            }
        }

        protected virtual void end_pass() {
            if ( ENABLE_PROFILING ) {
                System.Console.WriteLine(string.Format(
                    "RemeshPass: T {0} V {1} splits {2} flips {3} collapses {4}", mesh.TriangleCount, mesh.VertexCount, COUNT_SPLITS, COUNT_FLIPS, COUNT_COLLAPSES
                    ));
                System.Console.WriteLine(string.Format(
                    "           Timing1:  ops {0} smooth {1} project {2}", Util.ToSecMilli(AllOpsW.Elapsed), Util.ToSecMilli(SmoothW.Elapsed), Util.ToSecMilli(ProjectW.Elapsed)
                    ));
                System.Console.WriteLine(string.Format(
                    "           Timing2:  collapse {0} flip {1} split {2}", Util.ToSecMilli(CollapseW.Elapsed), Util.ToSecMilli(FlipW.Elapsed), Util.ToSecMilli(SplitW.Elapsed)
                    ));
            }
        }

        protected virtual void begin_ops() {
            if ( ENABLE_PROFILING ) AllOpsW.Start();
        }
        protected virtual void end_ops() {
            if ( ENABLE_PROFILING ) AllOpsW.Stop();
        }
        protected virtual void begin_smooth() {
            if ( ENABLE_PROFILING ) SmoothW.Start();
        }
        protected virtual void end_smooth() {
            if ( ENABLE_PROFILING ) SmoothW.Stop();
        }
        protected virtual void begin_project() {
            if ( ENABLE_PROFILING ) ProjectW.Start();
        }
        protected virtual void end_project() {
            if ( ENABLE_PROFILING ) ProjectW.Stop();
        }

        protected virtual void begin_collapse() {
            if ( ENABLE_PROFILING ) CollapseW.Start();
        }
        protected virtual void end_collapse() {
            if ( ENABLE_PROFILING ) CollapseW.Stop();
        }
        protected virtual void begin_flip() {
            if ( ENABLE_PROFILING ) FlipW.Start();
        }
        protected virtual void end_flip() {
            if ( ENABLE_PROFILING ) FlipW.Stop();
        }
        protected virtual void begin_split() {
            if ( ENABLE_PROFILING ) SplitW.Start();
        }
        protected virtual void end_split() {
            if ( ENABLE_PROFILING ) SplitW.Stop();
        }
    }
}
