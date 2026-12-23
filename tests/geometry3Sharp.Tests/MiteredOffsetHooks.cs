using System;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    /// <summary> Public access to the internal diagnostic hooks of <see cref="MeshMiteredOffset"/> for tools that reference the test project (benchmarks/MeshMiteredOffsetThingi). </summary>
    public static class MiteredOffsetHooks
    {
        /// <summary> sets <c>VerifyHook</c>: called with the boolean's result, the input and the distance (work frame) just before the result distances are verified </summary>
        public static void SetVerifyHook(MeshMiteredOffset op, Action<DMesh3, DMesh3, double> hook) { op.VerifyHook = hook; }

        /// <summary> sets <c>CanonicalInputOrderEnabled</c> (#2764): the work mesh is renumbered by coordinates before anything is built </summary>
        public static void SetCanonicalInputOrder(MeshMiteredOffset op, bool enabled) { op.CanonicalInputOrderEnabled = enabled; }

        /// <summary> (probe of #2363) 0: no inner core </summary>
        public static void SetCoreFraction(MeshMiteredOffset op, double fraction) { op.CoreFraction = fraction; }
        public static void ProbeMode(int mode) { CoverProbe.Reset(); CoverProbe.Mode = mode; CoverProbe.Arrangement = 0; if (mode == 2) { CoverProbe.Points.Clear(); CoverProbe.Lines.Clear(); } }
        public static System.Collections.Generic.Dictionary<string, object> ProbeRows() { return CoverProbe.Rows(); }
        public static System.Collections.Generic.Dictionary<string, object> ProbePhases() { return new System.Collections.Generic.Dictionary<string, object>(CoverProbe.Phases); }
        public static string CoreState(MeshMiteredOffset op) { return $"culled={op.CoreCulled} fell={op.CoreFellBack} covers={op.UsedCoveredLines} pieces={op.BooleanPieces}"; }

        /// <summary> the number of corners the last Compute() cut back by tighter edge planes (#2363) </summary>
        public static int CutBackCornerCount(MeshMiteredOffset op) { return op.CutBackCornerCount; }

        /// <summary> sets the #2363 probe switches (process-wide, default off; for one-case-per-process tools): the wedge apex shift for a wedge with one shifted face, and the corner polyhedron clipped in the absolute frame </summary>
        public static void SetProbeSwitches(bool wedgeApexShift, bool cornerAbsoluteFrame)
        {
            MeshMiteredOffset.WedgeApexShiftConsistentEnabled = wedgeApexShift;
            MeshMiteredOffset.CornerAbsoluteFrameEnabled = cornerAbsoluteFrame;
        }
    }
}
