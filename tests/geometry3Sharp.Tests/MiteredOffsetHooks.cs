using System;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    /// <summary> Public access to the internal diagnostic hooks of <see cref="MeshMiteredOffset"/> for tools that reference the test project (benchmarks/MeshMiteredOffsetThingi). </summary>
    public static class MiteredOffsetHooks
    {
        public static void SetCore(double fraction, double min) { ExactMeshArrangement.Ora = fraction; ExactMeshArrangement.CoreMin = min; }
        public static long CoreNodes { get { return ExactMeshArrangement.CoreNodes; } }
        public static double CoreAreaCells { get { return ExactMeshArrangement.CoreAreaCells; } }

        /// <summary> sets <c>VerifyHook</c>: called with the boolean's result, the input and the distance (work frame) just before the result distances are verified </summary>
        public static void SetVerifyHook(MeshMiteredOffset op, Action<DMesh3, DMesh3, double> hook) { op.VerifyHook = hook; }

        /// <summary> sets <c>CanonicalInputOrderEnabled</c> (#2764): the work mesh is renumbered by coordinates before anything is built </summary>
        public static void SetCanonicalInputOrder(MeshMiteredOffset op, bool enabled) { op.CanonicalInputOrderEnabled = enabled; }

        /// <summary> sets <c>PolyhedraBuiltHook</c> (probe of #2363: may remove whole polyhedra before the exact boolean) </summary>
        public static void SetPolyhedraBuiltHook(MeshMiteredOffset op, Action<DMesh3, DMesh3, double> hook) { op.PolyhedraBuiltHook = hook; }

        /// <summary> sets <c>LeaveOutCoveredLines</c> (probe of #2363) </summary>
        public static void SetLeaveOutCoveredLines(MeshMiteredOffset op, bool on = true) { op.LeaveOutCoveredLines = on; }

        /// <summary> cover counters and phase times (ms) of the last tracked boolean </summary>
        public static Func<string> LastStats = () => "";
        public static string Timers() { return ExactMeshArrangement.Timers(); }

        /// <summary> the predicted pieces and segment crossings of the last boolean the offset created (also after an exception) </summary>
        public static Func<(long pieces, long crossings)> TrackArrangement(MeshMiteredOffset op)
        {
            ExactMeshBoolean last = null;
            op.BooleanCreatedHook = b => last = b;
            LastStats = () => {
                var a = last?.Arrangement;
                if (a == null) return "";
                var l = new System.Collections.Generic.List<string> { "cover_lines=" + a.CoverLines, "dropped=" + a.CoverLinesDropped, "cut=" + a.CoverLinesCut, "filtered=" + a.CoverFilterDropped, "culled=" + a.CoverCulled, "covers=" + a.CoverComponents, "notpos=" + a.CoversNotPositive, "near=" + a.CoversNearNegative, "mbn=" + a.CoversMayBeNegative, "ipairs=" + a.IntersectingPairs, "used=" + op.UsedCoveredLines, "k3=" + op.BoxOverlapsCubed.ToString("F0", System.Globalization.CultureInfo.InvariantCulture), "crossings=" + op.Crossings.ToString("F2", System.Globalization.CultureInfo.InvariantCulture), "deep_h3=" + op.DeepOverlapsCubed.ToString("E2", System.Globalization.CultureInfo.InvariantCulture), "deep_crossings=" + op.DeepCrossings.ToString("E2", System.Globalization.CultureInfo.InvariantCulture), "cells=" + a.CoverCells, "cell_dropped=" + a.CoverCellPairsDropped, "facets=" + a.UsedCoverFacets };
                foreach (var k in last.PhaseMilliseconds) { long ms = k.Key.EndsWith("_us") ? k.Value / 1000 : k.Value; if (ms >= 200) l.Add(k.Key.Replace("_us", "") + "=" + ms); }
                l.Add(ExactMeshBoolean.Census); return string.Join(" ", l);
            };
            return () => last?.Arrangement == null ? (0, 0) : (last.Arrangement.PredictedPieces, last.Arrangement.SegmentCrossings);
        }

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
