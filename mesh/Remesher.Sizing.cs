// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;

namespace g3
{
    public partial class Remesher
    {
        // the values of TargetEdgeLengthF that the sweeps of a pass share, by edge id. Only smoothing and projection move vertices, after the sweeps, so most
        // edges are asked for with the same midpoint again. The midpoint is part of the entry: an id can come back as another edge. The array stays for the
        // next pass; an entry counts only with the number of the current one
        EdgeSizing[] sweepSizing;
        int sizingPass;
        bool inSizingSweeps;                    // false outside a pass with SeparateSweeps

        // the field that shortestSizing and the entries of sizingPass belong to
        Func<Vector3d, double> sizingField;

        // no value of sizingField is below this in the sweeps (0: not known)
        double shortestSizing;

        /// <summary> (tests) the field is asked for every edge in every sweep, as before #3470: the same result, slower </summary>
        internal bool AskSizingForEveryEdge = false;

        void begin_sizing() { inSizingSweeps = true; start_sizing(); }

        void start_sizing()
        {
            ++sizingPass;
            sizingField = TargetEdgeLengthF;
            shortestSizing = gs.RemeshSizing.ShortestOf(sizingField);
            if (sizingField != null && sweepSizing == null)
                sweepSizing = new EdgeSizing[mesh.MaxEdgeID];
        }

        void end_sizing() { inSizingSweeps = false; sizingField = null; shortestSizing = 0; }

        struct EdgeSizing
        {
            public Vector3d Midpoint;
            public double Length;
            public int Pass;                    // (sizingPass starts at 1)
        }

        // the lengths for ProcessEdge: local_edge_lengths, but TargetEdgeLengthF (typically a nearest-triangle query) is asked only if its answer can change
        // what the current sweep does with the edge. The field only shortens the global lengths, so
        // - an edge that is not shorter than the global collapse length is not shorter than the local one,
        // - an edge longer than the global split length is longer than the local one,
        // - an edge that even the shortest length of the field does not split is not split,
        // - a flip needs a length only for flip_creates_feature_fold.
        // Otherwise the global lengths, which give the same decisions
        void edge_lengths(int edgeID, ref Vector3d vA, ref Vector3d vB, double lengthSqr, EdgeConstraint constraint, out double minLen, out double maxLen)
        {
            minLen = MinEdgeLength; maxLen = MaxEdgeLength;
            if (TargetEdgeLengthF == null)
                return;
            if (AskSizingForEveryEdge) {
                local_edge_lengths(ref vA, ref vB, out minLen, out maxLen);
                return;
            }
            if (inSizingSweeps && ReferenceEquals(sizingField, TargetEdgeLengthF) == false)
                start_sizing();                 // (another field since the last edge, eg set by a subclass)
            bool decides =
                (EnableCollapses && (sweepOperations & Operations.Collapse) != 0 && constraint.CanCollapse && lengthSqr < MinEdgeLength * MinEdgeLength)
                || (EnableSplits && (sweepOperations & Operations.Split) != 0 && constraint.CanSplit && !(lengthSqr > MaxEdgeLength * MaxEdgeLength)
                    && !(lengthSqr <= 1.33 * shortestSizing * 1.33 * shortestSizing))
                || (EnableFlips && (sweepOperations & Operations.Flip) != 0 && constraint.CanFlip && MinTriangleQuality > 0);
            if (decides == false)
                return;
            if (inSizingSweeps == false) {
                local_edge_lengths(ref vA, ref vB, out minLen, out maxLen);
                return;
            }
            if (edgeID >= sweepSizing.Length)
                Array.Resize(ref sweepSizing, Math.Max(edgeID + 1, 2 * sweepSizing.Length));
            Vector3d mid = 0.5 * (vA + vB);
            if (sweepSizing[edgeID].Pass != sizingPass || sweepSizing[edgeID].Midpoint != mid)
                sweepSizing[edgeID] = new EdgeSizing { Midpoint = mid, Length = TargetEdgeLengthF(mid), Pass = sizingPass };
            cap_by_field(sweepSizing[edgeID].Length, ref minLen, ref maxLen);
        }

        // t: a value of TargetEdgeLengthF (not above 0, infinite or NaN: no value, the global lengths)
        static void cap_by_field(double t, ref double minLen, ref double maxLen)
        {
            if (!(t > 0) || double.IsInfinity(t))
                return;
            minLen = Math.Min(minLen, 0.66 * t);
            maxLen = Math.Min(maxLen, 1.33 * t);
        }
    }
}
