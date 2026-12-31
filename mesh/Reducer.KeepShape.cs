using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary> What Reducer.KeepShape did in the last reduction (see Reducer.ShapeStatus) </summary>
    public enum ReducerShapeStatus
    {
        /// <summary> no check ran (see Reducer.KeepShape), or a cancel came before it ended </summary>
        NotChecked,
        /// <summary> the result has the shape of the input: this is the result without the check </summary>
        Kept,
        /// <summary> the first result had lost the shape; the input was reduced again with a limit on the distance, and that result has the shape.
        /// It has more triangles than asked for if the count is too small for the shape (Reducer.TargetReached) </summary>
        KeptByRepeat,
        /// <summary> the shape was lost with every limit that was tried; the result is the one that comes closest to it, which can be the one without the check </summary>
        Lost
    }

    public partial class Reducer
    {
        /// <summary>
        /// If true (default), ReduceToTriangleCount and ReduceToVertexCount keep the shape of the input before they keep to the count: the result is compared
        /// with the input, and if it is more than 2 % of the diagonal of its box away from it at a measured place, or if the volume of its closed parts together changed by
        /// more than 5 %, or that of one of them by more than 25 % (if it is solid and has at least a tenth of the size), the input is reduced again with a limit on the distance
        /// (as MaxDeviation) and on these volumes, down to the count or as far as the limits allow. So the result can have more triangles
        /// than asked for: TargetReached and ShapeStatus say so. A result that passes the check is the one without the check, bit for bit.
        /// False: the count comes first, whatever happens to the shape (eg for a game's level of detail with a fixed budget).
        /// The distance is measured at up to 6,000 points of each mesh, and then exactly, but on a large mesh that is given up after a fixed amount of work, so a small spot can be missed. Each reduction is compared with the mesh it starts from: a chain of
        /// them can move further than 2 %.
        /// Not checked (ShapeStatus = NotChecked): the other ReduceTo... functions, with MaxDeviation (the caller's own limit), with a projection target,
        /// of the Reducer or of a constraint (the shape is the target's then), a derived class, a mesh with a NaN or infinite coordinate, and one with an extent below 2^-300 or above 2^300.
        /// </summary>
        public bool KeepShape = true;

        /// <summary> what KeepShape did in the last reduction </summary>
        public ReducerShapeStatus ShapeStatus { get; private set; }

        /// <summary> the hint on the shape of the last result, or null (also if it was not checked) </summary>
        internal string ShapeWarning { get; private set; }

        // each try halves the limit: 2, 1, 0.5, 0.25 and 0.125 % of the diagonal
        const int KeepShapeTries = 5;

        // A repeat for a mesh with closed parts: how far their volume may change in all. Thin walls can lose most of it within a small distance, so a collapse that would go too far is refused,
        // and others, that cost nothing (eg on a flat face), go on. volumeSign, partOf: SimplifiedShape.VolumeSign, PartOf.
        // partLimit, partChange: the same for each part of partOf by itself; partNext, partChangeNext: the part and the change of the collapse that was looked at last
        // (only one: the vertices where parts touch are bowties, which stay in place, and seen from there the other part has no volume)
        double volumeLimit = double.PositiveInfinity, volumeChange, volumeChangeNext, volumeChangeAtStart;
        sbyte[] volumeSign;
        int[] partOf;
        double[] partLimit, partChange, partChangeAtStart;
        int partNext = -1;
        double partChangeNext;
        bool repeatsForShape;       // (MaxDeviation is then this class's own)

        bool collapse_changes_volume_too_far(int a, int b, Vector3d to)
        {
            // (seen from the new position the new triangles have no volume: the change is that of the old ones)
            double old = 0;
            partNext = -1;
            partChangeNext = 0;
            foreach (int tid in mesh.VtxTrianglesFast(a))
                old += volume_from(tid, to);
            foreach (int tid in mesh.VtxTrianglesFast(b)) {
                Index3i tv = mesh.GetTriangle(tid);
                if (tv.a != a && tv.b != a && tv.c != a)
                    old += volume_from(tid, to);
            }
            volumeChangeNext = volumeChange - old;
            if (partNext >= 0 && Math.Abs(partChange[partNext] + partChangeNext) > partLimit[partNext])
                return true;
            return Math.Abs(volumeChangeNext) > volumeLimit;
        }

        // after the collapse
        void add_volume_change()
        {
            volumeChange = volumeChangeNext;
            if (partNext >= 0)
                partChange[partNext] += partChangeNext;
        }

        double volume_from(int tid, Vector3d p)
        {
            int sign = volumeSign[tid];     // (a triangle keeps its id for life)
            if (sign == 0)
                return 0;
            Index3i tv = mesh.GetTriangle(tid);
            double volume = sign * (mesh.GetVertex(tv.a) - p).Dot((mesh.GetVertex(tv.b) - p).Cross(mesh.GetVertex(tv.c) - p)) / 6;
            if (partOf != null && volume != 0 && partOf[tid] >= 0) {
                partNext = partOf[tid];
                partChangeNext -= volume;
            }
            return volume;
        }

        bool keep_shape_applies()
        {
            return KeepShape && (ReduceMode == TargetModes.TriangleCount || ReduceMode == TargetModes.VertexCount) && GetType() == typeof(Reducer)
                && !(MaxDeviation > 0) && !(SampleDeviation > 0) && target == null && collapses_ask_a_target() == false && KeepClearOf == null
                && ReplayLog == null && LocalizedSelfIntersectionVertices == null && LocalizedDeviationVertices == null
                && NonFiniteVertices == 0 && size_can_be_cubed(gs.MeshRepairMetrics.TriangleBounds(mesh).MaxDim);
        }

        // (the volume)
        static bool size_can_be_cubed(double size) { return size >= pow2(-300) && size <= pow2(300); }

        void reduce_and_keep_shape()
        {
            var original = new DMesh3(mesh);
            MeshConstraints constraintsBefore = constraints == null ? null : constraints.Copy();
            reduce_once_checked(original, true);
            if (Cancelled())
                return;
            if (mesh.TriangleCount == original.TriangleCount) {
                ShapeStatus = ReducerShapeStatus.Kept;
                return;
            }
            var shape = new SimplifiedShape(original);
            string lost = shape.Lost(mesh, Cancelled, true, out double excess);
            if (Cancelled())
                return;
            if (lost == null) {
                ShapeStatus = ReducerShapeStatus.Kept;
                return;
            }

            // (best: the try that comes closest to the shape, in case none keeps it)
            HeldResult first = hold_result(), best = first;
            string bestLost = lost;
            bool? askedBefore = two_sided_asked;
            double deviationBefore = MaxDeviation;
            var referenceBefore = (deviationTarget, deviationBounds, reverseCoverage);
            repeatsForShape = true;
            two_sided_asked = null;
            MaxDeviation = 0;
            drop_deviation_reference();
            RepeatTries = 0;

            void repeat(DMesh3 start, double limit, double errorAtStart)
            {
                mesh.Copy(start);
                if (constraints != null)
                    constraints.CopyFrom(constraintsBefore);
                drop_deviation_reference();
                MaxDeviation = RepeatLimit = limit;
                reduce_once_checked(start, false);
                largestError += errorAtStart;
                RepeatPartChange = partChange;
                if (Cancelled())
                    return;
                lost = shape.Lost(mesh, Cancelled, true, out double excessNow);
                if (lost != null && excessNow < excess) {
                    excess = excessNow;
                    best = hold_result();
                    bestLost = lost;
                }
            }

            StageProgressReporter stages = CreateProgressReporter();
            if (stages != null)
                stages.BeginStage("repeat to keep the shape", 0);
            try {
                // (a twin edge is collapsed together with its edge, which the sum doesn't see: there only the smaller limits help)
                if ((shape.Volume > 0 || shape.PartOf != null) && PairCoincidentVertices == false) {
                    // (a little less than what counts as lost: the sums are rounded)
                    volumeLimit = shape.Volume > 0 ? (1 - 1e-9) * SimplifiedShape.WarnVolumeAbove * shape.Volume : double.MaxValue;
                    volumeSign = shape.VolumeSign;
                    partOf = shape.PartOf;
                    partLimit = shape.PartVolume;
                    for (int i = 0; i < partLimit.Length; ++i)
                        partLimit[i] *= (1 - 1e-9) * SimplifiedShape.WarnPartVolumeAbove;
                    partChangeAtStart = new double[partLimit.Length];
                }
                RepeatStartTriangles = original.TriangleCount;
                // Only the volume is gone: its guard alone may do. It costs next to nothing, the limit on the distance many times the reduction
                if (VolumeGuardAlone && volumeSign != null && shape.FarAway == false)
                    repeat(original, 0, 0);
                if (lost != null && Cancelled() == false) {
                    double near = 0, errorAtStart = 0, guard = volumeLimit;
                    // (the way to the start is without limits)
                    volumeLimit = double.PositiveInfinity;
                    DMesh3 start = head_start(original, ref constraintsBefore, shape, ref near, ref errorAtStart);
                    volumeLimit = guard;
                    RepeatStartTriangles = start.TriangleCount;
                    if (start != original && volumeSign != null) {
                        volumeChangeAtStart = SimplifiedShape.VolumeOfParts(start) - shape.Volume;
                        double[] volumes = shape.PartVolume;
                        partChangeAtStart = shape.PartChanges(start);
                        for (int i = 0; i < volumes.Length; ++i)
                            partChangeAtStart[i] *= volumes[i];
                    }
                    double limit = SimplifiedShape.WarnAbove * shape.Diagonal - near;
                    for (int i = 0; i < KeepShapeTries && lost != null && Cancelled() == false; ++i, limit *= 0.5) {
                        repeat(start, limit, errorAtStart);
                        RepeatTries = i + 1;
                    }
                }
            } finally {
                repeatsForShape = false;
                volumeLimit = double.PositiveInfinity;
                volumeChangeAtStart = 0;
                volumeSign = null;
                partOf = null;
                partLimit = partChange = partChangeAtStart = null;
                MaxDeviation = deviationBefore;
                two_sided_asked = askedBefore;
                (deviationTarget, deviationBounds, reverseCoverage) = referenceBefore;
            }
            if (Cancelled()) {
                // (a half-done repeat is worth less than the finished first run)
                restore_result(first);
                return;
            }
            if (lost != null) {
                restore_result(best);
                lost = bestLost;
            }
            ShapeStatus = lost == null ? ReducerShapeStatus.KeptByRepeat : ReducerShapeStatus.Lost;
            ShapeWarning = lost ?? (count_reached() ? null
                : "The count is too small for the shape of the mesh: it was kept instead, with more triangles than asked for (KeepShape = false keeps to the count).");
        }

        // The limit on the distance costs far more per collapse than the rest (#4171: a minute for 750,000 triangles). The first collapses of a large mesh are nowhere near it, so they
        // are done without: down to half of the triangles, and on in halves to HeadStartTriangles or twice the count, as long as the mesh stays close to the input
        internal int HeadStartTriangles = 50000;     // (tests)
        internal bool VolumeGuardAlone = true;       // (tests)
        // (tests) of the last repeat: the triangles it began with, how many limits on the distance were tried, and the last of them (0: the guard for the volume did)
        internal int RepeatStartTriangles { get; private set; }
        internal int RepeatTries { get; private set; }
        internal double RepeatLimit { get; private set; }
        internal double[] RepeatPartChange { get; private set; }     // (the sums that the last repeat kept, one per part of SimplifiedShape.PartOf)

        // the mesh a repeat starts from: original itself, or a copy of the caller's mesh, reduced (startConstraints: the constraints on it); near: its distance from original;
        // error: the error estimate of the way there
        DMesh3 head_start(DMesh3 original, ref MeshConstraints startConstraints, SimplifiedShape shape, ref double near, ref double error)
        {
            DMesh3 start = original;
            // (the log is that of one run on the caller's mesh)
            if (RecordCollapseLog)
                return start;
            bool vertices = ReduceMode == TargetModes.VertexCount;
            int asked = TargetCount;
            long least = Math.Max(vertices ? HeadStartTriangles / 2 : HeadStartTriangles, 2L * asked);
            for (long count = (vertices ? original.VertexCount : original.TriangleCount) / 2; count >= least; count = count / 2 < least && count > least ? least : count / 2) {
                mesh.Copy(start);
                if (constraints != null)
                    constraints.CopyFrom(startConstraints);
                TargetCount = (int)count;
                try {
                    reduce_once_checked(start, false);
                } finally {
                    TargetCount = asked;
                }
                if (Cancelled())
                    break;
                double nearNow = shape.DistanceTo(mesh, Cancelled);
                if (nearNow > 0.25 * SimplifiedShape.WarnAbove * shape.Diagonal
                    || shape.VolumeExcess(mesh) > 0.25)
                    break;
                near = nearNow;
                error += largestError;
                start = new DMesh3(mesh);
                startConstraints = constraints == null ? null : constraints.Copy();
            }
            return start;
        }

        // one reduction with the check for self-intersections, if that applies. start: a copy of the mesh, only read; null: made here if needed
        void reduce_once_checked(DMesh3 start, bool report)
        {
            CheckStatus = ReducerCheckStatus.NotChecked;
            CrossingPairsLeft = 0;
            if (check_applies())
                reduce_and_check(start ?? new DMesh3(mesh), report);
            else
                reduce_once(report);
        }

        bool count_reached()
        {
            return ReduceMode == TargetModes.TriangleCount ? mesh.TriangleCount <= TargetCount : ReduceMode != TargetModes.VertexCount || mesh.VertexCount <= TargetCount;
        }

        // a finished result, to come back to if a repeat is cancelled
        struct HeldResult
        {
            public DMesh3 Mesh;
            public MeshConstraints Constraints;
            public List<Index2i> Log;
            public List<Vector3d> Positions;
            public double Error;
            public ReducerCheckStatus Check;
            public int Pairs;
        }

        HeldResult hold_result()
        {
            return new HeldResult() {
                Mesh = new DMesh3(mesh), Constraints = constraints == null ? null : constraints.Copy(),
                Log = collapseLog, Positions = collapsePositions, Error = largestError, Check = CheckStatus, Pairs = CrossingPairsLeft
            };
        }

        void restore_result(HeldResult r)
        {
            mesh.Copy(r.Mesh);
            if (constraints != null)
                constraints.CopyFrom(r.Constraints);
            collapseLog = r.Log;
            collapsePositions = r.Positions;
            largestError = r.Error;
            CheckStatus = r.Check;
            CrossingPairsLeft = r.Pairs;
        }
    }
}
