// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading;

namespace g3
{
    /// <summary> Result status of <see cref="ExactMeshSweptVolume"/>. </summary>
    public enum SweepStatus
    {
        /// <summary> Compute has not been called yet. </summary>
        NotComputed = 0,
        /// <summary> Sweep succeeded and <see cref="ExactMeshSweptVolume.Result"/> is set. </summary>
        Success = 1,
        /// <summary> Null/empty tool or waypoints, all-degenerate tool, non-finite coordinates, or extent outside [2^-900, 2^900]. </summary>
        InvalidInput = 2,
        /// <summary> Tool mesh is open (not winding-closed) or has inconsistently oriented faces. </summary>
        NotClosed = 3,
        /// <summary> Tool mesh contains an inside-out closed shell (negative winding) or its orientation ray could not decide. </summary>
        InsideOut = 4,
        /// <summary> Invalid option value (negative MaxPieces, MaxCycleEntries, or BatchSegments, or RepairRetryOrders outside 0..3). </summary>
        InvalidParameters = 5,
        /// <summary> Exact arrangement exceeded <see cref="ExactMeshSweptVolume.MaxPieces"/> or cycle construction exceeded <see cref="ExactMeshSweptVolume.MaxCycleEntries"/>. </summary>
        BudgetExceeded = 6,
        /// <summary> Exact boolean, strict SafeRounding, or world-coordinate cleanliness verification failed. </summary>
        Failed = 7,
        /// <summary> Cancelled via <see cref="ExactMeshSweptVolume.Cancellation"/>. </summary>
        Cancelled = 8
    }

    /// <summary>
    /// Exact polyhedral translational swept volume of a closed, outward-oriented triangle mesh along a piecewise-linear
    /// polyline (<c>M ⊕ polyline</c>), evaluated via an exact positive 2-cycle with bit-exact shared-wall and cross-step
    /// cap cancellation followed by <see cref="ExactMeshBoolean"/> (<c>w &gt; 0</c>).
    /// </summary>
    /// <remarks>
    /// Design specification and proof: <c>docs/internal/design/SWEPT_VOLUME.md</c>.
    /// Unlike outer-boundary flood fill or implicit grid continuation, the winding-number 2-cycle resolves arbitrary
    /// self-intersections, preserves sharp planar faces and creases, and retains all internal voids (both closed-loop
    /// through-holes and internal cavities of hollow tools).
    /// With <see cref="Poses"/> the tool also turns. That sweep is not exact: it contains the true one, apart from <see cref="MaxRoundingDrift"/>, and is larger by at most
    /// <see cref="MaxExcess"/> (<c>docs/algorithms/SWEPT_VOLUME_ALGORITHM.md</c>).
    /// A result that touches itself in a corner or an edge is still <see cref="SweepStatus.Success"/>, with <see cref="RoundingClean"/> true: read <see cref="Contacts"/>.
    /// </remarks>
    public partial class ExactMeshSweptVolume
    {
        /// <summary> Closed, consistently outward-oriented tool mesh (never modified). </summary>
        public DMesh3 Tool;

        /// <summary> Ordered translation waypoints defining the piecewise-linear sweep path. </summary>
        public IReadOnlyList<Vector3d> Waypoints;

        /// <summary>
        /// Experimental. Ordered positions of a tool that also turns; if set, it is used instead of <see cref="Waypoints"/>. A pose maps a point v of the tool to
        /// <c>pose.FromFrameP(v)</c>. Between two poses the tool moves on a screw motion: it turns about one axis the short way, and moves along it, both at constant speed. Two poses
        /// that differ by a half turn are refused, so a full turn needs at least three steps, for example four poses 120 degrees apart. Poses that all have the same rotation give the
        /// exact sweep of <see cref="Waypoints"/>. A result that touches itself in single corners is a success too: <see cref="Contacts"/> is then above 0.
        /// </summary>
        public IReadOnlyList<Frame3d> Poses;

        /// <summary>
        /// Experimental. How far the hulls of a turning sweep may reach beyond the true one (rounding comes on top, <see cref="MaxExcess"/> has both), as a share of the diagonal of the tool's bounding box (default 0.01; from 1e-6 to 1). Half of
        /// it takes about twice the pieces. The result is never smaller than the true sweep, apart from <see cref="MaxRoundingDrift"/>.
        /// </summary>
        public double Tolerance = 0.01;

        /// <summary> Enable strict <see cref="ExactMeshBoolean.SafeRounding"/> and cleanliness verification (default true). </summary>
        public bool SafeRounding = true;

        /// <summary> Remove redundant coplanar interior and collinear edge vertices via <see cref="ExactPlanarSimplify"/> (default true). </summary>
        public bool SimplifyFlatRegions = true;

        /// <summary>
        /// Tag output triangles with source segment group ids (<c>0</c> for the start pose, <c>k + 1</c> for segment <c>k</c>).
        /// </summary>
        public bool TrackSegmentGroups = false;

        /// <summary>
        /// Optional arrangement piece budget forwarded per <see cref="ExactMeshBoolean"/> call (0 = unlimited). In batched
        /// mode each chunk and merge call receives this limit independently; <see cref="BuildExactSweepCycle"/> applies it
        /// only to the tool pre-check and self-overlap resolve calls.
        /// </summary>
        public long MaxPieces = 0;

        /// <summary>
        /// Optional upper bound on raw triangle entries of a single sweep 2-cycle before cancellation: one per tool triangle, eight per front triangle and segment
        /// (0 = unlimited). When exceeded, <see cref="Compute"/>, <see cref="BuildExactSweepCycle"/>, and
        /// <see cref="ToExactMesh"/> fail with <see cref="SweepStatus.BudgetExceeded"/> without allocating further cycle storage.
        /// </summary>
        public long MaxCycleEntries = 0;

        /// <summary>
        /// Segment count threshold for chunked balanced-tree evaluation (default 16). Set to 0 to force a single exact
        /// arrangement over the entire cancelled 2-cycle.
        /// </summary>
        public int BatchSegments = 16;

        /// <summary>
        /// Forwarded to <see cref="ExactMeshBoolean.RoundingRetryOrders"/> (0..3, default 0).
        /// </summary>
        public int RepairRetryOrders = 0;

        /// <summary> Optional cancellation token checked between construction, cancellation, and boolean stages. </summary>
        public CancellationToken Cancellation = CancellationToken.None;

        /// <summary> Optional progress receiver notified per sweep stage. </summary>
        public IProgress<OperationProgress> Progress;

        /// <summary> Test seam invoked with each <see cref="ExactMeshBoolean"/> instance before <c>Compute()</c> runs. </summary>
        internal Action<ExactMeshBoolean> BooleanCreatedHook;
        /// <summary>
        /// Replace the overlapping coplanar walls and caps of a sweep along the axes by one triangulation per plane (normal to an axis or along one) before the union (<see cref="ExactMeshPlaneNet"/>).
        /// The same solid with other triangles. Off with TrackSegmentGroups, whose groups need the walls apart
        /// </summary>
        internal bool MergePlanes = true;
        internal ExactMeshPlaneNet LastPlaneNet;

        /// <summary> Result status of the most recent <see cref="Compute"/> call. </summary>
        public SweepStatus Status { get; private set; }

        /// <summary> Failure description from the most recent <see cref="Compute"/> call, or null on success. </summary>
        public string Error { get; private set; }

        /// <summary> Output swept volume mesh from the most recent <see cref="Compute"/> call, or null on failure. </summary>
        public DMesh3 Result { get; private set; }

        /// <summary> Number of non-zero segments after deduplicating consecutive identical waypoints. </summary>
        public int SegmentCount { get; private set; }

        /// <summary> Number of positions where two or more result vertices share exact coordinates (touching contacts). </summary>
        public int Contacts { get; private set; }

        /// <summary> Number of opposite-oriented triangle pairs cancelled algebraically before entering the exact arrangement. </summary>
        public int CancelledTrianglePairs { get; private set; }

        /// <summary> True when <see cref="SafeRounding"/> ran and every cleanliness check passed (allowing pure touching contacts). </summary>
        public bool RoundingClean { get; private set; }

        /// <summary> True when the most recent <see cref="Compute"/> used the chunked balanced merge tree. </summary>
        public bool UsedBatchedTree { get; private set; }

        /// <summary>
        /// Experimental. Bound on the distance of any point of <see cref="Result"/> from the true sweep, in the units of the tool: with poses that turn, <see cref="Tolerance"/> times the
        /// diagonal of the tool or less, plus <see cref="MaxRoundingDrift"/>; otherwise <see cref="MaxRoundingDrift"/>. Compare this number with a clearance, not the tolerance.
        /// </summary>
        public double MaxExcess { get; private set; }

        /// <summary>
        /// Experimental. Upper bound on how far rounding and the clean-up after it moved the surface, in the units of the tool. A part of the true sweep can stick out of
        /// <see cref="Result"/> by at most this much. It is the sum of the largest moves of all unions that follow one another, so it grows with the length of the way, and on a way of
        /// hundreds of tool sizes it can reach the size of the tolerance. It is no estimate of the real error, which is usually far smaller.
        /// </summary>
        public double MaxRoundingDrift { get; private set; }

        /// <summary> Experimental. Number of convex pieces that a turning sweep was put together from. </summary>
        public int HullCount { get; private set; }

        /// <summary> Creates an empty instance; assign <see cref="Tool"/> and <see cref="Waypoints"/> before calling <see cref="Compute"/>. </summary>
        public ExactMeshSweptVolume()
        {
        }

        /// <summary> Creates a single-segment translational sweep from the origin by <paramref name="translation"/>. </summary>
        /// <param name="tool">Closed, outward-oriented tool mesh.</param>
        /// <param name="translation">Translation vector.</param>
        public ExactMeshSweptVolume(DMesh3 tool, Vector3d translation)
        {
            Tool = tool;
            Waypoints = new Vector3d[] { Vector3d.Zero, translation };
        }

        /// <summary> Creates a piecewise-linear translational sweep along <paramref name="waypoints"/>. </summary>
        /// <param name="tool">Closed, outward-oriented tool mesh.</param>
        /// <param name="waypoints">Ordered path waypoints (consecutive duplicates are ignored).</param>
        public ExactMeshSweptVolume(DMesh3 tool, IReadOnlyList<Vector3d> waypoints)
        {
            Tool = tool;
            Waypoints = waypoints;
        }

        /// <summary> Experimental. Creates the sweep of a tool that moves and turns through <paramref name="poses"/> (see <see cref="Poses"/>). </summary>
        /// <param name="tool">Closed, outward-oriented tool mesh.</param>
        /// <param name="poses">Ordered positions of the tool; equal neighbours are ignored.</param>
        public ExactMeshSweptVolume(DMesh3 tool, IReadOnlyList<Frame3d> poses)
        {
            Tool = tool;
            Poses = poses;
        }

        /// <summary>
        /// Computes the swept volume. Resets all output properties on entry, so the instance can be
        /// reused across calls (including after a failed or cancelled call).
        /// </summary>
        /// <returns>True iff <see cref="Status"/> is <see cref="SweepStatus.Success"/>.</returns>
        public bool Compute()
        {
            return compute_internal();
        }

        /// <summary>
        /// Builds the unrounded, winding-closed 2-cycle <see cref="DMesh3"/> in world coordinates representing the exact
        /// translational swept volume (<c>w(x) &gt; 0</c> iff <c>x</c> lies inside the sweep). Pass it directly as a tool
        /// to <see cref="ExactMeshBoolean"/> (for example a CNC or dig-engine Difference) to avoid intermediate rounding.
        /// </summary>
        /// <param name="status">Status of validation and cycle construction.</param>
        /// <param name="error">Error description on failure, or null on success.</param>
        /// <returns>The closed 2-cycle mesh in world coordinates, or null on failure.</returns>
        public DMesh3 BuildExactSweepCycle(out SweepStatus status, out string error)
        {
            return build_exact_sweep_cycle_internal(out status, out error);
        }

        /// <summary>
        /// Wraps <see cref="BuildExactSweepCycle"/> in a lazy <see cref="ExactMesh"/> so callers can evaluate expressions
        /// such as <c>workpiece.Difference(swept).Round()</c> in a single exact arrangement with one final rounding.
        /// </summary>
        /// <param name="status">Status of validation and cycle construction.</param>
        /// <param name="error">Error description on failure, or null on success.</param>
        /// <returns>An <see cref="ExactMesh"/> wrapping the closed world-space 2-cycle, or null on failure.</returns>
        public ExactMesh ToExactMesh(out SweepStatus status, out string error)
        {
            DMesh3 cycle = build_exact_sweep_cycle_internal(out status, out error);
            if (cycle == null)
                return null;
            return ExactMesh.FromDMesh(cycle);
        }
    }
}
