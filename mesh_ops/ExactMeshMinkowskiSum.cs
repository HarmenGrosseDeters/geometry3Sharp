// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using System.Threading;
using ExactInt3 = g3.ConvexHull3.ExactInt3;

namespace g3
{
    /// <summary>
    /// Exact 3D Minkowski sum <c>A ⊕ B = { a + b : a ∈ A, b ∈ B }</c> for closed, outward-oriented polyhedra
    /// (see <c>docs/internal/design/EXACT_MINKOWSKI_SUM.md</c>, issue #3077).
    ///
    /// Two exact execution paths are supported (additive API; no existing defaults are changed):
    /// <list type="bullet">
    /// <item><description><see cref="ExecutionPaths.ConvexConvex"/>: both operands are convex. Sums extreme
    /// vertices on a common exact <c>2^eMin</c> integer grid, runs <see cref="ConvexHull3.ComputeExactGrid"/> with exact coplanar facet
    /// merging and canonical fan triangulation, and computes exact pre-rounding volume directly from the exact
    /// integer hull.</description></item>
    /// <item><description><see cref="ExecutionPaths.BoundaryPatchSweep"/>: one operand is convex (<c>C</c>) and
    /// the other is a general closed solid (<c>G</c>; swapped automatically by commutativity). Partitions
    /// <c>∂G</c> into maximal exact coplanar convex patches and evaluates the Rossignac–Requicha identity
    /// <c>G ⊕ C = (G + b0) ∪ ⋃(p_k ⊕ C)</c> using <see cref="ExactMeshBoolean"/>.</description></item>
    /// </list>
    ///
    /// Pre-rounding exact rational volume (<see cref="ExactVolume"/>,
    /// <see cref="ExactVolumeNumerator"/>/<see cref="ExactVolumeDenominator"/>) is reported separately from
    /// post-rounding mesh volume (<see cref="RoundedVolume"/>,
    /// <see cref="RoundedVolumeNumerator"/>/<see cref="RoundedVolumeDenominator"/>), because
    /// <see cref="SafeRounding"/> edits the rounded mesh.
    ///
    /// Exact arithmetic is deterministic (serial, no floating-point filter assumptions outside IEEE-754 exact
    /// 53-bit integers) and scales bit-for-bit under exact <c>2^k</c> scaling of both inputs.
    /// Implemented from published papers only (no GPL/LGPL code read; <c>docs/sources/exact-arithmetic-and-booleans.md</c>).
    /// </summary>
    public sealed partial class ExactMeshMinkowskiSum
    {
        /// <summary>Result status returned by <see cref="Compute()"/>.</summary>
        public enum MinkowskiStatus
        {
            /// <summary><see cref="Compute()"/> has not been called yet.</summary>
            NotComputed = 0,
            /// <summary><see cref="Result"/> contains the computed Minkowski sum.</summary>
            Success = 1,
            /// <summary>Null mesh, zero triangles, non-finite vertex coordinate, or zero-volume degenerate input.</summary>
            InvalidInput = 2,
            /// <summary>At least one operand is not closed modulo 2 (contains boundary edges).</summary>
            OpenInput = 3,
            /// <summary>At least one operand is closed modulo 2 but has inconsistent or inverted (negative-volume) orientation.</summary>
            InconsistentOrientation = 4,
            /// <summary>Neither operand is convex; general non-convex ⊕ non-convex is outside this module's scope.</summary>
            NonConvexOperands = 5,
            /// <summary>With <see cref="StrictRounding"/> enabled, rounding repair could not leave a clean mesh within bound.</summary>
            RoundingNotClean = 6,
            /// <summary>A configured work limit (<see cref="MaxConvexPointPairs"/>, <see cref="MaxPatchHulls"/>, or <see cref="MaxArrangementPieces"/>) was exceeded.</summary>
            BudgetExceeded = 7,
            /// <summary><see cref="Cancellation"/> was triggered before completion.</summary>
            Cancelled = 8
        }

        /// <summary>Strategy used to unite patch hulls in <see cref="ExecutionPaths.BoundaryPatchSweep"/>.</summary>
        public enum UnionModes
        {
            /// <summary>Selects <see cref="SingleArrangement"/> for small patch counts and follows benchmarked threshold otherwise.</summary>
            Auto = 0,
            /// <summary>One 2-mesh <see cref="ExactMeshBoolean"/> union of <c>G + b0</c> with all patch hulls concatenated.</summary>
            SingleArrangement = 1,
            /// <summary>Balanced Morton-sorted union tree over patch hulls, followed by one root union with <c>G + b0</c>.</summary>
            HierarchicalTree = 2
        }

        /// <summary>Exact path executed by the last <see cref="Compute()"/> call.</summary>
        public enum ExecutionPaths
        {
            /// <summary>No path executed yet (or validation failed before dispatch).</summary>
            None = 0,
            /// <summary>Exact integer-grid convex hull of extreme vertex sums.</summary>
            ConvexConvex = 1,
            /// <summary>Coplanar convex patch sweep united via <see cref="ExactMeshBoolean"/>.</summary>
            BoundaryPatchSweep = 2
        }

        /// <summary>First operand mesh (closed, outward-oriented).</summary>
        public DMesh3 MeshA;
        /// <summary>Second operand mesh (closed, outward-oriented).</summary>
        public DMesh3 MeshB;
        /// <summary>
        /// solid parts that MeshA or MeshB store with both sides of every triangle (files made for renderers have them, #3729) cancel to nothing in the winding number. true (default): the operation uses a copy
        /// with the side that faces out of each such part, as SolidBooleanPipeline.DoubledPartsMode does. false: the mesh as given
        /// </summary>
        public bool ReadOneSide = true;
        /// <summary>
        /// a closed part of MeshA or MeshB that is inside out beside the others is no solid by the winding number, but its walls would be swept: the sum had a hollow box there (#3930). true (default):
        /// the operation uses a copy with each such part turned, if every one of the operand is clear, as SolidBooleanPipeline does (the walls of hollow spaces stay). false: the mesh as given. If such
        /// a part stays, and the sum has a hollow in it, the sum is refused with <see cref="MinkowskiStatus.InconsistentOrientation"/>
        /// </summary>
        public bool TurnInsideOutParts = true;

        /// <summary>Run exact-predicate rounding repair (<see cref="MeshRoundingRepair"/>) when rounding introduces defects.</summary>
        public bool SafeRounding = true;
        /// <summary>Fail with <see cref="MinkowskiStatus.RoundingNotClean"/> if rounding repair cannot produce a clean mesh within <see cref="RoundingMaxDisplacement"/>.</summary>
        public bool StrictRounding = false;
        /// <summary>Relative drift bound forwarded to <see cref="MeshRoundingRepair.MaxDisplacement"/> and <see cref="ExactMeshBoolean.RoundingMaxDisplacement"/>.</summary>
        public double RoundingMaxDisplacement = 1e-5;
        /// <summary>Union strategy for <see cref="ExecutionPaths.BoundaryPatchSweep"/>.</summary>
        public UnionModes UnionMode = UnionModes.Auto;
        /// <summary>Batch size (clamped to at least 2) for <see cref="UnionModes.HierarchicalTree"/>.</summary>
        public int TreeGroupSize = 4;
        /// <summary>Maximum patch count for <see cref="UnionModes.SingleArrangement"/> when <see cref="UnionMode"/> is <see cref="UnionModes.Auto"/>.</summary>
        public int SingleArrangementPatchLimit = 32;
        /// <summary>Maximum exact vertex-sum pairs evaluated on a single convex hull (returns <see cref="MinkowskiStatus.BudgetExceeded"/> if exceeded).</summary>
        public int MaxConvexPointPairs = 2000000;
        /// <summary>Maximum coplanar convex patches allowed in <see cref="ExecutionPaths.BoundaryPatchSweep"/> (returns <see cref="MinkowskiStatus.BudgetExceeded"/> if exceeded). Note: patch count alone does not bound union time (<c>r = 0.793</c>); use <see cref="MaxArrangementPieces"/> for deterministic union work bounds and <see cref="Cancellation"/> for wall-clock limits.</summary>
        public int MaxPatchHulls = 6000;
        /// <summary>Cumulative arrangement-piece <b>work budget</b> across all <see cref="ExactMeshBoolean"/> union calls in <see cref="ExecutionPaths.BoundaryPatchSweep"/> (<c>0</c> = unlimited; enables <see cref="ExactMeshBoolean.EnableEarlyPieceBudgetCheck"/>). Defaults to 4,000,000, about twice the largest number that any of 20 random Thingi10K models with two small convex tools needed (1.9 million; at most 9.8 s and 1.3 GB). In parallel tree levels, workers share a read-only level-wide snapshot of remaining pieces before canonical reduction (so up to <c>B × remaining</c> in-flight work may run before reduction refuses, preserving deterministic status and piece counts on both success and failure paths). This is a deterministic work budget, <b>not</b> a 20 s wall-clock time bound: the cost per piece varies several times over, and a sum just below the limits takes up to about 30 s on 4 cores and over 2 GB of memory. Set a lower limit where that is too much. Pass <see cref="Cancellation"/> for strict wall-clock limits.</summary>
        public long MaxArrangementPieces = 4000000;
        /// <summary>Cancellation token checked between exact phases and inside hull/union loops.</summary>
        public CancellationToken Cancellation = default(CancellationToken);

        /// <summary>Optional progress receiver notified per Minkowski sum stage.</summary>
        public IProgress<OperationProgress> Progress;

        internal StageProgressReporter activeProgress;

        /// <summary> the parts of MeshA that are stored with both sides, or null if there are none. With UnclearSides look at the result: a solid may be missing in it; with NestedParts a hollow space may be filled </summary>
        public gs.SolidBooleanDoubledInput DoubledInputA { get; private set; }
        /// <summary> the parts of MeshB that are stored with both sides, or null if there are none. With UnclearSides look at the result: a solid may be missing in it; with NestedParts a hollow space may be filled </summary>
        public gs.SolidBooleanDoubledInput DoubledInputB { get; private set; }
        /// <summary> the parts of MeshA that <see cref="TurnInsideOutParts"/> turned, or that it left because one is not clear; null if there are none </summary>
        public gs.SolidBooleanTurnedInput TurnedInputA { get; private set; }
        /// <summary> the parts of MeshB that <see cref="TurnInsideOutParts"/> turned, or that it left because one is not clear; null if there are none </summary>
        public gs.SolidBooleanTurnedInput TurnedInputB { get; private set; }
        /// <summary>Computed rounded Minkowski sum mesh, or <c>null</c> on failure.</summary>
        public DMesh3 Result { get; private set; }
        /// <summary>Status of the last <see cref="Compute()"/> call.</summary>
        public MinkowskiStatus Status { get; private set; } = MinkowskiStatus.NotComputed;
        /// <summary>Diagnostic message when <see cref="Status"/> is not <see cref="MinkowskiStatus.Success"/>.</summary>
        public string Error { get; private set; }
        /// <summary>Execution path taken by the last <see cref="Compute()"/> call.</summary>
        public ExecutionPaths ExecutionPath { get; private set; }
        /// <summary>True when the output mesh passed rounding cleanliness checks (no repair defects left).</summary>
        public bool RoundingClean { get; private set; }
        /// <summary>True when every vertex passed to the final union (or Path 1 hull) matched its exact integer coordinate with zero rounding error.</summary>
        public bool ExactInputsToUnion { get; private set; }
        /// <summary>True when <see cref="ExactVolume"/> represents the exact unrounded Minkowski sum with no intermediate rounding step.</summary>
        public bool HasSingleExactVolume { get; private set; }
        /// <summary>Maximum coordinate rounding error (in world units) when converting exact summed integer coordinates to IEEE-754 doubles before union/output.</summary>
        public double MaxInputSumRoundingError { get; private set; }
        /// <summary>Maximum vertex drift introduced by <see cref="MeshRoundingRepair"/> (zero if no repair edits ran).</summary>
        public double MaxRoundingDrift { get; private set; }

        /// <summary>Reduced numerator of the exact pre-rounding rational volume.</summary>
        public BigInteger ExactVolumeNumerator { get; private set; }
        /// <summary>Reduced positive denominator of the exact pre-rounding rational volume.</summary>
        public BigInteger ExactVolumeDenominator { get; private set; } = BigInteger.One;
        /// <summary>Correctly rounded double value of the exact pre-rounding volume.</summary>
        public double ExactVolume { get; private set; }

        /// <summary>Reduced numerator of the exact rational volume of the post-rounding <see cref="Result"/> mesh.</summary>
        public BigInteger RoundedVolumeNumerator { get; private set; }
        /// <summary>Reduced positive denominator of the exact rational volume of the post-rounding <see cref="Result"/> mesh.</summary>
        public BigInteger RoundedVolumeDenominator { get; private set; } = BigInteger.One;
        /// <summary>Correctly rounded double value of the post-rounding <see cref="Result"/> volume.</summary>
        public double RoundedVolume { get; private set; }

        /// <summary>Absolute volume difference <c>|RoundedVolume - ExactVolume|</c>.</summary>
        public double RoundingVolumeDifference { get; private set; }
        /// <summary>Relative volume difference <c>|RoundedVolume - ExactVolume| / ExactVolume</c> (zero if exact volume is zero).</summary>
        public double RoundingVolumeRelativeDifference { get; private set; }

        /// <summary>Exact pre-rounding world-space coordinates of the result vertices (Path 1 and root step of Path 2b; <c>null</c> on failure).</summary>
        public ExactPoint3[] ResultExactVertices { get; private set; }
        /// <summary>Diagnostic counts populated during <see cref="Compute()"/>.</summary>
        public Dictionary<string, long> Counts { get; private set; } = new Dictionary<string, long>();
        /// <summary>Per-phase wall timings in milliseconds.</summary>
        public Dictionary<string, long> PhaseMilliseconds { get; private set; } = new Dictionary<string, long>();
        // tests: the comparer of PhaseMilliseconds in the next Compute (as in ExactMeshBoolean)
        internal IEqualityComparer<string> PhaseNamesForTests;

        internal ExactRational ExactVolumeRational { get; private set; } = ExactRational.Zero;
        internal ExactRational RoundedVolumeRational { get; private set; } = ExactRational.Zero;
        internal DMesh3 PreRoundingTopology { get; private set; }
        internal int CommonScaleExp { get; private set; }
        internal ExactInt3 TotalCenterShift { get; private set; }
        internal long ExactOrient3dCalls;
        internal long BigIntOrient3dCalls;

        /// <summary>Creates a Minkowski sum solver for closed oriented operands <paramref name="a"/> and <paramref name="b"/>.</summary>
        public ExactMeshMinkowskiSum(DMesh3 a, DMesh3 b)
        {
            MeshA = a;
            MeshB = b;
        }

        /// <summary>Convenience entry point returning <see cref="Result"/> on success, or <c>null</c> otherwise.</summary>
        public static DMesh3 Compute(DMesh3 a, DMesh3 b)
        {
            var op = new ExactMeshMinkowskiSum(a, b);
            return op.Compute() ? op.Result : null;
        }

        void reset()
        {
            Result = null;
            TurnedInputA = TurnedInputB = null;
            Status = MinkowskiStatus.NotComputed;
            Error = null;
            ExecutionPath = ExecutionPaths.None;
            RoundingClean = false;
            ExactInputsToUnion = false;
            HasSingleExactVolume = false;
            MaxInputSumRoundingError = 0.0;
            MaxRoundingDrift = 0.0;
            ExactVolumeNumerator = BigInteger.Zero;
            ExactVolumeDenominator = BigInteger.One;
            ExactVolume = 0.0;
            RoundedVolumeNumerator = BigInteger.Zero;
            RoundedVolumeDenominator = BigInteger.One;
            RoundedVolume = 0.0;
            RoundingVolumeDifference = 0.0;
            RoundingVolumeRelativeDifference = 0.0;
            ResultExactVertices = null;
            PreRoundingTopology = null;
            ExactVolumeRational = ExactRational.Zero;
            RoundedVolumeRational = ExactRational.Zero;
            Counts = new Dictionary<string, long>();
            PhaseMilliseconds = new Dictionary<string, long>(PhaseNamesForTests);
            CommonScaleExp = 0;
            TotalCenterShift = ExactInt3.Zero;
            ExactOrient3dCalls = 0;
            BigIntOrient3dCalls = 0;
        }

        bool fail(MinkowskiStatus status, string message)
        {
            Result = null;
            ResultExactVertices = null;
            PreRoundingTopology = null;
            Status = status;
            Error = message;
            return false;
        }

        /// <summary>Computes <c>MeshA ⊕ MeshB</c>. Safe to call repeatedly on the same instance.</summary>
        public bool Compute()
        {
            DMesh3 a = MeshA, b = MeshB;
            gs.DoubledPartsReading readA = new gs.DoubledPartsReading(a, ReadOneSide), readB = new gs.DoubledPartsReading(b, ReadOneSide, 1);
            DoubledInputA = readA.Doubled;
            DoubledInputB = readB.Doubled;
            MeshA = readA.Mesh;
            MeshB = readB.Mesh;
            StageProgressReporter prevProgress = activeProgress;
            activeProgress = StageProgressReporter.Create(Progress);
            try {
                return ComputeAsRead();
            } finally {
                activeProgress = prevProgress;
                MeshA = a;
                MeshB = b;
            }
        }

        bool ComputeAsRead()
        {
            reset();
            var swTotal = Stopwatch.StartNew();
            var sw = Stopwatch.StartNew();

            if (Cancellation.IsCancellationRequested)
                return fail(MinkowskiStatus.Cancelled, "cancelled before start");

            if (MeshA == null || MeshB == null)
                return fail(MinkowskiStatus.InvalidInput, "input mesh is null");
            if (MeshA.TriangleCount == 0 || MeshB.TriangleCount == 0)
                return fail(MinkowskiStatus.InvalidInput, "input mesh has no triangles");
            if (!AllVerticesFinite(MeshA) || !AllVerticesFinite(MeshB))
                return fail(MinkowskiStatus.InvalidInput, "input mesh contains non-finite vertex coordinates");

            StageProgressReporter rep = activeProgress;
            if (rep != null) {
                rep.BeginStage("validate", 2);
                if (Cancellation.IsCancellationRequested)
                    return fail(MinkowskiStatus.Cancelled, "cancelled during input validation");
            }

            if (TurnInsideOutParts) {
                // (Compute puts the given meshes back)
                MeshA = Turned(MeshA, out gs.SolidBooleanTurnedInput turnedA);
                MeshB = Turned(MeshB, out gs.SolidBooleanTurnedInput turnedB);
                TurnedInputA = turnedA;
                TurnedInputB = turnedB;
            }

            CommonGrid grid = BuildCommonGrid(MeshA, MeshB);
            CommonScaleExp = grid.ScaleExp;
            TotalCenterShift = grid.CenterA + grid.CenterB;

            // Validate topology, orientation, and exact volume sign on welded exact coordinates.
            OperandData opA = PrepareOperand(grid.MeshA, "MeshA");
            if (opA.ErrorStatus != MinkowskiStatus.Success)
                return fail(opA.ErrorStatus, opA.ErrorMessage);

            if (rep != null) {
                rep.ReportUnits("validate", 1, 2);
                if (Cancellation.IsCancellationRequested)
                    return fail(MinkowskiStatus.Cancelled, "cancelled during input validation");
            }

            OperandData opB = PrepareOperand(grid.MeshB, "MeshB");
            if (opB.ErrorStatus != MinkowskiStatus.Success)
                return fail(opB.ErrorStatus, opB.ErrorMessage);

            if (rep != null)
                rep.CompleteStage("validate", 2);

            PhaseMilliseconds["input_validate"] = sw.ElapsedMilliseconds;
            sw.Restart();

            if (Cancellation.IsCancellationRequested)
                return fail(MinkowskiStatus.Cancelled, "cancelled after input validation");

            if (rep != null) {
                rep.BeginStage("convexity", 2);
                if (Cancellation.IsCancellationRequested)
                    return fail(MinkowskiStatus.Cancelled, "cancelled during convexity check");
            }

            bool convexA, convexB;
            ConvexHull3.ExactGridHull hullA, hullB;
            try {
                convexA = IsExactlyConvex(opA, out hullA);
                if (rep != null)
                    rep.ReportUnits("convexity", 1, 2);
                if (Cancellation.IsCancellationRequested)
                    return fail(MinkowskiStatus.Cancelled, "cancelled during convexity check");

                convexB = IsExactlyConvex(opB, out hullB);
                if (rep != null)
                    rep.CompleteStage("convexity", 2);
                if (Cancellation.IsCancellationRequested)
                    return fail(MinkowskiStatus.Cancelled, "cancelled during convexity check");
            } catch (OperationCanceledException) {
                return fail(MinkowskiStatus.Cancelled, "cancelled during convexity check");
            }

            PhaseMilliseconds["convexity"] = sw.ElapsedMilliseconds;
            sw.Restart();

            Counts["input_a_triangles"] = opA.Triangles.Length;
            Counts["input_b_triangles"] = opB.Triangles.Length;
            Counts["input_a_convex"] = convexA ? 1 : 0;
            Counts["input_b_convex"] = convexB ? 1 : 0;

            bool ok;
            if (convexA && convexB) {
                ExecutionPath = ExecutionPaths.ConvexConvex;
                ok = ComputeConvexConvex(hullA, hullB, grid, sw);
            } else if (convexA || convexB) {
                ExecutionPath = ExecutionPaths.BoundaryPatchSweep;
                // By commutativity A ⊕ B = B ⊕ A, keep general solid as G and convex tool as C.
                if (convexB)
                    ok = ComputeBoundaryPatchSweep(opA, grid.MeshA, grid.CenterA, hullB, grid.CenterB, grid.ScaleExp, sw);
                else
                    ok = ComputeBoundaryPatchSweep(opB, grid.MeshB, grid.CenterB, hullA, grid.CenterA, grid.ScaleExp, sw);
                if (ok && HollowInInvertedPart(Result, convexB ? MeshA : MeshB, (convexB ? opA : opB).Outward, convexB ? MeshB : MeshA))
                    return fail(MinkowskiStatus.InconsistentOrientation, (convexB ? "MeshA" : "MeshB") +
                        " has an inverted part (not the wall of a hollow space: no other part is around it), and the sum is hollow there");
            } else {
                ok = fail(MinkowskiStatus.NonConvexOperands,
                    "neither operand is convex; ExactMeshMinkowskiSum supports convex ⊕ convex and general closed ⊕ convex only");
            }

            Counts["exact_orient3d_calls"] = ExactOrient3dCalls;
            Counts["bigint_orient3d_calls"] = BigIntOrient3dCalls;
            if (ExecutionPath == ExecutionPaths.BoundaryPatchSweep && RoundingClean == false && (ok || Status == MinkowskiStatus.RoundingNotClean))
                ok = retry_with_single_patches(ok);
            PhaseMilliseconds["total"] = swTotal.ElapsedMilliseconds;
            return ok;
        }

        bool ComputeConvexConvex(ConvexHull3.ExactGridHull hullA, ConvexHull3.ExactGridHull hullB, CommonGrid grid, Stopwatch sw)
        {
            StageProgressReporter rep = activeProgress;
            ExactInt3[] vertsA = hullA.LocalVertices;
            ExactInt3[] vertsB = hullB.LocalVertices;
            Counts["convex_hull_vertices_a"] = vertsA.Length;
            Counts["convex_hull_vertices_b"] = vertsB.Length;

            long pairCount = (long)vertsA.Length * (long)vertsB.Length;
            if (pairCount > MaxConvexPointPairs)
                return fail(MinkowskiStatus.BudgetExceeded,
                    "convex vertex sum count " + pairCount + " exceeds MaxConvexPointPairs " + MaxConvexPointPairs);

            if (rep != null) {
                rep.BeginStage("convex_hull", 2);
                if (Cancellation.IsCancellationRequested)
                    return fail(MinkowskiStatus.Cancelled, "cancelled during convex sum hull");
            }

            var sums = new ExactInt3[(int)pairCount];
            int idx = 0;
            for (int i = 0; i < vertsA.Length; ++i) {
                ExactInt3 a = vertsA[i];
                for (int j = 0; j < vertsB.Length; ++j)
                    sums[idx++] = a + vertsB[j];
            }

            if (rep != null) {
                rep.ReportUnits("convex_hull", 1, 2);
                if (Cancellation.IsCancellationRequested)
                    return fail(MinkowskiStatus.Cancelled, "cancelled during convex sum hull");
            }

            ConvexHull3.ExactGridHull sumHull;
            try {
                sumHull = ComputeGridHull(sums);
            } catch (OperationCanceledException) {
                return fail(MinkowskiStatus.Cancelled, "cancelled during convex sum hull");
            }
            if (sumHull == null || sumHull.Volume6.Sign <= 0)
                return fail(MinkowskiStatus.InvalidInput, "degenerate convex Minkowski sum (zero volume)");

            if (rep != null) {
                rep.CompleteStage("convex_hull", 2);
                if (Cancellation.IsCancellationRequested)
                    return fail(MinkowskiStatus.Cancelled, "cancelled during convex sum hull");
                rep.BeginStage("finalize", 1);
                if (Cancellation.IsCancellationRequested)
                    return fail(MinkowskiStatus.Cancelled, "cancelled during finalize");
            }

            PhaseMilliseconds["hull"] = sw.ElapsedMilliseconds;
            sw.Restart();

            ExactInt3 totalShift = grid.CenterA + grid.CenterB;
            int scaleExp = grid.ScaleExp;
            bool exactInputs = true;
            double maxInputErr = 0.0;

            var mesh = new DMesh3();
            var exactVerts = new ExactPoint3[sumHull.LocalVertices.Length];
            for (int i = 0; i < sumHull.LocalVertices.Length; ++i) {
                ExactInt3 w = sumHull.LocalVertices[i] + totalShift;
                exactVerts[i] = ToExactWorldPoint(w, scaleExp);
                double dx = ExactPoint3.ToDouble(w.X, BigInteger.One, scaleExp);
                double dy = ExactPoint3.ToDouble(w.Y, BigInteger.One, scaleExp);
                double dz = ExactPoint3.ToDouble(w.Z, BigInteger.One, scaleExp);
                if (!IsFinite(dx) || !IsFinite(dy) || !IsFinite(dz))
                    return fail(MinkowskiStatus.InvalidInput, "Minkowski sum vertex overflows finite double range");
                mesh.AppendVertex(new Vector3d(dx, dy, dz));
                UpdateInputRoundingError(w, dx, dy, dz, scaleExp, ref exactInputs, ref maxInputErr);
            }
            for (int i = 0; i < sumHull.Triangles.Length; ++i) {
                Index3i f = sumHull.Triangles[i];
                mesh.AppendTriangle(f.a, f.b, f.c);
            }

            ExactInputsToUnion = exactInputs;
            HasSingleExactVolume = true;
            MaxInputSumRoundingError = maxInputErr;

            // Exact pre-rounding volume from the exact integer hull: (vol6 / 6) * 2^(3 * scaleExp).
            ExactRational exactVol = ScaleRationalByPow2(ExactRational.Create(sumHull.Volume6, 6), 3 * scaleExp);
            SetExactVolume(exactVol);
            ResultExactVertices = exactVerts;
            PreRoundingTopology = new DMesh3(mesh, false, MeshComponents.None);

            // Check whether rounding exact hull vertices to IEEE-754 double created defects.
            Counts["rounding_edits"] = 0;
            Counts["rounding_removed_components"] = 0;
            Counts["rounding_removed_triangles"] = 0;
            bool clean = IsRoundedMeshClean(mesh);
            if (!clean && SafeRounding) {
                var repair = new MeshRoundingRepair(mesh) {
                    MaxDisplacement = RoundingMaxDisplacement
                };
                repair.Apply();
                MaxRoundingDrift = repair.MaxDrift;
                Counts["rounding_edits"] = repair.Collapses + repair.Flips + repair.Moves + repair.Zips + repair.VertexRemovals;
                Counts["rounding_removed_components"] = repair.RemovedComponents;
                Counts["rounding_removed_triangles"] = repair.RemovedTriangles;
                // Defensive double-check (N19): valid Path 1 rounded convex hulls currently repair cleanly
                // even at MaxDisplacement = 0; retain both checks in case repair leaves a residual defect.
                clean = repair.IsClean && IsRoundedMeshClean(mesh);
                if (!clean && StrictRounding)
                    return fail(MinkowskiStatus.RoundingNotClean,
                        "rounding repair not clean within MaxDisplacement " + RoundingMaxDisplacement);
            } else if (!clean && StrictRounding) {
                return fail(MinkowskiStatus.RoundingNotClean,
                    "rounded convex hull has degenerate or self-intersecting triangles and SafeRounding is disabled");
            }

            RoundingClean = clean;
            Result = mesh;
            SetRoundedVolume(ComputeExactMeshVolume(mesh));
            Counts["result_vertices"] = mesh.VertexCount;
            Counts["result_triangles"] = mesh.TriangleCount;
            Counts["union_calls"] = 0;
            Counts["arrangement_pieces"] = 0;
            Counts["patch_count"] = 0;
            PhaseMilliseconds["finalize"] = sw.ElapsedMilliseconds;
            if (rep != null) {
                rep.CompleteStage("finalize", 1);
                if (Cancellation.IsCancellationRequested)
                    return fail(MinkowskiStatus.Cancelled, "cancelled during finalize");
            }
            Status = MinkowskiStatus.Success;
            return true;
        }

        static bool IsRoundedMeshClean(DMesh3 mesh)
        {
            if (mesh == null || mesh.TriangleCount == 0)
                return false;
            return gs.MeshRobustRepair.NotCleanReason(mesh, true).Length == 0;
        }

        void SetExactVolume(ExactRational v)
        {
            ExactVolumeRational = v;
            ExactVolumeNumerator = v.Num;
            ExactVolumeDenominator = v.Den;
            ExactVolume = v.ToDouble(0);
        }

        void SetRoundedVolume(ExactRational v)
        {
            RoundedVolumeRational = v;
            RoundedVolumeNumerator = v.Num;
            RoundedVolumeDenominator = v.Den;
            RoundedVolume = v.ToDouble(0);
            ExactRational diff = v - ExactVolumeRational;
            if (diff.Sign < 0)
                diff = ExactRational.Create(-diff.Num, diff.Den);
            RoundingVolumeDifference = diff.ToDouble(0);
            if (!ExactVolumeRational.Num.IsZero) {
                ExactRational absExact = ExactVolumeRational.Sign < 0
                    ? ExactRational.Create(-ExactVolumeRational.Num, ExactVolumeRational.Den)
                    : ExactVolumeRational;
                ExactRational rel = ExactRational.Create(diff.Num * absExact.Den, diff.Den * absExact.Num);
                RoundingVolumeRelativeDifference = rel.ToDouble(0);
            } else {
                RoundingVolumeRelativeDifference = 0.0;
            }
        }

        // Exact check that (x, y, z) equals (w * 2^scaleExp) bit-for-bit, otherwise update max coordinate error.
        internal static void UpdateInputRoundingError(
            ExactInt3 w, double dx, double dy, double dz, int scaleExp,
            ref bool exactInputs, ref double maxErr)
        {
            CheckCoordRounding(w.X, dx, scaleExp, ref exactInputs, ref maxErr);
            CheckCoordRounding(w.Y, dy, scaleExp, ref exactInputs, ref maxErr);
            CheckCoordRounding(w.Z, dz, scaleExp, ref exactInputs, ref maxErr);
        }

        static void CheckCoordRounding(BigInteger wInt, double d, int scaleExp, ref bool exactInputs, ref double maxErr)
        {
            if (!IsFinite(d)) {
                exactInputs = false;
                maxErr = double.PositiveInfinity;
                return;
            }
            ExactPoint3.Decompose(d, out BigInteger dm, out int de);
            BigInteger dOnGrid;
            if (dm.IsZero) {
                dOnGrid = BigInteger.Zero;
            } else if (de >= scaleExp) {
                dOnGrid = dm << (de - scaleExp);
            } else {
                // d represents a finer dyadic value than 2^scaleExp -> cannot equal wInt * 2^scaleExp.
                exactInputs = false;
                BigInteger scaledW = wInt << (scaleExp - de);
                double err = ExactPoint3.ToDouble(BigInteger.Abs(dm - scaledW), BigInteger.One, de);
                if (err > maxErr) maxErr = err;
                return;
            }
            if (dOnGrid != wInt) {
                exactInputs = false;
                double err = ExactPoint3.ToDouble(BigInteger.Abs(dOnGrid - wInt), BigInteger.One, scaleExp);
                if (err > maxErr) maxErr = err;
            }
        }

        internal static bool IsFinite(double v)
        {
            return !double.IsNaN(v) && !double.IsInfinity(v);
        }

        internal static bool AllVerticesFinite(DMesh3 mesh)
        {
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d v = mesh.GetVertex(vid);
                if (!IsFinite(v.x) || !IsFinite(v.y) || !IsFinite(v.z))
                    return false;
            }
            return true;
        }

        internal static ExactPoint3 ToExactWorldPoint(ExactInt3 w, int scaleExp)
        {
            if (scaleExp >= 0)
                return ExactPoint3.FromInteger(w.X << scaleExp, w.Y << scaleExp, w.Z << scaleExp);
            return ExactPoint3.Create(w.X, w.Y, w.Z, BigInteger.One << (-scaleExp));
        }

        internal static ExactRational ScaleRationalByPow2(ExactRational r, int shift)
        {
            if (r.Num.IsZero || shift == 0)
                return r;
            if (shift > 0)
                return ExactRational.Create(r.Num << shift, r.Den);
            return ExactRational.Create(r.Num, r.Den << (-shift));
        }


        internal ConvexHull3.ExactGridHull ComputeGridHull(IReadOnlyList<ExactInt3> pts)
        {
            ConvexHull3.ExactGridHull h = ConvexHull3.ComputeExactGrid(
                pts, mergeCoplanarFaces: true, cancellation: Cancellation);
            ExactOrient3dCalls += h.Orient3dCalls;
            BigIntOrient3dCalls += h.BigIntCalls;
            if (h.Status == ConvexHull3.HullStatus.Cancelled)
                throw new OperationCanceledException(Cancellation);
            if (h.Status != ConvexHull3.HullStatus.Success || h.Volume6.Sign <= 0)
                return null;
            return h;
        }

        internal sealed class OperandData
        {
            public MinkowskiStatus ErrorStatus = MinkowskiStatus.Success;
            public DMesh3 Outward;      // the parts that face outward, if another faces inward. Else null
            public string ErrorMessage;
            public ExactInt3[] LocalVertices;
            public Index3i[] Triangles;
            public BigInteger Volume6;
        }


        internal struct CachedPoint
        {
            public ExactInt3 Int;
            public Vector3d Double;
            public bool Exact53;
        }

        static CachedPoint MakeCachedPoint(ExactInt3 p)
        {
            bool exact = ExactPoint3.BitLength(p.X) <= 53
                      && ExactPoint3.BitLength(p.Y) <= 53
                      && ExactPoint3.BitLength(p.Z) <= 53;
            Vector3d d = exact
                ? new Vector3d(
                    ExactPoint3.ToDoubleNearest(p.X),
                    ExactPoint3.ToDoubleNearest(p.Y),
                    ExactPoint3.ToDoubleNearest(p.Z))
                : Vector3d.Zero;
            return new CachedPoint { Int = p, Double = d, Exact53 = exact };
        }

        // Exact orientation sign: +1 if d is strictly outside CCW triangle (a, b, c), -1 strictly inside, 0 coplanar.
        int ExactOrient3d(in CachedPoint a, in CachedPoint b, in CachedPoint c, in CachedPoint d)
        {
            if (a.Exact53 && b.Exact53 && c.Exact53 && d.Exact53) {
                ExactOrient3dCalls++;
                return ExactPredicates.Orient3d(a.Double, b.Double, c.Double, d.Double);
            }
            BigIntOrient3dCalls++;
            return ExactPoint3.Det3(
                b.Int.X - a.Int.X, b.Int.Y - a.Int.Y, b.Int.Z - a.Int.Z,
                c.Int.X - a.Int.X, c.Int.Y - a.Int.Y, c.Int.Z - a.Int.Z,
                d.Int.X - a.Int.X, d.Int.Y - a.Int.Y, d.Int.Z - a.Int.Z).Sign;
        }


        static OperandData PrepareOperand(GridMesh gm, string name)
        {
            if (gm.Triangles.Length == 0) {
                return new OperandData {
                    ErrorStatus = MinkowskiStatus.InvalidInput,
                    ErrorMessage = name + " has only degenerate triangles"
                };
            }

            // Count directed half-edges on exact-position welded vertices.
            var edgeCounts = new Dictionary<long, Index2i>(EdgeKeyComparer.Instance);
            for (int i = 0; i < gm.Triangles.Length; ++i) {
                Index3i f = gm.Triangles[i];
                AddHalfEdge(edgeCounts, f.a, f.b);
                AddHalfEdge(edgeCounts, f.b, f.c);
                AddHalfEdge(edgeCounts, f.c, f.a);
            }
            foreach (var kv in edgeCounts) {
                Index2i c = kv.Value;
                if (((c.a + c.b) & 1) != 0) {
                    return new OperandData {
                        ErrorStatus = MinkowskiStatus.OpenInput,
                        ErrorMessage = name + " is not closed (has boundary edge)"
                    };
                }
                if (c.a != c.b) {
                    return new OperandData {
                        ErrorStatus = MinkowskiStatus.InconsistentOrientation,
                        ErrorMessage = name + " has inconsistent triangle orientation"
                    };
                }
            }

            BigInteger v6 = ComputeVolume6(gm.UniqueLocalVertices, gm.Triangles);
            if (v6.IsZero) {
                return new OperandData {
                    ErrorStatus = MinkowskiStatus.InvalidInput,
                    ErrorMessage = name + " has zero exact volume"
                };
            }
            if (v6.Sign < 0) {
                return new OperandData {
                    ErrorStatus = MinkowskiStatus.InconsistentOrientation,
                    ErrorMessage = name + " is inverted (negative exact volume)"
                };
            }
            return new OperandData {
                Outward = OutwardParts(gm),
                LocalVertices = gm.UniqueLocalVertices,
                Triangles = gm.Triangles,
                Volume6 = v6
            };
        }

        static DMesh3 Turned(DMesh3 mesh, out gs.SolidBooleanTurnedInput turned)
        {
            turned = null;
            List<List<int>> parts = gs.SolidBooleanPipeline.TurnedParts.Find(mesh, out double volume, out int unclear, out int between);
            if (parts == null && unclear == 0)
                return mesh;
            turned = new gs.SolidBooleanTurnedInput { UnclearParts = unclear, PartsBetween = between };
            if (parts == null)
                return mesh;
            turned.Parts = parts.Count;
            turned.Volume = volume;
            foreach (List<int> part in parts)
                turned.Triangles += part.Count;
            return gs.SolidBooleanPipeline.TurnedParts.Turned(mesh, parts);
        }

        // The walls of a part that is inside out are swept, its inside is not. If the part is smaller than the tool the walls fill it, and the sum is that of the part as a solid. Else
        // a hollow is left, right for no reading of the operand. Its surface lies in the part, moved by any point of the tool: does a vertex of the sum? (A hollow lies off the walls by
        // the tool's depth at its center, so doubles decide.) The winding number is negative also where hollow spaces overlap or lie in each other: there an outward part is around, and
        // the hollow of the sum is right
        static bool HollowInInvertedPart(DMesh3 sum, DMesh3 solid, DMesh3 outward, DMesh3 tool)
        {
            if (outward == null)
                return false;
            Vector3d center = Vector3d.Zero;
            foreach (int v in tool.VertexIndices())
                center += tool.GetVertex(v) / tool.VertexCount;
            var all = new DMeshAABBTree3(solid, true);
            DMeshAABBTree3 around = null;
            foreach (int v in sum.VertexIndices()) {
                Vector3d p = sum.GetVertex(v) - center;
                if (all.FastWindingNumber(p) < -0.5 && (around ?? (around = new DMeshAABBTree3(outward, true))).FastWindingNumber(p) < 0.5)
                    return true;
            }
            return false;
        }

        // the edge-connected parts of positive exact volume, in the coordinates of the operand. null if no other part has a negative one
        static DMesh3 OutwardParts(GridMesh gm)
        {
            Index3i[] tris = gm.Triangles;
            var part = new int[tris.Length];
            for (int i = 0; i < part.Length; ++i) part[i] = i;
            Func<int, int> root = i => { while (part[i] != i) i = part[i] = part[part[i]]; return i; };
            var atEdge = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            for (int i = 0; i < tris.Length; ++i)
                for (int j = 0; j < 3; ++j) {
                    long key = ExactMeshArrangement.EdgeKey(tris[i][j], tris[i][(j + 1) % 3]);
                    if (atEdge.TryGetValue(key, out int other)) part[root(i)] = root(other);
                    else atEdge[key] = i;
                }
            var parts = new SortedDictionary<int, List<Index3i>>();
            for (int i = 0; i < tris.Length; ++i) {
                int k = root(i);
                if (!parts.TryGetValue(k, out List<Index3i> own)) parts[k] = own = new List<Index3i>();
                own.Add(tris[i]);
            }
            if (parts.Count == 1)
                return null;
            List<List<Index3i>> outward = parts.Values.Where(own => ComputeVolume6(gm.UniqueLocalVertices, own.ToArray()).Sign > 0).ToList();
            if (outward.Count == parts.Count)
                return null;
            var at = new Vector3d[gm.UniqueLocalVertices.Length];
            foreach (int vid in gm.VertexLocalByVid.Keys)
                at[gm.VertexToUnique[vid]] = gm.Source.GetVertex(vid);
            var m = new DMesh3();
            foreach (List<Index3i> own in outward)
                foreach (Index3i t in own)
                    m.AppendTriangle(m.AppendVertex(at[t.a]), m.AppendVertex(at[t.b]), m.AppendVertex(at[t.c]));
            return m;
        }

        static void AddHalfEdge(Dictionary<long, Index2i> counts, int u, int v)
        {
            if (u == v) return;
            long key = ExactMeshArrangement.EdgeKey(u, v);
            counts.TryGetValue(key, out Index2i c);
            if (u < v) c.a++;
            else c.b++;
            counts[key] = c;
        }

        internal static Index3i RotateTriMin(Index3i f)
        {
            if (f.a <= f.b && f.a <= f.c) return f;
            if (f.b <= f.a && f.b <= f.c) return new Index3i(f.b, f.c, f.a);
            return new Index3i(f.c, f.a, f.b);
        }

        // Exact convexity check on a validated closed positive-volume operand:
        // (1) fast exact reflex-dihedral rejection (after cancelling exact opposite duplicates),
        // (2) exact 3D hull over used vertices,
        // (3) exact volume equality vol6(M) == vol6(H) and every non-degenerate face plane in H.PlaneKeys.
        bool IsExactlyConvex(OperandData op, out ConvexHull3.ExactGridHull hull)
        {
            hull = null;
            if (op.Volume6.Sign <= 0)
                return false;

            // Cancel exact opposite duplicate triangles (same 3 vertices, reversed winding).
            var triBalance = new Dictionary<Index3i, int>(op.Triangles.Length);
            for (int i = 0; i < op.Triangles.Length; ++i) {
                Index3i f = op.Triangles[i];
                Index3i r = RotateTriMin(f);
                Index3i rev = RotateTriMin(new Index3i(f.a, f.c, f.b));
                if (triBalance.TryGetValue(rev, out int revCount) && revCount > 0) {
                    if (revCount == 1) triBalance.Remove(rev);
                    else triBalance[rev] = revCount - 1;
                } else {
                    triBalance.TryGetValue(r, out int curCount);
                    triBalance[r] = curCount + 1;
                }
            }

            if (triBalance.Count < 4)
                return false;

            var activeTris = new List<Index3i>(triBalance.Count);
            foreach (var kv in triBalance) {
                // Any duplicate identical-orientation face implies winding >= 2 or overlap -> not a simple convex boundary.
                if (kv.Value != 1)
                    return false;
                activeTris.Add(kv.Key);
            }

            // Build undirected edge -> pair of opposite half-edges (u -> v with third vertex opp).
            var cachedVerts = new CachedPoint[op.LocalVertices.Length];
            for (int i = 0; i < op.LocalVertices.Length; ++i)
                cachedVerts[i] = MakeCachedPoint(op.LocalVertices[i]);

            var edgeAdj = new Dictionary<long, (int fwdOpp, int revOpp, int count)>(EdgeKeyComparer.Instance);
            for (int i = 0; i < activeTris.Count; ++i) {
                Index3i f = activeTris[i];
                if (!RecordDihedralEdge(edgeAdj, f.a, f.b, f.c) ||
                    !RecordDihedralEdge(edgeAdj, f.b, f.c, f.a) ||
                    !RecordDihedralEdge(edgeAdj, f.c, f.a, f.b))
                    return false;
            }

            foreach (var kv in edgeAdj) {
                var e = kv.Value;
                if (e.count != 2 || e.fwdOpp < 0 || e.revOpp < 0)
                    return false;
                int u = (int)(kv.Key >> 32);
                int v = (int)(kv.Key & 0xFFFFFFFFL);
                // Triangle (u, v, fwdOpp) is outward CCW; strictly reflex iff revOpp lies strictly outside its plane.
                if (ExactOrient3d(cachedVerts[u], cachedVerts[v], cachedVerts[e.fwdOpp], cachedVerts[e.revOpp]) > 0)
                    return false;
            }

            // Collect exact vertices referenced by remaining triangles.
            var used = new bool[op.LocalVertices.Length];
            var usedPts = new List<ExactInt3>(op.LocalVertices.Length);
            for (int i = 0; i < activeTris.Count; ++i) {
                Index3i f = activeTris[i];
                if (!used[f.a]) { used[f.a] = true; usedPts.Add(op.LocalVertices[f.a]); }
                if (!used[f.b]) { used[f.b] = true; usedPts.Add(op.LocalVertices[f.b]); }
                if (!used[f.c]) { used[f.c] = true; usedPts.Add(op.LocalVertices[f.c]); }
            }

            ConvexHull3.ExactGridHull candidate = ComputeGridHull(usedPts);
            if (candidate == null || candidate.Volume6 != op.Volume6)
                return false;

            // Every non-degenerate face plane must lie on the convex hull boundary (rules out interior shells/slits).
            for (int i = 0; i < activeTris.Count; ++i) {
                Index3i f = activeTris[i];
                ExactInt3 a = op.LocalVertices[f.a];
                ExactInt3 b = op.LocalVertices[f.b];
                ExactInt3 c = op.LocalVertices[f.c];
                ExactInt3 n = ExactInt3.Cross(b - a, c - a);
                if (n.IsZero)
                    continue;
                ExactPlaneKey key = ExactPlaneKey.Create(n.X, n.Y, n.Z, ExactInt3.Dot(n, a));
                if (!candidate.PlaneKeys.Contains(key))
                    return false;
            }

            hull = candidate;
            return true;
        }

        static bool RecordDihedralEdge(Dictionary<long, (int fwdOpp, int revOpp, int count)> adj, int u, int v, int opp)
        {
            long key = ExactMeshArrangement.EdgeKey(u, v);
            if (!adj.TryGetValue(key, out var e))
                e = (-1, -1, 0);
            if (e.count >= 2)
                return false;
            if (u < v) {
                if (e.fwdOpp >= 0) return false;
                e.fwdOpp = opp;
            } else {
                if (e.revOpp >= 0) return false;
                e.revOpp = opp;
            }
            e.count++;
            adj[key] = e;
            return true;
        }

        internal sealed class GridMesh
        {
            public readonly DMesh3 Source;
            public readonly Dictionary<int, ExactInt3> VertexLocalByVid;
            public readonly ExactInt3[] UniqueLocalVertices;
            public readonly int[] VertexToUnique; // indexed by vid up to MaxVertexID
            public readonly Index3i[] Triangles;  // welded unique vertex indices

            public GridMesh(
                DMesh3 source,
                Dictionary<int, ExactInt3> vertexLocalByVid,
                ExactInt3[] uniqueLocalVertices,
                int[] vertexToUnique,
                Index3i[] triangles)
            {
                Source = source;
                VertexLocalByVid = vertexLocalByVid;
                UniqueLocalVertices = uniqueLocalVertices;
                VertexToUnique = vertexToUnique;
                Triangles = triangles;
            }
        }

        internal sealed class CommonGrid
        {
            public int ScaleExp;
            public ExactInt3 CenterA;
            public ExactInt3 CenterB;
            public GridMesh MeshA;
            public GridMesh MeshB;
        }

        // Build shared exact 2^eMin integer grid using ONLY vertices referenced by triangles.
        internal static CommonGrid BuildCommonGrid(DMesh3 a, DMesh3 b)
        {
            int eMin = int.MaxValue;
            UpdateMinExponent(a, ref eMin);
            UpdateMinExponent(b, ref eMin);
            if (eMin == int.MaxValue)
                eMin = 0;

            GridMesh ga = BuildGridMesh(a, eMin, out ExactInt3 centerA);
            GridMesh gb = BuildGridMesh(b, eMin, out ExactInt3 centerB);
            return new CommonGrid {
                ScaleExp = eMin,
                CenterA = centerA,
                CenterB = centerB,
                MeshA = ga,
                MeshB = gb
            };
        }

        static void UpdateMinExponent(DMesh3 mesh, ref int eMin)
        {
            var seen = new bool[mesh.MaxVertexID];
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i f = mesh.GetTriangle(tid);
                UpdateVertExp(mesh, seen, f.a, ref eMin);
                UpdateVertExp(mesh, seen, f.b, ref eMin);
                UpdateVertExp(mesh, seen, f.c, ref eMin);
            }
        }

        static void UpdateVertExp(DMesh3 mesh, bool[] seen, int vid, ref int eMin)
        {
            if (seen[vid]) return;
            seen[vid] = true;
            Vector3d v = mesh.GetVertex(vid);
            CheckExp(v.x, ref eMin);
            CheckExp(v.y, ref eMin);
            CheckExp(v.z, ref eMin);
        }

        static void CheckExp(double x, ref int eMin)
        {
            ExactPoint3.Decompose(x, out BigInteger m, out int e);
            if (!m.IsZero && e < eMin)
                eMin = e;
        }

        static GridMesh BuildGridMesh(DMesh3 mesh, int scaleExp, out ExactInt3 center)
        {
            var used = new bool[mesh.MaxVertexID];
            var worldByVid = new ExactInt3[mesh.MaxVertexID];
            bool first = true;
            BigInteger minX = BigInteger.Zero, minY = BigInteger.Zero, minZ = BigInteger.Zero;
            BigInteger maxX = BigInteger.Zero, maxY = BigInteger.Zero, maxZ = BigInteger.Zero;

            foreach (int tid in mesh.TriangleIndices()) {
                Index3i f = mesh.GetTriangle(tid);
                for (int k = 0; k < 3; ++k) {
                    int vid = f[k];
                    if (used[vid]) continue;
                    used[vid] = true;
                    Vector3d v = mesh.GetVertex(vid);
                    ExactInt3 wi = new ExactInt3(ToGridInt(v.x, scaleExp), ToGridInt(v.y, scaleExp), ToGridInt(v.z, scaleExp));
                    worldByVid[vid] = wi;
                    if (first) {
                        minX = maxX = wi.X;
                        minY = maxY = wi.Y;
                        minZ = maxZ = wi.Z;
                        first = false;
                    } else {
                        if (wi.X < minX) minX = wi.X;
                        if (wi.X > maxX) maxX = wi.X;
                        if (wi.Y < minY) minY = wi.Y;
                        if (wi.Y > maxY) maxY = wi.Y;
                        if (wi.Z < minZ) minZ = wi.Z;
                        if (wi.Z > maxZ) maxZ = wi.Z;
                    }
                }
            }

            // Arithmetic right shift preserves exact 2^k scaling when (min + max) shifts by 2^k.
            center = new ExactInt3((minX + maxX) >> 1, (minY + maxY) >> 1, (minZ + maxZ) >> 1);

            var uniqueList = new List<ExactInt3>();
            var uniqueMap = new Dictionary<ExactInt3, int>();
            var vertToUnique = new int[mesh.MaxVertexID];
            for (int i = 0; i < vertToUnique.Length; ++i)
                vertToUnique[i] = -1;
            var localByVid = new Dictionary<int, ExactInt3>();

            // Collect and sort unique local points canonically so IDs do not depend on input vertex numbering.
            for (int vid = 0; vid < used.Length; ++vid) {
                if (!used[vid]) continue;
                ExactInt3 loc = worldByVid[vid] - center;
                localByVid[vid] = loc;
                if (!uniqueMap.ContainsKey(loc)) {
                    uniqueMap[loc] = 0;
                    uniqueList.Add(loc);
                }
            }
            uniqueList.Sort();
            for (int i = 0; i < uniqueList.Count; ++i)
                uniqueMap[uniqueList[i]] = i;

            for (int vid = 0; vid < used.Length; ++vid) {
                if (!used[vid]) continue;
                vertToUnique[vid] = uniqueMap[localByVid[vid]];
            }

            var tris = new List<Index3i>(mesh.TriangleCount);
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i f = mesh.GetTriangle(tid);
                int ua = vertToUnique[f.a], ub = vertToUnique[f.b], uc = vertToUnique[f.c];
                if (ua == ub || ub == uc || uc == ua)
                    continue;
                tris.Add(new Index3i(ua, ub, uc));
            }

            return new GridMesh(mesh, localByVid, uniqueList.ToArray(), vertToUnique, tris.ToArray());
        }

        static BigInteger ToGridInt(double v, int scaleExp)
        {
            ExactPoint3.Decompose(v, out BigInteger m, out int e);
            if (m.IsZero) return BigInteger.Zero;
            return m << (e - scaleExp);
        }

        /// <summary>Exact rational volume of a closed <see cref="DMesh3"/> in world coordinates.</summary>
        internal static ExactRational ComputeExactMeshVolume(DMesh3 mesh)
        {
            if (mesh == null || mesh.TriangleCount == 0)
                return ExactRational.Zero;
            int eMin = int.MaxValue;
            UpdateMinExponent(mesh, ref eMin);
            if (eMin == int.MaxValue)
                return ExactRational.Zero;
            GridMesh gm = BuildGridMesh(mesh, eMin, out _);
            BigInteger v6 = ComputeVolume6(gm.UniqueLocalVertices, gm.Triangles);
            if (v6.IsZero)
                return ExactRational.Zero;
            return ScaleRationalByPow2(ExactRational.Create(v6, 6), 3 * eMin);
        }

        /// <summary>Exact rational volume of a closed mesh given pre-rounding exact homogeneous vertex coordinates.</summary>
        internal static ExactRational ComputeExactVolumeFromPoints(DMesh3 topo, ExactPoint3[] exactVerts)
        {
            if (topo == null || topo.TriangleCount == 0 || exactVerts == null)
                return ExactRational.Zero;
            int originId = -1;
            foreach (int tid in topo.TriangleIndices()) {
                originId = topo.GetTriangle(tid).a;
                break;
            }
            if (originId < 0 || originId >= exactVerts.Length)
                return ExactRational.Zero;

            ExactPoint3 origin = exactVerts[originId];
            var diffCache = new Dictionary<int, (BigInteger dx, BigInteger dy, BigInteger dz, BigInteger den)>();

            (BigInteger dx, BigInteger dy, BigInteger dz, BigInteger den) GetDiff(int vid)
            {
                if (diffCache.TryGetValue(vid, out var cached))
                    return cached;
                ExactPoint3 p = exactVerts[vid];
                (BigInteger dx, BigInteger dy, BigInteger dz, BigInteger den) d;
                if (p.W == origin.W) {
                    d = (p.X - origin.X, p.Y - origin.Y, p.Z - origin.Z, p.W);
                } else {
                    BigInteger w0 = origin.W, w1 = p.W;
                    d = (p.X * w0 - origin.X * w1, p.Y * w0 - origin.Y * w1, p.Z * w0 - origin.Z * w1, w0 * w1);
                }
                diffCache[vid] = d;
                return d;
            }

            var terms = new List<ExactRational>(topo.TriangleCount);
            foreach (int tid in topo.TriangleIndices()) {
                Index3i f = topo.GetTriangle(tid);
                var d0 = GetDiff(f.a);
                var d1 = GetDiff(f.b);
                var d2 = GetDiff(f.c);
                BigInteger tNum = ExactPoint3.Det3(
                    d0.dx, d0.dy, d0.dz,
                    d1.dx, d1.dy, d1.dz,
                    d2.dx, d2.dy, d2.dz);
                if (!tNum.IsZero)
                    terms.Add(ExactRational.Create(tNum, d0.den * d1.den * d2.den));
            }
            ExactRational v6 = ExactRational.Sum(terms);
            if (v6.Num.IsZero)
                return ExactRational.Zero;
            return ExactRational.Create(v6.Num, v6.Den * 6);
        }

        internal static BigInteger ComputeVolume6(ExactInt3[] localVerts, Index3i[] tris)
        {
            if (tris.Length == 0)
                return BigInteger.Zero;
            ExactInt3 o = localVerts[tris[0].a];
            BigInteger sum = BigInteger.Zero;
            for (int i = 0; i < tris.Length; ++i) {
                Index3i f = tris[i];
                ExactInt3 a = localVerts[f.a] - o;
                ExactInt3 b = localVerts[f.b] - o;
                ExactInt3 c = localVerts[f.c] - o;
                sum += ExactPoint3.Det3(a.X, a.Y, a.Z, b.X, b.Y, b.Z, c.X, c.Y, c.Z);
            }
            return sum;
        }
    }
}
