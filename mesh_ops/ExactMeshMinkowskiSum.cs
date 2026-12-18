// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using System.Threading;

namespace g3
{
    /// <summary>
    /// Exact 3D Minkowski sum <c>A ⊕ B = { a + b : a ∈ A, b ∈ B }</c> for closed, outward-oriented polyhedra
    /// (see <c>docs/design/EXACT_MINKOWSKI_SUM.md</c>, issue #3077).
    ///
    /// Two exact execution paths are supported (additive API; no existing defaults are changed):
    /// <list type="bullet">
    /// <item><description><see cref="ExecutionPaths.ConvexConvex"/>: both operands are convex. Sums extreme
    /// vertices on a common exact <c>2^eMin</c> integer grid, runs exact 3D Quickhull with exact coplanar facet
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

        /// <summary>Run exact-predicate rounding repair (<see cref="MeshRoundingRepair"/>) when rounding introduces defects.</summary>
        public bool SafeRounding = true;
        /// <summary>Fail with <see cref="MinkowskiStatus.RoundingNotClean"/> if rounding repair cannot produce a clean mesh within <see cref="RoundingMaxDisplacement"/>.</summary>
        public bool StrictRounding = false;
        /// <summary>Relative drift bound forwarded to <see cref="MeshRoundingRepair.MaxDisplacement"/> and <see cref="ExactMeshBoolean.RoundingMaxDisplacement"/>.</summary>
        public double RoundingMaxDisplacement = 1e-5;
        /// <summary>Union strategy for <see cref="ExecutionPaths.BoundaryPatchSweep"/>.</summary>
        public UnionModes UnionMode = UnionModes.Auto;
        /// <summary>Batch size (clamped to at least 2) for <see cref="UnionModes.HierarchicalTree"/>.</summary>
        public int TreeGroupSize = 8;
        /// <summary>Maximum patch count for <see cref="UnionModes.SingleArrangement"/> when <see cref="UnionMode"/> is <see cref="UnionModes.Auto"/>.</summary>
        public int SingleArrangementPatchLimit = 32;
        /// <summary>Maximum exact vertex-sum pairs evaluated on a single convex hull (returns <see cref="MinkowskiStatus.BudgetExceeded"/> if exceeded).</summary>
        public int MaxConvexPointPairs = 2000000;
        /// <summary>Maximum coplanar convex patches allowed in <see cref="ExecutionPaths.BoundaryPatchSweep"/> (returns <see cref="MinkowskiStatus.BudgetExceeded"/> if exceeded).</summary>
        public int MaxPatchHulls = 4096;
        /// <summary>Optional arrangement piece cap forwarded to <see cref="ExactMeshBoolean.MaxPieces"/> (<c>0</c> = unlimited).</summary>
        public long MaxArrangementPieces = 0;
        /// <summary>Cancellation token checked between exact phases and inside hull/union loops.</summary>
        public CancellationToken Cancellation = default(CancellationToken);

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

        internal ExactRational ExactVolumeRational { get; private set; } = ExactRational.Zero;
        internal ExactRational RoundedVolumeRational { get; private set; } = ExactRational.Zero;
        internal DMesh3 PreRoundingTopology { get; private set; }
        internal int CommonScaleExp { get; private set; }
        internal Int3 TotalCenterShift { get; private set; }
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
            PhaseMilliseconds = new Dictionary<string, long>();
            CommonScaleExp = 0;
            TotalCenterShift = Int3.Zero;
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

            CommonGrid grid = BuildCommonGrid(MeshA, MeshB);
            CommonScaleExp = grid.ScaleExp;
            TotalCenterShift = grid.CenterA + grid.CenterB;

            // Validate topology, orientation, and exact volume sign on welded exact coordinates.
            OperandData opA = PrepareOperand(grid.MeshA, "MeshA");
            if (opA.ErrorStatus != MinkowskiStatus.Success)
                return fail(opA.ErrorStatus, opA.ErrorMessage);

            OperandData opB = PrepareOperand(grid.MeshB, "MeshB");
            if (opB.ErrorStatus != MinkowskiStatus.Success)
                return fail(opB.ErrorStatus, opB.ErrorMessage);

            PhaseMilliseconds["input_validate"] = sw.ElapsedMilliseconds;
            sw.Restart();

            if (Cancellation.IsCancellationRequested)
                return fail(MinkowskiStatus.Cancelled, "cancelled after input validation");

            bool convexA, convexB;
            ConvexHullResult hullA, hullB;
            try {
                convexA = IsExactlyConvex(opA, out hullA);
                if (Cancellation.IsCancellationRequested)
                    return fail(MinkowskiStatus.Cancelled, "cancelled during convexity check");

                convexB = IsExactlyConvex(opB, out hullB);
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
            } else {
                ok = fail(MinkowskiStatus.NonConvexOperands,
                    "neither operand is convex; ExactMeshMinkowskiSum supports convex ⊕ convex and general closed ⊕ convex only");
            }

            Counts["exact_orient3d_calls"] = ExactOrient3dCalls;
            Counts["bigint_orient3d_calls"] = BigIntOrient3dCalls;
            PhaseMilliseconds["total"] = swTotal.ElapsedMilliseconds;
            return ok;
        }

        bool ComputeConvexConvex(ConvexHullResult hullA, ConvexHullResult hullB, CommonGrid grid, Stopwatch sw)
        {
            Int3[] vertsA = hullA.LocalVertices;
            Int3[] vertsB = hullB.LocalVertices;
            Counts["convex_hull_vertices_a"] = vertsA.Length;
            Counts["convex_hull_vertices_b"] = vertsB.Length;

            long pairCount = (long)vertsA.Length * (long)vertsB.Length;
            if (pairCount > MaxConvexPointPairs)
                return fail(MinkowskiStatus.BudgetExceeded,
                    "convex vertex sum count " + pairCount + " exceeds MaxConvexPointPairs " + MaxConvexPointPairs);

            var sums = new Int3[(int)pairCount];
            int idx = 0;
            for (int i = 0; i < vertsA.Length; ++i) {
                Int3 a = vertsA[i];
                for (int j = 0; j < vertsB.Length; ++j)
                    sums[idx++] = a + vertsB[j];
            }

            ConvexHullResult sumHull;
            try {
                sumHull = BuildExactConvexHull(sums, Cancellation);
            } catch (OperationCanceledException) {
                return fail(MinkowskiStatus.Cancelled, "cancelled during convex sum hull");
            }
            if (sumHull == null || sumHull.Volume6.Sign <= 0)
                return fail(MinkowskiStatus.InvalidInput, "degenerate convex Minkowski sum (zero volume)");

            PhaseMilliseconds["hull"] = sw.ElapsedMilliseconds;
            sw.Restart();

            Int3 totalShift = grid.CenterA + grid.CenterB;
            int scaleExp = grid.ScaleExp;
            bool exactInputs = true;
            double maxInputErr = 0.0;

            var mesh = new DMesh3();
            var exactVerts = new ExactPoint3[sumHull.LocalVertices.Length];
            for (int i = 0; i < sumHull.LocalVertices.Length; ++i) {
                Int3 w = sumHull.LocalVertices[i] + totalShift;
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
            Counts["patch_count"] = 0;
            PhaseMilliseconds["finalize"] = sw.ElapsedMilliseconds;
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
            Int3 w, double dx, double dy, double dz, int scaleExp,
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

        internal static ExactPoint3 ToExactWorldPoint(Int3 w, int scaleExp)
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

        /// <summary>Exact integer 3D vector on the shared power-of-two grid.</summary>
        internal readonly struct Int3 : IEquatable<Int3>, IComparable<Int3>
        {
            public readonly BigInteger X, Y, Z;
            public static readonly Int3 Zero = new Int3(BigInteger.Zero, BigInteger.Zero, BigInteger.Zero);

            public Int3(BigInteger x, BigInteger y, BigInteger z)
            {
                X = x; Y = y; Z = z;
            }

            public BigInteger this[int axis]
            {
                get {
                    if (axis == 0) return X;
                    if (axis == 1) return Y;
                    return Z;
                }
            }

            public static Int3 operator +(Int3 a, Int3 b) => new Int3(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
            public static Int3 operator -(Int3 a, Int3 b) => new Int3(a.X - b.X, a.Y - b.Y, a.Z - b.Z);

            public static Int3 Cross(Int3 a, Int3 b)
            {
                return new Int3(
                    a.Y * b.Z - a.Z * b.Y,
                    a.Z * b.X - a.X * b.Z,
                    a.X * b.Y - a.Y * b.X);
            }

            public static BigInteger Dot(Int3 a, Int3 b)
            {
                return a.X * b.X + a.Y * b.Y + a.Z * b.Z;
            }

            public BigInteger LengthSquared => X * X + Y * Y + Z * Z;

            public bool IsZero => X.IsZero && Y.IsZero && Z.IsZero;

            public bool Equals(Int3 other) => X == other.X && Y == other.Y && Z == other.Z;
            public override bool Equals(object obj) => obj is Int3 && Equals((Int3)obj);

            public override int GetHashCode()
            {
                unchecked {
                    int h = X.GetHashCode();
                    h = h * 31 + Y.GetHashCode();
                    return h * 31 + Z.GetHashCode();
                }
            }

            public int CompareTo(Int3 other)
            {
                int c = X.CompareTo(other.X);
                if (c != 0) return c;
                c = Y.CompareTo(other.Y);
                if (c != 0) return c;
                return Z.CompareTo(other.Z);
            }
        }

        internal sealed class GridMesh
        {
            public readonly DMesh3 Source;
            public readonly Dictionary<int, Int3> VertexLocalByVid;
            public readonly Int3[] UniqueLocalVertices;
            public readonly int[] VertexToUnique; // indexed by vid up to MaxVertexID
            public readonly Index3i[] Triangles;  // welded unique vertex indices

            public GridMesh(
                DMesh3 source,
                Dictionary<int, Int3> vertexLocalByVid,
                Int3[] uniqueLocalVertices,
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
            public Int3 CenterA;
            public Int3 CenterB;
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

            GridMesh ga = BuildGridMesh(a, eMin, out Int3 centerA);
            GridMesh gb = BuildGridMesh(b, eMin, out Int3 centerB);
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

        static GridMesh BuildGridMesh(DMesh3 mesh, int scaleExp, out Int3 center)
        {
            var used = new bool[mesh.MaxVertexID];
            var worldByVid = new Int3[mesh.MaxVertexID];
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
                    Int3 wi = new Int3(ToGridInt(v.x, scaleExp), ToGridInt(v.y, scaleExp), ToGridInt(v.z, scaleExp));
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
            center = new Int3((minX + maxX) >> 1, (minY + maxY) >> 1, (minZ + maxZ) >> 1);

            var uniqueList = new List<Int3>();
            var uniqueMap = new Dictionary<Int3, int>();
            var vertToUnique = new int[mesh.MaxVertexID];
            for (int i = 0; i < vertToUnique.Length; ++i)
                vertToUnique[i] = -1;
            var localByVid = new Dictionary<int, Int3>();

            // Collect and sort unique local points canonically so IDs do not depend on input vertex numbering.
            for (int vid = 0; vid < used.Length; ++vid) {
                if (!used[vid]) continue;
                Int3 loc = worldByVid[vid] - center;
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

        internal static BigInteger ComputeVolume6(Int3[] localVerts, Index3i[] tris)
        {
            if (tris.Length == 0)
                return BigInteger.Zero;
            Int3 o = localVerts[tris[0].a];
            BigInteger sum = BigInteger.Zero;
            for (int i = 0; i < tris.Length; ++i) {
                Index3i f = tris[i];
                Int3 a = localVerts[f.a] - o;
                Int3 b = localVerts[f.b] - o;
                Int3 c = localVerts[f.c] - o;
                sum += ExactPoint3.Det3(a.X, a.Y, a.Z, b.X, b.Y, b.Z, c.X, c.Y, c.Z);
            }
            return sum;
        }
    }
}
