#nullable enable
using System;
using System.Collections.Generic;
using System.Threading;
using g3;
using g3.CoreMathPort;

namespace gs
{
    /// <summary>
    /// Outcome status for <see cref="PointCloudRegistration"/>.
    /// </summary>
    public enum PointCloudRegistrationStatus
    {
        /// <summary>Registration completed within tolerances, without budget truncation, and met minimum correspondence checks.</summary>
        Success = 0,
        /// <summary>Null input, mismatched normal count, non-finite value, out-of-range scaled option, or invalid option.</summary>
        InvalidInput = 1,
        /// <summary>Source or target cloud contains fewer than the minimum required points.</summary>
        TooFewPoints = 2,
        /// <summary>Input geometry is degenerate (zero extent, too few non-degenerate normals, or too few valid FPFH descriptors).</summary>
        DegenerateInput = 3,
        /// <summary>Insufficient feature matches, compatible tuples, or inliers to solve a rigid motion.</summary>
        InsufficientCorrespondences = 4,
        /// <summary>Fine ICP reached <see cref="PointCloudRegistrationOptions.FineMaxIterations"/> without converging.</summary>
        NotConverged = 5,
        /// <summary>Operation stopped because the supplied <see cref="CancellationToken"/> was cancelled.</summary>
        Cancelled = 6,
        /// <summary>Global FGR compatibility search exhausted <see cref="PointCloudRegistrationOptions.MaxTupleEvaluations"/> before finishing.</summary>
        BudgetExceeded = 7,
        /// <summary>Alignment is geometrically underconstrained (e.g., planar, cylindrical, or spherical overlap) or multiple distinct rigid poses achieve comparable surface fit (symmetric or ambiguous partial overlap).</summary>
        Ambiguous = 8
    }

    /// <summary>
    /// Execution pipeline mode for <see cref="PointCloudRegistration"/>.
    /// </summary>
    public enum PointCloudRegistrationMode
    {
        /// <summary>Run Fast Global Registration (FPFH + FGR) followed by symmetric point-to-plane ICP.</summary>
        GlobalThenFine = 0,
        /// <summary>Run only Fast Global Registration (FPFH + FGR) without fine ICP refinement.</summary>
        GlobalOnly = 1,
        /// <summary>Run only symmetric point-to-plane ICP starting from the configured initial transform.</summary>
        FineOnly = 2
    }

    /// <summary>
    /// Robust M-estimator loss used to reweight correspondences during symmetric point-to-plane ICP.
    /// </summary>
    public enum RegistrationRobustLoss
    {
        /// <summary>Unweighted least-squares objective over accepted correspondences.</summary>
        None = 0,
        /// <summary>Huber loss: quadratic inside the threshold, linear outside.</summary>
        Huber = 1,
        /// <summary>Tukey biweight loss: smoothly suppresses residuals and assigns zero weight beyond the cutoff.</summary>
        Tukey = 2
    }

    /// <summary>
    /// Configuration options for <see cref="PointCloudRegistration"/>.
    /// Length-valued options set to 0 are chosen automatically from the input cloud extent and spacing.
    /// </summary>
    public sealed class PointCloudRegistrationOptions
    {
        /// <summary>Selects global FGR, fine symmetric ICP, or both in sequence.</summary>
        public PointCloudRegistrationMode Mode { get; set; } = PointCloudRegistrationMode.GlobalThenFine;

        /// <summary>Voxel edge length for deterministic downsampling in the global stage (0 = auto).</summary>
        public double VoxelSize { get; set; } = 0.0;

        /// <summary>Neighborhood radius for 33-bin FPFH computation (0 = auto, 5 * VoxelSize).</summary>
        public double FeatureRadius { get; set; } = 0.0;

        /// <summary>Neighborhood radius for PCA normal estimation when normals are absent (0 = auto).</summary>
        public double NormalRadius { get; set; } = 0.0;

        /// <summary>Neighbor count in [4, 256] for PCA normal estimation (fallback when radius yields too few points, or when NormalRadius is 0).</summary>
        public int NormalNeighbors { get; set; } = 16;

        /// <summary>Maximum correspondence distance for fine ICP and metric evaluation (0 = auto from voxel size or cloud span).</summary>
        public double MaxCorrespondenceDistance { get; set; } = 0.0;

        /// <summary>Maximum angle in degrees between transformed source and target normals in [0, 180] (180 disables angle filtering).</summary>
        public double MaxNormalAngleDeg { get; set; } = 60.0;

        /// <summary>Edge-length ratio threshold in (0, 1] for FGR tuple compatibility filtering (Zhou et al. 2016).</summary>
        public double TupleScale { get; set; } = 0.9;

        /// <summary>Maximum number of GNC-IRLS iterations in Fast Global Registration.</summary>
        public int GlobalMaxIterations { get; set; } = 64;

        /// <summary>Maximum number of symmetric point-to-plane ICP iterations.</summary>
        public int FineMaxIterations { get; set; } = 50;

        /// <summary>Rotation step convergence tolerance in radians for fine ICP.</summary>
        public double RelativeRotationTolerance { get; set; } = 1e-6;

        /// <summary>Translation step convergence tolerance as a fraction of the combined cloud bounding diagonal.</summary>
        public double RelativeTranslationTolerance { get; set; } = 1e-6;

        /// <summary>Robust loss function for fine ICP correspondence weighting.</summary>
        public RegistrationRobustLoss Loss { get; set; } = RegistrationRobustLoss.Tukey;

        /// <summary>Huber delta or Tukey cutoff in input units (0 = auto from residual MAD).</summary>
        public double LossScale { get; set; } = 0.0;

        /// <summary>Minimum number of correspondences required by the global stage (at least 3).</summary>
        public int MinCorrespondences { get; set; } = 6;

        /// <summary>Maximum downsampled points per cloud retained for global FPFH/FGR in [10, 50000].</summary>
        public int MaxGlobalPoints { get; set; } = 1200;

        /// <summary>
        /// Global cap on FGR compatibility evaluations (0 = default 200000).
        /// Charge unit (class B): 1 per unordered correspondence pair tested in the compatibility graph,
        /// plus 1 per mutually compatible 3-correspondence tuple enumerated.
        /// Exhaustion stops global search and returns <see cref="PointCloudRegistrationStatus.BudgetExceeded"/>.
        /// </summary>
        public int MaxTupleEvaluations { get; set; } = 200000;

        /// <summary>Allows deterministic parallel execution via <see cref="gParallel"/>; false runs serially with bit-identical output.</summary>
        public bool AllowParallel { get; set; } = true;

        /// <summary>Optional initial rigid rotation (must be orthonormal with determinant +1). Null means identity.</summary>
        public Matrix3d? InitialRotation { get; set; } = null;

        /// <summary>Initial rigid translation applied with <see cref="InitialRotation"/>.</summary>
        public Vector3d InitialTranslation { get; set; } = Vector3d.Zero;

        /// <summary>
        /// Sets <see cref="InitialRotation"/> and <see cref="InitialTranslation"/> from a valid rigid <see cref="Frame3d"/>.
        /// Throws <see cref="ArgumentException"/> if the frame origin is non-finite or the rotation quaternion is not unit-length.
        /// </summary>
        public void SetInitialTransform(Frame3d frame)
        {
            if (!frame.Origin.IsFinite)
                throw new ArgumentException("Frame origin must be finite.", nameof(frame));
            Quaterniond q = frame.Rotation;
            if (!MathUtil.IsFinite(q.x) || !MathUtil.IsFinite(q.y) || !MathUtil.IsFinite(q.z) || !MathUtil.IsFinite(q.w))
                throw new ArgumentException("Frame rotation must be finite.", nameof(frame));
            double lenSq = q.LengthSquared;
            if (!MathUtil.IsFinite(lenSq) || Math.Abs(lenSq - 1.0) > 1e-6)
                throw new ArgumentException("Frame rotation must be a unit quaternion.", nameof(frame));

            InitialRotation = q.ToRotationMatrix();
            InitialTranslation = frame.Origin;
        }
    }

    /// <summary>
    /// Diagnostic output and recovered rigid motion from <see cref="PointCloudRegistration"/>.
    /// The rigid transform maps source points to target coordinates: <c>q ≈ Rotation * p + Translation</c>.
    /// </summary>
    public sealed class PointCloudRegistrationResult
    {
        /// <summary>Outcome status of registration.</summary>
        public PointCloudRegistrationStatus Status { get; internal set; } = PointCloudRegistrationStatus.InvalidInput;

        /// <summary>True when <see cref="Status"/> is <see cref="PointCloudRegistrationStatus.Success"/>.</summary>
        public bool IsSuccess => Status == PointCloudRegistrationStatus.Success;

        /// <summary>Human-readable diagnostic description (empty on normal success).</summary>
        public string Message { get; internal set; } = string.Empty;

        /// <summary>Final recovered proper rotation matrix (SO(3)).</summary>
        public Matrix3d Rotation { get; internal set; } = Matrix3d.Identity;

        /// <summary>Final recovered translation vector.</summary>
        public Vector3d Translation { get; internal set; } = Vector3d.Zero;

        /// <summary>Final recovered rotation as a unit quaternion.</summary>
        public Quaterniond RotationQuaternion { get; internal set; } = Quaterniond.Identity;

        /// <summary>Coarse rotation produced by the global FGR stage (or initial rotation in FineOnly mode).</summary>
        public Matrix3d CoarseRotation { get; internal set; } = Matrix3d.Identity;

        /// <summary>Coarse translation produced by the global FGR stage (or initial translation in FineOnly mode).</summary>
        public Vector3d CoarseTranslation { get; internal set; } = Vector3d.Zero;

        /// <summary>Coarse rotation as a unit quaternion.</summary>
        public Quaterniond CoarseRotationQuaternion { get; internal set; } = Quaterniond.Identity;

        /// <summary>Inlier point-to-point Euclidean RMSE under the final transform (NaN if no inliers).</summary>
        public double Rmse { get; internal set; } = double.NaN;

        /// <summary>Inlier symmetric point-to-plane RMSE under the final transform (NaN if no inliers).</summary>
        public double PointToPlaneRmse { get; internal set; } = double.NaN;

        /// <summary>Fraction of evaluated source points accepted as inliers in [0, 1].</summary>
        public double InlierRatio { get; internal set; } = 0.0;

        /// <summary>Number of accepted inlier correspondences under the final transform.</summary>
        public int InlierCount { get; internal set; } = 0;

        /// <summary>Number of fine ICP iterations executed.</summary>
        public int Iterations { get; internal set; } = 0;

        /// <summary>Number of GNC-IRLS iterations executed in the best global hypothesis refinement.</summary>
        public int GlobalIterations { get; internal set; } = 0;

        /// <summary>Number of initial FPFH feature correspondences before tuple filtering.</summary>
        public int CorrespondenceCount { get; internal set; } = 0;

        /// <summary>Number of compatible 3-correspondence tuples accepted in FGR.</summary>
        public int TupleCount { get; internal set; } = 0;

        /// <summary>Total FGR compatibility evaluations consumed (pairwise checks + enumerated compatible tuples).</summary>
        public int TupleEvaluations { get; internal set; } = 0;

        /// <summary>True when global tuple search stopped early because <see cref="PointCloudRegistrationOptions.MaxTupleEvaluations"/> was reached.</summary>
        public bool TupleBudgetExhausted { get; internal set; } = false;

        /// <summary>Effective voxel size used in the global stage (input units).</summary>
        public double UsedVoxelSize { get; internal set; } = 0.0;

        /// <summary>Effective FPFH feature radius (input units).</summary>
        public double UsedFeatureRadius { get; internal set; } = 0.0;

        /// <summary>Effective PCA normal radius (input units, 0 when k-NN mode was used).</summary>
        public double UsedNormalRadius { get; internal set; } = 0.0;

        /// <summary>Effective maximum correspondence distance for evaluation / ICP (input units).</summary>
        public double UsedMaxCorrespondenceDistance { get; internal set; } = 0.0;

        /// <summary>Applies the final rigid transform to a source point.</summary>
        public Vector3d Transform(Vector3d point)
        {
            return Rotation * point + Translation;
        }

        /// <summary>Applies the final rigid rotation to a direction or normal vector.</summary>
        public Vector3d TransformVector(Vector3d vector)
        {
            return Rotation * vector;
        }

        /// <summary>Returns the final rigid transform as a <see cref="Frame3d"/>.</summary>
        public Frame3d ToFrame()
        {
            return new Frame3d(Translation, RotationQuaternion);
        }
    }

    /// <summary>
    /// Deterministic global-to-fine rigid point-cloud registration implementing:
    /// <list type="bullet">
    /// <item>Fast Point Feature Histograms (FPFH), 33-bin descriptors (Rusu, Blodow &amp; Beetz, ICRA 2009).</item>
    /// <item>Fast Global Registration (FGR) with deterministic tuple compatibility filtering and GNC-IRLS Gauss-Newton (Zhou, Park &amp; Koltun, ECCV 2016).</item>
    /// <item>Symmetric point-to-plane ICP with Huber/Tukey robust reweighting (Rusinkiewicz, SIGGRAPH 2019).</item>
    /// </list>
    /// Coordinates are normalized around cloud midpoints by an exact power of two so uniform 2^k scaling yields
    /// bit-identical rotations and exact 2^k-scaled translations, and UTM-scale offsets remain accurate.
    /// Transcendental functions route through <see cref="CoreMath"/> for cross-platform bit determinism.
    /// </summary>
    /// <remarks>
    /// <para>
    /// <b>Supported overlap:</b> At least 60% mutual surface overlap is recommended. Below 45% overlap (especially
    /// around 30%), alignments are frequently refused with <see cref="PointCloudRegistrationStatus.InsufficientCorrespondences"/>
    /// or <see cref="PointCloudRegistrationStatus.Ambiguous"/>, and a final surface-consistency check rejects poses whose
    /// coherent points strongly contradict the opposite surface's free space or interior or show a spatially coherent
    /// residual bias.
    /// </para>
    /// <para>
    /// <b>Typical accuracy (separately sampled clouds, no sensor noise):</b> roughly <c>1e-4</c> of the cloud bounding
    /// diagonal without outliers, and roughly <c>2e-3</c> of the cloud diagonal with 20% random background outliers.
    /// </para>
    /// </remarks>
    public sealed class PointCloudRegistration
    {
        const int FpfhBinsPerFeature = 11;
        const int FpfhDim = 33;
        const int DefaultMaxTupleEvaluations = 200000;
        const int MaxAllowedGlobalPoints = 50000;
        const int MaxTuplePoolSize = 320;
        const int MaxTriplePoolSize = 64;
        const int MaxFinePoints = 2500;
        const int MaxFeatureNeighbors = 64;
        const int MaxGlobalHypotheses = 24;
        const int MaxRefinedHypotheses = 16;
        const int VerifySampleLimit = 160;
        const double OrthonormalTol = 1e-6;
        const double MinEigenRatio = 1e-9;

        /// <summary>Options controlling the next call to <see cref="Compute"/>.</summary>
        public PointCloudRegistrationOptions Options { get; set; } = new PointCloudRegistrationOptions();

        /// <summary>Result of the most recent <see cref="Compute"/> call.</summary>
        public PointCloudRegistrationResult Result { get; private set; } = new PointCloudRegistrationResult();

        /// <summary>Internal checkpoint hook for deterministic mid-run cancellation tests.</summary>
        internal Action<string>? PhaseHook { get; set; }

        /// <summary>
        /// Convenience static entry point that registers <paramref name="sourcePoints"/> onto <paramref name="targetPoints"/>
        /// without mutating caller inputs.
        /// </summary>
        public static PointCloudRegistrationResult Register(
            IReadOnlyList<Vector3d> sourcePoints,
            IReadOnlyList<Vector3d> targetPoints,
            IReadOnlyList<Vector3d>? sourceNormals = null,
            IReadOnlyList<Vector3d>? targetNormals = null,
            PointCloudRegistrationOptions? options = null,
            CancellationToken cancellationToken = default)
        {
            var reg = new PointCloudRegistration();
            if (options != null)
                reg.Options = options;
            return reg.Compute(sourcePoints, targetPoints, sourceNormals, targetNormals, cancellationToken);
        }

        /// <summary>
        /// Computes the rigid transform mapping <paramref name="sourcePoints"/> onto <paramref name="targetPoints"/>.
        /// Calling this method resets <see cref="Result"/> and holds no cross-call state, so one instance may be reused safely.
        /// </summary>
        public PointCloudRegistrationResult Compute(
            IReadOnlyList<Vector3d> sourcePoints,
            IReadOnlyList<Vector3d> targetPoints,
            IReadOnlyList<Vector3d>? sourceNormals = null,
            IReadOnlyList<Vector3d>? targetNormals = null,
            CancellationToken cancellationToken = default)
        {
            var result = new PointCloudRegistrationResult();
            Result = result;

            if (cancellationToken.IsCancellationRequested)
                return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");

            string? validationError = ValidateInputs(sourcePoints, targetPoints, sourceNormals, targetNormals, Options);
            if (validationError != null)
                return Fail(result, PointCloudRegistrationStatus.InvalidInput, validationError);

            int srcCount = sourcePoints.Count;
            int dstCount = targetPoints.Count;
            if (srcCount < 3 || dstCount < 3)
                return Fail(result, PointCloudRegistrationStatus.TooFewPoints, "At least 3 points are required in both source and target clouds.");

            var srcRaw = new Vector3d[srcCount];
            var dstRaw = new Vector3d[dstCount];
            Vector3d[]? srcRawN = sourceNormals != null ? new Vector3d[srcCount] : null;
            Vector3d[]? dstRawN = targetNormals != null ? new Vector3d[dstCount] : null;

            string? copyError = CopyAndValidateCloud(sourcePoints, sourceNormals, srcRaw, srcRawN, "source", cancellationToken);
            if (copyError != null)
                return cancellationToken.IsCancellationRequested
                    ? Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.")
                    : Fail(result, PointCloudRegistrationStatus.InvalidInput, copyError);

            copyError = CopyAndValidateCloud(targetPoints, targetNormals, dstRaw, dstRawN, "target", cancellationToken);
            if (copyError != null)
                return cancellationToken.IsCancellationRequested
                    ? Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.")
                    : Fail(result, PointCloudRegistrationStatus.InvalidInput, copyError);

            if (Checkpoint("normalized", cancellationToken))
                return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");

            // Overflow-safe midpoint computation and exact power-of-two scale normalization (supports subnormals and +-1e308).
            ComputeBoundsAndMidpoint(srcRaw, out Vector3d srcMid, out double srcHalfSpan);
            ComputeBoundsAndMidpoint(dstRaw, out Vector3d dstMid, out double dstHalfSpan);
            if (!(srcHalfSpan > 0.0) || !(dstHalfSpan > 0.0))
                return Fail(result, PointCloudRegistrationStatus.DegenerateInput, "Source or target cloud has zero spatial extent.");

            double maxHalfSpan = Math.Max(srcHalfSpan, dstHalfSpan);
            if (!MathUtil.IsFinite(maxHalfSpan) || maxHalfSpan <= 0.0)
                return Fail(result, PointCloudRegistrationStatus.DegenerateInput, "Cloud extent is outside supported finite range.");

            int scaleExp = Exponent(maxHalfSpan);
            var srcNorm = new Vector3d[srcCount];
            var dstNorm = new Vector3d[dstCount];
            for (int i = 0; i < srcCount; ++i) {
                srcNorm[i] = new Vector3d(
                    ScalePow2(srcRaw[i].x - srcMid.x, -scaleExp),
                    ScalePow2(srcRaw[i].y - srcMid.y, -scaleExp),
                    ScalePow2(srcRaw[i].z - srcMid.z, -scaleExp));
            }
            for (int i = 0; i < dstCount; ++i) {
                dstNorm[i] = new Vector3d(
                    ScalePow2(dstRaw[i].x - dstMid.x, -scaleExp),
                    ScalePow2(dstRaw[i].y - dstMid.y, -scaleExp),
                    ScalePow2(dstRaw[i].z - dstMid.z, -scaleExp));
            }

            double normRadiusSpan = ScalePow2(maxHalfSpan, -scaleExp);
            double normDiag = 2.0 * Math.Sqrt(3.0) * normRadiusSpan;

            Matrix3d rInit = Options.InitialRotation ?? Matrix3d.Identity;
            Vector3d tInitNorm = WorldTranslationToNorm(rInit, Options.InitialTranslation, srcMid, dstMid, scaleExp);
            if (!tInitNorm.IsFinite)
                return Fail(result, PointCloudRegistrationStatus.InvalidInput, "Initial translation overflows in the normalized frame.");

            if (!ScalePositiveOption(Options.VoxelSize, scaleExp, "VoxelSize", out double optVoxelNorm, out string? optErr) ||
                !ScalePositiveOption(Options.FeatureRadius, scaleExp, "FeatureRadius", out double optFeatureNorm, out optErr) ||
                !ScalePositiveOption(Options.NormalRadius, scaleExp, "NormalRadius", out double optNormalNorm, out optErr) ||
                !ScalePositiveOption(Options.MaxCorrespondenceDistance, scaleExp, "MaxCorrespondenceDistance", out double optMaxCorrNorm, out optErr) ||
                !ScalePositiveOption(Options.LossScale, scaleExp, "LossScale", out double optLossScaleNorm, out optErr)) {
                return Fail(result, PointCloudRegistrationStatus.InvalidInput, optErr ?? "Option is out of range relative to cloud scale.");
            }

            bool allowParallel = Options.AllowParallel;
            double usedVoxelNorm = optVoxelNorm;
            if (usedVoxelNorm <= 0.0) {
                double spS = EstimateSpacing(srcNorm, allowParallel, cancellationToken);
                double spT = EstimateSpacing(dstNorm, allowParallel, cancellationToken);
                if (cancellationToken.IsCancellationRequested)
                    return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");
                double spacing = (spS > 0.0 && spT > 0.0) ? Math.Min(spS, spT) : Math.Max(spS, spT);
                if (!(spacing > 0.0))
                    spacing = 0.05 * normRadiusSpan;
                usedVoxelNorm = Math.Max(1.0 * spacing, 0.045 * normRadiusSpan);
            }

            double usedNormalRadiusNorm = optNormalNorm;
            double usedFeatureRadiusNorm = optFeatureNorm > 0.0 ? optFeatureNorm : 5.0 * usedVoxelNorm;
            double usedMaxCorrNorm;
            if (optMaxCorrNorm > 0.0) {
                usedMaxCorrNorm = optMaxCorrNorm;
            } else if (Options.Mode == PointCloudRegistrationMode.FineOnly) {
                usedMaxCorrNorm = 0.5 * normRadiusSpan;
            } else {
                usedMaxCorrNorm = Math.Max(3.0 * usedVoxelNorm, 0.16 * normRadiusSpan);
            }

            result.UsedVoxelSize = ScalePow2(usedVoxelNorm, scaleExp);
            result.UsedFeatureRadius = ScalePow2(usedFeatureRadiusNorm, scaleExp);
            result.UsedNormalRadius = ScalePow2(usedNormalRadiusNorm, scaleExp);
            result.UsedMaxCorrespondenceDistance = ScalePow2(usedMaxCorrNorm, scaleExp);

            double cosMaxAngle = Options.MaxNormalAngleDeg >= 180.0
                ? -2.0
                : CoreMath.Cos(Options.MaxNormalAngleDeg * (Math.PI / 180.0));

            Matrix3d rCur = ProjectSO3(rInit);
            Vector3d tCurNorm = tInitNorm;
            Matrix3d rCoarse = rCur;
            Vector3d tCoarseNorm = tCurNorm;
            List<RigidHypothesis>? coarseHypotheses = null;

            // ---- Global Stage (FPFH + FGR) ----
            if (Options.Mode == PointCloudRegistrationMode.GlobalThenFine || Options.Mode == PointCloudRegistrationMode.GlobalOnly) {
                int minGlobal = Math.Max(3, Options.MinCorrespondences);
                if (srcCount < minGlobal || dstCount < minGlobal)
                    return Fail(result, PointCloudRegistrationStatus.TooFewPoints,
                        "Global registration requires at least " + minGlobal + " points in each cloud.");

                double globalVs = usedVoxelNorm;
                DownsampleCapped(srcNorm, srcRawN, ref globalVs, Options.MaxGlobalPoints, out Vector3d[] srcGlobPts, out Vector3d[]? srcGlobNrm, cancellationToken);
                DownsampleCapped(dstNorm, dstRawN, ref globalVs, Options.MaxGlobalPoints, out Vector3d[] dstGlobPts, out Vector3d[]? dstGlobNrm, cancellationToken);
                if (cancellationToken.IsCancellationRequested)
                    return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");

                if ((srcGlobPts.Length < minGlobal || dstGlobPts.Length < minGlobal) && optVoxelNorm <= 0.0) {
                    globalVs = usedVoxelNorm;
                    srcGlobPts = CanonicalSortCloud(srcNorm, srcRawN, out srcGlobNrm);
                    dstGlobPts = CanonicalSortCloud(dstNorm, dstRawN, out dstGlobNrm);
                    if (srcGlobPts.Length > Options.MaxGlobalPoints)
                        DownsampleCapped(srcGlobPts, srcGlobNrm, ref globalVs, Options.MaxGlobalPoints, out srcGlobPts, out srcGlobNrm, cancellationToken);
                    if (dstGlobPts.Length > Options.MaxGlobalPoints)
                        DownsampleCapped(dstGlobPts, dstGlobNrm, ref globalVs, Options.MaxGlobalPoints, out dstGlobPts, out dstGlobNrm, cancellationToken);
                }

                if (srcGlobPts.Length < minGlobal || dstGlobPts.Length < minGlobal)
                    return Fail(result, PointCloudRegistrationStatus.TooFewPoints,
                        "Too few points remain after voxel downsampling for global registration.");

                double effectiveFeatureR = optFeatureNorm > 0.0 ? optFeatureNorm : 5.0 * globalVs;
                result.UsedVoxelSize = ScalePow2(globalVs, scaleExp);
                result.UsedFeatureRadius = ScalePow2(effectiveFeatureR, scaleExp);
                if (optMaxCorrNorm <= 0.0 && globalVs > usedVoxelNorm) {
                    usedMaxCorrNorm = Math.Max(3.0 * globalVs, 0.16 * normRadiusSpan);
                    result.UsedMaxCorrespondenceDistance = ScalePow2(usedMaxCorrNorm, scaleExp);
                }

                var srcGlobTree = new KdTree3d(srcGlobPts);
                var dstGlobTree = new KdTree3d(dstGlobPts);

                Vector3d[] srcN = EnsureNormals(srcGlobPts, srcGlobNrm, srcGlobTree, usedNormalRadiusNorm, Options.NormalNeighbors, allowParallel, out bool[] srcGlobValid, cancellationToken);
                Vector3d[] dstN = EnsureNormals(dstGlobPts, dstGlobNrm, dstGlobTree, usedNormalRadiusNorm, Options.NormalNeighbors, allowParallel, out bool[] dstGlobValid, cancellationToken);
                if (Checkpoint("fpfh", cancellationToken))
                    return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");

                if (CountTrue(srcGlobValid) < minGlobal || CountTrue(dstGlobValid) < minGlobal)
                    return Fail(result, PointCloudRegistrationStatus.DegenerateInput, "Too few non-degenerate normals for FPFH descriptor computation.");

                double[] srcFpfh = ComputeFpfh(srcGlobPts, srcN, srcGlobValid, srcGlobTree, effectiveFeatureR, allowParallel, out bool[] srcHasFpfh, cancellationToken);
                double[] dstFpfh = ComputeFpfh(dstGlobPts, dstN, dstGlobValid, dstGlobTree, effectiveFeatureR, allowParallel, out bool[] dstHasFpfh, cancellationToken);
                if (cancellationToken.IsCancellationRequested)
                    return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");

                int[] srcValidIdx = CollectValidIndices(srcGlobValid, srcHasFpfh);
                int[] dstValidIdx = CollectValidIndices(dstGlobValid, dstHasFpfh);
                if (srcValidIdx.Length < minGlobal || dstValidIdx.Length < minGlobal)
                    return Fail(result, PointCloudRegistrationStatus.DegenerateInput, "Too few valid FPFH descriptors for global registration.");

                Correspondence[] corrs = MatchFpfh(srcFpfh, dstFpfh, srcValidIdx, dstValidIdx, minGlobal, allowParallel, cancellationToken);
                if (Checkpoint("fgr", cancellationToken))
                    return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");

                result.CorrespondenceCount = corrs.Length;
                if (corrs.Length < minGlobal)
                    return Fail(result, PointCloudRegistrationStatus.InsufficientCorrespondences,
                        "Insufficient FPFH correspondences: found " + corrs.Length + ", required " + minGlobal + ".");

                int maxTupleEvals = Options.MaxTupleEvaluations > 0 ? Options.MaxTupleEvaluations : DefaultMaxTupleEvaluations;
                bool okGlobal = RunFastGlobalRegistration(
                    srcGlobPts, srcN, srcGlobValid, srcGlobTree,
                    dstGlobPts, dstN, dstGlobValid, dstGlobTree,
                    corrs, globalVs, normDiag, Options.TupleScale, cosMaxAngle, Options.GlobalMaxIterations,
                    minGlobal, maxTupleEvals, rInit, tInitNorm,
                    out rCoarse, out tCoarseNorm, out coarseHypotheses,
                    out int tupleCount, out int tupleEvals, out bool budgetExhausted, out int globalIters,
                    cancellationToken, PhaseHook);

                result.TupleCount = tupleCount;
                result.TupleEvaluations = tupleEvals;
                result.TupleBudgetExhausted = budgetExhausted;
                result.GlobalIterations = globalIters;

                if (cancellationToken.IsCancellationRequested)
                    return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");

                if (budgetExhausted) {
                    result.Status = PointCloudRegistrationStatus.BudgetExceeded;
                    result.Message = "Global tuple search exhausted MaxTupleEvaluations (" + maxTupleEvals + ").";
                    SetFinalTransforms(result, rCoarse, tCoarseNorm, rCoarse, tCoarseNorm, srcMid, dstMid, scaleExp);
                    return result;
                }

                if (!okGlobal)
                    return Fail(result, PointCloudRegistrationStatus.InsufficientCorrespondences,
                        "Fast Global Registration could not establish a consistent rigid transform.");

                rCur = rCoarse;
                tCurNorm = tCoarseNorm;

                if (Options.Mode == PointCloudRegistrationMode.GlobalOnly) {
                    double globSpacing = Math.Max(
                        EstimateSpacing(srcGlobPts, allowParallel, cancellationToken),
                        EstimateSpacing(dstGlobPts, allowParallel, cancellationToken));
                    if (!(globSpacing > 0.0)) globSpacing = globalVs;

                    var globVerified = new List<VerifiedHypothesis>(coarseHypotheses.Count + 10);
                    for (int hi = 0; hi < coarseHypotheses.Count; ++hi) {
                        if (cancellationToken.IsCancellationRequested)
                            return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");
                        RigidHypothesis h = coarseHypotheses[hi];
                        AlignmentVerification v = VerifyAlignment(
                            srcGlobPts, srcN, srcGlobValid, srcGlobTree,
                            dstGlobPts, dstN, dstGlobValid, dstGlobTree,
                            h.R, h.T, globSpacing, globalVs, normDiag, usedMaxCorrNorm,
                            cosMaxAngle, Options.MaxNormalAngleDeg, isGlobalOnly: true, allowParallel, cancellationToken);
                        AddOrUpdateVerifiedHypothesis(globVerified, h.R, h.T, h.R, h.T, v, converged: true, iters: 0, normDiag);
                    }
                    if (cancellationToken.IsCancellationRequested)
                        return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");

                    SortVerifiedHypotheses(globVerified);
                    if (globVerified.Count > 0) {
                        VerifiedHypothesis bestG = globVerified[0];
                        var symProbesG = GenerateSymmetryProbes(bestG.R, bestG.T, bestG.Verify.InlierCentroid, bestG.Verify.InlierPcaBasis);
                        AppendFullCloudFlipProbes(symProbesG, srcGlobPts, srcGlobValid, dstGlobPts, dstGlobValid, bestG.R, bestG.T);
                        for (int pi = 0; pi < symProbesG.Count; ++pi) {
                            if (cancellationToken.IsCancellationRequested)
                                return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");
                            var probe = symProbesG[pi];
                            AlignmentVerification vp = VerifyAlignment(
                                srcGlobPts, srcN, srcGlobValid, srcGlobTree,
                                dstGlobPts, dstN, dstGlobValid, dstGlobTree,
                                probe.R, probe.T, globSpacing, globalVs, normDiag, usedMaxCorrNorm,
                                cosMaxAngle, Options.MaxNormalAngleDeg, isGlobalOnly: true, allowParallel, cancellationToken);
                            AddOrUpdateVerifiedHypothesis(globVerified, probe.R, probe.T, probe.R, probe.T, vp, converged: true, iters: 0, normDiag);
                        }
                        SortVerifiedHypotheses(globVerified);
                        bestG = globVerified[0];
                        rCoarse = bestG.R;
                        tCoarseNorm = bestG.T;
                        rCur = rCoarse;
                        tCurNorm = tCoarseNorm;
                    }

                    EvaluateMetrics(srcGlobPts, srcN, srcGlobValid, dstGlobPts, dstN, dstGlobValid, dstGlobTree,
                        rCur, tCurNorm, usedMaxCorrNorm, cosMaxAngle, scaleExp,
                        out int inliersG, out int totalG, out double rmseG, out double p2pRmseG);

                    result.InlierCount = inliersG;
                    result.InlierRatio = totalG > 0 ? (double)inliersG / totalG : 0.0;
                    result.Rmse = rmseG;
                    result.PointToPlaneRmse = p2pRmseG;

                    if (!SetFinalTransforms(result, rCoarse, tCoarseNorm, rCur, tCurNorm, srcMid, dstMid, scaleExp))
                        return Fail(result, PointCloudRegistrationStatus.InvalidInput, "Computed translation overflows finite double range.");

                    if (inliersG < 3 || globVerified.Count == 0)
                        return Fail(result, PointCloudRegistrationStatus.InsufficientCorrespondences,
                            "Global registration produced fewer than 3 inlier correspondences.");

                    if (!MathUtil.IsFinite(rmseG) || !MathUtil.IsFinite(p2pRmseG))
                        return Fail(result, PointCloudRegistrationStatus.InvalidInput, "Computed global RMSE is not finite.");

                    AlignmentVerification? runnerUpG = FindBestDistinctRunnerUp(globVerified, normDiag);
                    EvaluateAcceptance(
                        result, globVerified[0].Verify, runnerUpG,
                        CountTrue(srcGlobValid), CountTrue(dstGlobValid),
                        globSpacing, normDiag, usedMaxCorrNorm,
                        Options.MinCorrespondences, Options.Loss,
                        isGlobalOnly: true, checkDistinctCompetitor: true);
                    return result;
                }
            }

            // ---- Fine Stage (Symmetric Point-to-Plane ICP, Rusinkiewicz 2019) ----
            Vector3d[] srcFinePts;
            Vector3d[]? srcFineNrm;
            Vector3d[] dstFinePts;
            Vector3d[]? dstFineNrm;

            if (srcCount <= MaxFinePoints) {
                srcFinePts = srcNorm;
                srcFineNrm = srcRawN;
            } else {
                double fineVs = 0.5 * usedVoxelNorm;
                DownsampleCapped(srcNorm, srcRawN, ref fineVs, MaxFinePoints, out srcFinePts, out srcFineNrm, cancellationToken);
            }

            if (dstCount <= MaxFinePoints) {
                dstFinePts = dstNorm;
                dstFineNrm = dstRawN;
            } else {
                double fineVs = 0.5 * usedVoxelNorm;
                DownsampleCapped(dstNorm, dstRawN, ref fineVs, MaxFinePoints, out dstFinePts, out dstFineNrm, cancellationToken);
            }

            if (Checkpoint("icp", cancellationToken))
                return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");

            var srcFineTree = new KdTree3d(srcFinePts);
            var dstFineTree = new KdTree3d(dstFinePts);

            Vector3d[] srcFineN = EnsureNormals(srcFinePts, srcFineNrm, srcFineTree, usedNormalRadiusNorm, Options.NormalNeighbors, allowParallel, out bool[] srcFineValid, cancellationToken);
            Vector3d[] dstFineN = EnsureNormals(dstFinePts, dstFineNrm, dstFineTree, usedNormalRadiusNorm, Options.NormalNeighbors, allowParallel, out bool[] dstFineValid, cancellationToken);
            if (cancellationToken.IsCancellationRequested)
                return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");

            int srcFineValidCount = CountTrue(srcFineValid);
            int dstFineValidCount = CountTrue(dstFineValid);
            if (srcFineValidCount < 3 || dstFineValidCount < 3)
                return Fail(result, PointCloudRegistrationStatus.DegenerateInput, "Too few non-degenerate normals for symmetric point-to-plane ICP.");

            double fineSpS = EstimateSpacing(srcFinePts, allowParallel, cancellationToken);
            double fineSpT = EstimateSpacing(dstFinePts, allowParallel, cancellationToken);
            if (cancellationToken.IsCancellationRequested)
                return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");
            double fineSpacing = Math.Max(fineSpS, fineSpT);
            if (!(fineSpacing > 0.0)) fineSpacing = usedVoxelNorm;

            bool converged;
            int icpIters;
            bool insufficientInliers;
            AlignmentVerification bestVerify;
            AlignmentVerification? runnerUpVerify = null;

            if (Options.Mode == PointCloudRegistrationMode.GlobalThenFine && coarseHypotheses != null && coarseHypotheses.Count > 0) {
                int screenIters = Math.Min(Options.FineMaxIterations, 20);
                var verified = new List<VerifiedHypothesis>(coarseHypotheses.Count + 12);

                for (int hi = 0; hi < coarseHypotheses.Count; ++hi) {
                    if (cancellationToken.IsCancellationRequested)
                        return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");
                    RigidHypothesis seed = coarseHypotheses[hi];
                    Matrix3d rH = seed.R;
                    Vector3d tH = seed.T;
                    bool convH = RunSymmetricIcp(
                        srcFinePts, srcFineN, srcFineValid,
                        dstFinePts, dstFineN, dstFineValid, dstFineTree,
                        ref rH, ref tH,
                        usedMaxCorrNorm, cosMaxAngle, normDiag,
                        Options.Loss, optLossScaleNorm,
                        screenIters,
                        Options.RelativeRotationTolerance, Options.RelativeTranslationTolerance,
                        allowParallel,
                        out int itersH, out bool insufH,
                        cancellationToken, hi == 0 ? PhaseHook : null);
                    if (cancellationToken.IsCancellationRequested)
                        return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");
                    if (insufH) continue;

                    AlignmentVerification vH = VerifyAlignment(
                        srcFinePts, srcFineN, srcFineValid, srcFineTree,
                        dstFinePts, dstFineN, dstFineValid, dstFineTree,
                        rH, tH, fineSpacing, usedVoxelNorm, normDiag, usedMaxCorrNorm,
                        cosMaxAngle, Options.MaxNormalAngleDeg, isGlobalOnly: false, allowParallel, cancellationToken);
                    AddOrUpdateVerifiedHypothesis(verified, seed.R, seed.T, rH, tH, vH, convH, itersH, normDiag);
                }

                if (cancellationToken.IsCancellationRequested)
                    return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");

                if (verified.Count == 0) {
                    result.Iterations = 0;
                    SetFinalTransforms(result, rCoarse, tCoarseNorm, rCur, tCurNorm, srcMid, dstMid, scaleExp);
                    return Fail(result, PointCloudRegistrationStatus.InsufficientCorrespondences,
                        "Symmetric ICP found fewer than 3 valid correspondences across global hypotheses.");
                }

                SortVerifiedHypotheses(verified);

                // Finish full ICP on the winning screened candidate before probing symmetries.
                VerifiedHypothesis winner = verified[0];
                if (!winner.Converged && winner.Iters < Options.FineMaxIterations) {
                    Matrix3d rW = winner.R;
                    Vector3d tW = winner.T;
                    bool convMore = RunSymmetricIcp(
                        srcFinePts, srcFineN, srcFineValid,
                        dstFinePts, dstFineN, dstFineValid, dstFineTree,
                        ref rW, ref tW,
                        usedMaxCorrNorm, cosMaxAngle, normDiag,
                        Options.Loss, optLossScaleNorm,
                        Options.FineMaxIterations - winner.Iters,
                        Options.RelativeRotationTolerance, Options.RelativeTranslationTolerance,
                        allowParallel,
                        out int extraIters, out bool insufW,
                        cancellationToken, null);
                    if (cancellationToken.IsCancellationRequested)
                        return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");
                    if (!insufW) {
                        AlignmentVerification vW = VerifyAlignment(
                            srcFinePts, srcFineN, srcFineValid, srcFineTree,
                            dstFinePts, dstFineN, dstFineValid, dstFineTree,
                            rW, tW, fineSpacing, usedVoxelNorm, normDiag, usedMaxCorrNorm,
                            cosMaxAngle, Options.MaxNormalAngleDeg, isGlobalOnly: false, allowParallel, cancellationToken);
                        winner = new VerifiedHypothesis {
                            CoarseR = winner.CoarseR,
                            CoarseT = winner.CoarseT,
                            R = rW,
                            T = tW,
                            Verify = vW,
                            Converged = convMore,
                            Iters = winner.Iters + extraIters
                        };
                        verified[0] = winner;
                    }
                }

                // Probe deterministic discrete/axial symmetries around the winning overlap frame.
                int probeSCount = Math.Min(srcFinePts.Length, VerifySampleLimit);
                int probeTCount = Math.Min(dstFinePts.Length, VerifySampleLimit);
                var probeSIdx = BuildStridedIndices(srcFinePts.Length, probeSCount);
                var probeTIdx = BuildStridedIndices(dstFinePts.Length, probeTCount);
                double probeRadius = Math.Min(usedMaxCorrNorm, Math.Max(3.0 * fineSpacing, 0.04 * normDiag));
                RigidHypothesis winCoarseScore = ScoreHypothesisBidir(
                    srcFinePts, srcFineN, srcFineTree, dstFinePts, dstFineN, dstFineTree,
                    probeSIdx, probeTIdx, probeRadius, cosMaxAngle, winner.R, winner.T);

                var symProbes = GenerateSymmetryProbes(winner.R, winner.T, winner.Verify.InlierCentroid, winner.Verify.InlierPcaBasis);
                int inlierProbeCount = symProbes.Count;
                AppendFullCloudFlipProbes(symProbes, srcFinePts, srcFineValid, dstFinePts, dstFineValid, winner.R, winner.T);
                int probeIters = Math.Min(Options.FineMaxIterations, 25);
                for (int pi = 0; pi < symProbes.Count; ++pi) {
                    if (cancellationToken.IsCancellationRequested)
                        return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");
                    var probe = symProbes[pi];
                    bool isFlipProbe = pi < 3 || pi >= inlierProbeCount;
                    if (!isFlipProbe) {
                        RigidHypothesis pScore = ScoreHypothesisBidir(
                            srcFinePts, srcFineN, srcFineTree, dstFinePts, dstFineN, dstFineTree,
                            probeSIdx, probeTIdx, probeRadius, cosMaxAngle, probe.R, probe.T);
                        if (pScore.Inliers < (int)(0.30 * winCoarseScore.Inliers) && winner.Verify.QualityScore >= 0.80)
                            continue;
                    }

                    Matrix3d rP = probe.R;
                    Vector3d tP = probe.T;
                    bool convP = RunSymmetricIcp(
                        srcFinePts, srcFineN, srcFineValid,
                        dstFinePts, dstFineN, dstFineValid, dstFineTree,
                        ref rP, ref tP,
                        usedMaxCorrNorm, cosMaxAngle, normDiag,
                        Options.Loss, optLossScaleNorm,
                        probeIters,
                        Options.RelativeRotationTolerance, Options.RelativeTranslationTolerance,
                        allowParallel,
                        out int itersP, out bool insufP,
                        cancellationToken, null);
                    if (cancellationToken.IsCancellationRequested)
                        return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");
                    if (insufP) continue;

                    AlignmentVerification vP = VerifyAlignment(
                        srcFinePts, srcFineN, srcFineValid, srcFineTree,
                        dstFinePts, dstFineN, dstFineValid, dstFineTree,
                        rP, tP, fineSpacing, usedVoxelNorm, normDiag, usedMaxCorrNorm,
                        cosMaxAngle, Options.MaxNormalAngleDeg, isGlobalOnly: false, allowParallel, cancellationToken);
                    AddOrUpdateVerifiedHypothesis(verified, probe.R, probe.T, rP, tP, vP, convP, itersP, normDiag);
                }

                SortVerifiedHypotheses(verified);
                winner = verified[0];
                if (!winner.Converged && winner.Iters < Options.FineMaxIterations) {
                    Matrix3d rW = winner.R;
                    Vector3d tW = winner.T;
                    bool convMore = RunSymmetricIcp(
                        srcFinePts, srcFineN, srcFineValid,
                        dstFinePts, dstFineN, dstFineValid, dstFineTree,
                        ref rW, ref tW,
                        usedMaxCorrNorm, cosMaxAngle, normDiag,
                        Options.Loss, optLossScaleNorm,
                        Options.FineMaxIterations - winner.Iters,
                        Options.RelativeRotationTolerance, Options.RelativeTranslationTolerance,
                        allowParallel,
                        out int extraIters, out bool insufW,
                        cancellationToken, null);
                    if (cancellationToken.IsCancellationRequested)
                        return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");
                    if (!insufW) {
                        AlignmentVerification vW = VerifyAlignment(
                            srcFinePts, srcFineN, srcFineValid, srcFineTree,
                            dstFinePts, dstFineN, dstFineValid, dstFineTree,
                            rW, tW, fineSpacing, usedVoxelNorm, normDiag, usedMaxCorrNorm,
                            cosMaxAngle, Options.MaxNormalAngleDeg, isGlobalOnly: false, allowParallel, cancellationToken);
                        winner = new VerifiedHypothesis {
                            CoarseR = winner.CoarseR,
                            CoarseT = winner.CoarseT,
                            R = rW,
                            T = tW,
                            Verify = vW,
                            Converged = convMore,
                            Iters = winner.Iters + extraIters
                        };
                        verified[0] = winner;
                    }
                }

                // Also give a strong un-converged distinct runner-up its remaining iterations for a fair uniqueness check.
                for (int ri = 1; ri < verified.Count; ++ri) {
                    VerifiedHypothesis cand = verified[ri];
                    if (!IsDistinctPose(winner.R, winner.T, cand.R, cand.T, normDiag))
                        continue;
                    if (!cand.Converged && cand.Iters < Options.FineMaxIterations && cand.Verify.QualityScore >= 0.70 * winner.Verify.QualityScore) {
                        Matrix3d rR = cand.R;
                        Vector3d tR = cand.T;
                        bool convR = RunSymmetricIcp(
                            srcFinePts, srcFineN, srcFineValid,
                            dstFinePts, dstFineN, dstFineValid, dstFineTree,
                            ref rR, ref tR,
                            usedMaxCorrNorm, cosMaxAngle, normDiag,
                            Options.Loss, optLossScaleNorm,
                            Options.FineMaxIterations - cand.Iters,
                            Options.RelativeRotationTolerance, Options.RelativeTranslationTolerance,
                            allowParallel,
                            out int extraR, out bool insufR,
                            cancellationToken, null);
                        if (cancellationToken.IsCancellationRequested)
                            return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");
                        if (!insufR) {
                            AlignmentVerification vR = VerifyAlignment(
                                srcFinePts, srcFineN, srcFineValid, srcFineTree,
                                dstFinePts, dstFineN, dstFineValid, dstFineTree,
                                rR, tR, fineSpacing, usedVoxelNorm, normDiag, usedMaxCorrNorm,
                                cosMaxAngle, Options.MaxNormalAngleDeg, isGlobalOnly: false, allowParallel, cancellationToken);
                            verified[ri] = new VerifiedHypothesis {
                                CoarseR = cand.CoarseR,
                                CoarseT = cand.CoarseT,
                                R = rR,
                                T = tR,
                                Verify = vR,
                                Converged = convR,
                                Iters = cand.Iters + extraR
                            };
                        }
                    }
                    break;
                }

                SortVerifiedHypotheses(verified);
                winner = verified[0];
                rCoarse = winner.CoarseR;
                tCoarseNorm = winner.CoarseT;
                rCur = winner.R;
                tCurNorm = winner.T;
                converged = winner.Converged;
                icpIters = winner.Iters;
                insufficientInliers = false;
                bestVerify = winner.Verify;
                runnerUpVerify = FindBestDistinctRunnerUp(verified, normDiag);
            } else {
                converged = RunSymmetricIcp(
                    srcFinePts, srcFineN, srcFineValid,
                    dstFinePts, dstFineN, dstFineValid, dstFineTree,
                    ref rCur, ref tCurNorm,
                    usedMaxCorrNorm, cosMaxAngle, normDiag,
                    Options.Loss, optLossScaleNorm,
                    Options.FineMaxIterations,
                    Options.RelativeRotationTolerance, Options.RelativeTranslationTolerance,
                    allowParallel,
                    out icpIters, out insufficientInliers,
                    cancellationToken, PhaseHook);

                if (cancellationToken.IsCancellationRequested)
                    return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");

                bestVerify = VerifyAlignment(
                    srcFinePts, srcFineN, srcFineValid, srcFineTree,
                    dstFinePts, dstFineN, dstFineValid, dstFineTree,
                    rCur, tCurNorm, fineSpacing, usedVoxelNorm, normDiag, usedMaxCorrNorm,
                    cosMaxAngle, Options.MaxNormalAngleDeg, isGlobalOnly: false, allowParallel, cancellationToken);
            }

            result.Iterations = icpIters;

            if (cancellationToken.IsCancellationRequested)
                return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");

            EvaluateMetrics(srcFinePts, srcFineN, srcFineValid, dstFinePts, dstFineN, dstFineValid, dstFineTree,
                rCur, tCurNorm, usedMaxCorrNorm, cosMaxAngle, scaleExp,
                out int inliers, out int totalEval, out double rmse, out double planeRmse);

            result.InlierCount = inliers;
            result.InlierRatio = totalEval > 0 ? (double)inliers / totalEval : 0.0;
            result.Rmse = rmse;
            result.PointToPlaneRmse = planeRmse;

            if (!SetFinalTransforms(result, rCoarse, tCoarseNorm, rCur, tCurNorm, srcMid, dstMid, scaleExp))
                return Fail(result, PointCloudRegistrationStatus.InvalidInput, "Computed translation overflows finite double range.");

            if (insufficientInliers || inliers < 3)
                return Fail(result, PointCloudRegistrationStatus.InsufficientCorrespondences,
                    "Symmetric ICP found fewer than 3 valid correspondences.");

            if (!MathUtil.IsFinite(rmse) || !MathUtil.IsFinite(planeRmse))
                return Fail(result, PointCloudRegistrationStatus.InvalidInput, "Computed ICP RMSE is not finite.");

            if (!converged) {
                bool isUnderconstrained = bestVerify.BidirTightFrac >= 0.18 && bestVerify.HessianCondRatio < 2e-3;
                bool hasTiedCompetitor = Options.Mode == PointCloudRegistrationMode.GlobalThenFine &&
                    runnerUpVerify.HasValue &&
                    bestVerify.QualityScore > 0.0 &&
                    runnerUpVerify.Value.BidirTightFrac >= 0.15 &&
                    runnerUpVerify.Value.QualityScore >= CompetitorRatioThreshold(bestVerify.BidirTightFrac) * bestVerify.QualityScore;
                if (isUnderconstrained || hasTiedCompetitor) {
                    result.Status = PointCloudRegistrationStatus.Ambiguous;
                    result.Message = isUnderconstrained
                        ? "Overlapping surface geometry does not uniquely constrain all 6 rigid degrees of freedom."
                        : "Multiple distinct rigid poses achieve comparable surface fit (symmetric or ambiguous overlap).";
                    return result;
                }
                result.Status = PointCloudRegistrationStatus.NotConverged;
                result.Message = "Symmetric point-to-plane ICP reached maximum iterations (" + Options.FineMaxIterations + ") before converging.";
                return result;
            }

            EvaluateAcceptance(
                result, bestVerify, runnerUpVerify,
                srcFineValidCount, dstFineValidCount,
                fineSpacing, normDiag, usedMaxCorrNorm,
                Options.MinCorrespondences, Options.Loss,
                isGlobalOnly: false,
                checkDistinctCompetitor: Options.Mode == PointCloudRegistrationMode.GlobalThenFine);

            if (result.IsSuccess && (Options.Mode == PointCloudRegistrationMode.GlobalThenFine || Options.Loss != RegistrationRobustLoss.None)) {
                EvaluateSurfaceConsistency(
                    result,
                    srcFinePts, srcFineN, srcFineValid,
                    dstFinePts, dstFineN, dstFineValid,
                    rCur, tCurNorm, normDiag,
                    cosMaxAngle, Options.MaxNormalAngleDeg,
                    allowParallel, cancellationToken);
                if (cancellationToken.IsCancellationRequested)
                    return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");
            }
            return result;
        }

        bool Checkpoint(string name, CancellationToken ct)
        {
            PhaseHook?.Invoke(name);
            return ct.IsCancellationRequested;
        }

        // ---- Validation & Normalization ----

        static PointCloudRegistrationResult Fail(PointCloudRegistrationResult result, PointCloudRegistrationStatus status, string message)
        {
            result.Status = status;
            result.Message = message;
            result.Rotation = Matrix3d.Identity;
            result.Translation = Vector3d.Zero;
            result.RotationQuaternion = Quaterniond.Identity;
            result.CoarseRotation = Matrix3d.Identity;
            result.CoarseTranslation = Vector3d.Zero;
            result.CoarseRotationQuaternion = Quaterniond.Identity;
            result.Rmse = double.NaN;
            result.PointToPlaneRmse = double.NaN;
            result.InlierCount = 0;
            result.InlierRatio = 0.0;
            result.TupleBudgetExhausted = false;
            return result;
        }

        static string? ValidateInputs(
            IReadOnlyList<Vector3d>? sourcePoints,
            IReadOnlyList<Vector3d>? targetPoints,
            IReadOnlyList<Vector3d>? sourceNormals,
            IReadOnlyList<Vector3d>? targetNormals,
            PointCloudRegistrationOptions? options)
        {
            if (options == null) return "Options is null.";
            if (sourcePoints == null) return "sourcePoints is null.";
            if (targetPoints == null) return "targetPoints is null.";
            if (sourceNormals != null && sourceNormals.Count != sourcePoints.Count)
                return "sourceNormals length does not match sourcePoints length.";
            if (targetNormals != null && targetNormals.Count != targetPoints.Count)
                return "targetNormals length does not match targetPoints length.";

            if (!Enum.IsDefined(typeof(PointCloudRegistrationMode), options.Mode))
                return "Invalid Mode enum value.";
            if (!Enum.IsDefined(typeof(RegistrationRobustLoss), options.Loss))
                return "Invalid Loss enum value.";

            if (!MathUtil.IsFinite(options.VoxelSize) || options.VoxelSize < 0.0)
                return "VoxelSize must be finite and non-negative.";
            if (!MathUtil.IsFinite(options.FeatureRadius) || options.FeatureRadius < 0.0)
                return "FeatureRadius must be finite and non-negative.";
            if (!MathUtil.IsFinite(options.NormalRadius) || options.NormalRadius < 0.0)
                return "NormalRadius must be finite and non-negative.";
            if (options.NormalNeighbors < 4 || options.NormalNeighbors > 256)
                return "NormalNeighbors must be in [4, 256].";
            if (!MathUtil.IsFinite(options.MaxCorrespondenceDistance) || options.MaxCorrespondenceDistance < 0.0)
                return "MaxCorrespondenceDistance must be finite and non-negative.";
            if (!MathUtil.IsFinite(options.MaxNormalAngleDeg) || options.MaxNormalAngleDeg < 0.0 || options.MaxNormalAngleDeg > 180.0)
                return "MaxNormalAngleDeg must be finite and in [0, 180].";
            if (!MathUtil.IsFinite(options.TupleScale) || options.TupleScale <= 0.0 || options.TupleScale > 1.0)
                return "TupleScale must be finite and in (0, 1].";
            if (options.GlobalMaxIterations <= 0)
                return "GlobalMaxIterations must be positive.";
            if (options.FineMaxIterations <= 0)
                return "FineMaxIterations must be positive.";
            if (!MathUtil.IsFinite(options.RelativeRotationTolerance) || options.RelativeRotationTolerance < 0.0)
                return "RelativeRotationTolerance must be finite and non-negative.";
            if (!MathUtil.IsFinite(options.RelativeTranslationTolerance) || options.RelativeTranslationTolerance < 0.0)
                return "RelativeTranslationTolerance must be finite and non-negative.";
            if (!MathUtil.IsFinite(options.LossScale) || options.LossScale < 0.0)
                return "LossScale must be finite and non-negative.";
            if (options.MinCorrespondences < 3)
                return "MinCorrespondences must be at least 3.";
            if (options.MaxGlobalPoints < 10 || options.MaxGlobalPoints > MaxAllowedGlobalPoints)
                return "MaxGlobalPoints must be in [10, " + MaxAllowedGlobalPoints + "].";
            if (options.MaxTupleEvaluations < 0)
                return "MaxTupleEvaluations must be non-negative.";
            if (!options.InitialTranslation.IsFinite)
                return "InitialTranslation must be finite.";
            if (options.InitialRotation.HasValue && !IsOrthonormalRotation(options.InitialRotation.Value, OrthonormalTol))
                return "InitialRotation must be a finite orthonormal matrix with determinant +1.";

            return null;
        }

        static bool ScalePositiveOption(double value, int scaleExp, string name, out double scaled, out string? error)
        {
            error = null;
            if (value == 0.0) {
                scaled = 0.0;
                return true;
            }
            scaled = ScalePow2(value, -scaleExp);
            if (!MathUtil.IsFinite(scaled) || !(scaled > 0.0)) {
                error = name + " is outside the representable range relative to cloud scale.";
                return false;
            }
            return true;
        }

        static string? CopyAndValidateCloud(
            IReadOnlyList<Vector3d> pts,
            IReadOnlyList<Vector3d>? nrm,
            Vector3d[] dstPts,
            Vector3d[]? dstNrm,
            string label,
            CancellationToken ct)
        {
            for (int i = 0; i < pts.Count; ++i) {
                if (ct.IsCancellationRequested)
                    return "cancelled";
                Vector3d p = pts[i];
                if (!p.IsFinite)
                    return "Non-finite " + label + " point at index " + i + ".";
                dstPts[i] = p;
                if (nrm != null && dstNrm != null) {
                    Vector3d v = nrm[i];
                    if (!v.IsFinite)
                        return "Non-finite " + label + " normal at index " + i + ".";
                    if (!SafeNormalize(v, out Vector3d unit))
                        return "Zero-length " + label + " normal at index " + i + ".";
                    dstNrm[i] = unit;
                }
            }
            return null;
        }

        static void ComputeBoundsAndMidpoint(Vector3d[] pts, out Vector3d mid, out double maxHalfSpan)
        {
            double minX = pts[0].x, maxX = pts[0].x;
            double minY = pts[0].y, maxY = pts[0].y;
            double minZ = pts[0].z, maxZ = pts[0].z;
            for (int i = 1; i < pts.Length; ++i) {
                Vector3d p = pts[i];
                if (p.x < minX) minX = p.x;
                if (p.x > maxX) maxX = p.x;
                if (p.y < minY) minY = p.y;
                if (p.y > maxY) maxY = p.y;
                if (p.z < minZ) minZ = p.z;
                if (p.z > maxZ) maxZ = p.z;
            }
            mid = new Vector3d(
                0.5 * minX + 0.5 * maxX,
                0.5 * minY + 0.5 * maxY,
                0.5 * minZ + 0.5 * maxZ);
            double hx = 0.5 * maxX - 0.5 * minX;
            double hy = 0.5 * maxY - 0.5 * minY;
            double hz = 0.5 * maxZ - 0.5 * minZ;
            maxHalfSpan = Math.Max(hx, Math.Max(hy, hz));
        }

        static Vector3d WorldTranslationToNorm(Matrix3d r, Vector3d tWorld, Vector3d srcMid, Vector3d dstMid, int scaleExp)
        {
            double maxMag = Math.Max(srcMid.MaxAbs, Math.Max(dstMid.MaxAbs, tWorld.MaxAbs));
            if (maxMag == 0.0)
                return Vector3d.Zero;
            int shiftExp = Exponent(maxMag);
            var sS = new Vector3d(ScalePow2(srcMid.x, -shiftExp), ScalePow2(srcMid.y, -shiftExp), ScalePow2(srcMid.z, -shiftExp));
            var dS = new Vector3d(ScalePow2(dstMid.x, -shiftExp), ScalePow2(dstMid.y, -shiftExp), ScalePow2(dstMid.z, -shiftExp));
            var tS = new Vector3d(ScalePow2(tWorld.x, -shiftExp), ScalePow2(tWorld.y, -shiftExp), ScalePow2(tWorld.z, -shiftExp));
            Vector3d res = (r * sS - dS) + tS;
            return new Vector3d(
                ScalePow2(res.x, shiftExp - scaleExp),
                ScalePow2(res.y, shiftExp - scaleExp),
                ScalePow2(res.z, shiftExp - scaleExp));
        }

        static bool NormTranslationToWorld(Matrix3d r, Vector3d tNorm, Vector3d srcMid, Vector3d dstMid, int scaleExp, out Vector3d tWorld)
        {
            var tScaled = new Vector3d(
                ScalePow2(tNorm.x, scaleExp),
                ScalePow2(tNorm.y, scaleExp),
                ScalePow2(tNorm.z, scaleExp));
            double maxMag = Math.Max(srcMid.MaxAbs, Math.Max(dstMid.MaxAbs, tScaled.MaxAbs));
            if (maxMag == 0.0) {
                tWorld = Vector3d.Zero;
                return true;
            }
            if (!MathUtil.IsFinite(maxMag)) {
                tWorld = Vector3d.Zero;
                return false;
            }
            int shiftExp = Exponent(maxMag);
            var sS = new Vector3d(ScalePow2(srcMid.x, -shiftExp), ScalePow2(srcMid.y, -shiftExp), ScalePow2(srcMid.z, -shiftExp));
            var dS = new Vector3d(ScalePow2(dstMid.x, -shiftExp), ScalePow2(dstMid.y, -shiftExp), ScalePow2(dstMid.z, -shiftExp));
            var tS = new Vector3d(ScalePow2(tScaled.x, -shiftExp), ScalePow2(tScaled.y, -shiftExp), ScalePow2(tScaled.z, -shiftExp));
            Vector3d res = (dS - r * sS) + tS;
            tWorld = new Vector3d(
                ScalePow2(res.x, shiftExp),
                ScalePow2(res.y, shiftExp),
                ScalePow2(res.z, shiftExp));
            return tWorld.IsFinite;
        }

        static bool SetFinalTransforms(
            PointCloudRegistrationResult result,
            Matrix3d rCoarse, Vector3d tCoarseNorm,
            Matrix3d rFinal, Vector3d tFinalNorm,
            Vector3d srcMid, Vector3d dstMid, int scaleExp)
        {
            if (!IsMatrixFinite(rCoarse) || !IsMatrixFinite(rFinal))
                return false;
            if (!NormTranslationToWorld(rCoarse, tCoarseNorm, srcMid, dstMid, scaleExp, out Vector3d tCoarseWorld))
                return false;
            if (!NormTranslationToWorld(rFinal, tFinalNorm, srcMid, dstMid, scaleExp, out Vector3d tFinalWorld))
                return false;

            Quaterniond qCoarse = new Quaterniond(rCoarse);
            qCoarse.Normalize();
            Quaterniond qFinal = new Quaterniond(rFinal);
            qFinal.Normalize();
            if (qCoarse.w < 0.0) qCoarse = -qCoarse;
            if (qFinal.w < 0.0) qFinal = -qFinal;

            result.CoarseRotation = rCoarse;
            result.CoarseTranslation = tCoarseWorld;
            result.CoarseRotationQuaternion = qCoarse;
            result.Rotation = rFinal;
            result.Translation = tFinalWorld;
            result.RotationQuaternion = qFinal;
            return true;
        }

        static double EstimateSpacing(Vector3d[] pts, bool allowParallel, CancellationToken ct)
        {
            int n = pts.Length;
            int k = Math.Min(n, 7);
            if (k < 2) return 0.0;

            var tree = new KdTree3d(pts);
            int sampleCount = Math.Min(n, 256);
            var d6 = new double[sampleCount];

            Action<int, NeighborWork> body = (s, work) => {
                if (ct.IsCancellationRequested) return;
                int idx = sampleCount == n ? s : (int)((long)s * n / sampleCount);
                int found = tree.FindKNearest(pts[idx], k, work.Indices, work.DistSq);
                d6[s] = found >= 2 ? Math.Sqrt(work.DistSq[found - 1]) : 0.0;
            };

            if (allowParallel && sampleCount >= 64)
                gParallel.ForRange(sampleCount, () => new NeighborWork(k), body);
            else {
                var work = new NeighborWork(k);
                for (int s = 0; s < sampleCount; ++s) body(s, work);
            }

            if (ct.IsCancellationRequested) return 0.0;

            int valid = 0;
            var nonzero = new double[sampleCount];
            for (int i = 0; i < sampleCount; ++i)
                if (d6[i] > 0.0) nonzero[valid++] = d6[i];
            if (valid == 0) return 0.0;
            return Median(nonzero, valid) / Math.Sqrt(6.0 / Math.PI);
        }

        // ---- Deterministic Voxel Downsampling ----

        struct VoxelEntry : IComparable<VoxelEntry>
        {
            public long Ix;
            public long Iy;
            public long Iz;
            public int Index;

            public int CompareTo(VoxelEntry other)
            {
                int c = Ix.CompareTo(other.Ix);
                if (c != 0) return c;
                c = Iy.CompareTo(other.Iy);
                if (c != 0) return c;
                c = Iz.CompareTo(other.Iz);
                return c != 0 ? c : Index.CompareTo(other.Index);
            }
        }

        static void DownsampleCapped(
            Vector3d[] pts,
            Vector3d[]? nrm,
            ref double voxelSize,
            int maxPoints,
            out Vector3d[] outPts,
            out Vector3d[]? outNrm,
            CancellationToken ct)
        {
            double vs = voxelSize;
            for (int attempt = 0; attempt < 16; ++attempt) {
                VoxelDownsample(pts, nrm, vs, out outPts, out outNrm, ct);
                if (ct.IsCancellationRequested || outPts.Length <= maxPoints) {
                    voxelSize = vs;
                    return;
                }
                double ratio = Math.Sqrt((double)outPts.Length / maxPoints);
                vs *= Math.Max(1.25, ratio);
            }

            VoxelDownsample(pts, nrm, vs, out Vector3d[] tmpPts, out Vector3d[]? tmpNrm, ct);
            if (tmpPts.Length > maxPoints) {
                var cappedPts = new Vector3d[maxPoints];
                Vector3d[]? cappedNrm = tmpNrm != null ? new Vector3d[maxPoints] : null;
                for (int i = 0; i < maxPoints; ++i) {
                    int idx = (int)((long)i * tmpPts.Length / maxPoints);
                    cappedPts[i] = tmpPts[idx];
                    if (tmpNrm != null && cappedNrm != null) cappedNrm[i] = tmpNrm[idx];
                }
                outPts = cappedPts;
                outNrm = cappedNrm;
            } else {
                outPts = tmpPts;
                outNrm = tmpNrm;
            }
            voxelSize = vs;
        }

        static Vector3d[] CanonicalSortCloud(Vector3d[] pts, Vector3d[]? nrm, out Vector3d[]? outNrm)
        {
            int n = pts.Length;
            var order = new int[n];
            for (int i = 0; i < n; ++i) order[i] = i;
            Array.Sort(order, (a, b) => {
                int c = pts[a].x.CompareTo(pts[b].x);
                if (c != 0) return c;
                c = pts[a].y.CompareTo(pts[b].y);
                if (c != 0) return c;
                c = pts[a].z.CompareTo(pts[b].z);
                return c != 0 ? c : a.CompareTo(b);
            });
            var sortedPts = new Vector3d[n];
            outNrm = nrm != null ? new Vector3d[n] : null;
            for (int i = 0; i < n; ++i) {
                sortedPts[i] = pts[order[i]];
                if (nrm != null && outNrm != null) outNrm[i] = nrm[order[i]];
            }
            return sortedPts;
        }

        static void VoxelDownsample(
            Vector3d[] pts,
            Vector3d[]? nrm,
            double voxelSize,
            out Vector3d[] outPts,
            out Vector3d[]? outNrm,
            CancellationToken ct)
        {
            int n = pts.Length;
            if (voxelSize <= 0.0 || n == 0) {
                outPts = CanonicalSortCloud(pts, nrm, out outNrm);
                return;
            }

            double minX = pts[0].x, minY = pts[0].y, minZ = pts[0].z;
            double maxX = minX, maxY = minY, maxZ = minZ;
            for (int i = 1; i < n; ++i) {
                Vector3d p = pts[i];
                if (p.x < minX) minX = p.x; if (p.x > maxX) maxX = p.x;
                if (p.y < minY) minY = p.y; if (p.y > maxY) maxY = p.y;
                if (p.z < minZ) minZ = p.z; if (p.z > maxZ) maxZ = p.z;
            }

            double span = Math.Max(maxX - minX, Math.Max(maxY - minY, maxZ - minZ));
            if (span / voxelSize > 1e9) {
                outPts = CanonicalSortCloud(pts, nrm, out outNrm);
                return;
            }

            double invVs = 1.0 / voxelSize;
            var entries = new VoxelEntry[n];
            for (int i = 0; i < n; ++i) {
                Vector3d p = pts[i];
                entries[i] = new VoxelEntry {
                    Ix = MathUtil.FloorToLongSaturating((p.x - minX) * invVs),
                    Iy = MathUtil.FloorToLongSaturating((p.y - minY) * invVs),
                    Iz = MathUtil.FloorToLongSaturating((p.z - minZ) * invVs),
                    Index = i
                };
            }
            if (ct.IsCancellationRequested) {
                outPts = Array.Empty<Vector3d>();
                outNrm = null;
                return;
            }

            Array.Sort(entries);

            var resPts = new List<Vector3d>();
            List<Vector3d>? resNrm = nrm != null ? new List<Vector3d>() : null;

            int start = 0;
            while (start < n) {
                VoxelEntry key = entries[start];
                int end = start + 1;
                while (end < n && entries[end].Ix == key.Ix && entries[end].Iy == key.Iy && entries[end].Iz == key.Iz)
                    ++end;

                double sx = 0.0, sy = 0.0, sz = 0.0;
                double nx = 0.0, ny = 0.0, nz = 0.0;
                for (int k = start; k < end; ++k) {
                    int idx = entries[k].Index;
                    Vector3d p = pts[idx];
                    sx += p.x; sy += p.y; sz += p.z;
                    if (nrm != null) {
                        Vector3d v = nrm[idx];
                        nx += v.x; ny += v.y; nz += v.z;
                    }
                }
                double invCount = 1.0 / (end - start);
                resPts.Add(new Vector3d(sx * invCount, sy * invCount, sz * invCount));
                if (nrm != null && resNrm != null) {
                    if (SafeNormalize(new Vector3d(nx, ny, nz), out Vector3d avgN))
                        resNrm.Add(avgN);
                    else
                        resNrm.Add(nrm[entries[start].Index]);
                }
                start = end;
            }

            outPts = resPts.ToArray();
            outNrm = resNrm?.ToArray();
        }

        // ---- Deterministic PCA Normal Estimation & O(n k log n) MST Orientation ----

        sealed class NeighborWork
        {
            public readonly int[] Indices;
            public readonly double[] DistSq;
            public NeighborWork(int k) { Indices = new int[k]; DistSq = new double[k]; }
        }

        sealed class PcaWork
        {
            public readonly int[] Indices;
            public readonly double[] DistSq;
            public readonly List<int> RadiusList = new List<int>();
            public readonly SymmetricEigenSolver Solver = new SymmetricEigenSolver(3, 4096);
            public readonly double[] Cov = new double[9];
            public readonly double[] EigVec = new double[3];
            public PcaWork(int k) { Indices = new int[k]; DistSq = new double[k]; }
        }

        static Vector3d[] EnsureNormals(
            Vector3d[] pts,
            Vector3d[]? suppliedNormals,
            KdTree3d tree,
            double normalRadius,
            int normalNeighbors,
            bool allowParallel,
            out bool[] valid,
            CancellationToken ct)
        {
            int n = pts.Length;
            valid = new bool[n];
            if (suppliedNormals != null) {
                var copy = new Vector3d[n];
                for (int i = 0; i < n; ++i) {
                    if (SafeNormalize(suppliedNormals[i], out Vector3d unit)) {
                        copy[i] = unit;
                        valid[i] = true;
                    }
                }
                return copy;
            }

            var normals = new Vector3d[n];
            bool[] localValid = valid;
            int k = Math.Min(n, Math.Max(4, normalNeighbors));
            double rSq = normalRadius > 0.0 ? normalRadius * normalRadius : 0.0;

            Action<int, PcaWork> body = (i, work) => {
                if (ct.IsCancellationRequested) return;

                int[] nbrIdx;
                int nbrCount;
                if (rSq > 0.0) {
                    work.RadiusList.Clear();
                    tree.FindInRadius(pts[i], rSq, work.RadiusList);
                    if (work.RadiusList.Count >= 4) {
                        work.RadiusList.Sort();
                        nbrCount = work.RadiusList.Count;
                        if (nbrCount > MaxFeatureNeighbors) {
                            nbrCount = tree.FindKNearest(pts[i], Math.Min(n, MaxFeatureNeighbors), work.Indices, work.DistSq);
                            nbrIdx = work.Indices;
                        } else {
                            for (int r = 0; r < nbrCount; ++r)
                                work.Indices[r] = work.RadiusList[r];
                            nbrIdx = work.Indices;
                        }
                    } else {
                        nbrCount = tree.FindKNearest(pts[i], k, work.Indices, work.DistSq);
                        nbrIdx = work.Indices;
                    }
                } else {
                    nbrCount = tree.FindKNearest(pts[i], k, work.Indices, work.DistSq);
                    nbrIdx = work.Indices;
                }

                if (nbrCount < 3) return;

                double mx = 0.0, my = 0.0, mz = 0.0;
                for (int j = 0; j < nbrCount; ++j) {
                    Vector3d p = pts[nbrIdx[j]];
                    mx += p.x; my += p.y; mz += p.z;
                }
                double inv = 1.0 / nbrCount;
                mx *= inv; my *= inv; mz *= inv;

                double xx = 0.0, xy = 0.0, xz = 0.0, yy = 0.0, yz = 0.0, zz = 0.0;
                for (int j = 0; j < nbrCount; ++j) {
                    Vector3d p = pts[nbrIdx[j]];
                    double dx = p.x - mx, dy = p.y - my, dz = p.z - mz;
                    xx += dx * dx; xy += dx * dy; xz += dx * dz;
                    yy += dy * dy; yz += dy * dz; zz += dz * dz;
                }

                double trace = xx + yy + zz;
                if (!(trace > 0.0) || !MathUtil.IsFinite(trace)) return;

                double invTrace = 1.0 / trace;
                double[] cov = work.Cov;
                cov[0] = xx * invTrace; cov[1] = xy * invTrace; cov[2] = xz * invTrace;
                cov[3] = xy * invTrace; cov[4] = yy * invTrace; cov[5] = yz * invTrace;
                cov[6] = xz * invTrace; cov[7] = yz * invTrace; cov[8] = zz * invTrace;

                if (work.Solver.Solve(cov, SymmetricEigenSolver.SortType.Increasing) == SymmetricEigenSolver.NO_CONVERGENCE)
                    return;

                double e1 = work.Solver.GetEigenvalue(1);
                double e2 = work.Solver.GetEigenvalue(2);
                if (!(e1 > MinEigenRatio * e2)) return;

                work.Solver.GetEigenvector(0, work.EigVec);
                if (!SafeNormalize(new Vector3d(work.EigVec[0], work.EigVec[1], work.EigVec[2]), out Vector3d unitAxis))
                    return;

                normals[i] = unitAxis;
                localValid[i] = true;
            };

            int workK = Math.Max(k, rSq > 0.0 ? Math.Min(n, MaxFeatureNeighbors) : k);
            if (allowParallel && n >= 128)
                gParallel.ForRange(n, () => new PcaWork(workK), body);
            else {
                var work = new PcaWork(workK);
                for (int i = 0; i < n; ++i) body(i, work);
            }

            if (ct.IsCancellationRequested) return normals;

            OrientNormalsDeterministically(pts, normals, valid, tree, ct);
            return normals;
        }

        // Binary min-heap keyed by (weight, node) for O(n k log n) deterministic Prim's MST.
        sealed class MinHeap
        {
            int[] nodes;
            double[] weights;
            int count;

            public MinHeap(int capacity)
            {
                nodes = new int[Math.Max(16, capacity)];
                weights = new double[nodes.Length];
            }

            public int Count => count;
            public void Clear() { count = 0; }

            public void Push(int node, double weight)
            {
                if (count == nodes.Length) {
                    int newLen = nodes.Length * 2;
                    Array.Resize(ref nodes, newLen);
                    Array.Resize(ref weights, newLen);
                }
                int i = count++;
                while (i > 0) {
                    int p = (i - 1) >> 1;
                    if (weights[p] < weight || (weights[p] == weight && nodes[p] <= node))
                        break;
                    nodes[i] = nodes[p];
                    weights[i] = weights[p];
                    i = p;
                }
                nodes[i] = node;
                weights[i] = weight;
            }

            public int Pop(out double weight)
            {
                int topNode = nodes[0];
                weight = weights[0];
                int last = --count;
                if (last > 0) {
                    int node = nodes[last];
                    double w = weights[last];
                    int i = 0;
                    while (true) {
                        int left = (i << 1) + 1;
                        if (left >= last) break;
                        int right = left + 1;
                        int best = left;
                        if (right < last && (weights[right] < weights[left] || (weights[right] == weights[left] && nodes[right] < nodes[left])))
                            best = right;
                        if (w < weights[best] || (w == weights[best] && node <= nodes[best]))
                            break;
                        nodes[i] = nodes[best];
                        weights[i] = weights[best];
                        i = best;
                    }
                    nodes[i] = node;
                    weights[i] = w;
                }
                return topNode;
            }
        }

        static void OrientNormalsDeterministically(Vector3d[] pts, Vector3d[] normals, bool[] valid, KdTree3d tree, CancellationToken ct)
        {
            int n = pts.Length;
            int validCount = 0;
            double cx = 0.0, cy = 0.0, cz = 0.0;
            for (int i = 0; i < n; ++i) {
                if (!valid[i]) continue;
                cx += pts[i].x; cy += pts[i].y; cz += pts[i].z;
                ++validCount;
            }
            if (validCount == 0) return;
            var centroid = new Vector3d(cx / validCount, cy / validCount, cz / validCount);

            int k = Math.Min(n, 12);
            var adj = new List<int>[n];
            for (int i = 0; i < n; ++i) adj[i] = new List<int>(k);

            var idxBuf = new int[k];
            var distBuf = new double[k];
            for (int i = 0; i < n; ++i) {
                if (ct.IsCancellationRequested) return;
                if (!valid[i]) continue;
                int found = tree.FindKNearest(pts[i], k, idxBuf, distBuf);
                for (int t = 0; t < found; ++t) {
                    int j = idxBuf[t];
                    if (j == i || !valid[j]) continue;
                    adj[i].Add(j);
                    adj[j].Add(i);
                }
            }
            for (int i = 0; i < n; ++i) {
                List<int> list = adj[i];
                if (list.Count <= 1) continue;
                list.Sort();
                int write = 1;
                for (int read = 1; read < list.Count; ++read)
                    if (list[read] != list[write - 1])
                        list[write++] = list[read];
                if (write < list.Count)
                    list.RemoveRange(write, list.Count - write);
            }

            var visited = new bool[n];
            var bestKey = new double[n];
            var parent = new int[n];
            for (int i = 0; i < n; ++i) {
                bestKey[i] = double.PositiveInfinity;
                parent[i] = -1;
            }
            var component = new List<int>();
            var heap = new MinHeap(n);

            while (true) {
                if (ct.IsCancellationRequested) return;

                int seed = -1;
                double bestDistSq = -1.0;
                for (int i = 0; i < n; ++i) {
                    if (!valid[i] || visited[i]) continue;
                    double d2 = (pts[i] - centroid).LengthSquared;
                    if (d2 > bestDistSq) {
                        bestDistSq = d2;
                        seed = i;
                    }
                }
                if (seed < 0) break;

                component.Clear();
                heap.Clear();
                bestKey[seed] = -1.0;
                parent[seed] = -1;
                heap.Push(seed, -1.0);

                while (heap.Count > 0) {
                    int u = heap.Pop(out double uw);
                    if (visited[u] || uw != bestKey[u]) continue;
                    visited[u] = true;
                    component.Add(u);

                    int pu = parent[u];
                    if (pu >= 0)
                        AlignNormalToNeighbor(pts[pu], normals[pu], pts[u], ref normals[u]);

                    List<int> nbrs = adj[u];
                    for (int t = 0; t < nbrs.Count; ++t) {
                        int v = nbrs[t];
                        if (visited[v]) continue;
                        double w = 1.0 - Math.Abs(normals[u].Dot(normals[v]));
                        if (w < bestKey[v] || (w == bestKey[v] && u < parent[v])) {
                            bestKey[v] = w;
                            parent[v] = u;
                            heap.Push(v, w);
                        }
                    }
                }

                double vote = 0.0;
                for (int c = 0; c < component.Count; ++c) {
                    int idx = component[c];
                    vote += normals[idx].Dot(pts[idx] - centroid);
                }
                if (vote < 0.0) {
                    for (int c = 0; c < component.Count; ++c) {
                        int idx = component[c];
                        normals[idx] = -normals[idx];
                    }
                }
            }
        }

        static void AlignNormalToNeighbor(Vector3d pFrom, Vector3d nFrom, Vector3d pTo, ref Vector3d nTo)
        {
            double dDot = nFrom.Dot(nTo);
            if (Math.Abs(dDot) >= 0.3) {
                if (dDot < 0.0) nTo = -nTo;
                return;
            }

            Vector3d delta = pTo - pFrom;
            double dLen = delta.Length;
            if (dLen > 0.0) {
                double s1 = nFrom.Dot(delta);
                double s2 = nTo.Dot(-delta);
                double eps = 1e-3 * dLen;
                if (Math.Abs(s1) > eps && Math.Abs(s2) > eps) {
                    if ((s1 > 0.0) != (s2 > 0.0)) nTo = -nTo;
                    return;
                }
            }

            if (dDot < 0.0) nTo = -nTo;
        }

        // ---- FPFH (33-bin) Descriptor Computation (Rusu, Blodow & Beetz 2009) ----

        sealed class FpfhWork
        {
            public readonly List<int> RadiusList = new List<int>();
            public readonly int[] Buffer = new int[MaxFeatureNeighbors];
            public readonly double[] DistSq = new double[MaxFeatureNeighbors];
            public readonly double[] Accum = new double[FpfhDim];
        }

        static double[] ComputeFpfh(
            Vector3d[] pts,
            Vector3d[] normals,
            bool[] valid,
            KdTree3d tree,
            double featureRadius,
            bool allowParallel,
            out bool[] hasDescriptor,
            CancellationToken ct)
        {
            int n = pts.Length;
            double rSq = featureRadius * featureRadius;
            double minDistFloor = Math.Max(1e-12, 1e-6 * featureRadius);
            var spfh = new double[n * FpfhDim];
            var fpfh = new double[n * FpfhDim];
            var localHas = new bool[n];
            hasDescriptor = localHas;

            Action<int, FpfhWork> pass1 = (i, work) => {
                if (ct.IsCancellationRequested || !valid[i]) return;

                int count = GatherFeatureNeighbors(pts[i], tree, rSq, n, work);
                if (count == 0) return;

                int baseOff = i * FpfhDim;
                Vector3d pi = pts[i];
                Vector3d ni = normals[i];
                int pairCount = 0;

                for (int t = 0; t < count; ++t) {
                    int j = work.Buffer[t];
                    if (j == i || !valid[j]) continue;
                    Vector3d d = pts[j] - pi;
                    double len = d.Length;
                    if (!(len > minDistFloor)) continue;

                    Vector3d nj = normals[j];
                    Vector3d dir = d / len;
                    Vector3d ns, nt, edgeDir;
                    // Symmetric pair orientation rule (Rusu et al. 2009): base frame has smaller angle to edge.
                    if (ni.Dot(dir) >= nj.Dot(-dir)) {
                        ns = ni; nt = nj; edgeDir = dir;
                    } else {
                        ns = nj; nt = ni; edgeDir = -dir;
                    }

                    Vector3d u = ns;
                    Vector3d vRaw = u.Cross(edgeDir);
                    double vLen = vRaw.Length;
                    if (vLen <= 1e-12) continue;

                    Vector3d v = vRaw / vLen;
                    Vector3d w = u.Cross(v);

                    double alpha = Clamp(v.Dot(nt), -1.0, 1.0);
                    double phi = Clamp(u.Dot(edgeDir), -1.0, 1.0);
                    double theta = CoreMath.Atan2(w.Dot(nt), u.Dot(nt));

                    AddSoftLinearBin(spfh, baseOff, alpha);
                    AddSoftLinearBin(spfh, baseOff + FpfhBinsPerFeature, phi);
                    AddSoftCyclicBin(spfh, baseOff + 2 * FpfhBinsPerFeature, theta);
                    ++pairCount;
                }

                if (pairCount > 0) {
                    double inv = 1.0 / pairCount;
                    for (int b = 0; b < FpfhDim; ++b)
                        spfh[baseOff + b] *= inv;
                    localHas[i] = true;
                }
            };

            if (allowParallel && n >= 64)
                gParallel.ForRange(n, () => new FpfhWork(), pass1);
            else {
                var work = new FpfhWork();
                for (int i = 0; i < n; ++i) pass1(i, work);
            }

            if (ct.IsCancellationRequested) return fpfh;

            Action<int, FpfhWork> pass2 = (i, work) => {
                if (ct.IsCancellationRequested || !valid[i] || !localHas[i]) return;

                int count = GatherFeatureNeighbors(pts[i], tree, rSq, n, work);
                int baseOff = i * FpfhDim;
                for (int b = 0; b < FpfhDim; ++b)
                    fpfh[baseOff + b] = spfh[baseOff + b];

                double[] accum = work.Accum;
                Array.Clear(accum, 0, FpfhDim);
                double wSum = 0.0;
                Vector3d pi = pts[i];
                for (int t = 0; t < count; ++t) {
                    int j = work.Buffer[t];
                    if (j == i || !localHas[j]) continue;
                    double dist = (pts[j] - pi).Length;
                    if (!(dist > minDistFloor)) continue;
                    double weight = 1.0 / dist;
                    wSum += weight;
                    int jOff = j * FpfhDim;
                    for (int b = 0; b < FpfhDim; ++b)
                        accum[b] += weight * spfh[jOff + b];
                }

                if (wSum > 0.0) {
                    double invW = 1.0 / wSum;
                    for (int b = 0; b < FpfhDim; ++b)
                        fpfh[baseOff + b] += accum[b] * invW;
                }

                for (int s = 0; s < 3; ++s) {
                    int off = baseOff + s * FpfhBinsPerFeature;
                    double sum = 0.0;
                    for (int b = 0; b < FpfhBinsPerFeature; ++b)
                        sum += fpfh[off + b];
                    if (sum > 0.0) {
                        double invS = 1.0 / sum;
                        for (int b = 0; b < FpfhBinsPerFeature; ++b)
                            fpfh[off + b] *= invS;
                    }
                }
            };

            if (allowParallel && n >= 64)
                gParallel.ForRange(n, () => new FpfhWork(), pass2);
            else {
                var work = new FpfhWork();
                for (int i = 0; i < n; ++i) pass2(i, work);
            }

            return fpfh;
        }

        static int GatherFeatureNeighbors(Vector3d q, KdTree3d tree, double rSq, int n, FpfhWork work)
        {
            work.RadiusList.Clear();
            tree.FindInRadius(q, rSq, work.RadiusList);
            if (work.RadiusList.Count >= 5) {
                if (work.RadiusList.Count > MaxFeatureNeighbors)
                    return tree.FindKNearest(q, Math.Min(n, MaxFeatureNeighbors), work.Buffer, work.DistSq);
                work.RadiusList.Sort();
                int cnt = work.RadiusList.Count;
                for (int i = 0; i < cnt; ++i) work.Buffer[i] = work.RadiusList[i];
                return cnt;
            }
            return tree.FindKNearest(q, Math.Min(n, 11), work.Buffer, work.DistSq);
        }

        static void AddSoftLinearBin(double[] hist, int off, double valueInMinus1To1)
        {
            double pos = Clamp((valueInMinus1To1 + 1.0) * 0.5 * (FpfhBinsPerFeature - 1), 0.0, FpfhBinsPerFeature - 1);
            int lo = (int)Math.Floor(pos);
            double frac = pos - lo;
            hist[off + lo] += 1.0 - frac;
            if (lo + 1 < FpfhBinsPerFeature)
                hist[off + lo + 1] += frac;
        }

        static void AddSoftCyclicBin(double[] hist, int off, double thetaRad)
        {
            double u = (thetaRad + Math.PI) * (FpfhBinsPerFeature / (2.0 * Math.PI));
            double fl = Math.Floor(u);
            double frac = u - fl;
            int lo = (int)fl % FpfhBinsPerFeature;
            if (lo < 0) lo += FpfhBinsPerFeature;
            int hi = lo + 1;
            if (hi == FpfhBinsPerFeature) hi = 0;
            hist[off + lo] += 1.0 - frac;
            hist[off + hi] += frac;
        }

        // ---- Feature Matching ----

        struct Correspondence : IComparable<Correspondence>
        {
            public int Src;
            public int Dst;
            public double DistSq;

            public int CompareTo(Correspondence other)
            {
                int c = DistSq.CompareTo(other.DistSq);
                if (c != 0) return c;
                c = Src.CompareTo(other.Src);
                return c != 0 ? c : Dst.CompareTo(other.Dst);
            }
        }

        static Correspondence[] MatchFpfh(
            double[] srcFpfh,
            double[] dstFpfh,
            int[] srcValid,
            int[] dstValid,
            int minCorrespondences,
            bool allowParallel,
            CancellationToken ct)
        {
            int nS = srcValid.Length;
            int nT = dstValid.Length;
            var s2tIdx = new int[nS];
            var s2tDist = new double[nS];
            var t2sIdx = new int[nT];

            Action<int> matchS2T = (si) => {
                if (ct.IsCancellationRequested) return;
                int sOff = srcValid[si] * FpfhDim;
                double bestD = double.PositiveInfinity;
                int bestJ = -1;
                for (int tj = 0; tj < nT; ++tj) {
                    int tOff = dstValid[tj] * FpfhDim;
                    double d = FeatureDistSq(srcFpfh, sOff, dstFpfh, tOff, bestD);
                    if (d < bestD) { bestD = d; bestJ = tj; }
                }
                s2tIdx[si] = bestJ;
                s2tDist[si] = bestD;
            };

            Action<int> matchT2S = (tj) => {
                if (ct.IsCancellationRequested) return;
                int tOff = dstValid[tj] * FpfhDim;
                double bestD = double.PositiveInfinity;
                int bestI = -1;
                for (int si = 0; si < nS; ++si) {
                    int sOff = srcValid[si] * FpfhDim;
                    double d = FeatureDistSq(dstFpfh, tOff, srcFpfh, sOff, bestD);
                    if (d < bestD) { bestD = d; bestI = si; }
                }
                t2sIdx[tj] = bestI;
            };

            if (allowParallel && nS >= 64) gParallel.ForRange(nS, matchS2T);
            else for (int si = 0; si < nS; ++si) matchS2T(si);

            if (allowParallel && nT >= 64) gParallel.ForRange(nT, matchT2S);
            else for (int tj = 0; tj < nT; ++tj) matchT2S(tj);

            if (ct.IsCancellationRequested) return Array.Empty<Correspondence>();

            var mutual = new List<Correspondence>();
            for (int si = 0; si < nS; ++si) {
                int tj = s2tIdx[si];
                if (tj >= 0 && t2sIdx[tj] == si)
                    mutual.Add(new Correspondence { Src = srcValid[si], Dst = dstValid[tj], DistSq = s2tDist[si] });
            }

            if (mutual.Count >= Math.Max(minCorrespondences * 2, 12)) {
                var arr = mutual.ToArray();
                Array.Sort(arr);
                return arr;
            }

            var oneWay = new List<Correspondence>(nS);
            for (int si = 0; si < nS; ++si) {
                int tj = s2tIdx[si];
                if (tj >= 0)
                    oneWay.Add(new Correspondence { Src = srcValid[si], Dst = dstValid[tj], DistSq = s2tDist[si] });
            }
            var res = oneWay.ToArray();
            Array.Sort(res);
            return res;
        }

        static double FeatureDistSq(double[] a, int aOff, double[] b, int bOff, double cutoff)
        {
            double sum = 0.0;
            for (int d = 0; d < FpfhDim; ++d) {
                double diff = a[aOff + d] - b[bOff + d];
                sum += diff * diff;
                if (sum >= cutoff) return sum;
            }
            return sum;
        }

        // ---- Fast Global Registration (Zhou, Park & Koltun 2016) ----

        struct RigidHypothesis
        {
            public Matrix3d R;
            public Vector3d T;
            public double Score;
            public int Inliers;
            public int Order;
        }

        struct PoseCandidate
        {
            public Matrix3d R;
            public Vector3d T;
        }

        struct AlignmentVerification
        {
            public double QualityScore;
            public double BidirTightFrac;
            public double TightFracS;
            public double TightFracT;
            public int TightInliersS;
            public int TightInliersT;
            public double ConflictRatio;
            public double MedianP2P;
            public double RmsP2P;
            public double HessianCondRatio;
            public double InlierSpanRatio;
            public Vector3d InlierCentroid;
            public Matrix3d InlierPcaBasis;
        }

        struct VerifiedHypothesis
        {
            public Matrix3d CoarseR;
            public Vector3d CoarseT;
            public Matrix3d R;
            public Vector3d T;
            public AlignmentVerification Verify;
            public bool Converged;
            public int Iters;
        }

        static bool RunFastGlobalRegistration(
            Vector3d[] srcPts,
            Vector3d[] srcNrm,
            bool[] srcValid,
            KdTree3d srcTree,
            Vector3d[] dstPts,
            Vector3d[] dstNrm,
            bool[] dstValid,
            KdTree3d dstTree,
            Correspondence[] corrs,
            double voxelSize,
            double normDiag,
            double tupleScale,
            double cosMaxAngle,
            int maxIterations,
            int minCorrespondences,
            int maxTupleEvals,
            Matrix3d rInit,
            Vector3d tInit,
            out Matrix3d bestR,
            out Vector3d bestT,
            out List<RigidHypothesis> outHypotheses,
            out int validTupleCount,
            out int tupleEvals,
            out bool budgetExhausted,
            out int bestGlobalIters,
            CancellationToken ct,
            Action<string>? phaseHook)
        {
            bestR = rInit;
            bestT = tInit;
            outHypotheses = new List<RigidHypothesis>();
            validTupleCount = 0;
            tupleEvals = 0;
            budgetExhausted = false;
            bestGlobalIters = 0;

            int pool = Math.Min(corrs.Length, MaxTuplePoolSize);
            if (pool < 3) return false;

            int words = (pool + 63) >> 6;
            var compat = new ulong[pool * words];
            var pairDegree = new int[pool];
            var tupleDegree = new int[pool];
            double minEdgeLen = 0.5 * voxelSize;
            double minEdgeSq = minEdgeLen * minEdgeLen;

            // Phase 1: pairwise edge-length compatibility checks (class-B charge: 1 per pair tested).
            for (int a = 0; a < pool; ++a) {
                if ((a & 31) == 0 && ct.IsCancellationRequested) return false;
                Vector3d pa = srcPts[corrs[a].Src];
                Vector3d qa = dstPts[corrs[a].Dst];
                for (int b = a + 1; b < pool; ++b) {
                    if (tupleEvals >= maxTupleEvals) {
                        budgetExhausted = true;
                        return false;
                    }
                    ++tupleEvals;
                    double dp2 = (pa - srcPts[corrs[b].Src]).LengthSquared;
                    double dq2 = (qa - dstPts[corrs[b].Dst]).LengthSquared;
                    if (dp2 < minEdgeSq || dq2 < minEdgeSq) continue;
                    double dp = Math.Sqrt(dp2);
                    double dq = Math.Sqrt(dq2);
                    if (dp >= tupleScale * dq && dq >= tupleScale * dp) {
                        compat[a * words + (b >> 6)] |= 1UL << (b & 63);
                        compat[b * words + (a >> 6)] |= 1UL << (a & 63);
                        ++pairDegree[a];
                        ++pairDegree[b];
                    }
                }
            }

            // Phase 2: single unified compatible-tuple enumeration over top MaxTriplePoolSize correspondences
            // ranked by pair degree (class-B charge: 1 per compatible tuple; worst-case pairs + triples <= 51,040 + 41,664 = 92,704).
            var tripleOrder = new int[pool];
            for (int i = 0; i < pool; ++i) tripleOrder[i] = i;
            Array.Sort(tripleOrder, (u, v) => {
                int c = pairDegree[v].CompareTo(pairDegree[u]);
                if (c != 0) return c;
                c = corrs[u].DistSq.CompareTo(corrs[v].DistSq);
                return c != 0 ? c : u.CompareTo(v);
            });
            int triplePool = Math.Min(pool, MaxTriplePoolSize);
            var subIdx = new int[triplePool];
            for (int i = 0; i < triplePool; ++i) subIdx[i] = tripleOrder[i];
            Array.Sort(subIdx);

            var subCompat = new ulong[triplePool];
            for (int i = 0; i < triplePool; ++i) {
                int gi = subIdx[i];
                int giRow = gi * words;
                ulong bits = 0UL;
                for (int j = i + 1; j < triplePool; ++j) {
                    int gj = subIdx[j];
                    if (((compat[giRow + (gj >> 6)] >> (gj & 63)) & 1UL) != 0) {
                        bits |= 1UL << j;
                        subCompat[j] |= 1UL << i;
                    }
                }
                subCompat[i] |= bits;
            }

            var bestTriplesArea = new List<Index3i>(MaxGlobalHypotheses);
            var bestScoresArea = new List<double>(MaxGlobalHypotheses);
            var bestTriplesCompact = new List<Index3i>(MaxGlobalHypotheses);
            var bestScoresCompact = new List<double>(MaxGlobalHypotheses);

            for (int i = 0; i < triplePool; ++i) {
                if ((i & 15) == 0 && ct.IsCancellationRequested) return false;
                int a = subIdx[i];
                ulong rowI = subCompat[i];
                for (int j = i + 1; j < triplePool - 1; ++j) {
                    if (((rowI >> j) & 1UL) == 0) continue;
                    int b = subIdx[j];
                    ulong mask = rowI & subCompat[j] & (ulong.MaxValue << (j + 1));
                    while (mask != 0) {
                        int k = TrailingZeroCount64(mask);
                        mask &= mask - 1UL;
                        int c = subIdx[k];
                        if (tupleEvals >= maxTupleEvals) {
                            budgetExhausted = true;
                            return false;
                        }
                        ++tupleEvals;
                        ++validTupleCount;
                        ++tupleDegree[a];
                        ++tupleDegree[b];
                        ++tupleDegree[c];

                        Vector3d p0 = srcPts[corrs[a].Src];
                        Vector3d p1 = srcPts[corrs[b].Src];
                        Vector3d p2 = srcPts[corrs[c].Src];
                        Vector3d e1 = p1 - p0;
                        Vector3d e2 = p2 - p0;
                        double area = e1.Cross(e2).Length;
                        double l1 = e1.Length;
                        double l2 = e2.Length;
                        double l3 = (p2 - p1).Length;
                        double minL = Math.Min(l1, Math.Min(l2, l3));
                        if (minL >= minEdgeLen && area > 0.05 * l1 * l2) {
                            double distDen = 1.0 + corrs[a].DistSq + corrs[b].DistSq + corrs[c].DistSq;
                            double areaQuality = area * minL / distDen;
                            InsertTopTriple(bestTriplesArea, bestScoresArea, new Index3i(a, b, c), areaQuality, MaxGlobalHypotheses);
                            double compactQuality = (pairDegree[a] + pairDegree[b] + pairDegree[c] + 1.0) * Math.Sqrt(area) / distDen;
                            InsertTopTriple(bestTriplesCompact, bestScoresCompact, new Index3i(a, b, c), compactQuality, MaxGlobalHypotheses);
                        }
                    }
                }
            }

            var filtered = new List<Correspondence>(pool);
            for (int i = 0; i < pool; ++i)
                if (tupleDegree[i] > 0) filtered.Add(corrs[i]);
            if (filtered.Count < minCorrespondences) {
                filtered.Clear();
                for (int i = 0; i < pool; ++i)
                    if (pairDegree[i] > 0) filtered.Add(corrs[i]);
            }
            if (filtered.Count < 3) {
                filtered.Clear();
                int take = Math.Min(pool, Math.Max(minCorrespondences, 32));
                for (int i = 0; i < take; ++i) filtered.Add(corrs[i]);
            }

            int srcProbeCount = Math.Min(srcPts.Length, VerifySampleLimit);
            int dstProbeCount = Math.Min(dstPts.Length, VerifySampleLimit);
            int[] srcProbeIdx = BuildStridedIndices(srcPts.Length, srcProbeCount);
            int[] dstProbeIdx = BuildStridedIndices(dstPts.Length, dstProbeCount);
            double verifyRadius = Math.Max(1.2 * voxelSize, 0.03 * normDiag);

            var candidates = new List<RigidHypothesis>(bestTriplesArea.Count + bestTriplesCompact.Count + 25);
            RigidHypothesis initHyp = ScoreHypothesisBidir(
                srcPts, srcNrm, srcTree, dstPts, dstNrm, dstTree,
                srcProbeIdx, dstProbeIdx, verifyRadius, cosMaxAngle, rInit, tInit);
            initHyp.Order = 0;
            candidates.Add(initHyp);

            int nextOrder = 1;
            var triX = new Vector3d[3];
            var triY = new Vector3d[3];
            var triW = new[] { 1.0, 1.0, 1.0 };

            void AddTripleCandidates(List<Index3i> triples)
            {
                for (int t = 0; t < triples.Count; ++t) {
                    Index3i tri = triples[t];
                    triX[0] = srcPts[corrs[tri.a].Src]; triY[0] = dstPts[corrs[tri.a].Dst];
                    triX[1] = srcPts[corrs[tri.b].Src]; triY[1] = dstPts[corrs[tri.b].Dst];
                    triX[2] = srcPts[corrs[tri.c].Src]; triY[2] = dstPts[corrs[tri.c].Dst];
                    if (!RigidAlignment.Solve(triX, triY, triW, 3, out Quaterniond q, out Vector3d tv))
                        continue;
                    RigidHypothesis hyp = ScoreHypothesisBidir(
                        srcPts, srcNrm, srcTree, dstPts, dstNrm, dstTree,
                        srcProbeIdx, dstProbeIdx, verifyRadius, cosMaxAngle, q.ToRotationMatrix(), tv);
                    hyp.Order = nextOrder++;
                    candidates.Add(hyp);
                }
            }

            AddTripleCandidates(bestTriplesArea);
            AddTripleCandidates(bestTriplesCompact);

            // Add all 24 deterministic proper octahedral PCA alignments so symmetric shapes, axis swaps,
            // and near-symmetric 180-degree flips are always explored.
            AddPcaHypotheses(
                srcPts, srcNrm, srcValid, srcTree,
                dstPts, dstNrm, dstValid, dstTree,
                srcProbeIdx, dstProbeIdx, verifyRadius, cosMaxAngle,
                candidates, ref nextOrder);

            candidates.Sort((x, y) => {
                int c = x.Score.CompareTo(y.Score);
                if (c != 0) return c;
                c = y.Inliers.CompareTo(x.Inliers);
                return c != 0 ? c : x.Order.CompareTo(y.Order);
            });

            var selected = new List<RigidHypothesis>(MaxRefinedHypotheses + 1);
            for (int i = 0; i < candidates.Count && selected.Count < MaxRefinedHypotheses; ++i)
                if (!IsNearHypothesis(selected, candidates[i], voxelSize, normDiag))
                    selected.Add(candidates[i]);
            if (selected.Count == 0)
                selected.Add(new RigidHypothesis { R = rInit, T = tInit, Score = initHyp.Score, Inliers = initHyp.Inliers, Order = 0 });

            var corrArr = filtered.ToArray();
            double bestScore = double.PositiveInfinity;
            int bestInliers = -1;
            bool foundAny = false;
            var refinedList = new List<RigidHypothesis>(selected.Count);

            for (int h = 0; h < selected.Count; ++h) {
                phaseHook?.Invoke("gnc");
                if (ct.IsCancellationRequested) return false;

                RigidHypothesis seed = selected[h];
                Matrix3d rH = seed.R;
                Vector3d tH = seed.T;
                bool isSeeded = seed.Order != 0;
                RunGncIrls(srcPts, dstPts, corrArr, voxelSize, normDiag, maxIterations, isSeeded, ref rH, ref tH, out int iters, ct);
                RigidHypothesis refined = ScoreHypothesisBidir(
                    srcPts, srcNrm, srcTree, dstPts, dstNrm, dstTree,
                    srcProbeIdx, dstProbeIdx, verifyRadius, cosMaxAngle, rH, tH);
                refined.Order = seed.Order;
                // Retain the unrefined pose (including caller initial transform) whenever GNC worsens its cloud score.
                if (seed.Score < refined.Score || (seed.Score == refined.Score && seed.Inliers > refined.Inliers)) {
                    refined = seed;
                    rH = seed.R;
                    tH = seed.T;
                }
                if (!IsNearHypothesis(refinedList, refined, voxelSize, normDiag))
                    refinedList.Add(refined);
                if (!foundAny || refined.Score < bestScore || (refined.Score == bestScore && refined.Inliers > bestInliers)) {
                    foundAny = true;
                    bestScore = refined.Score;
                    bestInliers = refined.Inliers;
                    bestR = rH;
                    bestT = tH;
                    bestGlobalIters = iters;
                }
            }

            refinedList.Sort((x, y) => {
                int c = x.Score.CompareTo(y.Score);
                if (c != 0) return c;
                c = y.Inliers.CompareTo(x.Inliers);
                return c != 0 ? c : x.Order.CompareTo(y.Order);
            });
            outHypotheses = refinedList;
            return foundAny && bestInliers >= 3;
        }

        static int[] BuildStridedIndices(int length, int count)
        {
            var idx = new int[count];
            for (int i = 0; i < count; ++i)
                idx[i] = count == length ? i : (int)((long)i * length / count);
            return idx;
        }

        static void InsertTopTriple(List<Index3i> triples, List<double> scores, Index3i tri, double score, int cap)
        {
            for (int i = 0; i < triples.Count; ++i)
                if (triples[i].a == tri.a && triples[i].b == tri.b && triples[i].c == tri.c)
                    return;
            if (triples.Count < cap) {
                triples.Add(tri);
                scores.Add(score);
                return;
            }
            int minIdx = 0;
            double minScore = scores[0];
            for (int i = 1; i < scores.Count; ++i) {
                if (scores[i] < minScore) {
                    minScore = scores[i];
                    minIdx = i;
                }
            }
            if (score > minScore) {
                triples[minIdx] = tri;
                scores[minIdx] = score;
            }
        }

        static bool IsNearHypothesis(List<RigidHypothesis> list, RigidHypothesis cand, double voxelSize, double normDiag)
        {
            double distTol = Math.Max(2.0 * voxelSize, 0.04 * normDiag);
            double distTolSq = distTol * distTol;
            for (int i = 0; i < list.Count; ++i) {
                if (RotationAngleRad(list[i].R, cand.R) < 0.16 && (list[i].T - cand.T).LengthSquared < distTolSq)
                    return true;
            }
            return false;
        }

        static bool IsDistinctPose(Matrix3d rA, Vector3d tA, Matrix3d rB, Vector3d tB, double normDiag)
        {
            const double angleTolRad = 8.0 * (Math.PI / 180.0);
            double transTol = 0.03 * normDiag;
            return RotationAngleRad(rA, rB) > angleTolRad || (tA - tB).LengthSquared > transTol * transTol;
        }

        static RigidHypothesis ScoreHypothesisBidir(
            Vector3d[] srcPts,
            Vector3d[] srcNrm,
            KdTree3d srcTree,
            Vector3d[] dstPts,
            Vector3d[] dstNrm,
            KdTree3d dstTree,
            int[] srcProbeIdx,
            int[] dstProbeIdx,
            double verifyRadius,
            double cosMaxAngle,
            Matrix3d r,
            Vector3d t)
        {
            double rSqMax = verifyRadius * verifyRadius;
            double conflictSqMax = 0.5 * rSqMax;
            double cosConflict = cosMaxAngle < -1.5 ? -2.0 : 0.42261826174069944; // cos(65 deg)
            double scoreS = 0.0;
            int inliersS = 0;
            for (int p = 0; p < srcProbeIdx.Length; ++p) {
                int i = srcProbeIdx[p];
                Vector3d tp = r * srcPts[i] + t;
                int j = dstTree.FindNearest(tp, out double d2);
                if (j >= 0 && d2 <= rSqMax) {
                    double ndot = (r * srcNrm[i]).Dot(dstNrm[j]);
                    if (ndot >= cosMaxAngle) {
                        scoreS += d2 * (1.25 - 0.25 * Math.Max(0.0, ndot));
                        ++inliersS;
                        continue;
                    }
                    if (d2 <= conflictSqMax && ndot < cosConflict) {
                        scoreS += 1.5 * rSqMax;
                        continue;
                    }
                }
                scoreS += rSqMax;
            }

            Matrix3d rT = r.Transpose();
            double scoreT = 0.0;
            int inliersT = 0;
            for (int p = 0; p < dstProbeIdx.Length; ++p) {
                int j = dstProbeIdx[p];
                Vector3d qp = rT * (dstPts[j] - t);
                int i = srcTree.FindNearest(qp, out double d2);
                if (i >= 0 && d2 <= rSqMax) {
                    double ndot = srcNrm[i].Dot(rT * dstNrm[j]);
                    if (ndot >= cosMaxAngle) {
                        scoreT += d2 * (1.25 - 0.25 * Math.Max(0.0, ndot));
                        ++inliersT;
                        continue;
                    }
                    if (d2 <= conflictSqMax && ndot < cosConflict) {
                        scoreT += 1.5 * rSqMax;
                        continue;
                    }
                }
                scoreT += rSqMax;
            }

            double normS = srcProbeIdx.Length > 0 ? scoreS / srcProbeIdx.Length : rSqMax;
            double normT = dstProbeIdx.Length > 0 ? scoreT / dstProbeIdx.Length : rSqMax;
            return new RigidHypothesis {
                R = r,
                T = t,
                Score = 0.5 * (normS + normT),
                Inliers = inliersS + inliersT
            };
        }

        static Vector3d CanonicalizeSign(Vector3d v)
        {
            double ax = Math.Abs(v.x), ay = Math.Abs(v.y), az = Math.Abs(v.z);
            if (ax >= ay && ax >= az)
                return v.x < 0.0 ? -v : v;
            if (ay >= az)
                return v.y < 0.0 ? -v : v;
            return v.z < 0.0 ? -v : v;
        }

        static bool ComputePcaFrame(Vector3d[] pts, bool[]? valid, out Vector3d centroid, out Matrix3d basis)
        {
            centroid = Vector3d.Zero;
            basis = Matrix3d.Identity;
            int n = 0;
            double mx = 0.0, my = 0.0, mz = 0.0;
            for (int i = 0; i < pts.Length; ++i) {
                if (valid != null && !valid[i]) continue;
                Vector3d p = pts[i];
                if (!p.IsFinite) continue;
                mx += p.x; my += p.y; mz += p.z;
                ++n;
            }
            if (n < 3) return false;
            double invN = 1.0 / n;
            centroid = new Vector3d(mx * invN, my * invN, mz * invN);

            double xx = 0.0, xy = 0.0, xz = 0.0, yy = 0.0, yz = 0.0, zz = 0.0;
            for (int i = 0; i < pts.Length; ++i) {
                if (valid != null && !valid[i]) continue;
                Vector3d p = pts[i];
                if (!p.IsFinite) continue;
                double dx = p.x - centroid.x;
                double dy = p.y - centroid.y;
                double dz = p.z - centroid.z;
                xx += dx * dx; xy += dx * dy; xz += dx * dz;
                yy += dy * dy; yz += dy * dz; zz += dz * dz;
            }
            double trace = xx + yy + zz;
            if (!(trace > 0.0) || !MathUtil.IsFinite(trace)) return false;

            double invT = 1.0 / trace;
            var cov = new double[9] {
                xx * invT, xy * invT, xz * invT,
                xy * invT, yy * invT, yz * invT,
                xz * invT, yz * invT, zz * invT
            };
            var solver = new SymmetricEigenSolver(3, 4096);
            if (solver.Solve(cov, SymmetricEigenSolver.SortType.Increasing) == SymmetricEigenSolver.NO_CONVERGENCE)
                return false;

            var ev0 = new double[3];
            var ev1 = new double[3];
            solver.GetEigenvector(0, ev0);
            solver.GetEigenvector(1, ev1);
            if (!SafeNormalize(new Vector3d(ev0[0], ev0[1], ev0[2]), out Vector3d c0)) return false;
            if (!SafeNormalize(new Vector3d(ev1[0], ev1[1], ev1[2]), out Vector3d c1)) return false;
            c0 = CanonicalizeSign(c0);
            c1 = CanonicalizeSign(c1 - c0.Dot(c1) * c0);
            if (!SafeNormalize(c1, out c1)) return false;
            if (!SafeNormalize(c0.Cross(c1), out Vector3d c2)) return false;

            basis = new Matrix3d(
                c0.x, c1.x, c2.x,
                c0.y, c1.y, c2.y,
                c0.z, c1.z, c2.z);
            return true;
        }

        static readonly int[,] OctahedralPerms = {
            { 0, 1, 2,  1,  1,  1 }, { 0, 1, 2,  1, -1, -1 }, { 0, 1, 2, -1,  1, -1 }, { 0, 1, 2, -1, -1,  1 },
            { 1, 2, 0,  1,  1,  1 }, { 1, 2, 0,  1, -1, -1 }, { 1, 2, 0, -1,  1, -1 }, { 1, 2, 0, -1, -1,  1 },
            { 2, 0, 1,  1,  1,  1 }, { 2, 0, 1,  1, -1, -1 }, { 2, 0, 1, -1,  1, -1 }, { 2, 0, 1, -1, -1,  1 },
            { 0, 2, 1, -1, -1, -1 }, { 0, 2, 1, -1,  1,  1 }, { 0, 2, 1,  1, -1,  1 }, { 0, 2, 1,  1,  1, -1 },
            { 2, 1, 0, -1, -1, -1 }, { 2, 1, 0, -1,  1,  1 }, { 2, 1, 0,  1, -1,  1 }, { 2, 1, 0,  1,  1, -1 },
            { 1, 0, 2, -1, -1, -1 }, { 1, 0, 2, -1,  1,  1 }, { 1, 0, 2,  1, -1,  1 }, { 1, 0, 2,  1,  1, -1 }
        };

        static void AddPcaHypotheses(
            Vector3d[] srcPts,
            Vector3d[] srcNrm,
            bool[] srcValid,
            KdTree3d srcTree,
            Vector3d[] dstPts,
            Vector3d[] dstNrm,
            bool[] dstValid,
            KdTree3d dstTree,
            int[] srcProbeIdx,
            int[] dstProbeIdx,
            double verifyRadius,
            double cosMaxAngle,
            List<RigidHypothesis> candidates,
            ref int nextOrder)
        {
            if (!ComputePcaFrame(srcPts, srcValid, out Vector3d cS, out Matrix3d uS))
                return;
            if (!ComputePcaFrame(dstPts, dstValid, out Vector3d cT, out Matrix3d uT))
                return;
            Matrix3d uST = uS.Transpose();

            for (int k = 0; k < 24; ++k) {
                int p0 = OctahedralPerms[k, 0], p1 = OctahedralPerms[k, 1], p2 = OctahedralPerms[k, 2];
                double s0 = OctahedralPerms[k, 3], s1 = OctahedralPerms[k, 4], s2 = OctahedralPerms[k, 5];
                Matrix3d perm = Matrix3d.Zero;
                perm[p0, 0] = s0;
                perm[p1, 1] = s1;
                perm[p2, 2] = s2;
                Matrix3d rCand = ProjectSO3(uT * perm * uST);
                Vector3d tCand = cT - rCand * cS;
                if (!IsMatrixFinite(rCand) || !tCand.IsFinite) continue;
                RigidHypothesis hyp = ScoreHypothesisBidir(
                    srcPts, srcNrm, srcTree, dstPts, dstNrm, dstTree,
                    srcProbeIdx, dstProbeIdx, verifyRadius, cosMaxAngle, rCand, tCand);
                hyp.Order = nextOrder++;
                candidates.Add(hyp);
            }
        }

        static List<PoseCandidate> GenerateSymmetryProbes(Matrix3d r, Vector3d t, Vector3d centroid, Matrix3d basis)
        {
            var probes = new List<PoseCandidate>(10);
            var e0 = new Vector3d(basis[0, 0], basis[1, 0], basis[2, 0]);
            var e1 = new Vector3d(basis[0, 1], basis[1, 1], basis[2, 1]);
            var e2 = new Vector3d(basis[0, 2], basis[1, 2], basis[2, 2]);
            if (!SafeNormalize(e0, out e0)) e0 = Vector3d.AxisX;
            if (!SafeNormalize(e1, out e1)) e1 = Vector3d.AxisY;
            if (!SafeNormalize(e2, out e2)) e2 = Vector3d.AxisZ;
            if (!SafeNormalize(e0 + e1 + e2, out Vector3d diagAxis)) diagAxis = new Vector3d(1.0, 1.0, 1.0).Normalized;

            void AddProbe(Vector3d axis, double angleRad)
            {
                Matrix3d rSym = ExpSO3(axis * angleRad);
                Matrix3d rP = ProjectSO3(rSym * r);
                Vector3d tP = rSym * (t - centroid) + centroid;
                if (IsMatrixFinite(rP) && tP.IsFinite)
                    probes.Add(new PoseCandidate { R = rP, T = tP });
            }

            // 2-fold (180 deg) around all 3 principal axes
            AddProbe(e0, Math.PI);
            AddProbe(e1, Math.PI);
            AddProbe(e2, Math.PI);
            // 4-fold (90 deg) around all 3 principal axes
            AddProbe(e0, 0.5 * Math.PI);
            AddProbe(e1, 0.5 * Math.PI);
            AddProbe(e2, 0.5 * Math.PI);
            // 3-fold (120 deg) around body diagonal
            AddProbe(diagAxis, (2.0 * Math.PI) / 3.0);
            // 5-fold / axial (72 deg) around smallest and largest inertia axes
            AddProbe(e0, (2.0 * Math.PI) / 5.0);
            AddProbe(e2, (2.0 * Math.PI) / 5.0);
            // 8-fold / continuous axial (45 deg) around largest inertia axis
            AddProbe(e2, 0.25 * Math.PI);

            return probes;
        }

        // Appends 180-degree flip probes around the full target PCA frame and the mapped full source PCA frame
        // so partial cuts that skew the inlier overlap PCA frame still test the underlying object's 2-fold flips.
        // On partial overlaps, also probes major-axis / centroid shifts to catch periodic or translational ambiguities.
        static void AppendFullCloudFlipProbes(
            List<PoseCandidate> probes,
            Vector3d[] srcPts,
            bool[] srcValid,
            Vector3d[] dstPts,
            bool[] dstValid,
            Matrix3d r,
            Vector3d t,
            double normDiag = 0.0,
            bool includePartialShifts = false)
        {
            void AddFrameFlips(Vector3d centroid, Matrix3d basis)
            {
                for (int col = 0; col < 3; ++col) {
                    var axis = new Vector3d(basis[0, col], basis[1, col], basis[2, col]);
                    if (!SafeNormalize(axis, out axis)) continue;
                    Matrix3d rSym = ExpSO3(axis * Math.PI);
                    Matrix3d rP = ProjectSO3(rSym * r);
                    Vector3d tP = rSym * (t - centroid) + centroid;
                    if (IsMatrixFinite(rP) && tP.IsFinite)
                        probes.Add(new PoseCandidate { R = rP, T = tP });
                }
            }

            bool hasT = ComputePcaFrame(dstPts, dstValid, out Vector3d cT, out Matrix3d uT);
            bool hasS = ComputePcaFrame(srcPts, srcValid, out Vector3d cS, out Matrix3d uS);
            if (hasT)
                AddFrameFlips(cT, uT);
            if (hasS)
                AddFrameFlips(r * cS + t, r * uS);

            if (includePartialShifts && hasT && hasS) {
                Vector3d delta = cT - (r * cS + t);
                if (delta.IsFinite && delta.LengthSquared > 0.0) {
                    probes.Add(new PoseCandidate { R = r, T = t + 0.5 * delta });
                    probes.Add(new PoseCandidate { R = r, T = t + delta });
                }
                if (normDiag > 0.0) {
                    var major = new Vector3d(uT[0, 2], uT[1, 2], uT[2, 2]);
                    if (SafeNormalize(major, out major)) {
                        double shift = 0.15 * normDiag;
                        probes.Add(new PoseCandidate { R = r, T = t + shift * major });
                        probes.Add(new PoseCandidate { R = r, T = t - shift * major });
                    }
                }
            }
        }

        // On partial or outlier-heavy overlaps (BidirTightFrac < 0.80), a wrong flip can outscore the true
        // partial overlap by aligning a symmetric sub-body; require a wider margin over distinct competitors.
        static double CompetitorRatioThreshold(double bidirTightFrac)
        {
            return bidirTightFrac >= 0.80 ? 0.85 : 0.60;
        }

        static AlignmentVerification VerifyAlignment(
            Vector3d[] srcPts,
            Vector3d[] srcNrm,
            bool[] srcValid,
            KdTree3d srcTree,
            Vector3d[] dstPts,
            Vector3d[] dstNrm,
            bool[] dstValid,
            KdTree3d dstTree,
            Matrix3d r,
            Vector3d t,
            double spacing,
            double voxelSize,
            double normDiag,
            double usedMaxCorrNorm,
            double cosMaxAngle,
            double maxNormalAngleDeg,
            bool isGlobalOnly,
            bool allowParallel,
            CancellationToken ct)
        {
            int nS = srcPts.Length;
            int nT = dstPts.Length;

            double rTight = isGlobalOnly
                ? Math.Min(usedMaxCorrNorm, Math.Max(2.2 * voxelSize, 0.05 * normDiag))
                : Math.Min(usedMaxCorrNorm, Math.Max(2.5 * spacing, 0.025 * normDiag));
            double rTightSq = rTight * rTight;
            double conflictDistSq = (0.65 * rTight) * (0.65 * rTight);

            double rPlane = isGlobalOnly
                ? 0.75 * rTight
                : Math.Min(0.6 * rTight, Math.Max(0.45 * spacing, 0.005 * normDiag));
            double halfRPlane = Math.Max(0.5 * rPlane, 1e-12);
            double invHalfRPlaneSq = 1.0 / (halfRPlane * halfRPlane);
            double invRTightSq = rTightSq > 0.0 ? 1.0 / rTightSq : 0.0;

            double cosTight;
            double cosConflict;
            if (maxNormalAngleDeg >= 180.0) {
                cosTight = -2.0;
                cosConflict = -2.0;
            } else {
                double tightDeg = Math.Min(maxNormalAngleDeg, 45.0);
                cosTight = Math.Max(cosMaxAngle, CoreMath.Cos(tightDeg * (Math.PI / 180.0)));
                double conflictDeg = Math.Max(65.0, maxNormalAngleDeg);
                cosConflict = CoreMath.Cos(conflictDeg * (Math.PI / 180.0));
            }

            var sState = new byte[nS]; // 0 = miss, 1 = nearby compatible, 2 = tight inlier, 3 = normal conflict
            var sP2P = new double[nS];
            var sWeight = new double[nS];
            var sTP = new Vector3d[nS];
            var sNHat = new Vector3d[nS];

            Action<int> evalS = (i) => {
                if (ct.IsCancellationRequested || !srcValid[i]) return;
                Vector3d tp = r * srcPts[i] + t;
                if (!tp.IsFinite) return;
                int j = dstTree.FindNearest(tp, out double d2);
                if (j < 0 || !dstValid[j] || d2 > rTightSq) return;

                Vector3d tn = r * srcNrm[i];
                double ndot = tn.Dot(dstNrm[j]);
                if (ndot >= cosTight) {
                    Vector3d nSum = tn + dstNrm[j];
                    double nLen = nSum.Length;
                    if (!(nLen > 1e-12)) return;
                    Vector3d nHat = nSum * (1.0 / nLen);
                    double pl = Math.Abs((tp - dstPts[j]).Dot(nHat));
                    if (!MathUtil.IsFinite(pl)) return;
                    sP2P[i] = pl;
                    sTP[i] = tp;
                    sNHat[i] = nHat;
                    if (pl <= rPlane) {
                        sState[i] = 2;
                        sWeight[i] = 1.0 / (1.0 + pl * pl * invHalfRPlaneSq + 0.25 * d2 * invRTightSq);
                    } else {
                        sState[i] = 1;
                    }
                } else if (d2 <= conflictDistSq && ndot < cosConflict) {
                    sState[i] = 3;
                }
            };

            if (allowParallel && nS >= 128) gParallel.ForRange(nS, evalS);
            else for (int i = 0; i < nS; ++i) evalS(i);

            Matrix3d rT = r.Transpose();
            var tState = new byte[nT];
            var tP2P = new double[nT];
            var tWeight = new double[nT];

            Action<int> evalT = (j) => {
                if (ct.IsCancellationRequested || !dstValid[j]) return;
                Vector3d qp = rT * (dstPts[j] - t);
                if (!qp.IsFinite) return;
                int i = srcTree.FindNearest(qp, out double d2);
                if (i < 0 || !srcValid[i] || d2 > rTightSq) return;

                Vector3d qn = rT * dstNrm[j];
                double ndot = qn.Dot(srcNrm[i]);
                if (ndot >= cosTight) {
                    Vector3d nSum = qn + srcNrm[i];
                    double nLen = nSum.Length;
                    if (!(nLen > 1e-12)) return;
                    double pl = Math.Abs((qp - srcPts[i]).Dot(nSum)) / nLen;
                    if (!MathUtil.IsFinite(pl)) return;
                    tP2P[j] = pl;
                    if (pl <= rPlane) {
                        tState[j] = 2;
                        tWeight[j] = 1.0 / (1.0 + pl * pl * invHalfRPlaneSq + 0.25 * d2 * invRTightSq);
                    } else {
                        tState[j] = 1;
                    }
                } else if (d2 <= conflictDistSq && ndot < cosConflict) {
                    tState[j] = 3;
                }
            };

            if (allowParallel && nT >= 128) gParallel.ForRange(nT, evalT);
            else for (int j = 0; j < nT; ++j) evalT(j);

            // Deterministic serial reduction.
            int validS = 0, tightS = 0, conflictsS = 0, nearbyCount = 0;
            double scoreSumS = 0.0;
            double cx = 0.0, cy = 0.0, cz = 0.0;
            double minX = double.PositiveInfinity, minY = double.PositiveInfinity, minZ = double.PositiveInfinity;
            double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity, maxZ = double.NegativeInfinity;
            var nearbyP2P = new double[nS + nT];
            double p2pSumSq = 0.0;

            for (int i = 0; i < nS; ++i) {
                if (!srcValid[i]) continue;
                ++validS;
                byte st = sState[i];
                if (st == 2) {
                    ++tightS;
                    scoreSumS += sWeight[i];
                    nearbyP2P[nearbyCount++] = sP2P[i];
                    p2pSumSq += sP2P[i] * sP2P[i];
                    Vector3d p = sTP[i];
                    cx += p.x; cy += p.y; cz += p.z;
                    if (p.x < minX) minX = p.x; if (p.x > maxX) maxX = p.x;
                    if (p.y < minY) minY = p.y; if (p.y > maxY) maxY = p.y;
                    if (p.z < minZ) minZ = p.z; if (p.z > maxZ) maxZ = p.z;
                } else if (st == 1) {
                    nearbyP2P[nearbyCount++] = sP2P[i];
                    p2pSumSq += sP2P[i] * sP2P[i];
                } else if (st == 3) {
                    ++conflictsS;
                }
            }

            int validT = 0, tightT = 0, conflictsT = 0;
            double scoreSumT = 0.0;
            for (int j = 0; j < nT; ++j) {
                if (!dstValid[j]) continue;
                ++validT;
                byte st = tState[j];
                if (st == 2) {
                    ++tightT;
                    scoreSumT += tWeight[j];
                    nearbyP2P[nearbyCount++] = tP2P[j];
                    p2pSumSq += tP2P[j] * tP2P[j];
                } else if (st == 1) {
                    nearbyP2P[nearbyCount++] = tP2P[j];
                    p2pSumSq += tP2P[j] * tP2P[j];
                } else if (st == 3) {
                    ++conflictsT;
                }
            }

            double tightFracS = validS > 0 ? (double)tightS / validS : 0.0;
            double tightFracT = validT > 0 ? (double)tightT / validT : 0.0;
            double bidirTightFrac = Math.Min(tightFracS, tightFracT);
            double rawS = validS > 0 ? scoreSumS / validS : 0.0;
            double rawT = validT > 0 ? scoreSumT / validT : 0.0;
            double conflictRatio = (double)(conflictsS + conflictsT) / Math.Max(1, tightS + tightT + conflictsS + conflictsT);
            double qualityScore = (0.5 * (0.5 * (rawS + rawT)) + 0.5 * Math.Min(rawS, rawT)) * Math.Max(0.0, 1.0 - 0.75 * conflictRatio);

            double medianP2P = nearbyCount > 0 ? Median(nearbyP2P, nearbyCount) : double.PositiveInfinity;
            double rmsP2P = nearbyCount > 0 ? Math.Sqrt(p2pSumSq / nearbyCount) : double.PositiveInfinity;

            Vector3d centroid = tightS > 0 ? new Vector3d(cx / tightS, cy / tightS, cz / tightS) : Vector3d.Zero;
            double inlierSpanRatio = 0.0;
            if (tightS >= 2 && MathUtil.IsFinite(minX) && MathUtil.IsFinite(maxX) && normDiag > 0.0) {
                double dx = maxX - minX, dy = maxY - minY, dz = maxZ - minZ;
                inlierSpanRatio = Math.Sqrt(dx * dx + dy * dy + dz * dz) / normDiag;
            }

            // Compute 6-DOF normalized point-to-plane Fisher/Hessian condition ratio + inlier PCA basis.
            double hessianCond = 0.0;
            Matrix3d inlierBasis = Matrix3d.Identity;
            if (tightS >= 6) {
                double radSqSum = 0.0;
                for (int i = 0; i < nS; ++i) {
                    if (sState[i] != 2) continue;
                    radSqSum += (sTP[i] - centroid).LengthSquared;
                }
                double rmsRad = Math.Sqrt(radSqSum / tightS);
                if (rmsRad > 1e-12 && MathUtil.IsFinite(rmsRad)) {
                    double invRad = 1.0 / rmsRad;
                    var hMat = new double[36];
                    double pxx = 0.0, pxy = 0.0, pxz = 0.0, pyy = 0.0, pyz = 0.0, pzz = 0.0;
                    for (int i = 0; i < nS; ++i) {
                        if (sState[i] != 2) continue;
                        Vector3d d = (sTP[i] - centroid) * invRad;
                        pxx += d.x * d.x; pxy += d.x * d.y; pxz += d.x * d.z;
                        pyy += d.y * d.y; pyz += d.y * d.z; pzz += d.z * d.z;
                        Vector3d nHat = sNHat[i];
                        Vector3d tau = d.Cross(nHat);
                        double j0 = tau.x, j1 = tau.y, j2 = tau.z, j3 = nHat.x, j4 = nHat.y, j5 = nHat.z;
                        hMat[0] += j0 * j0; hMat[1] += j0 * j1; hMat[2] += j0 * j2; hMat[3] += j0 * j3; hMat[4] += j0 * j4; hMat[5] += j0 * j5;
                        hMat[6] += j1 * j0; hMat[7] += j1 * j1; hMat[8] += j1 * j2; hMat[9] += j1 * j3; hMat[10] += j1 * j4; hMat[11] += j1 * j5;
                        hMat[12] += j2 * j0; hMat[13] += j2 * j1; hMat[14] += j2 * j2; hMat[15] += j2 * j3; hMat[16] += j2 * j4; hMat[17] += j2 * j5;
                        hMat[18] += j3 * j0; hMat[19] += j3 * j1; hMat[20] += j3 * j2; hMat[21] += j3 * j3; hMat[22] += j3 * j4; hMat[23] += j3 * j5;
                        hMat[24] += j4 * j0; hMat[25] += j4 * j1; hMat[26] += j4 * j2; hMat[27] += j4 * j3; hMat[28] += j4 * j4; hMat[29] += j4 * j5;
                        hMat[30] += j5 * j0; hMat[31] += j5 * j1; hMat[32] += j5 * j2; hMat[33] += j5 * j3; hMat[34] += j5 * j4; hMat[35] += j5 * j5;
                    }
                    double hTrace = hMat[0] + hMat[7] + hMat[14] + hMat[21] + hMat[28] + hMat[35];
                    if (hTrace > 0.0 && MathUtil.IsFinite(hTrace)) {
                        double invH = 1.0 / hTrace;
                        for (int k = 0; k < 36; ++k) hMat[k] *= invH;
                        var eig6 = new SymmetricEigenSolver(6, 4096);
                        if (eig6.Solve(hMat, SymmetricEigenSolver.SortType.Increasing) != SymmetricEigenSolver.NO_CONVERGENCE) {
                            double evMin = eig6.GetEigenvalue(0);
                            double evMax = eig6.GetEigenvalue(5);
                            if (evMax > 0.0 && MathUtil.IsFinite(evMin) && MathUtil.IsFinite(evMax))
                                hessianCond = Math.Max(0.0, evMin) / evMax;
                        }
                    }

                    double pTrace = pxx + pyy + pzz;
                    if (pTrace > 0.0 && MathUtil.IsFinite(pTrace)) {
                        double invP = 1.0 / pTrace;
                        var pCov = new double[9] {
                            pxx * invP, pxy * invP, pxz * invP,
                            pxy * invP, pyy * invP, pyz * invP,
                            pxz * invP, pyz * invP, pzz * invP
                        };
                        var eig3 = new SymmetricEigenSolver(3, 4096);
                        if (eig3.Solve(pCov, SymmetricEigenSolver.SortType.Increasing) != SymmetricEigenSolver.NO_CONVERGENCE) {
                            var v0 = new double[3];
                            var v1 = new double[3];
                            eig3.GetEigenvector(0, v0);
                            eig3.GetEigenvector(1, v1);
                            if (SafeNormalize(new Vector3d(v0[0], v0[1], v0[2]), out Vector3d c0) &&
                                SafeNormalize(new Vector3d(v1[0], v1[1], v1[2]), out Vector3d c1)) {
                                c0 = CanonicalizeSign(c0);
                                c1 = CanonicalizeSign(c1 - c0.Dot(c1) * c0);
                                if (SafeNormalize(c1, out c1) && SafeNormalize(c0.Cross(c1), out Vector3d c2)) {
                                    inlierBasis = new Matrix3d(
                                        c0.x, c1.x, c2.x,
                                        c0.y, c1.y, c2.y,
                                        c0.z, c1.z, c2.z);
                                }
                            }
                        }
                    }
                }
            } else {
                // Fallback PCA of transformed source cloud so symmetry probes still have a valid center/frame.
                var transformed = new Vector3d[nS];
                for (int i = 0; i < nS; ++i) transformed[i] = r * srcPts[i] + t;
                ComputePcaFrame(transformed, srcValid, out centroid, out inlierBasis);
            }

            return new AlignmentVerification {
                QualityScore = qualityScore,
                BidirTightFrac = bidirTightFrac,
                TightFracS = tightFracS,
                TightFracT = tightFracT,
                TightInliersS = tightS,
                TightInliersT = tightT,
                ConflictRatio = conflictRatio,
                MedianP2P = medianP2P,
                RmsP2P = rmsP2P,
                HessianCondRatio = hessianCond,
                InlierSpanRatio = inlierSpanRatio,
                InlierCentroid = centroid,
                InlierPcaBasis = inlierBasis
            };
        }

        static void AddOrUpdateVerifiedHypothesis(
            List<VerifiedHypothesis> list,
            Matrix3d coarseR,
            Vector3d coarseT,
            Matrix3d r,
            Vector3d t,
            AlignmentVerification v,
            bool converged,
            int iters,
            double normDiag)
        {
            var entry = new VerifiedHypothesis {
                CoarseR = coarseR,
                CoarseT = coarseT,
                R = r,
                T = t,
                Verify = v,
                Converged = converged,
                Iters = iters
            };
            for (int i = 0; i < list.Count; ++i) {
                if (!IsDistinctPose(list[i].R, list[i].T, r, t, normDiag)) {
                    if (v.QualityScore > list[i].Verify.QualityScore ||
                        (v.QualityScore == list[i].Verify.QualityScore && v.MedianP2P < list[i].Verify.MedianP2P)) {
                        list[i] = entry;
                    }
                    return;
                }
            }
            list.Add(entry);
        }

        static void SortVerifiedHypotheses(List<VerifiedHypothesis> list)
        {
            list.Sort((a, b) => {
                int c = b.Verify.QualityScore.CompareTo(a.Verify.QualityScore);
                if (c != 0) return c;
                c = a.Verify.MedianP2P.CompareTo(b.Verify.MedianP2P);
                if (c != 0) return c;
                return b.Verify.BidirTightFrac.CompareTo(a.Verify.BidirTightFrac);
            });
        }

        static AlignmentVerification? FindBestDistinctRunnerUp(List<VerifiedHypothesis> sorted, double normDiag)
        {
            if (sorted.Count < 2) return null;
            VerifiedHypothesis best = sorted[0];
            for (int i = 1; i < sorted.Count; ++i) {
                if (IsDistinctPose(best.R, best.T, sorted[i].R, sorted[i].T, normDiag))
                    return sorted[i].Verify;
            }
            return null;
        }

        static void EvaluateAcceptance(
            PointCloudRegistrationResult result,
            AlignmentVerification v,
            AlignmentVerification? runnerUp,
            int validS,
            int validT,
            double spacing,
            double normDiag,
            double usedMaxCorrNorm,
            int minCorrespondences,
            RegistrationRobustLoss loss,
            bool isGlobalOnly,
            bool checkDistinctCompetitor)
        {
            int minCloud = Math.Min(validS, validT);
            int minReq = Math.Min(Math.Max(minCorrespondences, 12), Math.Max(3, minCloud / 2));
            double minFrac = isGlobalOnly ? 0.15 : 0.18;

            // Gate 1: minimum bidirectional tight surface support.
            if (v.TightInliersS < minReq || v.TightInliersT < minReq || v.BidirTightFrac < minFrac) {
                result.Status = PointCloudRegistrationStatus.InsufficientCorrespondences;
                result.Message = "Bidirectional surface overlap is too small for a reliable alignment.";
                return;
            }

            // Gate 2: tight surface residual and close normal-conflict check.
            if (!isGlobalOnly) {
                bool fineUnweighted = !checkDistinctCompetitor && loss == RegistrationRobustLoss.None;
                double maxMedP2P = fineUnweighted
                    ? Math.Max(0.15 * usedMaxCorrNorm, 0.22 * spacing)
                    : Math.Max(0.22 * spacing, 0.0025 * normDiag);
                double maxRmsP2P = fineUnweighted
                    ? Math.Max(0.25 * usedMaxCorrNorm, 0.35 * spacing)
                    : Math.Max(0.32 * spacing, 0.004 * normDiag);
                double maxConflict = fineUnweighted ? 0.35 : 0.22;

                if (!MathUtil.IsFinite(v.MedianP2P) || v.MedianP2P > maxMedP2P ||
                    !MathUtil.IsFinite(v.RmsP2P) || v.RmsP2P > maxRmsP2P) {
                    result.Status = PointCloudRegistrationStatus.InsufficientCorrespondences;
                    result.Message = "Surface point-to-plane residuals exceed tight verification tolerance.";
                    return;
                }
                if (v.ConflictRatio > maxConflict) {
                    result.Status = PointCloudRegistrationStatus.InsufficientCorrespondences;
                    result.Message = "Aligned surfaces exhibit too many close normal-conflicting contacts.";
                    return;
                }
            } else {
                if (v.ConflictRatio > 0.30) {
                    result.Status = PointCloudRegistrationStatus.InsufficientCorrespondences;
                    result.Message = "Coarse aligned surfaces exhibit too many close normal-conflicting contacts.";
                    return;
                }
            }

            // Gate 3: 6-DOF geometric conditioning & spatial lever arm (catches planes, spheres, cylinders, flat patches).
            if (v.HessianCondRatio < 2e-3) {
                result.Status = PointCloudRegistrationStatus.Ambiguous;
                result.Message = "Overlapping surface geometry does not uniquely constrain all 6 rigid degrees of freedom.";
                return;
            }
            if (v.InlierSpanRatio < 0.18) {
                result.Status = PointCloudRegistrationStatus.Ambiguous;
                result.Message = "Overlapping surface region is too spatially localized to uniquely determine global pose.";
                return;
            }

            // Gate 4: competing distinct rigid pose / discrete symmetry check.
            if (checkDistinctCompetitor && runnerUp.HasValue) {
                AlignmentVerification ru = runnerUp.Value;
                if (v.QualityScore > 0.0 && ru.BidirTightFrac >= 0.15 && ru.QualityScore >= CompetitorRatioThreshold(v.BidirTightFrac) * v.QualityScore) {
                    result.Status = PointCloudRegistrationStatus.Ambiguous;
                    result.Message = "Multiple distinct rigid poses achieve comparable surface fit (symmetric or ambiguous overlap).";
                    return;
                }
            }

            result.Status = PointCloudRegistrationStatus.Success;
            result.Message = string.Empty;
        }

        // Second-sign consistency check executed once on the final winning alignment.
        // Estimated overlap alone cannot separate low-overlap wrong shifts/flips from valid partial or outlier-heavy
        // scans, so we check (1) coherent points contradicting the opposite surface's free space or interior and
        // (2) spatially coherent tight-inlier residual bias (which distinguishes systematic flips from zero-mean noise).
        static void EvaluateSurfaceConsistency(
            PointCloudRegistrationResult result,
            Vector3d[] srcPts,
            Vector3d[] srcNrm,
            bool[] srcValid,
            Vector3d[] dstPts,
            Vector3d[] dstNrm,
            bool[] dstValid,
            Matrix3d r,
            Vector3d t,
            double normDiag,
            double cosMaxAngle,
            double maxNormalAngleDeg,
            bool allowParallel,
            CancellationToken ct)
        {
            if (maxNormalAngleDeg >= 180.0 || ct.IsCancellationRequested)
                return;

            ExtractCoherentCloud(srcPts, srcNrm, srcValid, r, t, applyTransform: true, allowParallel, ct,
                out Vector3d[] cohSrcPts, out Vector3d[] cohSrcNrm);
            if (ct.IsCancellationRequested) return;
            ExtractCoherentCloud(dstPts, dstNrm, dstValid, Matrix3d.Identity, Vector3d.Zero, applyTransform: false, allowParallel, ct,
                out Vector3d[] cohDstPts, out Vector3d[] cohDstNrm);
            if (ct.IsCancellationRequested) return;

            int nS = cohSrcPts.Length;
            int nT = cohDstPts.Length;
            if (nS < 12 || nT < 12)
                return;

            double minX = double.PositiveInfinity, minY = double.PositiveInfinity, minZ = double.PositiveInfinity;
            double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity, maxZ = double.NegativeInfinity;
            for (int i = 0; i < nS; ++i) {
                Vector3d p = cohSrcPts[i];
                if (p.x < minX) minX = p.x; if (p.x > maxX) maxX = p.x;
                if (p.y < minY) minY = p.y; if (p.y > maxY) maxY = p.y;
                if (p.z < minZ) minZ = p.z; if (p.z > maxZ) maxZ = p.z;
            }
            for (int j = 0; j < nT; ++j) {
                Vector3d p = cohDstPts[j];
                if (p.x < minX) minX = p.x; if (p.x > maxX) maxX = p.x;
                if (p.y < minY) minY = p.y; if (p.y > maxY) maxY = p.y;
                if (p.z < minZ) minZ = p.z; if (p.z > maxZ) maxZ = p.z;
            }
            double dx = maxX - minX, dy = maxY - minY, dz = maxZ - minZ;
            double cohDiag = Math.Sqrt(dx * dx + dy * dy + dz * dz);
            if (!MathUtil.IsFinite(cohDiag) || !(cohDiag > 0.0))
                cohDiag = normDiag;
            if (!(cohDiag > 0.0))
                return;

            var srcTree = new KdTree3d(cohSrcPts);
            var dstTree = new KdTree3d(cohDstPts);

            double rLo = 0.04 * cohDiag;
            double rOff = 0.03 * cohDiag;
            double rTight = 0.025 * cohDiag;
            double rTightSq = rTight * rTight;
            double rPlane = 0.005 * cohDiag;
            double tightDeg = Math.Min(maxNormalAngleDeg, 45.0);
            double cosTight = Math.Max(cosMaxAngle, CoreMath.Cos(tightDeg * (Math.PI / 180.0)));

            // 1. Bidirectional signed free-space (exterior) and penetration (interior) contradiction.
            int extS = 0, intS = 0, tightCount = 0;
            var tightPts = new Vector3d[nS];
            var tightSgn = new double[nS];

            for (int i = 0; i < nS; ++i) {
                if (ct.IsCancellationRequested) return;
                Vector3d p = cohSrcPts[i];
                int j = dstTree.FindNearest(p, out double d2);
                if (j < 0) continue;
                double d = Math.Sqrt(d2);
                Vector3d diff = p - cohDstPts[j];
                double sgn = diff.Dot(cohDstNrm[j]);
                if (d > rLo) {
                    if (sgn > rOff) ++extS;
                    else if (sgn < -rOff) ++intS;
                }
                if (d2 <= rTightSq && cohSrcNrm[i].Dot(cohDstNrm[j]) >= cosTight) {
                    Vector3d nSum = cohSrcNrm[i] + cohDstNrm[j];
                    double nLen = nSum.Length;
                    if (nLen > 1e-12) {
                        double spl = diff.Dot(nSum) / nLen;
                        if (MathUtil.IsFinite(spl) && Math.Abs(spl) <= rPlane) {
                            tightPts[tightCount] = p;
                            tightSgn[tightCount] = spl;
                            ++tightCount;
                        }
                    }
                }
            }

            int extT = 0, intT = 0;
            for (int j = 0; j < nT; ++j) {
                if (ct.IsCancellationRequested) return;
                Vector3d q = cohDstPts[j];
                int i = srcTree.FindNearest(q, out double d2);
                if (i < 0) continue;
                double d = Math.Sqrt(d2);
                if (d > rLo) {
                    double sgn = (q - cohSrcPts[i]).Dot(cohSrcNrm[i]);
                    if (sgn > rOff) ++extT;
                    else if (sgn < -rOff) ++intT;
                }
            }

            double extFrac = Math.Max((double)extS / nS, (double)extT / nT);
            double intFrac = Math.Max((double)intS / nS, (double)intT / nT);
            if (extFrac > 0.22 || intFrac > 0.18 || extFrac + intFrac > 0.34) {
                result.Status = PointCloudRegistrationStatus.InsufficientCorrespondences;
                result.Message = "Aligned clouds have too many coherent points contradicting the opposite surface's free space or interior.";
                return;
            }

            // 2. Spatially coherent tight-inlier residual bias (rejects systematic thin-wall flips while allowing zero-mean noise).
            if (tightCount >= 12) {
                var tightArr = new Vector3d[tightCount];
                var absRes = new double[tightCount];
                for (int i = 0; i < tightCount; ++i) {
                    tightArr[i] = tightPts[i];
                    absRes[i] = Math.Abs(tightSgn[i]);
                }
                double medAbs = Median(absRes, tightCount);
                if (medAbs > 0.0 && MathUtil.IsFinite(medAbs)) {
                    double thr = 0.2 * medAbs;
                    var tightTree = new KdTree3d(tightArr);
                    int kQuery = Math.Min(tightCount, 7);
                    var idxBuf = new int[kQuery];
                    var distBuf = new double[kQuery];
                    int agree = 0, totalNbr = 0, biasSamples = 0;
                    double biasSum = 0.0;

                    for (int i = 0; i < tightCount; ++i) {
                        if (ct.IsCancellationRequested) return;
                        double ri = tightSgn[i];
                        if (Math.Abs(ri) < thr) continue;
                        int found = tightTree.FindKNearest(tightArr[i], kQuery, idxBuf, distBuf);
                        int sgnI = ri >= 0.0 ? 1 : -1;
                        double nbrSum = 0.0;
                        int nbrCnt = 0;
                        for (int tIdx = 0; tIdx < found; ++tIdx) {
                            int j = idxBuf[tIdx];
                            if (j == i) continue;
                            double rj = tightSgn[j];
                            if ((rj >= 0.0 ? 1 : -1) == sgnI) ++agree;
                            ++totalNbr;
                            nbrSum += rj;
                            ++nbrCnt;
                        }
                        if (nbrCnt > 0) {
                            biasSum += Math.Abs(nbrSum / nbrCnt) / cohDiag;
                            ++biasSamples;
                        }
                    }

                    if (biasSamples >= 8 && totalNbr > 0) {
                        double signAgr = (double)agree / totalNbr;
                        double cohBias = biasSum / biasSamples;
                        if (cohBias > 1.2e-3 && signAgr >= 0.70) {
                            result.Status = PointCloudRegistrationStatus.InsufficientCorrespondences;
                            result.Message = "Aligned surfaces exhibit a spatially coherent point-to-plane residual bias.";
                        }
                    }
                }
            }
        }

        // Retains surface-coherent points by rejecting isolated outliers whose 4th-nearest-neighbor distance
        // exceeds 2.5 * median(d4). Deterministic and strictly 2^k scale-invariant.
        static void ExtractCoherentCloud(
            Vector3d[] pts,
            Vector3d[] nrm,
            bool[] valid,
            Matrix3d r,
            Vector3d t,
            bool applyTransform,
            bool allowParallel,
            CancellationToken ct,
            out Vector3d[] outPts,
            out Vector3d[] outNrm)
        {
            int n = pts.Length;
            int validCount = 0;
            for (int i = 0; i < n; ++i)
                if (valid[i]) ++validCount;

            var vPts = new Vector3d[validCount];
            var vNrm = new Vector3d[validCount];
            int w = 0;
            for (int i = 0; i < n; ++i) {
                if (!valid[i]) continue;
                vPts[w] = applyTransform ? (r * pts[i] + t) : pts[i];
                vNrm[w] = applyTransform ? (r * nrm[i]) : nrm[i];
                ++w;
            }

            if (validCount < 8) {
                outPts = vPts;
                outNrm = vNrm;
                return;
            }

            var tree = new KdTree3d(vPts);
            const int kQuery = 5; // self + 4 nearest neighbors
            var d4 = new double[validCount];

            Action<int, NeighborWork> body = (i, work) => {
                if (ct.IsCancellationRequested) return;
                int found = tree.FindKNearest(vPts[i], kQuery, work.Indices, work.DistSq);
                d4[i] = found >= kQuery ? Math.Sqrt(work.DistSq[found - 1]) : 0.0;
            };

            if (allowParallel && validCount >= 128)
                gParallel.ForRange(validCount, () => new NeighborWork(kQuery), body);
            else {
                var work = new NeighborWork(kQuery);
                for (int i = 0; i < validCount; ++i) body(i, work);
            }

            if (ct.IsCancellationRequested) {
                outPts = vPts;
                outNrm = vNrm;
                return;
            }

            var d4Copy = new double[validCount];
            Array.Copy(d4, d4Copy, validCount);
            double medD4 = Median(d4Copy, validCount);
            if (!(medD4 > 0.0) || !MathUtil.IsFinite(medD4)) {
                outPts = vPts;
                outNrm = vNrm;
                return;
            }

            double maxD4 = 2.5 * medD4;
            int keep = 0;
            for (int i = 0; i < validCount; ++i)
                if (d4[i] <= maxD4) ++keep;

            if (keep < 6) {
                outPts = vPts;
                outNrm = vNrm;
                return;
            }

            outPts = new Vector3d[keep];
            outNrm = new Vector3d[keep];
            int ow = 0;
            for (int i = 0; i < validCount; ++i) {
                if (d4[i] <= maxD4) {
                    outPts[ow] = vPts[i];
                    outNrm[ow] = vNrm[i];
                    ++ow;
                }
            }
        }

        static void RunGncIrls(
            Vector3d[] srcPts,
            Vector3d[] dstPts,
            Correspondence[] corrs,
            double voxelSize,
            double normDiag,
            int maxIterations,
            bool isSeeded,
            ref Matrix3d r,
            ref Vector3d t,
            out int iterations,
            CancellationToken ct)
        {
            double stopDist = Math.Max(0.75 * voxelSize, 1e-4 * normDiag);
            double stopMu = stopDist * stopDist;
            double startDist = isSeeded ? Math.Max(2.5 * voxelSize, 4.0 * stopDist) : normDiag;
            double mu = Math.Max(startDist * startDist, stopMu * 4.0);
            int stages = Math.Max(1, maxIterations / 2);
            double divFactor = mu > stopMu
                ? Math.Max(1.4, CoreMath.Exp(CoreMath.Log(mu / stopMu) / stages))
                : 1.4;

            var a = new double[36];
            var b = new double[6];
            var xi = new double[6];
            iterations = 0;
            int subIter = 0;

            for (int iter = 0; iter < maxIterations; ++iter) {
                if (ct.IsCancellationRequested) return;

                iterations = iter + 1;
                Array.Clear(a, 0, 36);
                Array.Clear(b, 0, 6);
                double wSum = 0.0;

                for (int i = 0; i < corrs.Length; ++i) {
                    Vector3d p = r * srcPts[corrs[i].Src] + t;
                    Vector3d e = p - dstPts[corrs[i].Dst];
                    double r2 = e.LengthSquared;
                    double ratio = mu / (mu + r2);
                    double w = ratio * ratio;
                    if (w <= 1e-16) continue;
                    wSum += w;

                    AccumulateRow6(a, b, w, 0.0, p.z, -p.y, 1.0, 0.0, 0.0, e.x);
                    AccumulateRow6(a, b, w, -p.z, 0.0, p.x, 0.0, 1.0, 0.0, e.y);
                    AccumulateRow6(a, b, w, p.y, -p.x, 0.0, 0.0, 0.0, 1.0, e.z);
                }

                if (!(wSum > 1e-12)) break;

                double diagScale = 0.0;
                for (int k = 0; k < 6; ++k)
                    diagScale = Math.Max(diagScale, a[k * 6 + k]);
                if (!(diagScale > 0.0) || !MathUtil.IsFinite(diagScale)) break;

                double damp = 1e-6 * diagScale;
                for (int k = 0; k < 6; ++k)
                    a[k * 6 + k] += damp;

                if (!SolveLinear6x6(a, b, xi)) break;

                var omega = new Vector3d(xi[0], xi[1], xi[2]);
                var v = new Vector3d(xi[3], xi[4], xi[5]);
                double wLen = omega.Length;
                double vLen = v.Length;
                if (!MathUtil.IsFinite(wLen) || !MathUtil.IsFinite(vLen)) break;

                if (wLen > 0.5) {
                    double s = 0.5 / wLen;
                    omega *= s;
                    v *= s;
                    wLen = 0.5;
                    vLen *= s;
                }

                Matrix3d dR = ExpSO3(omega);
                r = dR * r;
                t = dR * t + v;
                if ((iter & 3) == 3) r = ProjectSO3(r);

                ++subIter;
                if ((wLen < 1e-4 && vLen < 1e-4 * normDiag) || subIter >= 2) {
                    if (mu <= stopMu && wLen < 1e-5 && vLen < 1e-5 * normDiag) break;
                    if (mu > stopMu) {
                        mu = Math.Max(stopMu, mu / divFactor);
                        subIter = 0;
                    }
                }
            }

            r = ProjectSO3(r);
        }

        // ---- Symmetric Point-to-Plane ICP (Rusinkiewicz, SIGGRAPH 2019) ----

        static bool RunSymmetricIcp(
            Vector3d[] srcPts,
            Vector3d[] srcNrm,
            bool[] srcValid,
            Vector3d[] dstPts,
            Vector3d[] dstNrm,
            bool[] dstValid,
            KdTree3d dstTree,
            ref Matrix3d r,
            ref Vector3d t,
            double maxCorrDist,
            double cosMaxAngle,
            double normDiag,
            RegistrationRobustLoss loss,
            double lossScaleOpt,
            int maxIterations,
            double rotTolRad,
            double relTransTol,
            bool allowParallel,
            out int iterations,
            out bool insufficientInliers,
            CancellationToken ct,
            Action<string>? phaseHook)
        {
            int nS = srcPts.Length;
            double maxDistSq = maxCorrDist * maxCorrDist;
            if (!MathUtil.IsFinite(maxDistSq)) maxDistSq = double.MaxValue;
            double transTol = relTransTol * normDiag;

            var corrTarget = new int[nS];
            var corrValid = new bool[nS];
            var corrDistPlane = new double[nS];
            var absResiduals = new double[nS];
            var a = new double[36];
            var b = new double[6];
            var x = new double[6];
            iterations = 0;
            insufficientInliers = false;

            for (int iter = 0; iter < maxIterations; ++iter) {
                phaseHook?.Invoke("icp_iter");
                if (ct.IsCancellationRequested) return false;

                iterations = iter + 1;
                Matrix3d rSnap = r;
                Vector3d tSnap = t;

                Action<int> findCorr = (i) => {
                    corrValid[i] = false;
                    if (ct.IsCancellationRequested || !srcValid[i]) return;

                    Vector3d tp = rSnap * srcPts[i] + tSnap;
                    if (!tp.IsFinite) return;
                    int j = dstTree.FindNearest(tp, out double d2);
                    if (j < 0 || !dstValid[j] || d2 > maxDistSq) return;

                    Vector3d tn = rSnap * srcNrm[i];
                    if (tn.Dot(dstNrm[j]) < cosMaxAngle) return;

                    Vector3d nSum = tn + dstNrm[j];
                    double nLen = nSum.Length;
                    if (!(nLen > 1e-12)) return;

                    corrTarget[i] = j;
                    corrDistPlane[i] = Math.Abs((tp - dstPts[j]).Dot(nSum)) / nLen;
                    corrValid[i] = true;
                };

                if (allowParallel && nS >= 128) gParallel.ForRange(nS, findCorr);
                else for (int i = 0; i < nS; ++i) findCorr(i);

                if (ct.IsCancellationRequested) return false;

                int resCount = 0;
                double mx = 0.0, my = 0.0, mz = 0.0;
                for (int i = 0; i < nS; ++i) {
                    if (!corrValid[i]) continue;
                    absResiduals[resCount++] = corrDistPlane[i];
                    Vector3d tp = r * srcPts[i] + t;
                    Vector3d q = dstPts[corrTarget[i]];
                    mx += 0.5 * (tp.x + q.x);
                    my += 0.5 * (tp.y + q.y);
                    mz += 0.5 * (tp.z + q.z);
                }

                if (resCount < 3) {
                    insufficientInliers = true;
                    return false;
                }

                var center = new Vector3d(mx / resCount, my / resCount, mz / resCount);
                double cutoff = lossScaleOpt;
                if (cutoff <= 0.0 && loss != RegistrationRobustLoss.None) {
                    double mad = Median(absResiduals, resCount);
                    double sigma = 1.4826 * mad;
                    cutoff = loss == RegistrationRobustLoss.Huber
                        ? Math.Max(1.345 * sigma, 0.10 * maxCorrDist)
                        : Math.Max(4.685 * sigma, 0.25 * maxCorrDist);
                }

                Array.Clear(a, 0, 36);
                Array.Clear(b, 0, 6);
                double wSum = 0.0;
                int activeInliers = 0;

                for (int i = 0; i < nS; ++i) {
                    if (!corrValid[i]) continue;
                    double w = RobustWeight(corrDistPlane[i], loss, cutoff);
                    if (!(w > 0.0)) continue;

                    int j = corrTarget[i];
                    Vector3d p = (r * srcPts[i] + t) - center;
                    Vector3d q = dstPts[j] - center;
                    Vector3d nSum = (r * srcNrm[i]) + dstNrm[j];
                    Vector3d c = (p + q).Cross(nSum);
                    double d = (p - q).Dot(nSum);

                    AccumulateRow6(a, b, w, c.x, c.y, c.z, nSum.x, nSum.y, nSum.z, d);
                    wSum += w;
                    ++activeInliers;
                }

                if (activeInliers < 3 || !(wSum > 0.0)) {
                    insufficientInliers = true;
                    return false;
                }

                double diagScale = 0.0;
                for (int k = 0; k < 6; ++k)
                    diagScale = Math.Max(diagScale, a[k * 6 + k]);
                if (!(diagScale > 0.0) || !MathUtil.IsFinite(diagScale)) {
                    insufficientInliers = true;
                    return false;
                }

                double damp = 1e-9 * diagScale;
                for (int k = 0; k < 6; ++k)
                    a[k * 6 + k] += damp;

                if (!SolveLinear6x6(a, b, x)) {
                    insufficientInliers = true;
                    return false;
                }

                var aVec = new Vector3d(x[0], x[1], x[2]);
                var tVec = new Vector3d(x[3], x[4], x[5]);
                double aLen = aVec.Length;
                double tLen = tVec.Length;
                if (!MathUtil.IsFinite(aLen) || !MathUtil.IsFinite(tLen)) return false;

                Matrix3d rHalf;
                double stepAngle;
                if (aLen > 0.0) {
                    double halfAngle = CoreMath.Atan2(aLen, 1.0);
                    stepAngle = 2.0 * halfAngle;
                    rHalf = ExpSO3((aVec / aLen) * halfAngle);
                } else {
                    stepAngle = 0.0;
                    rHalf = Matrix3d.Identity;
                }
                Matrix3d rStep = rHalf * rHalf;
                Vector3d tStep = (center - rStep * center) + rHalf * tVec;

                r = ProjectSO3(rStep * r);
                t = rStep * t + tStep;

                if (stepAngle <= rotTolRad && tStep.Length <= transTol)
                    return true;
            }

            return false;
        }

        static double RobustWeight(double absResidual, RegistrationRobustLoss loss, double scale)
        {
            if (loss == RegistrationRobustLoss.None) return 1.0;
            if (scale <= 0.0) return 0.0;
            if (loss == RegistrationRobustLoss.Huber)
                return absResidual <= scale ? 1.0 : scale / absResidual;
            if (absResidual >= scale) return 0.0;
            double u = absResidual / scale;
            double s = 1.0 - u * u;
            return s * s;
        }

        static void EvaluateMetrics(
            Vector3d[] srcPts,
            Vector3d[] srcNrm,
            bool[] srcValid,
            Vector3d[] dstPts,
            Vector3d[] dstNrm,
            bool[] dstValid,
            KdTree3d dstTree,
            Matrix3d r,
            Vector3d t,
            double maxCorrDist,
            double cosMaxAngle,
            int scaleExp,
            out int inliers,
            out int totalEvaluated,
            out double rmse,
            out double planeRmse)
        {
            double maxDistSq = maxCorrDist * maxCorrDist;
            if (!MathUtil.IsFinite(maxDistSq)) maxDistSq = double.MaxValue;
            double ptScale = 0.0, ptSsq = 1.0;
            double plScale = 0.0, plSsq = 1.0;
            bool ptAny = false, plAny = false;
            inliers = 0;
            totalEvaluated = 0;

            for (int i = 0; i < srcPts.Length; ++i) {
                if (!srcValid[i]) continue;
                ++totalEvaluated;
                Vector3d tp = r * srcPts[i] + t;
                if (!tp.IsFinite) continue;
                int j = dstTree.FindNearest(tp, out double d2);
                if (j < 0 || !dstValid[j] || d2 > maxDistSq) continue;
                Vector3d tn = r * srcNrm[i];
                if (tn.Dot(dstNrm[j]) < cosMaxAngle) continue;
                Vector3d nSum = tn + dstNrm[j];
                double nLen = nSum.Length;
                if (!(nLen > 1e-12)) continue;

                double ptDist = Math.Sqrt(d2);
                double plDist = Math.Abs((tp - dstPts[j]).Dot(nSum)) / nLen;
                if (!MathUtil.IsFinite(ptDist) || !MathUtil.IsFinite(plDist)) continue;

                AccumulateScaledSquare(ptDist, ref ptScale, ref ptSsq, ref ptAny);
                AccumulateScaledSquare(plDist, ref plScale, ref plSsq, ref plAny);
                ++inliers;
            }

            if (inliers > 0) {
                double invN = 1.0 / inliers;
                double normPtRmse = ptAny ? ptScale * Math.Sqrt(ptSsq * invN) : 0.0;
                double normPlRmse = plAny ? plScale * Math.Sqrt(plSsq * invN) : 0.0;
                rmse = ScalePow2(normPtRmse, scaleExp);
                planeRmse = ScalePow2(normPlRmse, scaleExp);
            } else {
                rmse = double.NaN;
                planeRmse = double.NaN;
            }
        }

        // BLAS-style scaled sum-of-squares accumulation (overflow/underflow safe across all finite exponents).
        static void AccumulateScaledSquare(double value, ref double scale, ref double ssq, ref bool any)
        {
            if (value == 0.0) return;
            if (!any) {
                scale = value;
                ssq = 1.0;
                any = true;
                return;
            }
            if (value > scale) {
                double ratio = scale / value;
                ssq = 1.0 + ssq * ratio * ratio;
                scale = value;
            } else {
                double ratio = value / scale;
                ssq += ratio * ratio;
            }
        }

        // ---- Linear Algebra & Lie-Group Helpers (Zero libm) ----

        static void AccumulateRow6(double[] a, double[] b, double w, double j0, double j1, double j2, double j3, double j4, double j5, double residual)
        {
            double w0 = w * j0, w1 = w * j1, w2 = w * j2, w3 = w * j3, w4 = w * j4, w5 = w * j5;
            a[0] += w0 * j0; a[1] += w0 * j1; a[2] += w0 * j2; a[3] += w0 * j3; a[4] += w0 * j4; a[5] += w0 * j5;
            a[6] += w1 * j0; a[7] += w1 * j1; a[8] += w1 * j2; a[9] += w1 * j3; a[10] += w1 * j4; a[11] += w1 * j5;
            a[12] += w2 * j0; a[13] += w2 * j1; a[14] += w2 * j2; a[15] += w2 * j3; a[16] += w2 * j4; a[17] += w2 * j5;
            a[18] += w3 * j0; a[19] += w3 * j1; a[20] += w3 * j2; a[21] += w3 * j3; a[22] += w3 * j4; a[23] += w3 * j5;
            a[24] += w4 * j0; a[25] += w4 * j1; a[26] += w4 * j2; a[27] += w4 * j3; a[28] += w4 * j4; a[29] += w4 * j5;
            a[30] += w5 * j0; a[31] += w5 * j1; a[32] += w5 * j2; a[33] += w5 * j3; a[34] += w5 * j4; a[35] += w5 * j5;
            b[0] -= w0 * residual;
            b[1] -= w1 * residual;
            b[2] -= w2 * residual;
            b[3] -= w3 * residual;
            b[4] -= w4 * residual;
            b[5] -= w5 * residual;
        }

        static bool SolveLinear6x6(double[] a, double[] b, double[] x)
        {
            var m = new double[36];
            var rhs = new double[6];
            Array.Copy(a, m, 36);
            Array.Copy(b, rhs, 6);

            for (int col = 0; col < 6; ++col) {
                int pivotRow = col;
                double pivotAbs = Math.Abs(m[col * 6 + col]);
                for (int row = col + 1; row < 6; ++row) {
                    double v = Math.Abs(m[row * 6 + col]);
                    if (v > pivotAbs) { pivotAbs = v; pivotRow = row; }
                }
                if (!(pivotAbs > 1e-18) || !MathUtil.IsFinite(pivotAbs)) return false;

                if (pivotRow != col) {
                    for (int k = col; k < 6; ++k) {
                        double tmp = m[col * 6 + k];
                        m[col * 6 + k] = m[pivotRow * 6 + k];
                        m[pivotRow * 6 + k] = tmp;
                    }
                    double tr = rhs[col]; rhs[col] = rhs[pivotRow]; rhs[pivotRow] = tr;
                }

                double pivot = m[col * 6 + col];
                for (int row = col + 1; row < 6; ++row) {
                    double factor = m[row * 6 + col] / pivot;
                    m[row * 6 + col] = 0.0;
                    for (int k = col + 1; k < 6; ++k)
                        m[row * 6 + k] -= factor * m[col * 6 + k];
                    rhs[row] -= factor * rhs[col];
                }
            }

            for (int row = 5; row >= 0; --row) {
                double sum = rhs[row];
                for (int k = row + 1; k < 6; ++k)
                    sum -= m[row * 6 + k] * x[k];
                double val = sum / m[row * 6 + row];
                if (!MathUtil.IsFinite(val)) return false;
                x[row] = val;
            }
            return true;
        }

        static Matrix3d ExpSO3(Vector3d w)
        {
            double theta = w.Length;
            double c1, c2;
            if (theta < 1e-8) {
                double t2 = theta * theta;
                c1 = 1.0 - t2 * (1.0 / 6.0);
                c2 = 0.5 - t2 * (1.0 / 24.0);
            } else {
                double half = 0.5 * theta;
                double sh = CoreMath.Sin(half);
                c1 = CoreMath.Sin(theta) / theta;
                c2 = (2.0 * sh * sh) / (theta * theta);
            }
            double wx = w.x, wy = w.y, wz = w.z;
            double xx = wx * wx, yy = wy * wy, zz = wz * wz;
            double xy = wx * wy, xz = wx * wz, yz = wy * wz;
            return new Matrix3d(
                1.0 - c2 * (yy + zz), c2 * xy - c1 * wz, c2 * xz + c1 * wy,
                c2 * xy + c1 * wz, 1.0 - c2 * (xx + zz), c2 * yz - c1 * wx,
                c2 * xz - c1 * wy, c2 * yz + c1 * wx, 1.0 - c2 * (xx + yy));
        }

        static Matrix3d ProjectSO3(Matrix3d m)
        {
            var q = new Quaterniond(m);
            double len = q.Normalize();
            if (!(len > 0.0) || !MathUtil.IsFinite(len)) return Matrix3d.Identity;
            if (q.w < 0.0) q = -q;
            return q.ToRotationMatrix();
        }

        static double RotationAngleRad(Matrix3d a, Matrix3d b)
        {
            var q = new Quaterniond(a.Transpose() * b);
            q.Normalize();
            return 2.0 * CoreMath.Atan2(Math.Sqrt(q.x * q.x + q.y * q.y + q.z * q.z), Math.Abs(q.w));
        }

        static bool IsMatrixFinite(Matrix3d m)
        {
            return m.Row0.IsFinite && m.Row1.IsFinite && m.Row2.IsFinite;
        }

        static bool IsOrthonormalRotation(Matrix3d r, double tol)
        {
            if (!IsMatrixFinite(r)) return false;
            Matrix3d prod = r.Transpose() * r;
            for (int row = 0; row < 3; ++row)
                for (int col = 0; col < 3; ++col)
                    if (Math.Abs(prod[row, col] - (row == col ? 1.0 : 0.0)) > tol)
                        return false;
            return Math.Abs(r.Determinant - 1.0) <= tol;
        }

        static bool SafeNormalize(Vector3d v, out Vector3d unit)
        {
            double maxAbs = v.MaxAbs;
            if (!(maxAbs > 0.0) || !MathUtil.IsFinite(maxAbs)) {
                unit = Vector3d.Zero;
                return false;
            }
            int e = Exponent(maxAbs);
            // Scale components directly so subnormals (e < -1022) never overflow ScalePow2(1.0, -e).
            var scaled = new Vector3d(ScalePow2(v.x, -e), ScalePow2(v.y, -e), ScalePow2(v.z, -e));
            double len = scaled.Length;
            if (!(len > 0.0) || !MathUtil.IsFinite(len)) {
                unit = Vector3d.Zero;
                return false;
            }
            double invLen = 1.0 / len;
            unit = new Vector3d(scaled.x * invLen, scaled.y * invLen, scaled.z * invLen);
            return unit.IsFinite;
        }

        static int Exponent(double v)
        {
            if (v == 0.0) return 0;
            int e = (int)(BitConverter.DoubleToInt64Bits(v) >> 52) & 0x7FF;
            if (e > 0) return e - 1023;
            return ((int)(BitConverter.DoubleToInt64Bits(v * (1L << 54)) >> 52) & 0x7FF) - 1023 - 54;
        }

        static double ScalePow2(double v, int e)
        {
            return CoreMath.Ldexp(v, e);
        }

        static double Clamp(double v, double lo, double hi)
        {
            return v < lo ? lo : (v > hi ? hi : v);
        }

        static int TrailingZeroCount64(ulong x)
        {
            if (x == 0UL) return 64;
            int n = 0;
            if ((x & 0xFFFFFFFFUL) == 0UL) { n += 32; x >>= 32; }
            if ((x & 0xFFFFUL) == 0UL) { n += 16; x >>= 16; }
            if ((x & 0xFFUL) == 0UL) { n += 8; x >>= 8; }
            if ((x & 0xFUL) == 0UL) { n += 4; x >>= 4; }
            if ((x & 0x3UL) == 0UL) { n += 2; x >>= 2; }
            if ((x & 0x1UL) == 0UL) { n += 1; }
            return n;
        }

        static double Median(double[] values, int count)
        {
            var copy = new double[count];
            Array.Copy(values, copy, count);
            Array.Sort(copy);
            int mid = count >> 1;
            return (count & 1) == 1 ? copy[mid] : 0.5 * (copy[mid - 1] + copy[mid]);
        }

        static int CountTrue(bool[] flags)
        {
            int count = 0;
            for (int i = 0; i < flags.Length; ++i)
                if (flags[i]) ++count;
            return count;
        }

        static int[] CollectValidIndices(bool[] flagsA, bool[] flagsB)
        {
            int count = 0;
            for (int i = 0; i < flagsA.Length; ++i)
                if (flagsA[i] && flagsB[i]) ++count;
            var indices = new int[count];
            int pos = 0;
            for (int i = 0; i < flagsA.Length; ++i)
                if (flagsA[i] && flagsB[i]) indices[pos++] = i;
            return indices;
        }

        // ---- Deterministic 3D k-d Tree (overflow-safe & exact index tie-breaking) ----

        sealed class KdTree3d
        {
            const int LeafSize = 16;
            readonly Vector3d[] pts;
            readonly int[] idx;
            readonly byte[] axisAt;

            public KdTree3d(Vector3d[] points)
            {
                pts = points;
                idx = new int[points.Length];
                for (int i = 0; i < idx.Length; ++i) idx[i] = i;
                axisAt = new byte[points.Length];
                if (points.Length > 0) Build(0, points.Length);
            }

            public int FindNearest(Vector3d q, out double distSq)
            {
                int bestIdx = -1;
                double bestD2 = double.PositiveInfinity;
                if (pts.Length > 0 && q.IsFinite) {
                    SearchNearest(0, pts.Length, q, ref bestIdx, ref bestD2);
                    if (bestIdx < 0) {
                        // Overflow fallback (e.g. huge translation offset): compare scaled distances deterministically.
                        int bestExp = int.MaxValue;
                        double bestScaled = double.PositiveInfinity;
                        for (int i = 0; i < pts.Length; ++i) {
                            double d2 = SafeScaledDistSq(pts[i], q, out int e);
                            if (bestIdx < 0 || e < bestExp || (e == bestExp && (d2 < bestScaled || (d2 == bestScaled && i < bestIdx)))) {
                                bestExp = e;
                                bestScaled = d2;
                                bestIdx = i;
                            }
                        }
                        bestD2 = double.PositiveInfinity;
                    }
                }
                distSq = bestD2;
                return bestIdx;
            }

            static double SafeScaledDistSq(Vector3d a, Vector3d b, out int exp)
            {
                double mag = Math.Max(a.MaxAbs, b.MaxAbs);
                if (mag == 0.0) { exp = 0; return 0.0; }
                exp = Exponent(mag);
                double dx = ScalePow2(a.x, -exp) - ScalePow2(b.x, -exp);
                double dy = ScalePow2(a.y, -exp) - ScalePow2(b.y, -exp);
                double dz = ScalePow2(a.z, -exp) - ScalePow2(b.z, -exp);
                return dx * dx + dy * dy + dz * dz;
            }

            public int FindKNearest(Vector3d q, int k, int[] indices, double[] distSq)
            {
                int count = 0;
                if (pts.Length > 0 && k > 0 && q.IsFinite)
                    SearchKNearest(0, pts.Length, q, k, indices, distSq, ref count);
                return count;
            }

            public void FindInRadius(Vector3d q, double radiusSq, List<int> results)
            {
                if (pts.Length > 0 && radiusSq >= 0.0 && q.IsFinite)
                    SearchRadius(0, pts.Length, q, radiusSq, results);
            }

            double Coord(int i, int axis) => axis == 0 ? pts[i].x : (axis == 1 ? pts[i].y : pts[i].z);

            bool Less(int a, int b, int axis)
            {
                double ca = Coord(a, axis), cb = Coord(b, axis);
                return ca < cb || (ca == cb && a < b);
            }

            void Build(int lo, int hi)
            {
                if (hi - lo <= LeafSize) return;
                double minX = double.PositiveInfinity, minY = double.PositiveInfinity, minZ = double.PositiveInfinity;
                double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity, maxZ = double.NegativeInfinity;
                for (int s = lo; s < hi; ++s) {
                    Vector3d p = pts[idx[s]];
                    if (p.x < minX) minX = p.x; if (p.x > maxX) maxX = p.x;
                    if (p.y < minY) minY = p.y; if (p.y > maxY) maxY = p.y;
                    if (p.z < minZ) minZ = p.z; if (p.z > maxZ) maxZ = p.z;
                }
                double wx = 0.5 * maxX - 0.5 * minX;
                double wy = 0.5 * maxY - 0.5 * minY;
                double wz = 0.5 * maxZ - 0.5 * minZ;
                int axis = wx >= wy && wx >= wz ? 0 : (wy >= wz ? 1 : 2);
                int mid = lo + ((hi - lo) >> 1);
                Select(lo, hi - 1, mid, axis);
                axisAt[mid] = (byte)axis;
                Build(lo, mid);
                Build(mid + 1, hi);
            }

            void Select(int lo, int hi, int mid, int axis)
            {
                while (lo < hi) {
                    if (hi - lo == 1) {
                        if (Less(idx[hi], idx[lo], axis)) Swap(lo, hi);
                        return;
                    }
                    int mi = lo + ((hi - lo) >> 1);
                    if (Less(idx[mi], idx[lo], axis)) Swap(mi, lo);
                    if (Less(idx[hi], idx[lo], axis)) Swap(hi, lo);
                    if (Less(idx[hi], idx[mi], axis)) Swap(hi, mi);
                    int pivot = idx[mi];
                    Swap(mi, hi - 1);
                    int i = lo, j = hi - 1;
                    while (true) {
                        while (Less(idx[++i], pivot, axis)) { }
                        while (Less(pivot, idx[--j], axis)) { }
                        if (i >= j) break;
                        Swap(i, j);
                    }
                    Swap(i, hi - 1);
                    if (mid == i) return;
                    if (mid < i) hi = i - 1; else lo = i + 1;
                }
            }

            void Swap(int a, int b) { int t = idx[a]; idx[a] = idx[b]; idx[b] = t; }

            void SearchNearest(int lo, int hi, Vector3d q, ref int bestIdx, ref double bestD2)
            {
                if (hi - lo <= LeafSize) {
                    for (int s = lo; s < hi; ++s) {
                        int j = idx[s];
                        double d2 = (pts[j] - q).LengthSquared;
                        if (d2 < bestD2 || (d2 == bestD2 && j < bestIdx)) {
                            bestD2 = d2;
                            bestIdx = j;
                        }
                    }
                    return;
                }
                int mid = lo + ((hi - lo) >> 1);
                int axis = axisAt[mid];
                int m = idx[mid];
                double md2 = (pts[m] - q).LengthSquared;
                if (md2 < bestD2 || (md2 == bestD2 && m < bestIdx)) {
                    bestD2 = md2;
                    bestIdx = m;
                }
                double diff = (axis == 0 ? q.x : (axis == 1 ? q.y : q.z)) - Coord(m, axis);
                bool nearLeft = diff < 0.0;
                if (nearLeft) SearchNearest(lo, mid, q, ref bestIdx, ref bestD2);
                else SearchNearest(mid + 1, hi, q, ref bestIdx, ref bestD2);
                if (diff * diff <= bestD2) {
                    if (nearLeft) SearchNearest(mid + 1, hi, q, ref bestIdx, ref bestD2);
                    else SearchNearest(lo, mid, q, ref bestIdx, ref bestD2);
                }
            }

            void SearchKNearest(int lo, int hi, Vector3d q, int k, int[] indices, double[] distSq, ref int count)
            {
                if (hi - lo <= LeafSize) {
                    for (int s = lo; s < hi; ++s) ConsiderK(idx[s], q, k, indices, distSq, ref count);
                    return;
                }
                int mid = lo + ((hi - lo) >> 1);
                int axis = axisAt[mid];
                int m = idx[mid];
                ConsiderK(m, q, k, indices, distSq, ref count);
                double diff = (axis == 0 ? q.x : (axis == 1 ? q.y : q.z)) - Coord(m, axis);
                bool nearLeft = diff < 0.0;
                if (nearLeft) SearchKNearest(lo, mid, q, k, indices, distSq, ref count);
                else SearchKNearest(mid + 1, hi, q, k, indices, distSq, ref count);
                if (count < k || diff * diff <= distSq[k - 1]) {
                    if (nearLeft) SearchKNearest(mid + 1, hi, q, k, indices, distSq, ref count);
                    else SearchKNearest(lo, mid, q, k, indices, distSq, ref count);
                }
            }

            void ConsiderK(int j, Vector3d q, int k, int[] indices, double[] distSq, ref int count)
            {
                double d2 = (pts[j] - q).LengthSquared;
                int pos = count;
                if (count == k) {
                    if (d2 > distSq[k - 1] || (d2 == distSq[k - 1] && j > indices[k - 1])) return;
                    pos = k - 1;
                } else ++count;
                while (pos > 0 && (distSq[pos - 1] > d2 || (distSq[pos - 1] == d2 && indices[pos - 1] > j))) {
                    distSq[pos] = distSq[pos - 1];
                    indices[pos] = indices[pos - 1];
                    --pos;
                }
                distSq[pos] = d2;
                indices[pos] = j;
            }

            void SearchRadius(int lo, int hi, Vector3d q, double radiusSq, List<int> results)
            {
                if (hi - lo <= LeafSize) {
                    for (int s = lo; s < hi; ++s) {
                        int j = idx[s];
                        if ((pts[j] - q).LengthSquared <= radiusSq) results.Add(j);
                    }
                    return;
                }
                int mid = lo + ((hi - lo) >> 1);
                int axis = axisAt[mid];
                int m = idx[mid];
                if ((pts[m] - q).LengthSquared <= radiusSq) results.Add(m);
                double diff = (axis == 0 ? q.x : (axis == 1 ? q.y : q.z)) - Coord(m, axis);
                bool nearLeft = diff < 0.0;
                if (nearLeft) SearchRadius(lo, mid, q, radiusSq, results);
                else SearchRadius(mid + 1, hi, q, radiusSq, results);
                if (diff * diff <= radiusSq) {
                    if (nearLeft) SearchRadius(mid + 1, hi, q, radiusSq, results);
                    else SearchRadius(lo, mid, q, radiusSq, results);
                }
            }
        }
    }
}
