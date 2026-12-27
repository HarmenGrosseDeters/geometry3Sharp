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
        /// <summary>Registration completed within tolerances and met minimum correspondence checks.</summary>
        Success = 0,
        /// <summary>Null input, mismatched normal count, non-finite value, or invalid option.</summary>
        InvalidInput = 1,
        /// <summary>Source or target cloud contains fewer than the minimum required points.</summary>
        TooFewPoints = 2,
        /// <summary>Input geometry is degenerate (zero extent or too few non-degenerate normals).</summary>
        DegenerateInput = 3,
        /// <summary>Insufficient feature matches, compatible tuples, or inliers to solve a rigid motion.</summary>
        InsufficientCorrespondences = 4,
        /// <summary>Fine ICP reached <see cref="PointCloudRegistrationOptions.FineMaxIterations"/> without converging.</summary>
        NotConverged = 5,
        /// <summary>Operation stopped because the supplied <see cref="CancellationToken"/> was cancelled.</summary>
        Cancelled = 6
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

        /// <summary>Neighbor count for PCA normal estimation (fallback when radius yields too few points, or when NormalRadius is 0).</summary>
        public int NormalNeighbors { get; set; } = 16;

        /// <summary>Maximum correspondence distance for fine ICP (0 = auto from voxel size or cloud span).</summary>
        public double MaxCorrespondenceDistance { get; set; } = 0.0;

        /// <summary>Maximum angle in degrees between transformed source and target normals in ICP (180 disables angle filtering).</summary>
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

        /// <summary>Minimum number of correspondences required by the global stage.</summary>
        public int MinCorrespondences { get; set; } = 6;

        /// <summary>Maximum downsampled points per cloud retained for global FPFH/FGR (deterministically coarsens voxel size when exceeded).</summary>
        public int MaxGlobalPoints { get; set; } = 1200;

        /// <summary>Global cap on pair and tuple compatibility evaluations in FGR (0 = default 200000).</summary>
        public int MaxTupleEvaluations { get; set; } = 200000;

        /// <summary>Allows deterministic parallel execution via <see cref="gParallel"/>; false runs serially with bit-identical output.</summary>
        public bool AllowParallel { get; set; } = true;

        /// <summary>Optional initial rigid rotation (must be orthonormal with determinant +1). Null means identity.</summary>
        public Matrix3d? InitialRotation { get; set; } = null;

        /// <summary>Initial rigid translation applied with <see cref="InitialRotation"/>.</summary>
        public Vector3d InitialTranslation { get; set; } = Vector3d.Zero;

        /// <summary>Sets <see cref="InitialRotation"/> and <see cref="InitialTranslation"/> from a <see cref="Frame3d"/>.</summary>
        public void SetInitialTransform(Frame3d frame)
        {
            InitialRotation = frame.Rotation.ToRotationMatrix();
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

        /// <summary>Total pair and tuple compatibility evaluations consumed in FGR.</summary>
        public int TupleEvaluations { get; internal set; } = 0;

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
    public sealed class PointCloudRegistration
    {
        const int FpfhBinsPerFeature = 11;
        const int FpfhDim = 33;
        const int DefaultMaxTupleEvaluations = 200000;
        const int MaxTuplePoolSize = 320;
        const int MaxFinePoints = 2500;
        const int MaxGlobalHypotheses = 24;
        const int MaxRefinedHypotheses = 5;
        const int VerifySampleLimit = 120;
        const double OrthonormalTol = 1e-6;
        const double MinEigenRatio = 1e-9;

        /// <summary>Options controlling the next call to <see cref="Compute"/>.</summary>
        public PointCloudRegistrationOptions Options { get; set; } = new PointCloudRegistrationOptions();

        /// <summary>Result of the most recent <see cref="Compute"/> call.</summary>
        public PointCloudRegistrationResult Result { get; private set; } = new PointCloudRegistrationResult();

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

            // Copy and validate caller points/normals without mutating caller collections.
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

            if (cancellationToken.IsCancellationRequested)
                return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");

            // Overflow-safe midpoint computation and exact power-of-two scale normalization.
            ComputeBoundsAndMidpoint(srcRaw, out Vector3d srcMid, out double srcHalfSpan);
            ComputeBoundsAndMidpoint(dstRaw, out Vector3d dstMid, out double dstHalfSpan);
            if (!(srcHalfSpan > 0.0) || !(dstHalfSpan > 0.0))
                return Fail(result, PointCloudRegistrationStatus.DegenerateInput, "Source or target cloud has zero spatial extent.");

            double maxHalfSpan = Math.Max(srcHalfSpan, dstHalfSpan);
            if (!MathUtil.IsFinite(maxHalfSpan) || maxHalfSpan <= 0.0)
                return Fail(result, PointCloudRegistrationStatus.DegenerateInput, "Cloud extent is outside supported finite range.");

            int scaleExp = Exponent(maxHalfSpan);
            double toNorm = ScalePow2(1.0, -scaleExp);
            double fromNorm = ScalePow2(1.0, scaleExp);
            if (!MathUtil.IsFinite(toNorm) || toNorm == 0.0 || !MathUtil.IsFinite(fromNorm) || fromNorm == 0.0)
                return Fail(result, PointCloudRegistrationStatus.DegenerateInput, "Cloud scale exponent is outside supported range.");

            var srcNorm = new Vector3d[srcCount];
            var dstNorm = new Vector3d[dstCount];
            for (int i = 0; i < srcCount; ++i)
                srcNorm[i] = new Vector3d((srcRaw[i].x - srcMid.x) * toNorm, (srcRaw[i].y - srcMid.y) * toNorm, (srcRaw[i].z - srcMid.z) * toNorm);
            for (int i = 0; i < dstCount; ++i)
                dstNorm[i] = new Vector3d((dstRaw[i].x - dstMid.x) * toNorm, (dstRaw[i].y - dstMid.y) * toNorm, (dstRaw[i].z - dstMid.z) * toNorm);

            // Normalized span of the larger cloud in [1, 2) (full box width ~2 * maxHalfSpan * toNorm in [2, 4)).
            double normRadiusSpan = maxHalfSpan * toNorm;
            double normDiag = 2.0 * Math.Sqrt(3.0) * normRadiusSpan;

            // Validate initial rotation (if given) and convert initial translation into the normalized frame.
            Matrix3d rInit = Options.InitialRotation ?? Matrix3d.Identity;
            Vector3d tInitNorm = WorldTranslationToNorm(rInit, Options.InitialTranslation, srcMid, dstMid, scaleExp);
            if (!tInitNorm.IsFinite)
                return Fail(result, PointCloudRegistrationStatus.InvalidInput, "Initial translation overflows in the normalized frame.");

            if (cancellationToken.IsCancellationRequested)
                return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");

            bool allowParallel = Options.AllowParallel;
            double optVoxelNorm = Options.VoxelSize * toNorm;
            double optFeatureNorm = Options.FeatureRadius * toNorm;
            double optNormalNorm = Options.NormalRadius * toNorm;
            double optMaxCorrNorm = Options.MaxCorrespondenceDistance * toNorm;
            double optLossScaleNorm = Options.LossScale * toNorm;

            // Estimate spacing deterministically when voxel size or fine correspondence distance is auto.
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

            result.UsedVoxelSize = usedVoxelNorm * fromNorm;
            result.UsedFeatureRadius = usedFeatureRadiusNorm * fromNorm;
            result.UsedNormalRadius = usedNormalRadiusNorm * fromNorm;
            result.UsedMaxCorrespondenceDistance = usedMaxCorrNorm * fromNorm;

            Matrix3d rCur = ProjectSO3(rInit);
            Vector3d tCurNorm = tInitNorm;
            Matrix3d rCoarse = rCur;
            Vector3d tCoarseNorm = tCurNorm;

            // ---- Global Stage (FPFH + FGR) ----
            if (Options.Mode == PointCloudRegistrationMode.GlobalThenFine || Options.Mode == PointCloudRegistrationMode.GlobalOnly) {
                int minGlobal = Math.Max(3, Options.MinCorrespondences);
                if (srcCount < minGlobal || dstCount < minGlobal)
                    return Fail(result, PointCloudRegistrationStatus.TooFewPoints,
                        "Global registration requires at least " + minGlobal + " points in each cloud.");

                Vector3d[] srcGlobPts;
                Vector3d[]? srcGlobNrm;
                Vector3d[] dstGlobPts;
                Vector3d[]? dstGlobNrm;
                double globalVs = usedVoxelNorm;

                DownsampleCapped(srcNorm, srcRawN, ref globalVs, Options.MaxGlobalPoints, out srcGlobPts, out srcGlobNrm, cancellationToken);
                DownsampleCapped(dstNorm, dstRawN, ref globalVs, Options.MaxGlobalPoints, out dstGlobPts, out dstGlobNrm, cancellationToken);
                if (cancellationToken.IsCancellationRequested)
                    return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");

                // If auto voxelization became slightly too aggressive on a small cloud, retry directly on raw normalized points.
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

                // Keep feature radius proportional if voxel size had to be coarsened to enforce MaxGlobalPoints.
                double effectiveFeatureR = optFeatureNorm > 0.0 ? optFeatureNorm : 5.0 * globalVs;
                double effectiveNormalR = usedNormalRadiusNorm;
                result.UsedVoxelSize = globalVs * fromNorm;
                result.UsedFeatureRadius = effectiveFeatureR * fromNorm;
                if (optMaxCorrNorm <= 0.0 && globalVs > usedVoxelNorm) {
                    usedMaxCorrNorm = Math.Max(3.0 * globalVs, 0.16 * normRadiusSpan);
                    result.UsedMaxCorrespondenceDistance = usedMaxCorrNorm * fromNorm;
                }

                var srcGlobTree = new KdTree3d(srcGlobPts);
                var dstGlobTree = new KdTree3d(dstGlobPts);

                bool[] srcGlobValid;
                bool[] dstGlobValid;
                Vector3d[] srcN = EnsureNormals(srcGlobPts, srcGlobNrm, srcGlobTree, effectiveNormalR, Options.NormalNeighbors, allowParallel, out srcGlobValid, cancellationToken);
                Vector3d[] dstN = EnsureNormals(dstGlobPts, dstGlobNrm, dstGlobTree, effectiveNormalR, Options.NormalNeighbors, allowParallel, out dstGlobValid, cancellationToken);
                if (cancellationToken.IsCancellationRequested)
                    return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");

                int srcValidCount = CountTrue(srcGlobValid);
                int dstValidCount = CountTrue(dstGlobValid);
                if (srcValidCount < minGlobal || dstValidCount < minGlobal)
                    return Fail(result, PointCloudRegistrationStatus.DegenerateInput, "Too few non-degenerate normals for FPFH descriptor computation.");

                double[] srcFpfh = ComputeFpfh(srcGlobPts, srcN, srcGlobValid, srcGlobTree, effectiveFeatureR, allowParallel, cancellationToken);
                double[] dstFpfh = ComputeFpfh(dstGlobPts, dstN, dstGlobValid, dstGlobTree, effectiveFeatureR, allowParallel, cancellationToken);
                if (cancellationToken.IsCancellationRequested)
                    return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");

                int[] srcValidIdx = CollectValidIndices(srcGlobValid);
                int[] dstValidIdx = CollectValidIndices(dstGlobValid);

                Correspondence[] corrs = MatchFpfh(srcFpfh, dstFpfh, srcValidIdx, dstValidIdx, minGlobal, allowParallel, cancellationToken);
                if (cancellationToken.IsCancellationRequested)
                    return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");

                result.CorrespondenceCount = corrs.Length;
                if (corrs.Length < minGlobal)
                    return Fail(result, PointCloudRegistrationStatus.InsufficientCorrespondences,
                        "Insufficient FPFH correspondences: found " + corrs.Length + ", required " + minGlobal + ".");

                int maxTupleEvals = Options.MaxTupleEvaluations > 0 ? Options.MaxTupleEvaluations : DefaultMaxTupleEvaluations;
                bool okGlobal = RunFastGlobalRegistration(
                    srcGlobPts, srcN, dstGlobPts, dstN, dstGlobTree, corrs,
                    globalVs, normDiag, Options.TupleScale, Options.GlobalMaxIterations,
                    minGlobal, maxTupleEvals, rInit, tInitNorm,
                    out rCoarse, out tCoarseNorm,
                    out int tupleCount, out int tupleEvals, out int globalIters,
                    cancellationToken);

                result.TupleCount = tupleCount;
                result.TupleEvaluations = tupleEvals;
                result.GlobalIterations = globalIters;

                if (cancellationToken.IsCancellationRequested)
                    return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");

                if (!okGlobal)
                    return Fail(result, PointCloudRegistrationStatus.InsufficientCorrespondences,
                        "Fast Global Registration could not establish a consistent rigid transform.");

                rCur = rCoarse;
                tCurNorm = tCoarseNorm;

                if (Options.Mode == PointCloudRegistrationMode.GlobalOnly) {
                    double cosMaxAngleGlobal = Options.MaxNormalAngleDeg >= 180.0
                        ? -2.0
                        : CoreMath.Cos(Options.MaxNormalAngleDeg * (Math.PI / 180.0));
                    EvaluateMetrics(srcGlobPts, srcN, srcGlobValid, dstGlobPts, dstN, dstGlobValid, dstGlobTree,
                        rCur, tCurNorm, usedMaxCorrNorm, cosMaxAngleGlobal, fromNorm,
                        out int inliersG, out int totalG, out double rmseG, out double p2pRmseG);

                    result.InlierCount = inliersG;
                    result.InlierRatio = totalG > 0 ? (double)inliersG / totalG : 0.0;
                    result.Rmse = rmseG;
                    result.PointToPlaneRmse = p2pRmseG;

                    if (!SetFinalTransforms(result, rCoarse, tCoarseNorm, rCur, tCurNorm, srcMid, dstMid, scaleExp))
                        return Fail(result, PointCloudRegistrationStatus.InvalidInput, "Computed translation overflows finite double range.");

                    if (inliersG < 3)
                        return Fail(result, PointCloudRegistrationStatus.InsufficientCorrespondences,
                            "Global registration produced fewer than 3 inlier correspondences.");

                    result.Status = PointCloudRegistrationStatus.Success;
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

            if (cancellationToken.IsCancellationRequested)
                return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");

            var srcFineTree = new KdTree3d(srcFinePts);
            var dstFineTree = new KdTree3d(dstFinePts);

            bool[] srcFineValid;
            bool[] dstFineValid;
            Vector3d[] srcFineN = EnsureNormals(srcFinePts, srcFineNrm, srcFineTree, usedNormalRadiusNorm, Options.NormalNeighbors, allowParallel, out srcFineValid, cancellationToken);
            Vector3d[] dstFineN = EnsureNormals(dstFinePts, dstFineNrm, dstFineTree, usedNormalRadiusNorm, Options.NormalNeighbors, allowParallel, out dstFineValid, cancellationToken);
            if (cancellationToken.IsCancellationRequested)
                return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");

            if (CountTrue(srcFineValid) < 3 || CountTrue(dstFineValid) < 3)
                return Fail(result, PointCloudRegistrationStatus.DegenerateInput, "Too few non-degenerate normals for symmetric point-to-plane ICP.");

            double cosMaxAngle = Options.MaxNormalAngleDeg >= 180.0
                ? -2.0
                : CoreMath.Cos(Options.MaxNormalAngleDeg * (Math.PI / 180.0));
            bool converged = RunSymmetricIcp(
                srcFinePts, srcFineN, srcFineValid,
                dstFinePts, dstFineN, dstFineValid, dstFineTree,
                ref rCur, ref tCurNorm,
                usedMaxCorrNorm, cosMaxAngle, normDiag,
                Options.Loss, optLossScaleNorm,
                Options.FineMaxIterations,
                Options.RelativeRotationTolerance, Options.RelativeTranslationTolerance,
                allowParallel,
                out int icpIters, out bool insufficientInliers,
                cancellationToken);

            result.Iterations = icpIters;

            if (cancellationToken.IsCancellationRequested)
                return Fail(result, PointCloudRegistrationStatus.Cancelled, "Operation was cancelled.");

            EvaluateMetrics(srcFinePts, srcFineN, srcFineValid, dstFinePts, dstFineN, dstFineValid, dstFineTree,
                rCur, tCurNorm, usedMaxCorrNorm, cosMaxAngle, fromNorm,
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

            if (!converged) {
                result.Status = PointCloudRegistrationStatus.NotConverged;
                result.Message = "Symmetric point-to-plane ICP reached maximum iterations (" + Options.FineMaxIterations + ") before converging.";
                return result;
            }

            result.Status = PointCloudRegistrationStatus.Success;
            return result;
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
            if (options.NormalNeighbors < 3 || options.NormalNeighbors > 256)
                return "NormalNeighbors must be in [3, 256].";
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
            if (options.MaxGlobalPoints < 10)
                return "MaxGlobalPoints must be at least 10.";
            if (options.MaxTupleEvaluations < 0)
                return "MaxTupleEvaluations must be non-negative.";
            if (!options.InitialTranslation.IsFinite)
                return "InitialTranslation must be finite.";
            if (options.InitialRotation.HasValue && !IsOrthonormalRotation(options.InitialRotation.Value, OrthonormalTol))
                return "InitialRotation must be a finite orthonormal matrix with determinant +1.";

            return null;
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
                if ((i & 1023) == 0 && ct.IsCancellationRequested)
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
            // Scaling by 0.5 avoids overflow even when min and max span the full finite double range.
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
            double down = ScalePow2(1.0, -shiftExp);
            Vector3d sS = new Vector3d(srcMid.x * down, srcMid.y * down, srcMid.z * down);
            Vector3d dS = new Vector3d(dstMid.x * down, dstMid.y * down, dstMid.z * down);
            Vector3d tS = new Vector3d(tWorld.x * down, tWorld.y * down, tWorld.z * down);
            Vector3d res = (r * sS - dS) + tS;
            return new Vector3d(
                ScalePow2(res.x, shiftExp - scaleExp),
                ScalePow2(res.y, shiftExp - scaleExp),
                ScalePow2(res.z, shiftExp - scaleExp));
        }

        static bool NormTranslationToWorld(Matrix3d r, Vector3d tNorm, Vector3d srcMid, Vector3d dstMid, int scaleExp, out Vector3d tWorld)
        {
            Vector3d tScaled = new Vector3d(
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
            double down = ScalePow2(1.0, -shiftExp);
            Vector3d sS = new Vector3d(srcMid.x * down, srcMid.y * down, srcMid.z * down);
            Vector3d dS = new Vector3d(dstMid.x * down, dstMid.y * down, dstMid.z * down);
            Vector3d tS = new Vector3d(tScaled.x * down, tScaled.y * down, tScaled.z * down);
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
            if (k < 2)
                return 0.0;

            var tree = new KdTree3d(pts);
            int sampleCount = Math.Min(n, 256);
            var d6 = new double[sampleCount];

            Action<int, NeighborWork> body = (s, work) => {
                if (ct.IsCancellationRequested)
                    return;
                int idx = sampleCount == n ? s : (int)((long)s * n / sampleCount);
                int found = tree.FindKNearest(pts[idx], k, work.Indices, work.DistSq);
                d6[s] = found >= 2 ? Math.Sqrt(work.DistSq[found - 1]) : 0.0;
            };

            if (allowParallel && sampleCount >= 64) {
                gParallel.ForRange(sampleCount, () => new NeighborWork(k), body);
            } else {
                var work = new NeighborWork(k);
                for (int s = 0; s < sampleCount; ++s)
                    body(s, work);
            }

            if (ct.IsCancellationRequested)
                return 0.0;

            int valid = 0;
            var nonzero = new double[sampleCount];
            for (int i = 0; i < sampleCount; ++i) {
                if (d6[i] > 0.0)
                    nonzero[valid++] = d6[i];
            }
            if (valid == 0)
                return 0.0;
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
                if (c != 0) return c;
                return Index.CompareTo(other.Index);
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

            // Final hard deterministic stride cap if voxel coarsening still exceeded maxPoints.
            VoxelDownsample(pts, nrm, vs, out Vector3d[] tmpPts, out Vector3d[]? tmpNrm, ct);
            if (tmpPts.Length > maxPoints) {
                var cappedPts = new Vector3d[maxPoints];
                Vector3d[]? cappedNrm = tmpNrm != null ? new Vector3d[maxPoints] : null;
                for (int i = 0; i < maxPoints; ++i) {
                    int idx = (int)((long)i * tmpPts.Length / maxPoints);
                    cappedPts[i] = tmpPts[idx];
                    if (tmpNrm != null && cappedNrm != null)
                        cappedNrm[i] = tmpNrm[idx];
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
                if (nrm != null && outNrm != null)
                    outNrm[i] = nrm[order[i]];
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

        // ---- Deterministic PCA Normal Estimation & MST Orientation ----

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
            var localValid = valid;
            int k = Math.Min(n, Math.Max(4, normalNeighbors));
            double rSq = normalRadius > 0.0 ? normalRadius * normalRadius : 0.0;

            Action<int, PcaWork> body = (i, work) => {
                if (ct.IsCancellationRequested)
                    return;

                int[] nbrIdx;
                int nbrCount;
                if (rSq > 0.0) {
                    work.RadiusList.Clear();
                    tree.FindInRadius(pts[i], rSq, work.RadiusList);
                    if (work.RadiusList.Count >= 4) {
                        work.RadiusList.Sort();
                        nbrCount = work.RadiusList.Count;
                        if (nbrCount > 64) {
                            // Keep closest 64 deterministically by k-NN.
                            nbrCount = tree.FindKNearest(pts[i], Math.Min(n, 64), work.Indices, work.DistSq);
                            nbrIdx = work.Indices;
                        } else {
                            nbrIdx = work.RadiusList.ToArray();
                        }
                    } else {
                        nbrCount = tree.FindKNearest(pts[i], k, work.Indices, work.DistSq);
                        nbrIdx = work.Indices;
                    }
                } else {
                    nbrCount = tree.FindKNearest(pts[i], k, work.Indices, work.DistSq);
                    nbrIdx = work.Indices;
                }

                if (nbrCount < 3)
                    return;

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
                if (!(trace > 0.0) || !MathUtil.IsFinite(trace))
                    return;

                double invTrace = 1.0 / trace;
                double[] cov = work.Cov;
                cov[0] = xx * invTrace; cov[1] = xy * invTrace; cov[2] = xz * invTrace;
                cov[3] = xy * invTrace; cov[4] = yy * invTrace; cov[5] = yz * invTrace;
                cov[6] = xz * invTrace; cov[7] = yz * invTrace; cov[8] = zz * invTrace;

                if (work.Solver.Solve(cov, SymmetricEigenSolver.SortType.Increasing) == SymmetricEigenSolver.NO_CONVERGENCE)
                    return;

                double e1 = work.Solver.GetEigenvalue(1);
                double e2 = work.Solver.GetEigenvalue(2);
                if (!(e1 > MinEigenRatio * e2))
                    return;

                work.Solver.GetEigenvector(0, work.EigVec);
                var rawAxis = new Vector3d(work.EigVec[0], work.EigVec[1], work.EigVec[2]);
                if (!SafeNormalize(rawAxis, out Vector3d unitAxis))
                    return;

                normals[i] = unitAxis;
                localValid[i] = true;
            };

            int workK = Math.Max(k, rSq > 0.0 ? Math.Min(n, 64) : k);
            if (allowParallel && n >= 128) {
                gParallel.ForRange(n, () => new PcaWork(workK), body);
            } else {
                var work = new PcaWork(workK);
                for (int i = 0; i < n; ++i)
                    body(i, work);
            }

            if (ct.IsCancellationRequested)
                return normals;

            OrientNormalsDeterministically(pts, normals, valid, tree, ct);
            return normals;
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
            if (validCount == 0)
                return;
            var centroid = new Vector3d(cx / validCount, cy / validCount, cz / validCount);

            // Build symmetric k-NN adjacency graph for Hoppe-style MST propagation with sharp-corner consistency.
            int k = Math.Min(n, 12);
            var adj = new List<int>[n];
            for (int i = 0; i < n; ++i)
                adj[i] = new List<int>(k);

            var idxBuf = new int[k];
            var distBuf = new double[k];
            for (int i = 0; i < n; ++i) {
                if (!valid[i]) continue;
                int found = tree.FindKNearest(pts[i], k, idxBuf, distBuf);
                for (int t = 0; t < found; ++t) {
                    int j = idxBuf[t];
                    if (j == i || !valid[j]) continue;
                    if (!adj[i].Contains(j)) adj[i].Add(j);
                    if (!adj[j].Contains(i)) adj[j].Add(i);
                }
            }
            for (int i = 0; i < n; ++i)
                adj[i].Sort();

            var visited = new bool[n];
            var inActive = new bool[n];
            var key = new double[n];
            var parent = new int[n];
            var component = new List<int>();
            var active = new List<int>();

            while (true) {
                if (ct.IsCancellationRequested)
                    return;

                // Pick unvisited valid point farthest from centroid (ties broken by smallest index).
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
                if (seed < 0)
                    break;

                component.Clear();
                active.Clear();
                key[seed] = -1.0;
                parent[seed] = -1;
                active.Add(seed);
                inActive[seed] = true;

                // Deterministic Prim's MST over the component with canonical (weight, index) tie-breaking.
                while (active.Count > 0) {
                    int bestPos = 0;
                    int u = active[0];
                    double bestW = key[u];
                    for (int a = 1; a < active.Count; ++a) {
                        int cand = active[a];
                        double w = key[cand];
                        if (w < bestW || (w == bestW && cand < u)) {
                            bestW = w;
                            u = cand;
                            bestPos = a;
                        }
                    }
                    active.RemoveAt(bestPos);
                    inActive[u] = false;
                    if (visited[u])
                        continue;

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
                        if (!inActive[v]) {
                            key[v] = w;
                            parent[v] = u;
                            active.Add(v);
                            inActive[v] = true;
                        } else if (w < key[v] || (w == key[v] && u < parent[v])) {
                            key[v] = w;
                            parent[v] = u;
                        }
                    }
                }

                // Orient component outward via divergence vote relative to the cloud centroid.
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
                if (dDot < 0.0)
                    nTo = -nTo;
                return;
            }

            // At sharp ~90-degree corners (convex or concave), outward normals satisfy:
            // sign(n_from . (p_to - p_from)) == sign(n_to . (p_from - p_to)).
            Vector3d delta = pTo - pFrom;
            double dLen = delta.Length;
            if (dLen > 0.0) {
                double s1 = nFrom.Dot(delta);
                double s2 = nTo.Dot(-delta);
                double eps = 1e-3 * dLen;
                if (Math.Abs(s1) > eps && Math.Abs(s2) > eps) {
                    if ((s1 > 0.0) != (s2 > 0.0))
                        nTo = -nTo;
                    return;
                }
            }

            if (dDot < 0.0)
                nTo = -nTo;
        }

        // ---- FPFH (33-bin) Descriptor Computation (Rusu, Blodow & Beetz 2009) ----

        sealed class FpfhWork
        {
            public readonly List<int> RadiusList = new List<int>();
            public readonly int[] FallbackIndices = new int[16];
            public readonly double[] FallbackDistSq = new double[16];
        }

        static double[] ComputeFpfh(
            Vector3d[] pts,
            Vector3d[] normals,
            bool[] valid,
            KdTree3d tree,
            double featureRadius,
            bool allowParallel,
            CancellationToken ct)
        {
            int n = pts.Length;
            double rSq = featureRadius * featureRadius;
            double minDistFloor = Math.Max(1e-12, 1e-6 * featureRadius);
            var spfh = new double[n * FpfhDim];
            var fpfh = new double[n * FpfhDim];
            var hasSpfh = new bool[n];

            // Pass 1: compute SPFH for each valid point independently.
            Action<int, FpfhWork> pass1 = (i, work) => {
                if (ct.IsCancellationRequested || !valid[i])
                    return;

                int[] nbrs;
                int count = GatherFeatureNeighbors(pts[i], i, tree, rSq, n, work, out nbrs);
                if (count == 0)
                    return;

                int baseOff = i * FpfhDim;
                Vector3d pi = pts[i];
                Vector3d ni = normals[i];
                int pairCount = 0;

                for (int t = 0; t < count; ++t) {
                    int j = nbrs[t];
                    if (j == i || !valid[j]) continue;
                    Vector3d pj = pts[j];
                    Vector3d nj = normals[j];
                    Vector3d d = pj - pi;
                    double len = d.Length;
                    if (!(len > minDistFloor)) continue;

                    Vector3d dir = d / len;
                    Vector3d ps, ns, pt, nt;
                    Vector3d edgeDir;
                    // Symmetric pair orientation rule (Rusu et al. 2009): choose base frame with smaller angle to the edge.
                    if (ni.Dot(dir) >= nj.Dot(-dir)) {
                        ps = pi; ns = ni; pt = pj; nt = nj; edgeDir = dir;
                    } else {
                        ps = pj; ns = nj; pt = pi; nt = ni; edgeDir = -dir;
                    }

                    Vector3d u = ns;
                    Vector3d vRaw = edgeDir.Cross(u);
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
                    hasSpfh[i] = true;
                }
            };

            if (allowParallel && n >= 64) {
                gParallel.ForRange(n, () => new FpfhWork(), pass1);
            } else {
                var work = new FpfhWork();
                for (int i = 0; i < n; ++i)
                    pass1(i, work);
            }

            if (ct.IsCancellationRequested)
                return fpfh;

            // Pass 2: inverse-distance weighted neighborhood SPFH aggregation into FPFH.
            Action<int, FpfhWork> pass2 = (i, work) => {
                if (ct.IsCancellationRequested || !valid[i] || !hasSpfh[i])
                    return;

                int[] nbrs;
                int count = GatherFeatureNeighbors(pts[i], i, tree, rSq, n, work, out nbrs);
                int baseOff = i * FpfhDim;

                for (int b = 0; b < FpfhDim; ++b)
                    fpfh[baseOff + b] = spfh[baseOff + b];

                double wSum = 0.0;
                var accum = new double[FpfhDim];
                Vector3d pi = pts[i];
                for (int t = 0; t < count; ++t) {
                    int j = nbrs[t];
                    if (j == i || !hasSpfh[j]) continue;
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

                // Normalize each 11-bin sub-histogram to sum to 1.0.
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

            if (allowParallel && n >= 64) {
                gParallel.ForRange(n, () => new FpfhWork(), pass2);
            } else {
                var work = new FpfhWork();
                for (int i = 0; i < n; ++i)
                    pass2(i, work);
            }

            return fpfh;
        }

        static int GatherFeatureNeighbors(Vector3d q, int selfIndex, KdTree3d tree, double rSq, int n, FpfhWork work, out int[] nbrs)
        {
            work.RadiusList.Clear();
            tree.FindInRadius(q, rSq, work.RadiusList);
            if (work.RadiusList.Count >= 5) {
                work.RadiusList.Sort();
                nbrs = work.RadiusList.ToArray();
                return nbrs.Length;
            }
            int k = Math.Min(n, 11);
            int found = tree.FindKNearest(q, k, work.FallbackIndices, work.FallbackDistSq);
            nbrs = work.FallbackIndices;
            return found;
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
                if (ct.IsCancellationRequested)
                    return;
                int sOff = srcValid[si] * FpfhDim;
                double bestD = double.PositiveInfinity;
                int bestJ = -1;
                for (int tj = 0; tj < nT; ++tj) {
                    int tOff = dstValid[tj] * FpfhDim;
                    double d = FeatureDistSq(srcFpfh, sOff, dstFpfh, tOff, bestD);
                    if (d < bestD) {
                        bestD = d;
                        bestJ = tj;
                    }
                }
                s2tIdx[si] = bestJ;
                s2tDist[si] = bestD;
            };

            Action<int> matchT2S = (tj) => {
                if (ct.IsCancellationRequested)
                    return;
                int tOff = dstValid[tj] * FpfhDim;
                double bestD = double.PositiveInfinity;
                int bestI = -1;
                for (int si = 0; si < nS; ++si) {
                    int sOff = srcValid[si] * FpfhDim;
                    double d = FeatureDistSq(dstFpfh, tOff, srcFpfh, sOff, bestD);
                    if (d < bestD) {
                        bestD = d;
                        bestI = si;
                    }
                }
                t2sIdx[tj] = bestI;
            };

            if (allowParallel && nS >= 64)
                gParallel.ForRange(nS, matchS2T);
            else
                for (int si = 0; si < nS; ++si) matchS2T(si);

            if (allowParallel && nT >= 64)
                gParallel.ForRange(nT, matchT2S);
            else
                for (int tj = 0; tj < nT; ++tj) matchT2S(tj);

            if (ct.IsCancellationRequested)
                return Array.Empty<Correspondence>();

            var mutual = new List<Correspondence>();
            for (int si = 0; si < nS; ++si) {
                int tj = s2tIdx[si];
                if (tj >= 0 && t2sIdx[tj] == si) {
                    mutual.Add(new Correspondence {
                        Src = srcValid[si],
                        Dst = dstValid[tj],
                        DistSq = s2tDist[si]
                    });
                }
            }

            if (mutual.Count >= Math.Max(minCorrespondences * 2, 12)) {
                var arr = mutual.ToArray();
                Array.Sort(arr);
                return arr;
            }

            // Fallback to one-way S->T matches when mutual reciprocity leaves too few candidates (e.g. symmetric flat faces).
            var oneWay = new List<Correspondence>(nS);
            for (int si = 0; si < nS; ++si) {
                int tj = s2tIdx[si];
                if (tj >= 0) {
                    oneWay.Add(new Correspondence {
                        Src = srcValid[si],
                        Dst = dstValid[tj],
                        DistSq = s2tDist[si]
                    });
                }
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
                if (sum >= cutoff)
                    return sum;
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

        static bool RunFastGlobalRegistration(
            Vector3d[] srcPts,
            Vector3d[] srcNrm,
            Vector3d[] dstPts,
            Vector3d[] dstNrm,
            KdTree3d dstTree,
            Correspondence[] corrs,
            double voxelSize,
            double normDiag,
            double tupleScale,
            int maxIterations,
            int minCorrespondences,
            int maxTupleEvals,
            Matrix3d rInit,
            Vector3d tInit,
            out Matrix3d bestR,
            out Vector3d bestT,
            out int validTupleCount,
            out int tupleEvals,
            out int bestGlobalIters,
            CancellationToken ct)
        {
            bestR = rInit;
            bestT = tInit;
            validTupleCount = 0;
            tupleEvals = 0;
            bestGlobalIters = 0;

            int pool = Math.Min(corrs.Length, MaxTuplePoolSize);
            if (pool < 3)
                return false;

            int words = (pool + 63) >> 6;
            var compat = new ulong[pool * words];
            var pairDegree = new int[pool];
            var tupleDegree = new int[pool];
            double minEdgeLen = 0.5 * voxelSize;
            double minEdgeSq = minEdgeLen * minEdgeLen;

            // Deterministic pairwise edge-length compatibility graph (all attempts charged to maxTupleEvals).
            for (int a = 0; a < pool; ++a) {
                if ((a & 31) == 0 && ct.IsCancellationRequested)
                    return false;
                Vector3d pa = srcPts[corrs[a].Src];
                Vector3d qa = dstPts[corrs[a].Dst];
                for (int b = a + 1; b < pool; ++b) {
                    if (tupleEvals >= maxTupleEvals)
                        break;
                    ++tupleEvals;
                    double dp2 = (pa - srcPts[corrs[b].Src]).LengthSquared;
                    double dq2 = (qa - dstPts[corrs[b].Dst]).LengthSquared;
                    if (dp2 < minEdgeSq || dq2 < minEdgeSq)
                        continue;
                    double dp = Math.Sqrt(dp2);
                    double dq = Math.Sqrt(dq2);
                    if (dp >= tupleScale * dq && dq >= tupleScale * dp) {
                        compat[a * words + (b >> 6)] |= 1UL << (b & 63);
                        compat[b * words + (a >> 6)] |= 1UL << (a & 63);
                        ++pairDegree[a];
                        ++pairDegree[b];
                    }
                }
                if (tupleEvals >= maxTupleEvals)
                    break;
            }

            // Enumerate compatible 3-correspondence tuples deterministically via bitset intersections.
            var bestTriples = new List<Index3i>(MaxGlobalHypotheses);
            var bestTripleScores = new List<double>(MaxGlobalHypotheses);

            for (int a = 0; a < pool && tupleEvals < maxTupleEvals; ++a) {
                if ((a & 31) == 0 && ct.IsCancellationRequested)
                    return false;
                if (pairDegree[a] < 2)
                    continue;
                int aRow = a * words;
                for (int b = a + 1; b < pool && tupleEvals < maxTupleEvals; ++b) {
                    if (((compat[aRow + (b >> 6)] >> (b & 63)) & 1UL) == 0)
                        continue;
                    int bRow = b * words;
                    int startWord = (b + 1) >> 6;
                    for (int w = startWord; w < words && tupleEvals < maxTupleEvals; ++w) {
                        ulong mask = compat[aRow + w] & compat[bRow + w];
                        if (w == startWord) {
                            int bitOffset = (b + 1) & 63;
                            if (bitOffset > 0)
                                mask &= ~((1UL << bitOffset) - 1UL);
                        }
                        while (mask != 0 && tupleEvals < maxTupleEvals) {
                            int bit = TrailingZeroCount64(mask);
                            mask &= mask - 1UL;
                            int c = (w << 6) + bit;
                            if (c >= pool)
                                break;
                            ++tupleEvals;
                            ++validTupleCount;
                            ++tupleDegree[a];
                            ++tupleDegree[b];
                            ++tupleDegree[c];

                            // Keep spatially wide, non-collinear compatible triangles as deterministic GNC seeds.
                            if (bestTriples.Count < MaxGlobalHypotheses || (validTupleCount & 7) == 0) {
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
                                    double quality = area * minL / (1.0 + corrs[a].DistSq + corrs[b].DistSq + corrs[c].DistSq);
                                    InsertTopTriple(bestTriples, bestTripleScores, new Index3i(a, b, c), quality, MaxGlobalHypotheses);
                                }
                            }
                        }
                    }
                }
            }

            // Build filtered correspondence list: prefer tuple-verified pairs, then pair-compatible pairs.
            var filtered = new List<Correspondence>(pool);
            for (int i = 0; i < pool; ++i) {
                if (tupleDegree[i] > 0)
                    filtered.Add(corrs[i]);
            }
            if (filtered.Count < minCorrespondences) {
                filtered.Clear();
                for (int i = 0; i < pool; ++i) {
                    if (pairDegree[i] > 0)
                        filtered.Add(corrs[i]);
                }
            }
            if (filtered.Count < 3) {
                filtered.Clear();
                int take = Math.Min(pool, Math.Max(minCorrespondences, 32));
                for (int i = 0; i < take; ++i)
                    filtered.Add(corrs[i]);
            }

            // Also generate deterministic seed triangles from the highest tuple-degree correspondences.
            var ranked = new int[pool];
            for (int i = 0; i < pool; ++i) ranked[i] = i;
            Array.Sort(ranked, (u, v) => {
                int c = tupleDegree[v].CompareTo(tupleDegree[u]);
                if (c != 0) return c;
                c = pairDegree[v].CompareTo(pairDegree[u]);
                if (c != 0) return c;
                return u.CompareTo(v);
            });
            int seedLimit = Math.Min(pool, 16);
            for (int i = 0; i < seedLimit; ++i) {
                int a = ranked[i];
                for (int j = i + 1; j < seedLimit; ++j) {
                    int b = ranked[j];
                    if (((compat[a * words + (b >> 6)] >> (b & 63)) & 1UL) == 0)
                        continue;
                    for (int k = j + 1; k < seedLimit; ++k) {
                        int c = ranked[k];
                        if (((compat[a * words + (c >> 6)] >> (c & 63)) & 1UL) == 0 ||
                            ((compat[b * words + (c >> 6)] >> (c & 63)) & 1UL) == 0)
                            continue;
                        Vector3d p0 = srcPts[corrs[a].Src], p1 = srcPts[corrs[b].Src], p2 = srcPts[corrs[c].Src];
                        double area = (p1 - p0).Cross(p2 - p0).Length;
                        double l1 = (p1 - p0).Length, l2 = (p2 - p0).Length, l3 = (p2 - p1).Length;
                        double minL = Math.Min(l1, Math.Min(l2, l3));
                        if (minL >= minEdgeLen && area > 0.05 * l1 * l2) {
                            double quality = area * minL * (1.0 + tupleDegree[a] + tupleDegree[b] + tupleDegree[c]);
                            InsertTopTriple(bestTriples, bestTripleScores, new Index3i(a, b, c), quality, MaxGlobalHypotheses);
                        }
                    }
                }
            }

            // Prepare deterministic strided probe subset for hypothesis scoring against target cloud.
            int probeCount = Math.Min(srcPts.Length, VerifySampleLimit);
            var probeIdx = new int[probeCount];
            for (int i = 0; i < probeCount; ++i)
                probeIdx[i] = probeCount == srcPts.Length ? i : (int)((long)i * srcPts.Length / probeCount);
            double verifyRadius = Math.Max(1.0 * voxelSize, 0.03 * normDiag);

            // Candidate 0: initial transform (usually identity) so pure FGR GNC is always evaluated.
            var candidates = new List<RigidHypothesis>(bestTriples.Count + 1);
            RigidHypothesis initHyp = ScoreHypothesis(srcPts, srcNrm, dstPts, dstNrm, dstTree, probeIdx, verifyRadius, rInit, tInit);
            initHyp.Order = 0;
            candidates.Add(initHyp);

            var triX = new Vector3d[3];
            var triY = new Vector3d[3];
            var triW = new[] { 1.0, 1.0, 1.0 };
            for (int t = 0; t < bestTriples.Count; ++t) {
                Index3i tri = bestTriples[t];
                triX[0] = srcPts[corrs[tri.a].Src]; triY[0] = dstPts[corrs[tri.a].Dst];
                triX[1] = srcPts[corrs[tri.b].Src]; triY[1] = dstPts[corrs[tri.b].Dst];
                triX[2] = srcPts[corrs[tri.c].Src]; triY[2] = dstPts[corrs[tri.c].Dst];
                if (!RigidAlignment.Solve(triX, triY, triW, 3, out Quaterniond q, out Vector3d tv))
                    continue;
                Matrix3d rH = q.ToRotationMatrix();
                RigidHypothesis hyp = ScoreHypothesis(srcPts, srcNrm, dstPts, dstNrm, dstTree, probeIdx, verifyRadius, rH, tv);
                hyp.Order = t + 1;
                candidates.Add(hyp);
            }

            // Select up to MaxRefinedHypotheses distinct top hypotheses.
            candidates.Sort((x, y) => {
                int c = x.Score.CompareTo(y.Score);
                if (c != 0) return c;
                c = y.Inliers.CompareTo(x.Inliers);
                return c != 0 ? c : x.Order.CompareTo(y.Order);
            });

            var selected = new List<RigidHypothesis>(MaxRefinedHypotheses + 1);
            for (int i = 0; i < candidates.Count && selected.Count < MaxRefinedHypotheses; ++i) {
                if (!IsNearHypothesis(selected, candidates[i], voxelSize))
                    selected.Add(candidates[i]);
            }
            if (selected.Count == 0)
                selected.Add(new RigidHypothesis { R = rInit, T = tInit, Order = 0 });

            var corrArr = filtered.ToArray();
            double bestScore = double.PositiveInfinity;
            int bestInliers = -1;
            bool foundAny = false;

            for (int h = 0; h < selected.Count; ++h) {
                if (ct.IsCancellationRequested)
                    return false;

                RigidHypothesis seed = selected[h];
                Matrix3d rH = seed.R;
                Vector3d tH = seed.T;
                bool isSeeded = seed.Order != 0;
                RunGncIrls(srcPts, dstPts, corrArr, voxelSize, normDiag, maxIterations, isSeeded, ref rH, ref tH, out int iters, ct);
                RigidHypothesis refined = ScoreHypothesis(srcPts, srcNrm, dstPts, dstNrm, dstTree, probeIdx, verifyRadius, rH, tH);
                if (isSeeded && (seed.Score < refined.Score || (seed.Score == refined.Score && seed.Inliers > refined.Inliers))) {
                    refined = seed;
                    rH = seed.R;
                    tH = seed.T;
                }
                if (!foundAny || refined.Score < bestScore || (refined.Score == bestScore && refined.Inliers > bestInliers)) {
                    foundAny = true;
                    bestScore = refined.Score;
                    bestInliers = refined.Inliers;
                    bestR = rH;
                    bestT = tH;
                    bestGlobalIters = iters;
                }
            }

            return foundAny && bestInliers >= 3;
        }

        static void InsertTopTriple(List<Index3i> triples, List<double> scores, Index3i tri, double score, int cap)
        {
            for (int i = 0; i < triples.Count; ++i) {
                if (triples[i].a == tri.a && triples[i].b == tri.b && triples[i].c == tri.c)
                    return;
            }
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

        static bool IsNearHypothesis(List<RigidHypothesis> list, RigidHypothesis cand, double voxelSize)
        {
            double distTol = 2.0 * voxelSize;
            double distTolSq = distTol * distTol;
            for (int i = 0; i < list.Count; ++i) {
                double angle = RotationAngleRad(list[i].R, cand.R);
                if (angle < 0.2 && (list[i].T - cand.T).LengthSquared < distTolSq)
                    return true;
            }
            return false;
        }

        static RigidHypothesis ScoreHypothesis(
            Vector3d[] srcPts,
            Vector3d[] srcNrm,
            Vector3d[] dstPts,
            Vector3d[] dstNrm,
            KdTree3d dstTree,
            int[] probeIdx,
            double verifyRadius,
            Matrix3d r,
            Vector3d t)
        {
            double rSqMax = verifyRadius * verifyRadius;
            double score = 0.0;
            int inliers = 0;
            for (int p = 0; p < probeIdx.Length; ++p) {
                int i = probeIdx[p];
                Vector3d tp = r * srcPts[i] + t;
                int j = dstTree.FindNearest(tp, out double d2);
                if (j >= 0 && d2 <= rSqMax) {
                    Vector3d tn = r * srcNrm[i];
                    double ndot = tn.Dot(dstNrm[j]);
                    if (ndot >= 0.25) {
                        // Truncated squared residual favors both tight overlap and high inlier count.
                        score += d2 * (1.25 - 0.25 * ndot);
                        ++inliers;
                        continue;
                    }
                }
                score += rSqMax;
            }
            return new RigidHypothesis { R = r, T = t, Score = score, Inliers = inliers };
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
            const double divFactor = 1.4;

            var a = new double[36];
            var b = new double[6];
            var xi = new double[6];
            iterations = 0;
            int subIter = 0;

            for (int iter = 0; iter < maxIterations; ++iter) {
                if (ct.IsCancellationRequested)
                    return;

                iterations = iter + 1;
                Array.Clear(a, 0, 36);
                Array.Clear(b, 0, 6);
                double wSum = 0.0;

                // Accumulate linearized SE(3) normal equations weighted by Geman-McClure line process l_i.
                for (int i = 0; i < corrs.Length; ++i) {
                    Vector3d p = r * srcPts[corrs[i].Src] + t;
                    Vector3d q = dstPts[corrs[i].Dst];
                    Vector3d e = p - q;
                    double r2 = e.LengthSquared;
                    double denom = mu + r2;
                    double ratio = mu / denom;
                    double w = ratio * ratio;
                    if (w <= 1e-16)
                        continue;
                    wSum += w;

                    // Row 0: j0 = (0, p.z, -p.y, 1, 0, 0)
                    AccumulateRow6(a, b, w, 0.0, p.z, -p.y, 1.0, 0.0, 0.0, e.x);
                    // Row 1: j1 = (-p.z, 0, p.x, 0, 1, 0)
                    AccumulateRow6(a, b, w, -p.z, 0.0, p.x, 0.0, 1.0, 0.0, e.y);
                    // Row 2: j2 = (p.y, -p.x, 0, 0, 0, 1)
                    AccumulateRow6(a, b, w, p.y, -p.x, 0.0, 0.0, 0.0, 1.0, e.z);
                }

                if (wSum <= 1e-12)
                    break;

                // Scale-aware Levenberg-Marquardt damping keeps rank-deficient systems invertible.
                double diagScale = 0.0;
                for (int k = 0; k < 6; ++k)
                    diagScale = Math.Max(diagScale, a[k * 6 + k]);
                double damp = 1e-6 * Math.Max(diagScale, 1.0);
                for (int k = 0; k < 6; ++k)
                    a[k * 6 + k] += damp;

                if (!SolveLinear6x6(a, b, xi))
                    break;

                var omega = new Vector3d(xi[0], xi[1], xi[2]);
                var v = new Vector3d(xi[3], xi[4], xi[5]);
                double wLen = omega.Length;
                double vLen = v.Length;
                if (!MathUtil.IsFinite(wLen) || !MathUtil.IsFinite(vLen))
                    break;

                // Guard against oversized linear steps during early high-mu iterations.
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
                if ((iter & 3) == 3)
                    r = ProjectSO3(r);

                ++subIter;
                if ((wLen < 1e-4 && vLen < 1e-4 * normDiag) || subIter >= 2) {
                    if (mu <= stopMu && wLen < 1e-5 && vLen < 1e-5 * normDiag)
                        break;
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
            CancellationToken ct)
        {
            int nS = srcPts.Length;
            double maxDistSq = maxCorrDist * maxCorrDist;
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
                if (ct.IsCancellationRequested)
                    return false;

                iterations = iter + 1;
                Matrix3d rSnap = r;
                Vector3d tSnap = t;

                // Correspondence lookup runs independently per source index (zero shared reductions).
                Action<int> findCorr = (i) => {
                    corrValid[i] = false;
                    if (ct.IsCancellationRequested || !srcValid[i])
                        return;

                    Vector3d tp = rSnap * srcPts[i] + tSnap;
                    int j = dstTree.FindNearest(tp, out double d2);
                    if (j < 0 || !dstValid[j] || d2 > maxDistSq)
                        return;

                    Vector3d tn = rSnap * srcNrm[i];
                    if (tn.Dot(dstNrm[j]) < cosMaxAngle)
                        return;

                    Vector3d nSum = tn + dstNrm[j];
                    double nLen = nSum.Length;
                    if (!(nLen > 1e-12))
                        return;

                    corrTarget[i] = j;
                    corrDistPlane[i] = Math.Abs((tp - dstPts[j]).Dot(nSum)) / nLen;
                    corrValid[i] = true;
                };

                if (allowParallel && nS >= 128)
                    gParallel.ForRange(nS, findCorr);
                else
                    for (int i = 0; i < nS; ++i) findCorr(i);

                if (ct.IsCancellationRequested)
                    return false;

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

                // Build symmetric point-to-plane normal equations (Rusinkiewicz 2019, Eqs. 9-12).
                Array.Clear(a, 0, 36);
                Array.Clear(b, 0, 6);
                double wSum = 0.0;
                int activeInliers = 0;

                for (int i = 0; i < nS; ++i) {
                    if (!corrValid[i]) continue;
                    double w = RobustWeight(corrDistPlane[i], loss, cutoff);
                    if (!(w > 0.0))
                        continue;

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
                double damp = 1e-9 * Math.Max(diagScale, 1.0);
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
                if (!MathUtil.IsFinite(aLen) || !MathUtil.IsFinite(tLen))
                    return false;

                // Exact half-rotation update: R_1 = R(axis(a), atan(|a|)), R_step = R_1^2, t_step = center - R_step * center + R_1 * tVec.
                Matrix3d rHalf;
                double stepAngle;
                if (aLen > 0.0) {
                    double halfAngle = CoreMath.Atan2(aLen, 1.0);
                    stepAngle = 2.0 * halfAngle;
                    Vector3d axis = aVec / aLen;
                    rHalf = ExpSO3(axis * halfAngle);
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
            if (loss == RegistrationRobustLoss.None)
                return 1.0;
            if (scale <= 0.0)
                return 0.0;
            if (loss == RegistrationRobustLoss.Huber)
                return absResidual <= scale ? 1.0 : scale / absResidual;
            // Tukey biweight.
            if (absResidual >= scale)
                return 0.0;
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
            double fromNorm,
            out int inliers,
            out int totalEvaluated,
            out double rmse,
            out double planeRmse)
        {
            double maxDistSq = maxCorrDist * maxCorrDist;
            double sumPtSq = 0.0;
            double sumPlSq = 0.0;
            inliers = 0;
            totalEvaluated = 0;

            for (int i = 0; i < srcPts.Length; ++i) {
                if (!srcValid[i]) continue;
                ++totalEvaluated;
                Vector3d tp = r * srcPts[i] + t;
                int j = dstTree.FindNearest(tp, out double d2);
                if (j < 0 || !dstValid[j] || d2 > maxDistSq)
                    continue;
                Vector3d tn = r * srcNrm[i];
                if (tn.Dot(dstNrm[j]) < cosMaxAngle)
                    continue;
                Vector3d nSum = tn + dstNrm[j];
                double nLen = nSum.Length;
                if (!(nLen > 1e-12))
                    continue;

                double pl = (tp - dstPts[j]).Dot(nSum) / nLen;
                sumPtSq += d2;
                sumPlSq += pl * pl;
                ++inliers;
            }

            if (inliers > 0) {
                rmse = Math.Sqrt(sumPtSq / inliers) * fromNorm;
                planeRmse = Math.Sqrt(sumPlSq / inliers) * fromNorm;
            } else {
                rmse = double.NaN;
                planeRmse = double.NaN;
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
                    if (v > pivotAbs) {
                        pivotAbs = v;
                        pivotRow = row;
                    }
                }
                if (!(pivotAbs > 1e-18) || !MathUtil.IsFinite(pivotAbs))
                    return false;

                if (pivotRow != col) {
                    for (int k = col; k < 6; ++k) {
                        double tmp = m[col * 6 + k];
                        m[col * 6 + k] = m[pivotRow * 6 + k];
                        m[pivotRow * 6 + k] = tmp;
                    }
                    double tr = rhs[col];
                    rhs[col] = rhs[pivotRow];
                    rhs[pivotRow] = tr;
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
                if (!MathUtil.IsFinite(val))
                    return false;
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
            Quaterniond q = new Quaterniond(m);
            double len = q.Normalize();
            if (!(len > 0.0) || !MathUtil.IsFinite(len))
                return Matrix3d.Identity;
            if (q.w < 0.0)
                q = -q;
            return q.ToRotationMatrix();
        }

        static double RotationAngleRad(Matrix3d a, Matrix3d b)
        {
            Matrix3d diff = a.Transpose() * b;
            Quaterniond q = new Quaterniond(diff);
            q.Normalize();
            double sinHalf = Math.Sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
            double cosHalf = Math.Abs(q.w);
            return 2.0 * CoreMath.Atan2(sinHalf, cosHalf);
        }

        static bool IsMatrixFinite(Matrix3d m)
        {
            return m.Row0.IsFinite && m.Row1.IsFinite && m.Row2.IsFinite;
        }

        static bool IsOrthonormalRotation(Matrix3d r, double tol)
        {
            if (!IsMatrixFinite(r))
                return false;
            Matrix3d prod = r.Transpose() * r;
            for (int row = 0; row < 3; ++row) {
                for (int col = 0; col < 3; ++col) {
                    double target = row == col ? 1.0 : 0.0;
                    if (Math.Abs(prod[row, col] - target) > tol)
                        return false;
                }
            }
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
            double s = ScalePow2(1.0, -e);
            var scaled = new Vector3d(v.x * s, v.y * s, v.z * s);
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
            if (v == 0.0)
                return 0;
            int e = (int)(BitConverter.DoubleToInt64Bits(v) >> 52) & 0x7FF;
            if (e > 0)
                return e - 1023;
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

        static int[] CollectValidIndices(bool[] flags)
        {
            int count = CountTrue(flags);
            var indices = new int[count];
            int pos = 0;
            for (int i = 0; i < flags.Length; ++i)
                if (flags[i]) indices[pos++] = i;
            return indices;
        }

        // ---- Deterministic 3D k-d Tree (exact tie-breaking by index) ----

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
                if (points.Length > 0)
                    Build(0, points.Length);
            }

            public int FindNearest(Vector3d q, out double distSq)
            {
                int bestIdx = -1;
                double bestD2 = double.PositiveInfinity;
                if (pts.Length > 0)
                    SearchNearest(0, pts.Length, q, ref bestIdx, ref bestD2);
                distSq = bestD2;
                return bestIdx;
            }

            public int FindKNearest(Vector3d q, int k, int[] indices, double[] distSq)
            {
                int count = 0;
                if (pts.Length > 0 && k > 0)
                    SearchKNearest(0, pts.Length, q, k, indices, distSq, ref count);
                return count;
            }

            public void FindInRadius(Vector3d q, double radiusSq, List<int> results)
            {
                if (pts.Length > 0 && radiusSq >= 0.0)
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
                if (hi - lo <= LeafSize)
                    return;
                double minX = double.PositiveInfinity, minY = double.PositiveInfinity, minZ = double.PositiveInfinity;
                double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity, maxZ = double.NegativeInfinity;
                for (int s = lo; s < hi; ++s) {
                    Vector3d p = pts[idx[s]];
                    if (p.x < minX) minX = p.x; if (p.x > maxX) maxX = p.x;
                    if (p.y < minY) minY = p.y; if (p.y > maxY) maxY = p.y;
                    if (p.z < minZ) minZ = p.z; if (p.z > maxZ) maxZ = p.z;
                }
                double wx = maxX - minX, wy = maxY - minY, wz = maxZ - minZ;
                int axis = wx >= wy && wx >= wz ? 0 : (wy >= wz ? 1 : 2);
                int mid = (lo + hi) >> 1;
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
                    int mi = (lo + hi) >> 1;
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

            void Swap(int a, int b)
            {
                int t = idx[a]; idx[a] = idx[b]; idx[b] = t;
            }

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
                int mid = (lo + hi) >> 1;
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
                    for (int s = lo; s < hi; ++s)
                        ConsiderK(idx[s], q, k, indices, distSq, ref count);
                    return;
                }
                int mid = (lo + hi) >> 1;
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
                    if (d2 > distSq[k - 1] || (d2 == distSq[k - 1] && j > indices[k - 1]))
                        return;
                    pos = k - 1;
                } else {
                    ++count;
                }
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
                        if ((pts[j] - q).LengthSquared <= radiusSq)
                            results.Add(j);
                    }
                    return;
                }
                int mid = (lo + hi) >> 1;
                int axis = axisAt[mid];
                int m = idx[mid];
                if ((pts[m] - q).LengthSquared <= radiusSq)
                    results.Add(m);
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
