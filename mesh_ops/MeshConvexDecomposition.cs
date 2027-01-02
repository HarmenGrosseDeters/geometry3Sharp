// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;
using g3;

// MeshConvexDecomposition: this file holds the options, results, Compute() and the splitting loop. Further parts (each starts with what it holds):
//   MeshConvexDecomposition.Overlap.cs: resolving overlaps between the hulls of sibling pieces
//   MeshConvexDecomposition.CutCommit.cs: the exact cut of a piece, its checks and the working frame
namespace gs
{
    /// <summary>Execution status of <see cref="MeshConvexDecomposition.Compute()"/>.</summary>
    public enum ConvexDecompositionStatus
    {
        /// <summary><see cref="MeshConvexDecomposition.Compute()"/> has not been called yet.</summary>
        NotComputed = 0,
        /// <summary>All output pieces satisfy the concavity threshold, with clean watertight parts and closed convex hulls. Where the exact hull would have a triangle without area, the hull is slightly larger instead (<see cref="ConvexDecompositionPiece.Hull"/>).</summary>
        Success = 1,
        /// <summary>Invalid input mesh or options (null, empty, non-finite coordinates, or out-of-range thresholds/caps).</summary>
        InvalidInput = 2,
        /// <summary>Input mesh is not a clean closed manifold solid (<see cref="MeshRobustRepair.NotCleanReason"/> is non-empty); no auto-repair is performed.</summary>
        NotCleanInput = 3,
        /// <summary>
        /// Exact plane cutting failed on all candidate planes (including a split that used up its cap of 64 exact-cut attempts
        /// across the ranked planes and their offset nudges), caller-frame cleanliness/convexity verification failed,
        /// or interior hull overlap remained under <see cref="MeshConvexDecomposition.PreventHullOverlap"/> (including overlap introduced by <see cref="MeshConvexDecomposition.MaxVerticesPerHull"/>).
        /// On caller-frame verification or overlap failures, best-effort <see cref="MeshConvexDecomposition.Pieces"/> remain populated.
        /// </summary>
        CutFailed = 4,
        /// <summary>
        /// <see cref="MeshConvexDecomposition.MaxHulls"/>, <see cref="MeshConvexDecomposition.MaxDepth"/> or <see cref="MeshConvexDecomposition.MaxVerticesPerHull"/>
        /// prevented reaching the target concavity on all pieces, or the final concavity guard found a non-finite
        /// <see cref="MeshConvexDecomposition.MaxConcavity"/> or one above the threshold.
        /// Best-effort clean convex <see cref="MeshConvexDecomposition.Pieces"/> are still populated.
        /// </summary>
        BudgetExceeded = 5,
        /// <summary>Computation was cancelled via <see cref="MeshConvexDecomposition.Cancellation"/> or <see cref="MeshConvexDecomposition.CancelF"/>.</summary>
        Cancelled = 6
    }

    /// <summary>Cutting-plane search strategy for <see cref="MeshConvexDecomposition"/>.</summary>
    public enum ConvexSearchStrategy
    {
        /// <summary>Multi-step Monte Carlo tree search with look-ahead rollouts (CoACD Algorithm 2; default).</summary>
        Mcts = 0,
        /// <summary>One-step greedy search with the same score as <see cref="Mcts"/>: concavity and excess hull volume of the two halves, area and balance of the cut.</summary>
        Greedy = 1
    }

    /// <summary>Candidate cutting-plane orientation frame for <see cref="MeshConvexDecomposition"/>.</summary>
    public enum ConvexPlaneSearchMode
    {
        /// <summary>Canonical area-weighted PCA frame (with deterministic symmetry/sign resolution) plus top concave-edge planes (default, decision 3A).</summary>
        Auto = 0,
        /// <summary>Canonical area-weighted PCA frame axes only (no concave-edge planes).</summary>
        PcaAxes = 1,
        /// <summary>World coordinate axes (<c>X, Y, Z</c>) only.</summary>
        WorldAxes = 2
    }

    /// <summary>One output convex hull and its corresponding watertight cut part from <see cref="MeshConvexDecomposition"/>.</summary>
    public sealed class ConvexDecompositionPiece
    {
        /// <summary>Closed, outward-oriented, convex bounding hull mesh (in caller coordinates). The exact hull can have a vertex on an edge between two others up to rounding, and a triangle without area there. Such a hull is made larger by a few 1e-8 of its diagonal, so that the vertex comes inside; it still contains the exact hull. It is kept exact where the larger one would reach into a neighbour or be no better (far from the origin). So a few triangles can still have almost no area: check with <see cref="MeshRobustRepair.NotCleanReason"/> where a normal per triangle is needed.</summary>
        public DMesh3 Hull { get; internal set; }

        /// <summary>Matching closed, clean, watertight solid cut part (in caller coordinates), or <c>null</c> when <see cref="MeshConvexDecomposition.EmitParts"/> is <c>false</c>. Each cut half is rounded/repaired independently, so output parts are individually clean watertight solids but need not share conformal boundary triangulations across cut seams.</summary>
        public DMesh3 Part { get; internal set; }

        /// <summary>Collision-aware concavity <c>max(H_b, k * R_v)</c> in caller world units.</summary>
        public double Concavity { get; internal set; }

        /// <summary><see cref="Concavity"/> divided by <see cref="MeshConvexDecomposition.ReferenceScale"/>.</summary>
        public double RelativeConcavity { get; internal set; }

        /// <summary>Lower bound on bidirectional boundary Hausdorff distance <c>H_b(Part, Hull)</c> in caller world units.</summary>
        public double BoundaryHausdorffLow { get; internal set; }

        /// <summary>Upper bound on bidirectional boundary Hausdorff distance <c>H_b(Part, Hull)</c> in caller world units (certified when <see cref="ConcavityCertified"/> is <c>true</c>).</summary>
        public double BoundaryHausdorffHigh { get; internal set; }

        /// <summary>Volumetric concavity surrogate <c>R_v = cbrt(3 * (Vol(Hull) - Vol(Part)) / (4 * π))</c> in caller world units. Like <see cref="Concavity"/>, it is measured on the exact hull, also where <see cref="Hull"/> is slightly larger.</summary>
        public double VolumeConcavityRv { get; internal set; }

        /// <summary>Signed volume of <see cref="Part"/> in caller world units.</summary>
        public double PartVolume { get; internal set; }

        /// <summary>Volume of <see cref="Hull"/> in caller world units.</summary>
        public double HullVolume { get; internal set; }

        /// <summary><c>true</c> when <see cref="BoundaryHausdorffHigh"/> was certified by <see cref="MeshHausdorffDistance"/> with <c>CertifiedUpper = true</c>.</summary>
        public bool ConcavityCertified { get; internal set; }

        /// <summary>Split recursion depth of this piece.</summary>
        public int Depth { get; internal set; }
    }

    /// <summary>
    /// Approximate convex decomposition (ACD) for physics and collision.
    /// Decomposes a clean, closed, consistently oriented, self-intersection-free solid mesh into strictly convex
    /// bounding hulls and matching watertight, clean solid cut parts using:
    /// <list type="bullet">
    /// <item>a centered exact power-of-two working frame for <c>2^k</c> bit-identity and UTM precision (if centering breaks cleanliness, the scale-only frame without centering runs first and the centered frame is tried only if that fails; if centering stays clean and caller-frame checks fail, the scale-only frame runs as a retry; a model that still fails can take two to three times as long as before because of the second run),</item>
    /// <item>passenger grouping for multi-solid inputs (small solids up to 1 % of a host's volume within 0.25 of the concavity threshold of the host's convex hull travel with their host, preferring a host that contains them at margin 0, then smaller hull volume; cuts that free more pieces than the piece limit try up to 8 next ranked planes; if the grouped run still fails, one retry decomposes every input solid apart, keeping the first result if both fail; inputs without passengers take the standard path unchanged),</item>
    /// <item>canonical area-weighted PCA (3-regime spectral symmetry + analytic skewness sign) plus concave-edge planes,</item>
    /// <item>fast uncapped Tier-1 plane probing inside CoACD-style MCTS look-ahead search,</item>
    /// <item>direct exact Tier-2 general-plane cutting (<c>ExactPlaneCut</c>, Option 1B) with <see cref="ExactTriangulation2"/> caps,</item>
    /// <item>certified <see cref="MeshHausdorffDistance"/> leaf/merge acceptance,</item>
    /// <item>greedy overlap-free merging and outward-conservative half-space hull vertex capping.</item>
    /// </list>
    /// Input must already be clean (<see cref="MeshRobustRepair.NotCleanReason"/> == <c>""</c>); call <see cref="MeshRobustRepair"/>
    /// explicitly beforehand for broken or self-intersecting meshes.
    /// </summary>
    public partial class MeshConvexDecomposition
    {
        /// <summary>Input mesh (must be a clean closed manifold solid; not modified).</summary>
        public DMesh3 Mesh { get; set; }

        /// <summary>Relative concavity threshold as a fraction of the root convex hull diameter (default <c>0.05</c>). Ignored when <see cref="AbsoluteConcavityThreshold"/> &gt; 0.</summary>
        public double ConcavityThreshold { get; set; } = 0.05;

        /// <summary>Optional absolute world-unit concavity threshold (real-metric mode when &gt; 0; default <c>0.0</c> = use <see cref="ConcavityThreshold"/>).</summary>
        public double AbsoluteConcavityThreshold { get; set; } = 0.0;

        /// <summary>Weight <c>k</c> on the volumetric concavity surrogate <c>R_v</c> in <c>max(H_b, k * R_v)</c> (default <c>0.3</c>).</summary>
        public double VolumeWeight { get; set; } = 0.3;

        /// <summary>Maximum number of output convex hulls (default <c>64</c>), counted after merging: with <see cref="MergeHulls"/> the split may first make up to twice as many pieces, and if that is not enough the run goes back to the state at this limit, which costs both times. Exceeding this returns <see cref="ConvexDecompositionStatus.BudgetExceeded"/>.</summary>
        public int MaxHulls { get; set; } = 64;

        /// <summary>Maximum binary cut recursion depth (default <c>16</c>). Exceeding this returns <see cref="ConvexDecompositionStatus.BudgetExceeded"/>.</summary>
        public int MaxDepth { get; set; } = 16;

        /// <summary>Optional outward-conservative cap on vertices per convex hull (0 = unlimited; when &gt;= 4, simplifies via half-space plane removal preserving <c>Part ⊆ Hull</c>).</summary>
        public int MaxVerticesPerHull { get; set; } = 0;

        /// <summary>Plane search strategy (default <see cref="ConvexSearchStrategy.Mcts"/>).</summary>
        public ConvexSearchStrategy SearchStrategy { get; set; } = ConvexSearchStrategy.Mcts;

        /// <summary>Candidate plane frame mode (default <see cref="ConvexPlaneSearchMode.Auto"/>).</summary>
        public ConvexPlaneSearchMode PlaneSearchMode { get; set; } = ConvexPlaneSearchMode.Auto;

        /// <summary>Number of evenly spaced candidate cutting planes sampled per frame axis (default <c>20</c>).</summary>
        public int CandidatePlanesPerAxis { get; set; } = 20;

        /// <summary>Number of MCTS iterations per split (default <c>100</c>).</summary>
        public int MctsIterations { get; set; } = 100;

        /// <summary>Maximum look-ahead depth of MCTS rollouts (default <c>3</c>).</summary>
        public int MctsMaxDepth { get; set; } = 3;

        /// <summary>Number of ternary search plane-offset refinement iterations (default <c>10</c>).</summary>
        public int RefinementIterations { get; set; } = 10;

        /// <summary>Target deterministic surface sample count used during Tier-1 probe concavity evaluation (default <c>2000</c>).</summary>
        public int SamplePointCount { get; set; } = 2000;

        /// <summary>When <c>true</c> (default), verify every accepted leaf and merge with certified <see cref="MeshHausdorffDistance"/> (<c>CertifiedUpper = true</c>).</summary>
        public bool CertifyConcavity { get; set; } = true;

        /// <summary>When <c>true</c> (default), greedily merge pairs of pieces whose combined hull stays within the concavity threshold: pieces that touch, and pieces of the same connected solid across a small gap (the merged part then has several shells).</summary>
        public bool MergeHulls { get; set; } = true;

        /// <summary>
        /// When <c>true</c> (default), resolves sibling hull interior overlaps before merging, rejects greedy merges whose combined
        /// convex hull penetrates any third hull's interior, and re-verifies pairwise interior disjointness in the caller frame.
        /// If overlap remains (or is introduced by <see cref="MaxVerticesPerHull"/>), returns <see cref="ConvexDecompositionStatus.CutFailed"/>
        /// (or <see cref="ConvexDecompositionStatus.BudgetExceeded"/> if budget caps stopped resolution) with best-effort <see cref="Pieces"/> still populated,
        /// unless <see cref="AllowOverlapFallback"/> is set and the run with overlapping hulls succeeds.
        /// </summary>
        public bool PreventHullOverlap { get; set; } = true;

        /// <summary>
        /// When <c>true</c> (default) and <see cref="PreventHullOverlap"/> fails because the hulls could not be kept apart, run once more
        /// with overlap allowed. If that run succeeds, its result is returned and <see cref="UsedOverlapFallback"/> is <c>true</c>; if not,
        /// the result of the first run stays. Set to <c>false</c> if the hulls must never overlap. The second run can cost more than the first: together two to four times the time of the first were measured.
        /// </summary>
        public bool AllowOverlapFallback { get; set; } = true;

        /// <summary><c>true</c> when the last <see cref="Compute"/> returned hulls that may overlap although <see cref="PreventHullOverlap"/> is set (see <see cref="AllowOverlapFallback"/>).</summary>
        public bool UsedOverlapFallback { get; private set; }

        /// <summary>When <c>true</c> (default), populate <see cref="ConvexDecompositionPiece.Part"/> and <see cref="Parts"/> with clean watertight solid cut parts.</summary>
        public bool EmitParts { get; set; } = true;

        /// <summary>Maximum worker threads (<c>0</c> = automatic parallel, <c>1</c> = strictly serial; results are bit-identical).</summary>
        public int MaxThreads { get; set; } = 0;

        /// <summary>Optional cooperative cancellation token.</summary>
        public CancellationToken Cancellation { get; set; } = default(CancellationToken);

        /// <summary>Optional cooperative cancellation predicate.</summary>
        public Func<bool> CancelF { get; set; }

        /// <summary>Optional progress receiver notified per decomposition stage.</summary>
        public IProgress<OperationProgress> Progress { get; set; }

        internal StageProgressReporter activeProgress;
        string progressStageSuffix = string.Empty;
        int splitProgressCount;

        internal string ProgressStageName(string baseName)
        {
            return string.IsNullOrEmpty(progressStageSuffix) ? baseName : baseName + progressStageSuffix;
        }

        /// <summary>Outcome status of the most recent <see cref="Compute()"/> call.</summary>
        public ConvexDecompositionStatus Status { get; private set; } = ConvexDecompositionStatus.NotComputed;

        /// <summary>Human-readable failure or refusal diagnostic when <see cref="Status"/> is not <see cref="ConvexDecompositionStatus.Success"/>.</summary>
        public string Error { get; private set; } = string.Empty;

        /// <summary>Output decomposition pieces (populated on <see cref="ConvexDecompositionStatus.Success"/>, best-effort <see cref="ConvexDecompositionStatus.BudgetExceeded"/>, and caller-frame verification or overlap <see cref="ConvexDecompositionStatus.CutFailed"/>).</summary>
        public List<ConvexDecompositionPiece> Pieces { get; private set; } = new List<ConvexDecompositionPiece>();

        /// <summary>Convenience view of output convex hull meshes in caller coordinates.</summary>
        public IReadOnlyList<DMesh3> Hulls { get; private set; } = new DMesh3[0];

        /// <summary>Convenience view of output watertight solid cut parts in caller coordinates (empty when <see cref="EmitParts"/> is <c>false</c>).</summary>
        public IReadOnlyList<DMesh3> Parts { get; private set; } = new DMesh3[0];

        /// <summary>Root convex-hull diameter in caller world units used to normalize relative concavity.</summary>
        public double ReferenceScale { get; private set; }

        /// <summary>Maximum concavity across all output <see cref="Pieces"/> in caller world units.</summary>
        public double MaxConcavity { get; private set; }

        /// <summary>Signed volume of the input mesh in caller world units.</summary>
        public double InputVolume { get; private set; }

        /// <summary>Summed signed volume of all output solid cut parts in caller world units.</summary>
        public double TotalPartVolume { get; private set; }

        /// <summary>Summed volume of all output convex hulls in caller world units.</summary>
        public double TotalHullVolume { get; private set; }

        /// <summary><c>true</c> iff every emitted cut part passes <see cref="MeshRobustRepair.NotCleanReason"/> with self-intersection checks enabled.</summary>
        public bool AllPartsClean { get; private set; }

        /// <summary><c>true</c> iff every emitted hull passes <see cref="ConvexHull3.IsClosedMeshConvex(DMesh3, CancellationToken)"/> and <see cref="MeshRobustRepair.FindDefects"/> with no empty, open, bowtie, inconsistent-orientation, inside-out, or self-intersection defects (triangles without area are allowed).</summary>
        public bool AllHullsConvexAndClean { get; private set; }

        /// <summary>Diagnostic counters from the most recent <see cref="Compute()"/> call.</summary>
        public Dictionary<string, long> Counts { get; private set; } = new Dictionary<string, long>();

        /// <summary>Per-phase wall-clock timings (milliseconds) from the most recent <see cref="Compute()"/> call.</summary>
        public Dictionary<string, long> PhaseMilliseconds { get; private set; } = new Dictionary<string, long>();

        /// <summary>Create an approximate convex decomposition operator for <paramref name="mesh"/>.</summary>
        public MeshConvexDecomposition(DMesh3 mesh)
        {
            Mesh = mesh;
        }

        readonly object cancelLock = new object();

        // Internal test hook (default null; zero effect on production behavior).
        internal Func<DMesh3, DMesh3> CallerPartTestHook;

        // Internal test hook (default null; zero effect on production behavior): replaces a final leaf's work-frame
        // concavity before the caller-frame output pass, so tests can reach the non-finite MaxConcavity status guard.
        internal Func<double, double> LeafConcavityTestHook;

        // Internal test hook (default null; zero effect on production behavior): replaces the ranked cutting planes of a
        // split before the exact cut, so tests can drive the per-split exact-cut attempt cap end to end through Compute().
        internal Func<List<CuttingPlane>, List<CuttingPlane>> RankedPlanesTestHook;
        internal bool OverlapCertifyFailsTestHook;   // every certification in the overlap step fails
        internal bool UsedUncenteredFrame;

        bool IsCancelled()
        {
            if (Cancellation.IsCancellationRequested)
                return true;
            var cf = CancelF;
            if (cf == null)
                return false;
            lock (cancelLock) {
                return cf();
            }
        }

        bool ShouldRunParallel(int itemCount)
        {
            return MaxThreads != 1 && itemCount >= 4;
        }

        void ResetState()
        {
            Status = ConvexDecompositionStatus.NotComputed;
            Error = string.Empty;
            Pieces = new List<ConvexDecompositionPiece>();
            Hulls = new DMesh3[0];
            Parts = new DMesh3[0];
            ReferenceScale = 0.0;
            MaxConcavity = 0.0;
            InputVolume = 0.0;
            TotalPartVolume = 0.0;
            TotalHullVolume = 0.0;
            AllPartsClean = false;
            AllHullsConvexAndClean = false;
            Counts = new Dictionary<string, long>();
            PhaseMilliseconds = new Dictionary<string, long>();
        }

        bool Fail(ConvexDecompositionStatus status, string message)
        {
            Status = status;
            Error = message ?? string.Empty;
            return false;
        }

        /// <summary>
        /// Execute approximate convex decomposition on <see cref="Mesh"/>.
        /// Safe to call repeatedly on the same instance; all previous outputs are reset at the start of every call.
        /// Returns <c>true</c> iff <see cref="Status"/> is <see cref="ConvexDecompositionStatus.Success"/>.
        /// </summary>
        public bool Compute()
        {
            UsedOverlapFallback = false;
            UsedUncenteredFrame = false;
            overlapAllowed = false;
            uncenteredFrame = false;
            callerFrameFailed = false;
            lastCenteredWorkMesh = null;
            withoutPassengers = false;
            StageProgressReporter prevProgress = activeProgress;
            activeProgress = StageProgressReporter.Create(Progress);
            progressStageSuffix = string.Empty;
            splitProgressCount = 0;
            try {
                // If centering (p - center) introduces defects in a clean input mesh, run the exact scale-only
                // (uncentered) frame first and try the centered frame only if that fails.
                if (!IsCancelled() && ValidateOptions(out _) && IsCenteredWorkingMeshUnclean(Mesh)) {
                    uncenteredFrame = true;
                    if (RunWithOverlapFallback("_uncentered")) {
                        UsedUncenteredFrame = true;
                        return true;
                    }
                    if (Status == ConvexDecompositionStatus.Cancelled
                        || Status == ConvexDecompositionStatus.InvalidInput
                        || Status == ConvexDecompositionStatus.NotCleanInput
                        || IsCancelled())
                        return false;
                    var firstUnc = (MeshConvexDecomposition)MemberwiseClone();
                    uncenteredFrame = false;
                    UsedOverlapFallback = false;
                    bool okCent = RunWithOverlapFallback(string.Empty);
                    var timesUnc = SumTimes(firstUnc.PhaseMilliseconds, PhaseMilliseconds);
                    if (!okCent && Status != ConvexDecompositionStatus.Cancelled) {
                        CopyResult(firstUnc);
                        UsedOverlapFallback = firstUnc.UsedOverlapFallback;
                    }
                    PhaseMilliseconds = timesUnc;
                    return okCent;
                }
                if (RunWithOverlapFallback(string.Empty))
                    return true;
                if (Status == ConvexDecompositionStatus.Cancelled
                    || Status == ConvexDecompositionStatus.InvalidInput
                    || Status == ConvexDecompositionStatus.NotCleanInput
                    || lastCenteredWorkMesh == null)
                    return false;
                bool centeredUnclean = !string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(lastCenteredWorkMesh, checkSelfIntersections: true));
                if (!callerFrameFailed && !centeredUnclean)
                    return false;
                if (IsCancelled())
                    return false;
                // Centering (p - center) or uncentering (+ center) rounded near-origin coordinates and broke cleanliness:
                // retry once with exact power-of-two scaling only (center = 0, zero rounding in both directions).
                var first = (MeshConvexDecomposition)MemberwiseClone();
                uncenteredFrame = true;
                UsedOverlapFallback = false;
                bool ok = RunWithOverlapFallback("_uncentered");
                var times = SumTimes(first.PhaseMilliseconds, PhaseMilliseconds);
                if (ok) {
                    UsedUncenteredFrame = true;
                } else if (Status != ConvexDecompositionStatus.Cancelled) {
                    CopyResult(first);
                    UsedOverlapFallback = first.UsedOverlapFallback;
                }
                PhaseMilliseconds = times;
                return ok;
            } finally {
                activeProgress = prevProgress;
                progressStageSuffix = string.Empty;
                overlapAllowed = false;
                uncenteredFrame = false;
                callerFrameFailed = false;
                lastCenteredWorkMesh = null;
                withoutPassengers = false;
            }
        }

        static bool IsCenteredWorkingMeshUnclean(DMesh3 mesh)
        {
            if (mesh == null || mesh.TriangleCount == 0)
                return false;
            foreach (int vid in mesh.VertexIndices())
                if (!IsFinite(mesh.GetVertex(vid)))
                    return false;
            AxisAlignedBox3d bounds = UsedBounds(mesh);
            if (bounds.Max.x < bounds.Min.x || !IsFinite(bounds.Min) || !IsFinite(bounds.Max))
                return false;
            var center = new Vector3d(
                ExactPoint3.ScaleB(bounds.Min.x, -1) + ExactPoint3.ScaleB(bounds.Max.x, -1),
                ExactPoint3.ScaleB(bounds.Min.y, -1) + ExactPoint3.ScaleB(bounds.Max.y, -1),
                ExactPoint3.ScaleB(bounds.Min.z, -1) + ExactPoint3.ScaleB(bounds.Max.z, -1));
            if (center == Vector3d.Zero)
                return false;
            Vector3d ext = new Vector3d(bounds.Max.x - bounds.Min.x, bounds.Max.y - bounds.Min.y, bounds.Max.z - bounds.Min.z);
            double maxDim = Math.Max(ext.x, Math.Max(ext.y, ext.z));
            if (maxDim <= 0.0 || !IsFinite(maxDim))
                return false;
            int frameExp = BinaryExponent(maxDim);
            DMesh3 centeredWork = ToWorkingFrame(mesh, center, frameExp);
            foreach (int vid in UsedVertexIdsSorted(centeredWork))
                if (!IsFinite(centeredWork.GetVertex(vid)))
                    return false;
            if (string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(centeredWork, checkSelfIntersections: true)))
                return false;
            return string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));
        }

        bool RunWithOverlapFallback(string stagePrefix)
        {
            withoutPassengers = false;
            if (RunOnce(stagePrefix))
                return true;
            if (inputPassengerCount == 0 || IsCancelled()
                || (Status != ConvexDecompositionStatus.CutFailed && Status != ConvexDecompositionStatus.BudgetExceeded))
                return false;
            // The run with grouped passengers failed (including its overlap fallback): retry once with every solid apart.
            var withPassengers = (MeshConvexDecomposition)MemberwiseClone();
            withoutPassengers = true;
            UsedOverlapFallback = false;
            bool ok = RunOnce(stagePrefix + "_apart");
            var times = SumTimes(withPassengers.PhaseMilliseconds, PhaseMilliseconds);
            if (!ok && Status != ConvexDecompositionStatus.Cancelled) {
                CopyResult(withPassengers);
                UsedOverlapFallback = withPassengers.UsedOverlapFallback;
            }
            PhaseMilliseconds = times;
            withoutPassengers = false;
            return ok;
        }

        bool RunOnce(string stagePrefix)
        {
            overlapAllowed = false;
            if (DecomposeWithFilmRetry(stagePrefix))
                return true;
            if (!PreventHullOverlap || !AllowOverlapFallback || !overlapBlamed
                || (Status != ConvexDecompositionStatus.CutFailed && Status != ConvexDecompositionStatus.BudgetExceeded))
                return false;
            var strict = (MeshConvexDecomposition)MemberwiseClone();
            overlapAllowed = true;
            bool ok = DecomposeWithFilmRetry(stagePrefix + "_overlap");
            var times = SumTimes(strict.PhaseMilliseconds, PhaseMilliseconds);
            if (ok)
                UsedOverlapFallback = true;
            else if (Status != ConvexDecompositionStatus.Cancelled)
                CopyResult(strict);
            PhaseMilliseconds = times;
            return ok;
        }

        bool DecomposeWithFilmRetry(string stageSuffix)
        {
            progressStageSuffix = stageSuffix;
            splitProgressCount = 0;
            cutPastFilms = filmsCut = false;
            if (Decompose())
                return true;
            if (Status != ConvexDecompositionStatus.CutFailed || !filmsCut)
                return false;
            // The cuts left films, whose rounded hulls may be what overlaps: once more with cuts past them. That can also cost hulls, so it is not the default.
            var first = (MeshConvexDecomposition)MemberwiseClone();
            cutPastFilms = true;
            progressStageSuffix = stageSuffix + "_retry";
            splitProgressCount = 0;
            bool ok = Decompose();
            var times = SumTimes(first.PhaseMilliseconds, PhaseMilliseconds);
            if (!ok && Status != ConvexDecompositionStatus.Cancelled)
                CopyResult(first);
            PhaseMilliseconds = times;
            return ok;
        }

        static Dictionary<string, long> SumTimes(Dictionary<string, long> first, Dictionary<string, long> second)
        {
            var times = new Dictionary<string, long>(second);
            foreach (var phase in first)
                times[phase.Key] = phase.Value + (times.TryGetValue(phase.Key, out long ms) ? ms : 0);
            return times;
        }

        // overlapAllowed: this run is the fallback of AllowOverlapFallback; overlapBlamed: the last run failed (also) because hulls could not be kept apart.
        bool overlapAllowed, overlapBlamed;
        bool KeepHullsApart => PreventHullOverlap && !overlapAllowed;

        // uncenteredFrame: fallback run using exact power-of-two scaling only (center = 0) when centering broke cleanliness or caller-frame verification failed.
        bool uncenteredFrame, callerFrameFailed;
        DMesh3 lastCenteredWorkMesh;

        // cutPastFilms: this run cuts past films (see TryCommitExactCutAnyCrossing); filmsCut: a cut of this run left a film.
        bool cutPastFilms;
        internal bool filmsCut;

        // Passenger state: enabled for a run only when the input has at least one passenger solid.
        // withoutPassengers: second run with every input solid kept separate after the grouped-passenger run failed.
        bool withoutPassengers;
        bool usePassengers;
        double passengerMargin;
        int inputPassengerCount;

        void CopyResult(MeshConvexDecomposition from)
        {
            Status = from.Status;
            Error = from.Error;
            Pieces = from.Pieces;
            Hulls = from.Hulls;
            Parts = from.Parts;
            ReferenceScale = from.ReferenceScale;
            MaxConcavity = from.MaxConcavity;
            InputVolume = from.InputVolume;
            TotalPartVolume = from.TotalPartVolume;
            TotalHullVolume = from.TotalHullVolume;
            AllPartsClean = from.AllPartsClean;
            AllHullsConvexAndClean = from.AllHullsConvexAndClean;
            Counts = from.Counts;
            PhaseMilliseconds = from.PhaseMilliseconds;
            overlapBlamed = from.overlapBlamed;
            callerFrameFailed = from.callerFrameFailed;
            inputPassengerCount = from.inputPassengerCount;
        }

        bool Decompose()
        {
            ResetState();
            overlapBlamed = false;
            callerFrameFailed = false;
            usePassengers = false;
            passengerMargin = 0.0;
            inputPassengerCount = 0;
            var swTotal = Stopwatch.StartNew();
            try {
                return DecomposeCore();
            } finally {
                swTotal.Stop();
                PhaseMilliseconds["total"] = swTotal.ElapsedMilliseconds;
            }
        }

        bool DecomposeCore()
        {
            if (!ValidateOptions(out string optErr))
                return Fail(ConvexDecompositionStatus.InvalidInput, optErr);
            if (Mesh == null || Mesh.TriangleCount == 0)
                return Fail(ConvexDecompositionStatus.InvalidInput, "input mesh is null or has no triangles");
            if (IsCancelled())
                return Fail(ConvexDecompositionStatus.Cancelled, "cancelled");

            foreach (int vid in Mesh.VertexIndices()) {
                if (!IsFinite(Mesh.GetVertex(vid)))
                    return Fail(ConvexDecompositionStatus.InvalidInput, "input mesh contains non-finite vertex coordinates");
            }

            StageProgressReporter rep = activeProgress;
            string validateStage = rep != null ? ProgressStageName("validate") : null;
            if (rep != null) {
                rep.BeginStage(validateStage, 2);
                if (IsCancelled())
                    return Fail(ConvexDecompositionStatus.Cancelled, "cancelled");
            }

            // Decision 4B: strict clean-solid-only precondition (no silent auto-repair).
            var sw = Stopwatch.StartNew();
            string cleanReason = MeshRobustRepair.NotCleanReason(Mesh, checkSelfIntersections: true);
            sw.Stop();
            PhaseMilliseconds["validate_input"] = sw.ElapsedMilliseconds;
            if (!string.IsNullOrEmpty(cleanReason))
                return Fail(ConvexDecompositionStatus.NotCleanInput, "input mesh is not a clean closed solid: " + cleanReason);

            if (rep != null) {
                rep.ReportUnits(validateStage, 1, 2);
                if (IsCancelled())
                    return Fail(ConvexDecompositionStatus.Cancelled, "cancelled");
            }

            // Build exact centered power-of-two working frame over triangle-referenced vertices only.
            AxisAlignedBox3d bounds = UsedBounds(Mesh);
            if (bounds.Max.x < bounds.Min.x || !IsFinite(bounds.Min) || !IsFinite(bounds.Max))
                return Fail(ConvexDecompositionStatus.InvalidInput, "invalid mesh bounds");

            Vector3d center = uncenteredFrame
                ? Vector3d.Zero
                : new Vector3d(
                    ExactPoint3.ScaleB(bounds.Min.x, -1) + ExactPoint3.ScaleB(bounds.Max.x, -1),
                    ExactPoint3.ScaleB(bounds.Min.y, -1) + ExactPoint3.ScaleB(bounds.Max.y, -1),
                    ExactPoint3.ScaleB(bounds.Min.z, -1) + ExactPoint3.ScaleB(bounds.Max.z, -1));
            Vector3d ext = new Vector3d(bounds.Max.x - bounds.Min.x, bounds.Max.y - bounds.Min.y, bounds.Max.z - bounds.Min.z);
            double maxDim = Math.Max(ext.x, Math.Max(ext.y, ext.z));
            if (maxDim <= 0.0 || !IsFinite(maxDim))
                return Fail(ConvexDecompositionStatus.InvalidInput, "degenerate mesh extent");

            int frameExp = BinaryExponent(maxDim);
            DMesh3 workMesh = ToWorkingFrame(Mesh, center, frameExp);
            foreach (int vid in UsedVertexIdsSorted(workMesh)) {
                if (!IsFinite(workMesh.GetVertex(vid)))
                    return Fail(ConvexDecompositionStatus.InvalidInput, "working frame overflowed double range");
            }
            if (!uncenteredFrame && center != Vector3d.Zero)
                lastCenteredWorkMesh = workMesh;

            InputVolume = SignedVolume(Mesh);
            double inputVolWork = SignedVolume(workMesh);
            if (inputVolWork <= 0.0)
                return Fail(ConvexDecompositionStatus.NotCleanInput, "input mesh has non-positive signed volume");

            // Compute root convex hull & rotation-invariant diameter scale (decision 2A).
            var rootHull = new ConvexHull3(workMesh) { BuildMesh = true, MergeCoplanarFaces = true };
            if (!rootHull.Compute() || rootHull.Result == null)
                return Fail(ConvexDecompositionStatus.InvalidInput, "failed to compute root convex hull: " + rootHull.Error);

            double rootDiamWork = ComputeHullDiameter(rootHull.HullVertices);
            if (rootDiamWork <= 0.0 || !IsFinite(rootDiamWork))
                return Fail(ConvexDecompositionStatus.InvalidInput, "degenerate root convex hull diameter");

            searchScale = rootDiamWork;
            ReferenceScale = ExactPoint3.ScaleB(rootDiamWork, frameExp);
            double tauWork = AbsoluteConcavityThreshold > 0.0
                ? ExactPoint3.ScaleB(AbsoluteConcavityThreshold, -frameExp)
                : ConcavityThreshold * rootDiamWork;
            if (!IsFinite(tauWork) || tauWork < 0.0)
                return Fail(ConvexDecompositionStatus.InvalidInput, "invalid effective concavity threshold");

            // Split input into cavity-aware solid components.
            var initialSolids = SplitCavityAwareSolids(workMesh);
            if (initialSolids.Count == 0)
                return Fail(ConvexDecompositionStatus.NotCleanInput, "no positive-volume solid components found");

            passengerMargin = PassengerMarginShare * tauWork;
            if (!withoutPassengers && initialSolids.Count > 1)
                initialSolids = AttachPassengersFull(initialSolids, passengerMargin, out inputPassengerCount);
            usePassengers = inputPassengerCount > 0;

            if (rep != null) {
                rep.CompleteStage(validateStage, 2);
                if (IsCancelled())
                    return Fail(ConvexDecompositionStatus.Cancelled, "cancelled");
            }

            // Compute per-piece deterministic PCA frame (matches global PCA at root and adapts to local orientation on children).
            var leaves = new List<WorkingPiece>();
            var queue = new List<(DMesh3 Mesh, int Depth, double EstConc, string CanonKey, int Body)>();
            for (int i = 0; i < initialSolids.Count; ++i)
                queue.Add((initialSolids[i], 0, double.PositiveInfinity, CanonicalMeshKey(initialSolids[i]), i));

            // MaxHulls limits the output. Merging takes back many splits, so the split may first make up to twice as many pieces;
            // if that fails or the merged result still has too many, the run continues from where it reached MaxHulls, without splitting further.
            var run = new SplitRun { Leaves = leaves, Queue = queue, PieceLimit = MaxHulls, MayExtend = MergeHulls };
            bool done = SplitResolveMerge(run, tauWork, rootDiamWork);
            if (!done && (run.AtLimit == null || Status == ConvexDecompositionStatus.Cancelled))
                return false;
            int live = 0;
            foreach (WorkingPiece wp in run.Leaves)
                if (wp.Alive) live++;
            if (run.AtLimit != null && (!done || run.BudgetHit || run.OverlapBudgetHit || live > MaxHulls)) {
                SplitRun atLimit = run.AtLimit;
                atLimit.SearchMs = run.SearchMs;
                atLimit.CutMs = run.CutMs;
                atLimit.CertifyMs = run.CertifyMs;
                atLimit.ExactCutAttempts = run.ExactCutAttempts;
                // Only the overlap step needed too many pieces: if the run at the limit fails too, try that step again with cuts at the pieces' own concave edges.
                SplitRun second = null;
                if (atLimit.Queue.Count == 0) {
                    second = atLimit.Clone();
                    second.PieceLimit = run.PieceLimit;
                    second.Leaves = atLimit.Leaves.ConvertAll(wp => wp.Clone());
                    second.Queue = new List<(DMesh3 Mesh, int Depth, double EstConc, string CanonKey, int Body)>();
                    second.CutAtOwnEdges = true;
                }
                run = atLimit;
                bool atLimitDone = SplitResolveMerge(run, tauWork, rootDiamWork);
                if (!atLimitDone && (second == null || Status == ConvexDecompositionStatus.Cancelled))
                    return false;
                if (second != null && (!atLimitDone || run.BudgetHit || run.OverlapBudgetHit)) {
                    second.ExactCutAttempts = run.ExactCutAttempts;
                    // (the check of the budget flags is a safeguard: no input is known where a run with one of them ends within MaxHulls)
                    if (SplitResolveMerge(second, tauWork, rootDiamWork) && !second.BudgetHit && !second.OverlapBudgetHit
                        && second.Leaves.FindAll(wp => wp.Alive).Count <= MaxHulls)
                        run = second;
                    else if (Status == ConvexDecompositionStatus.Cancelled || !atLimitDone)
                        return false;
                    else
                        run.ExactCutAttempts = second.ExactCutAttempts;
                }
            }
            leaves = run.Leaves;
            bool budgetHit = run.BudgetHit;
            bool overlapBudgetHit = run.OverlapBudgetHit;

            // Collect surviving leaves deterministically.
            var finalLeaves = new List<WorkingPiece>();
            for (int i = 0; i < leaves.Count; ++i) {
                if (leaves[i].Alive)
                    finalLeaves.Add(leaves[i]);
            }

            // Deterministic canonical ordering of output pieces by hull centroid key.
            finalLeaves.Sort((x, y) => {
                Vector3d cx = x.Bounds.Center;
                Vector3d cy = y.Bounds.Center;
                int c = cx.x.CompareTo(cy.x);
                if (c != 0) return c;
                c = cx.y.CompareTo(cy.y);
                if (c != 0) return c;
                return cx.z.CompareTo(cy.z);
            });

            // Transform outputs back to caller frame, build hulls directly in caller frame (no +center drift),
            // apply optional outward-conservative vertex cap in caller frame, and verify cleanliness & convexity.
            var outPieces = new List<ConvexDecompositionPiece>(finalLeaves.Count);
            var outHulls = new DMesh3[finalLeaves.Count];
            var outHullObjs = new ConvexHull3[finalLeaves.Count];
            var outParts = EmitParts ? new DMesh3[finalLeaves.Count] : new DMesh3[0];
            bool allPartsClean = true;
            bool allHullsValid = true;
            bool simplifiedAny = false;
            bool simplifyConcavityExceeded = false;
            int maxHullVertsObserved = 0;
            double maxConcWork = 0.0;
            double sumPartVol = 0.0;
            double sumHullVol = 0.0;
            double tauWorld = ExactPoint3.ScaleB(tauWork, frameExp);
            var swSimp = new Stopwatch();

            string finalizeStage = rep != null ? ProgressStageName("finalize") : null;
            if (rep != null) {
                rep.BeginStage(finalizeStage, finalLeaves.Count);
                if (IsCancelled())
                    return Fail(ConvexDecompositionStatus.Cancelled, "cancelled");
            }

            for (int i = 0; i < finalLeaves.Count; ++i) {
                if (IsCancelled())
                    return Fail(ConvexDecompositionStatus.Cancelled, "cancelled");
                WorkingPiece wp = finalLeaves[i];
                DMesh3 partOut = FromWorkingFrame(wp.Part, center, frameExp);
                if (CallerPartTestHook != null)
                    partOut = CallerPartTestHook(partOut);
                bool ranCallerRepair = false;
                bool partClean = string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(partOut, checkSelfIntersections: true));
                if (!partClean) {
                    partClean = TryRepairCallerFramePart(ref partOut);
                    ranCallerRepair = true;
                }

                bool partRepairFailed = ranCallerRepair && !partClean;
                if (partRepairFailed || (EmitParts && !partClean))
                    allPartsClean = false;

                var callerHull = new ConvexHull3(partOut) { BuildMesh = true, MergeCoplanarFaces = true };
                if (!callerHull.Compute() || callerHull.Result == null)
                    return Fail(ConvexDecompositionStatus.CutFailed, "failed to compute caller-frame convex hull: " + callerHull.Error);

                double concWork = wp.Concavity;
                if (LeafConcavityTestHook != null)
                    concWork = LeafConcavityTestHook(concWork);
                double hbLowWorld = ExactPoint3.ScaleB(wp.HbLow, frameExp);
                double hbHighWorld = double.IsNaN(wp.HbHigh) ? double.NaN : ExactPoint3.ScaleB(wp.HbHigh, frameExp);
                double rvWorld = ExactPoint3.ScaleB(wp.Rv, frameExp);
                double concWorld = ExactPoint3.ScaleB(concWork, frameExp);
                bool certified = wp.Certified && !partRepairFailed;
                double pVolWorld = SignedVolume(partOut);
                bool needRecomputeConcavity = ranCallerRepair && partClean;

                bool simplifiedThis = false;
                if (MaxVerticesPerHull >= 4 && callerHull.HullVertices.Length > MaxVerticesPerHull) {
                    swSimp.Start();
                    ConvexHull3 simp = SimplifyHullOutward(partOut, callerHull, MaxVerticesPerHull);
                    if (simp != callerHull && simp.Result != null) {
                        callerHull = simp;
                        simplifiedAny = true;
                        simplifiedThis = true;
                        needRecomputeConcavity = true;
                    }
                    swSimp.Stop();
                }

                if (needRecomputeConcavity) {
                    if (CertifyConcavity) {
                        bool ok = VerifyConcavityCertified(
                            partOut, callerHull.Result, callerHull.Volume, pVolWorld,
                            VolumeWeight, tauWorld, ReferenceScale,
                            out hbLowWorld, out hbHighWorld, out rvWorld, out concWorld, out bool within, IsCancelled);
                        if (!ok) {
                            if (IsCancelled())
                                return Fail(ConvexDecompositionStatus.Cancelled, "cancelled");
                            return Fail(ConvexDecompositionStatus.CutFailed, "certified concavity verification failed in caller frame");
                        }
                        certified = IsFinite(hbHighWorld) && hbHighWorld < double.MaxValue * 0.5;
                        if (!within) {
                            if (simplifiedThis) simplifyConcavityExceeded = true;
                            else budgetHit = true;
                        }
                    } else {
                        ProbeConcavityResult pr = ComputeProbeConcavity(
                            ProbePiece.FromDMesh(partOut), VolumeWeight, SamplePointCount,
                            computeHb: true, computeDir2: true, hullOverride: callerHull);
                        hbLowWorld = pr.BoundaryHausdorff;
                        hbHighWorld = pr.BoundaryHausdorff;
                        rvWorld = pr.VolumeConcavityRv;
                        concWorld = pr.Concavity;
                        certified = false;
                        if (!IsFinite(concWorld))
                            return Fail(ConvexDecompositionStatus.CutFailed, "probe concavity evaluation failed in caller frame");
                        if (concWorld > tauWorld) {
                            if (simplifiedThis) simplifyConcavityExceeded = true;
                            else budgetHit = true;
                        }
                    }
                    concWork = ExactPoint3.ScaleB(concWorld, -frameExp);
                }

                if (callerHull.HullVertices.Length > maxHullVertsObserved)
                    maxHullVertsObserved = callerHull.HullVertices.Length;

                DMesh3 hullOut = callerHull.Result;
                if (!IsHullConvexAndClean(hullOut))
                    allHullsValid = false;

                double hVolWorld = SignedVolume(hullOut);
                if (IsFinite(concWork) && concWork > maxConcWork) maxConcWork = concWork;
                else if (!IsFinite(concWork)) maxConcWork = double.PositiveInfinity;
                sumPartVol += pVolWorld;
                sumHullVol += hVolWorld;

                outHulls[i] = hullOut;
                outHullObjs[i] = callerHull;
                if (EmitParts) outParts[i] = partOut;
                outPieces.Add(new ConvexDecompositionPiece {
                    Hull = hullOut,
                    Part = EmitParts ? partOut : null,
                    Concavity = concWorld,
                    RelativeConcavity = ReferenceScale > 0.0 ? concWorld / ReferenceScale : 0.0,
                    BoundaryHausdorffLow = hbLowWorld,
                    BoundaryHausdorffHigh = hbHighWorld,
                    VolumeConcavityRv = rvWorld,
                    PartVolume = pVolWorld,
                    HullVolume = hVolWorld,
                    ConcavityCertified = certified,
                    Depth = wp.Depth
                });

                if (rep != null) {
                    rep.ReportUnits(finalizeStage, i + 1, finalLeaves.Count);
                    if (IsCancelled())
                        return Fail(ConvexDecompositionStatus.Cancelled, "cancelled");
                }
            }

            if (rep != null) {
                rep.CompleteStage(finalizeStage, finalLeaves.Count);
                if (IsCancelled())
                    return Fail(ConvexDecompositionStatus.Cancelled, "cancelled");
            }

            if (MaxVerticesPerHull >= 4)
                PhaseMilliseconds["simplify_hulls"] = swSimp.ElapsedMilliseconds;

            bool vertexCapMissed = MaxVerticesPerHull >= 4 && maxHullVertsObserved > MaxVerticesPerHull;
            bool overlapFinal = false;
            double contactTol = 1e-8 * ReferenceScale;
            if (KeepHullsApart && outHullObjs.Length > 1) {
                for (int i = 0; i < outHullObjs.Length && !overlapFinal; ++i) {
                    if (IsCancelled())
                        return Fail(ConvexDecompositionStatus.Cancelled, "cancelled");
                    for (int j = i + 1; j < outHullObjs.Length; ++j) {
                        // (caller frame, not centred: far from the origin the two tests can differ, so the edge loop alone decides here)
                        if (HullsOverlapInterior(outHullObjs[i], outHullObjs[j], contactTol, commonPointShortcut: false)) {
                            overlapFinal = true;
                            break;
                        }
                    }
                }
            }

            // Last, so that no status depends on it: replace a hull that has triangles without area by a slightly larger one without them,
            // unless that one reaches into a neighbour.
            for (int i = 0; i < outHullObjs.Length; ++i) {
                if (IsCancelled())
                    return Fail(ConvexDecompositionStatus.Cancelled, "cancelled");
                ConvexHull3 larger = LeaveOutFlatVertices(outHullObjs[i], frameExp, out double reach);
                if (larger == outHullObjs[i] || !IsHullConvexAndClean(larger.Result))
                    continue;
                bool intoNeighbour = false;
                if (KeepHullsApart && !overlapFinal) {
                    for (int j = 0; j < outHullObjs.Length && !intoNeighbour; ++j)
                        intoNeighbour = j != i && HullsOverlapInterior(j < i ? outHullObjs[j] : larger, j < i ? larger : outHullObjs[j],
                            contactTol, commonPointShortcut: false);
                }
                if (intoNeighbour)
                    continue;
                ConvexDecompositionPiece piece = outPieces[i];
                sumHullVol -= piece.HullVolume;
                piece.HullVolume = SignedVolume(larger.Result);
                sumHullVol += piece.HullVolume;
                // the hull reaches at most that far out of the measured one
                piece.BoundaryHausdorffHigh += reach;
                piece.BoundaryHausdorffLow = Math.Max(0.0, piece.BoundaryHausdorffLow - reach);
                piece.Hull = larger.Result;
                outHulls[i] = larger.Result;
                outHullObjs[i] = larger;
            }
            TotalHullVolume = sumHullVol;

            Pieces = outPieces;
            Hulls = outHulls;
            Parts = outParts;
            MaxConcavity = ExactPoint3.ScaleB(maxConcWork, frameExp);
            TotalPartVolume = sumPartVol;
            AllPartsClean = allPartsClean;
            AllHullsConvexAndClean = allHullsValid;

            Counts["cuts_committed"] = run.CutsCommitted;
            Counts["exact_cut_attempts"] = run.ExactCutAttempts;
            Counts["cut_fallbacks"] = run.CutFallbacks;
            Counts["overlap_splits"] = run.OverlapSplits;
            Counts["merges"] = run.MergeCount;
            Counts["merge_union_attempts"] = run.MergeUnionAttempts;
            Counts["merge_union_cap_hit"] = run.MergeUnionCapHit ? 1L : 0L;
            Counts["convex_early_exits"] = run.ConvexEarlyExits;
            Counts["certified_checks"] = run.CertifiedChecks;
            Counts["hull_count"] = outPieces.Count;
            Counts["input_passengers"] = inputPassengerCount;

            if (!allHullsValid || !allPartsClean) {
                callerFrameFailed = true;
                return Fail(ConvexDecompositionStatus.CutFailed, "output failed cleanliness or convexity verification in caller frame");
            }

            overlapBlamed = overlapFinal || overlapBudgetHit;

            if (overlapFinal) {
                if (overlapBudgetHit || budgetHit) {
                    Status = ConvexDecompositionStatus.BudgetExceeded;
                    Error = $"could not eliminate interior hull overlap within MaxHulls ({MaxHulls}) or MaxDepth ({MaxDepth}) with PreventHullOverlap enabled";
                    return false;
                }
                Status = ConvexDecompositionStatus.CutFailed;
                Error = simplifiedAny
                    ? "outward hull simplification (MaxVerticesPerHull) introduced interior hull overlap with PreventHullOverlap enabled"
                    : "could not eliminate interior hull overlap with PreventHullOverlap enabled";
                return false;
            }

            if (budgetHit || overlapBudgetHit || outPieces.Count > MaxHulls || vertexCapMissed || simplifyConcavityExceeded
                || !IsFinite(maxConcWork) || maxConcWork > tauWork) {
                Status = ConvexDecompositionStatus.BudgetExceeded;
                if (vertexCapMissed)
                    Error = $"could not satisfy MaxVerticesPerHull ({MaxVerticesPerHull}); largest hull has {maxHullVertsObserved} vertices";
                else if (simplifyConcavityExceeded)
                    Error = $"outward hull simplification (MaxVerticesPerHull={MaxVerticesPerHull}) raised MaxConcavity to {MaxConcavity:G6} (threshold = {tauWorld:G6})";
                else
                    Error = $"reached MaxHulls ({MaxHulls}) or MaxDepth ({MaxDepth}) with MaxConcavity = {MaxConcavity:G6} (threshold = {tauWorld:G6})";
                return false;
            }

            Status = ConvexDecompositionStatus.Success;
            return true;
        }

        // One pass of splitting, overlap removal and merging, with its counters.
        sealed class SplitRun
        {
            public List<WorkingPiece> Leaves;
            public List<(DMesh3 Mesh, int Depth, double EstConc, string CanonKey, int Body)> Queue;
            // most pieces while splitting; MayExtend: may go to twice MaxHulls, which stores the state at MaxHulls in AtLimit
            public int PieceLimit;
            public bool MayExtend;
            public bool CutAtOwnEdges;   // the overlap step also cuts a piece at its own concave edges (second attempt)
            public SplitRun AtLimit;
            public bool BudgetHit, OverlapBudgetHit, MergeUnionCapHit;
            public long SearchMs, CutMs, CertifyMs, CutsCommitted, CutFallbacks, ExactCutAttempts, ConvexEarlyExits, CertifiedChecks, OverlapSplits, MergeCount;
            public int MergeUnionAttempts;
            public SplitRun Clone() => (SplitRun)MemberwiseClone();
        }

        // The piece limit of the run when `current` is about to be split into `parts` pieces; the first time MaxHulls is not enough, the
        // state is stored and the limit doubled.
        int LimitFor(SplitRun run, (DMesh3 Mesh, int Depth, double EstConc, string CanonKey, int Body) current, int parts)
        {
            if (run.MayExtend && run.Leaves.Count + run.Queue.Count + parts > MaxHulls) {
                ExtendLimit(run, new List<(DMesh3 Mesh, int Depth, double EstConc, string CanonKey, int Body)>(run.Queue) { current });
            }
            return run.PieceLimit;
        }

        void ExtendLimit(SplitRun run, List<(DMesh3 Mesh, int Depth, double EstConc, string CanonKey, int Body)> queue)
        {
            run.MayExtend = false;
            run.PieceLimit = (int)Math.Min(2L * MaxHulls, int.MaxValue);
            var atLimit = run.Clone();
            atLimit.PieceLimit = MaxHulls;
            atLimit.Leaves = run.Leaves.ConvertAll(wp => wp.Clone());
            atLimit.Queue = queue;
            run.AtLimit = atLimit;
        }

        // Splits the queued pieces until each is within the threshold or a budget stops it, removes hull overlaps and merges.
        // False: failed or cancelled (Status is set).
        bool SplitResolveMerge(SplitRun run, double tauWork, double rootDiamWork)
        {
            while (true) {
                if (!SplitResolveMergeOnce(run, tauWork, rootDiamWork))
                    return false;
                if (run.BudgetHit || run.OverlapBudgetHit)
                    return true;
                // A cut that only removes an overlap can leave a piece above the threshold: split it further. (Each round cuts every such piece
                // deeper, or hits a budget; a result within the threshold never gets here a second time.)
                List<WorkingPiece> above = run.Leaves.FindAll(wp => wp.Alive && !(wp.Concavity <= tauWork));
                if (above.Count == 0)
                    return true;
                run.Leaves.RemoveAll(wp => !wp.Alive || !(wp.Concavity <= tauWork));
                foreach (WorkingPiece wp in above)
                    run.Queue.Add((wp.Part, wp.Depth, wp.Concavity, CanonicalMeshKey(wp.Part), wp.Body));
            }
        }

        bool SplitResolveMergeOnce(SplitRun run, double tauWork, double rootDiamWork)
        {
            List<WorkingPiece> leaves = run.Leaves;
            var queue = run.Queue;
            StageProgressReporter rep = activeProgress;
            string splitStage = rep != null ? ProgressStageName("split") : null;
            if (rep != null && queue.Count > 0) {
                rep.BeginStage(splitStage, 0);
                if (IsCancelled())
                    return Fail(ConvexDecompositionStatus.Cancelled, "cancelled");
            }

            try {
                while (queue.Count > 0) {
                    if (IsCancelled())
                        return Fail(ConvexDecompositionStatus.Cancelled, "cancelled");
                    if (rep != null) {
                        int count = Interlocked.Increment(ref splitProgressCount);
                        rep.ReportIndeterminate(splitStage, count);
                        if (IsCancelled())
                            return Fail(ConvexDecompositionStatus.Cancelled, "cancelled");
                    }

                    // Deterministic pop: highest estimated concavity first, tie-break by Depth then canonical mesh key.
                    int bestQi = 0;
                    for (int i = 1; i < queue.Count; ++i) {
                        var a = queue[i];
                        var b = queue[bestQi];
                        int c = a.EstConc.CompareTo(b.EstConc);
                        if (c > 0 || (c == 0 && (a.Depth < b.Depth || (a.Depth == b.Depth && string.CompareOrdinal(a.CanonKey, b.CanonKey) < 0))))
                            bestQi = i;
                    }
                    var cur = queue[bestQi];
                    queue.RemoveAt(bestQi);

                    DMesh3 pieceMesh = cur.Mesh;
                    int depth = cur.Depth;
                    double partVol = SignedVolume(pieceMesh);
                    if (partVol <= 0.0)
                        return Fail(ConvexDecompositionStatus.CutFailed, $"encountered non-positive piece volume ({partVol:G6})");

                    // Early exit: strictly convex piece => concavity 0, certified leaf.
                    if (ConvexHull3.IsClosedMeshConvex(pieceMesh)) {
                        var ch = new ConvexHull3(pieceMesh) { BuildMesh = true, MergeCoplanarFaces = true };
                        if (ch.Compute() && ch.Result != null) {
                            run.ConvexEarlyExits++;
                            leaves.Add(new WorkingPiece {
                                Part = pieceMesh,
                                HullObj = ch,
                                HullMesh = ch.Result,
                                PartVolume = partVol,
                                HullVolume = ch.Volume,
                                Concavity = 0.0,
                                HbLow = 0.0,
                                HbHigh = 0.0,
                                Rv = 0.0,
                                Certified = true,
                                Depth = depth,
                                Body = cur.Body,
                                Bounds = PointsBounds(ch.HullVertices)
                            });
                            continue;
                        }
                    }

                    // Compute piece convex hull & Tier-1 probe concavity (reusing pieceHull and pruning at tauWork).
                    var pieceHull = new ConvexHull3(pieceMesh) { BuildMesh = true, MergeCoplanarFaces = true };
                    if (!pieceHull.Compute() || pieceHull.Result == null)
                        return Fail(ConvexDecompositionStatus.CutFailed, "failed to compute convex hull of piece: " + pieceHull.Error);

                    ProbePiece probe = ProbePiece.FromDMesh(pieceMesh);
                    ProbeConcavityResult pr = ComputeProbeConcavity(
                        probe, VolumeWeight, SamplePointCount,
                        computeHb: true, computeDir2: !CertifyConcavity,
                        hullOverride: pieceHull, maxCutoff: tauWork);
                    double hbLow = pr.BoundaryHausdorff;
                    double hbHigh = pr.BoundaryHausdorff;
                    double rv = pr.VolumeConcavityRv;
                    double conc = pr.Concavity;
                    bool certified = false;
                    bool acceptLeaf = conc <= tauWork;

                    if (acceptLeaf && CertifyConcavity) {
                        var swC = Stopwatch.StartNew();
                        run.CertifiedChecks++;
                        bool ok = VerifyConcavityCertified(
                            pieceMesh, pieceHull.Result, pieceHull.Volume, partVol,
                            VolumeWeight, tauWork, rootDiamWork,
                            out hbLow, out hbHigh, out rv, out conc, out bool within, IsCancelled);
                        swC.Stop();
                        run.CertifyMs += swC.ElapsedMilliseconds;
                        if (!ok && IsCancelled())
                            return Fail(ConvexDecompositionStatus.Cancelled, "cancelled");
                        if (ok) {
                            certified = IsFinite(hbHigh) && hbHigh < double.MaxValue * 0.5;
                            acceptLeaf = within;
                        } else {
                            acceptLeaf = false;
                        }
                    }

                    if (acceptLeaf) {
                        leaves.Add(new WorkingPiece {
                            Part = pieceMesh,
                            HullObj = pieceHull,
                            HullMesh = pieceHull.Result,
                            PartVolume = partVol,
                            HullVolume = pieceHull.Volume,
                            Concavity = conc,
                            HbLow = hbLow,
                            HbHigh = hbHigh,
                            Rv = rv,
                            Certified = certified,
                            Depth = depth,
                            Body = cur.Body,
                            Bounds = PointsBounds(pieceHull.HullVertices)
                        });
                        continue;
                    }

                    // Check budgets BEFORE splitting further: never silently return Success when capped!
                    if (leaves.Count + queue.Count + 1 >= LimitFor(run, cur, 2) || depth >= MaxDepth) {
                        run.BudgetHit = true;
                        if (!certified) {
                            ProbeConcavityResult fullPr = ComputeProbeConcavity(
                                probe, VolumeWeight, SamplePointCount,
                                computeHb: true, computeDir2: true, hullOverride: pieceHull);
                            hbLow = fullPr.BoundaryHausdorff;
                            hbHigh = fullPr.BoundaryHausdorff;
                            rv = fullPr.VolumeConcavityRv;
                            conc = fullPr.Concavity;
                        }
                        leaves.Add(new WorkingPiece {
                            Part = pieceMesh,
                            HullObj = pieceHull,
                            HullMesh = pieceHull.Result,
                            PartVolume = partVol,
                            HullVolume = pieceHull.Volume,
                            Concavity = conc,
                            HbLow = hbLow,
                            HbHigh = hbHigh,
                            Rv = rv,
                            Certified = certified && IsFinite(hbHigh) && hbHigh < double.MaxValue * 0.5,
                            Depth = depth,
                            Body = cur.Body,
                            Bounds = PointsBounds(pieceHull.HullVertices)
                        });
                        continue;
                    }

                    // Compute canonical cutting-plane frame (decision 3A).
                    Vector3d a0, a1, a2;
                    if (PlaneSearchMode == ConvexPlaneSearchMode.WorldAxes) {
                        a0 = Vector3d.AxisX; a1 = Vector3d.AxisY; a2 = Vector3d.AxisZ;
                    } else {
                        PcaFrameResult pca = ComputeDeterministicPcaFrame(pieceMesh, pieceHull.HullVertices);
                        a0 = pca.Axis0; a1 = pca.Axis1; a2 = pca.Axis2;
                    }

                    var swS = Stopwatch.StartNew();
                    var ranked = SearchRankedPlanes(pieceMesh, probe, conc, a0, a1, a2, tauWork, rootDiamWork, depth, out bool searchCancel);
                    swS.Stop();
                    run.SearchMs += swS.ElapsedMilliseconds;
                    if (searchCancel || IsCancelled())
                        return Fail(ConvexDecompositionStatus.Cancelled, "cancelled");
                    if (RankedPlanesTestHook != null)
                        ranked = RankedPlanesTestHook(ranked);
                    if (ranked.Count == 0)
                        return Fail(ConvexDecompositionStatus.CutFailed, "no valid cutting plane found for non-convex piece");

                    // Tier-2 exact committed cut with deterministic offset nudges & runner-up fallback.
                    var swCut = Stopwatch.StartNew();
                    bool cutOk = TryCommitExactCut(
                        pieceMesh, ranked, VolumeWeight,
                        out List<DMesh3> negComps, out List<DMesh3> posComps,
                        out int fallbackIdx, out string cutErr, ref run.ExactCutAttempts, cutPastFilms,
                        usePassengers, passengerMargin);
                    swCut.Stop();
                    run.CutMs += swCut.ElapsedMilliseconds;
                    if (!cutOk)
                        return Fail(ConvexDecompositionStatus.CutFailed, "exact cut failed on all candidate planes: " + cutErr);

                    // If a cut with passengers freed so many parts that the piece limit would end the run, try up to 8 next ranked planes.
                    if (usePassengers) {
                        int maxTotal = run.MayExtend ? (int)Math.Min(2L * MaxHulls, int.MaxValue) : run.PieceLimit;
                        int nextStart = fallbackIdx + 1;
                        for (int retry = 0;
                             retry < 8 && leaves.Count + queue.Count + negComps.Count + posComps.Count > maxTotal && nextStart < ranked.Count;
                             ++retry) {
                            if (IsCancelled())
                                return Fail(ConvexDecompositionStatus.Cancelled, "cancelled");
                            var rest = ranked.GetRange(nextStart, ranked.Count - nextStart);
                            var swRetry = Stopwatch.StartNew();
                            bool ok2 = TryCommitExactCut(
                                pieceMesh, rest, VolumeWeight,
                                out List<DMesh3> nc2, out List<DMesh3> pc2,
                                out int idx2, out _, ref run.ExactCutAttempts, cutPastFilms,
                                usePassengers, passengerMargin);
                            swRetry.Stop();
                            run.CutMs += swRetry.ElapsedMilliseconds;
                            if (!ok2)
                                break;
                            nextStart += idx2 + 1;
                            if (leaves.Count + queue.Count + nc2.Count + pc2.Count <= maxTotal) {
                                negComps = nc2;
                                posComps = pc2;
                                fallbackIdx = nextStart - 1;
                                break;
                            }
                        }
                    }
                    filmsCut |= LeavesFilm(pieceMesh, negComps, posComps);

                    // Multi-component splits can emit >= 3 pieces from one cut; never exceed the limit silently (F4).
                    if (leaves.Count + queue.Count + negComps.Count + posComps.Count > LimitFor(run, cur, negComps.Count + posComps.Count)) {
                        run.BudgetHit = true;
                        if (!certified) {
                            ProbeConcavityResult fullPr = ComputeProbeConcavity(
                                probe, VolumeWeight, SamplePointCount,
                                computeHb: true, computeDir2: true, hullOverride: pieceHull);
                            hbLow = fullPr.BoundaryHausdorff;
                            hbHigh = fullPr.BoundaryHausdorff;
                            rv = fullPr.VolumeConcavityRv;
                            conc = fullPr.Concavity;
                        }
                        leaves.Add(new WorkingPiece {
                            Part = pieceMesh,
                            HullObj = pieceHull,
                            HullMesh = pieceHull.Result,
                            PartVolume = partVol,
                            HullVolume = pieceHull.Volume,
                            Concavity = conc,
                            HbLow = hbLow,
                            HbHigh = hbHigh,
                            Rv = rv,
                            Certified = certified && IsFinite(hbHigh) && hbHigh < double.MaxValue * 0.5,
                            Depth = depth,
                            Body = cur.Body,
                            Bounds = PointsBounds(pieceHull.HullVertices)
                        });
                        continue;
                    }

                    run.CutsCommitted++;
                    if (fallbackIdx > 0)
                        run.CutFallbacks++;

                    for (int i = 0; i < negComps.Count; ++i)
                        queue.Add((negComps[i], depth + 1, conc, CanonicalMeshKey(negComps[i]), cur.Body));
                    for (int i = 0; i < posComps.Count; ++i)
                        queue.Add((posComps[i], depth + 1, conc, CanonicalMeshKey(posComps[i]), cur.Body));
                }
            } finally {
                PhaseMilliseconds["search"] = run.SearchMs;
                PhaseMilliseconds["cut"] = run.CutMs;
                PhaseMilliseconds["certify"] = run.CertifyMs;
            }

            // Enforce PreventHullOverlap across sibling leaves produced during splitting (e.g., enclosing components).
            if (KeepHullsApart && !run.BudgetHit && leaves.Count > 1) {
                if (run.MayExtend)
                    ExtendLimit(run, new List<(DMesh3 Mesh, int Depth, double EstConc, string CanonKey, int Body)>());
                var swOv = Stopwatch.StartNew();
                ResolveHullOverlaps(leaves, run.PieceLimit, run.CutAtOwnEdges, tauWork, rootDiamWork, out run.OverlapBudgetHit, out bool overlapCancel, out long overlapSplits, ref run.ExactCutAttempts);
                run.OverlapSplits += overlapSplits;
                swOv.Stop();
                PhaseMilliseconds["resolve_overlaps"] = swOv.ElapsedMilliseconds;
                if (overlapCancel || IsCancelled())
                    return Fail(ConvexDecompositionStatus.Cancelled, "cancelled");
            }

            // Post-processing greedy merge pass.
            if (MergeHulls && leaves.Count > 1) {
                var swM = Stopwatch.StartNew();
                run.MergeCount += MergePass(leaves, tauWork, rootDiamWork, out bool mergeCancel, out int unionAttempts, out bool unionCapHit);
                run.MergeUnionAttempts += unionAttempts;
                run.MergeUnionCapHit |= unionCapHit;
                swM.Stop();
                PhaseMilliseconds["merge"] = swM.ElapsedMilliseconds;
                if (mergeCancel || IsCancelled())
                    return Fail(ConvexDecompositionStatus.Cancelled, "cancelled");
            }

            // Merging two pieces also removes their overlap, so a budget that ended the overlap step may not matter any more.
            if (run.OverlapBudgetHit)
                run.OverlapBudgetHit = FindOverlap(leaves, 1e-9 * rootDiamWork, out _, out _);
            return true;
        }

        bool ValidateOptions(out string error)
        {
            error = null;
            if (!IsFinite(ConcavityThreshold) || ConcavityThreshold < 0.0) {
                error = "ConcavityThreshold must be finite and >= 0";
                return false;
            }
            if (!IsFinite(AbsoluteConcavityThreshold) || AbsoluteConcavityThreshold < 0.0) {
                error = "AbsoluteConcavityThreshold must be finite and >= 0";
                return false;
            }
            if (!IsFinite(VolumeWeight) || VolumeWeight < 0.0) {
                error = "VolumeWeight must be finite and >= 0";
                return false;
            }
            if (MaxHulls < 1) {
                error = "MaxHulls must be >= 1";
                return false;
            }
            if (MaxDepth < 0) {
                error = "MaxDepth must be >= 0";
                return false;
            }
            if (MaxVerticesPerHull != 0 && MaxVerticesPerHull < 4) {
                error = "MaxVerticesPerHull must be 0 (unlimited) or >= 4";
                return false;
            }
            if (CandidatePlanesPerAxis < 2) {
                error = "CandidatePlanesPerAxis must be >= 2";
                return false;
            }
            if (MctsIterations < 0 || MctsMaxDepth < 1 || RefinementIterations < 0 || SamplePointCount < 0) {
                error = "search iteration and sample counts must be valid non-negative integers (MctsMaxDepth >= 1)";
                return false;
            }
            if (MaxThreads < 0) {
                error = "MaxThreads must be >= 0";
                return false;
            }
            return true;
        }
    }
}
