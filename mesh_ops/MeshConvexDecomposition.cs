// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;
using g3;

namespace gs
{
    /// <summary>Execution status of <see cref="MeshConvexDecomposition.Compute()"/>.</summary>
    public enum ConvexDecompositionStatus
    {
        /// <summary><see cref="MeshConvexDecomposition.Compute()"/> has not been called yet.</summary>
        NotComputed = 0,
        /// <summary>All output pieces satisfy the concavity threshold, with clean watertight parts and closed convex hulls. A hull can contain triangles without area (<see cref="MeshConvexDecomposition.AllHullsConvexAndClean"/> allows them): the exact hull keeps every vertex that is outside of the others, by however little.</summary>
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
        /// <summary>Closed, outward-oriented, convex bounding hull mesh (in caller coordinates); nearly coplanar vertices can give triangles without area.</summary>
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

        /// <summary>Volumetric concavity surrogate <c>R_v = cbrt(3 * (Vol(Hull) - Vol(Part)) / (4 * π))</c> in caller world units.</summary>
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
    /// Approximate convex decomposition (ACD) for physics and collision (issue #3084).
    /// Decomposes a clean, closed, consistently oriented, self-intersection-free solid mesh into strictly convex
    /// bounding hulls and matching watertight, clean solid cut parts using:
    /// <list type="bullet">
    /// <item>a centered exact power-of-two working frame for <c>2^k</c> bit-identity and UTM precision,</item>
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
        /// (or <see cref="ConvexDecompositionStatus.BudgetExceeded"/> if budget caps stopped resolution) with best-effort <see cref="Pieces"/> still populated.
        /// </summary>
        public bool PreventHullOverlap { get; set; } = true;

        /// <summary>When <c>true</c> (default), populate <see cref="ConvexDecompositionPiece.Part"/> and <see cref="Parts"/> with clean watertight solid cut parts.</summary>
        public bool EmitParts { get; set; } = true;

        /// <summary>Maximum worker threads (<c>0</c> = automatic parallel, <c>1</c> = strictly serial; results are bit-identical).</summary>
        public int MaxThreads { get; set; } = 0;

        /// <summary>Optional cooperative cancellation token.</summary>
        public CancellationToken Cancellation { get; set; } = default(CancellationToken);

        /// <summary>Optional cooperative cancellation predicate.</summary>
        public Func<bool> CancelF { get; set; }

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
            cutPastFilms = filmsCut = false;
            if (Decompose())
                return true;
            if (Status != ConvexDecompositionStatus.CutFailed || !filmsCut)
                return false;
            // The cuts left films, whose rounded hulls may be what overlaps: once more with cuts past them. That can also cost hulls, so it is not the default.
            var first = (MeshConvexDecomposition)MemberwiseClone();
            cutPastFilms = true;
            bool ok = Decompose();
            var times = new Dictionary<string, long>(PhaseMilliseconds);
            foreach (var phase in first.PhaseMilliseconds)
                times[phase.Key] = phase.Value + (times.TryGetValue(phase.Key, out long ms) ? ms : 0);
            if (!ok && Status != ConvexDecompositionStatus.Cancelled)
                CopyResult(first);
            PhaseMilliseconds = times;
            return ok;
        }

        // cutPastFilms: this run cuts past films (see TryCommitExactCutAnyCrossing); filmsCut: a cut of this run left a film.
        bool cutPastFilms, filmsCut;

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
        }

        bool Decompose()
        {
            ResetState();
            var swTotal = Stopwatch.StartNew();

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

            // Decision 4B: strict clean-solid-only precondition (no silent auto-repair).
            var sw = Stopwatch.StartNew();
            string cleanReason = MeshRobustRepair.NotCleanReason(Mesh, checkSelfIntersections: true);
            sw.Stop();
            PhaseMilliseconds["validate_input"] = sw.ElapsedMilliseconds;
            if (!string.IsNullOrEmpty(cleanReason))
                return Fail(ConvexDecompositionStatus.NotCleanInput, "input mesh is not a clean closed solid: " + cleanReason);

            // Build exact centered power-of-two working frame over triangle-referenced vertices only.
            AxisAlignedBox3d bounds = UsedBounds(Mesh);
            if (bounds.Max.x < bounds.Min.x || !IsFinite(bounds.Min) || !IsFinite(bounds.Max))
                return Fail(ConvexDecompositionStatus.InvalidInput, "invalid mesh bounds");

            Vector3d center = new Vector3d(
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

            for (int i = 0; i < finalLeaves.Count; ++i) {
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
            }

            if (MaxVerticesPerHull >= 4)
                PhaseMilliseconds["simplify_hulls"] = swSimp.ElapsedMilliseconds;

            bool vertexCapMissed = MaxVerticesPerHull >= 4 && maxHullVertsObserved > MaxVerticesPerHull;
            bool overlapFinal = false;
            if (PreventHullOverlap && outHullObjs.Length > 1) {
                double contactTol = 1e-8 * ReferenceScale;
                for (int i = 0; i < outHullObjs.Length && !overlapFinal; ++i) {
                    for (int j = i + 1; j < outHullObjs.Length; ++j) {
                        // (caller frame, not centred: far from the origin the two tests can differ, so the edge loop alone decides here)
                        if (HullsOverlapInterior(outHullObjs[i], outHullObjs[j], contactTol, commonPointShortcut: false)) {
                            overlapFinal = true;
                            break;
                        }
                    }
                }
            }

            Pieces = outPieces;
            Hulls = outHulls;
            Parts = outParts;
            MaxConcavity = ExactPoint3.ScaleB(maxConcWork, frameExp);
            TotalPartVolume = sumPartVol;
            TotalHullVolume = sumHullVol;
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

            swTotal.Stop();
            PhaseMilliseconds["total"] = swTotal.ElapsedMilliseconds;

            if (!allHullsValid || !allPartsClean)
                return Fail(ConvexDecompositionStatus.CutFailed, "output failed cleanliness or convexity verification in caller frame");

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

            try {
                while (queue.Count > 0) {
                    if (IsCancelled())
                        return Fail(ConvexDecompositionStatus.Cancelled, "cancelled");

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
                        out int fallbackIdx, out string cutErr, ref run.ExactCutAttempts, cutPastFilms);
                    filmsCut |= cutOk && LeavesFilm(pieceMesh, negComps, posComps);
                    swCut.Stop();
                    run.CutMs += swCut.ElapsedMilliseconds;
                    if (!cutOk)
                        return Fail(ConvexDecompositionStatus.CutFailed, "exact cut failed on all candidate planes: " + cutErr);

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
            if (PreventHullOverlap && !run.BudgetHit && leaves.Count > 1) {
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

        // The first pair of live pieces whose hulls overlap.
        static bool FindOverlap(List<WorkingPiece> leaves, double contactTol, out int first, out int second)
        {
            for (int i = 0; i < leaves.Count; ++i) {
                if (!leaves[i].Alive) continue;
                for (int j = i + 1; j < leaves.Count; ++j) {
                    if (leaves[j].Alive && HullsOverlapInterior(leaves[i].HullObj, leaves[j].HullObj, contactTol)) {
                        first = i;
                        second = j;
                        return true;
                    }
                }
            }
            first = second = -1;
            return false;
        }

        // Stage 1: exact-style touch/degenerate repair with zero ULP rounding drift.
        // Stage 2: fallback ULP rounding on a fresh copy, accepting only if clean and volume-preserving (<= 1e-4).
        // MeshRoundingRepair.MaxDisplacement and DegenerateArea are dimensionless relative factors.
        internal static bool TryRepairCallerFramePart(ref DMesh3 partOut)
        {
            DMesh3 stage1 = new DMesh3(partOut);
            var repair1 = new MeshRoundingRepair(stage1) {
                SharedPositionsTouch = true,
                UlpFactor = 0,
                AbsoluteTolerance = 0,
                MaxDisplacement = 1e-5,
                DegenerateArea = 1e-12
            };
            repair1.Apply();
            bool s1Clean = string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(stage1, checkSelfIntersections: true));
            if (s1Clean) {
                partOut = stage1;
                return true;
            }

            double volBefore = SignedVolume(partOut);
            DMesh3 stage2 = new DMesh3(partOut);
            var repair2 = new MeshRoundingRepair(stage2) {
                SharedPositionsTouch = true,
                UlpFactor = 256,
                MaxDisplacement = 1e-5,
                DegenerateArea = 1e-12
            };
            repair2.Apply();
            bool s2Clean = string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(stage2, checkSelfIntersections: true));
            double volAfter = s2Clean ? SignedVolume(stage2) : 0.0;
            if (s2Clean && volBefore > 0.0 && Math.Abs(volAfter - volBefore) / volBefore <= 1e-4) {
                partOut = stage2;
                return true;
            }

            partOut = stage1;
            return false;
        }

        // Deterministically split non-convex leaves whose hulls overlap a sibling hull's interior
        // (e.g., an enclosing C-bracket whose hull swallows a disjoint convex post).
        void ResolveHullOverlaps(
            List<WorkingPiece> leaves,
            int pieceLimit,
            bool cutAtOwnEdges,
            double tauWork,
            double rootDiamWork,
            out bool overlapBudgetHit,
            out bool cancelled,
            out long splitsPerformed,
            ref long exactCutAttempts)
        {
            overlapBudgetHit = false;
            cancelled = false;
            splitsPerformed = 0;

            double contactTol = 1e-9 * rootDiamWork;
            int maxSplits = Math.Max(pieceLimit, 1);

            for (int iter = 0; iter < maxSplits; ++iter) {
                if (IsCancelled()) {
                    cancelled = true;
                    return;
                }

                int liveCount = 0;
                for (int i = 0; i < leaves.Count; ++i) {
                    if (!leaves[i].Alive) continue;
                    liveCount++;
                }
                if (!FindOverlap(leaves, contactTol, out int ovI, out int ovJ))
                    return; // Zero pairwise interior overlaps remaining.

                WorkingPiece wi = leaves[ovI];
                WorkingPiece wj = leaves[ovJ];
                bool iConvex = wi.Concavity <= 0.0 && ConvexHull3.IsClosedMeshConvex(wi.Part);
                bool jConvex = wj.Concavity <= 0.0 && ConvexHull3.IsClosedMeshConvex(wj.Part);

                if (iConvex && jConvex) {
                    overlapBudgetHit = true;
                    return;
                }

                // Pick the non-convex leaf to split (if both non-convex, larger concavity, tie-break excess volume, then lower index).
                int targetIdx, otherIdx;
                if (iConvex) {
                    targetIdx = ovJ; otherIdx = ovI;
                } else if (jConvex) {
                    targetIdx = ovI; otherIdx = ovJ;
                } else {
                    int c = wi.Concavity.CompareTo(wj.Concavity);
                    if (c > 0) {
                        targetIdx = ovI; otherIdx = ovJ;
                    } else if (c < 0) {
                        targetIdx = ovJ; otherIdx = ovI;
                    } else {
                        double exI = wi.HullVolume - wi.PartVolume;
                        double exJ = wj.HullVolume - wj.PartVolume;
                        if (exJ > exI) { targetIdx = ovJ; otherIdx = ovI; }
                        else { targetIdx = ovI; otherIdx = ovJ; }
                    }
                }

                WorkingPiece target = leaves[targetIdx];
                WorkingPiece other = leaves[otherIdx];

                if (liveCount >= pieceLimit || target.Depth >= MaxDepth) {
                    overlapBudgetHit = true;
                    return;
                }

                // Build candidate planes: first facets of other.HullObj that strictly separate vertices of target.Part.
                var candidates = BuildSeparatingFacetPlanes(target.Part, other.HullObj, contactTol);
                bool splitDone = false;
                if (cutAtOwnEdges) {
                    if (candidates.Count > MaxOverlapCuts)
                        candidates.RemoveRange(MaxOverlapCuts, candidates.Count - MaxOverlapCuts);
                    candidates.AddRange(ExtractConcaveEdgePlanes(target.Part, rootDiamWork, 12));
                }

                if (candidates.Count > 0) {
                    splitDone = TryCommitOverlapSplit(
                        leaves, pieceLimit, targetIdx, other.HullObj, candidates, liveCount,
                        tauWork, rootDiamWork, contactTol,
                        out bool hitBudget, out bool splitCancel, ref exactCutAttempts, cutAtOwnEdges);
                    if (splitCancel) { cancelled = true; return; }
                    if (hitBudget) { overlapBudgetHit = true; return; }
                }

                if (!splitDone) {
                    // Fallback: search cutting planes on target at half the target concavity threshold.
                    Vector3d a0, a1, a2;
                    if (PlaneSearchMode == ConvexPlaneSearchMode.WorldAxes) {
                        a0 = Vector3d.AxisX; a1 = Vector3d.AxisY; a2 = Vector3d.AxisZ;
                    } else {
                        PcaFrameResult pca = ComputeDeterministicPcaFrame(target.Part, target.HullObj.HullVertices);
                        a0 = pca.Axis0; a1 = pca.Axis1; a2 = pca.Axis2;
                    }
                    ProbePiece probe = ProbePiece.FromDMesh(target.Part);
                    var ranked = SearchRankedPlanes(target.Part, probe, target.Concavity, a0, a1, a2, 0.5 * tauWork, rootDiamWork, target.Depth, out bool searchCancel);
                    if (searchCancel || IsCancelled()) { cancelled = true; return; }
                    if (ranked.Count > 0) {
                        splitDone = TryCommitOverlapSplit(
                            leaves, pieceLimit, targetIdx, other.HullObj, ranked, liveCount,
                            tauWork, rootDiamWork, contactTol,
                            out bool hitBudget, out bool splitCancel, ref exactCutAttempts, cutAtOwnEdges);
                        if (splitCancel) { cancelled = true; return; }
                        if (hitBudget) { overlapBudgetHit = true; return; }
                    }
                }

                if (!splitDone) {
                    // Could not make progress splitting target away from other.
                    // Try the other leaf if it is also non-convex.
                    bool otherConvex = targetIdx == ovI ? jConvex : iConvex;
                    if (!otherConvex && other.Depth < MaxDepth) {
                        var altCands = BuildSeparatingFacetPlanes(other.Part, target.HullObj, contactTol);
                        if (altCands.Count > 0) {
                            splitDone = TryCommitOverlapSplit(
                                leaves, pieceLimit, otherIdx, target.HullObj, altCands, liveCount,
                                tauWork, rootDiamWork, contactTol,
                                out bool hitBudget, out bool splitCancel, ref exactCutAttempts, cutAtOwnEdges);
                            if (splitCancel) { cancelled = true; return; }
                            if (hitBudget) { overlapBudgetHit = true; return; }
                        }
                    }
                }

                if (!splitDone)
                    return; // Caller-frame overlap check will report CutFailed cleanly.

                splitsPerformed++;
            }

            overlapBudgetHit = true;
        }

        // Propose outward-facing facet planes of `otherHull` that strictly split `targetPart`,
        // ranked canonically by how cleanly they divide `targetPart`'s vertices.
        static List<CuttingPlane> BuildSeparatingFacetPlanes(DMesh3 targetPart, ConvexHull3 otherHull, double contactTol)
        {
            var result = new List<CuttingPlane>();
            if (otherHull == null || otherHull.HullFacets == null || otherHull.HullFacets.Length == 0)
                return result;

            var tVerts = new List<Vector3d>();
            foreach (int vid in UsedVertexIdsSorted(targetPart))
                tVerts.Add(targetPart.GetVertex(vid));
            if (tVerts.Count < 4)
                return result;

            double diag = Math.Max(UsedBounds(targetPart).DiagonalLength, 1e-12);
            double minSideDist = Math.Max(contactTol, 1e-9 * diag);

            Vector3d[] ov = otherHull.HullVertices;
            var scored = new List<(CuttingPlane Plane, int NegCount, int PosCount, double MaxOutDist)>();

            for (int fi = 0; fi < otherHull.HullFacets.Length; ++fi) {
                int[] f = otherHull.HullFacets[fi];
                Vector3d a = ov[f[0]], b = ov[f[1]], c = ov[f[2]];
                Vector3d nRaw = (b - a).Cross(c - a);
                double nLen = nRaw.Length;
                if (nLen <= 0.0 || !IsFinite(nLen))
                    continue;
                Vector3d n = nRaw / nLen;
                double offset = n.Dot(a);

                bool dup = false;
                for (int si = 0; si < scored.Count; ++si) {
                    CuttingPlane prev = scored[si].Plane;
                    if (prev.Normal.Dot(n) > 1.0 - 1e-10 && Math.Abs(prev.Offset - offset) <= 1e-8 * diag) {
                        dup = true;
                        break;
                    }
                }
                if (dup) continue;

                int negCount = 0, posCount = 0;
                double maxOut = 0.0;
                double maxIn = 0.0;
                for (int vi = 0; vi < tVerts.Count; ++vi) {
                    double d = n.Dot(tVerts[vi]) - offset;
                    if (d > minSideDist) {
                        posCount++;
                        if (d > maxOut) maxOut = d;
                    } else if (d < -minSideDist) {
                        negCount++;
                        if (-d > maxIn) maxIn = -d;
                    }
                }

                // Must strictly split targetPart with meaningful extent on both sides.
                if (posCount > 0 && negCount > 0 && maxOut > minSideDist && maxIn > minSideDist) {
                    scored.Add((new CuttingPlane(n, offset, 0.0, isConcaveEdge: false), negCount, posCount, maxOut));
                }
            }

            // Sort canonically: prefer well-balanced splits with large outside protrusion first.
            scored.Sort((x, y) => {
                int minX = Math.Min(x.NegCount, x.PosCount);
                int minY = Math.Min(y.NegCount, y.PosCount);
                int c = minY.CompareTo(minX);
                if (c != 0) return c;
                c = y.MaxOutDist.CompareTo(x.MaxOutDist);
                if (c != 0) return c;
                c = x.Plane.Normal.x.CompareTo(y.Plane.Normal.x);
                if (c != 0) return c;
                c = x.Plane.Normal.y.CompareTo(y.Plane.Normal.y);
                if (c != 0) return c;
                c = x.Plane.Normal.z.CompareTo(y.Plane.Normal.z);
                if (c != 0) return c;
                return x.Plane.Offset.CompareTo(y.Plane.Offset);
            });

            int keep = Math.Min(scored.Count, 16);
            for (int i = 0; i < keep; ++i)
                result.Add(scored[i].Plane);
            return result;
        }

        // Smallest share of the volume that a cut takes off without being a sliver. In the overlap step the facet planes of a curved hull can shave off slivers of a
        // millionth of the volume until MaxDepth, while another plane or a cut of the other piece solves it; the search has a similar case.
        internal const double MinSeparatedShare = 0.02;

        const int MaxOverlapCuts = 6;

        internal bool TryCommitOverlapSplit(
            List<WorkingPiece> leaves,
            int pieceLimit,
            int targetIdx,
            ConvexHull3 otherHull,
            List<CuttingPlane> candidates,
            int liveCount,
            double tauWork,
            double rootDiamWork,
            double contactTol,
            out bool hitBudget,
            out bool cancelled,
            ref long exactCutAttempts,
            bool leastExcess = false)
        {
            hitBudget = false;
            cancelled = false;
            WorkingPiece target = leaves[targetIdx];

            // Try candidates that succeed in ExactPlaneCut and strictly separate at least one child from otherHull.
            // Screen cheaply with HullsOverlapInterior + Dir1 probe concavity; run certified Hausdorff only on the winner.
            List<WorkingPiece> bestChildren = null;
            int bestOvWithOther = int.MaxValue;
            int bestOverTau = 1;
            double bestOvVolume = double.PositiveInfinity;
            double bestMaxConc = double.PositiveInfinity;
            bool anyExceededLimit = false;

            double bestExcess = double.PositiveInfinity;
            int tryLimit = leastExcess ? candidates.Count : Math.Min(candidates.Count, MaxOverlapCuts);
            var singlePlane = new List<CuttingPlane>(1);
            for (int ci = 0; ci < tryLimit; ++ci) {
                if (IsCancelled()) { cancelled = true; return false; }
                singlePlane.Clear();
                singlePlane.Add(candidates[ci]);
                if (!TryCommitExactCut(target.Part, singlePlane, VolumeWeight,
                    out List<DMesh3> negComps, out List<DMesh3> posComps, out _, out _, ref exactCutAttempts, cutPastFilms)) {
                    continue;
                }
                filmsCut |= LeavesFilm(target.Part, negComps, posComps);

                int childCount = negComps.Count + posComps.Count;
                if (liveCount - 1 + childCount > pieceLimit) {
                    anyExceededLimit = true;
                    continue;
                }

                var children = new List<WorkingPiece>(childCount);
                bool childrenValid = true;
                int ovWithOther = 0;
                double ovVolume = 0.0;

                // Pass 1: build hulls and check overlap first (skip immediately if no child separates from otherHull).
                for (int side = 0; side < 2 && childrenValid; ++side) {
                    var comps = side == 0 ? negComps : posComps;
                    for (int k = 0; k < comps.Count; ++k) {
                        DMesh3 cm = comps[k];
                        double pVol = SignedVolume(cm);
                        if (pVol <= 0.0) { childrenValid = false; break; }
                        var ch = new ConvexHull3(cm) { BuildMesh = true, MergeCoplanarFaces = true };
                        if (!ch.Compute() || ch.Result == null) { childrenValid = false; break; }
                        if (HullsOverlapInterior(ch, otherHull, contactTol)) {
                            ovWithOther++;
                            ovVolume += pVol;
                        }

                        children.Add(new WorkingPiece {
                            Part = cm,
                            HullObj = ch,
                            HullMesh = ch.Result,
                            PartVolume = pVol,
                            HullVolume = ch.Volume,
                            Depth = target.Depth + 1,
                            Body = target.Body,
                            Bounds = PointsBounds(ch.HullVertices)
                        });
                    }
                }

                if (!childrenValid || ovWithOther >= childCount || (ovWithOther > 0 && ovVolume > (1.0 - MinSeparatedShare) * target.PartVolume))
                    continue;

                // Pass 2: fast Dir1 probe concavity for candidate ranking.
                double maxChildConc = 0.0;
                for (int k = 0; k < children.Count; ++k) {
                    WorkingPiece wp = children[k];
                    if (ConvexHull3.IsClosedMeshConvex(wp.Part)) {
                        wp.Concavity = 0.0;
                        wp.HbLow = 0.0;
                        wp.HbHigh = 0.0;
                        wp.Rv = 0.0;
                        wp.Certified = true;
                    } else {
                        ProbeConcavityResult pr = ComputeProbeConcavity(
                            ProbePiece.FromDMesh(wp.Part), VolumeWeight, Math.Min(SamplePointCount, 512),
                            computeHb: true, computeDir2: false, hullOverride: wp.HullObj);
                        wp.Concavity = pr.Concavity;
                        wp.HbLow = pr.BoundaryHausdorff;
                        wp.HbHigh = pr.BoundaryHausdorff;
                        wp.Rv = pr.VolumeConcavityRv;
                        wp.Certified = false;
                    }
                    if (wp.Concavity > maxChildConc)
                        maxChildConc = wp.Concavity;
                }

                int overTau = maxChildConc > tauWork ? 1 : 0;
                if (leastExcess) {
                    // All candidates are compared: a cut that separates the hulls, then one within the threshold, then the least volume of the hulls
                    // outside the pieces. The facets of a round pin shave the piece around it many times; its own slot divides it once.
                    double excess = 0.0;
                    foreach (WorkingPiece wp in children)
                        excess += wp.HullVolume - wp.PartVolume;
                    int overlaps = Math.Min(ovWithOther, 1);
                    if (overlaps < bestOvWithOther || (overlaps == bestOvWithOther && (overTau < bestOverTau || (overTau == bestOverTau && excess < bestExcess)))) {
                        bestOvWithOther = overlaps;
                        bestOverTau = overTau;
                        bestExcess = excess;
                        bestChildren = children;
                    }
                    continue;
                }
                if (ovWithOther < bestOvWithOther ||
                    (ovWithOther == bestOvWithOther && (overTau < bestOverTau ||
                    (overTau == bestOverTau && (ovVolume < bestOvVolume || (ovVolume == bestOvVolume && maxChildConc < bestMaxConc)))))) {
                    bestOvVolume = ovVolume;
                    bestOvWithOther = ovWithOther;
                    bestOverTau = overTau;
                    bestMaxConc = maxChildConc;
                    bestChildren = children;
                    // If zero children overlap otherHull and all are within concavity threshold, take immediately.
                    if (bestOvWithOther == 0 && bestOverTau == 0)
                        break;
                }
            }

            if (bestChildren != null) {
                // Certify only the winning non-convex children once.
                for (int k = 0; k < bestChildren.Count; ++k) {
                    WorkingPiece wp = bestChildren[k];
                    if (!wp.Certified && CertifyConcavity) {
                        bool ok = VerifyConcavityCertified(
                            wp.Part, wp.HullMesh, wp.HullVolume, wp.PartVolume,
                            VolumeWeight, tauWork, rootDiamWork,
                            out double hbLow, out double hbHigh, out double rv, out double conc, out _, IsCancelled);
                        if (OverlapCertifyFailsTestHook)
                            ok = false;
                        if (!ok) {
                            if (IsCancelled()) { cancelled = true; return false; }
                            wp.HbHigh = double.PositiveInfinity;
                            wp.Certified = false;
                            wp.Concavity = double.PositiveInfinity;   // (nothing is known about it: it must not pass the final check)
                            continue;
                        }
                        wp.HbLow = hbLow;
                        wp.HbHigh = hbHigh;
                        wp.Rv = rv;
                        wp.Concavity = conc;
                        wp.Certified = IsFinite(hbHigh) && hbHigh < double.MaxValue * 0.5;
                    }
                }

                target.Alive = false;
                for (int i = 0; i < bestChildren.Count; ++i)
                    leaves.Add(bestChildren[i]);
                return true;
            }

            if (anyExceededLimit)
                hitBudget = true;
            return false;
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

        // Farthest a repaired half may reach out of its convex hull, in units of the piece diagonal: below the contact tolerance of
        // the overlap test (1e-9 of the input's hull diameter).
        const double MaxCutCrossing = 1e-10;

        internal static bool TryCommitExactCut(
            DMesh3 piece,
            List<CuttingPlane> ranked,
            double volumeWeight,
            out List<DMesh3> negComps,
            out List<DMesh3> posComps,
            out int usedIndex,
            out string lastError,
            ref long exactCutAttempts,
            bool pastFilms = false)
        {
            // The first plane that cuts with both halves within their hulls (MaxCutCrossing); if none of the first planes does, the
            // first that cuts at all.
            const int maxPlanes = 4;
            negComps = posComps = null;
            usedIndex = -1;
            lastError = null;
            int localAttempts = 0;
            double limit = MaxCutCrossing * UsedBounds(piece).DiagonalLength;
            for (int k = 0, first = 0; k < maxPlanes && (k == 0 || first < ranked.Count); ++k) {
                List<CuttingPlane> rest = k == 0 ? ranked : ranked.GetRange(first, ranked.Count - first);
                if (!TryCommitExactCutAnyCrossing(piece, rest, volumeWeight, out var nc, out var pc, out int index, out string err,
                        out double crossing, ref localAttempts, ref exactCutAttempts, pastFilms)) {
                    if (k == 0)
                        lastError = err;
                    break;
                }
                if (k == 0 || crossing <= limit) {
                    negComps = nc;
                    posComps = pc;
                    usedIndex = first + index;
                }
                if (crossing <= limit)
                    break;
                first += index + 1;
            }
            return usedIndex >= 0;
        }

        const int MaxExactCutsPerSplit = 64;

        static bool TryCommitExactCutAnyCrossing(
            DMesh3 piece,
            List<CuttingPlane> ranked,
            double volumeWeight,
            out List<DMesh3> negComps,
            out List<DMesh3> posComps,
            out int usedIndex,
            out string lastError,
            out double crossing,
            ref int localAttempts,
            ref long exactCutAttempts,
            bool pastFilms)
        {
            if (!TryCommitExactCutAtPlane(piece, ranked, volumeWeight, out negComps, out posComps, out usedIndex, out lastError, out crossing, ref localAttempts, ref exactCutAttempts))
                return false;
            if (!pastFilms)
                return true;
            // The corners of a face can lie further from its plane than the moved cuts reach (a slightly twisted or tilted face). Then a cut along it takes off
            // a film or a flat wedge, whose rounded corners make hulls overlap later. A cut just past the film leaves it on its part.
            double pieceVol = SignedVolume(piece);
            double diag = UsedBounds(piece).DiagonalLength;
            CuttingPlane cp = ranked[usedIndex];
            for (int side = 1; side >= -1; side -= 2) {
                double height = 0.0;
                foreach (DMesh3 film in side > 0 ? posComps : negComps) {
                    if (SignedVolume(film) > FilmShare * pieceVol) continue;
                    foreach (int vid in film.VertexIndices())
                        height = Math.Max(height, side * (film.GetVertex(vid).Dot(cp.Normal) - cp.Offset));
                }
                if (height <= 0.0 || height > MaxFilmHeight * diag || localAttempts >= MaxExactCutsPerSplit)
                    continue;
                // (the limit on moved is a safeguard: no input is known where a cut past a film crosses further)
                if (TryNudgedCut(piece, cp.Normal, cp.Offset + side * (height + 1e-6 * diag), 1e-7 * pieceVol, out var nc, out var pc, out _, out double moved, ref localAttempts, ref exactCutAttempts)
                    && moved <= Math.Max(crossing, MaxCutCrossing * diag) && !HasFilm(nc, pieceVol) && !HasFilm(pc, pieceVol) && !JoinsParts(nc, pc, negComps, posComps, pieceVol)) {
                    negComps = nc;
                    posComps = pc;
                    crossing = moved;
                    break;
                }
            }
            return true;
        }

        // Share of the volume below which a part of a cut is a film, and the largest height of one that a moved cut leaves on its part (in diagonals of the
        // piece: well below the default threshold of 0.05).
        const double FilmShare = 1e-5;
        const double MaxFilmHeight = 0.01;

        static bool LeavesFilm(DMesh3 piece, List<DMesh3> nc, List<DMesh3> pc)
        {
            double pieceVol = SignedVolume(piece);
            return HasFilm(nc, pieceVol) || HasFilm(pc, pieceVol);
        }

        static bool HasFilm(List<DMesh3> parts, double pieceVol) => parts.Exists(m => SignedVolume(m) <= FilmShare * pieceVol);

        static bool TryCommitExactCutAtPlane(
            DMesh3 piece,
            List<CuttingPlane> ranked,
            double volumeWeight,
            out List<DMesh3> negComps,
            out List<DMesh3> posComps,
            out int usedIndex,
            out string lastError,
            out double crossing,
            ref int localAttempts,
            ref long exactCutAttempts)
        {
            const int maxAttemptsPerSplit = MaxExactCutsPerSplit;
            crossing = 0.0;
            negComps = null;
            posComps = null;
            usedIndex = -1;
            lastError = "no candidate planes";
            double diag = Math.Max(UsedBounds(piece).DiagonalLength, 1e-12);
            double pieceVol = SignedVolume(piece);
            double minSolidVol = 1e-7 * Math.Max(pieceVol, 1e-30);
            double[] mags = { 1e-6, 1e-5, 1e-4 };

            for (int i = 0; i < ranked.Count; ++i) {
                if (localAttempts >= maxAttemptsPerSplit) {
                    lastError = $"exceeded per-split exact-cut attempt cap ({maxAttemptsPerSplit})";
                    return false;
                }
                CuttingPlane cp = ranked[i];

                // On rotated concave-edge face planes with grazing float rounding, step toward the void side first
                // so the coplanar face is cleared cleanly instead of slicing a thin wafer off the adjacent wall.
                if (cp.IsConcaveEdge && cp.VoidSide != 0 && HasGrazingVertex(piece, cp.Normal, cp.Offset, diag)) {
                    double voidOff = cp.Offset + cp.VoidSide * 1e-6 * diag;
                    if (TryNudgedCut(piece, cp.Normal, voidOff, minSolidVol, out var ncV, out var pcV, out string errV, out crossing, ref localAttempts, ref exactCutAttempts)) {
                        negComps = ncV;
                        posComps = pcV;
                        usedIndex = i;
                        lastError = null;
                        return true;
                    }
                    lastError = errV;
                    if (localAttempts >= maxAttemptsPerSplit) {
                        lastError = $"exceeded per-split exact-cut attempt cap ({maxAttemptsPerSplit})";
                        return false;
                    }
                }

                // First try the exact un-nudged plane (zero change on exact/axis-aligned cuts).
                localAttempts++;
                exactCutAttempts++;
                if (ExactPlaneCut(piece, cp.Normal, cp.Offset, out DMesh3 neg0, out DMesh3 pos0, out bool nonSplit, out string err0, out double cross0)) {
                    var nc0 = SplitCavityAwareSolids(neg0);
                    var pc0 = SplitCavityAwareSolids(pos0);
                    if (ValidateCutSides(nc0, pc0, minSolidVol, out lastError)) {
                        if (cp.IsConcaveEdge) {
                            double sc0 = ScoreCutComponents(nc0, pc0, volumeWeight);
                            if (sc0 > 1e-4 * diag) {
                                double delta = 1e-6 * diag;
                                List<DMesh3> ncP = null, pcP = null, ncM = null, pcM = null;
                                double crP = 0.0, crM = 0.0;
                                bool okP = localAttempts < maxAttemptsPerSplit && TryNudgedCut(piece, cp.Normal, cp.Offset + delta, minSolidVol, out ncP, out pcP, out _, out crP, ref localAttempts, ref exactCutAttempts);
                                bool okM = localAttempts < maxAttemptsPerSplit && TryNudgedCut(piece, cp.Normal, cp.Offset - delta, minSolidVol, out ncM, out pcM, out _, out crM, ref localAttempts, ref exactCutAttempts);
                                double bestSc = double.PositiveInfinity;
                                List<DMesh3> bestNc = null, bestPc = null;
                                if (okP && !JoinsParts(ncP, pcP, nc0, pc0, pieceVol)) {
                                    double scP = ScoreCutComponents(ncP, pcP, volumeWeight);
                                    if (scP < bestSc) { bestSc = scP; bestNc = ncP; bestPc = pcP; crossing = crP; }
                                }
                                if (okM && !JoinsParts(ncM, pcM, nc0, pc0, pieceVol)) {
                                    double scM = ScoreCutComponents(ncM, pcM, volumeWeight);
                                    if (scM < bestSc) { bestSc = scM; bestNc = ncM; bestPc = pcM; crossing = crM; }
                                }
                                if (bestNc != null && bestSc < 0.92 * sc0) {
                                    negComps = bestNc;
                                    posComps = bestPc;
                                    usedIndex = i;
                                    lastError = null;
                                    return true;
                                }
                            }
                        }
                        crossing = cross0;
                        negComps = nc0;
                        posComps = pc0;
                        usedIndex = i;
                        lastError = null;
                        return true;
                    }
                } else {
                    lastError = err0;
                    if (nonSplit)
                        continue; // non-splitting plane; try next ranked candidate immediately
                }

                // Compare symmetric (+mag, -mag) nudges so grazing rotated coplanar cuts step to the convex side.
                for (int mi = 0; mi < mags.Length; ++mi) {
                    if (localAttempts >= maxAttemptsPerSplit) {
                        lastError = $"exceeded per-split exact-cut attempt cap ({maxAttemptsPerSplit})";
                        return false;
                    }
                    double delta = mags[mi] * diag;
                    bool okP = TryNudgedCut(piece, cp.Normal, cp.Offset + delta, minSolidVol, out var ncP, out var pcP, out string errP, out double crP, ref localAttempts, ref exactCutAttempts);
                    List<DMesh3> ncM = null, pcM = null;
                    string errM = null;
                    double crM = 0.0;
                    bool okM = localAttempts < maxAttemptsPerSplit && TryNudgedCut(piece, cp.Normal, cp.Offset - delta, minSolidVol, out ncM, out pcM, out errM, out crM, ref localAttempts, ref exactCutAttempts);
                    if (okP && okM) {
                        double scP = ScoreCutComponents(ncP, pcP, volumeWeight);
                        double scM = ScoreCutComponents(ncM, pcM, volumeWeight);
                        int cmp = scP.CompareTo(scM);
                        bool pickPlus = cmp < 0 || (cmp == 0 && (ncP.Count + pcP.Count) <= (ncM.Count + pcM.Count));
                        crossing = pickPlus ? crP : crM;
                        negComps = pickPlus ? ncP : ncM;
                        posComps = pickPlus ? pcP : pcM;
                        usedIndex = i;
                        lastError = null;
                        return true;
                    }
                    if (okP) {
                        crossing = crP;
                        negComps = ncP;
                        posComps = pcP;
                        usedIndex = i;
                        lastError = null;
                        return true;
                    }
                    if (okM) {
                        crossing = crM;
                        negComps = ncM;
                        posComps = pcM;
                        usedIndex = i;
                        lastError = null;
                        return true;
                    }
                    lastError = errM ?? errP;
                }
            }
            return false;
        }

        static bool TryNudgedCut(
            DMesh3 piece, Vector3d normal, double offset, double minSolidVol,
            out List<DMesh3> nc, out List<DMesh3> pc, out string error, out double crossing,
            ref int localAttempts, ref long exactCutAttempts)
        {
            nc = null;
            pc = null;
            localAttempts++;
            exactCutAttempts++;
            if (!ExactPlaneCut(piece, normal, offset, out DMesh3 neg, out DMesh3 pos, out _, out error, out crossing))
                return false;
            var negList = SplitCavityAwareSolids(neg);
            var posList = SplitCavityAwareSolids(pos);
            if (!ValidateCutSides(negList, posList, minSolidVol, out error))
                return false;
            nc = negList;
            pc = posList;
            return true;
        }

        static bool ValidateCutSides(List<DMesh3> nc, List<DMesh3> pc, double minSolidVol, out string error)
        {
            if (nc.Count == 0 || pc.Count == 0) {
                error = "exact cut produced an empty solid half";
                return false;
            }
            for (int k = 0; k < nc.Count; ++k)
                if (!ValidateCutComponent(nc[k], minSolidVol, out error)) return false;
            for (int k = 0; k < pc.Count; ++k)
                if (!ValidateCutComponent(pc[k], minSolidVol, out error)) return false;
            error = null;
            return true;
        }

        // Does a cut moved by a rounding step leave parts joined that the cut at the plane itself separates? The plane lies in a face then, and the
        // moved cut leaves a film of that face under them. The score adds up the parts, so it prefers one joined part to many clean ones.
        // Films (FilmShare) are not counted: a moved cut is there to avoid such films.
        internal static bool JoinsParts(List<DMesh3> nc, List<DMesh3> pc, List<DMesh3> nc0, List<DMesh3> pc0, double pieceVol)
        {
            int Count(List<DMesh3> parts) => parts.FindAll(m => SignedVolume(m) > FilmShare * pieceVol).Count;
            return Count(nc) < Count(nc0) || Count(pc) < Count(pc0);
        }

        static double ScoreCutComponents(List<DMesh3> nc, List<DMesh3> pc, double volumeWeight)
        {
            double worst = 0.0;
            double sum = 0.0;
            for (int k = 0; k < nc.Count; ++k) {
                double c = ComputeProbeConcavity(ProbePiece.FromDMesh(nc[k]), volumeWeight, 128, computeHb: true, computeDir2: false).Concavity;
                if (c > worst) worst = c;
                sum += c;
            }
            for (int k = 0; k < pc.Count; ++k) {
                double c = ComputeProbeConcavity(ProbePiece.FromDMesh(pc[k]), volumeWeight, 128, computeHb: true, computeDir2: false).Concavity;
                if (c > worst) worst = c;
                sum += c;
            }
            return worst + 0.5 * sum;
        }

        static bool HasGrazingVertex(DMesh3 piece, Vector3d normal, double offset, double diag)
        {
            double tol = 1e-11 * diag;
            foreach (int vid in UsedVertexIdsSorted(piece)) {
                double d = Math.Abs(piece.GetVertex(vid).Dot(normal) - offset);
                if (d > 0.0 && d < tol)
                    return true;
            }
            return false;
        }

        internal static bool IsHullConvexAndClean(DMesh3 hull)
        {
            if (hull == null || hull.TriangleCount < 4)
                return false;
            if (!ConvexHull3.IsClosedMeshConvex(hull))
                return false;
            var defects = MeshRobustRepair.FindDefects(hull, checkSelfIntersections: true);
            return (defects & ~MeshRobustRepair.Defects.DegenerateTriangles) == MeshRobustRepair.Defects.None;
        }

        static bool ValidateCutComponent(DMesh3 comp, double minSolidVol, out string error)
        {
            double v = SignedVolume(comp);
            if (v < minSolidVol) {
                error = $"grazing cut produced dust component (volume {v:G3} < {minSolidVol:G3})";
                return false;
            }
            var ch = new ConvexHull3(comp) { BuildMesh = true, MergeCoplanarFaces = true };
            if (!ch.Compute() || ch.Result == null) {
                error = "component convex hull failed: " + ch.Error;
                return false;
            }
            if (!IsHullConvexAndClean(ch.Result)) {
                var defects = MeshRobustRepair.FindDefects(ch.Result, checkSelfIntersections: true) & ~MeshRobustRepair.Defects.DegenerateTriangles;
                error = "component hull not convex/clean: " + defects;
                return false;
            }
            error = null;
            return true;
        }

        // Separate edge-connected shells; keep negative-volume inner cavities attached to their smallest
        // enclosing positive-volume shell (exact ray parity via DMeshAABBTree3 winding number).
        internal static List<DMesh3> SplitCavityAwareSolids(DMesh3 mesh)
        {
            var shells = ExtractConnectedShells(mesh);
            if (shells.Count <= 1)
                return shells;

            var posShells = new List<(DMesh3 Mesh, double Vol, AxisAlignedBox3d Bounds, DMeshAABBTree3 Tree)>();
            var negShells = new List<(DMesh3 Mesh, double Vol, Vector3d SamplePt)>();

            for (int i = 0; i < shells.Count; ++i) {
                DMesh3 s = shells[i];
                double v = SignedVolume(s);
                if (v > 0.0) {
                    posShells.Add((s, v, UsedBounds(s), null));
                } else if (v < 0.0) {
                    int firstVid = UsedVertexIdsSorted(s)[0];
                    negShells.Add((s, v, s.GetVertex(firstVid)));
                }
            }

            if (negShells.Count == 0) {
                var result = new List<DMesh3>(posShells.Count);
                for (int i = 0; i < posShells.Count; ++i)
                    result.Add(posShells[i].Mesh);
                return result;
            }

            // Attach each cavity to its smallest-volume enclosing positive shell. All owners are found first: attaching changes the
            // mesh of the owner, and its tree cannot be asked about the next cavity then.
            var owners = new int[negShells.Count];
            for (int ni = 0; ni < negShells.Count; ++ni) {
                Vector3d q = negShells[ni].SamplePt;
                int bestOwner = -1;
                double bestVol = double.PositiveInfinity;
                for (int pi = 0; pi < posShells.Count; ++pi) {
                    var ps = posShells[pi];
                    if (ps.Vol >= bestVol || !ps.Bounds.Contains(q))
                        continue;
                    if (ps.Tree == null) {
                        ps.Tree = new DMeshAABBTree3(ps.Mesh, autoBuild: true);
                        posShells[pi] = ps;
                    }
                    if (ps.Tree.WindingNumber(q) > 0.5) {
                        bestVol = ps.Vol;
                        bestOwner = pi;
                    }
                }
                owners[ni] = bestOwner;
            }
            for (int ni = 0; ni < negShells.Count; ++ni) {
                if (owners[ni] >= 0)
                    MeshEditor.Append(posShells[owners[ni]].Mesh, negShells[ni].Mesh);
            }

            var outSolids = new List<DMesh3>(posShells.Count);
            for (int i = 0; i < posShells.Count; ++i)
                outSolids.Add(posShells[i].Mesh);
            return outSolids;
        }

        static List<DMesh3> ExtractConnectedShells(DMesh3 mesh)
        {
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            int n = comps.Count;
            var list = new List<DMesh3>(n);
            if (n <= 1) {
                if (mesh.TriangleCount > 0)
                    list.Add(new DMesh3(mesh));
                return list;
            }
            for (int i = 0; i < n; ++i) {
                int[] tris = comps[i].Indices;
                var sub = new DMesh3();
                var map = new Dictionary<int, int>();
                for (int k = 0; k < tris.Length; ++k) {
                    Index3i t = mesh.GetTriangle(tris[k]);
                    int a = MapSub(t.a), b = MapSub(t.b), c = MapSub(t.c);
                    sub.AppendTriangle(a, b, c);
                }
                list.Add(sub);

                int MapSub(int v)
                {
                    if (map.TryGetValue(v, out int nv)) return nv;
                    nv = sub.AppendVertex(mesh.GetVertex(v));
                    map[v] = nv;
                    return nv;
                }
            }
            return list;
        }

        static double ComputeHullDiameter(Vector3d[] hullVerts)
        {
            double maxDistSq = 0.0;
            for (int i = 0; i < hullVerts.Length; ++i) {
                Vector3d a = hullVerts[i];
                for (int j = i + 1; j < hullVerts.Length; ++j) {
                    double dSq = a.DistanceSquared(hullVerts[j]);
                    if (dSq > maxDistSq)
                        maxDistSq = dSq;
                }
            }
            return Math.Sqrt(maxDistSq);
        }

        // Exact IEEE-754 base-2 exponent (netstandard2.0 compatible replacement for Math.ILogB).
        internal static int BinaryExponent(double x)
        {
            double ax = Math.Abs(x);
            long bits = BitConverter.DoubleToInt64Bits(ax);
            int expBits = (int)((bits >> 52) & 0x7FFL);
            if (expBits == 0) {
                // Subnormal: normalize by multiplying by 2^64
                bits = BitConverter.DoubleToInt64Bits(ax * 18446744073709551616.0);
                return (int)((bits >> 52) & 0x7FFL) - 1023 - 64;
            }
            return expBits - 1023;
        }

        static DMesh3 ToWorkingFrame(DMesh3 src, Vector3d center, int frameExp)
        {
            var dst = new DMesh3();
            var map = new Dictionary<int, int>(src.VertexCount);
            foreach (int tid in src.TriangleIndices()) {
                Index3i t = src.GetTriangle(tid);
                dst.AppendTriangle(MapV(t.a), MapV(t.b), MapV(t.c));
            }
            return dst;

            int MapV(int vid)
            {
                if (map.TryGetValue(vid, out int nv)) return nv;
                Vector3d p = src.GetVertex(vid);
                nv = dst.AppendVertex(new Vector3d(
                    ExactPoint3.ScaleB(p.x - center.x, -frameExp),
                    ExactPoint3.ScaleB(p.y - center.y, -frameExp),
                    ExactPoint3.ScaleB(p.z - center.z, -frameExp)));
                map[vid] = nv;
                return nv;
            }
        }

        static DMesh3 FromWorkingFrame(DMesh3 src, Vector3d center, int frameExp)
        {
            var dst = new DMesh3();
            var map = new Dictionary<int, int>(src.VertexCount);
            foreach (int tid in src.TriangleIndices()) {
                Index3i t = src.GetTriangle(tid);
                dst.AppendTriangle(MapV(t.a), MapV(t.b), MapV(t.c));
            }
            return dst;

            int MapV(int vid)
            {
                if (map.TryGetValue(vid, out int nv)) return nv;
                Vector3d p = src.GetVertex(vid);
                nv = dst.AppendVertex(new Vector3d(
                    ExactPoint3.ScaleB(p.x, frameExp) + center.x,
                    ExactPoint3.ScaleB(p.y, frameExp) + center.y,
                    ExactPoint3.ScaleB(p.z, frameExp) + center.z));
                map[vid] = nv;
                return nv;
            }
        }

        static string CanonicalMeshKey(DMesh3 m)
        {
            AxisAlignedBox3d b = UsedBounds(m);
            Vector3d c = b.Center;
            return string.Format(System.Globalization.CultureInfo.InvariantCulture,
                "{0:D8}:{1:R}:{2:R}:{3:R}", m.TriangleCount, c.x, c.y, c.z);
        }

        internal static double SignedVolume(DMesh3 mesh)
        {
            AxisAlignedBox3d b = UsedBounds(mesh);
            if (b.Max.x < b.Min.x) return 0.0;
            Vector3d o = b.Center;
            double v6 = 0.0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(t.a) - o;
                Vector3d c = mesh.GetVertex(t.b) - o;
                Vector3d d = mesh.GetVertex(t.c) - o;
                v6 += a.Dot(c.Cross(d));
            }
            return v6 / 6.0;
        }
    }
}
