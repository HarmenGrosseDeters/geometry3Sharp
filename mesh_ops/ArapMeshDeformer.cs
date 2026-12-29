// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading;

namespace g3
{
    /// <summary>
    /// As-rigid-as-possible surface deformation with fixed vertex positions.
    /// Negative cotangent sums are clamped to zero for a nonnegative spokes energy.
    /// The input is not modified. If it has vertex normals, output normals are recomputed
    /// from the deformed faces; caller-authored normals are not preserved.
    /// </summary>
    public class ArapMeshDeformer
    {
        public enum Status { Success, InvalidInput, UnanchoredComponent, DegenerateTriangle, NumericalRange, LinearSolveFailed, NonFiniteResult, MaxIterations, StoppedAtContact }
        public class Settings
        {
            /// <summary>Iteration limit, default 200 (50 before #2655; with the default <see cref="EnergyTolerance"/> most solves end far earlier).</summary>
            public int MaxIterations = 200;
            public double RelativeTolerance = 1e-8;
            /// <summary>
            /// Energy-based stop (default 1e-6 since #2655, 0 = off and then the iteration is bit for bit the one without this option): the iteration also ends with
            /// <c>Success</c> when the energy fell by at most this fraction of the current energy over the last <see cref="EnergyWindow"/> iterations. The motion
            /// test <see cref="RelativeTolerance"/> is strict (1e-8 of the extent), so on hard motions a solve runs to <c>MaxIterations</c> long after the energy
            /// has stopped changing visibly; this stop ends such solves early so that a larger <see cref="MaxIterations"/> can be afforded.
            /// Must be 0 or finite and positive.
            /// </summary>
            public double EnergyTolerance = 1e-6;
            /// <summary>Number of iterations the energy decrease of <see cref="EnergyTolerance"/> is measured over, 1 to 100. Default 5; checked only when <see cref="EnergyTolerance"/> is above 0. The stop needs at least this many iterations plus one (the earliest stop is after <c>EnergyWindow + 1</c> iterations).</summary>
            public int EnergyWindow = 5;
            /// <summary>History length of the Anderson acceleration of the local/global iteration; 0 selects the plain iteration of Sorkine and Alexa. At most 32.</summary>
            public int AccelerationDepth = 5;
            /// <summary>
            /// Opt-in (0 = off, the default, and then the iteration is bit for bit the one without this option): history length of a preconditioned L-BFGS step on the ARAP
            /// energy E(p) = min over the rotations of E(p, R), whose gradient is -4 L f with f = G(p) - p the fixed-point residual and L the (factored) Laplacian of the global step;
            /// the initial inverse Hessian is L^-1, so a step without history is the plain local/global step. When above 0 it replaces the Anderson acceleration (<see cref="AccelerationDepth"/>
            /// is ignored). A candidate that does not lower the energy is retried with halved steps (<see cref="QuasiNewtonHalvings"/>), then the history is cleared and the plain step is
            /// taken, so the energy never increases. 1 to 32; 5 is the measured value. On a frozen set of 56 slow-tail motions (32 Thingi10K models, selected because the default iteration was still more than 1 % above the best energy after 200 iterations) it reached 1e-4 of the best energy in a median 2.2x less time (95 % CI by model 1.9 to 2.6; the default did not reach it within 2000 iterations on 27 of 56, so the ratio is a lower bound); the cost per iteration is about equal (1.04x). On easy motions the result is equal and the time was up to 1.22x at the 90th percentile in an earlier test. Thingi10K only; nothing measured for drag or warm start.
            /// It judges the energy; the converged pose of soft motions can still differ (docs/internal/design/ARAP_DEFORMATION.md).
            /// </summary>
            public int QuasiNewtonHistory = 0;
            /// <summary>Number of times the step of <see cref="QuasiNewtonHistory"/> is halved when its candidate does not lower the energy, 0 to 16. Default 4; checked only when <see cref="QuasiNewtonHistory"/> is above 0. One iteration costs up to <c>QuasiNewtonHalvings + 2</c> local steps (the candidates, then the plain fallback); <see cref="ResultInfo.QuasiNewtonLocalSteps"/> counts them, <see cref="Settings.MaxIterations"/> does not.</summary>
            public int QuasiNewtonHalvings = 4;
            /// <summary>
            /// When true, the returned mesh of a <c>Success</c> or <c>MaxIterations</c> result is checked for self-intersections
            /// (<see cref="gs.MeshRepairMetrics.HasSelfIntersections(DMesh3)"/>, exact) and the verdict is reported in <see cref="ResultInfo.SelfIntersections"/>.
            /// Default false: nothing is checked and the result is bit for bit that without this option. ARAP minimizes a smooth energy and has
            /// no contact term, so on real meshes a deformation of a few edge lengths often crosses the surface through itself
            /// (docs/research/ARAP_CLEARANCE_GUARD_SPIKE_2026-12.md: 56 % of the motions of a Thingi10K sample, also when the solve converged).
            /// The check costs a median 2 % of a solve.
            /// </summary>
            public bool CheckSelfIntersections = false;
            /// <summary>
            /// When true (this implies the check), a result that intersects although the input does not is not returned as it is: the handle displacements
            /// are scaled by a fraction t in [0, 1] and the fraction is bisected <see cref="BacktrackSteps"/> times, and the solve of a fraction at which the
            /// check is clean replaces the result (<see cref="ResultInfo.HandleFraction"/> is that fraction; the handles are then at the scaled
            /// positions, not at the requested ones). Intersection is not monotone in t, so the fraction is the largest clean one among those tried, not
            /// the largest clean one; if none is clean it is 0 and the mesh is a copy of the input. Default false.
            /// </summary>
            public bool BacktrackToClean = false;
            /// <summary>Number of bisection steps of <see cref="BacktrackToClean"/>, 1 to 20 (resolution 2^-n of the displacement; checked only when <see cref="BacktrackToClean"/> is set). Default 6. The trials start from the default start, not from the caller's initial positions.</summary>
            public int BacktrackSteps = 6;
            /// <summary>
            /// Iteration limit of each trial solve of <see cref="BacktrackToClean"/> (checked only when <see cref="BacktrackToClean"/> is set): 0 uses
            /// <see cref="MaxIterations"/> (default, the behaviour before this option), a positive value sets the iteration limit of each trial to that many, replacing <see cref="MaxIterations"/> for the trials in either direction (a value above <see cref="MaxIterations"/> gives the trials a larger budget than the first solve). A trial only has
            /// to give a mesh the exact check accepts, so a lower limit keeps the guarantee (every returned mesh is checked) and cuts the cost: on real data
            /// (Thingi10K) 20 iterations cost a median 3.5x a plain 50-iteration solve instead of 7.0x, with 97.8 % of the intersecting motions still
            /// clean at a fraction above 0. The accepted trial is then less converged than a full solve at the same fraction, and its <see cref="ResultInfo.Status"/>
            /// is <c>MaxIterations</c> unless it converged earlier. On the same data the converged pose at the returned fraction is itself clean in 63.7 % of the cases with 20
            /// iterations and 79.5 % with 50 (the former default of <see cref="MaxIterations"/>, measured before the default became 200 with the energy stop), so the returned pose is certified clean but is not always the ARAP result at that fraction; the lower the limit the more so. The first solve (the requested motion) always uses <see cref="MaxIterations"/>.
            /// </summary>
            public int BacktrackTrialIterations = 0;
            /// <summary>
            /// When true (implies <see cref="CheckSelfIntersections"/>), the linear vertex path from the start pose to the result is also checked
            /// with conservative continuous self-collision detection (<see cref="MeshSweepCollision"/>, <c>MinSeparation == 0</c>), catching tunneling
            /// missed by discrete end-state checks. Default false: behaviour is bit for bit unchanged.
            /// </summary>
            public bool VerifyContinuousPath = false;
            /// <summary>Whether <see cref="VerifyContinuousPath"/> (and <see cref="ComputePath"/>/<see cref="SolvePath"/>) runs <see cref="MeshSweepCollision"/> in parallel. Deterministic in both modes. Default true.</summary>
            public bool ContinuousPathParallel = true;
        }
        /// <summary>Verdict of the optional self-intersection check (<see cref="Settings.CheckSelfIntersections"/>).</summary>
        public enum SelfIntersectionStatus
        {
            /// <summary>The option is off, or the solve produced no mesh.</summary>
            NotChecked,
            /// <summary>The returned mesh has no self-intersection (exact check).</summary>
            Clean,
            /// <summary>The returned mesh intersects itself and the input does not (and no backtracking was requested).</summary>
            Intersects,
            /// <summary>The returned mesh or the path to it intersects itself, but so does the input, so the crossings are not attributed to the deformation and nothing was backtracked.</summary>
            InputIntersects,
            /// <summary>The end pose is discretely self-intersection-free, but the continuous linear path from the start pose collides (<see cref="MeshSweepCollision"/>).</summary>
            PathIntersects
        }
        /// <summary>
        /// Success and MaxIterations carry a finite output mesh with exact handle positions;
        /// MaxIterations is not convergence.
        /// Success means that a stopping rule was met, not that a (local) minimum of the energy was reached: either the motion
        /// tolerance (<see cref="Settings.RelativeTolerance"/>) or, when <see cref="StoppedOnEnergy"/> is true, the weaker energy rule
        /// (<see cref="Settings.EnergyTolerance"/>). A large twist can stop on a plateau where the iteration would still lower the
        /// energy and move the surface by several edge lengths (docs/internal/design/ARAP_DEFORMATION.md).
        /// All other failure statuses carry no output mesh. <see cref="Status.StoppedAtContact"/> carries the last verified clean mesh (or null when the input already self-intersects).
        /// </summary>
        public class ResultInfo
        {
            public Status Status;
            public DMesh3 Mesh;
            public int Iterations;
            /// <summary>Maximum normalized vertex motion in the last iteration. This is a stopping heuristic, not a linear-system or energy-stationarity residual.</summary>
            public double Residual;
            /// <summary>Energy of the returned mesh divided by twice the weighted sum of squared rest edge lengths (dimensionless, equal for all similarities); 0 for a rigid motion. Both are evaluated in the coordinates of each connected component normalized by its own extent, so a mesh of components of different size weights them equally, not by area. A component whose vertices are all handles is not solved and not counted, however its handles deform it; NaN when that holds for all of them (no iteration ran).</summary>
            public double Energy = double.NaN;
            public bool Converged { get { return Status == Status.Success; } }
            /// <summary>True when <see cref="Status"/> is <c>Success</c> because the energy stopped falling (<see cref="Settings.EnergyTolerance"/>) while the motion tolerance was not yet met: a solve with <c>EnergyTolerance = 0</c> would have continued. False for every other status.</summary>
            public bool StoppedOnEnergy;
            /// <summary>Verdict of the self-intersection check of <see cref="Mesh"/>; <c>NotChecked</c> unless <see cref="Settings.CheckSelfIntersections"/>, <see cref="Settings.BacktrackToClean"/>, or <see cref="Settings.VerifyContinuousPath"/> is set.</summary>
            public SelfIntersectionStatus SelfIntersections = SelfIntersectionStatus.NotChecked;
            /// <summary>Fraction of the requested handle displacement that <see cref="Mesh"/> realizes: 1 unless <see cref="Settings.BacktrackToClean"/> or <see cref="ComputePath"/>/<see cref="SolvePath"/> stopped earlier (0: the returned mesh is a copy of the input). <see cref="Status"/> belongs to the solve of that fraction: <c>Success</c> with a fraction below 1 means converged at the scaled handles, not at the requested ones, so check this field as well as <see cref="Converged"/>.</summary>
            public double HandleFraction = 1.0;
            /// <summary>Number of candidate steps of <see cref="Settings.QuasiNewtonHistory"/> that were evaluated (one local step each, halvings included); 0 when it is off. After a path this and the next two counters belong to the solve of <see cref="Mesh"/>, like <see cref="Iterations"/>.</summary>
            public int QuasiNewtonLocalSteps;
            /// <summary>Number of iterations in which no quasi-Newton candidate lowered the energy and the plain step was taken after the history was cleared; 0 when it is off.</summary>
            public int QuasiNewtonFallbacks;
            /// <summary>Number of (s, y) pairs rejected by the curvature test; 0 when it is off.</summary>
            public int QuasiNewtonSkippedPairs;
            /// <summary>
            /// First contact time when a continuous path check detected contact or hit <see cref="MeshSweepStatus.IterationLimit"/>
            /// (<see cref="SelfIntersectionStatus.PathIntersects"/> or <see cref="Status.StoppedAtContact"/>); +infinity otherwise
            /// (including after a single-step <see cref="Settings.BacktrackToClean"/>, which returns a clean pose).
            /// In single-step <see cref="Compute(IReadOnlyDictionary{int, Vector3d})"/>/<see cref="Solve"/> this is a conservative lower bound in [0, 1] along the step.
            /// In <see cref="ComputePath"/>/<see cref="SolvePath"/> it is mapped to the global handle-fraction axis in [<see cref="HandleFraction"/>, 1];
            /// when stepped backtracking ran, it is an estimate from the failed trial sweep, not a certified global lower bound (ARAP poses are nonlinear in the handle fraction).
            /// </summary>
            public double FirstContactTime = double.PositiveInfinity;
        }

        /// <summary>Test seam (internal): called for every Anderson candidate with the iteration, the history length it used and the candidate, which it may modify before the safeguard looks at it.</summary>
        internal Action<int, int, double[]> CandidateProbe;
        /// <summary>Test seam (internal): called for every quasi-Newton candidate with the iteration, the halving index (0 = full step) and the candidate, which it may modify before the energy safeguard looks at it.</summary>
        internal Action<int, int, double[]> QuasiNewtonCandidateProbe;
        /// <summary>Test seam (internal): called for every new (s, df) pair with the iteration, the number of stored pairs before it and the two vectors, which it may modify before the curvature test.</summary>
        internal Action<int, int, double[], double[]> QuasiNewtonPairProbe;
        /// <summary>Test seam (internal): optional <see cref="CcdOptions"/> passed to <see cref="MeshSweepCollision"/> during continuous path checks (null uses defaults).</summary>
        internal CcdOptions ContinuousPathCcdOptions;
        public DMesh3 Mesh;
        public Settings Options = new Settings();
        DeformerCrossingChecker crossingChecker;
        public ArapMeshDeformer(DMesh3 mesh) { Mesh = mesh; }

        internal struct Edge
        {
            public int A, B;
            public double Weight;
            public Edge(int a, int b, double weight) { A = a; B = b; Weight = weight; }
        }

        static double MaxAbs(Vector3d v)
        {
            return Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
        }

        static double StableLength(Vector3d v)
        {
            double m = MaxAbs(v);
            if (m == 0 || !MathUtil.IsFinite(m)) return m;
            v /= m;
            return m * Math.Sqrt(v.Dot(v));
        }

        static bool TryCotangentWeight(Vector3d u, Vector3d v, out double weight)
        {
            weight = 0;
            double su = MaxAbs(u), sv = MaxAbs(v);
            if (!(su > 0) || !(sv > 0) || !MathUtil.IsFinite(su) || !MathUtil.IsFinite(sv)) return false;
            Vector3d a = u / su, b = v / sv;
            if (LostComponent(u, a) || LostComponent(v, b)) return false;
            double cross = StableLength(a.Cross(b));
            if (!(cross > 0) || !MathUtil.IsFinite(cross)) return false;
            // A product flushed to zero is harmless while the sum is dominated by other terms, and the sum of
            // rounded terms is as accurate as any floating-point dot product. Only a dot product whose every
            // nonzero contribution was lost, or a non-finite value, is rejected.
            double dot = 0; bool flushed = false;
            for (int i = 0; i < 3; ++i) {
                double product = a[i] * b[i];
                if (product == 0 && a[i] != 0 && b[i] != 0) flushed = true;
                dot += product;
            }
            if (!MathUtil.IsFinite(dot) || (dot == 0 && flushed)) return false;
            weight = 0.5 * dot / cross;
            return MathUtil.IsFinite(weight);
        }

        static bool LostComponent(Vector3d original, Vector3d normalized)
        {
            return (original.x != 0 && normalized.x == 0) || (original.y != 0 && normalized.y == 0) ||
                   (original.z != 0 && normalized.z == 0);
        }

        // The three projected orientations decide collinearity exactly even when a
        // floating-point cross product overflows or loses a tiny component.
        static bool HasRepresentableArea(Vector3d a, Vector3d b, Vector3d c)
        {
            return ExactPredicates.Orient2d(new Vector2d(a.x, a.y), new Vector2d(b.x, b.y), new Vector2d(c.x, c.y)) != 0 ||
                   ExactPredicates.Orient2d(new Vector2d(a.x, a.z), new Vector2d(b.x, b.z), new Vector2d(c.x, c.z)) != 0 ||
                   ExactPredicates.Orient2d(new Vector2d(a.y, a.z), new Vector2d(b.y, b.z), new Vector2d(c.y, c.z)) != 0;
        }

        static Index2i EdgeKey(int a, int b)
        {
            if (a > b) { int t = a; a = b; b = t; }
            return new Index2i(a, b);
        }

        static void AddWeight(Dictionary<Index2i, double> weights, int a, int b, double w)
        {
            Index2i key = EdgeKey(a, b);
            double old;
            weights.TryGetValue(key, out old);
            weights[key] = old + w;
        }

        /// <summary>Compute a deformation without mutating the input; handle positions are hard constraints.</summary>
        public ResultInfo Compute(IReadOnlyDictionary<int, Vector3d> handles)
        {
            return Compute(handles, null);
        }

        /// <summary>
        /// Compute a deformation that starts the local/global iteration from <paramref name="initialPositions"/> instead of the
        /// default per-component Procrustes rigid fit plus harmonic residual interpolation (null: the default start, bit for bit
        /// the result of <see cref="Compute(IReadOnlyDictionary{int, Vector3d})"/>). See <see cref="Solve"/> for the contract of
        /// the initial positions.
        /// </summary>
        public ResultInfo Compute(IReadOnlyDictionary<int, Vector3d> handles, IReadOnlyDictionary<int, Vector3d> initialPositions)
        {
            var result = new ResultInfo { Status = Status.InvalidInput };
            if (!OptionsAreValid() || handles == null) return result;
            Preparation preparation = PrepareCore(handles.Keys, handles);
            if (preparation.Status != Status.Success) { result.Status = preparation.Status; return result; }
            return SolveCore(preparation, handles, initialPositions);
        }

        /// <summary>
        /// The part of a deformation that depends only on the mesh and on which vertices are handles: validation, the
        /// per-component normalization, the cotangent weights, the anchoring check and the sparse Cholesky factorization of
        /// the Laplacian of the free vertices. <see cref="Solve"/> then moves the handles any number of times without
        /// repeating it. <c>Status</c> is <c>Success</c> or the failure that <c>Compute</c> reports for finite handle positions
        /// of these ids (a failure that depends on the handle positions is reported by <c>Solve</c>; <c>Solve</c> with a failed
        /// preparation is <c>InvalidInput</c>). A preparation belongs to
        /// the mesh and the mesh state it was made from; <c>Solve</c> reports <c>InvalidInput</c> after the mesh was
        /// edited or replaced. It is read only after <c>Prepare</c> returns, so several threads may call <c>Solve</c> with it.
        /// </summary>
        public sealed class Preparation
        {
            public Status Status { get; internal set; } = Status.InvalidInput;
            /// <summary>Number of handles the preparation was made for.</summary>
            public int HandleCount { get { return HandleIds == null ? 0 : HandleIds.Count; } }
            internal HashSet<int> HandleIds;
            internal DMesh3 Mesh; internal int ShapeTimestamp;
            internal List<int> Ids; internal Dictionary<int, int> ToIndex;
            internal Vector3d[] Rest, Origins; internal double[] Scales;
            internal bool[] FixedVertex, ActiveComponent;
            internal List<Edge> Edges; internal List<int>[] Neighbors;
            internal int[] Free; internal int Count;
            internal SparseCholesky Chol;
            internal double RestEnergy;
            internal double[] EnergyScale;      // per vertex, see ReportedEnergy; null with a single solved component
            internal bool AllHandles;
            internal int[][] ComponentVertices;
            internal int[][] ComponentHandles;
            internal DeformerCrossingChecker CrossingChecker;
        }

        /// <summary>Do the handle-position independent setup for the vertices <paramref name="handleIds"/> (see <see cref="Preparation"/>).</summary>
        public Preparation Prepare(IEnumerable<int> handleIds)
        {
            if (handleIds == null) return new Preparation();
            return PrepareCore(handleIds, null);
        }

        bool OptionsAreValid()
        {
            return Mesh != null && Options != null && Mesh.VertexCount > 0 &&
                   Options.MaxIterations > 0 && Options.AccelerationDepth >= 0 && Options.AccelerationDepth <= 32 &&
                   Options.QuasiNewtonHistory >= 0 && Options.QuasiNewtonHistory <= 32 && (Options.QuasiNewtonHistory == 0 || (Options.QuasiNewtonHalvings >= 0 && Options.QuasiNewtonHalvings <= 16)) &&
                   Options.RelativeTolerance > 0 && MathUtil.IsFinite(Options.RelativeTolerance) &&
                   (Options.EnergyTolerance == 0 || (Options.EnergyTolerance > 0 && MathUtil.IsFinite(Options.EnergyTolerance) && Options.EnergyWindow >= 1 && Options.EnergyWindow <= 100)) &&
                   (!Options.BacktrackToClean || (Options.BacktrackSteps >= 1 && Options.BacktrackSteps <= 20 && Options.BacktrackTrialIterations >= 0));
        }

        /// <summary>
        /// Move the handles of <paramref name="preparation"/> to <paramref name="handlePositions"/> (the same vertex ids it was made
        /// for) and solve. For a successful preparation the result is bit for bit that of <c>Compute(handlePositions)</c> on a fresh instance with the same
        /// mesh and options. <paramref name="initialPositions"/> (optional, null: per-component Procrustes rigid fit plus harmonic
        /// interpolation of residual handle offsets, falling back to <c>R_0 = I</c> harmonic displacement interpolation for pure
        /// translations or collinear/underconstrained handles) is a start for the iteration, keyed by vertex id in the coordinates of
        /// the input mesh: it must have a finite position for every free vertex and no id that is not a vertex of the mesh; finite
        /// entries for handle vertices are accepted and ignored (handles stay exact), so the vertices of a previous result can be
        /// passed whole. Anything else is <c>InvalidInput</c>. The energy never increases from the energy of the start.
        /// </summary>
        public ResultInfo Solve(Preparation preparation, IReadOnlyDictionary<int, Vector3d> handlePositions,
                                IReadOnlyDictionary<int, Vector3d> initialPositions = null)
        {
            var result = new ResultInfo { Status = Status.InvalidInput };
            if (preparation == null || preparation.Status != Status.Success || preparation.HandleIds == null || handlePositions == null || !OptionsAreValid()) return result;
            if (preparation.Mesh != Mesh || preparation.ShapeTimestamp != Mesh.ShapeTimestamp) return result;
            return SolveCore(preparation, handlePositions, initialPositions);
        }

        /// <summary>
        /// Moves handles from the rest pose to <paramref name="targetHandles"/> in <paramref name="steps"/> equal linear increments,
        /// verifying both discrete self-intersections (<see cref="gs.MeshRepairMetrics.HasSelfIntersections(DMesh3)"/>) and the
        /// continuous linear path between consecutive poses (<see cref="MeshSweepCollision"/>). Returns <see cref="Status.StoppedAtContact"/>
        /// (never <c>Success</c>) if the input already self-intersects or any step is blocked.
        /// </summary>
        public ResultInfo ComputePath(IReadOnlyDictionary<int, Vector3d> targetHandles, int steps,
                                      IReadOnlyDictionary<int, Vector3d> initialPositions = null)
        {
            var result = new ResultInfo { Status = Status.InvalidInput };
            if (!OptionsAreValid() || targetHandles == null || steps < 1) return result;
            Preparation preparation = PrepareCore(targetHandles.Keys, targetHandles);
            if (preparation.Status != Status.Success) { result.Status = preparation.Status; return result; }
            return SolvePathCore(preparation, targetHandles, steps, initialPositions);
        }

        /// <summary>
        /// Stepped continuous-path solve reusing <paramref name="preparation"/> (see <see cref="ComputePath"/>).
        /// Validates <paramref name="steps"/> &gt;= 1, <paramref name="preparation"/>, <paramref name="targetHandles"/>, and
        /// optional <paramref name="initialPositions"/> (<c>InvalidInput</c> otherwise). Warm-starts step <c>s &gt; 1</c> from
        /// the previous clean pose and returns <see cref="Status.StoppedAtContact"/> if the input self-intersects or a step collides.
        /// </summary>
        public ResultInfo SolvePath(Preparation preparation, IReadOnlyDictionary<int, Vector3d> targetHandles, int steps,
                                    IReadOnlyDictionary<int, Vector3d> initialPositions = null)
        {
            var result = new ResultInfo { Status = Status.InvalidInput };
            if (preparation == null || preparation.Status != Status.Success || preparation.HandleIds == null || targetHandles == null || steps < 1 || !OptionsAreValid()) return result;
            if (preparation.Mesh != Mesh || preparation.ShapeTimestamp != Mesh.ShapeTimestamp) return result;
            return SolvePathCore(preparation, targetHandles, steps, initialPositions);
        }

        // The setup of a deformation. With handlePositions (the Compute path) the handles are validated first and
        // normalized before the factorization, so the order of the failure statuses is that of a single pass.
        Preparation PrepareCore(IEnumerable<int> handleIds, IReadOnlyDictionary<int, Vector3d> handlePositions)
        {
            var result = new Preparation();
            if (Mesh == null || Mesh.VertexCount == 0) return result;
            var ids = new List<int>(Mesh.VertexIndices());
            int n = ids.Count;
            var toIndex = new Dictionary<int, int>(n);
            var rest = new Vector3d[n];
            var worldRest = new Vector3d[n];
            var positions = new Vector3d[n];
            var fixedVertex = new bool[n];
            for (int i = 0; i < n; ++i) {
                toIndex.Add(ids[i], i);
                worldRest[i] = rest[i] = positions[i] = Mesh.GetVertex(ids[i]);
                if (!rest[i].IsFinite) return result;
            }
            var handleSet = new HashSet<int>();
            foreach (int id in handleIds) {
                int i;
                if (!toIndex.TryGetValue(id, out i)) return result;
                fixedVertex[i] = true; handleSet.Add(id);
            }
            if (handlePositions != null)
                foreach (var h in handlePositions) if (!h.Value.IsFinite) return result;
            result.Mesh = Mesh; result.ShapeTimestamp = Mesh.ShapeTimestamp; result.HandleIds = handleSet;
            result.Ids = ids; result.ToIndex = toIndex;
            if (handleSet.Count == n) {
                foreach (int tid in Mesh.TriangleIndices()) {
                    Index3i tri = Mesh.GetTriangle(tid);
                    Vector3d a = worldRest[toIndex[tri.a]], b = worldRest[toIndex[tri.b]], c = worldRest[toIndex[tri.c]];
                    if (!HasRepresentableArea(a, b, c)) { result.Status = Status.DegenerateTriangle; return result; }
                }
                result.AllHandles = true; result.Status = Status.Success;
                return result;
            }
            // Normalize each connected component separately: an unrelated distant or large
            // component must not erase the detail of a small component.
            var origins = new Vector3d[n]; var scales = new double[n]; var activeComponent = new bool[n];
            var energyScale = new double[n]; int solvedComponents = 0;
            var visited = new bool[n]; var queue = new Queue<int>();
            for (int root = 0; root < n; ++root) {
                if (visited[root]) continue;
                var component = new List<int>(); bool anchored = false, hasFree = false;
                visited[root] = true; queue.Enqueue(root);
                while (queue.Count > 0) {
                    int v = queue.Dequeue(); component.Add(v); anchored |= fixedVertex[v]; hasFree |= !fixedVertex[v];
                    foreach (int id in Mesh.VtxVerticesItr(ids[v])) {
                        int u = toIndex[id];
                        if (!visited[u]) { visited[u] = true; queue.Enqueue(u); }
                    }
                }
                if (!anchored) { result.Status = Status.UnanchoredComponent; return result; }
                if (!hasFree) {
                    foreach (int v in component) { origins[v] = rest[root]; scales[v] = 1; positions[v] = Vector3d.Zero; }
                    continue;
                }
                Vector3d origin = rest[root]; double scale = 0;
                foreach (int v in component) {
                    Vector3d delta = rest[v] - origin;
                    if (!delta.IsFinite) { result.Status = Status.NumericalRange; return result; }
                    scale = Math.Max(scale, Math.Max(Math.Abs(delta.x), Math.Max(Math.Abs(delta.y), Math.Abs(delta.z))));
                }
                if (scale == 0) scale = 1;
                // The scale depends on the orientation of the component (a cube on its edge is sqrt 2 larger), its Euclidean extent
                // does not: the reported energy of several components is weighted by the latter.
                double extent = 0;
                foreach (int v in component) extent = Math.Max(extent, ((rest[v] - origin) / scale).Length);
                ++solvedComponents;
                foreach (int v in component) {
                    energyScale[v] = extent > 0 ? 1 / (extent * extent) : 1;
                    origins[v] = origin; scales[v] = scale; activeComponent[v] = hasFree;
                    rest[v] = (rest[v] - origin) / scale;
                    positions[v] = rest[v];
                }
            }
            var weights = new Dictionary<Index2i, double>();
            foreach (int tid in Mesh.TriangleIndices()) {
                Index3i tri = Mesh.GetTriangle(tid);
                int a = toIndex[tri.a], b = toIndex[tri.b], c = toIndex[tri.c];
                if (!activeComponent[a]) {
                    if (!HasRepresentableArea(worldRest[a], worldRest[b], worldRest[c])) {
                        result.Status = Status.DegenerateTriangle; return result;
                    }
                    continue;
                }
                Vector3d ab = rest[b] - rest[a], ac = rest[c] - rest[a];
                double wa, wb, wc;
                if (!TryCotangentWeight(ab, ac, out wa) ||
                    !TryCotangentWeight(-ab, ac - ab, out wb) ||
                    !TryCotangentWeight(-ac, ab - ac, out wc)) {
                    result.Status = HasRepresentableArea(worldRest[a], worldRest[b], worldRest[c]) ? Status.NumericalRange : Status.DegenerateTriangle;
                    return result;
                }
                AddWeight(weights, b, c, wa); AddWeight(weights, a, c, wb); AddWeight(weights, a, b, wc);
            }
            var edges = new List<Edge>(weights.Count);
            var neighbors = new List<int>[n];
            for (int i = 0; i < n; ++i) neighbors[i] = new List<int>();
            foreach (var pair in weights) {
                int a = pair.Key.a, b = pair.Key.b;
                if (!MathUtil.IsFinite(pair.Value)) { result.Status = Status.NumericalRange; return result; }
                // Negative cotangent sums make the spokes energy indefinite. Use a
                // nonnegative edge weight; this choice is part of the public contract.
                double weight = Math.Max(0, pair.Value);
                if (weight == 0) continue; // zero-weight edges must not influence covariance scaling
                int e = edges.Count; edges.Add(new Edge(a, b, weight));
                neighbors[a].Add(e); neighbors[b].Add(e);
            }
            // Check the actual weighted graph as well: zeroed weights must not leave a
            // free component without a constraint, even when the mesh is connected.
            Array.Clear(visited, 0, visited.Length);
            var compVertices = new List<int[]>();
            var compHandles = new List<int[]>();
            for (int root = 0; root < n; ++root) {
                if (visited[root]) continue;
                var verts = new List<int>();
                var ch = new List<int>();
                bool anchored = false; visited[root] = true; queue.Enqueue(root);
                while (queue.Count > 0) {
                    int v = queue.Dequeue();
                    verts.Add(v);
                    if (fixedVertex[v]) { anchored = true; ch.Add(v); }
                    foreach (int e in neighbors[v]) {
                        Edge edge = edges[e]; int u = edge.A == v ? edge.B : edge.A;
                        if (!visited[u]) { visited[u] = true; queue.Enqueue(u); }
                    }
                }
                if (!anchored) { result.Status = Status.UnanchoredComponent; return result; }
                if (activeComponent[root]) {
                    compVertices.Add(verts.ToArray());
                    compHandles.Add(ch.ToArray());
                }
            }
            var free = new int[n]; int count = 0;
            for (int i = 0; i < n; ++i) free[i] = fixedVertex[i] ? -1 : count++;
            // count > 0 here: all vertices being handles returned above.
            // With handle positions (the Compute path) this keeps the order of the failure statuses of a single pass: the
            // overflow of a normalized handle is reported before the factorization can fail. Solve checks it again.
            if (handlePositions != null)
                foreach (var h in handlePositions) {
                    int i = toIndex[h.Key];
                    if (!activeComponent[i]) continue;
                    if (!((h.Value - origins[i]) / scales[i]).IsFinite) { result.Status = Status.NumericalRange; return result; }
                }
            var chol = new SparseCholesky(count);
            var diagonal = new double[count];
            foreach (var edge in edges) {
                int a = free[edge.A], b = free[edge.B];
                if (a >= 0) diagonal[a] += edge.Weight;
                if (b >= 0) diagonal[b] += edge.Weight;
                if (a >= 0 && b >= 0) chol.Add(a, b, -edge.Weight);
            }
            for (int i = 0; i < count; ++i) chol.Add(i, i, diagonal[i]);
            if (!chol.Factorize()) { result.Status = Status.LinearSolveFailed; return result; }
            // Energy normalizer: twice the sum of w |q|^2 over the rest edges, so the reported energy is dimensionless
            // and the same for every similarity of the input.
            // With one solved component the factor of its extent cancels.
            if (solvedComponents < 2) energyScale = null;
            double restEnergy = 0;
            foreach (var edge in edges) {
                double w = energyScale == null ? edge.Weight : edge.Weight * energyScale[edge.A];
                restEnergy += 2 * w * (rest[edge.A] - rest[edge.B]).LengthSquared;
            }
            result.Rest = rest; result.Origins = origins; result.Scales = scales; result.FixedVertex = fixedVertex;
            result.ActiveComponent = activeComponent; result.Edges = edges; result.Neighbors = neighbors;
            result.Free = free; result.Count = count; result.Chol = chol; result.RestEnergy = restEnergy; result.EnergyScale = energyScale;
            result.ComponentVertices = compVertices.ToArray(); result.ComponentHandles = compHandles.ToArray();
            result.Status = Status.Success;
            return result;
        }

        static bool AnyExceedsCcdRange(DMesh3 a, DMesh3 b)
        {
            double lim = CcdSolver.InputRange;
            foreach (int vid in a.VertexIndices()) {
                Vector3d p = a.GetVertex(vid);
                Vector3d q = b.GetVertex(vid);
                if (Math.Abs(p.x) > lim || Math.Abs(p.y) > lim || Math.Abs(p.z) > lim
                    || Math.Abs(q.x) > lim || Math.Abs(q.y) > lim || Math.Abs(q.z) > lim)
                    return true;
            }
            return false;
        }

        static ResultInfo SweepFailureResult(DMesh3 startMesh, DMesh3 endMesh, double handleFraction)
        {
            return new ResultInfo {
                Status = AnyExceedsCcdRange(startMesh, endMesh) ? Status.NumericalRange : Status.InvalidInput,
                Mesh = null,
                HandleFraction = handleFraction,
                FirstContactTime = double.PositiveInfinity
            };
        }

        MeshSweepStatus CheckContinuousPath(DMesh3 startMesh, DMesh3 endMesh, out double contactTime)
        {
            var endPositions = new Vector3d[startMesh.MaxVertexID];
            foreach (int vid in startMesh.VertexIndices())
                endPositions[vid] = endMesh.GetVertex(vid);
            var sweep = new MeshSweepCollision(startMesh, endPositions) {
                Parallel = Options.ContinuousPathParallel,
                CollectAll = false
            };
            if (ContinuousPathCcdOptions != null)
                sweep.Options = ContinuousPathCcdOptions;
            MeshSweepStatus st = sweep.Compute();
            // the conservative sweep may report a contact of a near-touching pair (slivers) at time 0 of any motion (#2708): certify
            // it exactly. NoCollision of the first sweep is a proof; IterationLimit stays a contact; exactness needs MinSeparation == 0.
            if (st == MeshSweepStatus.Collision && sweep.Options.MinSeparation == 0) {
                sweep.ExactCertification = true;
                st = sweep.Compute();
            }
            contactTime = (st == MeshSweepStatus.NoCollision) ? double.PositiveInfinity : sweep.EarliestTimeOfImpact;
            return st;
        }

        static double ScaleCoord(double r, double h, double t)
        {
            double d = h - r;
            if (MathUtil.IsFinite(d)) return r + t * d;
            return (1.0 - t) * r + t * h;
        }

        Dictionary<int, Vector3d> ScaleHandles(IReadOnlyDictionary<int, Vector3d> handles, double t)
        {
            var scaled = new Dictionary<int, Vector3d>(handles.Count);
            foreach (var h in handles) {
                if (t == 1.0) {
                    scaled[h.Key] = h.Value;
                } else if (t == 0.0) {
                    scaled[h.Key] = Mesh.GetVertex(h.Key);
                } else {
                    Vector3d r = Mesh.GetVertex(h.Key);
                    scaled[h.Key] = new Vector3d(ScaleCoord(r.x, h.Value.x, t), ScaleCoord(r.y, h.Value.y, t), ScaleCoord(r.z, h.Value.z, t));
                }
            }
            return scaled;
        }

        Dictionary<int, Vector3d> PositionsDictionary(DMesh3 mesh)
        {
            var pos = new Dictionary<int, Vector3d>(mesh.VertexCount);
            foreach (int vid in mesh.VertexIndices())
                pos[vid] = mesh.GetVertex(vid);
            return pos;
        }

        DeformerCrossingChecker.Verdict CheckDiscreteCrossings(Preparation prep, DMesh3 deformed, bool readRestIntersects, out bool restIntersects)
        {
            DeformerCrossingChecker checker = Interlocked.Exchange(ref prep.CrossingChecker, null);
            if (checker == null)
                checker = Interlocked.Exchange(ref crossingChecker, null);
            if (checker == null || !checker.Matches(Mesh))
                checker = new DeformerCrossingChecker(Mesh);
            try {
                DeformerCrossingChecker.Verdict verdict = checker.Check(deformed);
                restIntersects = (readRestIntersects && verdict == DeformerCrossingChecker.Verdict.Clean)
                    ? checker.RestIntersects()
                    : (verdict == DeformerCrossingChecker.Verdict.InputIntersects);
                return verdict;
            } finally {
                if (Interlocked.CompareExchange(ref prep.CrossingChecker, checker, null) != null)
                    Interlocked.CompareExchange(ref crossingChecker, checker, null);
            }
        }

        ResultInfo SolveCore(Preparation prep, IReadOnlyDictionary<int, Vector3d> handles, IReadOnlyDictionary<int, Vector3d> initialPositions)
        {
            ResultInfo result = SolveUnchecked(prep, handles, initialPositions);
            if (result.Mesh == null || !(Options.CheckSelfIntersections || Options.BacktrackToClean || Options.VerifyContinuousPath)) return result;
            DeformerCrossingChecker.Verdict discrete = CheckDiscreteCrossings(prep, result.Mesh, Options.VerifyContinuousPath, out bool restIntersects);
            if (discrete == DeformerCrossingChecker.Verdict.Clean) {
                if (!Options.VerifyContinuousPath) { result.SelfIntersections = SelfIntersectionStatus.Clean; return result; }
                double toi;
                MeshSweepStatus st = CheckContinuousPath(Mesh, result.Mesh, out toi);
                if (st == MeshSweepStatus.NoCollision) { result.SelfIntersections = SelfIntersectionStatus.Clean; return result; }
                if (st == MeshSweepStatus.InvalidInput || st == MeshSweepStatus.NotComputed) return SweepFailureResult(Mesh, result.Mesh, 0.0);
                if (restIntersects) { result.SelfIntersections = SelfIntersectionStatus.InputIntersects; result.FirstContactTime = toi; return result; }
                if (!Options.BacktrackToClean) { result.SelfIntersections = SelfIntersectionStatus.PathIntersects; result.FirstContactTime = toi; return result; }
                return Backtrack(prep, handles, result);
            }
            if (discrete == DeformerCrossingChecker.Verdict.InputIntersects) { result.SelfIntersections = SelfIntersectionStatus.InputIntersects; return result; }
            if (!Options.BacktrackToClean) { result.SelfIntersections = SelfIntersectionStatus.Intersects; return result; }
            return Backtrack(prep, handles, result);
        }

        // Bisection of the fraction t of the handle displacement (rest position + t * (target - rest position)); lo is clean (0: the input), hi is not.
        ResultInfo Backtrack(Preparation prep, IReadOnlyDictionary<int, Vector3d> handles, ResultInfo full)
        {
            ResultInfo best = null; double lo = 0, hi = 1;
            for (int step = 0; step < Options.BacktrackSteps; ++step) {
                double t = 0.5 * (lo + hi);
                var scaled = ScaleHandles(handles, t);
                ResultInfo trial = SolveUnchecked(prep, scaled, null, Options.BacktrackTrialIterations);
                bool clean = trial.Mesh != null && !gs.MeshRepairMetrics.HasSelfIntersections(trial.Mesh);
                if (clean && Options.VerifyContinuousPath) {
                    double trialToi;
                    MeshSweepStatus st = CheckContinuousPath(Mesh, trial.Mesh, out trialToi);
                    if (st == MeshSweepStatus.InvalidInput || st == MeshSweepStatus.NotComputed)
                        return SweepFailureResult(Mesh, trial.Mesh, best != null ? best.HandleFraction : 0.0);
                    clean = st == MeshSweepStatus.NoCollision;
                }
                if (clean) { best = trial; best.HandleFraction = t; lo = t; }
                else hi = t;
            }
            if (best == null) best = new ResultInfo { Status = Status.Success, Mesh = new DMesh3(Mesh), Iterations = 0, Residual = 0, Energy = 0, HandleFraction = 0 };
            best.SelfIntersections = SelfIntersectionStatus.Clean;
            return best;
        }

        ResultInfo SolvePathCore(Preparation prep, IReadOnlyDictionary<int, Vector3d> targetHandles, int steps, IReadOnlyDictionary<int, Vector3d> initialPositions)
        {
            // Validate handle keys, finite targets, and optional initialPositions before touching self-intersection checks.
            if (targetHandles.Count != prep.HandleIds.Count) return new ResultInfo { Status = Status.InvalidInput };
            foreach (var h in targetHandles)
                if (!prep.HandleIds.Contains(h.Key) || !h.Value.IsFinite) return new ResultInfo { Status = Status.InvalidInput };
            if (initialPositions != null) {
                foreach (var q in initialPositions)
                    if (!prep.ToIndex.ContainsKey(q.Key) || !q.Value.IsFinite) return new ResultInfo { Status = Status.InvalidInput };
                if (!prep.AllHandles)
                    for (int i = 0; i < prep.Ids.Count; ++i)
                        if (prep.Free[i] >= 0 && !initialPositions.ContainsKey(prep.Ids[i])) return new ResultInfo { Status = Status.InvalidInput };
            }

            if (gs.MeshRepairMetrics.HasSelfIntersections(Mesh)) {
                return new ResultInfo {
                    Status = Status.StoppedAtContact,
                    Mesh = null,
                    SelfIntersections = SelfIntersectionStatus.InputIntersects,
                    HandleFraction = 0.0,
                    FirstContactTime = 0.0
                };
            }

            DMesh3 currentMesh = Mesh;
            double currentFrac = 0.0;
            ResultInfo lastOk = null;
            for (int s = 0; s < steps; ++s) {
                double nextFrac = (s == steps - 1) ? 1.0 : (double)(s + 1) / steps;
                var scaled = ScaleHandles(targetHandles, nextFrac);
                IReadOnlyDictionary<int, Vector3d> warmStart = (s == 0) ? initialPositions : PositionsDictionary(currentMesh);
                ResultInfo stepRes = SolveUnchecked(prep, scaled, warmStart);
                if (stepRes.Mesh == null) {
                    stepRes.HandleFraction = currentFrac;
                    return stepRes;
                }

                bool discreteOk = !gs.MeshRepairMetrics.HasSelfIntersections(stepRes.Mesh);
                double stepToi;
                MeshSweepStatus sweepSt = CheckContinuousPath(currentMesh, stepRes.Mesh, out stepToi);
                if (sweepSt == MeshSweepStatus.InvalidInput || sweepSt == MeshSweepStatus.NotComputed)
                    return SweepFailureResult(currentMesh, stepRes.Mesh, currentFrac);
                bool contOk = sweepSt == MeshSweepStatus.NoCollision;
                if (discreteOk && contOk) {
                    currentMesh = stepRes.Mesh;
                    currentFrac = nextFrac;
                    lastOk = stepRes;
                    lastOk.HandleFraction = nextFrac;
                    lastOk.SelfIntersections = SelfIntersectionStatus.Clean;
                    lastOk.FirstContactTime = double.PositiveInfinity;
                    continue;
                }

                SelfIntersectionStatus blockReason = discreteOk ? SelfIntersectionStatus.PathIntersects : SelfIntersectionStatus.Intersects;
                double span = nextFrac - currentFrac;
                double hiFrac = nextFrac;
                double failToi = double.IsInfinity(stepToi) ? nextFrac : (currentFrac + span * stepToi);
                if (failToi < currentFrac) failToi = currentFrac;
                if (failToi > nextFrac) failToi = nextFrac;

                if (Options.BacktrackToClean) {
                    ResultInfo best = null;
                    double bestFrac = currentFrac;
                    double lo = 0.0, hi = 1.0;
                    IReadOnlyDictionary<int, Vector3d> stepStart = (s == 0) ? initialPositions : PositionsDictionary(currentMesh);
                    for (int b = 0; b < Options.BacktrackSteps; ++b) {
                        double t = 0.5 * (lo + hi);
                        double frac = currentFrac + t * span;
                        var bScaled = ScaleHandles(targetHandles, frac);
                        ResultInfo trial = SolveUnchecked(prep, bScaled, stepStart, Options.BacktrackTrialIterations);
                        if (trial.Mesh == null) {
                            trial.HandleFraction = best != null ? bestFrac : currentFrac;
                            return trial;
                        }
                        bool tDisc = !gs.MeshRepairMetrics.HasSelfIntersections(trial.Mesh);
                        double trialToi = double.PositiveInfinity;
                        bool tCont = false;
                        if (tDisc) {
                            MeshSweepStatus tst = CheckContinuousPath(currentMesh, trial.Mesh, out trialToi);
                            if (tst == MeshSweepStatus.InvalidInput || tst == MeshSweepStatus.NotComputed)
                                return SweepFailureResult(currentMesh, trial.Mesh, best != null ? bestFrac : currentFrac);
                            tCont = tst == MeshSweepStatus.NoCollision;
                        }
                        if (tDisc && tCont) {
                            best = trial;
                            bestFrac = frac;
                            lo = t;
                        } else {
                            hi = t;
                            hiFrac = frac;
                            if (tDisc && !double.IsInfinity(trialToi)) {
                                double tm = currentFrac + t * span * trialToi;
                                if (tm < currentFrac) tm = currentFrac;
                                if (tm > frac) tm = frac;
                                failToi = tm;
                            } else {
                                failToi = frac;
                            }
                            blockReason = tDisc ? SelfIntersectionStatus.PathIntersects : SelfIntersectionStatus.Intersects;
                        }
                    }
                    if (best != null) {
                        double finalToi = Math.Max(bestFrac, Math.Min(hiFrac, failToi));
                        return new ResultInfo {
                            Status = Status.StoppedAtContact,
                            Mesh = best.Mesh,
                            Iterations = best.Iterations,
                            Residual = best.Residual,
                            Energy = best.Energy,
                            QuasiNewtonLocalSteps = best.QuasiNewtonLocalSteps,
                            QuasiNewtonFallbacks = best.QuasiNewtonFallbacks,
                            QuasiNewtonSkippedPairs = best.QuasiNewtonSkippedPairs,
                            SelfIntersections = blockReason,
                            HandleFraction = bestFrac,
                            FirstContactTime = finalToi
                        };
                    }
                }

                double stoppedToi = Math.Max(currentFrac, Math.Min(hiFrac, failToi));
                return new ResultInfo {
                    Status = Status.StoppedAtContact,
                    Mesh = lastOk != null ? lastOk.Mesh : new DMesh3(Mesh),
                    Iterations = lastOk != null ? lastOk.Iterations : 0,
                    Residual = lastOk != null ? lastOk.Residual : 0.0,
                    Energy = lastOk != null ? lastOk.Energy : 0.0,
                    QuasiNewtonLocalSteps = lastOk != null ? lastOk.QuasiNewtonLocalSteps : 0,
                    QuasiNewtonFallbacks = lastOk != null ? lastOk.QuasiNewtonFallbacks : 0,
                    QuasiNewtonSkippedPairs = lastOk != null ? lastOk.QuasiNewtonSkippedPairs : 0,
                    SelfIntersections = blockReason,
                    HandleFraction = currentFrac,
                    FirstContactTime = stoppedToi
                };
            }

            return lastOk;
        }

        // The rotation of one vertex that best maps its rest edges onto its current edges (the local step). The rotation is
        // left as it is where the covariance is zero.
        static Status VertexRotation(int i, Vector3d[] pos, Vector3d[] rest, List<Edge> edges, List<int>[] neighbors,
                                     FastQuaternionSVD svd, ref Matrix3d rotation)
        {
            double pScale = 0, qScale = 0;
            foreach (int e in neighbors[i]) {
                var edge = edges[e]; int j = edge.A == i ? edge.B : edge.A;
                pScale = Math.Max(pScale, MaxAbs(pos[i] - pos[j]));
                qScale = Math.Max(qScale, MaxAbs(rest[i] - rest[j]));
            }
            if (!MathUtil.IsFinite(pScale) || !MathUtil.IsFinite(qScale)) return Status.NonFiniteResult;
            if (!(pScale > 0 && qScale > 0)) return Status.Success;
            // (nine locals, not Matrix3d[r,c]: the indexers are a switch each and this is the hot loop of a solve)
            double xx = 0, xy = 0, xz = 0, yx = 0, yy = 0, yz = 0, zx = 0, zy = 0, zz = 0;
            foreach (int e in neighbors[i]) {
                var edge = edges[e]; int j = edge.A == i ? edge.B : edge.A;
                Vector3d p = (pos[i] - pos[j]) / pScale, q = (rest[i] - rest[j]) / qScale;
                // A component flushed by the normalization is below 1e-300 of the vertex's largest edge, so it cannot
                // change the covariance, which is normalized by its largest entry before the SVD.
                double w = edge.Weight;
                double txx = w * (p.x * q.x), txy = w * (p.x * q.y), txz = w * (p.x * q.z);
                double tyx = w * (p.y * q.x), tyy = w * (p.y * q.y), tyz = w * (p.y * q.z);
                double tzx = w * (p.z * q.x), tzy = w * (p.z * q.y), tzz = w * (p.z * q.z);
                if (!(MathUtil.IsFinite(txx) && MathUtil.IsFinite(txy) && MathUtil.IsFinite(txz) &&
                      MathUtil.IsFinite(tyx) && MathUtil.IsFinite(tyy) && MathUtil.IsFinite(tyz) &&
                      MathUtil.IsFinite(tzx) && MathUtil.IsFinite(tzy) && MathUtil.IsFinite(tzz))) return Status.NumericalRange;
                xx += txx; xy += txy; xz += txz; yx += tyx; yy += tyy; yz += tyz; zx += tzx; zy += tzy; zz += tzz;
            }
            double max = Math.Max(Math.Max(Math.Max(Math.Abs(xx), Math.Abs(xy)), Math.Max(Math.Abs(xz), Math.Abs(yx))),
                                  Math.Max(Math.Max(Math.Abs(yy), Math.Abs(yz)), Math.Max(Math.Abs(zx), Math.Abs(zy))));
            max = Math.Max(max, Math.Abs(zz));
            if (!MathUtil.IsFinite(max)) return Status.NonFiniteResult;
            if (max > 0) {
                var cov = new Matrix3d(xx / max, xy / max, xz / max, yx / max, yy / max, yz / max, zx / max, zy / max, zz / max);
                svd.Solve(cov, jacobiIters: 20);
                rotation = svd.U.ToRotationMatrix() * svd.V.Conjugate().ToRotationMatrix();
            }
            return Status.Success;
        }

        ResultInfo SolveUnchecked(Preparation prep, IReadOnlyDictionary<int, Vector3d> handles, IReadOnlyDictionary<int, Vector3d> initialPositions, int iterationLimit = 0)
        {
            int maxIterations = iterationLimit > 0 ? iterationLimit : Options.MaxIterations;
            var result = new ResultInfo { Status = Status.InvalidInput };
            var ids = prep.Ids; int n = ids.Count; var toIndex = prep.ToIndex;
            if (handles.Count != prep.HandleIds.Count) return result;
            foreach (var h in handles) if (!prep.HandleIds.Contains(h.Key) || !h.Value.IsFinite) return result;
            if (initialPositions != null) {
                foreach (var q in initialPositions) if (!toIndex.ContainsKey(q.Key) || !q.Value.IsFinite) return result;
                if (!prep.AllHandles)
                    for (int i = 0; i < n; ++i) if (prep.Free[i] >= 0 && !initialPositions.ContainsKey(ids[i])) return result;
            }
            if (prep.AllHandles) {
                var fullyConstrained = new DMesh3(Mesh);
                foreach (var h in handles) fullyConstrained.SetVertex(h.Key, h.Value);
                if (fullyConstrained.HasVertexNormals || fullyConstrained.NormalsLeftOut) MeshNormals.QuickCompute(fullyConstrained);
                result.Mesh = fullyConstrained; result.Status = Status.Success;
                return result;
            }
            var rest = prep.Rest; var origins = prep.Origins; var scales = prep.Scales; var fixedVertex = prep.FixedVertex;
            var activeComponent = prep.ActiveComponent; var edges = prep.Edges; var neighbors = prep.Neighbors;
            var free = prep.Free; int count = prep.Count; var chol = prep.Chol; double restEnergy = prep.RestEnergy; var energyScale = prep.EnergyScale;
            var positions = new Vector3d[n];
            for (int i = 0; i < n; ++i) positions[i] = activeComponent[i] ? rest[i] : Vector3d.Zero;
            foreach (var h in handles) {
                int i = toIndex[h.Key];
                if (!activeComponent[i]) continue;
                positions[i] = (h.Value - origins[i]) / scales[i];
                if (!positions[i].IsFinite) { result.Status = Status.NumericalRange; return result; }
            }
            var svd = new FastQuaternionSVD();
            if (initialPositions != null) {
                for (int i = 0; i < n; ++i) if (free[i] >= 0) {
                    positions[i] = (initialPositions[ids[i]] - origins[i]) / scales[i];
                    if (!positions[i].IsFinite) { result.Status = Status.NumericalRange; return result; }
                }
            } else {
                // Start from a per-component Procrustes rigid fit to the handles plus the harmonic interpolation of
                // the residual handle offsets (#2655). Components with fewer than 3 handles, collinear/degenerate
                // handles, or a pure translation fall back to R_0 = I (rigidBase = rest), which keeps the harmonic
                // displacement start bit-identical for pure translations and underconstrained components.
                var rigidBase = new Vector3d[n];
                for (int i = 0; i < n; ++i) rigidBase[i] = rest[i];
                for (int ci = 0; ci < prep.ComponentVertices.Length; ++ci) {
                    int[] ch = prep.ComponentHandles[ci];
                    Matrix3d rot; Vector3d cq, cp;
                    if (!TryFitRigidRotation(ch, rest, positions, svd, out rot, out cq, out cp))
                        continue;
                    int[] verts = prep.ComponentVertices[ci];
                    for (int vi = 0; vi < verts.Length; ++vi) {
                        int v = verts[vi];
                        rigidBase[v] = rot * (rest[v] - cq) + cp;
                    }
                }
                var ix = new double[count]; var iy = new double[count]; var iz = new double[count];
                foreach (var edge in edges) {
                    int a = edge.A, b = edge.B;
                    if (free[a] >= 0 && fixedVertex[b]) {
                        Vector3d d = edge.Weight * (positions[b] - rigidBase[b]);
                        ix[free[a]] += d.x; iy[free[a]] += d.y; iz[free[a]] += d.z;
                    }
                    if (free[b] >= 0 && fixedVertex[a]) {
                        Vector3d d = edge.Weight * (positions[a] - rigidBase[a]);
                        ix[free[b]] += d.x; iy[free[b]] += d.y; iz[free[b]] += d.z;
                    }
                }
                var dx = new double[count]; var dy = new double[count]; var dz = new double[count];
                chol.Solve(ix, dx); chol.Solve(iy, dy); chol.Solve(iz, dz);
                for (int i = 0; i < n; ++i) if (free[i] >= 0) {
                    int k = free[i]; positions[i] = rigidBase[i] + new Vector3d(dx[k], dy[k], dz[k]);
                    if (!positions[i].IsFinite) { result.Status = Status.NonFiniteResult; return result; }
                }
            }
            var rotations = new Matrix3d[n]; var trialRotations = new Matrix3d[n];
            for (int i = 0; i < n; ++i) rotations[i] = Matrix3d.Identity;
            var bx = new double[count]; var by = new double[count]; var bz = new double[count];
            var sx = new double[count]; var sy = new double[count]; var sz = new double[count];
            Status failure = Status.Success;

            // Local step: optimal proper rotation of every active vertex for the given positions, and the energy
            // E(p) = min_R E(p, R) they give. Returns false (and sets failure) when a quantity leaves the range.
            bool LocalStep(Vector3d[] pos, Matrix3d[] rotations, out double energy)
            {
                energy = double.NaN;
                // Each vertex reads the positions and writes only its own rotation, so the vertices run in parallel with the
                // bits of a serial loop. Of several failures the one of the lowest vertex counts, as in a serial loop.
                int failedVertex = int.MaxValue; Status failedStatus = Status.Success; object failureLock = new object();
                gParallel.ForRange(n, () => new FastQuaternionSVD(), (i, solver) => {
                    if (!activeComponent[i]) return;
                    Status status = VertexRotation(i, pos, rest, edges, neighbors, solver, ref rotations[i]);
                    if (status == Status.Success) return;
                    lock (failureLock) { if (i < failedVertex) { failedVertex = i; failedStatus = status; } }
                });
                if (failedStatus != Status.Success) { failure = failedStatus; return false; }
                double sum = 0;
                foreach (var edge in edges) {
                    Vector3d pab = pos[edge.A] - pos[edge.B], qab = rest[edge.A] - rest[edge.B];
                    sum += edge.Weight * ((pab - rotations[edge.A] * qab).LengthSquared + (pab - rotations[edge.B] * qab).LengthSquared);
                }
                if (!MathUtil.IsFinite(sum)) { failure = Status.NumericalRange; return false; } // finite input whose energy overflows
                energy = sum;
                return true;
            }

            // ResultInfo.Energy of the current positions and rotations. The solve minimizes and compares the unweighted sum energyNow.
            double ReportedEnergy(double energy)
            {
                if (energyScale == null) return energy / restEnergy;
                double sum = 0;
                foreach (var edge in edges) {
                    Vector3d pab = positions[edge.A] - positions[edge.B], qab = rest[edge.A] - rest[edge.B];
                    sum += energyScale[edge.A] * edge.Weight * ((pab - rotations[edge.A] * qab).LengthSquared + (pab - rotations[edge.B] * qab).LengthSquared);
                }
                return sum / restEnergy;
            }

            // Global step for the current rotations: the free coordinates of the minimizer, in three blocks of `count`.
            void GlobalStep(double[] target)
            {
                Array.Clear(bx, 0, count); Array.Clear(by, 0, count); Array.Clear(bz, 0, count);
                foreach (var edge in edges) {
                    int a = edge.A, b = edge.B;
                    Vector3d term = 0.5 * edge.Weight * ((rotations[a] + rotations[b]) * (rest[a] - rest[b]));
                    if (free[a] >= 0) {
                        Vector3d value = term + (fixedVertex[b] ? edge.Weight * positions[b] : Vector3d.Zero);
                        int k = free[a]; bx[k] += value.x; by[k] += value.y; bz[k] += value.z;
                    }
                    if (free[b] >= 0) {
                        Vector3d value = -term + (fixedVertex[a] ? edge.Weight * positions[a] : Vector3d.Zero);
                        int k = free[b]; bx[k] += value.x; by[k] += value.y; bz[k] += value.z;
                    }
                }
                chol.Solve(bx, sx); chol.Solve(by, sy); chol.Solve(bz, sz);
                for (int k = 0; k < count; ++k) { target[3 * k] = sx[k]; target[3 * k + 1] = sy[k]; target[3 * k + 2] = sz[k]; }
            }

            var freeIndex = new int[count];
            for (int i = 0; i < n; ++i) if (free[i] >= 0) freeIndex[free[i]] = i;
            var current = new double[3 * count];
            for (int k = 0; k < count; ++k) {
                Vector3d p = positions[freeIndex[k]]; current[3 * k] = p.x; current[3 * k + 1] = p.y; current[3 * k + 2] = p.z;
            }
            void Store(double[] source, Vector3d[] pos)
            {
                for (int k = 0; k < count; ++k) pos[freeIndex[k]] = new Vector3d(source[3 * k], source[3 * k + 1], source[3 * k + 2]);
            }

            // Anderson acceleration (Walker and Ni 2011) of the local/global fixed-point map G, safeguarded by the
            // energy as in Peng et al. 2018: a candidate that does not lower the energy is discarded, the history is
            // cleared and the plain G step is taken, so the energy never increases. When ||f_k||_2 grows over the
            // previous iterate (e.g. near a saddle or slow fold), extrapolation is skipped without clearing the
            // history so the plain step advances without wasting a rejected trial local step (#2655).
            int depth = Options.AccelerationDepth;
            var historyF = new List<double[]>(); var historyG = new List<double[]>();
            var plain = new double[3 * count]; var residual = new double[3 * count];
            var previousF = new double[3 * count]; var previousG = new double[3 * count]; bool havePrevious = false;
            double previousResidualNorm = double.PositiveInfinity;
            var candidate = new double[3 * count]; var trial = (Vector3d[])positions.Clone();
            double energyNow; double[] energyHistory = null;
            int qn = Options.QuasiNewtonHistory; int dim = 3 * count;
            QuasiNewtonMemory memory = null; double[] qnPrevX = null, qnPrevF = null, qnS = null, qnLs = null, qnDf = null, qnLdf = null, qnStep = null; bool qnHave = false;
            if (qn > 0) {
                memory = new QuasiNewtonMemory(qn, dim); qnPrevX = new double[dim]; qnPrevF = new double[dim]; qnS = new double[dim]; qnLs = new double[dim]; qnDf = new double[dim]; qnLdf = new double[dim]; qnStep = new double[dim];
                depth = 0;   // replaces the Anderson acceleration
            }
            // v -> L v on the free coordinates, the matrix of the global step (fixed neighbors contribute to the diagonal only).
            void LaplacianMultiply(double[] v, double[] o)
            {
                Array.Clear(o, 0, dim);
                foreach (var edge in edges) {
                    int a = free[edge.A], b = free[edge.B];
                    for (int c = 0; c < 3; ++c) {
                        double va = a >= 0 ? v[3 * a + c] : 0, vb = b >= 0 ? v[3 * b + c] : 0;
                        if (a >= 0) o[3 * a + c] += edge.Weight * (va - vb);
                        if (b >= 0) o[3 * b + c] += edge.Weight * (vb - va);
                    }
                }
            }
            if (!LocalStep(positions, rotations, out energyNow)) { result.Status = failure; return result; }
            for (int iter = 0; iter < maxIterations; ++iter) {
                GlobalStep(plain);
                double motion = 0;
                for (int k = 0; k < count; ++k) {
                    var step = new Vector3d(plain[3 * k] - current[3 * k], plain[3 * k + 1] - current[3 * k + 1], plain[3 * k + 2] - current[3 * k + 2]);
                    if (!new Vector3d(plain[3 * k], plain[3 * k + 1], plain[3 * k + 2]).IsFinite) { result.Status = Status.NonFiniteResult; return result; }
                    motion = Math.Max(motion, StableLength(step));
                    residual[3 * k] = step.x; residual[3 * k + 1] = step.y; residual[3 * k + 2] = step.z;
                }
                result.Iterations = iter + 1; result.Residual = motion; result.Energy = ReportedEnergy(energyNow);
                if (!MathUtil.IsFinite(motion)) { result.Status = Status.NonFiniteResult; return result; }
                if (motion <= Options.RelativeTolerance) {
                    result.Mesh = MakeMesh(ids, positions, origins, scales, handles);
                    result.Status = result.Mesh == null ? Status.NonFiniteResult : Status.Success;
                    return result;
                }
                if (Options.EnergyTolerance > 0) {
                    // energy history: energyHistory[iter % window] holds the energy `window` iterations ago when read before it is overwritten
                    int w = Options.EnergyWindow; if (energyHistory == null) energyHistory = new double[w];
                    bool stalled = iter >= w && energyHistory[iter % w] - energyNow <= Options.EnergyTolerance * energyNow;
                    energyHistory[iter % w] = energyNow;
                    if (stalled) {
                        result.Mesh = MakeMesh(ids, positions, origins, scales, handles);
                        result.Status = result.Mesh == null ? Status.NonFiniteResult : Status.Success;
                        result.StoppedOnEnergy = result.Mesh != null;
                        return result;
                    }
                }
                if (qn > 0) {
                    if (qnHave) {
                        for (int k = 0; k < dim; ++k) { qnDf[k] = residual[k] - qnPrevF[k]; qnS[k] = current[k] - qnPrevX[k]; }
                        if (QuasiNewtonPairProbe != null) QuasiNewtonPairProbe(iter, memory.Count, qnS, qnDf);
                        LaplacianMultiply(qnS, qnLs); LaplacianMultiply(qnDf, qnLdf);
                        memory.TryAdd(qnS, qnLs, qnDf, qnLdf); result.QuasiNewtonSkippedPairs = memory.SkippedPairs;
                    }
                    Array.Copy(current, qnPrevX, dim); Array.Copy(residual, qnPrevF, dim); qnHave = true;
                    bool took = false;
                    if (memory.Count > 0) {
                        memory.Direction(residual, qnStep);
                        double t = 1;
                        for (int tries = 0; tries <= Options.QuasiNewtonHalvings && !took; ++tries, t *= 0.5) {
                            for (int k = 0; k < dim; ++k) candidate[k] = current[k] - t * qnStep[k];
                            if (QuasiNewtonCandidateProbe != null) QuasiNewtonCandidateProbe(iter, tries, candidate);
                            Store(candidate, trial);
                            Array.Copy(rotations, trialRotations, n);
                            double energyCandidate; ++result.QuasiNewtonLocalSteps;
                            if (LocalStep(trial, trialRotations, out energyCandidate) && energyCandidate <= energyNow) {
                                took = true; energyNow = energyCandidate;
                                var swap = rotations; rotations = trialRotations; trialRotations = swap;
                                Array.Copy(candidate, current, dim); Array.Copy(trial, positions, n);
                            }
                        }
                        if (!took) { ++result.QuasiNewtonFallbacks; memory.Clear(); }
                    }
                    if (!took) {
                        Array.Copy(plain, current, dim);
                        Store(current, positions);
                        if (!LocalStep(positions, rotations, out energyNow)) { result.Status = failure; return result; }
                    }
                    continue;
                }
                bool residualGrew = false;
                if (depth > 0) {
                    // Scale by motion (> 0, finite) to avoid intermediate overflow or underflow in ||f_k||_2.
                    double scaledSumSq = 0;
                    for (int k = 0; k < residual.Length; ++k) {
                        double s = residual[k] / motion;
                        scaledSumSq += s * s;
                    }
                    double residualNorm = motion * Math.Sqrt(scaledSumSq);
                    // Compare against the immediately preceding iterate ||f_{k-1}||_2 (not a running minimum),
                    // so Anderson resumes as soon as the plain step begins shrinking ||f_k||_2 again after a bump.
                    residualGrew = havePrevious && residualNorm > previousResidualNorm;
                    previousResidualNorm = residualNorm;
                }
                if (depth > 0 && havePrevious) {
                    double[] dF = historyF.Count == depth ? Take(historyF) : new double[3 * count];
                    double[] dG = historyG.Count == depth ? Take(historyG) : new double[3 * count];
                    for (int k = 0; k < 3 * count; ++k) { dF[k] = residual[k] - previousF[k]; dG[k] = plain[k] - previousG[k]; }
                    historyF.Add(dF); historyG.Add(dG);
                }
                Array.Copy(residual, previousF, 3 * count); Array.Copy(plain, previousG, 3 * count); havePrevious = depth > 0;
                bool accelerated = false;
                if (!residualGrew && historyF.Count > 0 && TryAndersonCandidate(historyF, historyG, residual, plain, candidate)) {
                    if (CandidateProbe != null) CandidateProbe(iter, historyF.Count, candidate);
                    Store(candidate, trial);
                    double energyCandidate;
                    // The trial gets its own rotations (a zero covariance keeps the accepted ones). A candidate that
                    // leaves the numerical range is rejected like one that raises the energy; the plain step is safe.
                    Array.Copy(rotations, trialRotations, n);
                    if (LocalStep(trial, trialRotations, out energyCandidate) && energyCandidate <= energyNow) {
                        accelerated = true; energyNow = energyCandidate;
                        var swap = rotations; rotations = trialRotations; trialRotations = swap;
                        Array.Copy(candidate, current, 3 * count);
                        Array.Copy(trial, positions, n);
                    }
                }
                if (!accelerated) {
                    if (!residualGrew && historyF.Count > 0) { historyF.Clear(); historyG.Clear(); }
                    Array.Copy(plain, current, 3 * count);
                    Store(current, positions);
                    if (!LocalStep(positions, rotations, out energyNow)) { result.Status = failure; return result; }
                }
            }
            // A finite last iterate is useful to the caller even when the iteration budget is exhausted.
            result.Energy = ReportedEnergy(energyNow);
            result.Mesh = MakeMesh(ids, positions, origins, scales, handles);
            result.Status = result.Mesh == null ? Status.NonFiniteResult : Status.MaxIterations;
            return result;
        }

        /// <summary>
        /// Limited-memory inverse-Hessian approximation of <see cref="Settings.QuasiNewtonHistory"/>: pairs (s, y) with s the step and y the gradient change, in the metric of the
        /// Laplacian L (initial matrix L^-1). Stored as s, L s, y = -L df and L^-1 y = -df for the residual change df (gradient = -L f), so a direction needs only dot products.
        /// </summary>
        internal sealed class QuasiNewtonMemory
        {
            readonly int capacity, dim; readonly double[][] S, LS, Y, YT; readonly double[] rho, alpha;
            int head, count;
            public int SkippedPairs;
            public QuasiNewtonMemory(int capacity, int dim)
            {
                this.capacity = capacity; this.dim = dim;
                S = new double[capacity][]; LS = new double[capacity][]; Y = new double[capacity][]; YT = new double[capacity][];
                for (int i = 0; i < capacity; ++i) { S[i] = new double[dim]; LS[i] = new double[dim]; Y[i] = new double[dim]; YT[i] = new double[dim]; }
                rho = new double[capacity]; alpha = new double[capacity];
            }
            public int Count { get { return count; } }
            public void Clear() { head = 0; count = 0; }
            /// <summary>Adds the pair of step s (L s = ls) and residual change df (L df = ldf); rejected (counted in <see cref="SkippedPairs"/>) unless s^T y > 0 with y = -ldf and (s^T y)^2 > 1e-24 |s|^2 |y|^2.</summary>
            public bool TryAdd(double[] s, double[] ls, double[] df, double[] ldf)
            {
                double sy = 0, ss = 0, yy = 0;
                for (int k = 0; k < dim; ++k) { sy -= s[k] * ldf[k]; ss += s[k] * s[k]; yy += ldf[k] * ldf[k]; }
                if (!(sy > 0 && sy * sy > 1e-24 * ss * yy) || !MathUtil.IsFinite(sy)) { ++SkippedPairs; return false; }
                int slot;
                if (count == capacity) { slot = head; head = (head + 1) % capacity; } else { slot = (head + count) % capacity; ++count; }
                for (int k = 0; k < dim; ++k) { S[slot][k] = s[k]; LS[slot][k] = ls[k]; Y[slot][k] = -ldf[k]; YT[slot][k] = -df[k]; }
                rho[slot] = 1.0 / sy;
                return true;
            }
            /// <summary>Writes into <paramref name="qt"/> the step H g to subtract from the position, for the residual f (gradient g = -L f): qt starts as L^-1 g = -f and the two-loop recursion of Nocedal 1980 runs on it.</summary>
            public void Direction(double[] residual, double[] qt)
            {
                for (int k = 0; k < dim; ++k) qt[k] = -residual[k];
                for (int i = count - 1; i >= 0; --i) {
                    int p = (head + i) % capacity; double a = 0;
                    for (int k = 0; k < dim; ++k) a += LS[p][k] * qt[k];
                    a *= rho[p]; alpha[p] = a;
                    for (int k = 0; k < dim; ++k) qt[k] -= a * YT[p][k];
                }
                for (int i = 0; i < count; ++i) {
                    int p = (head + i) % capacity; double b = 0;
                    for (int k = 0; k < dim; ++k) b += Y[p][k] * qt[k];
                    b *= rho[p]; double c = alpha[p] - b;
                    for (int k = 0; k < dim; ++k) qt[k] += S[p][k] * c;
                }
            }
        }

        // Removes and returns the oldest history vector (its array is reused for the newest one).
        static double[] Take(List<double[]> history)
        {
            double[] oldest = history[0]; history.RemoveAt(0); return oldest;
        }

        static double Dot(double[] a, double[] b)
        {
            double s = 0;
            for (int i = 0; i < a.Length; ++i) s += a[i] * b[i];
            return s;
        }

        // x = g - sum gamma_j dG_j, gamma minimizing |f - sum gamma_j dF_j| (type II Anderson acceleration). The small
        // normal equations get a relative ridge; false when they are not positive definite or the result is not finite.
        static bool TryAndersonCandidate(List<double[]> dF, List<double[]> dG, double[] f, double[] g, double[] x)
        {
            int m = dF.Count;
            var a = new double[m, m]; var rhs = new double[m];
            for (int i = 0; i < m; ++i) {
                for (int j = 0; j <= i; ++j) { double d = Dot(dF[i], dF[j]); a[i, j] = d; a[j, i] = d; }
                rhs[i] = Dot(dF[i], f);
            }
            double trace = 0;
            for (int i = 0; i < m; ++i) trace += a[i, i];
            if (!(trace > 0) || !MathUtil.IsFinite(trace)) return false;
            for (int i = 0; i < m; ++i) a[i, i] += 1e-10 * trace / m;
            // Cholesky of the m x m system in place.
            for (int j = 0; j < m; ++j) {
                double d = a[j, j];
                for (int k = 0; k < j; ++k) d -= a[j, k] * a[j, k];
                if (!(d > 0)) return false;
                a[j, j] = Math.Sqrt(d);
                for (int i = j + 1; i < m; ++i) {
                    double s = a[i, j];
                    for (int k = 0; k < j; ++k) s -= a[i, k] * a[j, k];
                    a[i, j] = s / a[j, j];
                }
            }
            var gamma = new double[m];
            for (int i = 0; i < m; ++i) {
                double s = rhs[i];
                for (int k = 0; k < i; ++k) s -= a[i, k] * gamma[k];
                gamma[i] = s / a[i, i];
            }
            for (int i = m - 1; i >= 0; --i) {
                double s = gamma[i];
                for (int k = i + 1; k < m; ++k) s -= a[k, i] * gamma[k];
                gamma[i] = s / a[i, i];
            }
            for (int k = 0; k < x.Length; ++k) {
                double v = g[k];
                for (int j = 0; j < m; ++j) v -= gamma[j] * dG[j][k];
                if (!MathUtil.IsFinite(v)) return false;
                x[k] = v;
            }
            return true;
        }

        // Fit an optimal proper rotation R_0 (det = +1) mapping rest handle positions to target handle positions for
        // one active positive-weight component, in normalized coordinates. Returns false (falling back to R_0 = I)
        // when there are fewer than 3 handles, the motion is a pure translation within rounding, either handle set is
        // collinear/degenerate, the cross-covariance has rank < 2, or any intermediate leaves the finite range.
        static bool TryFitRigidRotation(int[] compHandles, Vector3d[] rest, Vector3d[] positions, FastQuaternionSVD svd,
                                        out Matrix3d rot, out Vector3d cq, out Vector3d cp)
        {
            rot = Matrix3d.Identity; cq = Vector3d.Zero; cp = Vector3d.Zero;
            int m = compHandles.Length;
            if (m < 3) return false;

            // Pure translation check: keep the existing harmonic start bit-identical when all handle displacements agree.
            // Scaling only by 64 * eps * posScale avoids swallowing genuine rigid rotations at large translations (e.g. 1e12 * scale).
            Vector3d d0 = positions[compHandles[0]] - rest[compHandles[0]];
            double maxDispDiff = 0, posScale = 1.0;
            for (int j = 0; j < m; ++j) {
                int v = compHandles[j];
                posScale = Math.Max(posScale, MaxAbs(positions[v]));
                maxDispDiff = Math.Max(maxDispDiff, MaxAbs((positions[v] - rest[v]) - d0));
            }
            if (!MathUtil.IsFinite(maxDispDiff) || !MathUtil.IsFinite(posScale) ||
                maxDispDiff <= Math.Max(1e-12, 64.0 * MathUtil.Epsilon * posScale))
                return false;

            for (int j = 0; j < m; ++j) {
                int v = compHandles[j];
                cq += rest[v];
                cp += positions[v];
            }
            cq /= m; cp /= m;
            if (!cq.IsFinite || !cp.IsFinite) return false;

            double qScale = 0, pScale = 0;
            for (int j = 0; j < m; ++j) {
                int v = compHandles[j];
                qScale = Math.Max(qScale, MaxAbs(rest[v] - cq));
                pScale = Math.Max(pScale, MaxAbs(positions[v] - cp));
            }
            if (!(qScale > 0) || !(pScale > 0) || !MathUtil.IsFinite(qScale) || !MathUtil.IsFinite(pScale))
                return false;

            if (AreCollinear(compHandles, rest, cq, qScale) || AreCollinear(compHandles, positions, cp, pScale))
                return false;

            Matrix3d cov = Matrix3d.Zero;
            for (int j = 0; j < m; ++j) {
                int v = compHandles[j];
                Vector3d dq = (rest[v] - cq) / qScale;
                Vector3d dp = (positions[v] - cp) / pScale;
                for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c)
                    cov[r, c] += dp[r] * dq[c];
            }
            double maxC = 0;
            for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) maxC = Math.Max(maxC, Math.Abs(cov[r, c]));
            if (!(maxC > 0) || !MathUtil.IsFinite(maxC)) return false;
            for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) cov[r, c] /= maxC;

            svd.Solve(cov, jacobiIters: 20);
            // Rank >= 2 uniquely determines the proper rotation in SO(3) (including coplanar handle sets).
            if (!(Math.Abs(svd.S.y) > 1e-6 * Math.Abs(svd.S.x)) || !MathUtil.IsFinite(svd.S.x) || !MathUtil.IsFinite(svd.S.y))
                return false;

            rot = svd.U.ToRotationMatrix() * svd.V.Conjugate().ToRotationMatrix();
            for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c)
                if (!MathUtil.IsFinite(rot[r, c])) return false;
            return true;
        }

        static bool AreCollinear(int[] compHandles, Vector3d[] pts, Vector3d center, double scale)
        {
            Vector3d dir = Vector3d.Zero;
            double maxLenSq = 0;
            for (int j = 0; j < compHandles.Length; ++j) {
                Vector3d v = (pts[compHandles[j]] - center) / scale;
                double l2 = v.LengthSquared;
                if (l2 > maxLenSq) { maxLenSq = l2; dir = v; }
            }
            dir /= StableLength(dir);
            double maxPerp = 0;
            for (int j = 0; j < compHandles.Length; ++j) {
                Vector3d v = (pts[compHandles[j]] - center) / scale;
                maxPerp = Math.Max(maxPerp, StableLength(v.Cross(dir)));
            }
            return !(maxPerp > 1e-6) || !MathUtil.IsFinite(maxPerp);
        }

        DMesh3 MakeMesh(List<int> ids, Vector3d[] positions, Vector3d[] origins, double[] scales,
                        IReadOnlyDictionary<int, Vector3d> handles)
        {
            var output = new Vector3d[ids.Count];
            for (int i = 0; i < ids.Count; ++i) {
                Vector3d target;
                output[i] = handles.TryGetValue(ids[i], out target) ? target : origins[i] + scales[i] * positions[i];
                if (!output[i].IsFinite) return null;
            }
            var copy = new DMesh3(Mesh);
            for (int i = 0; i < ids.Count; ++i) copy.SetVertex(ids[i], output[i]);
            if (copy.HasVertexNormals || copy.NormalsLeftOut) MeshNormals.QuickCompute(copy);
            return copy;
        }
    }
}
