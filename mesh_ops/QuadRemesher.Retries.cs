// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using g3.CoreMathPort;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using System.Collections.Generic;
using g3;

// Quad remesher: checks of an open or refused result and the retries on refined or remeshed copies
namespace gs
{
    public partial class QuadRemesher
    {
        /// <summary>
        /// #2338: why the result of a closed input is open, null if it is closed (and for no result). Open is a boundary of the polygon mesh
        /// ("N boundary vertices"), or a closed polygon mesh whose triangulation (DPolyMesh.ToDMesh3, the triangles a caller gets) skips a face
        /// or leaves an edge with one triangle: eg a hexagon folded over an edge that two other faces share, so that every ear of it is blocked,
        /// its cut repeats that edge and DMesh3 refuses the triangles of one face. Topology only (the triangulation's comparisons are the same
        /// at every power-of-two scale), O(faces)
        /// </summary>
        internal static string OpenReason(DPolyMesh r)
        {
            return OpenReason(r, out int _);
        }

        internal static string OpenReason(DPolyMesh r, out int euler)
        {
            euler = 0;
            if (r == null) return null;
            PolyMeshMetrics pm = PolyMeshMetrics.Compute(r);
            euler = pm.EulerCharacteristic;
            int boundary = pm.BoundaryVertices;
            if (boundary > 0) return boundary + " boundary vertices";
            var skipped = new List<int>();
            DMesh3 tris = r.ToDMesh3(out int[] _, skipped);
            int openEdges = 0;
            foreach (int e in tris.BoundaryEdgeIndices()) ++openEdges;
            if (skipped.Count == 0 && openEdges == 0) return null;
            return "closed as polygons, but their triangulation (DPolyMesh.ToDMesh3) is open: skipped faces " + skipped.Count + ", open edges " + openEdges;
        }

        /// <summary>
        /// The least share of an open input's total area that the faces of a Success cover: one half (area-weighted over the components,
        /// so a small component below the lattice size may stay uncovered while the rest passes; the retry is triggered per component).
        /// Derivation: the boundary of an open input is a lattice constraint (PositionField), so a run whose mesh edges are well below the target
        /// covers the input except for the cells that the boundary cuts, a strip along it; on height grids (flat and curved, 4 to 32 cells
        /// across) at targets of 0.03 to 0.4 of the side, the run on the refined copy covers 0.99 to 1.0 at every one. A run whose mesh edges
        /// exceed the target skips lattice lines: 0.004 to 0.77 there (the 8 x 8 grid of #2063: 1 face, 0.4 % of it). Coverage is not a
        /// separator of the two: a coarse run can cover 0.5 to 0.77, so such a run is retried (below OpenRetryCoverage) and the better run kept.
        /// The threshold of the status is the bound a result must meet whatever its cause: below half of the surface, the faces are not a
        /// remeshing of the input, and the failures of #2063 (a few faces where a hundred belong) are far below it.
        /// </summary>
        public const double MinOpenCoverage = 0.5;

        /// <summary> the status test of an open input's total coverage: at least MinOpenCoverage; false for NaN </summary>
        internal static bool CoversEnough(double totalCoverage) { return totalCoverage >= MinOpenCoverage; }

        /// <summary>
        /// An open input whose first run covers less than this share (of a component, see Compute) is run once more on the refined copy:
        /// 0.9, below the 0.97 to 1.0 of the runs whose mesh edges are well below the target (where RefinedCopy makes no copy anyway: no edge
        /// above half the target) and above the 0.5 to 0.77 of the coarse runs that the refined copy covers (0.99 to 1.0)
        /// </summary>
        internal const double OpenRetryCoverage = 0.9;

        /// <summary>
        /// The share of the mesh's area that the faces cover, the least over the mesh's connected components: per component, the area of the
        /// faces (each fanned from its first vertex) whose centroid is nearest to a triangle of that component, over the component's area (so a
        /// component without faces is not hidden by a large one that has them; a component of zero area is not counted). total: the area of
        /// those faces over the area of the mesh (area-weighted). 0 without a result or area. Ratios of sums of products: the same bits at every
        /// power-of-two scale
        /// </summary>
        internal static double Coverage(DPolyMesh r, DMesh3 mesh, out double total)
        {
            return Coverage(r, mesh, out total, out int _);
        }

        internal static double Coverage(DPolyMesh r, DMesh3 mesh, out double total, out int inputComponents)
        {
            total = 0;
            inputComponents = 0;
            if (r == null) return 0;
            var mcc = new MeshConnectedComponents(mesh);
            mcc.FindConnectedT();
            int nc = mcc.Count;
            inputComponents = nc;
            if (nc == 0) return 0;
            var compOf = new int[mesh.MaxTriangleID];
            var meshArea = new double[nc];
            for (int c = 0; c < nc; ++c)
                foreach (int t in mcc[c].Indices) { compOf[t] = c; meshArea[c] += mesh.GetTriArea(t); }
            DMeshAABBTree3 tree = nc > 1 ? new DMeshAABBTree3(mesh, true) : null;
            var faceArea = new double[nc];
            for (int f = 0; f < r.FaceCount; ++f) {
                int n = r.FaceVertexCount(f);
                Vector3d p0 = r.GetVertex(r.GetFaceVertex(f, 0)), centroid = p0;
                double a = 0;
                for (int k = 1; k < n; ++k) {
                    Vector3d pk = r.GetVertex(r.GetFaceVertex(f, k));
                    centroid += pk;
                    if (k + 1 < n) a += 0.5 * (pk - p0).Cross(r.GetVertex(r.GetFaceVertex(f, k + 1)) - p0).Length;
                }
                int comp = 0;
                if (tree != null) {
                    int t = tree.FindNearestTriangle(centroid / n);
                    if (t == DMesh3.InvalidID) continue;
                    comp = compOf[t];
                }
                faceArea[comp] += a;
            }
            double least = double.MaxValue, faces = 0, all = 0;
            for (int c = 0; c < nc; ++c) {
                faces += faceArea[c]; all += meshArea[c];
                if (meshArea[c] > 0) least = Math.Min(least, faceArea[c] / meshArea[c]);
            }
            total = all > 0 ? faces / all : 0;
            return least == double.MaxValue ? 0 : least;
        }

        // the rounds of RefinedCopy without the longest edge's squared length halving after which the copy is given up (copies that finish have at most 7 in about 10,000 random ones, 4 in 900 of the tests, 0 on 10 Thingi10K models)
        internal const int MaxStalledRounds = 32;

        /// <summary>
        /// A copy of the mesh whose edges are at most maxEdge long, by midpoint splits (the longest edge first, ties by edge id), or null if
        /// no edge is longer than maxEdge or the copy would exceed its size budget (4 times the input's triangles plus 250000; checked before
        /// the splits with an estimate of 8 triangles per maxEdge^2 of area, and during them, where the limit is 4 times the larger of that estimate and the input's triangles plus 4 per maxEdge of edge length, plus 1000: #2227). Midpoints are exact under power of two scalings, and the order of the splits depends on the lengths and ids only,
        /// so the copy is deterministic and the same at every 2^k scale up to the scaling. Vertex ids of the input are kept. Edges whose triangles are all degenerate stay. Null too if
        /// the splits only give new edges as long (MaxStalledRounds): such a copy would grow over its size budget.
        /// </summary>
        internal static DMesh3 RefinedCopy(DMesh3 mesh, double maxEdge, out int splits)
        {
            return RefinedCopy(mesh, maxEdge, out splits, out int _);
        }

        /// <summary>As above; workTriangles is the largest triangle count the working copy reached, also in a run that gives up (the deterministic measure of the work done: a test bounds it, not the time).</summary>
        internal static DMesh3 RefinedCopy(DMesh3 mesh, double maxEdge, out int splits, out int workTriangles)
        {
            splits = 0;
            workTriangles = 0;
            double max2 = maxEdge * maxEdge;
            if (!(max2 > 0) || double.IsInfinity(max2)) return null;
            bool any = false;
            foreach (int e in mesh.EdgeIndices())
                if (EdgeLengthSquared(mesh, e) > max2) { any = true; break; }
            if (!any) return null;
            // the size budget: the copy has some 4 to 8 triangles per maxEdge^2 of area (measured on boxes and Boolean results), and the second run
            // costs about 25 microseconds per triangle; above 4 times the input plus 250000 triangles (some 5 s more) the copy is not made, so a
            // target far below the mesh size stays the fast NoFaces of the first run (#1812 review)
            double area = 0;
            foreach (int t in mesh.TriangleIndices()) area += mesh.GetTriArea(t);
            double budget = 4.0 * mesh.TriangleCount + 250000;
            double estimate = mesh.TriangleCount + 8 * (area / max2);
            if (!(estimate <= budget)) return null;
            // (#2227: the copy of a mesh with needle triangles, whose edges stay as they are, can keep regenerating long edges: 130000
            // triangles and 40 s for an input of 52 triangles where the estimate says 4500. The copies of 113 closed inputs had up to 2.45 times
            // the estimate; at 4 times and 1000 triangles the copy is given up, as one over the budget. The estimate of needle triangles
            // (a strip of 1 x 1e-9: area 0) is the other one, 4 triangles per bound along their edges)
            double edgeSum = 0;
            foreach (int e in mesh.EdgeIndices()) edgeSum += Math.Sqrt(EdgeLengthSquared(mesh, e)) / maxEdge;
            double cap = Math.Min(budget, 4 * Math.Max(estimate, mesh.TriangleCount + 4 * edgeSum) + 1000);
            var m = new DMesh3(mesh);
            var failed = new HashSet<int>();
            var longEdges = new List<KeyValuePair<double, int>>();
            double longest = double.MaxValue; int stalled = 0;
            while (true) {
                longEdges.Clear();
                foreach (int e in m.EdgeIndices()) {
                    double l2 = EdgeLengthSquared(m, e);
                    if (l2 > max2 && !failed.Contains(e)) longEdges.Add(new KeyValuePair<double, int>(l2, e));
                }
                if (longEdges.Count == 0) break;
                longEdges.Sort((x, y) => x.Key != y.Key ? y.Key.CompareTo(x.Key) : x.Value.CompareTo(y.Value));
                // (#3342: next to an edge that stays as it is, the split of an edge gives another one of its length, without end: 4 edges in each of
                // 6500 rounds and 11 s up to the cap, where the copy is given up. A round splits every long edge, so otherwise the longest one halves within a few)
                if (longEdges[0].Key < 0.5 * longest) { longest = longEdges[0].Key; stalled = 0; }
                else if (++stalled >= MaxStalledRounds) { splits = 0; return null; }
                foreach (var kv in longEdges) {
                    int e = kv.Value;
                    if (!m.IsEdge(e) || !(EdgeLengthSquared(m, e) > max2)) continue;
                    // the midpoint of an edge whose triangles are all degenerate (the test of the cross field, TriangleFrame.Degenerate)
                    // would be a vertex with only degenerate triangles, which the cross field refuses (CrossFieldStatus.InvalidMesh): such an
                    // edge stays as it is
                    if (OnlyDegenerateTriangles(m, e)) { failed.Add(e); continue; }
                    DMesh3.EdgeSplitInfo info;
                    if (m.SplitEdge(e, out info) != MeshResult.Ok) { failed.Add(e); continue; }
                    ++splits;
                    workTriangles = m.TriangleCount;
                    if (m.TriangleCount > cap) { splits = 0; return null; }
                }
            }
            return m;
        }

        /// <summary>
        /// The last run of a closed input whose result does not close (#2535: on 850 closed Thingi10K models the default run closes 14 %, the run on an
        /// isotropic copy 57 %): the extraction links lattice points of the input's vertices, which the long thin triangles of a CAD tessellation or a
        /// Boolean result break. Runs the whole of ComputeCore on RemeshedCopy of the input (its own refined copy and hole fallback included, no further remeshed copy) and takes the run if it succeeds, closes as polygons and as triangles
        /// (judged by openOf), has the Euler characteristic of the input (a remesh that collapses a thin handle changes it: 22 of 486 successes on the
        /// corpus) and covers at least MinOpenCoverage of the input's area (measured on the input, not on the copy); then Positions and the pure-quad repair refer to that copy, the stage times are those of all runs, and RemeshedRun is true.
        /// Returns whether the run was taken; if not, nothing of this instance changes.
        /// </summary>
        bool TryRemeshedRun(DMesh3 caller)
        {
            if (Cancellation.IsCancellationRequested) return false;
            progressReporter?.BeginStage("retry_remesh", 0);
            if (Cancellation.IsCancellationRequested) return false;
            var sw = System.Diagnostics.Stopwatch.StartNew();
            RemeshedCopyAngleProbe?.Invoke(RemeshedCopyFeatureAngle);
            bool shares = SharesCopyRuns, withPlain = RemeshedCopyKeepsWalls;
            // (the copy that keeps thin walls first; if its run is not taken, the plain copy, so that no input loses the result it has without the option)
            for (int walls = RemeshedCopyKeepsWalls ? 1 : 0; walls >= 0; --walls) {
                if (Cancellation.IsCancellationRequested) return false;
                double secondsBefore = sw.Elapsed.TotalSeconds;     // (a run that was not taken)
                Task<QuadRemesher> made = null;
                bool found = shares && shared.CopyRuns[walls].TryGetValue(sharedScale, out made);
                if (found) ++shared.Taken;
                QuadRemesher second = found ? made.GetAwaiter().GetResult() : CopyRun(caller, walls == 1);
                if (shares && walls == 0 && withPlain) shared.CopyRuns[0][sharedScale] = found ? made : Task.FromResult(second);     // (the run without RemeshedCopyKeepsWalls needs it again)
                else if (found) shared.CopyRuns[walls].Remove(sharedScale);
                if (Cancellation.IsCancellationRequested) return false;
                if (second == null) continue;
                Adopt(second, caller, secondsBefore + second.copySeconds);
                second.ClearSeconds();
                if (walls == 1 && wallRunsTaken != null) wallRunsTaken[0]++;
                RemeshedRun = true;
                return true;
            }
            return false;
        }

        // whether a closed input is run on a remeshed copy: the steps before gave no closed result
        bool NeedsCopyRun(string open) { return RemeshRetry && (open != null || Status == QuadRemeshStatus.NoFaces); }

        // the run of TryRemeshedRun on one of the two copies; null if it is not taken. Changes nothing of this instance
        QuadRemesher CopyRun(DMesh3 caller, bool keepWalls)
        {
            if (Cancellation.IsCancellationRequested) return null;
            var sw = System.Diagnostics.Stopwatch.StartNew();
            DMesh3 copy = RemeshedCopy(caller, 0.5 * TargetEdgeLength, RemeshedCopyFeatureAngle, keepWalls, Parallel, ahead, Cancellation);
            double seconds = sw.Elapsed.TotalSeconds;
            if (RemeshedCopyProbe != null) copy = RemeshedCopyProbe(copy, keepWalls);
            if (copy == null) return null;
            var second = (QuadRemesher)MemberwiseClone();
            second.Mesh = copy;
            second.Progress = null;
            second.progressReporter = null;
            second.RemeshRetry = false;
            second.RetryAdaptedEdge = false;     // (the adapted edge is judged on the input, not on its remeshed copy)
            second.RetryAlignCreases = false;     // (the crease ladder is the last tier of the top level only)
            second.ComputeCore();       // (the whole run on the copy: its own refined copy and hole fallback, but no third level)
            RemeshedRunProbe?.Invoke(second, keepWalls);
            if (second.Status != QuadRemeshStatus.Success || RemeshedRefusal(second.Result, caller, OpenReason(second.Result)) != null) return null;
            second.copySeconds = seconds;
            return second;
        }

        /// <summary>
        /// Takes the result and the state of a successful second run (all fields of it), keeping this instance's own options and mesh; the stage
        /// times add up, the refinement time also gets extraSeconds (the remesh before the run)
        /// </summary>
        void Adopt(QuadRemesher second, DMesh3 caller, double extraSeconds)
        {
            double f = FieldSeconds, ps = PositionSeconds, e = ExtractSeconds, rs = RefinementSeconds, edge = TargetEdgeLength; int splits = RefinementSplits;
            bool retry = RemeshRetry, finer = RetryFinerScales, adapted = RetryAdaptedEdge, align = AlignCreases, ladder = RetryAlignCreases; double angleDeg = CreaseAngleDegrees; bool walls = RemeshedCopyKeepsWalls; double factor = sharedScale; CancellationToken own = ahead;
            IProgress<OperationProgress> ownProgress = Progress; CancellationToken ownCancel = Cancellation; StageProgressReporter ownReporter = progressReporter;
            foreach (System.Reflection.FieldInfo fi in typeof(QuadRemesher).GetFields(System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic))
                fi.SetValue(this, fi.GetValue(second));
            Mesh = caller;
            TargetEdgeLength = edge;
            RemeshRetry = retry;
            RetryFinerScales = finer;
            RetryAdaptedEdge = adapted;
            AlignCreases = align; RetryAlignCreases = ladder; CreaseAngleDegrees = angleDeg;
            RemeshedCopyKeepsWalls = walls; sharedScale = factor; ahead = own;
            Progress = ownProgress; Cancellation = ownCancel; progressReporter = ownReporter;
            RefinementSplits = splits;
            FieldSeconds += f; PositionSeconds += ps; ExtractSeconds += e; RefinementSeconds = rs + extraSeconds;
        }

        /// <summary>
        /// The run of RetryAdaptedEdge: TargetEdgeLength replaced by twice the area-weighted 5th percentile of the wall thickness of the input, within [AdaptedEdgeFloor times the
        /// diagonal, TargetEdgeLength]; false (nothing of this instance changes) if the edge would not drop by more than 3 %, if the thickness cannot be computed, or if the run
        /// does not close as RemeshedRefusal judges it (the run has its own fallbacks and RetryFinerScales if set, no further adapted level)
        /// </summary>
        bool TryAdaptedRun(DMesh3 caller, Func<DPolyMesh, string> openOf)
        {
            if (Cancellation.IsCancellationRequested) return false;
            progressReporter?.BeginStage("retry_adapted", 0);
            if (Cancellation.IsCancellationRequested) return false;
            double edge = AdaptedEdge(caller);
            if (Cancellation.IsCancellationRequested) return false;
            if (!(edge > 0) || !(edge <= 0.97 * TargetEdgeLength)) return false;
            var second = (QuadRemesher)MemberwiseClone();
            second.Progress = null;
            second.progressReporter = null;
            second.TargetEdgeLength = edge;
            second.sharedScale = double.NaN;
            second.RetryAdaptedEdge = false;     // (no further level)
            second.RetryAlignCreases = false;     // (the crease ladder is the last tier of the top level only)
            second.ComputeCore();
            AdaptedRunProbe?.Invoke(second);
            if (second.Status != QuadRemeshStatus.Success || RemeshedRefusal(second.Result, caller, second.Result == null ? null : openOf(second.Result)) != null) {
                failedAdaptedEdge = edge;
                return false;
            }
            Adopt(second, caller, 0);
            AdaptedEdgeLength = edge;
            return true;
        }

        /// <summary> The runs of RetryAlignCreases (see there); false (nothing of this instance changes) if no rung closes </summary>
        bool TryAlignCreasesLadder(DMesh3 caller, Func<DPolyMesh, string> openOf)
        {
            if (AlignCreasesLadder == null || Cancellation.IsCancellationRequested) return false;
            progressReporter?.BeginStage("retry_creases", 0);
            if (Cancellation.IsCancellationRequested) return false;
            foreach (double angle in AlignCreasesLadder) {
                if (Cancellation.IsCancellationRequested) return false;
                if (!(angle > 0) || double.IsInfinity(angle)) continue;
                var second = (QuadRemesher)MemberwiseClone();
                second.Progress = null;
                second.progressReporter = null;
                second.AlignCreases = true;
                second.sharedScale = double.NaN;
                second.CreaseAngleDegrees = angle;
                second.RetryAlignCreases = false;     // (no further level)
                second.ComputeCore();
                AlignCreasesRunProbe?.Invoke(second, angle);
                if (second.Status != QuadRemeshStatus.Success || RemeshedRefusal(second.Result, caller, second.Result == null ? null : openOf(second.Result)) != null) continue;
                Adopt(second, caller, 0);
                AlignCreasesRung = angle;
                return true;
            }
            return false;
        }

        /// <summary> (tests) the feature angle of the remeshed copy of the retry on a remeshed copy: CreaseAngleDegrees with AlignCreases and FeaturePreservingRemeshedCopy, else -1 (plain copy) </summary>
        internal double RemeshedCopyFeatureAngle => FeaturePreservingRemeshedCopy && AlignCreases ? CreaseAngleDegrees : -1;

        /// <summary> (tests) called with the feature angle (-1: none) of the remeshed copy of the retry on a remeshed copy; null (default) changes nothing </summary>
        internal Action<double> RemeshedCopyAngleProbe;

        /// <summary> (tests) called with each run on a remeshed copy, and whether that copy keeps walls, before the result is judged, so that a test can replace the result; null (default) changes nothing </summary>
        internal Action<QuadRemesher, bool> RemeshedRunProbe;
        /// <summary> (tests) called with each remeshed copy (null: it could not be made) and whether it keeps walls; its return value is used instead; null (default) changes nothing </summary>
        internal Func<DMesh3, bool, DMesh3> RemeshedCopyProbe;

        /// <summary> (tests) called with the run of a rung of RetryAlignCreases and its angle before the result is judged, so that a test can replace the result; null (default) changes nothing </summary>
        internal Action<QuadRemesher, double> AlignCreasesRunProbe;

        /// <summary> (tests) called with the run of RetryAdaptedEdge before its result is judged, so that a test can replace the result of a run that succeeded; null (default) changes nothing </summary>
        internal Action<QuadRemesher> AdaptedRunProbe;

        /// <summary> (tests) called with a run of RetryFinerScales and its scale factor before the result is judged, so that a test can replace the result; null (default) changes nothing </summary>
        internal Action<QuadRemesher, double> FinerRunProbe;

        /// <summary> (tests) how often AdaptedEdge ran on this thread: once per Compute() that reaches the last resort, never in the runs it makes itself </summary>
        [ThreadStatic] internal static int AdaptedEdgeCalls;

        /// <summary> (tests) the adapted target edge of RetryAdaptedEdge for a mesh (see there), for the settings of this instance </summary>
        internal double AdaptedEdgeFor(DMesh3 mesh) => AdaptedEdge(mesh);

        DMesh3 cachedWallMesh;
        double cachedWallP05 = -1;
        double failedAdaptedEdge;

        /// <summary> the adapted target edge of RetryAdaptedEdge (see there); 0 if the wall thickness of the input cannot be computed or the floor is not positive and finite </summary>
        double AdaptedEdge(DMesh3 caller)
        {
            ++AdaptedEdgeCalls;
            if (!(AdaptedEdgeFloor > 0) || double.IsInfinity(AdaptedEdgeFloor)) return 0;
            double twoP05 = WallThicknessP05Cached(caller);
            if (!(twoP05 > 0)) return 0;
            return Math.Min(TargetEdgeLength, Math.Max(AdaptedEdgeFloor * caller.GetBounds().DiagonalLength, twoP05));
        }

        double WallThicknessP05Cached(DMesh3 caller)
        {
            if (ReferenceEquals(cachedWallMesh, caller) && cachedWallP05 >= 0)
                return cachedWallP05;
            double v = WallThicknessP05Edge(caller, Cancellation);
            if (!Cancellation.IsCancellationRequested) {
                cachedWallMesh = caller;
                cachedWallP05 = v;
            }
            return v;
        }

        /// <summary> twice the area-weighted 5th percentile of the inscribed-sphere wall thickness of caller; 0 if unavailable, cancelled, or non-finite </summary>
        internal static double WallThicknessP05Edge(DMesh3 caller, CancellationToken cancel = default(CancellationToken))
        {
            DMesh3 copy = new DMesh3(caller);
            var wt = new MeshWallThickness(copy) {
                Method = MeshWallThickness.Methods.InscribedSphere,
                ComputeVertices = false,
                CancelF = cancel.CanBeCanceled ? () => cancel.IsCancellationRequested : (Func<bool>)(() => false)
            };
            if (!wt.Compute() || cancel.IsCancellationRequested) return 0;
            var items = new List<KeyValuePair<double, double>>();      // (thickness, area)
            double total = 0;
            foreach (int t in copy.TriangleIndices()) {
                double th = wt.TriangleThickness[t];
                if (!(th > 0) || double.IsInfinity(th)) continue;
                double area = copy.GetTriArea(t);
                if (!(area > 0) || double.IsInfinity(area)) continue;
                items.Add(new KeyValuePair<double, double>(th, area)); total += area;
            }
            if (items.Count == 0 || !(total > 0) || !MathUtil.IsFinite(total)) return 0;
            items.Sort((x, y) => { int c = x.Key.CompareTo(y.Key); return c != 0 ? c : x.Value.CompareTo(y.Value); });
            double acc = 0, p05 = items[items.Count - 1].Key;
            foreach (var it in items) { acc += it.Value; if (acc >= 0.05 * total) { p05 = it.Key; break; } }
            double twoP05 = 2.0 * p05;
            return MathUtil.IsFinite(twoP05) && twoP05 > 0 ? twoP05 : 0;
        }

        void SetThinWallHint(int scaleExponent)
        {
            if (Status != QuadRemeshStatus.NoFaces && Status != QuadRemeshStatus.NotClean) return;
            if (!ClosedOutputGuard || Field != null || Frames != null || Cancellation.IsCancellationRequested || Mesh == null || Mesh.TriangleCount == 0 || !Mesh.IsClosed()) return;
            double suggested;
            try {
                suggested = WallThicknessP05Cached(Mesh);
            } catch {
                ResetResults();
                throw;
            }
            if (Cancellation.IsCancellationRequested) { ResetResults(); Fail(QuadRemeshStatus.Cancelled, "cancelled"); return; }
            if (!(suggested > 0) || !(suggested <= 0.97 * TargetEdgeLength)) return;
            double triedAdapted = AdaptedEdgeLength > 0 ? AdaptedEdgeLength : failedAdaptedEdge;
            if (triedAdapted > 0 && !(suggested < triedAdapted)) return;
            double scaledSuggested = scaleExponent == 0 ? suggested : ExactPoint3.ScaleB(suggested, scaleExponent);
            if (!(scaledSuggested > 0) || !MathUtil.IsFinite(scaledSuggested)) return;
            SuggestedEdgeLength = suggested;
            double ratio = suggested / TargetEdgeLength;
            string hint = "thin walls: try " + ratio.ToString("G3", System.Globalization.CultureInfo.InvariantCulture) + " times TargetEdgeLength (see SuggestedEdgeLength)";
            Error = string.IsNullOrEmpty(Error) ? hint : Error + "; " + hint;
        }

        /// <summary> The finer runs of RetryFinerScales: the first of 0.85 and 0.7 times TargetEdgeLength that closes with the input's Euler characteristic and component count is taken (see RemeshedRefusal); false: nothing of this instance changes </summary>
        bool TryFinerRun(DMesh3 caller, Func<DPolyMesh, string> openOf)
        {
            if (Cancellation.IsCancellationRequested) return false;
            progressReporter?.BeginStage("retry_finer", 0);
            if (Cancellation.IsCancellationRequested) return false;
            foreach (double scale in new[] { 0.85, 0.7 }) {
                if (Cancellation.IsCancellationRequested) return false;
                var second = (QuadRemesher)MemberwiseClone();
                second.Progress = null;
                second.progressReporter = null;
                second.TargetEdgeLength = TargetEdgeLength * scale;
                second.RetryFinerScales = false;     // (no further level)
                second.sharedScale = double.NaN;
                second.RetryAdaptedEdge = false;     // (the last resort of the adapted edge comes after this one)
                second.RetryAlignCreases = false;     // (the crease ladder is the last tier of the top level only)
                second.FinerRunProbe = null;
                second.ComputeCore();
                FinerRunProbe?.Invoke(second, scale);
                if (second.Status != QuadRemeshStatus.Success || RemeshedRefusal(second.Result, caller, second.Result == null ? null : openOf(second.Result)) != null) continue;
                Adopt(second, caller, 0);
                FinerScale = scale;
                return true;
            }
            return false;
        }


        /// <summary>
        /// Euler characteristic of the triangles of mesh (counting only vertices incident to at least one edge, matching PolyMeshMetrics.EulerCharacteristic).
        /// </summary>
        internal static int UsedEulerCharacteristic(DMesh3 mesh)
        {
            int usedVertices = 0;
            foreach (int v in mesh.VertexIndices())
                if (mesh.GetVtxEdgeCount(v) > 0) ++usedVertices;
            return usedVertices - mesh.EdgeCount + mesh.TriangleCount;
        }

        /// <summary> Edge-connected triangle component count of mesh (via MeshConnectedComponents.FindConnectedT). </summary>
        internal static int ConnectedComponentCount(DMesh3 mesh)
        {
            var mcc = new MeshConnectedComponents(mesh);
            mcc.FindConnectedT();
            return mcc.Count;
        }

        /// <summary>
        /// Edge-connected face component count of a polygon mesh (skipping faces with fewer than 3 vertices or invalid/duplicate vertex ids,
        /// matching PolyMeshMetrics.Compute). Purely combinatorial, O(vertices + faces), deterministic and scale-invariant.
        /// </summary>
        internal static int ConnectedComponentCount(DPolyMesh mesh)
        {
            if (mesh == null || mesh.FaceCount == 0) return 0;
            int nf = mesh.FaceCount, nv = mesh.VertexCount;
            var faceVerts = new int[nf][];
            var edgeFaces = new Dictionary<long, List<int>>(Math.Min(nf, int.MaxValue / 2) * 2, EdgeKeyComparer.Instance);
            var vertexStamp = new int[nv];
            for (int f = 0; f < nf; ++f) {
                int[] fv = mesh.GetFace(f);
                if (fv.Length < 3) continue;
                bool ok = true;
                int stamp = f + 1;
                foreach (int v in fv) {
                    if (v < 0 || v >= nv || vertexStamp[v] == stamp) { ok = false; break; }
                    vertexStamp[v] = stamp;
                }
                if (!ok) continue;
                faceVerts[f] = fv;
                for (int k = 0; k < fv.Length; ++k) {
                    int a = fv[k], b = fv[(k + 1) % fv.Length];
                    long key = a < b ? (long)a * nv + b : (long)b * nv + a;
                    List<int> list;
                    if (!edgeFaces.TryGetValue(key, out list)) {
                        list = new List<int>(2);
                        edgeFaces[key] = list;
                    }
                    list.Add(f);
                }
            }
            var visited = new bool[nf];
            var stack = new Stack<int>();
            int components = 0;
            for (int seed = 0; seed < nf; ++seed) {
                if (visited[seed] || faceVerts[seed] == null) continue;
                ++components;
                visited[seed] = true;
                stack.Push(seed);
                while (stack.Count > 0) {
                    int f = stack.Pop();
                    int[] fv = faceVerts[f];
                    for (int k = 0; k < fv.Length; ++k) {
                        int a = fv[k], b = fv[(k + 1) % fv.Length];
                        long key = a < b ? (long)a * nv + b : (long)b * nv + a;
                        List<int> list = edgeFaces[key];
                        if (list.Count == 0) continue;
                        foreach (int nb in list) {
                            if (!visited[nb]) {
                                visited[nb] = true;
                                stack.Push(nb);
                            }
                        }
                        // every face incident to this edge is now visited, so clearing keeps total work O(V + F) even on k-way non-manifold edges
                        list.Clear();
                    }
                }
            }
            return components;
        }

        /// <summary>
        /// Why the closed result does not match the closed input's topology, or null if both Euler characteristic and edge-connected
        /// component count match. Pure integer topological invariants (no tolerance).
        /// </summary>
        internal static string TopologyRefusal(DPolyMesh result, DMesh3 caller)
        {
            if (result == null || result.FaceCount == 0) return "no result";
            return TopologyRefusal(result, caller, PolyMeshMetrics.Compute(result).EulerCharacteristic);
        }

        internal static string TopologyRefusal(DPolyMesh result, DMesh3 caller, int resultEuler)
        {
            return TopologyRefusal(result, caller, resultEuler, -1);
        }

        internal static string TopologyRefusal(DPolyMesh result, DMesh3 caller, int resultEuler, int expectedComps)
        {
            if (result == null || result.FaceCount == 0) return "no result";
            int expectedEuler = UsedEulerCharacteristic(caller);
            if (resultEuler != expectedEuler)
                return "Euler characteristic " + resultEuler + " instead of " + expectedEuler;
            int comps = ConnectedComponentCount(result);
            if (expectedComps < 0) expectedComps = ConnectedComponentCount(caller);
            if (comps != expectedComps)
                return comps + " connected components instead of " + expectedComps;
            return null;
        }

        /// <summary>
        /// Why the run on the remeshed copy is not taken, null if it is: no result, an open result (open: OpenReason of the polygons and their
        /// triangles), the Euler characteristic or connected-component count of the result is not the closed input's (a thin handle lost, a
        /// component dropped, or a part split/added), or the faces cover less than MinOpenCoverage of the input's area (measured on the input, not on the copy)
        /// </summary>
        internal static string RemeshedRefusal(DPolyMesh result, DMesh3 caller, string open)
        {
            if (result == null || result.FaceCount == 0) return "no result";
            if (open != null) return "open: " + open;
            string topo = TopologyRefusal(result, caller);
            if (topo != null) return topo;
            Coverage(result, caller, out double cover);
            if (!CoversEnough(cover)) return "coverage " + cover.ToString("F3", System.Globalization.CultureInfo.InvariantCulture);
            return null;
        }

        /// <summary> True if mesh has at least one interior edge whose incident triangle normals meet at more than angleDegrees. </summary>
        internal static bool HasCreaseEdge(DMesh3 mesh, double angleDegrees)
        {
            double cosThresh = CoreMath.Cos(angleDegrees * Math.PI / 180.0);
            foreach (int eid in mesh.EdgeIndices()) {
                Index4i ei = mesh.GetEdge(eid);
                if (ei.d < 0) continue;
                Vector3d n0 = mesh.GetTriNormal(ei.c), n1 = mesh.GetTriNormal(ei.d);
                if (n0.LengthSquared > 0 && n1.LengthSquared > 0 && n0.Dot(n1) < cosThresh)
                    return true;
            }
            return false;
        }

        [Flags]
        internal enum CleanFallbackSteps
        {
            None = 0,
            CreasePlain = 1 << 0,
            CurvatureRun = 1 << 1,
            GuardedExtract = 1 << 2,
            Coarsen0Plain = 1 << 3,
            Coarsen05Pt = 1 << 4,
            Coarsen0Pt = 1 << 5,
            Coarsen07Pt = 1 << 6,
            All = CreasePlain | CurvatureRun | GuardedExtract | Coarsen0Plain | Coarsen05Pt | Coarsen0Pt | Coarsen07Pt
        }

        /// <summary> (tests and ablation) which new wall-keeping copy fallback steps may run; default All </summary>
        internal CleanFallbackSteps EnabledCleanFallbacks = CleanFallbackSteps.All;
        /// <summary> (tests) optionally transforms or substitutes a fallback candidate before RemeshedRefusal and MeasureResult run </summary>
        internal Func<DPolyMesh, string, DPolyMesh> CleanFallbackCandidateProbe;
        /// <summary> (tests) called for each fallback candidate that passed RemeshedRefusal: (variantTag, selfIntersections or -1 if NotCleanReason != null) </summary>
        internal Action<string, int> CleanFallbackResultProbe;

        /// <summary>
        /// a candidate of the wall-keeping copy fallbacks that has less than this share of the input's volume is refused and the next one is tried. On 546 Thingi10K models (edge 0.04 of the
        /// diagonal, #2535) the 51 first candidates lost 38 and 29 %, then 17 % and less: 0.75 lies in that gap, and 50 of the 51 models keep a result
        /// </summary>
        internal const double MinFallbackVolumeRatio = 0.75;
        /// <summary> clean results with VolumeRatio below this trigger the volume-preserving wall-keeping copy fallback (#2535) </summary>
        internal const double MinCleanVolumeRatio = 0.90;
        /// <summary> upper volume-ratio bound accepted by the clean-result volume fallback (#2535) </summary>
        internal const double MaxVolumeFallbackRatio = 1.10;
        /// <summary> minimum reduction in |1 - VolumeRatio| required for the clean-result volume fallback to replace the earlier result (#2535) </summary>
        internal const double MinVolumeFallbackImprovement = 0.02;
        /// <summary> minimum and maximum face count relative to surfaceArea / TargetEdgeLength^2 accepted by the clean-result volume fallback (#2535) </summary>
        internal const double MinVolumeFallbackDensity = 0.5;
        internal const double MaxVolumeFallbackDensity = 2.0;

        static int[] ComponentEulers(DMesh3 m)
        {
            var comps = new MeshConnectedComponents(m);
            comps.FindConnectedT();
            var r = new int[comps.Count];
            var vs = new HashSet<int>();
            var es = new HashSet<int>();
            for (int c = 0; c < comps.Count; ++c) {
                vs.Clear();
                es.Clear();
                int[] tris = comps[c].Indices;
                for (int i = 0; i < tris.Length; ++i) {
                    int t = tris[i];
                    Index3i tv = m.GetTriangle(t), te = m.GetTriEdges(t);
                    vs.Add(tv.a); vs.Add(tv.b); vs.Add(tv.c);
                    es.Add(te.a); es.Add(te.b); es.Add(te.c);
                }
                r[c] = vs.Count - es.Count + tris.Length;
            }
            Array.Sort(r);
            return r;
        }

        static bool SameInts(int[] a, int[] b)
        {
            if (a.Length != b.Length) return false;
            for (int i = 0; i < a.Length; ++i)
                if (a[i] != b[i]) return false;
            return true;
        }

        void AdoptCopyFallback(QuadRemesher chosen, double extraRefSec,
            QuadResultCheckMode ownCheck, bool ownRetryNotClean, double ownMaxDist, double ownCurv, Func<Vector3d, double> ownSize,
            CleanFallbackSteps ownEnabled, Func<DPolyMesh, string, DPolyMesh> ownCandProbe, Action<string, int> ownResProbe)
        {
            SharedRuns own = shared;
            int[] ownTaken = wallRunsTaken;
            Adopt(chosen, Mesh, extraRefSec);
            shared = own;
            wallRunsTaken = ownTaken;
            ResultCheck = ownCheck;
            RetryNotClean = ownRetryNotClean;
            MaxResultDistance = ownMaxDist;
            CurvatureAlignment = ownCurv;
            SizeFunction = ownSize;
            EnabledCleanFallbacks = ownEnabled;
            CleanFallbackCandidateProbe = ownCandProbe;
            CleanFallbackResultProbe = ownResProbe;
            RemeshedRun = true;
            Status = QuadRemeshStatus.Success;
            Error = null;
        }

        bool RunCopyVariants(DMesh3 copy, string prefix, bool runPlain, bool alignCreases, double creaseAngle, double curvatureAlignment,
            Func<QuadRemesher, DPolyMesh, string, bool> onCandidate, out QuadRemesher attemptRun)
        {
            CleanFallbackSteps ownEnabled = EnabledCleanFallbacks;

            var second = (QuadRemesher)MemberwiseClone();
            second.Mesh = copy;
            second.AlignCreases = alignCreases;
            second.CreaseAngleDegrees = creaseAngle;
            second.CurvatureAlignment = curvatureAlignment;
            second.RemeshRetry = false;
            second.RetryFinerScales = false;
            second.RetryAdaptedEdge = false;
            second.RetryAlignCreases = false;
            second.RetryNotClean = false;
            second.ResultCheck = QuadResultCheckMode.Off;
            second.Progress = null;
            second.progressReporter = null;
            second.shared = null;
            second.sharedScale = double.NaN;
            second.wallRunsTaken = null;
            second.RemeshedCopyProbe = null;
            second.RemeshedRunProbe = null;
            second.RemeshedCopyAngleProbe = null;
            second.CleanFallbackCandidateProbe = null;
            second.CleanFallbackResultProbe = null;
            attemptRun = second;
            second.ComputeCore();
            if (second.Status == QuadRemeshStatus.Cancelled || Cancellation.IsCancellationRequested) {
                ResetResults();
                Fail(QuadRemeshStatus.Cancelled, "cancelled");
                return false;
            }

            bool TryExtractAndNotify(PositionField pf, DMesh3 pfMesh, double normalGuardDot, string tag)
            {
                if (Cancellation.IsCancellationRequested) return false;
                var extSw = System.Diagnostics.Stopwatch.StartNew();
                second.Mesh = pfMesh;
                second.Positions = pf;
                second.FallbackFaces = 0;
                DPolyMesh cand = second.Extract(pf, normalGuardDot);
                if (cand != null && cand.FaceCount > 0) {
                    string open = OpenReason(cand);
                    if (open != null && second.HoleFallback) {
                        DPolyMesh filled = QuadHoleFill.TryClose(cand, pfMesh, second.MaxFaceSides, out int added);
                        if (filled != null) {
                            cand = filled;
                            open = null;
                            second.FallbackFaces = added;
                        }
                    }
                    second.ExtractSeconds += extSw.Elapsed.TotalSeconds;
                    return !Cancellation.IsCancellationRequested && open == null && onCandidate(second, cand, tag);
                }
                second.ExtractSeconds += extSw.Elapsed.TotalSeconds;
                return false;
            }

            bool TryPositionFieldVariant(PositionField basePf, DMesh3 pfMesh, double coarsenDot, bool parallelTransport, bool safeMiddle, string tag)
            {
                if (Cancellation.IsCancellationRequested || basePf.Field == null || !basePf.Field.Success) return false;
                var pfSw = System.Diagnostics.Stopwatch.StartNew();
                var pfVar = new PositionField(pfMesh, basePf.Field) {
                    TargetEdgeLength = TargetEdgeLength,
                    Sweeps = Sweeps,
                    Parallel = Parallel,
                    CornerAngleDegrees = CornerAngleDegrees,
                    MiddleRegularization = MiddleRegularization,
                    PreserveCreases = second.PreserveCreases,
                    CreaseAngleDegrees = second.CreaseAngleDegrees,
                    SpacingFactors = basePf.SpacingFactors,
                    RotationAngles = basePf.RotationAngles,
                    ChunkSize = ChunkSize,
                    CoarsenNormalDot = coarsenDot,
                    ParallelTransportOrient = parallelTransport,
                    SafeMiddlePoint = safeMiddle,
                    Cancellation = Cancellation
                };
                PositionFieldStatus pfStatus = pfVar.Compute();
                second.PositionSeconds += pfSw.Elapsed.TotalSeconds;
                if (Cancellation.IsCancellationRequested) {
                    ResetResults();
                    Fail(QuadRemeshStatus.Cancelled, "cancelled");
                    return false;
                }
                if (pfStatus != PositionFieldStatus.Success) return false;
                if (TryExtractAndNotify(pfVar, pfMesh, double.NegativeInfinity, tag)) return true;
                return !Cancellation.IsCancellationRequested && TryExtractAndNotify(pfVar, pfMesh, 0.0, tag + "_g");
            }

            if (runPlain && second.Status == QuadRemeshStatus.Success && onCandidate(second, second.Result, prefix + "_plain"))
                return true;

            if (!PureQuads && !Cancellation.IsCancellationRequested && second.Status != QuadRemeshStatus.Cancelled
                && second.Positions != null && second.Positions.Success && second.Positions.TargetEdgeLength == TargetEdgeLength) {
                PositionField basePf = second.Positions;
                DMesh3 pfMesh = basePf.Mesh ?? copy;
                if ((ownEnabled & CleanFallbackSteps.GuardedExtract) != 0 && TryExtractAndNotify(basePf, pfMesh, 0.0, prefix + "_guarded"))
                    return true;
                if ((ownEnabled & CleanFallbackSteps.Coarsen0Plain) != 0 && TryPositionFieldVariant(basePf, pfMesh, 0.0, false, false, prefix + "_c0_plain"))
                    return true;
                if ((ownEnabled & CleanFallbackSteps.Coarsen05Pt) != 0 && TryPositionFieldVariant(basePf, pfMesh, 0.5, true, true, prefix + "_c05_pt"))
                    return true;
                if ((ownEnabled & CleanFallbackSteps.Coarsen0Pt) != 0 && TryPositionFieldVariant(basePf, pfMesh, 0.0, true, true, prefix + "_c0_pt"))
                    return true;
                if ((ownEnabled & CleanFallbackSteps.Coarsen07Pt) != 0 && TryPositionFieldVariant(basePf, pfMesh, 0.7, true, true, prefix + "_c07_pt"))
                    return true;
            }
            return false;
        }

        bool TryCleanAttemptOnCopy(DMesh3 copy, double copySec, string prefix, bool runPlain, bool alignCreases, double creaseAngle, double curvatureAlignment)
        {
            QuadResultCheckMode ownCheck = ResultCheck;
            bool ownRetryNotClean = RetryNotClean;
            double ownMaxDist = MaxResultDistance;
            double ownCurv = CurvatureAlignment;
            Func<Vector3d, double> ownSize = SizeFunction;
            CleanFallbackSteps ownEnabled = EnabledCleanFallbacks;
            Func<DPolyMesh, string, DPolyMesh> ownCandProbe = CleanFallbackCandidateProbe;
            Action<string, int> ownResProbe = CleanFallbackResultProbe;

            bool AcceptIfClean(QuadRemesher runner, DPolyMesh candidate, string tag)
            {
                if (ownCandProbe != null) candidate = ownCandProbe(candidate, tag);
                if (candidate == null || candidate.FaceCount == 0) return false;
                if (RemeshedRefusal(candidate, Mesh, OpenReason(candidate)) != null) return false;
                var eval = (QuadRemesher)runner.MemberwiseClone();
                eval.Result = candidate;
                eval.Status = QuadRemeshStatus.Success;
                eval.Error = null;
                eval.Mesh = Mesh;
                eval.ResultCheck = ownCheck;
                eval.MaxResultDistance = ownMaxDist;
                eval.MeasureResult();
                if (eval.NotCleanReason != null) {
                    ownResProbe?.Invoke(tag, -1);
                    return false;
                }
                ownResProbe?.Invoke(tag, eval.SelfIntersections);
                if (eval.SelfIntersections != 0) return false;
                if (eval.VolumeRatio < MinFallbackVolumeRatio) return false;   // (NaN, no volume to compare: not refused)
                if (Status == QuadRemeshStatus.Success && !folded && ownCheck != QuadResultCheckMode.Refuse && !(eval.ResultDistance < ResultDistance)) return false;

                AdoptCopyFallback(eval, copySec, ownCheck, ownRetryNotClean, ownMaxDist, ownCurv, ownSize, ownEnabled, ownCandProbe, ownResProbe);
                return true;
            }

            return RunCopyVariants(copy, prefix, runPlain, alignCreases, creaseAngle, curvatureAlignment, AcceptIfClean, out _);
        }

        /// <summary>
        /// Failure-only fallback on closed inputs whose default run did not produce a clean result: builds one wall-keeping
        /// remeshed copy (feature-preserving at 45 deg when the mesh has creases) and runs at the exact requested TargetEdgeLength:
        /// first with AlignCreases = true (if creases exist and caller did not enable crease options), then reusing the same copy
        /// with CurvatureAlignment = 1.0 (if caller left CurvatureAlignment == 0). Accepted only if closed, topology-exact, covering
        /// enough area, clean (NotCleanReason == null), and free of self-intersections (SelfIntersections == 0).
        /// </summary>
        bool TryCreaseAlignedCopyClean()
        {
            const double CreaseAngle = 45.0;
            if (Cancellation.IsCancellationRequested) return false;
            if (!RemeshedCopyKeepsWalls || !RetryNotClean || ResultCheck == QuadResultCheckMode.Off || !ClosedOutputGuard || Field != null || Frames != null || Mesh == null || !Mesh.IsClosed()) return false;
            if (Status == QuadRemeshStatus.Success && NotCleanReason == null) return false;
            if (PureQuads && PureQuadStatus == PureQuadStatus.Success) return false;
            if (EnabledCleanFallbacks == CleanFallbackSteps.None) return false;

            const CleanFallbackSteps InnerSteps = CleanFallbackSteps.GuardedExtract | CleanFallbackSteps.Coarsen0Plain | CleanFallbackSteps.Coarsen05Pt | CleanFallbackSteps.Coarsen0Pt | CleanFallbackSteps.Coarsen07Pt;
            bool hasCrease = !AlignCreases && !PreserveCreases && HasCreaseEdge(Mesh, CreaseAngle);
            bool runCreasePlain = (EnabledCleanFallbacks & CleanFallbackSteps.CreasePlain) != 0;
            bool runCreaseAttempt = hasCrease && (runCreasePlain || (!PureQuads && (EnabledCleanFallbacks & InnerSteps) != 0));
            bool tryCurv = CurvatureAlignment == 0 && (EnabledCleanFallbacks & CleanFallbackSteps.CurvatureRun) != 0;
            if (!runCreaseAttempt && !tryCurv) return false;

            progressReporter?.BeginStage("retry_crease_copy", 0);
            if (Cancellation.IsCancellationRequested) return false;
            double featureAngle = hasCrease ? CreaseAngle : -1.0;
            var sw = System.Diagnostics.Stopwatch.StartNew();
            DMesh3 copy = RemeshedCopy(Mesh, 0.5 * TargetEdgeLength, featureAngle, keepWalls: true, parallel: Parallel, cancel: default(CancellationToken), userCancel: Cancellation);
            double copySec = sw.Elapsed.TotalSeconds;
            if (copy == null || Cancellation.IsCancellationRequested) return false;

            if (runCreaseAttempt && TryCleanAttemptOnCopy(copy, copySec, "crease", runCreasePlain, alignCreases: true, creaseAngle: CreaseAngle, curvatureAlignment: CurvatureAlignment))
                return true;
            if (Status == QuadRemeshStatus.Cancelled || Cancellation.IsCancellationRequested) return false;

            if (tryCurv && TryCleanAttemptOnCopy(copy, copySec, "curv", true, alignCreases: hasCrease ? true : AlignCreases, creaseAngle: hasCrease ? CreaseAngle : CreaseAngleDegrees, curvatureAlignment: 1.0))
                return true;
            return false;
        }

        /// <summary>
        /// Volume-preserving fallback on closed inputs whose clean Success result (including one rescued by TryCreaseAlignedCopyClean) lost more than 10 % of the input's volume
        /// (VolumeRatio below MinCleanVolumeRatio): tries all TryCreaseAlignedCopyClean variants on one shared wall-keeping copy
        /// and picks the candidate whose volume is closest to the original (tie-break: smaller ResultDistance, then variant order),
        /// accepted only if clean, manifold with identical component topology, crossing-free, within [0.75, 1.10] volume, at least
        /// 0.02 closer to 1.0 than the earlier result, within MaxResultDistance, and within [0.5, 2.0] times the target face count
        /// (computed from SizeFunction on the copy when set). Otherwise the earlier result stays unchanged bit for bit.
        /// </summary>
        internal static bool MeasureWithoutVolumeFallback;   // MEASUREMENT ONLY (review of PR 4842, not for master)
        bool TryVolumeCopyClean()
        {
            const double CreaseAngle = 45.0;
            if (MeasureWithoutVolumeFallback) return false;
            if (Cancellation.IsCancellationRequested) return false;
            if (!RemeshedCopyKeepsWalls || !RetryNotClean || ResultCheck == QuadResultCheckMode.Off || !ClosedOutputGuard || PureQuads || Field != null || Frames != null || Mesh == null || !Mesh.IsClosed()) return false;
            if (Status != QuadRemeshStatus.Success || NotCleanReason != null || !(VolumeRatio < MinCleanVolumeRatio)) return false;
            if (EnabledCleanFallbacks == CleanFallbackSteps.None) return false;

            const CleanFallbackSteps InnerSteps = CleanFallbackSteps.GuardedExtract | CleanFallbackSteps.Coarsen0Plain | CleanFallbackSteps.Coarsen05Pt | CleanFallbackSteps.Coarsen0Pt | CleanFallbackSteps.Coarsen07Pt;
            bool hasCrease = !AlignCreases && !PreserveCreases && HasCreaseEdge(Mesh, CreaseAngle);
            bool runCreasePlain = (EnabledCleanFallbacks & CleanFallbackSteps.CreasePlain) != 0;
            bool runCreaseAttempt = hasCrease && (runCreasePlain || (EnabledCleanFallbacks & InnerSteps) != 0);
            bool tryCurv = CurvatureAlignment == 0 && (EnabledCleanFallbacks & CleanFallbackSteps.CurvatureRun) != 0;
            if (!runCreaseAttempt && !tryCurv) return false;

            double inputArea = MeshMeasurements.VolumeArea(Mesh, Mesh.TriangleIndices(), Mesh.GetVertex).y;
            double targetFaces = inputArea / (TargetEdgeLength * TargetEdgeLength);
            if (!(targetFaces > 0) || double.IsInfinity(targetFaces)) return false;

            progressReporter?.BeginStage("retry_volume_copy", 0);
            if (Cancellation.IsCancellationRequested) return false;
            double featureAngle = hasCrease ? CreaseAngle : -1.0;
            var sw = System.Diagnostics.Stopwatch.StartNew();
            DMesh3 copy = RemeshedCopy(Mesh, 0.5 * TargetEdgeLength, featureAngle, keepWalls: true, parallel: Parallel, cancel: default(CancellationToken), userCancel: Cancellation);
            double copySec = sw.Elapsed.TotalSeconds;
            if (copy == null || Cancellation.IsCancellationRequested) return false;
            if (SizeFunction != null) {
                targetFaces = 0;
                foreach (int t in copy.TriangleIndices()) { double size = SizeFunction(copy.GetTriCentroid(t)); targetFaces += copy.GetTriArea(t) / (size * size); }
                if (!(targetFaces > 0) || double.IsInfinity(targetFaces)) return false;
            }

            int[] inputCompEulers = ComponentEulers(Mesh);
            double baseVolErr = Math.Abs(1.0 - VolumeRatio);
            QuadResultCheckMode ownCheck = ResultCheck;
            bool ownRetryNotClean = RetryNotClean;
            double ownMaxDist = MaxResultDistance;
            double ownCurv = CurvatureAlignment;
            Func<Vector3d, double> ownSize = SizeFunction;
            CleanFallbackSteps ownEnabled = EnabledCleanFallbacks;
            Func<DPolyMesh, string, DPolyMesh> ownCandProbe = CleanFallbackCandidateProbe;
            Action<string, int> ownResProbe = CleanFallbackResultProbe;

            QuadRemesher best = null;
            double bestVolErr = double.PositiveInfinity;
            double extraFieldSec = 0, extraPosSec = 0, extraExtSec = 0, extraRefSec = 0;

            bool EvaluateVolumeCandidate(QuadRemesher runner, DPolyMesh candidate, string tag)
            {
                if (Cancellation.IsCancellationRequested) return false;
                if (ownCandProbe != null) candidate = ownCandProbe(candidate, tag);
                if (Cancellation.IsCancellationRequested) return false;
                if (candidate == null || candidate.FaceCount == 0) return false;
                if (RemeshedRefusal(candidate, Mesh, OpenReason(candidate)) != null) return false;
                if (!PolyMeshMetrics.Compute(candidate).IsManifold) return false;
                DMesh3 candTris = candidate.ToDMesh3(out int[] _);
                if (inputCompEulers.Length > 1 && !SameInts(inputCompEulers, ComponentEulers(candTris))) return false;
                double density = candidate.FaceCount / targetFaces;
                if (!(density >= MinVolumeFallbackDensity && density <= MaxVolumeFallbackDensity)) return false;

                double early = RatioOfVolumes(candTris, Mesh), earlyErr = Math.Abs(1.0 - early);
                if (!(early >= MinFallbackVolumeRatio && early <= MaxVolumeFallbackRatio && baseVolErr - earlyErr >= MinVolumeFallbackImprovement) || best != null && earlyErr > bestVolErr) return false;

                var eval = (QuadRemesher)runner.MemberwiseClone();
                eval.Result = candidate;
                eval.Status = QuadRemeshStatus.Success;
                eval.Error = null;
                eval.Mesh = Mesh;
                eval.ResultCheck = ownCheck;
                eval.MaxResultDistance = ownMaxDist;
                eval.MeasureResult();
                if (Cancellation.IsCancellationRequested) return false;
                if (eval.NotCleanReason != null) {
                    ownResProbe?.Invoke(tag, -1);
                    return false;
                }
                ownResProbe?.Invoke(tag, eval.SelfIntersections);
                if (Cancellation.IsCancellationRequested) return false;
                if (eval.SelfIntersections != 0) return false;
                if (eval.FoldedFaces != 0 || !(eval.ResultDistance <= ownMaxDist)) return false;
                double vol = eval.VolumeRatio;
                if (!(vol >= MinFallbackVolumeRatio && vol <= MaxVolumeFallbackRatio)) return false;
                double candVolErr = Math.Abs(1.0 - vol);
                if (!(baseVolErr - candVolErr >= MinVolumeFallbackImprovement)) return false;

                if (best == null || candVolErr < bestVolErr || (candVolErr == bestVolErr && eval.ResultDistance < best.ResultDistance)) {
                    best = eval;
                    bestVolErr = candVolErr;
                }
                return false;
            }

            if (runCreaseAttempt) {
                RunCopyVariants(copy, "crease", runCreasePlain, alignCreases: true, creaseAngle: CreaseAngle, curvatureAlignment: CurvatureAlignment, EvaluateVolumeCandidate, out QuadRemesher creaseRun);
                if (Status == QuadRemeshStatus.Cancelled || Cancellation.IsCancellationRequested) {
                    ResetResults();
                    Fail(QuadRemeshStatus.Cancelled, "cancelled");
                    return false;
                }
                extraFieldSec += creaseRun.FieldSeconds;
                extraPosSec += creaseRun.PositionSeconds;
                extraExtSec += creaseRun.ExtractSeconds;
                extraRefSec += creaseRun.RefinementSeconds;
            }

            if (tryCurv) {
                RunCopyVariants(copy, "curv", true, alignCreases: hasCrease ? true : AlignCreases, creaseAngle: hasCrease ? CreaseAngle : CreaseAngleDegrees, curvatureAlignment: 1.0, EvaluateVolumeCandidate, out QuadRemesher curvRun);
                if (Status == QuadRemeshStatus.Cancelled || Cancellation.IsCancellationRequested) {
                    ResetResults();
                    Fail(QuadRemeshStatus.Cancelled, "cancelled");
                    return false;
                }
                extraFieldSec += curvRun.FieldSeconds;
                extraPosSec += curvRun.PositionSeconds;
                extraExtSec += curvRun.ExtractSeconds;
                extraRefSec += curvRun.RefinementSeconds;
            }

            if (best == null) return false;

            best.FieldSeconds = extraFieldSec;
            best.PositionSeconds = extraPosSec;
            best.ExtractSeconds = extraExtSec;
            AdoptCopyFallback(best, copySec + extraRefSec, ownCheck, ownRetryNotClean, ownMaxDist, ownCurv, ownSize, ownEnabled, ownCandProbe, ownResProbe);
            return true;
        }

        /// <summary>
        /// A closed manifold copy of the mesh remeshed to isotropic triangles of edge length maxEdge (Remesher, 20 passes, smoothing 0.5, normal
        /// flips prevented, projected onto the input: the input the stage 2 gates always had), or null if the mesh is not closed, the copy would
        /// exceed the size budget of RefinedCopy (4 times the input's triangles plus 250000, estimated at 8 triangles per maxEdge^2 of area) or the
        /// remeshed copy is not closed. Deterministic (parallel: smoothing and projection on several threads, which gives the same bits); the same at every 2^k scale up to the scaling, as Compute() runs on the
        /// normalized copy of the mesh. keepWalls: with Remesher.SeparateSweeps and KeepNarrowGaps, which keep walls thinner than maxEdge better.
        /// </summary>
        internal static DMesh3 RemeshedCopy(DMesh3 mesh, double maxEdge, double featureAngle = -1, bool keepWalls = false, bool parallel = false, CancellationToken cancel = default(CancellationToken), CancellationToken userCancel = default(CancellationToken))
        {
            if (!(maxEdge * maxEdge > 0) || double.IsInfinity(maxEdge * maxEdge) || !mesh.IsClosed()) return null;
            double area = 0;
            foreach (int t in mesh.TriangleIndices()) area += mesh.GetTriArea(t);
            if (!(mesh.TriangleCount + 8 * (area / (maxEdge * maxEdge)) <= 4.0 * mesh.TriangleCount + 250000)) return null;
            var work = new DMesh3(mesh);
            var rem = new Remesher(work) { SeparateSweeps = keepWalls, KeepNarrowGaps = keepWalls, GapRulesAtBends = false /* (as measured, #2229) */, SmoothSpeedT = 0.5, PreventNormalFlips = true, MinTriangleQuality = 0, EnableParallelSmooth = parallel, EnableParallelProjection = parallel };
            if (cancel.CanBeCanceled || userCancel.CanBeCanceled)
                rem.Progress = new ProgressCancel(() => cancel.IsCancellationRequested || userCancel.IsCancellationRequested);
            rem.SetProjectionTarget(MeshProjectionTarget.Auto(mesh));
            if (featureAngle > 0) MeshConstraintUtil.PreserveBoundaryAndFeatures(rem, featureAngle);
            rem.SetTargetEdgeLength(maxEdge);
            for (int k = 0; k < 20; ++k) {
                cancel.ThrowIfCancellationRequested();
                userCancel.ThrowIfCancellationRequested();
                rem.BasicRemeshPass();
            }
            var result = new DMesh3(work, true);
            return result.TriangleCount > 0 && result.IsClosed() ? result : null;
        }
    }
}
