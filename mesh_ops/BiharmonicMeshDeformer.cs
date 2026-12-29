// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading;

// BiharmonicMeshDeformer: this file holds the options, results and Compute(). Further parts:
//   BiharmonicMeshDeformer.Refinement.cs: double-double residuals and the refined fast Cholesky solve
//   BiharmonicMeshDeformer.Assembly.cs: canonical order and assembly of the exact row-sum Laplacian
//   BiharmonicMeshDeformer.Schur.cs: the Schur complement solve of one component
//   BiharmonicMeshDeformer.SparseQR.cs: the sparse QR solve of one component
namespace g3
{
    /// <summary>
    /// Minimizes the squared cotangent Laplacian of vertex displacements with exact point handles.
    /// This is an unbounded displacement solve, not bounded biharmonic skinning weights.
    /// The input mesh is not modified; output vertex normals are recomputed when present.
    /// Do not call Compute concurrently on one instance or mutate its input during Compute.
    /// See docs/internal/design/BIHARMONIC_DEFORMATION.md.
    /// </summary>
    public partial class BiharmonicMeshDeformer
    {
        public enum Status { Success, InvalidInput, UnanchoredComponent, DegenerateTriangle, NumericalRange, LinearSolveFailed, NonFiniteResult, ResourceLimit }

        /// <summary>Verdict of the optional self-intersection check (<see cref="Settings.CheckSelfIntersections"/>).</summary>
        public enum SelfIntersectionStatus
        {
            /// <summary>The option is off, or the solve produced no mesh.</summary>
            NotChecked,
            /// <summary>The returned mesh has no self-intersection (exact check).</summary>
            Clean,
            /// <summary>The returned mesh intersects itself and the input does not.</summary>
            Intersects,
            /// <summary>The returned mesh intersects itself, and so does the input, so the crossings are not attributed to the deformation.</summary>
            InputIntersects
        }

        const long DefaultMaxMatrixContributions = 10_000_000;
        // A regular vertex (valence 6) adds 28 contributions, so 64 per vertex leaves room for irregular meshes while dense stars stay bounded.
        const long DefaultContributionsPerVertex = 64;
        // Nothing after assembly bounds memory or time, so the scaled default stops here (about 535,000 regular vertices, about 4.5 GB peak).
        const long DefaultAssemblyCeiling = 15_000_000;
        // Peak bytes per contribution measured on large grids (260 to 290), rounded up.
        const long EstimatedBytesPerContribution = 300;
        // The factor's size depends on the topology, not only on the contributions: a strut lattice fills in several times more
        // than a grid. A grid at the assembly ceiling has 108 million values; lattices that ran out of memory had 590 million.
        const long DefaultScaledFactorCeiling = 150_000_000;
        internal long ScaledFactorCeiling = DefaultScaledFactorCeiling;
        // 32 bytes per factor value: above the 22 measured on lattices. The count is a lower bound when the analysis stopped early.
        internal static long EstimateBytes(long contributions, long factorValues)
        {
            return Math.Max(contributions * EstimatedBytesPerContribution, factorValues * 32);
        }
        // For the tests: the value that counts as "default" and is the least and the greatest scaled assembly bound.
        internal long DefaultAssemblyFloor = DefaultMaxMatrixContributions;
        internal long ScaledAssemblyCeiling = DefaultAssemblyCeiling;

        public class Settings {
            /// <summary>Largest accepted stationarity residual of the free rows (see <see cref="ResultInfo.Residual"/>) and tolerance for the fast-path forward-error estimates (floored at 1e-14, or 1e-15 for residual escalation) and escalated solver checks.</summary>
            public double RelativeTolerance = 1e-8;
            /// <summary>Upper bound on assembled triangular outer-product contributions, before duplicate entries are compressed; also derives the fill and Givens work limits of the escalated sparse-QR fallback. While the value is 10,000,000 (the default, also when set explicitly), the assembly bound is 64 per vertex of <see cref="Mesh"/> when that is more, up to 15,000,000; any other value bounds assembly exactly. The sparse-QR limits always derive from this value alone. An input admitted only by this growth is also refused when its Cholesky factor would exceed 150,000,000 values. Peak memory is roughly 300 bytes per contribution on grid-like surfaces and up to 900 on surfaces with many handles.</summary>
            public long MaxMatrixContributions = DefaultMaxMatrixContributions;
            /// <summary>
            /// When true, the returned mesh is tested for self-intersections (<see cref="gs.MeshRepairMetrics.HasSelfIntersections(DMesh3)"/>, exact)
            /// and the verdict is reported in <see cref="ResultInfo.SelfIntersections"/>. Repeated calls on the same instance and unchanged input
            /// reuse the box tree and rest-pose verdict. Default false: behaviour is bit for bit unchanged.
            /// </summary>
            public bool CheckSelfIntersections = false;
        }

        public class ResultInfo {
            public Status Status;
            /// <summary>When a size bound refused the input before solving (<see cref="Status.ResourceLimit"/>): the value of <see cref="Settings.MaxMatrixContributions"/> that lifts it (the solve can still fail later); 0 otherwise.</summary>
            public long RequiredMatrixContributions;
            /// <summary>When a size bound refused the input before solving: a rough estimate of the peak memory in bytes that solving it would need; 0 otherwise. For a refusal during assembly the estimate assumes a grid-like surface and can be 3 times too low for surfaces with many handles. A refusal for the factor's size stops counting early, so the estimate is then a lower bound.</summary>
            public long EstimatedMemoryBytes;
            /// <summary>The deformed copy of the input mesh; null unless <see cref="Status"/> is Success.</summary>
            public DMesh3 Mesh;
            /// <summary>Number of linear solves: 1 for a solved system, 0 when every vertex is a handle.</summary>
            public int Iterations;
            /// <summary>Maximum free-vertex gradient divided by an absolute contribution bound; NaN if not evaluated
            /// (every vertex is a handle). A backward-error check, not a bound on the position error of an ill-conditioned system.</summary>
            public double Residual;
            public bool Converged { get { return Status == Status.Success; } }
            /// <summary>Verdict of the self-intersection check of <see cref="Mesh"/>; <c>NotChecked</c> unless <see cref="Settings.CheckSelfIntersections"/> is set and the solve produced a mesh.</summary>
            public SelfIntersectionStatus SelfIntersections = SelfIntersectionStatus.NotChecked;
        }

        public DMesh3 Mesh;
        public Settings Options = new Settings();
        DeformerCrossingChecker crossingChecker;

        internal enum SolvePath { None, FastCholesky, FastCholeskyRefined, EscalatedSchur, EscalatedSparseQR }
        internal enum QrOutcome { Success, NumericalFailure, ResourceLimit }
        internal const long QrWorkPerContribution = 40;
        internal SolvePath LastSolvePath { get; private set; }
        internal long LastQrWork { get; private set; }

        public BiharmonicMeshDeformer(DMesh3 mesh) { Mesh = mesh; }

        SelfIntersectionStatus CheckResultCrossings(DMesh3 deformed)
        {
            if (deformed == null || !Options.CheckSelfIntersections)
                return SelfIntersectionStatus.NotChecked;
            DeformerCrossingChecker checker = Interlocked.Exchange(ref crossingChecker, null);
            if (checker == null || !checker.Matches(Mesh))
                checker = new DeformerCrossingChecker(Mesh);
            try {
                DeformerCrossingChecker.Verdict v = checker.Check(deformed);
                return v switch {
                    DeformerCrossingChecker.Verdict.Clean => SelfIntersectionStatus.Clean,
                    DeformerCrossingChecker.Verdict.InputIntersects => SelfIntersectionStatus.InputIntersects,
                    _ => SelfIntersectionStatus.Intersects
                };
            } finally {
                Interlocked.CompareExchange(ref crossingChecker, checker, null);
            }
        }

        // Largest over free vertices of |gradient_i| / sum of the absolute contributions to gradient_i, with the
        // gradient of 1/2 u^T L^T M^-1 L u. Normalized per vertex, so a coarse component is not judged against the
        // contributions of a fine one. Falls back to exponent-scaled evaluation on extreme-range overflow; NaN if invalid.
        internal static double Stationarity(Dictionary<int,double>[] rows, double[] mass, int[] free, Vector3d[] displacement)
        {
            var gradient = new Vector3d[displacement.Length]; var magnitude = new double[displacement.Length];
            for (int k = 0; k < displacement.Length; ++k) if (rows[k].Count > 0) {
                Vector3d lap = Vector3d.Zero; double bound = 0;
                foreach (var e in rows[k]) { lap += e.Value * displacement[e.Key]; bound += Math.Abs(e.Value) * MaxAbs(displacement[e.Key]); }
                if (!lap.IsFinite || !MathUtil.IsFinite(bound)) return StationarityScaled(rows, mass, free, displacement);
                foreach (var e in rows[k]) if (free[e.Key] >= 0) {
                    Vector3d contribution = (e.Value / mass[k]) * lap;
                    if (!contribution.IsFinite) return StationarityScaled(rows, mass, free, displacement);
                    gradient[e.Key] += contribution; magnitude[e.Key] += Math.Abs(e.Value / mass[k]) * bound;
                }
            }
            double maximum = 0;
            for (int i = 0; i < displacement.Length; ++i) if (free[i] >= 0) {
                double g = MaxAbs(gradient[i]);
                if (!MathUtil.IsFinite(g) || !MathUtil.IsFinite(magnitude[i])) return StationarityScaled(rows, mass, free, displacement);
                if (g == 0) continue;
                maximum = Math.Max(maximum, magnitude[i] == 0 ? double.PositiveInfinity : g / magnitude[i]);
            }
            return maximum;
        }

        static double StationarityScaled(Dictionary<int, double>[] rows, double[] mass, int[] free, Vector3d[] displacement)
        {
            int n = displacement.Length;
            for (int i = 0; i < n; ++i) if (!displacement[i].IsFinite) return double.NaN;
            var lapMant = new Vector3d[n];
            var boundMant = new double[n];
            var rowExp = new int[n];
            var mMant = new double[n];
            var mExp = new int[n];
            for (int k = 0; k < n; ++k) {
                rowExp[k] = int.MinValue;
                if (rows[k].Count == 0) continue;
                if (!(mass[k] > 0) || !MathUtil.IsFinite(mass[k])) return double.NaN;
                int mkE = MathUtil.FloorLog2(mass[k]);
                mExp[k] = mkE;
                mMant[k] = ExactPoint3.ScaleB(mass[k], -mkE);
                int rMaxE = int.MinValue;
                foreach (var e in rows[k]) {
                    if (!MathUtil.IsFinite(e.Value)) return double.NaN;
                    double ae = Math.Abs(e.Value), au = MaxAbs(displacement[e.Key]);
                    if (ae > 0 && au > 0) {
                        int te = MathUtil.FloorLog2(ae) + MathUtil.FloorLog2(au);
                        if (te > rMaxE) rMaxE = te;
                    }
                }
                if (rMaxE == int.MinValue) continue;
                rowExp[k] = rMaxE;
                Vector3d lp = Vector3d.Zero;
                double bd = 0;
                foreach (var e in rows[k]) {
                    double w = e.Value;
                    if (w == 0) continue;
                    int ew = MathUtil.FloorLog2(Math.Abs(w));
                    double mw = ExactPoint3.ScaleB(w, -ew);
                    Vector3d u = displacement[e.Key];
                    for (int ax = 0; ax < 3; ++ax) {
                        double uv = u[ax];
                        if (uv == 0) continue;
                        int eu = MathUtil.FloorLog2(Math.Abs(uv));
                        int sh = ew + eu - rMaxE;
                        if (sh < -1070) continue;
                        lp[ax] += ExactPoint3.ScaleB(mw * ExactPoint3.ScaleB(uv, -eu), sh);
                    }
                    double au = MaxAbs(u);
                    if (au > 0) {
                        int eu = MathUtil.FloorLog2(au);
                        int sh = ew + eu - rMaxE;
                        if (sh >= -1070) bd += ExactPoint3.ScaleB(Math.Abs(mw) * ExactPoint3.ScaleB(au, -eu), sh);
                    }
                }
                lapMant[k] = lp;
                boundMant[k] = bd;
            }
            var maxTermExp = new int[n];
            for (int i = 0; i < n; ++i) maxTermExp[i] = int.MinValue;
            for (int k = 0; k < n; ++k) {
                if (rowExp[k] == int.MinValue || !(boundMant[k] > 0)) continue;
                foreach (var e in rows[k]) {
                    int vi = e.Key;
                    if (free[vi] < 0 || e.Value == 0) continue;
                    int te = MathUtil.FloorLog2(Math.Abs(e.Value)) - mExp[k] + rowExp[k];
                    if (te > maxTermExp[vi]) maxTermExp[vi] = te;
                }
            }
            var grad = new Vector3d[n];
            var mag = new double[n];
            for (int k = 0; k < n; ++k) {
                if (rowExp[k] == int.MinValue || !(boundMant[k] > 0)) continue;
                foreach (var e in rows[k]) {
                    int vi = e.Key;
                    if (free[vi] < 0 || e.Value == 0) continue;
                    int ei = MathUtil.FloorLog2(Math.Abs(e.Value));
                    int te = ei - mExp[k] + rowExp[k];
                    int sh = te - maxTermExp[vi];
                    if (sh < -1070) continue;
                    double facMant = ExactPoint3.ScaleB(e.Value, -ei) / mMant[k];
                    double sPow = ExactPoint3.ScaleB(1.0, sh);
                    grad[vi] += new Vector3d(
                        sPow * (facMant * lapMant[k].x),
                        sPow * (facMant * lapMant[k].y),
                        sPow * (facMant * lapMant[k].z));
                    mag[vi] += sPow * (Math.Abs(facMant) * boundMant[k]);
                }
            }
            double maximum = 0;
            for (int i = 0; i < n; ++i) if (free[i] >= 0) {
                if (maxTermExp[i] == int.MinValue) continue;
                double g = MaxAbs(grad[i]);
                if (!MathUtil.IsFinite(g) || !MathUtil.IsFinite(mag[i])) return double.NaN;
                if (g == 0) continue;
                maximum = Math.Max(maximum, mag[i] == 0 ? double.PositiveInfinity : g / mag[i]);
            }
            return maximum;
        }

        // Adds value to row[col]; fails when the sum is not finite. A term smaller than half an ulp of the entry
        // is rounded away like in any floating-point assembly (rotated meshes have right angles whose cotangent is
        // rounding noise); the stationarity residual still gates success.
        static bool Add(Dictionary<int, double> row, int col, double value)
        {
            double old; row.TryGetValue(col, out old); double sum = old + value;
            if (!MathUtil.IsFinite(sum)) return false;
            row[col] = sum; return true;
        }

        static bool Area(Vector3d a, Vector3d b, Vector3d c)
        {
            return ExactPredicates.Orient2d(new Vector2d(a.x, a.y), new Vector2d(b.x, b.y), new Vector2d(c.x, c.y)) != 0 ||
                ExactPredicates.Orient2d(new Vector2d(a.x, a.z), new Vector2d(b.x, b.z), new Vector2d(c.x, c.z)) != 0 ||
                ExactPredicates.Orient2d(new Vector2d(a.y, a.z), new Vector2d(b.y, b.z), new Vector2d(c.y, c.z)) != 0;
        }

        static double MaxAbs(Vector3d p) { return Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z))); }

        static double Length(Vector3d p) {
            double m = MaxAbs(p); if (m == 0 || !MathUtil.IsFinite(m)) return m;
            p /= m; return m * Math.Sqrt(p.Dot(p));
        }

        static bool Edge(Dictionary<int, double>[] rows, int a, int b, double w) {
            return Add(rows[a], a, w) && Add(rows[b], b, w) && Add(rows[a], b, -w) && Add(rows[b], a, -w);
        }

        // Dot product that fails when it is not finite or a nonzero product underflows to zero.
        static bool Dot(Vector3d a, Vector3d b, out double result) {
            result = 0;
            for (int i = 0; i < 3; ++i) {
                double term = a[i] * b[i];
                if (term == 0 && a[i] != 0 && b[i] != 0) return false;
                result += term;
                if (!MathUtil.IsFinite(result)) return false;
            }
            return true;
        }

        static bool HasArea(DMesh3 mesh, Vector3d[] original, Dictionary<int, int> lookup) {
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                if (!Area(original[lookup[t.a]], original[lookup[t.b]], original[lookup[t.c]])) return false;
            }
            return true;
        }

        struct ComponentList
        {
            public int Root;
            public List<int> Verts;
        }

        /// <summary>Compute from the current mesh and handle targets; repeated calls do not mutate the input.</summary>
        public ResultInfo Compute(IReadOnlyDictionary<int, Vector3d> handles)
        {
            LastSolvePath = SolvePath.None;
            LastQrWork = 0;
            var result = new ResultInfo { Status = Status.InvalidInput, Residual = double.NaN };
            if (Mesh == null || Mesh.VertexCount == 0 || handles == null || Options == null ||
                !(Options.RelativeTolerance > 0) || !MathUtil.IsFinite(Options.RelativeTolerance) || Options.MaxMatrixContributions <= 0) return result;
            var ids = new List<int>(Mesh.VertexIndices()); int n = ids.Count;
            var lookup = new Dictionary<int, int>(n); var original = new Vector3d[n];
            var rest = new Vector3d[n]; var fixedV = new bool[n];
            for (int i = 0; i < n; ++i) {
                lookup.Add(ids[i], i); original[i] = Mesh.GetVertex(ids[i]);
                if (!original[i].IsFinite) return result;
            }
            foreach (var h in handles) {
                int i; if (!lookup.TryGetValue(h.Key, out i) || !h.Value.IsFinite) return result;
                fixedV[i] = true;
            }
            if (handles.Count == n) {
                // Every vertex is a handle: the answer is the target set, no system to solve.
                if (!HasArea(Mesh, original, lookup)) { result.Status = Status.DegenerateTriangle; return result; }
                var allFixed = new DMesh3(Mesh);
                foreach (var h in handles) allFixed.SetVertex(h.Key, h.Value);
                if (allFixed.HasVertexNormals || allFixed.NormalsLeftOut) MeshNormals.QuickCompute(allFixed);
                result.Mesh = allFixed; result.Status = Status.Success;
                result.SelfIntersections = CheckResultCrossings(allFixed);
                return result;
            }
            int[] coordRank;
            // Number the vertices canonically (1-WL refinement of the mesh graph, ties broken by coordinates) so that
            // every sum and every tie-break below runs in an order that the caller's vertex and triangle numbering does
            // not change: the fast path and its escalation gates read rounded sums (#2829, #2841).
            {
                var allVerts = new List<int>(n);
                for (int i = 0; i < n; ++i) allVerts.Add(i);
                var everyone = new bool[n];
                for (int i = 0; i < n; ++i) everyone[i] = true;
                coordRank = BuildCanonicalRank(original, fixedV, everyone);
                var idsNow = ids;
                var lookupNow = lookup;
                var nbr = new int[n][];
                var tmpN = new List<int>(16);
                for (int g = 0; g < n; ++g) {
                    tmpN.Clear();
                    foreach (int id in Mesh.VtxVerticesItr(idsNow[g])) tmpN.Add(lookupNow[id]);
                    nbr[g] = tmpN.ToArray();
                }
                int[] order = BuildTopologicalCanonicalOrder(allVerts, fixedV, n, g => nbr[g], coordRank);
                var ids2 = new List<int>(n); var original2 = new Vector3d[n]; var fixed2 = new bool[n];
                lookup.Clear();
                for (int k = 0; k < n; ++k) {
                    int g = order[k];
                    ids2.Add(ids[g]); original2[k] = original[g]; fixed2[k] = fixedV[g];
                    lookup.Add(ids[g], k);
                }
                var coordRank2 = new int[n];
                for (int k = 0; k < n; ++k) coordRank2[k] = coordRank[order[k]];
                coordRank = coordRank2;
                ids = ids2; original = original2; fixedV = fixed2;
            }
            // Triangles in canonical order too, each rotated to start at its smallest vertex (keeps the winding).
            int[] triOrder; int[] triCorners;
            {
                var tids = new List<int>(Mesh.TriangleIndices());
                int nt = tids.Count;
                triCorners = new int[3 * nt];
                for (int t = 0; t < nt; ++t) {
                    Index3i tri = Mesh.GetTriangle(tids[t]);
                    int a = lookup[tri.a], b = lookup[tri.b], c = lookup[tri.c];
                    int r = (a <= b && a <= c) ? 0 : (b <= c ? 1 : 2);
                    int[] abc = { a, b, c };
                    triCorners[3 * t] = abc[r]; triCorners[3 * t + 1] = abc[(r + 1) % 3]; triCorners[3 * t + 2] = abc[(r + 2) % 3];
                }
                triOrder = new int[nt];
                for (int t = 0; t < nt; ++t) triOrder[t] = t;
                var corners = triCorners;
                Array.Sort(triOrder, (x, y) => {
                    int c0 = corners[3 * x].CompareTo(corners[3 * y]);
                    if (c0 != 0) return c0;
                    int c1 = corners[3 * x + 1].CompareTo(corners[3 * y + 1]);
                    if (c1 != 0) return c1;
                    int c2 = corners[3 * x + 2].CompareTo(corners[3 * y + 2]);
                    return c2 != 0 ? c2 : x.CompareTo(y);
                });
            }
            // Normalize each component independently to preserve scale invariance and avoid
            // interactions between distant or differently sized components.
            var visited = new bool[n]; var active = new bool[n]; var componentRoot = new int[n];
            var activeComponents = new List<ComponentList>();
            var queue = new Queue<int>();
            for (int seed = 0; seed < n; ++seed) {
                if (visited[seed]) continue;
                var component = new List<int>(); bool anchored = false, hasFree = false;
                visited[seed] = true; queue.Enqueue(seed);
                while (queue.Count > 0) {
                    int v = queue.Dequeue(); component.Add(v); anchored |= fixedV[v]; hasFree |= !fixedV[v];
                    foreach (int id in Mesh.VtxVerticesItr(ids[v])) {
                        int u = lookup[id]; if (!visited[u]) { visited[u] = true; queue.Enqueue(u); }
                    }
                }
                if (!anchored) { result.Status = Status.UnanchoredComponent; return result; }
                // The component's origin is its vertex nearest to the coordinate origin (ties by coordinate rank), not its
                // first id: the finest ulp, and the rounding of the normalised coordinates does not depend on the numbering.
                int firstCoord = component[0];
                double bestNorm = original[firstCoord].LengthSquared;
                foreach (int v in component) {
                    double nv = original[v].LengthSquared;
                    if (nv < bestNorm || (nv == bestNorm && coordRank[v] < coordRank[firstCoord])) { firstCoord = v; bestNorm = nv; }
                }
                int root = firstCoord;
                if (!hasFree) { foreach (int v in component) componentRoot[v] = root; continue; }
                Vector3d o = original[root]; double s = 0;
                foreach (int v in component) {
                    Vector3d d = original[v] - o;
                    if (!d.IsFinite) { result.Status = Status.NumericalRange; return result; }
                    s = Math.Max(s, MaxAbs(d));
                }
                if (s == 0) s = 1;
                foreach (int v in component) { active[v] = true; componentRoot[v] = root; rest[v] = (original[v] - o) / s; }
                activeComponents.Add(new ComponentList { Root = root, Verts = component });
            }
            var free = new int[n]; int count = 0;
            for (int i = 0; i < n; ++i) free[i] = fixedV[i] ? -1 : count++;
            // Every Laplacian row contains at most the vertex and its topological
            // neighbors. Reject excessive assembly before evaluating its weights.
            long contributions = 0, assemblyCap = Options.MaxMatrixContributions;
            if (assemblyCap == DefaultAssemblyFloor) assemblyCap = Math.Max(assemblyCap, Math.Min(DefaultContributionsPerVertex * n, ScaledAssemblyCeiling));
            for (int i = 0; i < n; ++i) if (active[i]) {
                long nf = free[i] >= 0 ? 1 : 0;
                foreach (int neighbor in Mesh.VtxVerticesItr(ids[i])) if (free[lookup[neighbor]] >= 0) ++nf;
                long add = nf * (nf + 1) / 2;
                contributions += add;
            }
            if (contributions > assemblyCap) {
                result.Status = Status.ResourceLimit;
                result.RequiredMatrixContributions = contributions;
                result.EstimatedMemoryBytes = contributions * EstimatedBytesPerContribution;
                return result;
            }
            var rows = new Dictionary<int, double>[n]; var mass = new double[n];
            for (int i = 0; i < n; ++i) rows[i] = new Dictionary<int, double>();
            foreach (int t in triOrder) {
                int a = triCorners[3 * t], b = triCorners[3 * t + 1], c = triCorners[3 * t + 2];
                if (!active[a]) {
                    if (!Area(original[a], original[b], original[c])) { result.Status = Status.DegenerateTriangle; return result; }
                    continue;
                }
                Vector3d ab = rest[b] - rest[a], ac = rest[c] - rest[a];
                double twiceArea = Length(ab.Cross(ac));
                if (!(twiceArea > 0) || !MathUtil.IsFinite(twiceArea)) {
                    result.Status = Area(original[a], original[b], original[c]) ? Status.NumericalRange : Status.DegenerateTriangle; return result;
                }
                double da, db, dc;
                if (!Dot(ab, ac, out da) || !Dot(-ab, ac - ab, out db) || !Dot(-ac, ab - ac, out dc)) {
                    result.Status = Status.NumericalRange; return result;
                }
                double wa = 0.5 * da / twiceArea;
                double wb = 0.5 * db / twiceArea;
                double wc = 0.5 * dc / twiceArea;
                double areaShare = twiceArea / 6;
                if (!MathUtil.IsFinite(wa) || !MathUtil.IsFinite(wb) || !MathUtil.IsFinite(wc) || !(areaShare > 0)) {
                    result.Status = Status.NumericalRange; return result;
                }
                if (!Edge(rows, b, c, wa) || !Edge(rows, a, c, wb) || !Edge(rows, a, b, wc)) {
                    result.Status = Status.NumericalRange; return result;
                }
                mass[a] += areaShare; mass[b] += areaShare; mass[c] += areaShare;
            }
            var displacement = new Vector3d[n];
            var motionScale = new double[n];
            foreach (var h in handles) {
                int i = lookup[h.Key]; if (!active[i]) continue;
                displacement[i] = h.Value - original[i];
                if (!displacement[i].IsFinite) {
                    result.Status = Status.NumericalRange; return result;
                }
                int root = componentRoot[i]; motionScale[root] = Math.Max(motionScale[root], MaxAbs(displacement[i]));
            }
            bool activeX = false, activeY = false, activeZ = false;
            foreach (var h in handles) {
                int i = lookup[h.Key]; if (!active[i]) continue;
                double s = motionScale[componentRoot[i]];
                if (s == 0) continue;
                Vector3d before = displacement[i]; displacement[i] /= s;
                if ((before.x != 0 && displacement[i].x == 0) || (before.y != 0 && displacement[i].y == 0) ||
                    (before.z != 0 && displacement[i].z == 0)) { result.Status = Status.NumericalRange; return result; }
                if (displacement[i].x != 0) activeX = true;
                if (displacement[i].y != 0) activeY = true;
                if (displacement[i].z != 0) activeZ = true;
            }
            if (count > 0) {
                var chol = new SparseCholesky(count);
                var bx = new double[count]; var by = new double[count]; var bz = new double[count];
                var bOnes = new double[count];
                bool bOnesOverflow = false;
                for (int k = 0; k < n; ++k)
                    if (rows[k].Count > 0 && (!(mass[k] > 0) || !MathUtil.IsFinite(mass[k]))) { result.Status = Status.NumericalRange; return result; }
                bool qOverflow = false;
                // Q = L^T M^-1 L, assembled as outer products of individual L rows.
                for (int k = 0; k < n && !qOverflow; ++k) {
                    if (rows[k].Count == 0) continue; // fixed isolated vertex
                    var entries = new List<KeyValuePair<int, double>>(rows[k]);
                    bool compMoves = motionScale[componentRoot[k]] > 0;
                    Vector3d constrained = Vector3d.Zero;
                    double constrainedOne = 0;
                    foreach (var e in entries) if (fixedV[e.Key]) {
                        constrained += e.Value * displacement[e.Key];
                        if (compMoves) constrainedOne += e.Value;
                    }
                    if (compMoves && !MathUtil.IsFinite(constrainedOne)) bOnesOverflow = true;
                    for (int i = 0; i < entries.Count && !qOverflow; ++i) {
                        int v = entries[i].Key, vi = free[v]; if (vi < 0) continue;
                        double factor = entries[i].Value / mass[k];
                        Vector3d rhs = -factor * constrained;
                        if (!rhs.IsFinite || !MathUtil.IsFinite(factor)) { qOverflow = true; break; }
                        bx[vi] += rhs.x; by[vi] += rhs.y; bz[vi] += rhs.z;
                        if (compMoves && !bOnesOverflow) {
                            double rhs1 = -factor * constrainedOne;
                            if (!MathUtil.IsFinite(rhs1)) bOnesOverflow = true;
                            else bOnes[vi] += rhs1;
                        }
                        for (int j = 0; j <= i; ++j) {
                            int uj = free[entries[j].Key]; if (uj < 0) continue;
                            double value = factor * entries[j].Value;
                            if (!MathUtil.IsFinite(value)) { qOverflow = true; break; }
                            chol.Add(vi, uj, value);
                        }
                    }
                }

                bool anyMoving = false;
                for (int c = 0; c < activeComponents.Count; ++c)
                    if (motionScale[activeComponents[c].Root] > 0) { anyMoving = true; break; }

                // an input admitted only by the scaled assembly bound also has its factor bounded
                if (contributions > Options.MaxMatrixContributions) chol.MaxFactorValues = ScaledFactorCeiling;
                bool cholFactorized = !qOverflow && chol.Factorize();
                if (chol.FactorTooLarge) {
                    result.Status = Status.ResourceLimit;
                    result.RequiredMatrixContributions = contributions;
                    result.EstimatedMemoryBytes = EstimateBytes(contributions, chol.FactorValueCount);
                    return result;
                }
                bool fastSolutionFinite = true;
                double[] solOnes = null;
                bool needEscalate = !cholFactorized;
                double escalateTol = Math.Max(Options.RelativeTolerance, 1e-14);
                double residualEscalateTol = Math.Max(Options.RelativeTolerance, 1e-15);
                if (!needEscalate) {
                    var x = new double[count]; var y = new double[count]; var z = new double[count];
                    if (activeX) chol.Solve(bx, x);
                    if (activeY) chol.Solve(by, y);
                    if (activeZ) chol.Solve(bz, z);
                    for (int i = 0; i < n; ++i) if (free[i] >= 0) {
                        int j = free[i]; displacement[i] = new Vector3d(x[j], y[j], z[j]);
                        if (!displacement[i].IsFinite) { fastSolutionFinite = false; needEscalate = true; break; }
                    }
                    result.Residual = Stationarity(rows, mass, free, displacement);
                    if (!needEscalate && anyMoving) {
                        double transErr = ConstantProbeError(bOnes, bOnesOverflow, motionScale, componentRoot, free, chol, count, out solOnes);
                        double stepErr = RefinementStepError(rows, mass, free, displacement, chol, count, activeX, activeY, activeZ);
                        if (!MathUtil.IsFinite(transErr) || transErr > escalateTol ||
                            !MathUtil.IsFinite(stepErr) || stepErr > escalateTol ||
                            !MathUtil.IsFinite(result.Residual) || result.Residual > residualEscalateTol) {
                            needEscalate = true;
                        }
                    } else if (!needEscalate && !anyMoving) {
                        if (!MathUtil.IsFinite(result.Residual) || result.Residual > Options.RelativeTolerance) needEscalate = true;
                    }
                }

                if (!needEscalate) {
                    if (count > 0) LastSolvePath = SolvePath.FastCholesky;
                } else {
                    result.Residual = double.NaN;
                    int[] canonRank = BuildCanonicalRank(original, fixedV, active);
                    int[] vertSpanExp = BuildCanonicalSpanExps(original, activeComponents);
                    Dictionary<int, DD>[] rowsDD; Dictionary<int, double>[] rowsExact; double[] massEsc;
                    if (!AssembleExactRowSumLaplacian(Mesh, lookup, active, original, vertSpanExp, canonRank, out rowsDD, out rowsExact, out massEsc)) {
                        result.Status = Status.NumericalRange; return result;
                    }
                    double refinedRes;
                    if (anyMoving && cholFactorized && fastSolutionFinite && solOnes != null &&
                        TryRefineFastCholesky(rowsDD, rowsExact, mass, free, motionScale, componentRoot, chol, count,
                            displacement, solOnes, activeX, activeY, activeZ, Options.RelativeTolerance, escalateTol, residualEscalateTol, out refinedRes)) {
                        result.Residual = refinedRes;
                        LastSolvePath = SolvePath.FastCholeskyRefined;
                    } else {
                        for (int i = 0; i < n; ++i) if (free[i] >= 0) displacement[i] = Vector3d.Zero;
                        long maxQrWork = Options.MaxMatrixContributions <= long.MaxValue / QrWorkPerContribution
                            ? Options.MaxMatrixContributions * QrWorkPerContribution
                            : long.MaxValue;
                        long qrWork = 0;
                        bool usedSchur = false;
                        bool usedSparseQR = false;
                        int compCount = activeComponents.Count;
                        var compOrder = new int[compCount];
                        var compVertCount = new int[compCount];
                        var compFreeCount = new int[compCount];
                        var compMinRank = new int[compCount];
                        for (int c = 0; c < compCount; ++c) {
                            compOrder[c] = c;
                            List<int> cv = activeComponents[c].Verts;
                            compVertCount[c] = cv.Count;
                            int fc = 0, minR = canonRank[cv[0]];
                            for (int i = 0; i < cv.Count; ++i) {
                                int vi = cv[i];
                                if (!fixedV[vi]) ++fc;
                                if (canonRank[vi] < minR) minR = canonRank[vi];
                            }
                            compFreeCount[c] = fc;
                            compMinRank[c] = minR;
                        }
                        Array.Sort(compOrder, (a, b) => {
                            int cv = compVertCount[a].CompareTo(compVertCount[b]);
                            if (cv != 0) return cv;
                            int cf = compFreeCount[a].CompareTo(compFreeCount[b]);
                            return cf != 0 ? cf : compMinRank[a].CompareTo(compMinRank[b]);
                        });
                        for (int ci = 0; ci < compCount; ++ci) {
                            var comp = activeComponents[compOrder[ci]];
                            if (motionScale[comp.Root] == 0) continue;
                            var compVertsSorted = new List<int>(comp.Verts);
                            compVertsSorted.Sort((a, b) => canonRank[a].CompareTo(canonRank[b]));
                            if (TrySolveComponentSchur(compVertsSorted, fixedV, rowsDD, rowsExact, massEsc, displacement, Options.RelativeTolerance)) {
                                usedSchur = true;
                            } else {
                                QrOutcome qrOutcome = TrySolveComponentSparseQR(compVertsSorted, fixedV, rowsDD, rowsExact, massEsc, displacement,
                                    Options.RelativeTolerance, Options.MaxMatrixContributions, ref qrWork, maxQrWork, canonRank);
                                if (qrOutcome == QrOutcome.Success) {
                                    usedSparseQR = true;
                                } else {
                                    LastQrWork = qrWork;
                                    result.Status = qrOutcome == QrOutcome.ResourceLimit ? Status.ResourceLimit : Status.LinearSolveFailed;
                                    return result;
                                }
                            }
                        }
                        LastQrWork = qrWork;
                        if (usedSparseQR) LastSolvePath = SolvePath.EscalatedSparseQR;
                        else if (usedSchur) LastSolvePath = SolvePath.EscalatedSchur;
                        for (int i = 0; i < n; ++i) if (free[i] >= 0 && !displacement[i].IsFinite) {
                            result.Status = Status.NonFiniteResult; return result;
                        }
                        result.Residual = Stationarity(rowsExact, massEsc, free, displacement);
                    }
                }

                result.Iterations = 1;
                if (!MathUtil.IsFinite(result.Residual) || result.Residual > Options.RelativeTolerance) {
                    result.Status = Status.LinearSolveFailed; return result;
                }
            }
            var output = new DMesh3(Mesh);
            for (int i = 0; i < n; ++i) {
                Vector3d position;
                if (!handles.TryGetValue(ids[i], out position)) position = original[i] + motionScale[componentRoot[i]] * displacement[i];
                if (!position.IsFinite) { result.Status = Status.NonFiniteResult; return result; }
                output.SetVertex(ids[i], position);
            }
            if (output.HasVertexNormals || output.NormalsLeftOut) MeshNormals.QuickCompute(output);
            result.Mesh = output; result.Status = Status.Success;
            result.SelfIntersections = CheckResultCrossings(output);
            return result;
        }
    }
}
