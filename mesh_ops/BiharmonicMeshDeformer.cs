// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// Minimizes the squared cotangent Laplacian of vertex displacements with exact point handles.
    /// This is an unbounded displacement solve, not bounded biharmonic skinning weights.
    /// The input mesh is not modified; output vertex normals are recomputed when present.
    /// Do not call Compute concurrently on one instance or mutate its input during Compute.
    /// See docs/design/BIHARMONIC_DEFORMATION.md.
    /// </summary>
    public class BiharmonicMeshDeformer
    {
        public enum Status { Success, InvalidInput, UnanchoredComponent, DegenerateTriangle, NumericalRange, LinearSolveFailed, NonFiniteResult, ResourceLimit }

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
        }

        public DMesh3 Mesh;
        public Settings Options = new Settings();

        internal enum SolvePath { None, FastCholesky, FastCholeskyRefined, EscalatedSchur, EscalatedSparseQR }
        internal enum QrOutcome { Success, NumericalFailure, ResourceLimit }
        internal const long QrWorkPerContribution = 40;
        internal SolvePath LastSolvePath { get; private set; }
        internal long LastQrWork { get; private set; }
        internal static string DiagSize = "";      // lab

        public BiharmonicMeshDeformer(DMesh3 mesh) { Mesh = mesh; }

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

        // Pure IEEE-754 double-double (no FMA, no libm, netstandard2.0 / net48 / determinism tier-1 safe).
        internal struct DD
        {
            public double Hi, Lo;
            public DD(double hi, double lo = 0) { Hi = hi; Lo = lo; }

            public static DD TwoSum(double a, double b)
            {
                double s = a + b;
                double bb = s - a;
                double e = (a - (s - bb)) + (b - bb);
                return new DD(s, e);
            }

            public static DD TwoProd(double a, double b)
            {
                double p = a * b;
                if (p == 0 || !MathUtil.IsFinite(p)) return new DD(p, 0);
                // Guard Dekker split (factor 2^27 + 1) against overflow or subnormal intermediate products via exact 2^k scaling.
                double aa = Math.Abs(a), ab = Math.Abs(b);
                if (aa > 1e140 || ab > 1e140 || aa < 1e-140 || ab < 1e-140) {
                    int ea = MathUtil.FloorLog2(aa), eb = MathUtil.FloorLog2(ab);
                    int sumE = ea + eb;
                    if (sumE < -968 || sumE > 968)
                        return new DD(p, 0);
                    double sa = ExactPoint3.ScaleB(a, -ea), sb = ExactPoint3.ScaleB(b, -eb);
                    double sp = sa * sb;
                    const double splitS = 134217729.0; // 2^27 + 1
                    double sca = splitS * sa, sah = sca - (sca - sa), sal = sa - sah;
                    double scb = splitS * sb, sbh = scb - (scb - sb), sbl = sb - sbh;
                    double se = ((sah * sbh - sp) + sah * sbl + sal * sbh) + sal * sbl;
                    return new DD(ExactPoint3.ScaleB(sp, sumE), ExactPoint3.ScaleB(se, sumE));
                }
                const double split = 134217729.0; // 2^27 + 1
                double ca = split * a, ah = ca - (ca - a), al = a - ah;
                double cb = split * b, bh = cb - (cb - b), bl = b - bh;
                double e = ((ah * bh - p) + ah * bl + al * bh) + al * bl;
                return new DD(p, e);
            }

            public static DD operator +(DD x, DD y)
            {
                DD s = TwoSum(x.Hi, y.Hi);
                DD t = TwoSum(x.Lo, y.Lo);
                s.Lo += t.Hi;
                s = TwoSum(s.Hi, s.Lo);
                s.Lo += t.Lo;
                return TwoSum(s.Hi, s.Lo);
            }

            public static DD operator -(DD x, DD y) { return x + new DD(-y.Hi, -y.Lo); }

            public static DD operator *(DD x, double y)
            {
                DD p = TwoProd(x.Hi, y);
                p.Lo += x.Lo * y;
                return TwoSum(p.Hi, p.Lo);
            }

            public static DD operator *(DD x, DD y)
            {
                DD p = TwoProd(x.Hi, y.Hi);
                p.Lo += x.Hi * y.Lo + x.Lo * y.Hi;
                return TwoSum(p.Hi, p.Lo);
            }

            public static DD Div(DD x, double y)
            {
                double q1 = x.Hi / y;
                if (q1 == 0 || !MathUtil.IsFinite(q1)) return new DD(q1, 0);
                DD r = x - TwoProd(q1, y);
                double q2 = (r.Hi + r.Lo) / y;
                return TwoSum(q1, q2);
            }
        }

        static int Pow2SqrtInvExp(double v)
        {
            if (!(v > 0) || !MathUtil.IsFinite(v)) return 0;
            int exp = MathUtil.FloorLog2(v);
            return -(exp >> 1);
        }

        // Exact power-of-two diagonal equilibration factor ~ v^(-1/2), preserving 2^k scaling bit identity.
        static double Pow2Scale(double v)
        {
            return ExactPoint3.ScaleB(1.0, Pow2SqrtInvExp(v));
        }

        static int Pow2ScaleExp(int maxAbsExp)
        {
            if (maxAbsExp == int.MinValue) return 0;
            int e = -maxAbsExp;
            if (e < -1020) return -1020;
            if (e > 1020) return 1020;
            return e;
        }

        static double ScaleProd(double a, double b, int extraExp)
        {
            if (a == 0 || b == 0) return 0;
            int ea = MathUtil.FloorLog2(Math.Abs(a));
            int eb = MathUtil.FloorLog2(Math.Abs(b));
            double ma = ExactPoint3.ScaleB(a, -ea);
            double mb = ExactPoint3.ScaleB(b, -eb);
            return ExactPoint3.ScaleB(ma * mb, ea + eb + extraExp);
        }

        static DD ScaleDDProd(DD x, double a, int extraExp)
        {
            if ((x.Hi == 0 && x.Lo == 0) || a == 0) return new DD(0);
            int ex = MathUtil.FloorLog2(Math.Abs(x.Hi));
            int ea = MathUtil.FloorLog2(Math.Abs(a));
            DD sx = new DD(ExactPoint3.ScaleB(x.Hi, -ex), ExactPoint3.ScaleB(x.Lo, -ex));
            double sa = ExactPoint3.ScaleB(a, -ea);
            DD sp = sx * sa;
            int sh = ex + ea + extraExp;
            return new DD(ExactPoint3.ScaleB(sp.Hi, sh), ExactPoint3.ScaleB(sp.Lo, sh));
        }

        static DD ScaleDDPow2(DD x, int expShift)
        {
            if (x.Hi == 0 && x.Lo == 0) return new DD(0);
            return new DD(ExactPoint3.ScaleB(x.Hi, expShift), ExactPoint3.ScaleB(x.Lo, expShift));
        }

        // Forward probe on Q_ff: solve with pre-assembled unit constant handle displacement on moving components and measure |u_f - 1|_inf.
        static double ConstantProbeError(double[] bOnes, bool bOnesOverflow, double[] motionScale, int[] componentRoot,
            int[] free, SparseCholesky chol, int count, out double[] solOnes)
        {
            solOnes = null;
            if (bOnesOverflow) return double.PositiveInfinity;
            for (int i = 0; i < count; ++i) if (!MathUtil.IsFinite(bOnes[i])) return double.PositiveInfinity;
            var sol = new double[count];
            chol.Solve(bOnes, sol);
            for (int i = 0; i < count; ++i) if (!MathUtil.IsFinite(sol[i])) return double.PositiveInfinity;
            double err = 0;
            for (int i = 0; i < free.Length; ++i) {
                int vi = free[i];
                if (vi < 0 || motionScale[componentRoot[i]] == 0) continue;
                err = Math.Max(err, Math.Abs(sol[vi] - 1.0));
            }
            solOnes = sol;
            return err;
        }

        // One-step DD-residual refinement probe on Q_ff for active axes: returns ||du||_inf / max(1, ||u||_inf).
        static double RefinementStepError(Dictionary<int, double>[] rows, double[] mass, int[] free,
            Vector3d[] displacement, SparseCholesky chol, int count, bool activeX, bool activeY, bool activeZ)
        {
            if (!activeX && !activeY && !activeZ) return 0.0;
            var gxDd = activeX ? new DD[count] : null;
            var gyDd = activeY ? new DD[count] : null;
            var gzDd = activeZ ? new DD[count] : null;
            double maxU = 0;
            for (int i = 0; i < displacement.Length; ++i)
                if (free[i] >= 0) maxU = Math.Max(maxU, MaxAbs(displacement[i]));
            var rKeys = new int[32];
            var rVals = new double[32];
            for (int k = 0; k < rows.Length; ++k) {
                if (rows[k].Count == 0) continue;
                int len = 0;
                if (rows[k].Count > rKeys.Length) {
                    int cap = Math.Max(rows[k].Count, rKeys.Length * 2);
                    rKeys = new int[cap];
                    rVals = new double[cap];
                }
                DD lx = new DD(0), ly = new DD(0), lz = new DD(0);
                foreach (var e in rows[k]) {
                    int key = e.Key;
                    double val = e.Value;
                    rKeys[len] = key;
                    rVals[len++] = val;
                    if (val == 0) continue;
                    Vector3d u = displacement[key];
                    if (activeX && u.x != 0) lx = lx + DD.TwoProd(val, u.x);
                    if (activeY && u.y != 0) ly = ly + DD.TwoProd(val, u.y);
                    if (activeZ && u.z != 0) lz = lz + DD.TwoProd(val, u.z);
                }
                double invM = 1.0 / mass[k];
                DD vx = new DD(0), vy = new DD(0), vz = new DD(0);
                if (activeX && (lx.Hi != 0 || lx.Lo != 0)) {
                    vx = lx * invM;
                    if (!MathUtil.IsFinite(vx.Hi)) return double.PositiveInfinity;
                }
                if (activeY && (ly.Hi != 0 || ly.Lo != 0)) {
                    vy = ly * invM;
                    if (!MathUtil.IsFinite(vy.Hi)) return double.PositiveInfinity;
                }
                if (activeZ && (lz.Hi != 0 || lz.Lo != 0)) {
                    vz = lz * invM;
                    if (!MathUtil.IsFinite(vz.Hi)) return double.PositiveInfinity;
                }
                bool anyV = (vx.Hi != 0 || vx.Lo != 0) || (vy.Hi != 0 || vy.Lo != 0) || (vz.Hi != 0 || vz.Lo != 0);
                if (!anyV) continue;
                for (int t = 0; t < len; ++t) {
                    int vi = free[rKeys[t]];
                    if (vi < 0) continue;
                    double val = rVals[t];
                    if (val == 0) continue;
                    if (vx.Hi != 0 || vx.Lo != 0) gxDd[vi] = gxDd[vi] - vx * val;
                    if (vy.Hi != 0 || vy.Lo != 0) gyDd[vi] = gyDd[vi] - vy * val;
                    if (vz.Hi != 0 || vz.Lo != 0) gzDd[vi] = gzDd[vi] - vz * val;
                }
            }
            var gx = activeX ? new double[count] : null;
            var gy = activeY ? new double[count] : null;
            var gz = activeZ ? new double[count] : null;
            for (int i = 0; i < count; ++i) {
                if (activeX) {
                    gx[i] = gxDd[i].Hi + gxDd[i].Lo;
                    if (!MathUtil.IsFinite(gx[i])) return double.PositiveInfinity;
                }
                if (activeY) {
                    gy[i] = gyDd[i].Hi + gyDd[i].Lo;
                    if (!MathUtil.IsFinite(gy[i])) return double.PositiveInfinity;
                }
                if (activeZ) {
                    gz[i] = gzDd[i].Hi + gzDd[i].Lo;
                    if (!MathUtil.IsFinite(gz[i])) return double.PositiveInfinity;
                }
            }
            var dx = activeX ? new double[count] : null;
            var dy = activeY ? new double[count] : null;
            var dz = activeZ ? new double[count] : null;
            if (activeX) chol.Solve(gx, dx);
            if (activeY) chol.Solve(gy, dy);
            if (activeZ) chol.Solve(gz, dz);
            double maxStep = 0;
            for (int i = 0; i < count; ++i) {
                double sx = activeX ? dx[i] : 0.0;
                double sy = activeY ? dy[i] : 0.0;
                double sz = activeZ ? dz[i] : 0.0;
                if (!MathUtil.IsFinite(sx) || !MathUtil.IsFinite(sy) || !MathUtil.IsFinite(sz))
                    return double.PositiveInfinity;
                double s = Math.Max(Math.Abs(sx), Math.Max(Math.Abs(sy), Math.Abs(sz)));
                maxStep = Math.Max(maxStep, s);
            }
            return maxStep / Math.Max(1.0, maxU);
        }

        // Apply up to 4 DD-residual refinement steps using the existing fast Cholesky factor before escalating to Schur / SparseQR.
        static bool TryRefineFastCholesky(Dictionary<int, DD>[] rowsDD, Dictionary<int, double>[] rowsExact,
            double[] mass, int[] free, double[] motionScale, int[] componentRoot,
            SparseCholesky chol, int count, Vector3d[] displacement, double[] solOnes,
            bool activeX, bool activeY, bool activeZ, double relTol, double escalateTol, double residualEscalateTol,
            out double refinedResidual)
        {
            refinedResidual = double.NaN;
            int n = rowsDD.Length;
            var gxDd = activeX ? new DD[count] : null;
            var gyDd = activeY ? new DD[count] : null;
            var gzDd = activeZ ? new DD[count] : null;
            var g1Dd = new DD[count];
            var gx = activeX ? new double[count] : null;
            var gy = activeY ? new double[count] : null;
            var gz = activeZ ? new double[count] : null;
            var g1 = new double[count];
            var dx = activeX ? new double[count] : null;
            var dy = activeY ? new double[count] : null;
            var dz = activeZ ? new double[count] : null;
            var d1 = new double[count];
            var rKeys = new int[32];
            var rVals = new DD[32];

            double prevStepErr = double.PositiveInfinity;
            double prevStep1 = double.PositiveInfinity;

            for (int it = 0; it < 4; ++it) {
                if (activeX) Array.Clear(gxDd, 0, count);
                if (activeY) Array.Clear(gyDd, 0, count);
                if (activeZ) Array.Clear(gzDd, 0, count);
                Array.Clear(g1Dd, 0, count);

                double maxU = 0;
                for (int i = 0; i < n; ++i)
                    if (free[i] >= 0) maxU = Math.Max(maxU, MaxAbs(displacement[i]));

                for (int k = 0; k < n; ++k) {
                    if (rowsDD[k].Count == 0) continue;
                    bool compMoves = motionScale[componentRoot[k]] > 0;
                    int len = 0;
                    if (rowsDD[k].Count > rKeys.Length) {
                        int cap = Math.Max(rowsDD[k].Count, rKeys.Length * 2);
                        rKeys = new int[cap];
                        rVals = new DD[cap];
                    }
                    DD lx = new DD(0), ly = new DD(0), lz = new DD(0), l1 = new DD(0);
                    foreach (var kv in rowsDD[k]) {
                        int key = kv.Key;
                        DD val = kv.Value;
                        rKeys[len] = key;
                        rVals[len++] = val;
                        if (val.Hi == 0 && val.Lo == 0) continue;
                        Vector3d u = displacement[key];
                        if (activeX && u.x != 0) lx = lx + val * u.x;
                        if (activeY && u.y != 0) ly = ly + val * u.y;
                        if (activeZ && u.z != 0) lz = lz + val * u.z;
                        if (compMoves) {
                            int fi = free[key];
                            double o = fi >= 0 ? solOnes[fi] : 1.0;
                            if (o != 0) l1 = l1 + val * o;
                        }
                    }
                    double mk = mass[k];
                    DD vx = new DD(0), vy = new DD(0), vz = new DD(0), v1 = new DD(0);
                    if (activeX && (lx.Hi != 0 || lx.Lo != 0)) {
                        vx = DD.Div(lx, mk);
                        if (!MathUtil.IsFinite(vx.Hi)) return false;
                    }
                    if (activeY && (ly.Hi != 0 || ly.Lo != 0)) {
                        vy = DD.Div(ly, mk);
                        if (!MathUtil.IsFinite(vy.Hi)) return false;
                    }
                    if (activeZ && (lz.Hi != 0 || lz.Lo != 0)) {
                        vz = DD.Div(lz, mk);
                        if (!MathUtil.IsFinite(vz.Hi)) return false;
                    }
                    if (compMoves && (l1.Hi != 0 || l1.Lo != 0)) {
                        v1 = DD.Div(l1, mk);
                        if (!MathUtil.IsFinite(v1.Hi)) return false;
                    }
                    bool anyV = (vx.Hi != 0 || vx.Lo != 0) || (vy.Hi != 0 || vy.Lo != 0) ||
                        (vz.Hi != 0 || vz.Lo != 0) || (v1.Hi != 0 || v1.Lo != 0);
                    if (!anyV) continue;
                    for (int t = 0; t < len; ++t) {
                        int vi = free[rKeys[t]];
                        if (vi < 0) continue;
                        DD val = rVals[t];
                        if (vx.Hi != 0 || vx.Lo != 0) gxDd[vi] = gxDd[vi] - vx * val;
                        if (vy.Hi != 0 || vy.Lo != 0) gyDd[vi] = gyDd[vi] - vy * val;
                        if (vz.Hi != 0 || vz.Lo != 0) gzDd[vi] = gzDd[vi] - vz * val;
                        if (v1.Hi != 0 || v1.Lo != 0) g1Dd[vi] = g1Dd[vi] - v1 * val;
                    }
                }

                for (int i = 0; i < count; ++i) {
                    if (activeX) {
                        gx[i] = gxDd[i].Hi + gxDd[i].Lo;
                        if (!MathUtil.IsFinite(gx[i])) return false;
                    }
                    if (activeY) {
                        gy[i] = gyDd[i].Hi + gyDd[i].Lo;
                        if (!MathUtil.IsFinite(gy[i])) return false;
                    }
                    if (activeZ) {
                        gz[i] = gzDd[i].Hi + gzDd[i].Lo;
                        if (!MathUtil.IsFinite(gz[i])) return false;
                    }
                    g1[i] = g1Dd[i].Hi + g1Dd[i].Lo;
                    if (!MathUtil.IsFinite(g1[i])) return false;
                }

                if (activeX) chol.Solve(gx, dx);
                if (activeY) chol.Solve(gy, dy);
                if (activeZ) chol.Solve(gz, dz);
                chol.Solve(g1, d1);

                double stepMax = 0, step1 = 0;
                for (int i = 0; i < n; ++i) {
                    int vi = free[i];
                    if (vi < 0) continue;
                    double sx = activeX ? dx[vi] : 0.0;
                    double sy = activeY ? dy[vi] : 0.0;
                    double sz = activeZ ? dz[vi] : 0.0;
                    double s1 = d1[vi];
                    if (!MathUtil.IsFinite(sx) || !MathUtil.IsFinite(sy) ||
                        !MathUtil.IsFinite(sz) || !MathUtil.IsFinite(s1)) return false;
                    double s = Math.Max(Math.Abs(sx), Math.Max(Math.Abs(sy), Math.Abs(sz)));
                    if (s > stepMax) stepMax = s;
                    if (motionScale[componentRoot[i]] > 0 && Math.Abs(s1) > step1) step1 = Math.Abs(s1);
                }

                double stepErr = stepMax / Math.Max(1.0, maxU);
                if (!MathUtil.IsFinite(stepErr) || !MathUtil.IsFinite(step1)) return false;

                if (it > 0 && ((stepErr > escalateTol && stepErr > 0.5 * prevStepErr) ||
                               (step1 > escalateTol && step1 > 0.5 * prevStep1))) {
                    return false;
                }
                if (it == 3 && (stepErr > escalateTol || step1 > escalateTol)) return false;

                for (int i = 0; i < n; ++i) {
                    int vi = free[i];
                    if (vi < 0) continue;
                    if (activeX) displacement[i].x += dx[vi];
                    if (activeY) displacement[i].y += dy[vi];
                    if (activeZ) displacement[i].z += dz[vi];
                    if (!displacement[i].IsFinite) return false;
                    if (motionScale[componentRoot[i]] > 0) {
                        solOnes[vi] += d1[vi];
                        if (!MathUtil.IsFinite(solOnes[vi])) return false;
                    }
                }

                double transErr = 0;
                for (int i = 0; i < n; ++i) {
                    int vi = free[i];
                    if (vi < 0 || motionScale[componentRoot[i]] == 0) continue;
                    transErr = Math.Max(transErr, Math.Abs(solOnes[vi] - 1.0));
                }

                if (MathUtil.IsFinite(transErr) && transErr <= escalateTol &&
                    stepErr <= escalateTol && step1 <= escalateTol) {
                    double refRes = Stationarity(rowsExact, mass, free, displacement);
                    if (MathUtil.IsFinite(refRes) && refRes <= residualEscalateTol && refRes <= relTol) {
                        refinedResidual = refRes;
                        return true;
                    }
                    return false;
                }

                prevStepErr = stepErr;
                prevStep1 = step1;
            }
            return false;
        }

        static bool AddDD(Dictionary<int, DD> row, int col, double value)
        {
            DD cur; row.TryGetValue(col, out cur);
            DD sum = cur + new DD(value);
            if (!MathUtil.IsFinite(sum.Hi)) return false;
            row[col] = sum;
            return true;
        }

        static int CompareCoord(Vector3d a, Vector3d b)
        {
            int c = a.x.CompareTo(b.x);
            if (c != 0) return c;
            c = a.y.CompareTo(b.y);
            return c != 0 ? c : a.z.CompareTo(b.z);
        }

        static int[] BuildCanonicalRank(Vector3d[] original, bool[] fixedV, bool[] active)
        {
            int n = original.Length;
            int activeCount = 0;
            for (int i = 0; i < n; ++i) if (active[i]) ++activeCount;
            var order = new int[activeCount];
            int p = 0;
            for (int i = 0; i < n; ++i) if (active[i]) order[p++] = i;
            Array.Sort(order, (a, b) => {
                int c = CompareCoord(original[a], original[b]);
                if (c != 0) return c;
                int f = (fixedV[a] ? 1 : 0).CompareTo(fixedV[b] ? 1 : 0);
                return f != 0 ? f : a.CompareTo(b);
            });
            var rank = new int[n];
            for (int i = 0; i < n; ++i) rank[i] = -1;
            for (int i = 0; i < activeCount; ++i) rank[order[i]] = i;
            return rank;
        }

        static int[] BuildCanonicalSpanExps(Vector3d[] original, List<ComponentList> activeComponents)
        {
            var spanExps = new int[original.Length];
            for (int c = 0; c < activeComponents.Count; ++c) {
                List<int> verts = activeComponents[c].Verts;
                Vector3d p0 = original[verts[0]];
                double minX = p0.x, maxX = p0.x, minY = p0.y, maxY = p0.y, minZ = p0.z, maxZ = p0.z;
                for (int i = 1; i < verts.Count; ++i) {
                    Vector3d p = original[verts[i]];
                    if (p.x < minX) minX = p.x; else if (p.x > maxX) maxX = p.x;
                    if (p.y < minY) minY = p.y; else if (p.y > maxY) maxY = p.y;
                    if (p.z < minZ) minZ = p.z; else if (p.z > maxZ) maxZ = p.z;
                }
                double halfSpan = Math.Max(0.5 * maxX - 0.5 * minX,
                    Math.Max(0.5 * maxY - 0.5 * minY, 0.5 * maxZ - 0.5 * minZ));
                int spanExp = (halfSpan > 0 && MathUtil.IsFinite(halfSpan)) ? MathUtil.FloorLog2(halfSpan) + 1 : 0;
                for (int i = 0; i < verts.Count; ++i) spanExps[verts[i]] = spanExp;
            }
            return spanExps;
        }

        static Vector3d SafeScaledDiff(Vector3d p, Vector3d q, int spanExp)
        {
            Vector3d d = p - q;
            if (d.IsFinite)
                return new Vector3d(
                    ExactPoint3.ScaleB(d.x, -spanExp),
                    ExactPoint3.ScaleB(d.y, -spanExp),
                    ExactPoint3.ScaleB(d.z, -spanExp));
            return new Vector3d(
                ExactPoint3.ScaleB(0.5 * p.x - 0.5 * q.x, 1 - spanExp),
                ExactPoint3.ScaleB(0.5 * p.y - 0.5 * q.y, 1 - spanExp),
                ExactPoint3.ScaleB(0.5 * p.z - 0.5 * q.z, 1 - spanExp));
        }

        struct CanonicalTri
        {
            public int V0, V1, V2, R0, R1, R2;
        }

        sealed class CanonicalTriComparer : IComparer<CanonicalTri>
        {
            public static readonly CanonicalTriComparer Instance = new CanonicalTriComparer();
            public int Compare(CanonicalTri t1, CanonicalTri t2)
            {
                int c0 = t1.R0.CompareTo(t2.R0);
                if (c0 != 0) return c0;
                int c1 = t1.R1.CompareTo(t2.R1);
                return c1 != 0 ? c1 : t1.R2.CompareTo(t2.R2);
            }
        }

        // Re-assembles L with double-double off-diagonal summation and exact negative row-sum diagonals in canonical coordinate order.
        static bool AssembleExactRowSumLaplacian(DMesh3 mesh, Dictionary<int, int> lookup, bool[] active,
            Vector3d[] original, int[] vertSpanExp, int[] canonRank, out Dictionary<int, DD>[] rowsDD,
            out Dictionary<int, double>[] rowsExact, out double[] massEsc)
        {
            int n = original.Length;
            rowsDD = new Dictionary<int, DD>[n];
            for (int i = 0; i < n; ++i) rowsDD[i] = new Dictionary<int, DD>();
            massEsc = new double[n];
            var activeTris = new CanonicalTri[mesh.TriangleCount];
            int triCount = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tri = mesh.GetTriangle(tid);
                int a = lookup[tri.a], b = lookup[tri.b], c = lookup[tri.c];
                if (!active[a]) continue;
                int ra = canonRank[a], rb = canonRank[b], rc = canonRank[c];
                if (ra > rb) { int tv = a; a = b; b = tv; int tr = ra; ra = rb; rb = tr; }
                if (rb > rc) { int tv = b; b = c; c = tv; int tr = rb; rb = rc; rc = tr; }
                if (ra > rb) { int tv = a; a = b; b = tv; int tr = ra; ra = rb; rb = tr; }
                activeTris[triCount++] = new CanonicalTri { V0 = a, V1 = b, V2 = c, R0 = ra, R1 = rb, R2 = rc };
            }
            Array.Sort(activeTris, 0, triCount, CanonicalTriComparer.Instance);
            for (int ti = 0; ti < triCount; ++ti) {
                CanonicalTri ct = activeTris[ti];
                int a = ct.V0, b = ct.V1, c = ct.V2;
                int se = vertSpanExp[a];
                Vector3d ab = SafeScaledDiff(original[b], original[a], se);
                Vector3d ac = SafeScaledDiff(original[c], original[a], se);
                double twiceArea = Length(ab.Cross(ac));
                double da, db, dc;
                if (!(twiceArea > 0) || !MathUtil.IsFinite(twiceArea) ||
                    !Dot(ab, ac, out da) || !Dot(-ab, ac - ab, out db) || !Dot(-ac, ab - ac, out dc)) {
                    rowsExact = null; massEsc = null; return false;
                }
                double wa = 0.5 * da / twiceArea;
                double wb = 0.5 * db / twiceArea;
                double wc = 0.5 * dc / twiceArea;
                double areaShare = twiceArea / 6.0;
                if (!MathUtil.IsFinite(wa) || !MathUtil.IsFinite(wb) || !MathUtil.IsFinite(wc) || !(areaShare > 0)) {
                    rowsExact = null; massEsc = null; return false;
                }
                if (!AddDD(rowsDD[b], c, -wa) || !AddDD(rowsDD[c], b, -wa) ||
                    !AddDD(rowsDD[a], c, -wb) || !AddDD(rowsDD[c], a, -wb) ||
                    !AddDD(rowsDD[a], b, -wc) || !AddDD(rowsDD[b], a, -wc)) {
                    rowsExact = null; massEsc = null; return false;
                }
                massEsc[a] += areaShare; massEsc[b] += areaShare; massEsc[c] += areaShare;
            }
            var diagKeys = new int[32];
            rowsExact = new Dictionary<int, double>[n];
            for (int i = 0; i < n; ++i) {
                int dCount = rowsDD[i].Count;
                rowsExact[i] = new Dictionary<int, double>(dCount + 1);
                if (dCount == 0) continue;
                if (dCount > diagKeys.Length) diagKeys = new int[Math.Max(dCount, diagKeys.Length * 2)];
                int kLen = 0;
                foreach (var kv in rowsDD[i]) diagKeys[kLen++] = kv.Key;
                for (int p = 1; p < kLen; ++p) {
                    int kvId = diagKeys[p], kr = canonRank[kvId], q = p - 1;
                    while (q >= 0 && canonRank[diagKeys[q]] > kr) { diagKeys[q + 1] = diagKeys[q]; --q; }
                    diagKeys[q + 1] = kvId;
                }
                DD sum = new DD(0);
                for (int p = 0; p < kLen; ++p) {
                    int key = diagKeys[p];
                    DD val = rowsDD[i][key];
                    sum = sum + val;
                    rowsExact[i][key] = val.Hi;
                }
                DD diag = new DD(-sum.Hi, -sum.Lo);
                if (!MathUtil.IsFinite(diag.Hi)) { rowsExact = null; massEsc = null; return false; }
                rowsDD[i][i] = diag;
                rowsExact[i][i] = diag.Hi;
            }
            return true;
        }

        internal static bool ComputeAbsScaledInverse(double[,] L, int n, out double[,] absInv)
        {
            absInv = new double[n, n];
            var tmp = new double[n];
            var colOut = new double[n];
            for (int col = 0; col < n; ++col) {
                for (int i = 0; i < n; ++i) tmp[i] = 0.0;
                for (int i = col; i < n; ++i) {
                    double s = i == col ? 1.0 : 0.0;
                    for (int k = col; k < i; ++k) s -= L[i, k] * tmp[k];
                    double v = s / L[i, i];
                    if (!MathUtil.IsFinite(v)) { absInv = null; return false; }
                    tmp[i] = v;
                }
                for (int i = n - 1; i >= 0; --i) {
                    double s = tmp[i];
                    for (int k = i + 1; k < n; ++k) s -= L[k, i] * colOut[k];
                    double v = s / L[i, i];
                    if (!MathUtil.IsFinite(v)) { absInv = null; return false; }
                    colOut[i] = v;
                }
                for (int i = 0; i < n; ++i) absInv[i, col] = Math.Abs(colOut[i]);
            }
            return true;
        }

        // Un-squared solve via mixed KKT Schur complement on L_ff: avoids squaring kappa(L).
        // Used when component handle count nc <= 64 and L_ff is SPD; falls back to SparseQR otherwise.
        internal static bool TrySolveComponentSchur(List<int> compVerts, bool[] fixedV, Dictionary<int, DD>[] rowsDD,
            Dictionary<int, double>[] rowsExact, double[] mass, Vector3d[] displacement, double relTol)
        {
            int n = rowsExact.Length;
            var freeList = new List<int>();
            var handList = new List<int>();
            for (int t = 0; t < compVerts.Count; ++t) {
                int v = compVerts[t];
                if (fixedV[v]) handList.Add(v); else freeList.Add(v);
            }
            int nf = freeList.Count, nc = handList.Count;
            if (nf == 0) return true;
            if (nc > 64 || (long)nf * nc > 2000000L) return false;

            var localFree = new int[n]; var localHand = new int[n];
            for (int i = 0; i < n; ++i) { localFree[i] = -1; localHand[i] = -1; }
            for (int i = 0; i < nf; ++i) localFree[freeList[i]] = i;
            for (int c = 0; c < nc; ++c) localHand[handList[c]] = c;

            var d = new double[nf];
            var dExp = new int[nf];
            var chol = new SparseCholesky(nf);
            for (int i = 0; i < nf; ++i) {
                int v = freeList[i];
                double diagRaw;
                if (!rowsExact[v].TryGetValue(v, out diagRaw) || !(Math.Abs(diagRaw) > 0)) return false;
                dExp[i] = Pow2SqrtInvExp(Math.Abs(diagRaw));
                d[i] = ExactPoint3.ScaleB(1.0, dExp[i]);
            }
            for (int i = 0; i < nf; ++i) {
                int v = freeList[i];
                foreach (var kv in rowsExact[v]) {
                    int j = localFree[kv.Key];
                    if (j >= i) {
                        double scaled = d[i] * kv.Value * d[j];
                        if (!MathUtil.IsFinite(scaled)) return false;
                        chol.Add(i, j, scaled);
                    }
                }
            }
            if (!chol.Factorize()) return false;

            var bd = new double[nf]; var xd = new double[nf];
            var r = new double[nf]; var dx = new double[nf];
            double worstDx = 0;
            double lastDxNorm = 0;

            Func<DD[], DD[], double, bool> solveLff = (b, x, targetTol) => {
                for (int i = 0; i < nf; ++i) bd[i] = d[i] * (b[i].Hi + b[i].Lo);
                chol.Solve(bd, xd);
                for (int i = 0; i < nf; ++i) {
                    double xi = d[i] * xd[i];
                    if (!MathUtil.IsFinite(xi)) return false;
                    x[i] = new DD(xi);
                }
                double prevNorm = double.PositiveInfinity, lastRel = 0, finalDxNorm = 0;
                for (int it = 0; it < 16; ++it) {
                    double maxR = 0, maxX = 0;
                    for (int i = 0; i < nf; ++i) {
                        int v = freeList[i];
                        DD sum = new DD(0);
                        foreach (var kv in rowsDD[v]) {
                            int j = localFree[kv.Key];
                            if (j >= 0) sum = sum + kv.Value * x[j];
                        }
                        DD ri = b[i] - sum;
                        double rs = d[i] * (ri.Hi + ri.Lo);
                        if (!MathUtil.IsFinite(rs)) return false;
                        r[i] = rs;
                        maxR = Math.Max(maxR, Math.Abs(ri.Hi));
                        maxX = Math.Max(maxX, Math.Abs(x[i].Hi));
                    }
                    if (maxR == 0) { lastRel = 0; finalDxNorm = 0; break; }
                    chol.Solve(r, dx);
                    double dxNorm = 0;
                    for (int i = 0; i < nf; ++i) {
                        double di = d[i] * dx[i];
                        if (!MathUtil.IsFinite(di)) return false;
                        dx[i] = di;
                        dxNorm = Math.Max(dxNorm, Math.Abs(di));
                    }
                    double curRel = dxNorm / Math.Max(1.0, maxX);
                    if (it > 0 && dxNorm > prevNorm) {
                        lastRel = Math.Max(lastRel, curRel);
                        finalDxNorm = Math.Max(finalDxNorm, dxNorm);
                        break;
                    }
                    for (int i = 0; i < nf; ++i) {
                        x[i] = x[i] + new DD(dx[i]);
                        if (!MathUtil.IsFinite(x[i].Hi)) return false;
                    }
                    lastRel = curRel;
                    finalDxNorm = dxNorm;
                    if (lastRel <= targetTol || (it > 0 && dxNorm >= 0.9 * prevNorm)) break;
                    prevNorm = dxNorm;
                }
                lastDxNorm = finalDxNorm;
                worstDx = Math.Max(worstDx, lastRel);
                return true;
            };

            var W = new DD[nc][];
            var colDD = new DD[nf];
            for (int c = 0; c < nc; ++c) {
                for (int i = 0; i < nf; ++i) colDD[i] = new DD(0);
                int vc = handList[c];
                foreach (var kv in rowsDD[vc]) {
                    int i = localFree[kv.Key];
                    if (i >= 0) colDD[i] = kv.Value;
                }
                W[c] = new DD[nf];
                if (!solveLff(colDD, W[c], 1e-30)) return false;
            }

            // Partition of unity: L_ff^-1 (L_fc 1_c) must equal -1_f to tolerance.
            double poErr = 0;
            for (int i = 0; i < nf; ++i) {
                DD sum = new DD(1.0);
                for (int c = 0; c < nc; ++c) sum = sum + W[c][i];
                poErr = Math.Max(poErr, Math.Abs(sum.Hi + sum.Lo));
            }
            // The two worstDx gates (here and after the displacement solves) are belt and braces (#2841 M10): the refinement error they bound
            // is already visible in the partition-of-unity error above and in the per-axis duErr checks below. A sweep of 60 Schur-routed cases
            // (sliver 1e-3..1e-13, tolerance 1e-10..1e-16, translation and bend) returned bit-identical results with both gates removed, so no
            // test input is known that only they reject; they stay as a guard against a refinement that stalls without moving those sums.
            if (!MathUtil.IsFinite(poErr) || poErr > relTol || worstDx > relTol) return false;

            var S = new DD[nc, nc];
            for (int a = 0; a < nc; ++a) {
                for (int b = a; b < nc; ++b) {
                    DD sum = new DD(a == b ? mass[handList[a]] : 0);
                    for (int i = 0; i < nf; ++i)
                        sum = sum + (W[a][i] * mass[freeList[i]]) * W[b][i];
                    if (!MathUtil.IsFinite(sum.Hi)) return false;
                    S[a, b] = S[b, a] = sum;
                }
            }
            var ds = new double[nc];
            var dsExp = new int[nc];
            for (int i = 0; i < nc; ++i) {
                if (!(S[i, i].Hi > 0)) return false;
                dsExp[i] = Pow2SqrtInvExp(S[i, i].Hi);
                ds[i] = ExactPoint3.ScaleB(1.0, dsExp[i]);
            }
            var LS = new double[nc, nc];
            for (int i = 0; i < nc; ++i) {
                for (int j = 0; j <= i; ++j) {
                    double sum = ds[i] * S[i, j].Hi * ds[j];
                    for (int k = 0; k < j; ++k) sum -= LS[i, k] * LS[j, k];
                    if (i == j) {
                        if (!(sum > 0) || !MathUtil.IsFinite(sum)) return false;
                        LS[i, i] = Math.Sqrt(sum);
                    } else {
                        LS[i, j] = sum / LS[j, j];
                    }
                }
            }

            if (!ComputeAbsScaledInverse(LS, nc, out double[,] absScaledSInv)) return false;

            double sInvInfNorm = 0;
            for (int i = 0; i < nc; ++i) {
                double rowSum = 0;
                for (int k = 0; k < nc; ++k) rowSum += absScaledSInv[i, k];
                if (rowSum > sInvInfNorm) sInvInfNorm = rowSum;
            }
            if (!MathUtil.IsFinite(sInvInfNorm) || sInvInfNorm * (double)nc * (nc + 1) > 1e13) return false;

            // Pre-solve Z[c] = L_ff^-1 (M_f W[c]) per handle in exponent-separated form so sensitivity avoids
            // both L_ff^-1 sign cancellation on obtuse triangles and (mass * sumW) underflow on tiny-mass subregions.
            var zAbs = new double[nc][];
            var zExp = new int[nc];
            var bZdd = new DD[nf];
            var zDD = new DD[nf];
            for (int c = 0; c < nc; ++c) {
                int maxRhsExp = int.MinValue;
                for (int i = 0; i < nf; ++i) {
                    if (W[c][i].Hi != 0 && mass[freeList[i]] > 0) {
                        int e = dExp[i] + MathUtil.FloorLog2(mass[freeList[i]]) + MathUtil.FloorLog2(Math.Abs(W[c][i].Hi));
                        if (e > maxRhsExp) maxRhsExp = e;
                    }
                }
                zAbs[c] = new double[nf];
                if (maxRhsExp == int.MinValue) {
                    zExp[c] = 0;
                    continue;
                }
                int rhsShift = -maxRhsExp;
                zExp[c] = maxRhsExp;
                for (int i = 0; i < nf; ++i) {
                    bZdd[i] = ScaleDDProd(W[c][i], mass[freeList[i]], dExp[i] + rhsShift);
                    bd[i] = bZdd[i].Hi + bZdd[i].Lo;
                    if (!MathUtil.IsFinite(bd[i])) return false;
                }
                chol.Solve(bd, xd);
                for (int i = 0; i < nf; ++i) {
                    if (!MathUtil.IsFinite(xd[i])) return false;
                    zDD[i] = new DD(xd[i]);
                }
                double zPrevNorm = double.PositiveInfinity, lastZRel = 0;
                for (int zit = 0; zit < 4; ++zit) {
                    double maxR = 0, maxZ = 0;
                    for (int i = 0; i < nf; ++i) {
                        int v = freeList[i];
                        DD sum = new DD(0);
                        foreach (var kv in rowsDD[v]) {
                            int j = localFree[kv.Key];
                            if (j >= 0) sum = sum + ScaleDDPow2(kv.Value, dExp[i] + dExp[j]) * zDD[j];
                        }
                        DD ri = bZdd[i] - sum;
                        r[i] = ri.Hi + ri.Lo;
                        if (!MathUtil.IsFinite(r[i])) return false;
                        maxR = Math.Max(maxR, Math.Abs(ri.Hi));
                        maxZ = Math.Max(maxZ, Math.Abs(zDD[i].Hi));
                    }
                    if (maxR == 0) { lastZRel = 0; break; }
                    chol.Solve(r, dx);
                    double dzNorm = 0;
                    for (int i = 0; i < nf; ++i) {
                        if (!MathUtil.IsFinite(dx[i])) return false;
                        dzNorm = Math.Max(dzNorm, Math.Abs(dx[i]));
                    }
                    double curZRel = dzNorm / Math.Max(1.0, maxZ);
                    if (zit > 0 && dzNorm > zPrevNorm) {
                        lastZRel = Math.Max(lastZRel, curZRel);
                        break;
                    }
                    for (int i = 0; i < nf; ++i) {
                        zDD[i] = zDD[i] + new DD(dx[i]);
                        if (!MathUtil.IsFinite(zDD[i].Hi)) return false;
                    }
                    lastZRel = curZRel;
                    if (lastZRel <= 1e-6 || (zit > 0 && dzNorm >= 0.9 * zPrevNorm)) break;
                    zPrevNorm = dzNorm;
                }
                if (!MathUtil.IsFinite(lastZRel) || lastZRel > 0.1) return false;
                for (int i = 0; i < nf; ++i) zAbs[c][i] = Math.Abs(zDD[i].Hi);
            }

            var uf = new double[3][];
            var u0 = new DD[nf]; var du = new DD[nf];
            var rhs0 = new DD[nf]; var rhs1 = new DD[nf];
            var rc = new DD[nc]; var rcRes = new double[nc]; var lastRcResAbs = new double[nc];
            var ys = new double[nc]; var dys = new double[nc]; var ysDD = new DD[nc];
            var rowAbsSumFree = new double[nc];
            var boundCArr = new double[nc];
            var ecArr = new double[nc];
            for (int c = 0; c < nc; ++c) {
                double rsAbs = 0;
                foreach (var kv in rowsDD[handList[c]])
                    if (localFree[kv.Key] >= 0) rsAbs += Math.Abs(kv.Value.Hi);
                rowAbsSumFree[c] = rsAbs;
            }
            for (int axis = 0; axis < 4; ++axis) {
                for (int i = 0; i < nf; ++i) {
                    int v = freeList[i];
                    DD sum = new DD(0);
                    foreach (var kv in rowsDD[v])
                        if (localHand[kv.Key] >= 0) {
                            double hc = axis < 3 ? displacement[kv.Key][axis] : 1.0;
                            sum = sum + kv.Value * hc;
                        }
                    rhs0[i] = new DD(-sum.Hi, -sum.Lo);
                    if (!MathUtil.IsFinite(rhs0[i].Hi)) return false;
                }
                if (!solveLff(rhs0, u0, 1e-30)) return false;
                double u0DxNorm = lastDxNorm;
                double maxU0 = 0;
                for (int i = 0; i < nf; ++i) maxU0 = Math.Max(maxU0, Math.Abs(u0[i].Hi));

                double maxRcBound = 0;
                for (int c = 0; c < nc; ++c) {
                    int vc = handList[c];
                    DD sum = new DD(0);
                    double boundC = 0;
                    foreach (var kv in rowsDD[vc]) {
                        int fi = localFree[kv.Key];
                        DD uVal = fi >= 0 ? u0[fi] : new DD(axis < 3 ? displacement[kv.Key][axis] : 1.0);
                        sum = sum + kv.Value * uVal;
                        boundC += Math.Abs(kv.Value.Hi) * Math.Abs(uVal.Hi);
                    }
                    if (!MathUtil.IsFinite(sum.Hi) || !MathUtil.IsFinite(boundC)) return false;
                    rc[c] = sum;
                    boundCArr[c] = boundC;
                    maxRcBound = Math.Max(maxRcBound, boundC);
                }
                for (int i = 0; i < nc; ++i) {
                    double sum = ds[i] * (rc[i].Hi + rc[i].Lo);
                    for (int k = 0; k < i; ++k) sum -= LS[i, k] * ys[k];
                    ys[i] = sum / LS[i, i];
                }
                for (int i = nc - 1; i >= 0; --i) {
                    double sum = ys[i];
                    for (int k = i + 1; k < nc; ++k) sum -= LS[k, i] * ys[k];
                    ys[i] = sum / LS[i, i];
                }
                for (int i = 0; i < nc; ++i) {
                    double val = ys[i] * ds[i];
                    if (!MathUtil.IsFinite(val)) return false;
                    ysDD[i] = new DD(val);
                }

                double sPrevNorm = double.PositiveInfinity, sStepErr = 0;
                bool updatedYs = false, sStalled = false;
                for (int sit = 0; sit < 8; ++sit) {
                    double maxR = 0, maxY = 0;
                    bool allSmall = true;
                    updatedYs = false;
                    for (int i = 0; i < nc; ++i) {
                        DD sSum = new DD(0);
                        for (int j = 0; j < nc; ++j) sSum = sSum + S[i, j] * ysDD[j];
                        DD ri = rc[i] - sSum;
                        double rSigned = ri.Hi + ri.Lo;
                        double rScaled = ds[i] * rSigned;
                        if (!MathUtil.IsFinite(rScaled)) return false;
                        double absR = Math.Abs(rSigned);
                        lastRcResAbs[i] = absR;
                        if (absR > 1e-30 * boundCArr[i]) allSmall = false;
                        rcRes[i] = rScaled;
                        maxR = Math.Max(maxR, Math.Abs(ri.Hi));
                        maxY = Math.Max(maxY, Math.Abs(ysDD[i].Hi));
                    }
                    if (maxR == 0 || (maxRcBound > 0 && allSmall)) { sStepErr = 0; break; }
                    for (int i = 0; i < nc; ++i) {
                        double sum = rcRes[i];
                        for (int k = 0; k < i; ++k) sum -= LS[i, k] * dys[k];
                        dys[i] = sum / LS[i, i];
                    }
                    for (int i = nc - 1; i >= 0; --i) {
                        double sum = dys[i];
                        for (int k = i + 1; k < nc; ++k) sum -= LS[k, i] * dys[k];
                        dys[i] = sum / LS[i, i];
                    }
                    double dyNorm = 0;
                    for (int i = 0; i < nc; ++i) {
                        double val = dys[i] * ds[i];
                        if (!MathUtil.IsFinite(val)) return false;
                        dys[i] = val;
                        dyNorm = Math.Max(dyNorm, Math.Abs(val));
                    }
                    double denom = maxY > 0 ? maxY : (dyNorm > 0 ? dyNorm : 1.0);
                    double curRel = dyNorm / denom;
                    if (sit > 0 && dyNorm > sPrevNorm) {
                        sStepErr = Math.Max(sStepErr, curRel);
                        sStalled = true;
                        break;
                    }
                    for (int i = 0; i < nc; ++i) {
                        ysDD[i] = ysDD[i] + new DD(dys[i]);
                        if (!MathUtil.IsFinite(ysDD[i].Hi)) return false;
                    }
                    updatedYs = true;
                    sStepErr = curRel;
                    if (sStepErr <= 1e-30) break;
                    if (sit > 0 && dyNorm >= 0.9 * sPrevNorm) {
                        sStalled = true;
                        break;
                    }
                    sPrevNorm = dyNorm;
                }
                if (!MathUtil.IsFinite(sStepErr) || sStepErr > relTol || (sStalled && sStepErr > 1e-24)) return false;
                if (updatedYs) {
                    for (int i = 0; i < nc; ++i) {
                        DD sSum = new DD(0);
                        for (int j = 0; j < nc; ++j) sSum = sSum + S[i, j] * ysDD[j];
                        DD ri = rc[i] - sSum;
                        double absR = Math.Abs(ri.Hi + ri.Lo);
                        if (!MathUtil.IsFinite(absR)) return false;
                        lastRcResAbs[i] = absR;
                    }
                }

                for (int i = 0; i < nf; ++i) {
                    DD vf = new DD(0);
                    for (int c = 0; c < nc; ++c) vf = vf - ysDD[c] * W[c][i];
                    rhs1[i] = vf * mass[freeList[i]];
                    if (!MathUtil.IsFinite(rhs1[i].Hi)) return false;
                }
                if (!solveLff(rhs1, du, 1e-30)) return false;

                if (axis == 3) {
                    double schurTransErr = 0;
                    for (int i = 0; i < nf; ++i) {
                        double val = (u0[i] + du[i]).Hi;
                        if (!MathUtil.IsFinite(val)) return false;
                        schurTransErr = Math.Max(schurTransErr, Math.Abs(val - 1.0));
                    }
                    if (!MathUtil.IsFinite(schurTransErr) || schurTransErr > relTol) return false;
                    continue;
                }

                int maxEcScaledExp = int.MinValue;
                for (int c = 0; c < nc; ++c) {
                    double ec = 1e-30 * boundCArr[c] + u0DxNorm * rowAbsSumFree[c] + lastRcResAbs[c];
                    if (!MathUtil.IsFinite(ec)) return false;
                    ecArr[c] = ec;
                    if (ec > 0) {
                        int e = dsExp[c] + MathUtil.FloorLog2(ec);
                        if (e > maxEcScaledExp) maxEcScaledExp = e;
                    }
                }
                if (maxEcScaledExp != int.MinValue) {
                    int ecShift = -maxEcScaledExp;
                    for (int c = 0; c < nc; ++c) {
                        double rs = ecArr[c] > 0 ? ExactPoint3.ScaleB(ecArr[c], dsExp[c] + ecShift) : 0.0;
                        if (!MathUtil.IsFinite(rs)) return false;
                        rcRes[c] = rs;
                    }
                    for (int i = 0; i < nc; ++i) {
                        double sum = 0;
                        for (int k = 0; k < nc; ++k) sum += absScaledSInv[i, k] * rcRes[k];
                        if (!MathUtil.IsFinite(sum)) return false;
                        dys[i] = sum;
                    }
                    double duErrNorm = 0;
                    for (int i = 0; i < nf; ++i) {
                        double vErr = 0;
                        for (int c = 0; c < nc; ++c) {
                            if (dys[c] == 0 || zAbs[c][i] == 0) continue;
                            double term = ScaleProd(dys[c], zAbs[c][i], dsExp[c] + maxEcScaledExp + zExp[c] + dExp[i]);
                            if (!MathUtil.IsFinite(term)) return false;
                            vErr += term;
                            if (!MathUtil.IsFinite(vErr)) return false;
                        }
                        if (vErr > duErrNorm) duErrNorm = vErr;
                    }
                    if (duErrNorm / Math.Max(1.0, maxU0) > relTol) return false;
                }

                uf[axis] = new double[nf];
                for (int i = 0; i < nf; ++i) {
                    double val = (u0[i] + du[i]).Hi;
                    if (!MathUtil.IsFinite(val)) return false;
                    uf[axis][i] = val;
                }
            }
            if (!MathUtil.IsFinite(worstDx) || worstDx > relTol) return false;
            for (int i = 0; i < nf; ++i)
                displacement[freeList[i]] = new Vector3d(uf[0][i], uf[1][i], uf[2][i]);
            return true;
        }

        sealed class KeyComparer : IComparer<int>
        {
            readonly int[] keys;
            public KeyComparer(int[] keys) { this.keys = keys; }
            public int Compare(int a, int b) { return keys[a].CompareTo(keys[b]); }
        }

        // Produces a topological canonical vertex order for the component using Hopcroft / McKay / Paige-Tarjan
        // 1-WL partition refinement (split by fixedV, degree, and sorted neighbour hit counts), breaking ties only
        // within equivariant cells by canonicalRank (for frame invariance whenever 1-WL yields singletons or orbits).
        static int[] BuildTopologicalCanonicalOrder(List<int> compVerts, bool[] fixedV,
            Dictionary<int, double>[] rowsExact, int[] canonicalRank)
        {
            return BuildTopologicalCanonicalOrder(compVerts, fixedV, rowsExact.Length, g => rowsExact[g].Keys, canonicalRank);
        }

        static int[] BuildTopologicalCanonicalOrder(List<int> compVerts, bool[] fixedV, int n,
            Func<int, IEnumerable<int>> neighbours, int[] canonicalRank)
        {
            int m = compVerts.Count;
            if (m <= 1) return compVerts.ToArray();

            var globalOf = new int[m];
            var localOf = new int[n];
            for (int i = 0; i < n; ++i) localOf[i] = -1;
            var tieRank = new int[m];
            for (int i = 0; i < m; ++i) {
                int g = compVerts[i];
                globalOf[i] = g;
                localOf[g] = i;
                tieRank[i] = canonicalRank != null ? canonicalRank[g] : g;
            }

            // Build symmetrized, deduplicated undirected CSR adjacency in local [0, m) indices (retaining cot==0 edges).
            var rawCount = new int[m];
            for (int li = 0; li < m; ++li) {
                foreach (int key in neighbours(globalOf[li])) {
                    int lu = localOf[key];
                    if (lu >= 0 && lu != li) { rawCount[li]++; rawCount[lu]++; }
                }
            }
            var rawPtr = new int[m + 1];
            for (int i = 0; i < m; ++i) rawPtr[i + 1] = rawPtr[i] + rawCount[i];
            var rawWrite = (int[])rawPtr.Clone();
            var adjIdx = new int[rawPtr[m]];
            for (int li = 0; li < m; ++li) {
                foreach (int key in neighbours(globalOf[li])) {
                    int lu = localOf[key];
                    if (lu >= 0 && lu != li) {
                        adjIdx[rawWrite[li]++] = lu;
                        adjIdx[rawWrite[lu]++] = li;
                    }
                }
            }
            var deg = new int[m];
            var adjPtr = new int[m + 1];
            var mark = new int[m];
            for (int i = 0; i < m; ++i) mark[i] = -1;
            int adjWrite = 0;
            for (int li = 0; li < m; ++li) {
                adjPtr[li] = adjWrite;
                int end = rawPtr[li + 1];
                for (int q = rawPtr[li]; q < end; ++q) {
                    int u = adjIdx[q];
                    if (mark[u] != li) {
                        mark[u] = li;
                        adjIdx[adjWrite++] = u;
                    }
                }
                deg[li] = adjWrite - adjPtr[li];
            }
            adjPtr[m] = adjWrite;

            var order = new int[m];
            for (int i = 0; i < m; ++i) order[i] = i;
            Array.Sort(order, (a, b) => {
                int f = (fixedV[globalOf[a]] ? 1 : 0).CompareTo(fixedV[globalOf[b]] ? 1 : 0);
                if (f != 0) return f;
                int d = deg[a].CompareTo(deg[b]);
                return d != 0 ? d : tieRank[a].CompareTo(tieRank[b]);
            });
            var inv = new int[m];
            for (int p = 0; p < m; ++p) inv[order[p]] = p;

            var cellStart = new int[m];
            var cellSize = new int[m];
            var cellOf = new int[m];
            var cellSorted = new bool[m];
            var inQueue = new bool[m];
            var queue = new int[m];
            int cellCount = 0, qHead = 0, qTail = 0, qCount = 0;

            // Indexed binary min-heap of non-singleton cells keyed by (cellSize asc, cellStart asc).
            var nsHeap = new int[m];
            var nsPos = new int[m];
            for (int i = 0; i < m; ++i) nsPos[i] = -1;
            int nsCount = 0;

            bool HeapLess(int c1, int c2)
            {
                int s1 = cellSize[c1], s2 = cellSize[c2];
                return s1 != s2 ? s1 < s2 : cellStart[c1] < cellStart[c2];
            }
            void HeapSiftUp(int pos)
            {
                int item = nsHeap[pos];
                while (pos > 0) {
                    int par = (pos - 1) >> 1;
                    int pc = nsHeap[par];
                    if (!HeapLess(item, pc)) break;
                    nsHeap[pos] = pc; nsPos[pc] = pos;
                    pos = par;
                }
                nsHeap[pos] = item; nsPos[item] = pos;
            }
            void HeapSiftDown(int pos)
            {
                int item = nsHeap[pos];
                while (true) {
                    int l = (pos << 1) + 1;
                    if (l >= nsCount) break;
                    int best = l;
                    int r = l + 1;
                    if (r < nsCount && HeapLess(nsHeap[r], nsHeap[l])) best = r;
                    if (!HeapLess(nsHeap[best], item)) break;
                    int bc = nsHeap[best];
                    nsHeap[pos] = bc; nsPos[bc] = pos;
                    pos = best;
                }
                nsHeap[pos] = item; nsPos[item] = pos;
            }
            void HeapPush(int c)
            {
                nsHeap[nsCount] = c;
                nsPos[c] = nsCount;
                HeapSiftUp(nsCount++);
            }
            void HeapUpdateOrRemove(int c)
            {
                int pos = nsPos[c];
                if (cellSize[c] > 1) {
                    if (pos < 0) { HeapPush(c); }
                    else { HeapSiftUp(pos); HeapSiftDown(nsPos[c]); }
                } else if (pos >= 0) {
                    int last = nsHeap[--nsCount];
                    nsPos[c] = -1;
                    if (pos < nsCount) {
                        nsHeap[pos] = last; nsPos[last] = pos;
                        HeapSiftUp(pos); HeapSiftDown(nsPos[last]);
                    }
                }
            }
            void Enqueue(int c)
            {
                if (!inQueue[c]) {
                    inQueue[c] = true;
                    queue[qTail++] = c;
                    if (qTail == m) qTail = 0;
                    ++qCount;
                }
            }

            {
                int i = 0;
                while (i < m) {
                    bool fx0 = fixedV[globalOf[order[i]]];
                    int deg0 = deg[order[i]];
                    int j = i + 1;
                    while (j < m && fixedV[globalOf[order[j]]] == fx0 && deg[order[j]] == deg0) ++j;
                    int cid = cellCount++;
                    cellStart[cid] = i;
                    cellSize[cid] = j - i;
                    cellSorted[cid] = true; // initial order already sorted by tieRank within (fixedV, deg)
                    for (int p = i; p < j; ++p) cellOf[order[p]] = cid;
                    if (j - i > 1) HeapPush(cid);
                    Enqueue(cid);
                    i = j;
                }
            }

            var hit = new int[m];
            var cellTouchHead = new int[m];
            for (int i = 0; i < m; ++i) cellTouchHead[i] = -1;
            var cellTouchCount = new int[m];
            var touchNext = new int[m];
            var touchedCells = new int[m];
            var cellStartComp = new KeyComparer(cellStart);
            var hitComp = new KeyComparer(hit);
            var tieComp = new KeyComparer(tieRank);
            int initTmp = m < 128 ? m : 128;
            var tmpVerts = new int[initTmp];
            var subStarts = new int[initTmp + 1];
            var subSizes = new int[initTmp + 1];

            void Refine()
            {
                while (qCount > 0) {
                    int s = queue[qHead++];
                    if (qHead == m) qHead = 0;
                    --qCount;
                    inQueue[s] = false;

                    int touchedCellCount = 0;
                    int s0 = cellStart[s], s1 = s0 + cellSize[s];
                    for (int p = s0; p < s1; ++p) {
                        int u = order[p];
                        int e0 = adjPtr[u], e1 = adjPtr[u + 1];
                        for (int e = e0; e < e1; ++e) {
                            int v = adjIdx[e];
                            if (hit[v] == 0) {
                                int cv = cellOf[v];
                                if (cellTouchCount[cv] == 0) touchedCells[touchedCellCount++] = cv;
                                touchNext[v] = cellTouchHead[cv];
                                cellTouchHead[cv] = v;
                                cellTouchCount[cv]++;
                            }
                            hit[v]++;
                        }
                    }

                    if (touchedCellCount > 1)
                        Array.Sort(touchedCells, 0, touchedCellCount, cellStartComp);

                    for (int tci = 0; tci < touchedCellCount; ++tci) {
                        int c = touchedCells[tci];
                        int k = cellTouchCount[c];
                        if (k > tmpVerts.Length) tmpVerts = new int[Math.Max(k, tmpVerts.Length * 2)];
                        int tv = cellTouchHead[c];
                        for (int ti = 0; ti < k; ++ti) {
                            tmpVerts[ti] = tv;
                            tv = touchNext[tv];
                        }
                        cellTouchHead[c] = -1;
                        cellTouchCount[c] = 0;

                        int st = cellStart[c], sz = cellSize[c];
                        if (sz <= 1) { hit[tmpVerts[0]] = 0; continue; }
                        if (k == sz) {
                            int h0 = hit[tmpVerts[0]];
                            bool allSame = true;
                            for (int ti = 1; ti < k; ++ti) {
                                if (hit[tmpVerts[ti]] != h0) { allSame = false; break; }
                            }
                            if (allSame) {
                                for (int ti = 0; ti < k; ++ti) hit[tmpVerts[ti]] = 0;
                                continue;
                            }
                        }

                        // Partition cell c in-place in O(k): untouched (hit==0) at [st .. boundary-1],
                        // touched (hit>0) moved to [boundary .. st+sz-1] and sorted by ascending hit[v].
                        int boundary = st + sz - k;
                        int back = st + sz - 1;
                        for (int ti = 0; ti < k; ++ti) {
                            int v = tmpVerts[ti];
                            int pos = inv[v];
                            if (pos < boundary) {
                                while (hit[order[back]] > 0) --back;
                                int w = order[back];
                                order[pos] = w; inv[w] = pos;
                                order[back] = v; inv[v] = back;
                                --back;
                            }
                        }

                        if (k <= 16) {
                            for (int i = 1; i < k; ++i) {
                                int vk = tmpVerts[i], hk = hit[vk], p = i - 1;
                                while (p >= 0 && hit[tmpVerts[p]] > hk) { tmpVerts[p + 1] = tmpVerts[p]; --p; }
                                tmpVerts[p + 1] = vk;
                            }
                        } else {
                            Array.Sort(tmpVerts, 0, k, hitComp);
                        }
                        for (int ti = 0; ti < k; ++ti) {
                            int v = tmpVerts[ti];
                            order[boundary + ti] = v;
                            inv[v] = boundary + ti;
                        }

                        if (k + 1 > subStarts.Length) {
                            int nc = Math.Max(k + 1, subStarts.Length * 2);
                            subStarts = new int[nc]; subSizes = new int[nc];
                        }
                        int subCount = 0;
                        if (k < sz) {
                            subStarts[subCount] = st;
                            subSizes[subCount++] = sz - k;
                        }
                        {
                            int p = boundary, end = st + sz;
                            while (p < end) {
                                int hp = hit[order[p]], q = p + 1;
                                while (q < end && hit[order[q]] == hp) ++q;
                                subStarts[subCount] = p;
                                subSizes[subCount++] = q - p;
                                p = q;
                            }
                        }

                        int maxIdx = 0;
                        for (int idx = 1; idx < subCount; ++idx)
                            if (subSizes[idx] > subSizes[maxIdx]) maxIdx = idx;
                        bool wasInQ = inQueue[c];
                        for (int idx = 0; idx < subCount; ++idx) {
                            int sst = subStarts[idx], ssz = subSizes[idx];
                            int cid;
                            if (idx == maxIdx) {
                                cid = c;
                                cellStart[cid] = sst; cellSize[cid] = ssz;
                                cellSorted[cid] = ssz <= 1;
                                HeapUpdateOrRemove(cid);
                            } else {
                                cid = cellCount++;
                                cellStart[cid] = sst; cellSize[cid] = ssz;
                                cellSorted[cid] = ssz <= 1;
                                for (int pp = sst; pp < sst + ssz; ++pp) cellOf[order[pp]] = cid;
                                if (ssz > 1) HeapPush(cid);
                            }
                            if (wasInQ || idx != maxIdx) Enqueue(cid);
                        }

                        for (int ti = 0; ti < k; ++ti) hit[tmpVerts[ti]] = 0;
                    }
                }
            }

            Refine();
            while (nsCount > 0) {
                int bestC = nsHeap[0];
                int st = cellStart[bestC], sz = cellSize[bestC];
                if (!cellSorted[bestC]) {
                    Array.Sort(order, st, sz, tieComp);
                    for (int p = st; p < st + sz; ++p) inv[order[p]] = p;
                    cellSorted[bestC] = true;
                }
                int v = order[st];
                int newC = cellCount++;
                cellStart[newC] = st; cellSize[newC] = 1;
                cellOf[v] = newC;
                cellSorted[newC] = true;
                cellStart[bestC] = st + 1; cellSize[bestC] = sz - 1;
                HeapUpdateOrRemove(bestC);
                Enqueue(newC);
                Refine();
            }

            var result = new int[m];
            for (int p = 0; p < m; ++p) result[p] = globalOf[order[p]];
            return result;
        }

        // Fallback un-squared least-squares solver: row-by-row Givens QR of M^{-1/2} L_{:,f} D
        // (George & Heath 1980) with Bjorck (1967) CSNE refinement. Handles large nc and indefinite L_ff.
        internal static QrOutcome TrySolveComponentSparseQR(List<int> compVerts, bool[] fixedV, Dictionary<int, DD>[] rowsDD,
            Dictionary<int, double>[] rowsExact, double[] mass, Vector3d[] displacement, double relTol,
            long maxContributions, ref long qrWork, long maxQrWork, int[] canonicalRank = null)
        {
            int n = rowsExact.Length;
            int m = compVerts.Count;
            int[] verts = BuildTopologicalCanonicalOrder(compVerts, fixedV, rowsExact, canonicalRank);

            var freeList = new List<int>();
            for (int t = 0; t < m; ++t) if (!fixedV[verts[t]]) freeList.Add(verts[t]);
            int nf = freeList.Count;
            if (nf == 0) return QrOutcome.Success;

            var localFree = new int[n];
            for (int i = 0; i < n; ++i) localFree[i] = -1;
            for (int i = 0; i < nf; ++i) localFree[freeList[i]] = i;

            // Obtain fill-reducing column permutation of A^T A from symbolic Cholesky analysis (no numeric factorization).
            var rowLower = new List<int>[nf];
            var fl = new List<int>(16);
            for (int t = 0; t < m; ++t) {
                int k = verts[t];
                fl.Clear();
                foreach (var kv in rowsExact[k]) {
                    int fi = localFree[kv.Key];
                    if (fi >= 0) fl.Add(fi);
                }
                for (int a = 0; a < fl.Count; ++a)
                    for (int b = 0; b < a; ++b) {
                        int hi = fl[a] > fl[b] ? fl[a] : fl[b];
                        int lo = fl[a] > fl[b] ? fl[b] : fl[a];
                        if (rowLower[hi] == null) rowLower[hi] = new List<int>(8);
                        rowLower[hi].Add(lo);
                    }
            }
            var colCounts = new int[nf + 1];
            for (int c = 0; c < nf; ++c) colCounts[c + 1] = 1; // diagonal always present
            var mark = new int[nf];
            for (int i = 0; i < nf; ++i) mark[i] = -1;
            for (int r = 0; r < nf; ++r) {
                var list = rowLower[r];
                if (list == null) continue;
                int w = 0;
                for (int i = 0; i < list.Count; ++i) {
                    int c = list[i];
                    if (mark[c] != r) {
                        mark[c] = r;
                        list[w++] = c;
                        colCounts[c + 1]++;
                    }
                }
                if (w < list.Count) list.RemoveRange(w, list.Count - w);
            }
            for (int c = 0; c < nf; ++c) colCounts[c + 1] += colCounts[c];
            var aColPtr = (int[])colCounts.Clone();
            var aRow = new int[colCounts[nf]];
            for (int c = 0; c < nf; ++c) aRow[colCounts[c]++] = c;
            for (int r = 0; r < nf; ++r) {
                var list = rowLower[r];
                if (list == null) continue;
                for (int i = 0; i < list.Count; ++i)
                    aRow[colCounts[list[i]]++] = r;
            }
            var analysis = new CholeskyAnalysis(nf, 1, aColPtr, aRow, false, CholeskyDefaultOrdering.For(nf));
            int[] iperm = analysis.IPerm;

            var invSqrtM = new double[m];
            var colMaxExp = new int[nf];
            for (int i = 0; i < nf; ++i) colMaxExp[i] = int.MinValue;
            for (int t = 0; t < m; ++t) {
                int k = verts[t];
                double im = 1.0 / Math.Sqrt(mass[k]);
                if (!MathUtil.IsFinite(im)) return QrOutcome.NumericalFailure;
                invSqrtM[t] = im;
                int imExp = MathUtil.FloorLog2(im);
                foreach (var kv in rowsExact[k]) {
                    int fi = localFree[kv.Key];
                    if (fi >= 0 && kv.Value != 0) {
                        int e = imExp + MathUtil.FloorLog2(Math.Abs(kv.Value));
                        if (e > colMaxExp[fi]) colMaxExp[fi] = e;
                    }
                }
            }
            var colScaleExp = new int[nf];
            for (int i = 0; i < nf; ++i) colScaleExp[i] = Pow2ScaleExp(colMaxExp[i]);

            // Build sparse rows of [M^{-1/2} L_f D | bx, by, bz, bOnes] and bucket-sort by first column (deterministic, O(m+nf)).
            var rowCols = new int[m][];
            var rowVals = new double[m][];
            var rowBx = new double[m]; var rowBy = new double[m]; var rowBz = new double[m]; var rowB1 = new double[m];
            var head = new int[nf]; var next = new int[m];
            for (int j = 0; j < nf; ++j) head[j] = -1;
            var colsTmp = new List<int>(16); var valsTmp = new List<double>(16);
            for (int t = m - 1; t >= 0; --t) {
                int k = verts[t];
                double im = invSqrtM[t];
                colsTmp.Clear(); valsTmp.Clear();
                DD cx = new DD(0), cy = new DD(0), cz = new DD(0), c1 = new DD(0);
                foreach (var kv in rowsDD[k]) {
                    int fi = localFree[kv.Key];
                    if (fi >= 0) {
                        double scaled = ScaleProd(im, kv.Value.Hi, colScaleExp[fi]);
                        if (!MathUtil.IsFinite(scaled)) return QrOutcome.NumericalFailure;
                        colsTmp.Add(iperm[fi]); valsTmp.Add(scaled);
                    } else {
                        Vector3d dc = displacement[kv.Key];
                        cx = cx + kv.Value * dc.x;
                        cy = cy + kv.Value * dc.y;
                        cz = cz + kv.Value * dc.z;
                        c1 = c1 + kv.Value;
                    }
                }
                if (colsTmp.Count == 0) { next[t] = -1; continue; }
                // Insertion sort keeps column indices strictly ascending without System.Array.Sort.
                for (int i = 1; i < colsTmp.Count; ++i) {
                    int ck = colsTmp[i]; double vk = valsTmp[i];
                    int p = i - 1;
                    while (p >= 0 && colsTmp[p] > ck) { colsTmp[p + 1] = colsTmp[p]; valsTmp[p + 1] = valsTmp[p]; --p; }
                    colsTmp[p + 1] = ck; valsTmp[p + 1] = vk;
                }
                rowCols[t] = colsTmp.ToArray(); rowVals[t] = valsTmp.ToArray();
                rowBx[t] = -im * (cx.Hi + cx.Lo); rowBy[t] = -im * (cy.Hi + cy.Lo);
                rowBz[t] = -im * (cz.Hi + cz.Lo); rowB1[t] = -im * (c1.Hi + c1.Lo);
                if (!MathUtil.IsFinite(rowBx[t]) || !MathUtil.IsFinite(rowBy[t]) ||
                    !MathUtil.IsFinite(rowBz[t]) || !MathUtil.IsFinite(rowB1[t])) return QrOutcome.NumericalFailure;
                int fc = rowCols[t][0];
                next[t] = head[fc]; head[fc] = t;
            }

            var rCols = new int[nf][]; var rVals = new double[nf][];
            var rLen = new int[nf];
            var rBx = new double[nf]; var rBy = new double[nf]; var rBz = new double[nf]; var rB1 = new double[nf];
            var wCols = new int[64]; var wVals = new double[64];
            var nWCols = new int[64]; var nWVals = new double[64];
            var nRCols = new int[64]; var nRVals = new double[64];
            long maxRNnz = maxContributions <= long.MaxValue / 2 ? maxContributions * 2 : long.MaxValue;
            long curRNnz = 0;

            for (int bucket = 0; bucket < nf; ++bucket) {
                for (int rIdx = head[bucket]; rIdx >= 0; rIdx = next[rIdx]) {
                    int[] rc0 = rowCols[rIdx]; double[] rv0 = rowVals[rIdx];
                    int wLen = rc0.Length;
                    if (wLen > wCols.Length) {
                        int cap = Math.Max(wLen, wCols.Length * 2);
                        wCols = new int[cap]; wVals = new double[cap];
                    }
                    Array.Copy(rc0, 0, wCols, 0, wLen);
                    Array.Copy(rv0, 0, wVals, 0, wLen);
                    double wx = rowBx[rIdx], wy = rowBy[rIdx], wz = rowBz[rIdx], w1 = rowB1[rIdx];

                    while (wLen > 0) {
                        int j = wCols[0]; double wj = wVals[0];
                        if (rCols[j] == null) {
                            qrWork += wLen;
                            if (qrWork > maxQrWork) return QrOutcome.ResourceLimit;
                            curRNnz += wLen;
                            if (curRNnz > maxRNnz) return QrOutcome.ResourceLimit;
                            var dstC = new int[wLen]; var dstV = new double[wLen];
                            Array.Copy(wCols, 0, dstC, 0, wLen);
                            Array.Copy(wVals, 0, dstV, 0, wLen);
                            rCols[j] = dstC; rVals[j] = dstV; rLen[j] = wLen;
                            rBx[j] = wx; rBy[j] = wy; rBz[j] = wz; rB1[j] = w1;
                            break;
                        }
                        int[] rjC = rCols[j]; double[] rjV = rVals[j];
                        int rjLen = rLen[j];
                        qrWork += rjLen + wLen;
                        if (qrWork > maxQrWork) return QrOutcome.ResourceLimit;
                        double rjj = rjV[0];
                        double cRot, sRot, rho;
                        if (wj == 0.0) {
                            if (rjj < 0.0) { cRot = -1.0; sRot = 0.0; rho = -rjj; }
                            else { cRot = 1.0; sRot = 0.0; rho = rjj; }
                        } else if (Math.Abs(wj) > Math.Abs(rjj)) {
                            double tau = rjj / wj, sq = Math.Sqrt(1.0 + tau * tau);
                            sRot = 1.0 / sq; cRot = sRot * tau; rho = wj * sq;
                            if (rho < 0) { rho = -rho; cRot = -cRot; sRot = -sRot; }
                        } else {
                            double tau = wj / rjj, sq = Math.Sqrt(1.0 + tau * tau);
                            cRot = 1.0 / sq; sRot = cRot * tau; rho = rjj * sq;
                            if (rho < 0) { rho = -rho; cRot = -cRot; sRot = -sRot; }
                        }

                        int need = rjLen + wLen;
                        if (need > nRCols.Length) {
                            int cap = Math.Max(need, nRCols.Length * 2);
                            nRCols = new int[cap]; nRVals = new double[cap];
                        }
                        if (need > nWCols.Length) {
                            int cap = Math.Max(need, nWCols.Length * 2);
                            nWCols = new int[cap]; nWVals = new double[cap];
                        }
                        nRCols[0] = j; nRVals[0] = rho;
                        int nrLen = 1, nwLen = 0;
                        int ir = 1, iw = 1;
                        while (ir < rjLen && iw < wLen) {
                            int cr = rjC[ir], cw = wCols[iw];
                            if (cr < cw) {
                                double rv = rjV[ir++];
                                nRCols[nrLen] = cr; nRVals[nrLen++] = cRot * rv;
                                nWCols[nwLen] = cr; nWVals[nwLen++] = -sRot * rv;
                            } else if (cw < cr) {
                                double wv = wVals[iw++];
                                nRCols[nrLen] = cw; nRVals[nrLen++] = sRot * wv;
                                nWCols[nwLen] = cw; nWVals[nwLen++] = cRot * wv;
                            } else {
                                double rv = rjV[ir++], wv = wVals[iw++];
                                nRCols[nrLen] = cr; nRVals[nrLen++] = cRot * rv + sRot * wv;
                                nWCols[nwLen] = cr; nWVals[nwLen++] = -sRot * rv + cRot * wv;
                            }
                        }
                        while (ir < rjLen) {
                            int cr = rjC[ir]; double rv = rjV[ir++];
                            nRCols[nrLen] = cr; nRVals[nrLen++] = cRot * rv;
                            nWCols[nwLen] = cr; nWVals[nwLen++] = -sRot * rv;
                        }
                        while (iw < wLen) {
                            int cw = wCols[iw]; double wv = wVals[iw++];
                            nRCols[nrLen] = cw; nRVals[nrLen++] = sRot * wv;
                            nWCols[nwLen] = cw; nWVals[nwLen++] = cRot * wv;
                        }
                        curRNnz += nrLen - rjLen;
                        if (curRNnz > maxRNnz) return QrOutcome.ResourceLimit;
                        if (nrLen <= rjC.Length) {
                            Array.Copy(nRCols, 0, rjC, 0, nrLen);
                            Array.Copy(nRVals, 0, rjV, 0, nrLen);
                        } else {
                            int cap = Math.Max(nrLen, rjC.Length + (rjC.Length >> 1) + 8);
                            var nc = new int[cap]; var nv = new double[cap];
                            Array.Copy(nRCols, 0, nc, 0, nrLen);
                            Array.Copy(nRVals, 0, nv, 0, nrLen);
                            rCols[j] = nc; rVals[j] = nv;
                        }
                        rLen[j] = nrLen;
                        var tc = wCols; wCols = nWCols; nWCols = tc;
                        var tv = wVals; wVals = nWVals; nWVals = tv;
                        wLen = nwLen;

                        double nbx = cRot * rBx[j] + sRot * wx; wx = -sRot * rBx[j] + cRot * wx; rBx[j] = nbx;
                        double nby = cRot * rBy[j] + sRot * wy; wy = -sRot * rBy[j] + cRot * wy; rBy[j] = nby;
                        double nbz = cRot * rBz[j] + sRot * wz; wz = -sRot * rBz[j] + cRot * wz; rBz[j] = nbz;
                        double nb1 = cRot * rB1[j] + sRot * w1; w1 = -sRot * rB1[j] + cRot * w1; rB1[j] = nb1;
                    }
                }
            }

            for (int j = 0; j < nf; ++j)
                if (rCols[j] == null || !(rVals[j][0] > 0) || !MathUtil.IsFinite(rVals[j][0])) return QrOutcome.NumericalFailure;

            var yx = new double[nf]; var yy = new double[nf]; var yz = new double[nf]; var y1 = new double[nf];
            for (int j = nf - 1; j >= 0; --j) {
                double sx = rBx[j], sy = rBy[j], sz = rBz[j], s1 = rB1[j];
                int[] rc = rCols[j]; double[] rv = rVals[j]; int rcLen = rLen[j];
                for (int t = 1; t < rcLen; ++t) {
                    int col = rc[t]; double v = rv[t];
                    sx -= v * yx[col]; sy -= v * yy[col]; sz -= v * yz[col]; s1 -= v * y1[col];
                }
                double invD = 1.0 / rv[0];
                yx[j] = sx * invD; yy[j] = sy * invD; yz[j] = sz * invD; y1[j] = s1 * invD;
                if (!MathUtil.IsFinite(yx[j]) || !MathUtil.IsFinite(yy[j]) ||
                    !MathUtil.IsFinite(yz[j]) || !MathUtil.IsFinite(y1[j])) return QrOutcome.NumericalFailure;
            }

            // Copy initial QR solution into component vertices and apply Bjorck CSNE refinement with DD residuals.
            var onesFree = new double[nf];
            for (int i = 0; i < nf; ++i) {
                int k = iperm[i]; int csExp = colScaleExp[i];
                var initU = new Vector3d(
                    ExactPoint3.ScaleB(yx[k], csExp),
                    ExactPoint3.ScaleB(yy[k], csExp),
                    ExactPoint3.ScaleB(yz[k], csExp));
                double init1 = ExactPoint3.ScaleB(y1[k], csExp);
                if (!initU.IsFinite || !MathUtil.IsFinite(init1)) return QrOutcome.NumericalFailure;
                displacement[freeList[i]] = initU;
                onesFree[i] = init1;
            }

            var gx = new DD[nf]; var gy = new DD[nf]; var gz = new DD[nf]; var g1 = new DD[nf];
            var zx = new double[nf]; var zy = new double[nf]; var zz = new double[nf]; var z1 = new double[nf];
            var dyx = new double[nf]; var dyy = new double[nf]; var dyz = new double[nf]; var dy1 = new double[nf];
            double qrStepErr = 0, qrTransErr = 0;
            for (int it = 0; it < 5; ++it) {
                for (int j = 0; j < nf; ++j) gx[j] = gy[j] = gz[j] = g1[j] = new DD(0);
                double maxU = 0;
                for (int i = 0; i < nf; ++i) maxU = Math.Max(maxU, MaxAbs(displacement[freeList[i]]));

                for (int t = 0; t < m; ++t) {
                    int rowV = verts[t]; double im = invSqrtM[t];
                    DD lx = new DD(0), ly = new DD(0), lz = new DD(0), l1 = new DD(0);
                    foreach (var kv in rowsDD[rowV]) {
                        int fi = localFree[kv.Key];
                        Vector3d u = displacement[kv.Key];
                        double o = fi >= 0 ? onesFree[fi] : 1.0;
                        lx = lx + kv.Value * u.x; ly = ly + kv.Value * u.y;
                        lz = lz + kv.Value * u.z; l1 = l1 + kv.Value * o;
                    }
                    // r = -M^{-1/2} (L u); accumulate g = D L_f^T M^{-1/2} r in DD.
                    DD rx = lx * (-im), ry = ly * (-im), rz = lz * (-im), r1 = l1 * (-im);
                    foreach (var kv in rowsDD[rowV]) {
                        int fi = localFree[kv.Key]; if (fi < 0) continue;
                        int colP = iperm[fi];
                        DD wcs = ScaleDDProd(kv.Value, im, colScaleExp[fi]);
                        gx[colP] = gx[colP] + rx * wcs; gy[colP] = gy[colP] + ry * wcs;
                        gz[colP] = gz[colP] + rz * wcs; g1[colP] = g1[colP] + r1 * wcs;
                    }
                }
                for (int j = 0; j < nf; ++j) {
                    zx[j] = gx[j].Hi + gx[j].Lo; zy[j] = gy[j].Hi + gy[j].Lo;
                    zz[j] = gz[j].Hi + gz[j].Lo; z1[j] = g1[j].Hi + g1[j].Lo;
                    if (!MathUtil.IsFinite(zx[j]) || !MathUtil.IsFinite(zy[j]) ||
                        !MathUtil.IsFinite(zz[j]) || !MathUtil.IsFinite(z1[j])) return QrOutcome.NumericalFailure;
                }
                // Forward substitution: R^T z = g
                for (int j = 0; j < nf; ++j) {
                    int[] rc = rCols[j]; double[] rv = rVals[j]; int rcLen = rLen[j]; double invD = 1.0 / rv[0];
                    double px = zx[j] * invD, py = zy[j] * invD, pz = zz[j] * invD, p1 = z1[j] * invD;
                    zx[j] = px; zy[j] = py; zz[j] = pz; z1[j] = p1;
                    for (int t = 1; t < rcLen; ++t) {
                        int col = rc[t]; double v = rv[t];
                        zx[col] -= v * px; zy[col] -= v * py; zz[col] -= v * pz; z1[col] -= v * p1;
                    }
                }
                // Back substitution: R dy = z
                for (int j = nf - 1; j >= 0; --j) {
                    double sx = zx[j], sy = zy[j], sz = zz[j], s1 = z1[j];
                    int[] rc = rCols[j]; double[] rv = rVals[j]; int rcLen = rLen[j];
                    for (int t = 1; t < rcLen; ++t) {
                        int col = rc[t]; double v = rv[t];
                        sx -= v * dyx[col]; sy -= v * dyy[col]; sz -= v * dyz[col]; s1 -= v * dy1[col];
                    }
                    double invD = 1.0 / rv[0];
                    dyx[j] = sx * invD; dyy[j] = sy * invD; dyz[j] = sz * invD; dy1[j] = s1 * invD;
                    if (!MathUtil.IsFinite(dyx[j]) || !MathUtil.IsFinite(dyy[j]) ||
                        !MathUtil.IsFinite(dyz[j]) || !MathUtil.IsFinite(dy1[j])) return QrOutcome.NumericalFailure;
                }
                double stepMax = 0, step1 = 0;
                for (int i = 0; i < nf; ++i) {
                    int k = iperm[i]; int csExp = colScaleExp[i];
                    var duv = new Vector3d(
                        ExactPoint3.ScaleB(dyx[k], csExp),
                        ExactPoint3.ScaleB(dyy[k], csExp),
                        ExactPoint3.ScaleB(dyz[k], csExp));
                    double d1 = ExactPoint3.ScaleB(dy1[k], csExp);
                    if (!duv.IsFinite || !MathUtil.IsFinite(d1)) return QrOutcome.NumericalFailure;
                    displacement[freeList[i]] += duv;
                    onesFree[i] += d1;
                    stepMax = Math.Max(stepMax, MaxAbs(duv));
                    step1 = Math.Max(step1, Math.Abs(d1));
                }
                qrStepErr = stepMax / Math.Max(1.0, maxU);
                if (qrStepErr <= 1e-15 && step1 <= 1e-15) break;
            }
            qrTransErr = 0;
            for (int i = 0; i < nf; ++i) qrTransErr = Math.Max(qrTransErr, Math.Abs(onesFree[i] - 1.0));
            return (MathUtil.IsFinite(qrTransErr) && qrTransErr <= relTol && MathUtil.IsFinite(qrStepErr) && qrStepErr <= relTol)
                ? QrOutcome.Success
                : QrOutcome.NumericalFailure;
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
                if (allFixed.HasVertexNormals) MeshNormals.QuickCompute(allFixed);
                result.Mesh = allFixed; result.Status = Status.Success;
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
                DiagSize = $"contributions={contributions} factor={chol.FactorValueCount} nnzL={chol.FactorNonZeros}";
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
            if (output.HasVertexNormals) MeshNormals.QuickCompute(output);
            result.Mesh = output; result.Status = Status.Success; return result;
        }
    }
}
