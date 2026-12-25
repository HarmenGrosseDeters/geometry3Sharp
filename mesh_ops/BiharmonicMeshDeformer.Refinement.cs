// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

// Biharmonic deformer: double-double residuals and the refined fast Cholesky solve
namespace g3
{
    public partial class BiharmonicMeshDeformer
    {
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
    }
}
