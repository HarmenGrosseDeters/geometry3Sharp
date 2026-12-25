// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

// Biharmonic deformer: the Schur complement solve of one component
namespace g3
{
    public partial class BiharmonicMeshDeformer
    {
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
    }
}
