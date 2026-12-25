// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

// Biharmonic deformer: the sparse QR solve of one component
namespace g3
{
    public partial class BiharmonicMeshDeformer
    {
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
    }
}
