using System;
using System.Collections.Generic;
using System.Globalization;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;

namespace g3
{
    // exact cell volumes and areas, per-material volume intervals
    public sealed partial class ExactMeshPartition
    {
        // Certified exact unrounded per-material volume enclosures via ExactInterval (§3.2 step 4).
        static Dictionary<int, MaterialVolumeInterval> compute_exact_material_volumes(ExactMeshArrangement arr, List<KeptPiece> pieces)
        {
            var result = new Dictionary<int, MaterialVolumeInterval>();
            if (pieces.Count == 0)
                return result;

            // Collect distinct non-zero material IDs in sorted order.
            var matList = new List<int>();
            for (int i = 0; i < pieces.Count; ++i) {
                add_sorted_unique(matList, pieces[i].BackMat);
                if (pieces[i].FrontMat > 0)
                    add_sorted_unique(matList, pieces[i].FrontMat);
            }

            // Group kept pieces into connected components by shared arrangement point IDs so each component uses its own exact origin.
            int nPts = arr.PointCount;
            var parent = new int[nPts];
            for (int p = 0; p < nPts; ++p) parent[p] = p;
            for (int i = 0; i < pieces.Count; ++i) {
                Index3i t = pieces[i].Tri;
                uf_union(parent, t.a, t.b);
                uf_union(parent, t.a, t.c);
            }

            // Deterministic component ordering by lowest piece index.
            var compRoots = new List<int>();
            var compPieces = new List<List<int>>();
            var rootToComp = new Dictionary<int, int>();
            for (int i = 0; i < pieces.Count; ++i) {
                int r = uf_find(parent, pieces[i].Tri.a);
                int cid;
                if (!rootToComp.TryGetValue(r, out cid)) {
                    cid = compRoots.Count;
                    rootToComp[r] = cid;
                    compRoots.Add(r);
                    compPieces.Add(new List<int>());
                }
                compPieces[cid].Add(i);
            }

            var matVol = new ExactInterval[matList.Count];
            for (int k = 0; k < matList.Count; ++k)
                matVol[k] = ExactInterval.Of(0);

            var matToIdx = new Dictionary<int, int>();
            for (int k = 0; k < matList.Count; ++k)
                matToIdx[matList[k]] = k;

            for (int cid = 0; cid < compPieces.Count; ++cid) {
                List<int> cList = compPieces[cid];
                // Pick canonical origin point (lowest ComparePoints among points in component).
                int originId = pieces[cList[0]].Tri.a;
                for (int k = 0; k < cList.Count; ++k) {
                    Index3i t = pieces[cList[k]].Tri;
                    if (arr.ComparePoints(t.a, originId) < 0) originId = t.a;
                    if (arr.ComparePoints(t.b, originId) < 0) originId = t.b;
                    if (arr.ComparePoints(t.c, originId) < 0) originId = t.c;
                }
                ExactPoint3 origin = arr.Exact(originId);

                // Find power-of-two normalization shift for exact differences (p - origin) in this component.
                long normExp = long.MinValue;
                var usedPts = new List<int>();
                var seenPt = new HashSet<int>();
                for (int k = 0; k < cList.Count; ++k) {
                    Index3i t = pieces[cList[k]].Tri;
                    if (seenPt.Add(t.a)) usedPts.Add(t.a);
                    if (seenPt.Add(t.b)) usedPts.Add(t.b);
                    if (seenPt.Add(t.c)) usedPts.Add(t.c);
                }
                var diffs = new Dictionary<int, (BigInteger dx, BigInteger dy, BigInteger dz, BigInteger den)>(usedPts.Count);
                for (int k = 0; k < usedPts.Count; ++k) {
                    int pid = usedPts[k];
                    ExactPoint3 ep = arr.Exact(pid);
                    BigInteger dx = ep.X * origin.W - origin.X * ep.W;
                    BigInteger dy = ep.Y * origin.W - origin.Y * ep.W;
                    BigInteger dz = ep.Z * origin.W - origin.Z * ep.W;
                    BigInteger den = ep.W * origin.W;
                    if (den.Sign < 0) { dx = -dx; dy = -dy; dz = -dz; den = -den; }
                    diffs[pid] = (dx, dy, dz, den);
                    long denBits = ExactPoint3.BitLength(den);
                    long mx = Math.Max(ExactPoint3.BitLength(BigInteger.Abs(dx)),
                              Math.Max(ExactPoint3.BitLength(BigInteger.Abs(dy)),
                                       ExactPoint3.BitLength(BigInteger.Abs(dz))));
                    if (mx > 0) {
                        long e = mx - denBits + 1;
                        if (e > normExp) normExp = e;
                    }
                }
                if (normExp == long.MinValue)
                    continue; // all points coincide with origin -> zero volume

                int shiftExp = clamp_exp(-normExp);
                var ptIv = new Dictionary<int, ExactInterval3>(usedPts.Count);
                for (int k = 0; k < usedPts.Count; ++k) {
                    int pid = usedPts[k];
                    var d = diffs[pid];
                    ptIv[pid] = new ExactInterval3(
                        enclose_rational(d.dx, d.den, shiftExp),
                        enclose_rational(d.dy, d.den, shiftExp),
                        enclose_rational(d.dz, d.den, shiftExp));
                }

                var compVol6 = new ExactInterval[matList.Count];
                for (int k = 0; k < matList.Count; ++k)
                    compVol6[k] = ExactInterval.Of(0);

                for (int k = 0; k < cList.Count; ++k) {
                    KeptPiece kp = pieces[cList[k]];
                    ExactInterval3 p0 = ptIv[kp.Tri.a], p1 = ptIv[kp.Tri.b], p2 = ptIv[kp.Tri.c];
                    ExactInterval v6 = p0.Dot((p1 - p0).Cross(p2 - p0));
                    int bi = matToIdx[kp.BackMat];
                    compVol6[bi] = compVol6[bi] + v6;
                    if (kp.FrontMat > 0) {
                        int fi = matToIdx[kp.FrontMat];
                        compVol6[fi] = compVol6[fi] - v6;
                    }
                }

                int volShift = clamp_exp(3L * (-(long)shiftExp + arr.ScaleExp));
                ExactInterval six = ExactInterval.Of(6.0);
                for (int k = 0; k < matList.Count; ++k) {
                    if (compVol6[k].Lo == 0 && compVol6[k].Hi == 0)
                        continue;
                    ExactInterval cv = scale_iv(compVol6[k] / six, volShift);
                    matVol[k] = matVol[k] + cv;
                }
            }

            for (int k = 0; k < matList.Count; ++k)
                result[matList[k]] = new MaterialVolumeInterval(matVol[k].Lo, matVol[k].Hi);
            return result;
        }

        // Sound ExactInterval filter for IsCellThicknessAbsorbable (#2153 item 3, Lever 1):
        // Returns +1 if provably absorbable (master IsCellThicknessAbsorbable on enclose_rational(V) is true),
        // -1 if provably NOT absorbable (master predicate is false), or 0 if undecided (caller falls back to exact sum).
        //
        // Bit-identity proof for +1 (depends on: (a) ExactPoint3.ToDouble / ToDoubleRounded is correctly rounded,
        // and (b) ExactInterval.Up is exact nextUp and monotone):
        //   Let x = round(V) = ExactPoint3.ToDouble(v6Num, 6*v6Den, vShiftExact), so master absVHi = Up(x).
        //   In Pass 1, v6Iv.Hi >= 6*V_shifted, so q = fl(v6Iv.Hi / 6) >= round(V_shifted) by monotonicity of
        //   round-to-nearest; (v6Iv / 6).Hi = Up(q). Requiring volIv.Lo >= 2^-1022 (MinNormal = 2.2250738585072014e-308)
        //   excludes zero, NaN, and the subnormal scale_iv path (where RN(V) on the 2^-1074 grid can round up above
        //   q*2^vShift while ScaleB round-trips without applying Up, leaving volIv.Hi == x < Up(x); #2379 N1):
        //   - Both V >= volIv.Lo >= 2^-1022 and volIv.Hi >= 2^-1022 are strictly normal (or volIv.Hi == +Inf,
        //     which fails thickIv.Hi <= thresh).
        //   - If q >= 2^-1022 is normal, scale_iv multiplies Up(q) by exact 2^vShift and nextUp commutes with exact
        //     powers of two on normal doubles, so filter volIv.Hi = Up(q) * 2^vShift = Up(q * 2^vShift) >= Up(x).
        //   - If q = k * 2^-1074 is subnormal (1 <= k < 2^52, vShift > 0), V_shifted <= (k + 0.5) * 2^-1074 and
        //     ulp(V) <= 2^(vShift - 1075), so Up(x) <= (k + 1) * 2^(vShift - 1074) = Up(q) * 2^vShift = volIv.Hi.
        //   Applying the same monotone 2* and / areaIv on the identical areaIv yields filter thickIv.Hi >= master thickIv.Hi,
        //   so thickIv.Hi <= thresh => master IsCellThicknessAbsorbable == true.
        // For -1: areaIv.Lo <= 0 matches master on identical areaIv; v6Iv.Hi <= 0 => volSign <= 0 => master false;
        //   thickIv.Lo > thresh => master thickIv.Hi >= 2*V/A >= thickIv.Lo > thresh => master false.
        internal static int TryDecideCellAbsorbableByInterval(
            ExactInterval v6Iv, ExactInterval areaIv, int vShift, bool shiftsUnclamped, double cellMaxAbs)
        {
            if (!(areaIv.Lo > 0.0))
                return -1;
            if (v6Iv.Hi <= 0.0)
                return -1;
            if (!shiftsUnclamped || !(v6Iv.Lo > 0.0))
                return 0;
            ExactInterval volIv = scale_iv(v6Iv / ExactInterval.Of(6.0), vShift);
            if (!(volIv.Lo >= 2.2250738585072014e-308))
                return 0;
            ExactInterval thickIv = (ExactInterval.Of(2.0) * volIv) / areaIv;
            double thresh = 4.0 * ulp_exact(cellMaxAbs);
            if (thickIv.Lo > thresh)
                return -1;
            if (thickIv.Hi <= thresh)
                return 1;
            return 0;
        }

        // Certified exact unrounded absorbability predicate for one closed 3D cell c: returns whether the cell passes
        // IsCellThicknessAbsorbable(volSign, volIv, areaIv, cellMaxAbs).
        // Lever 1 (#2153 item 3): tries an ExactInterval enclosure first (reusing ptIv and cross) for both the sign and
        // the 4*ulp thickness comparison; any straddling or clamped interval falls back to Lever 2 (balanced pairwise
        // ExactRational.Sum, zero cancellation error on sub-ulp wafers).
        static bool compute_cell_exact_volume_and_area(ExactMeshArrangement arr, List<KeptPiece> pieces,
            List<int> cellPieceIndices, List<bool> cellPieceOutward,
            double cellMaxAbs, bool forceExact, out bool decidedByInterval)
        {
            var tris = new List<Index3i>(cellPieceIndices.Count);
            for (int k = 0; k < cellPieceIndices.Count; ++k) {
                Index3i t = pieces[cellPieceIndices[k]].Tri;
                tris.Add(cellPieceOutward[k] ? t : new Index3i(t.a, t.c, t.b));
            }
            return EvaluateCellVolumeAndArea(arr, tris, cellMaxAbs, forceExact, out decidedByInterval);
        }

        internal static bool EvaluateCellVolumeAndArea(ExactMeshArrangement arr, List<Index3i> outwardTris,
            double cellMaxAbs, bool forceExact, out bool decidedByInterval)
        {
            decidedByInterval = false;
            if (outwardTris.Count == 0)
                return false;

            int originId = outwardTris[0].a;
            var usedPts = new List<int>();
            var seenPt = new HashSet<int>();
            for (int k = 0; k < outwardTris.Count; ++k) {
                Index3i t = outwardTris[k];
                if (arr.ComparePoints(t.a, originId) < 0) originId = t.a;
                if (arr.ComparePoints(t.b, originId) < 0) originId = t.b;
                if (arr.ComparePoints(t.c, originId) < 0) originId = t.c;
                if (seenPt.Add(t.a)) usedPts.Add(t.a);
                if (seenPt.Add(t.b)) usedPts.Add(t.b);
                if (seenPt.Add(t.c)) usedPts.Add(t.c);
            }
            ExactPoint3 origin = arr.Exact(originId);

            long normExp = long.MinValue;
            var diffs = new Dictionary<int, (BigInteger dx, BigInteger dy, BigInteger dz, BigInteger den)>(usedPts.Count);
            for (int k = 0; k < usedPts.Count; ++k) {
                int pid = usedPts[k];
                ExactPoint3 ep = arr.Exact(pid);
                BigInteger dx = ep.X * origin.W - origin.X * ep.W;
                BigInteger dy = ep.Y * origin.W - origin.Y * ep.W;
                BigInteger dz = ep.Z * origin.W - origin.Z * ep.W;
                BigInteger den = ep.W * origin.W;
                if (den.Sign < 0) { dx = -dx; dy = -dy; dz = -dz; den = -den; }
                diffs[pid] = (dx, dy, dz, den);
                long denBits = ExactPoint3.BitLength(den);
                long mx = Math.Max(ExactPoint3.BitLength(BigInteger.Abs(dx)),
                          Math.Max(ExactPoint3.BitLength(BigInteger.Abs(dy)),
                                   ExactPoint3.BitLength(BigInteger.Abs(dz))));
                if (mx > 0) {
                    long e = mx - denBits + 1;
                    if (e > normExp) normExp = e;
                }
            }
            if (normExp == long.MinValue)
                return false;

            int shiftExp = clamp_exp(-normExp);
            var ptIv = new Dictionary<int, ExactInterval3>(usedPts.Count);
            for (int k = 0; k < usedPts.Count; ++k) {
                int pid = usedPts[k];
                var d = diffs[pid];
                ptIv[pid] = new ExactInterval3(
                    enclose_rational(d.dx, d.den, shiftExp),
                    enclose_rational(d.dy, d.den, shiftExp),
                    enclose_rational(d.dz, d.den, shiftExp));
            }

            // Pass 1: non-negative ExactInterval surface area + signed ExactInterval 6*V enclosure (reusing cross).
            ExactInterval v6Iv = ExactInterval.Of(0);
            ExactInterval a2 = ExactInterval.Of(0);
            for (int k = 0; k < outwardTris.Count; ++k) {
                Index3i t = outwardTris[k];
                ExactInterval3 p0 = ptIv[t.a], p1 = ptIv[t.b], p2 = ptIv[t.c];
                ExactInterval3 cross = (p1 - p0).Cross(p2 - p0);
                v6Iv = v6Iv + p0.Dot(cross);
                a2 = a2 + ExactInterval.Sqrt(ExactInterval.Square(cross.X) + ExactInterval.Square(cross.Y) + ExactInterval.Square(cross.Z));
            }

            int aShift = clamp_exp(2L * (-(long)shiftExp + arr.ScaleExp));
            ExactInterval rawA = scale_iv(a2 * ExactInterval.Of(0.5), aShift);
            ExactInterval areaIv = new ExactInterval(MathUtil.MaxExact(0.0, rawA.Lo), rawA.Hi);

            long vShiftRaw = 3L * (-(long)shiftExp + arr.ScaleExp);
            long vShiftExactRaw = 3L * (long)arr.ScaleExp;
            bool shiftsUnclamped = (normExp >= -4096 && normExp <= 4096)
                && (vShiftRaw >= -4096 && vShiftRaw <= 4096)
                && (vShiftExactRaw >= -4096 && vShiftExactRaw <= 4096);

            if (!forceExact) {
                int verdict = TryDecideCellAbsorbableByInterval(
                    v6Iv, areaIv, clamp_exp(vShiftRaw), shiftsUnclamped, cellMaxAbs);
                if (verdict != 0) {
                    decidedByInterval = true;
                    return verdict > 0;
                }
            }

            // Pass 2 (fallback): exact balanced pairwise ExactRational.Sum for 6*V (zero cancellation error).
            var terms = new List<ExactRational>(outwardTris.Count);
            for (int k = 0; k < outwardTris.Count; ++k) {
                Index3i t = outwardTris[k];
                var d0 = diffs[t.a];
                var d1 = diffs[t.b];
                var d2 = diffs[t.c];
                BigInteger tNum =
                    d0.dx * (d1.dy * d2.dz - d1.dz * d2.dy)
                    - d0.dy * (d1.dx * d2.dz - d1.dz * d2.dx)
                    + d0.dz * (d1.dx * d2.dy - d1.dy * d2.dx);
                if (!tNum.IsZero)
                    terms.Add(ExactRational.Create(tNum, d0.den * d1.den * d2.den));
            }
            ExactRational v6 = ExactRational.Sum(terms);
            int volSign = v6.Sign;
            int vShift = clamp_exp(vShiftExactRaw);
            ExactInterval volIv = enclose_rational(v6.Num, v6.Den * 6, vShift);
            return IsCellThicknessAbsorbable(volSign, volIv, areaIv, cellMaxAbs);
        }

        static void add_sorted_unique(List<int> list, int val)
        {
            int lo = 0, hi = list.Count;
            while (lo < hi) {
                int mid = (lo + hi) >> 1;
                if (list[mid] == val) return;
                if (list[mid] < val) lo = mid + 1; else hi = mid;
            }
            list.Add(0);
            for (int j = list.Count - 1; j > lo; --j)
                list[j] = list[j - 1];
            list[lo] = val;
        }
    }
}
