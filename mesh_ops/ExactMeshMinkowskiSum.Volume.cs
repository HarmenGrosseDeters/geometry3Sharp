using System;
using System.Collections.Generic;
using System.Numerics;
using System.Threading;

namespace g3
{
    /*
     * The volumes of the sum. The exact one is a sum of a fraction per triangle, and the reduced fraction has a denominator that grows with the
     * number of vertices (a turned model of 95,000 triangles: 2.4 million bits). Reducing it took 31 of 43 seconds, for a number that nobody may read.
     * So the doubles come from an enclosure of the sum that is 2^-300 of the volume wide, and the fraction is computed when it is read first.
     */
    public partial class ExactMeshMinkowskiSum
    {
        // the exact volume V: between (Sum - Inexact) / (6 2^Bits) and (Sum + Inexact) / (6 2^Bits), both ends included only if Inexact = 0
        internal sealed class VolumeEnclosure
        {
            public BigInteger Sum;
            public int Bits, Inexact;

            // the correctly rounded value of numerator(x) / denominator(x) for all x of the enclosure, if both ends round to the same double (the quotient is monotone in x, and so is the rounding)
            static bool same(BigInteger n0, BigInteger d0, BigInteger n1, BigInteger d1, out double value)
            {
                value = ExactPoint3.ToDouble(n0, d0, 0);
                return value == ExactPoint3.ToDouble(n1, d1, 0);
            }

            // false: the enclosure is too wide to tell (it contains 0, or a value that lies on the border between two doubles)
            public bool Volume(out double volume)
            {
                BigInteger lo = Sum - Inexact, hi = Sum + Inexact, den = new BigInteger(6) << Bits;
                volume = 0;
                return (Inexact == 0 || lo.Sign * hi.Sign > 0) && same(lo, den, hi, den, out volume);
            }

            // |r - V| and |r - V| / |V| (0 for V = 0)
            public bool Differences(ExactRational r, out double difference, out double relative)
            {
                difference = relative = 0;
                BigInteger lo = Sum - Inexact, hi = Sum + Inexact, scaled = r.Num * (new BigInteger(6) << Bits), a = scaled - lo * r.Den, b = scaled - hi * r.Den;
                if (Inexact > 0 && (lo.Sign * hi.Sign <= 0 || a.Sign * b.Sign <= 0))
                    return false;
                a = BigInteger.Abs(a); b = BigInteger.Abs(b); lo = BigInteger.Abs(lo); hi = BigInteger.Abs(hi);
                BigInteger den = r.Den * (new BigInteger(6) << Bits);
                if (!same(a, den, b, den, out difference))
                    return false;
                if (lo.IsZero)
                    return true;
                return same(a, r.Den * lo, b, r.Den * hi, out relative);      // (|r / V - 1| is monotone in V too, as neither V nor r - V changes its sign)
            }
        }

        // bits of the largest term that the enclosure keeps: the errors of a million terms are then 2^-300 of it, far below the last bit of a difference of 1e-13 of the volume
        internal const int EnclosureBits = 320;

        internal static VolumeEnclosure EncloseVolume(DMesh3 topo, ExactPoint3[] exactVerts, int bits = EnclosureBits)
        {
            List<(BigInteger num, BigInteger den)> terms = volume_terms(topo, exactVerts);
            long top = long.MinValue;
            foreach (var (num, den) in terms)
                top = Math.Max(top, ExactPoint3.BitLength(BigInteger.Abs(num)) - ExactPoint3.BitLength(den) + 1);
            var e = new VolumeEnclosure();
            if (terms.Count == 0)
                return e;
            e.Bits = (int)Math.Max(0, bits - top);
            foreach (var (num, den) in terms) {
                e.Sum += BigInteger.DivRem(num << e.Bits, den, out BigInteger rest);
                if (!rest.IsZero)
                    ++e.Inexact;        // (cut off towards 0: less than 1 off)
            }
            return e;
        }

        Lazy<ExactRational> exactVolume = new Lazy<ExactRational>(() => ExactRational.Zero);
        VolumeEnclosure enclosure;       // null: the fraction is known

        internal ExactRational ExactVolumeRational => exactVolume.Value;
        internal bool ExactVolumeIsReduced => exactVolume.IsValueCreated;

        void SetExactVolume(ExactRational v)
        {
            exactVolume = new Lazy<ExactRational>(() => v);
            enclosure = null;
            ExactVolume = v.ToDouble(0);
        }

        void SetExactVolume(DMesh3 topo, ExactPoint3[] exactVerts)
        {
            VolumeEnclosure e = EncloseVolume(topo, exactVerts);
            if (!e.Volume(out double volume)) {
                SetExactVolume(ComputeExactVolumeFromPoints(topo, exactVerts));
                return;
            }
            ExactVolume = volume;
            enclosure = e;
            // (a copy: ResultExactVertices hands out the array itself, and a caller may change it before the fraction is read)
            var points = (ExactPoint3[])exactVerts.Clone();
            exactVolume = new Lazy<ExactRational>(() => ComputeExactVolumeFromPoints(topo, points), LazyThreadSafetyMode.ExecutionAndPublication);
        }

        void SetRoundedVolume(ExactRational v)
        {
            RoundedVolumeRational = v;
            RoundedVolumeNumerator = v.Num;
            RoundedVolumeDenominator = v.Den;
            RoundedVolume = v.ToDouble(0);
            if (enclosure != null && enclosure.Differences(v, out double difference, out double relative)) {
                RoundingVolumeDifference = difference;
                RoundingVolumeRelativeDifference = relative;
                return;
            }
            ExactRational exact = ExactVolumeRational, diff = v - exact;
            if (diff.Sign < 0)
                diff = ExactRational.Create(-diff.Num, diff.Den);
            RoundingVolumeDifference = diff.ToDouble(0);
            // (not reduced: only the double is asked)
            RoundingVolumeRelativeDifference = exact.Num.IsZero ? 0.0 : ExactPoint3.ToDouble(diff.Num * exact.Den, diff.Den * BigInteger.Abs(exact.Num), 0);
        }

        /// <summary>Exact rational volume of a closed mesh given pre-rounding exact homogeneous vertex coordinates.</summary>
        internal static ExactRational ComputeExactVolumeFromPoints(DMesh3 topo, ExactPoint3[] exactVerts)
        {
            var terms = new List<ExactRational>();
            foreach (var (num, den) in volume_terms(topo, exactVerts))
                terms.Add(ExactRational.Create(num, den));
            ExactRational v6 = ExactRational.Sum(terms);
            if (v6.Num.IsZero)
                return ExactRational.Zero;
            return ExactRational.Create(v6.Num, v6.Den * 6);
        }

        // 6 times the signed volume of the tetrahedron of each triangle with a common corner of the mesh, as fractions (den > 0) that are not 0
        static List<(BigInteger num, BigInteger den)> volume_terms(DMesh3 topo, ExactPoint3[] exactVerts)
        {
            var terms = new List<(BigInteger, BigInteger)>();
            if (topo == null || topo.TriangleCount == 0 || exactVerts == null)
                return terms;
            int originId = -1;
            foreach (int tid in topo.TriangleIndices()) {
                originId = topo.GetTriangle(tid).a;
                break;
            }
            if (originId < 0 || originId >= exactVerts.Length)
                return terms;

            ExactPoint3 origin = exactVerts[originId];
            var diffCache = new Dictionary<int, (BigInteger dx, BigInteger dy, BigInteger dz, BigInteger den)>();

            (BigInteger dx, BigInteger dy, BigInteger dz, BigInteger den) GetDiff(int vid)
            {
                if (diffCache.TryGetValue(vid, out var cached))
                    return cached;
                ExactPoint3 p = exactVerts[vid];
                (BigInteger dx, BigInteger dy, BigInteger dz, BigInteger den) d;
                if (p.W == origin.W) {
                    d = (p.X - origin.X, p.Y - origin.Y, p.Z - origin.Z, p.W);
                } else {
                    BigInteger w0 = origin.W, w1 = p.W;
                    d = (p.X * w0 - origin.X * w1, p.Y * w0 - origin.Y * w1, p.Z * w0 - origin.Z * w1, w0 * w1);
                }
                diffCache[vid] = d;
                return d;
            }

            foreach (int tid in topo.TriangleIndices()) {
                Index3i f = topo.GetTriangle(tid);
                var d0 = GetDiff(f.a);
                var d1 = GetDiff(f.b);
                var d2 = GetDiff(f.c);
                BigInteger tNum = ExactPoint3.Det3(
                    d0.dx, d0.dy, d0.dz,
                    d1.dx, d1.dy, d1.dz,
                    d2.dx, d2.dy, d2.dz), den = d0.den * d1.den * d2.den;
                if (!tNum.IsZero)
                    terms.Add(den.Sign < 0 ? (-tNum, -den) : (tNum, den));
            }
            return terms;
        }
    }
}
