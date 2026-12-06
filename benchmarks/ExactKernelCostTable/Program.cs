using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Numerics;
using g3;

namespace ExactKernelCostTable
{
    static class Program
    {
        readonly struct Rational
        {
            public readonly BigInteger Num;
            public readonly BigInteger Den;

            public Rational(BigInteger num, BigInteger den)
            {
                if (den.Sign < 0) { num = -num; den = -den; }
                if (num.IsZero) { Num = BigInteger.Zero; Den = BigInteger.One; return; }
                BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(num), den);
                if (!g.IsOne) { num /= g; den /= g; }
                Num = num;
                Den = den;
            }

            public static Rational Add(Rational a, Rational b)
            {
                if (a.Num.IsZero) return b;
                if (b.Num.IsZero) return a;
                if (a.Den == b.Den) return new Rational(a.Num + b.Num, a.Den);
                return new Rational(a.Num * b.Den + b.Num * a.Den, a.Den * b.Den);
            }
        }

        static double MeasureNsPerOp(Action body, int opsPerIter, int minIters = 5, double minMs = 150.0)
        {
            // Multi-call warmup to settle Tier-1 JIT before sampling
            for (int w = 0; w < 3; ++w)
                body();
            int iters = minIters;
            var sw = new Stopwatch();
            while (true) {
                sw.Restart();
                for (int i = 0; i < iters; ++i)
                    body();
                sw.Stop();
                if (sw.Elapsed.TotalMilliseconds >= minMs || iters >= 1_000_000)
                    return (sw.Elapsed.TotalMilliseconds * 1_000_000.0) / ((double)iters * opsPerIter);
                iters *= 2;
            }
        }

        static double MedianOf3(Func<double> sample)
        {
            double[] s = { sample(), sample(), sample() };
            Array.Sort(s);
            return s[1];
        }

        static BigInteger RandomBig(Random rng, int bits)
        {
            int bytes = (bits + 7) / 8;
            var buf = new byte[bytes + 1];
            rng.NextBytes(buf);
            int topBits = bits - (bytes - 1) * 8;
            int topMask = (1 << topBits) - 1;
            if (topMask > 0) buf[bytes - 1] = (byte)((buf[bytes - 1] & topMask) | (1 << (topBits - 1)));
            buf[bytes] = 0; // force positive
            BigInteger v = new BigInteger(buf);
            return (rng.Next(2) == 0) ? v : -v;
        }

        static BigInteger RandomPositiveOddBig(Random rng, int bits)
        {
            BigInteger v = BigInteger.Abs(RandomBig(rng, bits));
            if (v.IsEven) v |= BigInteger.One;
            if (v <= BigInteger.One) v = new BigInteger(3);
            return v;
        }

        static double RandomOdd53BitDouble(Random rng, int minShift = -6, int maxShift = 6)
        {
            // Full 53-bit odd significand in [1.0, 2.0) scaled by 2^shift (bit 0 = 1 -> exact lowest bit is shift - 52)
            byte[] buf = new byte[8];
            rng.NextBytes(buf);
            ulong man = BitConverter.ToUInt64(buf, 0) & 0x000FFFFFFFFFFFFFUL;
            man |= 1UL; // force odd significand so 3*x etc. always have non-zero rounding tails
            int exp = 1023 + rng.Next(minShift, maxShift + 1);
            ulong bits = ((ulong)exp << 52) | man;
            double s = BitConverter.Int64BitsToDouble((long)bits);
            return (rng.Next(2) == 0) ? s : -s;
        }

        static bool InCircleFilterDecides(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            const double Eps = 1.1102230246251565e-16;
            const double InCircleBound = (10.0 + 96.0 * Eps) * Eps;
            double adx = a.x - d.x, bdx = b.x - d.x, cdx = c.x - d.x;
            double ady = a.y - d.y, bdy = b.y - d.y, cdy = c.y - d.y;
            double bdxcdy = bdx * cdy, cdxbdy = cdx * bdy, alift = adx * adx + ady * ady;
            double cdxady = cdx * ady, adxcdy = adx * cdy, blift = bdx * bdx + bdy * bdy;
            double adxbdy = adx * bdy, bdxady = bdx * ady, clift = cdx * cdx + cdy * cdy;
            double det = alift * (bdxcdy - cdxbdy) + blift * (cdxady - adxcdy) + clift * (adxbdy - bdxady);
            double permanent = (Math.Abs(bdxcdy) + Math.Abs(cdxbdy)) * alift
                + (Math.Abs(cdxady) + Math.Abs(adxcdy)) * blift
                + (Math.Abs(adxbdy) + Math.Abs(bdxady)) * clift;
            double bound = ExactPredicates.with_underflow(InCircleBound * permanent,
                alift + blift + clift + Math.Abs(bdxcdy) + Math.Abs(cdxbdy)
                + Math.Abs(cdxady) + Math.Abs(adxcdy) + Math.Abs(adxbdy) + Math.Abs(bdxady) + 1);
            return permanent > ExactPredicates.UnderflowLimit && (det > bound || -det > bound);
        }

        static bool InSphereFilterDecides(Vector3d a, Vector3d b, Vector3d c, Vector3d d, Vector3d e)
        {
            const double Eps = 1.1102230246251565e-16;
            const double InSphereBound = (16.0 + 224.0 * Eps) * Eps;
            double aex = a.x - e.x, bex = b.x - e.x, cex = c.x - e.x, dex = d.x - e.x;
            double aey = a.y - e.y, bey = b.y - e.y, cey = c.y - e.y, dey = d.y - e.y;
            double aez = a.z - e.z, bez = b.z - e.z, cez = c.z - e.z, dez = d.z - e.z;
            double aexbey = aex * bey, bexaey = bex * aey, bexcey = bex * cey, cexbey = cex * bey;
            double cexdey = cex * dey, dexcey = dex * cey, dexaey = dex * aey, aexdey = aex * dey;
            double aexcey = aex * cey, cexaey = cex * aey, bexdey = bex * dey, dexbey = dex * bey;
            double ab = aexbey - bexaey, bc = bexcey - cexbey, cd = cexdey - dexcey, da = dexaey - aexdey;
            double ac = aexcey - cexaey, bd = bexdey - dexbey;
            double abc = aez * bc - bez * ac + cez * ab;
            double bcd = bez * cd - cez * bd + dez * bc;
            double cda = cez * da + dez * ac + aez * cd;
            double dab = dez * ab + aez * bd + bez * da;
            double alift = aex * aex + aey * aey + aez * aez, blift = bex * bex + bey * bey + bez * bez;
            double clift = cex * cex + cey * cey + cez * cez, dlift = dex * dex + dey * dey + dez * dez;
            double det = (dlift * abc - clift * dab) + (blift * cda - alift * bcd);
            double aezp = Math.Abs(aez), bezp = Math.Abs(bez), cezp = Math.Abs(cez), dezp = Math.Abs(dez);
            double abp = Math.Abs(aexbey) + Math.Abs(bexaey), bcp = Math.Abs(bexcey) + Math.Abs(cexbey);
            double cdp = Math.Abs(cexdey) + Math.Abs(dexcey), dap = Math.Abs(dexaey) + Math.Abs(aexdey);
            double acp = Math.Abs(aexcey) + Math.Abs(cexaey), bdp = Math.Abs(bexdey) + Math.Abs(dexbey);
            double permanent = (cdp * bezp + bdp * cezp + bcp * dezp) * alift
                + (dap * cezp + acp * dezp + cdp * aezp) * blift
                + (abp * dezp + bdp * aezp + dap * bezp) * clift
                + (bcp * aezp + acp * bezp + abp * cezp) * dlift;
            double bound = ExactPredicates.with_underflow(InSphereBound * permanent,
                (alift + blift + clift + dlift) * (aezp + bezp + cezp + dezp + 1)
                + Math.Abs(abc) + Math.Abs(bcd) + Math.Abs(cda) + Math.Abs(dab) + 1);
            return permanent > ExactPredicates.UnderflowLimit && (det > bound || -det > bound);
        }

        static void BuildOctaSphereData(int subdivisions, double scale, bool mixedExp, out double[] xyz, out int[] corners)
        {
            // Procedural closed watertight sphere mesh (subdivided octahedron, 8 * 4^subdivisions triangles).
            var verts = new List<Vector3d> {
                new Vector3d(1, 0, 0), new Vector3d(-1, 0, 0),
                new Vector3d(0, 1, 0), new Vector3d(0, -1, 0),
                new Vector3d(0, 0, 1), new Vector3d(0, 0, -1)
            };
            var tris = new List<Index3i> {
                new Index3i(0, 2, 4), new Index3i(2, 1, 4), new Index3i(1, 3, 4), new Index3i(3, 0, 4),
                new Index3i(2, 0, 5), new Index3i(1, 2, 5), new Index3i(3, 1, 5), new Index3i(0, 3, 5)
            };

            for (int s = 0; s < subdivisions; ++s) {
                var midCache = new Dictionary<long, int>();
                var next = new List<Index3i>(tris.Count * 4);
                int Mid(int u, int v)
                {
                    long k = u < v ? ((long)u << 32) | (uint)v : ((long)v << 32) | (uint)u;
                    if (midCache.TryGetValue(k, out int m)) return m;
                    Vector3d p = (verts[u] + verts[v]).Normalized;
                    m = verts.Count;
                    verts.Add(p);
                    midCache[k] = m;
                    return m;
                }
                foreach (var t in tris) {
                    int ab = Mid(t.a, t.b), bc = Mid(t.b, t.c), ca = Mid(t.c, t.a);
                    next.Add(new Index3i(t.a, ab, ca));
                    next.Add(new Index3i(t.b, bc, ab));
                    next.Add(new Index3i(t.c, ca, bc));
                    next.Add(new Index3i(ab, bc, ca));
                }
                tris = next;
            }

            xyz = new double[verts.Count * 3];
            for (int i = 0; i < verts.Count; ++i) {
                Vector3d p = verts[i] * scale;
                // Inject exact 1e-12 on zero axes of vertex 0 (verts[0] = (1, 0, 0)) so to_integers spans ~60 bits of exponent.
                if (mixedExp && i == 0)
                    p = new Vector3d(p.x, -1e-12, 1e-12);
                xyz[3 * i] = p.x;
                xyz[3 * i + 1] = p.y;
                xyz[3 * i + 2] = p.z;
            }
            corners = new int[tris.Count * 3];
            for (int t = 0; t < tris.Count; ++t) {
                corners[3 * t] = tris[t].a;
                corners[3 * t + 1] = tris[t].b;
                corners[3 * t + 2] = tris[t].c;
            }
        }

        static Rational SumLeftToRight(Rational[] terms)
        {
            Rational acc = new Rational(BigInteger.Zero, BigInteger.One);
            for (int i = 0; i < terms.Length; ++i)
                acc = Rational.Add(acc, terms[i]);
            return acc;
        }

        static Rational SumBalanced(Rational[] terms)
        {
            int n = terms.Length;
            if (n == 0) return new Rational(BigInteger.Zero, BigInteger.One);
            var cur = new Rational[n];
            Array.Copy(terms, cur, n);
            int len = n;
            while (len > 1) {
                int next = 0;
                for (int i = 0; i + 1 < len; i += 2)
                    cur[next++] = Rational.Add(cur[i], cur[i + 1]);
                if ((len & 1) != 0)
                    cur[next++] = cur[len - 1];
                len = next;
            }
            return cur[0];
        }

        static BigInteger SumBigLeftToRight(BigInteger[] terms)
        {
            BigInteger acc = BigInteger.Zero;
            for (int i = 0; i < terms.Length; ++i)
                acc += terms[i];
            return acc;
        }

        static BigInteger SumBigBalanced(BigInteger[] terms)
        {
            int n = terms.Length;
            if (n == 0) return BigInteger.Zero;
            var cur = new BigInteger[n];
            Array.Copy(terms, cur, n);
            int len = n;
            while (len > 1) {
                int next = 0;
                for (int i = 0; i + 1 < len; i += 2)
                    cur[next++] = cur[i] + cur[i + 1];
                if ((len & 1) != 0)
                    cur[next++] = cur[len - 1];
                len = next;
            }
            return cur[0];
        }

        static int Main()
        {
            var rng = new Random(2153);
            long sink = 0;

            Console.WriteLine("=== Exact-Kernel Cost Table (#2153 item 7) ===");
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "Runtime: .NET {0}, OS: {1}, Arch: {2}, CPUs: {3}",
                Environment.Version, Environment.OSVersion, System.Runtime.InteropServices.RuntimeInformation.ProcessArchitecture, Environment.ProcessorCount));
            Console.WriteLine();

            // 1. ExactPredicates: Filter-Decided vs. Exact Fallback (100% verified per sample)
            Console.WriteLine("## 1. ExactPredicates (Filter-Decided vs. Full-53b Exact Fallback)");
            Console.WriteLine("| Predicate | Filter-Decided (ns/op) | Exact Fallback (ns/op) | Exact / Filter |");
            Console.WriteLine("|---|---:|---:|---:|");

            const int NPred = 1024;
            var p2a = new Vector2d[NPred]; var p2b = new Vector2d[NPred]; var p2c = new Vector2d[NPred]; var p2d = new Vector2d[NPred];
            var d2a = new Vector2d[NPred]; var d2b = new Vector2d[NPred]; var d2c = new Vector2d[NPred];
            var icA = new Vector2d[NPred]; var icB = new Vector2d[NPred]; var icC = new Vector2d[NPred]; var icD = new Vector2d[NPred];

            var p3a = new Vector3d[NPred]; var p3b = new Vector3d[NPred]; var p3c = new Vector3d[NPred]; var p3d = new Vector3d[NPred]; var p3e = new Vector3d[NPred];
            var d3IntA = new Vector3d[NPred]; var d3IntB = new Vector3d[NPred]; var d3IntC = new Vector3d[NPred]; var d3IntD = new Vector3d[NPred];
            var d3StgA = new Vector3d[NPred]; var d3StgB = new Vector3d[NPred]; var d3StgC = new Vector3d[NPred]; var d3StgD = new Vector3d[NPred];
            var isA = new Vector3d[NPred]; var isB = new Vector3d[NPred]; var isC = new Vector3d[NPred]; var isD = new Vector3d[NPred]; var isE = new Vector3d[NPred];

            int o2StageD = 0, o3StageD = 0, icStageD = 0;

            for (int i = 0; i < NPred; ++i) {
                // Filter-decided general-position samples (rejection-sampled so 100% pass the fast filter directly)
                while (true) {
                    var a = new Vector2d(rng.NextDouble() * 10.0, rng.NextDouble() * 10.0);
                    var b = new Vector2d(rng.NextDouble() * 10.0, rng.NextDouble() * 10.0);
                    var c = new Vector2d(rng.NextDouble() * 10.0, rng.NextDouble() * 10.0);
                    var d = new Vector2d(rng.NextDouble() * 10.0, rng.NextDouble() * 10.0);
                    if (ExactPredicates.Orient2dFilter(b.x - a.x, b.y - a.y, c.x - a.x, c.y - a.y) != 0
                        && InCircleFilterDecides(a, b, c, d)) {
                        p2a[i] = a; p2b[i] = b; p2c[i] = c; p2d[i] = d;
                        break;
                    }
                }
                while (true) {
                    var a = new Vector3d(rng.NextDouble() * 10.0, rng.NextDouble() * 10.0, rng.NextDouble() * 10.0);
                    var b = new Vector3d(rng.NextDouble() * 10.0, rng.NextDouble() * 10.0, rng.NextDouble() * 10.0);
                    var c = new Vector3d(rng.NextDouble() * 10.0, rng.NextDouble() * 10.0, rng.NextDouble() * 10.0);
                    var d = new Vector3d(rng.NextDouble() * 10.0, rng.NextDouble() * 10.0, rng.NextDouble() * 10.0);
                    var e = new Vector3d(rng.NextDouble() * 10.0, rng.NextDouble() * 10.0, rng.NextDouble() * 10.0);
                    if (ExactPredicates.Orient3dFilter(b.x - a.x, b.y - a.y, b.z - a.z, c.x - a.x, c.y - a.y, c.z - a.z, d.x - a.x, d.y - a.y, d.z - a.z) != 0
                        && InSphereFilterDecides(a, b, c, d, e)) {
                        p3a[i] = a; p3b[i] = b; p3c[i] = c; p3d[i] = d; p3e[i] = e;
                        break;
                    }
                }

                // Exact collinear 2D reaching AdaptivePredicates Stage D:
                // a=(x,y), b=(-2x,-2y), c=(4x,4y) -> ac = -3(x,y), bc = -6(x,y) have non-zero TwoDiff tails for odd 53-bit x,y.
                double x2 = RandomOdd53BitDouble(rng, -6, 6), y2 = RandomOdd53BitDouble(rng, -6, 6);
                d2a[i] = new Vector2d(x2, y2);
                d2b[i] = new Vector2d(ExactPoint3.ScaleB(-x2, 1), ExactPoint3.ScaleB(-y2, 1));
                d2c[i] = new Vector2d(ExactPoint3.ScaleB(x2, 2), ExactPoint3.ScaleB(y2, 2));
                int dBefore = AdaptivePredicates.StageDCount;
                if (ExactPredicates.Orient2dFilter(d2b[i].x - d2a[i].x, d2b[i].y - d2a[i].y, d2c[i].x - d2a[i].x, d2c[i].y - d2a[i].y) != 0
                    || ExactPredicates.Orient2d(d2a[i], d2b[i], d2c[i]) != 0)
                    throw new InvalidOperationException("Orient2d exact-fallback sample was not exact collinear!");
                o2StageD += AdaptivePredicates.StageDCount - dBefore;

                // Exact cocircular 2D reaching AdaptivePredicates Stage D:
                // Coordinate-swapped sign reflections on circle r^2 = x^2 + y^2 produce non-zero TwoDiff tails.
                while (true) {
                    double cx = RandomOdd53BitDouble(rng, -6, 6), cy = RandomOdd53BitDouble(rng, -6, 6);
                    if (Math.Abs(cx) == Math.Abs(cy)) continue;
                    var a = new Vector2d(cx, cy);
                    var b = new Vector2d(-cy, cx);
                    var c = new Vector2d(-cx, -cy);
                    var d = new Vector2d(cy, -cx);
                    if (InCircleFilterDecides(a, b, c, d)) continue;
                    int icBefore = AdaptivePredicates.StageDCount;
                    int s = ExactPredicates.InCircle(a, b, c, d);
                    if (s != 0)
                        throw new InvalidOperationException("InCircle exact-fallback sample was not exact cocircular!");
                    if (AdaptivePredicates.StageDCount - icBefore == 1) {
                        icA[i] = a; icB[i] = b; icC[i] = c; icD[i] = d;
                        icStageD += 1;
                        break;
                    }
                }

                // Exact coplanar 3D hitting 64-bit orient3d_int stage (narrow shift span [-2, 2] fits within 62 bits):
                double x3i = RandomOdd53BitDouble(rng, -2, 2), y3i = RandomOdd53BitDouble(rng, -2, 2), z3i = RandomOdd53BitDouble(rng, -2, 2);
                d3IntA[i] = new Vector3d(x3i, y3i, z3i);
                d3IntB[i] = new Vector3d(ExactPoint3.ScaleB(-x3i, 1), ExactPoint3.ScaleB(-y3i, 1), ExactPoint3.ScaleB(-z3i, 1));
                d3IntC[i] = new Vector3d(RandomOdd53BitDouble(rng, -2, 2), RandomOdd53BitDouble(rng, -2, 2), RandomOdd53BitDouble(rng, -2, 2));
                d3IntD[i] = new Vector3d(ExactPoint3.ScaleB(x3i, 2), ExactPoint3.ScaleB(y3i, 2), ExactPoint3.ScaleB(z3i, 2));
                if (ExactPredicates.Orient3dFilter(d3IntB[i].x - d3IntA[i].x, d3IntB[i].y - d3IntA[i].y, d3IntB[i].z - d3IntA[i].z,
                        d3IntC[i].x - d3IntA[i].x, d3IntC[i].y - d3IntA[i].y, d3IntC[i].z - d3IntA[i].z,
                        d3IntD[i].x - d3IntA[i].x, d3IntD[i].y - d3IntA[i].y, d3IntD[i].z - d3IntA[i].z) != 0
                    || !ExactPredicates.orient3d_int(d3IntA[i], d3IntB[i], d3IntC[i], d3IntD[i], out int intSign)
                    || intSign != 0
                    || ExactPredicates.Orient3d(d3IntA[i], d3IntB[i], d3IntC[i], d3IntD[i]) != 0)
                    throw new InvalidOperationException("Orient3d (orient3d_int) sample failed verification!");

                // Exact coplanar 3D bypassing orient3d_int and reaching AdaptivePredicates Stage D:
                // c shifted by +20..24 so total exponent span > 62 bits (orient3d_int declines) while inside Expansion.InRange.
                double x3s = RandomOdd53BitDouble(rng, -4, 4), y3s = RandomOdd53BitDouble(rng, -4, 4), z3s = RandomOdd53BitDouble(rng, -4, 4);
                d3StgA[i] = new Vector3d(x3s, y3s, z3s);
                d3StgB[i] = new Vector3d(ExactPoint3.ScaleB(-x3s, 1), ExactPoint3.ScaleB(-y3s, 1), ExactPoint3.ScaleB(-z3s, 1));
                d3StgC[i] = new Vector3d(RandomOdd53BitDouble(rng, 20, 24), RandomOdd53BitDouble(rng, 20, 24), RandomOdd53BitDouble(rng, 20, 24));
                d3StgD[i] = new Vector3d(ExactPoint3.ScaleB(x3s, 2), ExactPoint3.ScaleB(y3s, 2), ExactPoint3.ScaleB(z3s, 2));
                int o3Before = AdaptivePredicates.StageDCount;
                if (ExactPredicates.Orient3dFilter(d3StgB[i].x - d3StgA[i].x, d3StgB[i].y - d3StgA[i].y, d3StgB[i].z - d3StgA[i].z,
                        d3StgC[i].x - d3StgA[i].x, d3StgC[i].y - d3StgA[i].y, d3StgC[i].z - d3StgA[i].z,
                        d3StgD[i].x - d3StgA[i].x, d3StgD[i].y - d3StgA[i].y, d3StgD[i].z - d3StgA[i].z) != 0
                    || ExactPredicates.orient3d_int(d3StgA[i], d3StgB[i], d3StgC[i], d3StgD[i], out _)
                    || ExactPredicates.Orient3d(d3StgA[i], d3StgB[i], d3StgC[i], d3StgD[i]) != 0)
                    throw new InvalidOperationException("Orient3d (Stage D) sample failed verification!");
                o3StageD += AdaptivePredicates.StageDCount - o3Before;

                // Exact cospherical 3D with non-zero differences on all 12 coordinates (no BigInteger zero short-circuits):
                while (true) {
                    double sx = RandomOdd53BitDouble(rng, -6, 6), sy = RandomOdd53BitDouble(rng, -6, 6), sz = RandomOdd53BitDouble(rng, -6, 6);
                    if (Math.Abs(sx) == Math.Abs(sy) || Math.Abs(sy) == Math.Abs(sz) || Math.Abs(sz) == Math.Abs(sx)) continue;
                    var a = new Vector3d(sx, sy, sz);
                    var b = new Vector3d(-sy, sz, sx);
                    var c = new Vector3d(sz, -sx, -sy);
                    var d = new Vector3d(-sz, -sy, sx);
                    var e = new Vector3d(sy, sx, -sz);
                    if (InSphereFilterDecides(a, b, c, d, e)) continue;
                    if (ExactPredicates.InSphere(a, b, c, d, e) != 0)
                        throw new InvalidOperationException("InSphere exact-fallback sample was not exact cospherical!");
                    isA[i] = a; isB[i] = b; isC[i] = c; isD[i] = d; isE[i] = e;
                    break;
                }
            }

            if (o2StageD != NPred || o3StageD != NPred || icStageD != NPred)
                throw new InvalidOperationException(
                    $"Expected 100% Stage D hits ({NPred}), got Orient2d={o2StageD}, Orient3d={o3StageD}, InCircle={icStageD}.");

            int fastStageDBefore = AdaptivePredicates.StageDCount;
            double o2Fast = MedianOf3(() => MeasureNsPerOp(() => { long s = 0; for (int i = 0; i < NPred; ++i) s += ExactPredicates.Orient2d(p2a[i], p2b[i], p2c[i]); sink ^= s; }, NPred));
            double o3Fast = MedianOf3(() => MeasureNsPerOp(() => { long s = 0; for (int i = 0; i < NPred; ++i) s += ExactPredicates.Orient3d(p3a[i], p3b[i], p3c[i], p3d[i]); sink ^= s; }, NPred));
            double icFast = MedianOf3(() => MeasureNsPerOp(() => { long s = 0; for (int i = 0; i < NPred; ++i) s += ExactPredicates.InCircle(p2a[i], p2b[i], p2c[i], p2d[i]); sink ^= s; }, NPred));
            double isFast = MedianOf3(() => MeasureNsPerOp(() => { long s = 0; for (int i = 0; i < NPred; ++i) s += ExactPredicates.InSphere(p3a[i], p3b[i], p3c[i], p3d[i], p3e[i]); sink ^= s; }, NPred));
            if (AdaptivePredicates.StageDCount != fastStageDBefore)
                throw new InvalidOperationException("Filter-decided fast loops unexpectedly entered Stage D!");

            double o2Exact = MedianOf3(() => MeasureNsPerOp(() => { long s = 0; for (int i = 0; i < NPred; ++i) s += ExactPredicates.Orient2d(d2a[i], d2b[i], d2c[i]); sink ^= s; }, NPred));
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "| `ExactPredicates.Orient2d` (Stage D) | {0:F1} | {1:F1} | {2:F1}x |", o2Fast, o2Exact, o2Exact / o2Fast));

            double o3Int = MedianOf3(() => MeasureNsPerOp(() => { long s = 0; for (int i = 0; i < NPred; ++i) s += ExactPredicates.Orient3d(d3IntA[i], d3IntB[i], d3IntC[i], d3IntD[i]); sink ^= s; }, NPred));
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "| `ExactPredicates.Orient3d` (`orient3d_int` 64b) | {0:F1} | {1:F1} | {2:F1}x |", o3Fast, o3Int, o3Int / o3Fast));

            double o3StgD = MedianOf3(() => MeasureNsPerOp(() => { long s = 0; for (int i = 0; i < NPred; ++i) s += ExactPredicates.Orient3d(d3StgA[i], d3StgB[i], d3StgC[i], d3StgD[i]); sink ^= s; }, NPred));
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "| `ExactPredicates.Orient3d` (Stage D) | {0:F1} | {1:F1} | {2:F1}x |", o3Fast, o3StgD, o3StgD / o3Fast));

            double icExact = MedianOf3(() => MeasureNsPerOp(() => { long s = 0; for (int i = 0; i < NPred; ++i) s += ExactPredicates.InCircle(icA[i], icB[i], icC[i], icD[i]); sink ^= s; }, NPred));
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "| `ExactPredicates.InCircle` (Stage D) | {0:F1} | {1:F1} | {2:F1}x |", icFast, icExact, icExact / icFast));

            double isExact = MedianOf3(() => MeasureNsPerOp(() => { long s = 0; for (int i = 0; i < NPred; ++i) s += ExactPredicates.InSphere(isA[i], isB[i], isC[i], isD[i], isE[i]); sink ^= s; }, NPred));
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "| `ExactPredicates.InSphere` (`BigInteger`) | {0:F1} | {1:F1} | {2:F1}x |", isFast, isExact, isExact / isFast));
            Console.WriteLine();

            // 2. Det3 across operand bit widths (BigInteger ExactPoint3.Det3 vs. FixedArith.Orient)
            Console.WriteLine("## 2. Exact 3x3 Determinant (`ExactPoint3.Det3` vs. `FixedArith.Orient` by Operand Bit Width)");
            Console.WriteLine("| Operand Width (bits) | `ExactPoint3.Det3` (ns/op) | `FixedArith.Orient` (ns/op) | Speedup (BigInt / Fixed) |");
            Console.WriteLine("|---:|---:|---:|---:|");

            int[] bitWidths = { 32, 64, 128, 255, 256, 512, 1024, 2048 };
            const int NDet = 256;
            foreach (int bits in bitWidths) {
                var m = new BigInteger[NDet * 9];
                for (int i = 0; i < m.Length; ++i) m[i] = RandomBig(rng, bits);
                double bigNs = MedianOf3(() => MeasureNsPerOp(() => {
                    int s = 0;
                    for (int i = 0; i < NDet; ++i) {
                        int k = 9 * i;
                        s += ExactPoint3.Det3(m[k], m[k + 1], m[k + 2], m[k + 3], m[k + 4], m[k + 5], m[k + 6], m[k + 7], m[k + 8]).Sign;
                    }
                    sink ^= s;
                }, NDet));

                string fixedCol = "n/a (>255b)";
                string ratioCol = "—";
                if (bits <= 255) {
                    var fp = new FixedPoint3[NDet * 3];
                    for (int i = 0; i < NDet * 3; ++i) {
                        var ep = ExactPoint3.CreateUnreduced(
                            RandomBig(rng, bits), RandomBig(rng, bits), RandomBig(rng, bits), RandomPositiveOddBig(rng, bits));
                        if (!FixedPoint3.TryCreate(ep, out fp[i]))
                            throw new InvalidOperationException($"FixedPoint3.TryCreate unexpectedly failed for {bits}-bit operand!");
                    }
                    double fixNs = MedianOf3(() => MeasureNsPerOp(() => {
                        int s = 0;
                        for (int i = 0; i < NDet; ++i)
                            s += FixedArith.Orient(ref fp[3 * i], ref fp[3 * i + 1], ref fp[3 * i + 2], 0, 1);
                        sink ^= s;
                    }, NDet));
                    fixedCol = fixNs.ToString("F1", CultureInfo.InvariantCulture);
                    ratioCol = (bigNs / fixNs).ToString("F2", CultureInfo.InvariantCulture) + "x";
                }
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "| {0} | {1:F1} | {2} | {3} |", bits, bigNs, fixedCol, ratioCol));
            }
            Console.WriteLine();

            // 3. Exact Rational Addition: Left-to-Right vs. Balanced Pairwise Sum (#2139 / #2153 item 3)
            Console.WriteLine("## 3. Exact Rational Addition (GCD-Reduced `num/den`): Left-to-Right vs. Balanced Pairwise Sum");
            Console.WriteLine("| Terms (N) | Den Width (bits) | Left-to-Right (us/sum) | Balanced Pairwise (us/sum) | Speedup | Final Den Bits |");
            Console.WriteLine("|---:|---:|---:|---:|---:|---:|");

            int[] ratSizes = { 8, 32, 128, 512, 1024 };
            foreach (int denBits in new[] { 32, 64 }) {
                foreach (int n in ratSizes) {
                    var terms = new Rational[n];
                    for (int i = 0; i < n; ++i)
                        terms[i] = new Rational(RandomBig(rng, denBits), RandomPositiveOddBig(rng, denBits));
                    Rational rLr = SumLeftToRight(terms);
                    Rational rBal = SumBalanced(terms);
                    if (rLr.Num != rBal.Num || rLr.Den != rBal.Den)
                        throw new InvalidOperationException("Rational sum mismatch!");
                    long finalBits = rBal.Den.GetBitLength();

                    double lrUs = MedianOf3(() => MeasureNsPerOp(() => { var r = SumLeftToRight(terms); sink ^= r.Num.Sign; }, 1, minIters: 1, minMs: 80.0)) / 1000.0;
                    double balUs = MedianOf3(() => MeasureNsPerOp(() => { var r = SumBalanced(terms); sink ^= r.Num.Sign; }, 1, minIters: 1, minMs: 80.0)) / 1000.0;
                    Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "| {0} | {1} | {2:F1} | {3:F1} | {4:F2}x | {5} |",
                        n, denBits, lrUs, balUs, lrUs / balUs, finalBits));
                }
            }
            Console.WriteLine();

            // 3b. BigInteger Addition (Uniform 256-bit vs. 1x 4096-bit + (N-1)x 128-bit): Left-to-Right vs. Balanced
            Console.WriteLine("## 3b. `BigInteger` Integer Summation: Left-to-Right vs. Balanced Pairwise Sum");
            Console.WriteLine("| Terms (N) | Distribution | Left-to-Right (us/sum) | Balanced Pairwise (us/sum) | Speedup |");
            Console.WriteLine("|---:|---|---:|---:|---:|");

            foreach (int n in new[] { 64, 512, 4096 }) {
                var unif = new BigInteger[n];
                var mixed = new BigInteger[n];
                for (int i = 0; i < n; ++i) {
                    unif[i] = RandomBig(rng, 256);
                    int b = (i == 0) ? 4096 : 128; // one huge accumulator term + many small terms
                    mixed[i] = RandomBig(rng, b);
                }
                if (SumBigLeftToRight(unif) != SumBigBalanced(unif) || SumBigLeftToRight(mixed) != SumBigBalanced(mixed))
                    throw new InvalidOperationException("BigInteger sum mismatch!");

                double uLr = MedianOf3(() => MeasureNsPerOp(() => { sink ^= SumBigLeftToRight(unif).Sign; }, 1, minIters: 3, minMs: 80.0)) / 1000.0;
                double uBal = MedianOf3(() => MeasureNsPerOp(() => { sink ^= SumBigBalanced(unif).Sign; }, 1, minIters: 3, minMs: 80.0)) / 1000.0;
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "| {0} | Uniform 256b | {1:F1} | {2:F1} | {3:F2}x |", n, uLr, uBal, uLr / uBal));

                double mLr = MedianOf3(() => MeasureNsPerOp(() => { sink ^= SumBigLeftToRight(mixed).Sign; }, 1, minIters: 3, minMs: 80.0)) / 1000.0;
                double mBal = MedianOf3(() => MeasureNsPerOp(() => { sink ^= SumBigBalanced(mixed).Sign; }, 1, minIters: 3, minMs: 80.0)) / 1000.0;
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "| {0} | 1x 4096b + (N-1)x 128b | {1:F1} | {2:F1} | {3:F2}x |", n, mLr, mBal, mLr / mBal));
            }
            Console.WriteLine();

            // 4. Exact Shell Volume: VolumeSignFilter vs. VolumeSignExact across mesh sizes
            Console.WriteLine("## 4. Exact Shell Volume (`ExactPredicates.VolumeSignFilter` vs. `VolumeSignExact`)");
            Console.WriteLine("| Triangles (F) | Coord Regime | Filter (us/mesh) | Exact (us/mesh) | Exact / Filter | Exact (ns/tri) |");
            Console.WriteLine("|---:|---|---:|---:|---:|---:|");

            foreach (int subdiv in new[] { 1, 2, 3, 4, 5 }) {
                BuildOctaSphereData(subdiv, 10.0, mixedExp: false, out double[] xyz, out int[] corners);
                int f = corners.Length / 3;
                int sf = ExactPredicates.VolumeSignFilter(xyz, corners);
                int se = ExactPredicates.VolumeSignExact(xyz, corners);
                if (sf != se || se <= 0) throw new InvalidOperationException("VolumeSign mismatch!");

                double filtUs = MedianOf3(() => MeasureNsPerOp(() => { sink ^= ExactPredicates.VolumeSignFilter(xyz, corners); }, 1, minIters: 2, minMs: 80.0)) / 1000.0;
                double exactUs = MedianOf3(() => MeasureNsPerOp(() => { sink ^= ExactPredicates.VolumeSignExact(xyz, corners); }, 1, minIters: 1, minMs: 80.0)) / 1000.0;
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "| {0} | Uniform (~10) | {1:F1} | {2:F1} | {3:F1}x | {4:F1} |",
                    f, filtUs, exactUs, exactUs / filtUs, (exactUs * 1000.0) / f));

                if (subdiv == 3 || subdiv == 4) {
                    BuildOctaSphereData(subdiv, 1e6, mixedExp: true, out double[] xyzM, out int[] cornersM);
                    int sfM = ExactPredicates.VolumeSignFilter(xyzM, cornersM);
                    int seM = ExactPredicates.VolumeSignExact(xyzM, cornersM);
                    if (sfM != seM || seM <= 0) throw new InvalidOperationException("VolumeSign (wide exp) mismatch!");
                    double exactMUs = MedianOf3(() => MeasureNsPerOp(() => { sink ^= ExactPredicates.VolumeSignExact(xyzM, cornersM); }, 1, minIters: 1, minMs: 80.0)) / 1000.0;
                    double filtMUs = MedianOf3(() => MeasureNsPerOp(() => { sink ^= ExactPredicates.VolumeSignFilter(xyzM, cornersM); }, 1, minIters: 2, minMs: 80.0)) / 1000.0;
                    Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "| {0} | Wide exp (1e6, 1e-12) | {1:F1} | {2:F1} | {3:F1}x | {4:F1} |",
                        f, filtMUs, exactMUs, exactMUs / filtMUs, (exactMUs * 1000.0) / f));
                }
            }
            Console.WriteLine();

            // 5. ExactPoint3 Create/Round & ExactInterval primitives
            Console.WriteLine("## 5. `ExactPoint3` Construction/Rounding & `ExactInterval` Arithmetic");
            Console.WriteLine("| Operation | Operand Width (bits) | Cost (ns/op) |");
            Console.WriteLine("|---|---:|---:|");

            const int NPt = 256;
            foreach (int bits in new[] { 64, 192, 512, 1024 }) {
                var xs = new BigInteger[NPt]; var ys = new BigInteger[NPt]; var zs = new BigInteger[NPt]; var ws = new BigInteger[NPt];
                var pts = new ExactPoint3[NPt];
                for (int i = 0; i < NPt; ++i) {
                    xs[i] = RandomBig(rng, bits);
                    ys[i] = RandomBig(rng, bits);
                    zs[i] = RandomBig(rng, bits);
                    ws[i] = RandomPositiveOddBig(rng, bits);
                    pts[i] = ExactPoint3.Create(xs[i], ys[i], zs[i], ws[i]);
                }
                double createNs = MedianOf3(() => MeasureNsPerOp(() => {
                    int s = 0;
                    for (int i = 0; i < NPt; ++i) {
                        var p = ExactPoint3.Create(xs[i], ys[i], zs[i], ws[i]);
                        s ^= p.X.Sign ^ p.Y.Sign ^ p.Z.Sign ^ p.W.Sign;
                    }
                    sink ^= s;
                }, NPt));
                double unredNs = MedianOf3(() => MeasureNsPerOp(() => {
                    int s = 0;
                    for (int i = 0; i < NPt; ++i) {
                        var p = ExactPoint3.CreateUnreduced(xs[i], ys[i], zs[i], ws[i]);
                        s ^= p.X.Sign ^ p.Y.Sign ^ p.Z.Sign ^ p.W.Sign;
                    }
                    sink ^= s;
                }, NPt));
                double toVecNs = MedianOf3(() => MeasureNsPerOp(() => {
                    double s = 0;
                    for (int i = 0; i < NPt; ++i) { var v = pts[i].ToVector3d(); s += v.x + v.y + v.z; }
                    sink ^= BitConverter.DoubleToInt64Bits(s);
                }, NPt));
                double approxNs = MedianOf3(() => MeasureNsPerOp(() => {
                    double s = 0;
                    for (int i = 0; i < NPt; ++i) { var v = pts[i].ApproxVector3d(); s += v.x + v.y + v.z; }
                    sink ^= BitConverter.DoubleToInt64Bits(s);
                }, NPt));
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "| `ExactPoint3.Create` (GCD-reduced) | {0} | {1:F1} |", bits, createNs));
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "| `ExactPoint3.CreateUnreduced` | {0} | {1:F1} |", bits, unredNs));
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "| `ExactPoint3.ToVector3d` (exact round) | {0} | {1:F1} |", bits, toVecNs));
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "| `ExactPoint3.ApproxVector3d` | {0} | {1:F1} |", bits, approxNs));
            }

            var ivA = new ExactInterval[NPred]; var ivB = new ExactInterval[NPred];
            for (int i = 0; i < NPred; ++i) {
                double a = 1.0 + rng.NextDouble() * 10.0;
                double b = 1.0 + rng.NextDouble() * 10.0;
                ivA[i] = new ExactInterval(a, a + 1e-12);
                ivB[i] = new ExactInterval(b, b + 1e-12);
            }
            double ivAddNs = MedianOf3(() => MeasureNsPerOp(() => { double s = 0; for (int i = 0; i < NPred; ++i) { var r = ivA[i] + ivB[i]; s += r.Lo + r.Hi; } sink ^= BitConverter.DoubleToInt64Bits(s); }, NPred));
            double ivMulNs = MedianOf3(() => MeasureNsPerOp(() => { double s = 0; for (int i = 0; i < NPred; ++i) { var r = ivA[i] * ivB[i]; s += r.Lo + r.Hi; } sink ^= BitConverter.DoubleToInt64Bits(s); }, NPred));
            double ivDivNs = MedianOf3(() => MeasureNsPerOp(() => { double s = 0; for (int i = 0; i < NPred; ++i) { var r = ivA[i] / ivB[i]; s += r.Lo + r.Hi; } sink ^= BitConverter.DoubleToInt64Bits(s); }, NPred));
            double ivSqrtNs = MedianOf3(() => MeasureNsPerOp(() => { double s = 0; for (int i = 0; i < NPred; ++i) { var r = ExactInterval.Sqrt(ivA[i]); s += r.Lo + r.Hi; } sink ^= BitConverter.DoubleToInt64Bits(s); }, NPred));
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "| `ExactInterval` `+` | 64 (IEEE) | {0:F1} |", ivAddNs));
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "| `ExactInterval` `*` | 64 (IEEE) | {0:F1} |", ivMulNs));
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "| `ExactInterval` `/` | 64 (IEEE) | {0:F1} |", ivDivNs));
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "| `ExactInterval.Sqrt` | 64 (IEEE) | {0:F1} |", ivSqrtNs));

            if (sink == long.MinValue) Console.WriteLine("sink");
            return 0;
        }
    }
}
