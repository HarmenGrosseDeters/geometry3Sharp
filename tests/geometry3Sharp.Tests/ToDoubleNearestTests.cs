using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// ExactPoint3.ToDoubleNearest (issue #2261): BigInteger -> double, correctly rounded (nearest, ties to even;
    /// infinite from the midpoint 2^1024 - 2^970 on), the same on every runtime. Two independent references: the
    /// correctly rounded quotient ExactPoint3.ToDoubleRounded(v, 1, 0) (#1410) and an exact comparison of the result
    /// with its two neighbouring doubles (Nearest below). FixedArith.ToDouble must give the same bits.
    /// </summary>
    public unsafe class ToDoubleNearestTests
    {
        static long Bits(double d) => BitConverter.DoubleToInt64Bits(d);
        static BigInteger Pow2(int k) => BigInteger.One << k;
        static readonly BigInteger Midpoint = Pow2(1024) - Pow2(970);      // between double.MaxValue and 2^1024

        /// <summary> the nearest double by exact comparison: d (finite, an integer) and its neighbours d-, d+ of the
        /// same sign; d must be at least as near as both, and on a tie have an even significand </summary>
        static void AssertNearest(BigInteger v, double d)
        {
            if (v.IsZero) {
                Assert.Equal(0L, Bits(d));
                return;
            }
            BigInteger a = BigInteger.Abs(v);
            Assert.Equal(v.Sign < 0, d < 0);
            if (double.IsInfinity(d)) {
                Assert.True(a >= Midpoint, "infinite below the midpoint: " + v);
                return;
            }
            Assert.True(a < Midpoint, "finite at or above the midpoint: " + v);
            double m = Math.Abs(d);
            long bits = Bits(m);
            BigInteger exact = new BigInteger(m);
            BigInteger err = BigInteger.Abs(a - exact);
            foreach (long nb in new[] { bits - 1, bits + 1 }) {
                if (nb < 0) continue;
                double n = BitConverter.Int64BitsToDouble(nb);
                BigInteger ne = double.IsInfinity(n) ? Pow2(1024) : new BigInteger(n);
                BigInteger nerr = BigInteger.Abs(a - ne);
                Assert.True(err <= nerr, "a neighbour is nearer: " + v);
                if (err == nerr)
                    Assert.True((bits & 1) == 0, "a tie not to even: " + v);
            }
        }

        static void Check(BigInteger v)
        {
            double d = ExactPoint3.ToDoubleNearest(v);
            Assert.Equal(Bits(ExactPoint3.ToDoubleRounded(v, BigInteger.One, 0)), Bits(d));
            AssertNearest(v, d);
            Assert.Equal(Bits(d), Bits(ExactPoint3.ToDoubleNearestBig(v)));
            if (ExactPoint3.BitLength(v) <= 64 * 17) {
                ulong* buf = stackalloc ulong[17];
                BigInteger m = BigInteger.Abs(v);
                int n = 0;
                while (m.IsZero == false) { buf[n++] = (ulong)(m & ulong.MaxValue); m >>= 64; }
                Assert.Equal(Bits(d), Bits(FixedArith.ToDouble(new FixedInt(buf, n, v.Sign < 0))));
            }
        }

        static void CheckBothSigns(BigInteger v)
        {
            Check(v);
            Check(-v);
        }

        [Fact]
        public void BitLengths_OfTheEdges_EqualTheReferences()
        {
            var r = new Random(1);
            foreach (int n in new[] { 0, 1, 2, 52, 53, 54, 55, 63, 64, 65, 127, 128, 129, 1023, 1024, 1025, 1100 }) {
                if (n == 0) { Check(BigInteger.Zero); continue; }
                CheckBothSigns(Pow2(n - 1));
                CheckBothSigns(Pow2(n) - 1);
                CheckBothSigns(Pow2(n - 1) + 1);
                for (int k = 0; k < 50; ++k)
                    CheckBothSigns(Pow2(n - 1) + RandomBelow(r, n - 1));
            }
        }

        [Fact]
        public void Ties_ToEven_AndTheStickyBit()
        {
            // 54 bits: ulp 2, half 1
            Assert.Equal(Bits(9007199254740992.0), Bits(ExactPoint3.ToDoubleNearest(Pow2(53) + 1)));      // tie, to even (down)
            Assert.Equal(Bits(9007199254740996.0), Bits(ExactPoint3.ToDoubleNearest(Pow2(53) + 3)));      // tie, to even (up)
            Assert.Equal(Bits(-9007199254740996.0), Bits(ExactPoint3.ToDoubleNearest(-(Pow2(53) + 3))));
            // 65 bits: ulp 2^12; 2^11 is a tie (to even, down), one more bit only below the top 64 makes it above
            Assert.Equal(Bits(18446744073709551616.0), Bits(ExactPoint3.ToDoubleNearest(Pow2(64) + Pow2(11))));
            Assert.Equal(Bits(18446744073709555712.0), Bits(ExactPoint3.ToDoubleNearest(Pow2(64) + Pow2(11) + 1)));
            Assert.Equal(Bits(18446744073709559808.0), Bits(ExactPoint3.ToDoubleNearest(Pow2(64) + 3 * Pow2(11))));
            // the sticky bit inside the byte that holds the lowest bit of t (the .NET byte path: n = 73, t = bits 9 .. 72,
            // bit 8 in byte 1, the bytes below zero) and in the limb below (the limb path)
            foreach (int n in new[] { 73, 74, 79, 129, 200 })
                for (int s = 0; s < n - 64; ++s)
                    CheckBothSigns(Pow2(n - 1) + Pow2(n - 54) + Pow2(s));
            // a sticky bit far below the top 64 bits
            foreach (int n in new[] { 65, 66, 120, 128, 129, 200, 513, 1000, 1024 }) {
                BigInteger even = Pow2(n - 1), odd = Pow2(n - 1) + Pow2(n - 53), half = Pow2(n - 54);
                CheckBothSigns(even + half);            // tie, even: down
                CheckBothSigns(odd + half);             // tie, odd: up
                CheckBothSigns(even + half + 1);        // above (the sticky bit)
                CheckBothSigns(even + half - 1);        // below
                Assert.Equal(Bits(ExactPoint3.ToDoubleNearest(even)), Bits(ExactPoint3.ToDoubleNearest(even + half)));
                Assert.NotEqual(Bits(ExactPoint3.ToDoubleNearest(even)), Bits(ExactPoint3.ToDoubleNearest(even + half + 1)));
            }
        }

        [Fact]
        public void Carry_IntoTheNextBinade_AndIntoOverflow()
        {
            Assert.Equal(Bits(18014398509481984.0), Bits(ExactPoint3.ToDoubleNearest(Pow2(54) - 1)));    // 2^54
            Assert.Equal(Bits(9007199254740991.0), Bits(ExactPoint3.ToDoubleNearest(Pow2(53) - 1)));     // exact
            foreach (int n in new[] { 54, 64, 65, 100, 1000 }) {
                CheckBothSigns(Pow2(n) - 1);
                CheckBothSigns(Pow2(n) - Pow2(n - 54));     // the tie below 2^n: odd significand, up into the next binade
                Assert.Equal(Bits(ExactPoint3.ScaleB(1, n)), Bits(ExactPoint3.ToDoubleNearest(Pow2(n) - Pow2(n - 54))));
            }
            // the overflow midpoint: double.MaxValue = 2^1024 - 2^971
            Assert.Equal(Bits(double.MaxValue), Bits(ExactPoint3.ToDoubleNearest(Pow2(1024) - Pow2(971))));
            Assert.Equal(Bits(double.MaxValue), Bits(ExactPoint3.ToDoubleNearest(Midpoint - 1)));
            Assert.Equal(Bits(-double.MaxValue), Bits(ExactPoint3.ToDoubleNearest(-(Midpoint - 1))));
            Assert.Equal(double.PositiveInfinity, ExactPoint3.ToDoubleNearest(Midpoint));
            Assert.Equal(double.NegativeInfinity, ExactPoint3.ToDoubleNearest(-Midpoint));
            Assert.Equal(double.PositiveInfinity, ExactPoint3.ToDoubleNearest(Midpoint + 1));
            Assert.Equal(double.PositiveInfinity, ExactPoint3.ToDoubleNearest(Pow2(1024) - 1));
            Assert.Equal(double.PositiveInfinity, ExactPoint3.ToDoubleNearest(Pow2(1024)));
            Assert.Equal(double.NegativeInfinity, ExactPoint3.ToDoubleNearest(-Pow2(1100)));
            foreach (BigInteger v in new[] { Midpoint - 1, Midpoint, Midpoint + 1, Pow2(1024) - 1, Pow2(1024) - Pow2(971) })
                CheckBothSigns(v);
        }

        [Fact]
        public void RandomSweep_EqualsTheReferences()
        {
            var r = new Random(20261207);
            for (int k = 0; k < 20000; ++k) {
                int n = 1 + r.Next(k % 4 == 0 ? 1100 : 200);
                BigInteger v = Pow2(n - 1) + RandomBelow(r, n - 1);
                if (k % 3 == 0 && n > 54) {
                    int unit = n - 53;
                    v = ((v >> unit) << unit) + Pow2(unit - 1);      // a tie of the 53-bit grid
                    if (r.Next(2) == 0) v += r.Next(0, 3) - 1;       // or just off it
                }
                Check(r.Next(2) == 0 ? v : -v);
            }
        }

        [Fact]
        public void PowerOfTwoScaling_ScalesTheResult()
        {
            // RN(v 2^k) = RN(v) 2^k below the overflow
            var r = new Random(5);
            for (int i = 0; i < 2000; ++i) {
                int n = 1 + r.Next(300);
                BigInteger v = Pow2(n - 1) + RandomBelow(r, n - 1);
                if (r.Next(2) == 0) v = -v;
                double d = ExactPoint3.ToDoubleNearest(v);
                int k = r.Next(0, 1024 - n);
                Assert.Equal(Bits(ExactPoint3.ScaleB(d, k)), Bits(ExactPoint3.ToDoubleNearest(v << k)));
            }
        }

        [Fact]
        public void RuntimeCast_IsTheSameOnDotNet11_AndTruncatesBefore()
        {
            // .NET 11 converts BigInteger to double correctly rounded (the documented breaking change); .NET 10 and
            // .NET Framework 4.8 truncate the magnitude to 53 bits. On .NET 11 the library's conversion must equal the
            // runtime's; before, this documents why the library owns its conversion.
            var r = new Random(11);
            bool rounds = Environment.Version.Major >= 11 && Environment.Version.Major < 1000;
            for (int k = 0; k < 2000; ++k) {
                int n = 54 + r.Next(960);
                BigInteger v = Pow2(n - 1) + RandomBelow(r, n - 1);
                if (r.Next(2) == 0) v = -v;
                double cast = (double)v;
                if (rounds) {
                    Assert.Equal(Bits(ExactPoint3.ToDoubleNearest(v)), Bits(cast));
                } else {
                    // the truncation: the magnitude's top 53 bits
                    BigInteger a = BigInteger.Abs(v), t = (a >> (n - 53)) << (n - 53);
                    Assert.Equal(Bits(ExactPoint3.ToDoubleRounded(v.Sign < 0 ? -t : t, BigInteger.One, 0)), Bits(cast));
                }
            }
        }

        [Fact]
        public void ExactDyadicQuotient_StillCorrectlyRounded()
        {
            // the site ExactDyadic.Quotient converts the mantissa it rounded itself (<= 54 bits): exact
            var r = new Random(9);
            for (int k = 0; k < 2000; ++k) {
                BigInteger a = Pow2(r.Next(1, 120)) + RandomBelow(r, r.Next(1, 100)), b = Pow2(r.Next(1, 120)) + RandomBelow(r, r.Next(1, 100));
                var qa = new ExactDyadic(a, r.Next(-40, 40));
                var qb = new ExactDyadic(b, r.Next(-40, 40));
                double q = ExactDyadic.Quotient(qa, qb);
                Assert.Equal(Bits(ExactPoint3.ToDouble(a, b, qa.E - qb.E)), Bits(q));
            }
        }

        [Fact]
        public void BooleanOfSpheres_UnderSimilarities_CleanAndThePowersOfTwoScaleBitForBit()
        {
            // the callers: ExactMeshBoolean's filters read the converted grid points, far points, frames and plane
            // approximations (sites of #2261). Every similarity gives a clean result; the 2^k scalings the same mesh,
            // scaled bit for bit; computed twice on one input, the same result.
            DMesh3 a = Sphere(Vector3d.Zero, 1, 8), b = Sphere(new Vector3d(0.31, 0.17, 0.23), 0.9, 7);
            DMesh3 reference = Union(a, b);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(reference));
            DMesh3 again = Union(a, b);
            Assert.Equal(Snapshot(reference), Snapshot(again));
            int exact = 0;
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 r = Union(Invariance.Transformed(a, sim), Invariance.Transformed(b, sim));
                Assert.True(MeshRobustRepair.NotCleanReason(r) == "", sim.Name + ": " + MeshRobustRepair.NotCleanReason(r));
                if (sim.IsExact) {
                    exact++;
                    Assert.Equal(reference.VertexCount, r.VertexCount);
                    Assert.Equal(reference.TriangleCount, r.TriangleCount);
                    foreach (int v in reference.VertexIndices()) {
                        Vector3d p = reference.GetVertex(v), q = r.GetVertex(v);
                        Assert.Equal(Bits(p.x * sim.Scale), Bits(q.x));
                        Assert.Equal(Bits(p.y * sim.Scale), Bits(q.y));
                        Assert.Equal(Bits(p.z * sim.Scale), Bits(q.z));
                    }
                    foreach (int t in reference.TriangleIndices())
                        Assert.Equal(reference.GetTriangle(t), r.GetTriangle(t));
                }
            }
            Assert.True(exact >= 2);
        }

        static DMesh3 Sphere(Vector3d center, double radius, int edgeVertices)
        {
            DMesh3 mesh = new Sphere3Generator_NormalizedCube() { Radius = radius, EdgeVertices = edgeVertices }.Generate().MakeDMesh();
            MeshTransforms.Translate(mesh, center);
            return mesh;
        }

        static DMesh3 Union(DMesh3 a, DMesh3 b)
        {
            var boolean = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
            Assert.True(boolean.Compute(), boolean.Error);
            Assert.Equal(0, boolean.NonManifoldTriangles);
            return boolean.Result;
        }

        static string Snapshot(DMesh3 m)
        {
            var sb = new System.Text.StringBuilder();
            foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); sb.Append(Bits(p.x)).Append(',').Append(Bits(p.y)).Append(',').Append(Bits(p.z)).Append(';'); }
            foreach (int t in m.TriangleIndices()) sb.Append(m.GetTriangle(t)).Append(';');
            return sb.ToString();
        }

        static BigInteger RandomBelow(Random r, int bits)
        {
            if (bits <= 0) return BigInteger.Zero;
            var b = new byte[bits / 8 + 2];
            r.NextBytes(b);
            b[b.Length - 1] = 0;
            return new BigInteger(b) % Pow2(bits);
        }
    }
}
