using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Tests of RigidAlignment.Solve, the weighted rigid motion between paired points (Horn 1987). </summary>
    public class RigidAlignmentTests
    {
        static long Bits(double x) => BitConverter.DoubleToInt64Bits(x);

        static Vector3d RandomVector(Random rand) =>
            new Vector3d(2 * rand.NextDouble() - 1, 2 * rand.NextDouble() - 1, 2 * rand.NextDouble() - 1);

        static Vector3d[] RandomPoints(Random rand, int n) => Enumerable.Range(0, n).Select(_ => RandomVector(rand)).ToArray();

        static double[] Ones(int n) => Enumerable.Repeat(1.0, n).ToArray();

        static Quaterniond RandomRotation(Random rand)
        {
            while (true) {
                var q = new Quaterniond(2 * rand.NextDouble() - 1, 2 * rand.NextDouble() - 1, 2 * rand.NextDouble() - 1, 2 * rand.NextDouble() - 1);
                double len2 = q.LengthSquared;
                if (len2 > 0.01 && len2 <= 1)
                    return q.Normalized;
            }
        }

        // solves, and checks what holds for every successful result: finite, unit quaternion (so a proper rotation)
        static Quaterniond Solve(Vector3d[] x, Vector3d[] y, double[] w, out Vector3d t)
        {
            Assert.True(RigidAlignment.Solve(x, y, w, x.Length, out Quaterniond q, out t));
            Assert.True(t.IsFinite);
            Assert.InRange(q.Length, 1 - 1e-14, 1 + 1e-14);
            Assert.InRange(q.AxisX.Cross(q.AxisY).Dot(q.AxisZ), 1 - 1e-13, 1 + 1e-13);
            return q;
        }

        // 2 sin(angle / 2) of the rotation between a and b; accurate for small angles
        static double Distance(Quaterniond a, Quaterniond b) => Math.Min((a - b).Length, (a + b).Length);

        static double Energy(Quaterniond q, Vector3d t, Vector3d[] x, Vector3d[] y, double[] w) =>
            Enumerable.Range(0, x.Length).Where(i => w[i] > 0).Sum(i => w[i] * (q * x[i] + t - y[i]).LengthSquared);

        static Vector3d Centroid(Vector3d[] p, double[] w)
        {
            Vector3d c = Vector3d.Zero;
            for (int i = 0; i < p.Length; ++i)
                c += w[i] * p[i];
            return c / w.Sum();
        }

        // no random rotation, nor a small change of q, each with its best translation, has a lower energy
        static void AssertOptimal(Quaterniond q, Vector3d t, Vector3d[] x, Vector3d[] y, double[] w)
        {
            var rand = new Random(99);
            double e = Energy(q, t, x, y, w);
            double size = Energy(Quaterniond.Identity, -Centroid(x, w), x, new Vector3d[x.Length], w)
                        + Energy(Quaterniond.Identity, -Centroid(y, w), y, new Vector3d[x.Length], w);
            Vector3d cx = Centroid(x, w), cy = Centroid(y, w);
            for (int k = 0; k < 600; ++k) {
                Quaterniond r = RandomRotation(rand);
                if (k % 2 == 1)
                    r = (q + (k % 4 == 1 ? 0.1 : 0.001) * r).Normalized;
                Assert.True(e <= Energy(r, cy - r * cx, x, y, w) + 1e-13 * size, $"sample {k} is better than the result");
            }
        }


        [Fact]
        public void RecoversKnownMotions()
        {
            var rand = new Random(1);
            for (int k = 0; k < 100; ++k) {
                Vector3d[] x = RandomPoints(rand, 3 + k % 20);
                double[] w = x.Select(_ => 0.1 + rand.NextDouble()).ToArray();
                Quaterniond r = RandomRotation(rand);
                Vector3d t = 3 * RandomVector(rand);
                Quaterniond q = Solve(x, x.Select(p => r * p + t).ToArray(), w, out Vector3d s);
                // three points can be nearly collinear, which amplifies the rounding of y
                double tol = (x.Length < 8) ? 1e-12 : 1e-14;
                Assert.True(Distance(q, r) < tol, $"case {k}: rotation error {Distance(q, r)}");
                Assert.True((s - t).Length < 2 * tol, $"case {k}: translation error {(s - t).Length}");
            }
        }

        [Fact]
        public void QuarterAndHalfTurnsAndIdentity()
        {
            Vector3d[] x = RandomPoints(new Random(2), 10);
            double h = Math.Sqrt(0.5);
            foreach (Quaterniond r in new[] { Quaterniond.Identity, new Quaterniond(1, 0, 0, 0), new Quaterniond(0, 1, 0, 0), new Quaterniond(0, 0, 1, 0),
                                              new Quaterniond(h, 0, 0, h), new Quaterniond(0, h, 0, h), new Quaterniond(0, 0, h, h) }) {
                Quaterniond q = Solve(x, x.Select(p => r * p).ToArray(), Ones(10), out Vector3d t);
                Assert.True(Distance(q, r) < 1e-14);
                Assert.True(t.Length < 1e-14);
            }
        }

        [Fact]
        public void NoisyDataIsOptimal()
        {
            var rand = new Random(3);
            for (int k = 0; k < 5; ++k) {
                Vector3d[] x = RandomPoints(rand, 12), y = RandomPoints(rand, 12);
                double[] w = x.Select(_ => rand.NextDouble()).ToArray();
                Quaterniond q = Solve(x, y, w, out Vector3d t);
                AssertOptimal(q, t, x, y, w);
            }
        }

        [Fact]
        public void ZeroWeightEntriesAreIgnored()
        {
            var rand = new Random(4);
            Vector3d[] x = RandomPoints(rand, 9), y = RandomPoints(rand, 9);
            double[] w = x.Select(_ => 0.1 + rand.NextDouble()).ToArray();
            Quaterniond q = Solve(x, y, w, out Vector3d t);

            var bad = new[] { new Vector3d(double.NaN, 0, 0), new Vector3d(0, double.PositiveInfinity, 0), new Vector3d(1e300, 0, double.NegativeInfinity), new Vector3d(1e300, 5, 7) };
            var x2 = bad.Concat(x.Take(4)).Concat(bad).Concat(x.Skip(4)).Concat(bad).ToArray();
            var y2 = Enumerable.Reverse(bad).Concat(y.Take(4)).Concat(bad).Concat(y.Skip(4)).Concat(bad).ToArray();
            var w2 = new double[4].Concat(w.Take(4)).Concat(new double[4]).Concat(w.Skip(4)).Concat(new[] { 0.0, -0.0, 0.0, -0.0 }).ToArray();
            Assert.Equal(q, Solve(x2, y2, w2, out Vector3d t2));
            Assert.Equal(t, t2);
        }

        [Fact]
        public void OnlyTheFirstNEntriesAreUsed()
        {
            var rand = new Random(5);
            Vector3d[] x = RandomPoints(rand, 9), y = RandomPoints(rand, 9);
            Quaterniond q = Solve(x.Take(6).ToArray(), y.Take(6).ToArray(), Ones(6), out Vector3d t);
            Assert.True(RigidAlignment.Solve(x, y, Ones(9), 6, out Quaterniond q2, out Vector3d t2));
            Assert.Equal(q, q2);
            Assert.Equal(t, t2);
        }

        [Fact]
        public void IntegerWeightsEqualRepeatedPoints()
        {
            var rand = new Random(6);
            Vector3d[] x = RandomPoints(rand, 8), y = RandomPoints(rand, 8);
            int[] count = { 1, 5, 2, 0, 3, 1, 7, 2 };
            Vector3d[] xr = x.SelectMany((p, i) => Enumerable.Repeat(p, count[i])).ToArray();
            Vector3d[] yr = y.SelectMany((p, i) => Enumerable.Repeat(p, count[i])).ToArray();
            Quaterniond q = Solve(x, y, count.Select(c => (double)c).ToArray(), out Vector3d t);
            Quaterniond qr = Solve(xr, yr, Ones(xr.Length), out Vector3d tr);
            Assert.True(Distance(q, qr) < 1e-13);
            Assert.True((t - tr).Length < 1e-13);
            Quaterniond q1 = Solve(x, y, Ones(8), out _);
            Assert.True(Distance(q, q1) > 1e-3);     // the weights matter for this input
        }

        [Fact]
        public void MirroredInputGivesTheBestProperRotation()
        {
            var rand = new Random(7);
            for (int k = 0; k < 5; ++k) {
                Vector3d[] x = RandomPoints(rand, 10);
                Quaterniond r = RandomRotation(rand);
                Vector3d[] y = x.Select(p => r * new Vector3d(p.x, p.y, -p.z) + new Vector3d(1, 2, 3)).ToArray();
                Quaterniond q = Solve(x, y, Ones(10), out Vector3d t);
                AssertOptimal(q, t, x, y, Ones(10));
            }
            // the point reflection of a symmetric cloud: every eigenvalue is multiple
            Vector3d[] octahedron = { Vector3d.AxisX, -Vector3d.AxisX, Vector3d.AxisY, -Vector3d.AxisY, Vector3d.AxisZ, -Vector3d.AxisZ };
            Vector3d[] reflected = octahedron.Select(p => -p).ToArray();
            Quaterniond qo = Solve(octahedron, reflected, Ones(6), out Vector3d to);
            AssertOptimal(qo, to, octahedron, reflected, Ones(6));
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void PlanarAndCollinearPoints(bool planar)
        {
            var rand = new Random(8);
            for (int k = 0; k < 20; ++k) {
                Vector3d a = RandomVector(rand), b = planar ? RandomVector(rand) : Vector3d.Zero, o = RandomVector(rand);
                Vector3d[] x = Enumerable.Range(0, 8).Select(_ => o + (2 * rand.NextDouble() - 1) * a + (2 * rand.NextDouble() - 1) * b).ToArray();
                Quaterniond r = RandomRotation(rand);
                Vector3d t = RandomVector(rand);
                Vector3d[] y = x.Select(p => r * p + t).ToArray();
                Quaterniond q = Solve(x, y, Ones(8), out Vector3d s);
                for (int i = 0; i < 8; ++i)
                    Assert.True((q * x[i] + s - y[i]).Length < 1e-14);
                if (planar)
                    Assert.True(Distance(q, r) < 1e-12);
            }
        }

        [Fact]
        public void CoincidentAndSinglePointsGiveTheIdentity()
        {
            // 0.1 and thirds: the rounded mean of equal values need not be that value
            var a = new Vector3d(0.1, 1.0 / 3, -1e6 / 7);
            var b = new Vector3d(-0.7, 3.3, 0.1);
            Vector3d[] spread = RandomPoints(new Random(9), 7);
            double[] w = { 0.1, 0.3, 0.7, 0.2, 0.9, 0.6, 0.11 };
            Vector3d[] aa = Enumerable.Repeat(a, 7).ToArray(), bb = Enumerable.Repeat(b, 7).ToArray();
            foreach (var (x, y) in new[] { (aa, bb), (aa, spread), (spread, bb) }) {
                Assert.Equal(Quaterniond.Identity, Solve(x, y, w, out Vector3d t));
                Assert.True((t - (Centroid(y, w) - Centroid(x, w))).Length < 1e-9);
            }
            Assert.Equal(Quaterniond.Identity, Solve(new[] { a }, new[] { b }, new[] { 0.3 }, out Vector3d t1));
            Assert.Equal(b - a, t1);
            Assert.Equal(Quaterniond.Identity, Solve(new[] { Vector3d.Zero }, new[] { Vector3d.Zero }, new[] { 1.0 }, out t1));
            Assert.Equal(Vector3d.Zero, t1);
        }

        [Fact]
        public void SpreadWithoutCorrelationIsFinite()
        {
            Vector3d[] x = { new Vector3d(1, 0, 0), new Vector3d(-1, 0, 0), new Vector3d(1, 0, 0), new Vector3d(-1, 0, 0) };
            Vector3d[] y = { new Vector3d(0, 1, 0), new Vector3d(0, 1, 0), new Vector3d(0, -1, 0), new Vector3d(0, -1, 0) };
            Solve(x, y, Ones(4), out Vector3d t);
            Assert.True(t.Length < 1e-15);
        }

        [Theory]
        [InlineData(-900)]
        [InlineData(-300)]
        [InlineData(-10)]
        [InlineData(10)]
        [InlineData(300)]
        [InlineData(900)]
        public void PowerOfTwoScaleGivesTheSameBits(int k)
        {
            var rand = new Random(10);
            double s = Math.Pow(2, k);
            for (int m = 0; m < 10; ++m) {
                Vector3d[] x = RandomPoints(rand, 11), y = RandomPoints(rand, 11).Select(p => 5 * p + Vector3d.One).ToArray();
                double[] w = x.Select(_ => rand.NextDouble()).ToArray();
                Quaterniond q = Solve(x, y, w, out Vector3d t);
                Quaterniond qs = Solve(x.Select(p => s * p).ToArray(), y.Select(p => s * p).ToArray(), w, out Vector3d ts);
                for (int i = 0; i < 4; ++i)
                    Assert.Equal(Bits(q[i]), Bits(qs[i]));
                for (int i = 0; i < 3; ++i)
                    Assert.Equal(Bits(s * t[i]), Bits(ts[i]));
            }
        }

        [Theory]
        [InlineData(1e308, 1e308, 1.0)]
        [InlineData(1e-300, 1e-300, 1.0)]
        [InlineData(1e308, 1e-300, 1.0)]
        [InlineData(1e-300, 1e308, 1.0)]
        [InlineData(1.0, 1.0, 1e308)]
        [InlineData(1.0, 1.0, 1e-300)]
        public void ExtremeCoordinatesAndWeights(double scaleX, double scaleY, double scaleW)
        {
            var rand = new Random(11);
            Vector3d[] x = RandomPoints(rand, 10);
            Quaterniond r = RandomRotation(rand);
            Vector3d[] y = x.Select(p => scaleY * (0.5 * (r * p))).ToArray();
            double[] w = x.Select(_ => scaleW * (0.5 + rand.NextDouble())).ToArray();
            Quaterniond q = Solve(x.Select(p => scaleX * p).ToArray(), y, w, out Vector3d t);
            Assert.True(Distance(q, r) < 1e-14);
            Assert.True(t.MaxAbs <= 2 * Math.Max(scaleX, scaleY));
        }

        [Fact]
        public void SubnormalCoordinates()
        {
            double u = double.Epsilon;
            Vector3d[] x = { new Vector3d(4 * u, 0, 0), new Vector3d(0, 8 * u, 0), new Vector3d(0, 0, 12 * u), Vector3d.Zero };
            Vector3d[] y = x.Select(p => new Vector3d(-p.y, p.x, p.z)).ToArray();
            Quaterniond q = Solve(x, y, Ones(4), out Vector3d t);
            Assert.True(Distance(q, new Quaterniond(0, 0, Math.Sqrt(0.5), Math.Sqrt(0.5))) < 1e-14);
            Assert.True(t.MaxAbs <= u);
        }

        [Fact]
        public void FarFromTheOrigin()
        {
            // exact data: coordinates with 20 fractional bits, a quarter turn about z and an integer translation
            var rand = new Random(12);
            var c = new Vector3d(1e6, -2e6, 3e6);
            Vector3d[] x = RandomPoints(rand, 50).Select(p => c + new Vector3d(Grid(p.x), Grid(p.y), Grid(p.z))).ToArray();
            var shift = new Vector3d(5e6, 1e6, -4e6);
            Quaterniond q = Solve(x, x.Select(p => new Vector3d(-p.y, p.x, p.z) + shift).ToArray(), Ones(50), out Vector3d t);
            Assert.True(Distance(q, new Quaterniond(0, 0, Math.Sqrt(0.5), Math.Sqrt(0.5))) < 1e-14);
            Assert.True((t - shift).Length < 1e-7);

            // a general rotation: y itself is rounded at 1e6, about 1e-10
            Quaterniond r = RandomRotation(rand);
            Vector3d[] y = x.Select(p => r * p + shift).ToArray();
            q = Solve(x, y, Ones(50), out t);
            Assert.True(Distance(q, r) < 1e-9);
            for (int i = 0; i < 50; ++i)
                Assert.True((q * x[i] + t - y[i]).Length < 1e-8);

            static double Grid(double v) => Math.Round(v * 1048576) / 1048576;
        }

        [Fact]
        public void InputIsUnchangedAndRunsAreIdentical()
        {
            var rand = new Random(13);
            Vector3d[] x = RandomPoints(rand, 20), y = RandomPoints(rand, 20);
            double[] w = x.Select(_ => rand.NextDouble()).ToArray();
            Vector3d[] x0 = (Vector3d[])x.Clone(), y0 = (Vector3d[])y.Clone();
            double[] w0 = (double[])w.Clone();
            Quaterniond q = Solve(x, y, w, out Vector3d t);
            for (int k = 0; k < 5; ++k) {
                Quaterniond q2 = Solve(x, y, w, out Vector3d t2);
                for (int i = 0; i < 4; ++i)
                    Assert.Equal(Bits(q[i]), Bits(q2[i]));
                for (int i = 0; i < 3; ++i)
                    Assert.Equal(Bits(t[i]), Bits(t2[i]));
            }
            Assert.Equal(x0, x);
            Assert.Equal(y0, y);
            Assert.Equal(w0, w);
        }

        [Fact]
        public void NoSolutionReturnsFalse()
        {
            Vector3d[] x = RandomPoints(new Random(14), 3), y = RandomPoints(new Random(15), 3);
            AssertFails(x, y, new double[3], 3);
            AssertFails(x, y, new[] { -1.0, 0.5, -2 }, 3);
            AssertFails(x, y, new[] { 1, double.NaN, 1 }, 3);
            AssertFails(x, y, new[] { 1, double.PositiveInfinity, 1 }, 3);
            AssertFails(x, y, Ones(3), 0);
            AssertFails(new[] { x[0], new Vector3d(0, double.NaN, 0), x[2] }, y, Ones(3), 3);
            AssertFails(x, new[] { y[0], new Vector3d(double.PositiveInfinity, 0, 0), y[2] }, Ones(3), 3);
            // the translation is 3e308
            AssertFails(new[] { new Vector3d(-1.5e308, 0, 0) }, new[] { new Vector3d(1.5e308, 0, 0) }, Ones(1), 1);

            static void AssertFails(Vector3d[] x, Vector3d[] y, double[] w, int n)
            {
                Assert.False(RigidAlignment.Solve(x, y, w, n, out Quaterniond q, out Vector3d t));
                Assert.Equal(Quaterniond.Identity, q);
                Assert.Equal(Vector3d.Zero, t);
            }
        }
    }
}
