using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Numerics;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Wave R11 of #3930, last package: numbers on the command line, the integer line and circle tests, Set of the integer
    /// vector arrays.
    /// </summary>
    public class ArgumentsAndIntegerQueryTests
    {
        // a culture as de-DE, built from the invariant one so that the tests also run in globalization-invariant mode
        static void WithDecimalComma(Action action)
        {
            CultureInfo before = Thread.CurrentThread.CurrentCulture;
            var comma = (CultureInfo)CultureInfo.InvariantCulture.Clone();
            comma.NumberFormat.NumberDecimalSeparator = ",";
            comma.NumberFormat.NumberGroupSeparator = ".";
            comma.NumberFormat.NegativeSign = "~";
            try {
                Thread.CurrentThread.CurrentCulture = comma;
                action();
            } finally {
                Thread.CurrentThread.CurrentCulture = before;
            }
        }

        static CommandArgumentSet Arguments()
        {
            var args = new CommandArgumentSet();
            args.Register("-scale", 1.0f);
            args.Register("-samples", 7);
            return args;
        }

        [Theory]
        [InlineData("0.5", 0.5f)]
        [InlineData("-0.25", -0.25f)]
        [InlineData("1.5e3", 1500f)]
        [InlineData(" 12 ", 12f)]
        [InlineData("1e60", float.PositiveInfinity)]
        public void Arguments_read_a_float_the_same_way_in_every_culture(string text, float expected)
        {
            Action check = () => {
                CommandArgumentSet args = Arguments();
                Assert.True(args.Parse(new[] { "-scale", text, "part.stl" }));
                Assert.Equal(expected, args.Floats["-scale"]);
                Assert.Equal(new[] { "part.stl" }, args.Filenames);
            };
            check();
            WithDecimalComma(check);
        }

        [Fact]
        public void Arguments_read_a_negative_integer_in_every_culture()
        {
            WithDecimalComma(() => {
                CommandArgumentSet args = Arguments();
                Assert.True(args.Parse(new[] { "-samples", "-12" }));
                Assert.Equal(-12, args.Integers["-samples"]);
            });
        }

        // with the library's own parser, which .NET Framework uses
        [Fact]
        public void Arguments_read_a_float_with_the_exact_parser_too()
        {
            MeshIOUtil.ForceExactDecimal = true;        // (the same numbers either way, so tests that run now are not disturbed)
            try {
                WithDecimalComma(() => {
                    CommandArgumentSet args = Arguments();
                    Assert.True(args.Parse(new[] { "-scale", "16777217.00000000000000000001" }));
                    Assert.Equal(16777218f, args.Floats["-scale"]);
                    Assert.True(args.Parse(new[] { "-scale", "-1e60" }));
                    Assert.Equal(float.NegativeInfinity, args.Floats["-scale"]);
                    Assert.False(args.Parse(new[] { "-scale", "0,5" }));
                });
            } finally {
                MeshIOUtil.ForceExactDecimal = false;
            }
        }

        // a decimal comma or a group separator is refused, not read as another number ("0,5" was 5 with a decimal point culture)
        [Theory]
        [InlineData("-scale", "0,5")]
        [InlineData("-scale", "1,000")]
        [InlineData("-scale", "abc")]
        [InlineData("-scale", "\u22125")]          // the minus sign of eg Swedish settings
        [InlineData("-samples", "\u22125")]
        [InlineData("-samples", "1,000")]
        [InlineData("-samples", "1.5")]
        public void Arguments_refuse_a_comma_in_every_culture(string name, string text)
        {
            Action check = () => {
                CommandArgumentSet args = Arguments();
                Assert.False(args.Parse(new[] { name, text }));
                Assert.Equal(1.0f, args.Floats["-scale"]);
                Assert.Equal(7, args.Integers["-samples"]);
            };
            check();
            WithDecimalComma(check);
        }


        // the integer a coordinate is cast to; at the ends of the range +-2^63
        static BigInteger Cast(double f)
        {
            if (double.IsNaN(f)) return BigInteger.Zero;
            double limit = Math.Pow(2, 63);
            return new BigInteger(Math.Max(-limit, Math.Min(limit, f)));
        }

        static int ExactLine(Vector2d p, Vector2d a, Vector2d b)
        {
            BigInteger px = Cast(p.x) - Cast(a.x), py = Cast(p.y) - Cast(a.y), bx = Cast(b.x) - Cast(a.x), by = Cast(b.y) - Cast(a.y);
            return (px * by - bx * py).Sign;
        }

        static int ExactCircle(Vector2d p, Vector2d a, Vector2d b, Vector2d c)
        {
            BigInteger ax = Cast(a.x) - Cast(p.x), ay = Cast(a.y) - Cast(p.y), bx = Cast(b.x) - Cast(p.x), by = Cast(b.y) - Cast(p.y);
            BigInteger cx = Cast(c.x) - Cast(p.x), cy = Cast(c.y) - Cast(p.y);
            BigInteger det = (ax * ax + ay * ay) * (bx * cy - cx * by) + (bx * bx + by * by) * (cx * ay - ax * cy)
                + (cx * cx + cy * cy) * (ax * by - bx * ay);
            return -det.Sign;
        }

        [Theory]
        [InlineData(100000, 10000, -1)]
        [InlineData(100000, 200000, 1)]
        [InlineData(100000, 100000, 0)]
        [InlineData(1048576, 262144, -1)]
        [InlineData(1048576, 1048576, 0)]
        public void Circle_test_of_large_integers(int size, int t, int expected)
        {
            // the circle through (0,0), (size,0), (0,size) also goes through (size,size); 2^k scales give the same signs
            for (int k = 0; k <= 40; ++k) {
                double s = Math.Pow(2, k);
                var query = new Query2Int64(new[] { Vector2d.Zero, new Vector2d(s * size, 0), new Vector2d(0, s * size) });
                var test = new Vector2d(s * t, s * t);
                Assert.Equal(expected, query.ToCircumcircle(ref test, 0, 1, 2));
                Assert.Equal(-expected, query.ToCircumcircle(ref test, 0, 2, 1));       // (clockwise: the other sign, as before)
            }
        }

        [Fact]
        public void Line_test_of_large_integers()
        {
            // from (0,0) to (2^32,0), a point 2^31 to the left: the product 2^63 does not fit into 64 bits
            double a = Math.Pow(2, 32), b = Math.Pow(2, 31);
            var query = new Query2Int64(new[] { Vector2d.Zero, new Vector2d(a, 0), new Vector2d(0, a) });
            var left = new Vector2d(a, b);
            var right = new Vector2d(a, -b);
            var on = new Vector2d(-a, 0);
            Assert.Equal(-1, query.ToLine(ref left, 0, 1));
            Assert.Equal(1, query.ToLine(ref right, 0, 1));
            Assert.Equal(0, query.ToLine(ref on, 0, 1));
            var inside = new Vector2d(b / 2, b / 2);
            Assert.Equal(-1, query.ToTriangle(ref inside, 0, 1, 2));
            Assert.Equal(1, query.ToTriangle(ref left, 0, 1, 2));
        }

        // around +-2^30 and +-2^31, where the 64-bit products stop to be enough, and at the ends of the range
        [Fact]
        public void Line_test_at_the_limit_of_64_bit_products()
        {
            var values = new List<double>();
            foreach (double limit in new[] { Math.Pow(2, 30), Math.Pow(2, 31), Math.Pow(2, 32) })
                foreach (int d in new[] { -1, 0, 1 }) {
                    values.Add(limit + d);
                    values.Add(-limit + d);
                }
            values.AddRange(new[] { 0, 1, Math.Pow(2, 63), -Math.Pow(2, 63), Math.Pow(2, 63) - 1024 });
            var random = new Random(3);
            Func<Vector2d> point = () => new Vector2d(values[random.Next(values.Count)], values[random.Next(values.Count)]);
            for (int n = 0; n < 50000; ++n) {
                Vector2d a = point(), b = point(), p = point();
                Assert.Equal(ExactLine(p, a, b), new Query2Int64(new[] { a, b }).ToLine(ref p, 0, 1));
            }
            // one large coordinate alone, at each of the six places
            for (int place = 0; place < 6; ++place)
                foreach (double large in values) {
                    var c = new double[] { 1, 1 << 29, -(1 << 29), 3, 1 << 29, -5 };
                    c[place] = large;
                    Vector2d a = new Vector2d(c[0], c[1]), b = new Vector2d(c[2], c[3]), p = new Vector2d(c[4], c[5]);
                    Assert.Equal(ExactLine(p, a, b), new Query2Int64(new[] { a, b }).ToLine(ref p, 0, 1));
                }
        }

        // against integers of any size; small grids give many points on a line or a circle, and the coordinates have a fraction
        // that the cast drops
        [Fact]
        public void Line_and_circle_tests_agree_with_exact_integers()
        {
            var random = new Random(11);
            var circles = new int[3];
            var lines = new int[3];
            for (int n = 0; n < 20000; ++n) {
                int bits = random.Next(1, 66), grid = random.Next(2, 9);
                double unit = Math.Pow(2, Math.Max(0, bits - 3));
                Func<double> value = () => {
                    double whole = n % 2 == 0 ? unit * random.Next(-grid, grid + 1) : (2 * random.NextDouble() - 1) * Math.Pow(2, bits);
                    return whole + (n % 4 < 2 ? 0 : 0.75 * Math.Sign(whole) * random.NextDouble());
                };
                var v = new[] { new Vector2d(value(), value()), new Vector2d(value(), value()), new Vector2d(value(), value()) };
                var p = new Vector2d(value(), value());
                var query = new Query2Int64(v);
                int line = ExactLine(p, v[0], v[1]), circle = ExactCircle(p, v[0], v[1], v[2]);
                Assert.Equal(line, query.ToLine(ref p, 0, 1));
                Assert.Equal(circle, query.ToCircumcircle(ref p, 0, 1, 2));
                lines[line + 1]++;
                circles[circle + 1]++;
            }
            Assert.True(lines.Min() > 200 && circles.Min() > 200, "signs seen: " + string.Join(" ", lines) + " / " + string.Join(" ", circles));
        }

        // the point and the corners count as integers in the bounds test of a triangle without area too
        [Fact]
        public void Triangle_test_agrees_with_exact_integers_without_area_too()
        {
            var random = new Random(12);
            var seen = new int[3];
            int flat = 0;
            for (int n = 0; n < 20000; ++n) {
                double unit = Math.Pow(2, n % 3 == 0 ? 0 : random.Next(0, 60));
                bool line = n % 2 == 0;
                Func<Vector2d> point = () => {
                    int x = random.Next(-5, 6), y = line ? 2 * x : random.Next(-5, 6);
                    return new Vector2d(unit * x + 0.9 * Math.Sign(x) * random.NextDouble(), unit * y + 0.9 * Math.Sign(y) * random.NextDouble());
                };
                Vector2d a = point(), b = point(), c = point(), p = point();
                int turn = -ExactLine(c, a, b);
                if (turn < 0) {                     // (counter-clockwise, as the query expects)
                    Vector2d t = b;
                    b = c;
                    c = t;
                }
                int s0 = ExactLine(p, a, b), s1 = ExactLine(p, b, c), s2 = ExactLine(p, c, a), expected;
                if (turn != 0)
                    expected = Math.Max(s0, Math.Max(s1, s2));
                else {
                    Func<Func<Vector2d, double>, bool> between = f => {
                        var corners = new[] { Cast(f(a)), Cast(f(b)), Cast(f(c)) };
                        return corners.Min() <= Cast(f(p)) && Cast(f(p)) <= corners.Max();
                    };
                    expected = s0 == 0 && s1 == 0 && s2 == 0 && between(v => v.x) && between(v => v.y) ? 0 : 1;
                    flat++;
                }
                Assert.Equal(expected, new Query2Int64(new[] { a, b, c }).ToTriangle(ref p, 0, 1, 2));
                seen[expected + 1]++;
            }
            Assert.True(flat > 5000 && seen.Min() > 200, flat + " without area, signs seen: " + string.Join(" ", seen));
        }

        // NaN counts as 0 here as well
        [Theory]
        [InlineData(0.5, 0.2, 0)]
        [InlineData(1.0, 0.2, 1)]
        [InlineData(-5.0, double.NaN, 0)]
        [InlineData(3.0, double.NaN, 1)]
        public void Triangle_test_without_area_uses_the_cast_coordinates(double corner, double x, int expected)
        {
            var query = new Query2Int64(new[] { new Vector2d(corner, 0), new Vector2d(5, 0), new Vector2d(9, 0) });
            var test = new Vector2d(x, 0);
            Assert.Equal(expected, query.ToTriangle(ref test, 0, 1, 2));
        }

        [Fact]
        public void Coordinates_outside_the_integer_range_count_as_its_ends()
        {
            double end = Math.Pow(2, 63);
            var query = new Query2Int64(new[] { new Vector2d(-1e300, 0), new Vector2d(double.PositiveInfinity, 0), new Vector2d(double.NaN, double.PositiveInfinity) });
            var same = new Query2Int64(new[] { new Vector2d(-end, 0), new Vector2d(end, 0), new Vector2d(0, end) });
            foreach (Vector2d p in new[] { new Vector2d(5, 7), new Vector2d(5, -7), new Vector2d(5, 0.5), new Vector2d(5, -end), new Vector2d(-1e200, -1e200) }) {
                Vector2d test = p;
                Assert.Equal(ExactLine(p, new Vector2d(-end, 0), new Vector2d(end, 0)), query.ToLine(ref test, 0, 1));
                Assert.Equal(same.ToCircumcircle(ref test, 0, 1, 2), query.ToCircumcircle(ref test, 0, 1, 2));
                Assert.Equal(ExactCircle(p, new Vector2d(-end, 0), new Vector2d(end, 0), new Vector2d(0, end)), query.ToCircumcircle(ref test, 0, 1, 2));
            }
        }


        [Fact]
        public void Setting_an_element_past_the_end_grows_the_integer_arrays()
        {
            foreach (int first in new[] { 0, 2, 5000 }) {
                var doubles = new DVectorArray3d();
                var vectors = new DVectorArray3i();
                var indices = new DIndexArray3i();
                doubles[first] = new Vector3d(1, 2, 3);
                vectors[first] = new Vector3i(1, 2, 3);
                indices[first] = new Index3i(1, 2, 3);
                Assert.Equal(first + 1, doubles.Count);
                Assert.Equal(first + 1, vectors.Count);
                Assert.Equal(first + 1, indices.Count);

                vectors.Append(7, 8, 9);
                indices.Append(7, 8, 9);
                Assert.Equal(first + 2, vectors.Count);
                Assert.Equal(first + 2, indices.Count);
                Assert.Equal(new Vector3i(1, 2, 3), vectors[first]);
                Assert.Equal(new Index3i(1, 2, 3), indices[first]);
                Assert.Equal(new Index3i(7, 8, 9), indices[first + 1]);
                Assert.Equal(new Vector3i(7, 8, 9), vectors[first + 1]);
            }
        }

        [Fact]
        public void Setting_an_element_with_the_other_orientation_swaps_the_last_two()
        {
            var vectors = new DVectorArray3i(2);
            var indices = new DIndexArray3i();
            vectors.Set(1, 4, 5, 6, true);
            indices.Set(0, 1, 2, 3, false);
            indices.Set(1, 4, 5, 6, true);
            Assert.Equal(new[] { 0, 0, 0, 4, 6, 5 }, vectors.ToArray());
            Assert.Equal(new[] { 1, 2, 3, 4, 6, 5 }, indices.ToArray());
            indices.Set(0, 7, 8, 9, true);          // an element that exists: replaced, the others stay
            Assert.Equal(new[] { 7, 9, 8, 4, 6, 5 }, indices.ToArray());
        }
    }
}
