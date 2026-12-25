using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Findings 1, 3, 5, 6 and 9 of the bug hunt wave R11 (#3930): Snapping and the integer boxes </summary>
    public class SnappingIntBoxTests
    {
        // ------------------------------------------------------------ Snapping

        [Theory]
        [InlineData(1.0, 0.1, 1.0)]         // (was 1.1)
        [InlineData(0.5, 0.1, 0.5)]
        [InlineData(-1.0, 0.1, -1.0)]
        [InlineData(0.25, 0.05, 0.25)]
        [InlineData(3.0, 0.2, 3.0)]
        [InlineData(1.04, 0.1, 1.0)]
        [InlineData(1.06, 0.1, 1.1)]
        [InlineData(-1.06, 0.1, -1.1)]
        [InlineData(2.5, 1.0, 2.0)]         // halfway: towards the offset, on both sides
        [InlineData(-2.5, 1.0, -2.0)]
        [InlineData(0.0, 0.1, 0.0)]
        public void SnapToIncrement_NearestMultiple(double value, double increment, double expected)
        {
            Assert.Equal(expected, Snapping.SnapToIncrement(value, increment), 12);
        }

        [Fact]
        public void SnapToIncrement_KeepsEveryMultiple()
        {
            foreach (double increment in new[] { 0.1, 0.05, 0.2, 0.3, 0.01, 0.7, 1e-6, 2.54, 0.25, 1000.0 / 3 }) {
                for (int i = -2000; i <= 2000; ++i) {
                    double multiple = i * increment;
                    Assert.Equal(multiple, Snapping.SnapToIncrement(multiple, increment));
                    double typed = Math.Round(multiple, 6);         // (the decimal number a user types, 0.3 for 3 * 0.1)
                    if (increment == Math.Round(increment, 6))
                        Assert.Equal(multiple, Snapping.SnapToIncrement(typed, increment));
                    Assert.Equal(multiple, Snapping.SnapToNearbyIncrement(multiple + 0.2 * increment, increment, 0.3 * increment));
                }
            }
        }

        [Fact]
        public void SnapToIncrement_NeverFurtherThanHalfAnIncrement()
        {
            var random = new Random(3930);
            for (int i = 0; i < 20000; ++i) {
                double increment = Math.Pow(10, 6 * random.NextDouble() - 3);
                double value = (2 * random.NextDouble() - 1) * increment * Math.Pow(10, 6 * random.NextDouble());
                double offset = (i % 2 == 0) ? 0 : increment * random.NextDouble();
                double snapped = Snapping.SnapToIncrement(value, increment, offset);
                Assert.True(Math.Abs(snapped - value) <= increment * 0.5 + 1e-14 * (Math.Abs(value) + increment),
                    value.ToString("R") + " by " + increment.ToString("R") + " gives " + snapped.ToString("R"));
                double steps = (snapped - offset) / increment;
                Assert.Equal(Math.Round(steps), steps, 6);
            }
        }

        [Fact]
        public void SnapToIncrement_HugeCountDoesNotWrap()
        {
            // the count saturates at long.MaxValue, one more step must not make it negative
            for (double value = 1e19; value < 1e30; value *= 1.7)
                Assert.True(Snapping.SnapToIncrement(value, 0.3) > 0);
        }

        [Fact]
        public void SnapToIncrement_DifferenceToTheOffsetOverflows()
        {
            Assert.Equal(1e308, Snapping.SnapToIncrement(1e308, 1e308, -1e308));
            Assert.Equal(-1e308, Snapping.SnapToIncrement(-1e308, 1e300, 1e308));
        }

        [Fact]
        public void Snapping_SignOfTheIncrementDoesNotMatter()
        {
            for (int i = -200; i <= 200; ++i) {
                double value = i * 0.05;
                Assert.Equal(Snapping.SnapToIncrement(value, 0.1), Snapping.SnapToIncrement(value, -0.1));
                Assert.Equal(Snapping.SnapToIncrementLow(value, 0.1), Snapping.SnapToIncrementLow(value, -0.1));
                Assert.Equal(Snapping.SnapToIncrementHigh(value, 0.1), Snapping.SnapToIncrementHigh(value, -0.1));
            }
            Assert.Equal(1.0, Snapping.SnapToIncrement(1.0, -0.1));
        }

        // a few rounding errors away from a multiple is another value, and so is halfway between two huge multiples
        [Fact]
        public void SnapToIncrementLowHigh_ToleranceIsSmall()
        {
            Assert.Equal(2.0, Snapping.SnapToIncrementHigh(1 + 20 * MathUtil.Epsilon, 1.0));
            Assert.Equal(0.0, Snapping.SnapToIncrementLow(1 - 20 * MathUtil.Epsilon, 1.0));
            Assert.Equal(1e15 + 1, Snapping.SnapToIncrementHigh(1e15 + 0.5, 1));
            Assert.Equal(4503599627370495.0, Snapping.SnapToIncrementLow(4503599627370495.5, 1));
            Assert.Equal(1e15 + 1, Snapping.SnapToIncrementHigh(1e15 + 0.5, 1, 1e15));
            Assert.Equal(1e15 + 1, Snapping.SnapToIncrementHigh(1e15 + 0.25, 1));
            Assert.Equal(0.0, Snapping.SnapToIncrementLow(0.7, 1, 1e15));
            Assert.Equal(1700000000.000001, Snapping.SnapToIncrementHigh(1700000000.0000005, 1e-6));
        }

        // a multiple up to rounding stays, as computed (3 * 0.1) and as typed (0.3, 0.7, 0.35), with and without offset
        [Theory]
        [InlineData(0.0)]
        [InlineData(0.25)]
        [InlineData(100.3)]
        [InlineData(-7.1)]
        public void SnapToIncrementLowHigh_KeepEveryMultiple(double offset)
        {
            foreach (double increment in new[] { 0.1, 0.01, 0.001, 0.05, 0.2, 0.3, 0.7, 0.0254, 2.54, 0.25 }) {
                for (int i = -5000; i <= 5000; ++i) {
                    double multiple = i * increment + offset;
                    foreach (double value in new[] { multiple, (double)Math.Round((decimal)i * (decimal)increment + (decimal)offset, 6) }) {
                        Assert.Equal(multiple, Snapping.SnapToIncrementLow(value, increment, offset));
                        Assert.Equal(multiple, Snapping.SnapToIncrementHigh(value, increment, offset));
                    }
                }
            }
        }

        [Fact]
        public void SnapToIncrementLowHigh_BracketOtherValues()
        {
            var random = new Random(11);
            foreach (double increment in new[] { 0.1, 0.05, 0.2, 0.3, 0.01, 0.7, 2.54 }) {
                for (int i = -2000; i <= 2000; ++i) {
                    // (also close to a multiple: 1e-9 of a step is far above the rounding)
                    foreach (double part in new[] { random.NextDouble(), 1e-9, 1 - 1e-9 }) {
                        double value = (i + part) * increment;
                        Assert.Equal(i * increment, Snapping.SnapToIncrementLow(value, increment));
                        Assert.Equal((i + 1) * increment, Snapping.SnapToIncrementHigh(value, increment));
                    }
                }
            }
        }

        [Fact]
        public void Snapping_PowerOfTwoScale_SameBits()
        {
            var random = new Random(5);
            foreach (double scale in new[] { 1.0 / 1024, 1024.0 }) {
                for (int i = 0; i < 2000; ++i) {
                    double value = (i % 2 == 0) ? (i - 1000) * 0.1 : 200 * random.NextDouble() - 100;
                    Assert.Equal(scale * Snapping.SnapToIncrement(value, 0.1), Snapping.SnapToIncrement(scale * value, scale * 0.1));
                    Assert.Equal(scale * Snapping.SnapToIncrementLow(value, 0.1), Snapping.SnapToIncrementLow(scale * value, scale * 0.1));
                    Assert.Equal(scale * Snapping.SnapToIncrementHigh(value, 0.1), Snapping.SnapToIncrementHigh(scale * value, scale * 0.1));
                }
            }
        }

        // ------------------------------------------------------------ AxisAlignedBox2i / 3i

        [Fact]
        public void IntBox_DiagonalLength()
        {
            Assert.Equal(7, new AxisAlignedBox3i(2, 3, 6).DiagonalLength);          // (3i was sqrt(dx^2) + dy^2 + dz^2 = 47)
            Assert.Equal(5, new AxisAlignedBox3i(3, 4, 0).DiagonalLength);
            Assert.Equal(5, new AxisAlignedBox2i(3, 4).DiagonalLength);
            Assert.Equal(50000, new AxisAlignedBox2i(30000, 40000).DiagonalLength);
            Assert.Equal(70000, new AxisAlignedBox3i(20000, 30000, 60000).DiagonalLength);
            // sides above int.MaxValue
            Assert.Equal(int.MaxValue, AxisAlignedBox2i.Infinite.DiagonalLength);
            Assert.Equal(int.MaxValue, AxisAlignedBox3i.Infinite.DiagonalLength);
            // (4e9 on one axis wrapped to 294967296)
            const int far = 2000000000;
            Assert.Equal(int.MaxValue, new AxisAlignedBox2i(-far, 0, far, 0).DiagonalLength);
            Assert.Equal(int.MaxValue, new AxisAlignedBox2i(0, -far, 0, far).DiagonalLength);
            Assert.Equal(int.MaxValue, new AxisAlignedBox3i(-far, 0, 0, far, 0, 0).DiagonalLength);
            Assert.Equal(int.MaxValue, new AxisAlignedBox3i(0, -far, 0, 0, far, 0).DiagonalLength);
            Assert.Equal(int.MaxValue, new AxisAlignedBox3i(0, 0, -far, 0, 0, far).DiagonalLength);
            // (an inverted box that is not Empty keeps the length of its Diagonal)
            Assert.Equal(5, new AxisAlignedBox2i(3, 4, 0, 0).DiagonalLength);
            Assert.Equal(5, new AxisAlignedBox3i(3, 4, 0, 0, 0, 0).DiagonalLength);
            Assert.Equal(0, AxisAlignedBox2i.Empty.DiagonalLength);
            Assert.Equal(0, AxisAlignedBox3i.Empty.DiagonalLength);
        }

        [Fact]
        public void IntBox_Distance_FarPoints()
        {
            var box2 = new AxisAlignedBox2i(10, 10);
            var box3 = new AxisAlignedBox3i(10, 10, 10);
            foreach (int d in new[] { 3, 46340, 46341, 50000, 1000000000 }) {
                double square = (double)d * d;
                Assert.Equal(square, box2.DistanceSquared(new Vector2i(10 + d, 5)));
                Assert.Equal(square, box2.DistanceSquared(new Vector2i(5, -d)));
                Assert.Equal(square, box3.DistanceSquared(new Vector3i(10 + d, 5, 5)));
                Assert.Equal(square, box3.DistanceSquared(new Vector3i(5, -d, 5)));
                Assert.Equal(square, box3.DistanceSquared(new Vector3i(5, 5, 10 + d)));
                Assert.Equal(2 * square, box2.DistanceSquared(new Vector2i(-d, 10 + d)));
                Assert.Equal(3 * square, box3.DistanceSquared(new Vector3i(-d, 10 + d, -d)));
                Assert.Equal(d, box2.Distance(new Vector2i(10 + d, 5)));
                Assert.Equal(d, box3.Distance(new Vector3i(5, 5, -d)));
            }
            Assert.Equal(0.0, box2.DistanceSquared(new Vector2i(10, 0)));
            Assert.Equal(0.0, box3.DistanceSquared(new Vector3i(10, 0, 4)));
            // the difference itself is above int.MaxValue, on each axis and both sides
            const int far = 2000000000;
            for (int axis = 0; axis < 3; ++axis) {
                foreach (int sign in new[] { -1, 1 }) {
                    Vector3i from = Vector3i.Zero, to = Vector3i.Zero;
                    from[axis] = -sign * far; to[axis] = sign * far;
                    Assert.Equal(1.6e19, new AxisAlignedBox3i(from).DistanceSquared(to));
                    if (axis < 2)
                        Assert.Equal(1.6e19, new AxisAlignedBox2i(new Vector2i(from.x, from.y)).DistanceSquared(new Vector2i(to.x, to.y)));
                }
            }
        }

        // all intervals in [-6, 6] and factors -3 to 5: exact width, middle at most a half below the old one
        [Fact]
        public void IntBox_Scale_ExactWidthAboutTheMiddle()
        {
            for (int min = -6; min <= 6; ++min) {
                for (int max = min; max <= 6; ++max) {
                    for (int s = -3; s <= 5; ++s) {
                        var box2 = new AxisAlignedBox2i(min, 0, max, 4);
                        box2.Scale(s, 1, 1);
                        int width = (max - min) * s;
                        Assert.Equal(width, box2.Max.x - box2.Min.x);
                        int shift = (min + max) - (box2.Min.x + box2.Max.x);        // twice the shift of the middle
                        Assert.Equal((min + max + width) % 2 == 0 ? 0 : 1, shift);
                        Assert.Equal(new Vector2i(0, 4), new Vector2i(box2.Min.y, box2.Max.y));

                        // the three axes of the 3D box, each on its own
                        for (int axis = 0; axis < 3; ++axis) {
                            Vector3i lo = new Vector3i(1, 1, 1), hi = new Vector3i(4, 4, 4), f = new Vector3i(1, 1, 1);
                            lo[axis] = min; hi[axis] = max; f[axis] = s;
                            var box3 = new AxisAlignedBox3i(lo, hi);
                            box3.Scale(f.x, f.y, f.z);
                            for (int k = 0; k < 3; ++k) {
                                Assert.Equal(k == axis ? box2.Min.x : 1, box3.Min[k]);
                                Assert.Equal(k == axis ? box2.Max.x : 4, box3.Max[k]);
                            }
                        }
                    }
                }
            }
        }

        [Fact]
        public void IntBox_Scale_SaturatesInsteadOfWrapping()
        {
            var infinite2 = AxisAlignedBox2i.Infinite; infinite2.Scale(1, 1, 1);
            Assert.Equal(AxisAlignedBox2i.Infinite, infinite2);
            var infinite3 = AxisAlignedBox3i.Infinite; infinite3.Scale(3, 3, 3);
            Assert.Equal(AxisAlignedBox3i.Infinite, infinite3);
            var large = new AxisAlignedBox3i(-1500000000, 0, 0, 1500000000, 1, 1); large.Scale(2, 1, 1);
            Assert.Equal(int.MinValue, large.Min.x);
            Assert.Equal(int.MaxValue, large.Max.x);
        }

        public static IEnumerable<object[]> Moves()
        {
            foreach (string move in new[] { "contract", "expand", "expand negative", "translate", "translate back", "move min", "move min ints", "scale 0", "scale 1", "scale 3" })
                yield return new object[] { move };
        }

        [Theory]
        [MemberData(nameof(Moves))]
        public void IntBox_EmptyStaysEmpty(string move)
        {
            var box2 = AxisAlignedBox2i.Empty;
            var box3 = AxisAlignedBox3i.Empty;
            switch (move) {
                case "contract": box2.Contract(1); box3.Contract(1); break;
                case "expand": box2.Expand(1); box3.Expand(1); break;
                case "expand negative": box2.Expand(-1); box3.Expand(-1); break;
                case "translate": box2.Translate(new Vector2i(1, 1)); box3.Translate(new Vector3i(1, 1, 1)); break;
                case "translate back": box2.Translate(new Vector2i(-1, -1)); box3.Translate(new Vector3i(-1, -1, -1)); break;
                case "move min": box2.MoveMin(new Vector2i(10, 20)); box3.MoveMin(new Vector3i(10, 20, 30)); break;
                case "move min ints": box2.MoveMin(10, 20); box3.MoveMin(10, 20, 30); break;
                case "scale 0": box2.Scale(0, 0, 0); box3.Scale(0, 0, 0); break;
                case "scale 1": box2.Scale(1, 1, 1); box3.Scale(1, 1, 1); break;
                default: box2.Scale(3, 3, 3); box3.Scale(3, 3, 3); break;
            }
            Assert.Equal(AxisAlignedBox2i.Empty, box2);
            Assert.Equal(AxisAlignedBox3i.Empty, box3);
            Assert.Equal(Vector2i.Zero, box2.Diagonal);
            Assert.Equal(Vector3i.Zero, box3.Diagonal);

            box2.Contain(new Vector2i(5, 6));
            box3.Contain(new Vector3i(5, 6, 7));
            Assert.Equal(new AxisAlignedBox2i(new Vector2i(5, 6)), box2);
            Assert.Equal(new AxisAlignedBox3i(new Vector3i(5, 6, 7)), box3);
        }

        [Fact]
        public void IntBox_MovesOfAFilledBox_AreUnchanged()
        {
            var box2 = new AxisAlignedBox2i(1, 2, 8, 9);
            box2.Expand(2); Assert.Equal(new AxisAlignedBox2i(-1, 0, 10, 11), box2);
            box2.Contract(2); Assert.Equal(new AxisAlignedBox2i(1, 2, 8, 9), box2);
            box2.Translate(new Vector2i(3, -4)); Assert.Equal(new AxisAlignedBox2i(4, -2, 11, 5), box2);
            box2.MoveMin(new Vector2i(1, 2)); Assert.Equal(new AxisAlignedBox2i(1, 2, 8, 9), box2);
            box2.MoveMin(0, 0); Assert.Equal(new AxisAlignedBox2i(0, 0, 7, 7), box2);
            Assert.Equal(new Vector2i(7, 7), box2.Diagonal);

            var box3 = new AxisAlignedBox3i(1, 2, 3, 8, 9, 10);
            box3.Expand(2); Assert.Equal(new AxisAlignedBox3i(-1, 0, 1, 10, 11, 12), box3);
            box3.Contract(2); Assert.Equal(new AxisAlignedBox3i(1, 2, 3, 8, 9, 10), box3);
            box3.Translate(new Vector3i(3, -4, 5)); Assert.Equal(new AxisAlignedBox3i(4, -2, 8, 11, 5, 15), box3);
            box3.MoveMin(new Vector3i(1, 2, 3)); Assert.Equal(new AxisAlignedBox3i(1, 2, 3, 8, 9, 10), box3);
            box3.MoveMin(0, 0, 0); Assert.Equal(new AxisAlignedBox3i(0, 0, 0, 7, 7, 7), box3);
            Assert.Equal(new Vector3i(7, 7, 7), box3.Diagonal);
        }
    }
}
