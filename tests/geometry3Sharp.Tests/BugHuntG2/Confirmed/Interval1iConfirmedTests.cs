using System.Globalization;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG2.Confirmed
{
    public class Interval1iConfirmedTests
    {
        [Fact]
        public void Empty_Length_IsNotPositive()
        {
            // Empty is (-inf, +inf) inverted: (int.MaxValue, -int.MaxValue).
            // b - a wraps around in 32-bit int to +2, reporting a positive length for an empty interval.
            // Twin Interval1d.Empty.Length is -Infinity (< 0).
            int len = Interval1i.Empty.Length;
            Assert.True(len <= 0, $"Interval1i.Empty.Length must not be positive, got {len}.");
        }

        [Fact]
        public void Empty_LengthSquared_IsZero()
        {
            // Empty has no elements; (a - b) * (a - b) wraps (-2) * (-2) = 4, matching [0, 2].
            int lenSq = Interval1i.Empty.LengthSquared;
            Assert.Equal(0, lenSq);
        }

        [Fact]
        public void Empty_Overlaps_Infinite_IsFalse()
        {
            // Empty contains no integers, so it cannot overlap Infinite (or any interval).
            Assert.False(Interval1i.Empty.Overlaps(Interval1i.Infinite));
            Assert.False(Interval1i.Infinite.Overlaps(Interval1i.Empty));
        }

        [Fact]
        public void Overlaps_EmptyRange_IsFalse()
        {
            // Range(5, 0) constructs [5, 4], which has 0 elements (Contains is false for all ints,
            // GetEnumerator yields 0 items). It shares no integer with [0, 10].
            Interval1i span = new Interval1i(0, 10);
            Interval1i emptyRange = Interval1i.Range(5, 0);

            int enumerated = 0;
            foreach (int x in emptyRange)
                enumerated++;
            Assert.Equal(0, enumerated);

            Assert.False(span.Overlaps(emptyRange));
            Assert.False(emptyRange.Overlaps(span));
        }

        [Fact]
        public void Empty_Dist_IsNonNegativeAndSymmetric()
        {
            // Distance must be non-negative and symmetric.
            // Twin Interval1d.Empty.Dist(new Interval1d(1, 10)) is +double.MaxValue symmetrically,
            // and Interval1i.Empty.Dist(new Interval1i(0, 10)) is int.MaxValue,
            // while Empty.Dist([1, 10]) wraps 1 - (-int.MaxValue) to int.MinValue (-2147483648).
            Interval1i iv = new Interval1i(1, 10);
            int d1 = Interval1i.Empty.Dist(iv);
            int d2 = iv.Dist(Interval1i.Empty);

            Assert.True(d1 >= 0, $"Empty.Dist([1,10]) must be non-negative, got {d1}.");
            Assert.True(d2 >= 0, $"[1,10].Dist(Empty) must be non-negative, got {d2}.");
            Assert.Equal(d1, d2);
        }

        [Fact]
        public void Empty_SquaredDist_IsPositiveAndSymmetric()
        {
            // Empty does not overlap [1, 2], so SquaredDist must not wrap to 0 (false overlap),
            // and SquaredDist between Empty and [10, 20] must be symmetric (not 81 vs 441).
            int sq12 = Interval1i.Empty.SquaredDist(new Interval1i(1, 2));
            Assert.True(sq12 > 0, $"Empty.SquaredDist([1,2]) must be > 0, got {sq12}.");

            Interval1i iv = new Interval1i(10, 20);
            int sqA = Interval1i.Empty.SquaredDist(iv);
            int sqB = iv.SquaredDist(Interval1i.Empty);
            Assert.Equal(sqA, sqB);
        }

        [Fact]
        public void Empty_PlusOffset_RemainsEmpty()
        {
            // Translating the empty set by +1 must remain empty (twin Interval1d.Empty + 1 stays empty).
            // Unchecked int.MaxValue + 1 wraps to int.MinValue, turning Empty into [-2147483648, -2147483646].
            Interval1i shifted = Interval1i.Empty + 1;

            int count = 0;
            foreach (int x in shifted)
                count++;
            Assert.Equal(0, count);
            Assert.True(shifted.a > shifted.b, $"Empty + 1 must remain empty, got [{shifted.a},{shifted.b}].");
        }

        [Fact]
        public void Empty_MinusOffset_RemainsEmpty()
        {
            // Translating the empty set by -2 must remain empty (twin Interval1d.Empty - 2 stays empty).
            // Unchecked -int.MaxValue - 2 wraps to int.MaxValue, turning Empty into [2147483645, 2147483647].
            Interval1i shifted = Interval1i.Empty - 2;

            int count = 0;
            foreach (int x in shifted)
                count++;
            Assert.Equal(0, count);
            Assert.True(shifted.a > shifted.b, $"Empty - 2 must remain empty, got [{shifted.a},{shifted.b}].");
        }

        [Fact]
        public void Empty_MultiplyByTwo_RemainsEmpty()
        {
            // Scaling the empty set by 2 or -2 must remain empty (twin Interval1d.Empty * 2 stays empty).
            // Unchecked multiplication wraps int.MaxValue * 2 to -2 and -int.MaxValue * 2 to +2 -> [-2, 2].
            Interval1i scaledPos = Interval1i.Empty * 2;
            Interval1i scaledNeg = Interval1i.Empty * -2;

            Assert.False(scaledPos.Contains(0));
            Assert.True(scaledPos.a > scaledPos.b, $"Empty * 2 must remain empty, got [{scaledPos.a},{scaledPos.b}].");
            Assert.False(scaledNeg.Contains(0));
            Assert.True(scaledNeg.a > scaledNeg.b, $"Empty * -2 must remain empty, got [{scaledNeg.a},{scaledNeg.b}].");
        }

        [Fact]
        public void Empty_MultiplyByZero_RemainsEmpty()
        {
            // Scaling the empty set by 0 yields the empty set, not the singleton [0, 0].
            Interval1i scaled = Interval1i.Empty * 0;

            Assert.False(scaled.Contains(0));
            Assert.True(scaled.a > scaled.b, $"Empty * 0 must remain empty, got [{scaled.a},{scaled.b}].");
        }

        [Fact]
        public void ToString_IsCultureInvariant()
        {
            // Twin Interval1d.ToString uses CultureInfo.InvariantCulture (ASCII '-').
            // Interval1i.ToString omits CultureInfo.InvariantCulture and emits Unicode U+2212 under sv-SE on ICU.
            CultureInfo prev = CultureInfo.CurrentCulture;
            try {
                CultureInfo.CurrentCulture = CultureInfo.GetCultureInfo("sv-SE");
                string text = new Interval1i(-5, 10).ToString();
                Assert.Equal("[-5,10]", text);
            } finally {
                CultureInfo.CurrentCulture = prev;
            }
        }
    }
}
