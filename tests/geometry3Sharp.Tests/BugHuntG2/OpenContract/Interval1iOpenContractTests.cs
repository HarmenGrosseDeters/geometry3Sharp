using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG2.OpenContract
{
    public class Interval1iOpenContractTests
    {
        [Fact]
        public void LengthSquared_RealisticInterval_DoesNotWrapToNonPositive()
        {
            // Realistic interval sizes (50,000 and 65,536, well below 1e6) overflow 32-bit int squaring:
            // [0, 50_000].LengthSquared wraps to -1_794_967_296 and [0, 65_536].LengthSquared wraps to 0.
            // Exact answer exceeds int.MaxValue; contract does not specify saturate vs OverflowException,
            // but silently returning 0 or negative is wrong.
            int sq65k = new Interval1i(0, 65536).LengthSquared;
            int sq50k = new Interval1i(0, 50000).LengthSquared;

            Assert.True(sq65k > 0, $"[0, 65536].LengthSquared must be > 0, got {sq65k}.");
            Assert.True(sq50k > 0, $"[0, 50000].LengthSquared must be > 0, got {sq50k}.");
        }

        [Fact]
        public void SquaredDist_RealisticDisjointIntervals_DoesNotWrapToNonPositive()
        {
            // Realistic disjoint intervals 65,536 and 50,000 apart wrap SquaredDist to 0 (false overlap)
            // and -1_794_967_296 (negative) instead of saturating to int.MaxValue or throwing.
            int sq65k = new Interval1i(0, 0).SquaredDist(new Interval1i(65536, 65536));
            int sq50k = new Interval1i(0, 0).SquaredDist(new Interval1i(50000, 50000));

            Assert.True(sq65k > 0, $"SquaredDist([0,0], [65536,65536]) must be > 0, got {sq65k}.");
            Assert.True(sq50k > 0, $"SquaredDist([0,0], [50000,50000]) must be > 0, got {sq50k}.");
        }

        [Fact]
        public void EmptyRange_Contain_DoesNotIncludePhantomZero()
        {
            // Range(0) returns [0, -1], an empty interval (0 elements, Contains(0) == false).
            // Calling Contain(5) leaves a == 0, producing [0, 5] and silently including 0..4.
            Interval1i iv = Interval1i.Range(0);
            Assert.False(iv.Contains(0));

            iv.Contain(5);
            Assert.Equal(5, iv.a);
            Assert.Equal(5, iv.b);
        }

        [Fact]
        public void EmptyRange_LengthSquared_IsZero()
        {
            // Range(0) is [0, -1] (0 elements). LengthSquared returns (0 - (-1))^2 = 1, matching [0, 1].
            int lenSq = Interval1i.Range(0).LengthSquared;
            Assert.Equal(0, lenSq);
        }

        [Fact]
        public void Dist_ToEmptyRange_IsNotZero()
        {
            // Range(5, 0) is [5, 4] (0 elements). Dist from [0, 10] returns 0 as if they overlapped.
            int d = new Interval1i(0, 10).Dist(Interval1i.Range(5, 0));
            Assert.True(d > 0, $"Dist([0,10], Range(5,0)) must not falsely report 0 overlap distance, got {d}.");
        }

        [Fact]
        public void SquaredDist_ToEmptyRange_IsNotZero()
        {
            // Range(5, 0) is [5, 4] (0 elements). SquaredDist from [0, 10] returns 0 as if they overlapped.
            int sq = new Interval1i(0, 10).SquaredDist(Interval1i.Range(5, 0));
            Assert.True(sq > 0, $"SquaredDist([0,10], Range(5,0)) must not falsely report 0 overlap distance, got {sq}.");
        }

        [Fact]
        public void Infinite_Length_IsPositive()
        {
            // Built-in constant Interval1i.Infinite is [-int.MaxValue, int.MaxValue].
            // b - a wraps around to -2 (negative length). Twin Interval1d.Infinite.Length is +Infinity.
            int len = Interval1i.Infinite.Length;
            Assert.True(len > 0, $"Interval1i.Infinite.Length must be > 0, got {len}.");
        }

        [Fact]
        public void Infinite_LengthSquared_IsLargerThanSmallInterval()
        {
            // Built-in constant Interval1i.Infinite wraps (a - b)^2 to 4 (smaller than [0, 3].LengthSquared == 9).
            int lenSq = Interval1i.Infinite.LengthSquared;
            Assert.True(lenSq > new Interval1i(0, 1000).LengthSquared,
                $"Interval1i.Infinite.LengthSquared must exceed [0, 1000].LengthSquared, got {lenSq}.");
        }

        [Fact]
        public void Infinite_PlusOffset_DoesNotBecomeEmpty()
        {
            // Built-in constant Interval1i.Infinite + 1 wraps b to int.MinValue, becoming empty (a > b).
            // Twin Interval1d.Infinite + 1 stays unbounded and contains 0.
            Interval1i shifted = Interval1i.Infinite + 1;
            Assert.True(shifted.a <= shifted.b, $"Infinite + 1 must not become empty, got [{shifted.a},{shifted.b}].");
            Assert.True(shifted.Contains(0));
        }

        [Fact]
        public void Infinite_MinusOffset_DoesNotBecomeEmpty()
        {
            // Built-in constant Interval1i.Infinite - 2 wraps a to int.MaxValue, becoming empty (a > b).
            // Twin Interval1d.Infinite - 2 stays unbounded and contains 0.
            Interval1i shifted = Interval1i.Infinite - 2;
            Assert.True(shifted.a <= shifted.b, $"Infinite - 2 must not become empty, got [{shifted.a},{shifted.b}].");
            Assert.True(shifted.Contains(0));
        }

        [Fact]
        public void Infinite_MultiplyByTwo_DoesNotBecomeEmpty()
        {
            // Built-in constant Interval1i.Infinite * 2 wraps to [2, -2], becoming empty (a > b).
            // Twin Interval1d.Infinite * 2 stays unbounded and contains 0.
            Interval1i scaled = Interval1i.Infinite * 2;
            Assert.True(scaled.a <= scaled.b, $"Infinite * 2 must not become empty, got [{scaled.a},{scaled.b}].");
            Assert.True(scaled.Contains(0));
        }
    }
}
