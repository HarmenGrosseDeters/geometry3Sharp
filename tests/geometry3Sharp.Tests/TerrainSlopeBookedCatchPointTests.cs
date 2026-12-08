// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2335: a catch point that the composite's snap or merge moves off the terrain edge it is booked on, into the neighbouring terrain
    /// triangle (the move reaches a quarter of the 8 m cell where MinFeatureSize is 1.9 m), made two parts emit one piece, and the
    /// composite threw; the throw ended the retry loop of the margins. Now the composite builds again with the moved points at their own
    /// positions (as for overlapping parts), and an exception of an attempt's build counts as a failed attempt (AttemptFailures).
    /// </summary>
    public class TerrainSlopeBookedCatchPointTests
    {
        // the runs of TerrainSlopeFarOffsetTests (5e9 and 7e9 m: Slow, 8 to 9 s each): the composite's own net took them, no attempt ended in an exception
        // (with only the retry of the margins the run would also succeed, one attempt later, with a failure listed)
        [Trait("Category", "Slow")]
        [Theory]
        [InlineData(5e9)]
        [InlineData(7e9)]
        public void FarFromTheOrigin_NoAttemptEndedInAnException(double offset)
        {
            var (d, ok) = TerrainSlopeFarOffsetTests.Run(offset);
            Assert.True(ok, d.Status + " " + d.Message);
            Assert.Empty(d.AttemptFailures);
        }

        // a small design for the seam tests below (an 8-gon on a coarse wave terrain: h = 20 m and Tolerance = 0.017 m — one third
        // of the 60 m / 0.05 m design — so margins 1e-6, 8e-6, 6.4e-5 run and 5.12e-4 still hits "does not fit into Tolerance", #1928)
        static TerrainSlopeDesign Small()
        {
            var d = TerrainSlopeBandRepairTests.WavyOnWaves(new Vector3d(0, 0, -340), n: 8, r: 50, h: 20, amp: 2, sp: 40);
            d.Tolerance = 0.017;
            return d;
        }

        static T WithComposeThrows<T>(Func<bool> throws, Func<T> f)
        {
            SlopeComposite.ThrowOnBuildForTests = throws;
            try { return f(); } finally { SlopeComposite.ThrowOnBuildForTests = null; }
        }

        [Fact]
        public void ExceptionOfTheFirstAttempt_CountsAsFailed_AndTheNextAttemptRuns()
        {
            var plain = Small();
            Assert.True(plain.Compute(), plain.Message);
            Assert.Empty(plain.AttemptFailures);
            int calls = 0;
            var d = Small();
            bool ok = WithComposeThrows(() => ++calls == 1, () => d.Compute());
            Assert.True(ok, d.Status + " " + d.Message);
            Assert.True(calls >= 2, "calls " + calls);      // (a build of the composite runs more than once per attempt)
            Assert.Single(d.AttemptFailures);
            Assert.Contains("InvalidOperationException", d.AttemptFailures[0]);
            Assert.Contains("attempt 1", d.AttemptFailures[0]);
            Assert.Contains("thrown on request of a test", d.AttemptFailures[0]);
            // the next attempt had the raised margin: 8 times the first
            Assert.Equal(8 * plain.SlopeMargin, d.UsedSlopeMargin);
            Assert.NotNull(d.Composite);
        }

        [Fact]
        public void ExceptionInEveryAttempt_IsAnHonestFailure_WithEveryReason()
        {
            int calls = 0;
            var d = Small();
            bool ok = WithComposeThrows(() => { ++calls; return true; }, () => d.Compute());
            Assert.False(ok);
            Assert.True(d.Status == TerrainSlopeDesign.Statuses.CompositeFailed, d.Status + " " + d.Message + " | " + string.Join(" | ", d.AttemptFailures) + $" | calls {calls}");
            // margins 1e-6, 8e-6, 6.4e-5 fail by the exception; at 5.12e-4 the facets of the cone need more than Tolerance allows
            Assert.Equal(3, calls);
            Assert.Equal(3, d.AttemptFailures.Count);
            for (int i = 0; i < 3; ++i) Assert.Contains($"attempt {i + 1}", d.AttemptFailures[i]);
            foreach (string f in d.AttemptFailures) Assert.Contains("InvalidOperationException", f);
            Assert.Contains("thrown on request of a test", d.Message);
            Assert.Contains("does not fit into Tolerance", d.Message);
            // every failed attempt is in the Message, numbered over the run (review of #2343: on every path that ends without a result)
            foreach (string f in d.AttemptFailures) Assert.Contains(f, d.Message);
        }

        // the catch around the emit is narrow: an exception of triangulate() that is not the refused emit (here thrown before the pieces are
        // emitted) is not turned into a rebuild of the composite with the moved points held back: it ends the attempt (AttemptFailures, with its own
        // message, not the "overlaps one already built" of the emit) and, if every attempt has it, the run
        [Fact]
        public void ExceptionThatIsNotTheRefusedEmit_IsNotTurnedIntoARebuild()
        {
            var d = Small();
            SlopeComposite.ThrowInTriangulateForTests = () => true;
            bool ok;
            try { ok = d.Compute(); } finally { SlopeComposite.ThrowInTriangulateForTests = null; }
            Assert.False(ok);
            Assert.Equal(TerrainSlopeDesign.Statuses.CompositeFailed, d.Status);
            Assert.Equal(3, d.AttemptFailures.Count);
            foreach (string f in d.AttemptFailures) {
                Assert.Contains("thrown in triangulate on request of a test", f);
                Assert.DoesNotContain("overlaps one already built", f);
            }
            Assert.DoesNotContain("overlaps one already built", d.Message);
        }

        // reuse: the instance computes again, and the failures of the first Compute are not kept
        [Fact]
        public void Reuse_AfterAnExceptionOfAnAttempt_GivesTheSameResultAndFreshFailures()
        {
            int calls = 0;
            var d = Small();
            Assert.True(WithComposeThrows(() => ++calls == 1, () => d.Compute()), d.Message);
            var c1 = d.Composite;
            Assert.Single(d.AttemptFailures);
            calls = 0;
            Assert.True(WithComposeThrows(() => ++calls == 1, () => d.Compute()), d.Message);
            Assert.Single(d.AttemptFailures);
            Assert.Equal("", Invariance.Difference(c1, d.Composite));
            // and without a throw the failures are gone
            Assert.True(d.Compute(), d.Message);
            Assert.Empty(d.AttemptFailures);
        }
    }
}
