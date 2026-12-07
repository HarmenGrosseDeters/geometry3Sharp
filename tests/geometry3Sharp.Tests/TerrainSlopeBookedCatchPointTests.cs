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
        // the wavy 32-gon of r 100 m on waves of 30 m (TerrainSlopeBandRepairTests.WavyOnWaves) at an offset of a few 1e9 m and rotated 31 degrees
        // about z (the same relation of the offset to the design as the rotated UTM millimetre frame of the theory there: a design 3e7 times smaller than the
        // coordinates), starting at the margin 8e-6 that its second attempt had: the first attempt of the default margin has needles of 4 ulps
        // and raises it to that, so starting there skips an attempt of 3 s. Scale-free: scale 1, plain offset
        static TerrainSlopeDesign Far(double offset)
        {
            var s = new Similarity("offset " + offset, 1, Matrix3d.AxisAngleD(Vector3d.AxisZ, 31), new Vector3d(offset, 0.9 * offset, 100));
            var d = TerrainSlopeBandRepairTests.WavyOnWaves(s, new Vector3d(0, 0, -340), n: 32, r: 100, amp: 30);
            d.SlopeMargin = 8e-6;
            return d;
        }

        // Slow: 8 to 9 s alone (ten builds of the composite: the moved points are held back one build at a time), #1928; before the fix the same
        // inputs ended in CompositeFailed after 3 s
        [Trait("Category", "Slow")]
        [Theory]
        [InlineData(5e9)]
        [InlineData(7e9)]
        public void FarFromTheOrigin_MinFeatureAQuarterOfTheCell_NoDoubleEmission(double offset)
        {
            var d = Far(offset);
            Assert.True(d.Compute(), d.Status + " " + d.Message);
            // the composite's own net took it: no attempt ended in an exception
            Assert.Empty(d.AttemptFailures);
            Assert.NotNull(d.Composite);
            Assert.True(d.Composite.CheckValidity(true, FailMode.ReturnOnly), "invalid composite");
            Assert.True(Invariance.AllFinite(d.Composite));
        }

        // a small design for the seam tests below (a wavy 20-gon near the origin, 1 s a Compute)
        static TerrainSlopeDesign Small() => TerrainSlopeBandRepairTests.WavyOnWaves(new Vector3d(0, 0, -340), n: 20, r: 50, amp: 10);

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
