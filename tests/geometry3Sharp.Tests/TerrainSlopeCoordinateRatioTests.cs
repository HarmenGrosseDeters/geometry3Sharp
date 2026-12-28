// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2335 / #2344: the extent of a design over the resolution of its coordinates (CoordinateRatio) and the note in the Message of a run that
    /// needed more than one attempt or failed below the ratio 1e10 (the owner's decision 2026-12-07: no automatic local frame, the explicit
    /// LocalFrame named instead). Only the message and the new output change.
    /// </summary>
    public class TerrainSlopeCoordinateRatioTests
    {
        // a wavy 20-gon (r 50 m, waves of 10 m) at the offset (rotated 31 degrees about z): the ratio about 2.6e9 at 3e8, 2 attempts, 2.5 s
        static TerrainSlopeDesign At(double offset, Similarity frame = null)
        {
            Similarity s = frame ?? new Similarity("offset " + offset, 1, Matrix3d.AxisAngleD(Vector3d.AxisZ, 31), new Vector3d(offset, 0.9 * offset, 100));
            return TerrainSlopeBandRepairTests.WavyOnWaves(s, new Vector3d(0, 0, -340), n: 20, r: 50, amp: 10);
        }

        // the ratio is scale-free: a scaling by 2^k changes the box diagonal and the ulp by the same exact factor (no Compute: the ratio of the inputs)
        [Fact]
        public void Ratio_IsTheSameBitForBit_UnderEveryScalingBy2ToTheK()
        {
            var reference = TerrainSlopeBandRepairTests.WavyOnWaves(new Vector3d(3e8, 2.7e8, -340), n: 20, r: 50, amp: 10).ComputeCoordinateRatio();
            Assert.True(reference > 1e9 && reference < 1e10, reference.ToString());
            int exact = 0;
            foreach (Similarity s in Similarity.All().Where(f => f.IsExact)) {
                var d = TerrainSlopeBandRepairTests.WavyOnWaves(s, new Vector3d(3e8, 2.7e8, -340), n: 20, r: 50, amp: 10);
                Assert.Equal(reference, d.ComputeCoordinateRatio());
                ++exact;
            }
            Assert.True(exact >= 3, exact + " exact frames");
        }

        [Fact]
        public void Ratio_OfADesignNearTheOrigin_IsLarge_AndNoNoteIsMade()
        {
            var d = TerrainSlopeBandRepairTests.WavyOnWaves(new Vector3d(0, 0, -340), n: 20, r: 50, amp: 10);
            Assert.True(d.Compute(), d.Message);
            Assert.True(d.CoordinateRatio > 1e10, d.CoordinateRatio.ToString());
            Assert.Equal(1, d.Attempts);
            Assert.Equal("", d.Message);
        }

        // Slow: 2 attempts of 1.2 s, computed twice (reuse), 5 to 7 s alone
        [Trait("Category", "Slow")]
        [Fact]
        public void MoreThanOneAttempt_SaysSo_AndNamesLocalFrame_AndAReuseSaysTheSame()
        {
            var d = At(3e8);
            Assert.True(d.Compute(), d.Message);
            Assert.True(d.Attempts > 1, "attempts " + d.Attempts);
            Assert.True(d.CoordinateRatio < 1e10 && d.CoordinateRatio > 1e9, d.CoordinateRatio.ToString());
            Assert.Contains("extent / ulp " + d.CoordinateRatio.ToString("G3", System.Globalization.CultureInfo.InvariantCulture), d.Message);
            Assert.Contains($"{d.Attempts} attempts were needed", d.Message);
            Assert.Contains("LocalFrame = true", d.Message);
            string first = d.Message;
            var c1 = d.Composite;
            Assert.True(d.Compute(), d.Message);
            Assert.Equal(first, d.Message);
            Assert.Equal("", Invariance.Difference(c1, d.Composite));
        }

        [Fact]
        public void AFailure_BelowTheRatio_SaysSo_AndNamesLocalFrame()
        {
            // (coarser terrain and 8-gon at the same 3e8 offset, Tolerance 0.017 matching h = 20: ratio stays in (1e9, 1e10) and 3 failing attempts stop at Tolerance, #1928)
            Similarity s = new Similarity("offset 3e8", 1, Matrix3d.AxisAngleD(Vector3d.AxisZ, 31), new Vector3d(3e8, 0.9 * 3e8, 100));
            var d = TerrainSlopeBandRepairTests.WavyOnWaves(s, new Vector3d(0, 0, -340), n: 8, r: 50, h: 20, amp: 2, sp: 40);
            d.Tolerance = 0.017;
            SlopeComposite.ThrowOnBuildForTests = () => true;
            bool ok;
            try { ok = d.Compute(); } finally { SlopeComposite.ThrowOnBuildForTests = null; }
            Assert.False(ok);
            Assert.True(d.CoordinateRatio < 1e10 && d.CoordinateRatio > 1e9, d.CoordinateRatio.ToString());
            Assert.Equal(TerrainSlopeDesign.Statuses.CompositeFailed, d.Status);
            Assert.Contains("could not be certified at this resolution", d.Message);
            Assert.Contains("LocalFrame = true", d.Message);
            // (the failure's own reason stays in the Message)
            Assert.Contains("thrown on request of a test", d.Message);
        }

        // (above the ratio of the note the composite can still fail at rounding, eg "not simple after rounding": the way out is named there too)
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AFailedComposite_AboveTheRatio_NamesLocalFrame_Once(bool local)
        {
            Similarity s = new Similarity("offset 5e6", 1, Matrix3d.AxisAngleD(Vector3d.AxisZ, 31), new Vector3d(5e6, 0.9 * 5e6, 100));
            var d = TerrainSlopeBandRepairTests.WavyOnWaves(s, new Vector3d(0, 0, -340), n: 8, r: 50, h: 20, amp: 2, sp: 40);
            d.Tolerance = 0.5;
            d.LocalFrame = local;
            SlopeComposite.ThrowOnBuildForTests = () => true;
            bool ok;
            try { ok = d.Compute(); } finally { SlopeComposite.ThrowOnBuildForTests = null; }
            Assert.False(ok);
            Assert.Equal(TerrainSlopeDesign.Statuses.CompositeFailed, d.Status);
            Assert.True(d.CoordinateRatio > 1e10, d.CoordinateRatio.ToString());
            Assert.Equal(local ? 1 : 2, d.Message.Split(new[] { "LocalFrame = true" }, StringSplitOptions.None).Length);
        }

        // an explicit LocalFrame has priority: it computes in the local frame (the ratio of the local coordinates is large) and makes no note
        [Fact]
        public void ExplicitLocalFrame_MakesNoNote_AndTheRatioIsTheLocalOne()
        {
            var d = At(3e8);
            d.LocalFrame = true;
            Assert.True(d.Compute(), d.Message);
            Assert.False(d.LocalFrameFallback);
            Assert.True(d.CoordinateRatio > 1e10, d.CoordinateRatio.ToString());
            Assert.Equal("", d.Message);
        }
    }
}
