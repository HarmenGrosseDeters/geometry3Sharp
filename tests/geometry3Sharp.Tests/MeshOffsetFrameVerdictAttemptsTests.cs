using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> the attempts of MeshOffset.Compute (#1977, MeshOffsetFrameVerdictTests): one at its own position, a repeat where the way back from a far position broke the verdict </summary>
    public class MeshOffsetFrameVerdictAttemptsTests
    {
        // Guide claim: contouring-and-offsets#mesh-offset
        [Fact]
        public void WhenNoAttemptIsFree_TheFirstAttemptsResultIsReturned()
        {
            // block 1509 needs three attempts: with two, the first attempt's result with SelfIntersectionFree false is returned
            MeshOffset Run(int attempts) => new MeshOffset(MeshOffsetMissingSurfaceTests.FarBlockWithPlate(1509), -0.25) { FallbackToFinerCell = false, CellSize = 0.125, RefineMissingSurface = false, UseParallel = false, MaxAttempts = attempts };
            MeshOffset o = Run(2), one = Run(1);
            one.Compute(); o.Compute();
            Assert.False(one.SelfIntersectionFree);
            Assert.Equal((MeshOffset.Status.LargePartMissing, MeshOffset.Status.LargePartMissing), (one.ResultStatus, o.ResultStatus));      // (the plate is not repaired here)
            Assert.NotNull(o.Result);
            Assert.False(o.SelfIntersectionFree);
            Assert.Equal(2, o.Attempts);
            Assert.True(o.Result.IsSameMesh(one.Result, true));
            Assert.True(o.Result.IsClosed());
            Assert.True(o.BandDeviation < double.PositiveInfinity);
        }

        // near enough and complete, but it crosses itself: not certified, in each choice of the repair of missing surface
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AResultThatCrossesItself_IsNotCertified(bool repair)
        {
            DMesh3 input = MeshOffsetFrameVerdictTests.FuzzerInput(300245, out double d);
            var o = new MeshOffset(Invariance.Transformed(input, Similarity.Utm), d) { FallbackToFinerCell = false, RetryAtSuggestedCell = false, RelativeCellSize = 0.5, UseParallel = false, MaxAttempts = 1,
                BandTolerance = 0.9 * Math.Abs(d), RefineMissingSurface = repair };
            Assert.True(o.Compute());
            Assert.True(o.BandDeviation <= o.BandTolerance && o.SurfaceComplete);
            Assert.False(o.SelfIntersectionFree);
            Assert.True(MeshRepairMetrics.HasSelfIntersections(o.Result) || MeshRobustRepair.HasDegenerateTriangles(o.Result));
            Assert.False(o.BandCertified);
        }

        [Theory]
        [InlineData(300236, "rotated, scale 1e-3, utm")]      // (300399 and 300521 in utm: the Slow MeshOffsetFrameVerdictTests.Seed300399_FarFrame_VerdictAndRepeat and Seed300521_FarFrame_VerdictAndRepeat)
        public void FarFrame_RepeatsTheContouring_OriginDoesNot(int seed, string frame)
        {
            Similarity s = Similarity.ByName(frame);
            // (the offsets at the origin and in the frame are the ones MeshOffsetFrameVerdictTests shares: the same calls, #1928)
            Assert.Equal(1, MeshOffsetFrameVerdictTests.AtOrigin(seed).At0.Attempts);
            MeshOffset far = MeshOffsetFrameVerdictTests.InFrame(seed, s);
            Assert.True(far.SelfIntersectionFree);
            Assert.True(far.Attempts >= 2, "attempts " + far.Attempts);      // (the first contour broke on the way back)
        }
    }
}
