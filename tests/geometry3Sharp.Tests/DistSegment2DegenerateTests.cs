using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, invariance, reuse, and mutant-killing tests for R49 (DistSegment2Segment2 on zero-length segments).
    /// </summary>
    public class DistSegment2DegenerateTests
    {
        [Fact]
        public void BothZeroLengthSegments_ReturnsExactPointToPointDistanceAndClosestPoints()
        {
            var s0 = new Segment2d(Vector2d.Zero, Vector2d.Zero);
            var s1 = new Segment2d(new Vector2d(3, 4), new Vector2d(3, 4));
            var q = new DistSegment2Segment2(s0, s1).Compute();

            Assert.Equal(25.0, q.DistanceSquared);
            Assert.Equal(5.0, q.Get());
            Assert.Equal(Vector2d.Zero, q.Segment1Closest);
            Assert.Equal(new Vector2d(3, 4), q.Segment2Closest);
            Assert.Equal(0.0, q.Segment1Parameter);
            Assert.Equal(0.0, q.Segment2Parameter);

            // Parallel unit-direction zero-extent segments (used to divide 0 / e0pe1 = NaN).
            var p0 = new Segment2d(new Vector2d(0, 0), Vector2d.AxisX, 0.0);
            var p1 = new Segment2d(new Vector2d(1, 0), Vector2d.AxisX, 0.0);
            var qp = new DistSegment2Segment2(p0, p1).Compute();
            Assert.Equal(1.0, qp.DistanceSquared);
            Assert.Equal(1.0, qp.Get());
            Assert.Equal(new Vector2d(0, 0), qp.Segment1Closest);
            Assert.Equal(new Vector2d(1, 0), qp.Segment2Closest);

            // Coincident zero-length segments give distance 0.
            var qSame = new DistSegment2Segment2(s0, s0).Compute();
            Assert.Equal(0.0, qSame.DistanceSquared);
            Assert.Equal(Vector2d.Zero, qSame.Segment1Closest);
            Assert.Equal(Vector2d.Zero, qSame.Segment2Closest);
        }

        [Fact]
        public void OneZeroLengthSegment_BothOrders_ReturnsExactPointToSegmentDistance()
        {
            var pt = new Segment2d(new Vector2d(1, 2), new Vector2d(1, 2));
            var seg = new Segment2d(new Vector2d(0, 0), new Vector2d(4, 0));

            // deg0 only
            var q0 = new DistSegment2Segment2(pt, seg).Compute();
            Assert.Equal(4.0, q0.DistanceSquared, 12);
            Assert.Equal(2.0, q0.Get(), 12);
            Assert.Equal(new Vector2d(1, 2), q0.Segment1Closest);
            Assert.Equal(new Vector2d(1, 0), q0.Segment2Closest);
            Assert.Equal(0.0, q0.Segment1Parameter);
            Assert.Equal(-1.0, q0.Segment2Parameter, 12);

            // deg1 only
            var q1 = new DistSegment2Segment2(seg, pt).Compute();
            Assert.Equal(4.0, q1.DistanceSquared, 12);
            Assert.Equal(2.0, q1.Get(), 12);
            Assert.Equal(new Vector2d(1, 0), q1.Segment1Closest);
            Assert.Equal(new Vector2d(1, 2), q1.Segment2Closest);
            Assert.Equal(-1.0, q1.Segment1Parameter, 12);
            Assert.Equal(0.0, q1.Segment2Parameter);

            // Zero-direction with positive extent (degenerate segment) in both Segment1 and Segment2 slots.
            var zeroDir = new Segment2d(new Vector2d(0, 3), Vector2d.Zero, 2.0);
            var qzd0 = new DistSegment2Segment2(zeroDir, seg).Compute();
            Assert.Equal(9.0, qzd0.DistanceSquared, 12);
            Assert.Equal(new Vector2d(0, 3), qzd0.Segment1Closest);
            Assert.Equal(new Vector2d(0, 0), qzd0.Segment2Closest);

            var qzd1 = new DistSegment2Segment2(seg, zeroDir).Compute();
            Assert.Equal(9.0, qzd1.DistanceSquared, 12);
            Assert.Equal(new Vector2d(0, 0), qzd1.Segment1Closest);
            Assert.Equal(new Vector2d(0, 3), qzd1.Segment2Closest);
        }

        [Fact]
        public void Reuse_RepeatedComputeAndPropertyUpdates_GiveConsistentResults()
        {
            // Start with non-degenerate segments whose closest parameters are non-zero, then reuse with zero-length
            // segments in each slot (kills omitting Segment1Parameter = 0 or Segment2Parameter = 0 resets).
            var nonDeg1 = new Segment2d(new Vector2d(0, 0), new Vector2d(4, 0));
            var nonDeg2 = new Segment2d(new Vector2d(3, 1), new Vector2d(3, 5));
            var q = new DistSegment2Segment2(nonDeg1, nonDeg2).Compute();
            Assert.NotEqual(0.0, q.Segment1Parameter);
            Assert.NotEqual(0.0, q.Segment2Parameter);

            q.Segment1 = new Segment2d(Vector2d.Zero, Vector2d.Zero);
            q.Compute();
            Assert.Equal(0.0, q.Segment1Parameter);
            Assert.Equal(10.0, q.DistanceSquared, 12);

            q.Segment1 = nonDeg1;
            q.Segment2 = nonDeg2;
            q.Compute();
            Assert.NotEqual(0.0, q.Segment2Parameter);
            q.Segment2 = new Segment2d(new Vector2d(1, 2), new Vector2d(1, 2));
            q.Compute();
            Assert.Equal(0.0, q.Segment2Parameter);
            Assert.Equal(4.0, q.DistanceSquared, 12);

            q.Segment1 = nonDeg1;
            q.Segment2 = nonDeg2;
            q.Compute();
            q.Segment1 = new Segment2d(Vector2d.Zero, Vector2d.Zero);
            q.Segment2 = new Segment2d(Vector2d.AxisX, Vector2d.AxisX);
            q.Compute();
            Assert.Equal(0.0, q.Segment1Parameter);
            Assert.Equal(0.0, q.Segment2Parameter);
            Assert.Equal(1.0, q.DistanceSquared);
            q.Compute();
            Assert.Equal(1.0, q.DistanceSquared);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void AllSimilarities2D_ZeroLengthPairsAndPointSegment_ScaleAndBitExactOnPowerOfTwo(string name)
        {
            Similarity s = Similarity.ByName(name);
            var refPtPt = new DistSegment2Segment2(
                new Segment2d(new Vector2d(0, 0), new Vector2d(0, 0)),
                new Segment2d(new Vector2d(3, 4), new Vector2d(3, 4))).Compute();
            var movedPtPt = new DistSegment2Segment2(
                new Segment2d(s.Apply2d(new Vector2d(0, 0)), s.Apply2d(new Vector2d(0, 0))),
                new Segment2d(s.Apply2d(new Vector2d(3, 4)), s.Apply2d(new Vector2d(3, 4)))).Compute();

            var refPtSeg = new DistSegment2Segment2(
                new Segment2d(new Vector2d(1, 2), new Vector2d(1, 2)),
                new Segment2d(new Vector2d(0, 0), new Vector2d(4, 0))).Compute();
            var movedPtSeg = new DistSegment2Segment2(
                new Segment2d(s.Apply2d(new Vector2d(1, 2)), s.Apply2d(new Vector2d(1, 2))),
                new Segment2d(s.Apply2d(new Vector2d(0, 0)), s.Apply2d(new Vector2d(4, 0)))).Compute();

            if (s.IsExact) {
                Assert.Equal(refPtPt.DistanceSquared * s.Scale * s.Scale, movedPtPt.DistanceSquared);
                Assert.Equal(s.Apply2d(refPtPt.Segment1Closest), movedPtPt.Segment1Closest);
                Assert.Equal(s.Apply2d(refPtPt.Segment2Closest), movedPtPt.Segment2Closest);

                Assert.Equal(refPtSeg.DistanceSquared * s.Scale * s.Scale, movedPtSeg.DistanceSquared);
                Assert.Equal(s.Apply2d(refPtSeg.Segment1Closest), movedPtSeg.Segment1Closest);
                Assert.Equal(s.Apply2d(refPtSeg.Segment2Closest), movedPtSeg.Segment2Closest);
            } else {
                double tol = 1e-8 * s.Scale + 32 * s.Scale * s.Resolution(5);
                Assert.True(Math.Abs(movedPtPt.Get() - refPtPt.Get() * s.Scale) <= tol, $"{name} pt-pt");
                Assert.True(Math.Abs(movedPtSeg.Get() - refPtSeg.Get() * s.Scale) <= tol, $"{name} pt-seg");
            }
        }
    }
}
