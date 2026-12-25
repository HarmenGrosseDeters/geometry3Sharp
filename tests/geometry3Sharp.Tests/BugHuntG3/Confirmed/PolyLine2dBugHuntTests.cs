using System;
using System.Collections.ObjectModel;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.Confirmed
{
    public class PolyLine2dBugHuntTests
    {
        static bool IsFinite(double v) => !double.IsNaN(v) && !double.IsInfinity(v);
        static bool IsFinite(Vector2d v) => IsFinite(v.x) && IsFinite(v.y);

        [Fact]
        public void TrimMethods_ZeroDistWithDuplicateEndpoint_ShouldNotProduceNaN()
        {
            // Affects TrimStart(0), TrimEnd(0), and Trim(0): 0/0 produces NaN while returning true.
            var pStart = new PolyLine2d(new[] { new Vector2d(0, 0), new Vector2d(0, 0), new Vector2d(10, 0) });
            bool okStart = pStart.TrimStart(0.0);

            var pEnd = new PolyLine2d(new[] { new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 0) });
            bool okEnd = pEnd.TrimEnd(0.0);

            var pBoth = new PolyLine2d(new[] { new Vector2d(0, 0), new Vector2d(0, 0), new Vector2d(10, 0) });
            bool okBoth = pBoth.Trim(0.0);

            Assert.True(okStart && okEnd && okBoth);
            Assert.True(IsFinite(pStart.Start) && IsFinite(pEnd.End) && IsFinite(pBoth.Start),
                $"Expected finite endpoints after zero-distance trim, got TrimStart={pStart.Start}, TrimEnd={pEnd.End}, Trim={pBoth.Start}.");
        }

        [Fact]
        public void TrimMethods_ExactSegmentLengthAndFullArcLength_ShouldConsumeExactSegmentAndRejectFullLength()
        {
            // Affects TrimStart, TrimEnd, and Trim: strict '<' leaves zero-length segments at exact boundaries
            // and allows a subsequent full-length trim to return true while collapsing ArcLength to 0.
            var p1 = new PolyLine2d(new[] { new Vector2d(0, 0), new Vector2d(5, 0), new Vector2d(10, 0) });
            Assert.True(p1.TrimEnd(5.0));
            bool leavesZeroSeg = p1.Segment(p1.VertexCount - 2).Length == 0.0;
            bool fullTrimReturnedTrue = p1.TrimStart(5.0);
            double collapsedLen = p1.ArcLength;

            Assert.True(!leavesZeroSeg && !fullTrimReturnedTrue && collapsedLen > 0.0,
                $"Expected TrimEnd(5) to leave no zero-length segment and TrimStart(5) on remaining length 5 to return false, but got leavesZeroSeg={leavesZeroSeg}, fullTrimReturnedTrue={fullTrimReturnedTrue}, remainingArcLength={collapsedLen}.");
        }

        [Fact]
        public void DistanceSquared_SingleVertexPolyline_ShouldReturnDistanceToVertex()
        {
            var pline = new PolyLine2d(new[] { new Vector2d(3, 4) });

            double dOnVertex = pline.DistanceSquared(new Vector2d(3, 4));
            double dAway = pline.DistanceSquared(new Vector2d(6, 8));

            Assert.Equal(0.0, dOnVertex, 12);
            Assert.Equal(25.0, dAway, 12);
        }

        [Fact]
        public void Simplify_ExistingVerticesReadOnlyView_ShouldStayInSync()
        {
            var pline = new PolyLine2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(1, 0),
                new Vector2d(2, 0),
                new Vector2d(3, 0)
            });
            ReadOnlyCollection<Vector2d> view = pline.Vertices;

            pline.Simplify(clusterTol: 0.0, lineDeviationTol: 0.01);

            Assert.Equal(2, pline.VertexCount);
            Assert.Equal(pline.VertexCount, view.Count);
        }

        [Fact]
        public void Simplify_RespectsSimplifyStraightLinesFalse()
        {
            var pline = new PolyLine2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(1, 0),
                new Vector2d(2, 0),
                new Vector2d(3, 0)
            });

            pline.Simplify(clusterTol: 0.0, lineDeviationTol: 0.01, bSimplifyStraightLines: false);

            Assert.Equal(4, pline.VertexCount);
        }

        [Fact]
        public void AppendVertices_Self_ShouldSucceedOrLeaveStateUnchanged()
        {
            var pline = new PolyLine2d(new[] { new Vector2d(0, 0), new Vector2d(1, 0) });
            int tsBefore = pline.Timestamp;

            bool threw = false;
            try
            {
                pline.AppendVertices(pline);
            }
            catch (InvalidOperationException)
            {
                threw = true;
            }

            if (threw)
            {
                Assert.True(pline.VertexCount == 2 && pline.Timestamp == tsBefore,
                    $"AppendVertices(self) threw after partially mutating state: VertexCount={pline.VertexCount} (expected 2), Timestamp={pline.Timestamp} (before={tsBefore}).");
            }
            else
            {
                Assert.Equal(4, pline.VertexCount);
                Assert.True(pline.Timestamp > tsBefore);
            }
        }

        [Fact]
        public void PolyLine2DCurve_ParamLength_EmptyPolyline_ShouldBeNonNegative()
        {
            var curve = new PolyLine2DCurve { Polyline = new PolyLine2d() };

            Assert.True(curve.ParamLength >= 0.0,
                $"Expected non-negative ParamLength for empty polyline, got {curve.ParamLength}.");
        }
    }
}
