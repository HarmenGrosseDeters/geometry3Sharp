using System;
using System.Collections.ObjectModel;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.Confirmed
{
    public class PolyLine2dBugHuntTests
    {
        static bool IsFinite(double v)
        {
            return !double.IsNaN(v) && !double.IsInfinity(v);
        }

        static bool IsFinite(Vector2d v)
        {
            return IsFinite(v.x) && IsFinite(v.y);
        }

        [Fact]
        public void TrimStart_ZeroDistWithDuplicateStartVertex_ShouldNotProduceNaN()
        {
            var pline = new PolyLine2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(0, 0),
                new Vector2d(10, 0)
            });

            bool ok = pline.TrimStart(0.0);

            Assert.True(ok, "Expected TrimStart(0) on polyline with ArcLength=10 to succeed.");
            Assert.True(IsFinite(pline[0]),
                $"Expected finite start vertex (0,0) after TrimStart(0), got ({pline[0].x}, {pline[0].y}).");
            Assert.Equal(10.0, pline.ArcLength, 12);
        }

        [Fact]
        public void TrimEnd_ZeroDistWithDuplicateEndVertex_ShouldNotProduceNaN()
        {
            var pline = new PolyLine2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(10, 0),
                new Vector2d(10, 0)
            });

            bool ok = pline.TrimEnd(0.0);

            Assert.True(ok, "Expected TrimEnd(0) on polyline with ArcLength=10 to succeed.");
            Assert.True(IsFinite(pline.End),
                $"Expected finite end vertex (10,0) after TrimEnd(0), got ({pline.End.x}, {pline.End.y}).");
            Assert.Equal(10.0, pline.ArcLength, 12);
        }

        [Fact]
        public void Trim_ZeroDistWithDuplicateEndpoint_ShouldNotProduceNaN()
        {
            var pline = new PolyLine2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(0, 0),
                new Vector2d(10, 0)
            });

            bool ok = pline.Trim(0.0);

            Assert.True(ok, "Expected Trim(0) on polyline with ArcLength=10 to succeed.");
            Assert.True(IsFinite(pline.Start),
                $"Expected finite start vertex (0,0) after Trim(0), got ({pline.Start.x}, {pline.Start.y}).");
            Assert.Equal(10.0, pline.ArcLength, 12);
        }

        [Fact]
        public void TrimStart_DistEqualsArcLengthWithTrailingZeroSegment_ShouldReturnFalse()
        {
            var pline = new PolyLine2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(5, 0),
                new Vector2d(5, 0)
            });
            double origLen = pline.ArcLength; // 5.0

            bool ok = pline.TrimStart(origLen);

            Assert.False(ok,
                $"Expected TrimStart(ArcLength={origLen}) to return false, but returned true with resulting ArcLength={pline.ArcLength}.");
            Assert.Equal(origLen, pline.ArcLength, 12);
        }

        [Fact]
        public void TrimEnd_DistEqualsArcLengthWithLeadingZeroSegment_ShouldReturnFalse()
        {
            var pline = new PolyLine2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(0, 0),
                new Vector2d(5, 0)
            });
            double origLen = pline.ArcLength; // 5.0

            bool ok = pline.TrimEnd(origLen);

            Assert.False(ok,
                $"Expected TrimEnd(ArcLength={origLen}) to return false, but returned true with resulting ArcLength={pline.ArcLength}.");
            Assert.Equal(origLen, pline.ArcLength, 12);
        }

        [Fact]
        public void TrimStart_ExactFirstSegmentLength_ShouldNotLeaveZeroLengthSegment()
        {
            var pline = new PolyLine2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(5, 0),
                new Vector2d(10, 0)
            });

            bool ok = pline.TrimStart(5.0);

            Assert.True(ok);
            Assert.True(pline.Segment(0).Length > 0.0,
                $"Expected first segment after TrimStart(5) to have positive length 5, got length={pline.Segment(0).Length} (VertexCount={pline.VertexCount}).");
            Assert.Equal(2, pline.VertexCount);
        }

        [Fact]
        public void TrimEnd_ExactLastSegmentLength_ShouldNotLeaveZeroLengthSegment()
        {
            var pline = new PolyLine2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(5, 0),
                new Vector2d(10, 0)
            });

            bool ok = pline.TrimEnd(5.0);

            Assert.True(ok);
            int lastSeg = pline.VertexCount - 2;
            Assert.True(pline.Segment(lastSeg).Length > 0.0,
                $"Expected last segment after TrimEnd(5) to have positive length 5, got length={pline.Segment(lastSeg).Length} (VertexCount={pline.VertexCount}).");
            Assert.Equal(2, pline.VertexCount);
        }

        [Fact]
        public void Trim_ExactSegmentBoundary_ShouldNotLeaveZeroLengthEndSegments()
        {
            var pline = new PolyLine2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(1, 0),
                new Vector2d(2, 0),
                new Vector2d(3, 0)
            });

            bool ok = pline.Trim(1.0);

            Assert.True(ok);
            Assert.Equal(2, pline.VertexCount);
            Assert.True(pline.Segment(0).Length > 0.0,
                $"Expected remaining segment length 1, got {pline.Segment(0).Length}.");
        }

        [Fact]
        public void TrimStart_EmptyOrSingleVertexPolyline_ShouldReturnFalse()
        {
            var empty = new PolyLine2d();
            Assert.False(empty.TrimStart(1.0), "Expected TrimStart on empty polyline to return false.");

            var single = new PolyLine2d(new[] { new Vector2d(1, 2) });
            Assert.False(single.TrimStart(1.0), "Expected TrimStart on 1-vertex polyline to return false.");
        }

        [Fact]
        public void TrimEnd_EmptyOrSingleVertexPolyline_ShouldReturnFalse()
        {
            var empty = new PolyLine2d();
            Assert.False(empty.TrimEnd(1.0), "Expected TrimEnd on empty polyline to return false.");

            var single = new PolyLine2d(new[] { new Vector2d(1, 2) });
            Assert.False(single.TrimEnd(1.0), "Expected TrimEnd on 1-vertex polyline to return false.");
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
        public void Simplify_EmptyPolyline_ShouldNotThrow()
        {
            var empty = new PolyLine2d();

            empty.Simplify();

            Assert.Equal(0, empty.VertexCount);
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
        public void Ctor_EmptyPolygonWithDuplicateFirstLast_ShouldCreateEmptyPolyline()
        {
            var emptyPoly = new Polygon2d();

            var pline = new PolyLine2d(emptyPoly, bDuplicateFirstLast: true);

            Assert.Equal(0, pline.VertexCount);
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
