using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.OpenContract
{
    public class Polygon2dOpenContractTests
    {
        [Fact]
        public void S04_ContainsPolygon_WithEmptyArgument_ReturnsFalse()
        {
            Polygon2d emptyA = new Polygon2d();
            Polygon2d emptyB = new Polygon2d();

            // Two empty polygons have no interior; emptyA.Contains(emptyB) returns true vacuously.
            Assert.False(
                emptyA.Contains(emptyB),
                "Expected empty.Contains(empty) to be false, but got true.");
        }

        [Fact]
        public void S07_Simplify_WhenDpKeepsTwoVertices_AddsOnlyOneVertexNotTwo()
        {
            // 5-vertex narrow CCW polygon: v0=(0,0) and v2=(10,0) are kept by DP (distance 10 > 0.01),
            // while v1, v3, v4 deviate by only 0.001 <= 0.01.
            // In the nv == 2 fallback, the loop ignores its index and lacks break, marking both mk[1] and mk[k-2].
            Polygon2d poly = new Polygon2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(5, -0.001),
                new Vector2d(10, 0),
                new Vector2d(7, 0.001),
                new Vector2d(3, 0.001)
            });

            poly.Simplify(clusterTol: 0.0001, lineDeviationTol: 0.01);

            Assert.True(
                poly.VertexCount == 3,
                $"Expected Simplify to keep 3 vertices when DP marks 2 vertices, but got {poly.VertexCount} vertices.");
        }

        [Fact]
        public void S09_Simplify_RemovesCollinearStartVertex()
        {
            // v[0] = (5, 0) lies strictly on the straight bottom edge from (0, 0) to (10, 0).
            Polygon2d poly = new Polygon2d(new[]
            {
                new Vector2d(5, 0),
                new Vector2d(10, 0),
                new Vector2d(10, 10),
                new Vector2d(0, 10),
                new Vector2d(0, 0)
            });

            poly.Simplify(clusterTol: 0.0001, lineDeviationTol: 0.01);

            Assert.True(
                poly.VertexCount == 4,
                $"Expected collinear start vertex (5, 0) to be simplified away (4 vertices), but got {poly.VertexCount} vertices.");
        }

        [Fact]
        public void S13_Chamfer_AdjacentCornersAtHalfEdgeClamp_DoesNotEmitDuplicateVertices()
        {
            Polygon2d unitSquare = new Polygon2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(1, 0),
                new Vector2d(1, 1),
                new Vector2d(0, 1)
            });

            // Every 90-degree corner is chamfered with chamfer_dist = 0.6, clamped to 0.5 * edgeLen = 0.5.
            unitSquare.Chamfer(chamfer_dist: 0.6, minConvexAngleDeg: 100, minConcaveAngleDeg: 100);

            int duplicateCount = 0;
            for (int i = 0; i < unitSquare.VertexCount; ++i)
            {
                Vector2d a = unitSquare[i];
                Vector2d b = unitSquare[(i + 1) % unitSquare.VertexCount];
                if (a.Distance(b) < 1e-12)
                    duplicateCount++;
            }

            Assert.True(
                duplicateCount == 0,
                $"Expected no duplicate consecutive vertices after Chamfer, but got {duplicateCount} zero-length edges out of {unitSquare.VertexCount} vertices.");
        }

        [Fact]
        public void S15_OpeningAngleDeg_WithRepeatedAdjacentVertex_DoesNotSilentlyReturn90Degrees()
        {
            // Collinear straight edge (0,0) -> (5,0) -> (5,0) -> (10,0) along bottom of square.
            // True geometric angle at (5,0) is 180 degrees, NOT 90 degrees.
            Polygon2d poly = new Polygon2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(5, 0),
                new Vector2d(5, 0),
                new Vector2d(10, 0),
                new Vector2d(10, 10),
                new Vector2d(0, 10)
            });

            double angle = poly.OpeningAngleDeg(1);
            Assert.True(
                Math.Abs(angle - 90.0) > 1.0,
                $"Expected OpeningAngleDeg at a repeated vertex on a 180-degree straight edge not to silently report 90 degrees, but got {angle}.");
        }

        [Fact]
        public void S17_AverageEdgeLength_OnEmptyPolygon_ReturnsZeroWithoutThrowing()
        {
            Polygon2d empty = new Polygon2d();

            double avg = empty.AverageEdgeLength;
            Assert.Equal(0.0, avg, 12);
        }

        [Fact]
        public void S21_Chamfer_OnEmptyPolygon_IsNoOpWithoutThrowing()
        {
            Polygon2d empty = new Polygon2d();

            empty.Chamfer(1.0);
            Assert.Equal(0, empty.VertexCount);
        }

        [Fact]
        public void S22_MinimalBoundingBox_OnEmptyPolygon_DoesNotThrowArgumentOutOfRange()
        {
            Polygon2d empty = new Polygon2d();

            Box2d box = empty.MinimalBoundingBox(1e-6);
            Assert.Equal(0.0, box.Area, 12);
        }

        [Fact]
        public void S23_VerticesReadOnlyView_StaysSynchronizedAfterSimplifyAndChamfer()
        {
            Polygon2d poly = new Polygon2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(5, 0),
                new Vector2d(10, 0),
                new Vector2d(10, 10),
                new Vector2d(0, 10)
            });

            ReadOnlyCollection<Vector2d> view = poly.Vertices;
            poly.Simplify(0.0001, 0.01);

            Assert.True(
                view.Count == poly.VertexCount,
                $"Expected previously obtained Vertices view to reflect Simplify (Count={poly.VertexCount}), but view.Count stayed {view.Count}.");
        }

        [Fact]
        public void S25_Polygon2DCurve_Reverse_PreservesClosedParametricReversalIdentity()
        {
            Polygon2d rect = new Polygon2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(2, 0),
                new Vector2d(2, 1),
                new Vector2d(0, 1)
            });

            Polygon2DCurve forward = new Polygon2DCurve { Polygon = rect.Duplicate() };
            Polygon2DCurve reversed = (Polygon2DCurve)forward.Clone();
            reversed.Reverse();

            // Unlike Circle2d, Ellipse2d, and closed ParametricCurveSequence2, Polygon2DCurve.Reverse()
            // shifts SampleT(0) from v[0] to v[N-1], breaking reversed.SampleT(t) == forward.SampleT(ParamLength - t).
            double t = 0.5;
            Vector2d expected = forward.SampleT(forward.ParamLength - t);
            Vector2d actual = reversed.SampleT(t);
            Assert.True(
                actual.Distance(expected) < 1e-12,
                $"Expected reversed.SampleT({t}) == forward.SampleT({forward.ParamLength - t}) = {expected}, but got {actual}.");
        }

        [Fact]
        public void S26_Polygon2DCurve_TangentT_OnZeroLengthEdge_ReturnsUnitVector()
        {
            Polygon2d poly = new Polygon2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(0, 0),
                new Vector2d(1, 0),
                new Vector2d(1, 1),
                new Vector2d(0, 1)
            });

            Polygon2DCurve curve = new Polygon2DCurve { Polygon = poly };
            Vector2d tangent = curve.TangentT(0.5);

            Assert.True(
                Math.Abs(tangent.Length - 1.0) < 1e-9,
                $"IParametricCurve2d.TangentT promises a normalized vector, but got {tangent} with Length={tangent.Length}.");
        }

        [Fact]
        public void S27_FindIntersections_ConsistentWithIntersects_OnZeroLengthSegmentContact()
        {
            Polygon2d square = new Polygon2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(2, 0),
                new Vector2d(2, 2),
                new Vector2d(0, 2)
            });
            Polygon2d pointPoly = new Polygon2d(new[] { new Vector2d(1, 0) });

            bool intersects = square.Intersects(pointPoly);
            List<Vector2d> pts = square.FindIntersections(pointPoly);

            Assert.True(intersects);
            Assert.True(
                pts.Count > 0,
                "Polygon2d.Intersects returned true for contact at (1, 0), but FindIntersections returned 0 points.");
        }

        [Fact]
        public void S29_ConstructorFromDoubleArray_OddLength_ThrowsArgumentException()
        {
            double[] oddCoords = new[] { 0.0, 0.0, 1.0, 0.0, 0.5 };

            Assert.Throws<ArgumentException>(() => new Polygon2d(oddCoords));
        }

        [Fact]
        public void S30_Polygon2DCurve_OnEmptyPolygon_SampleTDoesNotThrowIndexOutOfRange()
        {
            Polygon2DCurve curve = new Polygon2DCurve { Polygon = new Polygon2d() };

            Vector2d p = curve.SampleT(0.0);
            Assert.Equal(Vector2d.Zero, p);
        }
    }
}
