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
        public void S07_Simplify_WhenDpKeepsTwoVertices_AddsOnlyOneVertexNotTwo()
        {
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
    }
}
