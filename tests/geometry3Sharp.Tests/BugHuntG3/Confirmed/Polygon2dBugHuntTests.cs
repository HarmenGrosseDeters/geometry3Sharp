using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.Confirmed
{
    public class Polygon2dBugHuntTests
    {
        [Fact]
        public void S01_DistanceSquared_OutParamNearSegT_IsClampedToSegmentExtent()
        {
            Polygon2d square = new Polygon2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(1, 0),
                new Vector2d(1, 1),
                new Vector2d(0, 1)
            });

            Vector2d query = new Vector2d(5, 5);
            int iNearSeg;
            double fNearSegT;
            double distSqr = square.DistanceSquared(query, out iNearSeg, out fNearSegT);

            // Nearest point on unit square to (5, 5) is corner (1, 1) at distance^2 = 16 + 16 = 32.
            Assert.Equal(32.0, distSqr, 12);
            Assert.True(iNearSeg >= 0 && iNearSeg < square.VertexCount);

            Segment2d seg = square.Segment(iNearSeg);
            Assert.True(
                Math.Abs(fNearSegT) <= seg.Extent + 1e-12,
                $"Expected |fNearSegT| <= seg.Extent ({seg.Extent}), but got fNearSegT = {fNearSegT} on segment {iNearSeg}.");

            Vector2d nearestPt = square.PointAt(iNearSeg, fNearSegT);
            double actualDistSqr = nearestPt.DistanceSquared(query);
            Assert.True(
                Math.Abs(actualDistSqr - distSqr) < 1e-9,
                $"Expected PointAt({iNearSeg}, {fNearSegT}) = {nearestPt} to be at distance^2 {distSqr} from {query}, but actual distance^2 is {actualDistSqr}.");
        }

        [Fact]
        public void S02_FindIntersections_FindsShallowAngleProperCrossingConsistentWithIntersects()
        {
            // polyA: CCW rectangle [-1, 1] x [-2, 0]; top edge is y = 0, x in [-1, 1], center (0, 0).
            Polygon2d polyA = new Polygon2d(new[]
            {
                new Vector2d(-1, -2),
                new Vector2d(1, -2),
                new Vector2d(1, 0),
                new Vector2d(-1, 0)
            });

            // polyB: CCW convex trapezoid whose bottom edge (-0.5, -1e-9) -> (0.5, 3e-9) crosses
            // polyA's top edge y = 0 strictly in its interior at (-0.25, 0) at angle atan(4e-9) < 1e-8.
            // Its left edge (-0.5, 1) -> (-0.5, -1e-9) crosses y = 0 at (-0.5, 0).
            // No other edges intersect.
            Polygon2d polyB = new Polygon2d(new[]
            {
                new Vector2d(-0.5, -1e-9),
                new Vector2d(0.5, 3e-9),
                new Vector2d(0.5, 1.0),
                new Vector2d(-0.5, 1.0)
            });

            Assert.True(polyA.Intersects(polyB));

            List<Vector2d> pts = polyA.FindIntersections(polyB);
            Vector2d expectedShallowCrossing = new Vector2d(-0.25, 0.0);
            bool foundShallow = pts.Any(p => p.Distance(expectedShallowCrossing) < 1e-6);

            Assert.True(
                foundShallow,
                $"Expected FindIntersections to include shallow-angle crossing {expectedShallowCrossing}, but returned {pts.Count} point(s): [{string.Join(", ", pts)}].");
        }

        [Fact]
        public void S03_IntersectsSegment_CollinearOverlappingEdgeWithExactIntegerVertices()
        {
            // polyA has bottom-right edge (0, 0) -> (21, 7) (exact slope 1/3, length 7*sqrt(10)).
            Polygon2d polyA = new Polygon2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(21, 7),
                new Vector2d(0, 15)
            });

            // Segment (3, 1) -> (6, 2) lies strictly inside edge (0, 0) -> (21, 7) (t in [1/7, 2/7]).
            Segment2d segOnEdge = new Segment2d(new Vector2d(3, 1), new Vector2d(6, 2));

            bool intersects = polyA.Intersects(segOnEdge);
            Assert.True(
                intersects,
                "Expected Polygon2d.Intersects(Segment2d) to return true for collinear sub-segment (3, 1)->(6, 2) lying inside edge (0, 0)->(21, 7), but got false.");
        }

        [Fact]
        public void S05_PolyOffset_AtUtmScale1e6_NoCatastrophicCancellationOnShallowBend()
        {
            // CCW parallelogram near European UTM coordinates (5e5, 5.6e6) with asymmetric edge direction (2, 1),
            // and a subdivided edge whose midpoint has a tiny outward bend (~1.5e-8 rad, just above Line2d's 1e-8 dotThresh).
            Vector2d origin = new Vector2d(5e5, 5.6e6);
            Vector2d u = new Vector2d(2.0, 1.0);
            Vector2d w = new Vector2d(-1.0, 2.0);

            Vector2d p0 = origin;
            Vector2d p1 = origin + 2.0 * u;
            Vector2d p2 = origin + 2.0 * u + 2.0 * w;
            Vector2d p3 = origin + 2.0 * w;

            // Outward unit normal of edge p0 -> p1 is (1, -2) / sqrt(5).
            Vector2d outwardNormal = new Vector2d(1.0, -2.0).Normalized;
            // Perturb midpoint symmetrically outward so bend angle is ~1.5e-8 rad (> 1e-8).
            Vector2d pm = origin + u + 1.68e-8 * outwardNormal;

            Polygon2d poly = new Polygon2d(new[] { p0, pm, p1, p2, p3 });
            double offsetDist = 1.0;
            poly.PolyOffset(offsetDist);

            // By reflection symmetry across the perpendicular bisector of p0 and p1, the true offset
            // moves pm outward along outwardNormal by offsetDist / cos(halfAngle) ~= 1.0 (zero tangential shift).
            Vector2d expectedPm = pm + offsetDist * outwardNormal;
            double err = poly[1].Distance(expectedPm);

            Assert.True(
                err < 1e-4,
                $"Expected offset midpoint near {expectedPm} (displacement {offsetDist}), but got {poly[1]} with error {err} (displacement {poly[1].Distance(pm)}).");
        }

        [Fact]
        public void S06_Simplify_WhenClusteringLeavesTwoVertices_DoesNotCorruptIntoDuplicateZeroAreaPolygon()
        {
            // Valid non-degenerate CCW triangle (area = 5e-5 > 0) where v1 and v2 are within clusterTol.
            Polygon2d tri = new Polygon2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(10, 0),
                new Vector2d(10, 0.00001)
            });

            tri.Simplify(clusterTol: 0.001, lineDeviationTol: 0.01);

            Assert.Equal(3, tri.VertexCount);
            Assert.True(
                tri[0] != tri[2] && tri.Area > 0,
                $"Expected Simplify to preserve a non-degenerate triangle without duplicate vertices, but got [{tri[0]}, {tri[1]}, {tri[2]}] with Area = {tri.Area}.");
        }

        [Fact]
        public void S08_Simplify_ClusterStage_RemovesClosingDuplicateVertexAtStart()
        {
            // Closed CCW square whose last vertex duplicates start vertex (0, 0) (zero-length closing edge).
            Polygon2d poly = new Polygon2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(10, 0),
                new Vector2d(10, 10),
                new Vector2d(0, 10),
                new Vector2d(0, 0)
            });

            // lineDeviationTol = 0 runs Stage 1 vertex clustering only.
            poly.Simplify(clusterTol: 0.01, lineDeviationTol: 0.0);

            Assert.True(
                poly.VertexCount == 4,
                $"Expected closing duplicate vertex v[4]==v[0] to be clustered away (4 vertices), but got {poly.VertexCount} vertices.");
        }

        [Fact]
        public void S10_Simplify_RespectsSimplifyStraightLinesFalse()
        {
            // Square with one collinear midpoint (5, 10) on the top edge.
            Polygon2d poly = new Polygon2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(10, 0),
                new Vector2d(10, 10),
                new Vector2d(5, 10),
                new Vector2d(0, 10)
            });

            poly.Simplify(clusterTol: 0.0001, lineDeviationTol: 0.01, bSimplifyStraightLines: false);

            Assert.True(
                poly.VertexCount == 5,
                $"Expected bSimplifyStraightLines=false to retain collinear vertex (5, 10) (5 vertices), but got {poly.VertexCount} vertices.");
        }

        [Fact]
        public void S11_Chamfer_AtMicroScale5eMinus7_DoesNotErasePolygon()
        {
            double s = 5e-7;
            Polygon2d square = new Polygon2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(s, 0),
                new Vector2d(s, s),
                new Vector2d(0, s)
            });

            // All interior angles are 90 degrees (> 30), so Chamfer should leave the square intact.
            square.Chamfer(chamfer_dist: 1e-7, minConvexAngleDeg: 30, minConcaveAngleDeg: 30);

            Assert.True(
                square.VertexCount == 4 && Math.Abs(square.Area - s * s) < 1e-18,
                $"Expected micro-scale 90-degree square to keep 4 vertices and area {s * s}, but got VertexCount={square.VertexCount}, Area={square.Area}.");
        }

        [Fact]
        public void S12_Chamfer_WithRepeatedVertex_DoesNotDeleteValidCorner()
        {
            // 10x10 CCW square (area 100) with corner (0, 0) repeated once.
            // Every geometric corner is 90 degrees (> 30), so no corner should be removed or chamfered.
            Polygon2d poly = new Polygon2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(0, 0),
                new Vector2d(10, 0),
                new Vector2d(10, 10),
                new Vector2d(0, 10)
            });

            poly.Chamfer(chamfer_dist: 1.0, minConvexAngleDeg: 30, minConcaveAngleDeg: 30);

            Assert.True(
                Math.Abs(poly.Area - 100.0) < 1e-9,
                $"Expected Chamfer to preserve area 100.0 of a 90-degree square with one repeated vertex, but got Area={poly.Area} (VertexCount={poly.VertexCount}).");
        }

        [Fact]
        public void S14_GetNormalOnZeroLengthSegment_ReturnsUnitNormalNotZero()
        {
            // 10x10 CCW square with corner (0, 0) repeated once.
            // Both endpoint normals GetNormal(0) = (-1, 0) and GetNormal(1) = (0, -1) are valid unit vectors.
            Polygon2d poly = new Polygon2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(0, 0),
                new Vector2d(10, 0),
                new Vector2d(10, 10),
                new Vector2d(0, 10)
            });

            Assert.True(Math.Abs(poly.GetNormal(0).Length - 1.0) < 1e-12);
            Assert.True(Math.Abs(poly.GetNormal(1).Length - 1.0) < 1e-12);

            Vector2d n = poly.GetNormal(0, 0.0);
            Assert.True(
                Math.Abs(n.Length - 1.0) < 1e-9,
                $"Expected unit normal on segment 0 (whose endpoint normals are valid unit vectors), but got {n} with Length={n.Length}.");
        }

        [Fact]
        public void S16_VerticesItr_RepeatFirstOnEmptyPolygon_YieldsEmptyWithoutThrowing()
        {
            Polygon2d empty = new Polygon2d();

            List<Vector2d> verts = empty.VerticesItr(bRepeatFirstAtEnd: true).ToList();
            Assert.Empty(verts);
        }

        [Fact]
        public void S18_ContainsPoint_OnEmptyPolygon_ReturnsFalseWithoutThrowing()
        {
            Polygon2d empty = new Polygon2d();

            bool inside = empty.Contains(Vector2d.Zero);
            Assert.False(inside);
        }

        [Fact]
        public void S19_WindingIntegral_OnEmptyPolygon_ReturnsZeroWithoutThrowing()
        {
            Polygon2d empty = new Polygon2d();

            double w = empty.WindingIntegral(Vector2d.Zero);
            Assert.Equal(0.0, w, 12);
        }

        [Fact]
        public void S20_IntersectsSegment_OnEmptyPolygon_ReturnsFalseWithoutThrowing()
        {
            Polygon2d empty = new Polygon2d();
            Segment2d seg = new Segment2d(Vector2d.Zero, Vector2d.AxisX);

            Assert.False(empty.Intersects(seg));
        }

        [Fact]
        public void S24_SetVertices_CopyFromOwnedList_DoesNotWipeVertices()
        {
            Polygon2d poly = new Polygon2d();
            List<Vector2d> list = new List<Vector2d>
            {
                new Vector2d(0, 0),
                new Vector2d(1, 0),
                new Vector2d(0, 1)
            };

            poly.SetVertices(list, bTakeOwnership: true);
            poly.SetVertices(list, bTakeOwnership: false);

            Assert.True(
                poly.VertexCount == 3 && list.Count == 3,
                $"Expected SetVertices(list, false) to retain all 3 vertices, but got poly.VertexCount={poly.VertexCount}, list.Count={list.Count}.");
        }

        [Fact]
        public void S28_IntersectsPolygon_PolygonsSharingExactVertex_ReturnsTrue()
        {
            // Two exact-integer CCW triangles touching at their exact shared vertex (0, 0).
            Polygon2d a = new Polygon2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(7, 2),
                new Vector2d(2, 7)
            });
            Polygon2d b = new Polygon2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(-11, -3),
                new Vector2d(-3, -11)
            });

            Assert.True(
                a.Intersects(b),
                "Expected Polygon2d.Intersects(Polygon2d) to return true for two exact-integer triangles sharing vertex (0, 0), but got false.");
        }
    }
}
