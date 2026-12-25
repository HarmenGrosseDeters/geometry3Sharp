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
            // Affects Polygon2d.DistanceSquared(p, out, out), GeneralPolygon2d.DistanceSquared(p, out, out, out),
            // and downstream PointAt / GetNormal calls consuming fNearSegT.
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
        public void S03_IntersectsSegment_CollinearOverlappingEdgeWithExactIntegerVertices()
        {
            // Affects Polygon2d.Intersects(Segment2d) and GeneralPolygon2d.Contains(Segment2d).
            Polygon2d polyA = new Polygon2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(21, 7),
                new Vector2d(0, 15)
            });

            Segment2d segOnEdge = new Segment2d(new Vector2d(3, 1), new Vector2d(6, 2));

            bool intersects = polyA.Intersects(segOnEdge);
            Assert.True(
                intersects,
                "Expected Polygon2d.Intersects(Segment2d) to return true for collinear sub-segment (3, 1)->(6, 2) lying inside edge (0, 0)->(21, 7), but got false.");
        }

        [Fact]
        public void S05_PolyOffset_AtUtmScale1e6_NoCatastrophicCancellationOnShallowBend()
        {
            Vector2d origin = new Vector2d(5e5, 5.6e6);
            Vector2d u = new Vector2d(2.0, 1.0);
            Vector2d w = new Vector2d(-1.0, 2.0);

            Vector2d p0 = origin;
            Vector2d p1 = origin + 2.0 * u;
            Vector2d p2 = origin + 2.0 * u + 2.0 * w;
            Vector2d p3 = origin + 2.0 * w;

            Vector2d outwardNormal = new Vector2d(1.0, -2.0).Normalized;
            Vector2d pm = origin + u + 1.68e-8 * outwardNormal;

            Polygon2d poly = new Polygon2d(new[] { p0, pm, p1, p2, p3 });
            double offsetDist = 1.0;
            poly.PolyOffset(offsetDist);

            Vector2d expectedPm = pm + offsetDist * outwardNormal;
            double err = poly[1].Distance(expectedPm);

            Assert.True(
                err < 1e-4,
                $"Expected offset midpoint near {expectedPm} (displacement {offsetDist}), but got {poly[1]} with error {err} (displacement {poly[1].Distance(pm)}).");
        }

        [Fact]
        public void S06_Simplify_WhenClusteringLeavesTwoVertices_DoesNotCorruptIntoDuplicateZeroAreaPolygon()
        {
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
            Polygon2d poly = new Polygon2d(new[]
            {
                new Vector2d(0, 0),
                new Vector2d(10, 0),
                new Vector2d(10, 10),
                new Vector2d(0, 10),
                new Vector2d(0, 0)
            });

            poly.Simplify(clusterTol: 0.01, lineDeviationTol: 0.0);

            Assert.True(
                poly.VertexCount == 4,
                $"Expected closing duplicate vertex v[4]==v[0] to be clustered away (4 vertices), but got {poly.VertexCount} vertices.");
        }

        [Fact]
        public void S10_Simplify_RespectsSimplifyStraightLinesFalse()
        {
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

            square.Chamfer(chamfer_dist: 1e-7, minConvexAngleDeg: 30, minConcaveAngleDeg: 30);

            Assert.True(
                square.VertexCount == 4 && Math.Abs(square.Area - s * s) < 1e-18,
                $"Expected micro-scale 90-degree square to keep 4 vertices and area {s * s}, but got VertexCount={square.VertexCount}, Area={square.Area}.");
        }

        [Fact]
        public void S12_Chamfer_WithRepeatedVertex_DoesNotDeleteValidCorner()
        {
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
            // Affects Polygon2d.Intersects(Polygon2d), GeneralPolygon2d.Intersects(Polygon2d),
            // GeneralPolygon2d.AddHole, GeneralPolygon2d.Contains(Polygon2d), and PlanarComplex.FindSolidRegions.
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
