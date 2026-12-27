using System;
using System.Linq;
using g3;
using gs;
using Xunit;
using geometry3Sharp.Tests.BugHunt3898;

namespace geometry3Sharp.Tests
{
    public class MeshInsertProjectedPolygonTests
    {
        static Polygon2d rect(double x0, double y0, double x1, double y1)
        {
            return new Polygon2d(new[] { new Vector2d(x0, y0), new Vector2d(x1, y0), new Vector2d(x1, y1), new Vector2d(x0, y1) });
        }

        static int seed(DMesh3 m, double x, double y, double z = 0)
        {
            return new DMeshAABBTree3(m, true).FindNearestTriangle(new Vector3d(x, y, z));
        }

        static double plane_area(DMesh3 m)
        {
            return m.TriangleIndices().Sum(t => {
                Index3i v = m.GetTriangle(t);
                Vector3d a = m.GetVertex(v.a), b = m.GetVertex(v.b), c = m.GetVertex(v.c);
                return 0.5 * (b.xy - a.xy).Cross(c.xy - a.xy);
            });
        }

        [Fact]
        public void Insert_OnACurvedSurface_VerticesStayOnItAndKeepTheirUVs()
        {
            DMesh3 m = BugHuntMeshes.Grid(12, 1, MeshComponents.VertexUVs, (x, y) => 2 * Math.Sin(x) * Math.Cos(y));
            foreach (int v in m.VertexIndices())
                m.SetVertexUV(v, new Vector2f((float)m.GetVertex(v).x, (float)m.GetVertex(v).y));
            var before = new DMesh3(m);
            var surface = new DMeshAABBTree3(before, true);
            var polygon = rect(3.3, 4.2, 8.7, 7.9);
            var insert = new MeshInsertProjectedPolygon(m, polygon, new Frame3f(Vector3d.Zero), seed(m, 3.3, 4.2, -0.3));

            Assert.True(insert.Insert());

            Assert.Equal(144 - polygon.Area, plane_area(m), 9);
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                Index3i t = before.GetTriangle(surface.FindNearestTriangle(p));
                Vector3d a = before.GetVertex(t.a), b = before.GetVertex(t.b), c = before.GetVertex(t.c);
                Vector3d w = MathUtil.BarycentricCoords(p.xy, a.xy, b.xy, c.xy);
                Assert.Equal(w.x * a.z + w.y * b.z + w.z * c.z, p.z, 9);
                Assert.True((m.GetVertexUV(v) - new Vector2f((float)p.x, (float)p.y)).Length < 1e-4f);
            }
            Assert.NotEmpty(insert.InsertedPolygonVerts);
            Assert.All(insert.InsertedPolygonVerts, v => Assert.True(m.IsBoundaryVertex(v)));
        }

        // polygon edges along grid lines, so that Simplify() moves vertices of the old mesh
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void Insert_AlongGridLines_NoTriangleFolds(bool simplify)
        {
            DMesh3 m = BugHuntMeshes.Grid(12);
            var polygon = rect(1.5, 3, 10.5, 7);
            var insert = new MeshInsertProjectedPolygon(m, polygon, new Frame3f(Vector3d.Zero), seed(m, 1.5, 3)) { SimplifyInsertion = simplify };

            Assert.True(insert.Insert());

            Assert.Equal(144 - polygon.Area, plane_area(m), 9);
            Assert.All(m.TriangleIndices(), t => Assert.True(m.GetTriNormal(t).z > 0.99));
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
        }

        [Fact]
        public void Insert_SeenFromBelow()
        {
            DMesh3 m = BugHuntMeshes.Grid(12);
            var frame = new Frame3f(Vector3d.Zero, new Vector3d(0, 0, -1));
            // the polygon in the frame's own coordinates: a square around the middle of the grid
            Vector2d c = (Vector2d)frame.ToPlaneUV(new Vector3f(6.2f, 5.9f, 0), 2);
            var polygon = rect(c.x - 2.1, c.y - 1.7, c.x + 2.1, c.y + 1.7);
            var insert = new MeshInsertProjectedPolygon(m, polygon, frame, seed(m, 6.2, 5.9));

            Assert.True(insert.Insert());

            Assert.Equal(144 - polygon.Area, plane_area(m), 4);
        }

        [Fact]
        public void Insert_PolygonLeavesTheMesh_ReturnsFalseAndChangesNothing()
        {
            DMesh3 m = BugHuntMeshes.Grid(12);
            var before = new DMesh3(m);
            var insert = new MeshInsertProjectedPolygon(m, rect(9.5, 4.5, 14.5, 6.5), new Frame3f(Vector3d.Zero), seed(m, 9.5, 4.5));

            Assert.False(insert.Insert());

            Assert.True(m.IsSameMesh(before, true));
        }

        [Fact]
        public void Insert_ThatFails_KeepsNothingOfTheInsertBefore()
        {
            DMesh3 m = BugHuntMeshes.Grid(12);
            var insert = new MeshInsertProjectedPolygon(m, rect(3.3, 4.2, 8.7, 7.9), new Frame3f(Vector3d.Zero), seed(m, 3.3, 4.2)) { RemovePolygonInterior = false };
            Assert.True(insert.Insert());
            Assert.True(insert.ModifiedRegion != null && insert.InsertedPolygonVerts != null && insert.InsertedLoop != null && insert.InteriorTriangles != null);

            insert.Mesh = BugHuntMeshes.Grid(12);
            insert.Polygon = rect(9.5, 4.5, 14.5, 6.5);     // leaves the mesh
            insert.SeedTriangle = seed(insert.Mesh, 9.5, 4.5);
            Assert.False(insert.Insert());

            Assert.Null(insert.ModifiedRegion);
            Assert.Null(insert.InsertedPolygonVerts);
            Assert.Null(insert.InsertedLoop);
            Assert.Null(insert.InteriorTriangles);
        }

        [Fact]
        public void Insert_SeedSeenEdgeOn_ReturnsFalse()
        {
            DMesh3 m = BugHuntMeshes.Box(4);
            var before = new DMesh3(m);
            int side = m.TriangleIndices().First(t => m.GetTriNormal(t).x > 0.9);
            var insert = new MeshInsertProjectedPolygon(m, rect(-0.2, -0.2, 0.2, 0.2), new Frame3f(new Vector3d(0, 0, 1)), side);

            Assert.False(insert.Insert());

            Assert.True(m.IsSameMesh(before, true));
        }

        [Fact]
        public void Insert_OverATriangleWithoutArea()
        {
            DMesh3 m = BugHuntMeshes.Grid(12);
            // a split at an end point of an inner edge leaves two triangles without area
            int edge = m.FindEdge(6 * 13 + 5, 6 * 13 + 6);
            DMesh3.EdgeSplitInfo split;
            Assert.Equal(MeshResult.Ok, m.SplitEdge(edge, out split, 0.0));
            var polygon = rect(3.3, 4.2, 8.7, 7.9);
            var insert = new MeshInsertProjectedPolygon(m, polygon, new Frame3f(Vector3d.Zero), seed(m, 3.3, 4.2));

            Assert.True(insert.Insert());

            Assert.Equal(144 - polygon.Area, plane_area(m), 9);
        }

        // a tetrahedron standing on its base: the base lies under the polygon too, but faces away
        [Fact]
        public void Insert_LeavesTheSideThatFacesAwayAlone()
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(10, 0, 0));
            int c = m.AppendVertex(new Vector3d(5, 9, 0)), top = m.AppendVertex(new Vector3d(5, 3, 2));
            int base_tri = m.AppendTriangle(a, c, b);
            int side = m.AppendTriangle(a, b, top);
            m.AppendTriangle(b, c, top);
            m.AppendTriangle(c, a, top);
            var polygon = rect(4.5, 0.8, 5.5, 1.8);
            var insert = new MeshInsertProjectedPolygon(m, polygon, new Frame3f(Vector3d.Zero), side);

            Assert.True(insert.Insert());

            Assert.True(m.IsTriangle(base_tri));
            Assert.Equal(45, m.GetTriArea(base_tri), 9);
            Assert.All(insert.InsertedPolygonVerts, v => Assert.True(m.GetVertex(v).z > 0.1));
        }

        // a triangle without area whose long side the polygon crosses belongs to the region, or the cut leaves a gap there
        [Fact]
        public void Insert_AcrossATriangleWithoutArea_LeavesNoGap()
        {
            DMesh3 m = BugHuntMeshes.Grid(12);
            int tid = seed(m, 3.6, 5.3);    // its diagonal runs across the polygon's edge x = 3.3
            Index3i t = m.GetTriangle(tid);
            DMesh3.PokeTriangleInfo poke;
            Assert.Equal(MeshResult.Ok, m.PokeTriangle(tid, out poke));
            m.SetVertex(poke.new_vid, 0.5 * (m.GetVertex(t.c) + m.GetVertex(t.a)));
            int border = m.BoundaryEdgeIndices().Count();
            var polygon = rect(3.3, 4.2, 8.7, 7.9);
            var insert = new MeshInsertProjectedPolygon(m, polygon, new Frame3f(Vector3d.Zero), seed(m, 3.3, 4.2)) { RemovePolygonInterior = false };

            Assert.True(insert.Insert());

            Assert.Equal(border, m.BoundaryEdgeIndices().Count());
            Assert.Equal(144, plane_area(m), 9);
        }

        // a 12 x 12 plate with a block of height 2 on the squares 5..7: the walls are seen edge-on
        static DMesh3 plate_with_block(double top_scale = 1)
        {
            DMesh3 m = BugHuntMeshes.Grid(12);
            int[] square = m.TriangleIndices().Where(t => {
                Vector3d c = m.GetTriCentroid(t);
                return c.x > 5 && c.x < 7 && c.y > 5 && c.y < 7;
            }).ToArray();
            var extrude = new MeshExtrudeFaces(m, square) { ExtrudedPositionF = (p, n, v) =>
                new Vector3d(6 + top_scale * (p.x - 6), 6 + top_scale * (p.y - 6), 2) };
            Assert.True(extrude.Extrude());
            return m;
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void Insert_AroundABlock_TheBlockIsInside(bool remove)
        {
            DMesh3 m = plate_with_block();
            var polygon = rect(3.3, 3.4, 8.7, 8.6);
            int border = m.BoundaryEdgeIndices().Count();
            int walls_and_top = m.TriangleIndices().Count(t => m.GetTriCentroid(t).z > 0);
            var insert = new MeshInsertProjectedPolygon(m, polygon, new Frame3f(Vector3d.Zero), seed(m, 3.3, 3.4)) { RemovePolygonInterior = remove };

            Assert.True(insert.Insert());

            if (remove) {
                Assert.DoesNotContain(m.VertexIndices(), v => m.GetVertex(v).z > 0);
                Assert.Equal(144 - polygon.Area, plane_area(m), 9);
            } else {
                Assert.Equal(border, m.BoundaryEdgeIndices().Count());
                Assert.Equal(walls_and_top, insert.InteriorTriangles.Count(t => m.GetTriCentroid(t).z > 0));
                Assert.Equal(polygon.Area, insert.InteriorTriangles.Sum(t => {
                    Index3i v = m.GetTriangle(t);
                    return 0.5 * (m.GetVertex(v.b).xy - m.GetVertex(v.a).xy).Cross(m.GetVertex(v.c).xy - m.GetVertex(v.a).xy);
                }), 9);
            }
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
        }

        [Fact]
        public void Insert_AcrossABlock_ReturnsFalseAndChangesNothing()
        {
            DMesh3 m = plate_with_block();
            var before = new DMesh3(m);
            var insert = new MeshInsertProjectedPolygon(m, rect(3.3, 3.4, 6.5, 8.6), new Frame3f(Vector3d.Zero), seed(m, 3.3, 3.4));

            Assert.False(insert.Insert());

            Assert.True(m.IsSameMesh(before, true));
        }

        // the block's top is wider than its foot and reaches past the polygon
        [Fact]
        public void Insert_AroundTheFootOfAnOverhang_ReturnsFalseAndChangesNothing()
        {
            DMesh3 m = plate_with_block(3);
            var before = new DMesh3(m);
            var insert = new MeshInsertProjectedPolygon(m, rect(3.8, 3.9, 8.2, 8.1), new Frame3f(Vector3d.Zero), seed(m, 3.8, 3.9));

            Assert.False(insert.Insert());

            Assert.True(m.IsSameMesh(before, true));
        }

        // a corner or a side on the edge of the top of a box: the wall below still has the whole edge
        [Theory]
        [InlineData(1.0, 0.2, -0.3, 0.6, -0.4, -0.7)]
        [InlineData(1.0, -0.4, 1.0, 0.5, -0.3, 0.1)]
        [InlineData(1.0, -1.0, 1.0, 1.0, -0.3, 0.1)]
        public void Insert_UpToTheEdgeOfABox_ChangesNothingOrKeepsItClosed(double x0, double y0, double x1, double y1, double x2, double y2)
        {
            DMesh3 m = BugHuntMeshes.Box(2);
            var before = new DMesh3(m);
            var polygon = new Polygon2d(new[] { new Vector2d(x0, y0), new Vector2d(x1, y1), new Vector2d(x2, y2) });
            int top = m.TriangleIndices().First(t => m.GetTriNormal(t).z > 0.9);
            var insert = new MeshInsertProjectedPolygon(m, polygon, new Frame3f(new Vector3d(0, 0, 1)), top) { RemovePolygonInterior = false };

            if (insert.Insert())
                Assert.True(m.IsClosed());
            else
                Assert.True(m.IsSameMesh(before, true));
        }

        // a side of the polygon on the border of an open sheet: its edges have no triangle outside
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void Insert_ASideOnTheBorderOfTheMesh(bool remove)
        {
            DMesh3 m = BugHuntMeshes.Grid(10);
            var polygon = rect(2.5, 0, 7.5, 6);
            var insert = new MeshInsertProjectedPolygon(m, polygon, new Frame3f(Vector3d.Zero), seed(m, 2.5, 0)) { RemovePolygonInterior = remove };

            Assert.True(insert.Insert());

            Assert.Equal(remove ? 100 - polygon.Area : 100, plane_area(m), 9);
            Assert.All(insert.InsertedPolygonVerts, v => Assert.True(m.IsVertex(v)));
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            if (remove)
                Assert.Null(insert.InsertedLoop);
            else
                Assert.Equal(4, insert.InsertedPolygonVerts.Length);
        }

        // the polygon is exactly the top of a box: its sides are edges to the walls, which stay
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void Insert_ExactlyTheTopOfABox(bool remove)
        {
            DMesh3 m = BugHuntMeshes.Box(2);
            var polygon = rect(-1, -1, 1, 1);
            int top = m.TriangleIndices().First(t => m.GetTriNormal(t).z > 0.9);
            var insert = new MeshInsertProjectedPolygon(m, polygon, new Frame3f(new Vector3d(0, 0, 1)), top) { RemovePolygonInterior = remove };

            Assert.True(insert.Insert());

            Assert.Equal(remove ? 10 : 12, m.TriangleCount);
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(!remove, m.IsClosed());
            Assert.All(insert.InsertedPolygonVerts, v => Assert.True(m.IsVertex(v)));
            // (the walls, which still have the edges, are not among the triangles the polygon was cut into)
            if (remove)
                Assert.Null(insert.InsertedLoop);
            else
                Assert.Equal(4, insert.InsertedLoop.VertexCount);
        }
    }
}
