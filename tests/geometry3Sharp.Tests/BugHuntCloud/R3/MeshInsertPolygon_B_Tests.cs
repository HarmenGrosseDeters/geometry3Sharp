using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace g3.Tests.BugHuntCloud
{
    public class MeshInsertPolygon_B_Tests
    {
        static Polygon2d Ring(params double[] xy)
        {
            return new Polygon2d(Enumerable.Range(0, xy.Length / 2).Select(i => new Vector2d(xy[2 * i], xy[2 * i + 1])));
        }

        static DMesh3 Cells(int nx, int ny, double size, Func<int, int, bool> has)
        {
            var mesh = new DMesh3();
            for (int y = 0; y <= ny; ++y) {
                for (int x = 0; x <= nx; ++x)
                    mesh.AppendVertex(new Vector3d(x * size, y * size, 0));
            }
            for (int y = 0; y < ny; ++y) {
                for (int x = 0; x < nx; ++x) {
                    if (has(x, y) == false)
                        continue;
                    int a = y * (nx + 1) + x, b = a + 1, d = a + nx + 1, c = d + 1;
                    mesh.AppendTriangle(a, b, c);
                    mesh.AppendTriangle(a, c, d);
                }
            }
            return mesh;
        }

        static double Area(DMesh3 mesh, IEnumerable<int> triangles)
        {
            return triangles.Sum(t => mesh.GetTriArea(t));
        }

        [Fact]
        public void NewVertex_HasTheColorOfTheTriangleAtItsPlace()
        {
            var mesh = new DMesh3();
            mesh.EnableVertexColors(Vector3f.Zero);
            mesh.AppendVertex(new Vector3d(0, 0, 0));
            mesh.AppendVertex(new Vector3d(8, 0, 0));
            mesh.AppendVertex(new Vector3d(0, 8, 0));
            mesh.SetVertexColor(0, new Vector3f(1, 0, 0));
            mesh.SetVertexColor(1, new Vector3f(0, 1, 0));
            mesh.SetVertexColor(2, new Vector3f(0, 0, 1));
            mesh.AppendTriangle(0, 1, 2);
            var insert = new MeshInsertPolygon { Mesh = mesh, Polygon = new GeneralPolygon2d(Ring(1, 2, 4, 1, 2, 4)) };

            Assert.True(insert.Insert());

            Vector3f color = mesh.GetVertexColor(insert.OuterInsert.CurveVertices[1]);
            Assert.Equal(0.375, color.x, 5);
            Assert.Equal(0.5, color.y, 5);
            Assert.Equal(0.125, color.z, 5);
        }

        [Fact]
        public void RingThroughAnInnerCornerOfTheMeshBorder_LeavesTheOutlineOfTheMesh()
        {
            DMesh3 mesh = Cells(2, 2, 1, (x, y) => y == 1 || x == 0);
            var insert = new MeshInsertPolygon { Mesh = mesh, Polygon = new GeneralPolygon2d(Ring(0, 1, 2, 1, 2, 2, 0, 2)) };

            Assert.True(insert.Insert());

            Assert.Equal(2, Area(mesh, insert.InteriorTriangles), 9);
            Assert.Equal(3, Area(mesh, mesh.TriangleIndices()), 9);
        }

        [Fact]
        public void HoleThroughTheTipOfASpikeOfTheOutline_IsCutAndKeepsTheTip()
        {
            DMesh3 mesh = Cells(1, 1, 10, (x, y) => true);
            var polygon = new GeneralPolygon2d(Ring(1, 1, 5, 1, 5, 4, 5, 1, 9, 1, 9, 9, 1, 9));
            polygon.AddHole(Ring(4, 4, 6, 4, 6, 6, 4, 6), false, false);
            var insert = new MeshInsertPolygon { Mesh = mesh, Polygon = polygon };

            bool ok = insert.Insert();

            Assert.True(mesh.IsVertex(insert.OuterInsert.CurveVertices[2]), "the vertex of corner 2 is gone");
            Assert.True(ok);
            Assert.Equal(60, Area(mesh, insert.InteriorTriangles), 9);
        }

        [Fact]
        public void RingRoundAnOpeningOfTheMesh_Succeeds_WithNothingSelected()
        {
            DMesh3 mesh = Cells(3, 3, 1, (x, y) => x != 1 || y != 1);
            var insert = new MeshInsertPolygon { Mesh = mesh, Polygon = new GeneralPolygon2d(Ring(1, 1, 2, 1, 2, 2, 1, 2)) };

            bool ok = insert.Insert();

            Assert.Equal(4, insert.InsertedPolygonEdges.Count);
            Assert.Empty(insert.InteriorTriangles);
            Assert.True(ok);
        }
    }
}
