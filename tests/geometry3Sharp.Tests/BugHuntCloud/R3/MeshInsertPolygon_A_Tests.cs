using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;

namespace g3.Tests.BugHuntCloud
{
    public class MeshInsertPolygon_A_Tests
    {
        static Polygon2d Ring(params double[] xy)
        {
            return new Polygon2d(xy);
        }

        static DMesh3 Mesh(double[] xy, params int[] triangles)
        {
            var mesh = new DMesh3();
            for (int i = 0; i < xy.Length; i += 2)
                mesh.AppendVertex(new Vector3d(xy[i], xy[i + 1], 0));
            for (int i = 0; i < triangles.Length; i += 3)
                Assert.True(mesh.AppendTriangle(triangles[i], triangles[i + 1], triangles[i + 2]) >= 0);
            return mesh;
        }

        static MeshInsertPolygon Insertion(DMesh3 mesh, Polygon2d outer, params Polygon2d[] holes)
        {
            var polygon = new GeneralPolygon2d(outer);
            foreach (Polygon2d hole in holes)
                polygon.AddHole(hole, false, false);
            return new MeshInsertPolygon { Mesh = mesh, Polygon = polygon };
        }

        static double Area(DMesh3 mesh, IEnumerable<int> triangles)
        {
            return triangles.Sum(t => mesh.GetTriArea(t));
        }

        static DMesh3 Square(double side)
        {
            return Mesh(new double[] { 0, 0, side, 0, side, side, 0, side }, 0, 1, 2, 0, 2, 3);
        }

        [Fact]
        public void NewVertexInsideATriangle_HasTheColourOfThatPoint()
        {
            DMesh3 mesh = Mesh(new double[] { 0, 0, 8, 0, 0, 8 }, 0, 1, 2);
            mesh.EnableVertexColors(Vector3f.Zero);
            mesh.SetVertexColor(0, new Vector3f(1, 0, 0));
            mesh.SetVertexColor(1, new Vector3f(0, 1, 0));
            mesh.SetVertexColor(2, new Vector3f(0, 0, 1));
            MeshInsertPolygon insert = Insertion(mesh, Ring(4, 1, 5, 1, 4, 2));
            Assert.True(insert.Insert());
            Vector3f color = mesh.GetVertexColor(insert.OuterInsert.CurveVertices[0]);
            Assert.Equal(0.375, color.x, 5);
            Assert.Equal(0.5, color.y, 5);
            Assert.Equal(0.125, color.z, 5);
        }

        [Fact]
        public void RingSideThroughAReflexCornerOfTheMesh_LeavesTheAreaOfTheMesh()
        {
            DMesh3 mesh = Mesh(new double[] { 0, 0, 1, 0, 2, 0, 2, 1, 1, 1, 0, 1, 1, 2, 0, 2 },
                0, 1, 4, 0, 4, 5, 1, 2, 3, 1, 3, 4, 5, 4, 6, 5, 6, 7);
            MeshInsertPolygon insert = Insertion(mesh, Ring(0.5, 0.25, 1.5, 0.25, 1.5, 1, 0.5, 1));
            Assert.True(insert.Insert());
            Assert.Equal(0.75, Area(mesh, insert.InteriorTriangles), 9);
            Assert.Equal(3.0, Area(mesh, mesh.TriangleIndices()), 9);
        }

        [Fact]
        public void RingAcrossTheBorderOfTwoGroups_LeavesTheAreaOfEachGroup()
        {
            DMesh3 mesh = Mesh(new double[] { 0, 0, 1, 0, 2, 0, 2, 1, 1, 1, 0, 1 }, 0, 1, 4, 0, 4, 5, 1, 2, 3, 1, 3, 4);
            mesh.EnableTriangleGroups();
            for (int t = 0; t < 4; ++t)
                mesh.SetTriangleGroup(t, t < 2 ? 1 : 2);
            MeshInsertPolygon insert = Insertion(mesh, Ring(0.75, 0.25, 1.5, 0.25, 1.5, 0.75, 0.75, 0.75));
            Assert.True(insert.Insert());
            Assert.Equal(1.0, Area(mesh, mesh.TriangleIndices().Where(t => mesh.GetTriangleGroup(t) == 1)), 9);
        }

        static DMesh3 TwoSquaresWithAGap()
        {
            return Mesh(new double[] { 0, 0, 1, 0, 1, 1, 0, 1, 2, 0, 3, 0, 3, 1, 2, 1 }, 0, 1, 2, 0, 2, 3, 4, 5, 6, 4, 6, 7);
        }

        [Fact]
        public void RingWithASpikeOffTheMesh_ReturnsFalse()
        {
            DMesh3 mesh = TwoSquaresWithAGap();
            Assert.False(Insertion(mesh, Ring(0.25, 0.25, 0.75, 0.25, 0.75, 0.5, 2.5, 0.5, 0.75, 0.5, 0.75, 0.75, 0.25, 0.75)).Insert());
            Assert.Equal(8, mesh.VertexCount);
            Assert.Equal(4, mesh.TriangleCount);
        }

        [Fact]
        public void SpikeOfAHoleThatEndsOnTheOutline_KeepsItsCornerVertex()
        {
            DMesh3 mesh = Square(10);
            MeshInsertPolygon insert = Insertion(mesh, Ring(1, 1, 9, 1, 9, 9, 1, 9), Ring(3, 3, 6, 3, 6, 6, 5, 6, 5, 9, 5, 6, 3, 6));
            Assert.True(insert.Insert());
            Assert.Equal(55, Area(mesh, insert.InteriorTriangles), 9);
            int tip = insert.HoleInserts[0].CurveVertices[4];
            Assert.True(mesh.IsVertex(tip));
            Assert.Equal(0, mesh.GetVertex(tip).xy.Distance(new Vector2d(5, 9)), 9);
        }
    }
}
