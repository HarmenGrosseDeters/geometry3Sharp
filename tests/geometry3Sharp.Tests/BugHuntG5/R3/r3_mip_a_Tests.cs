using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.R3
{
    public class R3_MeshInsertPolygon_A_Tests
    {
        static double MeshAreaXY(DMesh3 mesh)
        {
            double area2 = 0.0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                Vector2d a = mesh.GetVertex(t.a).xy;
                Vector2d b = mesh.GetVertex(t.b).xy;
                Vector2d c = mesh.GetVertex(t.c).xy;
                area2 += Math.Abs((b - a).Cross(c - a));
            }
            return 0.5 * area2;
        }

        static DMesh3 MakeSquareMesh(double size)
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(size, 0.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(size, size, 0.0));
            int v3 = mesh.AppendVertex(new Vector3d(0.0, size, 0.0));
            mesh.AppendTriangle(v0, v1, v2);
            mesh.AppendTriangle(v0, v2, v3);
            return mesh;
        }

        [Fact]
        public void SimplifyInsertion_DoesNotCollapseConcaveMeshBoundaryVertex()
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(1.5, 0.7, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(2.0, 1.0, 0.0));
            int v3 = mesh.AppendVertex(new Vector3d(3.0, 0.0, 0.0));
            int v4 = mesh.AppendVertex(new Vector3d(4.0, 0.0, 0.0));
            int v5 = mesh.AppendVertex(new Vector3d(4.0, 4.0, 0.0));
            int v6 = mesh.AppendVertex(new Vector3d(0.0, 4.0, 0.0));
            mesh.AppendTriangle(v0, v1, v2);
            mesh.AppendTriangle(v0, v2, v6);
            mesh.AppendTriangle(v6, v2, v5);
            mesh.AppendTriangle(v2, v4, v5);
            mesh.AppendTriangle(v2, v3, v4);

            double initialArea = MeshAreaXY(mesh);
            Assert.InRange(initialArea, 14.55 - 1e-9, 14.55 + 1e-9);

            Polygon2d outer = new Polygon2d(new Vector2d[] {
                new Vector2d(0.5, 1.0),
                new Vector2d(3.5, 1.0),
                new Vector2d(3.5, 3.0),
                new Vector2d(0.5, 3.0)
            });
            MeshInsertPolygon insert = new MeshInsertPolygon {
                Mesh = mesh,
                Polygon = new GeneralPolygon2d(outer),
                SimplifyInsertion = true
            };

            Assert.True(insert.Insert());
            Assert.True(mesh.IsVertex(v2));
            Assert.InRange(MeshAreaXY(mesh), initialArea - 1e-6, initialArea + 1e-6);
        }

        [Fact]
        public void Insert_RingWithSpikeCrossingMeshHole_ReturnsFalseAndLeavesMeshUnchanged()
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(10.0, 0.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(10.0, 10.0, 0.0));
            int v3 = mesh.AppendVertex(new Vector3d(0.0, 10.0, 0.0));
            int v4 = mesh.AppendVertex(new Vector3d(4.0, 4.0, 0.0));
            int v5 = mesh.AppendVertex(new Vector3d(6.0, 4.0, 0.0));
            int v6 = mesh.AppendVertex(new Vector3d(6.0, 6.0, 0.0));
            int v7 = mesh.AppendVertex(new Vector3d(4.0, 6.0, 0.0));
            mesh.AppendTriangle(v0, v1, v5);
            mesh.AppendTriangle(v0, v5, v4);
            mesh.AppendTriangle(v1, v2, v6);
            mesh.AppendTriangle(v1, v6, v5);
            mesh.AppendTriangle(v2, v3, v7);
            mesh.AppendTriangle(v2, v7, v6);
            mesh.AppendTriangle(v3, v0, v4);
            mesh.AppendTriangle(v3, v4, v7);

            int verticesBefore = mesh.VertexCount;
            int trianglesBefore = mesh.TriangleCount;

            Polygon2d outer = new Polygon2d(new Vector2d[] {
                new Vector2d(1.0, 1.0),
                new Vector2d(3.0, 1.0),
                new Vector2d(3.0, 5.0),
                new Vector2d(7.0, 5.0),
                new Vector2d(3.0, 5.0),
                new Vector2d(3.0, 9.0),
                new Vector2d(1.0, 9.0)
            });
            MeshInsertPolygon insert = new MeshInsertPolygon {
                Mesh = mesh,
                Polygon = new GeneralPolygon2d(outer)
            };

            Assert.False(insert.Insert());
            Assert.Equal(verticesBefore, mesh.VertexCount);
            Assert.Equal(trianglesBefore, mesh.TriangleCount);
        }

        [Fact]
        public void SimplifyInsertion_PreservesCornerVerticesOfOtherRingWithSpike()
        {
            DMesh3 mesh = MakeSquareMesh(10.0);
            Polygon2d outer = new Polygon2d(new Vector2d[] {
                new Vector2d(1.0, 1.0),
                new Vector2d(9.0, 1.0),
                new Vector2d(9.0, 9.0),
                new Vector2d(1.0, 9.0)
            });
            Polygon2d hole = new Polygon2d(new Vector2d[] {
                new Vector2d(3.0, 3.0),
                new Vector2d(3.0, 7.0),
                new Vector2d(7.0, 7.0),
                new Vector2d(7.0, 3.0),
                new Vector2d(5.0, 3.0),
                new Vector2d(5.0, 1.0),
                new Vector2d(5.0, 3.0)
            });
            GeneralPolygon2d poly = new GeneralPolygon2d(outer);
            poly.AddHole(hole, false, true);

            MeshInsertPolygon insert = new MeshInsertPolygon {
                Mesh = mesh,
                Polygon = poly,
                SimplifyInsertion = true
            };

            Assert.True(insert.Insert());
            Assert.Equal(1, insert.HoleInserts.Count);
            foreach (int vid in insert.HoleInserts[0].CurveVertices) {
                Assert.True(mesh.IsVertex(vid));
            }
            double interiorArea = 0.0;
            foreach (int tid in insert.InteriorTriangles) {
                Index3i t = mesh.GetTriangle(tid);
                Vector2d a = mesh.GetVertex(t.a).xy;
                Vector2d b = mesh.GetVertex(t.b).xy;
                Vector2d c = mesh.GetVertex(t.c).xy;
                interiorArea += 0.5 * Math.Abs((b - a).Cross(c - a));
            }
            Assert.InRange(interiorArea, 48.0 - 1e-6, 48.0 + 1e-6);
        }

        [Fact]
        public void Insert_HoleCoveringOuter_ReturnsTrueWithEmptyInterior()
        {
            DMesh3 mesh = MakeSquareMesh(6.0);
            Polygon2d outer = new Polygon2d(new Vector2d[] {
                new Vector2d(1.0, 1.0),
                new Vector2d(5.0, 1.0),
                new Vector2d(5.0, 5.0),
                new Vector2d(1.0, 5.0)
            });
            Polygon2d hole = new Polygon2d(new Vector2d[] {
                new Vector2d(1.0, 1.0),
                new Vector2d(1.0, 5.0),
                new Vector2d(5.0, 5.0),
                new Vector2d(5.0, 1.0)
            });
            GeneralPolygon2d poly = new GeneralPolygon2d(outer);
            poly.AddHole(hole, false, true);

            MeshInsertPolygon insert = new MeshInsertPolygon {
                Mesh = mesh,
                Polygon = poly
            };

            Assert.True(insert.Insert());
            Assert.Equal(0, insert.InteriorTriangles.Count);
        }

        [Fact]
        public void Insert_InterpolatesHeightAccuratelyInThinOrdinaryTriangle()
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(600.0, 0.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(600.0, 600.0, 0.0));
            int v3 = mesh.AppendVertex(new Vector3d(0.0, 600.0, 0.0));
            int v4 = mesh.AppendVertex(new Vector3d(300.0, 400.0, 1000.0));
            int v5 = mesh.AppendVertex(new Vector3d(299.9992, 400.0006, 0.0));
            mesh.AppendTriangle(v4, v5, v0);
            mesh.AppendTriangle(v0, v1, v4);
            mesh.AppendTriangle(v1, v2, v4);
            mesh.AppendTriangle(v2, v5, v4);
            mesh.AppendTriangle(v2, v3, v5);
            mesh.AppendTriangle(v3, v0, v5);

            Polygon2d outer = new Polygon2d(new Vector2d[] {
                new Vector2d(149.9998, 200.00015),
                new Vector2d(250.0, 200.0),
                new Vector2d(250.0, 300.0),
                new Vector2d(150.0, 300.0)
            });
            MeshInsertPolygon insert = new MeshInsertPolygon {
                Mesh = mesh,
                Polygon = new GeneralPolygon2d(outer),
                SimplifyInsertion = false
            };

            Assert.True(insert.Insert());
            int cornerVid = insert.OuterInsert.CurveVertices[0];
            Assert.True(mesh.IsVertex(cornerVid));
            double z = mesh.GetVertex(cornerVid).z;
            Assert.InRange(z, 250.0 - 1e-4, 250.0 + 1e-4);
        }
    }
}
