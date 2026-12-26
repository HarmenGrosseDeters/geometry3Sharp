using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.R3
{
    public class R3_MeshInsertPolygon_B_Tests
    {
        static DMesh3 MakeSquareMesh(double size)
        {
            DMesh3 mesh = new DMesh3(false, false, false, false);
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(size, 0.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(size, size, 0.0));
            int v3 = mesh.AppendVertex(new Vector3d(0.0, size, 0.0));
            mesh.AppendTriangle(v0, v1, v2);
            mesh.AppendTriangle(v0, v2, v3);
            return mesh;
        }

        static DMesh3 MakeFrameMesh()
        {
            double[] xs = new double[] { 0.0, 3.0, 7.0, 10.0 };
            double[] ys = new double[] { 0.0, 3.0, 7.0, 10.0 };
            DMesh3 mesh = new DMesh3(false, false, false, false);
            for (int iy = 0; iy < 4; ++iy) {
                for (int ix = 0; ix < 4; ++ix) {
                    mesh.AppendVertex(new Vector3d(xs[ix], ys[iy], 0.0));
                }
            }
            for (int iy = 0; iy < 3; ++iy) {
                for (int ix = 0; ix < 3; ++ix) {
                    if (ix == 1 && iy == 1)
                        continue;
                    int v00 = iy * 4 + ix;
                    int v10 = iy * 4 + (ix + 1);
                    int v11 = (iy + 1) * 4 + (ix + 1);
                    int v01 = (iy + 1) * 4 + ix;
                    mesh.AppendTriangle(v00, v10, v11);
                    mesh.AppendTriangle(v00, v11, v01);
                }
            }
            return mesh;
        }

        static double TotalMeshArea(DMesh3 mesh)
        {
            double sum = 0.0;
            foreach (int tid in mesh.TriangleIndices())
                sum += mesh.GetTriArea(tid);
            return sum;
        }

        static double SelectedArea(DMesh3 mesh, MeshFaceSelection selection)
        {
            double sum = 0.0;
            foreach (int tid in selection)
                sum += mesh.GetTriArea(tid);
            return sum;
        }

        [Fact]
        public void Insert_DefaultSimplify_PreservesReflexBoundaryVertexAndMeshArea()
        {
            DMesh3 mesh = new DMesh3(false, false, false, false);
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(10.0, 0.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(10.0, 6.0, 0.0));
            int v3 = mesh.AppendVertex(new Vector3d(5.0, 5.0, 0.0));
            int v4 = mesh.AppendVertex(new Vector3d(0.0, 10.0, 0.0));
            mesh.AppendTriangle(v0, v1, v3);
            mesh.AppendTriangle(v1, v2, v3);
            mesh.AppendTriangle(v0, v3, v4);

            Polygon2d outer = new Polygon2d(new Vector2d[] {
                new Vector2d(2.0, 1.0),
                new Vector2d(8.0, 1.0),
                new Vector2d(8.0, 5.0),
                new Vector2d(2.0, 5.0)
            });
            MeshInsertPolygon op = new MeshInsertPolygon {
                Mesh = mesh,
                Polygon = new GeneralPolygon2d(outer)
            };

            Assert.True(op.Insert());
            Assert.True(mesh.IsVertex(v3));
            Assert.True(mesh.GetVertex(v3).Distance(new Vector3d(5.0, 5.0, 0.0)) < 1e-9);
            Assert.True(Math.Abs(TotalMeshArea(mesh) - 65.0) < 1e-6);
            Assert.True(Math.Abs(SelectedArea(mesh, op.InteriorTriangles) - 24.0) < 1e-6);
        }

        [Fact]
        public void Insert_PolygonNearLargeMeshEdgeWithinMesherAutoTolerance_Succeeds()
        {
            DMesh3 mesh = new DMesh3(false, false, false, false);
            int v0 = mesh.AppendVertex(new Vector3d(-5e6, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(5e6, 0.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(0.0, 5e6, 0.0));
            int v3 = mesh.AppendVertex(new Vector3d(0.0, -5e6, 0.0));
            mesh.AppendTriangle(v0, v1, v2);
            mesh.AppendTriangle(v1, v0, v3);

            Polygon2d outer = new Polygon2d(new Vector2d[] {
                new Vector2d(0.0, 2e-6),
                new Vector2d(1.0, 2e-6),
                new Vector2d(1.0, 1.0 + 2e-6),
                new Vector2d(0.0, 1.0 + 2e-6)
            });
            MeshInsertPolygon op = new MeshInsertPolygon {
                Mesh = mesh,
                Polygon = new GeneralPolygon2d(outer)
            };

            Assert.True(op.Insert());
            Assert.NotNull(op.InteriorTriangles);
            Assert.True(op.InteriorTriangles.Count > 0);
            Assert.True(Math.Abs(SelectedArea(mesh, op.InteriorTriangles) - 1.0) < 1e-6);
        }

        [Fact]
        public void Insert_RingWithSpikeCrossingMeshHole_ReturnsFalseAndLeavesMeshUnchanged()
        {
            DMesh3 mesh = MakeFrameMesh();
            int origVerts = mesh.VertexCount;
            int origTris = mesh.TriangleCount;

            Polygon2d outer = new Polygon2d(new Vector2d[] {
                new Vector2d(1.0, 1.0),
                new Vector2d(2.0, 1.0),
                new Vector2d(2.0, 5.0),
                new Vector2d(8.0, 5.0),
                new Vector2d(2.0, 5.0),
                new Vector2d(2.0, 9.0),
                new Vector2d(1.0, 9.0)
            });
            MeshInsertPolygon op = new MeshInsertPolygon {
                Mesh = mesh,
                Polygon = new GeneralPolygon2d(outer)
            };

            Assert.False(op.Insert());
            Assert.Equal(origVerts, mesh.VertexCount);
            Assert.Equal(origTris, mesh.TriangleCount);
        }

        [Fact]
        public void Insert_HoleWithSpikeTouchingOuterEdge_DefaultSimplifyKeepsHoleCornersAndSucceeds()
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

            MeshInsertPolygon op = new MeshInsertPolygon {
                Mesh = mesh,
                Polygon = poly
            };

            Assert.True(op.Insert());
            Assert.NotNull(op.HoleInserts);
            Assert.Single(op.HoleInserts);
            Assert.Equal(hole.VertexCount, op.HoleInserts[0].CurveVertices.Length);
            foreach (int vid in op.HoleInserts[0].CurveVertices)
                Assert.True(mesh.IsVertex(vid));
            Assert.True(Math.Abs(SelectedArea(mesh, op.InteriorTriangles) - 48.0) < 1e-6);
        }

        [Fact]
        public void Insert_HolesCoveringEntireOuterRing_ReturnsTrueWithEmptyInterior()
        {
            DMesh3 mesh = MakeSquareMesh(10.0);
            Polygon2d outer = new Polygon2d(new Vector2d[] {
                new Vector2d(2.0, 2.0),
                new Vector2d(8.0, 2.0),
                new Vector2d(8.0, 8.0),
                new Vector2d(2.0, 8.0)
            });
            Polygon2d hole1 = new Polygon2d(new Vector2d[] {
                new Vector2d(2.0, 2.0),
                new Vector2d(2.0, 8.0),
                new Vector2d(5.0, 8.0),
                new Vector2d(5.0, 2.0)
            });
            Polygon2d hole2 = new Polygon2d(new Vector2d[] {
                new Vector2d(5.0, 2.0),
                new Vector2d(5.0, 8.0),
                new Vector2d(8.0, 8.0),
                new Vector2d(8.0, 2.0)
            });
            GeneralPolygon2d poly = new GeneralPolygon2d(outer);
            poly.AddHole(hole1, false, true);
            poly.AddHole(hole2, false, true);

            MeshInsertPolygon op = new MeshInsertPolygon {
                Mesh = mesh,
                Polygon = poly
            };

            Assert.True(op.Insert());
            Assert.NotNull(op.InteriorTriangles);
            Assert.Equal(0, op.InteriorTriangles.Count);
        }
    }
}
