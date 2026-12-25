using System;
using g3;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The mesh TriangulatedPolygonGenerator made before issue #3816: the polygon cut into a meshed rectangle with
    /// MeshInsertPolygon. Tests whose pinned inputs were built from it keep those inputs bit for bit.
    /// </summary>
    static class CutPolygonFixture
    {
        public static DMesh3 Mesh(Polygon2d polygon, int subdivisions)
        {
            var shifted = new GeneralPolygon2d(new Polygon2d(polygon));
            AxisAlignedBox2d bounds = shifted.Bounds;
            bounds.Expand(0.1 * bounds.DiagonalLength);
            TrivialRectGenerator rect = subdivisions == 1
                ? new TrivialRectGenerator() : new GriddedRectGenerator() { EdgeVertices = subdivisions };
            rect.Width = (float)bounds.Width;
            rect.Height = (float)bounds.Height;
            rect.IndicesMap = new Index2i(1, 2);
            rect.Clockwise = true;
            rect.Generate();
            var mesh = new DMesh3();
            rect.MakeMesh(mesh);
            Vector2d shift = bounds.Center;
            shifted.Translate(-shift);
            var insert = new MeshInsertPolygon() { Mesh = mesh, Polygon = shifted };
            if (!insert.Insert())
                throw new InvalidOperationException("CutPolygonFixture: Insert failed");
            MeshFaceSelection inside = insert.InteriorTriangles;
            new MeshEditor(mesh).RemoveTriangles(t => !inside.IsSelected(t), true);
            MeshTransforms.Translate(mesh, new Vector3d(shift.x, shift.y, 0));

            var compact = new DMesh3(mesh, true);
            var vertices = new Vector3d[compact.VertexCount];
            var uv = new Vector2f[compact.VertexCount];
            var normals = new Vector3f[compact.VertexCount];
            for (int i = 0; i < compact.VertexCount; ++i) {
                vertices[i] = compact.GetVertex(i);
                uv[i] = compact.GetVertexUV(i);
                normals[i] = Vector3f.AxisZ;
            }
            var result = new DMesh3();
            result.EnableVertexNormals(Vector3f.AxisY);
            result.EnableVertexUVs(Vector2f.Zero);
            for (int i = 0; i < vertices.Length; ++i)
                result.AppendVertex(new NewVertexInfo(vertices[i], normals[i]) { bHaveUV = true, uv = uv[i] });
            for (int t = 0; t < compact.TriangleCount; ++t)
                result.AppendTriangle(compact.GetTriangle(t));
            return result;
        }
    }
}
