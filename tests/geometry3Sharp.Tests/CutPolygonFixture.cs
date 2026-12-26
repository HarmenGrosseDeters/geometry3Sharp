using System;
using System.Collections.Generic;
using g3;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The mesh TriangulatedPolygonGenerator made before issue #3816: the polygon cut into a meshed rectangle with
    /// MeshInsertUVPolyCurve, as MeshInsertPolygon then did. Tests whose pinned inputs were built from it keep those
    /// inputs bit for bit.
    /// </summary>
    static class CutPolygonFixture
    {
        // cut the polygon into the mesh, and select the triangles inside it from one beside its loop
        static MeshFaceSelection cut(DMesh3 mesh, Polygon2d polygon)
        {
            var insert = new MeshInsertUVPolyCurve(mesh, polygon);
            if (!insert.Apply() || insert.Loops.Count == 0)
                throw new InvalidOperationException("CutPolygonFixture: the cut failed");
            insert.Simplify();
            EdgeLoop loop = insert.Loops[0];
            int seed = DMesh3.InvalidID;
            for (int i = 0; i < loop.EdgeCount && seed == DMesh3.InvalidID; ++i) {
                Index2i et = mesh.GetEdgeT(loop.Edges[i]);
                bool a = polygon.Contains(mesh.GetTriCentroid(et.a).xy), b = polygon.Contains(mesh.GetTriCentroid(et.b).xy);
                if (a != b)
                    seed = a ? et.a : et.b;
            }
            var edges = new HashSet<int>(loop.Edges);
            var inside = new MeshFaceSelection(mesh);
            inside.FloodFill(seed, null, eid => !edges.Contains(eid));
            return inside;
        }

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
            MeshFaceSelection inside = cut(mesh, shifted.Outer);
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
