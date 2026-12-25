using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR9.OpenContract.Containers
{
    [Trait("BugHunt", "OpenContract")]
    public class ContainersTests
    {
        // ---- helpers ----

        static void InTempDir(Action<string> body)
        {
            string dir = Path.Combine(Path.GetTempPath(), "g3_r9_containers_" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(dir);
            try {
                body(dir);
            } finally {
                Directory.Delete(dir, true);
            }
        }

        static DMesh3Builder ReadObj(string obj, string dir)
        {
            var reader = new OBJReader();
            reader.MTLFileSearchPaths.Add(dir);
            var builder = new DMesh3Builder();
            IOReadResult result = reader.Read(new StringReader(obj), new ReadOptions() { ReadMaterials = true }, builder);
            Assert.Equal(IOCode.Ok, result.code);
            return builder;
        }

        // the material of the (first) mesh that has a triangle with a corner at p
        static OBJMaterial MaterialAt(DMesh3Builder builder, Vector3d p)
        {
            for (int mi = 0; mi < builder.Meshes.Count; ++mi) {
                DMesh3 mesh = builder.Meshes[mi];
                foreach (int tid in mesh.TriangleIndices()) {
                    for (int j = 0; j < 3; ++j) {
                        if (mesh.GetTriVertex(tid, j) == p) {
                            Assert.True(builder.MaterialAssignment[mi] >= 0, "no material");
                            return (OBJMaterial)builder.Materials[builder.MaterialAssignment[mi]];
                        }
                    }
                }
            }
            throw new Exception("no triangle at " + p);
        }

        static DMesh3 OneTriangle(double x)
        {
            var mesh = new DMesh3(false, false, false, false);
            mesh.AppendVertex(new Vector3d(x, 0, 0));
            mesh.AppendVertex(new Vector3d(x + 1, 0, 0));
            mesh.AppendVertex(new Vector3d(x, 1, 0));
            mesh.AppendTriangle(0, 1, 2);
            return mesh;
        }

        // ---- 1: GenericMaterial.id is not unique (OBJReader gives Materials.Count, which stays when a name is replaced) ----

        // ---- 2: MeshBoundaryEdgeMidpoints.VertexCount is counted once, all other members follow the mesh ----

        // ---- 3: a file name with a blank whose first word also occurs in the command (line.IndexOf(tokens[1])) ----

        // ---- OpenContract ----

        // DenseUVMesh: "TriangleUVs has the same # of triangles as that mesh". The mesh has 1 triangle, with id 1; the writer reads
        // TriangleUVs[1], past the end, as (0,0,0)
        [Fact]
        public void DenseUVMesh_MeshWithDeletedTriangle_WritesTheUVsOfTheTriangle()
        {
            var mesh = new DMesh3(false, false, false, false);
            mesh.AppendVertex(new Vector3d(0, 0, 0));
            mesh.AppendVertex(new Vector3d(1, 0, 0));
            mesh.AppendVertex(new Vector3d(0, 1, 0));
            mesh.AppendVertex(new Vector3d(1, 1, 0));
            mesh.AppendTriangle(0, 1, 2);
            mesh.AppendTriangle(1, 3, 2);
            Assert.Equal(MeshResult.Ok, mesh.RemoveTriangle(0));
            Assert.Equal(1, mesh.TriangleCount);

            var uvs = new DenseUVMesh();
            uvs.AppendUV(new Vector2f(1, 0));
            uvs.AppendUV(new Vector2f(1, 1));
            uvs.AppendUV(new Vector2f(0, 1));
            uvs.TriangleUVs.Add(new Index3i(0, 1, 2));

            var writer = new StringWriter(CultureInfo.InvariantCulture);
            var meshes = new List<WriteMesh> { new WriteMesh(mesh) { UVs = uvs } };
            Assert.Equal(IOCode.Ok, new OBJWriter().Write(writer, meshes, WriteOptions.Defaults).code);
            // vertices 1, 2, 3 are written as 1, 2, 3
            Assert.Contains("f 1/1 3/2 2/3", writer.ToString());
        }
    }
}
