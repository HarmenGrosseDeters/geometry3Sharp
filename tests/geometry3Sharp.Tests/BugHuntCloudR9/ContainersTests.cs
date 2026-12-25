using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR9.Containers
{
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

        // The same library named twice (eg two OBJ files joined): both materials get id 2, the red triangle comes out blue
        [Fact]
        public void MaterialIds_LibraryNamedTwice_EveryTriangleKeepsItsMaterial()
        {
            InTempDir(dir => {
                File.WriteAllText(Path.Combine(dir, "m.mtl"), "newmtl red\nKd 1 0 0\nnewmtl blue\nKd 0 0 1\n");
                string obj = "mtllib m.mtl\nmtllib m.mtl\n"
                    + "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 5 0 0\nv 6 0 0\nv 5 1 0\n"
                    + "usemtl red\nf 1 2 3\nusemtl blue\nf 4 5 6\n";
                DMesh3Builder builder = ReadObj(obj, dir);
                Assert.Equal(new Vector3f(0, 0, 1), MaterialAt(builder, new Vector3d(5, 0, 0)).DiffuseColor);
                Assert.Equal(new Vector3f(1, 0, 0), MaterialAt(builder, new Vector3d(0, 0, 0)).DiffuseColor);
                Assert.Equal(2, builder.Meshes.Count);      // one mesh per used material
            });
        }


        // ---- 2: MeshBoundaryEdgeMidpoints.VertexCount is counted once, all other members follow the mesh ----

        // Closing a tetrahedron leaves the 3 boundary edges of the far triangle. The rebuilt tree holds 6 entries, 3 of them
        // edge 0, an interior edge
        [Fact]
        public void BoundaryEdgeMidpoints_MeshEdited_RebuiltTreeFindsBoundaryEdge()
        {
            var mesh = new DMesh3(false, false, false, false);
            int a = mesh.AppendVertex(new Vector3d(0, 0, 0)), b = mesh.AppendVertex(new Vector3d(1, 0, 0));
            int c = mesh.AppendVertex(new Vector3d(0, 1, 0)), d = mesh.AppendVertex(new Vector3d(0, 0, 1));
            mesh.AppendTriangle(a, c, b);
            mesh.AppendTriangle(a, b, d);
            mesh.AppendTriangle(b, c, d);
            int f0 = mesh.AppendVertex(new Vector3d(10, 0, 0)), f1 = mesh.AppendVertex(new Vector3d(11, 0, 0));
            int f2 = mesh.AppendVertex(new Vector3d(10, 2, 0));
            mesh.AppendTriangle(f0, f1, f2);

            var points = new MeshBoundaryEdgeMidpoints(mesh);
            var tree = new PointAABBTree3(points);
            Assert.True(mesh.AppendTriangle(c, a, d) >= 0);
            tree.Build();       // as PointAABBTree3 asks for after a change

            // brute force: the nearest midpoint of an edge with one triangle
            var p = new Vector3d(0, 0.5, 0);
            int expected = -1, count = 0;
            double best = double.MaxValue;
            for (int eid = 0; eid < mesh.MaxEdgeID; ++eid) {
                if (mesh.IsEdge(eid) == false || mesh.GetEdgeT(eid).b != DMesh3.InvalidID)
                    continue;
                ++count;
                Index2i ev = mesh.GetEdgeV(eid);
                double dist = (0.5 * (mesh.GetVertex(ev.a) + mesh.GetVertex(ev.b))).DistanceSquared(p);
                if (dist < best) {
                    best = dist;
                    expected = eid;
                }
            }
            Assert.Equal(3, count);
            Assert.Equal(100.25, best, 9);      // midpoint (10, 1, 0)

            Assert.Equal(expected, tree.FindNearestPoint(p));
            Assert.Equal(count, points.VertexCount);
        }


        // ---- 3: a file name with a blank whose first word also occurs in the command (line.IndexOf(tokens[1])) ----

        [Fact]
        public void MaterialMapPath_FirstWordIsPartOfTheCommand_PathIsTheFileName()
        {
            InTempDir(dir => {
                File.WriteAllText(Path.Combine(dir, "m.mtl"), "newmtl stone\nKd 1 1 0\nmap_Kd stone map.png\nbump bump map.png\n");
                DMesh3Builder builder = ReadObj("mtllib m.mtl\nv 0 0 0\nv 1 0 0\nv 0 1 0\nusemtl stone\nf 1 2 3\n", dir);
                OBJMaterial stone = MaterialAt(builder, new Vector3d(0, 0, 0));
                Assert.Equal("stone map.png", stone.map_Kd);
                Assert.Equal("bump map.png", stone.bump);
            });
        }


        // ---- OpenContract ----

        // DenseUVMesh: "TriangleUVs has the same # of triangles as that mesh". The mesh has 1 triangle, with id 1; the writer reads
        // TriangleUVs[1], past the end, as (0,0,0)
        [Fact]
        [Trait("Kind", "OpenContract")]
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

        // Two different materials with one name (parts from two files, both "default"): two "newmtl default", both parts read back blue
        [Fact]
        [Trait("Kind", "OpenContract")]
        public void Materials_TwoWithTheSameName_RoundTripKeepsBothColors()
        {
            InTempDir(dir => {
                var red = new OBJMaterial() { name = "default", Kd = new Vector3f(1, 0, 0) };
                var blue = new OBJMaterial() { name = "default", Kd = new Vector3f(0, 0, 1) };
                var meshes = new List<WriteMesh> {
                    new WriteMesh(OneTriangle(0)) { Materials = new List<GenericMaterial> { red }, TriToMaterialMap = new ConstantIndexMap(0) },
                    new WriteMesh(OneTriangle(5)) { Materials = new List<GenericMaterial> { blue }, TriToMaterialMap = new ConstantIndexMap(0) }
                };
                WriteOptions options = WriteOptions.Defaults;
                options.bWriteMaterials = true;
                options.MaterialFilePath = Path.Combine(dir, "m.mtl");
                var writer = new StringWriter(CultureInfo.InvariantCulture);
                Assert.Equal(IOCode.Ok, new OBJWriter().Write(writer, meshes, options).code);

                DMesh3Builder builder = ReadObj(writer.ToString(), dir);
                Assert.Equal(new Vector3f(0, 0, 1), MaterialAt(builder, new Vector3d(5, 0, 0)).DiffuseColor);
                Assert.Equal(new Vector3f(1, 0, 0), MaterialAt(builder, new Vector3d(0, 0, 0)).DiffuseColor);
            });
        }
    }
}
