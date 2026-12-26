using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>Attributes that a reader or writer lost or changed without saying so (bug hunt wave T9, #3930).</summary>
    public class WriterAttributeFaultTests
    {
        // one triangle in the plane x = 0 with normal +x under a node scale
        [Theory]
        [InlineData(100, 0.01, 0.01)]
        [InlineData(-1000, 1, 0.001)]
        [InlineData(0.01, 100, 0.01)]
        [InlineData(-1000, 1e-5, 1e-5)]
        public void GltfNormalsFollowAStronglyAnisotropicNodeScale(double sx, double sy, double sz)
        {
            AssertNormalFollowsTheFace(ReadTriangle(FormattableString.Invariant($"\"scale\":[{sx},{sy},{sz}]")));
        }

        // the columns of a flattened node lie in one plane: its determinant is rounding noise, and the normals must follow the
        // triangles all the same
        [Fact]
        public void GltfNormalsFollowTheTrianglesOfAFlattenedNode()
        {
            var random = new Random(4228);
            int checkedFaces = 0;
            for (int k = 0; k < 200; ++k) {
                var a = new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
                var b = new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
                Vector3d c = (random.NextDouble() - 0.5) * a + (random.NextDouble() - 0.5) * b;
                DMesh3 mesh = ReadTriangle(FormattableString.Invariant(
                    $"\"matrix\":[{a.x:R},{a.y:R},{a.z:R},0,{b.x:R},{b.y:R},{b.z:R},0,{c.x:R},{c.y:R},{c.z:R},0,0,0,0,1]"));
                if (mesh.GetTriArea(0) > 1e-3) {
                    AssertNormalFollowsTheFace(mesh);
                    checkedFaces++;
                }
            }
            Assert.True(checkedFaces > 100);
        }

        static void AssertNormalFollowsTheFace(DMesh3 mesh)
        {
            Index3i t = mesh.GetTriangle(0);
            Vector3d a = mesh.GetVertex(t.a);
            Vector3d face = (mesh.GetVertex(t.b) - a).Cross(mesh.GetVertex(t.c) - a).Normalized;
            Vector3d normal = mesh.GetVertexNormal(t.a);
            Assert.True(face.Dot(normal) > 0.99, "normal " + normal + " of face " + face);
        }

        static DMesh3 ReadTriangle(string transform)
        {
            var data = new MemoryStream();
            var writer = new BinaryWriter(data);
            foreach (float f in new float[] { 0, 0, 0, 0, 1, 0, 0, 0, 1, 1, 0, 0, 1, 0, 0, 1, 0, 0 })
                writer.Write(f);
            string json = "{\"asset\":{\"version\":\"2.0\"},\"scene\":0,\"scenes\":[{\"nodes\":[0]}],\"nodes\":[{\"mesh\":0," + transform
                + "}],\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0,\"NORMAL\":1}}]}],\"accessors\":["
                + "{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"},{\"bufferView\":1,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"}],"
                + "\"bufferViews\":[{\"buffer\":0,\"byteLength\":36},{\"buffer\":0,\"byteOffset\":36,\"byteLength\":36}],"
                + "\"buffers\":[{\"byteLength\":72,\"uri\":\"data:application/octet-stream;base64," + Convert.ToBase64String(data.ToArray()) + "\"}]}";
            return Read(new MemoryStream(Encoding.UTF8.GetBytes(json)), "gltf");
        }

        static DMesh3 Read(Stream stream, string extension)
        {
            var reader = new StandardMeshReader();
            var builder = new DMesh3Builder();
            reader.MeshBuilder = builder;
            IOReadResult result = reader.Read(stream, extension, ReadOptions.Defaults);
            Assert.True(result.code == IOCode.Ok, result.message);
            return builder.Meshes[0];
        }

        // triangle k of the file has the attribute 10 + k and lies at x = k; one is stored twice
        [Theory]
        [InlineData(STLReader.Strategy.NoProcessing, 3)]
        [InlineData(STLReader.Strategy.IdenticalVertexWeld, 2)]
        [InlineData(STLReader.Strategy.AutoBestResult, 2)]
        public void StlTriangleAttributesStayWithTheirTriangles(STLReader.Strategy strategy, int triangles)
        {
            var data = new MemoryStream();
            var writer = new BinaryWriter(data);
            writer.Write(new byte[80]);
            writer.Write(3);
            int[] place = { 0, 0, 1 };
            for (int k = 0; k < 3; ++k) {
                float x = place[k] * 3;
                foreach (float f in new float[] { 0, 0, 1, x, 0, 0, x + 1, 0, 0, x, 1, 0 })
                    writer.Write(f);
                writer.Write((short)(10 + place[k]));
            }
            data.Position = 0;
            var reader = new STLReader { RebuildStrategy = strategy, WantPerTriAttribs = true };
            var builder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, reader.Read(new BinaryReader(data), ReadOptions.Defaults, builder).code);

            DMesh3 mesh = builder.Meshes[0];
            var attributes = (DVector<short>)builder.Metadata[0][STLReader.PerTriAttribMetadataName];
            Assert.Equal(triangles, mesh.TriangleCount);
            Assert.Equal(triangles, attributes.Length);
            foreach (int tid in mesh.TriangleIndices())
                Assert.Equal(10 + (mesh.GetTriCentroid(tid).x > 2 ? 1 : 0), attributes[tid]);
        }

        // two triangles with a crack of 1e-8, so that the weld by tolerance wins, and far away a closed part smaller than the
        // tolerance, which that weld collapses and the reader puts back: every triangle keeps its attribute
        [Fact]
        public void StlTriangleAttributesStayWithARestoredPart()
        {
            var corners = new List<Vector3f[]> {
                new[] { new Vector3f(0, 0, 0), new Vector3f(1, 0, 0), new Vector3f(0, 1, 0) },
                new[] { new Vector3f(1, 1e-8f, 0), new Vector3f(1, 1, 0), new Vector3f(1e-8f, 1, 0) },
            };
            const float h = 2e-7f;
            Vector3f o = new Vector3f(0, 0, 0.01f), x = o + new Vector3f(h, 0, 0), y = o + new Vector3f(0, h, 0), z = o + new Vector3f(0, 0, h);
            foreach (Vector3f[] t in new[] { new[] { o, y, x }, new[] { o, x, z }, new[] { o, z, y }, new[] { x, y, z } })
                corners.Add(new[] { t[0], t[1], t[2] });
            var data = new MemoryStream();
            var writer = new BinaryWriter(data);
            writer.Write(new byte[80]);
            writer.Write(corners.Count);
            for (int k = 0; k < corners.Count; ++k) {
                writer.Write(0f); writer.Write(0f); writer.Write(1f);
                foreach (Vector3f v in corners[k]) {
                    writer.Write(v.x); writer.Write(v.y); writer.Write(v.z);
                }
                writer.Write((short)(10 + k));
            }
            data.Position = 0;
            var reader = new STLReader { RebuildStrategy = STLReader.Strategy.AutoBestResult, WantPerTriAttribs = true };
            var builder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, reader.Read(new BinaryReader(data), ReadOptions.Defaults, builder).code);

            DMesh3 mesh = builder.Meshes[0];
            var attributes = (DVector<short>)builder.Metadata[0][STLReader.PerTriAttribMetadataName];
            Assert.Equal(corners.Count, mesh.TriangleCount);
            Assert.Equal(corners.Count, attributes.Length);
            foreach (int tid in mesh.TriangleIndices()) {
                Vector3d centroid = mesh.GetTriCentroid(tid);
                Vector3f[] source = corners[attributes[tid] - 10];
                Assert.True(centroid.Distance(((Vector3d)source[0] + (Vector3d)source[1] + (Vector3d)source[2]) / 3) < 2e-8, "triangle " + tid);
            }
        }

        [Fact]
        public void ObjUnusedForeignMaterialChangesNothing()
        {
            string mtl = Path.GetTempFileName();
            try {
                var write = new WriteMesh(Triangle(false)) {
                    Materials = new List<GenericMaterial> { new OBJMaterial { name = "used" }, new OtherMaterial { name = "unused" } },
                    TriToMaterialMap = new ConstantIndexMap(0)
                };
                WriteOptions options = WriteOptions.Defaults;
                options.bWriteMaterials = true;
                options.MaterialFilePath = mtl;
                IOWriteResult result = new OBJWriter { OpenStreamF = (p) => File.Create(p), CloseStreamF = (s) => s.Dispose() }
                    .Write(new StringWriter(), new List<WriteMesh> { write }, options);

                Assert.Equal(IOCode.Ok, result.code);
                Assert.DoesNotContain("default material", result.message);
                Assert.DoesNotContain("newmtl default", File.ReadAllText(mtl));
            } finally {
                File.Delete(mtl);
            }
        }

        [Fact]
        public void ObjForeignMaterialKeepsTheDefinitionOfItsNamesake()
        {
            string mtl = Path.GetTempFileName();
            try {
                WriteMesh Mesh(GenericMaterial material) => new WriteMesh(Triangle(false)) {
                    Materials = new List<GenericMaterial> { material }, TriToMaterialMap = new ConstantIndexMap(0)
                };
                WriteOptions options = WriteOptions.Defaults;
                options.bWriteMaterials = true;
                options.MaterialFilePath = mtl;
                var text = new StringWriter();
                IOWriteResult result = new OBJWriter { OpenStreamF = (p) => File.Create(p), CloseStreamF = (s) => s.Dispose() }
                    .Write(text, new List<WriteMesh> { Mesh(new OBJMaterial { name = "steel" }), Mesh(new OtherMaterial { name = "steel" }) }, options);

                Assert.Equal(IOCode.Ok, result.code);
                Assert.DoesNotContain("default material", result.message);
                Assert.DoesNotContain("usemtl default", text.ToString());
            } finally {
                File.Delete(mtl);
            }
        }

        static DMesh3 Triangle(bool attributes)
        {
            var mesh = new DMesh3(attributes, attributes, attributes, false);
            for (int k = 0; k < 3; ++k) {
                var vertex = new NewVertexInfo(new Vector3d(k == 1 ? 1 : 0, k == 2 ? 1 : 0, 0));
                if (attributes) {
                    vertex.bHaveN = vertex.bHaveC = vertex.bHaveUV = true;
                    vertex.n = new Vector3f(0, 0, 5e-8f);
                    vertex.c = new Vector3f(1, 0, 0);
                }
                mesh.AppendVertex(vertex);
            }
            mesh.AppendTriangle(0, 1, 2);
            return mesh;
        }

        [Fact]
        public void GlbWritesAUnitNormalForAVeryShortOne()
        {
            var stream = new MemoryStream();
            Assert.Equal(IOCode.Ok, new GLTFWriter().WriteGLB(stream, new List<WriteMesh> { new WriteMesh(Triangle(true)) },
                new WriteOptions { bPerVertexNormals = true }).code);
            stream.Position = 0;
            Assert.Equal(new Vector3f(0, 0, 1), Read(stream, "glb").GetVertexNormal(0));
        }

        [Fact]
        public void ObjMaterialOfAnotherTypeIsNotReferencedWithoutADefinition()
        {
            string mtl = Path.GetTempFileName();
            try {
                var write = new WriteMesh(Triangle(false)) {
                    Materials = new List<GenericMaterial> { new OtherMaterial { name = "steel" } },
                    TriToMaterialMap = new ConstantIndexMap(0)
                };
                WriteOptions options = WriteOptions.Defaults;
                options.bWriteMaterials = true;
                options.MaterialFilePath = mtl;
                var text = new StringWriter();
                IOWriteResult result = new OBJWriter { OpenStreamF = (p) => File.Create(p), CloseStreamF = (s) => s.Dispose() }
                    .Write(text, new List<WriteMesh> { write }, options);

                Assert.Equal(IOCode.Ok, result.code);
                Assert.Contains("default material", result.message);
                string materials = File.ReadAllText(mtl);
                Assert.Contains("usemtl ", text.ToString());
                foreach (string line in text.ToString().Split('\n'))
                    if (line.StartsWith("usemtl ", StringComparison.Ordinal))
                        Assert.Contains("newmtl " + line.Substring(7).Trim(), materials);
            } finally {
                File.Delete(mtl);
            }
        }

        class OtherMaterial : GenericMaterial
        {
            public override Vector3f DiffuseColor { get; set; }
            public override float Alpha { get; set; }
        }

        [Theory]
        [InlineData(true, false, true)]
        [InlineData(false, true, true)]
        [InlineData(true, true, false)]
        public void PlySaysWhichAttributesItLeavesOut(bool first, bool second, bool message)
        {
            var meshes = new List<WriteMesh> { new WriteMesh(Triangle(first)), new WriteMesh(Triangle(second)) };
            var options = new WriteOptions { bPerVertexNormals = true, bPerVertexColors = true, bPerVertexUVs = true, RealPrecisionDigits = 15 };
            var ascii = new PLYWriter().Write(new StringWriter(), meshes, options);
            var binary = new PLYWriter().Write(new BinaryWriter(new MemoryStream()), meshes, options);
            foreach (IOWriteResult result in new[] { ascii, binary }) {
                Assert.Equal(IOCode.Ok, result.code);
                Assert.Equal(message, result.message.Contains("normals, colors, UVs are not written"));
            }
        }
    }
}
