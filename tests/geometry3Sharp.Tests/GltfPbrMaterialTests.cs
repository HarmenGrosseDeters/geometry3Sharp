using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text;
using g3;
using Xunit;
using static geometry3Sharp.Tests.MeshFormatTestUtil;

namespace geometry3Sharp.Tests
{
    public class GltfPbrMaterialTests
    {
        sealed class FuncIndexMap : IIndexMap
        {
            private readonly Func<int, int> _map;
            public FuncIndexMap(Func<int, int> map) { _map = map; }
            public int this[int index] => _map(index);
        }

        static readonly float[] TriPositions = { 0, 0, 0, 1, 0, 0, 0, 1, 0 };

        static string SingleTriangleGltf(string materialsAndRefs)
        {
            byte[] buf = new byte[TriPositions.Length * 4];
            Buffer.BlockCopy(TriPositions, 0, buf, 0, buf.Length);
            string uri = "data:application/octet-stream;base64," + Convert.ToBase64String(buf);
            return "{\"asset\":{\"version\":\"2.0\"},"
                + "\"buffers\":[{\"byteLength\":" + buf.Length + ",\"uri\":\"" + uri + "\"}],"
                + "\"bufferViews\":[{\"buffer\":0,\"byteLength\":" + buf.Length + "}],"
                + "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"}],"
                + "\"nodes\":[{\"mesh\":0}],"
                + materialsAndRefs + "}";
        }

        static PbrMaterial MakeSampleOpaque(string name)
        {
            return new PbrMaterial
            {
                name = name,
                BaseColorFactor = new Vector4f(0.2f, 0.5f, 0.8f, 1.0f),
                MetallicFactor = 0.8f,
                RoughnessFactor = 0.25f,
                EmissiveFactor = new Vector3f(0.1f, 0.2f, 0.3f),
                AlphaMode = PbrAlphaMode.Opaque,
                AlphaCutoff = 0.5f,
                DoubleSided = false,
                BaseColorTextureUri = "albedo.png",
                MetallicRoughnessTextureUri = "mr.png",
                NormalTextureUri = "normal.png",
                OcclusionTextureUri = "ao.png",
                EmissiveTextureUri = "emissive.png"
            };
        }

        [Fact]
        public void PbrMaterial_Defaults_And_Clone_AreIndependent()
        {
            PbrMaterial def = new PbrMaterial();
            Assert.Equal(GenericMaterial.KnownMaterialTypes.glTF_PBR_Format, def.Type);
            Assert.Equal(-1, def.id);
            Assert.Equal(Vector4f.One, def.BaseColorFactor);
            Assert.Equal(1.0f, def.MetallicFactor);
            Assert.Equal(1.0f, def.RoughnessFactor);
            Assert.Equal(Vector3f.Zero, def.EmissiveFactor);
            Assert.Equal(PbrAlphaMode.Opaque, def.AlphaMode);
            Assert.Equal(0.5f, def.AlphaCutoff);
            Assert.False(def.DoubleSided);
            Assert.Null(def.BaseColorTextureUri);
            Assert.Null(def.BaseColorImage);
            Assert.Null(def.MetallicRoughnessImage);
            Assert.Null(def.NormalImage);
            Assert.Null(def.OcclusionImage);
            Assert.Null(def.EmissiveImage);

            def.DiffuseColor = new Vector3f(0.25f, 0.5f, 0.75f);
            def.Alpha = 0.4f;
            Assert.Equal(new Vector4f(0.25f, 0.5f, 0.75f, 0.4f), def.BaseColorFactor);
            Assert.Equal(new Vector3f(0.25f, 0.5f, 0.75f), def.DiffuseColor);
            Assert.Equal(0.4f, def.Alpha);

            PbrMaterial orig = MakeSampleOpaque("metal");
            orig.id = 7;
            orig.BaseColorImage = new PbrImageData(new byte[] { 1, 2, 3, 4 }, "image/png", "albedo");
            orig.EmissiveImage = new PbrImageData(new byte[] { 5, 6, 7 }, "image/jpeg", "emit");
            PbrMaterial copy = orig.Clone();
            Assert.NotSame(orig, copy);
            Assert.Equal(7, copy.id);
            Assert.Equal("metal", copy.name);
            Assert.Equal(orig.BaseColorFactor, copy.BaseColorFactor);
            Assert.Equal(orig.MetallicFactor, copy.MetallicFactor);
            Assert.Equal(orig.RoughnessFactor, copy.RoughnessFactor);
            Assert.Equal(orig.EmissiveFactor, copy.EmissiveFactor);
            Assert.Equal(orig.AlphaMode, copy.AlphaMode);
            Assert.Equal(orig.AlphaCutoff, copy.AlphaCutoff);
            Assert.Equal(orig.DoubleSided, copy.DoubleSided);
            Assert.Equal(orig.BaseColorTextureUri, copy.BaseColorTextureUri);
            Assert.Equal(orig.MetallicRoughnessTextureUri, copy.MetallicRoughnessTextureUri);
            Assert.Equal(orig.NormalTextureUri, copy.NormalTextureUri);
            Assert.Equal(orig.OcclusionTextureUri, copy.OcclusionTextureUri);
            Assert.Equal(orig.EmissiveTextureUri, copy.EmissiveTextureUri);
            Assert.NotNull(copy.BaseColorImage);
            Assert.NotSame(orig.BaseColorImage, copy.BaseColorImage);
            Assert.NotSame(orig.BaseColorImage.Bytes, copy.BaseColorImage.Bytes);
            Assert.Equal(orig.BaseColorImage.Bytes, copy.BaseColorImage.Bytes);
            Assert.Equal("image/png", copy.BaseColorImage.MimeType);
            Assert.Equal("albedo", copy.BaseColorImage.Name);
            Assert.Equal(orig.EmissiveImage.Bytes, copy.EmissiveImage.Bytes);

            copy.name = "mutated";
            copy.BaseColorFactor = Vector4f.Zero;
            copy.BaseColorTextureUri = "other.png";
            copy.BaseColorImage.Bytes[0] = 99;
            Assert.Equal("metal", orig.name);
            Assert.Equal(0.2f, orig.BaseColorFactor.x);
            Assert.Equal("albedo.png", orig.BaseColorTextureUri);
            Assert.Equal(1, orig.BaseColorImage.Bytes[0]);
        }

        [Fact]
        public void GLTFWriter_DefaultOutput_IsBitIdentical_WithOrWithoutPbrMaterial()
        {
            DMesh3 sphere = AttributeSphere(new Vector3d(1, 2, 3));
            WriteOptions opts = AllAttributes(true);
            Assert.False(opts.bWriteMaterials);

            PbrMaterial ignoredMat = MakeSampleOpaque("ignored");
            ignoredMat.BaseColorImage = new PbrImageData(new byte[] { 137, 80, 78, 71, 13, 10, 26, 10 }, "image/png", "ignored");

            byte[] plainGlb;
            using (MemoryStream ms = new MemoryStream())
            {
                IOWriteResult res = new GLTFWriter().WriteGLB(ms, new List<WriteMesh> { new WriteMesh(sphere, "s") }, opts);
                Assert.Equal(IOCode.Ok, res.code);
                plainGlb = ms.ToArray();
            }

            byte[] withMatDefaultGlb;
            using (MemoryStream ms = new MemoryStream())
            {
                WriteMesh wm = new WriteMesh(sphere, "s")
                {
                    Materials = new List<GenericMaterial> { ignoredMat }
                };
                IOWriteResult res = new GLTFWriter().WriteGLB(ms, new List<WriteMesh> { wm }, opts);
                Assert.Equal(IOCode.Ok, res.code);
                withMatDefaultGlb = ms.ToArray();
            }

            Assert.Equal(plainGlb, withMatDefaultGlb);
            uint jsonLen = BitConverter.ToUInt32(plainGlb, 12);
            string json = Encoding.UTF8.GetString(plainGlb, 20, (int)jsonLen);
            Assert.DoesNotContain("\"materials\"", json);
            Assert.DoesNotContain("\"images\"", json);

            StringWriter plainSw = new StringWriter();
            Assert.Equal(IOCode.Ok, new GLTFWriter().WriteGLTF(plainSw, new List<WriteMesh> { new WriteMesh(sphere, "s") }, AllAttributes(false)).code);
            StringWriter withMatSw = new StringWriter();
            WriteMesh wmGltf = new WriteMesh(sphere, "s")
            {
                Materials = new List<GenericMaterial> { ignoredMat }
            };
            Assert.Equal(IOCode.Ok, new GLTFWriter().WriteGLTF(withMatSw, new List<WriteMesh> { wmGltf }, AllAttributes(false)).code);
            string plainText = plainSw.ToString();
            Assert.Equal(plainText, withMatSw.ToString());
            Assert.DoesNotContain("\"materials\"", plainText);
            Assert.DoesNotContain("\"images\"", plainText);
        }

        [Fact]
        public void GLTFWriter_And_GLTFReader_PbrMaterial_GlbRoundTrip()
        {
            DMesh3 a = AttributeSphere(Vector3d.Zero);
            DMesh3 b = AttributeSphere(new Vector3d(4, 0, 0));
            DMesh3 c = AttributeSphere(new Vector3d(8, 0, 0));

            PbrMaterial matA = MakeSampleOpaque("steel");
            PbrMaterial matB = new PbrMaterial
            {
                name = "foliage",
                BaseColorFactor = new Vector4f(0.1f, 0.7f, 0.2f, 0.9f),
                MetallicFactor = 0.0f,
                RoughnessFactor = 0.65f,
                AlphaMode = PbrAlphaMode.Mask,
                AlphaCutoff = 0.35f,
                DoubleSided = true,
                BaseColorTextureUri = "albedo.png" // shared URI verifies deterministic deduplication
            };
            PbrMaterial matC = new PbrMaterial
            {
                name = "glass",
                BaseColorFactor = new Vector4f(0.9f, 0.95f, 1.0f, 0.25f),
                MetallicFactor = 0.0f,
                RoughnessFactor = 0.05f,
                AlphaMode = PbrAlphaMode.Blend,
                DoubleSided = true
            };

            List<WriteMesh> inputs = new List<WriteMesh>
            {
                new WriteMesh(a, "a") { Materials = new List<GenericMaterial> { matA } },
                new WriteMesh(b, "b") { Materials = new List<GenericMaterial> { matB } },
                new WriteMesh(c, "c") { Materials = new List<GenericMaterial> { matC } }
            };

            byte[] glb;
            using (MemoryStream ms = new MemoryStream())
            {
                GLTFWriter writer = new GLTFWriter { WriteMaterials = true };
                IOWriteResult wr = writer.WriteGLB(ms, inputs, AllAttributes(true));
                Assert.Equal(IOCode.Ok, wr.code);
                glb = ms.ToArray();
            }

            // Default reader ignores materials
            DMesh3Builder defaultBuilder = new DMesh3Builder();
            IOReadResult dr = new GLTFReader().Read(new MemoryStream(glb), ReadOptions.Defaults, defaultBuilder);
            Assert.Equal(IOCode.Ok, dr.code);
            Assert.Empty(defaultBuilder.Materials);
            Assert.All(defaultBuilder.MaterialAssignment, id => Assert.Equal(-1, id));

            // Opt-in reader via GLTFReader.ReadMaterials
            DMesh3Builder builder = new DMesh3Builder();
            IOReadResult rr = new GLTFReader { ReadMaterials = true }.Read(new MemoryStream(glb), ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, rr.code);
            Assert.Equal(3, builder.Meshes.Count);
            Assert.Equal(3, builder.Materials.Count);

            for (int i = 0; i < 3; ++i)
            {
                Assert.True(builder.Meshes[i].CheckValidity(false, FailMode.ReturnOnly));
                Assert.True(builder.Meshes[i].IsClosed());
                Assert.Equal(i, builder.MaterialAssignment[i]);
            }
            AssertSameTopology(a, builder.Meshes[0]);
            Assert.True(MaxPositionError(a, builder.Meshes[0]) < 1e-6);

            PbrMaterial rA = Assert.IsType<PbrMaterial>(builder.Materials[0]);
            Assert.Equal("steel", rA.name);
            Assert.Equal(0.2f, rA.BaseColorFactor.x, 5);
            Assert.Equal(0.5f, rA.BaseColorFactor.y, 5);
            Assert.Equal(0.8f, rA.BaseColorFactor.z, 5);
            Assert.Equal(1.0f, rA.BaseColorFactor.w, 5);
            Assert.Equal(0.8f, rA.MetallicFactor, 5);
            Assert.Equal(0.25f, rA.RoughnessFactor, 5);
            Assert.Equal(0.1f, rA.EmissiveFactor.x, 5);
            Assert.Equal(0.2f, rA.EmissiveFactor.y, 5);
            Assert.Equal(0.3f, rA.EmissiveFactor.z, 5);
            Assert.Equal(PbrAlphaMode.Opaque, rA.AlphaMode);
            Assert.False(rA.DoubleSided);
            Assert.Equal("albedo.png", rA.BaseColorTextureUri);
            Assert.Equal("mr.png", rA.MetallicRoughnessTextureUri);
            Assert.Equal("normal.png", rA.NormalTextureUri);
            Assert.Equal("ao.png", rA.OcclusionTextureUri);
            Assert.Equal("emissive.png", rA.EmissiveTextureUri);

            PbrMaterial rB = Assert.IsType<PbrMaterial>(builder.Materials[1]);
            Assert.Equal("foliage", rB.name);
            Assert.Equal(PbrAlphaMode.Mask, rB.AlphaMode);
            Assert.Equal(0.35f, rB.AlphaCutoff, 5);
            Assert.True(rB.DoubleSided);
            Assert.Equal("albedo.png", rB.BaseColorTextureUri);

            PbrMaterial rC = Assert.IsType<PbrMaterial>(builder.Materials[2]);
            Assert.Equal("glass", rC.name);
            Assert.Equal(PbrAlphaMode.Blend, rC.AlphaMode);
            Assert.True(rC.DoubleSided);
            Assert.Equal(0.25f, rC.BaseColorFactor.w, 5);

            // Opt-in via ReadOptions.ReadMaterials also works
            DMesh3Builder optBuilder = new DMesh3Builder();
            ReadOptions ro = ReadOptions.Defaults;
            ro.ReadMaterials = true;
            IOReadResult orr = StandardMeshReader.ReadFile(new MemoryStream(glb), "glb", ro, optBuilder);
            Assert.Equal(IOCode.Ok, orr.code);
            Assert.Equal(3, optBuilder.Materials.Count);
        }

        [Fact]
        public void GLTFWriter_And_GLTFReader_PbrMaterial_GltfEmbeddedRoundTrip()
        {
            DMesh3 mesh = AttributeSphere(new Vector3d(-2, 1, 3));
            PbrMaterial mat = MakeSampleOpaque("embedded_mat");
            WriteOptions opts = AllAttributes(false);
            opts.bWriteMaterials = true;

            StringWriter sw = new StringWriter();
            IOWriteResult wr = new GLTFWriter().WriteGLTF(sw, new List<WriteMesh> {
                new WriteMesh(mesh, "part") { Materials = new List<GenericMaterial> { mat } }
            }, opts);
            Assert.Equal(IOCode.Ok, wr.code);

            byte[] utf8 = Encoding.UTF8.GetBytes(sw.ToString());
            DMesh3Builder builder = new DMesh3Builder();
            IOReadResult rr = new GLTFReader { ReadMaterials = true }.Read(new MemoryStream(utf8), ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, rr.code);
            Assert.Single(builder.Meshes);
            Assert.True(builder.Meshes[0].CheckValidity(false, FailMode.ReturnOnly));
            PbrMaterial readMat = Assert.IsType<PbrMaterial>(Assert.Single(builder.Materials));
            Assert.Equal("embedded_mat", readMat.name);
            Assert.Equal(0.8f, readMat.MetallicFactor, 5);
            Assert.Equal("normal.png", readMat.NormalTextureUri);
        }

        [Fact]
        public void GLTFWriter_MultiMaterialGroups_WritesPrimitives_AndReaderWarns()
        {
            DMesh3 mesh = AttributeSphere(Vector3d.Zero);
            int half = mesh.TriangleCount / 2;
            HashSet<int> firstHalf = new HashSet<int>(mesh.TriangleIndices().Take(half));
            PbrMaterial m0 = new PbrMaterial { name = "m0", MetallicFactor = 0.2f };
            PbrMaterial m1 = new PbrMaterial { name = "m1", MetallicFactor = 0.9f };
            WriteMesh wm = new WriteMesh(mesh, "split")
            {
                Materials = new List<GenericMaterial> { m0, m1 },
                TriToMaterialMap = new FuncIndexMap(tid => firstHalf.Contains(tid) ? 0 : 1)
            };

            byte[] glb;
            using (MemoryStream ms = new MemoryStream())
            {
                IOWriteResult wr = new GLTFWriter { WriteMaterials = true }.WriteGLB(ms, new List<WriteMesh> { wm }, WriteOptions.Defaults);
                Assert.Equal(IOCode.Ok, wr.code);
                glb = ms.ToArray();
            }

            List<string> warnings = new List<string>();
            GLTFReader reader = new GLTFReader { ReadMaterials = true };
            reader.warningEvent += (msg, _) => warnings.Add(msg);
            DMesh3Builder builder = new DMesh3Builder();
            IOReadResult rr = reader.Read(new MemoryStream(glb), ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, rr.code);
            Assert.Equal(2, builder.Materials.Count);
            Assert.Single(builder.Meshes);
            Assert.Equal(mesh.TriangleCount, builder.Meshes[0].TriangleCount);
            Assert.True(builder.Meshes[0].HasTriangleGroups);
            Assert.Equal(0, builder.MaterialAssignment[0]);
            Assert.Contains(warnings, w => w.Contains("multiple distinct materials"));
        }

        [Theory]
        [InlineData("\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":5}]}],\"materials\":[{\"name\":\"ok\"}]")]
        [InlineData("\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":-1}]}],\"materials\":[{\"name\":\"ok\"}]")]
        [InlineData("\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":0}]}],\"materials\":[null]")]
        [InlineData("\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":0}]}],\"materials\":[{\"pbrMetallicRoughness\":{\"metallicFactor\":1e400}}]")]
        [InlineData("\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":0}]}],\"materials\":[{\"pbrMetallicRoughness\":{\"roughnessFactor\":1e50}}]")]
        [InlineData("\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":0}]}],\"materials\":[{\"pbrMetallicRoughness\":{\"baseColorFactor\":[1,2,3]}}]")]
        [InlineData("\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":0}]}],\"materials\":[{\"pbrMetallicRoughness\":{\"baseColorFactor\":[1,2]}}]")]
        [InlineData("\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":0}]}],\"materials\":[{\"emissiveFactor\":[1,2]}]")]
        [InlineData("\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":0}]}],\"materials\":[{\"alphaCutoff\":-0.1}]")]
        [InlineData("\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":0}]}],\"materials\":[{\"pbrMetallicRoughness\":{\"metallicFactor\":\"bad\"}}]")]
        [InlineData("\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":0}]}],\"materials\":[{\"normalTexture\":{\"index\":3}}]")]
        [InlineData("\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0}}]}],\"materials\":{}")]
        [InlineData("\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":0}]}],\"materials\":[{\"name\":\"ok\"}],\"textures\":{}")]
        [InlineData("\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":0}]}],\"materials\":[{\"name\":\"ok\"}],\"images\":{}")]
        [InlineData("\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":0}]}],\"materials\":[{\"doubleSided\":\"true\"}]")]
        [InlineData("\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":0}]}],\"materials\":[{\"doubleSided\":1}]")]
        [InlineData("\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":0}]}],\"materials\":[{\"alphaMode\":1}]")]
        [InlineData("\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":0}]}],\"materials\":[{\"pbrMetallicRoughness\":{\"baseColorTexture\":{\"index\":0}}}],\"textures\":[{\"source\":5}],\"images\":[]")]
        public void GLTFReader_CorruptPbrMaterials_WarnAndKeepMesh(string snippet)
        {
            string json = SingleTriangleGltf(snippet);
            List<string> warnings = new List<string>();
            GLTFReader reader = new GLTFReader { ReadMaterials = true };
            reader.warningEvent += (msg, _) => warnings.Add(msg);
            DMesh3Builder builder = new DMesh3Builder();
            IOReadResult res = reader.Read(
                new MemoryStream(Encoding.UTF8.GetBytes(json)), ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, res.code);
            DMesh3 mesh = Assert.Single(builder.Meshes);
            Assert.Equal(1, mesh.TriangleCount);
            Assert.NotEmpty(warnings);
        }

        [Fact]
        public void GLTFReader_EmbeddedBufferViewImage_AndUnsupportedTextureFeatures_WarnAndKeepMesh()
        {
            string snippet = "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":0}]}],"
                + "\"materials\":[{\"name\":\"textured\",\"pbrMetallicRoughness\":{\"baseColorTexture\":{\"index\":0,\"texCoord\":1,\"extensions\":{\"KHR_texture_transform\":{\"scale\":[2,2]}}}}}],"
                + "\"textures\":[{\"source\":0}],"
                + "\"images\":[{\"bufferView\":0,\"mimeType\":\"image/png\",\"name\":\"embedded_png\"}]";
            string json = SingleTriangleGltf(snippet);
            byte[] expected = new byte[TriPositions.Length * 4];
            Buffer.BlockCopy(TriPositions, 0, expected, 0, expected.Length);

            List<string> warnings = new List<string>();
            GLTFReader reader = new GLTFReader { ReadMaterials = true };
            reader.warningEvent += (msg, _) => warnings.Add(msg);
            DMesh3Builder builder = new DMesh3Builder();
            IOReadResult res = reader.Read(new MemoryStream(Encoding.UTF8.GetBytes(json)), ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, res.code);
            Assert.Single(builder.Meshes);
            PbrMaterial mat = Assert.IsType<PbrMaterial>(Assert.Single(builder.Materials));
            Assert.Equal("textured", mat.name);
            Assert.Null(mat.BaseColorTextureUri);
            Assert.NotNull(mat.BaseColorImage);
            Assert.Equal("image/png", mat.BaseColorImage.MimeType);
            Assert.Equal("embedded_png", mat.BaseColorImage.Name);
            Assert.Equal(expected, mat.BaseColorImage.Bytes);
            Assert.DoesNotContain(warnings, w => w.Contains("bufferView") && w.Contains("not read"));
            Assert.Contains(warnings, w => w.Contains("texCoord"));
            Assert.Contains(warnings, w => w.Contains("KHR_texture_transform"));
        }

        [Fact]
        public void GLTFWriter_TexturedMaterialWithoutUVs_ReturnsWriterError()
        {
            DMesh3 noUvMesh = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 3 }.Generate().MakeDMesh();
            noUvMesh.DiscardVertexUVs();
            PbrMaterial texMat = new PbrMaterial { name = "tex", BaseColorTextureUri = "albedo.png" };

            using (MemoryStream ms = new MemoryStream())
            {
                WriteOptions opts = WriteOptions.Defaults;
                opts.bWriteMaterials = true;
                opts.bPerVertexUVs = true;
                IOWriteResult res = new GLTFWriter().WriteGLB(ms, new List<WriteMesh> {
                    new WriteMesh(noUvMesh) { Materials = new List<GenericMaterial> { texMat } }
                }, opts);
                Assert.Equal(IOCode.WriterError, res.code);
                Assert.Contains("TEXCOORD_0", res.message);
                Assert.Equal(0, ms.Length);
            }

            // Mesh with UVs but bPerVertexUVs = false must also refuse textured material
            DMesh3 uvMesh = AttributeSphere(Vector3d.Zero);
            StringWriter sw = new StringWriter();
            WriteOptions noUvOpt = WriteOptions.Defaults;
            noUvOpt.bWriteMaterials = true;
            noUvOpt.bPerVertexUVs = false;
            IOWriteResult resGltf = new GLTFWriter().WriteGLTF(sw, new List<WriteMesh> {
                new WriteMesh(uvMesh) { Materials = new List<GenericMaterial> { texMat } }
            }, noUvOpt);
            Assert.Equal(IOCode.WriterError, resGltf.code);
            Assert.Contains("bPerVertexUVs", resGltf.message);
            Assert.Equal(0, sw.ToString().Length);

            // Untextured material without UVs is valid
            using (MemoryStream ms = new MemoryStream())
            {
                WriteOptions opts = WriteOptions.Defaults;
                opts.bWriteMaterials = true;
                opts.bPerVertexUVs = false;
                IOWriteResult res = new GLTFWriter().WriteGLB(ms, new List<WriteMesh> {
                    new WriteMesh(noUvMesh) { Materials = new List<GenericMaterial> { new PbrMaterial { name = "solid" } } }
                }, opts);
                Assert.Equal(IOCode.Ok, res.code);
                Assert.True(ms.Length > 0);
            }
        }

        [Fact]
        public void GLTFWriter_NonPbrMaterial_ReturnsOkWithMessage()
        {
            DMesh3 mesh = AttributeSphere(Vector3d.Zero);
            OBJMaterial objMat = new OBJMaterial { name = "legacy", Kd = new Vector3f(0.8f, 0.2f, 0.1f) };
            WriteOptions opts = AllAttributes(true);
            opts.bWriteMaterials = true;

            using (MemoryStream ms = new MemoryStream())
            {
                IOWriteResult res = new GLTFWriter().WriteGLB(ms, new List<WriteMesh> {
                    new WriteMesh(mesh, "obj_part") { Materials = new List<GenericMaterial> { objMat } }
                }, opts);
                Assert.Equal(IOCode.Ok, res.code);
                Assert.Contains("PbrMaterial", res.message);
                Assert.Contains("skipped", res.message);
                Assert.True(ms.Length > 0);
            }

            // Also with TriToMaterialMap
            using (MemoryStream ms = new MemoryStream())
            {
                IOWriteResult res = new GLTFWriter().WriteGLB(ms, new List<WriteMesh> {
                    new WriteMesh(mesh, "obj_mapped") {
                        Materials = new List<GenericMaterial> { objMat },
                        TriToMaterialMap = new ConstantIndexMap(0)
                    }
                }, opts);
                Assert.Equal(IOCode.Ok, res.code);
                Assert.Contains("1 material(s)", res.message);
                Assert.True(ms.Length > 0);
            }
        }

        [Fact]
        public void GLTFReader_MixedAssignedAndUnassignedPrimitiveMaterials_Warns()
        {
            string snippet = "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":0},{\"attributes\":{\"POSITION\":0}}]}],"
                + "\"materials\":[{\"name\":\"assigned\"}]";
            string json = SingleTriangleGltf(snippet);
            List<string> warnings = new List<string>();
            GLTFReader reader = new GLTFReader { ReadMaterials = true };
            reader.warningEvent += (msg, _) => warnings.Add(msg);
            DMesh3Builder builder = new DMesh3Builder();
            IOReadResult res = reader.Read(new MemoryStream(Encoding.UTF8.GetBytes(json)), ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, res.code);
            Assert.Equal(0, builder.MaterialAssignment[0]);
            Assert.Contains(warnings, w => w.Contains("multiple distinct materials"));
            Assert.DoesNotContain(warnings, w => w.Contains("SharpGLTF"));
        }

        [Fact]
        public void GLTFReader_OutOfRangeFiniteFactors_ClampedWithWarning()
        {
            string snippet = "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":0}]}],"
                + "\"materials\":[{\"pbrMetallicRoughness\":{\"metallicFactor\":1.5,\"roughnessFactor\":-0.25}}]";
            string json = SingleTriangleGltf(snippet);
            List<string> warnings = new List<string>();
            GLTFReader reader = new GLTFReader { ReadMaterials = true };
            reader.warningEvent += (msg, _) => warnings.Add(msg);
            DMesh3Builder builder = new DMesh3Builder();
            IOReadResult res = reader.Read(new MemoryStream(Encoding.UTF8.GetBytes(json)), ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, res.code);
            PbrMaterial mat = Assert.IsType<PbrMaterial>(Assert.Single(builder.Materials));
            Assert.Equal(1.0f, mat.MetallicFactor);
            Assert.Equal(0.0f, mat.RoughnessFactor);
            Assert.Equal(2, warnings.Count);
        }

        [Fact]
        public void GLTFWriter_InvalidPbrMaterial_ReturnsWriterError_WithoutWritingBytes()
        {
            DMesh3 mesh = AttributeSphere(Vector3d.Zero);
            PbrMaterial[] invalid = new[]
            {
                new PbrMaterial { BaseColorFactor = new Vector4f(float.NaN, 1, 1, 1) },
                new PbrMaterial { BaseColorFactor = new Vector4f(-0.1f, 1, 1, 1) },
                new PbrMaterial { BaseColorFactor = new Vector4f(1, 1.2f, 1, 1) },
                new PbrMaterial { MetallicFactor = float.PositiveInfinity },
                new PbrMaterial { MetallicFactor = 1.5f },
                new PbrMaterial { RoughnessFactor = float.NaN },
                new PbrMaterial { RoughnessFactor = -0.1f },
                new PbrMaterial { EmissiveFactor = new Vector3f(0, float.NegativeInfinity, 0) },
                new PbrMaterial { EmissiveFactor = new Vector3f(0, 2.0f, 0) },
                new PbrMaterial { AlphaMode = (PbrAlphaMode)99 },
                new PbrMaterial { AlphaCutoff = -0.5f },
                new PbrMaterial { AlphaCutoff = float.NaN }
            };

            foreach (PbrMaterial bad in invalid)
            {
                using MemoryStream ms = new MemoryStream();
                WriteMesh wm = new WriteMesh(mesh) { Materials = new List<GenericMaterial> { bad } };
                IOWriteResult res = new GLTFWriter { WriteMaterials = true }.WriteGLB(ms, new List<WriteMesh> { wm }, WriteOptions.Defaults);
                Assert.Equal(IOCode.WriterError, res.code);
                Assert.Equal(0, ms.Length);
            }

            using (MemoryStream ms = new MemoryStream())
            {
                WriteMesh wm = new WriteMesh(mesh)
                {
                    Materials = new List<GenericMaterial> { new PbrMaterial() },
                    TriToMaterialMap = new ConstantIndexMap(2)
                };
                IOWriteResult res = new GLTFWriter { WriteMaterials = true }.WriteGLB(ms, new List<WriteMesh> { wm }, WriteOptions.Defaults);
                Assert.Equal(IOCode.WriterError, res.code);
                Assert.Equal(0, ms.Length);
            }
        }

        [Fact]
        public void GLTFReader_Determinism_RepeatedReadsMatch()
        {
            DMesh3 mesh = AttributeSphere(new Vector3d(1, 2, 3));
            WriteMesh wm = new WriteMesh(mesh, "det") { Materials = new List<GenericMaterial> { MakeSampleOpaque("det_mat") } };
            byte[] glb;
            using (MemoryStream ms = new MemoryStream())
            {
                Assert.Equal(IOCode.Ok, new GLTFWriter { WriteMaterials = true }.WriteGLB(ms, new List<WriteMesh> { wm }, AllAttributes(true)).code);
                glb = ms.ToArray();
            }

            DMesh3Builder b1 = new DMesh3Builder(), b2 = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, new GLTFReader { ReadMaterials = true }.Read(new MemoryStream(glb), ReadOptions.Defaults, b1).code);
            Assert.Equal(IOCode.Ok, new GLTFReader { ReadMaterials = true }.Read(new MemoryStream(glb), ReadOptions.Defaults, b2).code);
            AssertSameTopology(b1.Meshes[0], b2.Meshes[0]);
            Assert.Equal(0.0, MaxPositionError(b1.Meshes[0], b2.Meshes[0]));
            Assert.Equal(0.0, MaxUVError(b1.Meshes[0], b2.Meshes[0]));
            PbrMaterial m1 = Assert.IsType<PbrMaterial>(b1.Materials[0]);
            PbrMaterial m2 = Assert.IsType<PbrMaterial>(b2.Materials[0]);
            Assert.Equal(m1.BaseColorFactor, m2.BaseColorFactor);
            Assert.Equal(m1.MetallicFactor, m2.MetallicFactor);
            Assert.Equal(m1.RoughnessFactor, m2.RoughnessFactor);
            Assert.Equal(m1.BaseColorTextureUri, m2.BaseColorTextureUri);
        }

        static byte[] MakeBytes(int length, byte seed)
        {
            byte[] data = new byte[length];
            for (int i = 0; i < length; ++i)
                data[i] = (byte)((seed + i * 37) & 0xFF);
            return data;
        }

        static string ExtractGlbJson(byte[] glb)
        {
            uint jsonLen = BitConverter.ToUInt32(glb, 12);
            return Encoding.UTF8.GetString(glb, 20, (int)jsonLen);
        }

        [Fact]
        public void GLTFWriter_And_GLTFReader_EmbeddedImages_GlbRoundTrip_MultiMaterialAndAllSlots()
        {
            // Odd payload lengths exercise 4-byte BIN alignment before and after every image.
            byte[] bc0 = MakeBytes(13, 1);
            byte[] mr0 = MakeBytes(17, 2);
            byte[] nm0 = MakeBytes(19, 3);
            byte[] oc0 = MakeBytes(23, 4);
            byte[] em0 = MakeBytes(29, 5);
            byte[] bc1 = MakeBytes(11, 6);

            DMesh3 meshA = AttributeSphere(Vector3d.Zero);
            DMesh3 meshB = AttributeSphere(new Vector3d(5, 0, 0));
            int half = meshA.TriangleCount / 2;
            HashSet<int> firstHalf = new HashSet<int>(meshA.TriangleIndices().Take(half));

            PbrMaterial mat0 = new PbrMaterial
            {
                name = "full_slots",
                BaseColorImage = new PbrImageData(bc0, "image/png", "bc0"),
                MetallicRoughnessImage = new PbrImageData(mr0, "image/png", "mr0"),
                NormalImage = new PbrImageData(nm0, "image/jpeg", "nm0"),
                OcclusionImage = new PbrImageData(oc0, "image/png", "oc0"),
                EmissiveImage = new PbrImageData(em0, "image/jpeg", "em0")
            };
            PbrMaterial mat1 = new PbrMaterial
            {
                name = "second",
                BaseColorImage = new PbrImageData(bc1, "image/jpeg", "bc1")
            };

            List<WriteMesh> inputs = new List<WriteMesh>
            {
                new WriteMesh(meshA, "a")
                {
                    Materials = new List<GenericMaterial> { mat0, mat1 },
                    TriToMaterialMap = new FuncIndexMap(tid => firstHalf.Contains(tid) ? 0 : 1)
                },
                new WriteMesh(meshB, "b")
                {
                    Materials = new List<GenericMaterial> { mat1 }
                }
            };

            byte[] glb;
            using (MemoryStream ms = new MemoryStream())
            {
                IOWriteResult wr = new GLTFWriter { WriteMaterials = true }.WriteGLB(ms, inputs, AllAttributes(true));
                Assert.Equal(IOCode.Ok, wr.code);
                glb = ms.ToArray();
            }

            // Default reader leaves materials empty
            DMesh3Builder defBuilder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, new GLTFReader().Read(new MemoryStream(glb), ReadOptions.Defaults, defBuilder).code);
            Assert.Empty(defBuilder.Materials);

            List<string> warnings = new List<string>();
            GLTFReader reader = new GLTFReader { ReadMaterials = true };
            reader.warningEvent += (msg, _) => warnings.Add(msg);
            DMesh3Builder builder = new DMesh3Builder();
            IOReadResult rr = reader.Read(new MemoryStream(glb), ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, rr.code);
            Assert.Equal(2, builder.Meshes.Count);
            Assert.Equal(2, builder.Materials.Count);
            Assert.True(builder.Meshes[0].CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(builder.Meshes[1].CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(MaxPositionError(meshB, builder.Meshes[1]) < 1e-6);

            PbrMaterial r0 = Assert.IsType<PbrMaterial>(builder.Materials[0]);
            Assert.Equal(bc0, r0.BaseColorImage.Bytes);
            Assert.Equal("image/png", r0.BaseColorImage.MimeType);
            Assert.Equal("bc0", r0.BaseColorImage.Name);
            Assert.Equal(mr0, r0.MetallicRoughnessImage.Bytes);
            Assert.Equal(nm0, r0.NormalImage.Bytes);
            Assert.Equal("image/jpeg", r0.NormalImage.MimeType);
            Assert.Equal(oc0, r0.OcclusionImage.Bytes);
            Assert.Equal(em0, r0.EmissiveImage.Bytes);
            Assert.Null(r0.BaseColorTextureUri);

            PbrMaterial r1 = Assert.IsType<PbrMaterial>(builder.Materials[1]);
            Assert.Equal(bc1, r1.BaseColorImage.Bytes);
            Assert.Equal("image/jpeg", r1.BaseColorImage.MimeType);
            Assert.Equal("bc1", r1.BaseColorImage.Name);

            // Second read confirms embedded bytes stay intact across another write->read cycle.
            byte[] glb2;
            using (MemoryStream ms = new MemoryStream())
            {
                WriteMesh wm0 = new WriteMesh(builder.Meshes[0], "a2") { Materials = new List<GenericMaterial> { r0 } };
                WriteMesh wm1 = new WriteMesh(builder.Meshes[1], "b2") { Materials = new List<GenericMaterial> { r1 } };
                Assert.Equal(IOCode.Ok, new GLTFWriter { WriteMaterials = true }.WriteGLB(ms, new List<WriteMesh> { wm0, wm1 }, AllAttributes(true)).code);
                glb2 = ms.ToArray();
            }
            DMesh3Builder builder2 = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, new GLTFReader { ReadMaterials = true }.Read(new MemoryStream(glb2), ReadOptions.Defaults, builder2).code);
            Assert.Equal(bc0, Assert.IsType<PbrMaterial>(builder2.Materials[0]).BaseColorImage.Bytes);
            Assert.Equal(bc1, Assert.IsType<PbrMaterial>(builder2.Materials[1]).BaseColorImage.Bytes);

            Assert.DoesNotContain(warnings, w => w.Contains("image") && !w.Contains("multiple"));
        }

        [Fact]
        public void GLTFWriter_And_GLTFReader_EmbeddedImages_SharedImageDeduplicated()
        {
            byte[] shared = MakeBytes(21, 9);
            PbrImageData imgRef = new PbrImageData(shared, "image/png", "shared");
            PbrImageData imgClone = imgRef.Clone(); // distinct object, identical mimeType + bytes

            DMesh3 a = AttributeSphere(Vector3d.Zero);
            DMesh3 b = AttributeSphere(new Vector3d(4, 0, 0));
            PbrMaterial m0 = new PbrMaterial { name = "m0", BaseColorImage = imgRef, EmissiveImage = imgRef };
            PbrMaterial m1 = new PbrMaterial { name = "m1", BaseColorImage = imgClone };

            byte[] glb;
            using (MemoryStream ms = new MemoryStream())
            {
                List<WriteMesh> inputs = new List<WriteMesh>
                {
                    new WriteMesh(a, "a") { Materials = new List<GenericMaterial> { m0 } },
                    new WriteMesh(b, "b") { Materials = new List<GenericMaterial> { m1 } }
                };
                Assert.Equal(IOCode.Ok, new GLTFWriter { WriteMaterials = true }.WriteGLB(ms, inputs, AllAttributes(true)).code);
                glb = ms.ToArray();
            }

            string json = ExtractGlbJson(glb);
            Dictionary<string, object> root = (Dictionary<string, object>)MiniJson.Parse(json);
            Assert.Single((List<object>)root["images"]);
            Assert.Single((List<object>)root["textures"]);

            DMesh3Builder builder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, new GLTFReader { ReadMaterials = true }.Read(new MemoryStream(glb), ReadOptions.Defaults, builder).code);
            PbrMaterial rm0 = Assert.IsType<PbrMaterial>(builder.Materials[0]);
            PbrMaterial rm1 = Assert.IsType<PbrMaterial>(builder.Materials[1]);
            Assert.Equal(shared, rm0.BaseColorImage.Bytes);
            Assert.Same(rm0.BaseColorImage, rm0.EmissiveImage);
            Assert.Same(rm0.BaseColorImage, rm1.BaseColorImage);
        }

        [Fact]
        public void GLTFWriter_And_GLTFReader_EmbeddedImages_GltfDataUriRoundTrip()
        {
            byte[] png = MakeBytes(15, 3);
            byte[] jpg = MakeBytes(22, 7);
            DMesh3 mesh = AttributeSphere(Vector3d.Zero);
            PbrMaterial mat = new PbrMaterial
            {
                name = "data_uri",
                BaseColorImage = new PbrImageData(png, "image/png", "albedo"),
                NormalImage = new PbrImageData(jpg, "image/jpeg", "normal")
            };

            StringWriter sw = new StringWriter();
            WriteOptions opts = AllAttributes(false);
            opts.bWriteMaterials = true;
            Assert.Equal(IOCode.Ok, new GLTFWriter().WriteGLTF(sw, new List<WriteMesh> {
                new WriteMesh(mesh, "part") { Materials = new List<GenericMaterial> { mat } }
            }, opts).code);

            string gltfText = sw.ToString();
            Assert.Contains("data:image/png;base64,", gltfText);
            Assert.Contains("data:image/jpeg;base64,", gltfText);

            DMesh3Builder builder = new DMesh3Builder();
            List<string> warnings = new List<string>();
            GLTFReader reader = new GLTFReader { ReadMaterials = true };
            reader.warningEvent += (msg, _) => warnings.Add(msg);
            Assert.Equal(IOCode.Ok, reader.Read(new MemoryStream(Encoding.UTF8.GetBytes(gltfText)), ReadOptions.Defaults, builder).code);
            Assert.Empty(warnings);

            PbrMaterial readMat = Assert.IsType<PbrMaterial>(Assert.Single(builder.Materials));
            Assert.Null(readMat.BaseColorTextureUri);
            Assert.Null(readMat.NormalTextureUri);
            Assert.Equal(png, readMat.BaseColorImage.Bytes);
            Assert.Equal("image/png", readMat.BaseColorImage.MimeType);
            Assert.Equal("albedo", readMat.BaseColorImage.Name);
            Assert.Equal(jpg, readMat.NormalImage.Bytes);
            Assert.Equal("image/jpeg", readMat.NormalImage.MimeType);
            Assert.Equal("normal", readMat.NormalImage.Name);
        }

        [Theory]
        [InlineData("\"images\":[{\"bufferView\":9,\"mimeType\":\"image/png\"}]")]
        [InlineData("\"images\":[{\"bufferView\":0}]")]
        [InlineData("\"images\":[{\"bufferView\":1,\"mimeType\":\"image/png\"}],\"extra\":0")]
        [InlineData("\"images\":[{\"uri\":\"data:image/png,notbase64\"}]")]
        [InlineData("\"images\":[{\"uri\":\"data:image/png;base64\"}]")]
        [InlineData("\"images\":[{\"uri\":\"data:;base64,AQID\"}]")]
        [InlineData("\"images\":[{\"uri\":\"data:image/png;base64,   \"}]")]
        [InlineData("\"images\":[{\"uri\":\"data:image/png;base64,!!!invalid!!!\"}]")]
        [InlineData("\"images\":[{\"uri\":123}]")]
        [InlineData("\"images\":[{}]")]
        public void GLTFReader_DamagedOrMissingEmbeddedImages_WarnAndKeepMesh(string imagesSnippet)
        {
            string snippet = "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":0}]}],"
                + "\"materials\":[{\"name\":\"m\",\"pbrMetallicRoughness\":{\"baseColorTexture\":{\"index\":0}}}],"
                + "\"textures\":[{\"source\":0}],"
                + imagesSnippet;
            string json = SingleTriangleGltf(snippet);
            List<string> warnings = new List<string>();
            GLTFReader reader = new GLTFReader { ReadMaterials = true };
            reader.warningEvent += (msg, _) => warnings.Add(msg);
            DMesh3Builder builder = new DMesh3Builder();
            IOReadResult res = reader.Read(new MemoryStream(Encoding.UTF8.GetBytes(json)), ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, res.code);
            Assert.Single(builder.Meshes);
            PbrMaterial mat = Assert.IsType<PbrMaterial>(Assert.Single(builder.Materials));
            Assert.Null(mat.BaseColorImage);
            Assert.Null(mat.BaseColorTextureUri);
            Assert.NotEmpty(warnings);
        }

        [Theory]
        [InlineData("{\"buffer\":0,\"byteOffset\":-1,\"byteLength\":4}")]
        [InlineData("{\"buffer\":0,\"byteOffset\":0,\"byteLength\":0}")]
        [InlineData("{\"buffer\":0,\"byteOffset\":32,\"byteLength\":8}")]
        [InlineData("{\"buffer\":5,\"byteOffset\":0,\"byteLength\":4}")]
        [InlineData("null")]
        public void GLTFReader_InvalidImageBufferView_WarnsAndKeepsMesh(string badBufferView)
        {
            byte[] buf = new byte[TriPositions.Length * 4];
            Buffer.BlockCopy(TriPositions, 0, buf, 0, buf.Length);
            string uri = "data:application/octet-stream;base64," + Convert.ToBase64String(buf);
            string json = "{\"asset\":{\"version\":\"2.0\"},"
                + "\"buffers\":[{\"byteLength\":" + buf.Length + ",\"uri\":\"" + uri + "\"}],"
                + "\"bufferViews\":[{\"buffer\":0,\"byteLength\":" + buf.Length + "}," + badBufferView + "],"
                + "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"}],"
                + "\"nodes\":[{\"mesh\":0}],"
                + "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":0}]}],"
                + "\"materials\":[{\"name\":\"m\",\"pbrMetallicRoughness\":{\"baseColorTexture\":{\"index\":0}}}],"
                + "\"textures\":[{\"source\":0}],"
                + "\"images\":[{\"bufferView\":1,\"mimeType\":\"image/png\"}]}";

            List<string> warnings = new List<string>();
            GLTFReader reader = new GLTFReader { ReadMaterials = true };
            reader.warningEvent += (msg, _) => warnings.Add(msg);
            DMesh3Builder builder = new DMesh3Builder();
            IOReadResult res = reader.Read(new MemoryStream(Encoding.UTF8.GetBytes(json)), ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, res.code);
            Assert.Single(builder.Meshes);
            Assert.Null(Assert.IsType<PbrMaterial>(Assert.Single(builder.Materials)).BaseColorImage);
            Assert.NotEmpty(warnings);
        }

        [Fact]
        public void GLTFReader_Base64Image_ExceedsMaxFileBytes_ReturnsLimitError()
        {
            string b64 = Convert.ToBase64String(MakeBytes(512, 1));
            string snippet = "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":0}]}],"
                + "\"materials\":[{\"name\":\"m\",\"pbrMetallicRoughness\":{\"baseColorTexture\":{\"index\":0}}}],"
                + "\"textures\":[{\"source\":0}],"
                + "\"images\":[{\"uri\":\"data:image/png;base64," + b64 + "\"}]";
            string json = SingleTriangleGltf(snippet);
            ReadOptions opts = ReadOptions.Defaults;
            opts.ReadMaterials = true;
            opts.Limits = new MeshReadLimits { MaxFileBytes = 400 };
            DMesh3Builder builder = new DMesh3Builder();
            IOReadResult res = new GLTFReader().Read(new MemoryStream(Encoding.UTF8.GetBytes(json)), opts, builder);
            Assert.Equal(IOCode.FileParsingError, res.code);
            Assert.True(opts.Limits.LimitExceeded);
        }

        [Fact]
        public void GLTFWriter_InvalidEmbeddedImage_ReturnsWriterError_WithoutWritingBytes()
        {
            DMesh3 mesh = AttributeSphere(Vector3d.Zero);
            PbrMaterial[] invalid = new[]
            {
                new PbrMaterial { BaseColorImage = new PbrImageData(Array.Empty<byte>(), "image/png") },
                new PbrMaterial { BaseColorImage = new PbrImageData(new byte[] { 1, 2, 3 }, "   ") },
                new PbrMaterial { EmissiveImage = new PbrImageData(Array.Empty<byte>(), "image/jpeg") }
            };
            foreach (PbrMaterial bad in invalid)
            {
                using MemoryStream ms = new MemoryStream();
                IOWriteResult res = new GLTFWriter { WriteMaterials = true }.WriteGLB(ms, new List<WriteMesh> {
                    new WriteMesh(mesh) { Materials = new List<GenericMaterial> { bad } }
                }, AllAttributes(true));
                Assert.Equal(IOCode.WriterError, res.code);
                Assert.Equal(0, ms.Length);
            }

            DMesh3 noUvMesh = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 3 }.Generate().MakeDMesh();
            noUvMesh.DiscardVertexUVs();
            using (MemoryStream ms = new MemoryStream())
            {
                PbrMaterial imgNoUv = new PbrMaterial { BaseColorImage = new PbrImageData(new byte[] { 1, 2, 3, 4 }, "image/png") };
                IOWriteResult res = new GLTFWriter { WriteMaterials = true }.WriteGLB(ms, new List<WriteMesh> {
                    new WriteMesh(noUvMesh) { Materials = new List<GenericMaterial> { imgNoUv } }
                }, WriteOptions.Defaults);
                Assert.Equal(IOCode.WriterError, res.code);
                Assert.Equal(0, ms.Length);
            }
        }

        [Fact]
        public void GLTFReader_RepeatedBufferViewImages_ShareOneByteArray()
        {
            byte[] buf = new byte[TriPositions.Length * 4 + 32];
            Buffer.BlockCopy(TriPositions, 0, buf, 0, TriPositions.Length * 4);
            byte[] imgPayload = MakeBytes(32, 42);
            Buffer.BlockCopy(imgPayload, 0, buf, TriPositions.Length * 4, 32);
            string uri = "data:application/octet-stream;base64," + Convert.ToBase64String(buf);

            int imgCount = 12;
            StringBuilder texSb = new StringBuilder();
            StringBuilder imgSb = new StringBuilder();
            StringBuilder matSb = new StringBuilder();
            for (int i = 0; i < imgCount; ++i)
            {
                if (i > 0) { texSb.Append(','); imgSb.Append(','); matSb.Append(','); }
                texSb.Append("{\"source\":").Append(i).Append('}');
                imgSb.Append("{\"bufferView\":1,\"mimeType\":\"image/png\",\"name\":\"img").Append(i).Append("\"}");
                matSb.Append("{\"name\":\"m").Append(i).Append("\",\"pbrMetallicRoughness\":{\"baseColorTexture\":{\"index\":").Append(i).Append("}}}");
            }
            string json = "{\"asset\":{\"version\":\"2.0\"},"
                + "\"buffers\":[{\"byteLength\":" + buf.Length + ",\"uri\":\"" + uri + "\"}],"
                + "\"bufferViews\":[{\"buffer\":0,\"byteLength\":" + (TriPositions.Length * 4) + "},"
                + "{\"buffer\":0,\"byteOffset\":" + (TriPositions.Length * 4) + ",\"byteLength\":32}],"
                + "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"}],"
                + "\"nodes\":[{\"mesh\":0}],"
                + "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":0}]}],"
                + "\"textures\":[" + texSb + "],"
                + "\"images\":[" + imgSb + "],"
                + "\"materials\":[" + matSb + "]}";

            List<string> warnings = new List<string>();
            GLTFReader reader = new GLTFReader { ReadMaterials = true };
            reader.warningEvent += (msg, _) => warnings.Add(msg);
            DMesh3Builder builder = new DMesh3Builder();
            IOReadResult res = reader.Read(new MemoryStream(Encoding.UTF8.GetBytes(json)), ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, res.code);
            Assert.Empty(warnings);
            Assert.Equal(imgCount, builder.Materials.Count);
            PbrMaterial first = Assert.IsType<PbrMaterial>(builder.Materials[0]);
            Assert.Equal(imgPayload, first.BaseColorImage.Bytes);
            for (int i = 1; i < imgCount; ++i)
            {
                PbrMaterial m = Assert.IsType<PbrMaterial>(builder.Materials[i]);
                Assert.NotNull(m.BaseColorImage);
                Assert.Same(first.BaseColorImage.Bytes, m.BaseColorImage.Bytes);
            }
        }

        [Fact]
        public void GLTFReader_OverlappingShiftedBufferViewImages_EnforceTotalBufferBudget()
        {
            // Total buffer length is 36 + 64 = 100 bytes. Five shifted 40-byte views fit at most two copies (80 <= 100; third would be 120).
            byte[] buf = new byte[TriPositions.Length * 4 + 64];
            Buffer.BlockCopy(TriPositions, 0, buf, 0, TriPositions.Length * 4);
            byte[] tail = MakeBytes(64, 17);
            Buffer.BlockCopy(tail, 0, buf, TriPositions.Length * 4, 64);
            string uri = "data:application/octet-stream;base64," + Convert.ToBase64String(buf);

            int imgCount = 5;
            StringBuilder bvSb = new StringBuilder();
            bvSb.Append("{\"buffer\":0,\"byteLength\":").Append(TriPositions.Length * 4).Append('}');
            StringBuilder texSb = new StringBuilder();
            StringBuilder imgSb = new StringBuilder();
            StringBuilder matSb = new StringBuilder();
            for (int i = 0; i < imgCount; ++i)
            {
                bvSb.Append(",{\"buffer\":0,\"byteOffset\":").Append(TriPositions.Length * 4 + i).Append(",\"byteLength\":40}");
                if (i > 0) { texSb.Append(','); imgSb.Append(','); matSb.Append(','); }
                texSb.Append("{\"source\":").Append(i).Append('}');
                imgSb.Append("{\"bufferView\":").Append(i + 1).Append(",\"mimeType\":\"image/png\"}");
                matSb.Append("{\"name\":\"m").Append(i).Append("\",\"pbrMetallicRoughness\":{\"baseColorTexture\":{\"index\":").Append(i).Append("}}}");
            }
            string json = "{\"asset\":{\"version\":\"2.0\"},"
                + "\"buffers\":[{\"byteLength\":" + buf.Length + ",\"uri\":\"" + uri + "\"}],"
                + "\"bufferViews\":[" + bvSb + "],"
                + "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"}],"
                + "\"nodes\":[{\"mesh\":0}],"
                + "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"material\":0}]}],"
                + "\"textures\":[" + texSb + "],"
                + "\"images\":[" + imgSb + "],"
                + "\"materials\":[" + matSb + "]}";

            List<string> warnings = new List<string>();
            GLTFReader reader = new GLTFReader { ReadMaterials = true };
            reader.warningEvent += (msg, _) => warnings.Add(msg);
            DMesh3Builder builder = new DMesh3Builder();
            IOReadResult res = reader.Read(new MemoryStream(Encoding.UTF8.GetBytes(json)), ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, res.code);
            Assert.Single(builder.Meshes);
            int kept = 0, skipped = 0;
            for (int i = 0; i < imgCount; ++i)
            {
                PbrMaterial m = Assert.IsType<PbrMaterial>(builder.Materials[i]);
                if (m.BaseColorImage != null) kept++;
                else skipped++;
            }
            Assert.Equal(2, kept);
            Assert.Equal(3, skipped);
            Assert.Equal(3, warnings.Count(w => w.Contains("budget")));
        }

        [Fact]
        public void GLTFWriter_SlotWithBothUriAndImage_ReturnsWriterError()
        {
            DMesh3 mesh = AttributeSphere(Vector3d.Zero);
            byte[] png = MakeBytes(16, 5);
            byte[] glb;
            using (MemoryStream ms = new MemoryStream())
            {
                PbrMaterial orig = new PbrMaterial { BaseColorImage = new PbrImageData(png, "image/png", "orig") };
                Assert.Equal(IOCode.Ok, new GLTFWriter { WriteMaterials = true }.WriteGLB(ms, new List<WriteMesh> {
                    new WriteMesh(mesh) { Materials = new List<GenericMaterial> { orig } }
                }, AllAttributes(true)).code);
                glb = ms.ToArray();
            }

            DMesh3Builder builder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, new GLTFReader { ReadMaterials = true }.Read(new MemoryStream(glb), ReadOptions.Defaults, builder).code);
            PbrMaterial loaded = Assert.IsType<PbrMaterial>(Assert.Single(builder.Materials));
            loaded.BaseColorTextureUri = "new.png";

            using (MemoryStream ms = new MemoryStream())
            {
                IOWriteResult res = new GLTFWriter { WriteMaterials = true }.WriteGLB(ms, new List<WriteMesh> {
                    new WriteMesh(builder.Meshes[0]) { Materials = new List<GenericMaterial> { loaded } }
                }, AllAttributes(true));
                Assert.Equal(IOCode.WriterError, res.code);
                Assert.Equal(0, ms.Length);
            }
            StringWriter sw = new StringWriter();
            IOWriteResult txtRes = new GLTFWriter { WriteMaterials = true }.WriteGLTF(sw, new List<WriteMesh> {
                new WriteMesh(builder.Meshes[0]) { Materials = new List<GenericMaterial> { loaded } }
            }, AllAttributes(false));
            Assert.Equal(IOCode.WriterError, txtRes.code);
            Assert.Equal(0, sw.GetStringBuilder().Length);

            // Clearing BaseColorImage writes the new URI cleanly.
            loaded.BaseColorImage = null;
            using (MemoryStream ms = new MemoryStream())
            {
                Assert.Equal(IOCode.Ok, new GLTFWriter { WriteMaterials = true }.WriteGLB(ms, new List<WriteMesh> {
                    new WriteMesh(builder.Meshes[0]) { Materials = new List<GenericMaterial> { loaded } }
                }, AllAttributes(true)).code);
                Assert.Contains("\"new.png\"", ExtractGlbJson(ms.ToArray()));
            }
        }

        [Fact]
        public void GLTFWriter_SharedImageBytesAndMimeSeparation_DeduplicatedProperly()
        {
            byte[] shared = MakeBytes(64, 3);
            PbrImageData a = new PbrImageData(shared, "image/png", "first");
            PbrImageData bSameBytes = new PbrImageData(shared, "image/png", "second");
            PbrImageData cDiffMime = new PbrImageData(shared, "image/jpeg", "third");
            DMesh3 mesh = AttributeSphere(Vector3d.Zero);
            List<GenericMaterial> mats = new List<GenericMaterial>
            {
                new PbrMaterial { BaseColorImage = a },
                new PbrMaterial { BaseColorImage = bSameBytes },
                new PbrMaterial { BaseColorImage = cDiffMime }
            };
            byte[] glb;
            using (MemoryStream ms = new MemoryStream())
            {
                Assert.Equal(IOCode.Ok, new GLTFWriter { WriteMaterials = true }.WriteGLB(ms, new List<WriteMesh> {
                    new WriteMesh(mesh, "m0") { Materials = new List<GenericMaterial> { mats[0] } },
                    new WriteMesh(mesh, "m1") { Materials = new List<GenericMaterial> { mats[1] } },
                    new WriteMesh(mesh, "m2") { Materials = new List<GenericMaterial> { mats[2] } }
                }, AllAttributes(true)).code);
                glb = ms.ToArray();
            }
            Dictionary<string, object> root = (Dictionary<string, object>)MiniJson.Parse(ExtractGlbJson(glb));
            Assert.Equal(2, ((List<object>)root["images"]).Count);
            Assert.Equal(2, ((List<object>)root["textures"]).Count);
        }

        [Theory]
        [InlineData("image/png,x")]
        [InlineData("image/png;x")]
        [InlineData("image/ png")]
        [InlineData(" image/png")]
        public void GLTFWriter_InvalidMimeTypeDelimiters_ReturnsWriterError(string badMime)
        {
            DMesh3 mesh = AttributeSphere(Vector3d.Zero);
            PbrMaterial bad = new PbrMaterial { BaseColorImage = new PbrImageData(new byte[] { 1, 2, 3, 4 }, badMime) };
            using (MemoryStream ms = new MemoryStream())
            {
                IOWriteResult res = new GLTFWriter { WriteMaterials = true }.WriteGLB(ms, new List<WriteMesh> {
                    new WriteMesh(mesh) { Materials = new List<GenericMaterial> { bad } }
                }, AllAttributes(true));
                Assert.Equal(IOCode.WriterError, res.code);
                Assert.Equal(0, ms.Length);
            }
            StringWriter sw = new StringWriter();
            IOWriteResult txtRes = new GLTFWriter { WriteMaterials = true }.WriteGLTF(sw, new List<WriteMesh> {
                new WriteMesh(mesh) { Materials = new List<GenericMaterial> { bad } }
            }, AllAttributes(false));
            Assert.Equal(IOCode.WriterError, txtRes.code);
            Assert.Equal(0, sw.GetStringBuilder().Length);
        }

        [Fact]
        public void GLTFWriter_TexturedMaterialWithDefaults_ReturnsWriterError()
        {
            DMesh3 meshWithUv = AttributeSphere(Vector3d.Zero);
            PbrMaterial mat = new PbrMaterial { BaseColorImage = new PbrImageData(new byte[] { 1, 2, 3, 4 }, "image/png") };
            WriteOptions defaults = WriteOptions.Defaults;
            defaults.bWriteMaterials = true;
            using MemoryStream ms = new MemoryStream();
            IOWriteResult res = new GLTFWriter().WriteGLB(ms, new List<WriteMesh> {
                new WriteMesh(meshWithUv) { Materials = new List<GenericMaterial> { mat } }
            }, defaults);
            Assert.Equal(IOCode.WriterError, res.code);
            Assert.Contains("bPerVertexUVs", res.message);
            Assert.Equal(0, ms.Length);
        }
    }
}
