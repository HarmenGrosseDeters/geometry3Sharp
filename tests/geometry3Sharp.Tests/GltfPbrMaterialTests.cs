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

            def.DiffuseColor = new Vector3f(0.25f, 0.5f, 0.75f);
            def.Alpha = 0.4f;
            Assert.Equal(new Vector4f(0.25f, 0.5f, 0.75f, 0.4f), def.BaseColorFactor);
            Assert.Equal(new Vector3f(0.25f, 0.5f, 0.75f), def.DiffuseColor);
            Assert.Equal(0.4f, def.Alpha);

            PbrMaterial orig = MakeSampleOpaque("metal");
            orig.id = 7;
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

            copy.name = "mutated";
            copy.BaseColorFactor = Vector4f.Zero;
            copy.BaseColorTextureUri = "other.png";
            Assert.Equal("metal", orig.name);
            Assert.Equal(0.2f, orig.BaseColorFactor.x);
            Assert.Equal("albedo.png", orig.BaseColorTextureUri);
        }

        [Fact]
        public void GLTFWriter_DefaultOutput_IsBitIdentical_WithOrWithoutPbrMaterial()
        {
            DMesh3 sphere = AttributeSphere(new Vector3d(1, 2, 3));
            WriteOptions opts = AllAttributes(true);
            Assert.False(opts.bWriteMaterials);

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
                    Materials = new List<GenericMaterial> { MakeSampleOpaque("ignored") }
                };
                IOWriteResult res = new GLTFWriter().WriteGLB(ms, new List<WriteMesh> { wm }, opts);
                Assert.Equal(IOCode.Ok, res.code);
                withMatDefaultGlb = ms.ToArray();
            }

            Assert.Equal(plainGlb, withMatDefaultGlb);
            uint jsonLen = BitConverter.ToUInt32(plainGlb, 12);
            string json = Encoding.UTF8.GetString(plainGlb, 20, (int)jsonLen);
            Assert.DoesNotContain("\"materials\"", json);

            StringWriter plainSw = new StringWriter();
            Assert.Equal(IOCode.Ok, new GLTFWriter().WriteGLTF(plainSw, new List<WriteMesh> { new WriteMesh(sphere, "s") }, AllAttributes(false)).code);
            StringWriter withMatSw = new StringWriter();
            WriteMesh wmGltf = new WriteMesh(sphere, "s")
            {
                Materials = new List<GenericMaterial> { MakeSampleOpaque("ignored") }
            };
            Assert.Equal(IOCode.Ok, new GLTFWriter().WriteGLTF(withMatSw, new List<WriteMesh> { wmGltf }, AllAttributes(false)).code);
            string plainText = plainSw.ToString();
            Assert.Equal(plainText, withMatSw.ToString());
            Assert.DoesNotContain("\"materials\"", plainText);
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
                + "\"images\":[{\"bufferView\":0,\"mimeType\":\"image/png\"}]";
            string json = SingleTriangleGltf(snippet);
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
            Assert.Contains(warnings, w => w.Contains("bufferView") && w.Contains("embedded"));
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
    }
}
