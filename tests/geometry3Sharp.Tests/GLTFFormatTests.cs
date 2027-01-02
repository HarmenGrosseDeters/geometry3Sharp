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
    public class GLTFFormatTests
    {
        static List<DMesh3> ReadJson(string json, out IOReadResult result, List<string> warnings = null)
        {
            GLTFReader reader = new GLTFReader();
            if (warnings != null)
                reader.warningEvent += (msg, data) => warnings.Add(msg);
            DMesh3Builder builder = new DMesh3Builder();
            result = reader.Read(new MemoryStream(Encoding.UTF8.GetBytes(json)), ReadOptions.Defaults, builder);
            return builder.Meshes;
        }

        static string DataUri(byte[] bytes)
        {
            return "data:application/octet-stream;base64," + Convert.ToBase64String(bytes);
        }

        static byte[] Floats(params float[] values)
        {
            byte[] b = new byte[values.Length * 4];
            Buffer.BlockCopy(values, 0, b, 0, b.Length);
            return b;
        }

        // unit right triangle in the xy plane: (0,0,0), (1,0,0), (0,1,0)
        static readonly float[] TriPositions = { 0, 0, 0, 1, 0, 0, 0, 1, 0 };

        static string SingleTriangle(string nodes, string extra = "")
        {
            return "{\"asset\":{\"version\":\"2.0\"}," + extra +
                "\"buffers\":[{\"byteLength\":36,\"uri\":\"" + DataUri(Floats(TriPositions)) + "\"}]," +
                "\"bufferViews\":[{\"buffer\":0,\"byteLength\":36}]," +
                "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"}]," +
                "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0}}]}]," +
                nodes + "}";
        }


        [Fact]
        public void GLB_RoundTrip_WithAttributes()
        {
            DMesh3 mesh = AttributeSphere(new Vector3d(1, 2, 3));
            DMesh3 read = WriteRead(mesh, "glb", AllAttributes(true));
            AssertSameTopology(mesh, read);
            Assert.True(MaxPositionError(mesh, read) < 1e-6);
            Assert.True(read.HasVertexNormals && read.HasVertexColors && read.HasVertexUVs);
            Assert.True(MaxAttributeError(mesh, read, (m, v) => m.GetVertexNormal(v)) < 1e-6);
            Assert.True(MaxAttributeError(mesh, read, (m, v) => m.GetVertexColor(v)) < 1e-6);
            Assert.Equal(0.0, MaxUVError(mesh, read));
            Assert.True(read.CheckValidity(false, FailMode.ReturnOnly));
        }

        [Fact]
        public void GLTF_Embedded_RoundTrip()
        {
            DMesh3 mesh = AttributeSphere(new Vector3d(-4, 0.5, 9));
            DMesh3 read = WriteRead(mesh, "gltf", AllAttributes(false));
            AssertSameTopology(mesh, read);
            Assert.True(MaxPositionError(mesh, read) < 1e-5);
            Assert.True(read.HasVertexNormals);
        }

        // Guide claim: file-formats#precision
        [Fact]
        public void LargeCoordinates_KeepPrecision_WithCenteredNodes()
        {
            // UTM-like coordinates, where float32 has a resolution of 0.5
            DMesh3 mesh = AttributeSphere(new Vector3d(500000.123456, 5700000.654321, 312.25), 10.0);
            DMesh3 read = WriteRead(mesh, "glb", WriteOptions.Defaults);
            double err = MaxPositionError(mesh, read);
            Assert.True(err < 1e-5, "centered error " + err);

            // without centering, the float positions lose the precision
            MemoryStream ms = new MemoryStream();
            new GLTFWriter() { CenterNodes = false }.WriteGLB(ms, new List<WriteMesh>() { new WriteMesh(mesh) }, WriteOptions.Defaults);
            ms.Position = 0;
            DMesh3Builder builder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, new GLTFReader().Read(ms, ReadOptions.Defaults, builder).code);
            Assert.True(MaxPositionError(mesh, builder.Meshes[0]) > 1e-2);
        }

        [Fact]
        public void GLB_Layout_IsValid()
        {
            DMesh3 mesh = AttributeSphere(Vector3d.Zero);
            mesh.RemoveTriangle(mesh.TriangleIndices().First(), true, false);   // odd sizes
            MemoryStream ms = new MemoryStream();
            new GLTFWriter().WriteGLB(ms, new List<WriteMesh>() { new WriteMesh(mesh, "name \"quoted\"") }, AllAttributes(true));
            byte[] b = ms.ToArray();
            Assert.Equal(0x46546C67u, BitConverter.ToUInt32(b, 0));
            Assert.Equal(2u, BitConverter.ToUInt32(b, 4));
            Assert.Equal((uint)b.Length, BitConverter.ToUInt32(b, 8));
            uint jsonLength = BitConverter.ToUInt32(b, 12);
            Assert.Equal(0u, jsonLength % 4);
            Assert.Equal(0x4E4F534Au, BitConverter.ToUInt32(b, 16));
            int binHeader = 20 + (int)jsonLength;
            uint binLength = BitConverter.ToUInt32(b, binHeader);
            Assert.Equal(0u, binLength % 4);
            Assert.Equal(0x004E4942u, BitConverter.ToUInt32(b, binHeader + 4));
            Assert.Equal(b.Length, binHeader + 8 + (int)binLength);

            // JSON chunk parses, required POSITION min/max are present
            var root = (Dictionary<string, object>)MiniJson.Parse(Encoding.UTF8.GetString(b, 20, (int)jsonLength));
            var acc = (Dictionary<string, object>)((List<object>)root["accessors"])[0];
            Assert.Equal(3, ((List<object>)acc["min"]).Count);
            Assert.Equal("name \"quoted\"", ((Dictionary<string, object>)((List<object>)root["meshes"])[0])["name"]);
        }

        [Fact]
        public void Write_MultipleMeshes_EmptyMesh_AndPointSet()
        {
            DMesh3 a = AttributeSphere(Vector3d.Zero);
            DMesh3 empty = new DMesh3();
            DMesh3 points = new DMesh3();
            points.AppendVertex(new Vector3d(1, 2, 3));
            points.AppendVertex(new Vector3d(4, 5, 6));
            MemoryStream ms = new MemoryStream();
            List<WriteMesh> meshes = new List<WriteMesh>() { new WriteMesh(a, "a"), new WriteMesh(empty, "empty"), new WriteMesh(points, "points") };
            Assert.Equal(IOCode.Ok, new GLTFWriter().WriteGLB(ms, meshes, WriteOptions.Defaults).code);
            ms.Position = 0;
            List<string> warnings = new List<string>();
            GLTFReader reader = new GLTFReader();
            reader.warningEvent += (msg, data) => warnings.Add(msg);
            DMesh3Builder builder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, reader.Read(ms, ReadOptions.Defaults, builder).code);
            // the empty mesh has no glTF mesh; the point set is written as point primitive, which the reader skips
            Assert.Equal(2, builder.Meshes.Count);
            Assert.Equal(a.TriangleCount, builder.Meshes[0].TriangleCount);
            Assert.Equal(0, builder.Meshes[1].VertexCount);
            Assert.Contains(warnings, w => w.Contains("point/line"));
        }

        [Fact]
        public void Read_NodeHierarchy_TRS_And_Matrix()
        {
            // parent: column-major matrix, rotate 90 deg about x then translate (10,0,0); child: rotate 90 deg about z, non-uniform scale (2,3,1), translate (0,0,5)
            double s = Math.Sqrt(0.5);
            string nodes =
                "\"scene\":0,\"scenes\":[{\"nodes\":[0]}]," +
                "\"nodes\":[" +
                "{\"matrix\":[1,0,0,0, 0,0,1,0, 0,-1,0,0, 10,0,0,1],\"children\":[1]}," +
                "{\"mesh\":0,\"rotation\":[0,0," + s.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "," +
                    s.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "],\"scale\":[2,3,1],\"translation\":[0,0,5]}]";
            IOReadResult r;
            List<DMesh3> meshes = ReadJson(SingleTriangle(nodes), out r);
            Assert.True(r.code == IOCode.Ok, r.message);
            DMesh3 m = Assert.Single(meshes);
            // (1,0,0) -> scale (2,0,0) -> rotate (0,2,0) -> translate (0,2,5) -> parent (x,-z,y) + (10,0,0) = (10,-5,2)
            Assert.True(m.GetVertex(1).Distance(new Vector3d(10, -5, 2)) < 1e-6, m.GetVertex(1).ToString());
            // (0,1,0) -> scale (0,3,0) -> rotate (-3,0,0) -> (-3,0,5) -> parent (7,-5,0); scale is applied before rotation
            Assert.True(m.GetVertex(2).Distance(new Vector3d(7, -5, 0)) < 1e-6, m.GetVertex(2).ToString());

            // with ApplyNodeTransforms = false the raw positions are returned
            GLTFReader reader = new GLTFReader() { ApplyNodeTransforms = false };
            DMesh3Builder builder = new DMesh3Builder();
            reader.Read(new MemoryStream(Encoding.UTF8.GetBytes(SingleTriangle(nodes))), ReadOptions.Defaults, builder);
            Assert.Equal(new Vector3d(1, 0, 0), builder.Meshes[0].GetVertex(1));
        }

        [Fact]
        public void Read_NormalsUseInverseTransposeOfNodeTransform()
        {
            // sloped triangle with its face normal as vertex normals; non-uniform scale changes the normal direction
            Vector3d a = Vector3d.Zero, b = new Vector3d(1, 0, 1), c = new Vector3d(0, 1, 0);
            Vector3f n = (Vector3f)MathUtil.Normal(a, b, c);
            byte[] buffer = Floats(0, 0, 0, 1, 0, 1, 0, 1, 0).Concat(Floats(n.x, n.y, n.z, n.x, n.y, n.z, n.x, n.y, n.z)).ToArray();
            string json = "{\"asset\":{\"version\":\"2.0\"}," +
                "\"buffers\":[{\"byteLength\":72,\"uri\":\"" + DataUri(buffer) + "\"}]," +
                "\"bufferViews\":[{\"buffer\":0,\"byteLength\":36},{\"buffer\":0,\"byteOffset\":36,\"byteLength\":36}]," +
                "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"}," +
                "{\"bufferView\":1,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"}]," +
                "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0,\"NORMAL\":1}}]}]," +
                "\"nodes\":[{\"mesh\":0,\"scale\":[1,1,4]}]}";
            IOReadResult r;
            DMesh3 m = ReadJson(json, out r)[0];
            Assert.True(r.code == IOCode.Ok, r.message);
            Vector3d expected = m.GetTriNormal(0);
            Assert.True(expected.Dot(n) < 0.99);     // the scale really changes the normal
            for (int vid = 0; vid < 3; ++vid)
                Assert.True(((Vector3d)m.GetVertexNormal(vid)).Distance(expected) < 1e-6, m.GetVertexNormal(vid).ToString());
        }

        // #1827: the normal transform was skipped for a node scale below about 2e-3 (scale^3 under an absolute determinant limit)
        public static IEnumerable<object[]> NodeScales()
        {
            foreach (double s in new[] { 1e-4, 1e-3, 0.002, 0.01, 1, 1e2, 1e4 })
                foreach (bool uniform in new[] { true, false })
                    foreach (double sign in new[] { 1.0, -1.0 })
                        yield return new object[] { s, uniform, sign };
        }

        [Theory]
        [MemberData(nameof(NodeScales))]
        public void Read_NormalsAreTransformedForEveryNodeScale(double s, bool uniform, double sign)
        {
            Vector3d a = Vector3d.Zero, b = new Vector3d(1, 0, 1), c = new Vector3d(0, 1, 0);
            Vector3f n = (Vector3f)MathUtil.Normal(a, b, c);
            byte[] buffer = Floats(0, 0, 0, 1, 0, 1, 0, 1, 0).Concat(Floats(n.x, n.y, n.z, n.x, n.y, n.z, n.x, n.y, n.z)).ToArray();
            var inv = System.Globalization.CultureInfo.InvariantCulture;
            // rotation of 70 degrees about the axis (1,2,3)
            Vector3d axis = new Vector3d(1, 2, 3).Normalized;
            double h = 35 * Math.PI / 180, sh = Math.Sin(h);
            string q = string.Join(",", new[] { axis.x * sh, axis.y * sh, axis.z * sh, Math.Cos(h) }.Select(x => x.ToString("R", inv)));
            double[] sc = uniform ? new[] { s, s, s } : new[] { s, 3 * s, 0.5 * s };
            sc[0] *= sign;
            string scale = string.Join(",", sc.Select(x => x.ToString("R", inv)));
            string json = "{\"asset\":{\"version\":\"2.0\"}," +
                "\"buffers\":[{\"byteLength\":72,\"uri\":\"" + DataUri(buffer) + "\"}]," +
                "\"bufferViews\":[{\"buffer\":0,\"byteLength\":36},{\"buffer\":0,\"byteOffset\":36,\"byteLength\":36}]," +
                "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"}," +
                "{\"bufferView\":1,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"}]," +
                "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0,\"NORMAL\":1}}]}]," +
                "\"nodes\":[{\"mesh\":0,\"rotation\":[" + q + "],\"scale\":[" + scale + "]}]}";
            IOReadResult r;
            DMesh3 m = ReadJson(json, out r)[0];
            Assert.True(r.code == IOCode.Ok, r.message);
            // the face normal of the transformed triangle (a mirroring node flips the winding, the reader flips the triangles back,
            // so the geometric normal is the transformed surface normal in both cases)
            Vector3d expected = m.GetTriNormal(0);
            for (int vid = 0; vid < 3; ++vid) {
                Vector3d vn = m.GetVertexNormal(vid);
                Assert.True(vn.Distance(expected) < 1e-6, $"scale {s}, uniform {uniform}, sign {sign}: {vn} vs {expected}");
                Assert.True(Math.Abs(vn.Length - 1) < 1e-6);
            }
        }

        [Fact]
        public void Read_MeshInstancedByTwoNodes()
        {
            string nodes = "\"nodes\":[{\"mesh\":0},{\"mesh\":0,\"translation\":[0,0,3]}]";
            IOReadResult r;
            List<DMesh3> meshes = ReadJson(SingleTriangle(nodes), out r);
            Assert.Equal(IOCode.Ok, r.code);
            Assert.Equal(2, meshes.Count);
            Assert.Equal(new Vector3d(0, 1, 3), meshes[1].GetVertex(2));
        }

        [Fact]
        public void Read_NegativeScale_FlipsWinding()
        {
            // closed tetrahedron, mirrored by the node
            float[] pos = { 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1 };
            ushort[] idx = { 0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3 };
            byte[] ib = new byte[idx.Length * 2];
            Buffer.BlockCopy(idx, 0, ib, 0, ib.Length);
            byte[] buffer = Floats(pos).Concat(ib).ToArray();
            Func<string, string> json = (node) => "{\"asset\":{\"version\":\"2.0\"}," +
                "\"buffers\":[{\"byteLength\":" + buffer.Length + ",\"uri\":\"" + DataUri(buffer) + "\"}]," +
                "\"bufferViews\":[{\"buffer\":0,\"byteLength\":48},{\"buffer\":0,\"byteOffset\":48,\"byteLength\":24}]," +
                "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":4,\"type\":\"VEC3\"}," +
                "{\"bufferView\":1,\"componentType\":5123,\"count\":12,\"type\":\"SCALAR\"}]," +
                "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"indices\":1}]}]," +
                "\"nodes\":[" + node + "]}";
            IOReadResult r;
            DMesh3 plain = ReadJson(json("{\"mesh\":0}"), out r)[0];
            Assert.Equal(IOCode.Ok, r.code);
            DMesh3 mirrored = ReadJson(json("{\"mesh\":0,\"scale\":[-1,1,1]}"), out r)[0];
            Assert.Equal(IOCode.Ok, r.code);
            Assert.True(Volume(plain) > 0);
            Assert.Equal(Volume(plain), Volume(mirrored), 12);
        }

        [Fact]
        public void Read_InterleavedNormalizedAndStrips_WithTwoPrimitives()
        {
            // primitive 0: interleaved position (float3) + color (ubyte4 normalized), stride 16, triangle strip of 4 vertices
            // primitive 1: positions only, triangle fan with ubyte indices
            MemoryStream ms = new MemoryStream();
            BinaryWriter bw = new BinaryWriter(ms);
            float[][] quad = { new float[] { 0, 0, 0 }, new float[] { 1, 0, 0 }, new float[] { 0, 1, 0 }, new float[] { 1, 1, 0 } };
            foreach (float[] p in quad) {
                bw.Write(p[0]); bw.Write(p[1]); bw.Write(p[2]);
                bw.Write((byte)255); bw.Write((byte)0); bw.Write((byte)51); bw.Write((byte)255);
            }
            int fanOffset = (int)ms.Length;   // 64
            float[] fan = { 0, 0, 2, 1, 0, 2, 1, 1, 2, 0, 1, 2 };
            foreach (float f in fan)
                bw.Write(f);
            int idxOffset = (int)ms.Length;   // 112
            foreach (byte i in new byte[] { 0, 1, 2, 3 })
                bw.Write(i);
            bw.Flush();
            byte[] buffer = ms.ToArray();
            string json = "{\"asset\":{\"version\":\"2.0\"}," +
                "\"buffers\":[{\"byteLength\":" + buffer.Length + ",\"uri\":\"" + DataUri(buffer) + "\"}]," +
                "\"bufferViews\":[{\"buffer\":0,\"byteLength\":64,\"byteStride\":16}," +
                "{\"buffer\":0,\"byteOffset\":" + fanOffset + ",\"byteLength\":48}," +
                "{\"buffer\":0,\"byteOffset\":" + idxOffset + ",\"byteLength\":4}]," +
                "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":4,\"type\":\"VEC3\"}," +
                "{\"bufferView\":0,\"byteOffset\":12,\"componentType\":5121,\"normalized\":true,\"count\":4,\"type\":\"VEC4\"}," +
                "{\"bufferView\":1,\"componentType\":5126,\"count\":4,\"type\":\"VEC3\"}," +
                "{\"bufferView\":2,\"componentType\":5121,\"count\":4,\"type\":\"SCALAR\"}]," +
                "\"meshes\":[{\"name\":\"two\",\"primitives\":[" +
                "{\"attributes\":{\"POSITION\":0,\"COLOR_0\":1},\"mode\":5}," +
                "{\"attributes\":{\"POSITION\":2},\"indices\":3,\"mode\":6}]}]}";
            IOReadResult r;
            List<DMesh3> meshes = ReadJson(json, out r);
            Assert.True(r.code == IOCode.Ok, r.message);
            DMesh3 m = Assert.Single(meshes);
            Assert.Equal(8, m.VertexCount);
            Assert.Equal(4, m.TriangleCount);
            Assert.True(m.HasTriangleGroups);
            Assert.Equal(new[] { 0, 0, 1, 1 }, m.TriangleIndices().Select(t => m.GetTriangleGroup(t)).ToArray());
            Assert.Equal(new Vector3f(1, 0, 0.2f), m.GetVertexColor(0));
            Assert.Equal(Vector3f.One, m.GetVertexColor(5));     // primitive without colors gets white
            // all triangles face +z
            foreach (int tid in m.TriangleIndices())
                Assert.True(m.GetTriNormal(tid).z > 0.99);
            Assert.Equal(2.0, MeshMeasurements.AreaT(m, m.TriangleIndices()), 6);
        }

        [Fact]
        public void Read_SparseAccessor()
        {
            // base positions all zero (no bufferView), sparse values set vertices 1 and 2
            uint[] sidx = { 1, 2 };
            byte[] ib = new byte[8];
            Buffer.BlockCopy(sidx, 0, ib, 0, 8);
            byte[] buffer = ib.Concat(Floats(1, 0, 0, 0, 1, 0)).ToArray();
            string json = "{\"asset\":{\"version\":\"2.0\"}," +
                "\"buffers\":[{\"byteLength\":" + buffer.Length + ",\"uri\":\"" + DataUri(buffer) + "\"}]," +
                "\"bufferViews\":[{\"buffer\":0,\"byteLength\":8},{\"buffer\":0,\"byteOffset\":8,\"byteLength\":24}]," +
                "\"accessors\":[{\"componentType\":5126,\"count\":3,\"type\":\"VEC3\",\"sparse\":{\"count\":2," +
                "\"indices\":{\"bufferView\":0,\"componentType\":5125},\"values\":{\"bufferView\":1}}}]," +
                "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0}}]}]}";
            IOReadResult r;
            DMesh3 m = ReadJson(json, out r)[0];
            Assert.True(r.code == IOCode.Ok, r.message);
            Assert.Equal(new Vector3d(0, 1, 0), m.GetVertex(2));
            Assert.Equal(1, m.TriangleCount);
        }

        [Fact]
        public void Read_ExternalBuffer_FromFile()
        {
            string dir = TempDir();
            try {
                File.WriteAllBytes(Path.Combine(dir, "tri data.bin"), Floats(TriPositions));
                string json = SingleTriangle("\"nodes\":[{\"mesh\":0}]").Replace(DataUri(Floats(TriPositions)), "tri%20data.bin");
                string path = Path.Combine(dir, "tri.gltf");
                File.WriteAllText(path, json);
                IOReadResult r;
                List<DMesh3> meshes = ReadAll(path, out r);
                Assert.True(r.code == IOCode.Ok, r.message);
                Assert.Equal(new Vector3d(1, 0, 0), meshes[0].GetVertex(1));

                // from a stream, the external file cannot be resolved
                DMesh3Builder builder = new DMesh3Builder();
                r = StandardMeshReader.ReadFile(new MemoryStream(Encoding.UTF8.GetBytes(json)), "gltf", ReadOptions.Defaults, builder);
                Assert.Equal(IOCode.FileAccessError, r.code);
            } finally {
                Directory.Delete(dir, true);
            }
        }

        [Fact]
        public void Read_ExternalBuffer_AbsolutePathsAndSchemesAreNotRead()
        {
            string dir = TempDir();
            string other = TempDir();
            try {
                string target = Path.Combine(other, "tri.bin");
                File.WriteAllBytes(target, Floats(TriPositions));
                foreach (string uri in new[] { target, new Uri(target).AbsoluteUri, "http://example.com/tri.bin" }) {
                    string json = SingleTriangle("\"nodes\":[{\"mesh\":0}]").Replace(DataUri(Floats(TriPositions)), uri.Replace("\\", "/"));
                    string path = Path.Combine(dir, "tri.gltf");
                    File.WriteAllText(path, json);
                    IOReadResult r;
                    ReadAll(path, out r);
                    Assert.True(r.code == IOCode.FileAccessError, uri + ": " + r.code);
                }
            } finally {
                Directory.Delete(dir, true);
                Directory.Delete(other, true);
            }
        }

        [Fact]
        public void Read_ExternalBuffer_PathsLeavingTheDirectoryAreNotRead()
        {
            // root/model/tri.gltf may read root/model/sub/tri.bin, but not root/other/tri.bin via ../
            string root = TempDir();
            try {
                string modelDir = Path.Combine(root, "model"), sub = Path.Combine(modelDir, "sub"), other = Path.Combine(root, "other");
                Directory.CreateDirectory(sub);
                Directory.CreateDirectory(other);
                File.WriteAllBytes(Path.Combine(sub, "tri.bin"), Floats(TriPositions));
                File.WriteAllBytes(Path.Combine(other, "tri.bin"), Floats(TriPositions));
                string path = Path.Combine(modelDir, "tri.gltf");
                foreach (string uri in new[] { "../other/tri.bin", "sub/../../other/tri.bin", "..%2Fother%2Ftri.bin", "./../other/tri.bin" }) {
                    File.WriteAllText(path, SingleTriangle("\"nodes\":[{\"mesh\":0}]").Replace(DataUri(Floats(TriPositions)), uri));
                    IOReadResult r;
                    ReadAll(path, out r);
                    Assert.True(r.code == IOCode.FileAccessError, uri + ": " + r.code + " " + r.message);
                }
                foreach (string uri in new[] { "sub/tri.bin", "./sub/tri.bin", "sub/../sub/tri.bin" }) {
                    File.WriteAllText(path, SingleTriangle("\"nodes\":[{\"mesh\":0}]").Replace(DataUri(Floats(TriPositions)), uri));
                    IOReadResult r;
                    List<DMesh3> meshes = ReadAll(path, out r);
                    Assert.True(r.code == IOCode.Ok, uri + ": " + r.message);
                    Assert.Equal(new Vector3d(1, 0, 0), meshes[0].GetVertex(1));
                }
            } finally {
                Directory.Delete(root, true);
            }
        }

        [Fact]
        public void Read_DracoRequired_NotSupported_OtherExtensionsIgnored()
        {
            IOReadResult r;
            ReadJson(SingleTriangle("\"nodes\":[{\"mesh\":0}]", "\"extensionsRequired\":[\"KHR_draco_mesh_compression\"],"), out r);
            Assert.Equal(IOCode.FormatNotSupportedError, r.code);
            List<DMesh3> meshes = ReadJson(SingleTriangle("\"nodes\":[{\"mesh\":0}]", "\"extensionsRequired\":[\"KHR_materials_unlit\"],"), out r);
            Assert.Equal(IOCode.Ok, r.code);
            Assert.Single(meshes);
        }

        [Theory]
        [InlineData("not json")]
        [InlineData("[1,2,3]")]
        [InlineData("{\"asset\":{\"version\":\"1.0\"}}")]
        [InlineData("{\"asset\":{\"version\":\"2.0\"},\"meshes\":[{\"primitives\":[{\"attributes\":{}}]}]}")]
        [InlineData("{\"asset\":{\"version\":\"2.0\"},\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":5}}]}]}")]
        [InlineData("{\"asset\":{\"version\":\"2.0\"},\"nodes\":[{\"mesh\":3}]}")]
        [InlineData("{\"asset\":{\"version\":\"2.0\"},\"nodes\":[{\"children\":[0]}],\"scenes\":[{\"nodes\":[0]}]}")]
        public void Read_InvalidFiles_ReturnError(string json)
        {
            IOReadResult r;
            ReadJson(json, out r);
            Assert.NotEqual(IOCode.Ok, r.code);
        }

        [Fact]
        public void Read_SharedChildNodes_ReturnError_InsteadOfExponentialExpansion()
        {
            // 40 nodes, each with two references to the next one: < 1 KB of JSON, 2^40 paths to the mesh node.
            // The node hierarchy must be a tree, so the second reference is an error.
            const int depth = 40;
            string chain = string.Join(",", Enumerable.Range(0, depth).Select(i => "{\"children\":[" + (i + 1) + "," + (i + 1) + "]}"));
            string json = SingleTriangle("\"scenes\":[{\"nodes\":[0]}],\"nodes\":[" + chain + ",{\"mesh\":0}]");
            IOReadResult r = default(IOReadResult);
            Assert.True(Timed.Finishes(() => ReadJson(json, out r), TimeSpan.FromSeconds(30)), "reading did not finish");
            Assert.Equal(IOCode.FileParsingError, r.code);
            Assert.Contains("more than once", r.message);
        }

        [Theory]
        [InlineData("\"scenes\":[{\"nodes\":[0]}],\"nodes\":[{\"children\":[1,1]},{\"mesh\":0}]")]       // same child twice
        [InlineData("\"scenes\":[{\"nodes\":[0,1]}],\"nodes\":[{\"children\":[1]},{\"mesh\":0}]")]       // scene root that is also a child
        [InlineData("\"scenes\":[{\"nodes\":[0,2]}],\"nodes\":[{\"children\":[1]},{\"mesh\":0},{\"children\":[1]}]")]   // two parents
        public void Read_NodeWithTwoParents_ReturnsError(string nodes)
        {
            IOReadResult r;
            List<DMesh3> meshes = ReadJson(SingleTriangle(nodes), out r);
            Assert.Equal(IOCode.FileParsingError, r.code);
        }

        [Fact]
        public void Read_SiblingSubtrees_StillRead()
        {
            // two separate subtrees that instance the same mesh are valid (no node is shared)
            string nodes = "\"scenes\":[{\"nodes\":[0,2]}],\"nodes\":[{\"children\":[1]},{\"mesh\":0},{\"children\":[3],\"translation\":[0,0,3]},{\"mesh\":0}]";
            IOReadResult r;
            List<DMesh3> meshes = ReadJson(SingleTriangle(nodes), out r);
            Assert.True(r.code == IOCode.Ok, r.message);
            Assert.Equal(2, meshes.Count);
            Assert.Equal(new Vector3d(0, 1, 3), meshes[1].GetVertex(2));
        }

        [Fact]
        public void Read_AccessorPastBufferEnd_ReturnsError()
        {
            string json = SingleTriangle("\"nodes\":[{\"mesh\":0}]").Replace("\"count\":3", "\"count\":4");
            IOReadResult r;
            ReadJson(json, out r);
            Assert.Equal(IOCode.FileParsingError, r.code);
        }

        [Fact]
        public void Read_TruncatedGLB_ReturnsError()
        {
            MemoryStream ms = new MemoryStream();
            new GLTFWriter().WriteGLB(ms, new List<WriteMesh>() { new WriteMesh(AttributeSphere(Vector3d.Zero)) }, WriteOptions.Defaults);
            byte[] b = ms.ToArray();
            DMesh3Builder builder = new DMesh3Builder();
            IOReadResult r = new GLTFReader().Read(new MemoryStream(b.Take(b.Length / 2).ToArray()), ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.FileParsingError, r.code);
        }

        sealed class FuncIndexMap : IIndexMap
        {
            readonly Func<int, int> map;
            public FuncIndexMap(Func<int, int> map) { this.map = map; }
            public int this[int i] => map(i);
        }

        static DMesh3 MakeClosedUnitCube(bool wantNormals)
        {
            var mesh = new DMesh3(wantNormals ? MeshComponents.VertexNormals : MeshComponents.None);
            int v0 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = mesh.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = mesh.AppendVertex(new Vector3d(1, 1, 0));
            int v3 = mesh.AppendVertex(new Vector3d(0, 1, 0));
            int v4 = mesh.AppendVertex(new Vector3d(0, 0, 1));
            int v5 = mesh.AppendVertex(new Vector3d(1, 0, 1));
            int v6 = mesh.AppendVertex(new Vector3d(1, 1, 1));
            int v7 = mesh.AppendVertex(new Vector3d(0, 1, 1));
            int[,] tris = {
                { v0, v2, v1 }, { v0, v3, v2 },
                { v4, v5, v6 }, { v4, v6, v7 },
                { v0, v1, v5 }, { v0, v5, v4 },
                { v3, v7, v6 }, { v3, v6, v2 },
                { v0, v4, v7 }, { v0, v7, v3 },
                { v1, v2, v6 }, { v1, v6, v5 }
            };
            for (int i = 0; i < tris.GetLength(0); ++i)
                mesh.AppendTriangle(tris[i, 0], tris[i, 1], tris[i, 2]);
            if (wantNormals)
                MeshNormals.QuickCompute(mesh);
            return mesh;
        }

        [Fact]
        public void Read_MultiMaterialClosedCube_SharedAccessorsKeepEightVerticesAndStayClosed()
        {
            DMesh3 cube = MakeClosedUnitCube(wantNormals: false);
            Assert.Equal(8, cube.VertexCount);
            Assert.True(cube.IsClosed());

            var mat0 = new PbrMaterial { name = "red", BaseColorFactor = new Vector4f(1, 0, 0, 1) };
            var mat1 = new PbrMaterial { name = "blue", BaseColorFactor = new Vector4f(0, 0, 1, 1) };
            var wm = new WriteMesh(cube, "cube") {
                Materials = new List<GenericMaterial> { mat0, mat1 },
                TriToMaterialMap = new FuncIndexMap(tid => tid < 6 ? 0 : 1)
            };

            var ms = new MemoryStream();
            var wopts = WriteOptions.Defaults;
            wopts.bWriteMaterials = true;
            IOWriteResult wr = new GLTFWriter().WriteGLB(ms, new List<WriteMesh> { wm }, wopts);
            Assert.Equal(IOCode.Ok, wr.code);
            byte[] glb = ms.ToArray();

            var warnings = new List<string>();
            List<DMesh3> meshes = StandardMeshReader.ReadMeshes(new MemoryStream(glb), "glb", (msg, _) => warnings.Add(msg));
            Assert.Single(meshes);
            DMesh3 loaded = meshes[0];

            Assert.Equal(8, loaded.VertexCount);
            Assert.Equal(12, loaded.TriangleCount);
            Assert.True(loaded.IsClosed(),
                $"Expected closed cube after GLB round-trip, got VertexCount={loaded.VertexCount}, IsClosed={loaded.IsClosed()}, Warnings={warnings.Count}");
            Assert.True(loaded.HasTriangleGroups);
            Assert.Equal(6, loaded.TriangleIndices().Count(tid => loaded.GetTriangleGroup(tid) == 0));
            Assert.Equal(6, loaded.TriangleIndices().Count(tid => loaded.GetTriangleGroup(tid) == 1));

            var cut = new gs.SolidPlaneCut(loaded, new Vector3d(0.5, 0, 0), Vector3d.AxisX);
            Assert.True(cut.Compute());
            double vol = MeshMeasurements.VolumeArea(cut.Kept, cut.Kept.TriangleIndices(), cut.Kept.GetVertex).x;
            Assert.InRange(vol, 0.5 - 1e-4, 0.5 + 1e-4);

            // Also verify materials and per-primitive groups are preserved when ReadMaterials is enabled:
            var matWarnings = new List<string>();
            var matBuilder = new DMesh3Builder();
            var matOpts = ReadOptions.Defaults;
            matOpts.ReadMaterials = true;
            var matReader = new GLTFReader();
            matReader.warningEvent += (msg, _) => matWarnings.Add(msg);
            IOReadResult mr = matReader.Read(new MemoryStream(glb), matOpts, matBuilder);
            Assert.Equal(IOCode.Ok, mr.code);
            DMesh3 matLoaded = Assert.Single(matBuilder.Meshes);
            Assert.Equal(8, matLoaded.VertexCount);
            Assert.Equal(2, matBuilder.Materials.Count);
            Assert.Equal(0, Assert.Single(matBuilder.MaterialAssignment));
            Assert.Equal(6, matLoaded.TriangleIndices().Count(tid => matLoaded.GetTriangleGroup(tid) == 0));
            Assert.Equal(6, matLoaded.TriangleIndices().Count(tid => matLoaded.GetTriangleGroup(tid) == 1));
            Assert.Contains(matWarnings, w => w.IndexOf("multiple distinct materials", StringComparison.OrdinalIgnoreCase) >= 0);
        }

        static string TwoPrimitiveQuadJson(bool shareUvAccessor)
        {
            // 4 vertices forming [0,1]x[0,1]x{0}; two triangles (0,1,2) and (0,2,3) in two primitives with 2 materials.
            byte[] posBytes = Floats(
                0, 0, 0,
                1, 0, 0,
                1, 1, 0,
                0, 1, 0);
            byte[] uv0Bytes = Floats(
                0.0f, 0.0f,
                0.2f, 0.0f,
                0.2f, 0.2f,
                0.0f, 0.2f);
            byte[] uv1Bytes = Floats(
                0.5f, 0.5f,
                0.9f, 0.5f,
                0.9f, 0.9f,
                0.5f, 0.9f);
            byte[] idxBytes = new byte[12];
            ushort[] indices = { 0, 1, 2, 0, 2, 3 };
            Buffer.BlockCopy(indices, 0, idxBytes, 0, idxBytes.Length);

            int uv1Accessor = shareUvAccessor ? 1 : 2;
            int idx0Accessor = shareUvAccessor ? 2 : 3;
            int idx1Accessor = shareUvAccessor ? 3 : 4;

            var buf = new List<byte>();
            int posOff = buf.Count; buf.AddRange(posBytes);
            int uv0Off = buf.Count; buf.AddRange(uv0Bytes);
            int uv1Off = buf.Count; if (!shareUvAccessor) buf.AddRange(uv1Bytes);
            int idxOff = buf.Count; buf.AddRange(idxBytes);

            var bv = new StringBuilder();
            bv.Append($"{{\"buffer\":0,\"byteOffset\":{posOff},\"byteLength\":{posBytes.Length}}},");
            bv.Append($"{{\"buffer\":0,\"byteOffset\":{uv0Off},\"byteLength\":{uv0Bytes.Length}}},");
            if (!shareUvAccessor)
                bv.Append($"{{\"buffer\":0,\"byteOffset\":{uv1Off},\"byteLength\":{uv1Bytes.Length}}},");
            bv.Append($"{{\"buffer\":0,\"byteOffset\":{idxOff},\"byteLength\":6}},");
            bv.Append($"{{\"buffer\":0,\"byteOffset\":{idxOff + 6},\"byteLength\":6}}");

            var acc = new StringBuilder();
            acc.Append("{\"bufferView\":0,\"componentType\":5126,\"count\":4,\"type\":\"VEC3\",\"min\":[0,0,0],\"max\":[1,1,0]},");
            acc.Append("{\"bufferView\":1,\"componentType\":5126,\"count\":4,\"type\":\"VEC2\"},");
            if (!shareUvAccessor)
                acc.Append("{\"bufferView\":2,\"componentType\":5126,\"count\":4,\"type\":\"VEC2\"},");
            acc.Append($"{{\"bufferView\":{(shareUvAccessor ? 2 : 3)},\"componentType\":5123,\"count\":3,\"type\":\"SCALAR\"}},");
            acc.Append($"{{\"bufferView\":{(shareUvAccessor ? 3 : 4)},\"componentType\":5123,\"count\":3,\"type\":\"SCALAR\"}}");

            return "{" +
                "\"asset\":{\"version\":\"2.0\"}," +
                $"\"buffers\":[{{\"uri\":\"{DataUri(buf.ToArray())}\",\"byteLength\":{buf.Count}}}]," +
                $"\"bufferViews\":[{bv}]," +
                $"\"accessors\":[{acc}]," +
                "\"materials\":[" +
                    "{\"name\":\"matA\",\"pbrMetallicRoughness\":{\"baseColorFactor\":[1,0,0,1]}}," +
                    "{\"name\":\"matB\",\"pbrMetallicRoughness\":{\"baseColorFactor\":[0,1,0,1]}}" +
                "]," +
                "\"meshes\":[{\"name\":\"quad\",\"primitives\":[" +
                    $"{{\"attributes\":{{\"POSITION\":0,\"TEXCOORD_0\":1}},\"indices\":{idx0Accessor},\"material\":0}}," +
                    $"{{\"attributes\":{{\"POSITION\":0,\"TEXCOORD_0\":{uv1Accessor}}},\"indices\":{idx1Accessor},\"material\":1}}" +
                "]}]," +
                "\"nodes\":[{\"mesh\":0}]," +
                "\"scenes\":[{\"nodes\":[0]}],\"scene\":0}";
        }

        [Fact]
        public void Read_PrimitivesWithSharedPositionsButDifferentUVs_KeepVerticesSeparate()
        {
            string json = TwoPrimitiveQuadJson(shareUvAccessor: false);
            var builder = new DMesh3Builder();
            var opts = ReadOptions.Defaults;
            opts.ReadMaterials = true;
            IOReadResult r = new GLTFReader().Read(new MemoryStream(Encoding.UTF8.GetBytes(json)), opts, builder);
            Assert.Equal(IOCode.Ok, r.code);

            DMesh3 m = Assert.Single(builder.Meshes);
            // Shared POSITION accessor but different TEXCOORD_0 accessors must NOT share vertices (no position welding):
            Assert.Equal(8, m.VertexCount);
            Assert.Equal(2, m.TriangleCount);
            Assert.True(m.HasVertexUVs);
            Assert.True(m.HasTriangleGroups);
            Assert.Equal(0, m.GetTriangleGroup(0));
            Assert.Equal(1, m.GetTriangleGroup(1));
            Assert.Equal(2, builder.Materials.Count);
            Assert.Equal(0, Assert.Single(builder.MaterialAssignment));

            Index3i t0 = m.GetTriangle(0);
            Index3i t1 = m.GetTriangle(1);
            // No shared vertex IDs between primitive 0 and primitive 1:
            var v0 = new HashSet<int> { t0.a, t0.b, t0.c };
            Assert.DoesNotContain(t1.a, v0);
            Assert.DoesNotContain(t1.b, v0);
            Assert.DoesNotContain(t1.c, v0);

            // Primitive 0 keeps uv0 ([0, 0.2]^2); primitive 1 keeps uv1 ([0.5, 0.9]^2):
            Assert.Equal(new Vector2f(0.0f, 0.0f), m.GetVertexUV(t0.a));
            Assert.Equal(new Vector2f(0.2f, 0.0f), m.GetVertexUV(t0.b));
            Assert.Equal(new Vector2f(0.2f, 0.2f), m.GetVertexUV(t0.c));
            Assert.Equal(new Vector2f(0.5f, 0.5f), m.GetVertexUV(t1.a));
            Assert.Equal(new Vector2f(0.9f, 0.9f), m.GetVertexUV(t1.b));
            Assert.Equal(new Vector2f(0.5f, 0.9f), m.GetVertexUV(t1.c));
        }

        [Fact]
        public void Read_SharedAccessors_PreservesMaterialsGroupsAndSupportsReuseAndSimilarityInvariance()
        {
            string sharedJson = TwoPrimitiveQuadJson(shareUvAccessor: true);
            string splitJson = TwoPrimitiveQuadJson(shareUvAccessor: false);

            // Reuse the same GLTFReader across shared -> split -> shared reads:
            var reader = new GLTFReader { ReadMaterials = true };
            var b1 = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, reader.Read(new MemoryStream(Encoding.UTF8.GetBytes(sharedJson)), ReadOptions.Defaults, b1).code);
            Assert.Equal(4, Assert.Single(b1.Meshes).VertexCount);
            Assert.Equal(2, b1.Meshes[0].TriangleCount);
            Assert.Equal(2, b1.Materials.Count);
            Assert.Equal(0, Assert.Single(b1.MaterialAssignment));
            Assert.Equal(0, b1.Meshes[0].GetTriangleGroup(0));
            Assert.Equal(1, b1.Meshes[0].GetTriangleGroup(1));

            var b2 = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, reader.Read(new MemoryStream(Encoding.UTF8.GetBytes(splitJson)), ReadOptions.Defaults, b2).code);
            Assert.Equal(8, Assert.Single(b2.Meshes).VertexCount);

            var b3 = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, reader.Read(new MemoryStream(Encoding.UTF8.GetBytes(sharedJson)), ReadOptions.Defaults, b3).code);
            Assert.Equal(4, Assert.Single(b3.Meshes).VertexCount);
            foreach (int v in b1.Meshes[0].VertexIndices()) {
                Assert.Equal(b1.Meshes[0].GetVertex(v), b3.Meshes[0].GetVertex(v));
                Assert.Equal(b1.Meshes[0].GetVertexUV(v), b3.Meshes[0].GetVertexUV(v));
            }

            // Similarity invariance on multi-material closed cube with shared POSITION + NORMAL accessors:
            DMesh3 baseCube = MakeClosedUnitCube(wantNormals: true);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 transformed = Invariance.Transformed(baseCube, s);
                MeshNormals.QuickCompute(transformed);
                var wm = new WriteMesh(transformed, "cube") {
                    Materials = new List<GenericMaterial> {
                        new PbrMaterial { BaseColorFactor = new Vector4f(1, 0, 0, 1) },
                        new PbrMaterial { BaseColorFactor = new Vector4f(0, 0, 1, 1) }
                    },
                    TriToMaterialMap = new FuncIndexMap(tid => tid < 6 ? 0 : 1)
                };
                var ms = new MemoryStream();
                var wopts = WriteOptions.Defaults;
                wopts.bWriteMaterials = true;
                Assert.Equal(IOCode.Ok, new GLTFWriter().WriteGLB(ms, new List<WriteMesh> { wm }, wopts).code);

                var b = new DMesh3Builder();
                Assert.Equal(IOCode.Ok, reader.Read(new MemoryStream(ms.ToArray()), ReadOptions.Defaults, b).code);
                DMesh3 loaded = Assert.Single(b.Meshes);
                Assert.Equal(8, loaded.VertexCount);
                Assert.Equal(12, loaded.TriangleCount);
                Assert.True(loaded.IsClosed());
                Assert.Equal(2, b.Materials.Count);
                Assert.Equal(0, Assert.Single(b.MaterialAssignment));
                Assert.Equal(6, loaded.TriangleIndices().Count(tid => loaded.GetTriangleGroup(tid) == 0));
                Assert.Equal(6, loaded.TriangleIndices().Count(tid => loaded.GetTriangleGroup(tid) == 1));
            }
        }

        static string BuildMultiPrimitiveGltf(Vector3d[] verts, IReadOnlyList<Index3i>[] primTris, bool sharedAccessors)
        {
            int nv = verts.Length;
            byte[] posBytes = new byte[nv * 12];
            for (int i = 0; i < nv; ++i) {
                Buffer.BlockCopy(BitConverter.GetBytes((float)verts[i].x), 0, posBytes, i * 12, 4);
                Buffer.BlockCopy(BitConverter.GetBytes((float)verts[i].y), 0, posBytes, i * 12 + 4, 4);
                Buffer.BlockCopy(BitConverter.GetBytes((float)verts[i].z), 0, posBytes, i * 12 + 8, 4);
            }

            var buf = new List<byte>();
            var bv = new StringBuilder();
            var acc = new StringBuilder();
            int bvCount = 0;
            int accCount = 0;

            int AddBufferView(byte[] data)
            {
                while (buf.Count % 4 != 0) buf.Add(0);
                int off = buf.Count;
                buf.AddRange(data);
                if (bvCount > 0) bv.Append(',');
                bv.Append($"{{\"buffer\":0,\"byteOffset\":{off},\"byteLength\":{data.Length}}}");
                return bvCount++;
            }

            int AddAccessor(int bvIdx, int componentType, int count, string type)
            {
                if (accCount > 0) acc.Append(',');
                acc.Append($"{{\"bufferView\":{bvIdx},\"componentType\":{componentType},\"count\":{count},\"type\":\"{type}\"}}");
                return accCount++;
            }

            int sharedPosAcc = -1;
            if (sharedAccessors) {
                int posBv = AddBufferView(posBytes);
                sharedPosAcc = AddAccessor(posBv, 5126, nv, "VEC3");
            }

            var prims = new StringBuilder();
            var mats = new StringBuilder();
            for (int pi = 0; pi < primTris.Length; ++pi) {
                int posAcc = sharedAccessors ? sharedPosAcc : AddAccessor(AddBufferView(posBytes), 5126, nv, "VEC3");
                IReadOnlyList<Index3i> tris = primTris[pi];
                byte[] idxBytes = new byte[tris.Count * 6];
                for (int ti = 0; ti < tris.Count; ++ti) {
                    Index3i t = tris[ti];
                    Buffer.BlockCopy(BitConverter.GetBytes((ushort)t.a), 0, idxBytes, ti * 6, 2);
                    Buffer.BlockCopy(BitConverter.GetBytes((ushort)t.b), 0, idxBytes, ti * 6 + 2, 2);
                    Buffer.BlockCopy(BitConverter.GetBytes((ushort)t.c), 0, idxBytes, ti * 6 + 4, 2);
                }
                int idxAcc = AddAccessor(AddBufferView(idxBytes), 5123, tris.Count * 3, "SCALAR");
                if (pi > 0) {
                    prims.Append(',');
                    mats.Append(',');
                }
                prims.Append($"{{\"attributes\":{{\"POSITION\":{posAcc}}},\"indices\":{idxAcc},\"material\":{pi}}}");
                mats.Append($"{{\"name\":\"m{pi}\",\"pbrMetallicRoughness\":{{\"baseColorFactor\":[{(pi == 0 ? 1 : 0)},{(pi == 1 ? 1 : 0)},{(pi >= 2 ? 1 : 0)},1]}}}}");
            }

            return "{" +
                "\"asset\":{\"version\":\"2.0\"}," +
                $"\"buffers\":[{{\"uri\":\"{DataUri(buf.ToArray())}\",\"byteLength\":{buf.Count}}}]," +
                $"\"bufferViews\":[{bv}]," +
                $"\"accessors\":[{acc}]," +
                $"\"materials\":[{mats}]," +
                $"\"meshes\":[{{\"name\":\"m\",\"primitives\":[{prims}]}}]," +
                "\"nodes\":[{\"mesh\":0}]," +
                "\"scenes\":[{\"nodes\":[0]}],\"scene\":0}";
        }

        static (int TriangleCount, int[] GroupCounts, int TotalParts, int ClosedParts, int OpenEdges) MeasureTopology(DMesh3 m, int numGroups)
        {
            int[] groups = new int[numGroups];
            foreach (int tid in m.TriangleIndices()) {
                int g = m.HasTriangleGroups ? m.GetTriangleGroup(tid) : 0;
                Assert.InRange(g, 0, numGroups - 1);
                groups[g]++;
            }
            int openEdges = 0;
            foreach (int eid in m.EdgeIndices())
                if (m.IsBoundaryEdge(eid))
                    openEdges++;
            var cc = new MeshConnectedComponents(m);
            cc.FindConnectedT();
            int closedParts = 0;
            for (int ci = 0; ci < cc.Count; ++ci) {
                bool closed = true;
                foreach (int tid in cc[ci].Indices) {
                    Index3i te = m.GetTriEdges(tid);
                    if (m.IsBoundaryEdge(te.a) || m.IsBoundaryEdge(te.b) || m.IsBoundaryEdge(te.c)) {
                        closed = false;
                        break;
                    }
                }
                if (closed)
                    closedParts++;
            }
            return (m.TriangleCount, groups, cc.Count, closedParts, openEdges);
        }

        static void AssertSharedMatchesSeparate(Vector3d[] verts, IReadOnlyList<Index3i>[] primTris,
            int expectedTriangles, int expectedClosedParts, int expectedOpenEdges)
        {
            string sharedJson = BuildMultiPrimitiveGltf(verts, primTris, sharedAccessors: true);
            string separateJson = BuildMultiPrimitiveGltf(verts, primTris, sharedAccessors: false);

            List<DMesh3> sharedMeshes = ReadJson(sharedJson, out IOReadResult sr);
            List<DMesh3> separateMeshes = ReadJson(separateJson, out IOReadResult sepr);
            Assert.Equal(IOCode.Ok, sr.code);
            Assert.Equal(IOCode.Ok, sepr.code);

            DMesh3 sharedMesh = Assert.Single(sharedMeshes);
            DMesh3 separateMesh = Assert.Single(separateMeshes);
            var s = MeasureTopology(sharedMesh, primTris.Length);
            var sep = MeasureTopology(separateMesh, primTris.Length);

            Assert.Equal(expectedTriangles, sep.TriangleCount);
            Assert.Equal(expectedClosedParts, sep.ClosedParts);
            Assert.Equal(expectedOpenEdges, sep.OpenEdges);

            Assert.Equal(sep.TriangleCount, s.TriangleCount);
            Assert.Equal(sep.GroupCounts, s.GroupCounts);
            Assert.Equal(sep.TotalParts, s.TotalParts);
            Assert.Equal(sep.ClosedParts, s.ClosedParts);
            Assert.Equal(sep.OpenEdges, s.OpenEdges);
        }

        static (Vector3d[] Verts, Index3i[] Tris) ClosedBoxGeometry(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            Vector3d[] v = {
                new Vector3d(x0, y0, z0), new Vector3d(x1, y0, z0), new Vector3d(x1, y1, z0), new Vector3d(x0, y1, z0),
                new Vector3d(x0, y0, z1), new Vector3d(x1, y0, z1), new Vector3d(x1, y1, z1), new Vector3d(x0, y1, z1)
            };
            Index3i[] t = {
                new Index3i(0, 2, 1), new Index3i(0, 3, 2), // -Z
                new Index3i(4, 5, 6), new Index3i(4, 6, 7), // +Z
                new Index3i(0, 1, 5), new Index3i(0, 5, 4), // -Y
                new Index3i(2, 3, 7), new Index3i(2, 7, 6), // +Y
                new Index3i(0, 4, 7), new Index3i(0, 7, 3), // -X
                new Index3i(1, 2, 6), new Index3i(1, 6, 5)  // +X
            };
            return (v, t);
        }

        [Fact]
        public void Read_SharedAccessors_ClosedSurfaceAndBackSide_MatchesSeparateAccessors()
        {
            var (verts, front) = ClosedBoxGeometry(0, 0, 0, 1, 1, 1);
            Index3i[] back = front.Select(t => new Index3i(t.a, t.c, t.b)).ToArray();
            AssertSharedMatchesSeparate(verts, new IReadOnlyList<Index3i>[] { front, back },
                expectedTriangles: 24, expectedClosedParts: 2, expectedOpenEdges: 0);
        }

        [Fact]
        public void Read_SharedAccessors_SameTrianglesWithTwoMaterials_MatchesSeparateAccessors()
        {
            var (verts, front) = ClosedBoxGeometry(0, 0, 0, 1, 1, 1);
            AssertSharedMatchesSeparate(verts, new IReadOnlyList<Index3i>[] { front, front },
                expectedTriangles: 24, expectedClosedParts: 2, expectedOpenEdges: 0);
        }

        [Fact]
        public void Read_SharedAccessors_SecondMaterialOnPartOfSurface_MatchesSeparateAccessors()
        {
            var (verts, front) = ClosedBoxGeometry(0, 0, 0, 1, 1, 1);
            // Primitive 1 repeats the -Z and +Z faces (4 triangles, 8 open boundary edges around the two separate quads).
            Index3i[] overlay = { front[0], front[1], front[2], front[3] };
            AssertSharedMatchesSeparate(verts, new IReadOnlyList<Index3i>[] { front, overlay },
                expectedTriangles: 16, expectedClosedParts: 1, expectedOpenEdges: 8);
        }

        [Fact]
        public void Read_SharedAccessors_TwoBoxesWithCommonWall_MatchesSeparateAccessors()
        {
            // Box 0: [0,1]x[0,1]x[0,1] (verts 0..7); Box 1: [1,2]x[0,1]x[0,1] sharing wall x=1 (verts 1,2,5,6) + verts 8..11.
            Vector3d[] verts = {
                new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0),
                new Vector3d(0, 0, 1), new Vector3d(1, 0, 1), new Vector3d(1, 1, 1), new Vector3d(0, 1, 1),
                new Vector3d(2, 0, 0), new Vector3d(2, 1, 0), new Vector3d(2, 0, 1), new Vector3d(2, 1, 1)
            };
            var (_, box0) = ClosedBoxGeometry(0, 0, 0, 1, 1, 1);
            int[] map1 = { 1, 8, 9, 2, 5, 10, 11, 6 };
            Index3i[] box1 = box0.Select(t => new Index3i(map1[t.a], map1[t.b], map1[t.c])).ToArray();
            AssertSharedMatchesSeparate(verts, new IReadOnlyList<Index3i>[] { box0, box1 },
                expectedTriangles: 24, expectedClosedParts: 2, expectedOpenEdges: 0);
        }

        [Fact]
        public void Read_SharedAccessors_TwoBoxesWithCommonEdge_MatchesSeparateAccessors()
        {
            // Box 0: [0,1]x[0,1]x[0,1] (verts 0..7); Box 1: [1,2]x[1,2]x[0,1] sharing only edge (1,1,0)-(1,1,1) (verts 2,6).
            Vector3d[] verts = {
                new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0),
                new Vector3d(0, 0, 1), new Vector3d(1, 0, 1), new Vector3d(1, 1, 1), new Vector3d(0, 1, 1),
                new Vector3d(2, 1, 0), new Vector3d(2, 2, 0), new Vector3d(1, 2, 0),
                new Vector3d(2, 1, 1), new Vector3d(2, 2, 1), new Vector3d(1, 2, 1)
            };
            var (_, box0) = ClosedBoxGeometry(0, 0, 0, 1, 1, 1);
            int[] map1 = { 2, 8, 9, 10, 6, 11, 12, 13 };
            Index3i[] box1 = box0.Select(t => new Index3i(map1[t.a], map1[t.b], map1[t.c])).ToArray();
            AssertSharedMatchesSeparate(verts, new IReadOnlyList<Index3i>[] { box0, box1 },
                expectedTriangles: 24, expectedClosedParts: 2, expectedOpenEdges: 0);
        }

        [Fact]
        public void Read_SharedAccessors_SingleTrianglePaintedCap_SharesVerticesAndStaysClosed()
        {
            // A 1-triangle second material closing a 3-edge boundary on a tetrahedron meets primitive 0 in 3 plain seams
            // without being the back of an earlier triangle, so it shares the 4 vertices and stays closed.
            Vector3d[] verts = {
                new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1)
            };
            Index3i[] p0 = { new Index3i(0, 1, 3), new Index3i(1, 2, 3), new Index3i(2, 0, 3) };
            Index3i[] p1 = { new Index3i(0, 2, 1) };
            string json = BuildMultiPrimitiveGltf(verts, new IReadOnlyList<Index3i>[] { p0, p1 }, sharedAccessors: true);
            List<DMesh3> meshes = ReadJson(json, out IOReadResult r);
            Assert.Equal(IOCode.Ok, r.code);
            DMesh3 m = Assert.Single(meshes);
            Assert.Equal(4, m.VertexCount);
            Assert.Equal(4, m.TriangleCount);
            Assert.True(m.IsClosed());
            Assert.Equal(3, m.TriangleIndices().Count(tid => m.GetTriangleGroup(tid) == 0));
            Assert.Equal(1, m.TriangleIndices().Count(tid => m.GetTriangleGroup(tid) == 1));
        }

        [Fact]
        public void Read_SharedAccessors_TwoThousandRandomFiles_NeverWorseThanSeparateAccessors()
        {
            var rng = new Random(202701);
            var (boxVerts, boxTris) = ClosedBoxGeometry(0, 0, 0, 1, 1, 1);
            int sharedReused = 0;
            int fallbackUsed = 0;

            for (int iter = 0; iter < 2000; ++iter) {
                Vector3d[] verts;
                IReadOnlyList<Index3i>[] primTris;

                int mode = iter % 4;
                if (mode == 0) {
                    // Random subset / partition of a closed box across 2-3 primitives, sometimes with extra duplicate or back-side tris.
                    verts = boxVerts;
                    int nPrims = 2 + rng.Next(2);
                    var lists = new List<Index3i>[nPrims];
                    for (int pi = 0; pi < nPrims; ++pi) lists[pi] = new List<Index3i>();
                    for (int ti = 0; ti < boxTris.Length; ++ti) {
                        if (rng.Next(5) != 0)
                            lists[rng.Next(nPrims)].Add(boxTris[ti]);
                    }
                    int extras = rng.Next(4);
                    for (int e = 0; e < extras; ++e) {
                        Index3i t = boxTris[rng.Next(boxTris.Length)];
                        if (rng.Next(2) == 0) t = new Index3i(t.a, t.c, t.b);
                        lists[rng.Next(nPrims)].Add(t);
                    }
                    primTris = lists;
                } else {
                    // Random small triangle soup on 4..8 vertices across 2..4 primitives.
                    int nv = 4 + rng.Next(5);
                    verts = new Vector3d[nv];
                    for (int i = 0; i < nv; ++i)
                        verts[i] = new Vector3d(rng.NextDouble() * 4.0 - 2.0, rng.NextDouble() * 4.0 - 2.0, rng.NextDouble() * 4.0 - 2.0);
                    int nPrims = 2 + rng.Next(3);
                    var lists = new List<Index3i>[nPrims];
                    var all = new List<Index3i>();
                    for (int pi = 0; pi < nPrims; ++pi) {
                        int nt = 1 + rng.Next(4);
                        var list = new List<Index3i>(nt);
                        for (int ti = 0; ti < nt; ++ti) {
                            Index3i t;
                            if (all.Count > 0 && rng.Next(4) == 0) {
                                Index3i prev = all[rng.Next(all.Count)];
                                int kind = rng.Next(3);
                                if (kind == 0) t = prev;
                                else if (kind == 1) t = new Index3i(prev.a, prev.c, prev.b);
                                else {
                                    int d = rng.Next(nv);
                                    t = new Index3i(prev.b, prev.a, d);
                                }
                            } else {
                                int a = rng.Next(nv);
                                int b = (a + 1 + rng.Next(nv - 1)) % nv;
                                int c = rng.Next(nv);
                                while (c == a || c == b) c = (c + 1) % nv;
                                t = new Index3i(a, b, c);
                            }
                            list.Add(t);
                            all.Add(t);
                        }
                        lists[pi] = list;
                    }
                    primTris = lists;
                }

                // Ensure at least one primitive has a triangle (avoid degenerate empty-bufferView edge cases).
                bool anyTri = false;
                for (int pi = 0; pi < primTris.Length; ++pi)
                    if (primTris[pi].Count > 0) anyTri = true;
                if (!anyTri)
                    ((List<Index3i>)primTris[0]).Add(new Index3i(0, 1, 2));
                for (int pi = 0; pi < primTris.Length; ++pi)
                    if (primTris[pi].Count == 0)
                        ((List<Index3i>)primTris[pi]).Add(new Index3i(0, 1, 2));

                string sharedJson = BuildMultiPrimitiveGltf(verts, primTris, sharedAccessors: true);
                string separateJson = BuildMultiPrimitiveGltf(verts, primTris, sharedAccessors: false);

                DMesh3 sharedMesh = Assert.Single(ReadJson(sharedJson, out IOReadResult sr));
                DMesh3 separateMesh = Assert.Single(ReadJson(separateJson, out IOReadResult sepr));
                Assert.Equal(IOCode.Ok, sr.code);
                Assert.Equal(IOCode.Ok, sepr.code);

                var s = MeasureTopology(sharedMesh, primTris.Length);
                var sep = MeasureTopology(separateMesh, primTris.Length);

                Assert.True(s.TriangleCount >= sep.TriangleCount,
                    $"iter {iter}: shared lost triangles ({s.TriangleCount} < {sep.TriangleCount})");
                Assert.True(s.TotalParts <= sep.TotalParts,
                    $"iter {iter}: shared had more parts ({s.TotalParts} > {sep.TotalParts})");
                Assert.True(s.OpenEdges <= sep.OpenEdges,
                    $"iter {iter}: shared had more open edges ({s.OpenEdges} > {sep.OpenEdges})");

                if (sharedMesh.VertexCount < separateMesh.VertexCount)
                    sharedReused++;
                else if (separateMesh.VertexCount >= verts.Length * 2)
                    fallbackUsed++;
            }

            Assert.True(sharedReused > 100, $"Expected shared vertex reuse in random cases, got {sharedReused}");
            Assert.True(fallbackUsed > 100, $"Expected own-vertex fallback in random cases, got {fallbackUsed}");
        }

        static string TwoPrimitiveQuadWithAttributeJson(string attrName, float[] attr0, float[] attr1)
        {
            byte[] posBytes = Floats(0, 0, 0, 1, 0, 0, 1, 1, 0, 0, 1, 0);
            byte[] a0Bytes = Floats(attr0);
            byte[] a1Bytes = Floats(attr1);
            byte[] idxBytes = new byte[12];
            ushort[] indices = { 0, 1, 2, 0, 2, 3 };
            Buffer.BlockCopy(indices, 0, idxBytes, 0, idxBytes.Length);

            var buf = new List<byte>();
            int posOff = buf.Count; buf.AddRange(posBytes);
            int a0Off = buf.Count; buf.AddRange(a0Bytes);
            int a1Off = buf.Count; buf.AddRange(a1Bytes);
            int idxOff = buf.Count; buf.AddRange(idxBytes);

            return "{" +
                "\"asset\":{\"version\":\"2.0\"}," +
                $"\"buffers\":[{{\"uri\":\"{DataUri(buf.ToArray())}\",\"byteLength\":{buf.Count}}}]," +
                "\"bufferViews\":[" +
                    $"{{\"buffer\":0,\"byteOffset\":{posOff},\"byteLength\":{posBytes.Length}}}," +
                    $"{{\"buffer\":0,\"byteOffset\":{a0Off},\"byteLength\":{a0Bytes.Length}}}," +
                    $"{{\"buffer\":0,\"byteOffset\":{a1Off},\"byteLength\":{a1Bytes.Length}}}," +
                    $"{{\"buffer\":0,\"byteOffset\":{idxOff},\"byteLength\":6}}," +
                    $"{{\"buffer\":0,\"byteOffset\":{idxOff + 6},\"byteLength\":6}}" +
                "]," +
                "\"accessors\":[" +
                    "{\"bufferView\":0,\"componentType\":5126,\"count\":4,\"type\":\"VEC3\"}," +
                    "{\"bufferView\":1,\"componentType\":5126,\"count\":4,\"type\":\"VEC3\"}," +
                    "{\"bufferView\":2,\"componentType\":5126,\"count\":4,\"type\":\"VEC3\"}," +
                    "{\"bufferView\":3,\"componentType\":5123,\"count\":3,\"type\":\"SCALAR\"}," +
                    "{\"bufferView\":4,\"componentType\":5123,\"count\":3,\"type\":\"SCALAR\"}" +
                "]," +
                "\"meshes\":[{\"name\":\"quad\",\"primitives\":[" +
                    $"{{\"attributes\":{{\"POSITION\":0,\"{attrName}\":1}},\"indices\":3}}," +
                    $"{{\"attributes\":{{\"POSITION\":0,\"{attrName}\":2}},\"indices\":4}}" +
                "]}]," +
                "\"nodes\":[{\"mesh\":0}],\"scenes\":[{\"nodes\":[0]}],\"scene\":0}";
        }

        [Fact]
        public void Read_PrimitivesWithSharedPositionsButDifferentNormals_KeepVerticesSeparate()
        {
            string json = TwoPrimitiveQuadWithAttributeJson(
                "NORMAL",
                new float[] { 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1 },
                new float[] { 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0 });
            DMesh3 m = Assert.Single(ReadJson(json, out IOReadResult r));
            Assert.Equal(IOCode.Ok, r.code);
            Assert.Equal(8, m.VertexCount);
            Assert.Equal(2, m.TriangleCount);
            Assert.True(m.HasVertexNormals);

            Index3i t0 = m.GetTriangle(0);
            Index3i t1 = m.GetTriangle(1);
            foreach (int v in new[] { t0.a, t0.b, t0.c })
                Assert.True(m.GetVertexNormal(v).Distance(Vector3f.AxisZ) < 1e-6f);
            foreach (int v in new[] { t1.a, t1.b, t1.c })
                Assert.True(m.GetVertexNormal(v).Distance(Vector3f.AxisY) < 1e-6f);
        }

        [Fact]
        public void Read_PrimitivesWithSharedPositionsButDifferentColors_KeepVerticesSeparate()
        {
            string json = TwoPrimitiveQuadWithAttributeJson(
                "COLOR_0",
                new float[] { 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0 },
                new float[] { 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1 });
            DMesh3 m = Assert.Single(ReadJson(json, out IOReadResult r));
            Assert.Equal(IOCode.Ok, r.code);
            Assert.Equal(8, m.VertexCount);
            Assert.Equal(2, m.TriangleCount);
            Assert.True(m.HasVertexColors);

            Index3i t0 = m.GetTriangle(0);
            Index3i t1 = m.GetTriangle(1);
            foreach (int v in new[] { t0.a, t0.b, t0.c })
                Assert.True(m.GetVertexColor(v).Distance(new Vector3f(1, 0, 0)) < 1e-6f);
            foreach (int v in new[] { t1.a, t1.b, t1.c })
                Assert.True(m.GetVertexColor(v).Distance(new Vector3f(0, 0, 1)) < 1e-6f);
        }

        [Fact]
        public void Read_SharedAccessors_MaxVerticesCountsSharedBlockOnce()
        {
            // 4 shared vertices across 2 plain-seam primitives must succeed with MaxVertices = 4 and fail with 3.
            string json = TwoPrimitiveQuadJson(shareUvAccessor: true);

            var okBuilder = new DMesh3Builder();
            var okOpts = ReadOptions.Defaults;
            okOpts.Limits = new MeshReadLimits { MaxVertices = 4 };
            IOReadResult okRes = new GLTFReader().Read(new MemoryStream(Encoding.UTF8.GetBytes(json)), okOpts, okBuilder);
            Assert.Equal(IOCode.Ok, okRes.code);
            DMesh3 okMesh = Assert.Single(okBuilder.Meshes);
            Assert.Equal(4, okMesh.VertexCount);
            Assert.Equal(2, okMesh.TriangleCount);

            var failBuilder = new DMesh3Builder();
            var failOpts = ReadOptions.Defaults;
            failOpts.Limits = new MeshReadLimits { MaxVertices = 3 };
            IOReadResult failRes = new GLTFReader().Read(new MemoryStream(Encoding.UTF8.GetBytes(json)), failOpts, failBuilder);
            Assert.Equal(IOCode.FileParsingError, failRes.code);
            Assert.Contains("MaxVertices", failRes.message);
            Assert.Empty(failBuilder.Meshes);

            // When the second primitive cannot share (duplicate triangle -> 8 built vertices), MaxVertices = 4 refuses it.
            Vector3d[] quadVerts = { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0) };
            Index3i[] dupTri = { new Index3i(0, 1, 2) };
            string dupJson = BuildMultiPrimitiveGltf(quadVerts, new IReadOnlyList<Index3i>[] { dupTri, dupTri }, sharedAccessors: true);
            var dupFailBuilder = new DMesh3Builder();
            var dupFailOpts = ReadOptions.Defaults;
            dupFailOpts.Limits = new MeshReadLimits { MaxVertices = 4 };
            IOReadResult dupFail = new GLTFReader().Read(new MemoryStream(Encoding.UTF8.GetBytes(dupJson)), dupFailOpts, dupFailBuilder);
            Assert.Equal(IOCode.FileParsingError, dupFail.code);
            Assert.Contains("MaxVertices", dupFail.message);
            Assert.Empty(dupFailBuilder.Meshes);
        }

        [Fact]
        public void Read_SharedAccessors_BackOfALoneTriangle_KeepsItsOwnVertices()
        {
            Vector3d[] verts = { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1) };
            var prims = new IReadOnlyList<Index3i>[] { new[] { new Index3i(0, 2, 1) }, new[] { new Index3i(1, 2, 0) } };
            string json = BuildMultiPrimitiveGltf(verts, prims, sharedAccessors: true);
            Assert.Equal(8, Assert.Single(ReadJson(json, out _)).VertexCount);

            // placed twice: the second placement needs its own vertices for the back side too
            string twice = json.Replace("\"nodes\":[{\"mesh\":0}]", "\"nodes\":[{\"mesh\":0},{\"mesh\":0,\"translation\":[5,0,0]}]")
                .Replace("\"scenes\":[{\"nodes\":[0]}]", "\"scenes\":[{\"nodes\":[0,1]}]");
            Assert.Equal(new[] { 8, 8 }, ReadJson(twice, out _).Select(m => m.VertexCount));
            foreach (int limit in new[] { 15, 16 }) {
                var options = ReadOptions.Defaults;
                options.Limits = new MeshReadLimits { MaxVertices = limit };
                IOReadResult r = new GLTFReader().Read(new MemoryStream(Encoding.UTF8.GetBytes(twice)), options, new DMesh3Builder());
                Assert.Equal(limit == 16 ? IOCode.Ok : IOCode.FileParsingError, r.code);
            }
        }

        [Fact]
        public void Read_SharedAccessors_EdgeWithTwoTrianglesOnOneSide_MatchesSeparateAccessors()
        {
            Vector3d[] verts = { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1), new Vector3d(0, -1, 0) };
            Index3i one = new Index3i(0, 1, 2);
            Index3i[] two = { new Index3i(1, 0, 3), new Index3i(1, 0, 4) };
            foreach (var prims in new[] { new IReadOnlyList<Index3i>[] { new[] { one }, two }, new IReadOnlyList<Index3i>[] { two, new[] { one } } }) {
                DMesh3 shared = Assert.Single(ReadJson(BuildMultiPrimitiveGltf(verts, prims, sharedAccessors: true), out _));
                DMesh3 separate = Assert.Single(ReadJson(BuildMultiPrimitiveGltf(verts, prims, sharedAccessors: false), out _));
                Assert.Equal(separate.VertexCount, shared.VertexCount);
                Assert.Equal(separate.EdgeCount, shared.EdgeCount);
            }
        }
    }


    public class MiniJsonTests
    {
        [Fact]
        public void Parse_Values()
        {
            var obj = (Dictionary<string, object>)MiniJson.Parse(
                " {\"a\": [1, -2.5e3, true, false, null], \"b\": {\"c\": \"x\\\"y\\\\z\\n\\u00e9\\/\"}, \"e\": {}, \"f\": []} ");
            var a = (List<object>)obj["a"];
            Assert.Equal(new object[] { 1.0, -2500.0, true, false, null }, a.ToArray());
            Assert.Equal("x\"y\\z\né/", ((Dictionary<string, object>)obj["b"])["c"]);
            Assert.Empty((Dictionary<string, object>)obj["e"]);
            Assert.Empty((List<object>)obj["f"]);
        }

        [Fact]
        public void Quote_RoundTrips()
        {
            string s = "tab\t \"q\" back\\slash \u0001 newline\n ümlaut";
            Assert.Equal(s, MiniJson.Parse(MiniJson.Quote(s)));
        }

        [Theory]
        [InlineData("")]
        [InlineData("{")]
        [InlineData("{\"a\" 1}")]
        [InlineData("[1,]")]
        [InlineData("\"unterminated")]
        [InlineData("tru")]
        [InlineData("1 2")]
        [InlineData("\"bad \\x escape\"")]
        public void Parse_Invalid_Throws(string json)
        {
            Assert.Throws<FormatException>(() => MiniJson.Parse(json));
        }

        [Fact]
        public void Parse_DeepNesting_Throws()
        {
            string json = new string('[', 1000) + new string(']', 1000);
            Assert.Throws<FormatException>(() => MiniJson.Parse(json));
        }
    }
}
