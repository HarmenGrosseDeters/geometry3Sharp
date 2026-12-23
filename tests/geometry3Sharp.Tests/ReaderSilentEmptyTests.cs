using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Text;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Files with content that read as empty or incomplete: each must now be read, fail, or give a warning (#3430).
    /// </summary>
    public class ReaderSilentEmptyTests
    {
        sealed class Read
        {
            public IOReadResult Result;
            public DMesh3Builder Builder = new DMesh3Builder();
            public List<string> Warnings = new List<string>();
            public int Triangles => Builder.Meshes.Sum(m => m.TriangleCount);
            public string All => string.Join("|", Warnings);
        }

        static Read ReadBytes(byte[] data, string extension)
        {
            var read = new Read();
            var reader = new StandardMeshReader() { MeshBuilder = read.Builder };
            reader.warningEvent += (message, extra) => read.Warnings.Add(message);
            read.Result = reader.Read(new MemoryStream(data), extension, ReadOptions.Defaults);
            return read;
        }

        static Read ReadText(string text, string extension) => ReadBytes(Encoding.UTF8.GetBytes(text), extension);

        const string Core = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02";
        const string Legacy = "http://schemas.microsoft.com/3dmanufacturing/2013/01";

        const string Tetra = "<mesh><vertices><vertex x='0' y='0' z='0'/><vertex x='1' y='0' z='0'/><vertex x='0' y='1' z='0'/>"
            + "<vertex x='0' y='0' z='1'/></vertices><triangles><triangle v1='0' v2='2' v3='1'/><triangle v1='0' v2='1' v3='3'/>"
            + "<triangle v1='1' v2='2' v3='3'/><triangle v1='2' v2='0' v3='3'/></triangles></mesh>";

        static byte[] Package(string model)
        {
            var ms = new MemoryStream();
            using (var zip = new ZipArchive(ms, ZipArchiveMode.Create, true))
            using (var w = new StreamWriter(zip.CreateEntry("3D/3dmodel.model").Open()))
                w.Write(model);
            return ms.ToArray();
        }

        static Read ReadModel(string ns, string resources, string attributes = "") => ReadBytes(Package(
            $"<model xmlns='{ns}' {attributes}><resources>{resources}</resources><build><item objectid='1'/></build></model>"), "3mf");

        static readonly string Object = "<object id='1'>" + Tetra + "</object>";

        [Fact]
        public void ThreeMF_LegacyNamespace_IsRead()
        {
            Read read = ReadModel(Legacy, Object, "unit='meter'");
            Assert.Equal(IOCode.Ok, read.Result.code);
            Assert.Equal(4, read.Triangles);
            Assert.Equal(1000.0, read.Builder.Meshes[0].CachedBounds.Max.x);
            Assert.Empty(read.Warnings);
        }

        [Theory]
        [InlineData("urn:unknown")]
        [InlineData("")]
        public void ThreeMF_UnknownNamespace_Fails(string ns)
        {
            Read read = ReadModel(ns, Object);
            Assert.Equal(IOCode.FileParsingError, read.Result.code);
            Assert.Empty(read.Builder.Meshes);
        }

        [Theory]
        [InlineData("<object id='1'/>", "", "has no triangles")]
        [InlineData("<object id='1'><s:slices xmlns:s='urn:s'/></object>", "", "has no triangles")]
        [InlineData("<object id='1'/><object id='1'/>", "", "used twice")]
        [InlineData(null, "unit='mm'", "unknown 3MF unit")]
        [InlineData(null, "xmlns:s='urn:s' requiredextensions='s'", "requires the extension urn:s")]
        public void ThreeMF_ContentThatIsNotRead_Warns(string resources, string attributes, string warning)
        {
            Read read = ReadModel(Core, resources ?? Object, attributes);
            Assert.Equal(IOCode.Ok, read.Result.code);
            Assert.Contains(warning, read.All);
        }

        [Fact]
        public void ThreeMF_HarmlessRequiredExtension_NoWarning()
        {
            Read read = ReadModel(Core, Object,
                "xmlns:p='http://schemas.microsoft.com/3dmanufacturing/production/2015/06' requiredextensions='p'");
            Assert.Equal(4, read.Triangles);
            Assert.Empty(read.Warnings);
        }

        const string Facet = "facet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\n";

        static byte[] BinaryStl(int declared, int actual)
        {
            var ms = new MemoryStream();
            var w = new BinaryWriter(ms);
            w.Write(new byte[80]);
            w.Write(declared);
            for (int i = 0; i < actual; ++i) {
                foreach (float f in new float[] { 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, i })
                    w.Write(f);
                w.Write((short)0);
            }
            return ms.ToArray();
        }

        [Fact]
        public void Stl_NoEndsolid_Warns()
        {
            Assert.Contains("without endsolid", ReadText("solid a\n" + Facet, "stl").All);
            foreach (string end in new[] { "endsolid\n", "end solid a\n", "endsolid_a\n" })
                Assert.Empty(ReadText("solid a\n" + Facet + end, "stl").Warnings);
            Assert.Contains("empty", ReadText("", "stl").All);
        }

        [Fact]
        public void Stl_BinaryCountAndData()
        {
            Assert.Empty(ReadBytes(BinaryStl(2, 2), "stl").Warnings);
            Assert.Contains("after the 0 declared", ReadBytes(BinaryStl(0, 2), "stl").All);
            Read less = ReadBytes(BinaryStl(1, 2), "stl");
            Assert.Equal(1, less.Triangles);
            Assert.Contains("50 bytes after", less.All);
            Assert.Equal(IOCode.Ok, ReadBytes(BinaryStl(0, 0), "stl").Result.code);
        }

        const string Off = "OFF\n3 1 0\n0 0 0\n1 0 0\n0 1 0\n3 0 1 2\n";

        [Fact]
        public void Off_CountsAndData()
        {
            Assert.Empty(ReadText(Off + "\n# end\n\0\0\u001a", "off").Warnings);
            Assert.Contains("data after", ReadText(Off + "3 0 2 1\n", "off").All);
            Assert.Contains("data after", ReadText("OFF\n0 0 0\n0 0 0\n", "off").All);
            Assert.Equal(IOCode.FileParsingError, ReadText("OFF\n-1 0 0\n0 0 0\n", "off").Result.code);
            Assert.Equal(IOCode.FileParsingError, ReadText("OFF\n0 -1 0\n", "off").Result.code);
        }

        const string Ply = "ply\nformat ascii 1.0\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\n";
        const string PlyVertices = "0 0 0\n1 0 0\n0 1 0\n";

        [Theory]
        [InlineData("tristrips", "3 0 1 2\n", "'tristrips' is not read")]
        [InlineData("face", "3 0 1 2\n3 0 2 1\n", "data after")]
        [InlineData("face", "3 0 1 2\n", "")]
        public void Ply_ContentThatIsNotRead_Warns(string element, string data, string warning)
        {
            Read read = ReadText(Ply + $"element {element} 1\nproperty list uchar int vertex_indices\nend_header\n" + PlyVertices + data, "ply");
            Assert.Equal(IOCode.Ok, read.Result.code);
            if (warning == "")
                Assert.Empty(read.Warnings);
            else
                Assert.Contains(warning, read.All);
        }

        [Theory]
        [InlineData(0, false)]
        [InlineData(2, false)]
        [InlineData(5, true)]
        public void Ply_BinaryTrailingBytes_Warn(int extra, bool warns)
        {
            var ms = new MemoryStream();
            byte[] header = Encoding.ASCII.GetBytes("ply\nformat binary_little_endian 1.0\nelement vertex 1\n"
                + "property float x\nproperty float y\nproperty float z\nend_header\n");
            ms.Write(header, 0, header.Length);
            ms.Write(new byte[12 + extra], 0, 12 + extra);
            Assert.Equal(warns, ReadBytes(ms.ToArray(), "ply").All.Contains("data after"));
        }

        const string ObjTriangle = "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n";

        [Theory]
        [InlineData("F 1 3 2\n", "upper-case")]
        [InlineData("surf 0 1 0 1 1 2 3\n", "free-form")]
        public void Obj_IgnoredGeometry_Warns(string line, string warning)
        {
            Assert.Contains(warning, ReadText(ObjTriangle + line, "obj").All);
        }

        static string Gltf(string extra, int count = 3, int mode = 4)
        {
            var bytes = new byte[36];
            float[] f = { 0, 0, 0, 1, 0, 0, 0, 1, 0 };
            Buffer.BlockCopy(f, 0, bytes, 0, 36);
            return "{\"asset\":{\"version\":\"2.0\"},\"buffers\":[{\"byteLength\":36,\"uri\":\"data:application/octet-stream;base64,"
                + Convert.ToBase64String(bytes) + "\"}],\"bufferViews\":[{\"buffer\":0,\"byteLength\":36}],\"accessors\":[{\"bufferView\":0,"
                + "\"componentType\":5126,\"count\":" + count + ",\"type\":\"VEC3\"}],\"meshes\":[{\"primitives\":[{\"attributes\":"
                + "{\"POSITION\":0},\"mode\":" + mode + "}]}]" + extra + "}";
        }

        [Theory]
        [InlineData(",\"nodes\":[{\"mesh\":0}],\"scenes\":[{},{\"nodes\":[0]}]", 3, 4, "shows none")]
        [InlineData("", 2, 4, "whole triangles")]
        [InlineData("", 2, 5, "whole triangles")]
        [InlineData(",\"extensionsRequired\":[\"X_unknown\"]", 3, 4, "requires the extension X_unknown")]
        [InlineData(",\"extensionsRequired\":[\"KHR_mesh_quantization\",\"KHR_materials_unlit\",\"MSFT_texture_dds\"]", 3, 4, "")]
        public void Gltf_ContentThatIsNotRead_Warns(string extra, int count, int mode, string warning)
        {
            Read read = ReadText(Gltf(extra, count, mode), "gltf");
            Assert.Equal(IOCode.Ok, read.Result.code);
            if (warning == "")
                Assert.Empty(read.Warnings);
            else
                Assert.Contains(warning, read.All);
        }

        [Fact]
        public void Gltf_MeshWithoutPrimitives_Warns()
        {
            Read read = ReadText("{\"asset\":{\"version\":\"2.0\"},\"meshes\":[{\"primitives\":[]}]}", "gltf");
            Assert.Contains("no primitives", read.All);
        }

        [Theory]
        [InlineData("3 0 1 2\n\0\u001a", "")]
        [InlineData("3 0 1 2\nx", "data after")]
        public void Ply_PaddingAfterTheData(string data, string warning)
        {
            Read read = ReadText(Ply + "element face 1\nproperty list uchar int vertex_indices\nend_header\n" + PlyVertices + data, "ply");
            Assert.Equal(warning == "" ? 0 : 1, read.Warnings.Count);
        }

        [Fact]
        public void G3Mesh_NegativeCount_Fails()
        {
            Assert.Equal(IOCode.FileParsingError, ReadBytes(BitConverter.GetBytes(-1), "g3mesh").Result.code);
        }
    }
}
