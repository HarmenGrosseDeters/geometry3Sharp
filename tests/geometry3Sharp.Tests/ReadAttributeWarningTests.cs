using System.Collections.Generic;
using System.IO;
using System.Text;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4551: colours (and the other data of a file) that a read leaves out are reported
    public class ReadAttributeWarningTests
    {
        static List<string> Read(byte[] data, string format)
        {
            var got = new List<string>();
            Assert.Equal(1, StandardMeshReader.ReadMesh(new MemoryStream(data), format, (message, _) => got.Add(message)).TriangleCount);
            return got;
        }

        static List<string> ReadAll(byte[] threeMF)
        {
            var got = new List<string>();
            Assert.NotNull(StandardMeshReader.ReadMergedMesh(new MemoryStream(threeMF), "3mf", (message, _) => got.Add(message)));
            return got;
        }

        [Theory]
        [InlineData("COFF", " 255 0 0 255", "", "vertex colours are not read")]
        [InlineData("NOFF", " 0 0 1", "", "vertex normals are not read")]
        [InlineData("STOFF", " 0 0", "", "texture coordinates are not read")]
        [InlineData("OFF", "", " 1 0 0", "face colours are not read")]
        [InlineData("OFF", " # a comment", " # a comment", null)]
        [InlineData("OFF", " 255 0 0", "", "values after the vertex coordinates are not read")]
        public void Off_NamesWhatIsNotRead(string header, string vertexExtra, string faceExtra, string expected)
        {
            string off = header + "\n3 1 0\n0 0 0" + vertexExtra + "\n1 0 0" + vertexExtra + "\n0 1 0" + vertexExtra
                + "\n3 0 1 2" + faceExtra + "\n";
            List<string> got = Read(Encoding.ASCII.GetBytes(off), "off");
            if (expected == null)
                Assert.Empty(got);
            else
                Assert.Contains(expected, Assert.Single(got));
        }

        // a repeated triangle is kept once and reported; the same triangle turned the other way is kept
        [Theory]
        [InlineData("off", "OFF\n3 2 0\n0 0 0\n1 0 0\n0 1 0\n3 0 1 2\n3 1 2 0\n")]
        [InlineData("obj", "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\nf 1 2 3\n")]
        [InlineData("stl", "solid a\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\n"
            + "facet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\nendsolid a\n")]
        public void RepeatedTriangles_AreReported(string format, string text)
        {
            Assert.Contains("1 triangles repeat an earlier one", Assert.Single(Read(Encoding.ASCII.GetBytes(text), format)));
        }

        static string AsciiStl(params string[] corners)
        {
            var text = new StringBuilder("solid a\n");
            for (int i = 0; i < corners.Length; ++i)
                text.Append(i % 3 == 0 ? "facet normal 0 0 1\nouter loop\n" : "").Append("vertex " + corners[i] + "\n").Append(i % 3 == 2 ? "endloop\nendfacet\n" : "");
            return text.Append("endsolid a\n").ToString();
        }

        // the reader tries a tolerant weld, which joins the second and the fourth triangle, and then keeps the exact one:
        // all four are in the mesh, so nothing is reported
        [Fact]
        public void NearlyEqualStlTriangles_ThatStayInTheMesh_AreNotReported()
        {
            string stl = AsciiStl("0 0 0", "1 0 0", "1 1 0",   "1 0 0", "0 1 0", "0 0 4e-7",   "0 0 0", "0 0 1", "1 0 0",   "1 1 0", "0 0 4e-7", "1 0 0");
            var got = new List<string>();
            Assert.Equal(4, StandardMeshReader.ReadMesh(new MemoryStream(Encoding.ASCII.GetBytes(stl)), "stl", (message, _) => got.Add(message)).TriangleCount);
            Assert.Empty(got);
        }

        // the repeats of every solid count, and a second read into the same builder reports only its own
        [Fact]
        public void RepeatedTriangles_AreCountedPerRead_OverAllSolids()
        {
            string[] t = { "0 0 0", "1 0 0", "0 1 0" };
            string twice = AsciiStl(t[0], t[1], t[2], t[0], t[1], t[2]), once = AsciiStl(t);
            var got = new List<string>();
            var reader = new StandardMeshReader { MeshBuilder = new DMesh3Builder() };
            reader.warningEvent += (message, _) => got.Add(message);
            foreach (string stl in new[] { twice + twice + once, twice, once })
                Assert.Equal(IOCode.Ok, reader.Read(new MemoryStream(Encoding.ASCII.GetBytes(stl)), "stl", ReadOptions.Defaults).code);
            Assert.Equal(2, got.Count);
            Assert.StartsWith("2 triangles repeat", got[0]);
            Assert.StartsWith("1 triangles repeat", got[1]);
        }

        static byte[] BinaryStl(short attribute)
        {
            var stream = new MemoryStream();
            var writer = new BinaryWriter(stream);
            writer.Write(new byte[80]);
            writer.Write(1);
            foreach (float value in new float[] { 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0 })
                writer.Write(value);
            writer.Write(attribute);
            return stream.ToArray();
        }

        [Fact]
        public void BinaryStl_AttributeBytesAreReported_UnlessTheyAreRead()
        {
            Assert.Contains("1 triangles have attribute bytes", Assert.Single(Read(BinaryStl(0x7c00), "stl")));
            Assert.Contains("1 triangles have attribute bytes", Assert.Single(Read(BinaryStl(unchecked((short)0xfc00)), "stl")));     // (VisCAM sets bit 15)
            Assert.Empty(Read(BinaryStl(0), "stl"));

            var got = new List<string>();
            var reader = new STLReader { WantPerTriAttribs = true };
            reader.warningEvent += (message, _) => got.Add(message);
            var builder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, reader.Read(new BinaryReader(new MemoryStream(BinaryStl(0x7c00))), ReadOptions.Defaults, builder).code);
            Assert.Empty(got);
        }

        [Fact]
        public void ThreeMF_ColoursAreReported_ByTheStandardReader()
        {
            const string objects = "<object id=\"3\" pid=\"1\" pindex=\"0\"><mesh><vertices><vertex x=\"0\" y=\"0\" z=\"0\"/>"
                + "<vertex x=\"1\" y=\"0\" z=\"0\"/><vertex x=\"0\" y=\"1\" z=\"0\"/></vertices>"
                + "<triangles><triangle v1=\"0\" v2=\"1\" v3=\"2\"/></triangles></mesh></object>";
            const string colours = "<m:colorgroup id=\"1\"><m:color color=\"#ff0000\"/></m:colorgroup>";
            const string ns = "xmlns:m=\"http://schemas.microsoft.com/3dmanufacturing/material/2015/02\"";
            const string item = "<item objectid=\"3\"/>";

            Assert.Contains("colours and base materials are not in the meshes",
                Assert.Single(ReadAll(ReadOneMeshTests.ThreeMF(colours + objects, item, ns))));
            Assert.Empty(ReadAll(ReadOneMeshTests.ThreeMF(objects.Replace(" pid=\"1\" pindex=\"0\"", ""), item, ns)));
        }
    }
}
