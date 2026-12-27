using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Text;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>A reader says where it leaves out content of an ordinary file (bug hunt wave T9, #3930).</summary>
    public class ReaderSilentLossTests
    {
        static (DMesh3 mesh, string warnings) Read(byte[] data, string extension)
        {
            var warnings = new StringBuilder();
            var reader = new StandardMeshReader();
            reader.warningEvent += (message, _) => warnings.AppendLine(message);
            var builder = new DMesh3Builder();
            reader.MeshBuilder = builder;
            IOReadResult result = reader.Read(new MemoryStream(data), extension, ReadOptions.Defaults);
            Assert.True(result.code == IOCode.Ok, result.message);
            return (builder.Meshes[0], warnings.ToString());
        }
        static (DMesh3 mesh, string warnings) Read(string text, string extension) => Read(Encoding.ASCII.GetBytes(text), extension);

        const string Corners = "0 0 0\n1 0 0\n0 1 0\n";
        const string PlyHead = "ply\nformat ascii 1.0\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\n";
        const string PlyFace = "element face 1\nproperty list uchar int vertex_indices\n";

        [Theory]
        [InlineData("obj", "v 0 0 0 1 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n", "all colors are dropped")]
        [InlineData("ply", PlyHead + PlyFace + "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n" + Corners + "3 0 1 2 255 0 0\n", "face colors")]
        [InlineData("ply", PlyHead + PlyFace + "property list uchar float texcoord\nend_header\n" + Corners + "3 0 1 2 6 0 0 1 0 0 1\n", "'texcoord'")]
        [InlineData("ply", PlyHead + "property int red\nproperty int green\nproperty int blue\n" + PlyFace + "end_header\n0 0 0 128 0 0\n1 0 0 0 0 0\n0 1 0 0 0 0\n3 0 1 2\n", "not scaled")]
        [InlineData("xyz", "0 0 0 255 0 0\n1 0 0 0 255 0\n", "colors?")]
        public void LeftOutContentGivesAWarning(string extension, string text, string expected)
        {
            Assert.Contains(expected, Read(text, extension).warnings);
        }

        [Theory]
        [InlineData("obj", "v 0 0 0 1 0 0\nv 1 0 0 0 1 0\nv 0 1 0 0 0 1\nf 1 2 3\n")]
        [InlineData("ply", PlyHead + "property uchar red\nproperty uchar green\nproperty uchar blue\n" + PlyFace + "end_header\n0 0 0 255 0 0\n1 0 0 0 0 0\n0 1 0 0 0 0\n3 0 1 2\n")]
        [InlineData("off", "OFF\n" + "3 1 0\n" + Corners + "3 0 1 2\n")]
        [InlineData("xyz", "0 0 0 0 0 1\n1 0 0 0.6 0.8 0\n")]
        // colors of 0 and 1 need no scaling; a normal a little longer than 1 is not a color
        [InlineData("ply", PlyHead + "property int red\nproperty int green\nproperty int blue\n" + PlyFace + "end_header\n0 0 0 1 0 0\n1 0 0 0 1 0\n0 1 0 0 0 1\n3 0 1 2\n")]
        [InlineData("xyz", "0 0 0 1.2 0 0\n1 0 0 0 1 0\n")]
        [InlineData("obj", "v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0.1\nvt 0.3\nvt 0.5\nf 1/1 2/2 3/3\n")]
        public void CompleteFilesGiveNoWarning(string extension, string text)
        {
            Assert.Equal("", Read(text, extension).warnings);
        }

        [Fact]
        public void ObjTextureCoordinateWithoutVKeepsTheLaterOnes()
        {
            DMesh3 mesh = Read("v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0.1\nvt 0.3 0.4\nvt 0.5 0.6\nf 1/1 2/2 3/3\n", "obj").mesh;
            Assert.Equal(new Vector2f(0.1f, 0), mesh.GetVertexUV(0));
            Assert.Equal(new Vector2f(0.3f, 0.4f), mesh.GetVertexUV(1));
            Assert.Equal(new Vector2f(0.5f, 0.6f), mesh.GetVertexUV(2));
        }

        // a one-value line that is not a number was read before: it stays a warning and keeps its place
        [Theory]
        [InlineData("abc")]
        [InlineData("0.5,0.5")]
        public void ObjTextureCoordinateThatIsNoNumberKeepsItsPlace(string value)
        {
            var (mesh, warnings) = Read("v 0 0 0\nv 1 0 0\nv 0 1 0\nvt " + value + "\nvt 0.3 0.4\nvt 0.5 0.6\nf 1/1 2/2 3/3\n", "obj");
            Assert.Contains("UV has unknown format", warnings);
            Assert.Equal(new Vector2f(0.3f, 0.4f), mesh.GetVertexUV(1));
        }

        [Fact]
        public void ObjWithOneValueTextureCoordinatesHasUVDimensionOne()
        {
            var reader = new OBJReader();
            Assert.Equal(IOCode.Ok, reader.Read(new StringReader("v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0.1\nvt 0.2\nvt 0.3\nf 1/1 2/2 3/3\n"),
                ReadOptions.Defaults, new DMesh3Builder()).code);
            Assert.Equal(1, reader.UVDimension);
        }

        [Fact]
        public void ShortGlbGivesAWarning()
        {
            var stream = new MemoryStream();
            var writer = new GLTFWriter();
            var gen = new TrivialBox3Generator { Box = Box3d.UnitZeroCentered };
            gen.Generate();
            Assert.Equal(IOCode.Ok, writer.WriteGLB(stream, new List<WriteMesh> { new WriteMesh(gen.MakeDMesh()) }, WriteOptions.Defaults).code);
            byte[] data = stream.ToArray();
            Assert.Equal("", Read(data, "glb").warnings);
            byte[] longer = new byte[data.Length + 4];       // bytes after the declared length lose nothing
            data.CopyTo(longer, 0);
            Assert.Equal("", Read(longer, "glb").warnings);
            BitConverter.GetBytes((uint)data.Length + 4).CopyTo(data, 8);
            Assert.Contains("shorter than its header", Read(data, "glb").warnings);
        }

        [Theory]
        [InlineData("meter", true)]
        [InlineData("millimeter", false)]
        public void ThreeMFPartWithAnotherUnitGivesAWarning(string unit, bool expected)
        {
            const string ns = "xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\" xmlns:p=\"http://schemas.microsoft.com/3dmanufacturing/production/2015/06\"";
            var stream = new MemoryStream();
            using (var zip = new ZipArchive(stream, ZipArchiveMode.Create, true)) {
                void Add(string path, string text) { using (var w = new StreamWriter(zip.CreateEntry(path).Open())) w.Write(text); }
                Add("_rels/.rels", "<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\"><Relationship Target=\"/3D/3dmodel.model\" Id=\"r\" "
                    + "Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/></Relationships>");
                Add("3D/3dmodel.model", "<model unit=\"millimeter\" " + ns + "><resources><object id=\"2\"><components><component p:path=\"/3D/part.model\" objectid=\"1\"/>"
                    + "</components></object></resources><build><item objectid=\"2\"/></build></model>");
                Add("3D/part.model", "<model unit=\"" + unit + "\" " + ns + "><resources><object id=\"1\"><mesh><vertices><vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"1\" y=\"0\" z=\"0\"/>"
                    + "<vertex x=\"0\" y=\"1\" z=\"0\"/></vertices><triangles><triangle v1=\"0\" v2=\"1\" v3=\"2\"/></triangles></mesh></object></resources><build/></model>");
            }
            Assert.Equal(expected, Read(stream.ToArray(), "3mf").warnings.Contains("unit"));
        }
    }
}
