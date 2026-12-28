using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Text;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4432: StandardMeshReader.ReadMesh reads files that hold one mesh and refuses the others. Files built here with known parts and volume:
    // tetrahedra of volume 1/6, one of them stretched to 2/6
    public class ReadOneMeshTests
    {
        const double TetVolume = 1.0 / 6.0;
        static readonly Vector3d[] Corners = { new(0, 0, 0), new(1, 0, 0), new(0, 1, 0), new(0, 0, 1) };
        static readonly int[] Faces = { 0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3 };

        // three solids: a tetrahedron, one twice as long in x, and one more
        internal static byte[] Stl()
        {
            var b = new StringBuilder();
            foreach (var (scale, shift) in new[] { (1.0, 0.0), (2.0, 3.0), (1.0, 6.0) }) {
                b.Append("solid s\n");
                for (int f = 0; f < Faces.Length; f += 3) {
                    b.Append("facet normal 0 0 0\nouter loop\n");
                    for (int k = 0; k < 3; ++k) {
                        Vector3d v = Corners[Faces[f + k]];
                        b.Append(FormattableString.Invariant($"vertex {v.x * scale + shift} {v.y} {v.z}\n"));
                    }
                    b.Append("endloop\nendfacet\n");
                }
                b.Append("endsolid s\n");
            }
            return Encoding.ASCII.GetBytes(b.ToString());
        }

        // build items: an assembly of two components (one stretched) and the tetrahedron itself
        internal static byte[] ThreeMF(string extraObject = "", string extraItem = "", string extraNamespace = "")
        {
            var mesh = new StringBuilder("<mesh><vertices>");
            foreach (Vector3d v in Corners)
                mesh.Append(FormattableString.Invariant($"<vertex x=\"{v.x}\" y=\"{v.y}\" z=\"{v.z}\"/>"));
            mesh.Append("</vertices><triangles>");
            for (int f = 0; f < Faces.Length; f += 3)
                mesh.Append($"<triangle v1=\"{Faces[f]}\" v2=\"{Faces[f + 1]}\" v3=\"{Faces[f + 2]}\"/>");
            mesh.Append("</triangles></mesh>");
            string model = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>" +
                "<model xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\" " + extraNamespace + " unit=\"millimeter\">" +
                "<resources><object id=\"1\">" + mesh + "</object>" +
                "<object id=\"2\"><components><component objectid=\"1\"/><component objectid=\"1\" transform=\"2 0 0 0 1 0 0 0 1 3 0 0\"/></components></object>" +
                extraObject + "</resources><build><item objectid=\"2\"/><item objectid=\"1\" transform=\"1 0 0 0 1 0 0 0 1 6 0 0\"/>" +
                extraItem + "</build></model>";
            var ms = new MemoryStream();
            using (var zip = new ZipArchive(ms, ZipArchiveMode.Create, true)) {
                Entry(zip, "_rels/.rels", "<?xml version=\"1.0\"?><Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">" +
                    "<Relationship Target=\"/3D/model.model\" Id=\"r0\" Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/></Relationships>");
                Entry(zip, "3D/model.model", model);
            }
            return ms.ToArray();
        }

        static void Entry(ZipArchive zip, string name, string text)
        {
            using Stream s = zip.CreateEntry(name).Open();
            byte[] b = Encoding.UTF8.GetBytes(text);
            s.Write(b, 0, b.Length);
        }

        static byte[] Buffer48Plus()
        {
            var ms = new MemoryStream();
            var w = new BinaryWriter(ms);
            foreach (Vector3d v in Corners) { w.Write((float)v.x); w.Write((float)v.y); w.Write((float)v.z); }
            foreach (int i in Faces) w.Write((ushort)i);
            return ms.ToArray();    // 48 bytes of positions, 24 of indices
        }

        // one glTF mesh used by three nodes: the root, a translated and stretched one, and a child of a translated parent
        static string GltfJson(string uri, string extra = "") =>
            "{\"asset\":{\"version\":\"2.0\"}," +
            "\"buffers\":[{\"byteLength\":72" + (uri == null ? "" : ",\"uri\":\"" + uri + "\"") + "}]," +
            "\"bufferViews\":[{\"buffer\":0,\"byteLength\":48},{\"buffer\":0,\"byteOffset\":48,\"byteLength\":24}]," +
            "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":4,\"type\":\"VEC3\"}," +
            "{\"bufferView\":1,\"componentType\":5123,\"count\":12,\"type\":\"SCALAR\"}]," +
            "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"indices\":1}]}" + extra + "]," +
            "\"nodes\":[{\"mesh\":0},{\"mesh\":0,\"translation\":[3,0,0],\"scale\":[2,1,1]},{\"translation\":[4,0,0],\"children\":[3]}," +
            "{\"mesh\":0,\"translation\":[2,0,0]}" + (extra == "" ? "" : ",{\"mesh\":1}") + "]," +
            "\"scenes\":[{\"nodes\":[0,1,2]}" + (extra == "" ? "" : ",{\"nodes\":[4]}") + "],\"scene\":0}";

        // secondScene: a second mesh in a scene that is not the default one
        internal static byte[] Gltf(bool secondScene = false) => Encoding.UTF8.GetBytes(GltfJson(
            "data:application/octet-stream;base64," + Convert.ToBase64String(Buffer48Plus()),
            secondScene ? ",{\"primitives\":[{\"attributes\":{\"POSITION\":0},\"indices\":1}]}" : ""));

        static byte[] Glb()
        {
            byte[] json = Encoding.UTF8.GetBytes(GltfJson(null));
            int jsonLength = (json.Length + 3) / 4 * 4;
            byte[] bin = Buffer48Plus();
            var ms = new MemoryStream();
            var w = new BinaryWriter(ms);
            w.Write(0x46546C67u); w.Write(2u); w.Write((uint)(12 + 8 + jsonLength + 8 + bin.Length));
            w.Write((uint)jsonLength); w.Write(0x4E4F534Au); w.Write(json);
            for (int i = json.Length; i < jsonLength; ++i) w.Write((byte)' ');
            w.Write((uint)bin.Length); w.Write(0x004E4942u); w.Write(bin);
            return ms.ToArray();
        }

        static byte[] Bytes(string format) => format switch { "stl" => Stl(), "3mf" => ThreeMF(), "gltf" => Gltf(), "glb" => Glb(), _ => G3Mesh(Tet(Vector3d.Zero), Tet(new Vector3d(6, 0, 0))) };

        static byte[] G3Mesh(params DMesh3[] meshes)
        {
            var ms = new MemoryStream();
            Assert.Equal(IOCode.Ok, new BinaryG3Writer().Write(new BinaryWriter(ms), meshes.Select(m => new WriteMesh(m)).ToList(), WriteOptions.Defaults).code);
            return ms.ToArray();
        }

        static DMesh3 Tet(Vector3d shift)
        {
            var m = new DMesh3();
            foreach (Vector3d v in Corners) m.AppendVertex(v + shift);
            for (int f = 0; f < Faces.Length; f += 3) m.AppendTriangle(Faces[f], Faces[f + 1], Faces[f + 2]);
            return m;
        }

        static void WithFile(string extension, byte[] data, Action<string> test)
        {
            string path = Path.Combine(Path.GetTempPath(), Guid.NewGuid().ToString("N") + "." + extension);
            try {
                File.WriteAllBytes(path, data);
                test(path);
            } finally {
                File.Delete(path);
            }
        }

        static void Refused(Func<DMesh3> read)
        {
            var e = Assert.Throws<NotSupportedException>(() => read());
            Assert.Contains("ReadMeshes", e.Message);
            Assert.Contains("ReadMergedMesh", e.Message);
        }

        // the files hold several objects: ReadMesh refuses, ReadMeshes and ReadMergedMesh have all of them
        [Theory]
        [InlineData("stl", 3, 4)]
        [InlineData("3mf", 2, 4)]
        [InlineData("gltf", 3, 4)]
        [InlineData("glb", 3, 4)]
        [InlineData("g3mesh", 2, 2)]
        public void SeveralObjects_AreRefused_AndReadByTheOtherCalls(string format, int meshes, int volumeInTets)
        {
            byte[] data = Bytes(format);
            Refused(() => StandardMeshReader.ReadMesh(new MemoryStream(data), format));
            WithFile(format.ToUpperInvariant(), data, path => {
                Refused(() => StandardMeshReader.ReadMesh(path));
                Assert.Equal(meshes, StandardMeshReader.ReadMeshes(path).Count);
                DMesh3 all = StandardMeshReader.ReadMergedMesh(path);
                Assert.True(all.IsClosed());
                Assert.Equal(volumeInTets * TetVolume, MeshFormatTestUtil.Volume(all), 6);
                Assert.Equal(7.0, all.GetBounds().Max.x, 6);
            });
        }

        // 3MF and glTF are refused by their extension: also with one object, and without opening the file
        [Theory]
        [InlineData("3mf")]
        [InlineData("gltf")]
        [InlineData("glb")]
        public void ObjectFormats_AreRefused_AlsoWithOneObject(string format)
        {
            DMesh3 one = Tet(Vector3d.Zero);
            WithFile(format, Array.Empty<byte>(), path => {
                Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(path, one, WriteOptions.Defaults).code);
                Assert.Single(StandardMeshReader.ReadMeshes(path));
                Refused(() => StandardMeshReader.ReadMesh(path));
                Refused(() => StandardMeshReader.ReadMesh(new MemoryStream(File.ReadAllBytes(path)), format));
            });
            Refused(() => StandardMeshReader.ReadMesh("/nonexistent/none." + format));
        }

        // formats and files with one mesh read as before: the mesh that the reader built, bit for bit
        [Theory]
        [InlineData("obj")]
        [InlineData("off")]
        [InlineData("stl")]
        [InlineData("ply")]
        [InlineData("g3mesh")]
        [InlineData("xyz")]
        public void OneMesh_IsReadUnchanged(string format)
        {
            WithFile(format, Array.Empty<byte>(), path => {
                Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(path, Tet(Vector3d.Zero), WriteOptions.Defaults).code);
                var builder = new DMesh3Builder();
                Assert.Equal(IOCode.Ok, StandardMeshReader.ReadFile(path, ReadOptions.Defaults, builder).code);
                Assert.Single(builder.Meshes);
                DMesh3 read = StandardMeshReader.ReadMesh(path);
                Assert.Equal(4, read.VertexCount);
                Assert.Equal("", Invariance.Difference(builder.Meshes[0], read));
            });
        }

        // a solid or mesh without vertices does not count, whether it comes first or last
        [Fact]
        public void EmptyObject_DoesNotCount()
        {
            string all = Encoding.ASCII.GetString(Stl()), end = "endsolid s\n";
            string tet = all.Substring(0, all.IndexOf(end, StringComparison.Ordinal) + end.Length);
            foreach (string text in new[] { "solid e\nendsolid e\n" + tet, tet + "solid e\nendsolid e\n" })
                Assert.Equal(4, StandardMeshReader.ReadMesh(new MemoryStream(Encoding.ASCII.GetBytes(text)), "stl").TriangleCount);
            Assert.Equal(4, StandardMeshReader.ReadMesh(new MemoryStream(G3Mesh(new DMesh3(), Tet(Vector3d.Zero))), "g3mesh").TriangleCount);
        }
    }
}
