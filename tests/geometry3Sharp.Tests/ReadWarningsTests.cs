using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4432: the short read methods can hand over the reader's warnings
    public class ReadWarningsTests
    {
        const string Lattice = "<object id=\"3\"><mesh><vertices><vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"5\" y=\"0\" z=\"0\"/></vertices>" +
            "<b:beamlattice radius=\"0.2\" minlength=\"0.01\"><b:beams><b:beam v1=\"0\" v2=\"1\"/></b:beams></b:beamlattice></mesh></object>";

        static byte[] WithLattice() => ReadOneMeshTests.ThreeMF(Lattice, "<item objectid=\"3\"/>",
            "xmlns:b=\"http://schemas.microsoft.com/3dmanufacturing/beamlattice/2017/02\"");

        [Theory]
        [InlineData("3mf", "beam")]
        [InlineData("gltf", "not in the default scene")]
        public void LeftOutContent_IsReported_ByEveryShortMethod(string format, string expected)
        {
            byte[] data = format == "3mf" ? WithLattice() : ReadOneMeshTests.Gltf(true);
            string path = Path.Combine(Path.GetTempPath(), Guid.NewGuid().ToString("N") + "." + format);
            try {
                File.WriteAllBytes(path, data);
                var got = new List<string>();
                ParsingMessagesHandler add = (message, _) => got.Add(message);
                var reads = new Func<object>[] {
                    () => StandardMeshReader.ReadMeshes(path, add),
                    () => StandardMeshReader.ReadMeshes(new MemoryStream(data), format, add),
                    () => StandardMeshReader.ReadMergedMesh(path, add),
                    () => StandardMeshReader.ReadMergedMesh(new MemoryStream(data), format, add),
                };
                foreach (Func<object> read in reads) {
                    got.Clear();
                    Assert.NotNull(read());
                    Assert.Contains(got, m => m.Contains(expected));
                }
                // without a handler the same read works
                Assert.NotNull(StandardMeshReader.ReadMergedMesh(path, (ParsingMessagesHandler)null));
            } finally {
                File.Delete(path);
            }
        }

        // an OFF file with data after its declared faces reads with a warning
        [Fact]
        public void ReadMesh_PassesTheWarnings()
        {
            const string off = "OFF\n3 1 0\n0 0 0\n1 0 0\n0 1 0\n3 0 1 2\n3 2 1 0\n";
            var got = new List<string>();
            ParsingMessagesHandler add = (message, _) => got.Add(message);
            Assert.Equal(1, StandardMeshReader.ReadMesh(new MemoryStream(Encoding.ASCII.GetBytes(off)), "off", add).TriangleCount);
            Assert.NotEmpty(got);
            string path = Path.Combine(Path.GetTempPath(), Guid.NewGuid().ToString("N") + ".off");
            try {
                File.WriteAllText(path, off);
                got.Clear();
                Assert.Equal(1, StandardMeshReader.ReadMesh(path, add).TriangleCount);
                Assert.NotEmpty(got);
                got.Clear();
                File.WriteAllText(path, off.Replace("3 2 1 0\n", ""));
                Assert.NotNull(StandardMeshReader.ReadMesh(path, add));
                Assert.Empty(got);
                Assert.Null(StandardMeshReader.ReadMesh("/nonexistent/none.stl", add));
            } finally {
                File.Delete(path);
            }
        }
    }
}
