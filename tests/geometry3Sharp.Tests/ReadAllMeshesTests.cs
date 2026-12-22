using System;
using System.IO;
using System.Linq;
using System.Text;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3266: ReadMesh returns the first mesh of a file and drops the others without a message
    public class ReadAllMeshesTests
    {
        static string Stl(params (string name, double x)[] solids)
        {
            var b = new StringBuilder();
            foreach (var (name, x) in solids) {
                b.Append("solid ").Append(name).Append('\n');
                b.Append("facet normal 0 0 1\n outer loop\n");
                b.Append($"  vertex {x} 0 0\n  vertex {x + 1} 0 0\n  vertex {x} 1 0\n");
                b.Append(" endloop\nendfacet\n");
                b.Append("endsolid ").Append(name).Append('\n');
            }
            return b.ToString();
        }

        static Stream Bytes(string s) => new MemoryStream(Encoding.ASCII.GetBytes(s));

        [Fact]
        public void TwoSolids_ReadMeshDropsOne_TheNewCallsDoNot()
        {
            string text = Stl(("a", 0), ("b", 5));
            Assert.Equal(1, StandardMeshReader.ReadMesh(Bytes(text), "stl").TriangleCount);
            var parts = StandardMeshReader.ReadMeshes(Bytes(text), "stl");
            Assert.Equal(2, parts.Count);
            DMesh3 all = StandardMeshReader.ReadMergedMesh(Bytes(text), "stl");
            Assert.Equal(2, all.TriangleCount);
            Assert.Equal(6, all.VertexCount);
            Assert.Equal(2, all.TriangleIndices().Select(all.GetTriangleGroup).Distinct().Count());
            Assert.Equal(6.0, all.GetBounds().Max.x);
        }

        [Fact]
        public void Files_AreReadWhole()
        {
            string path = Path.Combine(Path.GetTempPath(), Guid.NewGuid().ToString("N") + ".stl");
            try {
                File.WriteAllText(path, Stl(("a", 0), ("b", 5), ("c", 9)));
                Assert.Equal(3, StandardMeshReader.ReadMeshes(path).Count);
                Assert.Equal(3, StandardMeshReader.ReadMergedMesh(path).TriangleCount);
            } finally {
                File.Delete(path);
            }
        }

        [Theory]
        [InlineData("obj")]
        [InlineData("ply")]
        [InlineData("3mf")]
        [InlineData("glb")]
        [InlineData("g3mesh")]
        public void TwoMeshesWrittenTogether_AreAllRead(string format)
        {
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();
            DMesh3 moved = new DMesh3(box);
            MeshTransforms.Translate(moved, new Vector3d(5, 0, 0));
            string path = Path.Combine(Path.GetTempPath(), Guid.NewGuid().ToString("N") + "." + format);
            try {
                Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMeshes(path, new() { box, moved }, WriteOptions.Defaults).code);
                int meshes = StandardMeshReader.ReadMeshes(path).Count;
                DMesh3 all = StandardMeshReader.ReadMergedMesh(path);
                // (formats that hold one mesh per file give one, with both boxes)
                Assert.True(meshes >= 1);
                Assert.Equal(2 * box.TriangleCount, all.TriangleCount);
                Assert.Equal(6.0, all.GetBounds().Max.x, 5);
            } finally {
                File.Delete(path);
            }
        }

        [Fact]
        public void OneMesh_IsTheSameAsReadMesh_AndFailuresAreNull()
        {
            string text = Stl(("a", 0));
            DMesh3 one = StandardMeshReader.ReadMesh(Bytes(text), "stl"), all = StandardMeshReader.ReadMergedMesh(Bytes(text), "stl");
            Assert.Equal(one.HasTriangleGroups, all.HasTriangleGroups);
            Assert.Equal(one.VertexIndices().Select(one.GetVertex), all.VertexIndices().Select(all.GetVertex));
            Assert.Null(StandardMeshReader.ReadMergedMesh(Bytes("x"), "nosuchformat"));
            Assert.Null(StandardMeshReader.ReadMeshes("/nonexistent/none.stl"));
        }

        // vertex attributes and groups of the parts survive
        [Fact]
        public void Attributes_AreKeptWhereAPartHasThem()
        {
            DMesh3 plain = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();
            var colored = new DMesh3(plain, true);
            colored.EnableVertexColors(new Vector3f(1, 0, 0));
            colored.EnableTriangleGroups();
            foreach (int tid in colored.TriangleIndices())
                colored.SetTriangleGroup(tid, tid % 2);
            string path = Path.Combine(Path.GetTempPath(), Guid.NewGuid().ToString("N") + ".g3mesh");
            try {
                Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMeshes(path, new() { plain, colored }, WriteOptions.Defaults).code);
                Assert.Equal(2, StandardMeshReader.ReadMeshes(path).Count);
                DMesh3 all = StandardMeshReader.ReadMergedMesh(path);
                Assert.True(all.HasVertexColors);
                var groups = all.TriangleIndices().Select(all.GetTriangleGroup).Distinct().OrderBy(g => g).ToArray();
                Assert.Equal(3, groups.Length);
                Assert.Equal(new Vector3f(1, 0, 0), all.GetVertexColor(plain.VertexCount));
            } finally {
                File.Delete(path);
            }
        }
    }
}
