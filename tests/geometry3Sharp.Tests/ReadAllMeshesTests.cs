using System;
using System.IO;
using System.Linq;
using System.Text;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3266, #4432: ReadMeshes and ReadMergedMesh read a file with several meshes whole; ReadMesh refuses it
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
        public void TwoSolids_ReadMeshRefuses_TheOthersReadBoth()
        {
            string text = Stl(("a", 0), ("b", 5));
            Assert.Throws<NotSupportedException>(() => StandardMeshReader.ReadMesh(Bytes(text), "stl"));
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
        [InlineData("obj", 1)]
        [InlineData("ply", 1)]
        [InlineData("3mf", 2)]
        [InlineData("glb", 2)]
        [InlineData("g3mesh", 2)]
        public void TwoMeshesWrittenTogether_AreAllRead(string format, int expectedMeshes)
        {
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();
            DMesh3 moved = new DMesh3(box);
            MeshTransforms.Translate(moved, new Vector3d(5, 0, 0));
            string path = Path.Combine(Path.GetTempPath(), Guid.NewGuid().ToString("N") + "." + format);
            try {
                Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMeshes(path, new() { box, moved }, WriteOptions.Defaults).code);
                int meshes = StandardMeshReader.ReadMeshes(path).Count;
                DMesh3 all = StandardMeshReader.ReadMergedMesh(path);
                // (formats whose writer joins the meshes give one, with both boxes)
                Assert.Equal(expectedMeshes, meshes);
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

        // group ids of the parts are renumbered, so large ones do not wrap and a triangle without a group stays without
        [Fact]
        public void LargeAndMissingGroups_AreRenumbered()
        {
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();
            var part = new DMesh3(box, true);
            part.EnableTriangleGroups();
            foreach (int tid in part.TriangleIndices())
                part.SetTriangleGroup(tid, tid == 0 ? DMesh3.InvalidID : 2000000000);
            string path = Path.Combine(Path.GetTempPath(), Guid.NewGuid().ToString("N") + ".g3mesh");
            try {
                Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMeshes(path, new() { part, part }, WriteOptions.Defaults).code);
                DMesh3 all = StandardMeshReader.ReadMergedMesh(path);
                var groups = all.TriangleIndices().Select(all.GetTriangleGroup).Distinct().OrderBy(g => g).ToArray();
                Assert.Equal(new[] { DMesh3.InvalidID, 0, 1 }, groups);
            } finally {
                File.Delete(path);
            }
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
