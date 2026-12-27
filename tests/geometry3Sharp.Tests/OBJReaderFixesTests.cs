using System;
using System.IO;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// OBJReader with normal/UV indices that differ from the vertex indices (Triangle.is_complex compared
    /// each index with itself), and the BuildMeshes_ByMaterial path such files now take: it dropped UVs of
    /// meshes without material and all groups, and threw for faces without a normal index.
    /// See docs/internal/Analyse-2026-10.md.
    /// </summary>
    public class OBJReaderFixesTests
    {
        const string Quad = "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\n";

        static DMesh3Builder Read(string obj, ReadOptions options = null, Action<OBJReader> setup = null)
        {
            var reader = new OBJReader();
            setup?.Invoke(reader);
            var builder = new DMesh3Builder();
            IOReadResult result = reader.Read(new StringReader(obj), options ?? ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, result.code);
            return builder;
        }

        static Vector2f ExpectedUV(Vector3d pos)
        {
            // the UVs in the files below are the positions mirrored in x
            return new Vector2f(1 - (float)pos.x, (float)pos.y);
        }

        [Fact]
        public void UVIndicesDifferentFromVertexIndices()
        {
            // four UVs, listed in a different order than the vertices
            string obj = Quad + "vt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\n" + "f 1/2 2/1 3/4\nf 1/2 3/4 4/3\n";
            DMesh3 mesh = Read(obj).Meshes.Single();
            Assert.Equal(2, mesh.TriangleCount);
            Assert.True(mesh.HasVertexUVs);
            foreach (int vid in mesh.VertexIndices())
                Assert.Equal(ExpectedUV(mesh.GetVertex(vid)), mesh.GetVertexUV(vid));
        }

        [Fact]
        public void SharedNormalIndex()
        {
            // one normal for all vertices: was dropped because the normal count differs from the vertex count
            string obj = Quad + "vn 0 0 1\nf 1//1 2//1 3//1\nf 1//1 3//1 4//1\n";
            DMesh3 mesh = Read(obj).Meshes.Single();
            Assert.True(mesh.HasVertexNormals);
            foreach (int vid in mesh.VertexIndices())
                Assert.Equal(Vector3f.AxisZ, mesh.GetVertexNormal(vid));
        }

        [Fact]
        public void GroupsKept()
        {
            string obj = Quad + "vn 0 0 1\ng first\nf 1//1 2//1 3//1\ng second\nf 1//1 3//1 4//1\n";
            DMesh3 mesh = Read(obj).Meshes.Single();
            Assert.True(mesh.HasTriangleGroups);
            Assert.Equal(new[] { 0, 1 }, mesh.TriangleIndices().Select(t => mesh.GetTriangleGroup(t)).OrderBy(g => g).ToArray());
        }

        [Fact]
        public void Materials_GroupsAndUVsWithoutMaterial()
        {
            // two materials take the by-material path, which dropped the groups, and the UVs of the
            // triangles without material
            WithMtl((dir, opt, setup) => {
                string obj = "mtllib test.mtl\n" + Quad + "vt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\n"
                    + "g first\nf 1/2 2/1 3/4\nusemtl red\nf 1/2 3/4 4/3\ng second\nusemtl blue\nf 2/1 3/4 4/3\n";
                DMesh3Builder builder = Read(obj, opt, setup);
                Assert.Equal(3, builder.Meshes.Count);
                Assert.All(builder.Meshes, m => Assert.True(m.HasTriangleGroups));
                var groups = builder.Meshes.Select(m => m.GetTriangleGroup(m.TriangleIndices().Single())).OrderBy(g => g).ToArray();
                Assert.Equal(new[] { 0, 0, 1 }, groups);
                foreach (DMesh3 m in builder.Meshes) {
                    Assert.True(m.HasVertexUVs);
                    foreach (int vid in m.VertexIndices())
                        Assert.Equal(ExpectedUV(m.GetVertex(vid)), m.GetVertexUV(vid));
                }
            });
        }

        static void WithMtl(Action<string, ReadOptions, Action<OBJReader>> f)
        {
            string dir = Path.Combine(Path.GetTempPath(), "g3_obj_tests_" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(dir);
            try {
                File.WriteAllText(Path.Combine(dir, "test.mtl"), "newmtl red\nKd 1 0 0\nnewmtl blue\nKd 0 0 1\n");
                f(dir, new ReadOptions() { ReadMaterials = true }, r => r.MTLFileSearchPaths.Add(dir));
            } finally {
                Directory.Delete(dir, true);
            }
        }

        // one material and faces without it are built apart, so a corner that names no normal gets none by its vertex
        [Fact]
        public void CornersWithoutNormal_BesideOneMaterial_AreWarned()
        {
            WithMtl((dir, options, setup) => {
                string path = Path.Combine(dir, "mixed.obj");
                File.WriteAllText(path, "mtllib test.mtl\nv 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nvn 0 0 1\nvn 0 0 1\nvn 0 0 1\nvn 0 0 1\n" +
                    "f 1 3 4\nusemtl red\nf 1//1 2//2 3//3\n");
                var builder = new DMesh3Builder();
                var reader = new OBJReader();
                setup(reader);
                int warned = 0;
                reader.warningEvent += (message, extra) => warned += message.Contains("name no normal") ? 1 : 0;
                using (var text = new StreamReader(path))
                    Assert.Equal(IOCode.Ok, reader.Read(text, options, builder).code);
                Assert.Equal(1, warned);
            });
        }

        [Fact]
        public void FacesWithAndWithoutNormalIndex()
        {
            string obj = Quad + "vn 0 0 1\nf 1//1 2//1 3//1\nf 1 3 4\n";
            DMesh3 mesh = Read(obj).Meshes.Single();
            Assert.Equal(2, mesh.TriangleCount);
            Assert.True(mesh.HasVertexNormals);
            Index3i t0 = mesh.GetTriangle(0);
            for (int j = 0; j < 3; ++j)
                Assert.Equal(Vector3f.AxisZ, mesh.GetVertexNormal(t0[j]));
        }

        [Fact]
        public void TwoMaterials_FaceWithoutNormalIndex()
        {
            WithMtl((dir, opt, setup) => {
                string obj = "mtllib test.mtl\n" + Quad + "vn 0 0 1\nvt 0 0\n"
                    + "usemtl red\nf 1//1 2//1 3//1\nusemtl blue\nf 1 3 4\n";
                DMesh3Builder builder = Read(obj, opt, setup);
                Assert.Equal(2, builder.Meshes.Count);
                Assert.All(builder.Meshes, m => Assert.Equal(1, m.TriangleCount));
                Assert.Equal(2, builder.Materials.Count);
            });
        }

        [Fact]
        public void SimpleFilesUnchanged()
        {
            // per-vertex normals and UVs with matching indices still take the simple path: vertices are not split
            string obj = Quad + "vn 0 0 1\nvn 0 0 1\nvn 0 0 1\nvn 0 0 1\nvt 1 0\nvt 0 0\nvt 0 1\nvt 1 1\n"
                + "f 1/1/1 2/2/2 3/3/3\nf 1/1/1 3/3/3 4/4/4\n";
            var reader = new OBJReader();
            var builder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, reader.Read(new StringReader(obj), ReadOptions.Defaults, builder).code);
            Assert.False(reader.HasComplexVertices);
            DMesh3 mesh = builder.Meshes.Single();
            Assert.Equal(4, mesh.VertexCount);
            foreach (int vid in mesh.VertexIndices())
                Assert.Equal(ExpectedUV(mesh.GetVertex(vid)), mesh.GetVertexUV(vid));
        }

        static string[] IndexWarnings(string obj)
        {
            var warnings = new System.Collections.Generic.List<string>();
            var reader = new OBJReader();
            reader.warningEvent += (message, extra) => warnings.Add(message);
            Assert.Equal(IOCode.Ok, reader.Read(new StringReader(obj), ReadOptions.Defaults, new DMesh3Builder()).code);
            return warnings.Where(w => w.Contains("index")).ToArray();
        }

        [Theory]
        [InlineData("vn 0 0 1\nf 1//1 2//1 3//2\n", "invalid normal index in 1 triangles (first: line 6; the file has 1 normals)")]
        [InlineData("vn 0 0 1\nf 1//0 2//1 3//1\n", "invalid normal index")]
        [InlineData("vn 0 0 1\nf 1//-3 2//1 3//1\n", "invalid normal index")]       // relative, before the first
        [InlineData("f 1//1 2//1 3//1\n", "the file has 0 normals")]
        [InlineData("vt 0 0\nf 1/2 2/1 3/1\n", "invalid UV index in 1 triangles (first: line 6; the file has 1 UVs)")]
        [InlineData("vt 0 0\nvn 0 0 1\nf 1/1/1 2/1/1 3/2/1\n", "invalid UV index")]
        [InlineData("vt 0 0\nf 1/-3 2/1 3/1\n", "invalid UV index")]                  // relative, before the first
        [InlineData("vn 0 0 1\nf 1//-2 2//1 3//1\n", "invalid normal index")]           // one before the first: stored as "no index"
        [InlineData("vt 0 0\nf 1/-2 2/1 3/1\n", "invalid UV index")]
        public void NormalOrUVIndexOutsideItsList_IsWarned(string faces, string expected)
        {
            Assert.Contains(expected, Assert.Single(IndexWarnings(Quad + faces)));
        }

        [Fact]
        public void ValidIndices_AreNotWarned()
        {
            // by number, relative, a normal that comes after its face, and a quad without any
            Assert.Empty(IndexWarnings(Quad + "vt 0 0\nvn 0 0 1\nf 1/1/1 2/-1/-1 3/1/2\nf 1//2 2//1 3//1\nf 1 2 3 4\nvn 0 0 1\n"));
        }

        [Theory]
        [InlineData("v 5 5 0\nf 1//-2 2//1 3//1\nf 1 3 4\n")]
        [InlineData("v 5 5 0\nf 1/-2 2/1 3/1\nf 1 3 4\n")]
        public void RelativeIndexOneBeforeTheFirst_KeepsTheSharedCorners(string faces)
        {
            Assert.Equal(5, Read(Quad + faces).Meshes.Single().VertexCount);
        }

        [Fact]
        public void ReusedReader_WarnsOnEveryRead()
        {
            var reader = new OBJReader();
            int warnings = 0;
            reader.warningEvent += (message, extra) => warnings += message.Contains("index") ? 1 : 0;
            for (int i = 0; i < 12; ++i)
                reader.Read(new StringReader(Quad + "f 1//1 2//1 3//1\n"), ReadOptions.Defaults, new DMesh3Builder());
            Assert.Equal(12, warnings);
        }

        [Fact]
        public void NormalIndexOnePastTheLast_GetsTheDefaultNormal()
        {
            // a bad normal index must not read past the list of normals
            string obj = Quad + "vn 0 0 1\nf 1//1 2//1 3//2\nf 1//1 3//1 4//1\n";
            DMesh3 mesh = Read(obj).Meshes.Single();
            Assert.Equal(2, mesh.TriangleCount);
            Assert.All(mesh.VertexIndices(), v => Assert.Equal(1.0, mesh.GetVertexNormal(v).Length, 5));
        }
    }
}
