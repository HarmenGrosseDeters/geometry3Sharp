using System.IO;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3876: normals and UVs that the faces name are kept, also where the file has another number of them than of vertices
    public class OBJAttributeCountTests
    {
        const string Vertices = "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\n";

        static DMesh3 Read(string obj)
        {
            var builder = new DMesh3Builder();
            var result = new OBJReader().Read(new StringReader(obj), ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, result.code);
            return builder.Meshes.Single();
        }

        static int At(DMesh3 m, double x, double y) => m.VertexIndices().Single(v => m.GetVertex(v).Distance(new Vector3d(x, y, 0)) < 1e-9);

        [Fact]
        public void FewerNormalsThanVertices_AreKept()
        {
            DMesh3 m = Read(Vertices + "vn 1 0 0\nvn 0 0 1\nvn -1 0 0\nf 1//1 2//2 3//3\nf 1 3 4\n");
            Assert.True(m.HasVertexNormals);
            Assert.Equal(new Vector3f(1, 0, 0), m.GetVertexNormal(At(m, 0, 0)));
            Assert.Equal(new Vector3f(-1, 0, 0), m.GetVertexNormal(At(m, 1, 1)));
        }

        [Fact]
        public void MoreNormalsAndUVsThanVertices_AreKept()
        {
            DMesh3 m = Read(Vertices + string.Concat(Enumerable.Repeat("vn 1 0 0\nvt 0.5 0.25\n", 6)) + "f 1/1/1 2/2/2 3/3/3\n");
            Assert.True(m.HasVertexNormals && m.HasVertexUVs);
            Assert.Equal(new Vector3f(1, 0, 0), m.GetVertexNormal(At(m, 1, 0)));
            Assert.Equal(new Vector2f(0.5f, 0.25f), m.GetVertexUV(At(m, 1, 0)));
        }

        [Fact]
        public void FewerUVsThanVertices_AreKept()
        {
            DMesh3 m = Read(Vertices + "vt 0.5 0.25\nvt 0.75 0.25\nvt 0.75 1\nf 1/1 2/2 3/3\n");
            Assert.True(m.HasVertexUVs);
            Assert.False(m.HasVertexNormals);
            Assert.Equal(new Vector2f(0.75f, 1), m.GetVertexUV(At(m, 1, 1)));
        }

        // as before: normals that no face names and that are not one per vertex belong to nothing
        [Fact]
        public void NormalsThatNoFaceNames_AreNotAssigned()
        {
            Assert.False(Read(Vertices + "vn 1 0 0\nf 1 2 3\n").HasVertexNormals);
        }

        // a vertex whose faces name no normal (UV) gets the default, also where the file has an entry of its number
        [Fact]
        public void VertexWithoutNamedNormalOrUV_GetsTheDefault()
        {
            DMesh3 m = Read(Vertices + string.Concat(Enumerable.Repeat("vn 1 0 0\nvt 0.5 0.25\n", 6)) + "f 1/1/1 2/2/2 3/3/3\nf 1 3 4\n");
            Assert.Equal(new Vector3f(0, 1, 0), m.GetVertexNormal(At(m, 0, 1)));
            Assert.Equal(Vector2f.Zero, m.GetVertexUV(At(m, 0, 1)));
        }

        // indices beyond the lists name nothing
        [Fact]
        public void IndicesBeyondTheLists_GiveNoNormalsOrUVs()
        {
            DMesh3 m = Read(Vertices + "vn 1 0 0\nvt 0.5 0.25\nf 2/2/2 3/3/3 4/4/4\n");
            Assert.False(m.HasVertexNormals || m.HasVertexUVs);
        }

        // as before: with one per vertex, vertices whose faces name none take their own
        [Fact]
        public void OnePerVertexThatNoFaceNames_AreKept()
        {
            DMesh3 m = Read(Vertices + string.Concat(Enumerable.Repeat("vn 1 0 0\nvt 0.5 0.25\n", 4)) + "f 1 2 3\n");
            Assert.True(m.HasVertexNormals && m.HasVertexUVs);
            Assert.Equal(new Vector3f(1, 0, 0), m.GetVertexNormal(At(m, 1, 1)));
            Assert.Equal(new Vector2f(0.5f, 0.25f), m.GetVertexUV(At(m, 1, 1)));
        }

        // a box with normals beside one without: the hidden-triangle removal must not take the default normals of the second for real ones
        [Fact]
        public void RemoveOccluded_KeepsAPartWithoutNormals()
        {
            var obj = new System.Text.StringBuilder();
            foreach (int x in new[] { 0, 5 })
                foreach (string p in new[] { "0 0", "1 0", "1 1", "0 1" })
                    obj.Append("v " + x + " " + p + "\nv " + (x + 1) + " " + p + "\n");
            for (int i = 0; i < 8; ++i)
                obj.Append("vn 1 0 0\n");
            int[] f = { 1,7,5, 1,5,3, 2,4,6, 2,6,8, 1,3,4, 1,4,2, 5,7,8, 5,8,6, 3,5,6, 3,6,4, 1,2,8, 1,8,7 };
            for (int b = 0; b < 2; ++b)
                for (int i = 0; i < f.Length; i += 3)
                    obj.Append("f" + string.Concat(f.Skip(i).Take(3).Select(v => " " + (v + 8 * b) + (b == 0 ? "//" + v : ""))) + "\n");
            DMesh3 m = Read(obj.ToString());
            Assert.True(m.IsClosed() && m.HasVertexNormals);
            Assert.True(new gs.MeshAutoRepair(m) { RemoveMode = gs.MeshAutoRepair.RemoveModes.Occluded }.Apply());
            Assert.Equal(24, m.TriangleCount);
        }
    }
}
