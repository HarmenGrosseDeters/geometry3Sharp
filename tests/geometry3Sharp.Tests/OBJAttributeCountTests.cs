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
    }
}
