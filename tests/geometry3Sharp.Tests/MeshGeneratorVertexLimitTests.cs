using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3819: a generator does not hand out a mesh with triangles left out at the 32,766 per vertex limit
    public class MeshGeneratorVertexLimitTests
    {
        [Fact]
        public void AboveTheVertexLimit_Throws()
        {
            Assert.Throws<InvalidOperationException>(() => new TrivialDiscGenerator { Slices = 32767 }.Generate().MakeDMesh());
            Assert.Throws<InvalidOperationException>(() => new ConeGenerator { Slices = 40000 }.Generate().MakeDMesh());
            Assert.Throws<InvalidOperationException>(() => new CappedCylinderGenerator { Slices = 40000, WantGroups = true }.Generate().MakeDMesh());
        }

        [Fact]
        public void AtTheVertexLimit_AllTrianglesAreThere()
        {
            var gen = new TrivialDiscGenerator { Slices = 32766 };
            Assert.Equal(32766, gen.Generate().MakeDMesh().TriangleCount);
            Assert.Equal(40000, new TrivialDiscGenerator { Slices = 40000 }.Generate().MakeSimpleMesh().TriangleCount);
        }

        [Fact]
        public void NTMesh_AboveTheVertexLimit_Throws()
        {
            Assert.Throws<InvalidOperationException>(() => new TrivialDiscGenerator { Slices = 32767 }.Generate().MakeNTMesh());
            Assert.Throws<InvalidOperationException>(() => new CappedCylinderGenerator { Slices = 40000, WantGroups = true }.Generate().MakeNTMesh());
            Assert.Equal(32766, new TrivialDiscGenerator { Slices = 32766 }.Generate().MakeNTMesh().TriangleCount);
        }

        class ListGenerator : MeshGenerator
        {
            public Index3i[] List;
            public override MeshGenerator Generate()
            {
                vertices = new VectorArray3d(32770);
                triangles = new IndexArray3i(List.Length);
                for (int i = 0; i < List.Length; ++i)
                    triangles[i] = List[i];
                return this;
            }
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void FullVertexAtAnyCorner_Throws(int corner)
        {
            var list = new Index3i[32767];
            for (int i = 0; i < list.Length; ++i)
                list[i] = corner == 0 ? new Index3i(0, i + 1, i + 2) : corner == 1 ? new Index3i(i + 2, 0, i + 1) : new Index3i(i + 1, i + 2, 0);
            Assert.Throws<InvalidOperationException>(() => new ListGenerator { List = list }.Generate().MakeDMesh());
            Assert.Throws<InvalidOperationException>(() => new ListGenerator { List = list }.Generate().MakeNTMesh());
        }

        // as documented: other triangles that the mesh rejects are skipped
        [Fact]
        public void OtherRejectedTriangles_AreSkipped()
        {
            var list = new[] { new Index3i(0, 1, 2), new Index3i(1, 0, 3), new Index3i(0, 1, 4), new Index3i(5, 5, 6), new Index3i(5, 6, 40000) };
            Assert.Equal(2, new ListGenerator { List = list }.Generate().MakeDMesh().TriangleCount);
            Assert.Equal(3, new ListGenerator { List = list }.Generate().MakeNTMesh().TriangleCount);     // (a third triangle at an edge is allowed there)
        }
    }
}
