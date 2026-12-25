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
    }
}
