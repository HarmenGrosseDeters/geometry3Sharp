using System.IO;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3864: every corner of a face is read by its own form (v, v/vt, v//vn, v/vt/vn), not by the form of the first one
    public class OBJFaceCornerFormTests
    {
        const string Header = "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nvt 0.25 0.25\nvt 0.75 0.75\nvn 0 0 1\nvn 1 0 0\n";

        static DMesh3 Read(string face)
        {
            var builder = new DMesh3Builder();
            var result = new OBJReader().Read(new StringReader(Header + face + "\n"), ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, result.code);
            return builder.Meshes.Single();
        }

        static int At(DMesh3 m, double x, double y) => m.VertexIndices().Single(v => m.GetVertex(v).Distance(new Vector3d(x, y, 0)) < 1e-9);

        // the third corner (1, 1, 0) has the second normal and no UV of the file
        [Theory]
        [InlineData("f 1/1/1 2/1/1 3//2")]
        [InlineData("f 1//1 2/1/1 3//2")]
        [InlineData("f 1 2/1/1 3//2")]
        [InlineData("f 1/1/1 2/1/1 3//2 4/1/1")]
        public void CornerWithoutUV_KeepsItsNormal(string face)
        {
            DMesh3 m = Read(face);
            int v = At(m, 1, 1);
            Assert.Equal(new Vector3f(1, 0, 0), m.GetVertexNormal(v));
            Assert.NotEqual(new Vector2f(0.75f, 0.75f), m.GetVertexUV(v));
        }

        [Theory]
        [InlineData("f 1//1 2//1 3/2/2")]
        [InlineData("f 1 2 3/2/2")]
        [InlineData("f 1/1 2/1 3/2/2")]
        [InlineData("f 1//1 2//1 3/2/2 4//1")]
        public void CornerWithAllThree_IsReadAsSuch(string face)
        {
            DMesh3 m = Read(face);
            int v = At(m, 1, 1);
            Assert.Equal(new Vector3f(1, 0, 0), m.GetVertexNormal(v));
            Assert.Equal(new Vector2f(0.75f, 0.75f), m.GetVertexUV(v));
        }

        // the fourth corner of a polygon names no UV and no normal of the file: it takes over none from the third
        [Theory]
        [InlineData("f 1/1/1 2/1/1 3/2/2 4")]
        [InlineData("f 1//1 2//1 3/2/2 4//1")]
        public void CornerAfterACornerWithAllThree_TakesNothingOver(string face)
        {
            DMesh3 m = Read(face);
            int v = At(m, 0, 1);
            Assert.NotEqual(new Vector3f(1, 0, 0), m.GetVertexNormal(v));
            Assert.NotEqual(new Vector2f(0.75f, 0.75f), m.GetVertexUV(v));
        }

        [Theory]
        [InlineData("f 1/1/1 2/1/1 3/2/2 /1/1")]
        [InlineData("f 1/1/1 2/1/1 3/2/2 /1")]
        [InlineData("f 1/1/1 2/1/1 3/2/2 //1")]
        [InlineData("f 1/1/1 2/1/1 3/2/2 /")]
        [InlineData("f 1/1/1 2/1/1 3/2/2 4///1")]
        [InlineData("f 1/1/1 2/1/1 3/2/2 4/1/1/1")]
        [InlineData("f 1/1/1 2/1/1 /1/1")]
        public void CornerThatCannotBeRead_IsAParsingError(string face)
        {
            var result = new OBJReader().Read(new StringReader(Header + face + "\n"), ReadOptions.Defaults, new DMesh3Builder());
            Assert.Equal(IOCode.FileParsingError, result.code);
            Assert.Contains("face corner", result.message);
        }

        [Theory]
        [InlineData("f 1 2 3/1/")]
        [InlineData("f 1 2 3/")]
        [InlineData("f 1 2 3//")]
        public void CornerWithEmptyPartsAtTheEnd_IsRead(string face)
        {
            Assert.Equal(1, Read(face).TriangleCount);
        }
    }
}
