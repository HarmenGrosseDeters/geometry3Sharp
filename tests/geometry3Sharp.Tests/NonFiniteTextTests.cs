using System;
using System.IO;
using System.Text;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// "nan" and "infinity" in text files are read the same on every framework. .NET Framework's own parser reads only "NaN",
    /// "Infinity" and "-Infinity" as written, so these tests failed there before MeshIOUtil read the words itself.
    /// </summary>
    public class NonFiniteTextTests
    {
        [Theory]
        [InlineData("nan", double.NaN)]
        [InlineData("NAN", double.NaN)]
        [InlineData("-nan", double.NaN)]
        [InlineData("+NaN", double.NaN)]
        [InlineData(" nan\t", double.NaN)]
        [InlineData("infinity", double.PositiveInfinity)]
        [InlineData("+INFINITY", double.PositiveInfinity)]
        [InlineData("-infinity", double.NegativeInfinity)]
        public void AllParsers_ReadTheWordInAnyCase(string text, double expected)
        {
            Assert.True(MeshIOUtil.TryParseNonFinite(text, out double a));
            Assert.Equal(expected, a);
            Assert.True(MeshIOUtil.TryParseDouble(text, out double b));
            Assert.Equal(expected, b);
            Assert.Equal(expected, MeshIOUtil.ParseDouble(text));
            Assert.Equal((float)expected, MeshIOUtil.ParseFloat(text));
        }

        [Theory]
        [InlineData("")]
        [InlineData("-")]
        [InlineData("inf")]
        [InlineData("nana")]
        [InlineData("na")]
        [InlineData("--nan")]
        [InlineData("infinit")]
        [InlineData("nan(ind)")]
        [InlineData("1.5")]
        public void OtherText_IsNotSuchAWord(string text)
        {
            Assert.False(MeshIOUtil.TryParseNonFinite(text, out _));
        }

        [Fact]
        public void ObjMaterial_WithTheWords_IsRead()
        {
            string dir = Path.Combine(Path.GetTempPath(), "g3nan" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(dir);
            try {
                File.WriteAllText(Path.Combine(dir, "a.mtl"), "newmtl m\nd nan\nTr nan\nNs infinity\nsharpness -INFINITY\nNi NAN\n");
                string obj = Path.Combine(dir, "a.obj");
                File.WriteAllText(obj, "mtllib a.mtl\nv 0 0 0\nv 1 0 0\nv 0 1 0\nusemtl m\nf 1 2 3\n");
                var builder = new DMesh3Builder();
                IOReadResult r = StandardMeshReader.ReadFile(obj, new ReadOptions { ReadMaterials = true }, builder);
                Assert.Equal(IOCode.Ok, r.code);
                var m = (OBJMaterial)Assert.Single(builder.Materials);
                Assert.Equal(float.PositiveInfinity, m.Ns);
                Assert.Equal(float.NegativeInfinity, m.sharpness);
                Assert.True(float.IsNaN(m.Ni));
            } finally {
                Directory.Delete(dir, true);
            }
        }
    }
}
