using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// A DMesh3 vertex takes at most 32,766 triangles. A read that leaves triangles out for that says so; before, it
    /// returned Ok without a word.
    /// </summary>
    public class MeshReaderRefusedTrianglesTests
    {
        static (IOReadResult result, DMesh3Builder builder, List<string> warnings) ReadFan(int n, double scale)
        {
            var text = new StringBuilder("v 0 0 0\n");
            for (int i = 0; i < n; ++i)
                text.Append(FormattableString.Invariant($"v {scale * Math.Cos(2 * Math.PI * i / n):R} {scale * Math.Sin(2 * Math.PI * i / n):R} 0\n"));
            for (int i = 0; i < n; ++i)
                text.Append($"f 1 {i + 2} {(i + 1) % n + 2}\n");
            // (and a face that names a vertex twice: it has no surface and is not reported)
            text.Append("f 2 2 3\n");
            var builder = new DMesh3Builder();
            var reader = new StandardMeshReader { MeshBuilder = builder };
            var warnings = new List<string>();
            reader.warningEvent += (message, data) => warnings.Add(message);
            var result = reader.Read(new MemoryStream(Encoding.ASCII.GetBytes(text.ToString())), "obj", ReadOptions.Defaults);
            return (result, builder, warnings);
        }

        [Theory]
        [InlineData(1.0)]
        [InlineData(1.0 / 1024)]
        [InlineData(1024.0)]
        public void FanAboveTheVertexLimit_IsReported(double scale)
        {
            var (result, builder, warnings) = ReadFan(32776, scale);
            Assert.Equal(IOCode.Ok, result.code);
            Assert.Equal(32766, builder.Meshes[0].TriangleCount);
            Assert.Equal(10, builder.RefusedTriangles);
            Assert.StartsWith("10 triangles are missing", result.message);
            Assert.Equal(result.message, Assert.Single(warnings));
        }

        [Fact]
        public void FanAtTheVertexLimit_IsNotReported()
        {
            var (result, builder, warnings) = ReadFan(32766, 1.0);
            Assert.Equal(IOCode.Ok, result.code);
            Assert.Equal(32766, builder.Meshes[0].TriangleCount);
            Assert.Equal(0, builder.RefusedTriangles);
            Assert.Equal("(no message)", result.message);
            Assert.Empty(warnings);
        }
    }
}
