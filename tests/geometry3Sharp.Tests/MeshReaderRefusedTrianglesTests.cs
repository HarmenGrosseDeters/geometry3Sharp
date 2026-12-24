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
            text.Append("f 2 2 500\n");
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

        // from a file, twice into one builder: each read reports its own
        [Fact]
        public void EachReadOfAFile_ReportsItsOwn()
        {
            string fan = Path.GetTempFileName(), path = Path.ChangeExtension(fan, ".obj"), small = Path.ChangeExtension(fan, ".small.obj");
            try {
                var text = new StringBuilder("v 0 0 0\n");
                for (int i = 0; i < 32768; ++i)
                    text.Append(FormattableString.Invariant($"v {Math.Cos(2 * Math.PI * i / 32768):R} {Math.Sin(2 * Math.PI * i / 32768):R} 0\n"));
                for (int i = 0; i < 32768; ++i)
                    text.Append($"f 1 {i + 2} {(i + 1) % 32768 + 2}\n");
                File.WriteAllText(path, text.ToString());
                File.WriteAllText(small, "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n");
                var builder = new DMesh3Builder();
                foreach (string file in new[] { path, path })
                    Assert.StartsWith("2 triangles are missing", StandardMeshReader.ReadFile(file, ReadOptions.Defaults, builder).message);
                Assert.Equal("(no message)", StandardMeshReader.ReadFile(small, ReadOptions.Defaults, builder).message);
                Assert.Equal(4, builder.RefusedTriangles);
            } finally {
                foreach (string file in new[] { fan, path, small })
                    File.Delete(file);
            }
        }

        // the STL reader welds in a builder of its own: what that one refuses is reported too, once, for each way to weld
        [Theory]
        [InlineData(STLReader.Strategy.AutoBestResult, false)] [InlineData(STLReader.Strategy.AutoBestResult, true)]
        [InlineData(STLReader.Strategy.IdenticalVertexWeld, false)] [InlineData(STLReader.Strategy.TolerantVertexWeld, false)]
        [InlineData(STLReader.Strategy.NoProcessing, false)]
        public void StlFanAboveTheVertexLimit_IsReported(STLReader.Strategy strategy, bool crack)
        {
            const int n = 32776;
            var data = new MemoryStream();
            var writer = new BinaryWriter(data);
            writer.Write(new byte[80]);
            writer.Write(n);
            for (int i = 0; i < n; ++i) {
                for (int k = 0; k < 6; ++k)
                    writer.Write(0f);
                // (a crack within the tolerance, so that the automatic weld takes the tolerant one)
                foreach (int j in new[] { i, (i + 1) % n }) {
                    writer.Write((float)(1000 * Math.Cos(2 * Math.PI * j / n)));
                    writer.Write((float)(1000 * Math.Sin(2 * Math.PI * j / n)));
                    writer.Write(crack && i == 100 && j == 100 ? 5e-7f : 0f);
                }
                writer.Write((short)0);
            }
            writer.Flush();
            data.Position = 0;
            var builder = new DMesh3Builder();
            var reader = new StandardMeshReader(false) { MeshBuilder = builder };
            reader.AddFormatHandler(new StlHandler { Strategy = strategy });
            var warnings = new List<string>();
            reader.warningEvent += (message, extra) => warnings.Add(message);
            var result = reader.Read(data, "stl", ReadOptions.Defaults);
            Assert.Equal(IOCode.Ok, result.code);
            int missing = n - builder.Meshes[0].TriangleCount;
            Assert.Equal(strategy == STLReader.Strategy.NoProcessing ? 0 : 10, missing);
            Assert.Equal(missing, builder.RefusedTriangles);
            Assert.Equal(missing > 0 ? 1 : 0, warnings.Count(w => w.StartsWith("10 triangles are missing")));
        }

        class StlHandler : MeshFormatReader
        {
            public STLReader.Strategy Strategy;
            public List<string> SupportedExtensions => new List<string>() { "stl" };
            public IOReadResult ReadFile(string file, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages) => throw new NotSupportedException();
            public IOReadResult ReadFile(Stream stream, IMeshBuilder builder, ReadOptions options, ParsingMessagesHandler messages)
            {
                var reader = new STLReader { RebuildStrategy = Strategy };
                reader.warningEvent += messages;
                return reader.Read(new BinaryReader(stream), options, builder);
            }
        }
    }
}
