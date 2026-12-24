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
    /// A DMesh3 vertex takes at most 32,766 triangles. A reader doubles a full vertex, keeps every triangle and says
    /// so; before, it returned Ok without the triangles beyond the limit.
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
        public void FanAboveTheVertexLimit_KeepsEveryTriangle(double scale)
        {
            var (result, builder, warnings) = ReadFan(32776, scale);
            Assert.Equal(IOCode.Ok, result.code);
            DMesh3 mesh = builder.Meshes[0];
            Assert.Equal(32776, mesh.TriangleCount);
            Assert.Equal(1, builder.DoubledVertices);
            Assert.Equal(0, builder.RefusedTriangles);
            // the center, doubled at its own position, and one fan that runs on to the new one
            Assert.Equal(32776 + 2, mesh.VertexCount);
            Assert.Equal(2, mesh.VertexIndices().Count(v => mesh.GetVertex(v) == Vector3d.Zero));
            Assert.True(mesh.CheckValidity(true, FailMode.ReturnOnly));
            Assert.StartsWith("1 vertices were doubled", result.message);
            Assert.Equal(result.message, Assert.Single(warnings));
        }

        [Fact]
        public void FanAtTheVertexLimit_IsNotReported()
        {
            var (result, builder, warnings) = ReadFan(32766, 1.0);
            Assert.Equal(IOCode.Ok, result.code);
            Assert.Equal(32766, builder.Meshes[0].TriangleCount);
            Assert.Equal(0, builder.RefusedTriangles);
            Assert.Equal(0, builder.DoubledVertices);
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
                    Assert.StartsWith("1 vertices were doubled", StandardMeshReader.ReadFile(file, ReadOptions.Defaults, builder).message);
                Assert.Equal("(no message)", StandardMeshReader.ReadFile(small, ReadOptions.Defaults, builder).message);
                Assert.Equal(2, builder.DoubledVertices);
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
        public void StlFanAboveTheVertexLimit_KeepsEveryTriangle(STLReader.Strategy strategy, bool crack)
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
            Assert.Equal(n, builder.Meshes[0].TriangleCount);
            int doubled = strategy == STLReader.Strategy.NoProcessing ? 0 : 1;
            Assert.Equal(doubled, builder.DoubledVertices);
            Assert.Equal(doubled, warnings.Count(w => w.StartsWith("1 vertices were doubled")));
        }

        // two fans whose centers are 5e-7 apart: the tolerant weld joins them and has to double the joined center, the
        // exact weld keeps both (step 1: the triangles of a fan come one after the other; 7: they come mixed)
        [Theory] [InlineData(1)] [InlineData(7)]
        public void TwoStlFansThatOnlyTheTolerantWeldJoins_KeepEveryTriangle(int step)
        {
            const int n = 40000;
            var data = new MemoryStream();
            var writer = new BinaryWriter(data);
            writer.Write(new byte[80]);
            writer.Write(n);
            for (int t = 0; t < n; ++t) {
                int i = t * step % n;
                for (int k = 0; k < 5; ++k)
                    writer.Write(0f);
                writer.Write(i < n / 2 ? 0f : 5e-7f);
                foreach (int j in new[] { i, (i + 1) % n }) {
                    writer.Write((float)(1000 * Math.Cos(2 * Math.PI * j / n)));
                    writer.Write((float)(1000 * Math.Sin(2 * Math.PI * j / n)));
                    writer.Write(0f);
                }
                writer.Write((short)0);
            }
            writer.Flush();
            data.Position = 0;
            var builder = new DMesh3Builder();
            var result = new StandardMeshReader { MeshBuilder = builder }.Read(data, "stl", ReadOptions.Defaults);
            Assert.Equal(IOCode.Ok, result.code);
            Assert.Equal(n, builder.Meshes[0].TriangleCount);
            Assert.Equal(0, builder.RefusedTriangles);
            Assert.Equal(0, builder.DoubledVertices);
        }

        // a repeat of a triangle that went to the doubled vertex is a duplicate, and a vertex that does not exist is
        // still refused
        [Fact]
        public void DoubledVertex_RepeatIsADuplicate()
        {
            var builder = new DMesh3Builder();
            builder.AppendNewMesh(false, false, false, false);
            builder.AppendVertex(0, 0, 0);
            const int n = 32770;
            for (int i = 0; i < n; ++i)
                builder.AppendVertex(Math.Cos(2 * Math.PI * i / n), Math.Sin(2 * Math.PI * i / n), 0);
            var tids = new List<int>();
            for (int i = 0; i < n; ++i)
                tids.Add(builder.AppendTriangle(0, i + 1, (i + 1) % n + 1));
            Assert.Equal(tids[n - 2], builder.AppendTriangle(0, n - 1, n));
            Assert.Equal(n, builder.Meshes[0].TriangleCount);
            Assert.Equal(1, builder.DoubledVertices);
            Assert.Equal(DMesh3.InvalidID, builder.AppendTriangle(0, 1, 2 * n));
            Assert.Equal(1, builder.RefusedTriangles);
        }

        // more than two vertices' worth of triangles: the full double is doubled again
        [Fact]
        public void FanThreeTimesTheVertexLimit_DoublesTwice()
        {
            var (result, builder, _) = ReadFan(70000, 1.0);
            Assert.Equal(70000, builder.Meshes[0].TriangleCount);
            Assert.Equal(2, builder.DoubledVertices);
            Assert.StartsWith("2 vertices were doubled", result.message);
            Assert.True(builder.Meshes[0].CheckValidity(true, FailMode.ReturnOnly));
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
