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

        // a builder with a full center (vertex 0) and more rim vertices than triangles
        static DMesh3Builder FullCenter(Vector3d center, bool attributes = false)
        {
            const int n = 32766, rim = 33000;
            var builder = new DMesh3Builder();
            builder.AppendNewMesh(attributes, attributes, attributes, true);
            builder.AppendVertex(attributes ? new NewVertexInfo(center, new Vector3f(0, 0, 1), new Vector3f(0.1f, 0.2f, 0.3f), new Vector2f(0.4f, 0.5f)) : new NewVertexInfo(center));
            for (int i = 0; i < rim; ++i)
                builder.AppendVertex(Math.Cos(2 * Math.PI * i / rim), Math.Sin(2 * Math.PI * i / rim), 0);
            for (int i = 0; i < n; ++i)
                builder.AppendTriangle(0, i + 1, i + 2, 1);
            Assert.Equal(0, builder.DoubledVertices);
            return builder;
        }

        // the back side of a triangle at a doubled vertex is non-manifold as everywhere else, not welded to its front
        [Theory] [InlineData(DMesh3Builder.AddTriangleFailBehaviors.DuplicateAllVertices)] [InlineData(DMesh3Builder.AddTriangleFailBehaviors.DiscardTriangle)]
        public void DoubledVertex_BackSideIsNotWelded(DMesh3Builder.AddTriangleFailBehaviors behavior)
        {
            DMesh3Builder builder = FullCenter(Vector3d.Zero);
            builder.NonManifoldTriBehavior = behavior;
            DMesh3 mesh = builder.Meshes[0];
            int front = builder.AppendTriangle(0, 32900, 32950), back = builder.AppendTriangle(0, 32950, 32900);
            Assert.Equal(new Index3i(-1, -1, -1), mesh.GetTriNeighbourTris(front));
            if (behavior == DMesh3Builder.AddTriangleFailBehaviors.DiscardTriangle)
                Assert.Equal(DMesh3.NonManifoldID, back);
            else
                Assert.Equal(new Index3i(-1, -1, -1), mesh.GetTriNeighbourTris(back));
        }

        // a triangle at a full vertex whose far edge has two triangles gets its own vertices or is discarded: nothing is doubled for it
        [Theory] [InlineData(DMesh3Builder.AddTriangleFailBehaviors.DuplicateAllVertices)] [InlineData(DMesh3Builder.AddTriangleFailBehaviors.DiscardTriangle)]
        public void FullVertex_NonManifoldTriangleLeavesNoLooseDouble(DMesh3Builder.AddTriangleFailBehaviors behavior)
        {
            DMesh3Builder builder = FullCenter(Vector3d.Zero);
            builder.NonManifoldTriBehavior = behavior;
            DMesh3 mesh = builder.Meshes[0];
            int up = builder.AppendVertex(0, 0, 1), down = builder.AppendVertex(0, 0, -1);
            builder.AppendTriangle(32900, 32950, up);
            builder.AppendTriangle(32950, 32900, down);
            int vertices = mesh.VertexCount, triangles = mesh.TriangleCount;
            builder.AppendTriangle(0, 32900, 32950);
            int added = behavior == DMesh3Builder.AddTriangleFailBehaviors.DiscardTriangle ? 0 : 1;
            Assert.Equal(triangles + added, mesh.TriangleCount);
            Assert.Equal(vertices + 3 * added, mesh.VertexCount);
            Assert.Equal(0, builder.DoubledVertices);
        }

        [Theory] [InlineData(0.0)] [InlineData(double.NaN)]
        public void DoubledVertex_IsOneForAllItsTriangles_WithItsAttributes(double x)
        {
            DMesh3Builder builder = FullCenter(new Vector3d(x, 0, 0), true);
            DMesh3 mesh = builder.Meshes[0];
            for (int i = 0; i < 10; ++i)
                Assert.Equal(7, mesh.GetTriangleGroup(builder.AppendTriangle(0, 32800 + i, 32801 + i, 7)));
            Assert.Equal(1, builder.DoubledVertices);
            int copy = mesh.MaxVertexID - 1;
            Assert.Equal(new Vector3f(0, 0, 1), mesh.GetVertexNormal(copy));
            Assert.Equal(new Vector3f(0.1f, 0.2f, 0.3f), mesh.GetVertexColor(copy));
            Assert.Equal(new Vector2f(0.4f, 0.5f), mesh.GetVertexUV(copy));
            // the next mesh of the builder has its own doubles
            builder.AppendNewMesh(new DMesh3(mesh));
            Assert.Equal(mesh.MaxTriangleID, builder.AppendTriangle(0, 32850, 32851, 7));
            Assert.Equal(2, builder.DoubledVertices);
        }

        // two STL files into one builder: the second read reports its own doubled vertex, too
        [Fact]
        public void TwoStlFilesInOneBuilder_ReportEachTheirOwn()
        {
            string path = Path.GetTempFileName(), stl = Path.ChangeExtension(path, ".stl");
            try {
                DMesh3 fan = FullCenter(Vector3d.Zero).Meshes[0];
                var text = new StringBuilder("solid fan\n");
                // (the full fan, and three triangles more at its center)
                foreach (Index3i t in fan.Triangles().Concat(new[] { new Index3i(0, 32800, 32801), new Index3i(0, 32802, 32803), new Index3i(0, 32804, 32805) })) {
                    text.Append("facet normal 0 0 1\nouter loop\n");
                    for (int j = 0; j < 3; ++j)
                        text.Append(FormattableString.Invariant($"vertex {(float)(1000 * fan.GetVertex(t[j]).x):R} {(float)(1000 * fan.GetVertex(t[j]).y):R} 0\n"));
                    text.Append("endloop\nendfacet\n");
                }
                File.WriteAllText(stl, text.Append("endsolid fan\n").ToString());
                var builder = new DMesh3Builder();
                for (int read = 1; read <= 2; ++read) {
                    Assert.StartsWith("1 vertices were doubled", StandardMeshReader.ReadFile(stl, ReadOptions.Defaults, builder).message);
                    Assert.Equal(read, builder.DoubledVertices);
                }
            } finally {
                File.Delete(path);
                File.Delete(stl);
            }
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
