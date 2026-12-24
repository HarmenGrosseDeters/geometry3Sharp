using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3721: AutoBestResult welded with the length 1e-6 at any size. On a small open mesh the tolerant weld collapsed whole
    /// triangles and was taken for its smaller boundary count, so the read was Ok and empty (or nearly so).
    /// </summary>
    public class STLReaderSmallModelTests
    {
        const int Cells = 40;

        // an open height grid of the given side, 2 * Cells^2 triangles, as a soup of corner positions
        static List<Vector3d> Grid(double size)
        {
            var soup = new List<Vector3d>();
            Func<int, int, Vector3d> p = (i, j) => size * new Vector3d((double)i / Cells, (double)j / Cells, 0.01 * ((i * 7 + j * 3) % 5));
            for (int i = 0; i < Cells; ++i)
                for (int j = 0; j < Cells; ++j) {
                    soup.Add(p(i, j)); soup.Add(p(i + 1, j)); soup.Add(p(i + 1, j + 1));
                    soup.Add(p(i, j)); soup.Add(p(i + 1, j + 1)); soup.Add(p(i, j + 1));
                }
            return soup;
        }

        // two triangles of a square of the given side whose second triangle has the shared edge moved by gap in z
        static List<Vector3d> CrackedSquare(Vector3d origin, double size, double gap)
        {
            Vector3d a = origin, b = origin + new Vector3d(size, 0, 0), c = origin + new Vector3d(size, size, 0), d = origin + new Vector3d(0, size, 0);
            var g = new Vector3d(0, 0, gap);
            return new List<Vector3d> { a, b, c, a + g, c + g, d };
        }

        static DMesh3 Read(List<Vector3d> soup, bool binary, double? weldTolerance = null, List<string> warnings = null)
        {
            var reader = new STLReader();
            if (warnings != null)
                reader.warningEvent += (m, o) => warnings.Add(m);
            if (weldTolerance.HasValue)
                reader.WeldTolerance = weldTolerance.Value;
            var builder = new DMesh3Builder();
            IOReadResult r;
            if (binary) {
                var ms = new MemoryStream();
                var w = new BinaryWriter(ms);
                w.Write(new byte[80]);
                w.Write(soup.Count / 3);
                for (int i = 0; i < soup.Count; i += 3) {
                    w.Write(0f); w.Write(0f); w.Write(0f);
                    for (int k = 0; k < 3; ++k) {
                        Vector3d v = soup[i + k];
                        w.Write((float)v.x); w.Write((float)v.y); w.Write((float)v.z);
                    }
                    w.Write((short)0);
                }
                w.Flush();
                ms.Position = 0;
                r = reader.Read(new BinaryReader(ms), ReadOptions.Defaults, builder);
            } else {
                var sb = new System.Text.StringBuilder("solid t\n");
                for (int i = 0; i < soup.Count; i += 3) {
                    sb.Append("facet normal 0 0 0\nouter loop\n");
                    for (int k = 0; k < 3; ++k) {
                        Vector3d v = soup[i + k];
                        sb.Append("vertex ").Append(MeshIOUtil.FormatDouble(v.x)).Append(' ').Append(MeshIOUtil.FormatDouble(v.y))
                          .Append(' ').Append(MeshIOUtil.FormatDouble(v.z)).Append('\n');
                    }
                    sb.Append("endloop\nendfacet\n");
                }
                r = reader.Read(new StringReader(sb.Append("endsolid t\n").ToString()), ReadOptions.Defaults, builder);
            }
            Assert.Equal(IOCode.Ok, r.code);
            return Assert.Single(builder.Meshes);
        }

        static void AssertWholeGrid(DMesh3 m)
        {
            Assert.Equal(2 * Cells * Cells, m.TriangleCount);
            Assert.Equal((Cells + 1) * (Cells + 1), m.VertexCount);
            Assert.Equal(4 * Cells, m.BoundaryEdgeIndices().Count());
        }

        [Theory]
        [InlineData(1e-4, true)]
        [InlineData(1e-5, true)]
        [InlineData(1e-5, false)]
        [InlineData(1e-7, true)]
        [InlineData(1e-7, false)]
        public void SmallOpenMesh_KeepsAllTriangles(double size, bool binary)
        {
            AssertWholeGrid(Read(Grid(size), binary));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SmallOpenMesh_Invariance(string name)
        {
            Similarity sim = Similarity.All().First(s => s.Name == name);
            List<Vector3d> soup = Grid(1e-5);
            DMesh3 read = Read(soup.Select(sim.Apply).ToList(), false);
            AssertWholeGrid(read);
            if (sim.IsExact) {
                DMesh3 original = Read(soup, false);
                Assert.Equal(original.Vertices().Select(sim.Apply), read.Vertices());
                Assert.Equal(original.Triangles(), read.Triangles());
            }
        }

        // a real crack, small against the model, is still welded: two triangles become one patch of four vertices
        [Theory]
        [InlineData(1e-3, false)]
        [InlineData(1e-3, true)]
        [InlineData(10, false)]
        public void Crack_SmallAgainstTheModel_IsWelded(double size, bool binary)
        {
            double gap = Math.Min(5e-7, 4e-7 * size);
            Assert.Equal(4, Read(CrackedSquare(Vector3d.Zero, size, gap), binary).VertexCount);
        }

        // a crack that is wide against a small model but below 1e-6 is welded as before: no triangle collapses
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Crack_BelowTheDefaultOnASmallModel_IsStillWelded(bool binary)
        {
            Assert.Equal(4, Read(CrackedSquare(Vector3d.Zero, 1e-4, 5e-7), binary).VertexCount);
        }

        // where 1e-6 collapses triangles, the weld relative to the size still closes a small crack
        [Fact]
        public void SmallCrackedGrid_IsWeldedWithoutLosingTriangles()
        {
            List<Vector3d> soup = Grid(1e-5);
            for (int i = 0; i < soup.Count; i += 9)     // every third triangle 1e-12 off: 1e-7 of the size
                for (int k = 0; k < 3; ++k)
                    soup[i + k] += new Vector3d(0, 0, 1e-12);
            AssertWholeGrid(Read(soup, false));
        }

        // above size 1 the distance stays 1e-6: a gap of 5e-6 on a model of size 100 is not closed, one of 5e-7 is
        [Theory]
        [InlineData(5e-6, 6)]
        [InlineData(5e-7, 4)]
        public void LargeModel_IsWeldedWithTheDefaultTolerance(double gap, int vertices)
        {
            Assert.Equal(vertices, Read(CrackedSquare(Vector3d.Zero, 100, gap), false).VertexCount);
        }

        // above size 1 nothing changes, also where the weld collapses a sliver: the 5e-5 gap stays open
        [Fact]
        public void LargeModelWithASliver_KeepsTheDefaultTolerance()
        {
            List<Vector3d> soup = CrackedSquare(Vector3d.Zero, 100, 5e-5);
            var p = new Vector3d(300, 0, 0);
            soup.AddRange(new[] { p, p + new Vector3d(1e-7, 0, 0), p + new Vector3d(0, 1, 0) });
            DMesh3 read = Read(soup, false);
            Assert.Equal(2, read.TriangleCount);
            Assert.Equal(6, read.BoundaryEdgeIndices().Count());
        }

        [Fact]
        public void WeldToleranceSetByTheCaller_IsUsedAsItIs()
        {
            // larger than the triangles of the grid: they collapse, as asked
            Assert.True(Read(Grid(1e-4), false, 1e-5).TriangleCount < 2 * Cells * Cells);
            Assert.Equal(6, Read(CrackedSquare(Vector3d.Zero, 1e-3, 5e-7), false, 1e-7).VertexCount);
        }

        // a small closed model with cracks below 1e-6 and two slivers on an edge: the 1e-6 weld drops the slivers and closes it, as before (relative to the size the cracks would stay open)
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void SmallClosedModelWithSlivers_IsStillClosed(bool binary)
        {
            const double Size = 0.05;
            const int N = 24;
            Func<int, Vector3d> ring = (i) => Size * new Vector3d(Math.Cos(2 * Math.PI * i / N), Math.Sin(2 * Math.PI * i / N), 0);
            Vector3d top = new Vector3d(0, 0, Size), bottom = -top, near = ring(0) + 5e-7 * (ring(1) - ring(0)).Normalized;
            var soup = new List<Vector3d>();
            for (int i = 1; i < N; ++i)
                soup.AddRange(new[] { ring(i), ring((i + 1) % N), top, ring((i + 1) % N), ring(i), bottom });
            soup.AddRange(new[] { ring(0), near, top, near, ring(1), top, near, ring(0), bottom, ring(1), near, bottom });
            for (int i = 0; i < soup.Count - 12; i += 5)
                soup[i] += new Vector3d(0, 0, 3e-7);
            DMesh3 read = Read(soup, binary);
            Assert.True(read.IsClosed());
            Assert.Equal(2 * N, read.TriangleCount);
        }

        // a ribbon of thin triangles (long edges, 5e-7 wide) is all of the model: they are not slivers to be dropped
        [Fact]
        public void SmallModelOfThinStrips_KeepsThem()
        {
            var soup = new List<Vector3d>();
            const int N = 10;
            for (int i = 0; i < N; ++i) {
                double y = 5e-7 * i, z = y + 5e-7;
                Vector3d a = new Vector3d(0, y, 0), b = new Vector3d(1e-4, y, 0), c = new Vector3d(1e-4, z, 0), d = new Vector3d(0, z, 0);
                soup.AddRange(new[] { a, b, c, a, c, d });
            }
            Assert.Equal(2 * N, Read(soup, false).TriangleCount);
        }

        // a small but real part (edges about 1e-6) beside a large face: next to no area, but not slivers
        [Fact]
        public void TinyPartOfASmallModel_IsKept()
        {
            var soup = new List<Vector3d>();
            soup.AddRange(CrackedSquare(Vector3d.Zero, 0.5, 0));
            var p = new Vector3d(0.6, 0, 0);
            soup.AddRange(new[] { p, p + new Vector3d(8e-7, 0, 0), p + new Vector3d(0, 8e-7, 0) });
            Assert.Equal(3, Read(soup, false).TriangleCount);
        }

        // #3737: a part below the weld tolerance beside a large cracked face vanished without a warning
        static List<Vector3d> SquareAndTinyTetrahedron()
        {
            List<Vector3d> soup = CrackedSquare(Vector3d.Zero, 5, 5e-7);
            Vector3d p = new Vector3d(-1, 0, 0), x = p + new Vector3d(8e-7, 0, 0), y = p + new Vector3d(0, 8e-7, 0), z = p + new Vector3d(0, 0, 8e-7);
            soup.AddRange(new[] { p, y, x, p, x, z, p, z, y, x, y, z });
            return soup;
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void TinyPartOfALargeModel_IsKept(bool binary)
        {
            var warnings = new List<string>();
            List<Vector3d> soup = SquareAndTinyTetrahedron();
            DMesh3 read = Read(soup, binary, null, warnings);
            Assert.Equal(6, read.TriangleCount);
            Assert.Equal(4, read.BoundaryEdgeIndices().Count());       // the square is welded, the tetrahedron closed
            Assert.Empty(warnings);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void TinyPart_Invariance(string name)
        {
            Similarity sim = Similarity.All().First(s => s.Name == name);
            Assert.Equal(6, Read(SquareAndTinyTetrahedron().Select(sim.Apply).ToList(), false).TriangleCount);
        }

        // two slivers in a row, only the first of which touches the square: one part, which touches what stays
        [Fact]
        public void SliversInARowFromWhatStays_AreDropped()
        {
            List<Vector3d> soup = CrackedSquare(Vector3d.Zero, 100, 5e-7);
            soup.AddRange(new[] { Vector3d.Zero, new Vector3d(5e-7, 0, 0), new Vector3d(0, -1, 0),
                new Vector3d(0, -1, 0), new Vector3d(5e-7, -1, 0), new Vector3d(0, -2, 0) });
            var warnings = new List<string>();
            Assert.Equal(2, Read(soup, false, null, warnings).TriangleCount);
            Assert.Contains("dropped 2 triangles", Assert.Single(warnings));
        }

        // a sliver in a crack is dropped as before (the model closes), and the drop is told
        [Fact]
        public void SliverBesideWhatStays_IsDroppedWithAWarning()
        {
            List<Vector3d> soup = CrackedSquare(Vector3d.Zero, 100, 5e-7);
            soup.AddRange(new[] { Vector3d.Zero, new Vector3d(5e-7, 0, 0), new Vector3d(0, -1, 0) });
            var warnings = new List<string>();
            DMesh3 read = Read(soup, false, null, warnings);
            Assert.Equal(2, read.TriangleCount);
            Assert.Contains("dropped 1 triangles", Assert.Single(warnings));
        }

        // a loose sliver beside a closed box: the weld drops it as before, else the box would not read as closed
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void LooseSliverBesideAClosedModel_StaysClosed(bool needle)
        {
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, 5 * Vector3d.One) }.Generate().MakeDMesh();
            var soup = new List<Vector3d>();
            foreach (Index3i t in box.Triangles())
                soup.AddRange(new[] { box.GetVertex(t.a), box.GetVertex(t.b), box.GetVertex(t.c) });
            var p = new Vector3d(0, 0, 20);      // (at x = 0 binary floats keep the 5e-7)
            soup.AddRange(new[] { p, p + new Vector3d(5e-7, 0, 0), p + new Vector3d(0, needle ? 1 : 5e-7, 0) });
            var warnings = new List<string>();
            DMesh3 read = Read(soup, false, null, warnings);
            Assert.Equal(12, read.TriangleCount);
            Assert.True(read.IsClosed());
            Assert.Contains("dropped 1 triangles", Assert.Single(warnings));
        }

        // a sliver and its back side close each other, but hold no space: dropped as before
        [Fact]
        public void LooseDoubledSliver_IsNotPutBack()
        {
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, 5 * Vector3d.One) }.Generate().MakeDMesh();
            var soup = new List<Vector3d>();
            foreach (Index3i t in box.Triangles())
                soup.AddRange(new[] { box.GetVertex(t.a), box.GetVertex(t.b), box.GetVertex(t.c) });
            var p = new Vector3d(0, 0, 20);      // (at x = 0 binary floats keep the 5e-7)
            Vector3d q = p + new Vector3d(5e-7, 0, 0), r = p + new Vector3d(0, 1, 0);
            soup.AddRange(new[] { p, q, r, p, r, q });
            var warnings = new List<string>();
            DMesh3 read = Read(soup, false, null, warnings);
            Assert.Equal(12, read.TriangleCount);
            Assert.Contains("dropped 2 triangles", Assert.Single(warnings));
        }

        // a loose strip of two slivers has four corners but is open: dropped as before
        [Fact]
        public void LooseStripOfSlivers_IsNotPutBack()
        {
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, 5 * Vector3d.One) }.Generate().MakeDMesh();
            var soup = new List<Vector3d>();
            foreach (Index3i t in box.Triangles())
                soup.AddRange(new[] { box.GetVertex(t.a), box.GetVertex(t.b), box.GetVertex(t.c) });
            var p = new Vector3d(0, 0, 20);
            Vector3d q = p + new Vector3d(5e-7, 0, 0), r = p + new Vector3d(0, 1, 0), s = p + new Vector3d(5e-7, 1, 0);
            soup.AddRange(new[] { p, q, r, q, s, r });
            DMesh3 read = Read(soup, false, null, new List<string>());
            Assert.Equal(12, read.TriangleCount);
            Assert.True(read.IsClosed());
        }

        // a tolerance that the caller set is used as it is, also to drop small parts
        [Fact]
        public void TinyPart_CallersTolerance_IsDroppedWithAWarning()
        {
            var warnings = new List<string>();
            Assert.Equal(2, Read(SquareAndTinyTetrahedron(), false, 1e-5, warnings).TriangleCount);
            Assert.Contains("dropped 4 triangles", Assert.Single(warnings));
        }
    }
}
