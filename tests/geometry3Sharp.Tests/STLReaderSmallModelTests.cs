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

        static DMesh3 Read(List<Vector3d> soup, bool binary, double? weldTolerance = null)
        {
            var reader = new STLReader();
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
    }
}
