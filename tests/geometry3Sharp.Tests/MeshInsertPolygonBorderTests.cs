using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshInsertPolygon with SimplifyInsertion leaves the outline of the mesh and the borders between triangle groups where
    /// they are, also where a side of the polygon runs along or across them (#3930).
    /// </summary>
    public class MeshInsertPolygonBorderTests
    {
        static Polygon2d Ring(params double[] xy) =>
            new Polygon2d(Enumerable.Range(0, xy.Length / 2).Select(i => new Vector2d(xy[2 * i], xy[2 * i + 1])));

        // unit cells, two triangles each, where has(x, y)
        static DMesh3 Cells(int nx, int ny, Func<int, int, bool> has, Func<int, int, int> group = null)
        {
            var mesh = new DMesh3();
            for (int y = 0; y <= ny; ++y)
                for (int x = 0; x <= nx; ++x)
                    mesh.AppendVertex(new Vector3d(x, y, 0));
            if (group != null)
                mesh.EnableTriangleGroups();
            for (int y = 0; y < ny; ++y) {
                for (int x = 0; x < nx; ++x) {
                    if (has(x, y) == false)
                        continue;
                    int a = y * (nx + 1) + x, g = group == null ? -1 : group(x, y);
                    mesh.AppendTriangle(a, a + 1, a + nx + 2, g);
                    mesh.AppendTriangle(a, a + nx + 2, a + nx + 1, g);
                }
            }
            return mesh;
        }

        static MeshInsertPolygon Insertion(DMesh3 mesh, Polygon2d outer, params Polygon2d[] holes)
        {
            var polygon = new GeneralPolygon2d(outer);
            foreach (Polygon2d hole in holes)
                polygon.AddHole(hole, false, false);
            return new MeshInsertPolygon { Mesh = mesh, Polygon = polygon };
        }

        static double Area(DMesh3 mesh, IEnumerable<int> triangles) => triangles.Sum(t => mesh.GetTriArea(t));

        static bool LShape(int x, int y) => y == 1 || x == 0;

        [Theory]
        [InlineData(2, new double[] { 0, 1, 2, 1, 2, 2, 0, 2 })]                    // the side runs through the corner and on along the border
        [InlineData(0.75, new double[] { 0.5, 1, 1.5, 1, 1.5, 1.75, 0.5, 1.75 })]   // ... and ends on it
        [InlineData(0.5, new double[] { 0.5, 0.5, 1, 1, 0.5, 1.5, 0, 1 })]          // a corner of the polygon there
        [InlineData(0.375, new double[] { 0.25, 0.25, 0.5, 0.25, 1.25, 1.75, 1, 1.75 })]   // slanted through the corner
        public void SideThroughAnInnerCornerOfTheOutline_KeepsTheOutline(double inside, double[] ring)
        {
            DMesh3 mesh = Cells(2, 2, LShape);
            MeshInsertPolygon insert = Insertion(mesh, Ring(ring));
            Assert.True(insert.Insert());
            Assert.Equal(inside, Area(mesh, insert.InteriorTriangles), 12);
            Assert.Equal(3, Area(mesh, mesh.TriangleIndices()), 12);
            Assert.True(mesh.CheckValidity(true, FailMode.ReturnOnly));
            Assert.Contains(mesh.VertexIndices(), v => mesh.IsBoundaryVertex(v) && mesh.GetVertex(v) == new Vector3d(1, 1, 0));
        }

        [Theory]
        [InlineData(0)]
        [InlineData(-60)]
        [InlineData(-200)]
        [InlineData(200)]
        public void SideAlongAStraightOutline_IsSimplified(int power)
        {
            // the vertices between the corners go, also those on the border: it stays straight without them
            double scale = Math.Pow(2, power);
            DMesh3 mesh = Cells(6, 6, (x, y) => true);
            foreach (int v in mesh.VertexIndices())
                mesh.SetVertex(v, scale * mesh.GetVertex(v));
            MeshInsertPolygon insert = Insertion(mesh, new Polygon2d(Ring(0.5, 0, 5.5, 0, 5.5, 3.5, 0.5, 3.5).Vertices.Select(p => scale * p)));
            Assert.True(insert.Insert());
            Assert.Equal(4, insert.OuterInsert.Loops[0].VertexCount);
            foreach (int v in mesh.VertexIndices())
                mesh.SetVertex(v, mesh.GetVertex(v) / scale);
            Assert.Equal(17.5, Area(mesh, insert.InteriorTriangles), 12);
            Assert.Equal(36, Area(mesh, mesh.TriangleIndices()), 12);
        }

        [Theory]
        [InlineData(0.3, 0, 1)]
        [InlineData(1.1, 0, 1)]
        [InlineData(0.3, 5e6, 1)]
        [InlineData(1.1, 5e6, 0.01)]
        public void SideAlongATurnedStraightOutline_IsSimplified(double turn, double offset, double scale)
        {
            // the vertices of the border are off its line by rounding: that is no corner
            Vector2d Map(Vector2d p) => new Vector2d(offset, offset) + scale * new Vector2d(p.x * Math.Cos(turn) - p.y * Math.Sin(turn), p.x * Math.Sin(turn) + p.y * Math.Cos(turn));
            DMesh3 mesh = Cells(6, 6, (x, y) => true);
            foreach (int v in mesh.VertexIndices()) {
                Vector2d p = Map(mesh.GetVertex(v).xy);
                mesh.SetVertex(v, new Vector3d(p.x, p.y, 0));
            }
            MeshInsertPolygon insert = Insertion(mesh, new Polygon2d(Ring(0, 0, 6, 0, 6, 3.5, 0, 3.5).Vertices.Select(Map)));
            Assert.True(insert.Insert());
            Assert.Equal(4, insert.OuterInsert.Loops[0].VertexCount);
        }

        [Fact]
        public void SideAcrossABorderBetweenGroups_KeepsTheAreaOfEachGroup()
        {
            DMesh3 mesh = Cells(6, 4, (x, y) => true, (x, y) => x < 3 ? 1 : (y < 2 ? 2 : 3));
            MeshInsertPolygon insert = Insertion(mesh, Ring(1.25, 0.75, 4.5, 1.25, 4.25, 3.25, 1.5, 2.5));
            Assert.True(insert.Insert());
            double[] areas = new[] { 1, 2, 3 }.Select(g => Area(mesh, mesh.TriangleIndices().Where(t => mesh.GetTriangleGroup(t) == g))).ToArray();
            Assert.Equal(12, areas[0], 12);
            Assert.Equal(6, areas[1], 12);
            Assert.Equal(6, areas[2], 12);
            // four corners and the three points where a side crosses from group to group, none more
            Assert.Equal(7, insert.OuterInsert.Loops[0].VertexCount);
        }

        [Fact]
        public void SideAcrossTheEndOfAGroupBorder_KeepsItsJunction()
        {
            // three groups meet at (3, 2), on the side
            DMesh3 mesh = Cells(6, 4, (x, y) => true, (x, y) => x < 3 ? 1 : (y < 2 ? 2 : 3));
            Assert.True(Insertion(mesh, Ring(1.5, 0.5, 4.5, 3.5, 1.5, 3.5)).Insert());
            Assert.Contains(mesh.VertexIndices(), v => mesh.GetVertex(v).DistanceSquared(new Vector3d(3, 2, 0)) < 1e-24);
            Assert.Equal(12, Area(mesh, mesh.TriangleIndices().Where(t => mesh.GetTriangleGroup(t) == 1)), 12);
            Assert.Equal(6, Area(mesh, mesh.TriangleIndices().Where(t => mesh.GetTriangleGroup(t) == 2)), 12);
        }

        [Theory]
        [InlineData(new double[] { 0.25, 0.25, 0.75, 0.25, 0.75, 0.5, 2.5, 0.5, 0.75, 0.5, 0.75, 0.75, 0.25, 0.75 })]     // to the other part
        [InlineData(new double[] { 0.25, 0.25, 0.75, 0.25, 0.75, 0.5, 1.5, 0.5, 0.75, 0.5, 0.75, 0.75, 0.25, 0.75 })]     // into the gap
        [InlineData(new double[] { 1, 0, 2, 0, 2, 0 })]     // nothing but the way over the gap and back
        public void SpikeOverAGapOfTheMesh_IsRefused(double[] ring)
        {
            DMesh3 mesh = Cells(3, 1, (x, y) => x != 1), before = new DMesh3(mesh);
            Assert.False(Insertion(mesh, Ring(ring)).Insert());
            Assert.Equal("", Invariance.Difference(before, mesh));
        }

        [Fact]
        public void SpikeOfAHoleThatEndsOnTheOutline_KeepsItsTip()
        {
            DMesh3 mesh = Cells(4, 4, (x, y) => true);
            MeshInsertPolygon insert = Insertion(mesh, Ring(0.5, 0.5, 3.5, 0.5, 3.5, 3.5, 0.5, 3.5),
                Ring(1.5, 1.5, 2.5, 1.5, 2.5, 2.25, 3.5, 2.25, 2.5, 2.25, 2.5, 2.5, 1.5, 2.5));
            Assert.True(insert.Insert());
            Assert.Equal(new Vector3d(3.5, 2.25, 0), mesh.GetVertex(insert.HoleInserts[0].CurveVertices[3]));
            Assert.Equal(8, Area(mesh, insert.InteriorTriangles), 12);
            Assert.Equal(16, Area(mesh, mesh.TriangleIndices()), 12);
        }

        [Fact]
        public void RandomRingsOnAMeshWithStepsAndGroups_KeepOutlineAndGroups()
        {
            int inserted = 0, throughCorners = 0;
            for (int seed = 0; seed < 300; ++seed) {
                var random = new Random(seed);
                bool Has(int x, int y) => (x + 2 * y) % 7 != 3 || y == 0;
                DMesh3 mesh = Cells(8, 8, Has, (x, y) => (x / 3) + 3 * (y / 3));
                var areas = mesh.TriangleIndices().GroupBy(t => mesh.GetTriangleGroup(t)).ToDictionary(g => g.Key, g => Area(mesh, g));
                // corners on half cells, so that sides run along and through many vertices
                int x0 = random.Next(0, 12), y0 = random.Next(0, 12), w = random.Next(2, 17 - x0), h = random.Next(2, 17 - y0);
                Polygon2d ring = random.Next(2) == 0
                    ? Ring(0.5 * x0, 0.5 * y0, 0.5 * (x0 + w), 0.5 * y0, 0.5 * (x0 + w), 0.5 * (y0 + h), 0.5 * x0, 0.5 * (y0 + h))
                    : Ring(0.5 * x0, 0.5 * y0, 0.5 * (x0 + w), 0.5 * y0, 0.5 * x0, 0.5 * (y0 + h));
                MeshInsertPolygon insert = Insertion(mesh, ring);
                if (insert.Insert() == false)
                    continue;
                ++inserted;
                if (insert.OuterInsert.Loops[0].Vertices.Any(v => mesh.IsBoundaryVertex(v)))
                    ++throughCorners;
                Assert.True(mesh.CheckValidity(true, FailMode.ReturnOnly));
                foreach (var g in mesh.TriangleIndices().GroupBy(t => mesh.GetTriangleGroup(t)))
                    Assert.Equal(areas[g.Key], Area(mesh, g), 10);
            }
            Assert.InRange(inserted, 30, 300);
            Assert.InRange(throughCorners, 20, 300);
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void ProjectedPolygon_OnATiltedPlateWithAStep_KeepsTheOutline(bool remove)
        {
            DMesh3 mesh = Cells(2, 2, LShape);
            var frame = new Frame3f(new Vector3f(3, -2, 5), new Quaternionf(new Vector3f(1, 2, 3).Normalized, 40));
            foreach (int v in mesh.VertexIndices())
                mesh.SetVertex(v, frame.FromFrameP(mesh.GetVertex(v)));
            var insert = new MeshInsertProjectedPolygon(mesh, Ring(0.5, 1, 1.5, 1, 1.5, 1.75, 0.5, 1.75), frame, 0) { RemovePolygonInterior = remove };
            Assert.True(insert.Insert());
            Assert.Equal(remove ? 2.25 : 3, Area(mesh, mesh.TriangleIndices()), 5);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AllSimilaritiesInThePlane_SideThroughAnInnerCornerAndAGroupBorder(string name)
        {
            // (the class works in the xy plane: the scale and the offset in x and y of the similarity, and a turn in the plane
            // where it has one)
            Similarity s = Similarity.ByName(name);
            Vector3d o = s.Apply(Vector3d.Zero);
            double turn = s.IsExact ? 0 : 0.3;
            Vector2d Map(Vector2d p) => new Vector2d(o.x, o.y) + s.Scale * new Vector2d(p.x * Math.Cos(turn) - p.y * Math.Sin(turn), p.x * Math.Sin(turn) + p.y * Math.Cos(turn));
            DMesh3 mesh = Cells(3, 2, LShape, (x, y) => x < 2 ? 1 : 2);
            foreach (int v in mesh.VertexIndices()) {
                Vector2d p = Map(mesh.GetVertex(v).xy);
                mesh.SetVertex(v, new Vector3d(p.x, p.y, 0));
            }
            MeshInsertPolygon insert = Insertion(mesh, new Polygon2d(Ring(0.5, 1, 2.5, 1, 2.5, 1.75, 0.5, 1.75).Vertices.Select(Map)));
            Assert.True(insert.Insert());
            double unit = s.Scale * s.Scale;
            Assert.Equal(1.5, Area(mesh, insert.InteriorTriangles) / unit, 4);
            Assert.Equal(3, Area(mesh, mesh.TriangleIndices().Where(t => mesh.GetTriangleGroup(t) == 1)) / unit, 4);
            Assert.Equal(1, Area(mesh, mesh.TriangleIndices().Where(t => mesh.GetTriangleGroup(t) == 2)) / unit, 4);
            // four corners, the inner corner of the outline and the group border on both sides
            Assert.Equal(7, insert.OuterInsert.Loops[0].VertexCount);
        }
    }
}
