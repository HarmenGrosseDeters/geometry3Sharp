// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Limits of the contouring grids that broke the surface without a word (#3930, wave R4): more than 2^20 cells along an axis (DualContouring, MeshOffset), 65,536
    /// cells (MarchingCubesPro), cells below the rounding of the coordinates (MarchingCubes) and large iso values (MarchingCubesPro).
    /// </summary>
    public class ContouringGridLimitTests
    {
        class Fn : ImplicitFunction3d
        {
            readonly Func<Vector3d, double> f;
            public Fn(Func<Vector3d, double> f) { this.f = f; }
            public double Value(ref Vector3d p) { return f(p); }
        }

        // volume about a point near the mesh (a million cells from the origin the rounding would show)
        static double Volume(DMesh3 m, Vector3d c) { return MeshMeasurements.VolumeArea(m, m.TriangleIndices(), v => m.GetVertex(v) - c).x; }

        static void AssertBall(DMesh3 m, Vector3d c, double r, string context)
        {
            double expected = 4 * Math.PI / 3 * r * r * r;
            Assert.True(m.IsClosed() && m.CheckValidity(), context + ": closed " + m.IsClosed() + ", " + m.TriangleCount + " triangles");
            Assert.InRange(Volume(m, c), 0.85 * expected, 1.1 * expected);
            foreach (Vector3d v in m.Vertices()) Assert.InRange(v.Distance(c), 0.8 * r, 1.2 * r);
        }

        const int Range = 1 << 21;

        // balls of radius 5.2 cells, the box of 14 cells around each starts at the given cell along one axis
        static DualContouring SparseBalls(int axis, out Vector3d[] centers, params int[] first)
        {
            var c = centers = new Vector3d[first.Length];
            var cells = new List<Vector3i>();
            for (int b = 0; b < first.Length; ++b) {
                Vector3i min = new Vector3i(20, 20, 20);
                min[axis] = first[b];
                c[b] = new Vector3d(min.x + 7.1, min.y + 7.2, min.z + 7.3);
                for (int x = 0; x < 14; ++x) for (int y = 0; y < 14; ++y) for (int z = 0; z < 14; ++z) cells.Add(min + new Vector3i(x, y, z));
            }
            Func<Vector3d, double> f = p => c.Min(q => p.Distance(q)) - 5.2;
            return new DualContouring() { Implicit = new Fn(f), InsideIsLess = true, CellSize = 1, Bounds = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(50, 50, 50)),
                CandidateCells = cells, NodeValueF = n => f(new Vector3d(n.x, n.y, n.z)) };
        }

        static void AssertBalls(DualContouring dc, Vector3d[] centers, string context)
        {
            dc.Generate();
            Assert.True(dc.NonManifoldTriangles == 0 && dc.TransitionErrors == 0 && dc.SelfIntersectionFree, context);
            DMesh3[] parts = MeshConnectedComponents.Separate(dc.Mesh);
            Assert.Equal(centers.Length, parts.Length);
            foreach (Vector3d c in centers) AssertBall(parts.OrderBy(m => m.CachedBounds.Center.Distance(c)).First(), c, 5.2, context);
        }

        static void AssertRefused(DualContouring dc)
        {
            Assert.False(dc.IndicesFit());
            Assert.Contains("2^21", Assert.Throws<ArgumentException>(() => dc.Generate()).Message);
            Assert.Null(dc.Mesh);
        }

        // one ball: the place of its cells does not matter, also across the ends of the range that the keys read back
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void DualContouring_SparseCells_AnywhereOnTheGrid(int axis)
        {
            foreach (int first in new[] { 0, -7, Range / 2 - 7, Range / 2 + 100, -Range / 2 - 7, -Range / 2 - 100, Range - 7, 3 * Range, -5 * Range, 1500000000 }) {
                Vector3d[] c;
                AssertBalls(SparseBalls(axis, out c, first), c, "axis " + axis + ", first cell " + first);
            }
        }

        // two balls: the cells reach the node after them, and one cell more on each side around a crossing. So 2^21 - 17 is the largest distance, and one more is refused
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void DualContouring_SparseCells_UpToTheRange_AndRefusedBeyond(int axis)
        {
            foreach (int first in new[] { 20, -Range / 2, 5 }) {
                Vector3d[] c;
                AssertBalls(SparseBalls(axis, out c, first, first + Range - 17), c, "axis " + axis + ", first cell " + first);
                AssertRefused(SparseBalls(axis, out c, first, first + Range - 16));
                AssertRefused(SparseBalls(axis, out c, first, first + Range));
            }
        }

        // with a refinement the range holds for the fine cells
        [Theory]
        [InlineData(2)]
        [InlineData(4)]
        public void DualContouring_RefinedCells_CountInFineCells(int factor)
        {
            Func<int, Vector3d[]> run = distance => {
                Vector3d[] c;
                DualContouring dc = SparseBalls(0, out c, 20, 20 + distance);
                var fine = new List<Vector3i>();
                var refined = dc.CandidateCells.Where(q => q.x < 27 || q.x > 27 + distance).ToList();
                foreach (Vector3i q in refined) for (int x = 0; x < factor; ++x) for (int y = 0; y < factor; ++y) for (int z = 0; z < factor; ++z) fine.Add(factor * q + new Vector3i(x, y, z));
                dc.SetRefinement(factor, refined, fine, n => c.Min(q => (new Vector3d(n.x, n.y, n.z) / factor).Distance(q)) - 5.2);
                if (distance > Range / factor - 17) AssertRefused(dc); else AssertBalls(dc, c, "factor " + factor);
                return c;
            };
            run(Range / factor - 17);
            run(Range / factor - 16);
        }

        // a refined or fine cell far outside, whose key would be that of a cell on the ball, and indices beyond int
        [Fact]
        public void DualContouring_CellsWithTheSameKey_AreRefused()
        {
            Vector3d[] c;
            DualContouring dc = SparseBalls(0, out c, 20);
            dc.SetRefinement(2, new[] { new Vector3i(22 + Range, 26, 26) }, new Vector3i[0], n => 1);
            AssertRefused(dc);
            dc = SparseBalls(0, out c, 20);
            dc.SetRefinement(2, new[] { new Vector3i(22, 26, 26) }, new[] { new Vector3i(44 + Range, 52, 52) }, n => 1);
            AssertRefused(dc);
            foreach (int first in new[] { int.MaxValue - 13, int.MinValue }) AssertRefused(SparseBalls(1, out c, first));
        }

        // the dense grid beyond 2^20 nodes along an axis, and the refusal beyond 2^21 before the field is sampled
        [Theory]
        [InlineData(0, true)]
        [InlineData(1, false)]
        [InlineData(2, false)]
        public void DualContouring_DenseGrid_BeyondAMillionNodes_AndRefusedBeyondTheRange(int axis, bool simplify)
        {
            int samples = 0;
            var c = new Vector3d(1.6, 1.6, 1.7);
            c[axis] = Range / 2 + 0.6;
            Func<double, DualContouring> make = length => {
                var size = new Vector3d(3, 3, 3);
                size[axis] = length;
                return new DualContouring() { Implicit = new Fn(p => { System.Threading.Interlocked.Increment(ref samples); return p.Distance(c) - 1.3; }), InsideIsLess = true,
                    CellSize = 1, Bounds = new AxisAlignedBox3d(Vector3d.Zero, size), Simplify = simplify };
            };
            Assert.Contains("2^21", Assert.Throws<ArgumentException>(() => make(Range).Generate()).Message);
            Assert.Equal(0, samples);
            DualContouring dc = make(Range / 2 + 4);
            dc.Generate();
            Assert.True(dc.Mesh.IsClosed() && dc.Mesh.CheckValidity());
            // the same ball two cells from the start of the grid
            Vector3d c0 = c;
            c0[axis] = 2.6;
            var size0 = new Vector3d(3, 3, 3);
            size0[axis] = 6;
            var near = new DualContouring() { Implicit = new Fn(p => p.Distance(c0) - 1.3), InsideIsLess = true, CellSize = 1, Bounds = new AxisAlignedBox3d(Vector3d.Zero, size0), Simplify = simplify };
            near.Generate();
            Assert.Equal(near.Mesh.TriangleCount, dc.Mesh.TriangleCount);
            Assert.Equal(Volume(near.Mesh, c0), Volume(dc.Mesh, c), 6);
            Assert.InRange(dc.Mesh.CachedBounds.Center.Distance(c), 0, 0.6);
        }

        static DMesh3 TwoBoxes(double distance, double halfSize = 1)
        {
            DMesh3 a = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, halfSize * Vector3d.One) }.Generate().MakeDMesh();
            DMesh3 b = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(distance, 0.1, 0.2), halfSize * Vector3d.One) }.Generate().MakeDMesh();
            MeshEditor.Append(a, b);
            return a;
        }

        // two boxes with half a million cells between them, with more than 2^20 and with more than 2^21
        [Fact]
        public void MeshOffset_PartsFarApart_AreOffsetOrRefused()
        {
            foreach (double distance in new[] { 250000.0, 530000, 1040000 }) {
                var o = new MeshOffset(TwoBoxes(distance), 1) { CellSize = 0.5 };
                Assert.True(o.Compute(), o.ResultStatus.ToString());
                Assert.True(o.Result.IsClosed());
                DMesh3[] parts = MeshConnectedComponents.Separate(o.Result);
                Assert.Equal(2, parts.Length);
                foreach (DMesh3 part in parts) Assert.InRange(Volume(part, part.CachedBounds.Center), 40, 64);
            }
            var far = new MeshOffset(TwoBoxes(1050000), 1) { CellSize = 0.5 };
            Assert.False(far.Compute());
            Assert.Equal(MeshOffset.Status.GridTooLarge, far.ResultStatus);
        }

        // the grid fits, its refinement does not: the result stays the one of the grid, no exception
        [Theory]
        [InlineData(true, false, 1)]
        [InlineData(false, true, 1)]
        [InlineData(false, true, 5)]      // (large enough for the refinement of a part of the surface)
        public void MeshOffset_RefinementBeyondTheRange_KeepsTheGridsResult(bool uncertified, bool missing, double halfSize)
        {
            foreach (double distance in new[] { 20.0, 600000.0 }) {
                var o = new MeshOffset(TwoBoxes(distance, halfSize), 1) { CellSize = 0.5, BandTolerance = 0.05, RefineUncertified = uncertified, CheckMissingSurface = missing, RefineMissingSurface = missing };
                Assert.True(o.Compute(), o.ResultStatus.ToString());
                Assert.True(o.Result.IsClosed());
                Assert.Equal(distance > 100 ? "node limit" : "", o.RefineRejectReason);
                Assert.Equal(distance < 100, o.RefinedCells > 0 || o.MissingRefineFactor > 1);
            }
        }

        // MarchingCubes: a plate of 10 x 10 x 4 cells with a bore, all faces on grid planes, all coordinates exact. The pull off the grid corners (1e-6 of a cell) is below
        // the rounding of the coordinates from about 4e9 cells away from the origin on
        static DMesh3 PlateWithBore(double origin, double h, MarchingCubes.RootfindingModes mode, bool parallel)
        {
            var mc = new MarchingCubes() {
                Implicit = new Fn(p => {
                    double x = p.x - origin, y = p.y - origin, z = p.z - origin;
                    double plate = Math.Max(Math.Max(Math.Abs(x) - 5 * h, Math.Abs(y) - 5 * h), Math.Abs(z) - 2 * h);
                    double bore = Math.Max(Math.Sqrt((x - h) * (x - h) + (y - h) * (y - h)) - 3 * h, Math.Abs(z) - 3 * h);
                    return Math.Max(plate, -bore);
                }),
                Bounds = new AxisAlignedBox3d(new Vector3d(origin - 9 * h, origin - 9 * h, origin - 9 * h), new Vector3d(origin + 9 * h, origin + 9 * h, origin + 9 * h)),
                CubeSize = h, IsoValue = 0, RootMode = mode, ParallelCompute = parallel
            };
            mc.Generate();
            return mc.Mesh;
        }

        [Theory]
        [InlineData(4194304)]
        [InlineData(-4194304)]
        [InlineData(1073741824)]
        public void MarchingCubes_CellsNearTheRoundingOfTheCoordinates_StayClosed(double origin)
        {
            const double h = 1.0 / 4096;
            foreach (var mode in new[] { MarchingCubes.RootfindingModes.SingleLerp, MarchingCubes.RootfindingModes.LerpSteps, MarchingCubes.RootfindingModes.Bisection }) {
                DMesh3 atOrigin = PlateWithBore(0, h, mode, false), m = PlateWithBore(origin, h, mode, false);
                Assert.True(atOrigin.IsClosed());
                Assert.True(m.IsClosed(), mode + ": " + m.BoundaryEdgeIndices().Count() + " open edges");
                Assert.Equal(atOrigin.TriangleCount, m.TriangleCount);
                Assert.InRange(Volume(m, new Vector3d(origin, origin, origin)) / Volume(atOrigin, Vector3d.Zero), 0.98, 1.02);
                Assert.Equal("", Invariance.Difference(m, PlateWithBore(origin, h, mode, true)));
                foreach (double scale in new[] { 1024, 1.0 / 1024 })
                    Assert.Equal("", Invariance.Difference(m, Scaled(PlateWithBore(scale * origin, scale * h, mode, false), 1 / scale)));
            }
        }

        static DMesh3 Scaled(DMesh3 m, double s)
        {
            foreach (int v in m.VertexIndices()) m.SetVertex(v, s * m.GetVertex(v));
            return m;
        }

        // MarchingCubesPro: the corner values are stored as floats
        static MarchingCubesPro Pro(Func<Vector3d, double> f, double iso, AxisAlignedBox3d bounds, double cube, bool parallel = false)
        {
            return new MarchingCubesPro() { Implicit = new Fn(f), IsoValue = iso, Bounds = bounds, CubeSize = cube, ParallelCompute = parallel };
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void MarchingCubesPro_LargeIsoValue_PutsTheSurfaceWhereTheFieldHasIt(bool continuation)
        {
            // the field x at the level 5,000,000.1, where floats are 0.5 apart
            var mc = Pro(p => p.x, 5000000.1, new AxisAlignedBox3d(new Vector3d(5000000, 0, 0), new Vector3d(5000001, 1, 1)), 0.0625);
            if (continuation) mc.GenerateContinuation(new[] { new Vector3d(5000000.1, 0.5, 0.5) }); else mc.Generate();
            Assert.True(mc.Mesh.TriangleCount >= 2 * 16 * 16);
            foreach (Vector3d v in mc.Mesh.Vertices()) Assert.InRange(v.x, 5000000.1 - 1e-6, 5000000.1 + 1e-6);
            // water pressure in Pa at a depth of about 0.5 m, cells of 1 mm: 9.81 Pa per cell, floats 0.0078 apart; and a density of 0.01
            foreach (double weight in new[] { 9810.0, 9.81 }) {
                double level = 101325 + 0.5003 * weight;
                var water = Pro(p => 101325 - weight * p.z, level, new AxisAlignedBox3d(new Vector3d(0, 0, -0.51), new Vector3d(0.004, 0.004, -0.49)), 0.001);
                if (continuation) water.GenerateContinuation(new[] { new Vector3d(0.002, 0.002, -0.5003) }); else water.Generate();
                Assert.True(water.Mesh.TriangleCount > 0);
                foreach (Vector3d v in water.Mesh.Vertices()) Assert.InRange(v.z, -0.5003 - 1e-8, -0.5003 + 1e-8);
            }
        }

        // a ball at any level has the contour of the ball at the level 0 (closed, the same triangles), and parallel runs give the same
        [Fact]
        public void MarchingCubesPro_AShiftedField_HasTheSameContour()
        {
            var box = new AxisAlignedBox3d(new Vector3d(-1.3, -1.31, -1.32), new Vector3d(1.3, 1.31, 1.32));
            Func<Vector3d, double> ball = p => p.Length - 1;
            MarchingCubesPro zero = Pro(ball, 0, box, 0.17);
            zero.Generate();
            foreach (double level in new[] { 1.5, -273.15, 101325, 1e9, 1e-20 }) {
                MarchingCubesPro mc = Pro(p => ball(p) + level, level, box, 0.17), parallel = Pro(p => ball(p) + level, level, box, 0.17, true);
                mc.Generate();
                parallel.Generate();
                Assert.True(mc.Mesh.IsClosed(), "level " + level);
                Assert.Equal(zero.Mesh.TriangleCount, mc.Mesh.TriangleCount);
                Assert.InRange(Invariance.VertexDistance(zero.Mesh, mc.Mesh), 0, 1e-6);
                Assert.Equal(mc.Mesh.TriangleCount, parallel.Mesh.TriangleCount);
                Assert.Equal(Invariance.Volume(mc.Mesh), Invariance.Volume(parallel.Mesh), 12);
                DMesh3 first = mc.Mesh;
                mc.Generate();
                Assert.Equal("", Invariance.Difference(first, mc.Mesh));
            }
        }

        // values that a float can't hold, at a level that is not 0: they go to the store of doubles
        [Fact]
        public void MarchingCubesPro_ValuesOutsideTheFloatRange_AtALevel()
        {
            var box = new AxisAlignedBox3d(new Vector3d(-1.3, -1.31, -1.32), new Vector3d(1.3, 1.31, 1.32));
            foreach (double scale in new[] { 1e60, 1e-60 }) {
                MarchingCubesPro mc = Pro(p => scale * p.LengthSquared, scale, box, 0.17);
                mc.Generate();
                AssertBall(mc.Mesh, Vector3d.Zero, 1, "scale " + scale);
            }
            MarchingCubesPro infinite = Pro(p => p.Length < 1.2 ? p.Length : double.PositiveInfinity, 1, box, 0.17);
            infinite.Generate();
            Assert.True(infinite.Mesh.IsClosed());
        }

        // two balls 65,536 cells apart shared the keys of their edges; 2^20 apart: a key with a fixed number of bits per axis would do so again
        [Theory]
        [InlineData(0, 65536, false)]
        [InlineData(1, 65536, false)]
        [InlineData(2, 65536, false)]
        [InlineData(0, 65536, true)]
        [InlineData(2, 65536, true)]
        [InlineData(0, 1 << 20, false)]
        [InlineData(1, 1 << 20, false)]
        [InlineData(2, 1 << 20, false)]
        [InlineData(1, 1 << 20, true)]
        [InlineData(0, 1 << 21, true)]
        public void MarchingCubesPro_LongGrid_KeepsTheBallsApart(int axis, int apart, bool continuation)
        {
            Vector3d a = new Vector3d(1, 1, 1), b = a, size = new Vector3d(2, 2, 2);
            b[axis] += apart; size[axis] = apart + 4;
            var mc = Pro(p => Math.Min(p.Distance(a), p.Distance(b)) - 0.6, 0, new AxisAlignedBox3d(Vector3d.Zero, size), 1);
            Vector3d sa = a, sb = b;
            sa[axis] += 0.55; sb[axis] += 0.55;
            if (continuation) mc.GenerateContinuation(new[] { sa, sb }); else mc.Generate();
            Assert.Equal(2 * 8, mc.Mesh.TriangleCount);
            Assert.True(mc.Mesh.IsClosed() && mc.Mesh.CheckValidity());
            Assert.Equal(2, MeshConnectedComponents.Separate(mc.Mesh).Length);
        }

        // a surface that runs through every side of the grid, with other sizes along each axis: no two edges share a vertex
        [Theory]
        [InlineData(5, 9, 7, false)]
        [InlineData(9, 7, 5, false)]
        [InlineData(7, 5, 9, true)]
        [InlineData(5, 9, 7, true)]
        public void MarchingCubesPro_SurfaceThroughAllSides_HasOneVertexPerEdge(int nx, int ny, int nz, bool continuation)
        {
            var box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(nx - 0.5, ny - 0.5, nz - 0.5));
            MarchingCubesPro mc = Pro(p => Math.Sin(2.1 * p.x) + Math.Sin(2.3 * p.y) + Math.Sin(1.9 * p.z), 0.05, box, 1);
            var cells = new List<Vector3d>();
            for (int z = 0; z <= nz; ++z)
                for (int y = 0; y <= ny; ++y)
                    for (int x = 0; x <= nx; ++x) cells.Add(new Vector3d(x + 0.5, y + 0.5, z + 0.5));
            if (continuation) mc.GenerateContinuation(cells); else mc.Generate();
            // each vertex lies on a grid edge, so two coordinates are whole, and each edge of a triangle lies in one cell
            Assert.True(mc.Mesh.TriangleCount > 300, "triangles " + mc.Mesh.TriangleCount);
            var places = new HashSet<Vector3d>();
            foreach (Vector3d v in mc.Mesh.Vertices()) Assert.True(places.Add(v), "two vertices at " + v);
            foreach (int eid in mc.Mesh.EdgeIndices()) {
                Vector3d d = mc.Mesh.GetEdgePoint(eid, 0) - mc.Mesh.GetEdgePoint(eid, 1);
                Assert.True(d.MaxAbs <= 1, "an edge longer than a cell: " + d);
            }
        }

        // more nodes than an int counts: the index of the grid would wrap round (65,536 x 32,768 x 4 nodes: to an empty grid)
        [Fact]
        public void MarchingCubesPro_MoreNodesThanAnIntCounts_IsRefused()
        {
            foreach (var size in new[] { new Vector3d(65534.5, 32766.5, 2.5), new Vector3d(3e8, 2, 2), new Vector3d(2, 2, 2147483646.5) }) {
                MarchingCubesPro mc = Pro(p => throw new InvalidOperationException("the field was sampled"), 0, new AxisAlignedBox3d(Vector3d.Zero, size), 1);
                Assert.Contains("nodes", Assert.Throws<ArgumentException>(() => mc.Generate()).Message);
                Assert.Contains("nodes", Assert.Throws<ArgumentException>(() => mc.GenerateContinuation(new[] { Vector3d.One })).Message);
            }
            // LinearEdges samples each cell again and does not read the grid: Generate() goes on as before, the continuation keeps a mark per cell
            MarchingCubesPro linear = Pro(p => 1, 0, new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(65534.5, 32766.5, 2.5)), 1);
            linear.RootMode = MarchingCubesPro.RootfindingModes.LinearEdges;
            linear.CancelF = () => true;
            linear.Generate();
            Assert.Equal(0, linear.Mesh.TriangleCount);
            linear.Bounds.Max.x = 65533.5;
            Assert.Contains("nodes", Assert.Throws<ArgumentException>(() => linear.GenerateContinuation(new[] { Vector3d.One })).Message);
        }
    }
}
