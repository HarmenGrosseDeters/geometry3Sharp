using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class GridImplicits3dTests
    {
        // the field 2x + 3y + 5z in grid units
        static double Linear(Vector3d g) => 2 * g.x + 3 * g.y + 5 * g.z;

        static DenseGrid3f LinearGrid(int ni, int nj, int nk)
        {
            var grid = new DenseGrid3f(ni, nj, nk, 0);
            foreach (Vector3i i in grid.Indices())
                grid[i] = (float)Linear(new Vector3d(i.x, i.y, i.z));
            return grid;
        }

        // the dense grid implicit, the caching one over a filled and over an analytic field
        static BoundedImplicitFunction3d Make(int kind, Vector3d origin, double cell, Vector3i n)
        {
            if (kind == 0)
                return new DenseGridTrilinearImplicit(LinearGrid(n.x, n.y, n.z), origin, cell);
            return new CachingDenseGridTrilinearImplicit(origin, cell, n) {
                AnalyticF = new Field { Origin = origin, Cell = cell } };
        }

        sealed class Field : ImplicitFunction3d
        {
            public Vector3d Origin;
            public double Cell;
            public double Value(ref Vector3d pt) => Linear((pt - Origin) / Cell);
        }

        static Vector3d Gradient(BoundedImplicitFunction3d f, Vector3d p)
            => f is DenseGridTrilinearImplicit dense ? dense.Gradient(ref p) : ((CachingDenseGridTrilinearImplicit)f).Gradient(ref p);

        // C53, and the max face of Bounds() with a decimal cell size, where (max - origin) / cell is just above n - 1
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        public void MaxFace_HasTheValueAndGradientOfTheLastCell(int kind)
        {
            foreach (Similarity s in Similarity.All()) {
                if (!s.Rotation.EpsilonEqual(Matrix3d.Identity, 0))
                    continue;       // the grid implicits are axis-aligned
                Vector3d origin = s.Apply(new Vector3d(0.1, -0.2, 0.3));
                double cell = s.ApplyLength(0.1);
                BoundedImplicitFunction3d f = Make(kind, origin, cell, new Vector3i(4, 4, 4));
                double tolerance = 1e-5 + 1000 * s.Resolution(1);
                Vector3d max = origin + 3 * cell * Vector3d.One;
                if (kind == 0)
                    max = f.Bounds().Max;
                foreach (Vector3d p in new[] { max, new Vector3d(max.x, origin.y + 1.5 * cell, origin.z + 1.5 * cell) }) {
                    Vector3d q = p;
                    Assert.Equal(Linear((p - origin) / cell), f.Value(ref q), tolerance);
                    Vector3d g = Gradient(f, p) * cell;
                    Assert.True(g.EpsilonEqual(new Vector3d(2, 3, 5), tolerance), s + " " + g);
                }
                Vector3d beyond = new Vector3d(max.x + 0.001 * cell, origin.y, origin.z);
                Assert.Equal(Math.Sqrt(Math.Sqrt(double.MaxValue)), f.Value(ref beyond));
                Assert.Equal(Vector3d.Zero, Gradient(f, beyond));
            }
        }

        // C29
        [Theory]
        [InlineData(0, 1, 4, 4)]
        [InlineData(0, 4, 1, 4)]
        [InlineData(0, 4, 4, 1)]
        [InlineData(0, 1, 1, 1)]
        [InlineData(1, 1, 4, 4)]
        [InlineData(1, 4, 1, 4)]
        [InlineData(1, 4, 4, 1)]
        [InlineData(1, 1, 1, 1)]
        public void AxisWithOneSample_IsInterpolatedInItsPlane(int kind, int ni, int nj, int nk)
        {
            BoundedImplicitFunction3d f = Make(kind, Vector3d.Zero, 1, new Vector3i(ni, nj, nk));
            var p = new Vector3d(Math.Min(1.25, ni - 1), Math.Min(1.5, nj - 1), Math.Min(1.75, nk - 1));
            Vector3d q = p;
            Assert.Equal(Linear(p), f.Value(ref q), 1e-12);
            var expected = new Vector3d(ni > 1 ? 2 : 0, nj > 1 ? 3 : 0, nk > 1 ? 5 : 0);
            Assert.True(Gradient(f, p).EpsilonEqual(expected, 1e-12), Gradient(f, p).ToString());
        }

        // C27
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        public void EmptyGrid_HasEmptyBoundsAndNoInside(int kind)
        {
            BoundedImplicitFunction3d empty = Make(kind, Vector3d.Zero, 1, Vector3i.Zero);
            Assert.Equal(AxisAlignedBox3d.Empty, empty.Bounds());
            var sphere = new ImplicitSphere3d { Origin = new Vector3d(10, 10, 10), Radius = 1 };
            Assert.Equal(sphere.Bounds(), new ImplicitUnion3d { A = empty, B = sphere }.Bounds());
            Vector3d p = Vector3d.Zero;
            Assert.Equal(Math.Sqrt(Math.Sqrt(double.MaxValue)), empty.Value(ref p));
            var nan = new Vector3d(double.NaN, 0, 0);
            Assert.Equal(Math.Sqrt(Math.Sqrt(double.MaxValue)), empty.Value(ref nan));
        }

        [Fact]
        public void CachingMeshSdfImplicit_MaxFace_IsInside()
        {
            DMesh3 box = new TrivialBox3Generator { Box = Box3d.UnitZeroCentered }.Generate().MakeDMesh();
            var sdf = new CachingMeshSDF(box, 0.1f, new DMeshAABBTree3(box, true));
            sdf.Initialize();
            var f = new CachingMeshSDFImplicit(sdf);
            Vector3d max = sdf.GridOriginD + sdf.CellSize * new Vector3d(sdf.Grid.ni - 1, sdf.Grid.nj - 1, sdf.Grid.nk - 1);
            Vector3d p = max;
            double value = f.Value(ref p);
            Assert.Equal(sdf.GetValue(new Vector3i(sdf.Grid.ni - 1, sdf.Grid.nj - 1, sdf.Grid.nk - 1)), value, 1e-6);
            Vector3d inside = max - 1e-9 * Vector3d.One;
            Assert.True(f.Gradient(ref p).EpsilonEqual(f.Gradient(ref inside), 1e-6));
        }

        // the three grid implicits share the cell and the interpolant (TrilinearCell): the same samples give the same numbers
        [Fact]
        public void SameSamples_GiveTheSameValueAndGradientInAllThree()
        {
            DMesh3 box = new TrivialBox3Generator { Box = Box3d.UnitZeroCentered }.Generate().MakeDMesh();
            var sdf = new CachingMeshSDF(box, 0.1f, new DMeshAABBTree3(box, true));
            sdf.Initialize();
            Vector3i n = new Vector3i(sdf.Grid.ni, sdf.Grid.nj, sdf.Grid.nk);
            var samples = new DenseGrid3f(n.x, n.y, n.z, 0);
            foreach (Vector3i i in samples.Indices())
                samples[i] = sdf.GetValue(i);

            var meshSdf = new CachingMeshSDFImplicit(sdf);
            var dense = new DenseGridTrilinearImplicit(samples, sdf.GridOriginD, sdf.CellSize);
            var caching = new CachingDenseGridTrilinearImplicit(sdf.GridOriginD, sdf.CellSize, n);
            foreach (Vector3i i in samples.Indices())
                caching.Grid[i] = samples[i];

            var r = new Random(7);
            int inside = 0;
            for (int k = 0; k < 20000; ++k) {
                // every third coordinate on a sample, so also points on the faces and just outside the grid
                double coord(int count) => k % 3 == 0 ? r.Next(-1, count + 1) : r.NextDouble() * (count + 1) - 1;
                Vector3d p = sdf.GridOriginD + sdf.CellSize * new Vector3d(coord(n.x), coord(n.y), coord(n.z));
                double value = dense.Value(ref p);
                Assert.Equal(value, caching.Value(ref p));
                Assert.Equal(value, meshSdf.Value(ref p));
                Vector3d gradient = dense.Gradient(ref p);
                Assert.Equal(gradient, caching.Gradient(ref p));
                Assert.Equal(gradient, meshSdf.Gradient(ref p));
                if (value != dense.Outside)
                    inside++;
            }
            Assert.InRange(inside, 5000, 19000);
        }

        // the bounds of the caching implicits reached one cell past the last sample, where the value is Outside
        [Fact]
        public void Bounds_EndAtTheLastSample()
        {
            DMesh3 box = new TrivialBox3Generator { Box = Box3d.UnitZeroCentered }.Generate().MakeDMesh();
            var sdf = new CachingMeshSDF(box, 0.25f, new DMeshAABBTree3(box, true));
            sdf.Initialize();
            var meshSdf = new CachingMeshSDFImplicit(sdf);
            foreach (BoundedImplicitFunction3d f in new[] { Make(0, new Vector3d(1, 2, 3), 0.5, new Vector3i(4, 5, 6)), Make(1, new Vector3d(1, 2, 3), 0.5, new Vector3i(4, 5, 6)), meshSdf }) {
                AxisAlignedBox3d bounds = f.Bounds();
                Vector3d first = sdf.GridOriginD, cells = new Vector3d(sdf.Grid.ni - 1, sdf.Grid.nj - 1, sdf.Grid.nk - 1);
                Assert.Equal(f == meshSdf ? new AxisAlignedBox3d(first, first + sdf.CellSize * cells) : new AxisAlignedBox3d(1, 2, 3, 2.5, 4, 5.5), bounds);
                for (int corner = 0; corner < 8; ++corner) {
                    Vector3d p = bounds.Corner(corner);
                    Assert.True(f.Value(ref p) < 1e6, f.GetType().Name + " corner " + corner);
                }
            }
        }
    }
}
