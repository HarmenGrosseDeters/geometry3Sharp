using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>Signs of the mesh distance grids where rows of samples lie in faces, edges and vertices of the mesh (#3898, M4-09).</summary>
    public class GridRowSignTests
    {
        // a closed box with subdivided faces, turned by 45 degrees about x, whose diagonal is a whole number of cells: rows of samples
        // lie in the planes of its long faces
        static DMesh3 TurnedBox(double cell, int diagonal, int edgeVertices)
        {
            DMesh3 mesh = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(0.3, 0.5, 0.5)), EdgeVertices = edgeVertices }.Generate().MakeDMesh();
            double a = Math.PI / 4, c = Math.Cos(a), s = Math.Sin(a), scale = diagonal * cell / (0.5 * (c + s));
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d v = scale * mesh.GetVertex(vid);
                mesh.SetVertex(vid, new Vector3d(v.x, v.y * c - v.z * s, v.y * s + v.z * c));
            }
            Assert.True(mesh.IsClosed());
            return mesh;
        }

        static void CheckSigns(DMesh3 mesh, Func<Vector3i, double> value, Vector3i n, Vector3d origin, double cell, string what)
        {
            var tree = new DMeshAABBTree3(mesh, true);
            tree.WindingNumber(Vector3d.Zero);
            for (int k = 0; k < n.z; ++k)
                for (int j = 0; j < n.y; ++j)
                    for (int i = 0; i < n.x; ++i) {
                        Vector3d p = origin + cell * new Vector3d(i, j, k);
                        double d = value(new Vector3i(i, j, k));
                        if (Math.Abs(d) < 1e-6 * cell)
                            continue;       // on the surface
                        bool inside = Math.Abs(tree.WindingNumber(p)) > 0.5;
                        Assert.True(inside == (d < 0), $"{what}: sample ({i}, {j}, {k}) at {p} has the value {d}");
                    }
        }

        [Theory]
        [InlineData(11, 4, true)]
        [InlineData(11, 4, false)]
        [InlineData(7, 5, true)]
        [InlineData(9, 6, true)]
        public void MeshSignedDistanceGrid_RowsInFacePlanes_HaveTheSignOfTheWindingNumber(int diagonal, int edgeVertices, bool parallel)
        {
            const double cell = 0.0625;
            DMesh3 mesh = TurnedBox(cell, diagonal, edgeVertices);
            foreach (MeshSignedDistanceGrid.InsideModes mode in new[] { MeshSignedDistanceGrid.InsideModes.ParityCount, MeshSignedDistanceGrid.InsideModes.CrossingCount }) {
                var sdf = new MeshSignedDistanceGrid(mesh, cell) { UseParallel = parallel, InsideMode = mode };
                sdf.Compute();
                CheckSigns(mesh, i => sdf[i], sdf.Dimensions, sdf.GridOriginD, cell, mode.ToString());
            }
        }

        [Fact]
        public void SecondRunWithoutSigns_DoesNotReturnTheFirstCounts()
        {
            DMesh3 mesh = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();
            var sdf = new MeshSignedDistanceGrid(mesh, 0.5) { WantIntersectionsGrid = true, WantClosestTriGrid = true };
            sdf.Compute();
            Assert.NotNull(sdf.IntersectionsGrid);
            Assert.NotNull(sdf.ClosestTriGrid);
            sdf.ComputeSigns = false;
            sdf.Compute();
            Assert.Null(sdf.IntersectionsGrid);
            sdf.CancelF = () => true;
            sdf.Compute();
            Assert.Null(sdf.ClosestTriGrid);
        }

        [Fact]
        public void PowerOfTwoScales_GiveTheSameSigns()
        {
            DMesh3 mesh = TurnedBox(0.0625, 11, 4);
            var first = new MeshSignedDistanceGrid(mesh, 0.0625);
            first.Compute();
            foreach (double scale in new[] { Math.Pow(2, -10), Math.Pow(2, 10) }) {
                var scaled = new DMesh3(mesh);
                MeshTransforms.Scale(scaled, scale);
                var sdf = new MeshSignedDistanceGrid(scaled, 0.0625 * scale);
                sdf.Compute();
                Assert.Equal(first.Dimensions, sdf.Dimensions);
                for (int i = 0; i < first.Grid.size; ++i)
                    Assert.Equal(first.Grid[i] * (float)scale, sdf.Grid[i]);
            }
        }

        [Fact]
        public void TwoOverlappingBoxes_TheInsideModeDecidesTheOverlap()
        {
            // a row into the overlap enters twice: CrossingCount goes by odd and even, so the overlap is outside there; ParityCount counts the direction
            // (a winding number), so it is inside. A sample in one box only is inside in both
            DMesh3 mesh = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, 0.5 * Vector3d.One) }.Generate().MakeDMesh();
            MeshEditor.Append(mesh, new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.5, 0.05, 0.03), 0.5 * Vector3d.One) }.Generate().MakeDMesh());
            foreach (bool parity in new[] { true, false }) {
                var grid = new MeshSignedDistanceGrid(mesh, 0.1) { InsideMode = parity ? MeshSignedDistanceGrid.InsideModes.ParityCount : MeshSignedDistanceGrid.InsideModes.CrossingCount };
                grid.Compute();
                var caching = new CachingMeshSDF(mesh, 0.1f, new DMeshAABBTree3(mesh, true)) { InsideMode = parity ? CachingMeshSDF.InsideModes.ParityCount : CachingMeshSDF.InsideModes.CrossingCount };
                caching.Initialize();
                foreach (var (p, inOverlap) in new[] { (new Vector3d(0.25, 0, 0), true), (new Vector3d(-0.25, 0, 0), false), (new Vector3d(0.75, 0, 0), false) }) {
                    bool inside = parity || !inOverlap;
                    Vector3d a = (p - grid.GridOriginD) / grid.CellSize, b = (p - caching.GridOriginD) / caching.CellSize;
                    Assert.Equal(inside, grid[new Vector3i((int)Math.Round(a.x), (int)Math.Round(a.y), (int)Math.Round(a.z))] < 0);
                    Assert.Equal(inside, caching.GetValue(new Vector3i((int)Math.Round(b.x), (int)Math.Round(b.y), (int)Math.Round(b.z))) < 0);
                }
            }
        }
    }


    /// <summary>Bounds and seeds of MarchingQuads (#3898, M4-06 to M4-08).</summary>
    public class MarchingQuadsBoundsTests
    {
        class Line : ImplicitField2d
        {
            public float X;
            public float Value(float x, float y) { return x - X; }
            public void Gradient(float x, float y, ref float gx, ref float gy) { gx = 1; gy = 0; }
            public AxisAlignedBox2f Bounds { get { return new AxisAlignedBox2f(0, 0, 4, 1); } }
        }

        static double Length(DPolyLine2f stroke)
        {
            double length = 0;
            foreach (var e in stroke.Edges) {
                var a = stroke.GetVertex(e.v1); var b = stroke.GetVertex(e.v2);
                length += Math.Sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y));
            }
            return length;
        }

        [Theory]
        [InlineData(3.95f, 0.95f)]       // in the last column and row
        [InlineData(4f, 1f)]             // on the corner of the bounds
        [InlineData(3.95f, 0f)]
        public void SeedsUpToTheMaximumSide_FindTheCurve(float x, float y)
        {
            var mq = new MarchingQuads(40, new AxisAlignedBox2f(0, 0, 4, 1), 0);
            mq.AddSeedPoint(x, y);
            mq.Polygonize(new Line() { X = 3.95f });
            Assert.Equal(1.0, Length(mq.Stroke), 3);
        }

        [Theory]
        [InlineData(-0.05f, 0.5f)]
        [InlineData(0.5f, -0.05f)]
        [InlineData(0.5f, 1.05f)]
        [InlineData(4.05f, 0.5f)]
        [InlineData(float.NaN, 0.5f)]
        public void SeedsOutsideOfTheBounds_FindNothing(float x, float y)
        {
            var mq = new MarchingQuads(40, new AxisAlignedBox2f(0, 0, 4, 1), 0);
            mq.AddSeedPoint(x, y);
            mq.Polygonize(new Line() { X = 0.05f });
            Assert.Equal(0, mq.Stroke.VertexCount);
        }

        [Fact]
        public void ChangedBoundsAndSubdivisions_GiveTheResultOfANewInstance()
        {
            var mq = new MarchingQuads(16, new AxisAlignedBox2f(0, 0, 4, 1), 0);
            mq.AddSeedPoint(1.55f, 0.5f);
            foreach (var bounds in new[] { new AxisAlignedBox2f(0, 0, 4, 1), new AxisAlignedBox2f(1, -3, 2, 5), new AxisAlignedBox2f(0, 0, 4, 4), new AxisAlignedBox2f(0, 0, 4, 1.03f) })
                foreach (int n in new[] { 40, 7 }) {
                    mq.Subdivisions = n;
                    mq.Bounds = bounds;
                    mq.ClearStroke();
                    mq.Polygonize(new Line() { X = 1.55f });
                    var fresh = new MarchingQuads(n, bounds, 0);
                    fresh.AddSeedPoint(1.55f, 0.5f);
                    fresh.Polygonize(new Line() { X = 1.55f });
                    Assert.Equal(fresh.Stroke.VertexCount, mq.Stroke.VertexCount);
                    Assert.Equal(Length(fresh.Stroke), Length(mq.Stroke));
                    double cell = Math.Max(bounds.Width, bounds.Height) / n;
                    Assert.InRange(Length(mq.Stroke), bounds.Height - 1e-4, bounds.Height + cell);
                }
        }
    }


    /// <summary>The locking of SegmentHashGrid2d (#3898, M4-02).</summary>
    public class SegmentHashGridLockTests
    {
        // the locks are not reentrant and must be free again after each call
        [Fact]
        public void EveryOperation_ReleasesTheLock()
        {
            var grid = new SegmentHashGrid2d<int>(1.0, -1);
            for (int i = 0; i < 3; ++i) {
                grid.InsertSegment(i, new Vector2d(i, 0), 0.1);
                grid.UpdateSegment(i, new Vector2d(i, 0), new Vector2d(i, 5.5), 0.1);
                grid.UpdateSegment(i, new Vector2d(i, 5.5), new Vector2d(i, 5.6), 0.1);
                Assert.Equal(i, grid.FindNearestInRadius(new Vector2d(i, 5.5), 0.5, v => Math.Abs(v - i)).Key);
                Assert.True(grid.RemoveSegment(i, new Vector2d(i, 5.6)));
                Assert.False(grid.RemoveSegment(i, new Vector2d(i, 5.6)));
            }
        }
    }
}
