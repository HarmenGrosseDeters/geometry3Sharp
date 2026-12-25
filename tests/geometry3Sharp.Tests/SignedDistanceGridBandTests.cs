using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class SignedDistanceGridBandTests
    {
        // a closed box with the corners 0 and 2 (u, v, w from a corner, not at right angles when they aren't)
        static DMesh3 Box(Vector3d o, Vector3d u, Vector3d v, Vector3d w, Similarity s)
        {
            var mesh = new DMesh3();
            for (int k = 0; k < 2; ++k)
                foreach (Vector3d p in new[] { o, o + u, o + u + v, o + v })
                    mesh.AppendVertex(s.Apply(p + k * w));
            int[,] tris = { { 0, 2, 1 }, { 0, 3, 2 }, { 4, 5, 6 }, { 4, 6, 7 }, { 0, 1, 5 }, { 0, 5, 4 },
                            { 3, 7, 6 }, { 3, 6, 2 }, { 0, 4, 7 }, { 0, 7, 3 }, { 1, 2, 6 }, { 1, 6, 5 } };
            for (int t = 0; t < 12; ++t)
                mesh.AppendTriangle(tris[t, 0], tris[t, 1], tris[t, 2]);
            return mesh;
        }

        static DMesh3 Cube(double size, Similarity s) =>
            Box(Vector3d.Zero, size * Vector3d.AxisX, size * Vector3d.AxisY, size * Vector3d.AxisZ, s);

        static double Exact(DMesh3 mesh, DMeshAABBTree3 tree, MeshSignedDistanceGrid grid, Vector3i ijk)
        {
            Vector3d p = grid.GridOriginD + (double)grid.CellSize * new Vector3d(ijk.x, ijk.y, ijk.z);
            var tri = new Triangle3d();
            mesh.GetTriVertices(tree.FindNearestTriangle(p), ref tri.V0, ref tri.V1, ref tri.V2);
            return Math.Sqrt(DistPoint3Triangle3.DistanceSqr(ref p, ref tri, out _, out _));
        }

        // FullGrid used to sweep only when the signs were computed too: far samples kept the placeholder
        [Theory]
        [InlineData(false, false)]
        [InlineData(true, false)]
        [InlineData(true, true)]
        public void FullGrid_Unsigned_IsTheMagnitudeOfTheSignedGrid(bool parallel, bool tree)
        {
            float[] reference = null;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 mesh = Cube(10, s);
                var spatial = tree ? new DMeshAABBTree3(mesh, true) : null;
                MeshSignedDistanceGrid Run(bool signs)
                {
                    var g = new MeshSignedDistanceGrid(mesh, s.ApplyLength(1), spatial) {
                        ComputeMode = MeshSignedDistanceGrid.ComputeModes.FullGrid,
                        ComputeSigns = signs, UseParallel = parallel, WantClosestTriGrid = true
                    };
                    g.Compute();
                    return g;
                }
                MeshSignedDistanceGrid unsigned = Run(false), signed = Run(true);
                var exact = new DMeshAABBTree3(mesh, true);
                foreach (Vector3i ijk in unsigned.Grid.Indices()) {
                    Assert.Equal(Math.Abs(signed[ijk]), unsigned[ijk]);
                    Assert.True(unsigned.ClosestTriGrid[ijk.x, ijk.y, ijk.z] >= 0, s.Name);
                    // (swept: a distance to a triangle that may not be the nearest one, so never less than the true one)
                    double d = Exact(mesh, exact, unsigned, ijk), slack = 1e-4 * s.Scale;
                    Assert.InRange(unsigned[ijk], d - slack, d + s.ApplyLength(1));
                }
                if (s.Name == Similarity.Identity.Name)
                    reference = unsigned.Grid.Buffer.ToArray();
                else if (s.IsExact)
                    Assert.Equal(reference, unsigned.Grid.Buffer.Select(v => (float)(v / s.Scale)));
            }
        }

        // with a tree and ExactBandWidth 0 the search radius was 0: every sample kept the placeholder
        [Theory]
        [InlineData(MeshSignedDistanceGrid.ComputeModes.NarrowBandOnly)]
        [InlineData(MeshSignedDistanceGrid.ComputeModes.FullGrid)]
        public void BandZero_WithATree_HasTheDistancesAtTheSurface(MeshSignedDistanceGrid.ComputeModes mode)
        {
            float[] reference = null;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 mesh = Cube(10.3, s);
                var tree = new DMeshAABBTree3(mesh, true);
                var g = new MeshSignedDistanceGrid(mesh, s.ApplyLength(1), tree) {
                    ExactBandWidth = 0, ComputeMode = mode, ExpandBounds = s.ApplyLength(3) * Vector3d.One
                };
                g.Compute();
                float[] first = g.Grid.Buffer.ToArray();
                g.Compute();
                Assert.Equal(first, g.Grid.Buffer);

                double placeholder = (double)(g.Dimensions.x + g.Dimensions.y + g.Dimensions.z) * g.CellSize;
                int near = 0;
                foreach (Vector3i ijk in g.Grid.Indices()) {
                    double d = Exact(mesh, tree, g, ijk);
                    if (d < s.ApplyLength(0.87)) {      // (the ends of every edge that crosses the surface among them)
                        ++near;
                        Assert.InRange((Math.Abs(g[ijk]) - d) / s.Scale, -1e-4, 1e-4);
                    }
                    if (mode == MeshSignedDistanceGrid.ComputeModes.FullGrid)
                        Assert.InRange(Math.Abs(g[ijk]), d - s.ApplyLength(1e-4), Math.Min(placeholder / 2, d + s.ApplyLength(1)));
                }
                Assert.True(near > 100);
                if (s.Name == Similarity.Identity.Name)
                    reference = first;
                else if (s.IsExact)
                    Assert.Equal(reference, first.Select(v => (float)(v / s.Scale)));
            }
        }

        // an axis with one sample was never swept
        [Theory]
        [InlineData(0, false)]
        [InlineData(1, false)]
        [InlineData(2, false)]
        [InlineData(2, true)]
        public void FullGrid_OneSliceThick_IsSwept(int flatAxis, bool parallel)
        {
            Vector3d u = Vector3d.Zero, v = Vector3d.Zero, expand = Vector3d.Zero;
            int a = (flatAxis + 1) % 3, b = (flatAxis + 2) % 3;
            u[a] = 1; v[b] = 1; expand[a] = 4; expand[b] = 4;
            var mesh = new DMesh3();
            mesh.AppendVertex(Vector3d.Zero);
            mesh.AppendVertex(u);
            mesh.AppendVertex(v);
            mesh.AppendTriangle(0, 1, 2);
            var g = new MeshSignedDistanceGrid(mesh, 1.0) {
                ExactBandWidth = 0, ExpandBounds = expand, UseParallel = parallel,
                ComputeMode = MeshSignedDistanceGrid.ComputeModes.FullGrid
            };
            g.Compute();

            Assert.Equal(1, g.Dimensions[flatAxis]);
            var tree = new DMeshAABBTree3(mesh, true);
            foreach (Vector3i ijk in g.Grid.Indices())
                Assert.InRange(Math.Abs(g[ijk]) - Exact(mesh, tree, g, ijk), -1e-4, 1e-4);
        }

        // with a band narrower than about a cell the flood from the vertices stopped before it reached the faces
        [Theory]
        [InlineData(0.2)]
        [InlineData(0.9)]
        [InlineData(1.5)]
        public void FloodFill_EverySampleNearerThanTheBand_IsExact(double band)
        {
            foreach (Similarity s in Similarity.All()) {
                Vector3d u = new Vector3d(2, -1, 0), v = new Vector3d(0, 2, -1), w = new Vector3d(1, 2, 4);
                DMesh3 mesh = Box(-2 * u - 2 * v - w, 4 * u, 4 * v, w, s);
                var tree = new DMeshAABBTree3(mesh, true);
                var g = new MeshSignedDistanceGrid(mesh, s.ApplyLength(1), tree) {
                    ComputeMode = MeshSignedDistanceGrid.ComputeModes.NarrowBand_SpatialFloodFill,
                    NarrowBandMaxDistance = s.ApplyLength(band)
                };
                g.Compute();
                float[] first = g.Grid.Buffer.ToArray();
                g.Compute();        // the same again (the flood runs in parallel)
                Assert.Equal(first, g.Grid.Buffer);

                int near = 0;
                foreach (Vector3i ijk in g.Grid.Indices()) {
                    double d = Exact(mesh, tree, g, ijk);
                    if (d < s.ApplyLength(band)) {
                        ++near;
                        Assert.InRange((Math.Abs(g[ijk]) - d) / s.Scale, -1e-4, 1e-4);
                    }
                }
                Assert.True(near > 20);
            }
        }

        // a needle that runs between the samples at its ends (0.71 cells from the nearest) and through one in the middle
        [Fact]
        public void FloodFill_NeedleBetweenSamples_IsFollowed()
        {
            var mesh = new DMesh3();
            mesh.AppendVertex(new Vector3d(0, 0.5, 0.5));
            mesh.AppendVertex(new Vector3d(40, -0.5, -0.5));
            mesh.AppendVertex(new Vector3d(0, 0.5001, 0.5));
            mesh.AppendTriangle(0, 1, 2);
            var tree = new DMeshAABBTree3(mesh, true);
            var g = new MeshSignedDistanceGrid(mesh, 1.0, tree) {
                ComputeMode = MeshSignedDistanceGrid.ComputeModes.NarrowBand_SpatialFloodFill,
                NarrowBandMaxDistance = 0.2, ExpandBounds = new Vector3d(0, 0.5, 0.5), ComputeSigns = false
            };
            g.Compute();

            int near = 0;
            foreach (Vector3i ijk in g.Grid.Indices()) {
                double d = Exact(mesh, tree, g, ijk);
                if (d < 0.2) {
                    ++near;
                    Assert.InRange(g[ijk] - d, -1e-4, 1e-4);
                }
            }
            Assert.True(near > 5);
        }

        [Theory]
        [InlineData(-1.0)]
        [InlineData(0.0)]
        public void FloodFill_NoPositiveBand_Throws(double band)
        {
            DMesh3 mesh = Cube(1, Similarity.Identity);
            var g = new MeshSignedDistanceGrid(mesh, 0.5, new DMeshAABBTree3(mesh, true)) {
                ComputeMode = MeshSignedDistanceGrid.ComputeModes.NarrowBand_SpatialFloodFill,
                NarrowBandMaxDistance = band
            };
            Exception e = Assert.ThrowsAny<Exception>(() => g.Compute());
            Assert.Contains("band max distance", e.Message);
        }

        // no triangle to be near to: the other modes leave the placeholder, the flood fill threw from a worker thread
        [Fact]
        public void FloodFill_MeshWithoutTriangles_LeavesThePlaceholder()
        {
            var mesh = new DMesh3();
            mesh.AppendVertex(Vector3d.Zero);
            mesh.AppendVertex(Vector3d.One);
            var g = new MeshSignedDistanceGrid(mesh, 0.5, new DMeshAABBTree3(mesh, true)) {
                ComputeMode = MeshSignedDistanceGrid.ComputeModes.NarrowBand_SpatialFloodFill,
                NarrowBandMaxDistance = 1
            };
            g.Compute();
            double placeholder = (double)(g.Dimensions.x + g.Dimensions.y + g.Dimensions.z) * g.CellSize;
            Assert.All(g.Grid.Buffer, v => Assert.Equal((float)placeholder, v));
        }

        // the barycentric coordinates are noise when the angle at the third corner is very small: 47.7 instead of 0
        [Theory]
        [InlineData(1e6, 1.5)]
        [InlineData(1e5, 1.5)]
        [InlineData(3e5, 1.0)]
        public void PointTriangleDistance_LongThinTriangle(double length, double height)
        {
            var corners = new[] { new Vector3d(0, 0, 0), new Vector3d(0, height, 0), new Vector3d(length, 0, 0) };
            // above an inner point, so the distance is the height above the plane
            Vector3d inner = 0.2 * corners[0] + 0.5 * corners[1] + 0.3 * corners[2];
            foreach (double h in new[] { 0.0, 0.25 }) {
                Vector3d p = inner + new Vector3d(0, 0, h);
                for (int turn = 0; turn < 3; ++turn) {
                    Vector3d x1 = corners[turn], x2 = corners[(turn + 1) % 3], x3 = corners[(turn + 2) % 3];
                    Assert.InRange(MeshSignedDistanceGrid.point_triangle_distance(ref p, ref x1, ref x2, ref x3) - h, -1e-6, 1e-6);
                }
            }
        }

        [Fact]
        public void PointTriangleDistance_LongThinTriangle_Float()
        {
            var x1 = new Vector3f(0, 0, 0);
            var x2 = new Vector3f(0, 1.2f, 0);
            var x3 = new Vector3f(1000, 0, 0);
            var p = new Vector3f(300, 0.4f, 0);
            Assert.InRange(MeshSignedDistanceGrid.point_triangle_distance(ref p, ref x1, ref x2, ref x3), 0, 1e-3f);
            Assert.InRange(MeshSignedDistanceGrid.point_triangle_distance(ref p, ref x2, ref x3, ref x1), 0, 1e-3f);
            Assert.InRange(MeshSignedDistanceGrid.point_triangle_distance(ref p, ref x3, ref x1, ref x2), 0, 1e-3f);
        }
    }
}
