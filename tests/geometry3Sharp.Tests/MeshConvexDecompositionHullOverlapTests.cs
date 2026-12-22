using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3130: <see cref="MeshConvexDecomposition.HullsOverlapInterior"/> answers deep overlaps from a common point
    /// (checked with exact orientation tests) instead of projecting every pair of edges.
    /// </summary>
    public class MeshConvexDecompositionHullOverlapTests
    {
        static ConvexHull3 Hull(IReadOnlyList<Vector3d> points)
        {
            var h = new ConvexHull3(points) { BuildMesh = false, MergeCoplanarFaces = true };
            Assert.True(h.Compute(), h.Error);
            return h;
        }

        static List<Vector3d> Ball(Vector3d center, int n)
        {
            var points = new List<Vector3d>(n);
            for (int i = 0; i < n; ++i) {
                double z = 1.0 - (2.0 * i + 1.0) / n, r = Math.Sqrt(1.0 - z * z), t = 2.399963229728653 * i;
                points.Add(center + new Vector3d(r * Math.Cos(t), r * Math.Sin(t), z));
            }
            return points;
        }

        // a cube of half width 1 turned by 45 degrees about x (edge along x) or about y (edge along y)
        static List<Vector3d> EdgeCube(bool alongX, double z)
        {
            double h = Math.Sqrt(2.0);
            var points = new List<Vector3d>();
            foreach (double a in new[] { -1.0, 1.0 })
                foreach (var (u, w) in new[] { (h, 0.0), (-h, 0.0), (0.0, h), (0.0, -h) })
                    points.Add(alongX ? new Vector3d(a, u, z + w) : new Vector3d(u, a, z + w));
            return points;
        }

        static bool Deep(ConvexHull3 a, ConvexHull3 b, double tol)
        {
            return MeshConvexDecomposition.HaveDeepCommonPoint(a, b, Box(a), Box(b), tol);
        }

        static AxisAlignedBox3d Box(ConvexHull3 h)
        {
            var box = AxisAlignedBox3d.Empty;
            foreach (Vector3d v in h.HullVertices)
                box.Contain(v);
            return box;
        }

        [Theory]
        [InlineData(0.1)]
        [InlineData(0.9)]
        [InlineData(1.7)]
        public void ADeepCommonPoint_IsFoundForOverlappingBalls(double shift)
        {
            ConvexHull3 a = Hull(Ball(Vector3d.Zero, 600)), b = Hull(Ball(new Vector3d(shift, 0.3 * shift, 0.1), 600));
            Assert.True(Deep(a, b, 1e-9));
            Assert.True(MeshConvexDecomposition.HullsOverlapInterior(a, b, 1e-9));
        }

        [Theory]
        [InlineData(0.5, false)]
        [InlineData(0.0, false)]
        [InlineData(-0.5, false)]
        [InlineData(50.0, true)]
        public void CrossedEdges_OverlapOnlyBeyondTheContactTolerance(double depthInTolerances, bool overlaps)
        {
            // two edges crossing: only an edge-edge axis separates, so the facet tests pass the pair on
            const double tol = 1e-3;
            double distance = 2.0 * Math.Sqrt(2.0) - depthInTolerances * tol;
            ConvexHull3 a = Hull(EdgeCube(true, 0.0)), b = Hull(EdgeCube(false, distance));
            Assert.Equal(overlaps, MeshConvexDecomposition.HullsOverlapInterior(a, b, tol));
            Assert.Equal(overlaps, Deep(a, b, tol));
        }

        static List<Vector3d> Cube(Vector3d min, double size)
        {
            var points = new List<Vector3d>();
            for (int i = 0; i < 8; ++i)
                points.Add(min + size * new Vector3d(i & 1, (i >> 1) & 1, i >> 2));
            return points;
        }

        [Fact]
        public void ADeepCommonPoint_NeedsRoomForTheWholeOctahedron()
        {
            // a common slab of 5 tolerances holds a smaller octahedron, not the one of half width 4 tolerances twice inside
            const double tol = 1e-3;
            ConvexHull3 a = Hull(Cube(Vector3d.Zero, 1.0));
            Assert.False(Deep(a, Hull(Cube(new Vector3d(1.0 - 5 * tol, 0, 0), 1.0)), tol));
            Assert.True(Deep(a, Hull(Cube(new Vector3d(1.0 - 40 * tol, 0, 0), 1.0)), tol));
        }

        [Fact]
        public void ADeepCommonPoint_IsRefusedWhereTheOctahedronCornersRoundAway()
        {
            // at 2^40 a double steps by 2^-12, so no corner of an octahedron of half width 4e-9 differs from its centre
            var far = new Vector3d(1L << 40, 1L << 40, 1L << 40);
            ConvexHull3 a = Hull(Cube(far, 1.0)), b = Hull(Cube(far + new Vector3d(0.5, 0.5, 0.5), 1.0));
            Assert.False(Deep(a, b, 1e-9));
        }

        [Fact]
        public void ADeepCommonPoint_ChecksTheFacetsOfBothHulls()
        {
            // far from the origin the double search accepts a point that the exact test of the second hull refuses
            List<Vector3d> Tet(params int[] c)
            {
                var points = new List<Vector3d>();
                for (int i = 0; i < c.Length; i += 3)
                    points.Add(new Vector3d((1 << 29) + c[i] / 8.0, (1 << 29) + c[i + 1] / 8.0, (1 << 29) + c[i + 2] / 8.0));
                return points;
            }
            ConvexHull3 a = Hull(Tet(3, 4, 8, 1, 3, 3, 7, 6, 7, 4, 0, 5)), b = Hull(Tet(8, 2, 3, 0, 6, 7, 2, 2, 0, 1, 5, 0));
            Assert.False(Deep(a, b, 1.7e-8));
        }

        [Fact]
        public void HullsAtTheTopOfTheDoubleRange_AreAnsweredWithoutAnException()
        {
            double m = 1e308;
            ConvexHull3 a = Hull(Cube(new Vector3d(m, m, m), 0.1 * m));
            ConvexHull3 b = Hull(Cube(new Vector3d(1.05 * m, 1.05 * m, 1.05 * m), 0.1 * m));
            Assert.True(MeshConvexDecomposition.HullsOverlapInterior(a, b, 1.0));
        }

        [Fact]
        public void SurfaceArea_IsOfTheLastCompute_WhenTheInstanceIsReused()
        {
            List<Vector3d> points = Ball(Vector3d.Zero, 60);
            var hull = new ConvexHull3(points);
            Assert.True(hull.Compute(), hull.Error);
            double first = hull.SurfaceArea;
            Assert.True(first > 0);
            for (int i = 0; i < points.Count; ++i)
                points[i] *= 2.0;
            Assert.True(hull.Compute(), hull.Error);
            Assert.Equal(4.0 * first, hull.SurfaceArea);
        }

        [Fact]
        public void ADeepCommonPoint_ImpliesExactOverlap_UnderSimilarities()
        {
            foreach (Similarity sim in Similarity.All()) {
                int deep = 0;
                for (int i = 0; i < 12; ++i) {
                    var shift = new Vector3d(0.25 * i, 0.07 * i, 0.0);
                    List<Vector3d> pa = Ball(Vector3d.Zero, 60), pb = Ball(shift, 60);
                    ConvexHull3 a = Hull(pa.ConvertAll(p => sim.Apply(p))), b = Hull(pb.ConvertAll(p => sim.Apply(p)));
                    if (Deep(a, b, 1e-9 * sim.Scale)) {
                        ++deep;
                        Assert.True(MeshConvexDecomposition.HullsOverlapInteriorExact(a, b), sim.Name + " " + i);
                    }
                }
                // far from the origin a corner of the octahedron is not representable: it gives up (the decomposition calls it in a centred frame)
                if (sim.Resolution(1.0) < 1e-10)
                    Assert.True(deep >= 6, sim.Name + ": " + deep);
            }
        }
    }
}
