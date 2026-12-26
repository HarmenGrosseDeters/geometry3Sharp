using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4081: a hole with more than 500 edges had no triangulation to start from, so the smoothed fill was tried with every length, each for nothing
    public class PlanarLoopTriangulationTests
    {
        // a pot without a lid over the ring, which is a star around the origin: walls down to z = -1, and a fan at the bottom
        static DMesh3 Pot(IList<Vector2d> ring, Func<Vector3d, Vector3d> place = null, Func<int, double> height = null)
        {
            place = place ?? (p => p);
            height = height ?? (i => 0);
            int n = ring.Count;
            var m = new DMesh3();
            for (int i = 0; i < n; ++i) m.AppendVertex(place(new Vector3d(ring[i].x, ring[i].y, height(i))));
            for (int i = 0; i < n; ++i) m.AppendVertex(place(new Vector3d(ring[i].x, ring[i].y, -1)));
            int c = m.AppendVertex(place(new Vector3d(0, 0, -1)));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(n + i, n + j, j);
                m.AppendTriangle(n + i, j, i);
                m.AppendTriangle(c, n + j, n + i);
            }
            return m;
        }

        static List<Vector2d> Wavy(int n, double depth = 0.3, int waves = 9)
        {
            return Enumerable.Range(0, n).Select(i => {
                double t = 2 * Math.PI * i / n, r = 1 + depth * Math.Sin(waves * t);
                return new Vector2d(r * Math.Cos(t), r * Math.Sin(t));
            }).ToList();
        }

        static double AreaOf(IList<Vector2d> ring) => 0.5 * ring.Select((p, i) => p.x * ring[(i + 1) % ring.Count].y - p.y * ring[(i + 1) % ring.Count].x).Sum();

        static int[] Loop(DMesh3 m) => Assert.Single(new MeshBoundaryLoops(m)).Vertices;

        // the triangles close the pot and have the area of the ring, each facing up: no overlap, nothing left out
        static void AssertFills(DMesh3 m, List<Index3i> tris, double area)
        {
            Assert.NotNull(tris);
            double sum = 0;
            foreach (Index3i t in tris) {
                Vector3d n = (m.GetVertex(t.b) - m.GetVertex(t.a)).Cross(m.GetVertex(t.c) - m.GetVertex(t.a));
                Assert.True(n.z > 0);
                sum += 0.5 * n.z;
                Assert.True(m.AppendTriangle(t) >= 0);
            }
            Assert.InRange(sum, area * (1 - 1e-12), area * (1 + 1e-12));
            Assert.True(m.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        [Theory]
        [InlineData(3, 0.0)] [InlineData(4, 0.0)] [InlineData(501, 0.3)] [InlineData(1800, 0.3)] [InlineData(1800, 0.0)]
        public void AFlatLoop_IsFilledWithItsOwnVertices(int n, double depth)
        {
            var ring = Wavy(n, depth);
            DMesh3 m = Pot(ring);
            var tris = PlanarLoopTriangulation.Triangulate(m, Loop(m));
            AssertFills(m, tris, AreaOf(ring));
            Assert.Equal(n - 2, tris.Count);
        }

        // no vertex across an edge of the fill lies in the circle of the triangle: the best shapes that the loop allows
        static void AssertDelaunay(IList<Vector2d> ring, List<Index3i> tris)
        {
            int inner = 0;
            foreach (Index3i t in tris)
                for (int k = 0; k < 3; ++k) {
                    int a = t[k], b = t[(k + 1) % 3], c = t[(k + 2) % 3];
                    foreach (Index3i u in tris) {
                        if (u.Equals(t) || !u.array.Contains(a) || !u.array.Contains(b)) continue;
                        ++inner;
                        int d = u.array.Single(v => v != a && v != b);
                        Assert.True(ExactPredicates.InCircle(ring[a], ring[b], ring[c], ring[d]) <= 0, $"{a} {b}");
                    }
                }
            Assert.Equal(2 * (ring.Count - 3), inner);
        }

        [Fact]
        public void SpikyLoops_AreFilledWithTheConstrainedDelaunayTriangulation()
        {
            var r = new Random(1);
            for (int round = 0; round < 200; ++round) {
                const int n = 14;
                var ring = Enumerable.Range(0, n).Select(i => {
                    double t = 2 * Math.PI * (i + 0.3 * r.NextDouble()) / n, q = 0.2 + 4 * Math.Pow(r.NextDouble(), 3);
                    return new Vector2d(q * Math.Cos(t), q * Math.Sin(t));
                }).ToList();
                DMesh3 m = Pot(ring);
                var tris = PlanarLoopTriangulation.Triangulate(m, Loop(m));
                Assert.NotNull(tris);
                AssertDelaunay(ring, tris);
            }
        }

        // two thin spikes side by side: the long edge of the first one is no edge of the Delaunay triangulation of the vertices, and has to be put in
        [Fact]
        public void AnEdgeBetweenSpikes_IsKept_AndTheRestIsDelaunay()
        {
            var ring = new List<Vector2d> { new Vector2d(5, 0), new Vector2d(0.5, 0.05), new Vector2d(3, 0.6), new Vector2d(0.5, 0.2), new Vector2d(0.1, 1), new Vector2d(-0.6, 0.9),
                                            new Vector2d(-1, 0), new Vector2d(-0.3, -1.1), new Vector2d(0.4, -0.7), new Vector2d(0.5, -0.05) };
            DMesh3 m = Pot(ring);
            var tris = PlanarLoopTriangulation.Triangulate(m, Loop(m));
            Assert.NotNull(tris);
            AssertDelaunay(ring, tris);
            AssertFills(m, tris, AreaOf(ring));
        }

        static HashSet<string> Set(IEnumerable<Index3i> tris) => new HashSet<string>(tris.Select(t => string.Join(" ", new[] { t.a, t.b, t.c }.OrderBy(x => x))));

        [Fact]
        public void TheFill_IsTheSameInEveryFrame()
        {
            // (radii without a symmetry, so no four vertices lie on one circle)
            var ring = Wavy(600).Select((p, i) => p * (1 + 0.004 * Math.Sin(i * i))).ToList();
            DMesh3 m = Pot(ring);
            var expected = PlanarLoopTriangulation.Triangulate(m, Loop(m));
            foreach (Similarity s in Similarity.All()) {
                DMesh3 c = Pot(ring, s.Apply);
                var tris = PlanarLoopTriangulation.Triangulate(c, Loop(c));
                if (s.IsExact) Assert.Equal(expected, tris);
                Assert.True(Set(expected).SetEquals(Set(tris)), s.Name);
            }
        }

        // the middle one of three vertices sticks out by a hair, and the next vertex across is far: the Delaunay triangle of the three has no height
        [Fact]
        public void ThreeVerticesAlmostOnALine_MakeNoFlatTriangle()
        {
            var ring = new List<Vector2d> { new Vector2d(-1, -1), new Vector2d(1, -1), new Vector2d(1, 1), new Vector2d(0.002, 1), new Vector2d(0.0005, 1 + 1e-6), new Vector2d(0, 1), new Vector2d(-1, 1) };
            DMesh3 m = Pot(ring);
            var tris = PlanarLoopTriangulation.Triangulate(m, Loop(m));
            double least = tris.Min(t => m.GetVertex(t.a).xy.Distance(m.GetVertex(t.b).xy) == 0 ? 0 : MathUtil.Area(m.GetVertex(t.a), m.GetVertex(t.b), m.GetVertex(t.c)));
            Assert.True(least > 1e-4, $"{least}");
            AssertFills(m, tris, AreaOf(ring));
        }

        // the same where the mesh has the edges that would replace it: the thin triangle stays
        [Fact]
        public void AThinTriangle_Stays_WhereTheMeshHasTheOtherEdge()
        {
            var ring = new List<Vector2d> { new Vector2d(-1, -1), new Vector2d(1, -1), new Vector2d(1, 1), new Vector2d(0.002, 1), new Vector2d(0.0005, 1 + 1e-6), new Vector2d(0, 1), new Vector2d(-1, 1) };
            DMesh3 m = Pot(ring);
            int[] loop = Loop(m);
            foreach (int v in new[] { 0, 1, 2, 6 }) Assert.True(m.AppendTriangle(4, v, m.AppendVertex(new Vector3d(v, 0, 5))) >= 0);
            var tris = PlanarLoopTriangulation.Triangulate(m, loop);
            Assert.NotNull(tris);
            Assert.Contains(tris, t => new[] { t.a, t.b, t.c }.OrderBy(v => v).SequenceEqual(new[] { 3, 4, 5 }));
        }

        // four vertices in a sliver: of the two ways to cut it, the one whose smaller triangle is larger
        [Fact]
        public void ANarrowQuad_IsCutTheBetterWay()
        {
            var r = new Random(3);
            for (int round = 0; round < 100; ++round) {
                double b = 0.05 + 0.4 * r.NextDouble(), a = 0.55 + 0.4 * r.NextDouble(), h = 0.001 + 0.004 * r.NextDouble();
                var q = new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(a, h), new Vector2d(b, h * (0.9 + 0.2 * r.NextDouble())) }.Select(p => p - new Vector2d(0.5, h / 2)).ToList();
                Func<int, int, int, double> area = (i, j, k) => AreaOf(new[] { q[i], q[j], q[k] });
                double best = Math.Max(Math.Min(area(0, 1, 2), area(0, 2, 3)), Math.Min(area(0, 1, 3), area(1, 2, 3)));
                DMesh3 m = Pot(q);
                var tris = PlanarLoopTriangulation.Triangulate(m, Loop(m));
                Assert.InRange(tris.Min(t => area(t.a, t.b, t.c)), best * (1 - 1e-9), best * (1 + 1e-9));
            }
        }

        // a triangle beside the hole with two edges on it: its third edge is no edge of the fill
        [Fact]
        public void AnEdgeOfTheMesh_IsNotUsedAgain()
        {
            var ring = Wavy(40, 0);
            DMesh3 m = Pot(ring);
            Vector3d mid = 0.5 * (m.GetVertex(0) + m.GetVertex(1));
            int w = m.AppendVertex(1.02 * mid + 0.003 * Vector3d.AxisZ);
            Assert.True(m.AppendTriangle(0, 1, w) >= 0);
            var tris = PlanarLoopTriangulation.Triangulate(m, Loop(m));
            Assert.NotNull(tris);
            Assert.DoesNotContain(tris, t => new[] { t.a, t.b, t.c }.Intersect(new[] { 0, 1 }).Count() == 2);
            foreach (Index3i t in tris) Assert.True(m.AppendTriangle(t) >= 0);
            Assert.True(m.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        // the triangle beside the hole leans over a corner, so its third edge is in every triangulation; or the mesh has the edges that could replace it
        [Theory]
        [InlineData(-1.1, false)] [InlineData(0, true)]
        public void AnEdgeOfTheMesh_ThatCannotBeAvoided_IsRefused(double x, bool replacementsTaken)
        {
            DMesh3 m = Pot(new[] { new Vector2d(-0.5, -0.5), new Vector2d(0.5, -0.5), new Vector2d(0.5, 0.5), new Vector2d(-0.5, 0.5) });
            int w = m.AppendVertex(new Vector3d(x, 0.8, 0.003));
            Assert.True(m.AppendTriangle(2, 3, w) >= 0);
            var loop = new[] { 0, 1, 2, w, 3 };
            Assert.Equal(loop.OrderBy(v => v), Loop(m).OrderBy(v => v));
            loop = Loop(m);
            Assert.Equal(!replacementsTaken, PlanarLoopTriangulation.Triangulate(m, loop) == null);
            if (!replacementsTaken) return;
            foreach (int v in new[] { 0, 1 }) Assert.True(m.AppendTriangle(w, v, m.AppendVertex(new Vector3d(v, 0, 5))) >= 0);
            Assert.Null(PlanarLoopTriangulation.Triangulate(m, loop));
        }

        [Fact]
        public void ALoopThatIsNotFlat_OrMeetsItself_IsRefused()
        {
            var ring = Wavy(600);
            DMesh3 bent = Pot(ring, null, i => 0.02 * Math.Sin(4 * Math.PI * i / 600));
            Assert.Null(PlanarLoopTriangulation.Triangulate(bent, Loop(bent)));
            DMesh3 little = Pot(ring, null, i => 0.002 * Math.Sin(4 * Math.PI * i / 600));
            Assert.NotNull(PlanarLoopTriangulation.Triangulate(little, Loop(little)));

            var cross = Wavy(600, 0);
            Vector2d x = cross[10]; cross[10] = cross[11]; cross[11] = x;
            DMesh3 crossed = Pot(cross);
            Assert.Null(PlanarLoopTriangulation.Triangulate(crossed, Loop(crossed)));

            var twice = Wavy(600, 0);
            twice[300] = twice[10];
            DMesh3 touching = Pot(twice);
            Assert.Null(PlanarLoopTriangulation.Triangulate(touching, Loop(touching)));

            // (the distance of two vertices is beyond the range of numbers)
            DMesh3 huge = Pot(ring, p => 1.3e308 * p);
            Assert.Null(PlanarLoopTriangulation.Triangulate(huge, Loop(huge)));
        }
    }
}
