using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshFacesFromLoop and MeshTrimLoop with seeds next to the curve, few curve points, several parts, open borders and
    /// SmoothingAlpha = 0 (#3930). The expected areas are those of the polygons.
    /// </summary>
    public class MeshTrimLoopCurveTests
    {
        // cells x cells unit squares in the plane z = 0
        internal static DMesh3 Grid(int cells)
        {
            var m = new DMesh3();
            for (int j = 0; j <= cells; ++j)
                for (int i = 0; i <= cells; ++i)
                    m.AppendVertex(new Vector3d(i, j, 0));
            for (int j = 0; j < cells; ++j) {
                for (int i = 0; i < cells; ++i) {
                    int a = j * (cells + 1) + i;
                    m.AppendTriangle(a, a + 1, a + cells + 2);
                    m.AppendTriangle(a, a + cells + 2, a + cells + 1);
                }
            }
            return m;
        }

        internal static DMesh3 Box(int edgeVertices)     // [-1,1]^3
        {
            return new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, Vector3d.One), EdgeVertices = edgeVertices }.Generate().MakeDMesh();
        }

        internal static DMesh3 Sphere(int edgeVertices)
        {
            return new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = edgeVertices }.Generate().MakeDMesh();
        }

        static DCurve3 Polygon(double z, int perSide, params double[] xy)
        {
            var c = new DCurve3() { Closed = true };
            int n = xy.Length / 2;
            for (int i = 0; i < n; ++i) {
                int k = (i + 1) % n;
                for (int s = 0; s < perSide; ++s) {
                    double t = (double)s / perSide;
                    c.AppendVertex(new Vector3d((1 - t) * xy[2 * i] + t * xy[2 * k], (1 - t) * xy[2 * i + 1] + t * xy[2 * k + 1], z));
                }
            }
            return c;
        }

        internal static DCurve3 Square(double z, int perSide, double cx, double cy, double half)
        {
            return Polygon(z, perSide, cx - half, cy - half, cx + half, cy - half, cx + half, cy + half, cx - half, cy + half);
        }

        internal static DCurve3 Circle(double cx, double cy, double z, double r, int n)
        {
            return Polygon(z, 1, Enumerable.Range(0, n).SelectMany(i => new[] { cx + r * Math.Cos(2 * Math.PI * i / n), cy + r * Math.Sin(2 * Math.PI * i / n) }).ToArray());
        }

        // 1: equilateral, 0: no area
        static double Quality(DMesh3 m, int t)
        {
            Index3i tv = m.GetTriangle(t);
            Vector3d a = m.GetVertex(tv.a), b = m.GetVertex(tv.b), c = m.GetVertex(tv.c);
            return 4 * Math.Sqrt(3) * m.GetTriArea(t) / (a.DistanceSquared(b) + b.DistanceSquared(c) + c.DistanceSquared(a));
        }

        static double CircleArea(double r, int n) => 0.5 * n * r * r * Math.Sin(2 * Math.PI / n);

        static double BorderDistance(DMesh3 m, DCurve3 curve)
        {
            return m.VertexIndices().Where(m.IsBoundaryVertex).Max(v => Math.Sqrt(curve.DistanceSquared(m.GetVertex(v))));
        }

        static void AssertTrimmed(DMesh3 m, int loops)
        {
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(m));
            var found = new MeshBoundaryLoops(m);
            Assert.Equal(loops, found.Count);
        }

        // ---- the seed ----

        [Fact]
        public void FacesFromLoop_SeedTriangleCrossedByTheCurve_SideOfItsCentroid()
        {
            DMesh3 m = Grid(12);
            var spatial = new DMeshAABBTree3(m, true);
            DCurve3 curve = Circle(6.1, 5.9, 0, 3.3, 60);
            int center = spatial.FindNearestTriangle(new Vector3d(6.2, 6.1, 0)), corner = spatial.FindNearestTriangle(new Vector3d(0.6, 0.3, 0));
            int[] crossed = new MeshFacesFromLoop(m, curve, spatial).PathTriangles.Distinct().ToArray();
            int insides = 0;
            foreach (int seed in crossed) {
                Vector3d c = m.GetTriCentroid(seed);
                double r = c.Distance(new Vector3d(6.1, 5.9, 0));
                if (Math.Abs(r - 3.3) < 0.01)
                    continue;
                var found = new HashSet<int>(new MeshFacesFromLoop(m, curve, spatial, seed).InteriorTriangles);
                Assert.Equal(r < 3.3, found.Contains(center));
                Assert.Equal(r > 3.3, found.Contains(corner));
                insides += r < 3.3 ? 1 : 0;
            }
            Assert.InRange(insides, 10, crossed.Length - 10);
        }

        [Fact]
        public void FacesFromLoop_SeedTriangleWithoutArea_SideOfItsCentroid()
        {
            DMesh3 m = Grid(12);
            int t = m.TriangleIndices().First(i => m.GetTriCentroid(i).Distance(new Vector3d(9.33, 5.67, 0)) < 0.1);
            Index3i tv = m.GetTriangle(t);
            // a vertex on the edge ab: the flat triangle between it and the edge lies on the cut
            m.RemoveTriangle(t, false);
            int mid = m.AppendVertex(0.5 * (m.GetVertex(tv.a) + m.GetVertex(tv.b)));
            m.AppendTriangle(tv.a, mid, tv.c);
            m.AppendTriangle(mid, tv.b, tv.c);
            int flat = m.AppendTriangle(tv.a, tv.b, mid);
            Assert.Equal(0, m.GetTriArea(flat));
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
            Vector3d at = m.GetTriCentroid(flat);
            var spatial = new DMeshAABBTree3(m, true);
            int center = spatial.FindNearestTriangle(new Vector3d(6.2, 6.1, 0)), corner = spatial.FindNearestTriangle(new Vector3d(0.6, 0.3, 0));
            int tested = 0;
            foreach (double d in new[] { 0.05, -0.05 }) {
                DCurve3 curve = Square(0, 1, 6, 6, at.x - 6 + d);
                var f = new MeshFacesFromLoop(m, curve, spatial, flat);
                if (!f.PathTriangles.Contains(flat))
                    continue;
                tested++;
                Assert.Equal(d > 0, f.InteriorTriangles.Contains(center));
                Assert.Equal(d < 0, f.InteriorTriangles.Contains(corner));
            }
            Assert.Equal(2, tested);
        }

        [Theory]
        [InlineData(3, 0.26, 0.12, 275)]
        [InlineData(4, 0.27, 0.37, 265)]
        [InlineData(3, 0, 0.35, 182)]
        public void FacesFromLoop_ChordsFarBelowACoarseSphere_OneSideIsSelected(int points, double turn, double z, int seed)
        {
            // the side is judged at points far from the curve, and the first one along the path is wrong here: most decide
            DMesh3 m = Sphere(6);
            double r = Math.Sqrt(1 - z * z);
            var curve = new DCurve3(Enumerable.Range(0, points).Select(i => new Vector3d(r * Math.Cos(turn + 2 * Math.PI * i / points), r * Math.Sin(turn + 2 * Math.PI * i / points), z)), true);
            var spatial = new DMeshAABBTree3(m, true);
            var f = new MeshFacesFromLoop(m, curve, spatial, seed);
            Assert.Contains(seed, f.PathTriangles);
            Assert.NotEqual(f.InteriorTriangles.Contains(spatial.FindNearestTriangle(Vector3d.AxisZ)), f.InteriorTriangles.Contains(spatial.FindNearestTriangle(-Vector3d.AxisZ)));
        }

        [Theory]
        [InlineData(0.53, 1.21)]        // inside: the square goes
        [InlineData(0.57, 24 - 1.21)]   // outside: all but the square goes
        public void Trim_SeedPointOnACutTriangle_RemovesItsSide(double x, double removed)
        {
            DMesh3 m = Box(21);
            DCurve3 square = Square(1, 60, 0, 0, 0.55);
            Assert.True(new MeshTrimLoop(m, square, new Vector3d(x, 0.01, 1)).Trim());
            Assert.InRange(24 - Invariance.Area(m), removed - 0.06, removed + 0.06);
            AssertTrimmed(m, 1);
            Assert.InRange(BorderDistance(m, square), 0, 1e-9);
        }

        [Fact]
        public void Trim_SeedExactlyOnTheCurve_IsRefused()
        {
            DMesh3 m = Grid(12), before = new DMesh3(m);
            DCurve3 square = Square(0, 10, 6, 6, 8.0 / 3);
            int[] on = m.TriangleIndices().Where(t => Math.Sqrt(square.DistanceSquared(m.GetTriCentroid(t))) < 1e-12).ToArray();
            Assert.InRange(on.Length, 8, 40);
            foreach (int seed in on) {
                Assert.False(new MeshTrimLoop(m, square, seed).Trim());
                Assert.Equal("", Invariance.Difference(before, m));
            }
            Assert.False(new MeshTrimLoop(m, square, new Vector3d(6 + 8.0 / 3, 6.1, 0)).Trim());
            Assert.True(new MeshTrimLoop(m, square, new Vector3d(6 + 8.0 / 3 - 1e-9, 6.1, 0)).Trim());
            Assert.InRange(Invariance.Area(m), 144 - 28.44 - 0.5, 144 - 28.44 + 0.5);
        }

        [Fact]
        public void Trim_OpenCurve_IsClosed_EmptyCurveIsRefused()
        {
            DMesh3 m = Box(21), closed = Box(21);
            DCurve3 curve = Polygon(1, 1, 0, 0.6, 0.6, -0.5, -0.6, -0.5), open = new DCurve3(curve) { Closed = false };
            Assert.True(new MeshTrimLoop(closed, curve, new Vector3d(0.011, -0.126, 1)).Trim());
            Assert.True(new MeshTrimLoop(m, open, new Vector3d(0.011, -0.126, 1)).Trim());
            Assert.Equal("", Invariance.Difference(closed, m));
            Assert.False(open.Closed);
            Assert.False(new MeshTrimLoop(m, new DCurve3(), 0).Trim());
        }

        // ---- the path along the curve ----

        [Fact]
        public void FacesFromLoop_FarCurvePoints_PathIsTheTrianglesOfTheSegments()
        {
            DMesh3 m = Grid(24);
            DCurve3 diamond = Polygon(0, 1, 20.3, 12.4, 12.3, 20.4, 4.3, 12.4, 12.3, 4.4);
            var f = new MeshFacesFromLoop(m, diamond, new DMeshAABBTree3(m, true));
            foreach (int t in f.PathTriangles) {
                Triangle3d tri = new Triangle3d();
                m.GetTriVertices(t, ref tri.V0, ref tri.V1, ref tri.V2);
                Assert.InRange(Enumerable.Range(0, 4).Min(i => new DistSegment3Triangle3(diamond.GetSegment(i), tri).Get()), 0, 1e-9);
            }
            // the path separates: exactly the uncut triangles inside the diamond
            double In(Vector3d v) => 8 - Math.Abs(v.x - 12.3) - Math.Abs(v.y - 12.4);
            var path = new HashSet<int>(f.PathTriangles);
            int[] uncut = m.TriangleIndices().Where(t => !path.Contains(t) && In(m.GetTriCentroid(t)) > 0).ToArray();
            Assert.Equal(uncut, f.InteriorTriangles.OrderBy(t => t).ToArray());
            Assert.All(uncut, t => { Index3i tv = m.GetTriangle(t); Assert.True(In(m.GetVertex(tv.a)) > 0 && In(m.GetVertex(tv.b)) > 0 && In(m.GetVertex(tv.c)) > 0); });
        }

        [Theory]
        [InlineData(-40)]
        [InlineData(40)]
        public void FacesFromLoop_FarCurvePoints_SameTrianglesAtAnyScale(int exponent)
        {
            double[] xy = { 20.3, 12.4, 12.3, 20.4, 4.3, 12.4, 12.3, 4.4 };
            double scale = Math.Pow(2, exponent);
            DMesh3 m = Grid(24), scaled = Grid(24);
            MeshTransforms.Scale(scaled, scale);
            var one = new MeshFacesFromLoop(m, Polygon(0, 1, xy), new DMeshAABBTree3(m, true));
            var other = new MeshFacesFromLoop(scaled, Polygon(0, 1, xy.Select(v => scale * v).ToArray()), new DMeshAABBTree3(scaled, true));
            Assert.Equal(one.PathTriangles, other.PathTriangles);
            Assert.Equal(one.InteriorTriangles, other.InteriorTriangles);
        }

        [Fact]
        public void FacesFromLoop_CurveAlongGridLines_PathIsShort()
        {
            // the segments touch both rows of triangles beside them and all triangles around each vertex they pass: the path
            // takes two triangles for each cell, not all of them
            DMesh3 m = Grid(12);
            var f = new MeshFacesFromLoop(m, Square(0, 1, 6, 6, 4), new DMeshAABBTree3(m, true));
            Assert.Equal(f.PathTriangles.Count, f.PathTriangles.Distinct().Count());
            Assert.InRange(f.PathTriangles.Count, 60, 72);
        }

        [Fact]
        public void FacesFromLoop_FarCurvePointsOnASphere_PathStaysUnderTheChords()
        {
            // 8 points on the circle of latitude y = 0.6: the great circle over a chord rises to asin(0.6 / cos(half the chord's angle))
            DMesh3 m = Sphere(30);
            double r = 0.8, edge = 1.6 / 29;
            var curve = new DCurve3(Enumerable.Range(0, 8).Select(i => new Vector3d(r * Math.Cos(i * Math.PI / 4), 0.6, r * Math.Sin(i * Math.PI / 4))), true);
            double top = 0.6 / Math.Sqrt(0.36 + Math.Pow(r * Math.Cos(Math.PI / 8), 2));
            var f = new MeshFacesFromLoop(m, curve, new DMeshAABBTree3(m, true));
            Assert.All(f.PathTriangles, t => Assert.InRange(m.GetTriCentroid(t).Normalized.y, 0.6 - edge, top + edge));
            Assert.All(f.InteriorTriangles, t => Assert.True(m.GetTriCentroid(t).Normalized.y > 0.6 - edge));
        }

        [Fact]
        public void Trim_CurveOfThreePoints_RemovesTheTriangle()
        {
            DMesh3 m = Box(21);
            DCurve3 curve = Polygon(1, 1, 0, 0.6, 0.6, -0.5, -0.6, -0.5);
            Assert.True(new MeshTrimLoop(m, curve, new Vector3d(0.011, -0.126, 1)).Trim());
            Assert.InRange(24 - Invariance.Area(m), 0.63, 0.69);
            Assert.DoesNotContain(m.TriangleIndices(), t => m.GetTriCentroid(t).z > 1 - 1e-6 && m.GetTriNormal(t).z < 0);
            AssertTrimmed(m, 1);
        }

        [Fact]
        public void Trim_CurveNearSharpEdges_TheyKeepTheirPlace()
        {
            // the remeshed region reaches over the edges and corners of the box: it has to stay a box with a hole in one face
            DMesh3 m = Box(11);
            DCurve3 square = Square(1, 40, 0.05, -0.03, 0.55);
            Assert.True(new MeshTrimLoop(m, square, new Vector3d(0, 0, 1)).Trim());
            AssertTrimmed(m, 1);
            Assert.InRange(24 - Invariance.Area(m), 1.21 - 0.09, 1.21 + 0.09);
            foreach (int v in m.VertexIndices())
                Assert.Equal(1, m.GetVertex(v).MaxAbs, 9);
            foreach (int t in m.TriangleIndices()) {
                Vector3d n = m.GetTriNormal(t);
                Assert.Equal(1, n.MaxAbs, 6);
            }
        }

        [Theory]
        [InlineData(16, 0.04)]
        [InlineData(30, 0.04)]
        [InlineData(30, 0.06)]
        public void Trim_RoughSurface_HardlyAnyFoldedOrCollapsedTriangles(int edgeVertices, double amplitude)
        {
            // the bumps count as sharp edges, and with those held, dozens of triangles in 20 of these meshes fold or collapse.
            // With the remesh that is chosen, one in ten meshes keeps one (counted over 300): at most one per four meshes here
            int bad = 0;
            for (int seed = 0; seed < 60; ++seed) {
                DMesh3 m = Sphere(edgeVertices);
                var random = new Random(seed);
                foreach (int v in m.VertexIndices())
                    m.SetVertex(v, m.GetVertex(v) * (1 + amplitude * (30.0 / edgeVertices) * (random.NextDouble() - 0.5)));
                Assert.True(new MeshTrimLoop(m, Circle(0, 0, Math.Sqrt(0.75), 0.5, 48), Vector3d.AxisZ).Trim());
                foreach (int t in m.TriangleIndices()) {
                    if (Quality(m, t) < 0.05 || m.GetTriNormal(t).Dot(m.GetTriCentroid(t)) < 0)
                        ++bad;
                }
            }
            Assert.InRange(bad, 0, 15);
        }

        [Theory]
        [InlineData(0.06, 148)]     // here only the remesh without held edges leaves no triangle without area
        [InlineData(0.09, 10)]
        [InlineData(0.09, 127)]
        [InlineData(0.06, 142)]     // here it leaves no thin one
        [InlineData(0.09, 1)]       // and here only the remesh with held edges leaves no thin one
        public void Trim_RoughSphere_NoThinTriangle(double amplitude, int seed)
        {
            DMesh3 m = Sphere(30);
            var random = new Random(seed);
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, m.GetVertex(v) * (1 + amplitude * (random.NextDouble() - 0.5)));
            var surface = new DMeshAABBTree3(new DMesh3(m), true);
            Vector3d On(Vector3d p) => MeshQueries.TriangleDistance(surface.Mesh, surface.FindNearestTriangle(p), p).TriangleClosest;
            DCurve3 circle = Circle(0, 0, Math.Sqrt(0.75), 0.5, 48);
            for (int i = 0; i < circle.VertexCount; ++i)
                circle[i] = On(circle[i]);
            Assert.True(new MeshTrimLoop(m, circle, On(Vector3d.AxisZ)).Trim());
            Assert.All(m.TriangleIndices(), t => Assert.True(Quality(m, t) > 0.05));
        }

        // the nearest triangle of the input, the steep side of a bump, faces the same way as the folded triangle
        [Theory]
        [InlineData(16, 0.075, 31)]
        [InlineData(16, 0.075, 299)]
        [InlineData(30, 0.04, 80)]
        [InlineData(30, 0.04, 293)]
        public void Trim_RoughSphere_NoFoldedTriangle(int edgeVertices, double amplitude, int seed)
        {
            DMesh3 m = Sphere(edgeVertices);
            var random = new Random(seed);
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, m.GetVertex(v) * (1 + amplitude * (random.NextDouble() - 0.5)));
            var surface = new DMeshAABBTree3(new DMesh3(m), true);
            DCurve3 circle = Circle(0, 0, Math.Sqrt(0.75), 0.5, 48);
            for (int i = 0; i < circle.VertexCount; ++i)
                circle[i] = MeshQueries.TriangleDistance(surface.Mesh, surface.FindNearestTriangle(circle[i]), circle[i]).TriangleClosest;
            Assert.True(new MeshTrimLoop(m, circle, Vector3d.AxisZ).Trim());
            Assert.All(m.TriangleIndices(), t => Assert.True(m.GetTriNormal(t).Dot(m.GetTriCentroid(t)) > 0));
        }

        [Fact]
        public void Trim_AcrossEdgesOf45Degrees_KeepsThem()
        {
            // a tube with 8 sides, cut across
            const int sides = 8, rows = 24;
            var m = new DMesh3();
            for (int j = 0; j <= rows; ++j)
                for (int i = 0; i < 2 * sides; ++i) {
                    Vector3d a = Corner(i / 2), b = Corner((i + 1) / 2);
                    m.AppendVertex(new Vector3d((a.x + b.x) / 2, (a.y + b.y) / 2, 0.25 * j));
                }
            for (int j = 0; j < rows; ++j)
                for (int i = 0; i < 2 * sides; ++i) {
                    int a = 2 * sides * j + i, b = 2 * sides * j + (i + 1) % (2 * sides);
                    m.AppendTriangle(a, b, b + 2 * sides);
                    m.AppendTriangle(a, b + 2 * sides, a + 2 * sides);
                }
            var cut = new DCurve3() { Closed = true };
            for (int i = 0; i < 4 * sides; ++i) {
                Vector3d a = Corner(i / 4), b = Corner(i / 4 + 1);
                cut.AppendVertex(new Vector3d(a.x + (b.x - a.x) * (i % 4) / 4, a.y + (b.y - a.y) * (i % 4) / 4, 3.1));
            }
            Assert.True(new MeshTrimLoop(m, cut, new Vector3d(Corner(0).x, Corner(0).y, 5.9)).Trim());
            AssertTrimmed(m, 2);
            var tree = new DMeshAABBTree3(m, true);
            for (int i = 0; i < sides; ++i)
                for (int k = 0; k <= 24; ++k) {
                    Vector3d onEdge = Corner(i) + 0.1 * k * Vector3d.AxisZ;
                    Assert.InRange(MeshQueries.TriangleDistance(m, tree.FindNearestTriangle(onEdge), onEdge).DistanceSquared, 0, 1e-12);
                }

            Vector3d Corner(int i) => new Vector3d(Math.Cos(i * Math.PI / 4), Math.Sin(i * Math.PI / 4), 0);
        }

        [Fact]
        public void Trim_CurveCloseBesideAnEdge_NoTriangleWithoutArea()
        {
            DMesh3 m = Box(25);
            DCurve3 circle = Circle(-0.27777777777777779, -0.80555555555555547, 1, 0.45187451108446086, 48);
            for (int i = 0; i < circle.VertexCount; ++i)
                circle[i] = new Vector3d(circle[i].x, Math.Max(circle[i].y, -1), circle[i].y < -1 ? 1 - (-1 - circle[i].y) : 1);
            Assert.True(new MeshTrimLoop(m, circle, new Vector3d(-0.27, -0.8, 1)).Trim());
            Assert.All(m.TriangleIndices(), t => Assert.True(m.GetTriArea(t) > 1e-6));
        }

        // ---- no seed ----

        [Theory]
        [InlineData(0)]
        [InlineData(4)]
        [InlineData(8)]
        public void FacesFromLoop_WithoutSeed_NarrowNeck_LargerOfTheTwoRooms(int start)
        {
            // the path fills the neck between the two rooms: three regions, and only the outside and the larger room are the sides
            DMesh3 m = Grid(30);
            double[] xy = { 4.3, 11.3, 9.3, 11.3, 9.3, 13.4, 13.3, 13.4, 13.3, 8.3, 25.3, 8.3, 25.3, 19.3, 13.3, 19.3, 13.3, 13.6, 9.3, 13.6, 9.3, 16.3, 4.3, 16.3 };
            var f = new MeshFacesFromLoop(m, Polygon(0, 1, xy.Skip(2 * start).Concat(xy.Take(2 * start)).ToArray()), new DMeshAABBTree3(m, true));
            Assert.All(f.InteriorTriangles, t => Assert.InRange(m.GetTriCentroid(t).x, 13.3, 25.3));
            Assert.InRange(f.InteriorTriangles.Count, 170, 264);
        }

        [Fact]
        public void FacesFromLoop_WithoutSeed_HolesBesideTheCurve_SmallerSide()
        {
            DMesh3 m = Grid(21);
            foreach (int t in m.TriangleIndices().ToArray()) {
                Vector3d c = m.GetTriCentroid(t);
                if (c.y > 7 && c.y < 8 && ((c.x > 4 && c.x < 8) || (c.x > 13 && c.x < 17)))
                    m.RemoveTriangle(t);
            }
            var f = new MeshFacesFromLoop(m, Square(0, 40, 10.6, 7.4, 2), new DMeshAABBTree3(m, true));
            var path = new HashSet<int>(f.PathTriangles);
            int[] expected = m.TriangleIndices().Where(t => !path.Contains(t) && Math.Abs(m.GetTriCentroid(t).x - 10.6) < 2 && Math.Abs(m.GetTriCentroid(t).y - 7.4) < 2).ToArray();
            Assert.Equal(expected, f.InteriorTriangles.OrderBy(t => t).ToArray());
            Assert.True(expected.Length > 0);
        }

        // ---- parts and open borders ----

        [Theory]
        [InlineData(4)]
        [InlineData(30)]
        public void Trim_OtherParts_AreKept(int otherEdgeVertices)
        {
            // the cut box, a closed box and an open one
            DMesh3 m = Box(20);
            DMesh3 other = Box(otherEdgeVertices);
            MeshTransforms.Translate(other, new Vector3d(5, 0, 0));
            MeshEditor.Append(m, other);
            DMesh3 open = Box(5);
            open.RemoveTriangle(3);
            MeshTransforms.Translate(open, new Vector3d(-5, 0, 0));
            MeshEditor.Append(m, open);
            DMesh3 before = new DMesh3(m);
            DCurve3 circle = Circle(0, 0, 1, 0.5, 48);
            Assert.True(new MeshTrimLoop(m, circle, new Vector3d(0, 0, 1)).Trim());
            AssertTrimmed(m, 2);
            foreach (int t in before.TriangleIndices()) {
                if (Math.Abs(before.GetTriCentroid(t).x) > 3)
                    Assert.Equal(before.GetTriangle(t), m.GetTriangle(t));
            }
            foreach (int v in before.VertexIndices()) {
                if (Math.Abs(before.GetVertex(v).x) > 3)
                    Assert.Equal(before.GetVertex(v), m.GetVertex(v));
            }
            double cut = m.TriangleIndices().Where(t => Math.Abs(m.GetTriCentroid(t).x) < 3).Sum(t => m.GetTriArea(t));
            Assert.InRange(cut, 24 - CircleArea(0.5, 48) - 0.05, 24 - CircleArea(0.5, 48) + 0.05);
        }

        [Theory]
        [InlineData(10, 10, 3.2)]       // far from the border
        [InlineData(4.8, 10.3, 3.2)]    // less than two cells from it: the remeshed region reaches the border
        public void Trim_OpenMeshCurveAwayFromTheBorder_CutsAndKeepsTheBorder(double cx, double cy, double r)
        {
            DMesh3 m = Grid(20);
            var border = new HashSet<Vector3d>(m.VertexIndices().Where(m.IsBoundaryVertex).Select(v => m.GetVertex(v)));
            DCurve3 circle = Circle(cx, cy, 0, r, 64);
            Assert.True(new MeshTrimLoop(m, circle, new Vector3d(cx, cy, 0)).Trim());
            AssertTrimmed(m, 2);
            Assert.InRange(Invariance.Area(m), 400 - CircleArea(r, 64) - 1, 400 - CircleArea(r, 64) + 1);
            Vector3d[] left = m.VertexIndices().Where(m.IsBoundaryVertex).Select(v => m.GetVertex(v)).ToArray();
            Assert.Equal(border.Count, left.Count(v => border.Contains(v)));
            Assert.All(left.Where(v => !border.Contains(v)), v => Assert.InRange(circle.DistanceSquared(v), 0, 1e-18));
        }

        [Theory]
        [InlineData(3.6, 10.3, 3.2)]    // less than one cell from the border
        [InlineData(1, 10.3, 3.2)]      // across it
        public void Trim_OpenMeshCurveAtTheBorder_IsRefused(double cx, double cy, double r)
        {
            DMesh3 m = Grid(20), before = new DMesh3(m);
            Assert.False(new MeshTrimLoop(m, Circle(cx, cy, 0, r, 64), new Vector3d(cx, cy, 0)).Trim());
            Assert.Equal("", Invariance.Difference(before, m));
        }

        [Fact]
        public void Trim_CurveAroundAHole_TheHoleGoesWithTheRegion()
        {
            DMesh3 m = Grid(20);
            foreach (int t in m.TriangleIndices().ToArray()) {
                if (m.GetTriCentroid(t).Distance(new Vector3d(10, 10, 0)) < 2)
                    m.RemoveTriangle(t);
            }
            Assert.Equal(2, new MeshBoundaryLoops(m).Count);
            DCurve3 circle = Circle(10, 10, 0, 5, 64);
            Assert.True(new MeshTrimLoop(m, circle, new Vector3d(10, 13.5, 0)).Trim());
            AssertTrimmed(m, 2);
            Assert.InRange(Invariance.Area(m), 400 - CircleArea(5, 64) - 1, 400 - CircleArea(5, 64) + 1);
        }

        // ---- SmoothingAlpha, second call ----

        [Fact]
        public void Trim_SmoothingAlphaZero_BorderIsOnTheCurveAndTheRestStays()
        {
            DMesh3 m = Box(20);
            DCurve3 circle = Circle(0, 0, 1, 0.5, 48);
            Assert.True(new MeshTrimLoop(m, circle, new Vector3d(0, 0, 1)) { SmoothingAlpha = 0 }.Trim());
            AssertTrimmed(m, 1);
            Assert.InRange(BorderDistance(m, circle), 0, 1e-9);
            Assert.InRange(24 - Invariance.Area(m), CircleArea(0.5, 48) - 0.03, CircleArea(0.5, 48) + 0.03);

            // one round with few edge splits and collapses: most vertices stay where they were (44 do not; with a weight of 0.5, 204)
            DMesh3 sphere = Sphere(20);
            var before = new HashSet<Vector3d>(sphere.Vertices());
            Assert.True(new MeshTrimLoop(sphere, Circle(0, 0, 0.7, Math.Sqrt(0.51), 64), new Vector3d(0, 0, 1)) { SmoothingAlpha = 0, RemeshRounds = 1, TargetEdgeLength = 0.09 }.Trim());
            int[] moved = sphere.VertexIndices().Where(v => !sphere.IsBoundaryVertex(v) && !before.Any(p => p.DistanceSquared(sphere.GetVertex(v)) < 1e-20)).ToArray();
            Assert.InRange(moved.Length, 0, 100);
        }

        [Fact]
        public void Trim_SecondCall_IsRefusedAndAFailedCallCanBeRepeated()
        {
            DMesh3 m = Box(12);
            var trim = new MeshTrimLoop(m, Circle(0, 0, 1, 0.5, 48), new Vector3d(0, 0, 1)) { TargetEdgeLength = 0.03 };
            Assert.True(trim.Trim());
            DMesh3 once = new DMesh3(m);
            Assert.False(trim.Trim());
            Assert.Equal("", Invariance.Difference(once, m));

            DMesh3 grid = Grid(20);
            var again = new MeshTrimLoop(grid, Circle(1, 10.3, 0, 3.2, 64), new Vector3d(4, 10.3, 0));
            Assert.False(again.Trim());
            again.TrimLine = Circle(5.5, 10.3, 0, 3.2, 64);
            Assert.True(again.Trim());
            AssertTrimmed(grid, 2);
        }

        // ---- similarities ----

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AllSimilarities_FewCurvePointsSeedOnTheCutOpenMesh(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 Run(Similarity q)
            {
                DMesh3 m = Invariance.Transformed(Grid(20), q);
                DCurve3 c = Polygon(0, 1, 5.3, 5.4, 14.6, 6.2, 9.7, 14.8);
                var curve = new DCurve3(c.Vertices.Select(p => q.Apply(p)), true);
                Assert.True(new MeshTrimLoop(m, curve, q.Apply(new Vector3d(9.7, 5.9, 0))).Trim());
                Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
                return m;
            }
            DMesh3 result = Run(s);
            double exact = 400 - 0.5 * Math.Abs((14.6 - 5.3) * (14.8 - 5.4) - (9.7 - 5.3) * (6.2 - 5.4));
            Assert.InRange(Invariance.Area(result) / (s.Scale * s.Scale), exact - 1, exact + 1);
            Assert.Equal(2, new MeshBoundaryLoops(result).Count);
            if (s.IsExact)
                Assert.Equal("", Invariance.Difference(Run(Similarity.Identity), Invariance.MappedBack(result, s)));
        }
    }
}
