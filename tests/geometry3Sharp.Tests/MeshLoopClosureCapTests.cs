using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshLoopClosure.Close: the cap lies in the plane and has the size of the opening, the wall gets the edge length, slanted
    /// openings close, and triangle groups stay (#3930).
    /// </summary>
    public class MeshLoopClosureCapTests
    {
        const int Cap = 77;

        // a tube up from the opening, whose vertices have these heights; group 0
        static DMesh3 Tube(IList<Vector2d> section, Func<int, double> height, double top, int rows)
        {
            int n = section.Count;
            var m = new DMesh3();
            m.EnableTriangleGroups(0);
            for (int y = 0; y <= rows; ++y)
                for (int i = 0; i < n; ++i)
                    m.AppendVertex(new Vector3d(section[i].x, height(i) + (top - height(i)) * y / rows, section[i].y));
            for (int y = 0; y < rows; ++y)
                for (int i = 0; i < n; ++i) {
                    int a = y * n + i, b = y * n + (i + 1) % n;
                    m.AppendTriangle(a, a + n, b, 0);
                    m.AppendTriangle(b, a + n, b + n, 0);
                }
            return m;
        }

        static Vector2d[] Circle(int n) =>
            Enumerable.Range(0, n).Select(i => new Vector2d(Math.Cos(2 * Math.PI * i / n), Math.Sin(2 * Math.PI * i / n))).ToArray();

        static readonly Vector2d[] Square = { new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(2, 2), new Vector2d(0, 2) };

        // 1 thick, 4 long
        static Vector2d[] LShape(int perSide)
        {
            double[] xy = { 0, 0, 4, 0, 4, 1, 1, 1, 1, 4, 0, 4 };
            Vector2d Corner(int k) => new Vector2d(xy[2 * (k % 6)], xy[2 * (k % 6) + 1]);
            return Enumerable.Range(0, 6 * perSide).Select(i => Vector2d.Lerp(Corner(i / perSide), Corner(i / perSide + 1), i % perSide / (double)perSide)).ToArray();
        }

        static DMesh3 Sheet(int n)
        {
            var m = new DMesh3();
            m.EnableTriangleGroups(0);
            for (int z = 0; z <= n; ++z)
                for (int x = 0; x <= n; ++x)
                    m.AppendVertex(new Vector3d(x, 0, z));
            for (int z = 0; z < n; ++z)
                for (int x = 0; x < n; ++x) {
                    int p = z * (n + 1) + x;
                    m.AppendTriangle(p, p + n + 1, p + 1, 0);
                    m.AppendTriangle(p + 1, p + n + 1, p + n + 2, 0);
                }
            return m;
        }

        // the loop with vertex 0, to the plane at this height
        static MeshLoopClosure Closure(DMesh3 m, double planeY, double targetEdgeLen, Similarity s = null)
        {
            s = s ?? Similarity.Identity;
            return new MeshLoopClosure(m, new MeshBoundaryLoops(m).Loops.Single(l => l.Vertices.Contains(0))) {
                FlatClosePlane = new Frame3f((Vector3f)s.Apply(new Vector3d(0, planeY, 0)), (Vector3f)s.ApplyDirection(Vector3d.AxisY), 1),
                TargetEdgeLen = s.Scale * targetEdgeLen, FillGroup = Cap
            };
        }

        static List<int> InGroup(DMesh3 m, int group) => m.TriangleIndices().Where(t => m.GetTriangleGroup(t) == group).ToList();

        static double OpeningArea(DMesh3 m)
        {
            int[] loop = new MeshBoundaryLoops(m).Loops.Single(l => l.Vertices.Contains(0)).Vertices;
            return Math.Abs(new Polygon2d(loop.Select(v => new Vector2d(m.GetVertex(v).x, m.GetVertex(v).z))).SignedArea);
        }

        static void AssertCap(DMesh3 m, double planeY, double area, int openLoops)
        {
            ResultChecks.AssertValid(m);
            Assert.Equal(openLoops, new MeshBoundaryLoops(m).Count);
            List<int> cap = InGroup(m, Cap);
            Assert.All(cap.SelectMany(t => m.GetTriangle(t).array), v => Assert.Equal(planeY, m.GetVertex(v).y, 5));
            Assert.InRange(cap.Sum(t => m.GetTriArea(t)) / area, 1 - 1e-5, 1 + 1e-5);
            // no triangle of the wall lies in the plane, across a corner of the outline
            Assert.DoesNotContain(m.TriangleIndices(), t => m.GetTriangleGroup(t) != Cap && m.GetTriangle(t).array.All(v => Math.Abs(m.GetVertex(v).y - planeY) < 1e-5));
        }

        public static IEnumerable<object[]> Openings()
        {
            foreach (double depth in new[] { 0.1, 1, 3 })
                foreach (double length in new[] { 0, 0.5, 2 })
                    foreach (string shape in new[] { "round 24", "round 96", "square", "ragged", "sheet", "L" })
                        if (shape != "round 96" || (length != 0.5 && depth < 3))
                            yield return new object[] { shape, depth, length };
        }

        // length: of the target edge, in mean edge lengths of the mesh; 0: automatic
        [Theory]
        [MemberData(nameof(Openings))]
        public void Cap_LiesInThePlane_AndHasTheSizeOfTheOpening(string shape, double depth, double length)
        {
            DMesh3 m;
            if (shape == "sheet")
                m = Sheet(12);
            else if (shape == "square")
                m = Tube(Enumerable.Range(0, 32).Select(i => Vector2d.Lerp(Square[i / 8], Square[(i / 8 + 1) % 4], i % 8 / 8.0)).ToArray(), i => 0, 4, 16);
            else if (shape == "L")
                m = Tube(LShape(8), i => 0, 6, 24);
            else if (shape == "ragged")
                m = Tube(Circle(32), i => 0.1 * (i * 7 % 5), 4, 20);
            else {
                int n = int.Parse(shape.Substring(6));
                m = Tube(Circle(n), i => 0, 4, (int)Math.Round(4 / (2 * Math.PI / n)));
            }
            double area = OpeningArea(m), mean = m.EdgeIndices().Average(e => m.GetEdgePoint(e, 0).Distance(m.GetEdgePoint(e, 1)));
            DMesh3 noGroups = new DMesh3(m);
            noGroups.DiscardTriangleGroups();
            Assert.True(Closure(m, -depth, length * mean).Close());
            AssertCap(m, -depth, area, shape == "sheet" ? 0 : 1);
            // the same mesh without triangle groups gets the same closure, and still has none
            Assert.True(Closure(noGroups, -depth, length * mean).Close());
            Assert.False(noGroups.HasTriangleGroups);
            m.DiscardTriangleGroups();
            Assert.Equal("", Invariance.Difference(m, noGroups));
        }

        [Fact]
        public void WithoutGroups_CloseFlatIsTheSame_AndARefusedMeshGetsNone()
        {
            DMesh3 m = Tube(LShape(8), i => 0, 6, 24), noGroups = new DMesh3(m);
            noGroups.DiscardTriangleGroups();
            Closure(m, -1, 0).Close_Flat();
            AssertCap(m, -1, 7, 1);
            Closure(noGroups, -1, 0).Close_Flat();
            Assert.False(noGroups.HasTriangleGroups);
            m.DiscardTriangleGroups();
            Assert.Equal("", Invariance.Difference(m, noGroups));

            // (as TriangleReachingBelowASlantedOpening_IsRefused)
            DMesh3 refused = Tube(Square, i => 3 + 0.5 * Square[i].x, 9, 8);
            refused.SetVertex(4, new Vector3d(refused.GetVertex(4).x + 1, 3.2, 0));
            refused.DiscardTriangleGroups();
            DMesh3 before = new DMesh3(refused);
            Assert.False(Closure(refused, -2, 0).Close());
            Assert.False(refused.HasTriangleGroups);
            Assert.Equal("", Invariance.Difference(before, refused));
        }

        [Theory]
        [InlineData(24, 0.2, 1)]
        [InlineData(24, 3, 1)]
        [InlineData(32, 1, 2)]
        [InlineData(64, 1, 1)]
        [InlineData(64, 3, 2)]
        [InlineData(24, 1, 0.2)]        // finer than the outline of the opening
        public void TargetEdgeLen_IsUsed(int n, double depth, double length)
        {
            double step = 2 * Math.PI / n;
            DMesh3 m = Tube(Circle(n), i => 0, 4, (int)Math.Round(4 / step));
            MeshLoopClosure close = Closure(m, -depth, length * step);
            Assert.True(close.Close());
            Assert.Equal(MeshLoopClosure.UnusedLength.None, close.TargetEdgeLenUnused);
            double longest = m.EdgeIndices().Where(e => m.GetEdgePoint(e, 0).y < -1e-6 || m.GetEdgePoint(e, 1).y < -1e-6)
                .Max(e => m.GetEdgePoint(e, 0).Distance(m.GetEdgePoint(e, 1)));
            Assert.InRange(longest, length * step, 4 * length * step);
        }

        // the remesh around the opening took most of a coarse tube, and Close returned true
        [Theory]
        [InlineData(12, 3, 1, 0)]
        [InlineData(24, 3, 1, 0)]
        [InlineData(48, 3, 1, 0)]
        [InlineData(24, 15, 3, 0)]
        [InlineData(12, 3, 1, 0.1)]     // finer than the outline of the opening: its edges are split
        [InlineData(24, 15, 1, 2)]
        public void TheMeshBesideTheOpening_StaysAsItIs(int n, int rows, double depth, double length)
        {
            DMesh3 m = Tube(Circle(n), i => 0, 4, rows);
            int apex = m.AppendVertex(new Vector3d(0, 4, 0));
            for (int i = 0; i < n; ++i)
                m.AppendTriangle(rows * n + i, apex, rows * n + (i + 1) % n, 0);
            DMesh3 before = new DMesh3(m);
            Assert.True(Closure(m, -depth, length).Close());
            AssertCap(m, -depth, OpeningArea(before), 0);
            Assert.All(before.VertexIndices(), v => Assert.Equal(before.GetVertex(v), m.GetVertex(v)));
            double Area(DMesh3 mesh) => mesh.TriangleIndices().Where(t => mesh.GetTriCentroid(t).y > 0).Sum(t => mesh.GetTriArea(t));
            Assert.Equal(Area(before), Area(m), 9);
            if (length != 0.1)
                Assert.All(before.TriangleIndices(), t => Assert.Equal(before.GetTriangle(t), m.GetTriangle(t)));
            // the wall runs straight to the plane; its smoothing rounds the corners of the outline
            double volume = Math.Abs(MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x) / OpeningArea(before);
            Assert.InRange(volume, 4 + 0.95 * depth, 4 + depth + 1e-6);
        }

        [Theory]
        [InlineData(0.5)]
        [InlineData(1)]
        [InlineData(2)]
        public void OpeningWithAnInnerCorner_WallGetsTheEdgeLength(double depth)
        {
            DMesh3 m = Tube(LShape(8), i => 0, 6, 24);
            MeshLoopClosure close = Closure(m, -depth, 0.3);
            Assert.True(close.Close());
            Assert.Equal(MeshLoopClosure.UnusedLength.None, close.TargetEdgeLenUnused);
            AssertCap(m, -depth, 7, 1);
        }

        [Theory]
        [InlineData(0.5)]
        [InlineData(1)]
        [InlineData(-2)]
        public void SlantedOpening_IsClosed(double slope)
        {
            DMesh3 m = Tube(Square, i => 3 + slope * Square[i].x, 9, 8);
            Assert.True(Closure(m, -2, 0).Close());
            AssertCap(m, -2, 4, 1);
        }

        [Fact]
        public void TriangleReachingBelowASlantedOpening_IsRefused()
        {
            // the corner of the triangle at the first edge lies in the plane of the wall, below the edge
            DMesh3 m = Tube(Square, i => 3 + 0.5 * Square[i].x, 9, 8), before;
            m.SetVertex(4, new Vector3d(m.GetVertex(4).x + 1, 3.2, 0));
            before = new DMesh3(m);
            Assert.False(Closure(m, -2, 0).Close());
            Assert.Equal("", Invariance.Difference(before, m));
        }

        [Theory]
        [InlineData(4, 10, 9, -1)]      // the cap in the next free group, which the wall used
        [InlineData(4, 9, 1, 1)]        // the wall in a group that the mesh has
        [InlineData(4, 5, 5, 5)]
        [InlineData(48, 10, 9, -1)]     // remeshed
        [InlineData(48, 9, 1, 1)]
        public void Groups_OfTheMeshTheWallAndTheCap(int n, int capGroup, int oldGroup, int wallGroup)
        {
            DMesh3 m = Tube(Circle(n), i => 0, 3, 16);
            var old = m.TriangleIndices().Where(t => m.GetTriCentroid(t).y > 1.5).ToList();
            old.ForEach(t => m.SetTriangleGroup(t, oldGroup));
            MeshLoopClosure close = Closure(m, -1, 0);
            close.FillGroup = capGroup;
            close.ExtrudeGroup = wallGroup;
            Assert.True(close.Close());
            Assert.All(old, t => Assert.Equal(oldGroup, m.GetTriangleGroup(t)));
            Assert.All(m.TriangleIndices().Where(t => m.GetTriCentroid(t).y < -0.999), t => Assert.Equal(capGroup, m.GetTriangleGroup(t)));
            Assert.All(m.TriangleIndices().Where(t => m.GetTriCentroid(t).y > -0.999 && m.GetTriCentroid(t).y < 0),
                t => Assert.Equal(Math.Max(wallGroup, 0), m.GetTriangleGroup(t)));
            Assert.All(m.TriangleIndices().Where(t => m.GetTriCentroid(t).y > 0 && m.GetTriCentroid(t).y < 1.3), t => Assert.Equal(0, m.GetTriangleGroup(t)));
        }

        // the remesh took half a minute for 2,000 edges of the outline or 200,000 triangles: the closure is built in rows instead,
        // with inner points in the cap
        [Theory]
        [InlineData(1500, 8, 0)]
        [InlineData(1500, 8, 20)]
        [InlineData(32, 3, 0.04)]       // the outline is split first
        public void FineOutlineOrManyTriangles_BuiltInRowsOfTheEdgeLength(int n, int rows, double length)
        {
            double step = 2 * Math.PI / n;
            DMesh3 m = Tube(Circle(n), i => 0, 2, rows), before = new DMesh3(m);
            double target = length > 0 ? length * step : m.EdgeIndices().Average(e => m.GetEdgePoint(e, 0).Distance(m.GetEdgePoint(e, 1)));
            MeshLoopClosure close = Closure(m, -0.5, length * step);
            Assert.True(close.Close());
            Assert.Equal(MeshLoopClosure.UnusedLength.None, close.TargetEdgeLenUnused);
            AssertCap(m, -0.5, OpeningArea(before), 1);
            Assert.All(before.VertexIndices(), v => Assert.Equal(before.GetVertex(v), m.GetVertex(v)));
            Assert.InRange(m.EdgeIndices().Where(e => m.GetEdgePoint(e, 0).y < -1e-6 && m.GetEdgePoint(e, 1).y < -1e-6)
                .Max(e => m.GetEdgePoint(e, 0).Distance(m.GetEdgePoint(e, 1))), target, 4 * target);
            // all heights of the wall are multiples of the row height, which no remesh gives
            int count = (int)Math.Ceiling(0.5 / (2 * target) - 1e-9);
            Assert.All(m.Vertices().Where(p => p.y < -1e-9), p => Assert.Equal(Math.Round(p.y / 0.5 * count), p.y / 0.5 * count, 4));
        }

        // rows that follow a slanted plane are flat where the wall is low: such a wall is remeshed
        [Fact]
        public void SlantedPlaneAndManyTriangles_NoThinWall()
        {
            DMesh3 m = Tube(Circle(64), i => 0, 2, 3);
            double slope = 1.2;
            var close = new MeshLoopClosure(m, new MeshBoundaryLoops(m).Loops.Single(l => l.Vertices.Contains(0))) {
                FlatClosePlane = new Frame3f(new Vector3f(0, -(float)Math.Tan(slope) * 0.25f - 0.02f, 0), new Vector3f((float)Math.Sin(slope) * 0.25f, (float)Math.Cos(slope), 0).Normalized, 1),
                TargetEdgeLen = 0.03, FillGroup = Cap, ExtrudeGroup = 9, MaxRemeshTriangles = 5000 };
            Assert.True(close.Close());
            Assert.Equal(MeshLoopClosure.UnusedLength.None, close.TargetEdgeLenUnused);
            List<double> quality = InGroup(m, 9).Select(t => Quality(m, t)).OrderBy(x => x).ToList();
            Assert.True(quality[quality.Count / 20] > 0.3, $"{quality[quality.Count / 20]}");
        }

        // 1: equilateral
        static double Quality(DMesh3 m, int t)
        {
            Index3i v = m.GetTriangle(t);
            Vector3d a = m.GetVertex(v.a), b = m.GetVertex(v.b), c = m.GetVertex(v.c);
            return 4 * Math.Sqrt(3) * m.GetTriArea(t) / (a.DistanceSquared(b) + b.DistanceSquared(c) + c.DistanceSquared(a));
        }

        // the number of inner points depends on the area of the cap, not on that of its box
        [Theory]
        [InlineData(0)]
        [InlineData(45)]
        public void LongOpening_AnyDirection_SameCap(double degrees)
        {
            Vector2d[] corners = { new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 0.5), new Vector2d(0, 0.5) };
            var turn = new Matrix2d(degrees, true);
            DMesh3 m = Tube(Enumerable.Range(0, 80).Select(i => turn * Vector2d.Lerp(corners[i / 20], corners[(i / 20 + 1) % 4], i % 20 / 20.0)).ToArray(), i => 0, 2, 3);
            MeshLoopClosure close = Closure(m, -0.1, 0.012);
            Assert.True(close.Close());
            Assert.Equal(MeshLoopClosure.UnusedLength.None, close.TargetEdgeLenUnused);
            AssertCap(m, -0.1, 5, 1);
            Assert.InRange(InGroup(m, Cap).Count, 15000, 30000);
        }

        // a part beyond the plane rules out the straight closure and with it the rows: the remesh, slower, with the split outline
        [Fact]
        public void FineOutlineWithAGapAndAPartBeyondThePlane_IsRemeshed()
        {
            Vector2d[] outline = Enumerable.Range(0, 1010).Select(i => i / 1009.0 * 320 * MathUtil.Deg2Rad).Select(a => new Vector2d(Math.Cos(a), Math.Sin(a))).ToArray();
            DMesh3 m = Tube(outline, i => 0, 2, 3);
            m.AppendTriangle(m.AppendVertex(new Vector3d(5, -3, 0)), m.AppendVertex(new Vector3d(6, -3, 0)), m.AppendVertex(new Vector3d(5, -3, 1)));
            double area = OpeningArea(m);
            MeshLoopClosure close = Closure(m, -0.5, 0.11);
            Assert.True(close.Close());
            Assert.Equal(MeshLoopClosure.UnusedLength.None, close.TargetEdgeLenUnused);
            AssertCap(m, -0.5, area, 2);
            Assert.InRange(m.EdgeIndices().Where(e => m.GetEdgePoint(e, 0).y < -1e-6 && m.GetEdgePoint(e, 0).y > -1)
                .Max(e => m.GetEdgePoint(e, 0).Distance(m.GetEdgePoint(e, 1))), 0.11, 0.44);
        }

        // 250 edges per side of a U, about 17,000 inner points: a triangular grid, none between the arms
        [Fact]
        public void FineOutlineOfAU_CapOfEvenTriangles()
        {
            Vector2d[] corners = { new Vector2d(0, 0), new Vector2d(3, 0), new Vector2d(3, 3), new Vector2d(2, 3), new Vector2d(2, 1), new Vector2d(1, 1), new Vector2d(1, 3), new Vector2d(0, 3) };
            var turn = new Matrix2d(30, true);
            DMesh3 m = Tube(Enumerable.Range(0, 2000).Select(i => turn * Vector2d.Lerp(corners[i / 250], corners[(i / 250 + 1) % 8], i % 250 / 250.0)).ToArray(), i => 0, 2, 3);
            double area = OpeningArea(m), length = Math.Sqrt(area / 60000);
            MeshLoopClosure close = Closure(m, -0.02, length);
            Assert.True(close.Close());
            Assert.Equal(MeshLoopClosure.UnusedLength.None, close.TargetEdgeLenUnused);
            AssertCap(m, -0.02, area, 1);
            Assert.DoesNotContain(m.VertexIndices(), v => m.GetVtxEdgeCount(v) == 0);
            List<int> cap = InGroup(m, Cap);
            Assert.InRange(cap.Count, 30000, 42000);
            Assert.True(cap.Select(t => Quality(m, t)).OrderBy(x => x).ElementAt(cap.Count / 3) > 0.99);
        }

        // corners exactly on a row of the grid
        [Theory]
        [InlineData(4)]
        [InlineData(7)]
        public void InnerPoints_CornersOnARow_AllInside(int rowsPerUnit)
        {
            double spacing = 2 / Math.Sqrt(3) / rowsPerUnit;
            double low = rowsPerUnit * (spacing * Math.Sqrt(3) / 2), high = 3 * rowsPerUnit * (spacing * Math.Sqrt(3) / 2);     // about 1 and 3
            var points = new List<Vector2d> { new Vector2d(0, 0), new Vector2d(5, 0) };
            foreach (int x in new[] { 4, 2, 0 }) {      // three teeth
                points.Add(new Vector2d(x + 1, high));
                points.Add(new Vector2d(x, high));
                if (x > 0) {
                    points.Add(new Vector2d(x, low));
                    points.Add(new Vector2d(x - 1, low));
                }
            }
            var outline = new Polygon2d(points);
            int corners = points.Count;
            MeshLoopClosure.add_inner_points(points, spacing);
            Assert.InRange(points.Count - corners, 5 * rowsPerUnit * rowsPerUnit / 2, 11 * rowsPerUnit * rowsPerUnit);
            Assert.All(points.Skip(corners), p => Assert.True(outline.Contains(p) && outline.DistanceSquared(p) > spacing * spacing / 4 * 0.999));
            Assert.Contains(points.Skip(corners), p => p.y == low && p.x > 2 && p.x < 3);
        }

        // more inner points than the cap can get: the straight closure, and Close says so
        [Fact]
        public void CapWithTooManyTriangles_IsReported()
        {
            DMesh3 m = Tube(Circle(32), i => 0, 2, 3), straight = new DMesh3(m);
            MeshLoopClosure close = Closure(m, -0.02, 0.003);
            Assert.True(close.Close());
            Assert.Equal(MeshLoopClosure.UnusedLength.RemeshRejected, close.TargetEdgeLenUnused);
            Assert.True(Closure(straight, -0.02, 0.003).CloseStraight());
            Assert.Equal("", Invariance.Difference(straight, m));
        }

        // the remesh left triangles of the wall that lie across a corner of the outline, in the plane (the cap was up to 3 %
        // larger) or in the opening; at a convex corner they cover the cap, and the straight wall took the place of the remeshed one
        [Theory]
        [InlineData(1, 0)]
        [InlineData(2, 0)]
        [InlineData(3, 0)]
        [InlineData(3, 0.1)]
        [InlineData(4, 0.15)]
        public void RaggedOpeningOfASphere_NoWallAcrossACorner(int seed, double length)
        {
            var random = new Random(seed);
            DMesh3 m = Defects.Sphere(Vector3d.Zero, 1, 8);
            m.EnableTriangleGroups(0);
            foreach (int t in m.TriangleIndices().ToList())
                if (m.GetTriCentroid(t).z > 0.6) m.RemoveTriangle(t, true, false);
            m = new DMesh3(m, true);
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, m.GetVertex(v) + 0.02 * new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5));
            EdgeLoop loop = new MeshBoundaryLoops(m).Loops.Single();
            double area = Math.Abs(new Polygon2d(loop.Vertices.Select(v => m.GetVertex(v).xy)).SignedArea);
            var close = new MeshLoopClosure(m, loop) { FlatClosePlane = new Frame3f(new Vector3f(0, 0, 1.25f), Vector3f.AxisZ, 1), TargetEdgeLen = length, FillGroup = Cap, ExtrudeGroup = 9 };
            Assert.True(close.Close());
            Assert.Equal(MeshLoopClosure.UnusedLength.None, close.TargetEdgeLenUnused);
            ResultChecks.AssertValid(m);
            Assert.True(m.IsClosed());
            Assert.InRange(m.TriangleIndices().Where(t => m.GetTriangle(t).array.All(v => Math.Abs(m.GetVertex(v).z - 1.25) < 1e-6)).Sum(t => m.GetTriArea(t)) / area, 1 - 1e-5, 1 + 1e-5);
            Assert.True(InGroup(m, 9).Count > 2 * loop.VertexCount);
            Assert.DoesNotContain(InGroup(m, 9), t => m.GetTriangle(t).array.All(v => loop.Vertices.Contains(v)));
        }

        [Fact]
        public void UsedTwice_SameResult()
        {
            DMesh3 m = Tube(Circle(48), i => 0, 3, 23), first = new DMesh3(m);
            MeshLoopClosure close = Closure(first, -1, 0.2);
            Assert.True(close.Close());
            close.Mesh = new DMesh3(m);
            Assert.True(close.Close());
            Assert.Equal("", Invariance.Difference(first, close.Mesh));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AllSimilarities_CapOfTheSizeOfTheOpening(string name)
        {
            if (name == "rotated, scale 1e-3, utm")
                return;     // the float plane origin is rounded into the opening
            Similarity s = Similarity.ByName(name);
            DMesh3 plain = Tube(Circle(48), i => 0.05 * (i % 3), 3, 23), m = new DMesh3(plain);
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, s.Apply(m.GetVertex(v)));
            double area = OpeningArea(plain);
            MeshLoopClosure close = Closure(m, -1, 0.2, s);
            Assert.True(close.Close());
            Assert.Equal(MeshLoopClosure.UnusedLength.None, close.TargetEdgeLenUnused);
            ResultChecks.AssertValid(m, name);
            Assert.InRange(InGroup(m, Cap).Sum(t => m.GetTriArea(t)) / (area * s.Scale * s.Scale), 1 - 1e-3, 1 + 1e-3);
            if (s.IsExact) {
                Assert.True(Closure(plain, -1, 0.2).Close());
                foreach (int v in m.VertexIndices())
                    m.SetVertex(v, s.Inverse(m.GetVertex(v)));
                Assert.Equal("", Invariance.Difference(plain, m));
            }
        }
    }
}
