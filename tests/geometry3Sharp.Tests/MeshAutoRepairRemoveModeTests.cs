using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> #3930 (F08): MeshAutoRepair with RemoveMode Interior or Occluded deleted outer faces of parts that are inside out or whose triangles are not joined </summary>
    public class MeshAutoRepairRemoveModeTests
    {
        static DMesh3 Box(Vector3d center, double half, int n = 5)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(center, half * Vector3d.One), EdgeVertices = n }.Generate().MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            return new DMesh3(new DMesh3(m, true), false, MeshComponents.None);
        }
        static DMesh3 Ball(double radius)
        {
            return new DMesh3(new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = 7 }.Generate().MakeDMesh(), false, MeshComponents.None);
        }
        static DMesh3 Rev(DMesh3 m) { m = new DMesh3(m); m.ReverseOrientation(); return m; }
        static DMesh3 All(params DMesh3[] parts)
        {
            var m = new DMesh3(parts[0]);
            foreach (DMesh3 p in parts.Skip(1))
                MeshEditor.Append(m, p);
            return m;
        }
        static DMesh3 WithHole(DMesh3 m)
        {
            m = new DMesh3(m);
            m.RemoveTriangle(m.TriangleIndices().OrderByDescending(t => m.GetTriCentroid(t).z).ThenBy(t => t).First());
            return new DMesh3(m, true);
        }
        // every fifth triangle turned
        static DMesh3 Mixed(DMesh3 m)
        {
            m = new DMesh3(m);
            foreach (int t in m.TriangleIndices().ToArray()) if (t % 5 == 0) m.ReverseTriOrientation(t);
            return m;
        }

        // the upper half turned
        static DMesh3 HalfTurned(DMesh3 m)
        {
            m = new DMesh3(m);
            foreach (int t in m.TriangleIndices().ToArray()) if (m.GetTriCentroid(t).z > 0) m.ReverseTriOrientation(t);
            return m;
        }
        // every triangle with corners of its own
        static DMesh3 Loose(DMesh3 m)
        {
            var r = new DMesh3(false, false, false, false);
            foreach (int t in m.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                m.GetTriVertices(t, ref a, ref b, ref c);
                r.AppendTriangle(r.AppendVertex(a), r.AppendVertex(b), r.AppendVertex(c));
            }
            return r;
        }

        // the input, and the number of triangles and the volume that stay
        static (DMesh3, int, double) Scene(string name)
        {
            DMesh3 a = Box(Vector3d.Zero, 1), b = Box(new Vector3d(3, 0, 0), 1), ball = Ball(1), inner = Ball(0.4);
            double v = Invariance.Volume(ball);
            switch (name) {
            case "box": return (a, a.TriangleCount, 8);
            case "box inside out": return (Rev(a), a.TriangleCount, 8);
            case "box, mixed directions": return (Mixed(a), a.TriangleCount, 8);
            case "ball, upper half turned": return (HalfTurned(ball), ball.TriangleCount, v);
            case "ball inside out": return (Rev(ball), ball.TriangleCount, v);
            case "two boxes, one inside out": return (All(a, Rev(b)), 2 * a.TriangleCount, 16);
            case "two boxes, both inside out": return (Rev(All(a, b)), 2 * a.TriangleCount, 16);
            // (turned as a whole by the sign of its volume, the small box would be inside out and go)
            case "small box beside a large one with a hole, inside out": { DMesh3 l = Box(new Vector3d(6, 0, 0), 3); return (All(a, Rev(WithHole(l))), a.TriangleCount + l.TriangleCount, 8 + 216); }
            case "ball in a ball": return (All(ball, inner), ball.TriangleCount, v);
            case "ball in a ball, inside out": return (Rev(All(ball, inner)), ball.TriangleCount, v);
            case "ball with a hole": return (WithHole(ball), ball.TriangleCount, v);
            case "ball with a hole, inside out": return (Rev(WithHole(ball)), ball.TriangleCount, v);
            case "loose triangles, inside out": return (Loose(Rev(ball)), ball.TriangleCount, v);
            // (the cracks must not be closed between triangles that face different ways)
            case "loose triangles, mixed directions": return (Loose(Mixed(ball)), ball.TriangleCount, v);
            case "ball in a ball, loose triangles, mixed directions": return (Loose(Mixed(All(ball, inner))), ball.TriangleCount, v);
            case "ball in a ball, loose triangles, inside out": return (Loose(Rev(All(ball, inner))), ball.TriangleCount, v);
            case "ball in a ball with a hole, inside out": return (Rev(All(WithHole(ball), inner)), ball.TriangleCount, v);
            default: throw new ArgumentException(name);
            }
        }
        static readonly string[] Names = { "box", "box inside out", "box, mixed directions", "ball, upper half turned", "ball inside out", "two boxes, one inside out", "two boxes, both inside out", "small box beside a large one with a hole, inside out", "ball in a ball",
            "ball in a ball, inside out", "ball with a hole", "ball with a hole, inside out", "loose triangles, inside out", "loose triangles, mixed directions", "ball in a ball, loose triangles, mixed directions", "ball in a ball, loose triangles, inside out", "ball in a ball with a hole, inside out" };
        // (not the last one with Occluded: through the hole a ray along an axis leaves the inner ball, so some of it is not occluded)
        public static IEnumerable<object[]> Cases() => from n in Names from m in new[] { MeshAutoRepair.RemoveModes.Interior, MeshAutoRepair.RemoveModes.Occluded }
            where (n == Names[Names.Length - 1] && m == MeshAutoRepair.RemoveModes.Occluded) == false select new object[] { n, m };

        [Theory]
        [MemberData(nameof(Cases))]
        public void OnlyWhatIsInsideGoes(string name, MeshAutoRepair.RemoveModes mode)
        {
            (DMesh3 given, int triangles, double volume) = Scene(name);
            DMesh3 first = null;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(given, s);
                Assert.True(new MeshAutoRepair(m) { RemoveMode = mode, PostRepairCleanup = true }.Apply(), s.Name);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
                Assert.Equal(triangles, m.TriangleCount);
                Assert.InRange(Invariance.Volume(m) / Math.Pow(s.Scale, 3), 0.9999 * volume, 1.0001 * volume);
                first = first ?? m;
                if (s.IsExact)
                    Assert.True(first.IsSameMesh(Invariance.MappedBack(m, s), true, Epsilon: 0), s.Name);
            }
        }

        // Two unit boxes with one common edge. Four triangles meet at each piece of it, so which of them belong together shows only in their directions; in front of a corner in the middle of
        // the edge, along the mean normal of its box, lies the other box
        static DMesh3 TouchingBoxes(string order, int n, bool turned)
        {
            DMesh3 a = Box(Vector3d.Zero, 0.5, n), b = Box(new Vector3d(1, 1, 0), 0.5, n);
            if (turned)
                b = Rev(b);
            if (order == "box after box")
                return All(a, b);
            var r = new DMesh3(false, false, false, false);
            var at = new Dictionary<Vector3d, int>();
            for (int t = 0; t < a.MaxTriangleID; ++t)
                foreach (DMesh3 m in new[] { a, b }) {
                    var p = new Vector3d[3];
                    m.GetTriVertices(t, ref p[0], ref p[1], ref p[2]);
                    int[] v = p.Select(x => {
                        if (order == "in turn, joined" && at.TryGetValue(x, out int id)) return id;
                        return at[x] = r.AppendVertex(x);
                    }).ToArray();
                    if (r.AppendTriangle(v[0], v[1], v[2]) < 0)     // (a third one at the common edge)
                        r.AppendTriangle(r.AppendVertex(p[0]), r.AppendVertex(p[1]), r.AppendVertex(p[2]));
                }
            return r;
        }

        [Theory]
        [InlineData("box after box", MeshAutoRepair.RemoveModes.Interior)]
        [InlineData("box after box", MeshAutoRepair.RemoveModes.Occluded)]
        [InlineData("in turn, joined", MeshAutoRepair.RemoveModes.Interior)]
        [InlineData("in turn, joined", MeshAutoRepair.RemoveModes.Occluded)]
        [InlineData("in turn, loose", MeshAutoRepair.RemoveModes.Interior)]
        [InlineData("in turn, loose", MeshAutoRepair.RemoveModes.Occluded)]
        public void BoxesThatTouchAlongAnEdgeKeepAllTriangles(string order, MeshAutoRepair.RemoveModes mode)
        {
            foreach (int n in new[] { 2, 3, 4 })
                foreach (bool turned in new[] { false, true }) {
                    // (one of the boxes inside out: with loose triangles the cracks at the common edge are then closed between the two boxes, as without RemoveMode)
                    if (turned && order != "box after box")
                        continue;
                    DMesh3 given = TouchingBoxes(order, n, turned), first = null;
                    foreach (Similarity s in Similarity.All()) {
                        DMesh3 m = Invariance.Transformed(given, s);
                        Assert.True(new MeshAutoRepair(m) { RemoveMode = mode, PostRepairCleanup = true }.Apply(), s.Name + n);
                        // (they touch, so NotCleanReason calls them self-intersecting)
                        Assert.True(m.IsClosed(), order + n);
                        if (turned == false) {
                            // (nothing is inside, so the result is that without RemoveMode)
                            DMesh3 none = Invariance.Transformed(given, s);
                            Assert.True(new MeshAutoRepair(none) { PostRepairCleanup = true }.Apply(), s.Name + n);
                            Assert.True(none.IsSameMesh(m, true, Epsilon: 0), order + n + s.Name);
                        }
                        // (without RemoveMode too, a later step turns a box whose triangles are joined with those of the other one)
                        if (order != "in turn, joined")
                            Assert.InRange(Invariance.Volume(m) / Math.Pow(s.Scale, 3), 0.9999 * 2, 1.0001 * 2);
                        first = first ?? m;
                        if (s.IsExact)
                            Assert.True(first.IsSameMesh(Invariance.MappedBack(m, s), true, Epsilon: 0), s.Name);
                    }
                }
        }

        // Unit boxes on a grid, their triangles in random order and joined by position, as a weld of an STL file does it. At a common edge the file joins the first two triangles, which can be of
        // different boxes; where others are open there, that says nothing about which belong together
        [Theory]
        [InlineData(6)]
        [InlineData(15)]
        [InlineData(26)]
        [InlineData(60)]
        public void BoxesJoinedByPositionInRandomOrder_KeepTheirVolume(int seed)
        {
            var random = new Random(seed * 7919 + 13);
            int count = random.Next(2, 6), n = random.Next(2, 4);
            var cells = new List<Vector3i>();
            while (cells.Count < count) {
                var c = new Vector3i(random.Next(3), random.Next(3), random.Next(3));
                if (cells.Contains(c) == false) cells.Add(c);
            }
            bool rotated = random.Next(2) == 0;
            var turn = new Quaterniond(new Vector3d(1, 2, 3).Normalized, random.NextDouble() * 360);
            foreach (Vector3i _ in cells) random.Next(2);
            var triangles = new List<Vector3d[]>();
            foreach (Vector3i c in cells) {
                DMesh3 box = new GridBox3Generator { Box = new Box3d(new Vector3d(c.x, c.y, c.z), 0.5 * Vector3d.One), EdgeVertices = n }.Generate().MakeDMesh();
                new MergeCoincidentEdges(box).Apply();
                box = new DMesh3(new DMesh3(box, true), false, MeshComponents.None);
                foreach (Index3i t in box.Triangles()) triangles.Add(new Vector3d[] { box.GetVertex(t.a), box.GetVertex(t.b), box.GetVertex(t.c) });
            }
            var given = new DMesh3(false, false, false, false);
            var at = new Dictionary<Vector3d, int>();
            foreach (Vector3d[] t in triangles.OrderBy(_ => random.Next()).ToList()) {
                var v = new int[3];
                for (int k = 0; k < 3; ++k)
                    if (at.TryGetValue(t[k], out v[k]) == false) at[t[k]] = v[k] = given.AppendVertex(rotated ? turn * t[k] : t[k]);
                if (given.AppendTriangle(v[0], v[1], v[2]) < 0)
                    given.AppendTriangle(given.AppendVertex(given.GetVertex(v[0])), given.AppendVertex(given.GetVertex(v[1])), given.AppendVertex(given.GetVertex(v[2])));
            }
            foreach (MeshAutoRepair.RemoveModes mode in new[] { MeshAutoRepair.RemoveModes.Interior, MeshAutoRepair.RemoveModes.Occluded })
                foreach (Similarity s in Similarity.All()) {
                    DMesh3 m = Invariance.Transformed(given, s);
                    Assert.True(new MeshAutoRepair(m) { RemoveMode = mode }.Apply(), s.Name);
                    Assert.True(m.IsClosed(), s.Name);
                    Assert.InRange(Invariance.Volume(m) / Math.Pow(s.Scale, 3), 0.98 * count, 1.02 * count);
                }
        }

        // a third box in the corner between them has a face in common with each: those faces are inside
        // three or four small boxes and balls in a box, some of them overlapping and some inside out: whether a corner is inside is asked right beside it. (In front of the middle of the triangle
        // another body can lie, which made each of these files a wrong solid)
        [Theory]
        [InlineData(48)]
        [InlineData(500)]
        [InlineData(633)]
        [InlineData(723)]
        public void SmallBodiesThatOverlapInABox_OnlyTheBoxStays(int seed)
        {
            var r = new Random(seed);
            DMesh3 given = Box(Vector3d.Zero, 1, 2 + r.Next(3));
            int count = 3 + r.Next(2);
            bool someInsideOut = r.Next(2) == 0;
            for (int i = 0; i < count; ++i) {
                Vector3d c = new Vector3d(r.NextDouble() - .5, r.NextDouble() - .5, r.NextDouble() - .5) * .8;
                double half = .12 + .2 * r.NextDouble();
                DMesh3 body;
                if (r.Next(2) == 0)
                    body = Box(c, half, 2 + r.Next(2));
                else {
                    body = new DMesh3(new Sphere3Generator_NormalizedCube { Radius = half, EdgeVertices = 3 + r.Next(3) }.Generate().MakeDMesh(), false, MeshComponents.None);
                    MeshTransforms.Translate(body, c);
                }
                if (someInsideOut && r.Next(2) == 0)
                    body.ReverseOrientation();
                MeshEditor.Append(given, body);
            }
            VolumeStays(given, 8);
        }

        // boxes on a grid that may share faces, every triangle with corners of its own and every fifth turned: a wrongly turned triangle beside a corner takes a part off the winding number
        // there, so an outer face can come out a little above 0. (With a limit of 0.01 each of these files lost or gained volume)
        [Theory]
        [InlineData(71)]
        [InlineData(12)]
        [InlineData(53)]
        [InlineData(144)]
        public void LooseBoxesWithTurnedTriangles_KeepTheirVolume(int seed)
        {
            var r = new Random(seed);
            int count = 2 + r.Next(4), n = 2 + r.Next(2);
            var cells = new List<Vector3i>();
            while (cells.Count < count) {
                var c = new Vector3i(r.Next(3), r.Next(3), r.Next(3));
                if (cells.Contains(c) == false) cells.Add(c);
            }
            DMesh3 given = All(cells.Select(c => Box(new Vector3d(c.x, c.y, c.z), .5, n)).ToArray());
            foreach (int t in given.TriangleIndices().ToArray())
                if (r.Next(5) == 0) given.ReverseTriOrientation(t);
            VolumeStays(Loose(given), count);
        }

        static void VolumeStays(DMesh3 given, double volume)
        {
            DMesh3 first = null;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(given, s);
                Assert.True(new MeshAutoRepair(m) { RemoveMode = MeshAutoRepair.RemoveModes.Interior, PostRepairCleanup = true }.Apply(), s.Name);
                Assert.True(m.IsClosed(), s.Name);
                Assert.InRange(Invariance.Volume(m) / Math.Pow(s.Scale, 3), 0.999 * volume, 1.001 * volume);
                first = first ?? m;
                if (s.IsExact)
                    Assert.True(first.IsSameMesh(Invariance.MappedBack(m, s), true, Epsilon: 0), s.Name);
            }
        }

        [Fact]
        public void FacesBetweenBoxesGo()
        {
            foreach (MeshAutoRepair.RemoveModes mode in new[] { MeshAutoRepair.RemoveModes.Interior, MeshAutoRepair.RemoveModes.Occluded }) {
                DMesh3 m = All(Box(Vector3d.Zero, 0.5, 3), Box(new Vector3d(1, 0, 0), 0.5, 3), Box(new Vector3d(1, 1, 0), 0.5, 3));
                int n = m.TriangleCount;
                Assert.True(new MeshAutoRepair(m) { RemoveMode = mode, PostRepairCleanup = true }.Apply());
                Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
                Assert.Equal(n - 4 * 8, m.TriangleCount);       // (all of them, also those with every corner at the rim of the common face)
                Assert.Equal(3, Invariance.Volume(m), 9);
            }
        }

        // a triangle without area has no side in front: it stays where it is, on the outside
        [Fact]
        public void ATriangleWithoutAreaIsNotInside()
        {
            DMesh3 m = Box(Vector3d.Zero, 1, 3);
            int e = m.EdgeIndices().First();
            Index2i ends = m.GetEdgeV(e);
            Assert.Equal(MeshResult.Ok, m.SplitEdge(e, out DMesh3.EdgeSplitInfo split));
            m.SetVertex(split.vNew, m.GetVertex(ends.a));       // (two triangles with two corners at one place)
            Assert.Contains(m.TriangleIndices(), t => m.GetTriNormal(t).LengthSquared == 0);
            foreach (var mode in new[] { RemoveOccludedTriangles.CalculationMode.FastWindingNumber, RemoveOccludedTriangles.CalculationMode.SimpleOcclusionTest }) {
                var remove = new RemoveOccludedTriangles(m) { PerVertex = true, AskEachCorner = true, InsideMode = mode };
                Assert.True(remove.Apply());
                Assert.Empty(remove.RemovedT);
            }
        }

        // the wall of a hollow space: Interior keeps it, Occluded removes it, whichever way the whole faces
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AHollowSpaceIsKeptByInteriorOnly(bool insideOut)
        {
            DMesh3 body = Box(Vector3d.Zero, 1), wall = Box(Vector3d.Zero, 0.5), given = All(body, Rev(wall));
            if (insideOut)
                given = Rev(given);
            var interior = new DMesh3(given);
            Assert.True(new MeshAutoRepair(interior) { RemoveMode = MeshAutoRepair.RemoveModes.Interior, PostRepairCleanup = true }.Apply());
            Assert.Equal(given.TriangleCount, interior.TriangleCount);      // (MeshAutoRepair faces every component outward at its end, so not by the volume)
            var occluded = new DMesh3(given);
            Assert.True(new MeshAutoRepair(occluded) { RemoveMode = MeshAutoRepair.RemoveModes.Occluded, PostRepairCleanup = true }.Apply());
            Assert.Equal(8, Invariance.Volume(occluded), 9);
        }

        // A sheet of loose triangles with both sides stored: each side goes on as it is, no triangle is turned to the other side
        [Fact]
        public void ASheetStoredWithBothSidesKeepsThem()
        {
            DMesh3 sheet = new GriddedRectGenerator { EdgeVertices = 4 }.Generate().MakeDMesh(), given = Loose(All(sheet, Rev(sheet)));
            // (and with the triangles of both sides in random order)
            var r = new Random(5);
            IEnumerable<DMesh3> mixed = Enumerable.Range(0, 10).Select(k => {
                var m = new DMesh3(false, false, false, false);
                foreach (int t in given.TriangleIndices().OrderBy(t => r.Next()).ToArray()) {
                    Index3i tv = given.GetTriangle(t);
                    m.AppendTriangle(m.AppendVertex(given.GetVertex(tv.a)), m.AppendVertex(given.GetVertex(tv.b)), m.AppendVertex(given.GetVertex(tv.c)));
                }
                return m;
            });
            foreach (DMesh3 m in mixed.Concat(new[] { given, Loose(All(Rev(sheet), sheet)) }).ToArray()) {
                new MeshAutoRepair(m) { RemoveMode = MeshAutoRepair.RemoveModes.Interior }.Apply();
                // (one triangle each way at every place)
                Assert.Equal(given.TriangleCount, m.TriangleCount);
                foreach (IGrouping<Vector3d, int> place in m.TriangleIndices().GroupBy(t => new Vector3d(Math.Round(m.GetTriCentroid(t).x, 9), Math.Round(m.GetTriCentroid(t).y, 9), Math.Round(m.GetTriCentroid(t).z, 9))))
                    Assert.Equal(1, place.Count(t => m.GetTriNormal(t).Dot(sheet.GetTriNormal(0)) > 0.5));
            }
        }

        // Loose triangles that face different ways, some of them stored twice: nothing is joined at the sides of those, where three meet, and the ball still comes out whole
        [Fact]
        public void SomeTrianglesStoredTwice_TheBallComesOutWhole()
        {
            DMesh3 ball = Ball(1), given = new DMesh3(ball);
            foreach (int t in ball.TriangleIndices().Where(t => t % 20 == 3)) {
                Index3i tv = ball.GetTriangle(t);
                given.AppendTriangle(given.AppendVertex(ball.GetVertex(tv.a)), given.AppendVertex(ball.GetVertex(tv.c)), given.AppendVertex(ball.GetVertex(tv.b)));
            }
            DMesh3 m = Loose(Mixed(given));
            Assert.True(new MeshAutoRepair(m) { RemoveMode = MeshAutoRepair.RemoveModes.Interior, PostRepairCleanup = true }.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.Equal(Invariance.Volume(ball), Invariance.Volume(m), 3);
        }

        // triangle ids with gaps: the triangles that are inside are removed, not those with their place in the list
        // copies of some triangles of a box, the other way round: the winding number just in front of a copy is about a half
        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void CopiesTheOtherWayRoundGo(int seed)
        {
            DMesh3 box = Box(Vector3d.Zero, 1, 4), given = new DMesh3(box);
            var random = new Random(seed);
            foreach (int tid in box.TriangleIndices().Where(t => random.NextDouble() < 0.2)) {
                Index3i t = box.GetTriangle(tid);
                given.AppendTriangle(given.AppendVertex(box.GetVertex(t.a)), given.AppendVertex(box.GetVertex(t.c)), given.AppendVertex(box.GetVertex(t.b)));
            }
            Assert.True(given.TriangleCount > box.TriangleCount);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(given, s);
                Assert.True(new MeshAutoRepair(m) { RemoveMode = MeshAutoRepair.RemoveModes.Interior }.Apply(), s.Name);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
                Assert.Equal(box.TriangleCount, m.TriangleCount);
                Assert.InRange(Invariance.Volume(m) / Math.Pow(s.Scale, 3), 7.9999, 8.0001);
            }
        }

        [Fact]
        public void AMeshThatIsNotCompact()
        {
            DMesh3 ball = Ball(1), m = All(Ball(0.3), ball, Ball(0.4));
            foreach (int t in Enumerable.Range(0, ball.TriangleCount))      // (the first ball)
                m.RemoveTriangle(t);
            Assert.False(m.IsCompact);
            Assert.True(new MeshAutoRepair(m) { RemoveMode = MeshAutoRepair.RemoveModes.Interior }.Apply());
            Assert.Equal(ball.TriangleCount, m.TriangleCount);
            Assert.Equal(Invariance.Volume(ball), Invariance.Volume(m), 9);
        }

        [Fact]
        public void AVertexThatIsNotFiniteDoesNotThrow()
        {
            foreach (double bad in new[] { double.NaN, double.PositiveInfinity })
                foreach (var mode in new[] { MeshAutoRepair.RemoveModes.Interior, MeshAutoRepair.RemoveModes.Occluded }) {
                    DMesh3 m = All(Box(Vector3d.Zero, 1), Rev(Box(new Vector3d(3, 0, 0), 1)));
                    m.SetVertex(5, new Vector3d(bad, 0, 0));
                    new MeshAutoRepair(m) { RemoveMode = mode }.Apply();
                    // (the box that is inside out keeps its outer faces)
                    Assert.True(m.TriangleIndices().Count(t => m.GetTriCentroid(t).x > 1.5) >= 192);
                }
        }

        [Fact]
        public void RemoveOccluded_GivenTreeOfAnotherMesh_IsNotUsed()
        {
            DMesh3 first = Box(Vector3d.Zero, 5);
            var op = new RemoveOccludedTriangles(first, new DMeshAABBTree3(first, true));
            Assert.True(op.Apply());
            Assert.Empty(op.RemovedT);

            DMesh3 second = Box(Vector3d.Zero, 2);
            int count = second.TriangleCount;
            op.Mesh = second;
            op.RemoveFailed = true;     // left from an earlier call
            Assert.True(op.Apply());
            Assert.False(op.RemoveFailed);
            Assert.Empty(op.RemovedT);
            Assert.Equal(count, second.TriangleCount);
        }

        [Fact]
        public void RemoveOccluded_AppliedTwiceWithAGivenTree_KeepsTheOuterBox()
        {
            DMesh3 mesh = Box(Vector3d.Zero, 5);
            int outer = mesh.TriangleCount;
            MeshEditor.Append(mesh, Box(Vector3d.Zero, 1));
            var op = new RemoveOccludedTriangles(mesh, new DMeshAABBTree3(mesh, true));
            Assert.True(op.Apply());
            Assert.Equal(outer, mesh.TriangleCount);
            Assert.True(op.Apply());        // the tree is of the mesh before the first call
            Assert.Empty(op.RemovedT);
            Assert.Equal(outer, mesh.TriangleCount);
        }
    }
}
