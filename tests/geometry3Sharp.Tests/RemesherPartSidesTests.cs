using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // the check behind issue 3708 (PartSides in Remesher): the parts it keeps, what it changes and what it does not
    public class RemesherPartSidesTests
    {
        class Watched : Remesher
        {
            public int Checks;
            public string Difference = "";
            int changes;
            public Watched(DMesh3 m) : base(m) { }
            void changed()
            {
                if (Difference != "" || ++changes % (Checks < 40 ? 3 : 60) != 0)
                    return;
                Checks++;
                Difference = PartProbeDifference();
            }
            protected override void OnEdgeCollapse(int edgeID, int va, int vb, DMesh3.EdgeCollapseInfo info) => changed();
            protected override void OnEdgeSplit(int edgeID, int va, int vb, DMesh3.EdgeSplitInfo info) => changed();
        }

        static T Remesh<T>(T r, double edge, int passes, bool check = true, bool project = true) where T : Remesher
        {
            r.PreventSelfIntersections = true;
            r.PreventPartJumps = check;
            r.SetTargetEdgeLength(edge);
            if (project)
                r.SetProjectionTarget(MeshProjectionTarget.Auto(new DMesh3(r.Mesh)));
            for (int pass = 0; pass < passes; ++pass)
                r.BasicRemeshPass();
            return r;
        }

        static string Key(DMesh3 m)
        {
            return string.Join(" ", m.VertexIndices().Select(v => v + ":" + m.GetVertex(v).ToString("R"))) + "|" + string.Join(" ", m.TriangleIndices().Select(t => t + ":" + m.GetTriangle(t)));
        }

        // splits (which use freed triangle ids again), collapses and flips: with few parts and with the grid of many
        [Theory]
        [InlineData(10)]
        [InlineData(60)]
        public void PartsFollowTheMesh(int parts)
        {
            for (int seed = 0; seed < 4; ++seed) {
                DMesh3 m = RemesherPartJumpTests.ManyParts(seed, parts, out double edge);
                if (m == null)
                    continue;
                foreach (double target in new[] { edge, 0.4 * edge, 0.25 * edge }) {
                    var r = Remesh(new Watched(new DMesh3(m)), target, 3);
                    Assert.Equal("", r.Difference);
                    Assert.True(r.Checks > 10);
                }
            }
        }

        // without a refusal every result is that of before, bit for bit; many are refused in the hard scenes, and those were wrong
        [Fact]
        public void NothingElseChanges()
        {
            int same = 0, wrongBefore = 0;
            for (int seed = 0; seed < 28; ++seed) {
                DMesh3 m = RemesherPartJumpTests.ManyParts(seed, seed % 2 == 0 ? 1 : 30, out double edge);
                if (m == null)
                    continue;
                DMesh3 old = new DMesh3(m), now = new DMesh3(m);
                Assert.Equal(0, Remesh(new Remesher(old), edge, 3, false).PartJumpsRefused);
                Remesher r = Remesh(new Remesher(now), edge, 3);
                if (r.PartJumpsRefused == 0) {
                    same++;
                    Assert.Equal(Key(old), Key(now));
                }
                if (ReducerPartJumpTests.Sides(old) != ReducerPartJumpTests.Sides(m)) {
                    wrongBefore++;
                    Assert.True(r.PartJumpsRefused > 0);
                }
                Assert.Equal(ReducerPartJumpTests.Sides(m), ReducerPartJumpTests.Sides(now));
            }
            Assert.True(same > 5 && wrongBefore > 5, same + " the same, " + wrongBefore + " wrong before");
        }

        // a flip jumps over a part exactly if that lies in the tetrahedron between the old and the new pair of triangles
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void FlipJumps_FindsThePartInTheTetrahedron(bool turned)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(-1, 0, 0)), b = m.AppendVertex(new Vector3d(1, 0, 0)), c = m.AppendVertex(new Vector3d(0, -1, -0.5)), d = m.AppendVertex(new Vector3d(0, 1, -0.5));
            int low = m.AppendVertex(new Vector3d(0, 0, -3));
            m.AppendTriangle(a, c, b); m.AppendTriangle(a, b, d);
            m.AppendTriangle(c, a, low); m.AppendTriangle(b, c, low); m.AppendTriangle(d, b, low); m.AppendTriangle(a, d, low);
            if (turned)
                m.ReverseOrientation();
            var random = new Random(3);
            int inside = 0, outside = 0;
            for (int i = 0; i < 800; ++i) {
                var p = new Vector3d(2 * random.NextDouble() - 1, 2 * random.NextDouble() - 1, -0.5 * random.NextDouble());
                // (the tetrahedron has the edge ab at z = 0 and cd at z = -0.5; its section at p.z is a rectangle)
                double nearness = Math.Max(Math.Abs(p.x) - (1 + 2 * p.z), Math.Abs(p.y) + 2 * p.z);
                if (Math.Abs(nearness) < 0.02 || p.z > -0.02 || p.z < -0.48)
                    continue;
                bool expected = nearness < 0;
                inside += expected ? 1 : 0; outside += expected ? 0 : 1;
                PartSides parts = PartSides.Of(ReducerPartJumpTests.Joined(new DMesh3(m), ReducerPartJumpTests.Octahedron(p, 0.005, false)));
                Assert.Equal(expected, parts.FlipJumps(a, b, c, d));
                Assert.Equal(expected, parts.FlipJumps(b, a, c, d));
                Assert.Equal(expected, parts.FlipJumps(a, b, d, c));
            }
            Assert.True(inside > 50 && outside > 50);
        }

        // a triangle id that a collapse in one part frees and a split in another part takes
        [Fact]
        public void IdsUsedAgain_BelongToTheNewPart()
        {
            DMesh3 m = ReducerPartJumpTests.Sphere(6);
            int body = m.MaxVertexID, first = m.MaxTriangleID;
            ReducerPartJumpTests.Joined(m, ReducerPartJumpTests.Sphere(4, p => new Vector3d(5, 0, 0) + p));
            PartSides parts = PartSides.Of(m);
            int edge = m.EdgeIndices().First(e => m.GetEdgeV(e).a >= body);
            Index2i ends = m.GetEdgeV(edge), sides = m.GetEdgeT(edge);
            Assert.Equal(MeshResult.Ok, m.CollapseEdge(ends.a, ends.b, out _));
            parts.AfterCollapse(ends.a, sides.a, sides.b);
            Assert.Equal("", parts.Difference());
            Assert.Equal(MeshResult.Ok, m.SplitEdge(m.EdgeIndices().First(e => m.GetEdgeV(e).b < body), out DMesh3.EdgeSplitInfo split));
            Assert.Contains(m.VtxTrianglesItr(split.vNew), t => t >= first);
            parts.AfterChangeAround(split.vNew);
            Assert.Equal("", parts.Difference());
        }

        // flips alone: they change the first vertex of a probe
        [Fact]
        public void PartsFollowFlips()
        {
            int flips = 0;
            for (int seed = 0; seed < 10; ++seed) {
                DMesh3 m = RemesherPartJumpTests.ManyParts(seed, 40, out double edge);
                if (m == null)
                    continue;
                string before = Key(m);
                var r = new Remesher(m) { EnableCollapses = false, EnableSplits = false, EnableSmoothing = false, PreventSelfIntersections = true };
                r.SetTargetEdgeLength(edge);
                r.BasicRemeshPass();
                Assert.Equal("", r.PartProbeDifference());
                flips += Key(m) == before ? 0 : 1;
            }
            Assert.True(flips > 5);
        }

        // the similarity harness; the scales by a power of two give the same bits
        [Theory]
        [InlineData(false)]
        [InlineData(true)]      // (larger parts, which the smoothing would pass)
        public void Similarities(bool larger)
        {
            DMesh3 m = null;
            double edge = 0;
            for (int seed = 0; m == null; ++seed) {
                m = larger ? RemesherPartJumpTests.LargerParts(seed, out edge) : RemesherPartJumpTests.ManyParts(seed, 30, out edge);
                if (m != null && larger && Remesh(new Remesher(new DMesh3(m)) { SmoothSpeedT = 0.5 }, edge, 3, true, false).PartMovesReverted == 0)
                    m = null;
            }
            string before = ReducerPartJumpTests.Sides(m), key = null;
            foreach (Similarity s in Similarity.All()) {
                var moved = new DMesh3(m);
                foreach (int v in moved.VertexIndices())
                    moved.SetVertex(v, s.Apply(m.GetVertex(v)));
                Remesher r = Remesh(new Remesher(moved) { SmoothSpeedT = larger ? 0.5 : 0.1 }, edge * s.Scale, 3, true, larger == false);
                Assert.True((larger ? r.PartMovesReverted : r.PartJumpsRefused) > 0, s.Name);
                Assert.True(before == ReducerPartJumpTests.Sides(moved), s.Name);
                if (s.Name == "identity")
                    key = Key(moved);
                else if (s.Rotation.EpsilonEqual(Matrix3d.Identity, 0) && s.Translation == Vector3d.Zero && Math.Log(s.Scale, 2) % 1 == 0) {
                    foreach (int v in moved.VertexIndices())
                        moved.SetVertex(v, moved.GetVertex(v) / s.Scale);
                    Assert.True(key == Key(moved), s.Name);
                }
            }
        }

        // a checked pass compares the parts at its end and does not refuse single operations; repeated runs give the same
        [Fact]
        public void CheckedPasses_AndRepeatedRuns()
        {
            DMesh3 m = RemesherPartJumpTests.Scene();
            var watched = new Remesher(new DMesh3(m)) { CheckedPasses = true };
            Assert.Equal(0, Remesh(watched, 0.21759669480146066, 5).PartJumpsRefused);
            Assert.Equal(ReducerPartJumpTests.Sides(m), ReducerPartJumpTests.Sides(watched.Mesh));
            // (whether a collapse comes near a part depends on the edge length: the first one that has a refusal)
            double edge = 0.21759669480146066;
            Remesher one = Remesh(new Remesher(new DMesh3(m)), edge, 5);
            for (int k = 0; k < 20 && one.PartJumpsRefused == 0; ++k)
                one = Remesh(new Remesher(new DMesh3(m)), edge *= 1.01, 5);
            Remesher two = Remesh(new Remesher(new DMesh3(m)), edge, 5);
            Assert.True(one.PartJumpsRefused > 0);
            Assert.Equal(Key(one.Mesh), Key(two.Mesh));
        }

        // with smoothing, serial and parallel: what is taken back, and what is left as it was
        [Fact]
        public void Smoothing_TakesBackOnlyWhatPassesAPart()
        {
            int same = 0, wrongBefore = 0, reverted = 0;
            for (int seed = 0; seed < 90; ++seed) {
                DMesh3 m = RemesherPartJumpTests.ManyParts(seed, seed % 2 == 0 ? 1 : 80, out double edge, 4);
                if (m == null)
                    continue;
                DMesh3 Smoothed(bool check, out Remesher r)
                {
                    r = new Remesher(new DMesh3(m)) { PreventSelfIntersections = true, PreventPartJumps = check, SmoothSpeedT = 0.5, EnableParallelSmooth = seed % 4 < 2 };
                    r.SetTargetEdgeLength(edge);
                    for (int pass = 0; pass < 2; ++pass)
                        r.BasicRemeshPass();
                    return r.Mesh;
                }
                DMesh3 old = Smoothed(false, out _), now = Smoothed(true, out Remesher checkedOne);
                reverted += checkedOne.PartMovesReverted > 0 ? 1 : 0;
                if (checkedOne.PartMovesReverted + checkedOne.PartJumpsRefused == 0) {
                    same++;
                    Assert.Equal(Key(old), Key(now));
                }
                if (ReducerPartJumpTests.Sides(old) != ReducerPartJumpTests.Sides(m)) {
                    wrongBefore++;
                    Assert.True(checkedOne.PartMovesReverted + checkedOne.PartJumpsRefused > 0);
                }
                Assert.Equal(ReducerPartJumpTests.Sides(m), ReducerPartJumpTests.Sides(now));
                Assert.Equal("", checkedOne.PartProbeDifference());
                Assert.Empty(MeshRepairMetrics.SelfIntersectionPairs(now));
                if (checkedOne.PartMovesReverted > 0)
                    Assert.Equal(Key(now), Key(Smoothed(true, out _)));
            }
            Assert.True(same > 5 && wrongBefore > 3 && reverted > 2, same + " the same, " + wrongBefore + " wrong before, " + reverted + " with moves taken back");
        }

        // the prisms of all triangles together: the winding number of the new surface minus that of the old one, also for points on edges and corners
        // (whole numbers), where both have to be read as beside them
        [Fact]
        public void Prisms_SumUpToTheChangeOfTheWindingNumber()
        {
            var random = new Random(11);
            int changed = 0;
            for (int i = 0; i < 60; ++i) {
                DMesh3 old = ReducerPartJumpTests.Sphere(3 + i % 3, p => Whole(4 * p)), now = new DMesh3(old);
                foreach (int v in now.VertexIndices())
                    if (random.Next(3) > 0)
                        now.SetVertex(v, old.GetVertex(v) + new Vector3d(random.Next(-2, 3), random.Next(-2, 3), random.Next(-2, 3)));
                Vector3d[] before = old.VertexIndices().Select(v => old.GetVertex(v)).ToArray();
                for (int k = 0; k < 40; ++k) {
                    var q = new Vector3d(random.Next(-5, 6), random.Next(-5, 6), random.Next(-5, 6));
                    int sum = 0, expected = 0;
                    foreach (int t in now.TriangleIndices()) {
                        sum += PartSides.PrismWinding(now.GetTriangle(t), before, now, ref q);
                        expected += Crossing(now, t, q) - Crossing(old, t, q);
                    }
                    Assert.Equal(expected, sum);
                    changed += sum != 0 ? 1 : 0;
                }
            }
            Assert.True(changed > 100, changed + " changed");
        }

        // the way of a point through a surface against the winding numbers at both ends
        [Fact]
        public void Segments_CountTheWayThroughTheSurface()
        {
            var random = new Random(12);
            DMesh3 m = RemesherPartJumpTests.Body(8);
            int through = 0;
            for (int i = 0; i < 2000; ++i) {
                Vector3d Point() => new Vector3d(2.6 * random.NextDouble() - 1.3, 2.6 * random.NextDouble() - 1.3, 2.6 * random.NextDouble() - 1.3);
                Vector3d q0 = Point(), q1 = Point();
                int sum = 0, expected = 0;
                foreach (int t in m.TriangleIndices()) {
                    sum += PartSides.SegmentCrossing(m.GetTriVertex(t, 0), m.GetTriVertex(t, 1), m.GetTriVertex(t, 2), ref q0, ref q1, out bool sure);
                    Assert.True(sure);
                    expected += Crossing(m, t, q1) - Crossing(m, t, q0);
                }
                Assert.Equal(expected, sum);
                through += sum != 0 ? 1 : 0;
            }
            Assert.True(through > 300);
            // through an edge, through a corner, in the plane: not decided here; beside it: no crossing
            Vector3d a = Vector3d.Zero, b = new Vector3d(4, 0, 0), c = new Vector3d(0, 4, 0);
            foreach (var (from, to, sure) in new[] { (new Vector3d(2, 0, -1), new Vector3d(2, 0, 1), false), (new Vector3d(0, 0, -1), new Vector3d(0, 0, 1), false), (new Vector3d(1, 1, 0), new Vector3d(1, 1, 1), false),
                                                     (new Vector3d(3, 3, -1), new Vector3d(3, 3, 1), true) }) {
                Vector3d q0 = from, q1 = to;
                Assert.Equal(0, PartSides.SegmentCrossing(a, b, c, ref q0, ref q1, out bool decided));
                Assert.Equal(sure, decided);
            }
        }

        // a cube and a small part that move by hand: the cube over the part, the part out of the cube (through a face, and exactly through the diagonal of one), both together
        [Theory]
        [InlineData(3, 0, 0.3, 1)]          // the wall moves past the part
        [InlineData(0, 3, 0.3, 1)]          // the part goes through the wall
        [InlineData(0, 3, 0, 1)]            // ... through the diagonal of its two triangles
        [InlineData(3, 3, 0.3, 0)]          // both move alike
        [InlineData(0.5, 0.5, 0, 0)]        // too short
        public void FindPassed_ByHand(double wall, double part, double off, int expected)
        {
            foreach (int axis in new[] { 0, 1, 2 }) {
                DMesh3 m = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, 2 * Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh();
                int cube = m.MaxVertexID;
                Vector3d center = Vector3d.Zero;
                center[axis] = 1; center[(axis + 1) % 3] = off;
                ReducerPartJumpTests.Joined(m, ReducerPartJumpTests.Octahedron(center, 0.125, true));
                Vector3d[] before = m.VertexIndices().Select(v => m.GetVertex(v)).ToArray();
                foreach (int v in m.VertexIndices()) {
                    Vector3d p = m.GetVertex(v);
                    if (v >= cube) p[axis] += part;
                    else if (p[axis] > 0) p[axis] += (part > 0 ? 1 : -1) * wall;
                    m.SetVertex(v, p);
                }
                var grid = new TriangleHashGrid(m.CachedBounds.Min, 1);
                foreach (int t in m.TriangleIndices())
                    grid.Insert(t, m.GetTriBounds(t));
                var back = new System.Collections.Generic.HashSet<int>();
                int found = PartSides.Of(m).FindPassed(before, v => m.GetVertex(v) != before[v], 3 * Vector3d.One, grid, v => back.Add(v));
                Assert.Equal(expected, found);
                Assert.Equal(expected > 0, back.Count > 0);
                Assert.All(back, v => Assert.Equal(wall == 0, v >= cube));
            }
        }

        // a part and walls that move by hand along an axis; longest is exactly the longest move, and only along the axis
        [Theory]
        [InlineData(3.75, -3, false, 1)]        // the wall at 1 and the part move towards and past each other, both by the longest move
        [InlineData(2, 0, true, 1)]             // both walls of a thin shell move past the part: +1 and -1, but it is in the hollow then
        [InlineData(5, 0, true, 0)]             // beyond both
        public void FindPassed_ByHand_LongestMoveAndShell(double start, double move, bool shell, int expected)
        {
            foreach (int axis in new[] { 0, 1, 2 }) {
                DMesh3 m = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, 2 * Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh();
                if (shell) {
                    DMesh3 inner = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, 1.75 * Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh();
                    inner.ReverseOrientation();
                    ReducerPartJumpTests.Joined(m, inner);
                }
                int walls = m.MaxVertexID;
                Vector3d center = Vector3d.Zero, longest = Vector3d.Zero;
                center[axis] = start; center[(axis + 1) % 3] = 0.3; longest[axis] = 3;
                ReducerPartJumpTests.Joined(m, ReducerPartJumpTests.Octahedron(center, 0.125, false));
                Vector3d[] before = m.VertexIndices().Select(v => m.GetVertex(v)).ToArray();
                foreach (int v in m.VertexIndices()) {
                    Vector3d p = m.GetVertex(v);
                    if (v >= walls) p[axis] += move;
                    else if (p[axis] > 0) p[axis] += 3;
                    m.SetVertex(v, p);
                }
                var grid = new TriangleHashGrid(m.CachedBounds.Min, 1);
                foreach (int t in m.TriangleIndices())
                    grid.Insert(t, m.GetTriBounds(t));
                Assert.Equal(expected, PartSides.Of(m).FindPassed(before, v => m.GetVertex(v) != before[v], longest, grid, v => { }));
            }
        }

        // the wall at 1 moves to 4, over a small tetrahedron whose first triangle has the corners at the heights h0, h1, h2 (they are exact)
        [Theory]
        [InlineData(1.5, 1.5, 1.5, 1)]
        [InlineData(1, 1.5, 1.5, 1)]            // one corner touches the wall: the others decide
        [InlineData(1.5, 1, 1.5, 1)]
        [InlineData(1, 1, 1, 0)]                // it lies on the wall: no telling
        [InlineData(0.75, 1.5, 1.5, 0)]         // it crosses the wall: not judged
        [InlineData(1.5, 1.5, 0.75, 0)]
        public void FindPassed_TouchingAndCrossingParts(double h0, double h1, double h2, int expected)
        {
            foreach (int axis in new[] { 0, 1, 2 })
                foreach (int side in new[] { 1, -1 }) {
                    DMesh3 m = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh();
                    int cube = m.MaxVertexID;
                    Vector3d Corner(double h, double x, double y)
                    {
                        Vector3d p = Vector3d.Zero;
                        p[axis] = side * h; p[(axis + 1) % 3] = 0.25 + x; p[(axis + 2) % 3] = -0.25 + y;
                        return p;
                    }
                    foreach (Vector3d p in new[] { Corner(h0, 0, 0), Corner(h1, 0.125, 0), Corner(h2, 0, 0.125), Corner(2, 0.03125, 0.03125) })
                        m.AppendVertex(p);
                    foreach (var t in new[] { new Index3i(0, 1, 2), new Index3i(0, 2, 3), new Index3i(0, 3, 1), new Index3i(1, 3, 2) })
                        m.AppendTriangle(cube + t.a, cube + t.b, cube + t.c);
                    Vector3d[] before = m.VertexIndices().Select(v => m.GetVertex(v)).ToArray();
                    foreach (int v in m.VertexIndices()) {
                        Vector3d p = m.GetVertex(v);
                        if (v < cube && side * p[axis] > 0)
                            p[axis] = side * 4;
                        m.SetVertex(v, p);
                    }
                    var grid = new TriangleHashGrid(m.CachedBounds.Min, 1);
                    foreach (int t in m.TriangleIndices())
                        grid.Insert(t, m.GetTriBounds(t));
                    // (the first part is the cube: seen from it the tetrahedron stands still beside its corners)
                    Assert.Equal(expected, PartSides.Of(m).FindPassed(before, v => m.GetVertex(v) != before[v], 3 * Vector3d.One, grid, v => { }));
                }
        }

        static Vector3d Whole(Vector3d p) => new Vector3d(Math.Round(p.x), Math.Round(p.y), Math.Round(p.z));

        static int Crossing(DMesh3 m, int t, Vector3d q)
        {
            Vector3d a = m.GetTriVertex(t, 0), b = m.GetTriVertex(t, 1), c = m.GetTriVertex(t, 2);
            return ShellNesting.RayCrossing(ref a, ref b, ref c, ref q);
        }
    }
}
