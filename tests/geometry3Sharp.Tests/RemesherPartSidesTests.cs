using System;
using System.Linq;
using g3;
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

        static T Remesh<T>(T r, double edge, int passes, bool check = true) where T : Remesher
        {
            r.PreventSelfIntersections = true;
            r.PreventPartJumps = check;
            r.SetTargetEdgeLength(edge);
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
        [Fact]
        public void Similarities()
        {
            DMesh3 m = null;
            double edge = 0;
            for (int seed = 0; m == null; ++seed)
                m = RemesherPartJumpTests.ManyParts(seed, 30, out edge);
            string before = ReducerPartJumpTests.Sides(m), key = null;
            foreach (Similarity s in Similarity.All()) {
                var moved = new DMesh3(m);
                foreach (int v in moved.VertexIndices())
                    moved.SetVertex(v, s.Apply(m.GetVertex(v)));
                Remesher r = Remesh(new Remesher(moved), edge * s.Scale, 3);
                Assert.True(r.PartJumpsRefused > 0, s.Name);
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
            Remesher one = Remesh(new Remesher(new DMesh3(m)), 0.21759669480146066, 5), two = Remesh(new Remesher(new DMesh3(m)), 0.21759669480146066, 5);
            Assert.True(one.PartJumpsRefused > 0);
            Assert.Equal(Key(one.Mesh), Key(two.Mesh));
        }
    }
}
