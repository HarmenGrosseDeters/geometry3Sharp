using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The last attempt of a refused MeshRobustRepair (#1786): each small opening of the file as given is closed by a fan of triangles, and the exact resolve of that is the result if it passes every check
    /// </summary>
    public class MeshRobustRepairClosedRimsTests
    {
        static DMesh3 Grid(Vector3d center, double half, int edge)
        {
            DMesh3 m = new GridBox3Generator { Box = new Box3d(center, half * Vector3d.One), EdgeVertices = edge, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0)
                m.ReverseOrientation();
            return m;
        }
        static DMesh3 Reversed(DMesh3 m) { m = new DMesh3(m); m.ReverseOrientation(); return m; }
        static DMesh3 Without(DMesh3 m, Func<int, bool> gone)
        {
            m = new DMesh3(m);
            foreach (int t in m.TriangleIndices().Where(gone).ToList())
                m.RemoveTriangle(t);
            return new DMesh3(m, true);
        }
        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                MeshEditor.Append(m, p);
            return m;
        }
        static void Same(DMesh3 a, DMesh3 b) => Assert.Equal("", Invariance.Difference(a, b));

        static readonly Vector3d Middle = new Vector3d(0.1, 0.2, 0), Beside = new Vector3d(3, 0, 0);
        // a box of side 2 that lacks three triangles, and the wall of a hollow space of side 0.2 in it that lacks a fifth of its triangles: the repair closes both and drops the hollow space
        static DMesh3 Body() => Without(Grid(Vector3d.Zero, 1, 6), t => t == 3 || t == 40 || t == 90);
        static DMesh3 Wall() => Without(Reversed(Grid(Middle, 0.1, 4)), t => 7 * t % 10 < 2);
        static DMesh3 Scene(string kind)
        {
            DMesh3 m = Join(Body(), Wall());
            if (kind == "inside out") return Reversed(m);
            if (kind == "a body beside it") return Join(m, Without(Grid(Beside, 0.1, 4), t => t == 7));
            return m;
        }
        static MeshRobustRepair Repair(DMesh3 input, bool step = true) => new MeshRobustRepair(new DMesh3(input)) { NoClosedRimsForTests = step == false };

        [Theory]
        [InlineData("as it is", 7.992, 0, 0.002)] [InlineData("inside out", 7.992, 0, 0.002)] [InlineData("a body beside it", 8, 1, 0.002)]
        public void AHollowSpaceWithOpenings_IsKept(string kind, double volume, int more, double tolerance)
        {
            DMesh3 input = Scene(kind);
            MeshRobustRepair off = Repair(input, false), r = Repair(input);
            Assert.False(off.Apply());
            Assert.Contains("a hollow space of the input is filled", off.ResultReason);
            Assert.False(off.UsedClosedRims);

            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", r.ResultReason);
            Assert.True(r.UsedClosedRims);
            MeshRobustRepair.with_closed_rims(Scene("as it is"), 1, out int rims);
            Assert.True(rims > 3);
            Assert.Equal(rims + more, r.OpenRimsClosed);
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, r.ResultPath);
            Assert.False(r.UsedSolidify || r.UsedAlphaWrap);
            Assert.Equal(MeshRobustRepair.Losses.None, r.ResultLosses);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            // (a fan over an edge or a corner of a box cuts it off a little)
            Assert.Equal(volume, Invariance.Volume(r.Mesh), tolerance);
            var tree = new DMeshAABBTree3(r.Mesh, true);
            Assert.Equal(0, tree.WindingNumber(Middle), 1e-6);
            Assert.Equal(1, tree.WindingNumber(new Vector3d(-0.5, -0.5, 0.5)), 1e-6);
            if (more > 0)
                Assert.Equal(1, tree.WindingNumber(Beside), 1e-6);
        }

        // a body that runs the other way and overlaps one of the others, or reaches into its hollow space: 1 - 1 = 0 in the overlap, which must not come out empty without a mark. "on one grid": the
        // surfaces cross along common edges only, or lie on each other, so that loose triangles don't tell which body they belong to
        [Theory]
        [InlineData("outside", false)] [InlineData("into its hollow space", false)] [InlineData("on one grid", false)] [InlineData("on one grid", true)] [InlineData("with common sides", false)] [InlineData("with common sides", true)]
        public void ABodyTheOtherWayRoundAcrossAnother_DoesNotRunOneWay(string kind, bool loose)
        {
            var far = new Vector3d(8, 0, 0);
            DMesh3 other = Grid(far + new Vector3d(0.6, 0.5, 0.4), 0.7, 4);
            if (kind == "into its hollow space") other = Join(Grid(far + new Vector3d(0.4, 0.05, 0.03), 0.45, 4), Grid(far, 0.5, 4));
            if (kind == "on one grid") other = Grid(far + new Vector3d(0.5, 0.5, 0.5), 1, 5);
            if (kind == "with common sides") other = Grid(far + new Vector3d(0.5, 0, 0), 1, 5);
            DMesh3 same = Join(Scene("as it is"), Without(Grid(far, 1, 5), t => t == 3)), input = Join(same, Reversed(other));
            if (loose)
                input = Loose(input);
            var r = new MeshRobustRepair(new DMesh3());
            DMesh3 closed = MeshRobustRepair.with_closed_rims(input, 0.15, out _), solid = r.resolved_clean(closed);
            // (the resolve alone would pass, with the overlap empty)
            Assert.NotNull(solid);
            Vector3d overlap = far + (kind == "into its hollow space" ? new Vector3d(0.7, 0.05, 0.03) : new Vector3d(0.3, 0.2, 0.1));
            Assert.Equal(0, new DMeshAABBTree3(solid, true).WindingNumber(overlap), 1e-6);
            Assert.False(MeshRobustRepair.runs_one_way(closed, Invariance.Volume(solid)));
            closed = MeshRobustRepair.with_closed_rims(same, 0.15, out _);
            Assert.True(MeshRobustRepair.runs_one_way(closed, Invariance.Volume(r.resolved_clean(closed))));
        }

        // the whole repair refuses it: a small body inside out beside the others, which the stages before lose
        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void ABodyTheOtherWayRound_StaysRefused(bool turned)
        {
            DMesh3 body = Without(Grid(Beside, 0.1, 4), t => t == 7), input = Join(Scene("as it is"), turned ? Reversed(body) : body);
            MeshRobustRepair off = Repair(input, false), r = Repair(input);
            Assert.False(off.Apply());
            Assert.Equal(turned == false, r.Apply());
            Assert.Equal(turned == false, r.UsedClosedRims);
            if (turned) {
                Same(off.Mesh, r.Mesh);
                Assert.Equal(off.ResultReason, r.ResultReason);
                Assert.Equal(0, r.OpenRimsClosed);
            }
        }

        // the refusal names lost parts (torn bodies within a box, all of loose triangles); the answer has none
        [Fact]
        public void AnAnswer_NamesNoLostParts()
        {
            var rnd = new Random(1);
            DMesh3 Torn(DMesh3 m, double gone, double turned)
            {
                var kept = new DMesh3();
                foreach (int t in m.TriangleIndices()) {
                    if (rnd.NextDouble() < gone)
                        continue;
                    int b = rnd.NextDouble() < turned ? 2 : 1;
                    kept.AppendTriangle(kept.AppendVertex(m.GetTriVertex(t, 0)), kept.AppendVertex(m.GetTriVertex(t, b)), kept.AppendVertex(m.GetTriVertex(t, 3 - b)));
                }
                return kept;
            }
            int box = rnd.Next(2, 4), ball = rnd.Next(2, 5);
            var c = new Vector3d(0, -0.3, 0);
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 0.25, EdgeVertices = ball }.Generate().MakeDMesh();
            if (Invariance.Volume(sphere) < 0)
                sphere.ReverseOrientation();
            MeshTransforms.Translate(sphere, c);
            DMesh3 input = Join(Torn(sphere, 0.3, 0), Torn(Grid(Vector3d.Zero, 1, box), 0.03, 0), Torn(Grid(c, 0.25, 2), 0.1, 0.1));
            MeshRobustRepair off = Repair(input, false), r = Repair(input);
            Assert.False(off.Apply());
            Assert.NotEmpty(off.LostParts);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.True(r.UsedClosedRims);
            Assert.Empty(r.LostParts);
            Assert.False(r.LostPartsSearched);
            Assert.Equal(8, Invariance.Volume(r.Mesh), 0.03);
        }

        // where the winding number has both signs, in more than a millionth of the solid
        [Theory]
        [InlineData("a box", true)] [InlineData("a hollow space", true)] [InlineData("a hollow space of two bodies", true)] [InlineData("two bodies", true)]
        [InlineData("a body inside out beside it", false)] [InlineData("a body inside out across it", false)] [InlineData("too small", true)] [InlineData("small", false)] [InlineData("one part that turns over", false)]
        public void WhetherAMeshRunsOneWay(string kind, bool oneWay)
        {
            DMesh3 box = Grid(Vector3d.Zero, 1, 4), m = box;
            if (kind == "a hollow space") m = Join(box, Reversed(Grid(Vector3d.Zero, 0.5, 4)));
            if (kind == "a hollow space of two bodies") m = Join(box, Grid(new Vector3d(1.5, 0, 0), 1, 4), Reversed(Grid(new Vector3d(0.75, 0.1, 0.1), 0.7, 4)));
            if (kind == "two bodies") m = Join(box, Grid(new Vector3d(0.5, 0.4, 0.3), 1, 4));
            if (kind == "a body inside out beside it") m = Join(box, Reversed(Grid(Beside, 0.5, 4)));
            if (kind == "a body inside out across it") m = Join(box, Reversed(Grid(Vector3d.One, 0.5, 4)));
            // (the solid is given as 8: the limit is a cube of side 0.02)
            if (kind == "too small") m = Join(box, Reversed(Grid(Beside, 0.0099, 2)));
            if (kind == "small") m = Join(box, Reversed(Grid(Beside, 0.0101, 2)));
            if (kind == "one part that turns over") {
                // (drawn together to a line in its middle, x = 0, and turned over beyond it)
                m = new DMesh3(box);
                foreach (int v in m.VertexIndices().ToList()) {
                    Vector3d p = m.GetVertex(v);
                    m.SetVertex(v, new Vector3d(p.x, p.x * p.y, p.z));
                }
            }
            Assert.Equal(oneWay, MeshRobustRepair.runs_one_way(m, 8));
            Assert.Equal(oneWay, MeshRobustRepair.runs_one_way(Reversed(m), 8));
            Assert.Equal(oneWay, MeshRobustRepair.runs_one_way(Loose(m), 8));
        }

        static DMesh3 Loose(DMesh3 m)
        {
            var loose = new DMesh3();
            foreach (int t in m.TriangleIndices())
                loose.AppendTriangle(loose.AppendVertex(m.GetTriVertex(t, 0)), loose.AppendVertex(m.GetTriVertex(t, 1)), loose.AppendVertex(m.GetTriVertex(t, 2)));
            return loose;
        }

        // what the fans would have to make up is not made up: a box whose whole side is missing stays refused, with the same mesh and fields as without the attempt
        [Fact]
        public void ALargeOpening_StaysRefused()
        {
            DMesh3 input = Join(Without(Grid(Vector3d.Zero, 1, 6), t => t < 50), Wall());
            MeshRobustRepair off = Repair(input, false), r = Repair(input);
            Assert.False(off.Apply());
            Assert.False(r.Apply());
            Same(off.Mesh, r.Mesh);
            Assert.Equal(off.ResultReason, r.ResultReason);
            Assert.Equal(off.ResultPath, r.ResultPath);
            Assert.False(r.UsedClosedRims);
            Assert.Equal(0, r.OpenRimsClosed);
        }

        // the last checks are those of every result: a loose sheet that is more than a hundredth of the surface is not dropped without a word
        [Fact]
        public void AResultThatLosesSurface_IsNotTaken()
        {
            // (its legs: 0.7, 1.02 % of the surface)
            MeshRobustRepair r = Repair(WithSheet(0.7)), off = Repair(WithSheet(0.7), false), small = Repair(WithSheet(0.65));
            Assert.True(small.Apply(), small.ResultReason);
            Assert.True(small.UsedClosedRims);
            Assert.False(off.Apply());
            Assert.False(r.Apply());
            Same(off.Mesh, r.Mesh);
            Assert.Equal(off.ResultReason, r.ResultReason);
            Assert.Equal(off.LostParts.Count, r.LostParts.Count);
            Assert.Equal(off.UsedExactResolve, r.UsedExactResolve);
            Assert.False(r.UsedClosedRims);
        }

        // an open part is lost in it (the last checks), though it is far less than a hundredth of the surface
        [Fact]
        public void AResultThatLosesASmallOpenPart_IsNotTaken()
        {
            DMesh3 side = Without(Grid(new Vector3d(6, 0, 0), 0.1, 6), t => t >= 50), input = Join(Scene("as it is"), side);
            MeshRobustRepair off = Repair(input, false), r = Repair(input);
            Assert.False(off.Apply());
            Assert.False(r.Apply());
            Same(off.Mesh, r.Mesh);
            Assert.Equal(off.ResultReason, r.ResultReason);
            Assert.False(r.UsedClosedRims);
        }

        // a flat sheet with a fan in its plane is a solid thinner than the rounding, which must not pass as kept: 1.4 % of the surface
        [Fact]
        public void AFlatSheet_IsNoSolid_InEveryFrame()
        {
            DMesh3 input = Join(Scene("as it is"), Without(Grid(new Vector3d(6, 0, 0), 0.3, 6), t => t >= 50));
            foreach (Similarity s in Similarity.All()) {
                MeshRobustRepair r = Repair(Invariance.Transformed(input, s));
                Assert.False(r.Apply(), s.ToString());
                Assert.False(r.UsedClosedRims, s.ToString());
            }
        }

        // the rounding of the resolve leaves crossings, which a second one takes away
        [Fact]
        public void CrossingsThatTheRoundingLeaves_AreResolvedToo()
        {
            int more = 0;
            for (int seed = 0; seed < 20; ++seed) {
                var rnd = new Random(seed);
                var input = new DMesh3();
                for (int k = 0; k < 3; ++k) {
                    DMesh3 m = Without(Grid(Vector3d.Zero, 0.3, 4), t => 7 * t % 10 < 2);
                    MeshTransforms.Rotate(m, Vector3d.Zero, new Quaterniond(new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble() + 0.1).Normalized, 360 * rnd.NextDouble()));
                    MeshTransforms.Translate(m, 3 + 0.3 * rnd.NextDouble(), 0.2 * rnd.NextDouble(), 0.2 * rnd.NextDouble());
                    input = Join(input, m);
                }
                var r = new MeshRobustRepair(new DMesh3());
                input = MeshRobustRepair.with_closed_rims(input, 1, out _);
                DMesh3 solid = r.resolved_clean(input);
                Assert.Equal("", solid == null ? "refused" : MeshRobustRepair.NotCleanReason(solid));
                r.ExactResolveRounds = 1;
                if (r.resolved_clean(input) == null)
                    ++more;
            }
            Assert.True(more > 0);
        }

        static DMesh3 WithSheet(double legs)
        {
            var sheet = new DMesh3();
            sheet.AppendTriangle(sheet.AppendVertex(new Vector3d(0, 0, 1.5)), sheet.AppendVertex(new Vector3d(legs, 0, 1.5)), sheet.AppendVertex(new Vector3d(0, legs, 1.5)));
            return Join(Scene("as it is"), sheet);
        }

        [Theory]
        [InlineData("no exact resolve")] [InlineData("no check for crossings")] [InlineData("no completion")] [InlineData("own repair")]
        public void WhereItsStagesAreOff_ItIsNotMade(string kind)
        {
            MeshRobustRepair r = Repair(Scene("as it is"));
            if (kind == "no exact resolve") r.ExactResolve = false;
            if (kind == "no check for crossings") r.CheckSelfIntersections = false;
            if (kind == "no completion") r.NoCompletion = true;
            if (kind == "own repair") {
                // (whose result is refused, with no stage after it)
                r.RepairF = m => Grid(Vector3d.Zero, 0.5, 2);
                r.SolidifyResolution = 0;
                r.AlphaWrapFallback = false;
            }
            Assert.False(r.Apply() && kind == "own repair");
            Assert.False(r.UsedClosedRims);
            Assert.Equal(0, r.OpenRimsClosed);
        }

        [Fact]
        public void EveryScale_GivesTheSame()
        {
            DMesh3 input = Scene("a body beside it");
            MeshRobustRepair b = Repair(input);
            Assert.True(b.Apply());
            foreach (Similarity s in Similarity.All()) {
                MeshRobustRepair r = Repair(Invariance.Transformed(input, s));
                Assert.True(r.Apply(), s + " " + r.ResultReason);
                Assert.True(r.UsedClosedRims, s.ToString());
                Assert.Equal(b.OpenRimsClosed, r.OpenRimsClosed);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
                Assert.Equal(1, Invariance.Volume(r.Mesh) / (Invariance.Volume(b.Mesh) * Math.Pow(s.Scale, 3)), 1e-6);
                if (s == Similarity.Pow2Small || s == Similarity.Pow2Large)
                    Same(b.Mesh, Invariance.MappedBack(r.Mesh, s));
            }
        }

        [Fact]
        public void OneInstanceTwice_AndTwoRuns_GiveTheSame()
        {
            DMesh3 input = Scene("a body beside it");
            MeshRobustRepair r = Repair(input), other = Repair(input);
            Assert.True(r.Apply());
            Assert.True(other.Apply());
            Same(r.Mesh, other.Mesh);
            DMesh3 first = r.Mesh;
            r.Mesh = new DMesh3(input);
            Assert.True(r.Apply());
            Same(first, r.Mesh);
            Assert.True(r.UsedClosedRims);
            // and nothing of it is left for an input that needs no such step
            r.Mesh = Grid(Vector3d.Zero, 1, 3);
            Assert.True(r.Apply());
            Assert.False(r.UsedClosedRims);
            Assert.Equal(0, r.OpenRimsClosed);
        }

        [Fact]
        public void ACancelAtAnyQuestion_IsFalse_WithTheRefusedMesh()
        {
            DMesh3 input = Scene("as it is");
            int before = 0, all = 0;
            MeshRobustRepair off = Repair(input, false), r = Repair(input);
            off.CancelF = () => { Interlocked.Increment(ref before); return false; };
            r.CancelF = () => { Interlocked.Increment(ref all); return false; };
            Assert.False(off.Apply());
            Assert.True(r.Apply());
            Assert.True(all > before + 3);
            for (int k = before; k < all; k += Math.Max(1, (all - before) / 12)) {
                int left = k;
                MeshRobustRepair c = Repair(input);
                c.CancelF = () => Interlocked.Decrement(ref left) < 0;
                Assert.False(c.Apply(), k + " of " + all);
                Same(off.Mesh, c.Mesh);
                Assert.False(c.UsedClosedRims);
            }
        }

        // ---- with_closed_rims

        [Fact]
        public void EveryOpeningIsClosed_AndCounted()
        {
            // two openings of one triangle each that share a corner are one rim; one more far from them
            DMesh3 box = Grid(Vector3d.Zero, 1, 6);
            int v = box.VertexIndices().First(k => box.GetVtxTriangleCount(k) == 6), other = box.TriangleIndices().First(t => box.GetTriCentroid(t).z > 0.9 != box.GetVertex(v).z > 0.9);
            List<int> around = MeshTriangles(box, v);
            int first = around[0], opposite = around.First(t => SharedVertices(box, t, first) == 1);
            DMesh3 open = Without(box, t => t == first || t == opposite || t == other);
            Assert.False(ExactMeshBoolean.IsWindingClosed(open));
            DMesh3 closed = MeshRobustRepair.with_closed_rims(open, 0.15, out int rims);
            Assert.Equal(2, rims);
            Assert.True(ExactMeshBoolean.IsWindingClosed(closed));
            // a fan has a triangle for each edge of the rim
            Assert.Equal(open.TriangleCount + 9, closed.TriangleCount);
            Assert.Equal(8, Invariance.Volume(closed), 1e-12);
            // loose triangles are read by their positions
            var soup = new DMesh3();
            foreach (int t in open.TriangleIndices())
                soup.AppendTriangle(soup.AppendVertex(open.GetTriVertex(t, 0)), soup.AppendVertex(open.GetTriVertex(t, 1)), soup.AppendVertex(open.GetTriVertex(t, 2)));
            closed = MeshRobustRepair.with_closed_rims(soup, 0.15, out rims);
            Assert.Equal(2, rims);
            Assert.True(ExactMeshBoolean.IsWindingClosed(closed));
            Assert.Equal(8, Invariance.Volume(closed), 1e-12);
        }
        static List<int> MeshTriangles(DMesh3 m, int v) { var ids = new List<int>(); m.GetVtxTriangles(v, ids, false); return ids; }
        static int SharedVertices(DMesh3 m, int s, int t) { Index3i a = m.GetTriangle(s), b = m.GetTriangle(t); return new[] { a.a, a.b, a.c }.Intersect(new[] { b.a, b.b, b.c }).Count(); }

        [Fact]
        public void AClosedMesh_StaysAsItIs()
        {
            DMesh3 box = Grid(Vector3d.Zero, 1, 4);
            Same(box, MeshRobustRepair.with_closed_rims(box, 0, out int rims));
            Assert.Equal(0, rims);
        }

        // the limit is a share of the surface: a box without one side needs a fan of a fifth of it
        [Fact]
        public void FansAboveTheLimit_AreNotMade()
        {
            DMesh3 open = Without(Grid(Vector3d.Zero, 1, 6), t => t < 50);
            Assert.Null(MeshRobustRepair.with_closed_rims(open, 0.1999, out _));
            Assert.NotNull(MeshRobustRepair.with_closed_rims(open, 0.2001, out int rims));
            Assert.Equal(1, rims);
        }

        // a triangle turned round has a fan twice over its three edges, and both count for the limit
        [Fact]
        public void AFanTwiceOver_CountsTwice()
        {
            DMesh3 box = Grid(Vector3d.Zero, 1, 4);
            box.ReverseTriOrientation(5);
            double share = 2 * box.GetTriArea(5) / 24;
            Assert.Null(MeshRobustRepair.with_closed_rims(box, 0.999 * share, out _));
            Assert.NotNull(MeshRobustRepair.with_closed_rims(box, 1.001 * share, out _));
        }

        // a triangle stored twice, or turned round, leaves edges that run twice as often one way: they get as many triangles
        [Fact]
        public void EdgesOutOfBalanceTwice_AreClosedToo()
        {
            DMesh3 box = Grid(Vector3d.Zero, 1, 4);
            box.ReverseTriOrientation(5);
            var soup = new DMesh3();
            foreach (int t in box.TriangleIndices())
                soup.AppendTriangle(soup.AppendVertex(box.GetTriVertex(t, 0)), soup.AppendVertex(box.GetTriVertex(t, 1)), soup.AppendVertex(box.GetTriVertex(t, 2)));
            DMesh3 closed = MeshRobustRepair.with_closed_rims(soup, 0.15, out int rims);
            Assert.Equal(1, rims);
            Assert.Equal(soup.TriangleCount + 6, closed.TriangleCount);
            Assert.True(ExactMeshBoolean.IsWindingClosed(closed));
        }
    }
}
