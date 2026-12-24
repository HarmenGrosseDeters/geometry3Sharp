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
        static DMesh3 Crossing(Vector3d center) => Reversed(Without(Grid(center, 0.3, 4), t => 7 * t % 10 < 2));
        static DMesh3 Scene(string kind)
        {
            DMesh3 m = Join(Body(), Wall());
            if (kind == "inside out") return Reversed(m);
            DMesh3 body = Reversed(Without(Grid(Beside, 0.1, 4), t => t == 7));
            if (kind == "a body inside out") return Join(m, body);
            if (kind == "two that cross") return Join(m, Crossing(Beside), Crossing(Beside + new Vector3d(0.3, 0.09, 0)));
            return m;
        }
        static MeshRobustRepair Repair(DMesh3 input, bool step = true) => new MeshRobustRepair(new DMesh3(input)) { NoClosedRimsForTests = step == false };

        [Theory]
        [InlineData("as it is", 7.992, 0, 0.002)] [InlineData("inside out", 7.992, 0, 0.002)] [InlineData("a body inside out", 8, 1, 0.002)] [InlineData("two that cross", 8.3322, 10, 0.035)]
        public void AHollowSpaceWithOpenings_IsKept(string kind, double volume, int more, double tolerance)
        {
            DMesh3 input = Scene(kind);
            MeshRobustRepair off = Repair(input, false), r = Repair(input);
            Assert.False(off.Apply());
            Assert.Contains(kind == "two that cross" ? "an open part of the input is lost" : "a hollow space of the input is filled", off.ResultReason);
            Assert.False(off.UsedClosedRims);

            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", r.ResultReason);
            Assert.True(r.UsedClosedRims);
            Assert.Empty(r.LostParts);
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

        // a body stored inside out that overlaps one the right way round, and one that reaches into its hollow space: 1 - 1 = 0 in the overlap, which must not come out empty without a mark. The two
        // boxes also share a corner in one case, which does not make them one part
        [Theory]
        [InlineData("outside")] [InlineData("a shared corner")] [InlineData("into its hollow space")]
        public void ABodyInsideOutAcrossAnother_LeavesNoEmptyOverlap(string kind)
        {
            var far = new Vector3d(8, 0, 0);
            DMesh3 other = Grid(far + new Vector3d(0.6, 0.5, 0.4), 0.7, 4);
            Vector3d overlap = far + new Vector3d(0.5, 0.4, 0.3);
            if (kind == "a shared corner") {
                // (from the corner of the other box straight through it)
                other = Grid(Vector3d.Zero, 0.5, 4);
                var turn = new Quaterniond(new Vector3d(1, -1, 0).Normalized, 20);
                Vector3d corner = far + Vector3d.One;
                foreach (int v in other.VertexIndices().ToList()) {
                    Vector3d p = other.GetVertex(v);
                    other.SetVertex(v, p == new Vector3d(0.5, 0.5, 0.5) ? corner : corner + turn * (1.7 * (p - new Vector3d(0.5, 0.5, 0.5))));
                }
                overlap = corner + turn * new Vector3d(-0.6, -0.6, -0.6);
            }
            if (kind == "into its hollow space") {
                other = Join(Grid(far + new Vector3d(0.4, 0.05, 0.03), 0.45, 4), Grid(far, 0.5, 4));
                overlap = far + new Vector3d(0.7, 0.05, 0.03);
            }
            DMesh3 input = Join(Crossing(Beside), Crossing(Beside + new Vector3d(0.3, 0.09, 0)), Without(Grid(far, 1, 6), t => t == 3), Reversed(other));
            MeshRobustRepair off = Repair(input, false), r = Repair(input);
            Assert.False(off.Apply());
            Assert.True(r.Apply() == false || new DMeshAABBTree3(r.Mesh, true).WindingNumber(overlap) > 0.5, "the overlap is empty, losses: " + r.ResultLosses);
        }

        // the volume that cancels, against its exact value: of one box that reaches into another, of small ones only together, of the turned half of a part that crosses itself, and of a body that reaches
        // into a hollow space (whose wall then crosses something, and counts too)
        [Theory]
        [InlineData("one", 0.3 * 0.4 * 0.4)] [InlineData("many", 27 * 0.05 * 0.1 * 0.1)] [InlineData("half of one part", 0.25)] [InlineData("into a hollow space", 0.1 * 0.4 * 0.4 + 1 - 0.3 * 0.4 * 0.4)]
        [InlineData("the right way round", 0)] [InlineData("within", 0)] [InlineData("both inside out", 0)]
        public void TheCanceledVolume_IsMeasured(string kind, double volume)
        {
            DMesh3 at(double x, double half, double y = 0, double z = 0) => Reversed(Grid(new Vector3d(x, y, z), half, 4));
            DMesh3 box = Grid(Vector3d.Zero, 1, 4), m = Join(box, at(0, 0.2));
            if (kind == "one") m = Join(box, at(0.9, 0.2, 0.1, 0.1), at(0, 0.2));
            if (kind == "many") {
                m = box;
                for (int k = 0; k < 27; ++k)
                    m = Join(m, at(1, 0.05, -0.8 + 0.2 * (k % 9) + 0.01, -0.6 + 0.4 * (k / 9) + 0.01));
            }
            if (kind == "half of one part") {
                // (a box drawn together to a line in its middle and turned over beyond it: a wedge that runs outward for x > 0 and inward for x < 0. The other box covers it from x = -1 to -0.5 and y from 0)
                DMesh3 fold = new DMesh3(box);
                foreach (int v in fold.VertexIndices().ToList()) {
                    Vector3d p = fold.GetVertex(v);
                    fold.SetVertex(v, new Vector3d(p.x, p.x * p.y, p.z / 3));
                }
                m = Join(fold, Grid(new Vector3d(-1.5, 1, 0), 1, 4));
            }
            if (kind == "into a hollow space") m = Join(box, at(0, 0.5), at(0.4, 0.2, 0.1, 0.1));
            if (kind == "the right way round") m = Join(box, Reversed(at(0.9, 0.2)));
            if (kind == "both inside out") m = Reversed(Join(box, Reversed(at(0.9, 0.2))));
            var r = new MeshRobustRepair(m);
            // (the smallest parts count in full, up to a tenth)
            Assert.False(r.cancels_more_than(m, volume * 1.11 + 1e-12), "less");
            Assert.True(volume == 0 || r.cancels_more_than(m, volume * 0.999), "more");
        }

        // parts are told apart by their edges in balance: two boxes that share a corner or an edge are two, one stored as loose triangles is one
        [Theory]
        [InlineData(1, 1, 1)] [InlineData(1, 1, 0)] [InlineData(3, 0, 0)]
        public void PartsThatOnlyTouch_AreApart(int x, int y, int z)
        {
            DMesh3 a = Grid(Vector3d.Zero, 0.5, 3), b = Reversed(Grid(new Vector3d(x, y, z), 0.5, 3)), soup = new DMesh3();
            foreach (DMesh3 m in new[] { a, b })
                foreach (int t in m.TriangleIndices())
                    soup.AppendTriangle(soup.AppendVertex(m.GetTriVertex(t, 0)), soup.AppendVertex(m.GetTriVertex(t, 1)), soup.AppendVertex(m.GetTriVertex(t, 2)));
            int[] part = MeshRobustRepair.parts_by_position(soup);
            Assert.Single(part.Take(a.TriangleCount).Distinct());
            Assert.Single(part.Skip(a.TriangleCount).Distinct());
            Assert.NotEqual(part[0], part[a.TriangleCount]);
        }

        // pieces that are in balance at an edge of more than two triangles only together are one part: a turned triangle and the two fans over its edges, which have four each
        [Fact]
        public void AFanOfManyTriangles_IsOnePart()
        {
            DMesh3 box = Grid(Vector3d.Zero, 1, 4);
            box.ReverseTriOrientation(5);
            DMesh3 closed = MeshRobustRepair.with_closed_rims(box, 0.15, out _);
            Assert.Single(MeshRobustRepair.parts_by_position(closed).Distinct());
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
            // (its side: 0.6)
            MeshRobustRepair r = Repair(WithSheet(0.6)), off = Repair(WithSheet(0.6), false), small = Repair(WithSheet(0.3));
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
            foreach (int seed in new[] { 10, 12 }) {
                var rnd = new Random(seed);
                DMesh3 input = Scene("as it is");
                for (int k = 0; k < 3; ++k) {
                    DMesh3 m = Without(Grid(Vector3d.Zero, 0.3, 4), t => 7 * t % 10 < 2);
                    MeshTransforms.Rotate(m, Vector3d.Zero, new Quaterniond(new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble() + 0.1).Normalized, 360 * rnd.NextDouble()));
                    MeshTransforms.Translate(m, 3 + 0.3 * rnd.NextDouble(), 0.2 * rnd.NextDouble(), 0.2 * rnd.NextDouble());
                    input = Join(input, Reversed(m));
                }
                MeshRobustRepair r = Repair(input);
                Assert.True(r.Apply(), r.ResultReason);
                Assert.True(r.UsedClosedRims);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
                Assert.InRange(Invariance.Volume(r.Mesh), 8.2, 8.5);
            }
        }

        static DMesh3 WithSheet(double side)
        {
            var sheet = new DMesh3();
            for (int k = 0; k < 4; ++k)
                sheet.AppendVertex(new Vector3d(side * (2 + (k & 1)), 1.5 + side * (k >> 1), 0));
            sheet.AppendTriangle(0, 1, 3);
            sheet.AppendTriangle(0, 3, 2);
            return Join(Scene("as it is"), Crossing(Beside), sheet);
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
            DMesh3 input = Scene("a body inside out");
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
            DMesh3 input = Scene("a body inside out");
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
