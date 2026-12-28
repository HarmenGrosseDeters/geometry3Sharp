using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshRobustRepair.KeepExactOnLoss (#3248): an exact result that was refused only for its volume takes the place of the result of the solidify or the wrap, if it lacks less of the input.
    /// Damaged shapes with a known solid, so the results are judged by that solid and not by a measure of the repair
    /// </summary>
    public class MeshRobustRepairKeepExactTests
    {
        static DMesh3 Box(Vector3d center, double half, int n = 2)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(center, half * Vector3d.One), EdgeVertices = n + 1, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0) m.ReverseOrientation();
            return m;
        }
        // m without the share of its triangles that rnd takes
        static DMesh3 Torn(DMesh3 m, double share, int seed)
        {
            return Torn(m, share, new Random(seed));
        }
        static DMesh3 Torn(DMesh3 m, double share, Random rnd)
        {
            var torn = new DMesh3(m);
            foreach (int t in m.TriangleIndices().ToArray())
                if (rnd.NextDouble() < share) torn.RemoveTriangle(t);
            return new DMesh3(torn, true);
        }
        static DMesh3 Joined(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts) MeshEditor.Append(m, p);
            return m;
        }
        static MeshRobustRepair Repair(DMesh3 input, bool keep = true, double maxLost = 0.1)
        {
            // (a coarser wrap in place of a filled space takes a tenth of the time)
            var r = new MeshRobustRepair(new DMesh3(input)) { KeepExactOnLoss = keep, SolidifyResolution = 48, WrapRelativeAlpha = 20, SurfaceWrapAlpha = 0.01, SurfaceWrapOffset = 0.003, MaxLostSurfaceShare = maxLost };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            return r;
        }
        // the share of points in the box of both that lie in one of the solids and not in the other, of those in either
        static double Wrong(DMesh3 result, Func<Vector3d, bool> solid, DMesh3 bounds)
        {
            Func<Vector3d, bool> inside = MeshRepairMetrics.SolidInside(result);
            AxisAlignedBox3d box = bounds.CachedBounds;
            box.Contain(result.CachedBounds);
            var rnd = new Random(5);
            int wrong = 0, any = 0;
            for (int i = 0; i < 20000; ++i) {
                Vector3d p = box.Min + new Vector3d(rnd.NextDouble() * box.Width, rnd.NextDouble() * box.Height, rnd.NextDouble() * box.Depth);
                bool a = inside(p), b = solid(p);
                if (a != b) ++wrong;
                if (a || b) ++any;
            }
            return wrong / (double)any;
        }

        static string Bits(DMesh3 m)
        {
            var b = new System.Text.StringBuilder();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                b.Append(BitConverter.DoubleToInt64Bits(p.x)).Append(' ').Append(BitConverter.DoubleToInt64Bits(p.y)).Append(' ').Append(BitConverter.DoubleToInt64Bits(p.z)).Append('\n');
            }
            foreach (int t in m.TriangleIndices()) b.Append(m.GetTriangle(t)).Append('\n');
            return b.ToString();
        }

        // a cube without 30 % of its triangles: every corner is still there, so the cube is known
        [Theory]
        [InlineData(2, 3)]
        [InlineData(2, 5)]
        [InlineData(3, 3)]
        [InlineData(4, 1)]
        public void TornCube_IsTheCube_InsteadOfTheGridsResult(int n, int seed)
        {
            DMesh3 cube = Box(Vector3d.Zero, 1, n), torn = Torn(cube, 0.3, seed);
            MeshRobustRepair off = Repair(torn, false), on = Repair(torn);
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, off.ResultPath);
            Assert.False(off.ExactKeptOnLoss);
            Assert.True(Invariance.Volume(off.Mesh) < 7.6);
            Assert.True(on.ExactKeptOnLoss);
            Assert.False(on.UsedSolidify || on.UsedAlphaWrap);
            Assert.NotEqual(MeshRobustRepair.ResultPaths.Solidify, on.ResultPath);
            Assert.Equal(8, Invariance.Volume(on.Mesh), 6);
            Assert.Equal(0, on.LostSurfaceShare, 6);
            // (12 triangles, 8 of them left: inside of so open a cube the winding number says nothing, and the grid's result is empty there)
            Assert.Equal(n == 2 && seed == 5 ? MeshRobustRepair.Losses.OpenSpaceFilled : MeshRobustRepair.Losses.None, on.ResultLosses);
        }

        // off by default: the result of the solidify stays, bit for bit, where the option would replace it
        [Fact]
        public void Default_IsOff()
        {
            DMesh3 torn = Torn(Box(Vector3d.Zero, 1, 3), 0.3, 3);
            var r = new MeshRobustRepair(new DMesh3(torn)) { SolidifyResolution = 48, WrapRelativeAlpha = 20 };
            Assert.False(r.KeepExactOnLoss);
            Assert.True(r.Apply());
            Assert.False(r.ExactKeptOnLoss);
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, r.ResultPath);
            Assert.Equal(Bits(Repair(torn, false).Mesh), Bits(r.Mesh));
            Assert.True(Repair(torn).ExactKeptOnLoss);
        }

        // where the step before the grid closes the input, the option asks nothing
        [Fact]
        public void ClosedCube_IsTheSameWithTheOptionOff()
        {
            DMesh3 cube = Box(Vector3d.Zero, 1);
            MeshRobustRepair off = Repair(cube, false), on = Repair(cube);
            Assert.False(on.ExactKeptOnLoss);
            Assert.Equal(Bits(off.Mesh), Bits(on.Mesh));
        }

        [Fact]
        public void Frames_GiveTheSameCube()
        {
            DMesh3 torn = Torn(Box(new Vector3d(0.3, -0.2, 0.1), 1), 0.3, 3);
            string bits = Bits(Repair(torn).Mesh);
            foreach (Similarity sim in Similarity.All()) {
                var moved = new DMesh3(torn);
                foreach (int v in moved.VertexIndices()) moved.SetVertex(v, sim.Apply(moved.GetVertex(v)));
                MeshRobustRepair r = Repair(moved);
                Assert.True(r.ExactKeptOnLoss, sim.Name);
                foreach (int v in r.Mesh.VertexIndices()) r.Mesh.SetVertex(v, sim.Inverse(r.Mesh.GetVertex(v)));
                Assert.Equal(8, Invariance.Volume(r.Mesh), 4);
                if (sim.IsExact)
                    Assert.Equal(bits, Bits(r.Mesh));
            }
        }

        [Fact]
        public void Reused_AndRepeated_GiveTheSame()
        {
            DMesh3 torn = Torn(Box(Vector3d.Zero, 1), 0.3, 3), closed = Box(Vector3d.Zero, 1);
            MeshRobustRepair r = Repair(torn);
            string first = Bits(r.Mesh);
            r.Mesh = new DMesh3(closed);
            Assert.True(r.Apply());
            Assert.False(r.ExactKeptOnLoss);
            r.Mesh = new DMesh3(torn);
            Assert.True(r.Apply());
            Assert.True(r.ExactKeptOnLoss);
            Assert.Equal(first, Bits(r.Mesh));
            for (int i = 0; i < 2; ++i)
                Assert.Equal(first, Bits(Repair(torn).Mesh));
        }

        // Up to three boxes and balls, some with a hollow space, with missing, doubled and turned triangles. The solid is known.
        // Every seed here is one that got worse, or stayed at the grid's result, without one of the conditions
        [Theory]
        [InlineData(352, 0.99)]     // hollow spaces whose wall has holes: filled without the condition on the walls inside
        [InlineData(342, 0.97)]
        [InlineData(223, 0.93)]
        [InlineData(33, 0.94)]
        [InlineData(225, 0.94)]
        [InlineData(54, 0.96)]      // the exact result fills a hollow space, and would be refused for it at the end
        [InlineData(204, 0.99)]
        [InlineData(201, 0.98)]     // only the second reading keeps an exact result
        [InlineData(140, 0.99)]     // the second reading's result passed every check, the kept one of the first did not
        [InlineData(209, 0.88)]
        [InlineData(425, 0.99)]
        [InlineData(101, 0.995)]    // better than the grid's result (0.988)
        [InlineData(168, 0.999)]    // the same (0.995)
        [InlineData(48, 0.94)]      // (the grid's result has 0.959: large holes, closed another way than the shape had it)
        [InlineData(330, 0.995)]    // inside out as a whole
        [InlineData(495, 0.995)]
        [InlineData(126, 0.84)]     // a part that is inside out, with holes: not taken for a hollow space
        [InlineData(435, 0.80)]
        [InlineData(124, 0.99)]     // the first reading keeps an exact result, and the second one's is that of the grid: better than what the kept one replaced, but worse than it
        [InlineData(172, 0.80)]     // (0.84 with the kept one: 5.2 % of its solid lies where the input decides nothing, the limit is 5 %)
        [InlineData(319, 0.96)]     // the exact result has more surface that is not the input's than the grid's result, and would be the worse one (0.91, 0.93)
        [InlineData(77, 0.96)]
        [InlineData(384, 0.6)]      // the exact result lacks nine tenths of what the grid's lacks, and is worse (0.35): at most half as much is taken
        public void DamagedShape_IsAsGoodAsWithoutTheOption(int seed, double minIoU)
        {
            List<(DMesh3 outer, DMesh3 hollow)> shapes;
            DMesh3 input = DamagedShapes(seed, out shapes);
            MeshRobustRepair r = Repair(input, true, seed == 384 ? 1 : 0.1);     // (both results lack more than a tenth of that shape's surface: refused by default)
            var solids = shapes.Select(p => (MeshRepairMetrics.SolidInside(p.outer), p.hollow == null ? null : MeshRepairMetrics.SolidInside(p.hollow))).ToList();
            double wrong = Wrong(r.Mesh, p => solids.Exists(z => z.Item1(p) && (z.Item2 == null || z.Item2(p) == false)), Joined(shapes.Select(p => p.outer).ToArray()));
            Assert.True(1 - wrong >= minIoU, $"{1 - wrong:F4} {r.ResultPath}");
        }

        // the grid's result lacks a part, which the exact result would hide: not kept. The part is put back (without that step the repair is refused)
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void DamagedShape_WhoseGridResultLacksAPart(bool completed)
        {
            var r = new MeshRobustRepair(DamagedShapes(291, out _)) { KeepExactOnLoss = true, SolidifyResolution = 48, WrapRelativeAlpha = 20, NoCompletion = completed == false };
            Assert.Equal(completed, r.Apply());
            Assert.Equal(completed, r.LostPartsPutBack > 0);
            Assert.False(r.ExactKeptOnLoss);
        }
        // the result of the grid is refused, and the exact one closes more than it does (an overlap of 0.4 with the solid)
        [Theory]
        [InlineData(25)]
        public void DamagedShape_ThatStaysRefused(int seed)
        {
            DMesh3 input = DamagedShapes(seed, out _);
            var r = new MeshRobustRepair(new DMesh3(input)) { KeepExactOnLoss = true, SolidifyResolution = 48, WrapRelativeAlpha = 20 };
            Assert.False(r.Apply());
            Assert.NotEqual("", r.ResultReason);
            Assert.False(r.ExactKeptOnLoss);
        }

        // a box without 35 % of its triangles around a hollow space, of the share inner of its size, whose wall lacks 30 % of its triangles and has 30 % of them twice. The winding number in the hollow space is about -0.4: neither
        // empty nor solid
        static DMesh3 HollowBox(int seed, double inner, int n, double size = 1)
        {
            var rnd = new Random(seed);
            DMesh3 m = Torn(Box(Vector3d.Zero, size, n), 0.35, rnd), wall = Box(Vector3d.Zero, inner * size, n);
            wall.ReverseOrientation();
            foreach (int t in wall.TriangleIndices())
                if (rnd.NextDouble() >= 0.3) AppendTriangle(m, wall, t);
            foreach (int t in wall.TriangleIndices())
                if (rnd.NextDouble() < 0.3) AppendTriangle(m, wall, t);
            return m;
        }
        static void AppendTriangle(DMesh3 to, DMesh3 m, int t)
        {
            to.AppendTriangle(to.AppendVertex(m.GetTriVertex(t, 0)), to.AppendVertex(m.GetTriVertex(t, 1)), to.AppendVertex(m.GetTriVertex(t, 2)));
        }

        // without the question for empty space (FillsEmpty) the exact result fills the hollow space, without a mark
        [Theory]
        [InlineData(1, 3)]
        [InlineData(30, 4)]
        [InlineData(13, 3)]
        public void HollowBox_WhoseWallHasHoles_StaysHollow(int seed, int n)
        {
            MeshRobustRepair r = RepairAt32(HollowBox(seed, 0.8, n));
            Assert.False(MeshRepairMetrics.SolidInside(r.Mesh)(Vector3d.Zero));
            Assert.True(Invariance.Volume(r.Mesh) < 8 * (1 - 0.8 * 0.8 * 0.8) + 0.2, Invariance.Volume(r.Mesh).ToString());
        }
        // ... beside a cube so large that the hollow space is less than 1 % of the whole
        [Theory]
        [InlineData(1, 3, 0.35, 0.8)]
        [InlineData(4, 2, 0.5, 0.6)]
        [InlineData(5, 3, 0.35, 0.6)]
        [InlineData(16, 2, 0.35, 0.8)]     // (-0.55 in the hollow space)
        public void SmallHollowBox_BesideALargeCube_StaysHollow(int seed, int n, double size, double inner)
        {
            MeshRobustRepair r = RepairAt32(Joined(HollowBox(seed, inner, n, size), Torn(Box(new Vector3d(2.7, 0, 0), 2), 0.15, 1)), 64);
            Assert.False(MeshRepairMetrics.SolidInside(r.Mesh)(Vector3d.Zero));
        }
        // a hollow box and a larger box that is inside out over its corner, both with holes: the exact result of the first reading fills the hollow space (winding number -0.3 to -0.5, but the file runs inward as a
        // whole), and the good grid result of the second reading lacks hardly more surface. It was filled, without a mark
        [Theory]
        [InlineData(1, 0.35, 0.04)]
        [InlineData(8, 0.35, 0.05)]
        [InlineData(10, 0.35, 0.05)]     // (the second reading lacks 1.2 % of the surface, the kept one 0.9 %)
        [InlineData(33, 0.35, 0.06)]
        // most of the wall stored twice, or all of it: -0.6 to -1 in the hollow space, as in a part that is inside out
        [InlineData(11, 0.7, 0.02)]
        [InlineData(40, 0.7, 0.05)]
        [InlineData(62, 0.7, 0.04)]
        [InlineData(5, 1, 0.02)]
        [InlineData(14, 1, 0.04)]
        public void HollowBox_WithAnInsideOutBoxOverItsCorner_StaysHollow(int seed, double twice, double mostWrong)
        {
            MeshRobustRepair r = RepairAt32(CornerBoxes(seed, twice, out Func<Vector3d, bool> solid, out DMesh3 bounds));
            double wrong = Wrong(r.Mesh, solid, bounds);
            Assert.True(wrong <= mostWrong, wrong.ToString());
        }
        // both readings keep an exact result that fills the hollow space: the space is named
        [Fact]
        public void HollowBox_WithAnInsideOutBoxOverItsCorner_FilledInBothReadings_IsMarked()
        {
            MeshRobustRepair r = RepairAt32(CornerBoxes(66, 0.7, out Func<Vector3d, bool> solid, out DMesh3 bounds));
            Assert.True(r.ExactKeptOnLoss);
            Assert.True(Wrong(r.Mesh, solid, bounds) > 0.1);
            Assert.True((r.ResultLosses & MeshRobustRepair.Losses.OpenSpaceFilled) != 0);
        }
        static DMesh3 CornerBoxes(int seed, double share, out Func<Vector3d, bool> solid, out DMesh3 bounds)
        {
            var rnd = new Random(seed);
            int n = 2 + seed % 3;
            double inner = seed % 2 == 0 ? 0.8 : 0.7;
            var m = new DMesh3();
            Action<DMesh3, double, double, bool> add = (box, missing, twice, turned) => {
                if (turned) box.ReverseOrientation();
                foreach (int t in box.TriangleIndices()) {
                    if (rnd.NextDouble() < missing) continue;
                    for (int k = rnd.NextDouble() < twice ? 2 : 1; k > 0; --k) AppendTriangle(m, box, t);
                }
            };
            add(Box(Vector3d.Zero, 1, n), 0.2, 0, false);
            add(Box(Vector3d.Zero, inner, n), 0.2, share, true);
            add(Box(new Vector3d(1.5, 1.5, 1.5), 1.2, n), 0.1, 0, true);
            Func<Vector3d, double, double, bool> within = (p, c, half) => (p - c * Vector3d.One).Abs.Max < half;
            bounds = Joined(Box(Vector3d.Zero, 1), Box(new Vector3d(1.5, 1.5, 1.5), 1.2));
            solid = p => (within(p, 0, 1) && within(p, 0, inner) == false) || within(p, 1.5, 1.2);
            return m;
        }
        // the measure itself: a small box with a hollow space beside a large body
        [Fact]
        public void OpenSpace_IsWhatTheResultFillsAndTheFallbackLeaves()
        {
            Vector3d at = new Vector3d(20, 0, 0);
            DMesh3 large = Box(Vector3d.Zero, 10), wall = Box(at, 0.8, 10);
            wall.ReverseOrientation();
            DMesh3 filled = Joined(large, Box(at, 1)), hollow = Joined(large, Box(at, 1), wall);
            // half of the small box is hollow: hardly anything of the whole, but half of that part
            double whole = MeshRobustRepairLoss.OpenSpace(hollow, filled, hollow, 0.1, out double largest);
            Assert.True(whole < 0.01, whole.ToString());
            Assert.InRange(largest, 0.4, 0.6);
            // the same bits in both directions of the input
            var turned = new DMesh3(hollow);
            turned.ReverseOrientation();
            Assert.Equal(whole, MeshRobustRepairLoss.OpenSpace(turned, filled, hollow, 0.1, out double largestTurned));
            Assert.Equal(largest, largestTurned);
            // most of the wall stored twice, or all of it: -0.7 or -1 there, and the other sign with the input turned
            foreach (double times in new[] { 0.7, 1.0 }) {
                DMesh3 twice = Joined(large, Box(at, 1), wall, times < 1 ? Torn(wall, 1 - times, 3) : wall);
                MeshRobustRepairLoss.OpenSpace(twice, filled, hollow, 0.1, out double open);
                twice.ReverseOrientation();
                MeshRobustRepairLoss.OpenSpace(twice, filled, hollow, 0.1, out double openTurned);
                Assert.Equal(open, openTurned);
                Assert.True(open > 0.4, times + ": " + open);
            }
            // a part that is inside out (-1, each triangle once) is a solid, not an open space
            DMesh3 insideOut = Box(at, 1);
            insideOut.ReverseOrientation();
            Assert.Equal(0, MeshRobustRepairLoss.OpenSpace(Joined(large, insideOut), filled, large, 0.1, out double inPart));
            Assert.Equal(0, inPart);
            // nothing where the fallback fills it as well, and nothing within a quarter of the tolerance of the surface: a wall that the grid lost
            MeshRobustRepairLoss.OpenSpace(hollow, filled, filled, 0.1, out largest);
            Assert.Equal(0, largest);
            MeshRobustRepairLoss.OpenSpace(hollow, filled, hollow, 4, out largest);
            Assert.Equal(0, largest);
        }
        // bodies far apart are repaired one by one: the mark of one is that of the whole, and it does not stay on the instance
        [Fact]
        public void OpenSpaceFilled_InOneOfTwoBodies_AndNotLeftOver()
        {
            Func<int, DMesh3> two = seed => {
                DMesh3 far = Box(new Vector3d(1000, 0, 0), 1);
                return Joined(Torn(Box(Vector3d.Zero, 1), 0.3, seed), Torn(far, 0.3, 3));
            };
            var r = new MeshRobustRepair(two(5)) { KeepExactOnLoss = true, SolidifyResolution = 48, WrapRelativeAlpha = 20 };
            foreach (int seed in new[] { 5, 3 }) {
                r.Mesh = two(seed);
                Assert.True(r.Apply(), r.ResultReason);
                Assert.Equal(2, r.ClusterCount);
                Assert.True(r.ExactKeptOnLoss);
                Assert.Equal(seed == 5 ? MeshRobustRepair.Losses.OpenSpaceFilled : MeshRobustRepair.Losses.None, r.ResultLosses);
            }
        }
        // boxes with small hollow spaces near their faces, in and through the walls of a torn box. An exact result that lacks least of the surface can fill a hollow space that the grid's result keeps: refused by
        // default, but it was taken by programs that switch RefuseFilledHollows off (web model 7295efa6 of #3248: a bolt hole)
        [Theory]
        [InlineData(53)]
        [InlineData(1030)]
        [InlineData(1056)]
        public void BoxesWithSmallHollows_NoMoreAreFilledThanWithoutTheOption(int seed)
        {
            Func<bool, MeshRobustRepair> repair = keep => {
                var r = new MeshRobustRepair(BoxesWithSmallHollows(seed)) { KeepExactOnLoss = keep, RefuseFilledHollows = false, SolidifyResolution = 32, WrapRelativeAlpha = 20 };
                Assert.True(r.Apply(), r.ResultReason);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
                return r;
            };
            MeshRobustRepair without = repair(false), with = repair(true);
            Assert.True(with.HollowSpacesFilled <= without.HollowSpacesFilled, with.HollowSpacesFilled + " and " + without.HollowSpacesFilled);
        }
        // ... and one that fills as many as the grid's result is still the better one
        [Fact]
        public void BoxesWithSmallHollows_AsManyFilled_TheExactResultStays()
        {
            var r = new MeshRobustRepair(BoxesWithSmallHollows(1060)) { KeepExactOnLoss = true, RefuseFilledHollows = false, SolidifyResolution = 32, WrapRelativeAlpha = 20 };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.True(r.ExactKeptOnLoss && r.HollowSpacesFilled > 0);
        }
        // ... but by default none that fills one, also where the grid's result fills as many
        // the walls of the hollow spaces are put back into each result once: the same repair as with all of it computed anew
        [Theory]
        [InlineData(1041)]
        [InlineData(1060)]
        [InlineData(1080)]
        public void BoxesWithSmallHollows_AsWithoutKeptResults(int seed)
        {
            string before = null;
            foreach (bool anew in new[] { true, false }) {
                MeshRobustRepair.DisableApplyCacheOnThisThread = anew;
                try {
                    var r = new MeshRobustRepair(BoxesWithSmallHollows(seed)) { KeepExactOnLoss = true, RefuseFilledHollows = false, SolidifyResolution = 32, WrapRelativeAlpha = 20 };
                    string now = r.Apply() + MeshRobustRepairResolvesTests.Report(r);
                    Assert.Equal(before ?? now, now);
                    before = now;
                    Assert.Equal(anew == false, r.PutBackKept > 0);
                } finally {
                    MeshRobustRepair.DisableApplyCacheOnThisThread = false;
                }
            }
        }

        [Fact]
        public void BoxesWithSmallHollows_AsManyFilled_RefusedByDefault()
        {
            var r = new MeshRobustRepair(BoxesWithSmallHollows(1060)) { KeepExactOnLoss = true, SolidifyResolution = 32, WrapRelativeAlpha = 20 };
            Assert.False(r.Apply());
            Assert.Equal(MeshRobustRepair.HollowFilled, r.ResultReason);
            Assert.False(r.ExactKeptOnLoss);
        }
        // ... and these, whose hollow spaces lie partly in another body, keep all of them open (#4576): the exact result is taken
        [Theory]
        [InlineData(1005)]
        [InlineData(1020)]
        public void BoxesWithSmallHollows_PartlyInAnotherBody_StayOpen(int seed)
        {
            var r = new MeshRobustRepair(BoxesWithSmallHollows(seed)) { KeepExactOnLoss = true, SolidifyResolution = 32, WrapRelativeAlpha = 20 };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            Assert.Equal(0, r.HollowSpacesFilled);
        }
        // ... and none in exchange for another one: both results fill as many, but not the same ones
        [Fact]
        public void BoxesWithSmallHollows_OneFilledInExchangeForAnother_IsRefused()
        {
            DMesh3 m = BoxesWithSmallHollows(1114);
            MeshEditor.Append(m, BoxesWithSmallHollows(1238, new Vector3d(3.2, 0, 0)));
            MeshEditor.Append(m, BoxesWithSmallHollows(1053, new Vector3d(-3.2, 0, 0)));
            var r = new MeshRobustRepair(m) { KeepExactOnLoss = true, RefuseFilledHollows = false, SolidifyResolution = 32, WrapRelativeAlpha = 20 };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.False(r.ExactKeptOnLoss);
        }
        // at: only the boxes with the hollow spaces, there
        static DMesh3 BoxesWithSmallHollows(int seed, Vector3d? at = null)
        {
            var rnd = new Random(seed);
            Func<double, double> within = q => q * (2 * rnd.NextDouble() - 1);
            DMesh3 m = Torn(Box(Vector3d.Zero, 1, 2 + seed % 3), 0.1 + 0.25 * rnd.NextDouble(), rnd);
            if (at.HasValue) m = new DMesh3();
            Action<Vector3d, double> hollow = (center, half) => {
                DMesh3 wall = Box(center, half, 1);
                wall.ReverseOrientation();
                MeshEditor.Append(m, wall);
            };
            int bodies = 1 + rnd.Next(3);
            for (int b = 0; b < bodies; ++b) {
                Vector3d c = (at ?? Vector3d.Zero) + new Vector3d(within(1.2), within(1.2), within(1.2));
                double size = .2 + .3 * rnd.NextDouble();
                MeshEditor.Append(m, Box(c, size, 1));
                for (int k = 0; k < 4; ++k) {
                    double half = 0.01 + 0.03 * rnd.NextDouble();
                    var p = new Vector3d(within(size - half), within(size - half), within(size - half));
                    int face = rnd.Next(4);
                    if (face < 3) p[face] = size * (rnd.Next(2) * 2 - 1) + within(half);
                    int more = rnd.Next(4);
                    hollow(c + p, half);
                    if (more == 0) MeshEditor.Append(m, Box(c + p, half * .6, 1));      // (a core in it)
                    if (more == 1) hollow(c + p + new Vector3d(half, half, half) * .7, half);
                }
            }
            return m;
        }
        // what no rule sees: a wall one cell thick, thinner than the tolerance of the grid's result, with positive winding numbers behind it. The filled space is named (and in 407, a right result, is not)
        [Theory]
        [InlineData(62, true)]
        [InlineData(384, true)]
        [InlineData(407, false)]
        public void HollowCells_FilledWithoutARule_AreMarked(int seed, bool marked)
        {
            var r = new MeshRobustRepair(HollowCells(seed, out _, out _)) { KeepExactOnLoss = true, SolidifyResolution = seed % 2 == 0 ? 32 : 48 };
            if (seed % 2 != 0)
                r.WrapRelativeAlpha = 20;
            Assert.True(r.Apply(), r.ResultReason);
            Assert.True(r.ExactKeptOnLoss);
            Assert.Equal(marked, (r.ResultLosses & MeshRobustRepair.Losses.OpenSpaceFilled) != 0);
            // (not left over)
            r.Mesh = Box(Vector3d.Zero, 1);
            Assert.True(r.Apply());
            Assert.Equal(MeshRobustRepair.Losses.None, r.ResultLosses);
        }
        // A cube of cells around a hollow space of cells, each wall with its own share of missing, doubled and turned triangles: both walls are known cell by cell
        [Theory]
        // the first reading keeps an exact result that fills the hollow space, the second one's grid leaves it: without the question for surface inside of the solid it was filled, without a mark
        [InlineData(134, 0.01, false)]
        // the grid loses thin walls, the exact result has them: refused if solid near the input's surface counted as a filled space
        [InlineData(71, 0.01, true)]
        [InlineData(155, 0.01, true)]
        [InlineData(407, 0.01, true)]
        // an exact result, right in every cell: refused if half of the rays were enough to call a point solid, as half of them are odd in a hollow space whose wall has holes
        [InlineData(55, 0.001, true)]
        public void HollowCells_AreRight(int seed, double mostWrong, bool kept)
        {
            bool[,,] solid;
            Matrix3d frame;
            DMesh3 input = HollowCells(seed, out solid, out frame);
            var r = new MeshRobustRepair(input) { KeepExactOnLoss = true, SolidifyResolution = seed % 2 == 0 ? 32 : 48 };
            if (seed % 2 != 0)
                r.WrapRelativeAlpha = 20;
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            Assert.Equal(kept, r.ExactKeptOnLoss);
            Func<Vector3d, bool> inside = MeshRepairMetrics.SolidInside(r.Mesh);
            int n = solid.GetLength(0), wrong = 0;
            foreach (Vector3i c in new Interval1i(0, n - 1).SelectMany(x => new Interval1i(0, n - 1).SelectMany(y => new Interval1i(0, n - 1).Select(z => new Vector3i(x, y, z)))))
                foreach (Vector3d at in new[] { new Vector3d(.31, .37, .43), new Vector3d(.71, .67, .63) })
                    wrong += inside(frame * (new Vector3d(c.x, c.y, c.z) + at)) != solid[c.x, c.y, c.z] ? 1 : 0;
            Assert.True(wrong <= mostWrong * 2 * n * n * n, $"{wrong} of {2 * n * n * n} points");
        }
        // (the numbers are drawn in the order of the generator of the review of PR 3641, also those that this shape does not use)
        static DMesh3 HollowCells(int seed, out bool[,,] solid, out Matrix3d frame)
        {
            var r = new Random(seed * 31 + 7);
            Func<double, double, double> between = (a, b) => a + (b - a) * r.NextDouble();
            int n = r.Next(5, 11);
            r.Next(5);
            for (int h = r.Next(0, 4); h > 0; --h) {
                for (int i = 0; i < 3; ++i) r.Next(1, Math.Max(2, n - 3));
                for (int i = 0; i < 3; ++i) r.Next(1, n - 1);
            }
            int wx = r.Next(1, n / 2), wy = r.Next(1, n / 2), wz = r.Next(1, n / 2);
            Func<int, int, int, bool> hollow = (x, y, z) => x >= wx && x < n - wx && y >= wy && y < n - wy && z >= wz && z < n - wz;
            // the damage of the outer wall (0) and of the wall of the hollow space (2)
            double[] missing = new double[7], doubled = new double[7], turned = new double[7];
            bool alike = r.Next(3) == 0;
            for (int i = 0; i < 7; ++i) {
                missing[i] = r.Next(4) == 0 ? 0 : between(.02, .45);
                doubled[i] = r.Next(2) == 0 ? 0 : between(.05, .6);
                turned[i] = r.Next(4) == 0 ? between(.01, .15) : 0;
                if (alike) {
                    missing[i] = missing[0];
                    doubled[i] = doubled[0];
                }
            }
            doubled[2] = r.Next(3) == 0 ? 0 : between(.05, .6);
            missing[2] = between(.05, .45);
            turned[2] *= .5;
            int openSide = r.Next(4) == 0 ? r.Next(0, 5) : -1;
            bool inward = r.Next(6) == 0, loose = r.Next(3) > 0;
            Matrix3d R = frame = r.Next(2) == 0 ? Matrix3d.Identity : new Quaterniond(new Vector3d(between(0, 1), between(0, 1), between(.1, 1)).Normalized, between(0, 360)).ToRotationMatrix();
            var m = new DMesh3();
            var ids = new Dictionary<Vector3d, int>();
            Func<Vector3d, bool, int> vertex = (v, own) => {
                if (own || loose) return m.AppendVertex(R * v);
                if (ids.TryGetValue(v, out int id) == false) ids[v] = id = m.AppendVertex(R * v);
                return id;
            };
            Action<Vector3d, Vector3d, Vector3d, int> triangle = (a, b, c, wall) => {
                if (r.NextDouble() < missing[wall]) return;
                if (r.NextDouble() < turned[wall] != inward) (b, c) = (c, b);
                for (int i = r.NextDouble() < doubled[wall] ? 2 : 1, k = 0; k < i; ++k)
                    if (k > 0 || m.AppendTriangle(vertex(a, false), vertex(b, false), vertex(c, false)) < 0)
                        m.AppendTriangle(vertex(a, true), vertex(b, true), vertex(c, true));
            };
            solid = new bool[n, n, n];
            for (int x = 0; x < n; ++x)
                for (int y = 0; y < n; ++y)
                    for (int z = 0; z < n; ++z) {
                        if ((solid[x, y, z] = hollow(x, y, z) == false) == false) continue;
                        for (int axis = 0; axis < 3; ++axis)
                            for (int side = 0; side < 2; ++side) {
                                int[] next = { x, y, z };
                                next[axis] += side == 0 ? -1 : 1;
                                bool outside = next[axis] < 0 || next[axis] >= n;
                                if (outside == false && hollow(next[0], next[1], next[2]) == false) continue;
                                if (openSide == axis && next[axis] >= n && r.Next(3) > 0) continue;
                                Func<int, int, Vector3d> corner = (u, v) => {
                                    var p = new Vector3d(x, y, z);
                                    p[axis] += side;
                                    p[(axis + 1) % 3] += u;
                                    p[(axis + 2) % 3] += v;
                                    return p;
                                };
                                Vector3d a = corner(0, 0), b = corner(side, 1 - side), c = corner(1, 1), d = corner(1 - side, side);
                                triangle(a, b, c, outside ? 0 : 2);
                                triangle(a, c, d, outside ? 0 : 2);
                            }
                    }
            return m;
        }
        static MeshRobustRepair RepairAt32(DMesh3 input, int resolution = 32)
        {
            var r = new MeshRobustRepair(new DMesh3(input)) { KeepExactOnLoss = true, SolidifyResolution = resolution, WrapRelativeAlpha = 20 };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            return r;
        }

        static DMesh3 DamagedShapes(int seed, out List<(DMesh3 outer, DMesh3 hollow)> shapes)
        {
            var r = new Random(seed);
            var input = new DMesh3();
            shapes = new List<(DMesh3, DMesh3)>();
            int n = r.Next(1, 4);
            for (int i = 0; i < n; ++i) {
                double s = new[] { 0.25, 0.5, 1 }[r.Next(3)];
                var center = new Vector3d(r.Next(5) * 0.4, r.Next(3) * 0.3, r.Next(2) * 0.5);
                DMesh3 m;
                if (r.Next(2) == 0) {
                    m = new GridBox3Generator() { Box = new Box3d(center, s * Vector3d.One), EdgeVertices = r.Next(2, 4) }.Generate().MakeDMesh();
                } else {
                    m = new Sphere3Generator_NormalizedCube() { Radius = s, EdgeVertices = 4 }.Generate().MakeDMesh();
                    MeshTransforms.Translate(m, center);
                }
                if (Invariance.Volume(m) < 0) m.ReverseOrientation();
                DMesh3 hollow = null;
                if (r.Next(3) == 0) {
                    hollow = new DMesh3(m);
                    Vector3d c = hollow.CachedBounds.Center;
                    MeshTransforms.Translate(hollow, -c);
                    MeshTransforms.Scale(hollow, 0.6);
                    MeshTransforms.Translate(hollow, c);
                }
                shapes.Add((m, hollow));
                AppendDamaged(input, m, false, r);
                if (hollow != null) AppendDamaged(input, hollow, true, r);
            }
            return input;
        }
        static void AppendDamaged(DMesh3 to, DMesh3 m, bool hollow, Random r)
        {
            bool soup = r.Next(2) == 0;
            double missing = new[] { 0, 0.03, 0.1, 0.3 }[r.Next(4)], turned = new[] { 0, 0, 0.1, 0.4, 1 }[r.Next(5)], doubled = new[] { 0, 0.05 }[r.Next(2)];
            if (soup == false) {
                var part = new DMesh3(m);
                if (hollow != (turned == 1)) part.ReverseOrientation();
                foreach (int t in m.TriangleIndices())
                    if (r.NextDouble() < missing) part.RemoveTriangle(t);
                MeshEditor.Append(to, new DMesh3(part, true));
            }
            foreach (int t in m.TriangleIndices()) {
                if (soup ? r.NextDouble() < missing : r.NextDouble() >= doubled) continue;
                bool flip = hollow != (r.NextDouble() < turned);
                Vector3d a = Vector3d.Zero, b = a, c = a;
                m.GetTriVertices(t, ref a, ref b, ref c);
                if (flip) (b, c) = (c, b);
                for (int k = soup && r.NextDouble() < doubled ? 2 : 1; k > 0; --k)
                    to.AppendTriangle(to.AppendVertex(a), to.AppendVertex(b), to.AppendVertex(c));
            }
        }
    }
}
