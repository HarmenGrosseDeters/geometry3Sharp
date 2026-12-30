using System;
using System.Linq;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;
using static geometry3Sharp.Tests.MeshRobustRepairFilledSpaceTests;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshRobustRepair.WrapInput = GridFilledSpaces (#3759): the grid step closes a roof of single sheets with a floor of its own, and the wrap takes its place
    /// </summary>
    public class MeshRobustRepairGridFilledSpaceTests
    {
        // (the exact step would repair these small shapes. A coarser wrap of the same shape takes a tenth of the time)
        static MeshRobustRepair Grid(DMesh3 m, MeshRobustRepair.InputWraps wraps)
        {
            return new MeshRobustRepair(new DMesh3(m)) { ExactResolve = false, RepairF = x => new DMesh3(), WrapInput = wraps, SurfaceWrapAlpha = 0.015, SurfaceWrapOffset = 0.004, SolidifyResolution = 40, SimplifyAlphaWrap = false };
        }

        static bool Solid(DMesh3 m, double x, double y, double z) => new DMeshAABBTree3(m, true).WindingNumber(new Vector3d(x, y, z)) > 0.5;

        [Fact]
        public void TheGrid_FillsTheAttic()
        {
            MeshRobustRepair off = Grid(Attic(), MeshRobustRepair.InputWraps.None);
            off.MeasureFilledSpace = true;
            Assert.True(off.Apply(), off.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, off.ResultPath);
            Assert.True(off.FilledSpaceShare > 0.02);
            Assert.True(Solid(off.Mesh, 4, 3, 4.5));
        }

        [Theory]
        [InlineData(MeshRobustRepair.InputWraps.GridFilledSpaces)]
        [InlineData(MeshRobustRepair.InputWraps.SurfaceFiles)]
        [InlineData(MeshRobustRepair.InputWraps.SurfaceFilesAndFailures)]
        public void AFilledAttic_IsReplacedByTheWrap(MeshRobustRepair.InputWraps wraps)
        {
            MeshRobustRepair on = Grid(Attic(), wraps);
            Assert.True(on.Apply(), on.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, on.ResultPath);
            Assert.Equal(MeshRobustRepair.InputWrapFilledSpace, on.InputWrapReason);
            Assert.Equal(MeshRobustRepair.Losses.ThickenedSurface, on.ResultLosses);
            Assert.True(on.WrapMissingVolumeShare > 0.05);      // (the number alone: the mark EnclosedSpace is for wraps in place of a solid)
            Assert.Equal(double.NaN, on.FilledSpaceShare);
            Assert.Equal(wraps, on.WrapInput);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Mesh));
            Assert.False(Solid(on.Mesh, 4, 3, 4.5), "the attic is open");
            Assert.True(Solid(on.Mesh, 1.15, 3, 1.5), "the wall is there");
        }

        // (the skull 38318 of Thingi10K has this form: the invented wall lies at the edges of other sheets for 64 % of its rim)
        [Fact]
        public void AFilledCanopy_IsReplacedByTheWrap()
        {
            MeshRobustRepair off = Grid(Canopy(1.5), MeshRobustRepair.InputWraps.None), on = Grid(Canopy(1.5), MeshRobustRepair.InputWraps.GridFilledSpaces);
            Assert.True(off.Apply(), off.ResultReason);
            Assert.True(Solid(off.Mesh, 4, 3, 4.5), "the grid fills it");
            Assert.True(on.Apply(), on.ResultReason);
            Assert.Equal(MeshRobustRepair.InputWrapFilledSpace, on.InputWrapReason);
            Assert.Equal(MeshRobustRepair.Losses.ThickenedSurface, on.ResultLosses);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Mesh));
            Assert.False(Solid(on.Mesh, 4, 3, 4.5), "the space under the roof is open");
            Assert.True(Solid(on.Mesh, 4, 3, 1.5), "the block is there");
        }

        /// <summary>
        /// a body stored inside out in the open space under the roof (#3930; a web model: a figure in front of a bent sheet). The roof has most of the directions around it, as a body with a large hole would,
        /// and the wrap lies around it at a distance: a little solid on all its sides makes it no wall in the solid, which the wrap would have filled
        /// </summary>
        [Fact]
        public void ABodyInsideOutUnderTheRoof_IsNoHollowSpaceThatTheWrapFills()
        {
            const double z = 3.8, half = 0.4;
            DMesh3 figure = Box(4 - half, 3 - half, z - half, 4 + half, 3 + half, z + half);
            figure.ReverseOrientation();
            DMesh3 given = Join(Attic(), figure);
            Assert.InRange(new DMeshAABBTree3(given, true).WindingNumber(new Vector3d(4, 3, z)), -0.5, -0.25);
            MeshRobustRepair on = Grid(given, MeshRobustRepair.InputWraps.GridFilledSpaces);
            Assert.True(on.Apply(), on.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, on.ResultPath);
            Assert.Equal(MeshRobustRepair.InputWrapFilledSpace, on.InputWrapReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Mesh, true));
            Assert.True(Solid(on.Mesh, 4, 3, z), "the body is there");
            Assert.False(Solid(on.Mesh, 2, 3, 4.5), "the attic is open");
            Assert.Equal(0, on.WallsUnderAHole);        // (a wrap has solid around every wall)
            Assert.False(on.ResultLosses.HasFlag(MeshRobustRepair.Losses.UnclearHollowSpace));
        }

        /// <summary> a wall across two bodies that touch is one of the input: it is named also where the wrap of the file took the place of the repair </summary>
        [Fact]
        public void AWallAcrossTwoBodies_IsNamed_WhereTheWrapTookThePlace()
        {
            DMesh3 block = Box(12.6, 2.4, 2.4, 13.4, 3.6, 3.6);
            block.ReverseOrientation();
            MeshRobustRepair on = Grid(Join(Join(Join(Attic(), Box(12, 2, 2, 13, 4, 4)), Box(13, 2, 2, 14, 4, 4)), block), MeshRobustRepair.InputWraps.GridFilledSpaces);
            Assert.True(on.Apply(), on.ResultReason);
            Assert.Equal(MeshRobustRepair.InputWrapFilledSpace, on.InputWrapReason);
            Assert.Equal(1, on.WallsAcrossBodies);
            Assert.True(on.ResultLosses.HasFlag(MeshRobustRepair.Losses.UnclearHollowSpace));
        }

        /// <summary> the same body where the wrap is the only result: it keeps its solid, and nothing is refused </summary>
        [Theory]
        [InlineData(true)] [InlineData(false)]
        public void ABodyInsideOutUnderTheRoof_StaysSolidInAWrap(bool wallsPutBack)
        {
            DMesh3 figure = Box(3.6, 2.6, 3.4, 4.4, 3.4, 4.2);
            figure.ReverseOrientation();
            MeshRobustRepair r = Grid(Join(Attic(), figure), MeshRobustRepair.InputWraps.None);
            r.SkipSolidifyForTests = true;
            r.NoHollowsPutBack = wallsPutBack == false;
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, r.ResultPath);
            Assert.False(r.HollowSpacesPutBack);
            Assert.Equal(0, r.HollowSpacesFilled);
            Assert.Equal(0, r.WallsUnderAHole);         // (the wrap has solid around it, as around everything)
            Assert.True(Solid(r.Mesh, 4, 3, 3.8), "the body is there");
        }

        /// <summary>
        /// a body stored inside out in the corner of three sheets: the grid fills the corner, with the body in its solid. Were the body taken for a hollow space there, the result would be refused or the body
        /// come back hollow, and no wrap would take its place. Where the grid's result stands, it has a mark
        /// </summary>
        [Fact]
        public void ABodyInsideOutInTheCornerOfThreeSheets_IsNoHollowSpaceThatTheGridFills()
        {
            const double at = 4, half = 1.5;
            DMesh3 corner = Box(0, 0, 0, 10, 10, 10), figure = Box(at - half, at - half, at - half, at + half, at + half, at + half);
            foreach (int t in corner.TriangleIndices().ToArray())
                if (corner.GetTriCentroid(t).x > 9.9 || corner.GetTriCentroid(t).y > 9.9 || corner.GetTriCentroid(t).z > 9.9)
                    corner.RemoveTriangle(t);
            figure.ReverseOrientation();
            var r = new MeshRobustRepair(Join(new DMesh3(corner, true), figure)) { SurfaceWrapAlpha = 0.015, SurfaceWrapOffset = 0.004, SolidifyResolution = 48, SimplifyAlphaWrap = false };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, r.ResultPath);
            Assert.Equal(MeshRobustRepair.InputWrapFilledSpace, r.InputWrapReason);
            Assert.True(Solid(r.Mesh, at, at, at), "the body is there");
            Assert.False(Solid(r.Mesh, 8, 8, 2), "the corner is open");
            Assert.Equal(0, r.WallsUnderAHole);
            var grid = new MeshRobustRepair(Join(new DMesh3(corner, true), figure)) { SolidifyResolution = 48, WrapInput = MeshRobustRepair.InputWraps.None };
            Assert.True(grid.Apply(), grid.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, grid.ResultPath);
            Assert.True(Solid(grid.Mesh, at, at, at), "the body is there");
            Assert.Equal(1, grid.WallsUnderAHole);
            Assert.True(grid.ResultLosses.HasFlag(MeshRobustRepair.Losses.UnclearHollowSpace));
        }

        [Fact]
        public void TwiceOnOneInstance_TheSameWrap_WithTheNumberToo()
        {
            MeshRobustRepair on = Grid(Attic(), MeshRobustRepair.InputWraps.GridFilledSpaces);
            Assert.True(on.Apply(), on.ResultReason);
            DMesh3 first = on.Mesh;
            on.Mesh = Attic();
            on.MeasureFilledSpace = true;
            Assert.True(on.Apply(), on.ResultReason);
            Assert.Equal(MeshRobustRepair.InputWrapFilledSpace, on.InputWrapReason);
            Assert.InRange(on.FilledSpaceShare, 0, MeshRobustRepair.FilledSpaceLimit);     // (of the wrap, which is rough at this coarse setting: 0.0004)
            Assert.Equal("", Invariance.Difference(first, on.Mesh));
        }

        // the default, without any setting of the caller
        [Fact]
        public void AFilledAttic_IsReplacedByDefault_ButNotWithoutWraps()
        {
            Assert.Equal(MeshRobustRepair.InputWraps.GridFilledSpaces, new MeshRobustRepair(new DMesh3()).WrapInput);
            MeshRobustRepair off = Grid(Attic(), MeshRobustRepair.InputWraps.None), noWrap = Grid(Attic(), new MeshRobustRepair(new DMesh3()).WrapInput);
            Assert.True(off.Apply(), off.ResultReason);
            noWrap.AlphaWrapFallback = false;
            Assert.True(noWrap.Apply(), noWrap.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, noWrap.ResultPath);
            Assert.Equal("", noWrap.InputWrapReason);
            Assert.Equal("", Invariance.Difference(off.Mesh, noWrap.Mesh));
            noWrap.Mesh = Attic();
            noWrap.AlphaWrapFallback = true;
            Assert.True(noWrap.Apply(), noWrap.ResultReason);
            Assert.Equal(MeshRobustRepair.InputWrapFilledSpace, noWrap.InputWrapReason);
        }

        // a wrap has added thickness: no solid for a boolean
        [Theory]
        [InlineData(true)] [InlineData(false)]
        public void ABoolean_RepairsItsInputsWithoutIt(bool onRefusal)
        {
            var asked = new List<MeshRobustRepair.InputWraps>();
            var p = new SolidBooleanPipeline(Attic(), Box(-1, -1, -1, 0.5, 0.5, 0.5), ExactMeshBoolean.Operations.Union) {
                RobustRepairSetupForTests = r => { asked.Add(r.WrapInput); r.SolidifyResolution = 24; } };
            if (onRefusal)
                p.RepairOnRefusal = true;
            else {
                p.InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepairThenRobust;
                p.SkipAutoRepairForTests = true;
            }
            p.Compute();
            Assert.NotEmpty(asked);
            Assert.All(asked, w => Assert.Equal(MeshRobustRepair.InputWraps.None, w));
        }

        // neither the volume checks nor the mark have to be on
        [Theory]
        [InlineData(true)] [InlineData(false)]
        public void AFilledAttic_IsReplaced_WithoutTheChecks(bool volume)
        {
            MeshRobustRepair r = Grid(Attic(), MeshRobustRepair.InputWraps.GridFilledSpaces);
            if (volume)
                r.MinVolumeIoU = 0;
            else
                r.MarkLostSurface = false;
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(MeshRobustRepair.InputWrapFilledSpace, r.InputWrapReason);
            Assert.Equal(volume, r.MarkLostSurface);
        }

        // a file of surfaces is no reason of its own here
        [Fact]
        public void AFileOfSurfaces_IsRepairedAsWithoutTheOption()
        {
            DMesh3 walls = new DMesh3();       // (one sheet with a flat fold: nothing to fill)
            foreach (Vector3d v in new[] { new Vector3d(0, 0, 0), new Vector3d(4, 0, 0), new Vector3d(4, 0, 3), new Vector3d(0, 0, 3), new Vector3d(8, 0.1, 0), new Vector3d(8, 0.1, 3) })
                walls.AppendVertex(v);
            foreach (Index3i t in new[] { new Index3i(0, 1, 2), new Index3i(0, 2, 3), new Index3i(1, 4, 5), new Index3i(1, 5, 2) })
                walls.AppendTriangle(t);
            MeshRobustRepair off = Grid(walls, MeshRobustRepair.InputWraps.None), on = Grid(walls, MeshRobustRepair.InputWraps.GridFilledSpaces);
            Assert.Equal(off.Apply(), on.Apply());
            Assert.Equal("", on.InputWrapReason);
            Assert.Equal(off.ResultPath, on.ResultPath);
            Assert.Equal("", Invariance.Difference(off.Mesh, on.Mesh));
        }

        // where the grid filled nothing, the result stays, bit for bit
        [Fact]
        public void AGridResultWithoutAFilledSpace_StaysAsItIs()
        {
            foreach (DMesh3 m in new[] { Cup(), Join(Box(0, 0, 0, 4, 3, 2), Box(1, 1, 1, 6, 2, 5)) }) {
                MeshRobustRepair off = Grid(m, MeshRobustRepair.InputWraps.None), on = Grid(m, MeshRobustRepair.InputWraps.GridFilledSpaces);
                Assert.Equal(off.Apply(), on.Apply());
                Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, off.ResultPath);
                Assert.Equal(off.ResultPath, on.ResultPath);
                Assert.Equal(off.ResultLosses, on.ResultLosses);
                Assert.Equal("", on.InputWrapReason);
                Assert.Equal("", Invariance.Difference(off.Mesh, on.Mesh));
            }
        }

        // a ceiling of bars closer than the wrap's ball: the wrap fills the attic too, so nothing is gained by it
        [Fact]
        public void AWrapThatFillsTheSpaceToo_IsNotTaken()
        {
            DMesh3 m = Attic();
            for (double x = 1.6; x < 6.6; x += 0.35)
                MeshEditor.Append(m, Box(x, 1.2, 2.8, x + 0.08, 4.8, 2.9));
            MeshRobustRepair off = Grid(m, MeshRobustRepair.InputWraps.None), on = Grid(m, MeshRobustRepair.InputWraps.GridFilledSpaces);
            off.MeasureFilledSpace = true;
            Assert.True(off.Apply(), off.ResultReason);
            Assert.True(on.Apply(), on.ResultReason);
            Assert.True(off.FilledSpaceShare > MeshRobustRepair.FilledSpaceLimit);
            Assert.True(on.PhaseMilliseconds.ContainsKey("surface.wrap"), "the wrap was tried");
            Assert.Equal("", on.InputWrapReason);
            Assert.Equal("", Invariance.Difference(off.Mesh, on.Mesh));
        }

        // a hollow space sealed in a body: the wrap would fill it, the grid keeps it
        [Theory]
        [InlineData(1.5)]
        [InlineData(0.5)]       // (under the noise limit of the share: only the count of hollow spaces sees it)
        public void AWrapThatFillsAHollowSpace_IsNotTaken(double half)
        {
            DMesh3 m = Attic();
            AxisAlignedBox3d b = m.CachedBounds;
            MeshEditor.Append(m, Box(b.Max.x + 1, 0, 0, b.Max.x + 5, 4, 4));
            DMesh3 hollow = Box(b.Max.x + 3 - half, 2 - half, 2 - half, b.Max.x + 3 + half, 2 + half, 2 + half);
            hollow.ReverseOrientation();
            MeshEditor.Append(m, hollow);
            MeshRobustRepair off = Grid(m, MeshRobustRepair.InputWraps.None), on = Grid(m, MeshRobustRepair.InputWraps.GridFilledSpaces);
            off.MeasureFilledSpace = true;
            Assert.True(off.Apply(), off.ResultReason);
            Assert.True(on.Apply(), on.ResultReason);
            Assert.True(off.FilledSpaceShare > MeshRobustRepair.FilledSpaceLimit);
            Assert.True(on.PhaseMilliseconds.ContainsKey("surface.wrap"), "the wrap was tried");
            Assert.Equal("", on.InputWrapReason);
            Assert.False(Solid(on.Mesh, b.Max.x + 3, 2, 2), "the hollow space is there");
            Assert.Equal("", Invariance.Difference(off.Mesh, on.Mesh));
        }

        // a room with thick walls and an opening narrower than the wrap's ball has no inner shell and shows little sky: the grid keeps it, the wrap would fill it
        [Theory]
        [InlineData(0.1, false)]
        [InlineData(1.5, true)]
        public void AWrapThatFillsARoomWithASmallOpening_IsNotTaken(double window, bool taken)
        {
            DMesh3 room = Minus(Minus(Box(10, 0, 0, 14, 4, 4), Box(10.6, 0.6, 0.6, 13.4, 3.4, 3.4)), Box(9.5, 1.2, 1.2, 10.8, 1.2 + window, 1.2 + window));
            DMesh3 m = Join(Attic(), room);
            MeshRobustRepair off = Grid(m, MeshRobustRepair.InputWraps.None), on = Grid(m, MeshRobustRepair.InputWraps.GridFilledSpaces);
            Assert.True(off.Apply(), off.ResultReason);
            Assert.True(on.Apply(), on.ResultReason);
            Assert.True(Solid(off.Mesh, 4, 3, 4.5) && !Solid(off.Mesh, 12, 2, 2));
            Assert.True(on.PhaseMilliseconds.ContainsKey("surface.wrap"), "the wrap was tried");
            Assert.Equal(taken ? MeshRobustRepair.InputWrapFilledSpace : "", on.InputWrapReason);
            Assert.False(Solid(on.Mesh, 12, 2, 2), "the room is open");
            if (taken == false)
                Assert.Equal("", Invariance.Difference(off.Mesh, on.Mesh));
        }

        [Fact]
        public void TheFilledShare_ParallelEqualsSerial()
        {
            DMesh3 solid = Box(10, 0, 0, 14, 4, 4), room = Minus(solid, Box(10.6, 0.6, 0.6, 13.4, 3.4, 3.4));
            double share = MeshRobustRepairWrapVolume.FilledShare(room, room, solid);
            Assert.InRange(share, 0.4, 0.55);       // (2.8^3 of 42 is 0.52, less the points near the walls)
            Assert.Equal(share, MeshRobustRepairWrapVolume.FilledShare(room, room, solid, parallel: false));
            Assert.Equal(0, MeshRobustRepairWrapVolume.FilledShare(room, room, room));
            Assert.Equal(0, MeshRobustRepairWrapVolume.FilledShare(solid, room, solid));      // (solid in the file)
            DMesh3 mixed = new DMesh3(solid);       // (its winding number is about 0 inside: a grid result can have a hollow there that the file has not)
            foreach (int t in solid.TriangleIndices())
                if (solid.GetTriNormal(t).x + solid.GetTriNormal(t).y + solid.GetTriNormal(t).z > 0.5)
                    mixed.ReverseTriOrientation(t);
            Assert.InRange(Math.Abs(new DMeshAABBTree3(mixed, true).WindingNumber(new Vector3d(12, 2, 2))), 0, 0.1);
            Assert.Equal(0, MeshRobustRepairWrapVolume.FilledShare(mixed, room, solid));
            Assert.Equal(0, MeshRobustRepairWrapVolume.FilledShare(room, Box(10, 0, 0, 14, 4, 0.6), solid));      // (the result kept only the floor: no room to lose)
        }

        // only the grid step fills this way: a repair that filled the space itself stays
        [Fact]
        public void AnotherPath_StaysAsItIs()
        {
            var r = new MeshRobustRepair(Attic()) { RepairF = m => FilledAttic(), MinVolumeIoU = 0, WrapInput = MeshRobustRepair.InputWraps.GridFilledSpaces, MeasureFilledSpace = true };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.NotEqual(MeshRobustRepair.ResultPaths.AlphaWrap, r.ResultPath);
            Assert.True(r.FilledSpaceShare > MeshRobustRepair.FilledSpaceLimit);
        }

        // the same beside a loose sheet that faces the box, a ground plate or a wall: it takes a third from the winding number in the box, whose own surface still closes it in
        [Theory]
        [InlineData(true)] [InlineData(false)]
        public void AWrapThatEmptiesABody_BesideASheet_IsNotTaken(bool ground)
        {
            DMesh3 sheet = ground ? Sheet(new Vector3d(6, -4, -0.3), new Vector3d(12, 0, 0), new Vector3d(0, 12, 0)) : Sheet(new Vector3d(15, -4, -1), new Vector3d(0, 0, 8), new Vector3d(0, 12, 0));
            DMesh3 m = Join(Attic(), Cracked(Box(10, 0, 0, 14, 4, 4), 0.9), sheet);
            MeshRobustRepair off = Grid(m, MeshRobustRepair.InputWraps.None), on = Grid(m, MeshRobustRepair.InputWraps.GridFilledSpaces);
            off.MaxLostSurfaceShare = on.MaxLostSurfaceShare = 1;      // (the sheet is lost)
            Assert.True(off.Apply(), off.ResultReason);
            Assert.True(on.Apply(), on.ResultReason);
            Assert.True(Solid(off.Mesh, 12, 2, 2) && Solid(on.Mesh, 12, 2, 2), "the box is solid");
            Assert.Equal("", on.InputWrapReason);
            Assert.Equal("", Invariance.Difference(off.Mesh, on.Mesh));
        }
        static DMesh3 Sheet(Vector3d corner, Vector3d u, Vector3d v)
        {
            var m = new DMesh3();
            foreach (Vector3d p in new[] { corner, corner + u, corner + u + v, corner + v })
                m.AppendVertex(p);
            m.AppendTriangle(0, 1, 2);
            m.AppendTriangle(0, 2, 3);
            return m;
        }

        // a box beside the attic with a crack that is wider than the wrap's ball: the wrap would empty the box, so the grid result stays. A coarse
        // wrap goes in through a wide crack too, and then the fine one is not made
        [Theory]
        [InlineData(2.5, false, false)]
        [InlineData(0.5, true, false)]
        [InlineData(0, true, true)]
        public void AWrapThatEmptiesABody_IsNotTaken(double gap, bool made, bool taken)
        {
            DMesh3 box = Box(10, 0, 0, 14, 4, 4);
            DMesh3 m = Join(Attic(), gap > 0 ? Cracked(box, gap) : box);
            MeshRobustRepair off = Grid(m, MeshRobustRepair.InputWraps.None), on = Grid(m, MeshRobustRepair.InputWraps.GridFilledSpaces);
            Assert.True(off.Apply(), off.ResultReason);
            Assert.True(on.Apply(), on.ResultReason);
            Assert.True(Solid(off.Mesh, 4, 3, 4.5) && Solid(off.Mesh, 12, 2, 2));
            Assert.True(on.PhaseMilliseconds.ContainsKey("surface.try"), "the coarse wrap was made");
            Assert.Equal(made, on.PhaseMilliseconds.ContainsKey("surface.wrap"));
            Assert.Equal(taken ? MeshRobustRepair.InputWrapFilledSpace : "", on.InputWrapReason);
            Assert.True(Solid(on.Mesh, 12, 2, 2), "the box is solid");
            if (taken == false)
                Assert.Equal("", Invariance.Difference(off.Mesh, on.Mesh));
        }

        // the quick try saves time only: with it and without it the same results
        [Theory]
        [InlineData(0)] [InlineData(0.5)] [InlineData(1.6)] [InlineData(2.5)]
        public void TheCoarseTry_ChangesNoResult(double gap)
        {
            DMesh3 box = Box(10, 0, 0, 14, 4, 4), m = Join(Attic(), gap > 0 ? Cracked(box, gap) : box);
            MeshRobustRepair with = Grid(m, MeshRobustRepair.InputWraps.GridFilledSpaces), without = Grid(m, MeshRobustRepair.InputWraps.GridFilledSpaces);
            without.SurfaceWrapTry = 0;
            Assert.True(with.Apply() && without.Apply());
            Assert.False(without.PhaseMilliseconds.ContainsKey("surface.try"));
            Assert.Equal(without.InputWrapReason, with.InputWrapReason);
            Assert.Equal(without.ResultLosses, with.ResultLosses);
            Assert.Equal("", Invariance.Difference(without.Mesh, with.Mesh));
        }

        // the box without a strip of the given width along one edge of its top
        static DMesh3 Cracked(DMesh3 box, double gap)
        {
            AxisAlignedBox3d b = box.GetBounds();
            var m = new DMesh3();
            foreach (int t in box.TriangleIndices()) {
                if (box.GetTriNormal(t).z > 0.9)
                    continue;
                m.AppendTriangle(m.AppendVertex(box.GetTriVertex(t, 0)), m.AppendVertex(box.GetTriVertex(t, 1)), m.AppendVertex(box.GetTriVertex(t, 2)));
            }
            int p = m.AppendVertex(new Vector3d(b.Min.x + gap, b.Min.y, b.Max.z)), q = m.AppendVertex(new Vector3d(b.Max.x, b.Min.y, b.Max.z));
            int r = m.AppendVertex(b.Max), s = m.AppendVertex(new Vector3d(b.Min.x + gap, b.Max.y, b.Max.z));
            m.AppendTriangle(p, q, r);
            m.AppendTriangle(p, r, s);
            return m;
        }

        static readonly Lazy<DMesh3> Here = new Lazy<DMesh3>(() => {
            MeshRobustRepair r = Grid(Attic(), MeshRobustRepair.InputWraps.GridFilledSpaces);
            Assert.True(r.Apply());
            return r.Mesh;
        });

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void TheReplacement_IsTheSameInEveryFrame(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            MeshRobustRepair r = Grid(Invariance.Transformed(Attic(), sim), MeshRobustRepair.InputWraps.GridFilledSpaces);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(MeshRobustRepair.InputWrapFilledSpace, r.InputWrapReason);
            DMesh3 back = Invariance.MappedBack(r.Mesh, sim);
            Assert.False(Solid(back, 4, 3, 4.5));
            if (sim.IsExact)
                Assert.Equal("", Invariance.Difference(Here.Value, back));
        }

        // cancelled at any call after the grid result stands: that result, or the finished wrap
        [Theory]
        [InlineData(0.3)] [InlineData(0.6)] [InlineData(0.95)]
        public void Cancelled_LeavesTheGridResultOrTheWrap(double when)
        {
            int before = 0, total = 0;
            MeshRobustRepair off = Grid(Attic(), MeshRobustRepair.InputWraps.None), all = Grid(Attic(), MeshRobustRepair.InputWraps.GridFilledSpaces);
            off.CancelF = () => { System.Threading.Interlocked.Increment(ref before); return false; };
            all.CancelF = () => { System.Threading.Interlocked.Increment(ref total); return false; };
            Assert.True(off.Apply() && all.Apply());
            Assert.True(total > before + 10);
            int left = before + (int)((total - before) * when);
            MeshRobustRepair r = Grid(Attic(), MeshRobustRepair.InputWraps.GridFilledSpaces);
            r.CancelF = () => System.Threading.Interlocked.Decrement(ref left) < 0;
            Assert.True(r.Apply());
            Assert.Equal("", Invariance.Difference(r.InputWrapReason == "" ? off.Mesh : all.Mesh, r.Mesh));
        }
    }
}
