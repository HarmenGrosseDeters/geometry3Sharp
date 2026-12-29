using g3;
using gs;
using PrintPrep.Core.Canaries;
using PrintPrep.Core.Checks;
using PrintPrep.Core.Pipeline;
using Xunit;

namespace PrintPrep.Tests;

/// <summary>Small hollow spaces that the repair fills: which may stay, and what is told (#3248).</summary>
public class FilledHollowsTests
{
    private static DMesh3 Outward(DMesh3 m)
    {
        if (MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x < 0) m.ReverseOrientation();
        return m;
    }

    private static DMesh3 Block(double low, double high) => CanaryGenerators.CreateBox(low, low, low, high, high, high);

    // a block of 60 mm with a hollow ball in it and a bar across one side; the repair takes its coarse way and fills the ball
    private static (DMesh3 File, RepairResult Repair) FilledBall(double radius, int resolution)
    {
        DMesh3 file = Outward(Block(-30, 30)), ball = Outward(new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = 5 }.Generate().MakeDMesh());
        ball.ReverseOrientation();
        MeshTransforms.Translate(ball, 0.06, 0.12, 0);
        MeshEditor.Append(file, ball);
        MeshEditor.Append(file, Outward(CanaryGenerators.CreateBox(24, -6, -18, 36, 6, 18)));
        return (file, Coarse(file, resolution));
    }

    private static RepairResult Coarse(DMesh3 file, int resolution)
    {
        var noWallsBack = typeof(MeshRobustRepair).GetField("NoHollowsPutBack", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance)!;
        return RepairPipeline.Repair(file, null, print: true, r =>
        {
            (r.ExactResolve, r.SolidifyResolution) = (false, resolution);
            noWallsBack.SetValue(r, true);
        });
    }

    [Theory]
    [InlineData(0.6, 48, true, "")]             // under 1 mm3: nothing that a print shows
    [InlineData(3.0, 14, true, "shape_lost")]   // the check of the surface sees it
    [InlineData(14.4, 4, false, "")]            // 5 % of the solid: the repair itself is refused
    public void AFilledHollowSpaceIsJudgedAndNamed(double radius, int resolution, bool applied, string reason)
    {
        (DMesh3 file, RepairResult r) = FilledBall(radius, resolution);
        Assert.Equal((applied, 1), (r.Applied, r.HollowSpacesFilled));
        Assert.Equal(applied ? "" : MeshRobustRepair.HollowFilled, r.ResultReason);
        if (applied) Assert.Equal(reason, PrintableCheck.Judge(file, r.Mesh!, mmPerUnit: 1).Reason);
        FilledHollows.Space space = Assert.Single(r.Filled);
        Assert.False(space.MayBeOpen);
        Assert.InRange(space.Volume, 0.85 * Ball(radius), Ball(radius));
        Assert.True(space.Center.EpsilonEqual(new Vector3d(0.06, 0.12, 0), 1e-9), space.Center.ToString());

        static double Ball(double radius) => 4 * Math.PI / 3 * radius * radius * radius;
    }

    // a flat hollow space of a tilted block with a bar through its top; more than 1: it ends below the top
    private static DMesh3 Pocket(double half, double flat, double depth, double x = 10, int seed = 1)
    {
        var rnd = new Random(seed);
        DMesh3 file = Outward(Block(0, 60)), pocket = Outward(CanaryGenerators.CreateBox(-half, -half, -half * flat, half, half, half * flat));
        MeshEditor.Append(file, Outward(CanaryGenerators.CreateBox(20, 20, 40, 40, 40, 80)));
        pocket.ReverseOrientation();
        var turn = new Quaterniond(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
        turn.Normalize();
        MeshTransforms.Rotate(pocket, Vector3d.Zero, turn);
        MeshTransforms.Translate(pocket, x, 30, 60 - depth * pocket.GetBounds().Max.z);
        MeshEditor.Append(file, pocket);
        MeshTransforms.Rotate(file, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 10));
        return file;
    }

    [Theory]
    [InlineData(0.0005, 0.01, 1.5, true, false)]   // inside, a gap at rounding level: closed and told
    [InlineData(0.6, 0.05, 0.7, false, true)]      // a dent in the top, a triangle of its wall is missing: a print shows it, so it is not filled in silence
    public void APocketThatOpensToTheOutsideIsRefused_AlsoAfterThickening(double half, double flat, double depth, bool stays, bool open)
    {
        DMesh3 file = Pocket(half, flat, depth);
        if (open) file.RemoveTriangle(file.TriangleIndices().Last(), true, false);
        DMesh3 before = new(file);
        RepairResult r = RepairPipeline.RepairForPrint(file);
        Assert.Equal((stays, 1, open), (r.Applied, r.HollowSpacesFilled, Assert.Single(r.Filled).MayBeOpen));
        Assert.Equal(stays ? "" : MeshRobustRepair.HollowFilled, r.ResultReason);
        List<FilledHollows.Space> filled = [];
        Assert.Equal(stays, ThinWallCorrection.Cleaned(file, () => false, filled) != null);
        Assert.Equal(stays ? r.Filled : [], filled);
        Assert.True(before.IsSameMesh(file, true));   // the repair works on a copy
    }

    // A flatter dent with its whole wall, or without one of its narrow triangles (then a corner of it, 0.0024 mm deep, is closed). The repair filled it too, and the file was refused; since #4419 it keeps thin parts as the file has them, so nothing is filled and nothing is left to refuse
    [Theory]
    [InlineData(0.6, 0.002, 0.7, false, 0.99)]
    [InlineData(1.2, 0.002, 0.5, false, 0.99)]
    [InlineData(0.2, 0.005, 0.9, false, 0.99)]
    [InlineData(0.6, 0.002, 0.7, true, 0.85)]
    public void ADentThatTheRepairKeepsIsNotRefused(double half, double flat, double depth, bool open, double kept)
    {
        DMesh3 file = Pocket(half, flat, depth), whole = new(file);
        if (open) file.RemoveTriangle(file.TriangleIndices().Last(), true, false);
        RepairResult r = RepairPipeline.RepairForPrint(file);
        Assert.Equal((true, "", 0, 0), (r.Applied, r.ResultReason, r.HollowSpacesFilled, r.Filled.Count));
        AssertKept(r.Mesh!);
        List<FilledHollows.Space> filled = [];
        AssertKept(ThinWallCorrection.Cleaned(file, () => false, filled)!);
        Assert.Empty(filled);

        // the dent is empty: halfway between points of its two large faces (the last 12 triangles are its box), as far as they lie in the block
        void AssertKept(DMesh3 part)
        {
            DMesh3 wall = Smallest(whole);
            var rnd = new Random(1);
            var dent = new DMeshAABBTree3(wall, true);
            var other = new DMesh3(whole);
            foreach (int t in other.TriangleIndices().TakeLast(12).ToArray()) other.RemoveTriangle(t, true, false);
            var solid = new DMeshAABBTree3(other, true);
            var result = new DMeshAABBTree3(part, true);
            int inside = 0, empty = 0;
            for (int i = 0; i < 2000; i++)
            {
                Vector3d p = 0.5 * (OnWall() + OnWall());
                if (Math.Abs(dent.WindingNumber(p)) < 0.99 || solid.WindingNumber(p) < 0.5) continue;
                inside++;
                if (result.WindingNumber(p) < 0.5) empty++;
            }
            Assert.True(inside > 1000 && empty > kept * inside, empty + " of " + inside);

            Vector3d OnWall()
            {
                int t = rnd.Next(wall.MaxTriangleID);
                double u = rnd.NextDouble(), v = rnd.NextDouble();
                if (u + v > 1) (u, v) = (1 - u, 1 - v);
                return (1 - u - v) * wall.GetTriVertex(t, 0) + u * wall.GetTriVertex(t, 1) + v * wall.GetTriVertex(t, 2);
            }
        }
    }

    // the pocket alone, without its block and bar
    private static DMesh3 Smallest(DMesh3 with)
    {
        var pieces = new MeshConnectedComponents(with);
        pieces.FindConnectedT();
        return new DSubmesh3(with, pieces.Components.OrderBy(c => c.Indices.Max(t => with.GetTriBounds(t).DiagonalLength)).First().Indices).SubMesh;
    }

    // Most of the first one is outside the top. The repair left a part of these gaps empty, so they were not found and the file was refused; now they are closed, found and told
    [Fact]
    public void GapsAtRoundingLevelThatOpenToTheOutsideAreClosedAndTold()
    {
        foreach ((DMesh3 file, int gaps) in new[] { (Pocket(0.0005, 0.05, 0.3, x: 20, seed: 2), 1), (TwoGaps(0.02), 2) })
        {
            RepairResult r = RepairPipeline.RepairForPrint(file);
            Assert.Equal((true, gaps, gaps), (r.Applied, r.HollowSpacesFilled, r.Filled.Count));
            Assert.All(r.Filled, s => Assert.True(s.Thickness < 1e-5 * r.Mesh!.GetBounds().DiagonalLength && s.Volume < 1e-9, s.ToString()));
        }
    }

    // The library counts a filled space and its place is not found, so nobody could be told (the repair of a dent, asked for a file without it). A gap at rounding level that is found may not stand for it
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void WhatIsNotFoundMayNotStay(bool gap)
    {
        DMesh3 dented = Pocket(0.6, 0.05, 0.7), without = new(dented);
        foreach (int t in dented.TriangleIndices().TakeLast(12).ToArray()) without.RemoveTriangle(t, true, false);
        if (gap) MeshEditor.Append(without, Smallest(Pocket(0.0005, 0.02, 1.5)));
        dented.RemoveTriangle(dented.TriangleIndices().Last(), true, false);
        var repair = new MeshRobustRepair(dented) { RefuseFilledHollows = false };
        Assert.True(repair.Apply());
        Assert.Equal((1, 0), (repair.HollowSpacesFilled, repair.ThinHollowSpacesFilled));
        Assert.False(FilledHollows.MayStay(without, repair, out List<FilledHollows.Space> filled));
        Assert.Equal((gap ? 1 : 0, false), (filled.Count, filled.Any(s => s.MayBeOpen)));
        Assert.False(FilledHollows.TooMuch(without, repair.Mesh));
    }

    // A narrower second gap. The repair left a part of the first one empty, which was not found, and the file was refused; since #4419 it closes more of it. Both are at rounding level, are found and are told
    [Fact]
    public void TwoGapsAtRoundingLevelThatAreFoundAreClosedAndTold()
    {
        RepairResult r = RepairPipeline.RepairForPrint(TwoGaps(0.01));
        Assert.Equal((true, 2, 2), (r.Applied, r.HollowSpacesFilled, r.Filled.Count));
        Assert.All(r.Filled, s => Assert.True(s.Thickness < 1e-5 * r.Mesh!.GetBounds().DiagonalLength && s.Volume < 1e-9, s.ToString()));
    }

    private static DMesh3 TwoGaps(double secondFlat)
    {
        DMesh3 file = Pocket(0.0005, 0.05, 0.3, x: 20, seed: 2);
        MeshEditor.Append(file, Smallest(Pocket(0.0005, secondFlat, 1.5)));
        return file;
    }

    private static DMesh3 Minus(DMesh3 a, params DMesh3[] cuts)
    {
        foreach (DMesh3 cut in cuts)
        {
            var b = new ExactMeshBoolean(a, cut, ExactMeshBoolean.Operations.Difference);
            Assert.True(b.Compute());
            a = b.Result;
        }
        return a;
    }

    // A block takes the place of a hollow box. With walls under 0.4 mm its surface is near everywhere, so only the volume shows it
    [Theory]
    [InlineData(0.3, 0, "")]
    [InlineData(0.3, 0.5, "")]
    [InlineData(0.39, 0.5, "")]
    [InlineData(0.45, 0.5, "detail_lost")]
    [InlineData(2.0, 0.2, "shape_lost")]
    public void AHollowBoxDoesNotBecomeABlock(double wall, double hole, string bySurface)
    {
        DMesh3 block = Block(0, 60), box = Minus(block, Block(wall, 60 - wall));
        if (hole > 0) box = Minus(box, CanaryGenerators.CreateBox(30, 30, 59 - wall, 30 + hole, 30 + hole, 61));
        Assert.Equal(bySurface, PrintableCheck.Judge(box, block, mmPerUnit: 1).Reason);
        Assert.True(FilledHollows.TooMuch(box, block));
        Assert.False(FilledHollows.TooMuch(box, box));
        // the outer surface stored twice, and a speck far away
        DMesh3 twice = new(box), speck = new(box);
        MeshEditor.Append(twice, Outward(new DMesh3(block)));
        MeshEditor.Append(speck, Outward(Block(1e4, 1e4 + 0.01)));
        if (hole == 0) Assert.True(FilledHollows.TooMuch(twice, block));
        Assert.True(FilledHollows.TooMuch(speck, block));
        if (hole == 0) Assert.Equal((60 - 2 * wall) * (60 - 2 * wall) * (60 - 2 * wall), Assert.Single(FilledHollows.Find(speck, block)).Volume, 6);
    }

    // what a print shows: a small space with a channel to the outside is no hidden one, whatever its volume
    [Theory]
    [InlineData(0.3)]
    [InlineData(1.0)]
    [InlineData(5.0)]
    public void ASpaceThatIsOpenToTheOutsideMayNotBeFilled(double size)
    {
        DMesh3 block = Block(0, 60), closed = Minus(block, Block(20, 20 + size)), open = Minus(closed, CanaryGenerators.CreateBox(20, 20, 20 + size / 2, 20.2, 20.2, 61));
        Assert.Equal("shape_lost", PrintableCheck.Judge(open, block, mmPerUnit: 1).Reason);
        Assert.Equal(size > 1 ? "shape_lost" : "", PrintableCheck.Judge(closed, block, mmPerUnit: 1).Reason);
    }

    // a thin hollow box beside a block: the check of the surface cannot tell it from a solid one, whatever its share of the part
    [Theory]
    [InlineData(5, false)]
    [InlineData(15, true)]
    [InlineData(30, true)]
    public void AHollowBoxBesideABlockCountsToo(double side, bool tooMuch)
    {
        DMesh3 box = Block(70, 70 + side), hollow = Minus(box, Block(70.3, 69.7 + side)), file = Block(0, 60), part = Block(0, 60);
        MeshEditor.Append(file, hollow);
        MeshEditor.Append(part, box);
        Assert.Equal(tooMuch, FilledHollows.TooMuch(file, part));
        Assert.Equal((side - 0.6) * (side - 0.6) * (side - 0.6), Assert.Single(FilledHollows.Find(file, part)).Volume, 6);
    }

    // the sum counts, not the single space: 0.1 % of the block is 216 mm3, one of these spaces is 10.6 mm3
    [Theory]
    [InlineData(20, false)]
    [InlineData(30, true)]
    public void ManySmallSpacesCountTogether(int count, bool tooMuch)
    {
        DMesh3 block = Block(-30, 30), file = new(block);
        for (int i = 0; i < count; i++)
        {
            var at = new Vector3d(-20 + 10 * (i % 5), -20 + 10 * (i / 5 % 5), -5 + 10 * (i / 25));
            DMesh3 space = Outward(CanaryGenerators.CreateBox(at.x - 1.1, at.y - 1.1, at.z - 1.1, at.x + 1.1, at.y + 1.1, at.z + 1.1));
            space.ReverseOrientation();
            MeshEditor.Append(file, space);
        }
        Assert.Equal(count, FilledHollows.Find(file, block).Count);
        Assert.Equal(tooMuch, FilledHollows.TooMuch(file, block));
    }

    // a web file with 13,940 pieces took six minutes here, because the whole file was copied for each filled piece
    [Fact]
    public void ThousandsOfPiecesTakeNoCopyOfTheFileEach()
    {
        const int side = 10;
        DMesh3 block = Block(-30, 30), file = new(block);
        for (int i = 0; i < side * side * side; i++)
        {
            var at = 3.0 * new Vector3d(i % side - 4.5, i / side % side - 4.5, i / (side * side) - 4.5);
            DMesh3 space = Outward(CanaryGenerators.CreateBox(at.x - 1, at.y - 1, at.z - 1, at.x + 1, at.y + 1, at.z + 1));
            space.ReverseOrientation();
            MeshEditor.Append(file, space);
        }
        var clock = System.Diagnostics.Stopwatch.StartNew();
        List<FilledHollows.Space> found = FilledHollows.Find(file, block);
        double seconds = clock.Elapsed.TotalSeconds;
        Assert.Equal(side * side * side, found.Count);
        Assert.All(found, s => Assert.True(!s.MayBeOpen && Math.Abs(s.Volume - 8) < 1e-9));
        Assert.True(seconds < 10, $"{seconds:F1} s");
    }

    // Two hollow spaces that touch in a part of a face. In the first block the boxes of the triangles that cross share only a face, in the second points of one wall lie on
    // the other. Each space is asked alone, so one of two can read as closed; one that is open keeps the repair from being accepted.
    [Theory]
    [InlineData(0, 4, -2, 4, 8, 0, -6, 4, -2, 0, 5, 4, false)]
    [InlineData(0, -1, 6, 4, 4, 9, 0, 4, 0, 3, 8, 6, true)]
    public void ASpaceThatTouchesAnotherMayBeOpen(double a, double b, double c, double d, double e, double f, double g, double h, double i, double j, double k, double l, bool both)
    {
        DMesh3 block = Block(-8, 8), file = new(block);
        foreach (DMesh3 space in new[] { CanaryGenerators.CreateBox(a, b, c, d, e, f), CanaryGenerators.CreateBox(g, h, i, j, k, l) })
        {
            Outward(space).ReverseOrientation();
            MeshEditor.Append(file, space);
        }
        List<FilledHollows.Space> found = FilledHollows.Find(file, block);
        Assert.Equal(2, found.Count);
        Assert.True(found[0].MayBeOpen);
        if (both) Assert.True(found[1].MayBeOpen);
    }

    // a thin plate with a flat hollow space: the walls grow through it, and the union of them closes it
    [Fact]
    public void AHollowThatTheThickeningClosesIsNamed()
    {
        static DMesh3 Plate(Vector3d center, Vector3d half, int n) => Outward(new GridBox3Generator { Box = new Box3d(center, half), EdgeVertices = n, NoSharedVertices = false }.Generate().MakeDMesh());
        DMesh3 file = Plate(Vector3d.Zero, new Vector3d(30, 30, 0.175), 31), hollow = Plate(new Vector3d(1, 2, 0), new Vector3d(4, 4, 0.025), 11);
        hollow.ReverseOrientation();
        MeshEditor.Append(file, hollow);
        PartPreparation.Result r = PartPreparation.Prepare(file);
        Assert.True(r.Printable, r.Message);
        Assert.True(new DMeshAABBTree3(r.Part!, true).FastWindingNumber(r.Scale * new Vector3d(1, 2, 0) + r.Moved) > 0.5);
        Assert.Contains("1 hollow space inside is filled, 3.2 mm3 in all: 3.2 mm3 at (1, 2, 0)", r.Message);
    }

    // two flat hollow spaces above each other, closer than a wall is thick: both are closed, so both are named
    [Fact]
    public void HollowsCloseTogetherThatTheThickeningClosesAreAllNamed()
    {
        static DMesh3 Plate(Vector3d center, Vector3d half, int n) => Outward(new GridBox3Generator { Box = new Box3d(center, half), EdgeVertices = n, NoSharedVertices = false }.Generate().MakeDMesh());
        DMesh3 file = Plate(Vector3d.Zero, new Vector3d(30, 30, 0.18), 31);
        foreach (double z in new[] { -0.06, 0.06 })
        {
            DMesh3 hollow = Plate(new Vector3d(1, 2, z), new Vector3d(4, 4, 0.02), 11);
            hollow.ReverseOrientation();
            MeshEditor.Append(file, hollow);
        }
        PartPreparation.Result r = PartPreparation.Prepare(file);
        Assert.True(r.Printable, r.Message);
        Assert.Contains("2 hollow spaces inside are filled, 5.12 mm3 in all", r.Message);
    }

    // a hollow ball with a loose core, and a gap at rounding level: the gap may not stand for the ball
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void AHollowWithACoreIsNamed_AlsoBesideAGap(bool gap)
    {
        DMesh3 file = Outward(Block(-30, 30)), ball = Outward(new Sphere3Generator_NormalizedCube { Radius = 0.8, EdgeVertices = 5 }.Generate().MakeDMesh()), core = new(ball);
        MeshTransforms.Scale(core, 0.4);
        ball.ReverseOrientation();
        MeshEditor.Append(ball, core);
        MeshTransforms.Translate(ball, 5.06, 3.12, 0);
        MeshEditor.Append(file, ball);
        MeshEditor.Append(file, Outward(CanaryGenerators.CreateBox(24, -6, -18, 36, 6, 18)));
        if (gap)
        {
            DMesh3 flat = Outward(CanaryGenerators.CreateBox(-10, -10, -10, -9, -9, -9.9998));
            flat.ReverseOrientation();
            MeshEditor.Append(file, flat);
        }
        RepairResult r = Coarse(file, 48);
        Assert.True(r.Applied, r.ResultReason);
        Assert.Equal(gap ? 2 : 1, r.HollowSpacesFilled);
        Assert.Equal(gap ? 2 : 1, r.Filled.Count);
        Assert.Contains(r.Filled, s => s.Center.EpsilonEqual(new Vector3d(5.06, 3.12, 0), 1e-9) && s.Volume > 1);
    }

    // a slot from the top into a hollow space, between its corners, edge middles and triangle centres
    [Theory]
    [InlineData(0.1)]
    [InlineData(0.4)]
    public void ANarrowOpeningIsSeen(double width)
    {
        DMesh3 block = Block(0, 60), file = Minus(block, CanaryGenerators.CreateBox(30.6, 30.3, 59.1, 30.6 + width, 30.3 + width, 61)), hollow = Outward(CanaryGenerators.CreateBox(30, 30, 57.9, 31.6, 31.6, 59.5));
        hollow.ReverseOrientation();
        MeshEditor.Append(file, hollow);
        Assert.True(Assert.Single(FilledHollows.Find(file, block)).MayBeOpen);
    }

    // the opening is a channel with a surface of its own, turned inward like the space
    [Theory]
    [InlineData(1.0, 0.2)]
    [InlineData(1.5, 0.27)]
    public void AChannelToTheOutsideIsSeen(double size, double width)
    {
        DMesh3 block = Block(0, 60), file = new(block);
        foreach (DMesh3 empty in new[] { CanaryGenerators.CreateBox(30, 30, 30, 30 + size, 30 + size, 30 + size), CanaryGenerators.CreateBox(30.55, 30.3, 30.4 + size / 2, 30.55 + width, 30.3 + width, 61) })
        {
            DMesh3 wall = Outward(empty);
            wall.ReverseOrientation();
            MeshEditor.Append(file, wall);
        }
        Assert.Contains(FilledHollows.Find(file, block), s => s.MayBeOpen && s.Center.EpsilonEqual((30 + size / 2) * Vector3d.One, 1e-9));
    }

    // two specks far apart: almost no point meets the part, so nobody can say how much of it was empty
    [Fact]
    public void TooFewPointsRefuse()
    {
        DMesh3 file = Outward(CanaryGenerators.CreateBox(0, 0, 0, 0.1, 0.1, 0.1));
        MeshEditor.Append(file, Outward(CanaryGenerators.CreateBox(100, 100, 100, 100.1, 100.1, 100.1)));
        Assert.True(FilledHollows.TooMuch(file, new DMesh3(file)));
    }

    // a second solid in the block pokes into the hollow space: its surface crosses the wall, but nothing opens (real files are often like this)
    [Theory]
    [InlineData(0.1)]
    [InlineData(1.0)]
    public void ASolidThatCrossesTheWallIsNoOpening(double width)
    {
        DMesh3 block = Block(0, 60), file = new(block), hollow = Outward(CanaryGenerators.CreateBox(30, 30, 30, 32, 32, 32));
        hollow.ReverseOrientation();
        MeshEditor.Append(file, hollow);
        MeshEditor.Append(file, Outward(CanaryGenerators.CreateBox(30.6, 30.3, 31.5, 30.6 + width, 30.3 + width, 40)));
        Assert.False(Assert.Single(FilledHollows.Find(file, block)).MayBeOpen);
    }

    [Fact]
    public void TheMessageSaysWhatWasFilled()
    {
        Assert.Equal("", PartPreparation.Filled([]));
        Assert.Equal(" 1 hollow space inside is filled, 0.5 mm3 in all: 0.5 mm3 at (1, 2.5, -3) (places in the file).", PartPreparation.Filled([(0.5, new Vector3d(1, 2.5, -3))]));
        Assert.Equal(" 2 hollow spaces inside are filled, 1.5 mm3 in all: 1 mm3 at (0, 0, 0), 0.5 mm3 at (1, 1, 1) (places in the file). 1 gap inside, at most 1 / 100,000 of the part thick, is closed.",
            PartPreparation.Filled([(0.5, Vector3d.One), (1, Vector3d.Zero)], gaps: 1));
        Assert.Contains(" and 2 smaller (", PartPreparation.Filled(Enumerable.Repeat((0.5, Vector3d.One), 12).ToList()));
    }

    // the whole way: the place is in the file's units although the part is scaled to mm
    [Fact]
    public void PrepareNamesTheFilledSpace()
    {
        DMesh3 file = Pocket(0.0005, 0.01, 1.5);
        PartPreparation.Result r = PartPreparation.Prepare(file, 160);
        Assert.True(r.Printable, r.Message);
        Vector3d at = Assert.Single(RepairPipeline.RepairForPrint(file).Filled).Center;
        Assert.Contains(string.Create(System.Globalization.CultureInfo.InvariantCulture, $"at ({at.x:G5}, {at.y:G5}, {at.z:G5})"), r.Message);
    }

    // a flat gap at rounding level that another body crosses: where only a sixth of it is free, the repair closes it. The library counts it as no hollow space, so its mark has to name it.
    // Where half of it is free, that half stays empty (#4576), and nothing is named
    [Theory]
    [InlineData(0.03, 0.003, 20.015, true)]
    [InlineData(0.1, 0.003, 20.05, true)]
    [InlineData(0.03, 0.003, 20, false)]
    [InlineData(0.02, 0.004, 20, false)]
    [InlineData(0.6, 0.05, 10, false)]
    public void PrepareNamesANarrowGapThatIsClosed(double half, double flat, double x, bool closed)
    {
        DMesh3 file = Pocket(half, flat, 1.5, x);
        RepairResult repair = RepairPipeline.RepairForPrint(file);
        Assert.True(repair.Applied, repair.ResultReason);
        Assert.Equal(0, repair.HollowSpacesFilled);
        Assert.Equal(closed, repair.NarrowSpaceFilled);
        DMesh3 result = repair.Mesh!;
        double gap = 8 * half * half * half * flat, empty = 60 * 60 * 60 + 20 * 20 * 20 - MeshMeasurements.VolumeArea(result, result.TriangleIndices(), result.GetVertex).x;
        Assert.InRange(empty / gap, closed ? -0.01 : 0.49, closed ? 0.01 : 1.01);
        PartPreparation.Result r = PartPreparation.Prepare(file, 160);
        Assert.True(r.Printable, r.Message);
        Assert.Equal(closed, r.Message.Contains(PartPreparation.NarrowSpace));
    }
}
