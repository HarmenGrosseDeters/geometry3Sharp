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
        var noWallsBack = typeof(MeshRobustRepair).GetField("NoHollowsPutBack", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance)!;
        return (file, RepairPipeline.Repair(file, null, print: true, r =>
        {
            (r.ExactResolve, r.SolidifyResolution) = (false, resolution);
            noWallsBack.SetValue(r, true);
        }));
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
    [InlineData(0.6, 0.002, 0.7, false, true)]     // a dent in the top: a print shows it, so it is not filled in silence
    public void APocketThatOpensToTheOutsideIsRefused_AlsoAfterThickening(double half, double flat, double depth, bool stays, bool open)
    {
        DMesh3 file = Pocket(half, flat, depth), before = new(file);
        RepairResult r = RepairPipeline.RepairForPrint(file);
        Assert.Equal((stays, 1, open), (r.Applied, r.HollowSpacesFilled, Assert.Single(r.Filled).MayBeOpen));
        Assert.Equal(stays ? "" : MeshRobustRepair.HollowFilled, r.ResultReason);
        List<FilledHollows.Space> filled = [];
        Assert.Equal(stays, ThinWallCorrection.Cleaned(file, () => false, filled) != null);
        Assert.Equal(stays ? r.Filled : [], filled);
        Assert.True(before.IsSameMesh(file, true));   // the repair works on a copy
    }

    // most of it is outside the top: the library counts it, its place is not found, so nobody could be told
    [Fact]
    public void WhatIsNotFoundIsRefused()
    {
        RepairResult r = RepairPipeline.RepairForPrint(Pocket(0.0005, 0.05, 0.3, x: 20, seed: 2));
        Assert.Equal((false, 1, 0), (r.Applied, r.HollowSpacesFilled, r.Filled.Count));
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
}
