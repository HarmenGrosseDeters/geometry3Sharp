using g3;
using gs;
using PrintPrep.Core;
using PrintPrep.Core.Canaries;
using PrintPrep.Core.Checks;
using PrintPrep.Core.Oracles;
using PrintPrep.Core.Pipeline;
using PrintPrep.Core.Reporting;
using Xunit;

namespace PrintPrep.Tests;

/// <summary>#3248: holes on material, the status Unusable, and the definition of "printable".</summary>
public sealed class UsabilityTests
{
    private static readonly PipelineParameters Coarse = new()
    {
        WallThicknessRatio = 0.03, LayerHeightRatio = 0.08, MaxLayers = 12, ExtrusionWidthRatio = 0.005, PerimeterCount = 3,
        InfillSpacingRatio = 0.04, OverhangMaxDeg = 45.0, OffsetRelativeCellSize = 0.5, PerModelTimeoutSeconds = 60.0, SingleOpPerfFlagSeconds = 20.0
    };
    private static readonly PreregistrationConfig Config = new() { RunId = "usability-unit", LockedBeforeThingi10K = true, Parameters = Coarse };

    private static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1) => CanaryGenerators.CreateBox(x0, y0, z0, x1, y1, z1);

    private static DMesh3 Bool(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations op)
    {
        var p = new SolidBooleanPipeline(a, b, op) { PreventSelfIntersections = true };
        Assert.True(p.Compute(), p.Error);
        return p.Result;
    }

    private static DMesh3 Append(DMesh3 a, DMesh3 b)
    {
        var m = new DMesh3(a);
        MeshEditor.Append(m, b);
        return m;
    }

    private static DMesh3 Part(string name) => name switch
    {
        "block" => Box(0, 0, 0, 60, 40, 30),
        "tube" => Bool(Box(0, 0, 0, 60, 60, 40), Box(18, 18, -1, 42, 42, 41), ExactMeshBoolean.Operations.Difference),
        "bracket" => Bool(Box(0, 0, 0, 80, 40, 12), Box(0, 0, 10, 12, 40, 70), ExactMeshBoolean.Operations.Union),
        "table" => CanaryGenerators.CreateTable(),
        _ => throw new ArgumentException(name)
    };

    private static Stage2Record Run(DMesh3 m, FixturePlacementMode mode = FixturePlacementMode.OnMaterial) =>
        Stage2Runner.RunMesh("unit", "unit", m, Config, 8, mode);

    [Theory]
    [InlineData("block")]
    [InlineData("tube")]
    [InlineData("bracket")]
    [InlineData("table")]
    public void OnMaterial_OpensTheCavity(string part)
    {
        Stage2Record rec = Run(Part(part));
        Assert.True(rec.Overall == CheckStatus.Pass, $"{rec.Overall} {rec.FailureSignature} {string.Join(",", rec.UsabilityIssues)}");
        Assert.Equal(1, rec.Cavities);
        Assert.True(rec.DrainHoles >= 1);
        Assert.Equal((0, 0, 0), (rec.SealedCavities, rec.LoosePiecesHollow, rec.LoosePiecesDrain));
        Assert.True(rec.Printable, rec.NotPrintableReason);
    }

    [Fact]
    public void SolidOnly_GivesTheSameVerdictWithoutTheChain()
    {
        Stage2Record full = Run(Part("block")), solid = Stage2Runner.RunMesh("unit", "unit", Part("block"), Config, 8, solidOnly: true);
        Assert.Equal((CheckStatus.Skip, CheckStatus.Skip), (solid.Overall, solid.HollowStatus));
        Assert.True(solid.Printable);
        Assert.Equal((full.ThinAreaSolid, full.InputSurfaceKeptFine, full.Parts), (solid.ThinAreaSolid, solid.InputSurfaceKeptFine, solid.Parts));
        Assert.NotEqual("", solid.RepairPath);
    }

    // the known-bad case: the first version's placement, which reported these two as Pass
    [Theory]
    [InlineData("tube", "sealed_cavity")]
    [InlineData("table", "sealed_cavity")]
    public void BoundingBoxCentre_IsReportedUnusable(string part, string issue)
    {
        Stage2Record rec = Run(Part(part), FixturePlacementMode.BoundingBoxCentre);
        Assert.Equal(CheckStatus.Unusable, rec.Overall);
        Assert.Contains(issue, rec.UsabilityIssues);
        Assert.True(rec.Printable, rec.NotPrintableReason);   // the solid itself is fine
    }

    [Fact]
    public void TwoParts_GetAHoleEach()
    {
        DMesh3 two = Append(Box(0, 0, 0, 40, 40, 40), Box(60, 0, 0, 90, 30, 30));
        Stage2Record rec = Run(two);
        Assert.Equal(2, rec.Cavities);
        Assert.Equal(0, rec.SealedCavities);
        Assert.Equal(CheckStatus.Pass, rec.Overall);
        Assert.Equal((2, 0), (rec.Parts, rec.PartsOffBed));
    }

    [Fact]
    public void ACavityThatNoShortHoleReaches_IsReported()
    {
        const double wall = 6.0;
        DMesh3 block = Box(0, 0, 0, 80, 80, 80);
        // 50 of material below the floor: the limit is 4 walls
        DrainPlan deep = FixturePlacement.PlanDrainHoles(block, Box(10, 10, 50, 70, 70, 74), wall);
        Assert.Equal((1, 1, 0), (deep.Cavities, deep.CavitiesWithoutHole, deep.Holes.Count));
        // a hole from the upper cavity would end in the lower one
        DrainPlan stacked = FixturePlacement.PlanDrainHoles(block, Append(Box(6, 6, 6, 74, 74, 14), Box(10, 10, 20, 70, 70, 74)), wall);
        Assert.Equal((2, 1), (stacked.Cavities, stacked.CavitiesWithoutHole));
        Assert.All(stacked.Holes, h => Assert.True(h.ZTop < 14));
    }

    [Theory]
    [InlineData(-10)]
    [InlineData(10)]
    public void Placement_IsTheSameInAPowerOfTwoFrame(int k)
    {
        DMesh3 outer = Part("bracket"), scaled = ScaleInvarianceOracle.ScaleByPowerOfTwo(outer, k);
        const double wall = 2.0;
        DMesh3 inner = Box(2, 2, 2, 78, 38, 10), innerScaled = ScaleInvarianceOracle.ScaleByPowerOfTwo(inner, k);
        DrainPlan a = FixturePlacement.PlanDrainHoles(outer, inner, wall), b = FixturePlacement.PlanDrainHoles(scaled, innerScaled, Math.ScaleB(wall, k));
        Assert.Equal(2, a.Holes.Count);
        Assert.Equal(a.Holes, b.Holes.Select(h => new DrainHole(
            new Vector2d(Math.ScaleB(h.CenterXY.x, -k), Math.ScaleB(h.CenterXY.y, -k)), Math.ScaleB(h.ZBottom, -k), Math.ScaleB(h.ZTop, -k), Math.ScaleB(h.Radius, -k))));
    }

    // --- printable

    private static PrintableCheck.Result Judge(DMesh3 input, DMesh3 repaired) => PrintableCheck.Judge(input, repaired);

    [Fact]
    public void Printable_CubeAndSharpWedge()
    {
        Assert.True(Judge(Box(0, 0, 0, 40, 40, 40), Box(0, 0, 0, 40, 40, 40)).Printable);
        // a knife edge of 20 degrees has thin material at its tip only: the 5 % allowance covers it
        var w = new DMesh3();
        foreach (var (x, y, z) in new (double, double, double)[] { (0, 0, 0), (40, 0, 0), (0, 0, 14.56), (0, 40, 0), (40, 40, 0), (0, 40, 14.56) }) w.AppendVertex(new Vector3d(x, y, z));
        foreach (var (a, b, c) in new[] { (0, 1, 2), (3, 5, 4), (0, 3, 4), (0, 4, 1), (1, 4, 5), (1, 5, 2), (2, 5, 3), (2, 3, 0) }) w.AppendTriangle(a, b, c);
        PrintableCheck.Result r = Judge(w, w);
        Assert.True(r.Printable, r.Reason);
        Assert.InRange(r.ThinArea, 0.001, PrintableCheck.MaxThinArea);
    }

    [Theory]
    [InlineData(0.2, "too_thin")]
    [InlineData(0.6, "")]
    public void Printable_PlateDependsOnTheNozzleWidth(double thickness, string reason)
    {
        DMesh3 plate = Box(0, 0, 0, 80, 60, thickness);
        PrintableCheck.Result r = Judge(plate, plate);
        Assert.Equal(reason, r.Reason);
        Assert.False(r.Rescaled);
    }

    [Theory]
    [InlineData(0.05)]   // metres: 50 mm
    [InlineData(5000.0)]
    public void Printable_AnUnlikelySizeIsReadAs100mm(double side)
    {
        PrintableCheck.Result r = Judge(Box(0, 0, 0, side, side, side), Box(0, 0, 0, side, side, side));
        Assert.True(r.Printable, r.Reason);
        Assert.True(r.Rescaled);
        Assert.Equal(PrintableCheck.FallbackSizeMm, r.SizeMm);
    }

    [Fact]
    public void Printable_ALostOrAddedPartIsAShapeChange()
    {
        DMesh3 body = Box(0, 0, 0, 40, 40, 40), post = Box(18, 18, 45, 22, 22, 60), both = Append(body, post);
        Assert.Equal("shape_lost", Judge(both, body).Reason);
        DMesh3 big = Append(body, Box(50, 0, 0, 80, 30, 30));
        Assert.Equal("shape_added", Judge(body, big).Reason);
        Assert.True(Judge(both, both).Printable);
        Assert.Equal((2, 1), (Judge(both, both).Parts, Judge(both, both).PartsOffBed));
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(false, true)]
    [InlineData(true, false)]
    [InlineData(true, true)]
    public void Printable_ALostHalfCountsWhateverTheDirectionOfTheParts(bool reverseA, bool reverseB)
    {
        // two overlapping spheres, each with a small hole, as models 51450 and 60745: the volume ratings read an inside-out open part as empty
        DMesh3 a = CanaryGenerators.CreateIcosphere(20, 3, Vector3d.Zero), b = CanaryGenerators.CreateIcosphere(20, 3, new Vector3d(25, 0, 0));
        DMesh3 union = Bool(a, b, ExactMeshBoolean.Operations.Union);
        DMesh3 OpenPart(DMesh3 m, double side, bool reverse)
        {
            var open = new DMesh3(m);
            open.RemoveTriangle(open.TriangleIndices().MaxBy(t => side * open.GetTriCentroid(t).x));
            if (reverse) open.ReverseOrientation();
            return open;
        }
        DMesh3 input = Append(OpenPart(a, -1, reverseA), OpenPart(b, 1, reverseB));
        PrintableCheck.Result lost = Judge(input, a), right = Judge(input, union);
        Assert.Equal("shape_lost", lost.Reason);
        Assert.InRange(lost.VisibleKept, 0.4, 0.7);
        Assert.InRange(right.VisibleKept, 0.98, 1.0);   // a little of the hidden part is seen through the holes
        // known limit: with opposite directions the winding numbers cancel where the parts overlap, the hidden surface counts as outer, and
        // the right result is refused. The check errs towards "not printable" there
        Assert.Equal(reverseA == reverseB ? "" : "shape_lost", right.Reason);
    }

    private static SizeCorrection.Result? Try(DMesh3 input, DMesh3 part) => SizeCorrection.Try(input, part, Judge(input, part));

    [Fact]
    public void SizeCorrection_ScalesAThinPartToTheSmallestSizeThatWorks()
    {
        DMesh3 plate = Box(0, 0, 0, 50, 50, 0.23);   // 0.4 / 0.23 * 50 = 86.96
        Assert.Equal(new SizeCorrection.Result(true, "", 87), Try(plate, plate)! with { Part = null });
        // in other units (0.05 units are read as 100 mm): 100 * 0.4 / 0.46 is less than 100, so nothing to do; half as thick needs twice the size
        DMesh3 small = Box(0, 0, 0, 0.05, 0.05, 0.00023), thinner = Box(0, 0, 0, 0.05, 0.05, 0.000115);
        Assert.Null(Try(small, small));
        Assert.Equal(new SizeCorrection.Result(true, "", 174), Try(thinner, thinner)! with { Part = null });
        // more than 200 mm needed: not corrected, the size is still told
        DMesh3 foil = Box(0, 0, 0, 50, 50, 0.0801);
        Assert.Equal(new SizeCorrection.Result(false, "too_thin", 250), Try(foil, foil));
    }

    [Fact]
    public void SizeCorrection_KeepsTheLimitsForTheScaledPart()
    {
        // 3 % of the area is 0.1 mm thick and may stay thin, the 12 % with 0.3 mm decide: 60 * 0.4 / 0.3 = 80 mm
        DMesh3 mixed = Append(Append(Box(0, 0, 0, 30, 30, 30), Box(40, 0, 0, 60, 20, 0.3)), Box(40, 25, 0, 50, 35, 0.1));
        Assert.Equal(new SizeCorrection.Result(true, "", 81), Try(mixed, mixed)! with { Part = null });
        // the shape limit is 0.4 mm of the scaled part: a side moved by 0.3 mm is kept at 50 mm, and moves 0.52 mm at 87 mm
        DMesh3 wall = Append(Box(0, 0, 0, 50, 50, 0.23), Box(0, 0, 5, 50, 50, 5.23));
        DMesh3 moved = Append(Box(0, 0, 0, 50, 50, 0.23), Box(0, 0, 5.3, 50, 50, 5.53));
        Assert.Equal("too_thin", Judge(wall, moved).Reason);
        Assert.Equal(new SizeCorrection.Result(false, "detail_lost", 87), Try(wall, moved));
        // nothing else is touched
        Assert.Null(Try(Box(0, 0, 0, 40, 40, 40), Box(0, 0, 0, 40, 40, 40)));
        Assert.Null(Try(Box(0, 0, 0, 50, 50, 0.23), Box(0, 0, 0, 20, 20, 0.2)));   // thin, but the shape is lost first
    }

    [Fact]
    public void ThinWallCorrection_GrowsOnlyTheThinWall()
    {
        // a thick block with a fin of 0.2 mm on it, one body
        DMesh3 part = Bool(Box(0, 0, 0, 40, 40, 10), Box(10, 20, 5, 30, 20.2, 40), ExactMeshBoolean.Operations.Union);
        Assert.Equal("too_thin", Judge(part, part).Reason);
        DMesh3 thick = ThinWallCorrection.Thicken(part, 0.4, () => false)!;
        PrintableCheck.Result r = Judge(part, thick);
        Assert.Equal("", r.Reason);
        // the fin is 0.42 mm thick now, everything else is where it was
        Assert.Equal(40 * 40 * 10 + 20 * 30 * 0.42, MeshMeasurements.VolumeArea(thick, thick.TriangleIndices(), thick.GetVertex).x, 0);
        AxisAlignedBox3d b = thick.GetBounds();
        Assert.True(b.Min.EpsilonEqual(Vector3d.Zero, 1e-3) && b.Max.EpsilonEqual(new Vector3d(40, 40, 40), 1e-3), b.ToString());
    }

    [Theory]
    [InlineData(0.02)]    // file units: the block is 0.8 large and read as 100 mm
    [InlineData(1.0)]
    [InlineData(1.5)]
    public void ThinWallCorrection_IsJudgedAtTheSizeOfTheFile(double scale)
    {
        DMesh3 plate = Box(0, 0, 0, 40 * scale, 40 * scale, 0.04 * scale);
        PrintableCheck.Result asIs = Judge(plate, plate);
        Assert.Equal(("", "faces"), (ThinWallCorrection.Try(plate, plate, asIs)!.Reason, ThinWallCorrection.Try(plate, plate, asIs)!.By));
        Assert.Null(ThinWallCorrection.Try(plate, plate, asIs with { Reason = "shape_lost" }));
    }

    [Fact]
    public void ThinWallCorrection_TheOffsetIsAsWideAsTheThinWallsNeed()
    {
        // the second attempt on its own: walls of 0.2 mm get 0.42 mm, so every side moves by 0.11 mm
        DMesh3 part = Append(Box(0, 0, 0, 14, 4, 3), Box(0, 0, 4, 8, 4, 4.2));
        ThinWallCorrection.Result r = ThinWallCorrection.Try(part, part, Judge(part, part), ["offset"])!;
        Assert.Equal(("", "offset"), (r.Reason, r.By));
        Assert.True(Judge(part, r.Part!).Printable);
        Assert.Equal(14.22, r.Part!.GetBounds().Width, 1);
        Assert.Equal(4.31, r.Part!.GetBounds().Max.z, 1);
    }

    [Fact]
    public void ThinWallCorrection_KeepsTheCavityOfNestedThinShells()
    {
        // two boxes with walls of 0.1 mm, one 0.1 mm inside the other: they grow into one wall around the cavity
        static DMesh3 Shell(double a) => Append(Box(a, a, a, 40 - a, 40 - a, 40 - a), Reversed(Box(a + 0.1, a + 0.1, a + 0.1, 39.9 - a, 39.9 - a, 39.9 - a)));
        static DMesh3 Reversed(DMesh3 m) { m.ReverseOrientation(); return m; }

        DMesh3 part = Append(Shell(0), Shell(0.2)), thick = ThinWallCorrection.Thicken(part, 0.4, () => false)!;
        PrintableCheck.Result r = Judge(part, thick);
        Assert.Equal(("", 1, 1), (r.Reason, r.Parts, r.Voids));
        Assert.Null(ThinWallCorrection.Thicken(part, 0.4, () => true));
    }

    [Fact]
    public void ThinWallCorrection_StopsWhenTheShapeIsGone()
    {
        // walls of 0.02 mm at 6 mm have to grow by three times the way the shape may change by; at 60 mm the same way is allowed
        static DMesh3 Comb(double size)
        {
            DMesh3 comb = Box(0, 0, 0, size, size, 0.02);
            for (int i = 1; i <= 4; i++) comb = Append(comb, Box(0, 0, i * size / 5, size, size, i * size / 5 + 0.02));
            return comb;
        }
        DMesh3 small = Comb(6), large = Comb(60);
        DMesh3 smallGrown = ThinWallCorrection.Thicken(small, 0.4, () => false)!, largeGrown = ThinWallCorrection.Thicken(large, 0.4, () => false)!;
        Assert.True(ThinWallCorrection.ShapeIsGone(small, small, smallGrown, 1));
        Assert.False(ThinWallCorrection.ShapeIsGone(large, large, largeGrown, 1));

        // less than 95 % of the input's surface, as the check itself measures it: a cube of 40 mm and a second part that is gone
        static DMesh3 WithCube(double size) => Append(Box(0, 0, 0, 40, 40, 40), Box(60, 0, 0, 60 + size, size, size));
        DMesh3 cube = Box(0, 0, 0, 40, 40, 40);
        Assert.False(ThinWallCorrection.ShapeIsGone(WithCube(6), WithCube(6), cube, 1));     // 2 % of the surface
        Assert.True(ThinWallCorrection.ShapeIsGone(WithCube(14), WithCube(14), cube, 1));    // 11 %
        Assert.False(ThinWallCorrection.ShapeIsGone(WithCube(6), WithCube(14), cube, 1));   // only the first, cheap question says so

        // the correction asks it: 9 mm, half of it 0.02 mm thick, which later rounds would only resolve into another shape
        DMesh3 step = Box(0, 0, 0, 9, 9, 1);
        foreach (int v in step.VertexIndices())
        {
            Vector3d p = step.GetVertex(v);
            if (p.z > 0.5) step.SetVertex(v, new Vector3d(p.x, p.y, p.x < 4.5 ? 0.02 : 0.45));
        }
        Assert.Equal("not_resolved", ThinWallCorrection.Try(step, step, Judge(step, step), ["faces"])!.Reason);

        // asked before each further round, and the answer ends it
        DMesh3 plate = Box(0, 0, 0, 40, 40, 0.1);
        int asked = 0;
        Assert.NotNull(ThinWallCorrection.Thicken(plate, 0.4, () => false, _ => { asked++; return true; }));    // one round is enough: not asked
        Assert.Equal(0, asked);
        DMesh3 needsMore = NeedsTwoRounds();
        Assert.NotNull(ThinWallCorrection.Thicken(needsMore, 0.4, () => false, _ => { asked++; return false; }));
        Assert.InRange(asked, 1, 3);
        asked = 0;
        Assert.Null(ThinWallCorrection.Thicken(needsMore, 0.4, () => false, _ => { asked++; return true; }));
        Assert.Equal(1, asked);
    }

    // a wedge with a thin edge, in few faces: a face takes the mean of its samples, so the first round leaves a part of it thin
    private static DMesh3 NeedsTwoRounds()
    {
        DMesh3 m = Box(0, 0, 0, 40, 40, 1);
        foreach (int v in m.VertexIndices())
        {
            Vector3d p = m.GetVertex(v);
            if (p.z > 0.5) m.SetVertex(v, new Vector3d(p.x, p.y, p.x < 20 ? 0.02 : 0.6));
        }
        return m;
    }

    [Fact]
    public void ThinWallCorrection_UnitesWallsThatGrowIntoEachOther()
    {
        DMesh3 pair = Append(Box(0, 0, 0, 40, 40, 0.1), Box(0, 0, 0.2, 40, 40, 0.3));
        DMesh3 thick = ThinWallCorrection.Thicken(pair, 0.4, () => false)!;
        Assert.Equal(("", 1), (Judge(pair, thick).Reason, Judge(pair, thick).Parts));
    }

    private static DMesh3 Sheet(double x0, double y0, double x1, double y1, double z)
    {
        var m = new DMesh3();
        foreach ((double x, double y) in new[] { (x0, y0), (x1, y0), (x1, y1), (x0, y1) }) m.AppendVertex(new Vector3d(x, y, z));
        m.AppendTriangle(0, 1, 2);
        m.AppendTriangle(0, 2, 3);
        return m;
    }

    private static DMesh3 Roof(double scale)
    {
        // a post and an open roof on it that is only a surface
        DMesh3 m = Append(Box(9, 0.5, 0, 10, 1.5, 4), Sheet(0, 0, 20, 2, 3));
        MeshTransforms.Scale(m, scale);
        return m;
    }

    [Theory]
    [InlineData(2.0)]
    [InlineData(1.0 / 32)]    // below 5 units: read as 100 mm
    public void WrapCorrection_ASheetBecomesAWall(double scale)
    {
        DMesh3 roof = Roof(scale);
        WrapCorrection.Result r = WrapCorrection.Try(roof);
        Assert.Equal(("", true, true), (r.Reason, r.VisibleKept, r.VisibleKeptStrict));
        PrintableCheck.Result judged = Judge(roof, r.Part!);
        Assert.True(judged.Printable, judged.Reason);
        double unit = scale == 2.0 ? 1 : 20 * scale / 100;
        Assert.InRange(r.Part!.GetBounds().Width, (20 * scale) + 0.41 * unit, (20 * scale) + 0.44 * unit);
        Assert.InRange(judged.ThinWallMm, 0.4, double.PositiveInfinity);
    }

    [Fact]
    public void WrapCorrection_KeepsTheLimits()
    {
        // two blocks 0.3 mm apart along a deep and long groove: the skin closes the groove, which is a loss of shape
        DMesh3 part = new();
        for (int i = 0; i < 6; i++) part = Append(part, Box(0, i * 2.3, 0, 20, i * 2.3 + 2, 10));
        WrapCorrection.Result r = WrapCorrection.Try(part);
        Assert.Null(r.Part);
        Assert.Contains(r.Reason, new[] { "shape_lost", "detail_lost" });
        Assert.False(r.VisibleKept || r.VisibleKeptStrict);
        Assert.Equal("wrap:Cancelled", WrapCorrection.Try(part, budgetSeconds: 0).Reason);
    }

    [Theory]
    [InlineData(0.15, 1, true)]
    [InlineData(0.3, 1, false)]
    public void WrapCorrection_TellsHiddenSurfaceInBothReadings(double width, int count, bool strict)
    {
        // wells of 15 mm that the skin closes: 64 directions see only their mouth, 2,048 see deeper
        DMesh3 body = Box(0, 0, 0, 20, 20, 20);
        for (int i = 0; i < count; ++i)
            body = Bool(body, Box(5 + 6 * i, 10, 5, 5 + 6 * i + width, 10 + width, 30), ExactMeshBoolean.Operations.Difference);
        WrapCorrection.Result r = WrapCorrection.Try(body);
        Assert.Equal((strict, "shape_lost", true, strict), (r.Part != null, r.Reason, r.VisibleKept, r.VisibleKeptStrict));
    }

    [Fact]
    public void WrapCorrection_OtherLimitsAndFinerSkins()
    {
        DMesh3 cube = Box(0, 0, 0, 40, 40, 40);
        PrintableCheck.Result good = Judge(cube, cube), lost = good with { Reason = "shape_lost" };
        Assert.True(WrapCorrection.KeepsTheVisible(lost));
        Assert.False(WrapCorrection.KeepsTheVisible(lost with { ResultNearInput = 0.94 }));
        Assert.False(WrapCorrection.KeepsTheVisible(lost with { ThinArea = 0.06 }));
        Assert.False(WrapCorrection.KeepsTheVisible(lost with { VisibleKept = 0.998 }));
        Assert.False(WrapCorrection.KeepsTheVisible(lost with { VisibleKeptFine = double.NaN }));
        Assert.True(WrapCorrection.FinerMayHelp(good with { Reason = "detail_lost" }));
        Assert.True(WrapCorrection.FinerMayHelp(lost with { VisibleKeptFine = 0.98 }));
        Assert.False(WrapCorrection.FinerMayHelp(lost));
        Assert.False(WrapCorrection.FinerMayHelp(lost with { VisibleKept = 0.9, VisibleKeptFine = 0.9 }));
        Assert.False(WrapCorrection.FinerMayHelp(good with { Reason = "too_thin" }));
        Assert.True(WrapCorrection.FinerMayHelp(good with { Reason = "too_thin", VisibleKeptFine = 0.98 }));
    }

    [Fact]
    public void AfterTheUsualSkinsOnlyTheCloserOneIsLeft()
    {
        DMesh3 cube = Box(0, 0, 0, 20, 20, 20);
        PrintableCheck.Result lost = PrintableCheck.Judge(cube, cube) with { Reason = "detail_lost" };
        List<double> Extents(double thinWallMm, bool onlyCloser)
        {
            List<double> made = [];
            WrapCorrection.Try(cube, thinWallMm, 60, 0, skin => { made.Add(skin.GetBounds().MaxDim); return lost; }, (_, _) => [0, 0], onlyCloser);
            return made;
        }
        List<double> all = Extents(0.2, false), left = Extents(0.2, true);
        Assert.Equal(3, all.Count);
        Assert.Equal([all[2]], left);
        Assert.True(all[2] < all[1] - 0.1);
        Assert.Empty(Extents(double.NaN, true));
    }

    [Fact]
    public void WrapCorrection_WhichSkinsRunAndWhichOneCounts()
    {
        DMesh3 cube = Box(0, 0, 0, 5, 5, 5);
        PrintableCheck.Result good = Judge(cube, cube), hidden = good with { Reason = "shape_lost" }, fine = hidden with { VisibleKeptFine = 0.98 },
            coarse = hidden with { VisibleKept = 0.9, VisibleKeptFine = 0.9 }, detail = good with { Reason = "detail_lost" };

        // (the skins that ran, the reason, printable, normal, strict)
        Assert.Equal((1, "", true, true, true), Run([good]));
        Assert.Equal((2, "", true, true, true), Run([fine, good]));             // only visible fine detail is missing: a finer skin
        Assert.Equal((2, "", true, true, true), Run([detail, good]));
        Assert.Equal((1, "shape_lost", true, true, true), Run([hidden, good]));   // what is hidden, or lost at large, stays so
        Assert.Equal((1, "shape_lost", false, false, false), Run([coarse, good]));
        Assert.Equal((2, "shape_lost", true, true, true), Run([detail, coarse]));  // the first skin kept all that is visible: it counts, and is the one looked at
        Assert.Equal((1, "shape_lost", false, true, false), Run([hidden], strictFine: 0.98));    // both limits of the strict reading
        Assert.Equal((1, "shape_lost", false, true, false), Run([hidden], strictCoarse: 0.99));
        Assert.Equal((1, "shape_lost", false, true, false), Run([hidden], strictFine: double.NaN));

        // a strict reading that fails is no pass
        WrapCorrection.Result failed = WrapCorrection.Try(cube, double.NaN, 60, 0, _ => hidden, (_, _) => throw new InvalidOperationException());
        Assert.Equal((true, true, false), (failed.Part == null, failed.VisibleKept, failed.VisibleKeptStrict));

        (int, string, bool, bool, bool) Run(PrintableCheck.Result[] verdicts, double strictCoarse = 1, double strictFine = 1)
        {
            var skins = new System.Collections.Generic.List<DMesh3>();
            DMesh3 looked = null;
            WrapCorrection.Result r = WrapCorrection.Try(cube, double.NaN, 60, 0, skin =>
            {
                skins.Add(skin);
                return verdicts[skins.Count - 1];
            }, (skin, _) =>
            {
                looked = skin;
                return [strictCoarse, strictFine];
            });
            if (r.Reason == "") Assert.Same(skins[^1], r.Part);
            else if (r.VisibleKeptStrict) Assert.Same(looked, r.Part);
            if (r.VisibleKept && r.Reason != "") Assert.Same(skins[System.Array.FindLastIndex(verdicts, skins.Count - 1, v => WrapCorrection.KeepsTheVisible(v))], looked);
            else Assert.Null(looked);
            return (skins.Count, r.Reason, r.Part != null, r.VisibleKept, r.VisibleKeptStrict);
        }
    }

    [Fact]
    public void Corrections_ASmallPartIsAlsoWrappedAt100mm()
    {
        // at 10 mm the skin is further out than 1 % of the part
        var rec = new Stage2Record();
        Stage2Runner.Correct(rec, Roof(0.5), null, null);
        Assert.Equal((false, true), (rec.PrintableWrapped, rec.PrintableScaledWrapped));
    }

    [Fact]
    public void Corrections_FillTheirOwnFieldsOnly()
    {
        DMesh3 roof = Roof(2.0);
        var early = new List<(string?, bool?)>();
        Stage2Record rec = Stage2Runner.RunMesh("roof", "unit", roof, Config, solidOnly: true, judged: r => early.Add((r.NotPrintableReason, r.PrintableWrapped)));
        Assert.Equal([(rec.NotPrintableReason, null)], early);   // the verdict was there before the corrections
        Assert.Equal((false, true, (bool?)null), (rec.Printable, rec.PrintableWrapped, rec.PrintableScaled));
        Assert.NotEqual("", rec.NotPrintableReason);
        Assert.InRange(rec.SolidShare!.Value, 0.0, 0.9);

        // a correction that throws is not printable for that reason, and the verdict's own fields stay
        rec = new Stage2Record { NotPrintableReason = "too_thin", ThinAreaSolid = 0.5, SizeMm = 40 };
        DMesh3 plate = Box(0, 0, 0, 40, 40, 0.1);
        Stage2Runner.Correct(rec, null!, plate, Judge(plate, plate));
        Assert.Equal((false, false, false), (rec.PrintableScaled, rec.PrintableThickened, rec.PrintableWrapped));
        Assert.StartsWith("exception:", rec.NotPrintableThickenedReason);
        Assert.StartsWith("exception:", rec.NotPrintableWrappedReason);
        Assert.Equal(("too_thin", 0.5, 40.0), (rec.NotPrintableReason, rec.ThinAreaSolid!.Value, rec.SizeMm!.Value));
    }

    [Fact]
    public void SolidShare_TellsSolidsFromSheets()
    {
        DMesh3 body = Box(0, 0, 0, 40, 40, 40), sheet = Box(0, 0, 0, 40, 40, 40);
        Assert.Equal(1.0, VisibleSurface.SolidShare(body), 2);
        foreach (int t in sheet.TriangleIndices().Where(t => sheet.GetTriNormal(t).z < 0.9).ToArray()) sheet.RemoveTriangle(t);
        Assert.Equal(0.0, VisibleSurface.SolidShare(sheet));
        // every triangle with its own vertices, and some reversed: still the same solid once welded
        var soup = new DMesh3();
        foreach (int t in body.TriangleIndices())
        {
            int a = soup.AppendVertex(body.GetTriVertex(t, 0)), b = soup.AppendVertex(body.GetTriVertex(t, 1)), c = soup.AppendVertex(body.GetTriVertex(t, 2));
            if (t % 3 == 0) soup.AppendTriangle(a, c, b); else soup.AppendTriangle(a, b, c);
        }
        Assert.Equal(1.0, VisibleSurface.SolidShare(soup), 2);
        soup.ReverseOrientation();
        Assert.Equal(1.0, VisibleSurface.SolidShare(soup), 2);
        // a sheet given twice is no solid either, whatever the directions (winding numbers 1 and 1, or 0 and 0)
        DMesh3 back = new(sheet);
        back.ReverseOrientation();
        Assert.Equal(0.0, VisibleSurface.SolidShare(Append(sheet, sheet)));
        Assert.Equal(0.0, VisibleSurface.SolidShare(Append(sheet, back)));
        // a body beside a sheet: about 9600 of 9600 + 2 * 1600 seen from either side
        Assert.InRange(VisibleSurface.SolidShare(Append(body, MeshTransformsMoved(sheet, 100))), 0.8, 0.9);
    }

    private static DMesh3 MeshTransformsMoved(DMesh3 m, double x)
    {
        var moved = new DMesh3(m);
        MeshTransforms.Translate(moved, new Vector3d(x, 0, 0));
        return moved;
    }

    [Fact]
    public void Load_AGltfFileStandsUpright()
    {
        LoadResult r = InTempFile("a.glb", null, f =>
        {
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteFile(f, [new WriteMesh(Box(0, 0, 0, 1, 2, 3))], WriteOptions.Defaults).code);
            return RepairPipeline.LoadMesh(f);
        });
        AxisAlignedBox3d b = r.Mesh!.GetBounds();
        Assert.Equal((1.0, 3.0, 2.0, 0.0), (b.Width, b.Height, b.Depth, b.Min.z));
        Assert.True(MeshMeasurements.VolumeArea(r.Mesh, r.Mesh.TriangleIndices(), r.Mesh.GetVertex).x > 0);   // turned, not mirrored
    }

    [Fact]
    public void VisibleSurface_LeavesOutWhatIsInside()
    {
        DMesh3 body = Box(0, 0, 0, 40, 40, 40), both = Append(body, Box(10, 10, 10, 30, 30, 30));
        Assert.Equal(1.0, VisibleSurface.Kept(both, body, [0.1])[0]);
        // a wall moved by 1: seen, and lost for the smaller tolerance only
        double[] kept = VisibleSurface.Kept(body, Box(0, 0, 0, 40, 40, 39), [0.5, 1.5]);
        Assert.InRange(kept[0], 0.8, 0.84);
        Assert.Equal(1.0, kept[1]);
    }

    [Fact]
    public void VisibleSurface_ALostNarrowWellIsNotHidden()
    {
        // 4 x 4 mm wide and 30 mm deep: its lower half is visible from less than 1 of 64 directions, but it is visible
        DMesh3 body = Box(0, 0, 0, 40, 40, 40), well = Bool(body, Box(18, 18, 10, 22, 22, 50), ExactMeshBoolean.Operations.Difference);
        double area = 6 * 1600 + 4 * 4 * 30, lost = area - VisibleSurface.Kept(well, body, [0.1], strict: true)[0] * area;
        Assert.InRange(lost, 440, 500);
        Assert.InRange(area - VisibleSurface.Kept(well, body, [0.1])[0] * area, 150, 300);
        double[] both = VisibleSurface.Kept(well, body, [25, 0.1], strict: true);   // (what only the smaller tolerance misses is looked at too)
        Assert.Equal(1.0, both[0]);
        Assert.InRange(area - both[1] * area, 440, 500);
    }

    [Fact]
    public void WrapCorrection_ReadsTheUnitFromTheFile()
    {
        // 299.9 units are mm; a skin of 300.3 alone would be read as an unlikely size, so as 100 mm
        Assert.Equal(1.0, WrapCorrection.Unit(Box(0, 0, 0, 299.9, 40, 40), 0));
        Assert.Equal(100 / 300.3, WrapCorrection.Unit(Box(0, 0, 0, 300.3, 40, 40), 0), 9);
        Assert.Equal(25.4, WrapCorrection.Unit(Box(0, 0, 0, 2, 1, 1), 25.4));
        // walls of 0.7 mm at the file's size; read as 100 mm they would have 0.23 mm and be too thin
        WrapCorrection.Result r = WrapCorrection.Try(Box(0, 0, 0, 299.9, 3, 0.3));
        Assert.Equal("", r.Reason);
    }

    [Fact]
    public void VisibleSurface_TheThreadsDoNotChangeTheAnswer()
    {
        // each thread remembers its last blockers: which samples it gets must not matter. A well (partly visible) and a hollow (not visible) are lost
        DMesh3 body = Box(0, 0, 0, 40, 40, 40), well = Bool(body, Box(28, 28, 10, 32, 32, 50), ExactMeshBoolean.Operations.Difference);
        DMesh3 hollow = Box(5, 5, 5, 11, 11, 11);
        hollow.ReverseOrientation();
        DMesh3 input = Append(well, hollow);
        double[] first = VisibleSurface.Kept(input, body, [0.1, 0.4], strict: true);
        Assert.InRange(first[0], 0.94, 0.97);   // (the well alone; the hollow is left out)
        Assert.Equal(first, VisibleSurface.Kept(input, body, [0.1, 0.4], strict: true));
        Assert.Equal(first, VisibleSurface.Kept(input, body, [0.1, 0.4], strict: true, threads: 1));
    }

    [Fact]
    public void Printable_ASmallLostPinCounts()
    {
        // 0.25 % of the area: the first registration (99 % within 1 % of the diagonal) would not have seen it
        DMesh3 body = Box(0, 0, 0, 60, 60, 60);
        DMesh3 withPin = Bool(body, Box(29, 29, 59, 31, 31, 67), ExactMeshBoolean.Operations.Union);
        PrintableCheck.Result r = Judge(withPin, body);
        Assert.Equal("shape_lost", r.Reason);
        Assert.True(r.InputKept > 0.99);
    }

    [Fact]
    public void Printable_DetailBelowOnePercentCounts()
    {
        // every wall moved by 0.55 mm (corners 0.95 mm): within 1 % of the diagonal (104 mm), but more than the nozzle width
        PrintableCheck.Result r = Judge(Box(0, 0, 0, 60, 60, 60), Box(0.55, 0.55, 0.55, 59.45, 59.45, 59.45));
        Assert.Equal("detail_lost", r.Reason);
        Assert.Equal(1.0, r.InputKept);
    }

    [Fact]
    public void Printable_AnOpenInputClosedByALargeCapIsNotCounted()
    {
        // a cup without its floor and its lid: the repair result closes both
        DMesh3 closed = Box(0, 0, 0, 40, 40, 40), open = new DMesh3(closed);
        foreach (int t in open.TriangleIndices().Where(t => Math.Abs(open.GetTriNormal(t).z) > 0.9).ToArray()) open.RemoveTriangle(t);
        Assert.Equal("large_cap", Judge(open, closed).Reason);
    }

    [Fact]
    public void Printable_FlatAndEmptyFilesAreLeftOut()
    {
        Assert.Equal("empty", PrintableCheck.LeftOut(new DMesh3()));
        DMesh3 sheet = Box(0, 0, 0, 10, 10, 1);
        foreach (int v in sheet.VertexIndices()) { Vector3d p = sheet.GetVertex(v); sheet.SetVertex(v, new Vector3d(p.x, p.y, 0)); }
        Assert.Equal("flat", PrintableCheck.LeftOut(sheet));
        Assert.Equal("", PrintableCheck.LeftOut(Box(0, 0, 0, 10, 10, 0.01)));
    }

    [Theory]
    [InlineData("empty.obj", "v 0 0 0\nv 1 0 0\n", "empty")]
    [InlineData("broken.obj", "v 0 0 0\nv 1 0\nf 1 2 3\n", "")]   // refused by the reader: counts as not printable
    [InlineData("missing.obj", null, "")]
    public void Load_OnlyAFileWithoutTrianglesIsLeftOut(string name, string? text, string leftOut)
    {
        Stage2Record rec = InTempFile(name, text, f => Stage2Runner.RunFile("m", "s", f, Config));
        Assert.Equal(leftOut, rec.LeftOut);
        Assert.False(rec.Printable);
        Assert.Equal("load", rec.EarliestFailureStage);
        Assert.False(string.IsNullOrWhiteSpace(rec.ExceptionMessage));   // the row says why
        Assert.DoesNotContain(Path.GetTempPath(), rec.ExceptionMessage);
    }

    [Fact]
    public void Load_TakesAllSolidsOfAnAsciiStl()
    {
        string Solid(double x) => $"solid s\n" + string.Concat(new[] { "0 0 0 0 1 0 1 0 0", "0 0 0 1 0 0 0 0 1", "0 0 0 0 0 1 0 1 0", "1 0 0 0 1 0 0 0 1" }.Select(f =>
        {
            double[] c = f.Split(' ').Select(double.Parse).ToArray();
            return "facet normal 0 0 0\nouter loop\n" + string.Concat(Enumerable.Range(0, 3).Select(i => $"vertex {c[3 * i] + x} {c[3 * i + 1]} {c[3 * i + 2]}\n")) + "endloop\nendfacet\n";
        })) + "endsolid s\n";
        LoadResult r = InTempFile("two.stl", Solid(0) + Solid(5), RepairPipeline.LoadMesh);
        Assert.Equal(8, r.InputTriangles);
        Assert.Equal(6.0, r.Mesh!.GetBounds().Width);

        // two solids and one of them once more: 12 faces in the file, 8 different ones
        ReadCheckRow c = InTempFile("three.stl", Solid(0) + Solid(5) + Solid(5), f => ReadCheck.Run("m", f));
        Assert.Equal((3, 4, 12), (c.Meshes, c.FirstMeshTriangles, c.Triangles));
        Assert.Equal((3, 12, 8), (c.FileSolids, c.FileFaces, c.FileFacesDistinct));
        Assert.Equal(c.Area * 2 / 3, c.FileArea, 9);
    }

    [Theory]
    [InlineData("a.obj", "v 12.75 7.5\n", "FileParsingError: line 1")]
    [InlineData("b.obj", "v 0 0 0\nv 12.75 7.5 1.2.3\n", "FileParsingError: line 2")]
    [InlineData("c.off", "OFF\n3 1 0\n12.75 7.5\n", "FileParsingError")]
    [InlineData("d.stl", "solid s\nfacet normal 0 0 1\nouter loop\nvertex 12.75 7.5\n", "FileParsingError: line 4")]
    [InlineData("e.obj", "v 0 0 0\nv 12.75 1e999 0\nv 0 1 0\nf 1 2 3\n", "FileParsingError")]
    [InlineData("f.stl", "solid 12.75\nvertex 0 0 0\nendsolid\n", "FileParsingError")]   // the reader names the solid
    [InlineData("g.ply", "ply\nformat 12.75 1.0\nend_header\n", "FormatNotSupportedError")]
    public void Load_TheReasonHoldsNothingOfTheFile(string name, string text, string reason)
    {
        Assert.Equal(reason, InTempFile(name, text, f => Stage2Runner.RunFile("m", "s", f, Config)).ExceptionMessage);
        Assert.Equal(reason, InTempFile(name, text, f => ReadCheck.Run("m", f)).Error);
    }

    [Fact]
    public void ReadCheck_AFileItCannotCountIsNotAFileWithoutFaces()
    {
        ReadCheckRow r = InTempFile("tail.stl", null, f =>
        {
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteFile(f, [new WriteMesh(Box(0, 0, 0, 1, 2, 3))], new WriteOptions { bWriteBinary = true }).code);
            using (FileStream s = File.OpenWrite(f)) { s.Seek(0, SeekOrigin.End); s.Write(new byte[7]); }
            return ReadCheck.Run("m", f);
        });
        Assert.Equal(-1, r.FileFaces);
        ReadCheckRow missing = InTempFile("missing.stl", null, f => ReadCheck.Run("m", f));
        Assert.Equal((-1, 0), (missing.FileFaces, missing.Triangles));
        Assert.DoesNotContain(Path.GetTempPath(), missing.Error);
    }

    [Fact]
    public void ReadCheck_CountsBinaryStlAndObj()
    {
        DMesh3 box = Box(0, 0, 0, 1, 2, 3);
        ReadCheckRow Of(string name, bool binary) => InTempFile(name, null, f =>
        {
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteFile(f, [new WriteMesh(box)], new WriteOptions { bWriteBinary = binary }).code);
            return ReadCheck.Run("m", f);
        });
        foreach (ReadCheckRow r in new[] { Of("b.stl", true), Of("a.stl", false), Of("a.obj", false) })
        {
            Assert.Equal((12, 12, 12, 1), (r.Triangles, r.FileFaces, r.FileFacesDistinct, r.Meshes));
            Assert.Equal(22.0, r.FileArea, 6);
            Assert.Equal(22.0, r.Area, 6);
        }
        // OBJ: a group and a material per part, a quad, a relative index
        const string obj = "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\ng one\nusemtl a\nf 1 2 3 4\ng two\nusemtl b\nv 0 0 5\nf 1//1 2//1 -1//1\n";
        ReadCheckRow o = InTempFile("p.obj", obj, f => ReadCheck.Run("m", f));
        Assert.Equal((3, 3, 3), (o.Triangles, o.FileFaces, o.FileFacesDistinct));
    }

    [Theory]
    [InlineData(0.05, true)]
    [InlineData(2.0, false)]
    public void ThinFeature_AWireBetweenTwoBlocks(double width, bool thin)
    {
        // 0.03 % of the area: the share alone lets it pass
        DMesh3 wired = Bool(Append(Box(0, 0, 0, 40, 40, 40), Box(80, 0, 0, 120, 40, 40)), Box(39, 20, 20, 81, 20 + width, 20 + width), ExactMeshBoolean.Operations.Union);
        PrintableCheck.Result r = Judge(wired, wired);
        Assert.Equal((true, thin), (r.Printable, r.ThinFeature));
        if (thin) Assert.InRange(r.ThinReachMm, 10, 28);   // the middle of a 40 mm wire
    }

    [Fact]
    public void ThinFeature_ASharpEdgeIsNone()
    {
        DMesh3 cone = CanaryGenerators.CreateBox(0, 0, 0, 40, 40, 60);
        foreach (int v in cone.VertexIndices()) { Vector3d p = cone.GetVertex(v); if (p.z > 0) cone.SetVertex(v, new Vector3d(p.x, 20 + (p.y - 20) * 0.001, p.z)); }
        PrintableCheck.Result r = Judge(cone, cone);   // a roof that ends in a knife edge 0.04 mm wide
        Assert.True(r.ThinArea > 0);
        Assert.False(r.ThinFeature, $"{r.ThinReachMm}");
    }

    [Theory]
    [InlineData(0.0001)]
    [InlineData(0.01)]
    public void ThinWall_BelowTheStartOfTheRayIsThin(double thickness)
    {
        DMesh3 plate = Box(0, 0, 0, 80, 60, thickness);
        Assert.True(PrintableCheck.Thickness(plate, [0.4]).Shares[0] > 0.99);
    }

    [Fact]
    public void FarDebris_WidensTheRegisteredToleranceOnly()
    {
        // a cube without its lid and a tiny triangle 3000 mm away: 1 % of that diagonal is 30 mm, enough to call the new lid "near the input"
        DMesh3 cube = Box(0, 0, 0, 40, 40, 40), open = new DMesh3(cube);
        foreach (int t in open.TriangleIndices().Where(t => open.GetTriNormal(t).z > 0.9).ToArray()) open.RemoveTriangle(t);
        Assert.Equal("large_cap", Judge(open, cube).Reason);
        int a = open.AppendVertex(new Vector3d(3000, 0, 0)), b = open.AppendVertex(new Vector3d(3000.01, 0, 0)), c = open.AppendVertex(new Vector3d(3000, 0.01, 0));
        open.AppendTriangle(a, b, c);
        PrintableCheck.Result r = Judge(open, cube);
        Assert.Equal((true, false), (r.Printable, r.ShapeKeptAtResultSize));
        Assert.True(Judge(cube, cube).ShapeKeptAtResultSize);
    }

    private static T InTempFile<T>(string name, string? text, Func<string, T> use)
    {
        string dir = Directory.CreateTempSubdirectory("printprep").FullName;
        try
        {
            string file = Path.Combine(dir, name);
            if (text != null) File.WriteAllText(file, text);
            return use(file);
        }
        finally { Directory.Delete(dir, true); }
    }

    [Fact]
    public void ThinWalls_AWallAtItsOwnToleranceIsNotThin()
    {
        Stage2Record rec = Run(CanaryGenerators.CreateIcosphere(30.0, 3, Vector3d.Zero));
        Assert.True(rec.WallToleranceOverWall > 0);
        Assert.True(rec.WallThinAreaFraction < 0.1, $"{rec.WallThinAreaFraction}");
    }
}
