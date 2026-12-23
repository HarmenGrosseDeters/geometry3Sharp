using g3;
using PrintPrep.Core.Checks;
using PrintPrep.Core.Oracles;
using PrintPrep.Core.Pipeline;
using PrintPrep.Core.Reporting;
using Xunit;

namespace PrintPrep.Tests;

/// <summary>The tool itself: a file in, a printable part in mm out (PartPreparation).</summary>
public class PreparationTests
{
    private static DMesh3 Box(double x, double y, double z)
    {
        var box = new DMesh3(new TrivialBox3Generator { Box = new Box3d(new Vector3d(x / 2 + 7, y / 2, z / 2 - 3), new Vector3d(x / 2, y / 2, z / 2)) }.Generate().MakeDMesh());
        return box;
    }

    private static Vector3d Size(DMesh3 m) => m.GetBounds().Diagonal;

    private static void IsGoodPart(PartPreparation.Result r)
    {
        Assert.True(r.Printable, r.Message);
        AxisAlignedBox3d b = r.Part!.GetBounds();
        Assert.Equal(0.0, b.Min.z, 9);
        Assert.True(Math.Abs(b.Center.x) < 1e-9 && Math.Abs(b.Center.y) < 1e-9);
        Assert.True(PrintableCheck.Judge(r.Part, r.Part).Printable);
    }

    // Scale and Moved bring the file to the part, up to what was added around it
    private static void IsPlaced(DMesh3 input, PartPreparation.Result r, double added)
    {
        AxisAlignedBox3d file = input.GetBounds(), part = r.Part!.GetBounds();
        Vector3d low = file.Min * r.Scale + r.Moved, high = file.Max * r.Scale + r.Moved;
        Assert.True((low - part.Min).MaxAbs <= added && (high - part.Max).MaxAbs <= added, $"{low} {high} against {part}");
    }

    [Theory]
    [InlineData(1, 0, 40)]        // read as mm
    [InlineData(0.01, 0, 100)]    // 0.4 units: an unlikely size in mm
    [InlineData(1, 80, 80)]
    [InlineData(100, 80, 80)]
    public void AGoodPartGetsTheSizeAskedFor(double unit, double sizeMm, double expected)
    {
        PartPreparation.Result r = PartPreparation.Prepare(Box(40 * unit, 20 * unit, 10 * unit), sizeMm);
        IsGoodPart(r);
        IsPlaced(Box(40 * unit, 20 * unit, 10 * unit), r, 1e-9);
        Assert.True(Size(r.Part!).EpsilonEqual(new Vector3d(1, 0.5, 0.25) * expected, 1e-9), Size(r.Part!).ToString());
        Assert.Equal(expected, r.SizeMm, 9);
    }

    // a tilted plate with 12 blocks a few last digits above it: clean, but at other sizes and places the rounded blocks cut into the plate
    private static DMesh3 NearlyTouching()
    {
        var m = Block(0, 0, 0, 40, 30, 10);
        for (int i = 0; i < 12; ++i)
            MeshEditor.Append(m, Block(1 + 9.7 * (i / 3), 1 + 9.7 * (i % 3), 10 + 3.6e-15, 8 + 9.7 * (i / 3), 8 + 9.7 * (i % 3), 16));
        var tilt = new Quaterniond(11, 2, 3, 4);
        tilt.Normalize();
        MeshTransforms.Rotate(m, Vector3d.Zero, tilt);
        return m;

        static DMesh3 Block(double x0, double y0, double z0, double x1, double y1, double z1) => new TrivialBox3Generator
        {
            Box = new Box3d(new Vector3d((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), new Vector3d((x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2))
        }.Generate().MakeDMesh();
    }

    [Fact]
    public void APartThatRoundingMakesUncleanIsRepairedAgain()
    {
        DMesh3 model = NearlyTouching();
        Assert.True(MeshCleanlinessOracle.Check(model).Clean);
        double extent = model.GetBounds().MaxDim;
        int scaled = 0, moved = 0;
        foreach (int size in new[] { 83, 85 })   // (of 80 to 91 mm, 3 sizes cut by the scaling and 3 by the move onto the bed)
        {
            DMesh3 at = SizeCorrection.Scaled(model, size / extent);
            if (!MeshCleanlinessOracle.Check(at).Clean) ++scaled;
            else
            {
                AxisAlignedBox3d b = at.GetBounds();
                MeshTransforms.Translate(at, new Vector3d(-b.Center.x, -b.Center.y, -b.Min.z));
                if (!MeshCleanlinessOracle.Check(at).Clean) ++moved;
            }
            PartPreparation.Result r = PartPreparation.Prepare(model, size);
            IsGoodPart(r);
            Assert.Equal("Printable without a correction.", r.Message);
            Assert.Equal(size, r.SizeMm, 6);
            Assert.True(PrintableCheck.Judge(at, SizeCorrection.Clean(at), mmPerUnit: 1).Printable);
        }
        Assert.Equal((1, 1), (scaled, moved));   // or the test shows nothing
    }

    [Fact]
    public void APartThatIsNotGoodAfterTheMoveIsNotReturned()
    {
        DMesh3 good = Box(40, 20, 10), crossing = Box(40, 20, 10), half = Box(20, 20, 10);
        MeshEditor.Append(crossing, Box(10, 40, 5));
        Assert.False(MeshCleanlinessOracle.Check(crossing).Clean);
        IsGoodPart(PartPreparation.Done(good, ""));
        PartPreparation.Result refused = PartPreparation.Done(crossing, "", m => m), lost = PartPreparation.Done(good, "", _ => half);
        Assert.Equal((false, true, false, true), (refused.Printable, refused.Part == null, lost.Printable, lost.Part == null));
        Assert.Contains("after it was moved", refused.Message);
        IsGoodPart(PartPreparation.Done(good, "", m => new DMesh3(m)));
    }

    [Fact]
    public void ScalingUpRepairsAgainToo()
    {
        // the verdict of the walls is given: only the size it asks for counts here
        DMesh3 model = NearlyTouching();
        double extent = model.GetBounds().MaxDim;
        PrintableCheck.Result asIs = PrintableCheck.Judge(model, model);
        foreach (int size in new[] { 83, 88 })
        {
            Assert.False(MeshCleanlinessOracle.Check(SizeCorrection.Scaled(model, size / extent)).Clean);
            SizeCorrection.Result r = SizeCorrection.Try(model, model, asIs with { Reason = "too_thin", ThinWallMm = asIs.SizeMm * PrintableCheck.MinWallMm / (size - 0.5) })!;
            Assert.Equal((true, "", (double)size), (r.Printable, r.Reason, r.NeededSizeMm));
            Assert.Equal(size, r.Part!.GetBounds().MaxDim, 6);
            Assert.True(MeshCleanlinessOracle.Check(r.Part).Clean);
        }
    }

    [Fact]
    public void AThinPlateIsThickenedAtItsSize()
    {
        PartPreparation.Result r = PartPreparation.Prepare(Box(60, 60, 0.2));
        IsGoodPart(r);
        IsPlaced(Box(60, 60, 0.2), r, 0.12);
        Assert.True(Size(r.Part!).EpsilonEqual(new Vector3d(60, 60, 0.42), 0.01), Size(r.Part!).ToString());
        Assert.Contains("thickened", r.Message);
    }

    [Fact]
    public void ATinyThinPlateIsScaledOnlyIfNoSizeWasAskedFor()
    {
        // 6 mm: thickening by 0.1 mm a side changes the shape by more than 1 % of the diagonal
        DMesh3 plate = Box(6, 3, 0.21);
        PartPreparation.Result r = PartPreparation.Prepare(plate), kept = PartPreparation.Prepare(plate, 6);
        IsGoodPart(r);
        IsPlaced(plate, r, 1e-9);
        Assert.Equal(12.0, r.SizeMm, 9);
        Assert.Contains("Scaled up 2 times, from 6 to 12 mm", r.Message);
        Assert.False(kept.Printable);
        Assert.Null(kept.Part);
        Assert.Contains("printable at 12 mm", kept.Message);
    }

    [Theory]
    [InlineData(0, 40.42)]     // the file's size, and the skin outside it
    [InlineData(60, 60)]
    [InlineData(300, 300)]
    public void AnOpenSurfaceGetsASkin(double sizeMm, double expected)
    {
        // two crossing cards, as plants in web models are made
        PartPreparation.Result r = PartPreparation.Prepare(sizeMm == 300 ? Cards(1, 0.6, 0.3) : Cards(1), sizeMm);
        IsGoodPart(r);
        IsPlaced(sizeMm == 300 ? Cards(1, 0.6, 0.3) : Cards(1), r, 0.25);
        Assert.Contains("closed skin", r.Message);
        Assert.DoesNotContain("hidden inside", r.Message);
        // (sheets that cross enclose a little by the winding number, and that grows with the size while the walls do not: at 60 mm it is just enough for the warning)
        if (sizeMm != 60) Assert.DoesNotContain("Warning", r.Message);
        Assert.InRange(Size(r.Part!).x, expected - 0.03, expected + 0.02);
        Assert.Equal(Size(r.Part!).x, r.SizeMm, 9);
    }

    // Slow: 6 s, the repair, a skin and the search for what is visible of one part; a smaller part misses the shape limits and is tried at 100 mm too
    [Fact]
    [Trait("Category", "Slow")]
    public void SurfaceHiddenInsideMayGo_AndTheMessageSaysSo()
    {
        PartPreparation.Result r = PartPreparation.Prepare(Towers());
        IsGoodPart(r);
        Assert.Contains("hidden inside is gone", r.Message);
    }

    [Fact]
    public void ARowKeepsTheVerdictAndTheHiddenSurfaceApart()
    {
        var rec = new Stage2Record();
        var hidden = new WrapCorrection.Result(new DMesh3(), "shape_lost", true, true);
        Stage2Runner.FillSkin(rec, hidden, scaled: false);
        Assert.Equal((false, "shape_lost", true, true), (rec.PrintableWrapped, rec.NotPrintableWrappedReason, rec.WrappedVisibleKept, rec.WrappedVisibleKeptStrict));
        Assert.Null(rec.PrintableScaledWrapped);
        Assert.True(Stage2Runner.TriedLarger(hidden, 40));       // (it has a part, but no pass by the rule before)
        Assert.False(Stage2Runner.TriedLarger(hidden, 100));
        Assert.False(Stage2Runner.TriedLarger(hidden with { Reason = "" }, 40));
        Stage2Runner.FillSkin(rec, hidden with { Reason = "", VisibleKept = false }, scaled: true);
        Assert.Equal((true, "", false, true), (rec.PrintableScaledWrapped, rec.NotPrintableScaledWrappedReason, rec.ScaledWrappedVisibleKept, rec.ScaledWrappedVisibleKeptStrict));
        Assert.False(rec.PrintableWrapped);
    }

    // two towers without a floor stand in a block, one of them inside out: the skin closes over what is inside the block
    private static DMesh3 Towers()
    {
        DMesh3 Tower(double x, double top, bool insideOut)
        {
            DMesh3 m = PrintPrep.Core.Canaries.CanaryGenerators.CreateBox(x, -2.5, 9, x + 6, 2.5, top);
            foreach (int t in m.TriangleIndices().Where(t => m.GetTriNormal(t).z < -0.5).ToArray()) m.RemoveTriangle(t);
            if (insideOut) m.ReverseOrientation();
            return m;
        }
        DMesh3 file = PrintPrep.Core.Canaries.CanaryGenerators.CreateBox(-16, -5, 0, 16, 5, 14);
        MeshEditor.Append(file, Tower(-9, 19, true));
        MeshEditor.Append(file, Tower(3, 17, false));
        return file;
    }

    [Fact]
    public void WhatIsNoSolidIsRefusedWithAReason()
    {
        DMesh3 flat = Box(40, 20, 10);
        foreach (int v in flat.VertexIndices()) { Vector3d p = flat.GetVertex(v); flat.SetVertex(v, new Vector3d(p.x, p.y, 0)); }
        PartPreparation.Result r = PartPreparation.Prepare(flat);
        Assert.False(r.Printable);
        Assert.Contains("flat", r.Message);
        Assert.Throws<ArgumentOutOfRangeException>(() => PartPreparation.Prepare(Box(1, 1, 1), 400));
        Assert.Throws<ArgumentOutOfRangeException>(() => PartPreparation.Prepare(Box(1, 1, 1), 4.9));
        Assert.Throws<ArgumentOutOfRangeException>(() => PartPreparation.Prepare(Box(1, 1, 1), double.NaN));
    }

    private static DMesh3 Cards(double scale, double height = 6, double depth = 3)
    {
        var cards = new DMesh3();
        Vector3d up = new(0, 0, height * scale);
        foreach (Vector3d d in new[] { new Vector3d(20 * scale, 0, 0), new Vector3d(0, depth * scale, 0) })
        {
            int a = cards.AppendVertex(-d), b = cards.AppendVertex(d), c = cards.AppendVertex(d + up), e = cards.AppendVertex(-d + up);
            cards.AppendTriangle(a, b, c);
            cards.AppendTriangle(a, c, e);
        }
        return cards;
    }

    // The repair takes the most time and gives no part for sheets: they get the skin first, and the repair only if no skin passes
    [Theory]
    [InlineData("sheets", 0, 0, true)]
    [InlineData("sheets and a small box", 0, 0, true)]
    [InlineData("small sheets", 0, 1, true)]      // only the skin at 100 mm passes, which is the last choice
    [InlineData("small sheets", 10, 1, false)]    // no skin passes at that size
    [InlineData("loose plates", 0, 1, true)]      // the skin would leave the box hollow, but the repair makes a solid of it
    [InlineData("open box", 0, 1, true)]
    [InlineData("box", 0, 1, true)]
    public void SheetsAreOnlyRepairedIfNoSkinPasses(string shape, double sizeMm, int repairs, bool printable)
    {
        DMesh3 input = shape switch { "sheets" or "sheets and a small box" => Cards(1), "small sheets" => Cards(0.25, 3, 1), "loose plates" => PrintPrep.Core.Canaries.CanaryGenerators.CreateBoxOfPlates(30), _ => Box(40, 20, 10) };
        if (shape == "open box") input.RemoveTriangle(0);
        if (shape == "sheets and a small box") MeshEditor.Append(input, Box(4, 4, 4));
        int asked = 0;
        PartPreparation.Result r = PartPreparation.Prepare(input, sizeMm, mesh => { asked++; return RepairPipeline.Repair(mesh); });
        Assert.Equal((repairs, printable), (asked, r.Printable));
        if (printable) IsGoodPart(r);
        if (repairs == 0) Assert.Contains("closed skin", r.Message);
        if (shape == "loose plates") Assert.Equal(("Printable without a correction.", true), (r.Message, MeshMeasurements.VolumeArea(r.Part!, r.Part!.TriangleIndices(), r.Part!.GetVertex).x > 0.9 * 30 * 30 * 30));
    }

    // Slow: 8 s, a skin around sheets of 60 mm with the search for what is visible, and the repair
    [Fact]
    [Trait("Category", "Slow")]
    public void AHollowSkinIsNoReasonToSkipTheRepair_AndIsNamedIfThatFailsToo()
    {
        DMesh3 input = Cards(1.5, 16);
        MeshEditor.Append(input, PrintPrep.Core.Canaries.CanaryGenerators.CreateBoxOfPlates(16, share: 0.93));
        int asked = 0;
        PartPreparation.Result r = PartPreparation.Prepare(input, 60, mesh => { asked++; return RepairPipeline.Repair(mesh); });
        Assert.Equal((1, false), (asked, r.Printable));
        Assert.Contains("would be hollow", r.Message);
    }

    // Loose layers just above its faces hide a solid from the share of solid surface. The repair keeps it exactly: no skin, and above all not one at 100 mm
    [Theory]
    [InlineData(8, 8, 8, "", 0)]
    [InlineData(40, 30, 20, "", 0)]
    [InlineData(8, 8, 8, "", 40)]
    [InlineData(8, 8, 8, "one triangle", 0)]
    [InlineData(8, 8, 8, "one triangle", 40)]
    [InlineData(40, 30, 20, "one triangle", 0)]
    [InlineData(40, 30, 20, "bottom", 0)]
    public void ASolidUnderLooseLayersIsRepaired(double x, double y, double z, string missing, double sizeMm)
    {
        DMesh3 input = Box(x, y, z);
        AxisAlignedBox3d b = input.GetBounds();
        if (missing == "one triangle") input.RemoveTriangle(0);
        if (missing == "bottom") foreach (int t in input.TriangleIndices().Where(t => input.GetTriNormal(t).z < -0.9).ToArray()) input.RemoveTriangle(t);
        for (int layer = 0; layer < 3; layer++)
            for (int axis = 0; axis < 3; axis++)
                foreach (int side in new[] { -1, 1 })
                {
                    int u = (axis + 1) % 3, w = (axis + 2) % 3;
                    double share = 0.90 + 0.04 * layer;
                    int Corner(int i, int j)
                    {
                        Vector3d p = b.Center, half = b.Extents;
                        p[axis] += side * (half[axis] + 0.004 * (layer + 1));
                        p[u] += i * share * half[u];
                        p[w] += j * share * half[w];
                        return input.AppendVertex(p);
                    }
                    int a = Corner(-1, -1), c = Corner(1, -1), d = Corner(1, 1), e = Corner(-1, 1);
                    input.AppendTriangle(a, side > 0 ? c : d, side > 0 ? d : c);
                    input.AppendTriangle(a, side > 0 ? d : e, side > 0 ? e : d);
                }
        Assert.True(VisibleSurface.SolidShare(input, samples: 1000) < VisibleSurface.MinSolid);
        PartPreparation.Result r = PartPreparation.Prepare(input, sizeMm);
        IsGoodPart(r);
        double scale = sizeMm == 0 ? 1 : sizeMm / x;
        Vector3d size = Size(r.Part!), expected = new Vector3d(x, y, z) * scale;
        for (int i = 0; i < 3; i++) Assert.InRange(size[i], 0.975 * expected[i], expected[i] + 0.4 * scale);
        Assert.DoesNotContain("skin", r.Message);
        Assert.DoesNotContain("Scaled up", r.Message);
    }

    // One flat outer side is missing: it may be closed (decision on #3248). Everything else that the repair adds stays a failure
    [Theory]
    [InlineData("cube", true)]
    [InlineData("statue", true)]               // slanted sides, open below
    [InlineData("vase", false)]                // the same, open at the top: that is no missing side
    [InlineData("open to the side", false)]
    [InlineData("two sides", false)]           // (here and for the round cap the closed part is given)
    [InlineData("inner opening", false)]       // the part goes on beyond the plane of the cap
    [InlineData("round cap", false)]
    public void OnlyOneFlatMissingSideIsClosed(string shape, bool closed)
    {
        DMesh3 Without(DMesh3 m, Func<Vector3d, Vector3d, bool> gone)
        {
            foreach (int t in m.TriangleIndices().Where(t => gone(m.GetTriCentroid(t), m.GetTriNormal(t))).ToArray()) m.RemoveTriangle(t);
            return m;
        }
        DMesh3 file, sphere = PrintPrep.Core.Canaries.CanaryGenerators.CreateIcosphere(20, 4, Vector3d.Zero);
        DMesh3? repaired = null;
        switch (shape)
        {
            case "cube": file = Without(Box(40, 40, 40), (_, n) => n.z < -0.9); break;
            case "open to the side": file = Without(Box(40, 40, 40), (_, n) => n.x > 0.9); break;
            case "statue" or "vase":
                file = Without(Box(40, 40, 40), (_, n) => n.z < -0.9);
                Vector3d middle = file.GetBounds().Center;
                foreach (int v in file.VertexIndices()) { Vector3d p = file.GetVertex(v); if (p.z > middle.z) file.SetVertex(v, new Vector3d(middle.x + 0.3 * (p.x - middle.x), middle.y + 0.5 * (p.y - middle.y), p.z)); }
                if (shape == "vase") MeshTransforms.Rotate(file, middle, Quaterniond.AxisAngleD(Vector3d.AxisX, 180));
                break;
            case "two sides": file = Without(Box(40, 40, 40), (_, n) => Math.Abs(n.z) > 0.9); repaired = Box(40, 40, 40); break;
            case "round cap": file = Without(new DMesh3(sphere), (c, _) => c.z < -12); repaired = sphere; break;
            default:
                file = Without(new DMesh3(sphere), (c, _) => c.z < 0);
                foreach (int v in file.VertexIndices()) if (file.IsBoundaryVertex(v) || file.GetVertex(v).z < 0) { Vector3d p = file.GetVertex(v); file.SetVertex(v, new Vector3d(p.x, p.y, 0)); }
                MeshEditor.Append(file, Box(10, 10, 60));
                break;
        }
        repaired ??= RepairPipeline.Repair(file).Mesh;
        Assert.NotNull(repaired);
        PrintableCheck.Result verdict = PrintableCheck.Judge(file, repaired!);
        Assert.Equal("large_cap", verdict.Reason);
        Assert.Equal(closed, FlatCap.IsAllThatIsWrong(file, repaired!, verdict));
        Assert.False(FlatCap.IsAllThatIsWrong(file, repaired!, verdict with { ThinArea = 0.06 }));
        Assert.False(FlatCap.IsAllThatIsWrong(file, repaired!, verdict with { Reason = "shape_lost" }));
        if (!closed) return;
        PartPreparation.Result r = PartPreparation.Prepare(file);
        Assert.Contains("One flat side, the bottom, was missing", r.Message);
        IsGoodPart(r);
        Assert.InRange(r.SizeMm, 39.9, 40.01);
        Assert.Equal("kept", LostVolume.Measure(file, repaired!).Verdict);
    }

    [Fact]
    public void AZigzagInThePlaneIsNoFlatSide()
    {
        DMesh3 file = Box(40, 40, 40), flat = new(file);
        foreach (int t in file.TriangleIndices().Where(t => file.GetTriNormal(t).z < -0.9).ToArray()) file.RemoveTriangle(t);
        var zigzag = new DMesh3(file);
        AxisAlignedBox3d b = file.GetBounds();
        Vector3d At(int i, double y) => new(b.Min.x + 0.05 * i, y, b.Min.z + (i % 2 == 0 || i > 400 ? 0 : 0.05));   // half of it at 45 degrees, but within the tolerance of the plane
        for (int i = 0; i < 800; i++)
        {
            int p = zigzag.AppendVertex(At(i, b.Min.y)), q = zigzag.AppendVertex(At(i + 1, b.Min.y)), r = zigzag.AppendVertex(At(i + 1, b.Max.y)), s = zigzag.AppendVertex(At(i, b.Max.y));
            zigzag.AppendTriangle(p, r, q);
            zigzag.AppendTriangle(p, s, r);
        }
        PrintableCheck.Result verdict = PrintableCheck.Judge(file, flat);
        Assert.True(FlatCap.IsAllThatIsWrong(file, flat, verdict));
        Assert.False(FlatCap.IsAllThatIsWrong(file, zigzag, verdict));
    }

    // The whole surface is in the skin, and the solid would be a shell with walls of 0.42 mm
    // Slow (5 to 10 s): the repair, a skin and the strict look at what is visible
    [Theory]
    [Trait("Category", "Slow")]
    [InlineData(20, "would be hollow")]
    [InlineData(5, "not clear whether")]
    public void AnOpenBoxWithASlantedRimIsRefusedAndNotLeftHollow(double height, string message)
    {
        PartPreparation.Result r = PartPreparation.Prepare(OpenBoxWithASlantedRim(height), 20);   // (a size, so that no other one is tried)
        Assert.False(r.Printable, r.Message);
        Assert.Null(r.Part);
        Assert.Contains(message, r.Message);
    }

    [Theory]
    [InlineData(20)]
    [InlineData(5)]
    public void ASkinFromAnotherToolGetsTheSameVerdict(double height)
    {
        DMesh3 box = OpenBoxWithASlantedRim(height);
        DMesh3? skin = WrapCorrection.Try(box).Part;
        Assert.NotNull(skin);
        Assert.NotEqual("", CompareCommand.Judge(box, skin!).Reason);
    }

    // (the opening is not flat, so it is not closed)
    private static DMesh3 OpenBoxWithASlantedRim(double height)
    {
        DMesh3 box = Box(20, 20, height);
        foreach (int t in box.TriangleIndices().Where(t => box.GetTriNormal(t).z > 0.9).ToArray()) box.RemoveTriangle(t);
        int rim = box.VertexIndices().First(v => box.IsBoundaryVertex(v));
        box.SetVertex(rim, box.GetVertex(rim) - new Vector3d(0, 0, 0.3 * height));
        return box;
    }

    [Fact]
    public void WhatIsTooSmallForACorrectionIsScaledUpForIt()
    {
        // 10 mm: the skin is further out than 1 % of the part
        PartPreparation.Result cards = PartPreparation.Prepare(Cards(0.25, 3, 1));
        IsGoodPart(cards);
        IsPlaced(Cards(0.25, 3, 1), cards, 0.25);
        Assert.InRange(cards.SizeMm, 100.39, 100.44);
        Assert.Contains("Scaled up 10 times, from 10 to 100 mm", cards.Message);
        // 0.17 mm thick at 200 mm: scaling alone is not enough
        PartPreparation.Result plate = PartPreparation.Prepare(Box(6, 0.6, 0.005));
        IsGoodPart(plate);
        IsPlaced(Box(6, 0.6, 0.005), plate, 0.25);
        Assert.InRange(plate.SizeMm, 199.99, 200.5);
        Assert.Contains("Scaled up 33.33 times, from 6 to 200 mm. ", plate.Message);
        Assert.Contains("thicken", plate.Message);
    }

    [Theory]
    [InlineData(5)]
    [InlineData(300)]
    public void ASizeThatRoundsAcrossTheLimitIsStillThatSize(double sizeMm)
    {
        // the extents are such that scaling them to the size gives a little less than 5 or more than 300
        double from = 0, to = 0;
        double Scaled() => to * (sizeMm / (to - from)) - from * (sizeMm / (to - from));
        for (int i = 1; sizeMm == 5 ? !(Scaled() < 5) : !(Scaled() > 300); i++) (from, to) = (0.1 * i, 39 + 0.13 * i);
        double x = to - from;
        var plate = new DMesh3();
        foreach (Vector3d v in Box(1, 1, 1).Vertices())
            plate.AppendVertex(new Vector3d(v.x > 7.5 ? to : from, v.y > 0.5 ? x / 2 : 0, v.z > -2.5 ? 0.1 * x / sizeMm : 0));
        DMesh3 box = Box(1, 1, 1);
        foreach (Index3i t in box.Triangles()) plate.AppendTriangle(t);
        PartPreparation.Result r = PartPreparation.Prepare(plate, sizeMm);
        if (sizeMm == 5) Assert.False(r.Printable, r.Message);   // 0.1 mm thick, and too small to be thickened
        else
        {
            IsGoodPart(r);
            Assert.InRange(Size(r.Part!).z, 0.41, 0.43);
        }
    }

    [Fact]
    public void APartThatGrowsOutwardStillGetsTheSizeAskedFor()
    {
        // a plate with walls of 0.2 mm at both ends, which have to grow along the largest extent
        static DMesh3 At(double x0, double z0, double x1, double z1)
        {
            DMesh3 b = Box(1, 1, 1);
            foreach (int v in b.VertexIndices()) { Vector3d p = b.GetVertex(v); b.SetVertex(v, new Vector3d(p.x > 7.5 ? x1 : x0, p.y > 0.5 ? 20 : 0, p.z > -2.5 ? z1 : z0)); }
            return b;
        }
        DMesh3 part = At(0, 0, 40, 2);
        MeshEditor.Append(part, At(0, 1, 0.2, 15));
        MeshEditor.Append(part, At(39.8, 1, 40, 15));
        PartPreparation.Result free = PartPreparation.Prepare(part), sized = PartPreparation.Prepare(part, 40);
        IsGoodPart(free);
        IsGoodPart(sized);
        Assert.InRange(free.SizeMm, 40.1, 40.5);
        Assert.InRange(sized.SizeMm, 39.9, 40.02);
        Assert.Contains("thick", sized.Message);
    }

    private static (int Code, string Out, string Error) Run(params string[] args)
    {
        var (output, error) = (new StringWriter(), new StringWriter());
        return (PrepareCommand.Run(args, output, error), output.ToString(), error.ToString());
    }

    [Fact]
    public void Command_WritesAPartThatReadsBackAtItsSize()
    {
        string dir = Directory.CreateTempSubdirectory().FullName, model = Path.Combine(dir, "a.stl"), part = Path.Combine(dir, "b.3mf");
        try
        {
            Assert.Equal("", PrepareCommand.Write(Box(40, 20, 10), model));
            foreach (string path in new[] { part, Path.Combine(dir, "c.stl") })
            {
                (int code, string output, string error) = Run(model, "--size", "80", "--out", path);
                Assert.Equal((0, ""), (code, error));
                Assert.Contains("80 x 40 x 20 mm", output);
                Assert.True(Size(RepairPipeline.LoadMesh(path).Mesh!).EpsilonEqual(new Vector3d(80, 40, 20), 1e-4));
            }
            byte[] before = File.ReadAllBytes(model), old = File.ReadAllBytes(part);

            foreach (string[] wrong in new[]
            {
                [], [model], ["--out", part], [model, "--out", part, "--size"], [model, "--out", part, "--size=80"], [model, "--out", part, "--sizes", "80"],
                [model, "--out", part, "--size", "4"], [model, "--out", part, "--size", "80,5"], [model, "--out", part, "--size", "80", "--size", "90"],
                [model, "--out", part, "--out", part], [model, model, "--out", part], [model, "--out", "b.obj"], [model, "--out", model], new[] { model, "--out", Path.Combine(dir, ".", "a.stl") }
            }) Assert.Equal((2, ""), (Run(wrong).Code, Run(wrong).Out));
            Assert.Equal(1, Run(Path.Combine(dir, "none.stl"), "--out", part).Code);
            Assert.Equal(1, Run(model, "--out", Path.Combine(dir, "none", "b.stl")).Code);
            Assert.Equal(before, File.ReadAllBytes(model));
            Assert.Equal(old, File.ReadAllBytes(part));
            Assert.Equal(3, Directory.GetFiles(dir).Length);   // nothing temporary is left

            if (OperatingSystem.IsWindows()) return;   // (links need a right there)
            string folder = Path.Combine(dir, "folder"), link = Path.Combine(dir, "link.stl");
            Directory.CreateSymbolicLink(folder, ".");
            File.CreateSymbolicLink(link, "a.stl");
            foreach ((string from, string to) in new[] { (link, model), (model, link), (model, Path.Combine(folder, "a.stl")), (Path.Combine(folder, "a.stl"), model) })
                Assert.Equal(2, Run(from, "--out", to, "--size", "60").Code);
            Assert.Equal(before, File.ReadAllBytes(model));
        }
        finally { Directory.Delete(dir, true); }
    }

    [Fact]
    public void Command_APartThatStlCannotHoldIsNotWritten()
    {
        // two blocks that differ by 1e-6 mm: the union has slivers that are flat in the floats of an STL file
        var a = new Vector3d(20, 1e-6, 1e-6);
        DMesh3 two = Box(40, 40, 40), other = Box(40, 40, 40);
        MeshTransforms.Translate(other, a);
        MeshEditor.Append(two, other);
        PartPreparation.Result r = PartPreparation.Prepare(two);
        IsGoodPart(r);
        string dir = Directory.CreateTempSubdirectory().FullName, stl = Path.Combine(dir, "a.stl");
        try
        {
            File.WriteAllText(stl, "old");
            Assert.Contains(".3mf", PrepareCommand.Write(r.Part!, stl));
            Assert.Equal("old", File.ReadAllText(stl));
            Assert.Equal("", PrepareCommand.Write(r.Part!, Path.Combine(dir, "a.3mf")));
            Assert.Equal(2, Directory.GetFiles(dir).Length);
        }
        finally { Directory.Delete(dir, true); }
    }
}
