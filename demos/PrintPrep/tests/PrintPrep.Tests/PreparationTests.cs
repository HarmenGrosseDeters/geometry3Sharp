using g3;
using PrintPrep.Core.Checks;
using PrintPrep.Core.Pipeline;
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

    [Theory]
    [InlineData(1, 0, 40)]        // read as mm
    [InlineData(0.01, 0, 100)]    // 0.4 units: an unlikely size in mm
    [InlineData(1, 80, 80)]
    [InlineData(100, 80, 80)]
    public void AGoodPartGetsTheSizeAskedFor(double unit, double sizeMm, double expected)
    {
        PartPreparation.Result r = PartPreparation.Prepare(Box(40 * unit, 20 * unit, 10 * unit), sizeMm);
        IsGoodPart(r);
        Assert.True(Size(r.Part!).EpsilonEqual(new Vector3d(1, 0.5, 0.25) * expected, 1e-9), Size(r.Part!).ToString());
        Assert.Equal(expected, r.SizeMm, 9);
    }

    [Fact]
    public void AThinPlateIsThickenedAtItsSize()
    {
        PartPreparation.Result r = PartPreparation.Prepare(Box(60, 60, 0.2));
        IsGoodPart(r);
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
        Assert.Equal(12.0, r.SizeMm, 9);
        Assert.Contains("Scaled up from 6 mm", r.Message);
        Assert.False(kept.Printable);
        Assert.Null(kept.Part);
        Assert.Contains("printable at 12 mm", kept.Message);
    }

    [Theory]
    [InlineData(0, 40)]
    [InlineData(60, 60)]
    public void AnOpenSurfaceGetsASkin(double sizeMm, double expected)
    {
        // two crossing cards, as plants in web models are made
        var cards = new DMesh3();
        foreach (Vector3d d in new[] { new Vector3d(20, 0, 0), new Vector3d(0, 3, 0) })
        {
            int a = cards.AppendVertex(-d), b = cards.AppendVertex(d), c = cards.AppendVertex(d + new Vector3d(0, 0, 6)), e = cards.AppendVertex(-d + new Vector3d(0, 0, 6));
            cards.AppendTriangle(a, b, c);
            cards.AppendTriangle(a, c, e);
        }
        PartPreparation.Result r = PartPreparation.Prepare(cards, sizeMm);
        IsGoodPart(r);
        Assert.Contains("closed skin", r.Message);
        Assert.InRange(Size(r.Part!).x, expected + 0.40, expected + 0.45);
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
        Assert.Throws<ArgumentOutOfRangeException>(() => PartPreparation.Prepare(Box(1, 1, 1), double.NaN));
    }
}
