using g3;
using gs;
using PrintPrep.Core.Canaries;
using PrintPrep.Core.Checks;
using Xunit;

namespace PrintPrep.Tests;

public class LostVolumeTests
{
    private static DMesh3 Box(double side, Vector3d center = default) => new(new TrivialBox3Generator { Box = new Box3d(center, 0.5 * side * Vector3d.One) }.Generate().MakeDMesh());

    private static DMesh3 Reversed(DMesh3 m) { m.ReverseOrientation(); return m; }

    private static DMesh3 Together(params DMesh3[] parts)
    {
        var all = new DMesh3();
        foreach (DMesh3 p in parts) MeshEditor.Append(all, p);
        return all;
    }

    private static DMesh3 Sheets(double scale)
    {
        var m = new DMesh3();
        foreach (Vector3d d in new[] { new Vector3d(20 * scale, 0, 0), new Vector3d(0, 3 * scale, 0) })
        {
            int a = m.AppendVertex(-d), b = m.AppendVertex(d), c = m.AppendVertex(d + new Vector3d(0, 0, 6 * scale)), e = m.AppendVertex(-d + new Vector3d(0, 0, 6 * scale));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, c, e);
        }
        return m;
    }

    // a box without its top: whether it is meant as solid nobody can say, but it is no closed volume either
    private static DMesh3 WithoutTop(double side, double height = 20)
    {
        DMesh3 box = Box(side);
        foreach (int t in box.TriangleIndices().Where(t => box.GetTriNormal(t).z > 0.9).ToArray()) box.RemoveTriangle(t);
        foreach (int v in box.VertexIndices()) { Vector3d p = box.GetVertex(v); box.SetVertex(v, new Vector3d(p.x, p.y, p.z * height / side)); }
        return box;
    }

    [Theory]
    [InlineData("plates", "hollow", 0.35, 0.15)]
    [InlineData("plates that meet", "kept", 0.35, 0.15)]
    [InlineData("sheets", "kept", 0.25, 0.21)]
    [InlineData("large sheets", "kept", 0.6, 0.21)]
    [InlineData("box without its top", "hollow", 0.5, 0.21)]      // (its lower part is enclosed by every measure: the strict side)
    [InlineData("flat box without its top", "unclear", 0.25, 0.21)]
    public void ASkinThatWentInsideIsHollow(string shape, string verdict, double alpha, double offset)
    {
        DMesh3 input = shape switch
        {
            "plates" => CanaryGenerators.CreateBoxOfPlates(40),
            "plates that meet" => CanaryGenerators.CreateBoxOfPlates(40, share: 1),
            "box without its top" => WithoutTop(20),
            "flat box without its top" => WithoutTop(20, height: 7),
            _ => Sheets(shape == "sheets" ? 1 : 3)
        };
        var wrap = new MeshAlphaWrap(input) { Alpha = alpha, Offset = offset };
        Assert.True(wrap.Compute());
        LostVolume.Result r = LostVolume.Measure(input, wrap.Result);
        Assert.True(verdict == r.Verdict, r.ToString());
        if (shape == "plates") Assert.InRange(r.OfSolid, 0.8, 1.0);
        if (shape == "plates that meet") Assert.Equal((0.0, 0.0, 0.0), (r.OfSolid, r.OfPossible, r.ByRays));
    }

    // the skin is given here: the outer box, a shell with a hollow in it, or only the smaller part
    [Theory]
    [InlineData(18.0, 0.729)]
    [InlineData(6.0, 0.027)]    // below the limit
    [InlineData(8.0, 0.064)]    // above it
    public void TheLostShareIsTheVolumeOfTheHollow(double hollow, double share)
    {
        LostVolume.Result r = LostVolume.Measure(Box(20), Together(Box(20), Reversed(Box(hollow))));
        Assert.InRange(r.OfSolid, share - 0.004, share + 0.004);
        Assert.InRange(r.ToPart, share / (1 - share) * 0.97, share / (1 - share) * 1.03);
        Assert.InRange(r.ByRays, share - 0.02, share + 0.02);
        Assert.Equal(share > LostVolume.MaxLost ? "hollow" : "kept", r.Verdict);
    }

    [Fact]
    public void PiecesOfOppositeDirectionThatCancelGiveNoTrustedReference()
    {
        // twice the same box, one inside out and a little larger: the winding number is 0 between them and inside
        DMesh3 file = Together(Box(20), Reversed(Box(20.2)));
        LostVolume.Result r = LostVolume.Measure(file, Together(Box(20.4), Reversed(Box(19))));
        Assert.Equal("unclear", r.Verdict);
        Assert.InRange(r.OfPossible, 0.8, 1.0);
    }

    [Fact]
    public void AHollowSpaceOfTheFileIsNoLoss()
    {
        DMesh3 file = Together(Box(20), Reversed(Box(16)));
        LostVolume.Result r = LostVolume.Measure(file, new DMesh3(file));
        Assert.Equal(0, r.OfSolid);
    }

    [Fact]
    public void ASliverNextToALargePartDoesNotDecide()
    {
        // 0.8 % of the volume, all of it lost
        LostVolume.Result r = LostVolume.Measure(Together(WithoutTop(20), Box(4, new Vector3d(30, 0, 0))), Box(20));
        Assert.True(r.OfSolid <= 1 && r.ToPart < LostVolume.MaxLost);
    }

    [Fact]
    public void ItIsTheSameTwice()
    {
        DMesh3 file = Box(20), skin = Together(Box(20), Reversed(Box(8)));
        Assert.Equal(LostVolume.Measure(file, skin), LostVolume.Measure(file, skin));
    }
}
