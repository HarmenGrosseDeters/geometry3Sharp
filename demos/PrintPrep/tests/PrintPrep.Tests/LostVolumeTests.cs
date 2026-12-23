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
    [InlineData("large sheets", "kept", 1.0, 0.21)]
    [InlineData("box without its top", "hollow", 0.5, 0.21)]      // (its lower part is enclosed by every measure: the strict side)
    [InlineData("flat box without its top", "unclear", 0.25, 0.21)]
    public void ASkinThatWentInsideIsHollow(string shape, string verdict, double alpha, double offset)
    {
        DMesh3 input = shape switch
        {
            "plates" => CanaryGenerators.CreateBoxOfPlates(30),
            "plates that meet" => CanaryGenerators.CreateBoxOfPlates(40, share: 1),
            "box without its top" => WithoutTop(20),
            "flat box without its top" => WithoutTop(20, height: 7),
            _ => Sheets(shape == "sheets" ? 1 : 2)
        };
        var wrap = new MeshAlphaWrap(input) { Alpha = alpha, Offset = offset };
        Assert.True(wrap.Compute());
        LostVolume.Result r = LostVolume.Measure(input, wrap.Result);
        Assert.True(verdict == r.Verdict, r.ToString());
        LostVolume.Result fast = LostVolume.Measure(input, wrap.Result, verdictOnly: true);
        Assert.True(verdict == fast.Verdict, fast.ToString());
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
        // two boxes that cross, one inside out: the winding number is 0 where they overlap, and that is empty in the result
        DMesh3 file = Together(Box(20), Reversed(Box(20, new Vector3d(4, 4, 4))));
        LostVolume.Result r = LostVolume.Measure(file, Together(Box(30, new Vector3d(2, 2, 2)), Reversed(Box(15, new Vector3d(2, 2, 2)))));
        Assert.Equal(0, r.OfSolid, 1);
        Assert.Equal("unclear", r.Verdict);
        // the same where the bounds of one lie in those of the other
        DMesh3 ball = CanaryGenerators.CreateIcosphere(20, 3, Vector3d.Zero), crossing = Together(ball, Reversed(Box(18, new Vector3d(8, 8, 8))));
        Assert.Equal("unclear", LostVolume.Measure(crossing, crossing).Verdict);
    }

    [Fact]
    public void OnlyAPieceThatIsWhollyInsideIsAHollowSpace()
    {
        // an inside-out box of which only the corners stick out of a ball; the middle of every triangle is inside
        foreach (double side in new[] { 12.0, 15.0 })
        {
            DMesh3 corners = Together(CanaryGenerators.CreateIcosphere(10, 3, Vector3d.Zero), Reversed(Box(side)));
            Assert.Equal("unclear", LostVolume.Measure(corners, corners).Verdict);
        }
        // an inside-out box beside an octahedron, but within its bounds, and a box that crosses it
        var beside = new DMesh3();
        foreach (Vector3d d in new[] { Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ }) { beside.AppendVertex(10 * d); beside.AppendVertex(-10 * d); }
        for (int i = 0; i < 8; i++)
        {
            int x = i & 1, y = 2 + ((i >> 1) & 1), z = 4 + (i >> 2);
            beside.AppendTriangle(x, (x + y + z) % 2 == 0 ? y : z, (x + y + z) % 2 == 0 ? z : y);
        }
        Assert.InRange(MeshMeasurements.VolumeArea(beside, beside.TriangleIndices(), beside.GetVertex).x, 1333, 1334);
        beside = Together(beside, Reversed(Box(6, new Vector3d(6.9, 6.9, 6.9))), Box(6, new Vector3d(6.9, 6.9, 8.9)));
        Assert.Equal("unclear", LostVolume.Measure(beside, beside).Verdict);
    }

    [Fact]
    public void AHollowSpaceIsFoundInAnyOrder_ButOnlyInAClosedPiece()
    {
        DMesh3 file = Together(Reversed(Box(16)), Box(20));
        Assert.Equal((0.0, "kept"), (LostVolume.Measure(file, file).OfPossible, LostVolume.Measure(file, file).Verdict));
        DMesh3 open = Together(WithoutTop(20), Reversed(Box(12, new Vector3d(0, 0, -2))));
        Assert.Equal("unclear", LostVolume.Measure(open, open).Verdict);
    }

    [Theory]
    [InlineData(20, 16, 0)]
    [InlineData(20, 8, 0)]
    [InlineData(40, 36, 0)]
    [InlineData(20, 16, 12)]     // with a solid in the hollow space, which has a hollow space itself
    public void AHollowSpaceOfTheFileIsNoLoss(double side, double hollow, double core)
    {
        DMesh3 file = Together(Box(side), Reversed(Box(hollow)));
        if (core > 0) MeshEditor.Append(file, Together(Box(core), Reversed(Box(core - 2))));
        foreach (bool insideOut in new[] { false, true })
        {
            DMesh3 stored = insideOut ? Reversed(new DMesh3(file)) : file;
            LostVolume.Result r = LostVolume.Measure(stored, new DMesh3(file));
            Assert.Equal((0.0, 0.0, "kept"), (r.OfSolid, r.OfPossible, r.Verdict));
        }
        // the solid in it is still a solid
        if (core > 0) Assert.NotEqual("kept", LostVolume.Measure(file, Together(Box(side), Reversed(Box(hollow)))).Verdict);
    }

    [Fact]
    public void ASliverNextToALargePartDoesNotDecide()
    {
        // a cube of 0.8 % of the volume is left as a shell; the rest is an open box, which holds few or no solid points
        DMesh3 open = WithoutTop(20), closed = Box(20), small = Box(4, new Vector3d(30, 0, 0));
        foreach (DMesh3 m in new[] { open, closed }) MeshTransforms.Scale(m, 1, 1, 0.25);
        LostVolume.Result r = LostVolume.Measure(Together(open, small), Together(closed, Together(small, Reversed(Box(3.9, new Vector3d(30, 0, 0))))));
        Assert.InRange(r.OfSolid, 2 * LostVolume.MaxLost, 1);
        Assert.InRange(r.ToPart, 0.001, LostVolume.MaxLost);
        Assert.False(r.TooMuch);
    }

    // The full measure stops at 20,000 points of the part; the limit is 5 %
    [Theory]
    [InlineData(0, 0, 0, 100, false)]         // too few points to be sure of anything
    [InlineData(0, 0, 0, 1000, true)]         // nothing lost
    [InlineData(0, 0, 900, 1000, true)]
    [InlineData(45, 0, 900, 1000, false)]     // near the limit
    [InlineData(500, 0, 900, 1000, true)]     // hollow
    [InlineData(20, 0, 20, 1000, false)]      // all of the few solid points: surely above 5 % of those, but of the part it is near
    [InlineData(20, 0, 20, 10000, true)]      // surely less than 5 % of the part
    [InlineData(0, 500, 900, 1000, true)]     // unclear
    [InlineData(45, 500, 900, 1000, false)]   // hollow or unclear is still open
    [InlineData(0, 50, 900, 1000, false)]     // unclear or kept is still open
    public void ItStopsOnlyWhenTheVerdictIsSure(long lost, long possible, long solid, double ofPart, bool sure) =>
        Assert.Equal(sure, LostVolume.IsSure(lost, possible, solid, ofPart));

    [Fact]
    public void ItIsTheSameTwice()
    {
        DMesh3 file = Box(20), skin = Together(Box(20), Reversed(Box(8)));
        Assert.Equal(LostVolume.Measure(file, skin), LostVolume.Measure(file, skin));
    }
}
