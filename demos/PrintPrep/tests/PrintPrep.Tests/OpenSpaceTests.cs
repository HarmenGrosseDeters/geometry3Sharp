using g3;
using gs;
using PrintPrep.Core.Checks;
using PrintPrep.Core.Pipeline;
using Xunit;

namespace PrintPrep.Tests;

/// <summary>Open files as thin-walled shells: what is open, and what is a body with a hole (OpenSpace).</summary>
public class OpenSpaceTests
{
    // a box of small faces; the ones that drop(center, normal) names are missing
    private static DMesh3 Box(Vector3d center, Vector3d half, int edge, Func<Vector3d, Vector3d, bool> drop)
    {
        DMesh3 box = new GridBox3Generator { Box = new Box3d(center, half), EdgeVertices = edge + 1, NoSharedVertices = false }.Generate().MakeDMesh();
        foreach (int t in box.TriangleIndices().ToArray())
            if (drop(box.GetTriCentroid(t), box.GetTriNormal(t))) box.RemoveTriangle(t);
        return new DMesh3(box, true);
    }

    private static DMesh3 Shape(string name)
    {
        var half = 10 * Vector3d.One;
        switch (name)
        {
            case "no bottom": return Box(Vector3d.Zero, half, 10, (c, n) => n.z < -0.9);
            case "tube": return Box(Vector3d.Zero, new Vector3d(4, 4, 10), 10, (c, n) => Math.Abs(n.z) > 0.9);
            case "hole": return Box(Vector3d.Zero, half, 20, (c, n) => n.z > 0.9 && Math.Abs(c.x) < 1 && Math.Abs(c.y) < 1);
            case "slit": return Box(Vector3d.Zero, half, 20, (c, n) => n.z > 0.9 && c.x > 0 && c.x < 1);
            case "neck":    // two bodies, one on the other, with a hole between them, and one at the top
                DMesh3 body = Box(new Vector3d(0, 0, -4), 6 * Vector3d.One, 12, (c, n) => n.z > 0.9 && Math.Abs(c.x) < 1 && Math.Abs(c.y) < 1);
                MeshEditor.Append(body, Box(new Vector3d(0, 0, 6), 4 * Vector3d.One, 8, (c, n) => Math.Abs(n.z) > 0.9 && Math.Abs(c.x) < 1 && Math.Abs(c.y) < 1));
                return body;
            default: throw new ArgumentException(name);
        }
    }

    [Theory]
    [InlineData("no bottom", "kept")]
    [InlineData("tube", "kept")]
    [InlineData("hole", "hollow")]
    [InlineData("slit", "hollow")]
    [InlineData("neck", "hollow")]
    public void AnOpenFileMayBeAShellAndABodyWithAHoleMayNot(string shape, string verdict)
    {
        DMesh3 file = Shape(shape);
        var wrap = new MeshAlphaWrap(file) { Alpha = shape == "slit" ? 0.4 : 0.5, Offset = 0.21 };
        Assert.True(wrap.Compute());
        Assert.Equal("hollow", LostVolume.Measure(file, wrap.Result, verdictOnly: true).Verdict);      // without the rule all of them are refused
        LostVolume.Result r = LostVolume.Measure(file, wrap.Result, verdictOnly: true, openIsFine: true);
        Assert.True(verdict == r.Verdict, r.ToString());
    }

    [Fact]
    public void APlaceNearAWallIsNoGap()
    {
        OpenSpace open = Space(Shape("no bottom")), hole = Space(Shape("hole"));
        foreach (double x in new[] { 0, 5, 9, 9.9, 9.99 })     // (a cell is 0.2 wide)
            Assert.False(open.IsBehindAGap(new Vector3d(x, 0.3, 2)), $"{x}");
        foreach (double x in new[] { 0.0, 3, 6 })
            Assert.True(hole.IsBehindAGap(new Vector3d(x, 0.3, -2)), $"{x}");
        Assert.False(hole.IsBehindAGap(new Vector3d(0, 0, 10.5)));      // in front of the hole
        OpenSpace narrow = Space(Box(Vector3d.Zero, new Vector3d(0.15, 0.15, 10), 4, (c, n) => Math.Abs(n.z) > 0.9));
        Assert.True(narrow.IsBehindAGap(Vector3d.Zero));                // open, but too narrow for the grid to tell: the strict side
    }

    [Theory]
    [InlineData(1.0)]
    [InlineData(0.125)]
    [InlineData(1024.0)]
    public void ScaledByAPowerOfTwoAndRepeated_TheAnswersAreTheSame(double scale)
    {
        DMesh3 file = Shape("neck"), scaled = new DMesh3(file);
        MeshTransforms.Scale(scaled, scale);
        OpenSpace first = Space(file), other = Space(scaled);
        var rnd = new Random(1);
        int behind = 0;
        for (int i = 0; i < 2000; i++)
        {
            var p = new Vector3d(14 * rnd.NextDouble() - 7, 14 * rnd.NextDouble() - 7, 22 * rnd.NextDouble() - 11);
            bool gap = first.IsBehindAGap(p);
            Assert.Equal(gap, other.IsBehindAGap(scale * p));
            if (gap) behind++;
        }
        Assert.InRange(behind, 200, 1500);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Prepare_MakesAShellOnlyWhenAsked(bool openShells)
    {
        // open at a side, so that no bottom can be closed
        DMesh3 room = Box(Vector3d.Zero, 7 * Vector3d.One, 4, (c, n) => n.x > 0.9);
        PartPreparation.Result r = PartPreparation.Prepare(room, openShells: openShells);
        Assert.Equal((openShells, openShells), (r.Printable, r.Message.Contains("thin-walled shell")));
        if (!openShells) return;
        Assert.True(PrintPrep.Core.Oracles.MeshCleanlinessOracle.Check(r.Part!).Clean);
        Assert.InRange(Math.Abs(MeshMeasurements.VolumeArea(r.Part!, r.Part!.TriangleIndices(), r.Part!.GetVertex).x), 0.9 * 5 * 196 * 0.42, 1.1 * 5 * 196 * 0.42);
    }

    [Fact]
    public void Prepare_MakesNoShellOfABodyWithAHole()
    {
        DMesh3 file = Shape("hole");
        MeshTransforms.Scale(file, 0.5);
        Assert.DoesNotContain("thin-walled shell", PartPreparation.Prepare(file, openShells: true).Message);
    }

    private static OpenSpace Space(DMesh3 file)
    {
        AxisAlignedBox3d box = file.GetBounds();
        box.Expand(box.MaxDim / 64);
        return new OpenSpace(file, box);
    }
}
