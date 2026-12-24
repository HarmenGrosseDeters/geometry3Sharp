using g3;
using gs;
using PrintPrep.Core.Checks;
using PrintPrep.Core.Pipeline;
using Xunit;

namespace PrintPrep.Tests;

/// <summary>Open files as thin-walled shells: what is open, and what is a body with a hole (OpenShell, OpenSpace).</summary>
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
            case "vase": return Box(Vector3d.Zero, new Vector3d(4, 4, 10), 10, (c, n) => n.z > 0.9);
            case "room": return Box(Vector3d.Zero, new Vector3d(10, 10, 5), 10, (c, n) => n.x > 0.9);
            case "large hole": return Box(Vector3d.Zero, half, 8, (c, n) => n.z > 0.9 && Math.Abs(c.x) < 5 && Math.Abs(c.y) < 5);
            case "plate": return Plate(1);
            case "plate, larger hole": return Plate(3);
            case "rod": return Box(Vector3d.Zero, new Vector3d(3, 3, 20), 40, (c, n) => n.x > 0.9 && Math.Abs(c.y) < 1 && Math.Abs(c.z) < 1);
            case "plate below a sheet": return Beside(Plate(1), Box(new Vector3d(0, 0, 8), new Vector3d(20, 20, 1), 4, (c, n) => n.z < 0.9), 0);
            case "open box, plate": return Beside(Shape("no bottom"), Plate(1), 40);
            case "open box, rod": return Beside(Shape("no bottom"), Shape("rod"), 20);
            case "open box, small box with a hole": return Beside(Shape("no bottom"), Box(Vector3d.Zero, 4 * Vector3d.One, 8, (c, n) => n.z > 0.9 && Math.Abs(c.x) < 1 && Math.Abs(c.y) < 1), 20);
            case "open box, closed box": return Beside(Shape("no bottom"), Box(Vector3d.Zero, half, 4, (_, _) => false), 30);
            case "open box, head behind a neck":    // the head is 3 % of the solid
                DMesh3 figure = Box(Vector3d.Zero, half, 20, (c, n) => n.z < -0.9 || n.z > 0.9 && Math.Abs(c.x) < 1 && Math.Abs(c.y) < 1);
                MeshEditor.Append(figure, Box(new Vector3d(0, 0, 13), 3 * Vector3d.One, 6, (c, n) => n.z < -0.9 && Math.Abs(c.x) < 1 && Math.Abs(c.y) < 1));
                return figure;
            case "open box on a plate":    // only their walls part the two, and the plate is 3 cells thick
                DMesh3 plate = Box(new Vector3d(0, 0, -1), new Vector3d(30, 30, 1), 30, (c, n) => n.z > 0.9 && Math.Abs(c.x - 15) < 1 && Math.Abs(c.y - 1) < 1);
                MeshEditor.Append(plate, Box(new Vector3d(0, 0, 10), half, 10, (c, n) => n.z > 0.9));
                return plate;
            case "small box with a hole in an open box, reversed":
            case "small box with a hole in an open box, half its faces turned":    // the winding numbers of the file alone take its inside for empty
                DMesh3 small = Box(Vector3d.Zero, 4 * Vector3d.One, 8, (c, n) => n.z > 0.9 && Math.Abs(c.x) < 1 && Math.Abs(c.y) < 1);
                DMesh3 inside = new();
                foreach (int t in small.TriangleIndices())     // (as loose triangles, or two neighbours could not face both ways)
                {
                    Index3i f = small.GetTriangle(t);
                    bool turn = name.EndsWith("reversed") || t % 2 == 0;
                    int a = inside.AppendVertex(small.GetVertex(f.a)), b = inside.AppendVertex(small.GetVertex(f.b)), c = inside.AppendVertex(small.GetVertex(f.c));
                    inside.AppendTriangle(a, turn ? c : b, turn ? b : c);
                }
                return Beside(Shape("no bottom"), new DMesh3(inside, true), 0);
            case "flat box with a hole in an open box":    // 2 % of the part, and less than two cells from its middle to its walls
                DMesh3 large = Box(Vector3d.Zero, new Vector3d(50, 50, 10), 50, (c, n) => n.z < -0.9);
                // (in two pieces that do not meet, so that HoledBodies does not see it)
                MeshEditor.Append(large, Box(Vector3d.Zero, new Vector3d(3.5, 3.5, 1.5), 10, (_, n) => n.z > 0.9));
                MeshEditor.Append(large, Box(new Vector3d(0, 0, 0.01), new Vector3d(3.5, 3.5, 1.5), 10, (c, n) => n.z < 0.9 || Math.Abs(c.x) < 0.7 && Math.Abs(c.y) < 0.7));
                return large;
            case "small box in an open box, its hole to the opening":    // it sees the sky through both
                DMesh3 open = Box(Vector3d.Zero, new Vector3d(40, 40, 10), 40, (c, n) => n.z < -0.9);
                MeshEditor.Append(open, Box(new Vector3d(3, 2, -4), new Vector3d(5, 5, 1.5), 20, (c, n) => n.z < -0.9 && Math.Abs(c.x - 3) < 1.5 && Math.Abs(c.y - 2) < 1.5));
                return open;
            case "open box with a shelf":    // below the closed shelf there is no sky, but the skin keeps the shelf solid
                DMesh3 shelves = Box(Vector3d.Zero, new Vector3d(40, 40, 10), 40, (c, n) => n.z < -0.9);
                MeshEditor.Append(shelves, Box(new Vector3d(3, 2, -4), new Vector3d(10, 10, 1.5), 20, (_, _) => false));
                return shelves;
            case "tiny box with a hole in an open box":    // 0.6 % of the part
                DMesh3 wide = Box(Vector3d.Zero, new Vector3d(35, 35, 10), 35, (c, n) => n.z < -0.9);
                MeshEditor.Append(wide, Box(new Vector3d(3, 2, -4), new Vector3d(1.5, 1.5, 1.5), 12, (c, n) => n.z < -0.9 && Math.Abs(c.x - 3) < 0.8 && Math.Abs(c.y - 2) < 0.8));
                return wide;
            default: throw new ArgumentException(name);
        }
    }

    // 40 x 40 x 6 in faces of 2, with a hole of 2 or 6 in the top
    private static DMesh3 Plate(double half) => Box(Vector3d.Zero, new Vector3d(20, 20, 3), 20, (c, n) => n.z > 0.9 && Math.Abs(c.x - 1) < half && Math.Abs(c.y - 1) < half);

    private static DMesh3 Beside(DMesh3 a, DMesh3 b, double x)
    {
        MeshTransforms.Translate(b, new Vector3d(x, 0, 0));
        MeshEditor.Append(a, b);
        return a;
    }

    [Theory]
    [InlineData("vase", "kept")]
    [InlineData("room", "kept")]
    [InlineData("large hole", "hollow")]
    [InlineData("plate", "hollow")]
    [InlineData("plate, larger hole", "hollow")]
    [InlineData("rod", "hollow")]
    [InlineData("plate below a sheet", "hollow")]
    [InlineData("open box, plate", "hollow")]
    [InlineData("open box, rod", "hollow")]
    [InlineData("open box, small box with a hole", "hollow")]
    [InlineData("open box, closed box", "kept")]
    [InlineData("open box, head behind a neck", "hollow")]
    [InlineData("open box on a plate", "hollow")]
    [InlineData("small box with a hole in an open box, reversed", "hollow")]
    [InlineData("small box with a hole in an open box, half its faces turned", "hollow")]
    [InlineData("flat box with a hole in an open box", "hollow")]
    [InlineData("small box in an open box, its hole to the opening", "hollow")]
    [InlineData("open box with a shelf", "kept")]
    [InlineData("tiny box with a hole in an open box", "hollow")]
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
        if (shape is not ("flat box with a hole in an open box" or "small box in an open box, its hole to the opening" or "open box with a shelf" or "tiny box with a hole in an open box"))     // (unclear without the rule, after a long count)
            Assert.Equal("hollow", LostVolume.Measure(file, wrap.Result, verdictOnly: true).Verdict);      // without the rule all of them are refused
        OpenShell.Result r = OpenShell.Measure(file, wrap.Result);
        Assert.True(verdict == r.Verdict, r.ToString());
        if (shape == "tube") Assert.Equal(r, OpenShell.Measure(file, wrap.Result));      // (repeated, and parallel)
    }

    // 60 x 60 x 0.5 between two planes of the grid, which are 0.6 apart
    [Fact]
    public void APlateThinnerThanTheGridIsFoundByTheSamples()
    {
        DMesh3 Made(double z, Func<Vector3d, bool> hole) => Box(Vector3d.Zero, new Vector3d(30, 30, z), 30, (c, n) => n.z > 0.9 && hole(c));
        DMesh3 skin = Made(0.25, _ => false), inside = Made(0.2, _ => false);
        inside.ReverseOrientation();
        MeshEditor.Append(skin, inside);
        DMesh3 file = Made(0.25, _ => true), top = Box(new Vector3d(0, 0, 0.01), new Vector3d(30, 30, 0.25), 30, (c, n) => n.z < 0.9 || Math.Abs(c.x - 1) < 1 && Math.Abs(c.y - 1) < 1);
        MeshEditor.Append(file, top);      // (in two pieces, or HoledBodies would find it)
        OpenShell.Result r = OpenShell.Measure(file, skin);
        Assert.Equal((0.0, "hollow"), (r.Emptied, r.Verdict));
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
        // the same bodies, and the sky from them
        List<(List<Vector3d> Places, double Sky)> one = first.Bodies(InBoxes), two = other.Bodies(p => InBoxes(p / scale));
        Assert.Equal(one.Select(b => (b.Places.Count, b.Sky)), two.Select(b => (b.Places.Count, b.Sky)));
        Assert.Equal(2, one.Count);     // parted at the neck

        static bool InBoxes(Vector3d p) => Math.Max(Math.Abs(p.x), Math.Abs(p.y)) < (p.z < 2 ? 6 : 4) && p.z > -10 && p.z < 10;
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Prepare_MakesAShellUnlessToldNotTo(bool openShells)
    {
        // open at a side, so that no bottom can be closed
        DMesh3 room = Box(Vector3d.Zero, 7 * Vector3d.One, 4, (c, n) => n.x > 0.9);
        PartPreparation.Result r = openShells ? PartPreparation.Prepare(room) : PartPreparation.Prepare(room, openShells: false);
        Assert.Equal((openShells, openShells), (r.Printable, r.Message.Contains("thin-walled shell")));
        if (!openShells) return;
        Assert.True(PrintPrep.Core.Oracles.MeshCleanlinessOracle.Check(r.Part!).Clean);
        Assert.InRange(Math.Abs(MeshMeasurements.VolumeArea(r.Part!, r.Part!.TriangleIndices(), r.Part!.GetVertex).x), 0.9 * 5 * 196 * 0.42, 1.1 * 5 * 196 * 0.42);
    }

    [Fact]
    public void Prepare_PrintsNoHollowPlateBesideAnOpenPart()
    {
        DMesh3 file = Shape("plate below a sheet");
        MeshTransforms.Scale(file, 0.5);
        PartPreparation.Result r = PartPreparation.Prepare(file);
        Assert.True(!r.Printable || Math.Abs(MeshMeasurements.VolumeArea(r.Part!, r.Part!.TriangleIndices(), r.Part!.GetVertex).x) > 1200, r.Message);
    }

    private static OpenSpace Space(DMesh3 file)
    {
        AxisAlignedBox3d box = file.GetBounds();
        box.Expand(box.MaxDim / 64);
        return new OpenSpace(file, box);
    }
}
