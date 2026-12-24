using System.Text.Json;
using g3;
using PrintPrep.Core.Pipeline;
using Xunit;

namespace PrintPrep.Tests;

/// <summary>The judge of the comparison with other tools: the same limits for every tool.</summary>
public class CompareTests
{
    private static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1) => new TrivialBox3Generator
    {
        Box = new Box3d(new Vector3d((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), new Vector3d((x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2))
    }.Generate().MakeDMesh();

    private static DMesh3 With(DMesh3 a, DMesh3 b, bool inward = false)
    {
        var m = new DMesh3(a);
        if (inward) b.ReverseOrientation();
        MeshEditor.Append(m, b);
        return m;
    }

    [Fact]
    public void Judge_TellsWhatIsWrong()
    {
        DMesh3 block = Box(0, 0, 0, 40, 40, 40), hollow = With(block, Box(10, 10, 10, 30, 30, 30), inward: true), two = With(block, Box(50, 0, 0, 60, 40, 40));
        Assert.Equal("", CompareCommand.Judge(two, two).Reason);
        Assert.Equal("shape_lost", CompareCommand.Judge(two, block).Reason);             // a part is gone
        Assert.Equal("hidden_lost", CompareCommand.Judge(hollow, block).Reason);         // only what nobody sees is gone
        Assert.Equal("too_thin", CompareCommand.Judge(Box(0, 0, 0, 40, 40, 0.2), Box(0, 0, 0, 40, 40, 0.2)).Reason);
        CompareCommand.Verdict crossing = CompareCommand.Judge(two, With(block, Box(30, 0, 0, 60, 30, 30)));
        Assert.Equal(("not_clean", "self-intersections"), (crossing.Reason, crossing.NotClean));
    }

    [Fact]
    public void Judge_LooksAtTheVolume()
    {
        DMesh3 block = Box(0, 0, 0, 40, 40, 40), hollow = With(block, Box(8, 8, 8, 32, 32, 32), inward: true), open = Box(0, 0, 0, 40, 40, 40);
        foreach (int t in open.TriangleIndices().Where(t => open.GetTriNormal(t).z < -0.9).ToArray()) open.RemoveTriangle(t);
        Assert.Equal("flat_side", CompareCommand.Judge(open, block).Reason);             // closed below
        Assert.Equal("hollow", CompareCommand.Judge(block, With(block, Box(0.5, 0.5, 0.5, 39.5, 39.5, 39.5), inward: true)).Reason);   // a shell of 0.5 mm
        Assert.Equal("", CompareCommand.Judge(hollow, RepairPipeline.Repair(hollow).Mesh!).Reason);    // a tool that keeps the hollow space
    }

    // `prepare` makes a thin-walled shell of it. The other tools are not asked for one, so the comparison counts none
    // Slow (5 to 10 s): the repair and a skin of a part over 100 mm
    [Fact]
    [Trait("Category", "Slow")]
    public void Command_CountsNoThinWalledShell()
    {
        string folder = Directory.CreateTempSubdirectory().FullName, model = Path.Combine(folder, "a.obj"), result = Path.Combine(folder, "r.obj");
        try
        {
            DMesh3 room = Box(0, 0, 0, 101, 5, 5);   // open at a side, so that no bottom can be closed; too long for a try at another size
            foreach (int t in room.TriangleIndices().Where(t => room.GetTriNormal(t).y > 0.9).ToList()) room.RemoveTriangle(t);
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteFile(model, [new WriteMesh(room)], WriteOptions.Defaults).code);
            var output = new StringWriter();
            Assert.Equal(0, CompareCommand.Run(["run", "prepare", model, result], output, TextWriter.Null));
            Assert.False(JsonDocument.Parse(output.ToString()).RootElement.GetProperty("ok").GetBoolean(), output.ToString());
            Assert.False(File.Exists(result));
        }
        finally { Directory.Delete(folder, true); }
    }

    [Fact]
    public void Command_WritesEveryDigitAndRunsOurWays()
    {
        string folder = Directory.CreateTempSubdirectory().FullName;
        try
        {
            string model = Path.Combine(folder, "m.obj"), input = Path.Combine(folder, "in.obj"), result = Path.Combine(folder, "out.obj");
            File.WriteAllText(model, "v 0 0 0\nv 20.1234567890123 0 0\nv 0 20 0\nv 0 0 20\nf 1 3 2\nf 1 2 4\nf 2 3 4\nf 3 1 4\n");
            Assert.Equal(0, CompareCommand.Run(["input", model, input], TextWriter.Null, TextWriter.Null));
            Assert.Contains("20.1234567890123", File.ReadAllText(input));
            foreach (string way in new[] { "repair", "prepare" })
            {
                var output = new StringWriter();
                Assert.Equal(0, CompareCommand.Run(["run", way, input, result], output, TextWriter.Null));
                Assert.True(JsonDocument.Parse(output.ToString()).RootElement.GetProperty("ok").GetBoolean());
                Assert.True(RepairPipeline.LoadMesh(result).Mesh!.IsClosed());
            }
            var verdict = new StringWriter();
            Assert.Equal(0, CompareCommand.Run(["judge", input, input], verdict, TextWriter.Null));
            Assert.Equal("", JsonDocument.Parse(verdict.ToString()).RootElement.GetProperty("Reason").GetString());
            Assert.Equal(2, CompareCommand.Run(["run", "other", input, result], TextWriter.Null, TextWriter.Null));
        }
        finally { Directory.Delete(folder, true); }
    }
}
