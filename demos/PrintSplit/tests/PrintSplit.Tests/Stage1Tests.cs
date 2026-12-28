using g3;
using PrintPrep.Core.Oracles;
using PrintSplit.Core;
using Xunit;
using Xunit.Abstractions;

namespace PrintSplit.Tests;

public sealed class Stage1Tests
{
    private readonly ITestOutputHelper _output;

    public Stage1Tests(ITestOutputHelper output) => _output = output;

    private static SplitOptions DefaultOptions(bool addPins = true, OutputFormat format = OutputFormat.ThreeMF) => new()
    {
        BuildVolume = new Vector3d(200, 200, 200),
        Clearance = 0.2,
        PinRadius = 3.0,
        MinPinRadius = 1.0,
        PinLength = 6.0,
        MinWall = 0.4,
        PinWallMargin = 1.2,
        PinSides = 32,
        PinsPerInterface = 2,
        AddPins = addPins,
        PlateMargin = 5.0,
        Format = format
    };

    private JudgeVerdict RunAndJudge(DMesh3 input, SplitOptions options, string label, string? outDir = null)
    {
        var pipe = new PrintSplitPipeline { Options = options };
        SplitResult res = pipe.RunMesh(input, outDir, label);
        Assert.Equal(SplitStatus.Success, res.Status);
        Assert.NotNull(res.RepairedMesh);

        if (options.AddPins)
        {
            Assert.True(res.Pins.Count >= res.Cuts.Count, $"{res.Pins.Count} pins for {res.Cuts.Count} cuts");
            Assert.True(res.Sweeps.Count >= res.Cuts.Count, $"{res.Sweeps.Count} sweeps for {res.Cuts.Count} cuts");
        }

        var pinless = res.Pieces.Select(p => p.PinlessWorldMesh).ToList();
        var pinned = res.Pieces.Select(p => p.FinalWorldMesh).ToList();
        var platePieces = res.Pieces.Select(p => (p.Placement.PlateIndex, p.PlateMesh)).ToList();

        JudgeVerdict verdict = IndependentSplitJudge.Judge(
            IndependentSplitJudge.Expected(res, options.MinWall),
            pinless,
            pinned,
            platePieces,
            res.Pins,
            options.BuildVolume,
            options.Clearance,
            options.MinWall,
            expectPins: options.AddPins);

        _output.WriteLine($"{label}: pieces={res.Pieces.Count}, cuts={res.Cuts.Count}, pins={res.Pins.Count}, plates={res.Plates.Count}, " +
                          $"sweeps={res.Sweeps.Count}, time={res.TotalMs:F1}ms | " +
                          $"pinlessVolErr={verdict.PinlessVolumeRelError:E2}, hd={verdict.RejoinedHausdorff:E2}, " +
                          $"pinVolErr={verdict.MaxPinVolumeRelError:E2}, gap=[{verdict.MeasuredMinGap:F5},{verdict.MeasuredMaxGap:F5}], " +
                          $"worstHoleWall={verdict.WorstHoleWallMm:F2}mm, passed={verdict.Passed}");
        if (!verdict.Passed)
            _output.WriteLine("  FAILURES: " + string.Join("; ", verdict.Failures));

        return verdict;
    }

    [Fact]
    public void OversizedBox_TwoPieces_PassesAllIndependentChecks()
    {
        DMesh3 box = ProceduralParts.Box(300, 100, 80);
        SplitOptions opts = DefaultOptions();

        string tmpDir = Path.Combine(Path.GetTempPath(), "printsplit_test_box_" + Guid.NewGuid().ToString("N"));
        try
        {
            JudgeVerdict v = RunAndJudge(box, opts, "OversizedBox", tmpDir);
            Assert.True(v.Passed, string.Join("\n", v.Failures));

            // Verify exported 3MF round-trips cleanly and matches plate pieces.
            string platePath = Path.Combine(tmpDir, "plate_01.3mf");
            Assert.True(File.Exists(platePath));
            Assert.True(File.Exists(Path.Combine(tmpDir, "report.json")));
            Assert.True(File.Exists(Path.Combine(tmpDir, "report.md")));

            List<DMesh3> reloaded = StandardMeshReader.ReadMeshes(platePath);
            Assert.NotNull(reloaded);
            Assert.Equal(2, reloaded.Count);
            foreach (DMesh3 m in reloaded)
                Assert.True(MeshCleanlinessOracle.Check(m, checkSelfIntersections: true).Clean);
            // what is written is what lies on the plate (on the bed, inside the printer)
            foreach (DMesh3 m in reloaded)
            {
                AxisAlignedBox3d b = m.GetBounds();
                Assert.InRange(b.Min.z, -1e-6, 1e-6);
                Assert.True(b.Min.x >= 0 && b.Min.y >= 0 && b.Max.x <= opts.BuildVolume.x && b.Max.y <= opts.BuildVolume.y, b.ToString());
            }
        }
        finally
        {
            if (Directory.Exists(tmpDir)) Directory.Delete(tmpDir, recursive: true);
        }
    }

    [Fact]
    public void LargeSlab_FourPiecesMultiCut_PassesAllIndependentChecks()
    {
        DMesh3 slab = ProceduralParts.Box(320, 260, 60);
        SplitOptions opts = DefaultOptions();

        var pipe = new PrintSplitPipeline { Options = opts };
        SplitResult res = pipe.RunMesh(slab, null, "LargeSlab");
        Assert.Equal(SplitStatus.Success, res.Status);
        Assert.True(res.Pieces.Count >= 4, $"Expected >= 4 pieces, got {res.Pieces.Count}");
        Assert.True(res.Pins.Count >= 4, $"Expected >= 4 pins, got {res.Pins.Count}");
        Assert.All(res.Sweeps, s => Assert.Equal(MeshSweepStatus.NoCollision, s.Status));

        JudgeVerdict v = IndependentSplitJudge.Judge(
            IndependentSplitJudge.Expected(res, opts.MinWall),
            res.Pieces.Select(p => p.PinlessWorldMesh).ToList(),
            res.Pieces.Select(p => p.FinalWorldMesh).ToList(),
            res.Pieces.Select(p => (p.Placement.PlateIndex, p.PlateMesh)).ToList(),
            res.Pins, opts.BuildVolume, opts.Clearance, opts.MinWall, expectPins: true);
        _output.WriteLine($"LargeSlab: {res.Pieces.Count} pieces, {res.Pins.Count} pins, {res.Plates.Count} plates, gap=[{v.MeasuredMinGap:F5},{v.MeasuredMaxGap:F5}]");
        Assert.True(v.Passed, string.Join("\n", v.Failures));
    }

    [Fact]
    public void LBracket_NonConvex_PassesAllIndependentChecks()
    {
        DMesh3 bracket = ProceduralParts.LBracket();
        JudgeVerdict v = RunAndJudge(bracket, DefaultOptions(), "LBracket");
        Assert.True(v.Passed, string.Join("\n", v.Failures));
    }

    [Fact]
    public void HollowBox_AnnularCutFaceAndCavityPreserved_PassesAllIndependentChecks()
    {
        DMesh3 hollow = ProceduralParts.HollowBox(280, 120, 90, wall: 14);
        JudgeVerdict v = RunAndJudge(hollow, DefaultOptions(), "HollowBox");
        Assert.True(v.Passed, string.Join("\n", v.Failures));
    }

    [Fact]
    public void TwinLegArch_MultiIslandSplit_PassesAllIndependentChecks()
    {
        DMesh3 arch = ProceduralParts.TwinLegArch();
        JudgeVerdict v = RunAndJudge(arch, DefaultOptions(), "TwinLegArch");
        Assert.True(v.Passed, string.Join("\n", v.Failures));
    }

    [Fact]
    public void BrokenRepairableBlock_RepairsAndSplitsCleanly()
    {
        DMesh3 broken = ProceduralParts.BrokenRepairableBlock();
        Assert.False(broken.IsClosed());
        JudgeVerdict v = RunAndJudge(broken, DefaultOptions(), "BrokenRepairableBlock");
        Assert.True(v.Passed, string.Join("\n", v.Failures));
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void StlExport_RoundTripsCleanly(bool binary)
    {
        DMesh3 box = ProceduralParts.Box(280, 90, 70);
        SplitOptions opts = DefaultOptions(format: OutputFormat.Stl) with { BinaryStl = binary };
        string tmpDir = Path.Combine(Path.GetTempPath(), "printsplit_test_stl_" + Guid.NewGuid().ToString("N"));
        try
        {
            JudgeVerdict v = RunAndJudge(box, opts, "StlExport", tmpDir);
            Assert.True(v.Passed, string.Join("\n", v.Failures));

            string[] stls = Directory.GetFiles(tmpDir, "*.stl");
            Assert.Equal(2, stls.Length);
            foreach (string stl in stls)
            {
                DMesh3 loaded = StandardMeshReader.ReadMesh(stl);
                Assert.NotNull(loaded);
                Assert.True(MeshCleanlinessOracle.Check(loaded, checkSelfIntersections: true).Clean);
            }
        }
        finally
        {
            if (Directory.Exists(tmpDir)) Directory.Delete(tmpDir, recursive: true);
        }
    }

    [Fact]
    public void NonSolids_AreRefusedClearly()
    {
        var pipe = new PrintSplitPipeline { Options = DefaultOptions() };

        SplitResult empty = pipe.RunMesh(new DMesh3(), label: "empty");
        Assert.Equal(SplitStatus.NotASolid, empty.Status);
        Assert.Contains("no triangles", empty.Message, StringComparison.OrdinalIgnoreCase);

        SplitResult flat = pipe.RunMesh(ProceduralParts.FlatSheet(), label: "flat");
        Assert.Equal(SplitStatus.NotASolid, flat.Status);
        Assert.Contains("flat", flat.Message, StringComparison.OrdinalIgnoreCase);

        SplitResult openShell = pipe.RunMesh(ProceduralParts.OpenHalfShell(), label: "open_shell");
        Assert.Equal(SplitStatus.NotASolid, openShell.Status);
        _output.WriteLine($"OpenHalfShell refusal: {openShell.Status} — {openShell.Message}");
    }

    // a small fin on a solid is lost, which the repair names: a warning, no surface model
    [Fact]
    public void ASolidWithASmallFin_IsSplit_WithAWarning()
    {
        DMesh3 m = ProceduralParts.Box(280, 90, 70);
        double top = m.CachedBounds.Max.z;
        Vector3d c = m.CachedBounds.Center;
        int i = m.AppendVertex(new Vector3d(c.x, c.y, top - 5)), j = m.AppendVertex(new Vector3d(c.x + 30, c.y, top - 5)), k = m.AppendVertex(new Vector3d(c.x + 30, c.y, top + 3)), l = m.AppendVertex(new Vector3d(c.x, c.y, top + 3));
        m.AppendTriangle(i, j, k);
        m.AppendTriangle(i, k, l);
        SplitResult r = new PrintSplitPipeline { Options = DefaultOptions() }.RunMesh(m, label: "fin");
        Assert.True(r.Status == SplitStatus.Success, r.Status + " " + r.Message);
        Assert.Contains(r.Warnings, w => w.Contains("lost or filled a piece"));
    }

    [Fact]
    public void Invariance_OriginalPose_PassesAllIndependentChecks()
    {
        DMesh3 basePart = ProceduralParts.LBracket(260, 220, 60, 70);
        JudgeVerdict vOrig = RunAndJudge(basePart, DefaultOptions(), "Invariance_Original");
        Assert.True(vOrig.Passed, string.Join("\n", vOrig.Failures));
    }

    [Fact]
    public void Invariance_Turned35Deg_GivesSameVerdict()
    {
        DMesh3 basePart = ProceduralParts.LBracket(260, 220, 60, 70);
        Quaterniond rot = new Quaterniond(new Vector3d(1, 2, 3).Normalized, 35.0);
        DMesh3 turned = ProceduralParts.TransformCopy(basePart, 1.0, rot, new Vector3d(25, -40, 15));
        JudgeVerdict vTurned = RunAndJudge(turned, DefaultOptions(), "Invariance_Turned35deg");
        Assert.True(vTurned.Passed, string.Join("\n", vTurned.Failures));
    }

    [Fact]
    public void Invariance_ScaledBy2Similarity_GivesSameVerdict()
    {
        DMesh3 basePart = ProceduralParts.LBracket(260, 220, 60, 70);
        DMesh3 scaled2 = ProceduralParts.TransformCopy(basePart, 2.0, Quaterniond.Identity, Vector3d.Zero);
        SplitOptions baseOpts = DefaultOptions();
        SplitOptions scaledOpts = baseOpts with
        {
            BuildVolume = baseOpts.BuildVolume * 2.0,
            Clearance = baseOpts.Clearance * 2.0,
            PinRadius = baseOpts.PinRadius * 2.0,
            MinPinRadius = baseOpts.MinPinRadius * 2.0,
            PinLength = baseOpts.PinLength * 2.0,
            MinWall = baseOpts.MinWall * 2.0,
            PinWallMargin = baseOpts.PinWallMargin * 2.0,
            PlateMargin = baseOpts.PlateMargin * 2.0
        };
        JudgeVerdict vScaledSim = RunAndJudge(scaled2, scaledOpts, "Invariance_Scaled2x_Similarity");
        Assert.True(vScaledSim.Passed, string.Join("\n", vScaledSim.Failures));
    }

    [Fact]
    public void Invariance_ScaledBy2FixedPrinter_GivesSameVerdict()
    {
        DMesh3 basePart = ProceduralParts.LBracket(260, 220, 60, 70);
        DMesh3 scaled2 = ProceduralParts.TransformCopy(basePart, 2.0, Quaterniond.Identity, Vector3d.Zero);
        JudgeVerdict vScaledFixedPrinter = RunAndJudge(scaled2, DefaultOptions(), "Invariance_Scaled2x_FixedPrinter");
        Assert.True(vScaledFixedPrinter.Passed, string.Join("\n", vScaledFixedPrinter.Failures));
    }

    [Fact]
    public void Cli_EndToEnd_SplitsSolidAndRefusesNonSolid()
    {
        string tmpDir = Path.Combine(Path.GetTempPath(), "printsplit_cli_test_" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(tmpDir);
        try
        {
            string boxPath = Path.Combine(tmpDir, "oversized_box.stl");
            string boxOut = Path.Combine(tmpDir, "out_box");
            IOWriteResult w1 = StandardMeshWriter.WriteMesh(boxPath, ProceduralParts.Box(290, 90, 70), WriteOptions.Defaults);
            Assert.Equal(IOCode.Ok, w1.code);

            int rcOk = PrintSplit.Cli.Program.Main(["split", boxPath, "--out", boxOut, "--format", "3mf"]);
            Assert.Equal(0, rcOk);
            Assert.True(File.Exists(Path.Combine(boxOut, "plate_01.3mf")));
            Assert.True(File.Exists(Path.Combine(boxOut, "report.json")));
            Assert.True(File.Exists(Path.Combine(boxOut, "report.md")));

            string flatPath = Path.Combine(tmpDir, "flat.stl");
            string flatOut = Path.Combine(tmpDir, "out_flat");
            IOWriteResult w2 = StandardMeshWriter.WriteMesh(flatPath, ProceduralParts.FlatSheet(), WriteOptions.Defaults);
            Assert.Equal(IOCode.Ok, w2.code);

            int rcFail = PrintSplit.Cli.Program.Main(["split", flatPath, "--out", flatOut]);
            Assert.Equal(1, rcFail);

            // Also verify the README Example 1 offline sample + split workflow.
            string samplePath = Path.Combine(tmpDir, "l-bracket.stl");
            string sampleOut = Path.Combine(tmpDir, "out_lbracket");
            Assert.Equal(0, PrintSplit.Cli.Program.Main(["sample", "l-bracket", samplePath]));
            Assert.Equal(0, PrintSplit.Cli.Program.Main(["split", samplePath, "--out", sampleOut, "--format", "3mf"]));
            Assert.True(File.Exists(Path.Combine(sampleOut, "plate_01.3mf")));
            Assert.True(File.Exists(Path.Combine(sampleOut, "plate_02.3mf")));
        }
        finally
        {
            if (Directory.Exists(tmpDir)) Directory.Delete(tmpDir, recursive: true);
        }
    }

    [Fact]
    public void PipelineReuseAndDeterminism_RepeatedRunsMatch()
    {
        DMesh3 box = ProceduralParts.Box(280, 100, 80);
        var pipe = new PrintSplitPipeline { Options = DefaultOptions() };

        SplitResult r1 = pipe.RunMesh(box, label: "run1");
        SplitResult r2 = pipe.RunMesh(box, label: "run2");

        Assert.Equal(SplitStatus.Success, r1.Status);
        Assert.Equal(SplitStatus.Success, r2.Status);
        Assert.Equal(r1.Pieces.Count, r2.Pieces.Count);
        Assert.Equal(r1.Pins.Count, r2.Pins.Count);
        Assert.Equal(r1.Plates.Count, r2.Plates.Count);

        for (int i = 0; i < r1.Pieces.Count; i++)
        {
            Assert.Equal(r1.Pieces[i].FinalWorldMesh.VertexCount, r2.Pieces[i].FinalWorldMesh.VertexCount);
            Assert.Equal(r1.Pieces[i].FinalWorldMesh.TriangleCount, r2.Pieces[i].FinalWorldMesh.TriangleCount);
            foreach (int vid in r1.Pieces[i].FinalWorldMesh.VertexIndices())
                Assert.Equal(r1.Pieces[i].FinalWorldMesh.GetVertex(vid), r2.Pieces[i].FinalWorldMesh.GetVertex(vid));
        }
    }

    // Several cuts one after the other on a turned part: oblique in the file's axes, so the cuts must be made in one frame.
    [Fact]
    public void TurnedSlab_SeveralCuts_AllCutFacesMatchAndRejoin()
    {
        Quaterniond rot = new Quaterniond(new Vector3d(1, 2, 3).Normalized, 35.0);
        DMesh3 slab = ProceduralParts.TransformCopy(ProceduralParts.Box(320, 260, 60), 1.0, rot, new Vector3d(25, -40, 15));
        SplitOptions opts = DefaultOptions();

        SplitResult res = new PrintSplitPipeline { Options = opts }.RunMesh(slab, null, "TurnedSlab");
        Assert.Equal(SplitStatus.Success, res.Status);
        // The frame turns with the part: as many pieces as for the slab that is not turned.
        SplitResult straight = new PrintSplitPipeline { Options = opts }.RunMesh(ProceduralParts.Box(320, 260, 60), null, "Slab");
        Assert.Equal(straight.Pieces.Count, res.Pieces.Count);
        Assert.All(res.Cuts, c => Assert.True(c.CutFacesMatch));
        Assert.All(res.Cuts, c => Assert.Equal(1.0, c.PlaneNormal.MaxAbs));

        JudgeVerdict v = IndependentSplitJudge.Judge(
            IndependentSplitJudge.Expected(res, opts.MinWall),
            res.Pieces.Select(p => p.PinlessWorldMesh).ToList(),
            res.Pieces.Select(p => p.FinalWorldMesh).ToList(),
            res.Pieces.Select(p => (p.Placement.PlateIndex, p.PlateMesh)).ToList(),
            res.Pins, opts.BuildVolume, opts.Clearance, opts.MinWall, expectPins: true);
        Assert.True(v.Passed, string.Join("\n", v.Failures));
    }

    // A later cut that moves a corner of an earlier cut face (SolidPlaneCut can, within 1e-6 of the size) is not accepted.
    [Fact]
    public void KeepsEarlierFaces_SeesAMovedCorner()
    {
        DMesh3 piece = ProceduralParts.Box(100, 100, 100);
        var earlier = new List<(Vector3d origin, Vector3d normal)> { (new Vector3d(0, 0, 100), Vector3d.AxisZ) };
        var cut = new gs.SolidPlaneCut(piece, new Vector3d(50, 0, 0), Vector3d.AxisX);
        Assert.True(cut.Compute());
        Assert.True(CutPlanner.KeepsEarlierFaces(piece, cut.Kept, cut.Removed, earlier));

        var moved = new DMesh3(cut.Kept, bCompact: true);
        int corner = moved.VertexIndices().First(v => moved.GetVertex(v).z == 100);
        moved.SetVertex(corner, moved.GetVertex(corner) - new Vector3d(0, 0, 1e-4));
        Assert.False(CutPlanner.KeepsEarlierFaces(piece, moved, cut.Removed, earlier));
    }

    // A face 0.1 mm beside the middle: a cut there would leave a flange of that thickness.
    [Theory]
    [InlineData(20, 100, 20)]
    [InlineData(80, 50, 40)]
    public void CutBesideAFace_LeavesNoThinFlange(double depth, double height, double otherHeight)
    {
        DMesh3 part = Union(ProceduralParts.Box(149.9, depth, height),
            ProceduralParts.Box(150.1, 100, otherHeight, new Vector3d(149.9, 0, 0)));
        SplitOptions opts = DefaultOptions();

        SplitResult res = new PrintSplitPipeline { Options = opts }.RunMesh(part, null, "Flange");
        Assert.Equal(SplitStatus.Success, res.Status);
        foreach (SplitPiece piece in res.Pieces)
        {
            AxisAlignedBox3d b = piece.PinlessWorldMesh.GetBounds();
            // no vertex of a piece within 2 walls of a cut face of it, unless on the face
            foreach (CutRecord cut in res.Cuts)
                foreach (int vid in piece.PinlessWorldMesh.VertexIndices())
                {
                    double d = Math.Abs((piece.PinlessWorldMesh.GetVertex(vid) - cut.PlaneOrigin).Dot(cut.PlaneNormal));
                    Assert.False(d > 1e-6 && d < 2 * opts.MinWall, $"piece {piece.PieceId}: a wall of {d} mm beside cut {cut.CutId}");
                }
        }
    }

    static DMesh3 Union(DMesh3 a, DMesh3 b)
    {
        var join = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
        Assert.True(join.Compute());
        return join.Result;
    }

    [Fact]
    public void FaceBesideTheCutWithMaterialBeyondIt_IsNoSliver()
    {
        DMesh3 part = Union(ProceduralParts.Box(193.9, 40, 40, new Vector3d(0, 20, 20)),
            ProceduralParts.Box(192.7, 100, 100, new Vector3d(193.9, 0, 0)));
        SplitResult res = new PrintSplitPipeline { Options = DefaultOptions() }.RunMesh(part, null, "Step");
        Assert.Equal(SplitStatus.Success, res.Status);
        // the balanced cut, 0.6 mm beside the step
        Assert.Equal(193.3, Assert.Single(res.Cuts).PlaneOrigin.x, 6);
        Assert.DoesNotContain(res.Warnings, w => w.Contains("thin sliver"));
    }

    // Steps every 0.5 mm over every place where the cut could go: no plane stays two walls away from a face.
    [Fact]
    public void NoPlaneWithoutASliver_IsSaid()
    {
        const int steps = 600;
        const double depth = 40, dx = 0.5;
        var stair = new DMesh3(false, false, false, false);
        var ids = new Dictionary<Vector3d, int>();
        int Id(double x, double y, double z)
        {
            var p = new Vector3d(x, y, z);
            if (!ids.TryGetValue(p, out int id)) ids[p] = id = stair.AppendVertex(p);
            return id;
        }
        // a polygon across the depth, and the two side triangles of each of its corners' fan
        void Quad(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            stair.AppendTriangle(Id(a.x, a.y, a.z), Id(b.x, b.y, b.z), Id(c.x, c.y, c.z));
            stair.AppendTriangle(Id(a.x, a.y, a.z), Id(c.x, c.y, c.z), Id(d.x, d.y, d.z));
        }
        double H(int k) => 100 - 0.1 * k;
        for (int k = 0; k < steps; k++)
        {
            double a = k * dx, b = (k + 1) * dx, h = H(k);
            double next = k + 1 < steps ? H(k + 1) : 0;
            Quad(new(a, 0, 0), new(a, depth, 0), new(b, depth, 0), new(b, 0, 0));             // bottom
            Quad(new(a, 0, h), new(b, 0, h), new(b, depth, h), new(a, depth, h));             // top
            Quad(new(b, 0, next), new(b, depth, next), new(b, depth, h), new(b, 0, h));       // riser or end
            foreach (double y in new[] { 0.0, depth })
            {
                var corners = new List<Vector3d> { new(a, y, 0), new(b, y, 0) };
                if (k + 1 < steps) corners.Add(new(b, y, next));
                corners.Add(new(b, y, h));
                corners.Add(new(a, y, h));
                for (int i = 1; i + 1 < corners.Count; i++)
                {
                    int u = Id(a, y, 0), v = Id(corners[i].x, y, corners[i].z), w = Id(corners[i + 1].x, y, corners[i + 1].z);
                    stair.AppendTriangle(u, y == 0 ? v : w, y == 0 ? w : v);
                }
            }
        }
        Quad(new(0, 0, 0), new(0, 0, H(0)), new(0, depth, H(0)), new(0, depth, 0));           // left end
        Assert.True(stair.IsClosed());

        SplitResult res = new PrintSplitPipeline { Options = DefaultOptions() }.RunMesh(stair, null, "Stair");
        Assert.Equal(SplitStatus.Success, res.Status);
        Assert.Contains(res.Warnings, w => w.Contains("thin sliver"));
    }

    [Fact]
    public void TurnedSteppedPart_IsCutAlongItsOwnFaces()
    {
        DMesh3 part = Union(ProceduralParts.Box(153, 60, 100), ProceduralParts.Box(147, 60, 60, new Vector3d(153, 0, 0)));
        var turn = new Quaterniond(Vector3d.AxisZ, 30);
        SplitResult res = new PrintSplitPipeline { Options = DefaultOptions() }.RunMesh(ProceduralParts.TransformCopy(part, 1, turn, Vector3d.Zero), null, "Turned");
        Assert.Equal(SplitStatus.Success, res.Status);
        Vector3d x = turn * Vector3d.AxisX;
        Assert.Contains(new[] { res.Frame.X, res.Frame.Y, res.Frame.Z }, a => Math.Abs(a.Dot(x)) > 1 - 1e-9);
    }

    // Turned parts with much curved surface: the flat faces still say how the part lies.
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void TurnedPlateWithCurvedParts_IsCutAlongItsOwnFaces(bool studs)
    {
        DMesh3 part = ProceduralParts.Box(320, 200, studs ? 8 : 20);
        if (studs)
        {
            for (int i = 0; i < 7; i++)
                part = Union(part, Prism(10, 80, new Vector3d(30 + 42 * i, 100, 4)));
        }
        else
        {
            part = Union(part, Prism(80, 150, new Vector3d(160, 100, 10)));
        }
        var turn = new Quaterniond(Vector3d.AxisZ, 30);
        SplitResult res = new PrintSplitPipeline { Options = DefaultOptions() }.RunMesh(ProceduralParts.TransformCopy(part, 1, turn, Vector3d.Zero), null, "Curved");
        Assert.Equal(SplitStatus.Success, res.Status);
        Vector3d x = turn * Vector3d.AxisX;
        Assert.Contains(new[] { res.Frame.X, res.Frame.Y, res.Frame.Z }, a => Math.Abs(a.Dot(x)) > 1 - 1e-9);
    }

    static DMesh3 Prism(double radius, double height, Vector3d bottom)
    {
        const int n = 48;
        var prism = new DMesh3(false, false, false, false);
        for (int k = 0; k < 2; k++)
            for (int i = 0; i < n; i++)
            {
                double phi = 2 * Math.PI * (i + 0.5) / n;
                prism.AppendVertex(bottom + new Vector3d(radius * Math.Cos(phi), radius * Math.Sin(phi), k * height));
            }
        for (int i = 1; i + 1 < n; i++)
        {
            prism.AppendTriangle(0, i + 1, i);
            prism.AppendTriangle(n, n + i, n + i + 1);
        }
        for (int i = 0; i < n; i++)
        {
            int j = (i + 1) % n;
            prism.AppendTriangle(i, j, n + j);
            prism.AppendTriangle(i, n + j, n + i);
        }
        return prism;
    }

    // Right triangular prisms: the slope is the largest face, yet the two legs lie along the file's axes.
    [Theory]
    [InlineData(380, 110, 180)]
    [InlineData(300, 300, 120)]
    public void Ramp_OnTheFilesAxes_IsNotTurned(double a, double b, double h)
    {
        DMesh3 wedge = Wedge(a, b, h);
        SplitResult res = new PrintSplitPipeline { Options = DefaultOptions() }.RunMesh(wedge, null, "Ramp");
        Assert.Equal(SplitStatus.Success, res.Status);
        Assert.Equal(CutFrame.File, res.Frame);
    }

    // A bar with a tab at two opposite corners: a box turned by a degree is a little tighter, the faces follow the axes.
    [Theory]
    [InlineData(3, 60)]
    [InlineData(12, 120)]
    public void FacesAlongTheAxes_BeatASlightlyTighterTurnedBox(double tab, double length)
    {
        const double h = 40, d = 40;
        Vector2d[] outline = [new(0, -tab), new(length, -tab), new(length, 0), new(300, 0), new(300, d + tab), new(300 - length, d + tab), new(300 - length, d), new(0, d)];
        var bar = new DMesh3(false, false, false, false);
        int n = outline.Length;
        foreach (double z in new[] { 0.0, h })
            foreach (Vector2d p in outline)
                bar.AppendVertex(new Vector3d(p.x, p.y, z));
        foreach ((int a, int b, int c) in new[] { (0, 1, 2), (0, 2, 7), (2, 3, 6), (3, 4, 5), (3, 5, 6), (2, 6, 7) })
        {
            bar.AppendTriangle(a, c, b);
            bar.AppendTriangle(n + a, n + b, n + c);
        }
        for (int i = 0; i < n; i++)
        {
            int j = (i + 1) % n;
            bar.AppendTriangle(i, j, n + j);
            bar.AppendTriangle(i, n + j, n + i);
        }
        SplitResult res = new PrintSplitPipeline { Options = DefaultOptions() }.RunMesh(bar, null, "Tabs");
        Assert.Equal(SplitStatus.Success, res.Status);
        Assert.Equal(CutFrame.File, res.Frame);
    }

    [Fact]
    public void RoundPart_IsNotTurnedByAFewFacets()
    {
        DMesh3 round = ProceduralParts.TransformCopy(Prism(130, 80, Vector3d.Zero), 1, new Quaterniond(Vector3d.AxisZ, 3), Vector3d.Zero);
        SplitResult res = new PrintSplitPipeline { Options = DefaultOptions() }.RunMesh(round, null, "Round");
        Assert.Equal(SplitStatus.Success, res.Status);
        Assert.Equal(CutFrame.File, res.Frame);
    }

    // The same ramps a little turned: their legs hold more surface than the slope, which is the largest face.
    [Theory]
    [InlineData(380, 110, 180, 1)]
    [InlineData(380, 110, 180, 7)]
    [InlineData(300, 300, 120, 30)]
    public void TurnedRamp_IsCutAlongItsLegs(double a, double b, double h, double degrees)
    {
        var turn = new Quaterniond(Vector3d.AxisZ, degrees);
        SplitResult res = new PrintSplitPipeline { Options = DefaultOptions() }.RunMesh(ProceduralParts.TransformCopy(Wedge(a, b, h), 1, turn, Vector3d.Zero), null, "Turned ramp");
        Assert.Equal(SplitStatus.Success, res.Status);
        Vector3d x = turn * Vector3d.AxisX;
        Assert.Contains(new[] { res.Frame.X, res.Frame.Y, res.Frame.Z }, axis => Math.Abs(axis.Dot(x)) > 1 - 1e-9);
    }

    static DMesh3 Wedge(double a, double b, double h)
    {
        var wedge = new DMesh3(false, false, false, false);
        foreach (Vector3d p in new Vector3d[] { new(0, 0, 0), new(a, 0, 0), new(0, b, 0), new(0, 0, h), new(a, 0, h), new(0, b, h) })
            wedge.AppendVertex(p);
        foreach (Index3i t in new Index3i[] { new(0, 2, 1), new(3, 4, 5), new(0, 1, 4), new(0, 4, 3), new(1, 2, 5), new(1, 5, 4), new(2, 0, 3), new(2, 3, 5) })
            wedge.AppendTriangle(t);
        return wedge;
    }

    [Fact]
    public void CornersPerFace_AreTheSameSolid()
    {
        DMesh3 box = ProceduralParts.Box(280, 90, 70);
        var flat = new DMesh3(false, false, false, false);
        foreach (int tid in box.TriangleIndices())
        {
            Index3i t = box.GetTriangle(tid);
            flat.AppendTriangle(flat.AppendVertex(box.GetVertex(t.a)), flat.AppendVertex(box.GetVertex(t.b)), flat.AppendVertex(box.GetVertex(t.c)));
        }
        SplitResult res = new PrintSplitPipeline { Options = DefaultOptions() }.RunMesh(flat, null, "Flat");
        Assert.Equal(SplitStatus.Success, res.Status);
        Assert.DoesNotContain(res.Warnings, w => w.Contains("repaired"));
    }

    [Fact]
    public void GltfInMetres_IsReadInMillimetres()
    {
        string dir = Path.Combine(Path.GetTempPath(), "printsplit_glb_" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(dir);
        try
        {
            string path = Path.Combine(dir, "box.glb");
            Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(path, ProceduralParts.Box(0.28, 0.07, 0.09), WriteOptions.Defaults).code);
            SplitResult res = new PrintSplitPipeline { Options = DefaultOptions() }.RunFile(path, null);
            Assert.Equal(SplitStatus.Success, res.Status);
            Assert.Equal(280, res.InputSizeMm, 3);
            // glTF's y is up: it becomes z
            AxisAlignedBox3d box = res.RepairedMesh!.GetBounds();
            Assert.Equal(70, box.Depth, 3);
            Assert.Equal(90, box.Height, 3);
            Assert.Equal(2, res.Pieces.Count);
        }
        finally
        {
            Directory.Delete(dir, recursive: true);
        }
    }

    [Fact]
    public void RepairOfAnOpenModel_IsSaid()
    {
        DMesh3 cube = ProceduralParts.Box(100, 100, 100);
        foreach (int tid in cube.TriangleIndices().Where(t => cube.GetTriNormal(t).z > 0.9).ToList())
            cube.RemoveTriangle(tid);
        SplitResult res = new PrintSplitPipeline { Options = DefaultOptions() }.RunMesh(cube, null, "NoLid");
        Assert.Equal(SplitStatus.Success, res.Status);
        Assert.Contains(res.Warnings, w => w.Contains("was open and was repaired"));
    }

    [Fact]
    public void EarlierPlatesStay_WhenTheRunFailsOrTheFolderIsNotOurs()
    {
        string dir = Path.Combine(Path.GetTempPath(), "printsplit_keep_" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(dir);
        try
        {
            string mine = Path.Combine(dir, "plate_07.3mf");
            File.WriteAllText(mine, "mine");
            var pipe = new PrintSplitPipeline { Options = DefaultOptions() };
            Assert.Equal(SplitStatus.Success, pipe.RunMesh(ProceduralParts.Box(280, 90, 70), dir, "a").Status);
            Assert.True(File.Exists(mine), "a folder without a report is not cleared");

            Assert.NotEqual(SplitStatus.Success, pipe.RunFile(Path.Combine(dir, "missing.stl"), dir).Status);
            Assert.True(File.Exists(Path.Combine(dir, "plate_01.3mf")), "a failed run keeps the plates");
            Assert.Contains(pipe.RunFile(Path.Combine(dir, "missing.stl"), dir).Warnings, w => w.Contains("from an earlier run"));

            var stl = new PrintSplitPipeline { Options = DefaultOptions() with { Format = OutputFormat.Stl } };
            Assert.Equal(SplitStatus.Success, stl.RunMesh(ProceduralParts.Box(280, 90, 70), dir, "b").Status);
            string piece = Directory.GetFiles(dir, "plate_*_piece_*.stl").OrderBy(p => p).First();
            SplitResult again = stl.RunFile(piece, dir);
            Assert.Equal(SplitStatus.InvalidOptions, again.Status);
            Assert.True(File.Exists(piece), "the input is not removed");

            // the same folder through a link
            string link = dir + "_link";
            if (!OperatingSystem.IsWindows())
            {
                // a plate that is a link to a file elsewhere, given as input
                string model = dir + "_model.stl", plate = Path.Combine(dir, "plate_77_piece_00.stl");
                File.Copy(piece, model, overwrite: true);
                File.CreateSymbolicLink(plate, model);
                Assert.Equal(SplitStatus.InvalidOptions, stl.RunFile(plate, dir).Status);
                File.Delete(plate);
                File.Delete(model);

                // a link that leads nowhere under the input's name in the output folder
                string elsewhere = dir + "_elsewhere";
                Directory.CreateDirectory(elsewhere);
                File.Copy(piece, Path.Combine(elsewhere, "plate_88_piece_00.stl"));
                File.CreateSymbolicLink(Path.Combine(dir, "plate_88_piece_00.stl"), Path.Combine(dir, "gone.stl"));
                Assert.Equal(SplitStatus.Success, stl.RunFile(Path.Combine(elsewhere, "plate_88_piece_00.stl"), dir).Status);
                Directory.Delete(elsewhere, recursive: true);
                piece = Directory.GetFiles(dir, "plate_*_piece_*.stl").OrderBy(p => p).First();

                Directory.CreateSymbolicLink(link, dir);
                try
                {
                    Assert.Equal(SplitStatus.InvalidOptions, stl.RunFile(piece, link).Status);
                    Assert.True(File.Exists(piece));
                }
                finally
                {
                    Directory.Delete(link);
                }
            }
        }
        finally
        {
            Directory.Delete(dir, recursive: true);
        }
    }

    [Fact]
    public void TinyModel_SaysHowItWasRead()
    {
        SplitResult res = new PrintSplitPipeline { Options = DefaultOptions() }.RunMesh(ProceduralParts.Box(3, 2, 1), null, "Tiny");
        Assert.Contains(res.Warnings, w => w.Contains("read as mm"));
    }

    [Fact]
    public void SecondRunIntoTheSameFolder_LeavesNoOldPlates()
    {
        string dir = Path.Combine(Path.GetTempPath(), "printsplit_rerun_" + Guid.NewGuid().ToString("N"));
        try
        {
            SplitOptions small = DefaultOptions() with { BuildVolume = new Vector3d(120, 120, 120) };
            DMesh3 box = ProceduralParts.Box(280, 90, 70);
            SplitResult first = new PrintSplitPipeline { Options = small }.RunMesh(box, dir, "first");
            Assert.True(first.Plates.Count > 2);
            File.WriteAllText(Path.Combine(dir, "plate_notes.txt"), "mine");

            SplitResult second = new PrintSplitPipeline { Options = DefaultOptions() }.RunMesh(box, dir, "second");
            Assert.Equal(SplitStatus.Success, second.Status);
            Assert.Equal(second.Plates.Count, Directory.GetFiles(dir, "*.3mf").Length);
            Assert.True(File.Exists(Path.Combine(dir, "plate_notes.txt")));
        }
        finally
        {
            if (Directory.Exists(dir)) Directory.Delete(dir, recursive: true);
        }
    }

    [Fact]
    public void Speck_IsLeftOutAndReported()
    {
        DMesh3 box = ProceduralParts.Box(280, 90, 70);
        DMesh3 speck = ProceduralParts.Box(1.0, 0.25, 0.3, new Vector3d(300, 10, 10));
        var both = new DMesh3(box);
        MeshEditor.Append(both, speck);
        SplitOptions opts = DefaultOptions();

        SplitResult res = new PrintSplitPipeline { Options = opts }.RunMesh(both, null, "Speck");
        Assert.Equal(SplitStatus.Success, res.Status);
        Assert.Single(res.LeftOutSpecks);
        Assert.Equal(2, res.Pieces.Count);
        Assert.Contains(res.Warnings, w => w.Contains("speck"));

        JudgeVerdict v = IndependentSplitJudge.Judge(
            IndependentSplitJudge.Expected(res, opts.MinWall),
            res.Pieces.Select(p => p.PinlessWorldMesh).ToList(),
            res.Pieces.Select(p => p.FinalWorldMesh).ToList(),
            res.Pieces.Select(p => (p.Placement.PlateIndex, p.PlateMesh)).ToList(),
            res.Pins, opts.BuildVolume, opts.Clearance, opts.MinWall, expectPins: true);
        Assert.True(v.Passed, string.Join("\n", v.Failures));
    }

    // A thin part that is not tiny is visible: it is not left out.
    [Fact]
    public void LargeThinPart_IsNotTreatedAsSpeck()
    {
        DMesh3 both = ProceduralParts.Box(100, 90, 70);
        MeshEditor.Append(both, ProceduralParts.Box(60, 60, 0.2, new Vector3d(120, 0, 0)));
        PreparedSolid prepared = CutPreparation.Prepare(both, DefaultOptions());
        Assert.Empty(prepared.LeftOutSpecks);
        Assert.Equal(both.TriangleCount, prepared.Mesh.TriangleCount);
    }

    // =========================================================================
    // THREE PLANTED FAULTS: prove the independent checks catch each one!
    // =========================================================================

    [Fact]
    public void PlantedFault1_HoleTooSmall_IsDetectedByJudgeAndSweep()
    {
        DMesh3 box = ProceduralParts.Box(300, 100, 80);
        SplitOptions opts = DefaultOptions();
        var pipe = new PrintSplitPipeline { Options = opts };
        SplitResult clean = pipe.RunMesh(box, label: "fault1_base");
        Assert.Equal(SplitStatus.Success, clean.Status);
        Assert.True(clean.Pins.Count >= 1);

        // Sub-case A: tight hole (gap = 0.05 mm < required 0.20 mm, still no physical overlap)
        {
            PinPlacement targetPin = clean.Pins[0];
            DMesh3 pinlessHolePiece = clean.Pieces[targetPin.HolePieceId].PinlessWorldMesh;
            var tamperedHoles = new List<DMesh3>();
            foreach (PinPlacement p in clean.Pins.Where(p => p.HolePieceId == targetPin.HolePieceId))
            {
                double apothem = p.PinId == targetPin.PinId ? p.PinApothem + 0.25 * opts.Clearance : p.HoleApothem;
                double overhang = Math.Max(0.5 * p.PinLength, p.Clearance * 2.0);
                tamperedHoles.Add(PinPlacer.BuildPrismCylinder(p.Center, p.Axis, p.TangentU, p.TangentV, apothem, -overhang, p.HoleDepth, p.Sides));
            }
            var diff = new ExactMeshBoolean(new[] { pinlessHolePiece }.Concat(tamperedHoles), ExactMeshBoolean.Operations.Difference) { SafeRounding = true };
            Assert.True(diff.Compute() && diff.Result != null);

            var pinned = clean.Pieces.Select(p => p.FinalWorldMesh).ToList();
            pinned[targetPin.HolePieceId] = diff.Result!;
            var plates = clean.Pieces.Select(p => (p.Placement.PlateIndex, p.PlateMesh)).ToList();

            JudgeVerdict v = IndependentSplitJudge.Judge(
                IndependentSplitJudge.Expected(clean, opts.MinWall),
                clean.Pieces.Select(p => p.PinlessWorldMesh).ToList(),
                pinned, plates, clean.Pins,
                opts.BuildVolume, opts.Clearance, opts.MinWall, expectPins: true);

            _output.WriteLine("PlantedFault1a (tight hole 0.05mm vs 0.20mm): " + string.Join("; ", v.Failures));
            Assert.False(v.Passed);
            Assert.Contains(v.Failures, f => f.Contains("pin_hole_gap_too_small"));
        }

        // Sub-case B: interfering hole (hole radius < pin radius) — caught by BOTH judge AND MeshSweepCollision!
        {
            PinPlacement targetPin = clean.Pins[0];
            DMesh3 pinlessHolePiece = clean.Pieces[targetPin.HolePieceId].PinlessWorldMesh;
            var tamperedHoles = new List<DMesh3>();
            foreach (PinPlacement p in clean.Pins.Where(p => p.HolePieceId == targetPin.HolePieceId))
            {
                double apothem = p.PinId == targetPin.PinId ? p.PinApothem - 0.3 : p.HoleApothem;
                double overhang = Math.Max(0.5 * p.PinLength, p.Clearance * 2.0);
                tamperedHoles.Add(PinPlacer.BuildPrismCylinder(p.Center, p.Axis, p.TangentU, p.TangentV, apothem, -overhang, p.HoleDepth, p.Sides));
            }
            var diff = new ExactMeshBoolean(new[] { pinlessHolePiece }.Concat(tamperedHoles), ExactMeshBoolean.Operations.Difference) { SafeRounding = true };
            Assert.True(diff.Compute() && diff.Result != null);

            var pinned = clean.Pieces.Select(p => p.FinalWorldMesh).ToList();
            pinned[targetPin.HolePieceId] = diff.Result!;
            var plates = clean.Pieces.Select(p => (p.Placement.PlateIndex, p.PlateMesh)).ToList();

            JudgeVerdict v = IndependentSplitJudge.Judge(
                IndependentSplitJudge.Expected(clean, opts.MinWall),
                clean.Pieces.Select(p => p.PinlessWorldMesh).ToList(),
                pinned, plates, clean.Pins,
                opts.BuildVolume, opts.Clearance, opts.MinWall, expectPins: true);

            Assert.False(v.Passed);
            Assert.Contains(v.Failures, f => f.Contains("pinned_interference"));

            // Also confirm MeshSweepCollision directly catches the undersized hole during insertion!
            AssemblySweepRecord sweep = AssemblyChecker.SweepPair(
                "planted_undersized_hole", targetPin.CutId,
                targetPin.PinPieceId, targetPin.HolePieceId,
                pinned[targetPin.PinPieceId], pinned[targetPin.HolePieceId],
                targetPin.Axis, -targetPin.Axis,
                startBackoff: targetPin.PinLength + 5.0, stopGap: 0.01);
            _output.WriteLine($"PlantedFault1b (interfering hole): sweep={sweep.Status}, toi={sweep.EarliestTimeOfImpact:F4}; judge={string.Join("; ", v.Failures)}");
            Assert.Equal(MeshSweepStatus.Collision, sweep.Status);
        }
    }

    [Fact]
    public void PlantedFault2_LostPiece_IsDetectedByJudge()
    {
        DMesh3 slab = ProceduralParts.Box(320, 260, 60);
        SplitOptions opts = DefaultOptions();
        var pipe = new PrintSplitPipeline { Options = opts };
        SplitResult clean = pipe.RunMesh(slab, label: "fault2_base");
        Assert.Equal(SplitStatus.Success, clean.Status);
        Assert.True(clean.Pieces.Count >= 4);

        // Drop the last piece from the output!
        var survivingPinless = clean.Pieces.Take(clean.Pieces.Count - 1).Select(p => p.PinlessWorldMesh).ToList();
        var survivingPinned = clean.Pieces.Take(clean.Pieces.Count - 1).Select(p => p.FinalWorldMesh).ToList();
        var survivingPlates = clean.Pieces.Take(clean.Pieces.Count - 1).Select(p => (p.Placement.PlateIndex, p.PlateMesh)).ToList();

        JudgeVerdict v = IndependentSplitJudge.Judge(
            IndependentSplitJudge.Expected(clean, opts.MinWall),
            survivingPinless,
            survivingPinned,
            survivingPlates,
            clean.Pins,
            opts.BuildVolume, opts.Clearance, opts.MinWall, expectPins: true);

        _output.WriteLine("PlantedFault2 (lost piece): " + string.Join("; ", v.Failures));
        Assert.False(v.Passed);
        Assert.Contains(v.Failures, f => f.Contains("pinless_volume_mismatch"));
        Assert.Contains(v.Failures, f => f.Contains("pinless_rejoined_volume_mismatch") || f.Contains("pinless_rejoined_symdiff"));
    }

    [Fact]
    public void PlantedFault3_PinThroughThinWall_IsDetectedByJudge()
    {
        // Build a hollow box with a 10 mm wall and split it, then plant a pin+hole whose center sits 1.0 mm from the outer wall
        // so the hole (radius 3.2 mm) punches straight through the thin wall!
        DMesh3 hollow = ProceduralParts.HollowBox(280, 100, 90, wall: 10);
        SplitOptions opts = DefaultOptions();
        var pipe = new PrintSplitPipeline { Options = opts };
        SplitResult clean = pipe.RunMesh(hollow, label: "fault3_base");
        Assert.Equal(SplitStatus.Success, clean.Status);
        Assert.True(clean.Cuts.Count >= 1);

        CutRecord cut = clean.Cuts[0];
        int pinPieceId = cut.KeptPieceIds[0];
        int holePieceId = cut.RemovedPieceIds[0];
        DMesh3 pinlessA = clean.Pieces[pinPieceId].PinlessWorldMesh;
        DMesh3 pinlessB = clean.Pieces[holePieceId].PinlessWorldMesh;

        // Place a bad pin right near the outer Y=0 wall (y = 2.0 mm, while hole radius = 3.2 mm -> breaches Y=0 wall!).
        AxisAlignedBox3d bb = pinlessB.GetBounds();
        Vector3d normal = cut.PlaneNormal.Normalized;
        Vector3d u = Math.Abs(normal.x) < 0.9 ? Vector3d.AxisX.Cross(normal).Normalized : Vector3d.AxisY.Cross(normal).Normalized;
        Vector3d v = normal.Cross(u).Normalized;
        // Put center on cut plane at x = cut plane, y = bb.Min.y + 3.4 mm (leaves only 0.2 mm < 0.4 mm min wall!)
        Vector3d badCenter = new Vector3d(
            cut.PlaneOrigin.x,
            bb.Min.y + 3.35, // hole apothem = 3.2 -> leaves ~0.15 mm paper-thin wall (< 0.4 mm MinWall)!
            bb.Center.z);
        // Project badCenter exactly onto the cut plane
        badCenter -= (badCenter - cut.PlaneOrigin).Dot(normal) * normal;

        double pinApothem = opts.PinRadius;
        double holeApothem = opts.PinRadius + opts.Clearance;
        double pinLen = opts.PinLength;
        double holeDepth = pinLen + opts.Clearance;
        double overhang = 3.0;

        DMesh3 badPinSolid = PinPlacer.BuildPrismCylinder(badCenter, normal, u, v, pinApothem, -2.0, pinLen, opts.PinSides);
        DMesh3 badHoleSolid = PinPlacer.BuildPrismCylinder(badCenter, normal, u, v, holeApothem, -overhang, holeDepth, opts.PinSides);

        var addPin = new ExactMeshBoolean(pinlessA, badPinSolid, ExactMeshBoolean.Operations.Union) { SafeRounding = true };
        var cutHole = new ExactMeshBoolean(pinlessB, badHoleSolid, ExactMeshBoolean.Operations.Difference) { SafeRounding = true };
        Assert.True(addPin.Compute() && addPin.Result != null);
        Assert.True(cutHole.Compute() && cutHole.Result != null);

        var tamperedPinned = clean.Pieces.Select(p => p.FinalWorldMesh).ToList();
        tamperedPinned[pinPieceId] = addPin.Result!;
        tamperedPinned[holePieceId] = cutHole.Result!;
        var plates = clean.Pieces.Select(p => (p.Placement.PlateIndex, p.PlateMesh)).ToList();

        var badPinRecord = new PinPlacement(
            0, cut.CutId, pinPieceId, holePieceId, badCenter, normal, u, v,
            pinApothem, pinApothem / Math.Cos(Math.PI / opts.PinSides), pinLen, 2.0,
            holeApothem, holeApothem / Math.Cos(Math.PI / opts.PinSides), holeDepth,
            opts.Clearance, opts.PinSides, 0.15, 0.15);

        JudgeVerdict verdict = IndependentSplitJudge.Judge(
            IndependentSplitJudge.Expected(clean, opts.MinWall),
            clean.Pieces.Select(p => p.PinlessWorldMesh).ToList(),
            tamperedPinned,
            plates,
            [badPinRecord],
            opts.BuildVolume, opts.Clearance, opts.MinWall, expectPins: true);

        _output.WriteLine($"PlantedFault3 (pin/hole leaving ~0.15mm wall): worstHoleWall={verdict.WorstHoleWallMm:F3}mm; failures={string.Join("; ", verdict.Failures)}");
        Assert.False(verdict.Passed);
        Assert.Contains(verdict.Failures, f => f.Contains("thin_wall_at_hole") || f.Contains("thin_wall_behind_hole"));
    }
}
