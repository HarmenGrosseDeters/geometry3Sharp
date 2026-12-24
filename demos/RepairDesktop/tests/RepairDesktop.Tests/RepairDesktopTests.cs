using g3;
using gs;
using PrintPrep.Core.Checks;
using RepairDesktop.Core;
using Xunit;

namespace RepairDesktop.Tests;

public class RepairDesktopTests
{
    private static DMesh3 MakeCube(double halfExtent = 10.0, Vector3d center = default)
    {
        var gen = new TrivialBox3Generator
        {
            Box = new Box3d(center, new Vector3d(halfExtent, halfExtent, halfExtent))
        };
        gen.Generate();
        return gen.MakeDMesh();
    }

    private static DMesh3 MakeOpenCube(double halfExtent = 10.0)
    {
        DMesh3 cube = MakeCube(halfExtent);
        int removeTid = cube.TriangleIndices().First();
        cube.RemoveTriangle(removeTid, bRemoveIsolatedVertices: false);
        return cube;
    }

    private static DMesh3 MakeInvertedCube(double halfExtent = 10.0)
    {
        DMesh3 cube = MakeCube(halfExtent);
        cube.ReverseOrientation();
        return cube;
    }

    private static DMesh3 MakeCrossingBoxes(double halfExtent = 10.0)
    {
        DMesh3 a = MakeCube(halfExtent, Vector3d.Zero);
        DMesh3 b = MakeCube(halfExtent, new Vector3d(halfExtent * 0.8, halfExtent * 0.5, halfExtent * 0.3));
        MeshEditor.Append(a, b);
        return a;
    }

    [Fact]
    public void CleanCube_InspectsAndRepairsAsClean_AndRoundTrips3Mf()
    {
        DMesh3 cube = MakeCube(10.0);
        RepairOutcome outcome = RepairSession.Run(cube, new RepairOptions(), sourceName: "cube.stl");

        Assert.Equal(VerdictKind.Clean, outcome.Verdict);
        Assert.True(outcome.IsSafeClean);
        Assert.True(outcome.CanSaveAs3Mf);
        Assert.True(outcome.OutputIsCleanByOracle);
        Assert.NotNull(outcome.Before);
        Assert.NotNull(outcome.After);
        Assert.True(outcome.Before!.IsClean);
        Assert.True(outcome.After!.IsClean);
        Assert.Equal(0, outcome.After.OpenEdgeCount);
        Assert.Equal(0, outcome.After.SelfIntersectionPairCount);
        Assert.Equal(0, outcome.After.InsideOutComponentCount);
        Assert.Equal("", MeshRobustRepair.NotCleanReason(outcome.ResultMesh!, checkSelfIntersections: true));

        string tmp = Path.Combine(Path.GetTempPath(), $"repair_demo_{Guid.NewGuid():N}.3mf");
        try
        {
            Assert.Equal("", ThreeMfSaver.Save(outcome, tmp));
            Assert.True(File.Exists(tmp));
            var reloaded = RepairSession.LoadFile(tmp);
            Assert.True(reloaded.Ok);
            Assert.NotNull(reloaded.Mesh);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(reloaded.Mesh!, checkSelfIntersections: true));
        }
        finally
        {
            if (File.Exists(tmp)) File.Delete(tmp);
        }
    }

    [Fact]
    public void OpenCube_ReportsOpenEdges_AndNeverSilentlyPassesBadOutput()
    {
        DMesh3 open = MakeOpenCube(10.0);
        RepairOutcome outcome = RepairSession.Run(open, new RepairOptions(), sourceName: "open.obj");

        Assert.NotNull(outcome.Before);
        Assert.True(outcome.Before!.OpenEdgeCount > 0);
        Assert.Equal(outcome.Before.OpenEdgeCount, outcome.Before.OpenEdges.Count);
        Assert.True((outcome.Before.Defects & MeshRobustRepair.Defects.NotClosed) != 0);
        Assert.NotEqual(VerdictKind.Error, outcome.Verdict);

        if (outcome.Verdict == VerdictKind.Clean)
        {
            Assert.NotNull(outcome.After);
            Assert.True(outcome.After!.IsClean);
            Assert.Equal(0, outcome.After.OpenEdgeCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(outcome.ResultMesh!, true));
        }
        else
        {
            Assert.NotEmpty(outcome.VerdictMarks);
        }
    }

    [Fact]
    public void CrossingBoxes_ReportsSelfIntersectionPairs_AndResolvesCrossings()
    {
        DMesh3 crossing = MakeCrossingBoxes(10.0);
        RepairOutcome outcome = RepairSession.Run(crossing, new RepairOptions(), sourceName: "crossing.stl");

        Assert.NotNull(outcome.Before);
        Assert.True(outcome.Before!.SelfIntersectionPairCount > 0);
        Assert.True(outcome.Before.SelfIntersectionTriangles.Count > 0);
        Assert.True((outcome.Before.Defects & MeshRobustRepair.Defects.SelfIntersections) != 0);

        Assert.True(outcome.ApplyReturnedTrue);
        Assert.NotNull(outcome.After);
        Assert.Equal(0, outcome.After!.SelfIntersectionPairCount);
        Assert.Equal(0, outcome.After.OpenEdgeCount);
        Assert.Equal("", MeshRobustRepair.NotCleanReason(outcome.ResultMesh!, true));
    }

    [Fact]
    public void InsideOutCube_ReportsInsideOutComponent_AndRepairsOrientation()
    {
        DMesh3 inverted = MakeInvertedCube(10.0);
        RepairOutcome outcome = RepairSession.Run(inverted, new RepairOptions(), sourceName: "inverted.stl");

        Assert.NotNull(outcome.Before);
        Assert.Equal(1, outcome.Before!.InsideOutComponentCount);
        Assert.Equal(inverted.TriangleCount, outcome.Before.InsideOutTriangles.Count);
        Assert.True((outcome.Before.Defects & MeshRobustRepair.Defects.InsideOutComponents) != 0);

        Assert.True(outcome.ApplyReturnedTrue);
        Assert.NotNull(outcome.After);
        Assert.Equal(0, outcome.After!.InsideOutComponentCount);
        Assert.Equal("", MeshRobustRepair.NotCleanReason(outcome.ResultMesh!, true));
    }

    [Fact]
    public void EvaluateVerdict_NeverReportsRefusedOrMarkedAsClean()
    {
        var opts = new RepairOptions();
        var cleanAfter = new DefectReport(
            8, 12, 18, MeshRobustRepair.Defects.None, "",
            0, [], 0, 0, 0, [], [], 0, false, [], true, 0.01);
        var cleanVol = new VolumeReport(1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, []);
        var cleanRef = new RefusalReport("", "", "", "", "", "", "", [], false);

        // Baseline must be Clean.
        Assert.Equal(VerdictKind.Clean, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter, MeshRobustRepair.Losses.None, 0, 0, [], cleanVol, cleanRef, null).Verdict);

        // Hard refusals must be Refused.
        Assert.Equal(VerdictKind.Refused, RepairSession.EvaluateVerdict(
            opts, false, true, true, "", cleanAfter, MeshRobustRepair.Losses.None, 0, 0, [], cleanVol,
            cleanRef with { ResultReason = "lost far part" }, null).Verdict);
        Assert.Equal(VerdictKind.Refused, RepairSession.EvaluateVerdict(
            opts, true, false, true, "", cleanAfter, MeshRobustRepair.Losses.None, 0, 0, [], cleanVol, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Refused, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter, MeshRobustRepair.Losses.None, 0, 0, [], cleanVol,
            cleanRef with { ResultReason = "refused reason" }, null).Verdict);
        Assert.Equal(VerdictKind.Refused, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter, MeshRobustRepair.Losses.None, 0, 0, [], cleanVol,
            cleanRef with { NotCleanReason = "self-intersections" }, null).Verdict);
        Assert.Equal(VerdictKind.Refused, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter with { Defects = MeshRobustRepair.Defects.NotClosed },
            MeshRobustRepair.Losses.None, 0, 0, [], cleanVol, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Refused, RepairSession.EvaluateVerdict(
            opts, true, true, false, "non-finite vertex", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [], cleanVol, cleanRef, null).Verdict);

        // Any mark/warning must be Marked, never Clean.
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts with { CheckSelfIntersections = false }, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [], cleanVol, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts with { MeasureVolumeIoU = false }, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [], cleanVol, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [],
            cleanVol with { ResultVolumeIoU = double.NaN, VolumeIoU = double.NaN }, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [],
            cleanVol with { ResultVolumeIoU = 0.90 }, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [],
            cleanVol with { LostSurfaceShare = double.NaN }, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [],
            cleanVol with { LostSurfaceShare = 0.02 }, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.OuterSurface, 0, 0, [], cleanVol, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 1, 0, [], cleanVol, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [], cleanVol with { FilledSpaceShare = 0.005 }, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [], cleanVol with { AddedSurfaceShare = 0.1 }, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [], cleanVol with { VolumeIoU = 0.95 }, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [], cleanVol with { MissingVolumeShare = 0.05 }, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [], cleanVol with { ExtraVolumeShare = 0.05 }, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter with { InsideOutParityDiffersFromNonZero = true, InsideOutComponentCount = 1 },
            MeshRobustRepair.Losses.None, 0, 0, [], cleanVol, cleanRef, null).Verdict);
        var failedPrint = new PrintableCheck.Result(
            false, "too_thin", 1, 1, 0, 1, false, 0.5, 0.5, 0.5, 10, false, 1, 0, 0, 0.1, 3, true, 17, 17, true, 1, 1, 0.1);
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [], cleanVol, cleanRef, failedPrint).Verdict);
    }

    [Fact]
    public void ThreeMfSaver_RefusesRefusedCancelledAndWrongExtension()
    {
        DMesh3 empty = new DMesh3();
        RepairOutcome emptyOutcome = RepairSession.Run(empty, new RepairOptions(), sourceName: "empty.stl");
        Assert.False(emptyOutcome.CanSaveAs3Mf);

        RepairOutcome clean = RepairSession.Run(MakeCube(10.0), new RepairOptions(), sourceName: "cube.stl");
        RepairOutcome nonEmptyRefused = clean with { Verdict = VerdictKind.Refused, VerdictMarks = ["refused"] };
        RepairOutcome nonEmptyCancelled = clean with { Verdict = VerdictKind.Cancelled, Cancelled = true };
        RepairOutcome nonEmptyError = clean with { Verdict = VerdictKind.Error };
        RepairOutcome marked = clean with { Verdict = VerdictKind.Marked, VerdictMarks = ["test mark"] };

        string tmp3mf = Path.Combine(Path.GetTempPath(), $"repair_refused_{Guid.NewGuid():N}.3mf");
        string tmpStl = Path.Combine(Path.GetTempPath(), $"repair_wrong_{Guid.NewGuid():N}.stl");
        try
        {
            Assert.NotEqual("", ThreeMfSaver.Save(emptyOutcome, tmp3mf));
            Assert.NotEqual("", ThreeMfSaver.Save(nonEmptyRefused, tmp3mf));
            Assert.NotEqual("", ThreeMfSaver.Save(nonEmptyCancelled, tmp3mf));
            Assert.NotEqual("", ThreeMfSaver.Save(nonEmptyError, tmp3mf));
            Assert.NotEqual("", ThreeMfSaver.Save(marked, tmp3mf)); // default allowMarked is false
            Assert.False(File.Exists(tmp3mf));

            Assert.NotEqual("", ThreeMfSaver.Save(clean, tmpStl));
            Assert.False(File.Exists(tmpStl));

            Assert.NotEqual("", ThreeMfSaver.Save(clean, "bad\0path.3mf"));
        }
        finally
        {
            if (File.Exists(tmp3mf)) File.Delete(tmp3mf);
            if (File.Exists(tmpStl)) File.Delete(tmpStl);
        }
    }

    [Fact]
    public async Task CancelMidRunAndPreCancelled_ReturnsCancelled_AndNextRunStillSucceeds()
    {
        DMesh3 crossing = MakeCrossingBoxes(10.0);
        using (var preCancelled = new CancellationTokenSource())
        {
            preCancelled.Cancel();
            RepairOutcome pre = await RepairSession.RunAsync(crossing, new RepairOptions(), null, preCancelled.Token, "pre.stl");
            Assert.Equal(VerdictKind.Cancelled, pre.Verdict);
            Assert.True(pre.Cancelled);
        }

        using var cts = new CancellationTokenSource();
        var progress = new SyncProgress(u =>
        {
            if (u.Stage.Contains("Running", StringComparison.OrdinalIgnoreCase))
                cts.Cancel();
        });

        RepairOutcome cancelled = RepairSession.Run(crossing, new RepairOptions(), progress, cts.Token, "cancel.stl");
        Assert.Equal(VerdictKind.Cancelled, cancelled.Verdict);
        Assert.True(cancelled.Cancelled);
        Assert.False(cancelled.CanSaveAs3Mf);

        RepairOutcome fresh = RepairSession.Run(MakeCube(10.0), new RepairOptions(), sourceName: "after_cancel.stl");
        Assert.Equal(VerdictKind.Clean, fresh.Verdict);
    }

    [Fact]
    public void Run_DoesNotMutateInput_AndIsDeterministic()
    {
        DMesh3 input = MakeCrossingBoxes(10.0);
        int origTris = input.TriangleCount;
        int origVerts = input.VertexCount;
        int origStamp = input.ShapeTimestamp;
        Vector3d[] origPos = input.VertexIndices().Select(input.GetVertex).ToArray();

        RepairOutcome a = RepairSession.Run(input, new RepairOptions(), sourceName: "det.stl");
        RepairOutcome b = RepairSession.Run(input, new RepairOptions(), sourceName: "det.stl");

        Assert.Equal(origTris, input.TriangleCount);
        Assert.Equal(origVerts, input.VertexCount);
        Assert.Equal(origStamp, input.ShapeTimestamp);
        Assert.Equal(origPos, input.VertexIndices().Select(input.GetVertex).ToArray());
        Assert.Equal(a.Verdict, b.Verdict);
        Assert.Equal(a.ResultPath, b.ResultPath);
        Assert.Equal(a.After?.TriangleCount, b.After?.TriangleCount);
        Assert.Equal(a.Before?.SelfIntersectionPairCount, b.Before?.SelfIntersectionPairCount);
        Assert.Equal(a.Volume.VolumeIoU, b.Volume.VolumeIoU);
        Assert.Equal(a.ResultMesh!.VertexIndices().Select(a.ResultMesh.GetVertex).ToArray(),
                     b.ResultMesh!.VertexIndices().Select(b.ResultMesh.GetVertex).ToArray());
    }

    [Fact]
    public void PrintPrepMode_ReportsPrintableCheckOnCleanCube()
    {
        DMesh3 cube = MakeCube(10.0);
        RepairOutcome outcome = RepairSession.Run(
            cube,
            new RepairOptions { Mode = RepairMode.PrintPrep },
            sourceName: "cube_pp.stl");

        Assert.Equal(RepairMode.PrintPrep, outcome.Mode);
        Assert.True(outcome.ApplyReturnedTrue);
        Assert.NotNull(outcome.PrintableCheckResult);
        Assert.True(outcome.PrintableCheckResult!.Printable);
        Assert.Equal(VerdictKind.Clean, outcome.Verdict);
    }

    [Fact]
    public void ScaleInvariance_PowerOfTwoScales_MatchAcrossScales()
    {
        double[] scales = [0.03125, 1.0, 32.0];
        RepairOutcome[] results = scales
            .Select(s => RepairSession.Run(MakeCrossingBoxes(s), new RepairOptions(), sourceName: $"s_{s}.stl"))
            .ToArray();

        foreach (RepairOutcome r in results)
        {
            Assert.Equal(VerdictKind.Clean, r.Verdict);
            Assert.Equal(0, r.After!.OpenEdgeCount);
            Assert.Equal(0, r.After.SelfIntersectionPairCount);
        }

        Assert.Equal(results[0].ResultPath, results[1].ResultPath);
        Assert.Equal(results[1].ResultPath, results[2].ResultPath);
        Assert.Equal(results[0].Before!.SelfIntersectionPairCount, results[1].Before!.SelfIntersectionPairCount);
        Assert.Equal(results[1].Before!.SelfIntersectionPairCount, results[2].Before!.SelfIntersectionPairCount);
        Assert.Equal(results[0].After!.TriangleCount, results[1].After!.TriangleCount);
        Assert.Equal(results[1].After!.TriangleCount, results[2].After!.TriangleCount);
        Assert.Equal(results[0].Volume.VolumeIoU, results[1].Volume.VolumeIoU);
        Assert.Equal(results[1].Volume.VolumeIoU, results[2].Volume.VolumeIoU);
    }

    [Fact]
    public void MeshInspector_ReportsInconsistentOrientationOnFlippedFace()
    {
        DMesh3 cube = MakeCube(10.0);
        int tid = cube.TriangleIndices().First();
        cube.ReverseTriOrientation(tid);
        DefectReport report = MeshInspector.Inspect(cube, checkSelfIntersections: true);

        Assert.True(report.InconsistentEdgeCount > 0);
        Assert.True((report.Defects & MeshRobustRepair.Defects.InconsistentOrientation) != 0);
    }

    [Fact]
    public void LoadFile_SupportsStlObjAnd3Mf()
    {
        DMesh3 cube = MakeCube(10.0);
        string dir = Path.Combine(Path.GetTempPath(), $"repair_io_{Guid.NewGuid():N}");
        Directory.CreateDirectory(dir);
        try
        {
            foreach (string ext in new[] { ".stl", ".obj", ".3mf" })
            {
                string path = Path.Combine(dir, $"cube{ext}");
                WriteOptions opts = WriteOptions.Defaults;
                opts.bWriteBinary = true;
                Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteFile(path, [new WriteMesh(cube)], opts).code);

                var loaded = RepairSession.LoadFile(path);
                Assert.True(loaded.Ok, $"Failed to load {ext}: {loaded.Error}");
                Assert.Equal(12, loaded.Mesh!.TriangleCount);
            }
        }
        finally
        {
            Directory.Delete(dir, recursive: true);
        }
    }

    [Fact]
    public void EmptyMesh_ReportsEmptyAndRefuses()
    {
        RepairOutcome outcome = RepairSession.Run(new DMesh3(), new RepairOptions(), sourceName: "empty.stl");
        Assert.Equal(VerdictKind.Refused, outcome.Verdict);
        Assert.False(outcome.CanSaveAs3Mf);
        Assert.NotNull(outcome.Before);
        Assert.Equal(MeshRobustRepair.Defects.Empty, outcome.Before!.Defects);
    }

    private sealed class SyncProgress(Action<ProgressUpdate> handler) : IProgress<ProgressUpdate>
    {
        public void Report(ProgressUpdate value) => handler(value);
    }
}
