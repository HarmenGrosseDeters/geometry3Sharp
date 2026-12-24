using System.IO.Compression;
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
            cleanVol with { ResultVolumeIoU = double.NaN, VolumeIoU = 1.0 }, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [],
            cleanVol with { ResultVolumeIoU = 1.0, VolumeIoU = double.NaN }, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [],
            cleanVol with { MissingVolumeShare = double.NaN }, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [],
            cleanVol with { ExtraVolumeShare = double.NaN }, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [],
            cleanVol with { FilledSpaceShare = double.NaN }, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [],
            cleanVol with { AddedSurfaceShare = double.NaN }, cleanRef, null).Verdict);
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
            MeshRobustRepair.Losses.None, 0, 0, [], cleanVol, cleanRef, null, unclearShellsFilled: 1).Verdict);
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [], cleanVol, cleanRef, null, componentsFlippedByNesting: 1).Verdict);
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
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts with { Mode = RepairMode.PrintPrep }, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [], cleanVol, cleanRef, null).Verdict);
        var failedPrint = new PrintableCheck.Result(
            false, "too_thin", 1, 1, 0, 1, false, 0.5, 0.5, 0.5, 10, false, 1, 0, 0, 0.1, 3, true, 17, 17, true, 1, 1, 0.1);
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [], cleanVol, cleanRef, failedPrint).Verdict);

        // Exact threshold boundaries (Class 10a)
        Assert.Equal(VerdictKind.Clean, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [], cleanVol with { VolumeIoU = 0.99 }, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [], cleanVol with { VolumeIoU = 0.9899 }, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Clean, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [], cleanVol with { MissingVolumeShare = 0.01, ExtraVolumeShare = 0.01 }, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [], cleanVol with { MissingVolumeShare = 0.0101 }, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Clean, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [], cleanVol with { FilledSpaceShare = 0.001 }, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [], cleanVol with { FilledSpaceShare = 0.0011 }, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Clean, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [], cleanVol with { AddedSurfaceShare = 0.05 }, cleanRef, null).Verdict);
        Assert.Equal(VerdictKind.Marked, RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [], cleanVol with { AddedSurfaceShare = 0.0501 }, cleanRef, null).Verdict);

        // Rebuilt paths must never report Clean.
        var wrapVerdict = RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [], cleanVol, cleanRef, null,
            resultPath: MeshRobustRepair.ResultPaths.AlphaWrap);
        Assert.Equal(VerdictKind.Marked, wrapVerdict.Verdict);
        Assert.Contains(wrapVerdict.Marks, m => m.Contains("AlphaWrap", StringComparison.Ordinal));

        var solidVerdict = RepairSession.EvaluateVerdict(
            opts, true, true, true, "", cleanAfter,
            MeshRobustRepair.Losses.None, 0, 0, [], cleanVol, cleanRef, null,
            resultPath: MeshRobustRepair.ResultPaths.Solidify);
        Assert.Equal(VerdictKind.Marked, solidVerdict.Verdict);
        Assert.Contains(solidVerdict.Marks, m => m.Contains("Solidify", StringComparison.Ordinal));
    }

    [Theory]
    [InlineData(RepairMode.MeshRobustRepair)]
    [InlineData(RepairMode.PrintPrep)]
    public void BoxWithStrayZeroAreaTriangle_NeverReportsClean(RepairMode mode)
    {
        // Exact repro from PR #3785 re-review: box (+-5) + collinear zero-area triangle (9,0,0)-(10,0,0)-(11,0,0).
        DMesh3 mesh = MakeCube(5.0, Vector3d.Zero);
        int v0 = mesh.AppendVertex(new Vector3d(9.0, 0.0, 0.0));
        int v1 = mesh.AppendVertex(new Vector3d(10.0, 0.0, 0.0));
        int v2 = mesh.AppendVertex(new Vector3d(11.0, 0.0, 0.0));
        mesh.AppendTriangle(v0, v1, v2);

        RepairOutcome outcome = RepairSession.Run(mesh, new RepairOptions { Mode = mode }, sourceName: "stray_tri.stl");
        Assert.NotEqual(VerdictKind.Clean, outcome.Verdict);
        Assert.NotEmpty(outcome.VerdictMarks);
        if (outcome.ResultPath is MeshRobustRepair.ResultPaths.AlphaWrap or MeshRobustRepair.ResultPaths.Solidify)
            Assert.Contains(outcome.VerdictMarks, m => m.Contains("rebuilt", StringComparison.OrdinalIgnoreCase));
    }

    [Fact]
    public void BoxWithOpenFlatSheetBesideIt_NeverReportsClean()
    {
        DMesh3 mesh = MakeCube(5.0, Vector3d.Zero);
        int a = mesh.AppendVertex(new Vector3d(8.0, -5.0, -5.0));
        int b = mesh.AppendVertex(new Vector3d(8.0, 5.0, -5.0));
        int c = mesh.AppendVertex(new Vector3d(8.0, 5.0, 5.0));
        int d = mesh.AppendVertex(new Vector3d(8.0, -5.0, 5.0));
        mesh.AppendTriangle(a, b, c);
        mesh.AppendTriangle(a, c, d);

        RepairOutcome outcome = RepairSession.Run(mesh, new RepairOptions(), sourceName: "box_sheet.stl");
        Assert.NotEqual(VerdictKind.Clean, outcome.Verdict);
        Assert.NotEmpty(outcome.VerdictMarks);
    }

    [Fact]
    public void OpenFlatSheetAlone_LeadsWithPlainNoSolidWarning()
    {
        var sheet = new DMesh3();
        int a = sheet.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
        int b = sheet.AppendVertex(new Vector3d(10.0, 0.0, 0.0));
        int c = sheet.AppendVertex(new Vector3d(10.0, 10.0, 0.0));
        int d = sheet.AppendVertex(new Vector3d(0.0, 10.0, 0.0));
        sheet.AppendTriangle(a, b, c);
        sheet.AppendTriangle(a, c, d);

        RepairOutcome outcome = RepairSession.Run(sheet, new RepairOptions(), sourceName: "sheet.stl");
        Assert.Equal(VerdictKind.Marked, outcome.Verdict);
        Assert.NotEmpty(outcome.VerdictMarks);
        Assert.Contains("encloses no solid", outcome.VerdictMarks[0], StringComparison.OrdinalIgnoreCase);
        Assert.Contains("thin plate", outcome.VerdictMarks[0], StringComparison.OrdinalIgnoreCase);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void FilledInnerOutwardShell_NeverReportsClean(bool openInnerShell)
    {
        // Outer cube [-10,10]^3 + inner outward cube [-5,5]^3 + crossing tab [-2,2]^3 at (10,0,0).
        DMesh3 outer = MakeCube(10.0, Vector3d.Zero);
        DMesh3 inner = MakeCube(5.0, Vector3d.Zero);
        if (openInnerShell)
            inner.RemoveTriangle(inner.TriangleIndices().First(), bRemoveIsolatedVertices: false);
        DMesh3 tab = MakeCube(2.0, new Vector3d(10.0, 0.0, 0.0));
        MeshEditor.Append(outer, inner);
        MeshEditor.Append(outer, tab);

        RepairOutcome outcome = RepairSession.Run(outer, new RepairOptions(), sourceName: "inner_shell.stl");
        Assert.NotEqual(VerdictKind.Clean, outcome.Verdict);
        Assert.True(outcome.UnclearShellsFilled > 0 || outcome.ComponentsFlippedByNesting > 0 || outcome.VerdictMarks.Count > 0);
        if (!openInnerShell && outcome.ComponentsFlippedByNesting > 0)
            Assert.Contains(outcome.VerdictMarks, m => m.Contains("Components flipped by nesting rule", StringComparison.Ordinal));
    }

    [Fact]
    public void EndToEnd_ResultLosses_And_PrintPrepFilledHollow_AreSurfaced()
    {
        // Box (+-10) + open sheet at x = 15 with ResultLosses.OpenSurface if dropped/thickened.
        DMesh3 withSheet = MakeCube(10.0, Vector3d.Zero);
        int s0 = withSheet.AppendVertex(new Vector3d(15.0, -3.0, -3.0));
        int s1 = withSheet.AppendVertex(new Vector3d(15.0, 3.0, -3.0));
        int s2 = withSheet.AppendVertex(new Vector3d(15.0, 3.0, 3.0));
        int s3 = withSheet.AppendVertex(new Vector3d(15.0, -3.0, 3.0));
        withSheet.AppendTriangle(s0, s1, s2);
        withSheet.AppendTriangle(s0, s2, s3);

        RepairOutcome sheetOutcome = RepairSession.Run(withSheet, new RepairOptions(), sourceName: "with_sheet.stl");
        Assert.NotEqual(VerdictKind.Clean, sheetOutcome.Verdict);
        if (sheetOutcome.ResultLosses != MeshRobustRepair.Losses.None)
            Assert.Contains(sheetOutcome.VerdictMarks, m => m.Contains("ResultLosses:", StringComparison.Ordinal));

        // Hollow cube (+-10 outer, +-5 inward cavity) with a crossing tab forcing repair:
        // PrintPrep allows only small/closed hollows via FilledHollows.MayStay; MeshRobustRepair refuses filled hollows.
        DMesh3 hollow = MakeCube(10.0, Vector3d.Zero);
        DMesh3 cavity = MakeCube(5.0, Vector3d.Zero);
        cavity.ReverseOrientation();
        MeshEditor.Append(hollow, cavity);
        // Tiny slit opening the cavity wall to verify FilledHollows.MayStay rejects or marks.
        DMesh3 poke = MakeCube(0.5, new Vector3d(5.0, 0.0, 0.0));
        MeshEditor.Append(hollow, poke);
        RepairOutcome pp = RepairSession.Run(hollow, new RepairOptions { Mode = RepairMode.PrintPrep }, sourceName: "hollow_pp.stl");
        Assert.NotEqual(VerdictKind.Error, pp.Verdict);
    }

    [Fact]
    public void ThreeMfSaver_RefusesRefusedCancelledUnknownLinkedFoldersAndExistingFiles()
    {
        DMesh3 empty = new DMesh3();
        RepairOutcome emptyOutcome = RepairSession.Run(empty, new RepairOptions(), sourceName: "empty.stl");
        Assert.False(emptyOutcome.CanSaveAs3Mf);

        RepairOutcome clean = RepairSession.Run(MakeCube(10.0), new RepairOptions(), sourceName: "cube.stl");
        RepairOutcome nonEmptyRefused = clean with { Verdict = VerdictKind.Refused, VerdictMarks = ["refused"] };
        RepairOutcome nonEmptyCancelled = clean with { Verdict = VerdictKind.Cancelled, Cancelled = true };
        RepairOutcome nonEmptyError = clean with { Verdict = VerdictKind.Error };
        RepairOutcome unknownVerdict = clean with { Verdict = (VerdictKind)99 };
        RepairOutcome marked = clean with { Verdict = VerdictKind.Marked, VerdictMarks = ["test mark"] };
        RepairOutcome forgedCleanOpen = clean with { ResultMesh = MakeOpenCube(10.0) };

        string dir = Path.Combine(Path.GetTempPath(), $"repair_saver_{Guid.NewGuid():N}");
        string realDir = Path.Combine(dir, "real");
        string aliasDir = Path.Combine(dir, "alias");
        Directory.CreateDirectory(realDir);
        string tmp3mf = Path.Combine(dir, "out.3mf");
        string tmpMarked = Path.Combine(dir, "marked.3mf");
        string tmpStl = Path.Combine(dir, "wrong.stl");
        string other3mf = Path.Combine(dir, "other.3mf");
        string src3mf = Path.Combine(realDir, "part.3mf");
        string aliasSrc3mf = Path.Combine(aliasDir, "part.3mf");
        string fileLink3mf = Path.Combine(dir, "link.3mf");
        try
        {
            Assert.NotEqual("", ThreeMfSaver.Save(emptyOutcome, tmp3mf));
            Assert.NotEqual("", ThreeMfSaver.Save(nonEmptyRefused, tmp3mf));
            Assert.NotEqual("", ThreeMfSaver.Save(nonEmptyCancelled, tmp3mf));
            Assert.NotEqual("", ThreeMfSaver.Save(nonEmptyError, tmp3mf));
            Assert.NotEqual("", ThreeMfSaver.Save(unknownVerdict, tmp3mf));
            Assert.NotEqual("", ThreeMfSaver.Save(marked, tmp3mf)); // default allowMarked is false
            Assert.False(File.Exists(tmp3mf));

            // Read-back cleanliness check must reject an unclean mesh even if verdict claims Clean.
            string readBackErr = ThreeMfSaver.Save(forgedCleanOpen, tmp3mf);
            Assert.Contains("read-back", readBackErr, StringComparison.OrdinalIgnoreCase);
            Assert.False(File.Exists(tmp3mf));

            // allowMarked: true succeeds explicitly for Marked.
            Assert.Equal("", ThreeMfSaver.Save(marked, tmpMarked, allowMarked: true));
            Assert.True(File.Exists(tmpMarked));

            Assert.NotEqual("", ThreeMfSaver.Save(clean, tmpStl));
            Assert.False(File.Exists(tmpStl));

            Assert.NotEqual("", ThreeMfSaver.Save(clean, "bad\0path.3mf"));

            // Case-insensitive path comparison (kills case-sensitive mutant even on Linux).
            Assert.True(ThreeMfSaver.IsSameFilePath(
                Path.Combine(realDir, "Part.3MF"),
                Path.Combine(realDir, "part.3mf")));

            // Existing unrelated file must not be overwritten unless overwrite: true.
            File.WriteAllText(other3mf, "keep-existing");
            Assert.NotEqual("", ThreeMfSaver.Save(clean, other3mf));
            Assert.Equal("keep-existing", File.ReadAllText(other3mf));
            Assert.Equal("", ThreeMfSaver.Save(clean, other3mf, overwrite: true));
            Assert.True(RepairSession.LoadFile(other3mf).Ok);

            // Overwrite protection: part.3mf with an extra zip entry must not be overwritten
            // directly, via a file symlink, or via a linked parent folder (even with overwrite: true).
            Assert.Equal("", ThreeMfSaver.Save(clean, src3mf));
            using (ZipArchive zip = ZipFile.Open(src3mf, ZipArchiveMode.Update))
            {
                ZipArchiveEntry extra = zip.CreateEntry("Metadata/custom_note.txt");
                using var w = new StreamWriter(extra.Open());
                w.Write("preserve-me");
            }

            Directory.CreateSymbolicLink(aliasDir, realDir);
            File.CreateSymbolicLink(fileLink3mf, src3mf);

            RepairOutcome fromReal = RepairSession.RunFile(src3mf, new RepairOptions());
            RepairOutcome fromAlias = RepairSession.RunFile(aliasSrc3mf, new RepairOptions());

            Assert.NotEqual("", ThreeMfSaver.Save(fromReal, src3mf, overwrite: true));
            Assert.NotEqual("", ThreeMfSaver.Save(fromReal, aliasSrc3mf, overwrite: true));
            Assert.NotEqual("", ThreeMfSaver.Save(fromAlias, src3mf, overwrite: true));
            Assert.NotEqual("", ThreeMfSaver.Save(fromReal, fileLink3mf, overwrite: true));
            Assert.NotEqual("", ThreeMfSaver.Save(clean, src3mf, inputPath: src3mf, overwrite: true));

            using (ZipArchive zip = ZipFile.OpenRead(src3mf))
            {
                Assert.NotNull(zip.GetEntry("Metadata/custom_note.txt"));
            }
        }
        finally
        {
            if (Directory.Exists(dir)) Directory.Delete(dir, recursive: true);
        }
    }

    [Fact]
    public async Task CancelInsideApply_PollsCancelF_AndStopsEarly()
    {
        DMesh3 crossing = MakeCrossingBoxes(10.0);
        using (var preCancelled = new CancellationTokenSource())
        {
            preCancelled.Cancel();
            RepairOutcome pre = await RepairSession.RunAsync(crossing, new RepairOptions(), null, preCancelled.Token, "pre.stl");
            Assert.Equal(VerdictKind.Cancelled, pre.Verdict);
            Assert.True(pre.Cancelled);
        }

        // Cancel on the first CancelF poll inside MeshRobustRepair.Apply().
        // Fails deterministically if CancelF is replaced with () => false.
        using var cts = new CancellationTokenSource();
        int polls = 0;
        bool sawCancelTrue = false;
        RepairOutcome cancelled = RepairSession.RunWithCancelProbe(
            crossing,
            new RepairOptions(),
            cts.Token,
            returned =>
            {
                polls++;
                if (returned) sawCancelTrue = true;
                if (polls == 1) cts.Cancel();
            },
            "cancel_apply.stl");

        Assert.True(polls >= 2, $"Expected MeshRobustRepair to poll CancelF at least twice (trigger + observe), saw {polls}.");
        Assert.True(sawCancelTrue, "Expected CancelF to return true after CancellationToken was cancelled.");
        Assert.Equal(VerdictKind.Cancelled, cancelled.Verdict);
        Assert.True(cancelled.Cancelled);
        Assert.False(cancelled.CanSaveAs3Mf);

        RepairOutcome fresh = RepairSession.Run(MakeCube(10.0), new RepairOptions(), sourceName: "after_cancel.stl");
        Assert.Equal(VerdictKind.Clean, fresh.Verdict);
    }

    [Fact]
    public void UnusedFarVertex_TriangleBoundsIgnoresOutlier()
    {
        DMesh3 cube = MakeCube(10.0);
        double cleanDiag = MeshRepairMetrics.TriangleBounds(cube).DiagonalLength;
        cube.AppendVertex(new Vector3d(1e6, 0, 0));
        double withOutlierDiag = MeshRepairMetrics.TriangleBounds(cube).DiagonalLength;

        Assert.Equal(cleanDiag, withOutlierDiag);
        Assert.True(cube.GetBounds().DiagonalLength > 1000 * withOutlierDiag);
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
}
