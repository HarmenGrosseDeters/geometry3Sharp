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
        // The box comes back unchanged; the triangle that is not in the result is named.
        Assert.Equal(12, outcome.ResultMesh!.TriangleCount);
        Assert.Equal(1, outcome.LooseTrianglesLeftOut);
        Assert.Contains(outcome.VerdictMarks, m => m == "Loose triangles of the file left out of the result: 1");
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
    public void LooseSheetBesideCrossingBoxes_IsNamed_NotClean()
    {
        // The exact step unites the boxes and leaves the sheet out without a loss flag.
        DMesh3 mesh = MakeCube(5.0, Vector3d.Zero);
        MeshEditor.Append(mesh, MakeCube(5.0, new Vector3d(4.0, 3.0, 2.0)));
        int a = mesh.AppendVertex(new Vector3d(20.0, -5.0, -5.0));
        int b = mesh.AppendVertex(new Vector3d(20.0, 5.0, -5.0));
        int c = mesh.AppendVertex(new Vector3d(20.0, 5.0, 5.0));
        int d = mesh.AppendVertex(new Vector3d(20.0, -5.0, 5.0));
        mesh.AppendTriangle(a, b, c);
        mesh.AppendTriangle(a, c, d);

        RepairOutcome outcome = RepairSession.Run(mesh, new RepairOptions(), sourceName: "boxes_sheet.stl");
        Assert.Equal(VerdictKind.Marked, outcome.Verdict);
        Assert.Equal(1, outcome.ThinPiecesLeftOut);
        Assert.Contains(outcome.VerdictMarks, m => m == "Pieces without thickness (loose sheets) left out of the result: 1");
    }

    static DMesh3 TwoCrossingBoxes()
    {
        DMesh3 mesh = MakeCube(5.0, Vector3d.Zero);
        MeshEditor.Append(mesh, MakeCube(5.0, new Vector3d(4.0, 3.0, 2.0)));
        return mesh;
    }

    static void AppendTriangle(DMesh3 mesh, Vector3d a, Vector3d b, Vector3d c)
        => mesh.AppendTriangle(mesh.AppendVertex(a), mesh.AppendVertex(b), mesh.AppendVertex(c));

    [Fact]
    public void SmallLooseTriangleBesideCrossingBoxes_IsNamed_NotClean()
    {
        // The library counts it neither as a loose triangle nor as a thin piece.
        DMesh3 mesh = TwoCrossingBoxes();
        AppendTriangle(mesh, new Vector3d(20.0, 0.0, 0.0), new Vector3d(20.0, 0.6, 0.0), new Vector3d(20.0, 0.0, 0.6));

        RepairOutcome outcome = RepairSession.Run(mesh, new RepairOptions(), sourceName: "boxes_triangle.stl");
        Assert.Equal(VerdictKind.Marked, outcome.Verdict);
        Assert.Equal(1, outcome.OpenPiecesMissing);
        Assert.Contains("Open pieces of the file missing from the result: 1", outcome.VerdictMarks);
    }

    [Fact]
    public void LostOpenPieces_CountsOnlyWholeOpenPieces()
    {
        DMesh3 mesh = TwoCrossingBoxes();
        int solid = mesh.TriangleCount;
        AppendTriangle(mesh, new Vector3d(20, 0, 0), new Vector3d(20, 1, 0), new Vector3d(20, 0, 1));
        AppendTriangle(mesh, new Vector3d(20, 1, 0), new Vector3d(20, 1, 1), new Vector3d(20, 0, 1));   // same piece by position
        AppendTriangle(mesh, new Vector3d(30, 0, 0), new Vector3d(30, 1, 0), new Vector3d(30, 0, 1));
        int[] all = mesh.TriangleIndices().ToArray();
        Assert.Equal(2, LeftoverPieces.CountLostOpenPieces(mesh, all));
        Assert.Equal(1, LeftoverPieces.CountLostOpenPieces(mesh, all.Where(t => t != solid + 1).ToArray()));
        Assert.Equal(0, LeftoverPieces.CountLostOpenPieces(mesh, all.Take(solid).ToArray()));
        Assert.Equal(0, LeftoverPieces.CountLostOpenPieces(mesh, []));

        // every triangle with its own corners: still two closed boxes
        DMesh3 boxes = TwoCrossingBoxes(), soup = new();
        foreach (int tid in boxes.TriangleIndices())
        {
            Index3i t = boxes.GetTriangle(tid);
            AppendTriangle(soup, boxes.GetVertex(t.a), boxes.GetVertex(t.b), boxes.GetVertex(t.c));
        }
        Assert.Equal(0, LeftoverPieces.CountLostOpenPieces(soup, soup.TriangleIndices().ToArray()));
    }

    [Theory]
    [InlineData(0.0, 4)]   // the two large sides; the others have no area
    [InlineData(0.0001, 0)]
    public void FlatPlaces_AreCounted_ThinPlatesAreNot(double halfThickness, int expected)
    {
        foreach (double far in new[] { 0.0, 1e6 })
        {
            DMesh3 mesh = MakeCube(5.0, new Vector3d(far, far, far));
            DMesh3 plate = MakeCube(5.0, Vector3d.Zero);
            foreach (int vid in plate.VertexIndices().ToArray())
            {
                Vector3d p = plate.GetVertex(vid);
                // tilted, so that the flat one is flat only up to rounding
                double z = Math.Sign(p.z) * halfThickness;
                plate.SetVertex(vid, new Vector3d(far + 20.0 + p.x, far + p.y, far + 0.3 * p.x + 0.7 * p.y + z));
            }
            MeshEditor.Append(mesh, plate);
            Assert.Equal(expected, LeftoverPieces.CountFlatTriangles(mesh));
        }
    }

    [Fact]      // (the rays are cast on several threads: each must compare with its own normal)
    public void FlatPlaces_InAllDirections_AreAllCounted()
    {
        var mesh = new DMesh3();
        const int Plates = 1500;
        for (int i = 0; i < Plates; ++i)
        {
            // every other plate is thin, but not flat
            DMesh3 plate = MakeCube(5.0, Vector3d.Zero);
            MeshTransforms.Scale(plate, new Vector3d(1, 1, i % 2 == 0 ? 0 : 0.001), Vector3d.Zero);
            var axis = new Vector3d(Math.Cos(i), Math.Sin(i), Math.Cos(3 * i)).Normalized;
            MeshTransforms.Rotate(plate, Vector3d.Zero, Quaterniond.AxisAngleD(axis, 37.0 * i));
            MeshTransforms.Translate(plate, new Vector3d(20 * (i % 40), 20 * (i / 40), 0));
            MeshEditor.Append(mesh, plate);
        }
        for (int repeat = 0; repeat < 3; ++repeat)
            Assert.Equal(4 * Plates / 2, LeftoverPieces.CountFlatTriangles(mesh));
    }

    [Theory]
    [InlineData(0.02, 4)]    // flat area 0.0032 of 600
    [InlineData(0.005, 0)]   // 0.0002, below a millionth
    public void FlatPlaces_BelowAMillionthOfTheSurface_AreNotCounted(double halfSize, int expected)
    {
        DMesh3 mesh = MakeCube(5.0, Vector3d.Zero);
        DMesh3 flat = MakeCube(halfSize, new Vector3d(20, 0, 0));
        foreach (int vid in flat.VertexIndices().ToArray())
        {
            Vector3d p = flat.GetVertex(vid);
            p.z = 0;
            flat.SetVertex(vid, p);
        }
        MeshEditor.Append(mesh, flat);
        Assert.Equal(expected, LeftoverPieces.CountFlatTriangles(mesh));
    }

    [Fact]
    public void FlatBoxBesideCrossingBoxes_IsNeverClean()
    {
        // A box of height 0 stays in some results, as a body of its own or as a fin on a box.
        var rand = new Random(5);
        int bodies = 0, fins = 0;
        for (int k = 0; k < 18; ++k)
        {
            DMesh3 flat = MakeCube(2.0 + k / 4 * 2, Vector3d.Zero);
            var axis = new Vector3d(rand.NextDouble() - 0.5, rand.NextDouble() - 0.5, rand.NextDouble() - 0.5).Normalized;
            var turn = new Quaterniond(axis, 360.0 * rand.NextDouble());
            // (the repair refuses the others and returns a rough shell, which takes seconds: one of them is enough)
            if (Array.IndexOf(new[] { 3, 6, 8, 9, 12, 14 }, k) < 0)
                continue;
            foreach (int vid in flat.VertexIndices().ToArray())
            {
                Vector3d p = flat.GetVertex(vid);
                p.z = 0;
                flat.SetVertex(vid, turn * p + new Vector3d(14.0 + k % 4 * 3, 0.0, 0.0));
            }
            DMesh3 mesh = TwoCrossingBoxes();
            MeshEditor.Append(mesh, flat);

            RepairOutcome outcome = RepairSession.Run(mesh, new RepairOptions(), sourceName: "boxes_flat.stl");
            Assert.True(outcome.Verdict != VerdictKind.Clean, $"scene {k}");
            if (outcome.Verdict == VerdictKind.Marked && outcome.FlatTrianglesInResult > 0)
            {
                Assert.Contains($"Places without thickness in the result (cannot be printed): {outcome.FlatTrianglesInResult} triangles", outcome.VerdictMarks);
                if (MeshConnectedComponents.Separate(outcome.ResultMesh!).Length > 1)
                    bodies++;
                else
                    fins++;
            }
        }
        Assert.True(bodies > 0 && fins > 0, $"bodies {bodies}, fins {fins}");
    }

    [Fact]
    public void AreaNotInResult_IsNotCalledALoss()
    {
        DMesh3 mesh = MakeCube(5.0, Vector3d.Zero);
        MeshEditor.Append(mesh, MakeCube(5.0, new Vector3d(4.0, 3.0, 2.0)));
        RepairOutcome outcome = RepairSession.Run(mesh, new RepairOptions(), sourceName: "boxes.stl");
        Assert.Equal(VerdictKind.Clean, outcome.Verdict);
        Assert.True(outcome.Volume.LostAreaShare > 0);
        string line = outcome.Volume.AreaNotInResultLine();
        Assert.StartsWith("File area not in result: ", line);
        Assert.Contains("inner walls included, no loss by itself", line);
        Assert.Equal("File area not in result: 0.00 %", (outcome.Volume with { LostAreaShare = 0 }).AreaNotInResultLine());
        Assert.Equal("File area not in result: not measured", (outcome.Volume with { LostAreaShare = double.NaN }).AreaNotInResultLine());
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

    private static DMesh3 MakeWavySheet10x10()
    {
        var mesh = new DMesh3();
        const int n = 10;
        int[,] vid = new int[n + 1, n + 1];
        for (int iy = 0; iy <= n; iy++)
            for (int ix = 0; ix <= n; ix++)
                vid[ix, iy] = mesh.AppendVertex(new Vector3d(ix, iy, Math.Sin(ix)));
        for (int iy = 0; iy < n; iy++)
            for (int ix = 0; ix < n; ix++)
            {
                mesh.AppendTriangle(vid[ix, iy], vid[ix + 1, iy], vid[ix + 1, iy + 1]);
                mesh.AppendTriangle(vid[ix, iy], vid[ix + 1, iy + 1], vid[ix, iy + 1]);
            }
        return mesh;
    }

    private static DMesh3 MakeBlockWithRoundingLevelHollowPocket()
    {
        // Tilted 60-unit block with a crossing bar on top and an interior flat inward pocket at rounding level.
        var rnd = new Random(1);
        DMesh3 file = MakeCube(30.0, new Vector3d(30.0, 30.0, 30.0));
        DMesh3 bar = MakeCube(10.0, new Vector3d(30.0, 30.0, 60.0));
        MeshTransforms.Scale(bar, new Vector3d(1.0, 1.0, 2.0), new Vector3d(30.0, 30.0, 60.0));
        MeshEditor.Append(file, bar);

        const double half = 0.0005;
        const double flat = 0.01;
        const double depth = 1.5;
        var pocketGen = new TrivialBox3Generator
        {
            Box = new Box3d(Vector3d.Zero, new Vector3d(half, half, half * flat))
        };
        pocketGen.Generate();
        DMesh3 pocket = pocketGen.MakeDMesh();
        pocket.ReverseOrientation();
        var turn = new Quaterniond(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
        turn.Normalize();
        MeshTransforms.Rotate(pocket, Vector3d.Zero, turn);
        MeshTransforms.Translate(pocket, 10.0, 30.0, 60.0 - depth * pocket.GetBounds().Max.z);
        MeshEditor.Append(file, pocket);

        MeshTransforms.Rotate(file, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 10));
        return file;
    }

    // Wrap + exact inspection of the 10x10 curved open sheet takes ~4-7 s alone (< 10 s).
    [Trait("Category", "Slow")]
    [Theory]
    [InlineData(RepairMode.MeshRobustRepair)]
    [InlineData(RepairMode.PrintPrep)]
    public void EndToEnd_WavyOpenSheet_SurfacesResultLossesThickenedSurface(RepairMode mode)
    {
        DMesh3 sheet = MakeWavySheet10x10();
        Assert.Equal(200, sheet.TriangleCount);

        RepairOutcome outcome = RepairSession.Run(sheet, new RepairOptions { Mode = mode }, sourceName: "wavy_sheet.stl");
        Assert.True(outcome.ApplyReturnedTrue, outcome.VerdictHeadline);
        // (the grid would fill the open space under the sheet, so the library wraps the sheet as given)
        Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, outcome.ResultPath);
        Assert.Equal(VerdictKind.Marked, outcome.Verdict);
        Assert.True((outcome.ResultLosses & MeshRobustRepair.Losses.ThickenedSurface) != 0,
            $"Expected ResultLosses to include ThickenedSurface, got {outcome.ResultLosses}");
        Assert.Contains(outcome.VerdictMarks,
            m => m.Contains("ResultLosses:", StringComparison.Ordinal) && m.Contains("ThickenedSurface", StringComparison.Ordinal));
    }

    [Theory]
    [InlineData(RepairMode.MeshRobustRepair)]
    [InlineData(RepairMode.PrintPrep)]
    public void EndToEnd_RoundingLevelHollowPocket_SurfacesHollowSpacesFilledAndThinCount(RepairMode mode)
    {
        DMesh3 blockWithPocket = MakeBlockWithRoundingLevelHollowPocket();
        RepairOutcome outcome = RepairSession.Run(blockWithPocket, new RepairOptions { Mode = mode }, sourceName: "hollow_pocket.stl");

        Assert.True(outcome.ApplyReturnedTrue, outcome.VerdictHeadline);
        Assert.Equal(VerdictKind.Marked, outcome.Verdict);
        Assert.True(outcome.HollowSpacesFilled > 0, $"Expected HollowSpacesFilled > 0, got {outcome.HollowSpacesFilled}");
        Assert.True(outcome.ThinHollowSpacesFilled > 0, $"Expected ThinHollowSpacesFilled > 0, got {outcome.ThinHollowSpacesFilled}");
        Assert.Contains(outcome.VerdictMarks,
            m => m.Contains($"Hollow spaces filled: {outcome.HollowSpacesFilled} (thin/rounding-level: {outcome.ThinHollowSpacesFilled})", StringComparison.Ordinal));
        if (mode == RepairMode.PrintPrep)
        {
            Assert.NotEmpty(outcome.FilledSpaces);
            Assert.Contains(outcome.VerdictMarks,
                m => m.Contains($"PrintPrep filled hollows recorded: {outcome.FilledSpaces.Count}", StringComparison.Ordinal));
        }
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
