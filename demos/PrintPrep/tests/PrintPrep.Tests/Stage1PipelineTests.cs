using g3;
using PrintPrep.Core;
using PrintPrep.Core.Canaries;
using PrintPrep.Core.Pipeline;
using PrintPrep.Core.Reporting;
using Xunit;

namespace PrintPrep.Tests;

public sealed class Stage1PipelineTests
{
    private static PreregistrationConfig FastTestConfig() => new()
    {
        RunId = "stage1-unit",
        LockedBeforeThingi10K = true,
        Parameters = new PipelineParameters
        {
            WallThicknessRatio = 0.03,
            LayerHeightRatio = 0.1,
            MaxLayers = 12,
            OffsetRelativeCellSize = 0.25,
            ScaleExponents = [-3, 0, 3],
            SingleOpPerfFlagSeconds = 20.0,
            PerModelTimeoutSeconds = 60.0
        },
        Tolerances = new CheckTolerances
        {
            HollowVolumeRelTol = 1e-9,
            SliceAreaRelTol = 1e-9,
            WallThicknessGridMarginRatio = 0.02,
            ScaleBitIdentical = true
        }
    };

    [Fact]
    public void CleanCube_PassesFullStage1Pipeline()
    {
        DMesh3 cube = CanaryGenerators.CreateCube(100.0);
        Stage1Record rec = Stage1Runner.RunMesh("unit_clean_cube", "clean", cube, FastTestConfig(), runScaleSweep: true);

        Assert.Equal(CheckStatus.Pass, rec.Overall);
        Assert.Equal(CheckStatus.Pass, rec.RepairStatus);
        Assert.Equal(CheckStatus.Pass, rec.C1RepairClean);
        Assert.Equal(CheckStatus.Pass, rec.HollowStatus);
        Assert.Equal(CheckStatus.Pass, rec.C1HollowClean);
        Assert.Equal(CheckStatus.Pass, rec.C2WallCertified);
        Assert.Equal(CheckStatus.Pass, rec.C2WallGridMargin);
        Assert.Equal(CheckStatus.Pass, rec.C3HollowVolume);
        Assert.Equal(0.0, rec.HollowVolRelErr);
        Assert.Equal(CheckStatus.Pass, rec.SliceStatus);
        Assert.Equal(CheckStatus.Pass, rec.C4SliceArea);
        Assert.True(rec.SliceNonGrazingCount > 0);
        Assert.Equal(CheckStatus.Pass, rec.C6ScaleInvariance);
        Assert.Equal(CheckStatus.Pass, rec.C7Runtime);
    }

    [Fact]
    public void FlippedFaceCube_IsRepairedAndPassesStage1()
    {
        DMesh3 cube = CanaryGenerators.CreateCube(100.0);
        Index3i t = cube.GetTriangle(2);
        cube.SetTriangle(2, new Index3i(t.a, t.c, t.b));

        Stage1Record rec = Stage1Runner.RunMesh("unit_flipped_cube", "broken:flipped", cube, FastTestConfig(), runScaleSweep: false);

        Assert.NotEqual("", rec.InputNotClean);
        Assert.Equal(CheckStatus.Pass, rec.RepairStatus);
        Assert.Equal(CheckStatus.Pass, rec.C1RepairClean);
        Assert.Equal(CheckStatus.Pass, rec.Overall);
    }

    [Fact]
    public void ThinPlate_IsClassifiedAsRefusedTooThin()
    {
        DMesh3 plate = CanaryGenerators.CreateCube(100.0);
        foreach (int vid in plate.VertexIndices())
        {
            Vector3d v = plate.GetVertex(vid);
            plate.SetVertex(vid, new Vector3d(v.x, v.y, v.z * 0.02));
        }

        Stage1Record rec = Stage1Runner.RunMesh("unit_thin_plate", "slender", plate, FastTestConfig(), runScaleSweep: false);

        Assert.Equal(CheckStatus.Pass, rec.RepairStatus);
        Assert.Equal(CheckStatus.RefusedTooThin, rec.HollowStatus);
        Assert.Equal(CheckStatus.RefusedTooThin, rec.Overall);
        Assert.Null(rec.EarliestFailureStage);
    }

    [Fact]
    public void JsonlStore_AppendsAndResumesCompletedIds()
    {
        string tmp = Path.Combine(Path.GetTempPath(), $"printprep_jsonl_{Guid.NewGuid():N}.jsonl");
        try
        {
            JsonlStore.AppendRecord(tmp, new Stage1Record { ModelId = "1001", Overall = CheckStatus.Pass });
            JsonlStore.AppendRecord(tmp, new Stage1Record { ModelId = "1002", Overall = CheckStatus.RefusedTooThin });
            File.AppendAllText(tmp, "{\"model_id\":\"1003\",\"truncated");

            HashSet<string> done = JsonlStore.LoadCompletedIds(tmp);
            Assert.Contains("1001", done);
            Assert.Contains("1002", done);
            Assert.DoesNotContain("1003", done);
        }
        finally
        {
            if (File.Exists(tmp))
                File.Delete(tmp);
        }
    }
}
