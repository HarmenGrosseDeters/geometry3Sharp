using g3;
using PrintPrep.Core;
using PrintPrep.Core.Canaries;
using PrintPrep.Core.Pipeline;
using PrintPrep.Core.Probes;
using PrintPrep.Core.Reporting;
using Xunit;

namespace PrintPrep.Tests;

public sealed class ThinDiagnosticsTests
{
    [Theory]
    [InlineData(100.0, 1.0)]   // plate: r = 1 (known), t = 0.02 * diagonal = 2.8 > r: thin
    [InlineData(0.0, 50.0)]    // cube 100: r = 50
    public void InscribedRadius_BracketsKnownValue(double plateScale, double rTrue)
    {
        DMesh3 m = CanaryGenerators.CreateCube(100.0);
        if (plateScale > 0)
            foreach (int vid in m.VertexIndices())
            {
                Vector3d v = m.GetVertex(vid);
                m.SetVertex(vid, new Vector3d(v.x, v.y, v.z * 0.02));
            }
        double d = m.CachedBounds.DiagonalLength;
        InscribedRadius ir = InscribedRadiusProbe.Measure(m, d / 80);
        Assert.InRange(ir.LowerBound, 0.98 * rTrue, rTrue + 1e-9);
        Assert.True(ir.UpperBound >= rTrue);
        Assert.True(ir.UpperBound < rTrue + 2.5);
    }

    [Fact]
    public void ThinPlate_IsEmptyAboveRadius()
    {
        string? path = PreregistrationConfig.FindDefaultPath();
        PreregistrationConfig cfg = PreregistrationConfig.Load(path!);
        DMesh3 plate = CanaryGenerators.CreateCube(100.0);
        foreach (int vid in plate.VertexIndices())
        {
            Vector3d v = plate.GetVertex(vid);
            plate.SetVertex(vid, new Vector3d(v.x, v.y, v.z * 0.02));
        }
        ThinDiagnostics thin = ThinDiagnostics.Measure(plate, cfg, 60);
        Assert.True(thin.RUpperOverT < 1.0);                     // truly thin: the refusal is correct
        Assert.Contains("1:Empty", thin.StatusAtK);
    }

    private static DMesh3 Slab(double thickness)
    {
        DMesh3 m = CanaryGenerators.CreateCube(100.0);
        foreach (int vid in m.VertexIndices())
        {
            Vector3d v = m.GetVertex(vid);
            m.SetVertex(vid, new Vector3d(v.x, v.y, v.z * thickness / 100.0));
        }
        return m;
    }

    private static PreregistrationConfig Cfg() => new()
    {
        RunId = "thin-unit",
        LockedBeforeThingi10K = true,
        Parameters = new PipelineParameters
        {
            WallThicknessRatio = 0.02, LayerHeightRatio = 0.08, MaxLayers = 6, ExtrusionWidthRatio = 0.005,
            PerimeterCount = 2, InfillSpacingRatio = 0.04, OverhangMaxDeg = 45.0, OffsetRelativeCellSize = 0.25,
            PerModelTimeoutSeconds = 120.0, SingleOpPerfFlagSeconds = 20.0
        }
    };

    [Fact]
    public void HollowWithFallback_SlabThinnerThanTwoWalls_UsesLargestFittingFraction()
    {
        // 100 x 100 x 4: t = 0.02 * 141.5 = 2.83, r = 2 = 0.71 t: Empty at the full wall, fits at a fraction (#3126)
        DMesh3 slab = Slab(4.0);
        double t = 0.02 * slab.CachedBounds.DiagonalLength;
        var offset = Stage2Runner.HollowWithFallback(slab, t, Cfg(), () => false, out double used);
        Assert.Equal(gs.MeshOffset.Status.Success, offset.ResultStatus);
        Assert.True(used < t && used >= 0.25 * t - 1e-12);
        Assert.Contains(used / t, Stage2Runner.WallFallbackFractions);
    }

    [Fact]
    public void HollowWithFallback_ThickCube_KeepsFullWall()
    {
        DMesh3 cube = CanaryGenerators.CreateCube(100.0);
        double t = 0.02 * cube.CachedBounds.DiagonalLength;
        var offset = Stage2Runner.HollowWithFallback(cube, t, Cfg(), () => false, out double used);
        Assert.Equal(gs.MeshOffset.Status.Success, offset.ResultStatus);
        Assert.Equal(t, used);
    }

    [Fact]
    public void Stage2_SlabBelowSmallestFraction_StaysRefused()
    {
        var rec = Stage2Runner.RunMesh("slab08", "unit", Slab(0.8), Cfg(), 6);
        Assert.Equal(CheckStatus.RefusedTooThin, rec.Overall);
        Assert.True(rec.ThinRUpOverT < 1.0);
    }
}
