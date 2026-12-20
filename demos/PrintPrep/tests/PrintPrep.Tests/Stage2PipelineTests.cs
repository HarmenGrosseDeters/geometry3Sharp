using g3;
using g3.Clipper2;
using PrintPrep.Core;
using PrintPrep.Core.Canaries;
using PrintPrep.Core.Checks;
using PrintPrep.Core.Oracles;
using PrintPrep.Core.Pipeline;
using PrintPrep.Core.Reporting;
using PrintPrep.Core.Slicing;
using PrintPrep.Core.Text;
using Xunit;

namespace PrintPrep.Tests;

public sealed class Stage2PipelineTests
{
    private static PreregistrationConfig FastStage2Config() => new()
    {
        RunId = "stage2-unit",
        LockedBeforeThingi10K = true,
        Parameters = new PipelineParameters
        {
            WallThicknessRatio = 0.03,
            LayerHeightRatio = 0.08,
            MaxLayers = 12,
            ExtrusionWidthRatio = 0.005,
            PerimeterCount = 3,
            InfillSpacingRatio = 0.04,
            OverhangMaxDeg = 45.0,
            OffsetRelativeCellSize = 0.25,
            PerModelTimeoutSeconds = 60.0,
            SingleOpPerfFlagSeconds = 20.0
        }
    };

    [Fact]
    public void ProceduralFont_BuildsCleanClosedManifoldPrismsIncludingHoles()
    {
        PolygonFont2d font = ProceduralFontBuilder.CreateDefaultFont();
        DMesh3 mesh = ProceduralFontBuilder.BuildTextSolid(font, "AB08", 14.0, Vector2d.Zero, 0.0, 2.0);

        Assert.True(mesh.TriangleCount > 0);
        CleanlinessCheckResult clean = MeshCleanlinessOracle.Check(mesh, checkSelfIntersections: true);
        Assert.True(clean.Clean, clean.Reason);
        Assert.True(ExactVolumeOracle.ComputeSignedVolume(mesh).ToDouble() > 0.0);
    }

    [Fact]
    public void DrainHolePair_IsCleanClosedManifold()
    {
        DMesh3 cube = CanaryGenerators.CreateCube(100.0);
        DMesh3 cutters = ModifyPipeline.BuildDrainHolePair(cube, 4.0);

        CleanlinessCheckResult clean = MeshCleanlinessOracle.Check(cutters, checkSelfIntersections: true);
        Assert.True(clean.Clean, clean.Reason);
        Assert.True(ExactVolumeOracle.ComputeSignedVolume(cutters).ToDouble() > 0.0);
    }

    [Fact]
    public void CubeCanary_PassesFullStage2Pipeline()
    {
        DMesh3 cube = CanaryGenerators.CreateCube(100.0);
        Stage2Record rec = Stage2Runner.RunMesh("canary_cube_s2", "clean", cube, FastStage2Config(), maxToolpathLayers: 10);

        Assert.Equal(CheckStatus.Pass, rec.HollowStatus);
        Assert.True(rec.HollowBandCertified);
        Assert.Equal(0, rec.HollowUncertifiedTriangles);
        Assert.True(rec.DrainStatus == CheckStatus.Pass, $"drain: {rec.DrainNotClean}");
        Assert.True(rec.DrainVolBracketOk);
        Assert.True(rec.TextStatus == CheckStatus.Pass, $"text: {rec.TextNotClean}");
        Assert.True(rec.TextVolBracketOk);
        Assert.True(rec.ReduceStatus == CheckStatus.Pass, $"reduce: {rec.ReduceNotClean}");
        Assert.True(rec.ToolpathStatus == CheckStatus.Pass, $"toolpath: fails={rec.C5NestingFailures} first={rec.C5FirstFailure}");
        Assert.Equal(0, rec.C5NestingFailures);
        Assert.True(rec.InfillSegmentCount > 0);
        Assert.Equal(CheckStatus.Pass, rec.WallCheckStatus);
        Assert.NotNull(rec.WallMinInscribed);
        Assert.True(double.IsFinite(rec.WallMinInscribed!.Value));
        Assert.NotNull(rec.OverhangFraction);
        Assert.Equal(CheckStatus.Pass, rec.Overall);
    }

    [Fact]
    public void IslandDetector_FlagsDisconnectedFloatingPolygon()
    {
        var baseSquare = new GeneralPolygon2d(new Polygon2d([
            new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10)
        ]));
        var floating = new GeneralPolygon2d(new Polygon2d([
            new Vector2d(20, 0), new Vector2d(25, 0), new Vector2d(25, 5), new Vector2d(20, 5)
        ]));

        Assert.True(ClipperFrame.ForBounds(new AxisAlignedBox2d(0, 0, 30, 15), 2.0, 24, out ClipperFrame frame));
        var opts = new Clipper2Options { Frame = frame };
        Assert.Equal(0, ToolpathPipeline.CountUnsupportedIslands([baseSquare], [baseSquare], opts));
        Assert.Equal(1, ToolpathPipeline.CountUnsupportedIslands([baseSquare, floating], [baseSquare], opts));
    }

    [Fact]
    public void ToolpathPerimeters_AreBitIdenticalUnderPowerOfTwoScaling()
    {
        var baseSquare = new GeneralPolygon2d(new Polygon2d([
            new Vector2d(0, 0), new Vector2d(50, 0), new Vector2d(50, 50), new Vector2d(0, 50)
        ]));

        Assert.True(ClipperFrame.ForBounds(baseSquare.Bounds, 4.0, 28, out ClipperFrame f0));
        LayerToolpath tp0 = ToolpathPipeline.GenerateLayerToolpath(0, 1.0, [baseSquare], 0.4, 3, 2.0, f0, null, validateTopology: true);
        Assert.True(tp0.NestingCheck.Ok, tp0.NestingCheck.Reason);

        foreach (int k in new[] { -10, -3, 3, 10 })
        {
            var scaled = new GeneralPolygon2d(new Polygon2d(
                baseSquare.Outer.Vertices.Select(v => new Vector2d(Math.ScaleB(v.x, k), Math.ScaleB(v.y, k)))));
            Assert.True(ClipperFrame.ForBounds(scaled.Bounds, Math.ScaleB(4.0, k), 28, out ClipperFrame fk));
            LayerToolpath tpk = ToolpathPipeline.GenerateLayerToolpath(0, Math.ScaleB(1.0, k), [scaled], Math.ScaleB(0.4, k), 3, Math.ScaleB(2.0, k), fk, null, validateTopology: false);

            Assert.Equal(tp0.PerimeterLevels.Count, tpk.PerimeterLevels.Count);
            for (int lvl = 0; lvl < tp0.PerimeterLevels.Count; lvl++)
            {
                var r0 = tp0.PerimeterLevels[lvl].Select(p => p.Outer).ToList();
                var rk = tpk.PerimeterLevels[lvl].Select(p => p.Outer).ToList();
                BitIdentityResult cmp = ScaleInvarianceOracle.CompareUnscaledRings(r0, rk, k);
                Assert.True(cmp.Identical, $"Level {lvl}: {cmp.Reason}");
            }
        }
    }
}
