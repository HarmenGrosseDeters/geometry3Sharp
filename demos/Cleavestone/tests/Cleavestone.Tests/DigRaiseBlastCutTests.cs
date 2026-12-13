using System.Linq;
using Cleavestone.Core.Geometry;
using Cleavestone.Core.Rules;
using gs;
using Xunit;

namespace Cleavestone.Tests;

public class DigRaiseBlastCutTests
{
    [Fact]
    public void Dig_OnEarth_LowersSurfaceByOneMeter_AndStaysCleanAndFast()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        double earthVolBefore = TerrainMeshOps.ComputeSignedVolume(game.World.Meshes[MaterialKind.Earth]);

        var res = TerrainActions.Dig(game, "kael", new GridCoord(5, 18));
        Assert.True(res.Success, res.Message);
        Assert.Equal(kael.MaxAp - TerrainActions.DigApCost, kael.Ap);

        Assert.True(game.World.TryGetTopSolidSurface(5.5, 18.5, out var hit));
        Assert.InRange(hit.Y, -1.03, -0.99);

        double earthVolAfter = TerrainMeshOps.ComputeSignedVolume(game.World.Meshes[MaterialKind.Earth]);
        Assert.InRange(earthVolBefore - earthVolAfter, 0.98, 1.06);

        string cleanReason = MeshRobustRepair.NotCleanReason(game.World.Meshes[MaterialKind.Earth], true);
        Assert.True(string.IsNullOrEmpty(cleanReason), cleanReason);

        var lastLog = game.World.Log.Records.Last(r => r.OperationType == "Dig");
        Assert.Equal("Success", lastLog.Status);
        Assert.True(lastLog.ElapsedMs < 500.0, $"Dig took {lastLog.ElapsedMs} ms");
    }

    [Fact]
    public void Dig_OnWoodenCrate_RemovesCrateCleanly()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        // Wooden crate is at (4, 19)
        var res = TerrainActions.Dig(game, "kael", new GridCoord(4, 19));
        Assert.True(res.Success, res.Message);

        Assert.True(game.World.TryGetTopSolidSurface(4.5, 19.5, out var hit));
        Assert.Equal(MaterialKind.Earth, hit.Material);
        Assert.InRange(hit.Y, -0.02, 0.02);
    }

    [Fact]
    public void Dig_OnStoneOrBedrock_IsRefused()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(15, 19);
        game.SnapAllUnitsToSurface();

        // Bedrock pillar at (13, 19)
        var bedrockRes = TerrainActions.Dig(game, "kael", new GridCoord(13, 19));
        Assert.False(bedrockRes.Success);

        // Stone wall at (17, 17)
        var stoneRes = TerrainActions.Dig(game, "kael", new GridCoord(17, 17));
        Assert.False(stoneRes.Success);
        Assert.Equal(kael.MaxAp, kael.Ap);
    }

    [Fact]
    public void RaiseWall_AddsTwoMeterEarthPillar_AndBlocksLos()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        double earthVolBefore = TerrainMeshOps.ComputeSignedVolume(game.World.Meshes[MaterialKind.Earth]);

        var res = TerrainActions.Raise(game, "kael", new GridCoord(6, 18), isRamp: false, RampFacing.PosX);
        Assert.True(res.Success, res.Message);

        Assert.True(game.World.TryGetTopSolidSurface(6.5, 18.5, out var hit));
        Assert.Equal(MaterialKind.Earth, hit.Material);
        Assert.InRange(hit.Y, 1.98, 2.02);

        double earthVolAfter = TerrainMeshOps.ComputeSignedVolume(game.World.Meshes[MaterialKind.Earth]);
        Assert.InRange(earthVolAfter - earthVolBefore, 1.98, 2.02);

        // Check LOS from (3, 18) across the raised wall at (6, 18) to (9, 18)
        var los = LineOfSight.EvaluateCells(game.World, new GridCoord(3, 18), 0.0, new GridCoord(9, 18), 0.0);
        Assert.Equal(CoverLevel.Blocked, los.Cover);
    }

    [Fact]
    public void RaiseRamp_AllowsUnitToClimbOntoUpperTerrace()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(15, 26);
        game.SnapAllUnitsToSurface();

        // Raise a ramp at (16, 26) rising +X up to Y=2.0
        var res = TerrainActions.Raise(game, "kael", new GridCoord(16, 26), isRamp: true, RampFacing.PosX);
        Assert.True(res.Success, res.Message);

        // Refresh AP and verify Kael can now walk over (16, 26) onto upper terrace (17, 26)
        kael.Ap = 6;
        var reachable = game.ComputeReachableCells(kael);
        Assert.Contains(new GridCoord(16, 26), reachable.Keys);
        Assert.Contains(new GridCoord(17, 26), reachable.Keys);
    }
}
