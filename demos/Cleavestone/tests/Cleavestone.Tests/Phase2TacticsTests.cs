using System;
using Cleavestone.Core.Geometry;
using Cleavestone.Core.Rules;
using gs;
using Xunit;

namespace Cleavestone.Tests;

public class Phase2TacticsTests
{
    [Fact]
    public void VolumeConservingFlood_LowersPondLevel_AndDrainCellEmptiesBasin()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(3, 16);
        game.SnapAllUnitsToSurface();
        kael.Ap = 30;

        double initialVol = TerrainMeshOps.ComputeSignedVolume(game.World.Meshes[MaterialKind.Water]);
        double initialLevel = game.World.WaterLevel;

        // Dig dike -> water floods trench while conserving volume (~67.2 m^3), so level drops below -0.15m
        Assert.True(TerrainActions.Dig(game, "kael", new GridCoord(7, 15)).Success);
        Assert.True(TerrainActions.Dig(game, "kael", new GridCoord(7, 16)).Success);

        Assert.True(game.World.WaterLevel < initialLevel - 0.05, "WaterLevel should drop to conserve volume");
        double floodedVol = TerrainMeshOps.ComputeSignedVolume(game.World.Meshes[MaterialKind.Water]);
        Assert.InRange(floodedVol, initialVol - 0.5, initialVol + 0.5);

        // Dig drain cell (3, 16) twice down below -1.45m -> triggers basin drain!
        Assert.True(TerrainActions.Dig(game, "kael", new GridCoord(3, 16)).Success);
        Assert.True(TerrainActions.Dig(game, "kael", new GridCoord(3, 16)).Success);

        double drainedVol = TerrainMeshOps.ComputeSignedVolume(game.World.Meshes[MaterialKind.Water]);
        Assert.True(drainedVol < 15.0, $"Expected basin to drain below 15 m^3, got {drainedVol}");
        Assert.True(game.World.WaterLevel < -0.95);
    }

    [Fact]
    public void SteamClouds_SpawnFromWaterAndFire_BlockLineOfSight_AndExpire()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(7, 11);
        game.SnapAllUnitsToSurface();
        kael.Ap = 10;

        // Open sightline from (7, 10) across pond (10, 10) to (13, 10)
        var losClear = LineOfSight.EvaluateCells(game.World, new GridCoord(7, 10), 0.0, new GridCoord(13, 10), 0.0);
        Assert.Equal(CoverLevel.None, losClear.Cover);

        // Ignite submerged water at (10, 10) -> spawns 2-turn Steam cloud
        var res = ElementalSimulation.Ignite(game, "kael", new GridCoord(10, 10));
        Assert.True(res.Success, res.Message);
        Assert.Contains((10, 10), game.World.SteamClouds.Keys);

        var losSmoke = LineOfSight.EvaluateCells(game.World, new GridCoord(7, 10), 0.0, new GridCoord(13, 10), 0.0);
        Assert.True(losSmoke.BlockedRays > 0, "Steam cloud should block LOS rays");

        // End 2 turns -> Steam expires
        game.EndPlayerTurn();
        Assert.Contains((10, 10), game.World.SteamClouds.Keys);
        game.EndPlayerTurn();
        Assert.DoesNotContain((10, 10), game.World.SteamClouds.Keys);
    }

    [Fact]
    public void Push_SlamsIntoWalls_DropsOffLedges_AndPlungesIntoDeepWater()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        var crag3 = game.GetUnit("crag3")!;

        // 1. Push into stone wall at (17, 17) -> slam damage
        kael.Position = new GridCoord(15, 17);
        crag3.Position = new GridCoord(16, 17);
        game.SnapAllUnitsToSurface();
        kael.Ap = 10;
        int hpBefore = crag3.Hp;
        Assert.True(TerrainActions.Push(game, "kael", new GridCoord(16, 17)).Success);
        Assert.True(crag3.Hp <= hpBefore - 2, "Pushing into 2m terrace/wall should deal slam damage");

        // 2. Push off bridge into deep pond water -> fall + plunge damage + wet + stunned
        var mira = game.GetUnit("mira")!;
        var crag2 = game.GetUnit("crag2")!;
        mira.Position = new GridCoord(10, 12);
        crag2.Position = new GridCoord(10, 11);
        // Put crag2 on bridge edge (10, 12) and mira at (10, 13) -> push north (-Z) off bridge into pond!
        mira.Position = new GridCoord(10, 13);
        crag2.Position = new GridCoord(10, 12);
        game.SnapAllUnitsToSurface();
        mira.Ap = 10;
        int crag2Hp = crag2.Hp;

        Assert.True(TerrainActions.Push(game, "mira", new GridCoord(10, 12)).Success);
        Assert.True(crag2.Hp <= crag2Hp - 6, $"Expected fall + water plunge dmg, hp went {crag2Hp} -> {crag2.Hp}");
        Assert.True(crag2.IsWet);
        Assert.True(crag2.IsStunned);
    }

    [Fact]
    public void CantileverCollapse_SingleCutOnBridge_DropsOverhangingSpan()
    {
        var game = GameState.CreateDefaultMatch();
        var mira = game.GetUnit("mira")!;
        mira.Position = new GridCoord(7, 13);
        game.SnapAllUnitsToSurface();
        mira.Ap = 6;

        // Only ONE cut at X=9 leaves [9.56..17.5] (7.94m span) cantilevered solely off X=17.5 -> should drop immediately!
        var cut = TerrainActions.Cut(game, "mira", new GridCoord(9, 13), CutOrientation.NorthSouth);
        Assert.True(cut.Success, cut.Message);

        Assert.True(game.World.TryGetTopSolidSurface(13.0, 13.0, out var hit));
        Assert.True(hit.Y < 0.0, $"Expected cantilevered bridge span to collapse into pond after 1 cut, got Y={hit.Y}");
        Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(game.World.Meshes[MaterialKind.Wood], true)));
    }

    [Fact]
    public void Shock_WaterChainRespectsMaxHopCap()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(3, 16);
        game.SnapAllUnitsToSurface();
        kael.Ap = 15;

        // Flood trench
        Assert.True(TerrainActions.Dig(game, "kael", new GridCoord(7, 15)).Success);
        Assert.True(TerrainActions.Dig(game, "kael", new GridCoord(7, 16)).Success);

        // Place crag3 at far end of pond (15, 9) (> 7 hops from (4, 16)) and crag2 nearby at (6, 16) (2 hops)
        var crag2 = game.GetUnit("crag2")!;
        var crag3 = game.GetUnit("crag3")!;
        crag2.Position = new GridCoord(6, 16);
        crag3.Position = new GridCoord(15, 9);
        crag3.WorldY = -1.2;
        crag2.IsWet = true;
        crag3.IsWet = true;
        game.SnapAllUnitsToSurface();

        Assert.True(ElementalSimulation.Shock(game, "kael", new GridCoord(4, 16)).Success);
        Assert.True(crag2.IsStunned, "Nearby wet enemy within 7 water hops should be stunned");
        Assert.False(crag3.IsStunned, "Distant enemy beyond 7 water hops should not be stunned");
    }
}
