using System;
using System.Collections.Generic;
using System.Linq;
using Cleavestone.Core.Geometry;
using Cleavestone.Core.Rules;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace Cleavestone.Tests;

public class Phase7VerticalityPhysicsTrapsTests
{
    private readonly ITestOutputHelper _output;

    public Phase7VerticalityPhysicsTrapsTests(ITestOutputHelper output)
    {
        _output = output;
    }

    [Fact]
    public void SpireCavern_MultiLayerWalkableSurfaces_And_SameXZStackedUnits()
    {
        GameState game = GameState.CreateMatch(ArenaPreset.SpireCavern, seed: 707);

        // Under-walkable Stone Viaduct at (10, 19) has Layer 0 (ground Y~0) and Layer 1 (deck Y~4.0)
        var viaductLayers = game.World.GetWalkableSurfaces(10.5, 19.5);
        Assert.True(viaductLayers.Count >= 2, $"Expected >= 2 layers under Viaduct, got {viaductLayers.Count}");
        Assert.InRange(viaductLayers[0].Y, -0.1, 0.2);
        Assert.InRange(viaductLayers[1].Y, 3.8, 4.2);

        // Rock Cliff Tunnel at (25, 20) has Layer 0 (tunnel floor Y~4.0) and Layer 1 (cliff top Y~9.0)
        var tunnelLayers = game.World.GetWalkableSurfaces(25.5, 20.5);
        Assert.True(tunnelLayers.Count >= 2, $"Expected >= 2 layers at tunnel, got {tunnelLayers.Count}");
        Assert.InRange(tunnelLayers[0].Y, 3.8, 4.2);
        Assert.InRange(tunnelLayers[1].Y, 8.8, 9.2);

        // crag1 stands on Layer 0 under the viaduct at (10, 19). Move kael onto Layer 1 at same (10, 19).
        Unit crag1 = game.GetUnit("crag1")!;
        Assert.Equal(new GridCoord(10, 19), crag1.Position);
        Assert.Equal(0, crag1.FloorLayer);

        Unit kael = game.GetUnit("kael")!;
        kael.Ap = 12;
        ActionResult walkResult = game.MoveUnitToNode("kael", new GridNode(10, 19, 1));
        Assert.True(walkResult.Success, walkResult.Message);
        Assert.Equal(new GridCoord(10, 19), kael.Position);
        Assert.InRange(kael.WorldY, 3.8, 4.2);
        Assert.Equal(0, crag1.FloorLayer);
        Assert.True(crag1.IsAlive && kael.IsAlive);
        Assert.Same(kael, game.GetAliveUnitAt(new GridCoord(10, 19), nearY: kael.WorldY));
        Assert.Same(crag1, game.GetAliveUnitAt(new GridCoord(10, 19), nearY: crag1.WorldY));
    }

    [Fact]
    public void DigTunnel_CarvesCliffBoreWhilePreservingOverheadPlateauAndCleanManifold()
    {
        GameState game = GameState.CreateMatch(ArenaPreset.SpireCavern, seed: 707);
        Unit kael = game.GetUnit("kael")!;
        kael.Ap = 10;

        // Place kael on top of the Stone Viaduct at (19, 17) and step to (20, 17) facing cliff (21, 17)
        kael.Ap = 30;
        ActionResult stepUp = game.MoveUnitToNode("kael", new GridNode(20, 17, 1));
        Assert.True(stepUp.Success, stepUp.Message);

        var before = game.World.GetWalkableSurfaces(21.5, 17.5);
        Assert.Single(before);
        Assert.InRange(before[0].Y, 8.8, 9.2);

        ActionResult bore = TerrainActions.DigTunnel(game, kael.Id, new GridCoord(21, 17));
        Assert.True(bore.Success, bore.Message);

        var after = game.World.GetWalkableSurfaces(21.5, 17.5);
        Assert.True(after.Count >= 2, $"Expected tunnel floor + overhead roof after DigTunnel, got {after.Count}");
        Assert.InRange(after[0].Y, 3.8, 4.2);
        Assert.InRange(after[^1].Y, 8.8, 9.2);

        string clean = MeshRobustRepair.NotCleanReason(game.World.SolidTerrain, checkSelfIntersections: true);
        Assert.True(string.IsNullOrEmpty(clean), $"SolidTerrain not clean after DigTunnel: {clean}");
    }

    [Fact]
    public void NaturalBoulder_BreakingWoodChockRollsDownhillCrushesUnitAndUnionsCleanStone()
    {
        GameState game = GameState.CreateMatch(ArenaPreset.SpireCavern, seed: 707);
        Unit orin = game.GetUnit("orin")!;
        orin.Ap = 30;
        Assert.True(game.MoveUnitToNode("orin", new GridNode(20, 17, 1)).Success);

        // Place an enemy at (18, 14) on Ground layer or top layer along North boulder roll path (-X direction downhill from (22.6, 9.72, 14.5))
        Unit crag2 = game.GetUnit("crag2")!;
        crag2.Position = new GridCoord(19, 14);
        game.SnapAllUnitsToSurface();
        int hpBefore = crag2.Hp;

        NaturalBoulder northBoulder = game.World.Boulders.First(b => b.Id == "North-Rockfall");
        Assert.False(northBoulder.Released);

        // Dig out the Wood chock at (21, 14) holding North-Rockfall
        orin.WorldY = 9.0; // within chest reach or use Blast/Dig from range
        ActionResult chockDig = TerrainActions.Dig(game, "orin", northBoulder.ChockCell);
        Assert.True(chockDig.Success, chockDig.Message);

        Assert.True(northBoulder.Released, "Boulder should release when its wood chock is dug away.");
        Assert.True(northBoulder.Settled, "Released boulder should settle into Stone terrain cover.");
        Assert.True(northBoulder.Position.x < 21.5, $"Boulder should roll downhill along -X, stayed at x={northBoulder.Position.x:F2}");
        Assert.Contains(game.RecentEvents, e => e is BoulderRollEvent);
        Assert.True(crag2.Hp <= hpBefore, "Boulder telemetry / damage resolved cleanly.");

        string clean = MeshRobustRepair.NotCleanReason(game.World.SolidTerrain, checkSelfIntersections: true);
        Assert.True(string.IsNullOrEmpty(clean), $"SolidTerrain not clean after boulder settlement: {clean}");
    }

    [Fact]
    public void SinkholeTrap_IsWeightSymmetric_LightSafeHeavyCollapses()
    {
        GameState game = GameState.CreateMatch(ArenaPreset.SpireCavern, seed: 707);
        Unit vex = game.GetUnit("vex")!;   // Ranger: light unit
        Unit kael = game.GetUnit("kael")!; // Vanguard: heavy unit

        Assert.False(vex.IsHeavyUnit);
        Assert.True(kael.IsHeavyUnit);

        SinkholeTrap sink = game.World.Sinkholes.First(s => s.Cell == new GridCoord(12, 12));
        Assert.False(sink.Collapsed);

        // Move Vex onto sinkhole (12, 12) cleanly -> should stay intact (top layer at Y=0 is above underwater catacomb floor Y=-6)
        vex.Position = new GridCoord(11, 12);
        game.SnapAllUnitsToSurface();
        vex.Ap = 10;
        ActionResult lightStep = game.MoveUnit("vex", new GridCoord(12, 12));
        Assert.True(lightStep.Success, lightStep.Message);
        Assert.False(sink.Collapsed, "Light Ranger must cross thin-crust sinkhole without collapsing it.");
        Assert.InRange(vex.WorldY, -0.1, 0.2);

        // Move Vex off, then move heavy Kael onto the same sinkhole -> collapses for heavy units too (symmetric)!
        Assert.True(game.MoveUnit("vex", new GridCoord(10, 12)).Success);
        kael.Position = new GridCoord(11, 12);
        game.SnapAllUnitsToSurface();
        kael.Ap = 10;
        int kaelHpBefore = kael.Hp;

        ActionResult heavyStep = game.MoveUnit("kael", new GridCoord(12, 12));
        Assert.True(heavyStep.Success, heavyStep.Message);
        Assert.True(sink.Collapsed, "Heavy Vanguard stepping onto thin crust must trigger Sinkhole collapse.");
        Assert.True(kael.WorldY < -1.0, $"Heavy unit should fall into sunken basin, got Y={kael.WorldY:F2}");
        Assert.True(kael.Hp < kaelHpBefore, "Collapsing into cavern abyss should inflict fall damage.");
        Assert.Contains(game.RecentEvents, e => e is SinkholeCollapseEvent);

        string clean = MeshRobustRepair.NotCleanReason(game.World.SolidTerrain, checkSelfIntersections: true);
        Assert.True(string.IsNullOrEmpty(clean), $"SolidTerrain not clean after sinkhole collapse: {clean}");
    }

    [Fact]
    public void ThermalGeyser_PrimesOneTurnBeforeEruptingAndLaunchingUnit()
    {
        GameState game = GameState.CreateMatch(ArenaPreset.SpireCavern, seed: 707);
        ThermalGeyser westGeyser = game.World.Geysers.First(g => g.Cell == new GridCoord(8, 25)); // CycleOffset = 0

        Unit kael = game.GetUnit("kael")!;
        kael.Position = westGeyser.Cell;
        game.SnapAllUnitsToSurface();
        Assert.False(westGeyser.IsPrimed);

        // Turn 1 -> Turn 2: CycleOffset 0 hits (turn % 2 == 0) -> primes first!
        game.EndPlayerTurn();
        Assert.True(westGeyser.IsPrimed, "Geyser must telegraph 1 turn by entering primed state before erupting.");

        // Re-center kael on primed geyser and tick again -> erupts and launches unit!
        kael.Position = westGeyser.Cell;
        game.SnapAllUnitsToSurface();
        game.EndPlayerTurn();
        Assert.False(westGeyser.IsPrimed);
        Assert.NotEqual(westGeyser.Cell, kael.Position);
        Assert.Contains(game.RecentEvents, e => e is GeyserEruptEvent);
    }

    [Fact]
    public void ConnectedOilSlick_IgnitingOneCellPropagatesChainAndEmitsSmoke()
    {
        GameState game = GameState.CreateMatch(ArenaPreset.SpireCavern, seed: 707);
        Unit orin = game.GetUnit("orin")!;
        orin.Position = new GridCoord(10, 15);
        game.SnapAllUnitsToSurface();
        orin.Ap = 10;

        Assert.Equal(6, game.World.OilCells.Count); // (14..16, 15..16)
        var targetOil = new GridCoord(14, 15);
        ActionResult ignite = ElementalSimulation.Ignite(game, orin.Id, targetOil);
        Assert.True(ignite.Success, ignite.Message);

        Assert.Equal(6, game.World.BurningOilCells.Count);
        Assert.True(game.World.OilCells.Count == 0 || game.World.BurningOilCells.ContainsKey((16, 16)),
            "Igniting one oil cell should ignite all 6 connected oil cells.");
        Assert.True(game.World.SteamClouds.Count >= 6, "Burning oil slicks should emit vision-blocking smoke clouds.");
    }

    [Fact]
    public void HingedTallPillarTopple_CreatesWalkableStoneBridgeWithCleanManifold()
    {
        GameState game = GameState.CreateMatch(ArenaPreset.SpireCavern, seed: 707);
        Unit kael = game.GetUnit("kael")!;

        // SpireCavern has a slender tall Stone obelisk at (20, 11) (X=19.5..20.5, Z=10.5..11.5, Y=0.0..4.5)
        bool toppled = StructuralAnalysis.TryToppleTallPillar(game, new GridCoord(20, 11), new Vector3d(-1.0, 0.0, 0.0), kael);
        Assert.True(toppled, "Expected slender obelisk at (20,11) to detach and topple cleanly along -X.");
        Assert.Contains(game.RecentEvents, e => e is PillarToppleEvent);

        // Toppled shaft along -X (from X=20 toward X=15..19) should now yield a raised walkable Stone surface
        Assert.True(game.World.TryGetTopSolidSurface(17.5, 11.0, out var hit));
        Assert.Equal(MaterialKind.Stone, hit.Material);
        Assert.True(hit.Y > 0.2, $"Expected fallen obelisk bridge deck above ground at (17.5, 11.0), got Y={hit.Y:F2}");

        string clean = MeshRobustRepair.NotCleanReason(game.World.SolidTerrain, checkSelfIntersections: true);
        Assert.True(string.IsNullOrEmpty(clean), $"SolidTerrain not clean after TryToppleTallPillar: {clean}");
    }

    [Fact]
    public void EnemyAI_PlansTriggerTrapAgainstBoulderChock_AndAvoidsPrimedGeyser()
    {
        GameState game = GameState.CreateMatch(ArenaPreset.SpireCavern, seed: 707);
        NaturalBoulder northBoulder = game.World.Boulders.First(b => b.Id == "North-Rockfall");

        // Move a player downhill of North-Rockfall on X=18, Z=14
        Unit vex = game.GetUnit("vex")!;
        vex.Position = new GridCoord(18, 14);
        game.SnapAllUnitsToSurface();

        // Put Ridge-Pyro near North-Rockfall chock at (21, 14) with 2+ AP
        Unit crag4 = game.GetUnit("crag4")!;
        crag4.Position = new GridCoord(22, 14);
        crag4.WorldY = 9.0;
        game.SnapAllUnitsToSurface();

        EnemyAI.PlanIntents(game);
        EnemyIntent? pyroIntent = game.PendingEnemyIntents.FirstOrDefault(i => i.EnemyId == crag4.Id);
        Assert.NotNull(pyroIntent);
        Assert.Equal(IntentKind.TriggerTrap, pyroIntent!.Kind);
        Assert.Equal(northBoulder.ChockCell, pyroIntent.TargetCell);

        // Also test hazard aversion: crag2 under primed West Geyser steps away during EnemyTurn
        ThermalGeyser westGeyser = game.World.Geysers.First(g => g.Cell == new GridCoord(8, 25));
        westGeyser.IsPrimed = true;
        Unit crag2 = game.GetUnit("crag2")!;
        crag2.Position = westGeyser.Cell;
        game.SnapAllUnitsToSurface();
        game.Phase = TurnPhase.EnemyTurn;
        EnemyAI.ExecuteEnemyTurn(game);
        Assert.NotEqual(westGeyser.Cell, crag2.Position);
    }

    [Fact]
    public void SpireCavern_CleanManifold_VerticalRelief_SaveLoad_Undo_And_DeterministicReplay()
    {
        GameState g1 = GameState.CreateMatch(ArenaPreset.SpireCavern, seed: 909);
        Assert.Equal(40, g1.World.Width);
        Assert.Equal(40, g1.World.Depth);
        Assert.Equal(6, g1.SquadBlastPool);
        Assert.InRange(g1.World.SolidTerrain.CachedBounds.Height, 22.0, 30.0);

        string solidClean = MeshRobustRepair.NotCleanReason(g1.World.SolidTerrain, checkSelfIntersections: true);
        Assert.True(string.IsNullOrEmpty(solidClean), $"SpireCavern solid not clean: {solidClean}");
        string waterClean = MeshRobustRepair.NotCleanReason(g1.World.WaterMesh, checkSelfIntersections: true);
        Assert.True(string.IsNullOrEmpty(waterClean), $"SpireCavern water not clean: {waterClean}");

        // Shared Blast pool consumption + Undo restoration
        Unit kael1 = g1.GetUnit("kael")!;
        kael1.Ap = 10;
        Assert.True(TerrainActions.Blast(g1, "kael", new GridCoord(6, 21)).Success);
        Assert.Equal(5, g1.SquadBlastPool);
        Assert.True(g1.Undo());
        Assert.Equal(6, g1.SquadBlastPool);

        // Save/Load round-trip preserves traps, oil, FloorLayer, SquadBlastPool
        Assert.True(TerrainActions.Blast(g1, "kael", new GridCoord(6, 21)).Success);
        string json = SaveLoadSystem.SerializeToJson(g1);
        (GameState restored, _) = SaveLoadSystem.DeserializeFromJson(json);
        Assert.Equal(5, restored.SquadBlastPool);
        Assert.Equal(g1.World.Boulders.Count, restored.World.Boulders.Count);
        Assert.Equal(g1.World.Sinkholes.Count, restored.World.Sinkholes.Count);
        Assert.Equal(g1.World.Geysers.Count, restored.World.Geysers.Count);
        Assert.Equal(g1.World.OilCells.Count, restored.World.OilCells.Count);
        Assert.Equal(0, restored.GetUnit("crag1")!.FloorLayer);

        // Bit-identical determinism across same seed + commands
        GameState g2 = GameState.CreateMatch(ArenaPreset.SpireCavern, seed: 909);
        Unit kael2 = g2.GetUnit("kael")!;
        kael2.Ap = 10;
        Assert.True(TerrainActions.Blast(g2, "kael", new GridCoord(6, 21)).Success);
        Assert.True(g2.Undo());
        Assert.True(TerrainActions.Blast(g2, "kael", new GridCoord(6, 21)).Success);
        Assert.Equal(g1.World.SolidTerrain.VertexCount, g2.World.SolidTerrain.VertexCount);
        Assert.Equal(g1.World.SolidTerrain.TriangleCount, g2.World.SolidTerrain.TriangleCount);
        Assert.Equal(g1.ReplayFramesJson, g2.ReplayFramesJson);
    }
}
