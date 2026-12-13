using System;
using System.Linq;
using Cleavestone.Core.Geometry;
using Cleavestone.Core.Rules;
using gs;
using Xunit;

namespace Cleavestone.Tests;

public class ArchetypesAndMissionsTests
{
    [Fact]
    public void PlanIntents_TelegraphsAttack_AndRaisingWallCountersShot()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(6, 22);
        game.SnapAllUnitsToSurface();

        // Re-plan intents with Kael exposed in front of Crag-3 (9, 22)
        EnemyAI.PlanIntents(game);
        var crag3Intent = game.PendingEnemyIntents.First(i => i.EnemyId == "crag3");
        Assert.Equal(IntentKind.Shoot, crag3Intent.Kind);
        Assert.Equal("kael", crag3Intent.TargetUnitId);

        // Player counters by raising a 2m Earth wall at (7, 22) between Kael and Crag-3
        int hpBefore = kael.Hp;
        Assert.True(TerrainActions.Raise(game, "kael", new GridCoord(7, 22), isRamp: false, RampFacing.PosX).Success);

        game.EndPlayerTurn(EnemyAI.ExecuteEnemyTurn);
        Assert.Equal(hpBefore, kael.Hp);
        Assert.Contains(game.CombatLog, l => l.Contains("countered"));
    }

    [Fact]
    public void Shieldbearer_ReducesRangedDamage_WhileShockBypassesArmor()
    {
        var game = GameState.CreateDefaultMatch();
        var crag1 = game.GetUnit("crag1")!; // Shieldbearer
        Assert.Equal(UnitArchetype.Shieldbearer, crag1.Archetype);

        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(19, 10);
        game.SnapAllUnitsToSurface();

        // Open ranged shot deals 4 - 1 (Shieldbearer) = 3 dmg
        int hp0 = crag1.Hp;
        Assert.True(game.Attack("kael", "crag1").Success);
        Assert.Equal(hp0 - 3, crag1.Hp);

        // Shock bypasses Shieldbearer armor and deals full 3 dmg
        int hp1 = crag1.Hp;
        Assert.True(ElementalSimulation.Shock(game, "kael", crag1.Position).Success);
        Assert.Equal(hp1 - ElementalSimulation.ShockDamage, crag1.Hp);
    }

    [Fact]
    public void Pyromancer_TelegraphsAndIgnitesWoodUnderPlayer()
    {
        var game = GameState.CreateDefaultMatch();
        var crag4 = game.GetUnit("crag4")!; // Pyromancer
        Assert.Equal(UnitArchetype.Pyromancer, crag4.Archetype);

        var mira = game.GetUnit("mira")!;
        mira.Position = new GridCoord(10, 13); // standing on wooden bridge
        crag4.Position = new GridCoord(15, 13);
        game.SnapAllUnitsToSurface();

        EnemyAI.PlanIntents(game);
        var intent = game.PendingEnemyIntents.First(i => i.EnemyId == "crag4");
        Assert.Equal(IntentKind.Ignite, intent.Kind);

        game.EndPlayerTurn(EnemyAI.ExecuteEnemyTurn);
        Assert.True(mira.IsOnFire || mira.Hp < mira.MaxHp);
    }

    [Fact]
    public void EnemySapper_DetectsThinDike_AndFloodsBasin()
    {
        var game = GameState.CreateDefaultMatch();
        var crag3 = game.GetUnit("crag3")!; // EnemySapper
        Assert.Equal(UnitArchetype.EnemySapper, crag3.Archetype);

        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(5, 16); // standing inside dry trench!
        crag3.Position = new GridCoord(7, 18); // within 5m of dike (7, 16)
        game.SnapAllUnitsToSurface();

        EnemyAI.PlanIntents(game);
        var intent = game.PendingEnemyIntents.First(i => i.EnemyId == "crag3");
        Assert.Equal(IntentKind.DigDike, intent.Kind);

        game.EndPlayerTurn(EnemyAI.ExecuteEnemyTurn);
        Assert.True(game.World.TryGetWaterSurface(5.5, 16.5, out _), "EnemySapper should breach the dike and flood the trench");
        Assert.True(kael.IsWet);
    }

    [Fact]
    public void AllArenaPresets_BuildCleanManifoldMeshes_AndBeaconObjectiveWinsQuarry()
    {
        foreach (ArenaPreset preset in Enum.GetValues<ArenaPreset>())
        {
            var game = GameState.CreateMatch(preset, seed: 101);
            Assert.True(game.World.SolidTerrain.TriangleCount > 0);
            Assert.True(game.World.SolidTerrain.HasTriangleGroups);
            string solidReason = MeshRobustRepair.NotCleanReason(game.World.SolidTerrain, checkSelfIntersections: true);
            Assert.True(string.IsNullOrEmpty(solidReason), $"{preset} SolidTerrain unclean: {solidReason}");
            if (game.World.WaterMesh.TriangleCount > 0)
            {
                string waterReason = MeshRobustRepair.NotCleanReason(game.World.WaterMesh, checkSelfIntersections: true);
                Assert.True(string.IsNullOrEmpty(waterReason), $"{preset} WaterMesh unclean: {waterReason}");
            }
        }

        // Test DestroyStoneBeacons win condition on FloodedQuarry
        var quarry = GameState.CreateMatch(ArenaPreset.FloodedQuarry, seed: 42);
        Assert.Equal(2, quarry.CountRemainingBeacons());

        var kael = quarry.GetUnit("kael")!;
        kael.Position = new GridCoord(13, 9);
        quarry.SnapAllUnitsToSurface();
        kael.Ap = 10;
        Assert.True(TerrainActions.Blast(quarry, "kael", new GridCoord(15, 9)).Success);
        Assert.Equal(1, quarry.CountRemainingBeacons());

        kael.Position = new GridCoord(13, 20);
        quarry.SnapAllUnitsToSurface();
        kael.Ap = 10;
        Assert.True(TerrainActions.Blast(quarry, "kael", new GridCoord(15, 20)).Success);
        Assert.Equal(0, quarry.CountRemainingBeacons());
        Assert.Equal(TurnPhase.Victory, quarry.Phase);
    }
}
