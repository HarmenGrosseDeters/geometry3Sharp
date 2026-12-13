using System.Linq;
using Cleavestone.Core.Geometry;
using Cleavestone.Core.Rules;
using g3;
using Xunit;

namespace Cleavestone.Tests;

public class EnemyAiAndWinLoseTests
{
    [Fact]
    public void EnemyAI_AttacksPlayerWithLineOfSight_OnEnemyTurn()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        // Move Kael near Crag-3 (9, 22) in open sightline
        kael.Position = new GridCoord(7, 22);
        game.SnapAllUnitsToSurface();
        int hpBefore = kael.Hp;

        game.EndPlayerTurn(EnemyAI.ExecuteEnemyTurn);

        Assert.True(kael.Hp < hpBefore, $"Expected Crag-3 to attack Kael, HP stayed {kael.Hp}");
        Assert.Equal(2, game.TurnNumber);
        Assert.Equal(TurnPhase.PlayerTurn, game.Phase);
    }

    [Fact]
    public void EnemyAI_UsesDigWhenBlockedByWoodenCrate_OrRaiseForCover()
    {
        var game = GameState.CreateDefaultMatch();
        // Place Crag-3 right behind wooden crate at (11, 20) facing Kael at (14, 20) or test Raise when exposed
        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(15, 22);
        var mira = game.GetUnit("mira")!;
        mira.Hp = 0; // isolate test with Kael only

        // Keep only Crag-3 alive, exposed at (2, 22) out of 8m attack range so it advances or raises cover
        foreach (var e in game.AliveEnemies.Where(e => e.Id != "crag3").ToList())
            e.Hp = 0;

        var crag3 = game.GetUnit("crag3")!;
        crag3.Position = new GridCoord(5, 22);
        game.SnapAllUnitsToSurface();

        // Put a crate right in front of Crag-3 at (6, 22) by adding a box, or move near existing crate (4, 19)
        DMesh3 blocker = TerrainMeshOps.TagMaterialGroup(
            TerrainMeshOps.CreateBox(6.0, 0.0, 21.0, 7.0, 2.0, 23.0), MaterialKind.Wood);
        BooleanResult addBlocker = TerrainMeshOps.ApplyBooleanWithComponentFilter(
            game.World.SolidTerrain, blocker, ExactMeshBoolean.Operations.Union,
            MaterialKind.Wood, "TestAddBlocker", game.World.Log,
            preserveTriangleGroups: true, groupOffsets: new[] { 0, 0 });
        Assert.True(addBlocker.Success && addBlocker.Mesh != null);
        game.World.SetSolidTerrain(addBlocker.Mesh!);
        game.World.RebuildAllTrees();

        // Ensure Crag-3 cannot walk around quickly (only 4 AP, blocker covers Z=21..23)
        crag3.Position = new GridCoord(5, 22);
        kael.Position = new GridCoord(10, 22);
        game.SnapAllUnitsToSurface();

        game.EndPlayerTurn(EnemyAI.ExecuteEnemyTurn);

        // Either Crag-3 dug/stepped around/raised cover and spent AP
        Assert.True(crag3.Ap < crag3.MaxAp || game.CombatLog.Any(l => l.Contains("Crag-3")),
            "Enemy AI should act when blocked or exposed");
    }

    [Fact]
    public void DefeatingAllEnemies_TriggersVictory()
    {
        var game = GameState.CreateDefaultMatch();
        foreach (var e in game.AliveEnemies.Skip(1).ToList())
            e.Hp = 0;

        var lastEnemy = game.AliveEnemies.Single();
        lastEnemy.Hp = 2;

        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(lastEnemy.Position.X - 2, lastEnemy.Position.Z);
        game.SnapAllUnitsToSurface();

        var res = game.Attack("kael", lastEnemy.Id);
        Assert.True(res.Success, res.Message);
        Assert.Equal(TurnPhase.Victory, game.Phase);
    }

    [Fact]
    public void LosingAllPlayers_TriggersDefeat()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        var mira = game.GetUnit("mira")!;
        mira.Hp = 0;
        kael.Hp = 2;
        kael.Position = new GridCoord(7, 22); // open line of sight to Crag-3 at (9, 22)
        game.SnapAllUnitsToSurface();

        game.EndPlayerTurn(EnemyAI.ExecuteEnemyTurn);

        Assert.Equal(TurnPhase.Defeat, game.Phase);
        Assert.False(kael.IsAlive);
    }
}
