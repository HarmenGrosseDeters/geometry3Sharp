using System;
using System.Collections.Generic;
using System.Linq;
using Cleavestone.Core.Geometry;
using Cleavestone.Core.Rules;
using gs;
using Xunit;

namespace Cleavestone.Tests;

public class PlaytestAuditTests
{
    private static HashSet<GridCoord> FloodFillWalkable(GameState state, GridCoord start)
    {
        var visited = new HashSet<GridCoord> { start };
        var queue = new Queue<GridCoord>();
        queue.Enqueue(start);

        while (queue.Count > 0)
        {
            var cur = queue.Dequeue();
            var ci = state.GetCellInfo(cur);
            foreach (var nbr in cur.Neighbors4())
            {
                if (visited.Contains(nbr)) continue;
                var ni = state.GetCellInfo(nbr);
                if (!ni.Exists || !ni.Walkable) continue;
                if (Math.Abs(ni.Y - ci.Y) > GameState.MaxStepHeight) continue;
                visited.Add(nbr);
                queue.Enqueue(nbr);
            }
        }

        return visited;
    }

    [Fact]
    public void AllCampaignArenas_HaveWalkableConnectedPathsAcrossBridgesAndRamps()
    {
        // 1. Timber Gorge
        var timber = GameState.CreateMatch(ArenaPreset.TimberGorge, 42);
        var tReach = FloodFillWalkable(timber, timber.GetUnit("kael")!.Position);
        Assert.Contains(tReach, c => ProceduralArenaBuilder.IsExitCell(c.X, c.Z, ArenaPreset.TimberGorge));
        Assert.Equal(4, timber.AliveEnemies.Count(e => tReach.Contains(e.Position) || e.Position.Neighbors4().Any(n => tReach.Contains(n))));

        // 2. Flooded Quarry: both interior ramps walkable and all 4 enemies reachable
        var quarry = GameState.CreateMatch(ArenaPreset.FloodedQuarry, 52);
        Assert.True(quarry.GetCellInfo(new GridCoord(12, 14)).Walkable);
        Assert.True(quarry.GetCellInfo(new GridCoord(17, 14)).Walkable);
        var qReach = FloodFillWalkable(quarry, quarry.GetUnit("kael")!.Position);
        Assert.Equal(4, quarry.AliveEnemies.Count(e => qReach.Contains(e.Position) || e.Position.Neighbors4().Any(n => qReach.Contains(n))));

        // 3. Frozen Causeway: all 4 enemies reachable and Crag-3 not trapped
        var causeway = GameState.CreateMatch(ArenaPreset.FrozenCauseway, 62);
        var crag3 = causeway.GetUnit("crag3")!;
        Assert.True(causeway.ComputeReachableCells(crag3).Count >= 10, "Crag-3 should not be stranded on a tiny roof");
        var cReach = FloodFillWalkable(causeway, causeway.GetUnit("kael")!.Position);
        Assert.Contains(cReach, c => ProceduralArenaBuilder.IsExitCell(c.X, c.Z, ArenaPreset.FrozenCauseway));
        Assert.Equal(4, causeway.AliveEnemies.Count(e => cReach.Contains(e.Position) || e.Position.Neighbors4().Any(n => cReach.Contains(n))));

        // 4. Sunken Spire: crosses both bridges onto east ridge + exposed wooden buttresses clickable
        var spire = GameState.CreateMatch(ArenaPreset.SunkenSpire, 72);
        var sReach = FloodFillWalkable(spire, spire.GetUnit("kael")!.Position);
        Assert.Contains(new GridCoord(19, 15), sReach);
        Assert.Contains(new GridCoord(23, 15), sReach);
        Assert.True(spire.AliveEnemies.Count(e => sReach.Contains(e.Position) || e.Position.Neighbors4().Any(n => sReach.Contains(n))) >= 2);
        foreach (var buttress in new[] { new GridCoord(12, 12), new GridCoord(17, 12), new GridCoord(12, 17), new GridCoord(17, 17) })
        {
            Assert.True(spire.World.TryGetTopSolidSurface(buttress.X + 0.5, buttress.Z + 0.5, out var bHit));
            Assert.Equal(MaterialKind.Wood, bHit.Material);
        }
    }

    [Fact]
    public void SkirmishArenas_BridgesCrossableAndZeroMeshCleanlinessIssues()
    {
        var configs = new[]
        {
            new SkirmishConfig(100, 0.25, 1, 1, 4, MissionObjective.EliminateOrExtract),
            new SkirmishConfig(200, 0.50, 2, 3, 6, MissionObjective.DestroyStoneBeacons),
            SkirmishConfig.CreateDailySeed(new DateOnly(2026, 12, 13))
        };

        foreach (var cfg in configs)
        {
            var g = GameState.CreateSkirmish(cfg);
            var reached = FloodFillWalkable(g, g.GetUnit("kael")!.Position);
            Assert.Contains(reached, c => ProceduralArenaBuilder.IsExitCell(c.X, c.Z, ArenaPreset.CustomSkirmish));
            Assert.Equal(g.AliveEnemies.Count(),
                g.AliveEnemies.Count(e => reached.Contains(e.Position) || e.Position.Neighbors4().Any(n => reached.Contains(n))));
            Assert.DoesNotContain(g.World.Log.Issues, i => i.Material == MaterialKind.Wood);

            string solidClean = MeshRobustRepair.NotCleanReason(g.World.SolidTerrain, checkSelfIntersections: true);
            Assert.True(string.IsNullOrEmpty(solidClean), $"Skirmish {cfg.Seed} SolidTerrain unclean: {solidClean}");
            if (g.World.WaterMesh.TriangleCount > 0)
            {
                string waterClean = MeshRobustRepair.NotCleanReason(g.World.WaterMesh, checkSelfIntersections: true);
                Assert.True(string.IsNullOrEmpty(waterClean), $"Skirmish {cfg.Seed} WaterMesh unclean: {waterClean}");
            }
        }
    }

    [Fact]
    public void EnemyAI_FiresAtMostOncePerTurn_AndCombatPacingSurvivesEarlyTurns()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        var mira = game.GetUnit("mira")!;
        Assert.True(game.MoveUnit("kael", new GridCoord(6, 18)).Success);
        Assert.True(game.MoveUnit("mira", new GridCoord(6, 13)).Success);

        for (int turn = 0; turn < 3; turn++)
        {
            game.DrainEvents();
            game.EndPlayerTurn(EnemyAI.ExecuteEnemyTurn);
            var events = game.DrainEvents();

            var attacksByEnemy = events.OfType<AttackEvent>().GroupBy(a => a.AttackerId);
            foreach (var grp in attacksByEnemy)
            {
                Assert.True(grp.Count() <= 1, $"Enemy {grp.Key} attacked {grp.Count()} times in one turn!");
            }

            Assert.True(kael.IsAlive && mira.IsAlive, $"Player defeated too quickly on turn {turn + 1}");
        }
    }

    [Fact]
    public void BridgeOverDeepWater_ReportsZeroWaterDepthAndDoesNotWetUnits()
    {
        var spire = GameState.CreateMatch(ArenaPreset.SunkenSpire, 303);
        var bridgeCell = new GridCoord(10, 15);
        var cellInfo = spire.GetCellInfo(bridgeCell);

        Assert.True(cellInfo.Exists);
        Assert.Equal(MaterialKind.Wood, cellInfo.Material);
        Assert.Equal(0.0, cellInfo.WaterDepth, 6);
        Assert.True(cellInfo.Walkable);

        var mira = spire.GetUnit("mira")!;
        mira.Position = bridgeCell;
        mira.IsWet = false;
        spire.SnapAllUnitsToSurface();
        Assert.False(mira.IsWet);
    }
}
