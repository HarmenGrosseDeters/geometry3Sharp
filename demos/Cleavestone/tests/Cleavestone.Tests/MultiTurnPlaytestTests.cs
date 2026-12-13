using System;
using System.Linq;
using Cleavestone.Core.Geometry;
using Cleavestone.Core.Rules;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace Cleavestone.Tests;

public class MultiTurnPlaytestTests
{
    private readonly ITestOutputHelper _output;

    public MultiTurnPlaytestTests(ITestOutputHelper output)
    {
        _output = output;
    }

    [Fact]
    public void FullMultiTurnPlaytest_MeasuresAllBooleanOperations_AndVerifiesCleanMeshes()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        var mira = game.GetUnit("mira")!;

        // Turn 1 (within 6 AP budget per unit): Move to cover, dig dike, raise cover wall, freeze pond
        var r1 = game.MoveUnit("kael", new GridCoord(5, 18));
        Assert.True(r1.Success, r1.Message);
        var r2 = TerrainActions.Dig(game, "kael", new GridCoord(7, 15));
        Assert.True(r2.Success, r2.Message);
        var r2b = TerrainActions.Raise(game, "kael", new GridCoord(6, 19), isRamp: false, RampFacing.PosX);
        Assert.True(r2b.Success, r2b.Message);

        var r3 = game.MoveUnit("mira", new GridCoord(6, 13));
        Assert.True(r3.Success, r3.Message);
        var r4 = ElementalSimulation.Freeze(game, "mira", new GridCoord(10, 11));
        Assert.True(r4.Success, r4.Message);
        game.EndPlayerTurn(EnemyAI.ExecuteEnemyTurn);

        // Turn 2: Finish dike -> floods trench -> Shock flooded water; Mira cuts bridge to trigger cantilever collapse
        var r5 = TerrainActions.Dig(game, "kael", new GridCoord(7, 16));
        Assert.True(r5.Success, r5.Message);
        var r6 = ElementalSimulation.Shock(game, "kael", new GridCoord(8, 15));
        Assert.True(r6.Success, r6.Message);

        var r7 = TerrainActions.Cut(game, "mira", new GridCoord(9, 13), CutOrientation.NorthSouth);
        Assert.True(r7.Success, r7.Message);
        var r8 = game.MoveUnit("mira", new GridCoord(4, 12));
        Assert.True(r8.Success, r8.Message);
        game.EndPlayerTurn(EnemyAI.ExecuteEnemyTurn);

        // Turn 3: Raise wall (2 AP) + Blast stone wall (4 AP) + Ignite crate (2 AP)
        var r9 = TerrainActions.Raise(game, "kael", new GridCoord(6, 18), isRamp: false, RampFacing.PosX);
        Assert.True(r9.Success, r9.Message);
        kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(15, 17);
        game.SnapAllUnitsToSurface();
        var r10 = TerrainActions.Blast(game, "kael", new GridCoord(17, 17));
        Assert.True(r10.Success, r10.Message);

        var r11 = game.MoveUnit("mira", new GridCoord(4, 11));
        Assert.True(r11.Success, r11.Message);
        var r12 = ElementalSimulation.Ignite(game, "mira", new GridCoord(4, 10));
        Assert.True(r12.Success, r12.Message);
        game.EndPlayerTurn(EnemyAI.ExecuteEnemyTurn);

        // Verify SolidTerrain and WaterMesh remain closed, manifold, and self-intersection-free
        string solidReason = MeshRobustRepair.NotCleanReason(game.World.SolidTerrain, checkSelfIntersections: true);
        Assert.True(string.IsNullOrEmpty(solidReason), $"SolidTerrain unclean after multi-turn playtest: {solidReason}");
        if (game.World.WaterMesh.TriangleCount > 0)
        {
            string waterReason = MeshRobustRepair.NotCleanReason(game.World.WaterMesh, checkSelfIntersections: true);
            Assert.True(string.IsNullOrEmpty(waterReason), $"WaterMesh unclean after multi-turn playtest: {waterReason}");
        }

        // Report exact boolean timing telemetry
        var log = game.World.Log;
        var postInit = log.Records.Where(r => !r.OperationType.StartsWith("ArenaInit", StringComparison.Ordinal)).ToList();
        _output.WriteLine($"Total boolean ops (init + 3 turns): {log.Records.Count} (gameplay ops: {postInit.Count})");
        _output.WriteLine($"Gameplay mean: {postInit.Average(r => r.ElapsedMs):F2} ms | max: {postInit.Max(r => r.ElapsedMs):F2} ms");
        foreach (var r in log.Records)
        {
            _output.WriteLine($"  {r.OperationType,-24} {r.Material,-8} A={r.InputATris,4} B={r.InputBTris,4} Out={r.OutputTris,4} {r.ElapsedMs,6:F2} ms Status={r.Status} Clean={r.RoundingClean} Repair={r.UsedRobustRepair}");
        }
        _output.WriteLine($"Library issues logged (>500ms or unclean/repair): {log.Issues.Count}");
        foreach (var iss in log.Issues)
        {
            _output.WriteLine($"  ISSUE: {iss.OperationType} ({iss.Material}) A={iss.InputATris} B={iss.InputBTris} {iss.ElapsedMs:F2} ms: {iss.Description}");
        }
    }
}
