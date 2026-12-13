using System.Collections.Generic;
using Cleavestone.Core.Geometry;
using Cleavestone.Core.Rules;
using Xunit;

namespace Cleavestone.Tests;

public class UndoAndDeterminismTests
{
    [Fact]
    public void Undo_WithinTurn_RestoresTerrainVolumeWaterAndUnitAp()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(3, 16);
        game.SnapAllUnitsToSurface();
        game.ClearUndoStack();

        double solidBefore = game.World.ComputeSolidVolume();
        double waterBefore = TerrainMeshOps.ComputeSignedVolume(game.World.WaterMesh);
        double waterLevelBefore = game.World.WaterLevel;

        Assert.True(TerrainActions.Dig(game, "kael", new GridCoord(7, 15)).Success);
        Assert.True(TerrainActions.Dig(game, "kael", new GridCoord(7, 16)).Success);
        Assert.Equal(2, game.UndoCount);
        Assert.True(game.World.TryGetWaterSurface(5.5, 16.5, out _));
        Assert.True(game.World.WaterLevel < waterLevelBefore - 0.05);

        Assert.True(game.Undo());
        Assert.True(game.Undo());
        Assert.Equal(0, game.UndoCount);
        Assert.Equal(kael.MaxAp, game.GetUnit("kael")!.Ap);
        Assert.False(game.World.TryGetWaterSurface(5.5, 16.5, out _));
        Assert.InRange(game.World.WaterLevel, waterLevelBefore - 1e-6, waterLevelBefore + 1e-6);

        double solidRestored = game.World.ComputeSolidVolume();
        double waterRestored = TerrainMeshOps.ComputeSignedVolume(game.World.WaterMesh);
        Assert.InRange(solidRestored, solidBefore - 1e-6, solidBefore + 1e-6);
        Assert.InRange(waterRestored, waterBefore - 1e-6, waterBefore + 1e-6);
    }

    [Fact]
    public void EndTurn_ClearsUndoStack_PreventingPreviousTurnUndo()
    {
        var game = GameState.CreateDefaultMatch();
        Assert.True(game.MoveUnit("kael", new GridCoord(4, 18)).Success);
        Assert.Equal(1, game.UndoCount);

        game.EndPlayerTurn(EnemyAI.ExecuteEnemyTurn);
        Assert.Equal(0, game.UndoCount);
        Assert.False(game.Undo());
    }

    [Fact]
    public void ScriptedTerrainSequence_IsDeterministicAcrossRuns()
    {
        var volumes = new List<(double Solid, int EarthTris, int WoodTris, int StoneTris, double Water, int TotalSolidTris)>();

        for (int run = 0; run < 2; run++)
        {
            var game = GameState.CreateDefaultMatch();
            var kael = game.GetUnit("kael")!;
            var mira = game.GetUnit("mira")!;
            kael.Position = new GridCoord(6, 17);
            mira.Position = new GridCoord(7, 12);
            game.SnapAllUnitsToSurface();
            kael.Ap = 20;
            mira.Ap = 20;

            TerrainActions.Dig(game, "kael", new GridCoord(7, 15));
            TerrainActions.Dig(game, "kael", new GridCoord(7, 16));
            TerrainActions.Raise(game, "kael", new GridCoord(8, 19), isRamp: true, RampFacing.PosX);
            TerrainActions.Blast(game, "kael", new GridCoord(10, 17));
            TerrainActions.Cut(game, "mira", new GridCoord(9, 13), CutOrientation.NorthSouth);
            ElementalSimulation.Freeze(game, "mira", new GridCoord(11, 10));
            ElementalSimulation.Ignite(game, "mira", new GridCoord(4, 10));
            game.EndPlayerTurn(EnemyAI.ExecuteEnemyTurn);

            volumes.Add((
                game.World.ComputeSolidVolume(),
                game.World.CountMaterialTriangles(MaterialKind.Earth),
                game.World.CountMaterialTriangles(MaterialKind.Wood),
                game.World.CountMaterialTriangles(MaterialKind.Stone),
                TerrainMeshOps.ComputeSignedVolume(game.World.WaterMesh),
                game.World.SolidTerrain.TriangleCount
            ));
        }

        Assert.Equal(volumes[0], volumes[1]);
    }
}
