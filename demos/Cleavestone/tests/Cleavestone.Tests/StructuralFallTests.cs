using System.Linq;
using Cleavestone.Core.Geometry;
using Cleavestone.Core.Rules;
using g3;
using gs;
using Xunit;

namespace Cleavestone.Tests;

public class StructuralFallTests
{
    [Fact]
    public void SeveringWoodenBridge_DropsMiddleSpanIntoPond_AndCrushesUnitBeneath()
    {
        var game = GameState.CreateDefaultMatch();
        var mira = game.GetUnit("mira")!;
        mira.Position = new GridCoord(7, 13);
        game.SnapAllUnitsToSurface();
        mira.Ap = 10;

        // Place an enemy floating/standing at pond floor under bridge at (11, 13) to test landing crush damage
        var crag3 = game.GetUnit("crag3")!;
        crag3.Position = new GridCoord(11, 13);
        crag3.WorldY = -1.2;

        // Cut bridge at X=9 and X=12 (both within 5m of Mira at 7,13) -> isolates span [9.56..12.44] over the pond
        var cut1 = TerrainActions.Cut(game, "mira", new GridCoord(9, 13), CutOrientation.NorthSouth);
        Assert.True(cut1.Success, cut1.Message);
        var cut2 = TerrainActions.Cut(game, "mira", new GridCoord(12, 13), CutOrientation.NorthSouth);
        Assert.True(cut2.Success, cut2.Message);

        // Middle span at (11, 13) should have dropped from Y=2.15 down onto pond bed (Y ~ -1.2 + 0.3 = -0.9)
        Assert.True(game.World.TryGetTopSolidSurface(11.0, 13.5, out var bridgeFallen));
        Assert.Equal(MaterialKind.Wood, bridgeFallen.Material);
        Assert.True(bridgeFallen.Y < 0.0, $"Expected fallen bridge span below Y=0, got {bridgeFallen.Y}");

        // Unit underneath should take landing damage
        Assert.True(crag3.Hp < crag3.MaxHp, "Unit beneath falling bridge should take crush damage");

        string cleanReason = MeshRobustRepair.NotCleanReason(game.World.SolidTerrain, true);
        Assert.True(string.IsNullOrEmpty(cleanReason), cleanReason);
    }

    [Fact]
    public void BlastingBothStoneArchPillars_DropsLintelOntoTerrace()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(22, 14);
        game.SnapAllUnitsToSurface();
        kael.Ap = 10;
        kael.BlastCharges = 4;

        // Stone arch: pillars at X=20..21 and X=23..24, Z=11..12, Y=2..4.2; lintel at Y=4.2..5.2
        // Cut away both pillars cleanly so the lintel loses all support
        DMesh3 pillarCutBox = TerrainMeshOps.CreateBox(19.5, 2.0, 10.5, 24.5, 4.2, 12.5);
        BooleanResult cutRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
            game.World.SolidTerrain,
            pillarCutBox,
            ExactMeshBoolean.Operations.Difference,
            MaterialKind.Stone,
            "TestRemoveArchPillars",
            game.World.Log,
            preserveTriangleGroups: true,
            groupOffsets: new[] { 0, TerrainMeshOps.CutterGroupSentinel });
        Assert.True(cutRes.Success && cutRes.Mesh != null, cutRes.ErrorMessage);
        game.World.SetSolidTerrain(cutRes.Mesh!);
        game.World.RebuildAllTrees();

        var falls = StructuralAnalysis.ResolveUnsupported(game);
        Assert.NotEmpty(falls);
        Assert.Contains(falls, f => f.Material == MaterialKind.Stone && f.DropDistance > 1.9);

        // Lintel top should now sit on upper terrace (Y=2.0 + 1.0 = 3.0 instead of 5.2)
        Assert.True(game.World.TryGetTopSolidSurface(22.0, 11.5, out var lintelAfter));
        Assert.Equal(MaterialKind.Stone, lintelAfter.Material);
        Assert.InRange(lintelAfter.Y, 2.95, 3.05);
    }

    [Fact]
    public void Blast_OnStoneWall_CutsStoneAndConsumesCharge()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(15, 17);
        game.SnapAllUnitsToSurface();
        double solidVolBefore = game.World.ComputeSolidVolume();

        var res = TerrainActions.Blast(game, "kael", new GridCoord(17, 17));
        Assert.True(res.Success, res.Message);
        Assert.Equal(1, kael.BlastCharges);
        Assert.Equal(kael.MaxAp - TerrainActions.BlastApCost, kael.Ap);

        double solidVolAfter = game.World.ComputeSolidVolume();
        Assert.True(solidVolAfter < solidVolBefore - 1.0, "Blast should carve a crater out of the stone wall");

        string cleanReason = MeshRobustRepair.NotCleanReason(game.World.SolidTerrain, true);
        Assert.True(string.IsNullOrEmpty(cleanReason), cleanReason);
    }
}
