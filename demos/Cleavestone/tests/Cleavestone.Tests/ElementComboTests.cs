using Cleavestone.Core.Geometry;
using Cleavestone.Core.Rules;
using g3;
using gs;
using Xunit;

namespace Cleavestone.Tests;

public class ElementComboTests
{
    [Fact]
    public void DigDike_FloodsTrench_ExactWaterVolumeMatchesHole()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(3, 16);
        game.SnapAllUnitsToSurface();
        kael.Ap = 10;

        double volBefore = TerrainMeshOps.ComputeSignedVolume(game.World.WaterMesh);
        Assert.False(game.World.TryGetWaterSurface(5.5, 16.0, out _));

        // Dig away the 1m Earth dike at (7, 15) and (7, 16)
        Assert.True(TerrainActions.Dig(game, "kael", new GridCoord(7, 15)).Success);
        Assert.True(TerrainActions.Dig(game, "kael", new GridCoord(7, 16)).Success);

        // Trench at (5, 16) and dike cells (7, 15..16) are now flooded, while total water volume is conserved (~67.2 m^3)
        // and equilibrium WaterLevel drops from -0.15m to ~ -0.244m across the wider 72 m^2 basin
        Assert.True(game.World.TryGetWaterSurface(5.5, 16.5, out double trenchWaterY));
        Assert.InRange(trenchWaterY, -0.28, -0.20);
        Assert.True(game.World.GetWaterDepthAt(5.5, 16.5) > 0.70);

        double volAfter = TerrainMeshOps.ComputeSignedVolume(game.World.WaterMesh);
        Assert.InRange(volAfter, volBefore - 0.5, volBefore + 0.5);

        string cleanReason = MeshRobustRepair.NotCleanReason(game.World.WaterMesh, true);
        Assert.True(string.IsNullOrEmpty(cleanReason), cleanReason);
    }

    [Fact]
    public void FreezeWater_CreatesWalkableIce_AndCutCreatesFloatingFloe()
    {
        var game = GameState.CreateDefaultMatch();
        var mira = game.GetUnit("mira")!;
        mira.Position = new GridCoord(7, 11);
        game.SnapAllUnitsToSurface();
        mira.Ap = 10;

        // Before Freeze, pond cell (10, 11) is impassable deep water
        Assert.False(game.GetCellInfo(new GridCoord(10, 11)).Walkable);

        var freezeRes = ElementalSimulation.Freeze(game, "mira", new GridCoord(10, 11));
        Assert.True(freezeRes.Success, freezeRes.Message);
        Assert.True(game.World.CountMaterialTriangles(MaterialKind.Ice) > 0);
        Assert.True(game.GetCellInfo(new GridCoord(10, 11)).Walkable);

        // Cut the frozen ice slab to split it into two floating floes
        var cutRes = TerrainActions.Cut(game, "mira", new GridCoord(10, 11), CutOrientation.NorthSouth);
        Assert.True(cutRes.Success, cutRes.Message);

        DMesh3[] iceFloes = MeshConnectedComponents.Separate(game.World.ExtractMaterialMesh(MaterialKind.Ice));
        Assert.True(iceFloes.Length >= 2, $"Expected >= 2 floating ice floes after Cut, got {iceFloes.Length}");
    }

    [Fact]
    public void IgniteWoodBridge_BurnsOverTurns_AndDropsUnsupportedSpan()
    {
        var game = GameState.CreateDefaultMatch();
        var mira = game.GetUnit("mira")!;
        mira.Position = new GridCoord(7, 13);
        game.SnapAllUnitsToSurface();
        mira.Ap = 10;

        // Ignite bridge at (9, 13) and (11, 13) -> wait: ignite (9,13), end turn -> spreads to (10,13), burns through (9,13)
        // Also ignite (12, 13) so two gaps sever the middle span at (10..11, 13)!
        Assert.True(ElementalSimulation.Ignite(game, "mira", new GridCoord(9, 13)).Success);
        Assert.True(ElementalSimulation.Ignite(game, "mira", new GridCoord(12, 13)).Success);

        // Turn 1: (9, 13) & (12, 13) burn through Z=13 and spread fire to Z=12
        game.EndPlayerTurn();
        // Turn 2: (9, 12) & (12, 12) burn through Z=12, severing the middle bridge span completely
        game.EndPlayerTurn();

        // Both (9, 13) and (12, 13) wood cells (0.30m thick) should be burned through
        Assert.True(game.World.TryGetTopSolidSurface(9.5, 13.5, out var gapHit));
        Assert.NotEqual(MaterialKind.Wood, gapHit.Material);

        // Middle span between 10..11 should have dropped below Y=0 onto pond floor!
        Assert.True(game.World.TryGetTopSolidSurface(11.0, 13.5, out var midHit));
        Assert.True(midHit.Y < 0.0, $"Expected burned-free bridge span to drop into pond, got Y={midHit.Y}");
    }

    [Fact]
    public void DigDikeThenLightning_ChainsThroughFloodedTrench_StunsEnemies()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(3, 16);
        game.SnapAllUnitsToSurface();
        kael.Ap = 15;

        // Place two enemies in the dry trench (5, 16) and (6, 15)
        var crag2 = game.GetUnit("crag2")!;
        var crag3 = game.GetUnit("crag3")!;
        crag2.Position = new GridCoord(5, 16);
        crag3.Position = new GridCoord(6, 15);
        game.SnapAllUnitsToSurface();

        // Dig dike to flood the trench from the pond
        Assert.True(TerrainActions.Dig(game, "kael", new GridCoord(7, 15)).Success);
        Assert.True(TerrainActions.Dig(game, "kael", new GridCoord(7, 16)).Success);

        Assert.True(crag2.IsWet);
        Assert.True(crag3.IsWet);

        int hp2Before = crag2.Hp;
        int hp3Before = crag3.Hp;

        // Cast Shock on pond water at (9, 15) -> chains through flooded dike & trench!
        var shockRes = ElementalSimulation.Shock(game, "kael", new GridCoord(9, 15));
        Assert.True(shockRes.Success, shockRes.Message);

        Assert.Equal(hp2Before - ElementalSimulation.ShockDamage, crag2.Hp);
        Assert.Equal(hp3Before - ElementalSimulation.ShockDamage, crag3.Hp);
        Assert.True(crag2.IsStunned);
        Assert.True(crag3.IsStunned);
    }

    [Fact]
    public void WaterFlood_ExtinguishesFire()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(3, 16);
        game.SnapAllUnitsToSurface();
        kael.Ap = 15;

        // Simulate a burning wood plank/crate placed inside the dry trench at (5, 16)
        DMesh3 crateInTrench = TerrainMeshOps.TagMaterialGroup(
            TerrainMeshOps.CreateBox(5.0, -1.0, 16.0, 6.0, -0.3, 17.0), MaterialKind.Wood);
        BooleanResult addCrate = TerrainMeshOps.ApplyBooleanWithComponentFilter(
            game.World.SolidTerrain, crateInTrench, ExactMeshBoolean.Operations.Union,
            MaterialKind.Wood, "TestAddTrenchCrate", game.World.Log,
            preserveTriangleGroups: true, groupOffsets: new[] { 0, 0 });
        Assert.True(addCrate.Success && addCrate.Mesh != null);
        game.World.SetSolidTerrain(addCrate.Mesh!);
        game.World.RebuildAllTrees();

        Assert.True(ElementalSimulation.Ignite(game, "kael", new GridCoord(5, 16)).Success);
        Assert.Contains((5, 16), game.World.FireCells);

        // Dig dike to flood the trench -> water extinguishes the fire!
        Assert.True(TerrainActions.Dig(game, "kael", new GridCoord(7, 15)).Success);
        Assert.True(TerrainActions.Dig(game, "kael", new GridCoord(7, 16)).Success);

        Assert.DoesNotContain((5, 16), game.World.FireCells);
    }

    [Fact]
    public void FireMeltsIce_RestoresWater()
    {
        var game = GameState.CreateDefaultMatch();
        var mira = game.GetUnit("mira")!;
        mira.Position = new GridCoord(7, 11);
        game.SnapAllUnitsToSurface();
        mira.Ap = 10;

        Assert.True(ElementalSimulation.Freeze(game, "mira", new GridCoord(10, 11)).Success);
        double waterAfterFreeze = TerrainMeshOps.ComputeSignedVolume(game.World.WaterMesh);

        Assert.True(ElementalSimulation.Ignite(game, "mira", new GridCoord(10, 11)).Success);
        double waterAfterMelt = TerrainMeshOps.ComputeSignedVolume(game.World.WaterMesh);

        Assert.True(waterAfterMelt > waterAfterFreeze + 0.25, "Melting ice should restore water volume");
        Assert.False(game.GetCellInfo(new GridCoord(10, 11)).Walkable);
    }
}
