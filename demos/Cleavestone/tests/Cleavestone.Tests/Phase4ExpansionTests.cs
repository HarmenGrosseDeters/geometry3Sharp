using System;
using System.IO;
using System.Linq;
using Cleavestone.Core.Geometry;
using Cleavestone.Core.Rules;
using g3;
using gs;
using Xunit;

namespace Cleavestone.Tests;

public class Phase4ExpansionTests
{
    [Fact]
    public void ShatterIntoRubble_ProducesClosedManifoldShardsAndHalfCover()
    {
        DMesh3 block = TerrainMeshOps.CreateBox(0, 0, 0, 2, 2, 2);
        var shards = TerrainMeshOps.ShatterIntoRubble(block, shardCount: 3, seed: 42);

        Assert.True(shards.Count >= 2, $"Expected >=2 rubble shards, got {shards.Count}");
        double totalVol = 0;
        foreach (var shard in shards)
        {
            string reason = MeshRobustRepair.NotCleanReason(shard, checkSelfIntersections: true);
            Assert.True(string.IsNullOrEmpty(reason), $"Shard unclean: {reason}");
            double vol = TerrainMeshOps.ComputeSignedVolume(shard);
            Assert.True(vol > 0.02);
            totalVol += vol;
        }
        Assert.InRange(totalVol, 7.8, 8.2);
    }

    [Fact]
    public void MeshSweepCollision_SweptDropAndPushImpact_DetectsExactWallContact()
    {
        DMesh3 fallingBox = TerrainMeshOps.CreateBox(4, 2.0, 4, 5, 3.0, 5);
        DMesh3 floor = TerrainMeshOps.CreateBox(0, -1.0, 0, 10, 0.0, 10);

        double drop = TerrainAnalysis.ComputeSweptDropDistance(fallingBox, floor, maxDrop: 5.0);
        Assert.InRange(drop, 1.98, 2.02);

        var game = GameState.CreateDefaultMatch();
        // Adjacent west of stone wall (17, 6) at y=2.0 -> pushing +X slams into stone wall
        var hit = TerrainAnalysis.ComputeSweptPushImpact(
            game.World,
            new Vector3d(16.5, 2.0, 6.5),
            new Vector3d(1.0, 0.0, 0.0),
            game.World.Log);

        Assert.True(hit.HitWall);
        Assert.InRange(hit.ImpactFraction, 0.0, 0.85);
    }

    [Fact]
    public void TerrainVolumeDifference_DigHarvestsEarthReserveAndSlopeSlideWorks()
    {
        var game = GameState.CreateDefaultMatch();
        double reserveBefore = game.EarthReserve;
        var kael = game.GetUnit("kael")!;
        kael.Ap = 10;

        Assert.True(TerrainActions.Dig(game, "kael", new GridCoord(5, 18)).Success);
        Assert.True(game.EarthReserve > reserveBefore + 0.5, $"Expected EarthReserve to increase after Dig, got {game.EarthReserve}");

        Assert.True(TerrainAnalysis.IsSteepSlope(new Vector3d(0.55, 0.835, 0.0).Normalized, 20.0));
        Assert.False(TerrainAnalysis.IsSteepSlope(Vector3d.AxisY, 20.0));

        // Verify Push onto Ice slides 1 extra cell
        var iceGame = GameState.CreateMatch(ArenaPreset.FrozenCauseway, 202);
        var p = iceGame.GetUnit("kael")!;
        p.Position = new GridCoord(9, 8);
        var target = iceGame.GetUnit("crag1")!;
        target.Position = new GridCoord(10, 8); // Edge of Ice span (10..19)
        iceGame.SnapAllUnitsToSurface();
        Assert.True(TerrainActions.Push(iceGame, "kael", new GridCoord(10, 8)).Success);
        Assert.Equal(new GridCoord(13, 8), target.Position); // 2 base push + 1 Ice slide!
    }

    [Fact]
    public void MeshOffsetAndAlphaWrap_ReinforceThickensIceSpanAndStaysClosedManifold()
    {
        var game = GameState.CreateMatch(ArenaPreset.FrozenCauseway, 202);
        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(9, 8);
        game.SnapAllUnitsToSurface();

        double solidVolBefore = game.World.ComputeSolidVolume();
        Assert.True(TerrainActions.Reinforce(game, "kael", new GridCoord(11, 8)).Success);
        double solidVolAfter = game.World.ComputeSolidVolume();
        Assert.True(solidVolAfter > solidVolBefore, "Reinforce should thicken the Ice span volume");

        string reason = MeshRobustRepair.NotCleanReason(game.World.SolidTerrain, checkSelfIntersections: true);
        Assert.True(string.IsNullOrEmpty(reason), $"Reinforced SolidTerrain unclean: {reason}");

        DMesh3 wrap = TerrainMeshOps.CreateRubbleDomeWrap(new[]
        {
            TerrainMeshOps.CreateBox(0, 0, 0, 1, 1, 1),
            TerrainMeshOps.CreateBox(1.1, 0, 0, 2.1, 1, 1)
        });
        Assert.True(wrap.TriangleCount > 0);
        Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(wrap, checkSelfIntersections: true)));
    }

    [Fact]
    public void MeshIsoCurvesAndGeodesicPath_ProducesContoursWaterlineAndSurfacePath()
    {
        var game = GameState.CreateDefaultMatch();
        var contours = TerrainAnalysis.ComputeIsoContours(game.World, 0.5);
        Assert.NotEmpty(contours);
        Assert.Contains(contours, c => c.IsWaterline);

        var path = TerrainAnalysis.ComputeSurfaceGeodesicPolyline(
            game.World.SolidTerrain,
            new Vector3d(3.5, 0.0, 18.5),
            new Vector3d(7.0, 0.0, 19.5),
            game.World.Log);
        Assert.True(path.Count >= 2);
    }

    [Fact]
    public void ActionPreviewSimulator_DryRunPredictsFloodCollapseAndDoesNotMutateLiveState()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(6, 15);
        kael.Ap = 6;
        game.SnapAllUnitsToSurface();

        double liveWaterBefore = TerrainMeshOps.ComputeSignedVolume(game.World.WaterMesh);
        int liveApBefore = kael.Ap;

        var floodPreview = ActionPreviewSimulator.Simulate(game, "kael", PreviewVerb.Dig, new GridCoord(7, 15));
        Assert.True(floodPreview.Valid);
        Assert.Contains(new GridCoord(7, 15), floodPreview.NewFloodedCells);
        Assert.Equal(liveWaterBefore, TerrainMeshOps.ComputeSignedVolume(game.World.WaterMesh), 10);
        Assert.Equal(liveApBefore, kael.Ap);

        var mira = game.GetUnit("mira")!;
        mira.Position = new GridCoord(7, 13);
        game.SnapAllUnitsToSurface();
        var cutPreview = ActionPreviewSimulator.Simulate(game, "mira", PreviewVerb.Cut, new GridCoord(9, 13), cutOrientation: CutOrientation.NorthSouth);
        Assert.True(cutPreview.Valid);
        Assert.NotEmpty(cutPreview.CollapsingChunks);
    }

    [Fact]
    public void OverwatchAndSpringCutTrap_TriggerDuringEnemyTurnAndBreakWithSteam()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(7, 13);
        game.SnapAllUnitsToSurface();

        Assert.True(game.SetOverwatch("kael").Success);
        Assert.True(kael.IsOverwatch);

        // Place an enemy in open ground and trigger movement
        var enemy = game.GetUnit("crag3")!;
        enemy.Position = new GridCoord(7, 20);
        game.SnapAllUnitsToSurface();
        int hpBefore = enemy.Hp;
        Assert.True(game.TryTriggerOverwatch(enemy));
        Assert.False(kael.IsOverwatch);
        Assert.True(enemy.Hp < hpBefore);

        // Spring-Cut Trap on bridge cell (12, 13)
        var mira = game.GetUnit("mira")!;
        mira.Position = new GridCoord(7, 13);
        game.SnapAllUnitsToSurface();
        Assert.True(TerrainActions.SetSpringCut(game, "mira", new GridCoord(12, 13), CutOrientation.NorthSouth).Success);
        enemy.Position = new GridCoord(12, 13);
        game.SnapAllUnitsToSurface();
        game.DrainEvents();
        Assert.True(game.TryTriggerSpringTraps(enemy));
        Assert.Contains(game.DrainEvents(), e => e is TrapTriggeredEvent);
    }

    [Fact]
    public void AsymmetricHeroAbilities_KaelTremorAndMiraPhaseSwapWork()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        var mira = game.GetUnit("mira")!;
        kael.Position = new GridCoord(5, 13);
        mira.Position = new GridCoord(5, 17);
        game.SnapAllUnitsToSurface();

        Assert.True(TerrainActions.PhaseSwap(game, "mira", kael.Position).Success);
        Assert.Equal(new GridCoord(5, 13), mira.Position);
        Assert.Equal(new GridCoord(5, 17), kael.Position);

        kael.Position = new GridCoord(6, 15);
        game.SnapAllUnitsToSurface();
        Assert.True(TerrainActions.Tremor(game, "kael", new GridCoord(7, 15)).Success);
        Assert.False(TerrainActions.Tremor(game, "mira", new GridCoord(7, 15)).Success);
    }

    [Fact]
    public void SunkenSpireBoss_ColossusTakesReducedRangedDamageUntilStaggeredAndHazardsTick()
    {
        var bossGame = GameState.CreateMatch(ArenaPreset.SunkenSpire, 303);
        var colossus = bossGame.GetUnit("colossus")!;
        var kael = bossGame.GetUnit("kael")!;
        // Shoot from east ramp (21, 15) within uphill range (8.0 - 1.5 = 6.5m) where LOS clears the 2.5m spire lip
        kael.Position = new GridCoord(21, 15);
        kael.Ap = 10;
        bossGame.SnapAllUnitsToSurface();

        int hpStart = colossus.Hp;
        // Normal shot deflected while unstaggered
        Assert.True(bossGame.Attack("kael", "colossus").Success);
        Assert.Equal(hpStart, colossus.Hp);

        // Step within TremorRange (5m) and stagger with Tremor -> normal gunfire now pierces!
        kael.Position = new GridCoord(18, 15);
        bossGame.SnapAllUnitsToSurface();
        Assert.True(TerrainActions.Tremor(bossGame, "kael", colossus.Position).Success);
        Assert.True(colossus.IsStaggered);

        kael.Position = new GridCoord(21, 15);
        bossGame.SnapAllUnitsToSurface();
        int hpAfterTremor = colossus.Hp;
        Assert.True(bossGame.Attack("kael", "colossus").Success);
        Assert.True(colossus.Hp < hpAfterTremor);

        // Advance two turns -> Aftershock Hazard ticks!
        Assert.Equal(HazardKind.Aftershock, bossGame.ActiveHazard);
        bossGame.EndPlayerTurn(_ => { });
        bossGame.EndPlayerTurn(_ => { });
        Assert.Equal(3, bossGame.TurnNumber);
    }

    [Fact]
    public void SkirmishGeneratorAndDailySeed_ProducesValidPlayableClosedArenaDeterministically()
    {
        var daily = SkirmishConfig.CreateDailySeed(new DateOnly(2026, 12, 13));
        var g1 = GameState.CreateSkirmish(daily);
        var g2 = GameState.CreateSkirmish(daily);

        Assert.Equal(g1.World.SolidTerrain.TriangleCount, g2.World.SolidTerrain.TriangleCount);
        Assert.Equal(
            TerrainMeshOps.ComputeSignedVolume(g1.World.WaterMesh),
            TerrainMeshOps.ComputeSignedVolume(g2.World.WaterMesh),
            10);

        Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(g1.World.SolidTerrain, checkSelfIntersections: true)));
        if (g1.World.WaterMesh.TriangleCount > 0)
        {
            string waterReason = MeshRobustRepair.NotCleanReason(g1.World.WaterMesh, checkSelfIntersections: true);
            Assert.True(string.IsNullOrEmpty(waterReason), $"Skirmish Water unclean: {waterReason}");
        }
    }

    [Fact]
    public void ReplayHistoryAndMultiSlotSaveLoad_RoundTripsPhase4StateExactly()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        kael.Ap = 10;
        Assert.True(TerrainActions.Dig(game, "kael", new GridCoord(5, 18)).Success);
        Assert.True(game.SetOverwatch("kael").Success);
        var mira = game.GetUnit("mira")!;
        mira.Position = new GridCoord(7, 13);
        game.SnapAllUnitsToSurface();
        Assert.True(TerrainActions.SetSpringCut(game, "mira", new GridCoord(11, 13), CutOrientation.EastWest).Success);

        Assert.True(game.ReplayFramesJson.Count >= 2);

        string tempDir = Path.Combine(Path.GetTempPath(), $"cs_slots_{Guid.NewGuid():N}");
        try
        {
            SaveLoadSystem.SaveToSlot(tempDir, 2, game);
            var slots = SaveLoadSystem.ListSlots(tempDir, 3);
            Assert.False(slots[0].Exists);
            Assert.True(slots[1].Exists);

            var (loaded, _) = SaveLoadSystem.LoadFromSlot(tempDir, 2);
            Assert.Equal(game.EarthReserve, loaded.EarthReserve, 6);
            Assert.Single(loaded.SpringTraps);
            Assert.True(loaded.GetUnit("kael")!.IsOverwatch);
            Assert.Equal(game.ReplayFramesJson.Count, loaded.ReplayFramesJson.Count);
        }
        finally
        {
            if (Directory.Exists(tempDir))
                Directory.Delete(tempDir, recursive: true);
        }
    }

    [Fact]
    public void GeometryLog_FormatMarkdownReport_ContainsZeroLocalPaths()
    {
        var game = GameState.CreateDefaultMatch();
        TerrainActions.Dig(game, "kael", new GridCoord(5, 18));
        var counts = Enum.GetValues<MaterialKind>().ToDictionary(
            m => m,
            m => m == MaterialKind.Water ? game.World.WaterMesh.TriangleCount : game.World.CountMaterialTriangles(m));
        string report = game.World.Log.FormatMarkdownReport(counts);

        Assert.Contains("# geometry3Sharp Telemetry Report", report);
        Assert.Contains("Summary by Operation Type", report);
        Assert.DoesNotContain(@"C:\", report);
        Assert.DoesNotContain(@"D:\", report);
        Assert.DoesNotContain("Harmen", report);
    }
}
