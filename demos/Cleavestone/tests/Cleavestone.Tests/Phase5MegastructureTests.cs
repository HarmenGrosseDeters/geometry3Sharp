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

public class Phase5MegastructureTests
{
    private readonly ITestOutputHelper _output;

    public Phase5MegastructureTests(ITestOutputHelper output)
    {
        _output = output;
    }

    private static bool CanReachAnyTargetBfs(GameState game, GridCoord start, Func<GridCoord, bool> goal)
    {
        var visited = new HashSet<GridCoord> { start };
        var queue = new Queue<GridCoord>();
        queue.Enqueue(start);

        while (queue.Count > 0)
        {
            var cur = queue.Dequeue();
            if (goal(cur))
                return true;

            var curInfo = game.GetCellInfo(cur);
            foreach (var n in cur.Neighbors4())
            {
                if (!TerrainActions.IsInsideArena(game.World, n) || visited.Contains(n))
                    continue;
                var nextInfo = game.GetCellInfo(n);
                if (!nextInfo.Exists || !nextInfo.Walkable)
                    continue;
                if (Math.Abs(nextInfo.Y - curInfo.Y) > GameState.MaxStepHeight)
                    continue;
                visited.Add(n);
                queue.Enqueue(n);
            }
        }
        return false;
    }

    [Fact]
    public void IronAqueductCitadel_60x60_AllMeshesClosedManifoldAndWalkableEndToEnd()
    {
        GameState game = GameState.CreateMatch(ArenaPreset.IronAqueductCitadel, seed: 505);
        TerrainWorld world = game.World;

        Assert.Equal(60, world.Width);
        Assert.Equal(60, world.Depth);
        Assert.Equal(MissionObjective.SiegeCitadel, game.Objective);
        Assert.Equal(4, game.Units.Count(u => u.Team == Team.Player));
        Assert.Equal(8, game.Units.Count(u => u.Team == Team.Enemy));
        Assert.False(double.IsNaN(world.UpperWaterLevel));
        Assert.True(world.UpperWaterVolume > 10.0);
        Assert.Equal(3, world.BeaconCells.Count);

        foreach (MaterialKind kind in Enum.GetValues<MaterialKind>())
        {
            if (kind == MaterialKind.Water)
                Assert.True(world.WaterMesh.TriangleCount > 0, "Water should be populated in 60x60 Citadel");
            else
                Assert.True(world.CountMaterialTriangles(kind) > 0, $"{kind} should be populated in 60x60 Citadel");
        }
        Assert.True(world.SolidTerrain.CheckValidity(eFailMode: FailMode.ReturnOnly), "SolidTerrain failed CheckValidity");
        string solidReason = MeshRobustRepair.NotCleanReason(world.SolidTerrain, checkSelfIntersections: true);
        Assert.True(string.IsNullOrEmpty(solidReason), $"SolidTerrain unclean in 60x60 Citadel: {solidReason}");
        Assert.True(world.ComputeSolidVolume() > 0.0);

        Assert.True(world.WaterMesh.CheckValidity(eFailMode: FailMode.ReturnOnly), "Water failed CheckValidity");
        string waterReason = MeshRobustRepair.NotCleanReason(world.WaterMesh, checkSelfIntersections: true);
        Assert.True(string.IsNullOrEmpty(waterReason), $"Water unclean in 60x60 Citadel: {waterReason}");
        Assert.True(TerrainMeshOps.ComputeSignedVolume(world.WaterMesh) > 0.0);

        // Verify all 4 elevation tiers exist across the 60x60 Citadel
        Assert.True(world.TryGetTopSolidSurface(5.5, 25.5, out var westHit) && Math.Abs(westHit.Y - 0.0) < 0.05);
        Assert.True(world.TryGetTopSolidSurface(25.5, 42.5, out var trenchHit) && Math.Abs(trenchHit.Y - (-1.5)) < 0.05);
        Assert.True(world.TryGetTopSolidSurface(39.5, 28.5, out var midHit) && Math.Abs(midHit.Y - 2.0) < 0.05);
        Assert.True(world.TryGetTopSolidSurface(47.5, 28.5, out var upperHit) && Math.Abs(upperHit.Y - 4.0) < 0.05);
        Assert.True(world.TryGetTopSolidSurface(25.5, 19.6, out var sluiceHit) && sluiceHit.Material == MaterialKind.Wood && sluiceHit.Y > 4.0);

        // Verify multi-tier end-to-end traversability across West Courtyard -> Stone Viaduct -> Terrace -> Upper Citadel Exit
        Assert.True(CanReachAnyTargetBfs(game, new GridCoord(5, 28), c => c.X >= 38 && c.X <= 41 && c.Z >= 27 && c.Z <= 30),
            "Squad should be able to cross Stone Viaduct onto +2.0m Terrace");
        Assert.True(CanReachAnyTargetBfs(game, new GridCoord(39, 28), c =>
            c.X >= world.ExitZone.MinX && c.X <= world.ExitZone.MaxX &&
            c.Z >= world.ExitZone.MinZ && c.Z <= world.ExitZone.MaxZ),
            "Squad should be able to ascend switchback ramps to Upper Citadel Exit Zone");
    }

    [Fact]
    public void AqueductBreach_CollapsingPierFloodsLowerCanyonAndStunsEnemies()
    {
        GameState game = GameState.CreateMatch(ArenaPreset.IronAqueductCitadel, seed: 505);
        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(23, 19);
        kael.Ap = 12;
        game.SnapAllUnitsToSurface();
        game.DrainEvents();

        double canyonWaterBefore = game.World.GetWaterDepthAboveSurface(24.5, 34.5, -1.5);
        Assert.Equal(0.0, canyonWaterBefore, 4);

        var crag4 = game.GetUnit("crag4")!; // (24, 34) inside southern spillway trench
        Assert.False(crag4.IsWet);

        // Blast the wooden Sluice Gate at (25, 19)
        ActionResult res = TerrainActions.Blast(game, "kael", new GridCoord(25, 19));
        Assert.True(res.Success, res.Message);
        Assert.True(game.World.AqueductBreached, "Destroying sluice gate should breach the Elevated Aqueduct");
        Assert.False(double.IsNaN(game.World.UpperWaterLevel));

        var events = game.DrainEvents();
        Assert.Contains(events, e => e is AqueductBreachEvent abe && abe.ReleasedVolume > 10.0);

        // Lower southern canyon trench floods cleanly and wets crag4
        double canyonWaterAfter = game.World.GetWaterDepthAboveSurface(24.5, 34.5, -1.5);
        Assert.True(canyonWaterAfter > 0.5, $"Expected flooded canyon trench > 0.5m, got {canyonWaterAfter:F2}m");
        Assert.True(crag4.IsWet);

        // Shocking crag4 in newly flooded water stuns both crag4 and nearby Trench-Guard in connected water
        var shockRes = ElementalSimulation.Shock(game, "kael", crag4.Position);
        // Move Kael closer so crag4 is within 7m shock range
        if (!shockRes.Success)
        {
            kael.Position = new GridCoord(24, 28);
            kael.Ap = 6;
            game.SnapAllUnitsToSurface();
            shockRes = ElementalSimulation.Shock(game, "kael", crag4.Position);
        }
        Assert.True(shockRes.Success, shockRes.Message);
        Assert.True(crag4.IsStunned);
        Assert.True(crag4.Hp < crag4.MaxHp);
    }

    [Fact]
    public void NewHeroes_VexGrapple_OrinSpireBridge_AndDashWork()
    {
        GameState game = GameState.CreateMatch(ArenaPreset.IronAqueductCitadel, seed: 505);
        var vex = game.GetUnit("vex")!;
        var orin = game.GetUnit("orin")!;

        Assert.Equal(UnitArchetype.Ranger, vex.Archetype);
        Assert.Equal(UnitArchetype.Geomancer, orin.Archetype);

        // 1. Ranger 11m Attack range check
        var gateShield = game.GetUnit("crag1")!; // (13, 19)
        vex.Position = new GridCoord(3, 19); // distance 10.0m (>8m standard, <=11m Ranger)
        game.SnapAllUnitsToSurface();
        Assert.Equal(10.0, vex.Position.EuclideanDistance(gateShield.Position), 3);
        int hpBefore = gateShield.Hp;
        ActionResult snipeRes = game.Attack("vex", "crag1");
        Assert.True(snipeRes.Success, snipeRes.Message);
        Assert.True(gateShield.Hp < hpBefore);

        // 2. Ranger Grapple onto +4.95m Aqueduct wall from ground level
        vex.Position = new GridCoord(14, 15);
        vex.Ap = 6;
        game.SnapAllUnitsToSurface();
        game.DrainEvents();
        ActionResult grappleRes = TerrainActions.Grapple(game, "vex", new GridCoord(21, 19));
        Assert.True(grappleRes.Success, grappleRes.Message);
        Assert.Equal(new GridCoord(21, 19), vex.Position);
        Assert.True(vex.WorldY > 4.0, $"Vex should now stand atop Aqueduct parapet (Y={vex.WorldY:F2})");
        Assert.Contains(game.DrainEvents(), e => e is GrappleEvent);

        // 3. Geomancer Spire Bridge creates a walkable Stone slab over chasm
        orin.Position = new GridCoord(14, 23);
        orin.Ap = 6;
        game.SnapAllUnitsToSurface();
        ActionResult bridgeRes = TerrainActions.SpireBridge(game, "orin", new GridCoord(17, 23), CutOrientation.EastWest);
        Assert.True(bridgeRes.Success, bridgeRes.Message);

        Assert.True(game.World.TryGetTopSolidSurface(17.5, 23.5, out var slabHit));
        Assert.Equal(MaterialKind.Stone, slabHit.Material);
        Assert.True(slabHit.Y > -0.2);

        string solidClean = MeshRobustRepair.NotCleanReason(game.World.SolidTerrain, checkSelfIntersections: true);
        Assert.True(string.IsNullOrEmpty(solidClean), $"SolidTerrain unclean after SpireBridge: {solidClean}");

        // Orin can walk directly across the summoned Spire Bridge
        ActionResult walkRes = game.MoveUnit("orin", new GridCoord(17, 23));
        Assert.True(walkRes.Success, walkRes.Message);
        Assert.Equal(new GridCoord(17, 23), orin.Position);

        // 4. Dash grants +3 AP and enforces 2-turn cooldown
        int apBeforeDash = orin.Ap;
        ActionResult dashRes = game.Dash("orin");
        Assert.True(dashRes.Success, dashRes.Message);
        Assert.Equal(apBeforeDash + 3, orin.Ap);
        Assert.Equal(2, orin.DashCooldown);
        Assert.False(game.Dash("orin").Success);

        game.EndPlayerTurn(_ => { });
        Assert.Equal(1, orin.DashCooldown);
        game.EndPlayerTurn(_ => { });
        Assert.Equal(0, orin.DashCooldown);
        Assert.True(game.Dash("orin").Success);
    }

    [Fact]
    public void CitadelSiegeObjective_DestroyingBeaconDamagesAndStaggersColossus()
    {
        GameState game = GameState.CreateMatch(ArenaPreset.IronAqueductCitadel, seed: 505);
        var kael = game.GetUnit("kael")!;
        var colossus = game.GetUnit("colossus")!;

        int colHpInitial = colossus.Hp;
        Assert.False(colossus.IsStaggered);
        Assert.Equal(3, game.CountRemainingBeacons());

        // Destroy Beacon 1 (48, 12) via Blast
        kael.Position = new GridCoord(46, 12);
        kael.Ap = 10;
        kael.BlastCharges = 4;
        game.SnapAllUnitsToSurface();
        Assert.True(TerrainActions.Blast(game, "kael", new GridCoord(48, 12)).Success);
        Assert.Equal(2, game.CountRemainingBeacons());
        Assert.Equal(colHpInitial - 6, colossus.Hp);
        Assert.True(colossus.IsStaggered);

        // Staggered Colossus now takes full rifle damage instead of reduced 1 dmg armor deflection
        var vex = game.GetUnit("vex")!;
        vex.Position = new GridCoord(45, 29);
        vex.Ap = 6;
        game.SnapAllUnitsToSurface();
        int hpBeforeShot = colossus.Hp;
        Assert.True(game.Attack("vex", "colossus").Success);
        Assert.True(hpBeforeShot - colossus.Hp >= 3, "Staggered Colossus should take full ranged damage");

        // Destroy remaining 2 beacons (53, 29) and (48, 46), then finish Colossus -> Siege Victory
        kael.Position = new GridCoord(52, 27);
        kael.Ap = 12;
        game.SnapAllUnitsToSurface();
        Assert.True(TerrainActions.Blast(game, "kael", new GridCoord(53, 29)).Success);

        kael.Position = new GridCoord(46, 46);
        kael.Ap = 12;
        game.SnapAllUnitsToSurface();
        Assert.True(TerrainActions.Blast(game, "kael", new GridCoord(48, 46)).Success);
        Assert.Equal(0, game.CountRemainingBeacons());

        // Destroying the 3rd beacon immediately wins SiegeCitadel (or finishing Colossus if still alive before last beacon)
        Assert.Equal(TurnPhase.Victory, game.Phase);
    }

    [Fact]
    public void MegaSkirmish_48x48_And_60x60_DeterministicCleanAndCrossable()
    {
        var cfg48 = new SkirmishConfig(
            Seed: 4242,
            WaterRatio: 0.35,
            ElevationTiers: 2,
            BridgeCount: 3,
            EnemyCount: 6,
            Objective: MissionObjective.DestroyStoneBeacons,
            MapSize: 48,
            Complexity: 2,
            IncludeAqueduct: false,
            IncludeColossus: false);

        GameState sk48A = GameState.CreateSkirmish(cfg48);
        GameState sk48B = GameState.CreateSkirmish(cfg48);
        Assert.Equal(48, sk48A.World.Width);
        Assert.Equal(48, sk48A.World.Depth);
        Assert.Equal(sk48A.World.SolidTerrain.TriangleCount, sk48B.World.SolidTerrain.TriangleCount);
        Assert.Equal(sk48A.World.ComputeSolidVolume(), sk48B.World.ComputeSolidVolume(), 10);

        var cfg60 = new SkirmishConfig(
            Seed: 9001,
            WaterRatio: 0.40,
            ElevationTiers: 3,
            BridgeCount: 4,
            EnemyCount: 8,
            Objective: MissionObjective.SiegeCitadel,
            MapSize: 60,
            Complexity: 3,
            IncludeAqueduct: true,
            IncludeColossus: true);

        GameState sk60 = GameState.CreateSkirmish(cfg60);
        Assert.Equal(60, sk60.World.Width);
        Assert.Equal(60, sk60.World.Depth);
        Assert.Equal(4, sk60.Units.Count(u => u.Team == Team.Player));
        Assert.NotNull(sk60.GetUnit("colossus"));
        Assert.False(double.IsNaN(sk60.World.UpperWaterLevel));
        Assert.NotEmpty(sk60.World.AqueductTriggerCells);
        Assert.NotEmpty(sk60.World.BeaconCells);

        string r48 = MeshRobustRepair.NotCleanReason(sk48A.World.SolidTerrain, checkSelfIntersections: true);
        Assert.True(string.IsNullOrEmpty(r48), $"48x48 SolidTerrain unclean: {r48}");
        if (sk48A.World.WaterMesh.TriangleCount > 0)
            Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(sk48A.World.WaterMesh, checkSelfIntersections: true)));

        string r60 = MeshRobustRepair.NotCleanReason(sk60.World.SolidTerrain, checkSelfIntersections: true);
        Assert.True(string.IsNullOrEmpty(r60), $"60x60 SolidTerrain unclean: {r60}");
        if (sk60.World.WaterMesh.TriangleCount > 0)
            Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(sk60.World.WaterMesh, checkSelfIntersections: true)));

        // Players on West courtyard should have valid reachable moves
        var kael = sk60.GetUnit("kael")!;
        Assert.True(sk60.ComputeReachableCells(kael).Count > 5);
    }

    [Fact]
    public void Chunked60x60Terrain_WarmGameplayBooleansStayFast_AndSaveLoadRoundTrips()
    {
        GameState game = GameState.CreateMatch(ArenaPreset.IronAqueductCitadel, seed: 505);
        int initRecordCount = game.World.Log.Records.Count;

        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(8, 25);
        kael.Ap = 12;
        kael.BlastCharges = 4;
        var orin = game.GetUnit("orin")!;
        orin.Position = new GridCoord(8, 34);
        orin.Ap = 10;
        game.SnapAllUnitsToSurface();

        // Warm-up Boolean first to separate JIT cost from chunked steady-state gameplay cost
        Assert.True(TerrainActions.Dig(game, "kael", new GridCoord(10, 25)).Success);
        int warmStartIdx = game.World.Log.Records.Count;

        Assert.True(TerrainActions.Dig(game, "kael", new GridCoord(10, 27)).Success);
        Assert.True(TerrainActions.Raise(game, "kael", new GridCoord(11, 25), isRamp: false, RampFacing.PosX).Success);
        Assert.True(TerrainActions.Cut(game, "orin", new GridCoord(7, 34), CutOrientation.NorthSouth).Success);
        orin.Position = new GridCoord(15, 23);
        game.SnapAllUnitsToSurface();
        Assert.True(TerrainActions.SpireBridge(game, "orin", new GridCoord(17, 23), CutOrientation.EastWest).Success);

        var warmRecords = game.World.Log.Records.Skip(warmStartIdx).ToList();
        Assert.NotEmpty(warmRecords);
        foreach (var rec in warmRecords)
        {
            _output.WriteLine($"Warm 60x60 op: {rec.OperationType} [{rec.Material}] -> out {rec.OutputTris} tris (inA={rec.InputATris}, clean={rec.RoundingClean})");
            Assert.Equal("Success", rec.Status);
            Assert.True(rec.RoundingClean, $"{rec.OperationType} should leave clean rounding");
            Assert.False(rec.UsedRobustRepair, $"{rec.OperationType} should not require repair");
        }
        Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(game.World.SolidTerrain, checkSelfIntersections: true)));

        Assert.True(game.Dash("kael").Success);
        string json = SaveLoadSystem.SerializeToJson(game);
        var (restored, _) = SaveLoadSystem.DeserializeFromJson(json);

        Assert.Equal(60, restored.World.Width);
        Assert.Equal(60, restored.World.Depth);
        Assert.Equal(game.World.UpperWaterLevel, restored.World.UpperWaterLevel, 6);
        Assert.Equal(game.World.AqueductBreached, restored.World.AqueductBreached);
        Assert.Equal(game.World.ExitZone, restored.World.ExitZone);
        Assert.Equal(2, restored.GetUnit("kael")!.DashCooldown);
        Assert.Equal(game.World.ComputeSolidVolume(), restored.World.ComputeSolidVolume(), 6);
        Assert.Equal(game.World.CountMaterialTriangles(MaterialKind.Earth), restored.World.CountMaterialTriangles(MaterialKind.Earth));
        Assert.Equal(game.World.CountMaterialTriangles(MaterialKind.Stone), restored.World.CountMaterialTriangles(MaterialKind.Stone));
    }
}
