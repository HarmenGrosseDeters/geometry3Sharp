using System;
using System.Collections.Generic;
using Cleavestone.Core.Rules;
using g3;

namespace Cleavestone.Core.Geometry;

public enum ArenaPreset
{
    TimberGorge = 0,
    FloodedQuarry = 1,
    FrozenCauseway = 2,
    SunkenSpire = 3,
    CustomSkirmish = 4,
    IronAqueductCitadel = 5
}

public enum MissionObjective
{
    EliminateOrExtract = 0,
    DestroyStoneBeacons = 1,
    DefeatColossus = 2,
    SiegeCitadel = 3
}

public sealed record SkirmishConfig(
    int Seed,
    double WaterRatio = 0.35,
    int ElevationTiers = 2,
    int BridgeCount = 2,
    int EnemyCount = 4,
    MissionObjective Objective = MissionObjective.EliminateOrExtract,
    int MapSize = 30,
    int Complexity = 2,
    bool IncludeAqueduct = false,
    bool IncludeColossus = false)
{
    public static SkirmishConfig CreateDailySeed(DateOnly date)
    {
        int seed = date.Year * 10000 + date.Month * 100 + date.Day;
        var rng = new Random(seed);
        return new SkirmishConfig(
            Seed: seed,
            WaterRatio: Math.Round(0.20 + rng.NextDouble() * 0.35, 2),
            ElevationTiers: rng.Next(1, 3),
            BridgeCount: rng.Next(1, 4),
            EnemyCount: 4,
            Objective: (rng.Next(2) == 0) ? MissionObjective.EliminateOrExtract : MissionObjective.DestroyStoneBeacons);
    }
}

public static class ProceduralArenaBuilder
{
    public static readonly (int MinX, int MaxX, int MinZ, int MaxZ) DefaultExitZone = (26, 28, 2, 4);
    public static (int MinX, int MaxX, int MinZ, int MaxZ) ExitZone => DefaultExitZone;

    public static TerrainWorld BuildArena(ArenaPreset preset = ArenaPreset.TimberGorge, int seed = 42)
    {
        TerrainWorld world = preset switch
        {
            ArenaPreset.FloodedQuarry => BuildFloodedQuarry(seed),
            ArenaPreset.FrozenCauseway => BuildFrozenCauseway(seed),
            ArenaPreset.SunkenSpire => BuildSunkenSpire(seed),
            ArenaPreset.CustomSkirmish => BuildSkirmish(new SkirmishConfig(seed)),
            ArenaPreset.IronAqueductCitadel => BuildIronAqueductCitadel(seed),
            _ => BuildTimberGorge(seed)
        };
        if (preset != ArenaPreset.CustomSkirmish)
            world.ExitZone = GetExitZone(preset);
        return world;
    }

    public static (int MinX, int MaxX, int MinZ, int MaxZ) GetExitZone(ArenaPreset preset) => preset switch
    {
        ArenaPreset.FrozenCauseway => (26, 28, 13, 15),
        ArenaPreset.SunkenSpire => (26, 28, 13, 15),
        ArenaPreset.CustomSkirmish => (25, 27, 13, 16),
        ArenaPreset.IronAqueductCitadel => (54, 57, 27, 31),
        _ => DefaultExitZone
    };

    public static MissionObjective GetObjective(ArenaPreset preset) => preset switch
    {
        ArenaPreset.FloodedQuarry => MissionObjective.DestroyStoneBeacons,
        ArenaPreset.SunkenSpire => MissionObjective.DefeatColossus,
        ArenaPreset.IronAqueductCitadel => MissionObjective.SiegeCitadel,
        _ => MissionObjective.EliminateOrExtract
    };

    private static TerrainWorld BuildTimberGorge(int seed)
    {
        var world = new TerrainWorld();
        var log = world.Log;
        var rng = new Random(seed);

        var bedrockParts = new List<DMesh3>
        {
            TerrainMeshOps.CreateBox(0, -2.5, 0, 30, -2.0, 30),
            TerrainMeshOps.CreateBox(0, -2.0, 0, 30, 2.8, 1),
            TerrainMeshOps.CreateBox(29, -2.0, 1, 30, 2.8, 30),
            TerrainMeshOps.CreateBox(0, -2.0, 1, 1, 0.5, 29),
            TerrainMeshOps.CreateBox(0, -2.0, 29, 29, 0.5, 30),
            TerrainMeshOps.CreateBox(0, -2.0, 28, 2, 1.8, 30),
            TerrainMeshOps.CreateBox(0, -2.0, 0, 2, 2.8, 2),
            TerrainMeshOps.CreateBox(13, -2.0, 19, 14, 2.4, 20),
        };
        world.SetMesh(MaterialKind.Bedrock, TerrainMeshOps.UnionMany(bedrockParts, MaterialKind.Bedrock, "ArenaInit:Bedrock", log));

        ExactMesh earthExpr =
            ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(1, -2.0, 1, 17, 0.0, 29))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(17, -2.0, 1, 29, 2.0, 29)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateWedgeRamp(14, 0.0, 21, 17, 2.0, 24, RampFacing.PosX)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateWedgeRamp(4.5, 0.0, 12, 7.5, 2.0, 14, RampFacing.PosX)))
                .Difference(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(8, -1.2, 9, 16, 0.5, 17)))
                .Difference(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(4, -1.0, 15, 7, 0.5, 17)));

        DMesh3 earthFinal = TerrainMeshOps.EvaluateLazyExactChain(earthExpr, MaterialKind.Earth, "ArenaInit:EarthLazyChain", log);
        world.SetMesh(MaterialKind.Earth, earthFinal);

        var stoneParts = new List<DMesh3>
        {
            TerrainMeshOps.CreateBox(17, 2.0, 4, 18, 4.0, 11),
            TerrainMeshOps.CreateBox(17, 2.0, 15, 18, 4.0, 20),
            TerrainMeshOps.CreateBox(20, 2.0, 11, 21, 4.2, 12),
            TerrainMeshOps.CreateBox(23, 2.0, 11, 24, 4.2, 12),
            TerrainMeshOps.CreateBox(20, 4.2, 11, 24, 5.2, 12),
        };
        world.SetMesh(MaterialKind.Stone, TerrainMeshOps.UnionMany(stoneParts, MaterialKind.Stone, "ArenaInit:Stone", log));

        var woodParts = new List<DMesh3>
        {
            TerrainMeshOps.CreateBox(7.5, 1.85, 12, 17.5, 2.15, 14),
            TerrainMeshOps.CreateBox(4, 0.0, 10, 5, 1.0, 11),
            TerrainMeshOps.CreateBox(4, 0.0, 19, 5, 1.0, 20),
            TerrainMeshOps.CreateBox(11, 0.0, 20, 12, 1.0, 21),
            TerrainMeshOps.CreateBox(19, 2.0, 15, 20, 3.0, 16),
            TerrainMeshOps.CreateBox(22, 2.0, 7, 23, 3.0, 8),
        };
        if (seed != 42)
        {
            int cx = 20 + rng.Next(0, 4);
            int cz = 20 + rng.Next(0, 4);
            woodParts.Add(TerrainMeshOps.CreateBox(cx, 2.0, cz, cx + 1, 3.0, cz + 1));
        }
        world.SetMesh(MaterialKind.Wood, TerrainMeshOps.UnionMany(woodParts, MaterialKind.Wood, "ArenaInit:Wood", log));

        DMesh3 waterEnvelope = TerrainMeshOps.CreateBox(8, -1.25, 9, 16, world.WaterLevel, 17);
        DMesh3 water = TerrainMeshOps.ExecuteExactBoolean(waterEnvelope, earthFinal, ExactMeshBoolean.Operations.Difference, MaterialKind.Water, "ArenaInit:WaterFill", log);
        world.SetMesh(MaterialKind.Water, water);
        world.ConservedWaterVolume = TerrainMeshOps.ComputeSignedVolume(water);
        world.DrainCells.Add((3, 15));
        world.DrainCells.Add((3, 16));

        return world;
    }

    private static TerrainWorld BuildFloodedQuarry(int seed)
    {
        var world = new TerrainWorld();
        var log = world.Log;
        _ = new Random(seed);

        var bedrockParts = new List<DMesh3>
        {
            TerrainMeshOps.CreateBox(0, -2.5, 0, 30, -2.0, 30),
            TerrainMeshOps.CreateBox(0, -2.0, 0, 30, 2.6, 1),
            TerrainMeshOps.CreateBox(29, -2.0, 1, 30, 2.6, 30),
            TerrainMeshOps.CreateBox(0, -2.0, 1, 1, 0.5, 29),
            TerrainMeshOps.CreateBox(0, -2.0, 29, 29, 0.5, 30),
            TerrainMeshOps.CreateBox(5, -2.0, 14, 6, 2.2, 15),
        };
        world.SetMesh(MaterialKind.Bedrock, TerrainMeshOps.UnionMany(bedrockParts, MaterialKind.Bedrock, "QuarryInit:Bedrock", log));

        // Elevated Earth rim + sunken central quarry (-1.3m) + twin water reservoirs separated by 1m dikes
        ExactMesh earthExpr =
            ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(1, -2.0, 1, 29, 1.5, 29))
                .Difference(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(11, -1.3, 8, 19, 2.0, 22)))
                .Difference(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(7, -1.3, 3, 14, 2.0, 7)))
                .Difference(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(16, -1.3, 23, 23, 2.0, 27)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateWedgeRamp(11, -1.3, 14, 14, 1.5, 16, RampFacing.NegX)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateWedgeRamp(16, -1.3, 14, 19, 1.5, 16, RampFacing.PosX)));

        DMesh3 earthFinal = TerrainMeshOps.EvaluateLazyExactChain(earthExpr, MaterialKind.Earth, "QuarryInit:EarthLazyChain", log);
        world.SetMesh(MaterialKind.Earth, earthFinal);

        // Two target Stone Beacons inside the quarry + cover walls
        var stoneParts = new List<DMesh3>
        {
            TerrainMeshOps.CreateBox(15, -1.3, 9, 16, 1.0, 10),   // Beacon 1
            TerrainMeshOps.CreateBox(15, -1.3, 20, 16, 1.0, 21),  // Beacon 2
            TerrainMeshOps.CreateBox(9, 1.5, 9, 10, 3.2, 13),
            TerrainMeshOps.CreateBox(20, 1.5, 17, 21, 3.2, 21),
        };
        world.SetMesh(MaterialKind.Stone, TerrainMeshOps.UnionMany(stoneParts, MaterialKind.Stone, "QuarryInit:Stone", log));
        world.BeaconCells.Add(new GridCoord(15, 9));
        world.BeaconCells.Add(new GridCoord(15, 20));

        // Wooden catwalk & crates
        var woodParts = new List<DMesh3>
        {
            TerrainMeshOps.CreateBox(10.5, 1.35, 11, 19.5, 1.65, 13),
            TerrainMeshOps.CreateBox(13, -1.3, 14, 14, -0.3, 15),
            TerrainMeshOps.CreateBox(17, -1.3, 16, 18, -0.3, 17),
            TerrainMeshOps.CreateBox(6, 1.5, 19, 7, 2.5, 20),
        };
        world.SetMesh(MaterialKind.Wood, TerrainMeshOps.UnionMany(woodParts, MaterialKind.Wood, "QuarryInit:Wood", log));

        DMesh3 waterEnv = TerrainMeshOps.UnionMany(new[]
        {
            TerrainMeshOps.CreateBox(7, -1.35, 3, 14, world.WaterLevel, 7),
            TerrainMeshOps.CreateBox(16, -1.35, 23, 23, world.WaterLevel, 27),
        }, MaterialKind.Water, "QuarryInit:WaterEnv", log);

        DMesh3 water = TerrainMeshOps.ExecuteExactBoolean(waterEnv, earthFinal, ExactMeshBoolean.Operations.Difference, MaterialKind.Water, "QuarryInit:WaterFill", log);
        world.SetMesh(MaterialKind.Water, water);
        world.ConservedWaterVolume = TerrainMeshOps.ComputeSignedVolume(water);
        world.DrainCells.Add((15, 2));
        return world;
    }

    private static TerrainWorld BuildFrozenCauseway(int seed)
    {
        var world = new TerrainWorld();
        var log = world.Log;
        _ = new Random(seed);

        var bedrockParts = new List<DMesh3>
        {
            TerrainMeshOps.CreateBox(0, -2.5, 0, 30, -2.0, 30),
            TerrainMeshOps.CreateBox(0, -2.0, 0, 30, 2.6, 1),
            TerrainMeshOps.CreateBox(29, -2.0, 1, 30, 2.6, 30),
            TerrainMeshOps.CreateBox(0, -2.0, 1, 1, 0.5, 29),
            TerrainMeshOps.CreateBox(0, -2.0, 29, 29, 0.5, 30),
        };
        world.SetMesh(MaterialKind.Bedrock, TerrainMeshOps.UnionMany(bedrockParts, MaterialKind.Bedrock, "CausewayInit:Bedrock", log));

        ExactMesh earthExpr =
            ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(1, -2.0, 1, 10, 0.0, 29))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(20, -2.0, 1, 29, 1.0, 29)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(10, -2.0, 1, 20, -1.4, 29)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateWedgeRamp(19, -0.15, 7, 20.5, 1.0, 10, RampFacing.PosX)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateWedgeRamp(19, -0.15, 19, 20.5, 1.0, 22, RampFacing.PosX)));

        DMesh3 earthFinal = TerrainMeshOps.EvaluateLazyExactChain(earthExpr, MaterialKind.Earth, "CausewayInit:EarthLazyChain", log);
        world.SetMesh(MaterialKind.Earth, earthFinal);

        // Pre-frozen Ice causeway spans across the river
        DMesh3 ice = TerrainMeshOps.UnionMany(new[]
        {
            TerrainMeshOps.CreateBox(10, -0.50, 7, 19.2, world.WaterLevel, 10),
            TerrainMeshOps.CreateBox(10, -0.50, 19, 19.2, world.WaterLevel, 22),
        }, MaterialKind.Ice, "CausewayInit:Ice", log);
        world.SetMesh(MaterialKind.Ice, ice);

        // Two wooden watchtowers on stilts (west and east banks) + crates
        var woodParts = new List<DMesh3>
        {
            // West watchtower stilts + deck
            TerrainMeshOps.CreateBox(7, 0.0, 13, 7.6, 1.6, 13.6),
            TerrainMeshOps.CreateBox(8.4, 0.0, 14.4, 9, 1.6, 15),
            TerrainMeshOps.CreateBox(7, 1.6, 13, 9, 1.9, 15),
            // East watchtower stilts + deck
            TerrainMeshOps.CreateBox(21, 1.0, 13, 21.6, 2.6, 13.6),
            TerrainMeshOps.CreateBox(22.4, 1.0, 14.4, 23, 2.6, 15),
            TerrainMeshOps.CreateBox(21, 2.6, 13, 23, 2.9, 15),
            // Crates
            TerrainMeshOps.CreateBox(5, 0.0, 8, 6, 1.0, 9),
            TerrainMeshOps.CreateBox(5, 0.0, 20, 6, 1.0, 21),
        };
        world.SetMesh(MaterialKind.Wood, TerrainMeshOps.UnionMany(woodParts, MaterialKind.Wood, "CausewayInit:Wood", log));

        var stoneParts = new List<DMesh3>
        {
            TerrainMeshOps.CreateBox(24, 1.0, 10, 25, 3.0, 13),
            TerrainMeshOps.CreateBox(24, 1.0, 16, 25, 3.0, 19),
        };
        world.SetMesh(MaterialKind.Stone, TerrainMeshOps.UnionMany(stoneParts, MaterialKind.Stone, "CausewayInit:Stone", log));

        DMesh3 waterEnv = TerrainMeshOps.CreateBox(10, -1.45, 1, 20, world.WaterLevel, 29);
        DMesh3 solidBlockers = TerrainMeshOps.UnionMany(new[] { earthFinal, ice }, MaterialKind.Water, "CausewayInit:WaterBlockers", log);
        DMesh3 water = TerrainMeshOps.ExecuteExactBoolean(waterEnv, solidBlockers, ExactMeshBoolean.Operations.Difference, MaterialKind.Water, "CausewayInit:WaterFill", log);
        world.SetMesh(MaterialKind.Water, water);
        world.ConservedWaterVolume = TerrainMeshOps.ComputeSignedVolume(water);
        return world;
    }

    private static TerrainWorld BuildSunkenSpire(int seed)
    {
        var world = new TerrainWorld();
        var log = world.Log;
        _ = new Random(seed);

        var bedrockParts = new List<DMesh3>
        {
            TerrainMeshOps.CreateBox(0, -2.5, 0, 30, -2.0, 30),
            TerrainMeshOps.CreateBox(0, -2.0, 0, 30, 2.8, 1),
            TerrainMeshOps.CreateBox(29, -2.0, 1, 30, 2.8, 30),
            TerrainMeshOps.CreateBox(0, -2.0, 1, 1, 0.6, 29),
            TerrainMeshOps.CreateBox(0, -2.0, 29, 29, 0.6, 30),
            TerrainMeshOps.CreateBox(14, -2.0, 14, 16, -0.25, 16), // Deep submerged foundation pedestal
        };
        world.SetMesh(MaterialKind.Bedrock, TerrainMeshOps.UnionMany(bedrockParts, MaterialKind.Bedrock, "SpireInit:Bedrock", log));

        // West staging shelf, eastern high ridge, sunken central moat (-1.3m), ramps & dikes
        ExactMesh earthExpr =
            ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(1, -2.0, 1, 8, 0.0, 29))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(22, -2.0, 1, 29, 1.0, 29)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(8, -2.0, 1, 22, -1.3, 29)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(11, -1.3, 11, 19, -0.20, 19)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateWedgeRamp(8, -1.3, 13, 11, 0.0, 17, RampFacing.NegX)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateWedgeRamp(19, -1.3, 13, 22, 1.0, 17, RampFacing.PosX)));

        DMesh3 earthFinal = TerrainMeshOps.EvaluateLazyExactChain(earthExpr, MaterialKind.Earth, "SpireInit:EarthLazyChain", log);
        world.SetMesh(MaterialKind.Earth, earthFinal);

        // 4 corner wooden stilts extending to clickable perimeter cells (12,12), (17,12), (12,17), (17,17)
        // plus West & East access bridges crossing the moat cleanly + crates
        var woodParts = new List<DMesh3>
        {
            TerrainMeshOps.CreateBox(12.2, -0.20, 12.2, 13.6, 2.0, 13.6),
            TerrainMeshOps.CreateBox(16.4, -0.20, 12.2, 17.8, 2.0, 13.6),
            TerrainMeshOps.CreateBox(12.2, -0.20, 16.4, 13.6, 2.0, 17.8),
            TerrainMeshOps.CreateBox(16.4, -0.20, 16.4, 17.8, 2.0, 17.8),
            TerrainMeshOps.CreateBox(7.5, -0.20, 14.0, 13.0, 0.15, 16.0),
            TerrainMeshOps.CreateBox(17.0, -0.20, 14.0, 22.5, 0.15, 16.0),
            TerrainMeshOps.CreateBox(5, 0.0, 9, 6, 1.0, 10),
            TerrainMeshOps.CreateBox(5, 0.0, 20, 6, 1.0, 21),
        };
        world.SetMesh(MaterialKind.Wood, TerrainMeshOps.UnionMany(woodParts, MaterialKind.Wood, "SpireInit:Wood", log));

        // Central Stone Spire slab sitting on the wooden stilts + flank stone cover walls
        var stoneParts = new List<DMesh3>
        {
            TerrainMeshOps.CreateBox(13.0, 2.0, 13.0, 17.0, 2.5, 17.0),
            TerrainMeshOps.CreateBox(10, -1.3, 7, 11, 0.8, 10),
            TerrainMeshOps.CreateBox(19, -1.3, 20, 20, 0.8, 23),
        };
        world.SetMesh(MaterialKind.Stone, TerrainMeshOps.UnionMany(stoneParts, MaterialKind.Stone, "SpireInit:Stone", log));

        DMesh3 waterEnv = TerrainMeshOps.CreateBox(8, -1.35, 1, 22, world.WaterLevel, 29);
        DMesh3 water = TerrainMeshOps.ExecuteExactBoolean(waterEnv, earthFinal, ExactMeshBoolean.Operations.Difference, MaterialKind.Water, "SpireInit:WaterFill", log);
        world.SetMesh(MaterialKind.Water, water);
        world.ConservedWaterVolume = TerrainMeshOps.ComputeSignedVolume(water);
        world.DrainCells.Add((15, 2));
        return world;
    }

    private static TerrainWorld BuildIronAqueductCitadel(int seed)
    {
        var world = new TerrainWorld
        {
            Width = 60,
            Depth = 60,
            WaterLevel = -0.35,
            UpperWaterLevel = 4.82,
            ExitZone = (54, 57, 27, 31)
        };
        var log = world.Log;
        var rng = new Random(seed);

        // Bedrock perimeter & foundation (60 x 60 m)
        var bedrockParts = new List<DMesh3>
        {
            TerrainMeshOps.CreateBox(0, -2.6, 0, 60, -2.0, 60),
            TerrainMeshOps.CreateBox(0, -2.0, 0, 60, 2.8, 1),
            TerrainMeshOps.CreateBox(59, -2.0, 1, 60, 6.2, 60),
            TerrainMeshOps.CreateBox(0, -2.0, 1, 1, 1.2, 59),
            TerrainMeshOps.CreateBox(0, -2.0, 59, 59, 2.8, 60),
        };
        world.SetMesh(MaterialKind.Bedrock, TerrainMeshOps.UnionMany(bedrockParts, MaterialKind.Bedrock, "CitadelInit:Bedrock", log));

        // Spatially chunked Earth sectors (0.02 m expansion gaps keep components independent for fast booleans)
        var earthSectors = new List<DMesh3>
        {
            // Zone 1: West Courtyard (Y = 0.0m, 3 sectors)
            TerrainMeshOps.CreateBox(1, -2.0, 1, 15.99, 0.0, 19.99),
            TerrainMeshOps.CreateBox(1, -2.0, 20.01, 15.99, 0.0, 39.99),
            TerrainMeshOps.CreateBox(1, -2.0, 40.01, 15.99, 0.0, 59),

            // Zone 2: Sunken Flood Canyon (Y = -1.5m) + Dry Spillway Weir (Z=30..31, Y=-0.10m)
            TerrainMeshOps.CreateBox(16.01, -2.0, 1, 33.99, -1.5, 29.99),
            TerrainMeshOps.CreateBox(16.01, -2.0, 30.01, 33.99, -0.10, 30.99),
            TerrainMeshOps.CreateBox(16.01, -2.0, 31.01, 33.99, -1.5, 59),
        };

        // Zone 4: Switchback Cliff Terraces (X = 34.01..44.99, Y = +2.0m) in 3 clean sectors
        ExactMesh northTerrace =
            ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(37.0, -2.0, 1, 44.99, 2.0, 19.99))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(34.01, -2.0, 10, 37.02, -0.10, 13)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateWedgeRamp(34.01, -0.12, 10, 37.02, 2.0, 13, RampFacing.PosX)));
        earthSectors.Add(TerrainMeshOps.EvaluateLazyExactChain(northTerrace, MaterialKind.Earth, "CitadelInit:NorthTerrace", log));

        ExactMesh centralTerrace =
            ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(37.0, -2.0, 20.01, 44.99, 2.0, 39.99))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(34.01, -2.0, 27, 37.02, -0.10, 30)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateWedgeRamp(34.01, -0.12, 27, 37.02, 2.0, 30, RampFacing.PosX)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateWedgeRamp(41.98, 1.98, 21, 44.99, 4.0, 24, RampFacing.PosX)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateWedgeRamp(41.98, 1.98, 36, 44.99, 4.0, 39, RampFacing.PosX)));
        earthSectors.Add(TerrainMeshOps.EvaluateLazyExactChain(centralTerrace, MaterialKind.Earth, "CitadelInit:CentralTerrace", log));

        ExactMesh southTerrace =
            ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(37.0, -2.0, 40.01, 44.99, 2.0, 59))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(34.01, -2.0, 47, 37.02, -0.35, 50)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateWedgeRamp(34.01, -0.37, 47, 37.02, 2.0, 50, RampFacing.PosX)));
        earthSectors.Add(TerrainMeshOps.EvaluateLazyExactChain(southTerrace, MaterialKind.Earth, "CitadelInit:SouthTerrace", log));

        // Zone 5: Upper Citadel Sanctum (X = 45.01..59, Y = +4.0m, 3 sectors)
        earthSectors.Add(TerrainMeshOps.CreateBox(45.01, -2.0, 1, 59, 4.0, 19.99));
        earthSectors.Add(TerrainMeshOps.CreateBox(45.01, -2.0, 20.01, 59, 4.0, 39.99));
        earthSectors.Add(TerrainMeshOps.CreateBox(45.01, -2.0, 40.01, 59, 4.0, 59));

        DMesh3 earthFinal = TerrainMeshOps.CombineComponents(earthSectors);
        world.SetMesh(MaterialKind.Earth, earthFinal);

        // Zone 3: Elevated Stone Aqueduct Trough (X = 16.05..44.95, Z = 17..20, Y = 3.50..4.95m)
        // with gap on South channel wall at X=24.4..25.6 filled by a destructible Wooden Sluice Gate!
        ExactMesh aqueductExpr =
            ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(16.05, 3.45, 17.0, 44.95, 3.75, 20.0))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(16.05, 3.72, 17.0, 44.95, 4.95, 17.6)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(16.05, 3.72, 19.4, 24.4, 4.95, 20.0)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(25.6, 3.72, 19.4, 44.95, 4.95, 20.0)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(16.05, 3.72, 17.5, 16.8, 4.95, 19.5)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(44.2, 3.72, 17.5, 44.95, 4.95, 19.5)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(19.0, -2.0, 17.5, 20.0, 3.48, 19.5)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(30.0, -2.0, 17.5, 31.0, 3.48, 19.5)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(37.0, 1.98, 17.5, 38.0, 3.48, 19.5)));
        DMesh3 aqueductMesh = TerrainMeshOps.EvaluateLazyExactChain(aqueductExpr, MaterialKind.Stone, "CitadelInit:Aqueduct", log);

        // Central Stone Viaduct (Z = 27..30, Y = -0.10..0.25) on Stone pillars + integrated low cover parapets
        ExactMesh viaductExpr =
            ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(15.2, -0.10, 27.0, 34.8, 0.25, 30.0))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(20.5, -2.0, 27.5, 21.5, -0.08, 29.5)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(28.5, -2.0, 27.5, 29.5, -0.08, 29.5)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(21.0, 0.22, 27.0, 23.0, 1.25, 27.4)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(26.5, 0.22, 29.6, 28.5, 1.25, 30.0)));
        DMesh3 viaductMesh = TerrainMeshOps.EvaluateLazyExactChain(viaductExpr, MaterialKind.Stone, "CitadelInit:Viaduct", log);

        // Disjoint Stone cover walls, outer gatehouse, citadel arch, and 3 Citadel Power Beacons
        var stoneParts = new List<DMesh3>
        {
            aqueductMesh,
            viaductMesh,
            // Outer Gatehouse Walls
            TerrainMeshOps.CreateBox(14.5, 0.0, 13.5, 15.5, 2.0, 16.5),
            TerrainMeshOps.CreateBox(14.5, 0.0, 22.0, 15.5, 2.2, 26.5),
            TerrainMeshOps.CreateBox(14.5, 0.0, 30.5, 15.5, 2.2, 35.0),
            TerrainMeshOps.CreateBox(14.5, 0.0, 41.0, 15.5, 2.0, 45.0),
            // Zone 4 Battlement cover
            TerrainMeshOps.CreateBox(39.0, 2.0, 25.0, 40.0, 3.5, 27.5),
            TerrainMeshOps.CreateBox(39.0, 2.0, 32.5, 40.0, 3.5, 35.0),
            // Upper Citadel Archway + 3 Power Beacons (disjoint monoliths)
            TerrainMeshOps.CreateBox(46.0, 4.0, 24.5, 47.0, 6.2, 26.5),
            TerrainMeshOps.CreateBox(46.0, 4.0, 32.5, 47.0, 6.2, 34.5),
            TerrainMeshOps.CreateBox(48.0, 4.0, 12.0, 49.0, 6.4, 13.0), // Beacon 1
            TerrainMeshOps.CreateBox(53.0, 4.0, 29.0, 54.0, 6.4, 30.0), // Beacon 2
            TerrainMeshOps.CreateBox(48.0, 4.0, 46.0, 49.0, 6.4, 47.0), // Beacon 3
        };
        world.SetMesh(MaterialKind.Stone, TerrainMeshOps.CombineComponents(stoneParts));

        world.BeaconCells.Add(new GridCoord(48, 12));
        world.BeaconCells.Add(new GridCoord(53, 29));
        world.BeaconCells.Add(new GridCoord(48, 46));

        // Destructible Aqueduct trigger cells (Wooden Sluice Gate & Stone Aqueduct piers)
        world.AqueductTriggerCells.Add(new GridCoord(25, 19));
        world.AqueductTriggerCells.Add(new GridCoord(25, 18));
        world.AqueductTriggerCells.Add(new GridCoord(19, 18));
        world.AqueductTriggerCells.Add(new GridCoord(30, 18));
        world.AqueductTriggerCells.Add(new GridCoord(37, 18));

        // Wood structures: North Timber Bridge (union deck + stilts cleanly), Aqueduct Sluice Gate + Pier, Watchtowers, Citadel Crates
        ExactMesh northBridgeExpr =
            ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(15.2, -0.08, 10.0, 34.8, 0.25, 12.0))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(20.0, -1.5, 10.2, 20.8, -0.06, 11.8)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(28.0, -1.5, 10.2, 28.8, -0.06, 11.8)));
        DMesh3 northBridgeMesh = TerrainMeshOps.EvaluateLazyExactChain(northBridgeExpr, MaterialKind.Wood, "CitadelInit:NorthBridge", log);

        var woodParts = new List<DMesh3>
        {
            northBridgeMesh,
            // Aqueduct Wooden Sluice Gate (X=24.4..25.6, Z=19.4..20.0) & pier tower underneath
            TerrainMeshOps.CreateBox(24.4, 3.76, 19.4, 25.6, 4.95, 20.0),
            TerrainMeshOps.CreateBox(24.2, -1.5, 17.5, 25.8, 3.45, 19.35),
            // West courtyard watchtowers & barricades
            TerrainMeshOps.CreateBox(7.0, 0.0, 12.0, 8.0, 1.1, 13.0),
            TerrainMeshOps.CreateBox(8.0, 0.0, 24.0, 9.0, 1.0, 25.0),
            TerrainMeshOps.CreateBox(8.0, 0.0, 34.0, 9.0, 1.0, 35.0),
            TerrainMeshOps.CreateBox(7.0, 0.0, 44.0, 8.0, 1.1, 45.0),
            // Random flanking crate in Upper Citadel
            TerrainMeshOps.CreateBox(50 + (seed % 2), 4.0, 20 + rng.Next(0, 2), 51 + (seed % 2), 5.0, 21 + rng.Next(0, 2)),
        };
        world.SetMesh(MaterialKind.Wood, TerrainMeshOps.CombineComponents(woodParts));

        // South Frozen Ice Causeway (splittable into floes!)
        DMesh3 iceSpan = TerrainMeshOps.CreateBox(16.02, -0.55, 47.0, 34.0, -0.25, 50.0);
        world.SetMesh(MaterialKind.Ice, iceSpan);

        // Lower Reservoir Water (North canyon Z=1..30) + Suspended Upper Aqueduct Water (Y=3.77..4.82m)
        DMesh3 lowerWaterEnv = TerrainMeshOps.CreateBox(16.02, -1.55, 1.05, 33.98, world.WaterLevel, 29.95);
        DMesh3 lowerBlockers = TerrainMeshOps.CombineComponents(new[] { earthFinal, world.Meshes[MaterialKind.Stone], world.Meshes[MaterialKind.Wood] });
        DMesh3 lowerWater = TerrainMeshOps.ExecuteExactBoolean(lowerWaterEnv, lowerBlockers, ExactMeshBoolean.Operations.Difference, MaterialKind.Water, "CitadelInit:LowerWaterFill", log);

        DMesh3 upperWater = TerrainMeshOps.CreateBox(16.85, 3.77, 17.65, 44.15, world.UpperWaterLevel, 19.35);
        world.UpperWaterVolume = TerrainMeshOps.ComputeSignedVolume(upperWater);
        world.ConservedWaterVolume = TerrainMeshOps.ComputeSignedVolume(lowerWater);

        world.SetMesh(MaterialKind.Water, TerrainMeshOps.CombineComponents(new[] { lowerWater, upperWater }));
        world.DrainCells.Add((15, 55));
        return world;
    }

    public static TerrainWorld BuildSkirmish(SkirmishConfig config)
    {
        int size = config.MapSize >= 56 ? 60 : (config.MapSize >= 42 ? 48 : 30);
        var world = new TerrainWorld
        {
            Width = size,
            Depth = size,
            WaterLevel = config.IncludeAqueduct ? -0.30 : TerrainWorld.DefaultWaterLevel
        };
        var log = world.Log;
        var rng = new Random(config.Seed);

        var bedrockParts = new List<DMesh3>
        {
            TerrainMeshOps.CreateBox(0, -2.5, 0, size, -2.0, size),
            TerrainMeshOps.CreateBox(0, -2.0, 0, size, 2.8, 1),
            TerrainMeshOps.CreateBox(size - 1, -2.0, 1, size, 3.4, size),
            TerrainMeshOps.CreateBox(0, -2.0, 1, 1, 0.8, size - 1),
            TerrainMeshOps.CreateBox(0, -2.0, size - 1, size - 1, 0.8, size),
        };
        world.SetMesh(MaterialKind.Bedrock, TerrainMeshOps.UnionMany(bedrockParts, MaterialKind.Bedrock, "SkirmishInit:Bedrock", log));

        double eastHeight = config.ElevationTiers >= 2 ? (config.Complexity >= 3 ? 2.0 : 1.5) : 0.5;
        int midX = size / 2;
        int channelWidth = Math.Clamp((int)Math.Round((size * 0.20) + config.WaterRatio * (size * 0.25)), 5, Math.Max(8, size / 3));
        int channelMinX = Math.Clamp(midX - channelWidth / 2, 7, size - 12);
        int channelMaxX = Math.Clamp(channelMinX + channelWidth, channelMinX + 5, size - 7);

        world.ExitZone = (size - 5, size - 3, size / 2 - 2, size / 2 + 1);

        int[] bridgeZs = Math.Clamp(config.BridgeCount, 1, 3) switch
        {
            1 => new[] { size / 2 },
            2 => new[] { size / 3, (2 * size) / 3 },
            _ => new[] { Math.Max(4, size / 5), size / 2, Math.Min(size - 6, (4 * size) / 5) }
        };

        DMesh3 earthFinal;
        if (size >= 48)
        {
            // Spatially chunk Earth into North/Center/South sectors for fast <100ms edits on large maps
            int split1 = size / 3;
            int split2 = (2 * size) / 3;

            DMesh3 eastNorth = TerrainMeshOps.EvaluateLazyExactChain(
                ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(channelMaxX + 2.0, -2.0, 1, size - 1, eastHeight, split1 - 0.01))
                    .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(channelMaxX + 0.01, -2.0, 1, channelMaxX + 2.02, -0.05, split1 - 0.01))),
                MaterialKind.Earth, "SkirmishInit:EastNorth", log);

            int rampZ0 = Math.Max(split1 + 1, size / 2 - 2);
            int rampZ1 = Math.Min(split2 - 1, size / 2 + 2);
            DMesh3 eastCenter = TerrainMeshOps.EvaluateLazyExactChain(
                ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(channelMaxX + 2.0, -2.0, split1 + 0.01, size - 1, eastHeight, split2 - 0.01))
                    .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(channelMaxX + 0.01, -2.0, split1 + 0.01, channelMaxX + 2.02, -0.05, split2 - 0.01)))
                    .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateWedgeRamp(channelMaxX + 0.01, -0.07, rampZ0, channelMaxX + 2.02, eastHeight, rampZ1, RampFacing.PosX))),
                MaterialKind.Earth, "SkirmishInit:EastCenter", log);

            DMesh3 eastSouth = TerrainMeshOps.EvaluateLazyExactChain(
                ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(channelMaxX + 2.0, -2.0, split2 + 0.01, size - 1, eastHeight, size - 1))
                    .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(channelMaxX + 0.01, -2.0, split2 + 0.01, channelMaxX + 2.02, -0.05, size - 1))),
                MaterialKind.Earth, "SkirmishInit:EastSouth", log);

            var sectors = new List<DMesh3>
            {
                TerrainMeshOps.CreateBox(1, -2.0, 1, channelMinX - 0.01, 0.0, split1 - 0.01),
                TerrainMeshOps.CreateBox(1, -2.0, split1 + 0.01, channelMinX - 0.01, 0.0, split2 - 0.01),
                TerrainMeshOps.CreateBox(1, -2.0, split2 + 0.01, channelMinX - 0.01, 0.0, size - 1),
                TerrainMeshOps.CreateBox(channelMinX + 0.01, -2.0, 1, channelMaxX - 0.01, -1.35, split1 - 0.01),
                TerrainMeshOps.CreateBox(channelMinX + 0.01, -2.0, split1 + 0.01, channelMaxX - 0.01, -0.10, split1 + 1.0),
                TerrainMeshOps.CreateBox(channelMinX + 0.01, -2.0, split1 + 1.02, channelMaxX - 0.01, -1.35, size - 1),
                eastNorth,
                eastCenter,
                eastSouth,
            };
            earthFinal = TerrainMeshOps.CombineComponents(sectors);
        }
        else
        {
            ExactMesh earthExpr =
                ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(1, -2.0, 1, channelMinX, 0.0, size - 1))
                    .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(channelMaxX, -2.0, 1, size - 1, eastHeight, size - 1)))
                    .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(channelMinX, -2.0, 1, channelMaxX, -1.25, size - 1)))
                    .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateWedgeRamp(channelMaxX - 2, -0.1, size / 2 - 2, channelMaxX + 0.5, eastHeight, size / 2 + 1, RampFacing.PosX)));
            earthFinal = TerrainMeshOps.EvaluateLazyExactChain(earthExpr, MaterialKind.Earth, "SkirmishInit:Earth", log);
        }
        world.SetMesh(MaterialKind.Earth, earthFinal);

        var woodParts = new List<DMesh3>();
        foreach (int bz in bridgeZs)
        {
            double bTop = eastHeight >= 1.9 ? 0.90 : (eastHeight > 1.0 ? 0.55 : 0.25);
            double maxX = size >= 48 ? channelMaxX + 2.2 : channelMaxX + 0.6;
            woodParts.Add(TerrainMeshOps.CreateBox(channelMinX - 0.6, -0.05, bz, maxX, bTop, bz + 2.0));
        }

        var usedCrateCells = new HashSet<(int X, int Z)>();
        for (int c = 0; c < Math.Min(8, 3 + config.Complexity * 2); c++)
        {
            for (int attempt = 0; attempt < 25; attempt++)
            {
                int cx = rng.Next(4, Math.Max(5, channelMinX - 1));
                int cz = rng.Next(4, size - 5);
                if (cz >= size / 2 - 3 && cz <= size / 2 + 3) continue;
                if (bridgeZs.Any(bz => cz >= bz - 1 && cz <= bz + 2)) continue;
                if (usedCrateCells.Any(p => Math.Abs(p.X - cx) <= 1 && Math.Abs(p.Z - cz) <= 1)) continue;
                usedCrateCells.Add((cx, cz));
                woodParts.Add(TerrainMeshOps.CreateBox(cx, 0.0, cz, cx + 1, 1.0, cz + 1));
                break;
            }
        }
        world.SetMesh(MaterialKind.Wood, TerrainMeshOps.CombineComponents(woodParts));

        var stoneParts = new List<DMesh3>();
        if (config.Objective is MissionObjective.DestroyStoneBeacons or MissionObjective.SiegeCitadel)
        {
            int bx = size - 8;
            int bz1 = Math.Max(5, size / 3 - 1);
            int bz2 = Math.Min(size - 6, (2 * size) / 3);
            stoneParts.Add(TerrainMeshOps.CreateBox(bx, eastHeight, bz1, bx + 1, eastHeight + 2.2, bz1 + 1));
            stoneParts.Add(TerrainMeshOps.CreateBox(bx, eastHeight, bz2, bx + 1, eastHeight + 2.2, bz2 + 1));
            world.BeaconCells.Add(new GridCoord(bx, bz1));
            world.BeaconCells.Add(new GridCoord(bx, bz2));
        }
        for (int p = 0; p < 2; p++)
        {
            int sx = rng.Next(channelMaxX + 3, Math.Max(channelMaxX + 4, size - 9));
            int sz = Math.Clamp(5 + p * (size / 2), 4, size - 7);
            if (world.BeaconCells.Any(b => Math.Abs(b.X - sx) <= 2 && Math.Abs(b.Z - sz) <= 3))
                continue;
            stoneParts.Add(TerrainMeshOps.CreateBox(sx, eastHeight, sz, sx + 1, eastHeight + 1.8, sz + 2));
        }

        DMesh3? skirmishUpperWater = null;
        if (config.IncludeAqueduct && size >= 48)
        {
            int aqZ = size / 4;
            int sluiceX = midX;
            ExactMesh aq =
                ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(channelMinX, 3.3, aqZ, channelMaxX + 2, 3.6, aqZ + 3))
                    .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(channelMinX, 3.55, aqZ, channelMaxX + 2, 4.6, aqZ + 0.55)))
                    .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(channelMinX, 3.55, aqZ + 2.45, sluiceX - 0.5, 4.6, aqZ + 3)))
                    .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(sluiceX + 0.5, 3.55, aqZ + 2.45, channelMaxX + 2, 4.6, aqZ + 3)))
                    .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(channelMinX, 3.55, aqZ + 0.45, channelMinX + 0.6, 4.6, aqZ + 2.55)))
                    .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(channelMaxX + 1.4, 3.55, aqZ + 0.45, channelMaxX + 2, 4.6, aqZ + 2.55)))
                    .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(sluiceX - 0.5, -2.0, aqZ + 0.8, sluiceX + 0.5, 3.35, aqZ + 2.2)));
            stoneParts.Add(TerrainMeshOps.EvaluateLazyExactChain(aq, MaterialKind.Stone, "SkirmishInit:Aqueduct", log));
            skirmishUpperWater = TerrainMeshOps.CreateBox(channelMinX + 0.65, 3.62, aqZ + 0.60, channelMaxX + 1.35, 4.45, aqZ + 2.40);
            world.UpperWaterLevel = 4.45;
            world.UpperWaterVolume = TerrainMeshOps.ComputeSignedVolume(skirmishUpperWater);
            world.AqueductTriggerCells.Add(new GridCoord(sluiceX, aqZ + 1));
            world.AqueductTriggerCells.Add(new GridCoord(sluiceX, aqZ + 2));
        }

        if (stoneParts.Count > 0)
            world.SetMesh(MaterialKind.Stone, TerrainMeshOps.CombineComponents(stoneParts));

        int lowerEndZ = size >= 48 ? size / 3 : size - 1;
        DMesh3 waterEnv = TerrainMeshOps.CreateBox(channelMinX + 0.02, -1.40, 1.05, channelMaxX - 0.02, world.WaterLevel, lowerEndZ - 0.05);
        DMesh3 lowerWater = TerrainMeshOps.ExecuteExactBoolean(waterEnv, earthFinal, ExactMeshBoolean.Operations.Difference, MaterialKind.Water, "SkirmishInit:WaterFill", log);
        world.ConservedWaterVolume = TerrainMeshOps.ComputeSignedVolume(lowerWater);
        if (skirmishUpperWater != null)
            world.SetMesh(MaterialKind.Water, TerrainMeshOps.CombineComponents(new[] { lowerWater, skirmishUpperWater }));
        else
            world.SetMesh(MaterialKind.Water, lowerWater);
        world.DrainCells.Add((channelMinX + 1, 2));
        return world;
    }

    public static bool IsExitCell(int gx, int gz, ArenaPreset preset = ArenaPreset.TimberGorge)
    {
        var ez = GetExitZone(preset);
        return gx >= ez.MinX && gx <= ez.MaxX && gz >= ez.MinZ && gz <= ez.MaxZ;
    }
}
