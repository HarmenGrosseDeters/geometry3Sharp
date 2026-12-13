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
    IronAqueductCitadel = 5,
    SpireCavern = 6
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
            ArenaPreset.SpireCavern => BuildSpireCavern(seed),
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
        ArenaPreset.SpireCavern => (36, 38, 18, 21),
        _ => DefaultExitZone
    };

    public static MissionObjective GetObjective(ArenaPreset preset) => preset switch
    {
        ArenaPreset.FloodedQuarry => MissionObjective.DestroyStoneBeacons,
        ArenaPreset.SunkenSpire => MissionObjective.DefeatColossus,
        ArenaPreset.IronAqueductCitadel => MissionObjective.SiegeCitadel,
        ArenaPreset.SpireCavern => MissionObjective.SiegeCitadel,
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
        DMesh3 bedrock = TerrainMeshOps.UnionMany(bedrockParts, MaterialKind.Bedrock, "ArenaInit:Bedrock", log);

        ExactMesh earthExpr =
            ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(1, -2.0, 1, 17, 0.0, 29))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(17, -2.0, 1, 29, 2.0, 29)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateWedgeRamp(14, 0.0, 21, 17, 2.0, 24, RampFacing.PosX)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateWedgeRamp(4.5, 0.0, 12, 7.5, 2.0, 14, RampFacing.PosX)))
                .Difference(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(8, -1.2, 9, 16, 0.5, 17)))
                .Difference(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(4, -1.0, 15, 7, 0.5, 17)));

        DMesh3 earthFinal = TerrainMeshOps.EvaluateLazyExactChain(earthExpr, MaterialKind.Earth, "ArenaInit:EarthLazyChain", log);

        var stoneParts = new List<DMesh3>
        {
            TerrainMeshOps.CreateBox(17, 2.0, 4, 18, 4.0, 11),
            TerrainMeshOps.CreateBox(17, 2.0, 15, 18, 4.0, 20),
            TerrainMeshOps.CreateBox(20, 2.0, 11, 21, 4.2, 12),
            TerrainMeshOps.CreateBox(23, 2.0, 11, 24, 4.2, 12),
            TerrainMeshOps.CreateBox(20, 4.2, 11, 24, 5.2, 12),
        };
        DMesh3 stone = TerrainMeshOps.UnionMany(stoneParts, MaterialKind.Stone, "ArenaInit:Stone", log);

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
        DMesh3 wood = TerrainMeshOps.UnionMany(woodParts, MaterialKind.Wood, "ArenaInit:Wood", log);

        world.BedrockClipMesh = bedrock;
        world.SetSolidTerrain(TerrainMeshOps.UnionMultiMaterialExactChain(
            new[]
            {
                (bedrock, MaterialKind.Bedrock),
                (earthFinal, MaterialKind.Earth),
                (stone, MaterialKind.Stone),
                (wood, MaterialKind.Wood),
            },
            "ArenaInit:SolidTerrain",
            log));

        DMesh3 waterEnvelope = TerrainMeshOps.CreateBox(8, -1.25, 9, 16, world.WaterLevel, 17);
        DMesh3 water = RequireBoolean(TerrainMeshOps.ExecuteExactBoolean(waterEnvelope, world.SolidTerrain, ExactMeshBoolean.Operations.Difference, MaterialKind.Water, "ArenaInit:WaterFill", log), "ArenaInit:WaterFill");
        world.SetWaterMesh(water);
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
        DMesh3 bedrock = TerrainMeshOps.UnionMany(bedrockParts, MaterialKind.Bedrock, "QuarryInit:Bedrock", log);

        // Elevated Earth rim + sunken central quarry (-1.3m) + twin water reservoirs separated by 1m dikes
        ExactMesh earthExpr =
            ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(1, -2.0, 1, 29, 1.5, 29))
                .Difference(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(11, -1.3, 8, 19, 2.0, 22)))
                .Difference(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(7, -1.3, 3, 14, 2.0, 7)))
                .Difference(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(16, -1.3, 23, 23, 2.0, 27)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateWedgeRamp(11, -1.3, 14, 14, 1.5, 16, RampFacing.NegX)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateWedgeRamp(16, -1.3, 14, 19, 1.5, 16, RampFacing.PosX)));

        DMesh3 earthFinal = TerrainMeshOps.EvaluateLazyExactChain(earthExpr, MaterialKind.Earth, "QuarryInit:EarthLazyChain", log);

        // Two target Stone Beacons inside the quarry + cover walls
        var stoneParts = new List<DMesh3>
        {
            TerrainMeshOps.CreateBox(15, -1.3, 9, 16, 1.0, 10),   // Beacon 1
            TerrainMeshOps.CreateBox(15, -1.3, 20, 16, 1.0, 21),  // Beacon 2
            TerrainMeshOps.CreateBox(9, 1.5, 9, 10, 3.2, 13),
            TerrainMeshOps.CreateBox(20, 1.5, 17, 21, 3.2, 21),
        };
        DMesh3 stone = TerrainMeshOps.UnionMany(stoneParts, MaterialKind.Stone, "QuarryInit:Stone", log);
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
        DMesh3 wood = TerrainMeshOps.UnionMany(woodParts, MaterialKind.Wood, "QuarryInit:Wood", log);

        world.BedrockClipMesh = bedrock;
        world.SetSolidTerrain(TerrainMeshOps.UnionMultiMaterialExactChain(
            new[]
            {
                (bedrock, MaterialKind.Bedrock),
                (earthFinal, MaterialKind.Earth),
                (stone, MaterialKind.Stone),
                (wood, MaterialKind.Wood),
            },
            "QuarryInit:SolidTerrain",
            log));

        DMesh3 waterEnv = TerrainMeshOps.UnionMany(new[]
        {
            TerrainMeshOps.CreateBox(7, -1.35, 3, 14, world.WaterLevel, 7),
            TerrainMeshOps.CreateBox(16, -1.35, 23, 23, world.WaterLevel, 27),
        }, MaterialKind.Water, "QuarryInit:WaterEnv", log);

        DMesh3 water = RequireBoolean(TerrainMeshOps.ExecuteExactBoolean(waterEnv, world.SolidTerrain, ExactMeshBoolean.Operations.Difference, MaterialKind.Water, "QuarryInit:WaterFill", log), "QuarryInit:WaterFill");
        world.SetWaterMesh(water);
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
        DMesh3 bedrock = TerrainMeshOps.UnionMany(bedrockParts, MaterialKind.Bedrock, "CausewayInit:Bedrock", log);

        ExactMesh earthExpr =
            ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(1, -2.0, 1, 10, 0.0, 29))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(20, -2.0, 1, 29, 1.0, 29)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(10, -2.0, 1, 20, -1.4, 29)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateWedgeRamp(19, -0.15, 7, 20.5, 1.0, 10, RampFacing.PosX)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateWedgeRamp(19, -0.15, 19, 20.5, 1.0, 22, RampFacing.PosX)));

        DMesh3 earthFinal = TerrainMeshOps.EvaluateLazyExactChain(earthExpr, MaterialKind.Earth, "CausewayInit:EarthLazyChain", log);

        // Pre-frozen Ice causeway spans across the river (flush with banks)
        DMesh3 ice = TerrainMeshOps.UnionMany(new[]
        {
            TerrainMeshOps.CreateBox(10, -0.50, 7, 19.2, world.WaterLevel, 10),
            TerrainMeshOps.CreateBox(10, -0.50, 19, 19.2, world.WaterLevel, 22),
        }, MaterialKind.Ice, "CausewayInit:Ice", log);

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
        DMesh3 wood = TerrainMeshOps.UnionMany(woodParts, MaterialKind.Wood, "CausewayInit:Wood", log);

        var stoneParts = new List<DMesh3>
        {
            TerrainMeshOps.CreateBox(24, 1.0, 10, 25, 3.0, 13),
            TerrainMeshOps.CreateBox(24, 1.0, 16, 25, 3.0, 19),
        };
        DMesh3 stone = TerrainMeshOps.UnionMany(stoneParts, MaterialKind.Stone, "CausewayInit:Stone", log);

        world.BedrockClipMesh = bedrock;
        world.SetSolidTerrain(TerrainMeshOps.UnionMultiMaterialExactChain(
            new[]
            {
                (bedrock, MaterialKind.Bedrock),
                (earthFinal, MaterialKind.Earth),
                (stone, MaterialKind.Stone),
                (wood, MaterialKind.Wood),
                (ice, MaterialKind.Ice),
            },
            "CausewayInit:SolidTerrain",
            log));

        DMesh3 waterEnv = TerrainMeshOps.CreateBox(10, -1.45, 1, 20, world.WaterLevel, 29);
        DMesh3 water = RequireBoolean(TerrainMeshOps.ExecuteExactBoolean(waterEnv, world.SolidTerrain, ExactMeshBoolean.Operations.Difference, MaterialKind.Water, "CausewayInit:WaterFill", log), "CausewayInit:WaterFill");
        world.SetWaterMesh(water);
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
        DMesh3 bedrock = TerrainMeshOps.UnionMany(bedrockParts, MaterialKind.Bedrock, "SpireInit:Bedrock", log);

        // West staging shelf, eastern high ridge, sunken central moat (-1.3m), ramps & dikes
        ExactMesh earthExpr =
            ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(1, -2.0, 1, 8, 0.0, 29))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(22, -2.0, 1, 29, 1.0, 29)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(8, -2.0, 1, 22, -1.3, 29)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(11, -1.3, 11, 19, -0.20, 19)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateWedgeRamp(8, -1.3, 13, 11, 0.0, 17, RampFacing.NegX)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateWedgeRamp(19, -1.3, 13, 22, 1.0, 17, RampFacing.PosX)));

        DMesh3 earthFinal = TerrainMeshOps.EvaluateLazyExactChain(earthExpr, MaterialKind.Earth, "SpireInit:EarthLazyChain", log);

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
        DMesh3 wood = TerrainMeshOps.UnionMany(woodParts, MaterialKind.Wood, "SpireInit:Wood", log);

        // Central Stone Spire slab sitting on the wooden stilts + flank stone cover walls
        var stoneParts = new List<DMesh3>
        {
            TerrainMeshOps.CreateBox(13.0, 2.0, 13.0, 17.0, 2.5, 17.0),
            TerrainMeshOps.CreateBox(10, -1.3, 7, 11, 0.8, 10),
            TerrainMeshOps.CreateBox(19, -1.3, 20, 20, 0.8, 23),
        };
        DMesh3 stone = TerrainMeshOps.UnionMany(stoneParts, MaterialKind.Stone, "SpireInit:Stone", log);

        world.BedrockClipMesh = bedrock;
        world.SetSolidTerrain(TerrainMeshOps.UnionMultiMaterialExactChain(
            new[]
            {
                (bedrock, MaterialKind.Bedrock),
                (earthFinal, MaterialKind.Earth),
                (stone, MaterialKind.Stone),
                (wood, MaterialKind.Wood),
            },
            "SpireInit:SolidTerrain",
            log));

        DMesh3 waterEnv = TerrainMeshOps.CreateBox(8, -1.35, 1, 22, world.WaterLevel, 29);
        DMesh3 water = RequireBoolean(TerrainMeshOps.ExecuteExactBoolean(waterEnv, world.SolidTerrain, ExactMeshBoolean.Operations.Difference, MaterialKind.Water, "SpireInit:WaterFill", log), "SpireInit:WaterFill");
        world.SetWaterMesh(water);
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
        DMesh3 bedrock = TerrainMeshOps.UnionMany(bedrockParts, MaterialKind.Bedrock, "CitadelInit:Bedrock", log);

        // Flush Earth zones merged with ExactMesh.Union (zero hairline expansion gaps)
        var earthParts = new List<DMesh3>
        {
            // Zone 1: West Courtyard (Y = 0.0m)
            TerrainMeshOps.CreateBox(1, -2.0, 1, 16.0, 0.0, 59),

            // Zone 2: Sunken Flood Canyon (Y = -1.5m) + Dry Spillway Weir (Z=30.2..31.2, Y=-0.10m, offset past RampCBase at Z=30)
            TerrainMeshOps.CreateBox(16.0, -2.0, 1, 34.0, -1.5, 30.2),
            TerrainMeshOps.CreateBox(16.0, -2.0, 30.2, 34.0, -0.10, 31.2),
            TerrainMeshOps.CreateBox(16.0, -2.0, 31.2, 34.0, -1.5, 59),

            // Zone 4: Switchback Cliff Terraces (X = 34..45, Y = +2.0m) + ramps
            TerrainMeshOps.CreateBox(37.0, -2.0, 1, 45.0, 2.0, 59),
            TerrainMeshOps.CreateBox(34.0, -2.0, 10, 37.0, -0.10, 13),
            TerrainMeshOps.CreateWedgeRamp(34.0, -0.10, 10, 37.0, 2.0, 13, RampFacing.PosX),
            TerrainMeshOps.CreateBox(34.0, -2.0, 27, 37.0, -0.10, 30),
            TerrainMeshOps.CreateWedgeRamp(34.0, -0.10, 27, 37.0, 2.0, 30, RampFacing.PosX),
            TerrainMeshOps.CreateWedgeRamp(42.0, 2.0, 21, 45.0, 4.0, 24, RampFacing.PosX),
            TerrainMeshOps.CreateWedgeRamp(42.0, 2.0, 36, 45.0, 4.0, 39, RampFacing.PosX),
            TerrainMeshOps.CreateBox(34.0, -2.0, 47, 37.0, -0.25, 50),
            TerrainMeshOps.CreateWedgeRamp(34.0, -0.25, 47, 37.0, 2.0, 50, RampFacing.PosX),

            // Zone 5: Upper Citadel Sanctum (X = 45..59, Y = +4.0m)
            TerrainMeshOps.CreateBox(45.0, -2.0, 1, 59, 4.0, 59),
        };
        DMesh3 earthFinal = TerrainMeshOps.UnionMany(earthParts, MaterialKind.Earth, "CitadelInit:Earth", log);

        // Zone 3: Elevated Stone Aqueduct Trough (X = 16..45, Z = 17..20, Y = 3.50..4.95m)
        // with gap on South channel wall at X=24.4..25.6 filled by a destructible Wooden Sluice Gate!
        ExactMesh aqueductExpr =
            ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(16.0, 3.45, 17.0, 45.0, 3.75, 20.0))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(16.0, 3.72, 17.0, 45.0, 4.95, 17.6)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(16.0, 3.72, 19.4, 24.4, 4.95, 20.0)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(25.6, 3.72, 19.4, 45.0, 4.95, 20.0)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(16.0, 3.72, 17.5, 16.8, 4.95, 19.5)))
                .Union(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(44.2, 3.72, 17.5, 45.0, 4.95, 19.5)))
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

        // Stone cover walls, outer gatehouse, citadel arch, and 3 Citadel Power Beacons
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
            // Upper Citadel Archway + 3 Power Beacons
            TerrainMeshOps.CreateBox(46.0, 4.0, 24.5, 47.0, 6.2, 26.5),
            TerrainMeshOps.CreateBox(46.0, 4.0, 32.5, 47.0, 6.2, 34.5),
            TerrainMeshOps.CreateBox(48.0, 4.0, 12.0, 49.0, 6.4, 13.0), // Beacon 1
            TerrainMeshOps.CreateBox(53.0, 4.0, 29.0, 54.0, 6.4, 30.0), // Beacon 2
            TerrainMeshOps.CreateBox(48.0, 4.0, 46.0, 49.0, 6.4, 47.0), // Beacon 3
        };
        DMesh3 stoneFinal = TerrainMeshOps.UnionMany(stoneParts, MaterialKind.Stone, "CitadelInit:Stone", log);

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
            // Aqueduct Wooden Sluice Gate (X=24.4..25.6, Z=19.42..19.98, Y=3.75..4.90) & pier tower underneath
            TerrainMeshOps.CreateBox(24.4, 3.75, 19.42, 25.6, 4.90, 19.98),
            TerrainMeshOps.CreateBox(24.2, -1.5, 17.5, 25.8, 3.45, 19.4),
            // West courtyard watchtowers & barricades
            TerrainMeshOps.CreateBox(7.0, 0.0, 12.0, 8.0, 1.1, 13.0),
            TerrainMeshOps.CreateBox(8.0, 0.0, 24.0, 9.0, 1.0, 25.0),
            TerrainMeshOps.CreateBox(8.0, 0.0, 34.0, 9.0, 1.0, 35.0),
            TerrainMeshOps.CreateBox(7.0, 0.0, 44.0, 8.0, 1.1, 45.0),
            // Random flanking crate in Upper Citadel
            TerrainMeshOps.CreateBox(50 + (seed % 2), 4.0, 20 + rng.Next(0, 2), 51 + (seed % 2), 5.0, 21 + rng.Next(0, 2)),
        };
        DMesh3 woodFinal = TerrainMeshOps.UnionMany(woodParts, MaterialKind.Wood, "CitadelInit:Wood", log);

        // South Frozen Ice Causeway (flush with X=16 and X=34 canyon banks, splittable into floes!)
        DMesh3 iceSpan = TerrainMeshOps.CreateBox(16.0, -0.55, 47.0, 34.0, -0.25, 50.0);

        world.BedrockClipMesh = bedrock;
        world.SetSolidTerrain(TerrainMeshOps.UnionMultiMaterialExactChain(
            new[]
            {
                (bedrock, MaterialKind.Bedrock),
                (earthFinal, MaterialKind.Earth),
                (stoneFinal, MaterialKind.Stone),
                (woodFinal, MaterialKind.Wood),
                (iceSpan, MaterialKind.Ice),
            },
            "CitadelInit:SolidTerrain",
            log));

        // Lower Reservoir Water (North canyon Z=1..30.2) + Suspended Upper Aqueduct Water (Y=3.77..4.82m)
        DMesh3 lowerWaterEnv = TerrainMeshOps.CreateBox(16.0, -1.55, 1.0, 34.0, world.WaterLevel, 30.2);
        DMesh3 lowerWater = RequireBoolean(TerrainMeshOps.ExecuteExactBoolean(lowerWaterEnv, world.SolidTerrain, ExactMeshBoolean.Operations.Difference, MaterialKind.Water, "CitadelInit:LowerWaterFill", log), "CitadelInit:LowerWaterFill");

        DMesh3 upperWater = TerrainMeshOps.CreateBox(16.85, 3.77, 17.65, 44.15, world.UpperWaterLevel, 19.35);
        world.UpperWaterVolume = TerrainMeshOps.ComputeSignedVolume(upperWater);
        world.ConservedWaterVolume = TerrainMeshOps.ComputeSignedVolume(lowerWater);

        world.SetWaterMesh(TerrainMeshOps.UnionMany(new[] { lowerWater, upperWater }, MaterialKind.Water, "CitadelInit:WaterCombine", log));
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
        DMesh3 bedrock = TerrainMeshOps.UnionMany(bedrockParts, MaterialKind.Bedrock, "SkirmishInit:Bedrock", log);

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
            int split1 = size / 3;
            int rampZ0 = Math.Max(split1 + 2, size / 2 - 2);
            int rampZ1 = Math.Min((2 * size) / 3 - 1, size / 2 + 2);
            var earthParts = new List<DMesh3>
            {
                TerrainMeshOps.CreateBox(1, -2.0, 1, channelMinX, 0.0, size - 1),
                TerrainMeshOps.CreateBox(channelMinX, -2.0, 1, channelMaxX, -1.35, split1),
                TerrainMeshOps.CreateBox(channelMinX, -2.0, split1, channelMaxX, -0.10, split1 + 1.0),
                TerrainMeshOps.CreateBox(channelMinX, -2.0, split1 + 1.0, channelMaxX, -1.35, size - 1),
                TerrainMeshOps.CreateBox(channelMaxX, -2.0, 1, channelMaxX + 2.0, -0.05, size - 1),
                TerrainMeshOps.CreateBox(channelMaxX + 2.0, -2.0, 1, size - 1, eastHeight, size - 1),
                TerrainMeshOps.CreateWedgeRamp(channelMaxX, -0.05, rampZ0, channelMaxX + 2.0, eastHeight, rampZ1, RampFacing.PosX),
            };
            earthFinal = TerrainMeshOps.UnionMany(earthParts, MaterialKind.Earth, "SkirmishInit:Earth", log);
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
        DMesh3 woodFinal = woodParts.Count > 0
            ? TerrainMeshOps.UnionMany(woodParts, MaterialKind.Wood, "SkirmishInit:Wood", log)
            : new DMesh3();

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

        DMesh3 stoneFinal = stoneParts.Count > 0
            ? TerrainMeshOps.UnionMany(stoneParts, MaterialKind.Stone, "SkirmishInit:Stone", log)
            : new DMesh3();

        world.BedrockClipMesh = bedrock;
        world.SetSolidTerrain(TerrainMeshOps.UnionMultiMaterialExactChain(
            new[]
            {
                (bedrock, MaterialKind.Bedrock),
                (earthFinal, MaterialKind.Earth),
                (stoneFinal, MaterialKind.Stone),
                (woodFinal, MaterialKind.Wood),
            },
            "SkirmishInit:SolidTerrain",
            log));

        int lowerEndZ = size >= 48 ? size / 3 : size - 1;
        DMesh3 waterEnv = TerrainMeshOps.CreateBox(channelMinX, -1.40, 1.0, channelMaxX, world.WaterLevel, lowerEndZ);
        DMesh3 lowerWater = RequireBoolean(TerrainMeshOps.ExecuteExactBoolean(waterEnv, world.SolidTerrain, ExactMeshBoolean.Operations.Difference, MaterialKind.Water, "SkirmishInit:WaterFill", log), "SkirmishInit:WaterFill");
        world.ConservedWaterVolume = TerrainMeshOps.ComputeSignedVolume(lowerWater);
        if (skirmishUpperWater != null)
            world.SetWaterMesh(TerrainMeshOps.UnionMany(new[] { lowerWater, skirmishUpperWater }, MaterialKind.Water, "SkirmishInit:WaterCombine", log));
        else
            world.SetWaterMesh(lowerWater);
        world.DrainCells.Add((channelMinX + 1, 2));
        return world;
    }

    /// <summary>
    /// 40x40 m multi-floor vertical arena (-6.0 m flooded catacomb -> +18.0 m bell tower = 24 m total relief)
    /// featuring under-walkable Stone Viaduct, Rock Cliff Tunnel, Thin-Crust Sinkholes, Thermal Geysers,
    /// perched Rockfall Boulders, Oil Slicks, and toppling Stone Obelisks.
    /// </summary>
    private static TerrainWorld BuildSpireCavern(int seed)
    {
        var world = new TerrainWorld
        {
            Width = 40,
            Depth = 40,
            WaterLevel = -4.20,
            ExitZone = (36, 38, 18, 21)
        };
        var log = world.Log;
        _ = seed;

        var bedrockParts = new List<DMesh3>
        {
            TerrainMeshOps.CreateBox(0, -6.5, 0, 40, -6.0, 40),
            TerrainMeshOps.CreateBox(0, -6.0, 0, 40, 2.0, 1),
            TerrainMeshOps.CreateBox(39, -6.0, 1, 40, 19.2, 40),
            TerrainMeshOps.CreateBox(0, -6.0, 1, 1, 1.5, 39),
            TerrainMeshOps.CreateBox(0, -6.0, 39, 39, 2.0, 40),
        };
        DMesh3 bedrock = TerrainMeshOps.UnionMany(bedrockParts, MaterialKind.Bedrock, "SpireCavernInit:Bedrock", log);

        // Tier 3 cliff block with walk-through Rock Tunnel (X=21..28, Z=18..22, Y=4.0..7.0 -> 3.0m headroom, +9.0m plateau overhead)
        ExactMesh cliffWithTunnel =
            ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(21.0, 0.0, 8.0, 28.0, 9.0, 32.0))
                .Difference(ExactMesh.FromDMesh(TerrainMeshOps.CreateBox(20.9, 4.0, 18.0, 28.1, 7.0, 22.0)));
        DMesh3 cliffMesh = TerrainMeshOps.EvaluateLazyExactChain(cliffWithTunnel, MaterialKind.Earth, "SpireCavernInit:CliffTunnel", log);

        var earthParts = new List<DMesh3>
        {
            // Tier 1: West Plaza (Y=0.0) & East Terraces (Y=0.0)
            TerrainMeshOps.CreateBox(1, -6.0, 1, 11.0, 0.0, 39),
            TerrainMeshOps.CreateBox(21.0, -6.0, 1, 39, 0.0, 39),

            // West Ramp up to +4.0m Stone Viaduct (overlaps Z=16..19 cleanly onto Viaduct Z=17..23)
            TerrainMeshOps.CreateWedgeRamp(6.0, 0.0, 16.0, 11.0, 4.0, 19.0, RampFacing.PosX),

            // Thin-Crust Sinkhole bridge over the -6.0m catacomb abyss (X=11..14, Z=12..14, 0.30m thick)
            TerrainMeshOps.CreateBox(11.0, -0.30, 12.0, 14.0, 0.0, 14.0),

            cliffMesh,

            // Tier 2 Sunken Courtyard (X=28..31, Z=8..32, Y=0.0..4.0) receiving tunnel exit + South Switchback Ramp (+4 -> +9m)
            TerrainMeshOps.CreateBox(28.0, 0.0, 8.0, 31.0, 4.0, 32.0),
            TerrainMeshOps.CreateWedgeRamp(25.0, 4.0, 24.0, 30.0, 9.0, 27.0, RampFacing.NegX),

            // Tier 4 Hanging Citadel Balcony (+14.0m) + Ramp (+9 -> +14m)
            TerrainMeshOps.CreateBox(31.0, 0.0, 8.0, 36.0, 14.0, 32.0),
            TerrainMeshOps.CreateBox(28.0, 4.0, 10.0, 31.0, 9.0, 13.0),
            TerrainMeshOps.CreateWedgeRamp(26.5, 9.0, 10.0, 31.5, 14.0, 13.0, RampFacing.PosX),

            // Tier 5 Bell Tower Summit (+18.0m, 24m total relief above -6.0m floor) + Summit Ramp (+14 -> +18m)
            TerrainMeshOps.CreateBox(36.0, 0.0, 15.0, 39.0, 18.0, 25.0),
            TerrainMeshOps.CreateWedgeRamp(32.0, 14.0, 16.0, 36.2, 18.0, 19.0, RampFacing.PosX),
        };
        DMesh3 earthFinal = TerrainMeshOps.UnionMany(earthParts, MaterialKind.Earth, "SpireCavernInit:Earth", log);

        // Tier 2 Under-Walkable Stone Viaduct (+4.0m, Y=3.6..4.0 leaving 3.6m clear headroom underneath)
        // + Viaduct piers + 2 Toppling Stone Obelisks (1x1x4.5m) + 2 Stone Beacons on Tier 4 (+14.0m)
        var stoneParts = new List<DMesh3>
        {
            TerrainMeshOps.CreateBox(9.0, 3.6, 17.0, 21.0, 4.0, 23.0),
            TerrainMeshOps.CreateBox(13.5, -6.0, 17.5, 14.5, 3.6, 19.0),
            TerrainMeshOps.CreateBox(17.5, -6.0, 21.0, 18.5, 3.6, 22.5),
            // Two slender toppling obelisks
            TerrainMeshOps.CreateBox(19.5, 0.0, 10.5, 20.5, 4.5, 11.5),
            TerrainMeshOps.CreateBox(29.0, 9.0, 28.0, 30.0, 13.5, 29.0),
            // Two Citadel Beacons on Tier 4 (+14.0m)
            TerrainMeshOps.CreateBox(33.0, 14.0, 10.0, 34.0, 16.4, 11.0),
            TerrainMeshOps.CreateBox(33.0, 14.0, 28.0, 34.0, 16.4, 29.0),
        };
        DMesh3 stoneFinal = TerrainMeshOps.UnionMany(stoneParts, MaterialKind.Stone, "SpireCavernInit:Stone", log);
        world.BeaconCells.Add(new GridCoord(33, 10));
        world.BeaconCells.Add(new GridCoord(33, 28));

        // Wood Gorge Bridge (Z=25..27, Y=0.0..0.35) + Perched Boulder Chock posts on Tier 3 ridge (X=21..22, Y=9.0..9.8)
        var woodParts = new List<DMesh3>
        {
            TerrainMeshOps.CreateBox(10.5, 0.0, 25.0, 21.5, 0.35, 27.0),
            TerrainMeshOps.CreateBox(21.0, 9.0, 14.0, 22.0, 9.8, 15.0),
            TerrainMeshOps.CreateBox(21.0, 9.0, 22.5, 22.0, 9.8, 23.5),
            TerrainMeshOps.CreateBox(5.0, 0.0, 21.0, 6.0, 1.0, 22.0),
            TerrainMeshOps.CreateBox(5.0, 0.0, 15.0, 6.0, 1.0, 16.0),
        };
        DMesh3 woodFinal = TerrainMeshOps.UnionMany(woodParts, MaterialKind.Wood, "SpireCavernInit:Wood", log);

        // Register Natural Symmetric Traps
        world.Sinkholes.Add(new SinkholeTrap { Cell = new GridCoord(12, 12), SurfaceY = 0.0, Thickness = 0.30 });
        world.Sinkholes.Add(new SinkholeTrap { Cell = new GridCoord(12, 13), SurfaceY = 0.0, Thickness = 0.30 });

        world.Geysers.Add(new ThermalGeyser { Cell = new GridCoord(8, 25), SurfaceY = 0.0, LaunchDx = 1, LaunchDz = 0, LaunchDistance = 3, CycleOffset = 0 });
        world.Geysers.Add(new ThermalGeyser { Cell = new GridCoord(29, 21), SurfaceY = 4.0, LaunchDx = -1, LaunchDz = 0, LaunchDistance = 3, CycleOffset = 1 });

        world.Boulders.Add(new NaturalBoulder
        {
            Id = "North-Rockfall",
            Position = new Vector3d(22.6, 9.72, 14.5),
            Radius = 0.72,
            ChockCell = new GridCoord(21, 14),
            InitialRollDir = new Vector3d(-1.0, 0.0, 0.0),
            Seed = 11
        });
        world.Boulders.Add(new NaturalBoulder
        {
            Id = "South-Rockfall",
            Position = new Vector3d(22.6, 9.72, 23.0),
            Radius = 0.72,
            ChockCell = new GridCoord(21, 23),
            InitialRollDir = new Vector3d(-1.0, 0.0, 0.0),
            Seed = 23
        });

        for (int ox = 14; ox <= 16; ox++)
            for (int oz = 15; oz <= 16; oz++)
                world.OilCells.Add((ox, oz));

        world.BedrockClipMesh = bedrock;
        world.SetSolidTerrain(TerrainMeshOps.UnionMultiMaterialExactChain(
            new[]
            {
                (bedrock, MaterialKind.Bedrock),
                (earthFinal, MaterialKind.Earth),
                (stoneFinal, MaterialKind.Stone),
                (woodFinal, MaterialKind.Wood),
            },
            "SpireCavernInit:SolidTerrain",
            log));

        DMesh3 waterEnv = TerrainMeshOps.CreateBox(11.0, -6.05, 1.0, 21.0, world.WaterLevel, 39.0);
        DMesh3 water = RequireBoolean(TerrainMeshOps.ExecuteExactBoolean(waterEnv, world.SolidTerrain, ExactMeshBoolean.Operations.Difference, MaterialKind.Water, "SpireCavernInit:WaterFill", log), "SpireCavernInit:WaterFill");
        world.SetWaterMesh(water);
        world.ConservedWaterVolume = TerrainMeshOps.ComputeSignedVolume(water);
        world.DrainCells.Add((15, 2));
        return world;
    }

    private static DMesh3 RequireBoolean(BooleanResult result, string operationName)
    {
        if (!result.Success || result.Mesh == null)
            throw new InvalidOperationException($"{operationName} failed: {result.ErrorMessage}");
        return result.Mesh;
    }

    public static bool IsExitCell(int gx, int gz, ArenaPreset preset = ArenaPreset.TimberGorge)
    {
        var ez = GetExitZone(preset);
        return gx >= ez.MinX && gx <= ez.MaxX && gz >= ez.MinZ && gz <= ez.MaxZ;
    }
}
