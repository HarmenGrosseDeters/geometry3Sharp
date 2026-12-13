using System;
using System.Collections.Generic;
using System.IO;
using System.Text.Json;
using Cleavestone.Core.Geometry;
using g3;

namespace Cleavestone.Core.Rules;

public sealed record SaveSlotMetadata(int Slot, bool Exists, string Summary, string SavedAtUtc);

public static class SaveLoadSystem
{
    private sealed class DtoMesh
    {
        public double[] Vertices { get; set; } = Array.Empty<double>();
        public int[] Triangles { get; set; } = Array.Empty<int>();
        public int[]? Groups { get; set; }
    }

    private sealed class DtoUnit
    {
        public string Id { get; set; } = "";
        public string Name { get; set; } = "";
        public int Team { get; set; }
        public int Archetype { get; set; }
        public int X { get; set; }
        public int Z { get; set; }
        public double WorldY { get; set; }
        public int FloorLayer { get; set; } = -1;
        public int MaxHp { get; set; }
        public int Hp { get; set; }
        public int MaxAp { get; set; }
        public int Ap { get; set; }
        public int BlastCharges { get; set; }
        public bool IsWet { get; set; }
        public bool IsOnFire { get; set; }
        public bool IsStunned { get; set; }
        public bool IsOverwatch { get; set; }
        public bool IsStaggered { get; set; }
        public int DashCooldown { get; set; }
    }

    private sealed class DtoIntent
    {
        public string EnemyId { get; set; } = "";
        public int Kind { get; set; }
        public int TargetX { get; set; }
        public int TargetZ { get; set; }
        public string? TargetUnitId { get; set; }
        public string Summary { get; set; } = "";
        public int CutDir { get; set; }
    }

    private sealed class DtoCellInt
    {
        public int X { get; set; }
        public int Z { get; set; }
        public int Value { get; set; }
    }

    private sealed class DtoTrap
    {
        public string OwnerUnitId { get; set; } = "";
        public int X { get; set; }
        public int Z { get; set; }
        public int Orientation { get; set; }
    }

    private sealed class DtoBoulder
    {
        public string Id { get; set; } = "";
        public double X { get; set; }
        public double Y { get; set; }
        public double Z { get; set; }
        public double Radius { get; set; }
        public int ChockX { get; set; }
        public int ChockZ { get; set; }
        public double DirX { get; set; }
        public double DirY { get; set; }
        public double DirZ { get; set; }
        public bool Released { get; set; }
        public bool Settled { get; set; }
        public int Seed { get; set; }
    }

    private sealed class DtoSinkhole
    {
        public int X { get; set; }
        public int Z { get; set; }
        public double SurfaceY { get; set; }
        public double Thickness { get; set; }
        public bool Collapsed { get; set; }
    }

    private sealed class DtoGeyser
    {
        public int X { get; set; }
        public int Z { get; set; }
        public double SurfaceY { get; set; }
        public int LaunchDx { get; set; }
        public int LaunchDz { get; set; }
        public int LaunchDistance { get; set; }
        public int CycleOffset { get; set; }
        public bool IsPrimed { get; set; }
    }

    private sealed class DtoSkirmish
    {
        public int Seed { get; set; }
        public double WaterRatio { get; set; }
        public int ElevationTiers { get; set; }
        public int BridgeCount { get; set; }
        public int EnemyCount { get; set; }
        public int Objective { get; set; }
        public int MapSize { get; set; } = 30;
        public int Complexity { get; set; } = 2;
        public bool IncludeAqueduct { get; set; }
        public bool IncludeColossus { get; set; }
    }

    private sealed class DtoGameState
    {
        public int Preset { get; set; }
        public int Objective { get; set; }
        public int Seed { get; set; }
        public int Phase { get; set; }
        public int TurnNumber { get; set; }
        public string? SelectedUnitId { get; set; }
        public string VictoryReason { get; set; } = "";
        public int ElementBonusDamage { get; set; }
        public double ElementBonusRange { get; set; }
        public int TerrainEditsCount { get; set; }
        public int CollapsesCount { get; set; }
        public double EarthReserve { get; set; } = 4.0;
        public int ActiveHazard { get; set; }
        public int HazardCountdown { get; set; }
        public int DestroyedBeaconsProcessed { get; set; }
        public int SquadBlastPool { get; set; } = -1;
        public int Width { get; set; } = 30;
        public int Depth { get; set; } = 30;
        public double? UpperWaterLevel { get; set; }
        public double UpperWaterVolume { get; set; }
        public bool AqueductBreached { get; set; }
        public int[]? ExitZone { get; set; }
        public DtoSkirmish? Skirmish { get; set; }
        public double WaterLevel { get; set; }
        public double ConservedWaterVolume { get; set; }
        public DtoMesh? SolidTerrain { get; set; }
        public DtoMesh? WaterMesh { get; set; }
        public DtoMesh? BedrockClipMesh { get; set; }
        public Dictionary<string, DtoMesh> Meshes { get; set; } = new();
        public DtoMesh ScorchOverlay { get; set; } = new();
        public DtoMesh FrostOverlay { get; set; } = new();
        public List<DtoCellInt> FireCells { get; set; } = new();
        public List<DtoCellInt> SteamClouds { get; set; } = new();
        public List<DtoCellInt> DrainCells { get; set; } = new();
        public List<DtoCellInt> BeaconCells { get; set; } = new();
        public List<DtoCellInt> AqueductTriggerCells { get; set; } = new();
        public List<DtoCellInt> OilCells { get; set; } = new();
        public List<DtoCellInt> BurningOilCells { get; set; } = new();
        public List<DtoBoulder> Boulders { get; set; } = new();
        public List<DtoSinkhole> Sinkholes { get; set; } = new();
        public List<DtoGeyser> Geysers { get; set; } = new();
        public List<DtoUnit> Units { get; set; } = new();
        public List<string> CombatLog { get; set; } = new();
        public List<DtoIntent> PendingEnemyIntents { get; set; } = new();
        public List<DtoTrap> SpringTraps { get; set; } = new();
        public List<string> ReplayFrames { get; set; } = new();
    }

    private sealed class DtoCampaign
    {
        public int CurrentMissionIndex { get; set; }
        public List<int> AppliedUpgrades { get; set; } = new();
        public bool IsCampaignComplete { get; set; }
        public int TotalTurns { get; set; }
        public int TotalEnemiesDefeated { get; set; }
        public int TotalTerrainEdits { get; set; }
        public int TotalCollapses { get; set; }
    }

    private sealed class SaveBundle
    {
        public int FormatVersion { get; set; } = 2;
        public string SavedAtUtc { get; set; } = "";
        public string Summary { get; set; } = "";
        public DtoCampaign? Campaign { get; set; }
        public DtoGameState State { get; set; } = new();
    }

    private static readonly JsonSerializerOptions JsonOpts = new()
    {
        WriteIndented = false
    };

    public static string SerializeToJson(GameState state, CampaignState? campaign = null, bool includeReplayFrames = true)
    {
        string missionName = campaign != null ? campaign.CurrentMission.Title : state.Preset.ToString();
        var bundle = new SaveBundle
        {
            FormatVersion = 2,
            SavedAtUtc = DateTime.UtcNow.ToString("yyyy-MM-dd HH:mm"),
            Summary = $"{missionName} | T{state.TurnNumber} | Edits:{state.TerrainEditsCount}",
            Campaign = campaign != null ? ToDto(campaign) : null,
            State = ToDto(state, includeReplayFrames)
        };
        return JsonSerializer.Serialize(bundle, JsonOpts);
    }

    public static (GameState State, CampaignState? Campaign) DeserializeFromJson(string json)
    {
        var bundle = JsonSerializer.Deserialize<SaveBundle>(json, JsonOpts)
            ?? throw new InvalidDataException("Invalid save payload.");
        GameState state = FromDto(bundle.State);
        CampaignState? campaign = bundle.Campaign != null ? FromDto(bundle.Campaign) : null;
        return (state, campaign);
    }

    public static string GetSlotPath(string directory, int slot) =>
        Path.Combine(directory, $"cleavestone_slot_{Math.Clamp(slot, 1, 3)}.json");

    public static void SaveToSlot(string directory, int slot, GameState state, CampaignState? campaign = null) =>
        SaveToFile(GetSlotPath(directory, slot), state, campaign);

    public static (GameState State, CampaignState? Campaign) LoadFromSlot(string directory, int slot) =>
        LoadFromFile(GetSlotPath(directory, slot));

    public static List<SaveSlotMetadata> ListSlots(string directory, int maxSlots = 3)
    {
        var list = new List<SaveSlotMetadata>(maxSlots);
        for (int s = 1; s <= maxSlots; s++)
        {
            string p = GetSlotPath(directory, s);
            if (!File.Exists(p))
            {
                list.Add(new SaveSlotMetadata(s, false, "Empty Slot", ""));
                continue;
            }
            try
            {
                string json = File.ReadAllText(p);
                var bundle = JsonSerializer.Deserialize<SaveBundle>(json, JsonOpts);
                string summary = !string.IsNullOrEmpty(bundle?.Summary)
                    ? bundle.Summary
                    : $"{(ArenaPreset)(bundle?.State.Preset ?? 0)} | T{bundle?.State.TurnNumber ?? 1}";
                list.Add(new SaveSlotMetadata(s, true, summary, bundle?.SavedAtUtc ?? ""));
            }
            catch
            {
                list.Add(new SaveSlotMetadata(s, false, "Corrupted Slot", ""));
            }
        }
        return list;
    }

    public static void SaveToFile(string path, GameState state, CampaignState? campaign = null)
    {
        string? dir = Path.GetDirectoryName(path);
        if (!string.IsNullOrEmpty(dir))
            Directory.CreateDirectory(dir);
        File.WriteAllText(path, SerializeToJson(state, campaign));
    }

    public static (GameState State, CampaignState? Campaign) LoadFromFile(string path)
    {
        string json = File.ReadAllText(path);
        return DeserializeFromJson(json);
    }

    private static DtoMesh EncodeMesh(DMesh3 mesh)
    {
        if (mesh == null || mesh.TriangleCount == 0)
            return new DtoMesh();

        var vMap = new Dictionary<int, int>(mesh.VertexCount);
        var verts = new List<double>(mesh.VertexCount * 3);
        int nextIdx = 0;

        foreach (int vid in mesh.VertexIndices())
        {
            Vector3d v = mesh.GetVertex(vid);
            vMap[vid] = nextIdx++;
            verts.Add(v.x);
            verts.Add(v.y);
            verts.Add(v.z);
        }

        var tris = new List<int>(mesh.TriangleCount * 3);
        int[]? groups = mesh.HasTriangleGroups ? new int[mesh.TriangleCount] : null;
        int gIdx = 0;
        foreach (int tid in mesh.TriangleIndices())
        {
            Index3i t = mesh.GetTriangle(tid);
            tris.Add(vMap[t.a]);
            tris.Add(vMap[t.b]);
            tris.Add(vMap[t.c]);
            if (groups != null)
                groups[gIdx++] = mesh.GetTriangleGroup(tid);
        }

        return new DtoMesh
        {
            Vertices = verts.ToArray(),
            Triangles = tris.ToArray(),
            Groups = groups
        };
    }

    private static DMesh3 DecodeMesh(DtoMesh? dto)
    {
        var mesh = new DMesh3();
        if (dto == null || dto.Vertices.Length == 0 || dto.Triangles.Length == 0)
            return mesh;

        int vCount = dto.Vertices.Length / 3;
        for (int i = 0; i < vCount; i++)
        {
            int o = i * 3;
            mesh.AppendVertex(new Vector3d(dto.Vertices[o], dto.Vertices[o + 1], dto.Vertices[o + 2]));
        }

        bool hasGroups = dto.Groups != null && dto.Groups.Length == dto.Triangles.Length / 3;
        if (hasGroups)
            mesh.EnableTriangleGroups(0);

        int tCount = dto.Triangles.Length / 3;
        for (int i = 0; i < tCount; i++)
        {
            int o = i * 3;
            int tid = mesh.AppendTriangle(dto.Triangles[o], dto.Triangles[o + 1], dto.Triangles[o + 2]);
            if (hasGroups && tid >= 0)
                mesh.SetTriangleGroup(tid, dto.Groups![i]);
        }

        return mesh;
    }

    private static DtoCampaign ToDto(CampaignState c) => new()
    {
        CurrentMissionIndex = c.CurrentMissionIndex,
        AppliedUpgrades = c.AppliedUpgrades.ConvertAll(u => (int)u),
        IsCampaignComplete = c.IsCampaignComplete,
        TotalTurns = c.TotalTurns,
        TotalEnemiesDefeated = c.TotalEnemiesDefeated,
        TotalTerrainEdits = c.TotalTerrainEdits,
        TotalCollapses = c.TotalCollapses
    };

    private static CampaignState FromDto(DtoCampaign d) => new()
    {
        CurrentMissionIndex = d.CurrentMissionIndex,
        AppliedUpgrades = d.AppliedUpgrades.ConvertAll(u => (UpgradeKind)u),
        IsCampaignComplete = d.IsCampaignComplete,
        TotalTurns = d.TotalTurns,
        TotalEnemiesDefeated = d.TotalEnemiesDefeated,
        TotalTerrainEdits = d.TotalTerrainEdits,
        TotalCollapses = d.TotalCollapses
    };

    private static DtoGameState ToDto(GameState s, bool includeReplayFrames = true)
    {
        var dto = new DtoGameState
        {
            Preset = (int)s.Preset,
            Objective = (int)s.Objective,
            Seed = s.Seed,
            Phase = (int)s.Phase,
            TurnNumber = s.TurnNumber,
            SelectedUnitId = s.SelectedUnitId,
            VictoryReason = s.VictoryReason,
            ElementBonusDamage = s.ElementBonusDamage,
            ElementBonusRange = s.ElementBonusRange,
            TerrainEditsCount = s.TerrainEditsCount,
            CollapsesCount = s.CollapsesCount,
            EarthReserve = s.EarthReserve,
            ActiveHazard = (int)s.ActiveHazard,
            HazardCountdown = s.HazardCountdown,
            DestroyedBeaconsProcessed = s.DestroyedBeaconsProcessed,
            SquadBlastPool = s.SquadBlastPool,
            Width = s.World.Width,
            Depth = s.World.Depth,
            UpperWaterLevel = double.IsNaN(s.World.UpperWaterLevel) ? null : s.World.UpperWaterLevel,
            UpperWaterVolume = s.World.UpperWaterVolume,
            AqueductBreached = s.World.AqueductBreached,
            ExitZone = new[] { s.World.ExitZone.MinX, s.World.ExitZone.MaxX, s.World.ExitZone.MinZ, s.World.ExitZone.MaxZ },
            Skirmish = s.ActiveSkirmish == null ? null : new DtoSkirmish
            {
                Seed = s.ActiveSkirmish.Seed,
                WaterRatio = s.ActiveSkirmish.WaterRatio,
                ElevationTiers = s.ActiveSkirmish.ElevationTiers,
                BridgeCount = s.ActiveSkirmish.BridgeCount,
                EnemyCount = s.ActiveSkirmish.EnemyCount,
                Objective = (int)s.ActiveSkirmish.Objective,
                MapSize = s.ActiveSkirmish.MapSize,
                Complexity = s.ActiveSkirmish.Complexity,
                IncludeAqueduct = s.ActiveSkirmish.IncludeAqueduct,
                IncludeColossus = s.ActiveSkirmish.IncludeColossus
            },
            WaterLevel = s.World.WaterLevel,
            ConservedWaterVolume = s.World.ConservedWaterVolume,
            SolidTerrain = EncodeMesh(s.World.SolidTerrain),
            WaterMesh = EncodeMesh(s.World.WaterMesh),
            BedrockClipMesh = EncodeMesh(s.World.BedrockClipMesh),
            ScorchOverlay = EncodeMesh(s.World.ScorchOverlay),
            FrostOverlay = EncodeMesh(s.World.FrostOverlay)
        };

        foreach (var (x, z) in s.World.FireCells)
            dto.FireCells.Add(new DtoCellInt { X = x, Z = z });
        foreach (var (k, v) in s.World.SteamClouds)
            dto.SteamClouds.Add(new DtoCellInt { X = k.X, Z = k.Z, Value = v });
        foreach (var (x, z) in s.World.DrainCells)
            dto.DrainCells.Add(new DtoCellInt { X = x, Z = z });
        foreach (var b in s.World.BeaconCells)
            dto.BeaconCells.Add(new DtoCellInt { X = b.X, Z = b.Z });
        foreach (var a in s.World.AqueductTriggerCells)
            dto.AqueductTriggerCells.Add(new DtoCellInt { X = a.X, Z = a.Z });
        foreach (var (ox, oz) in s.World.OilCells)
            dto.OilCells.Add(new DtoCellInt { X = ox, Z = oz });
        foreach (var (ok, ov) in s.World.BurningOilCells)
            dto.BurningOilCells.Add(new DtoCellInt { X = ok.X, Z = ok.Z, Value = ov });
        foreach (var b in s.World.Boulders)
            dto.Boulders.Add(new DtoBoulder
            {
                Id = b.Id, X = b.Position.x, Y = b.Position.y, Z = b.Position.z,
                Radius = b.Radius, ChockX = b.ChockCell.X, ChockZ = b.ChockCell.Z,
                DirX = b.InitialRollDir.x, DirY = b.InitialRollDir.y, DirZ = b.InitialRollDir.z,
                Released = b.Released, Settled = b.Settled, Seed = b.Seed
            });
        foreach (var sk in s.World.Sinkholes)
            dto.Sinkholes.Add(new DtoSinkhole { X = sk.Cell.X, Z = sk.Cell.Z, SurfaceY = sk.SurfaceY, Thickness = sk.Thickness, Collapsed = sk.Collapsed });
        foreach (var gy in s.World.Geysers)
            dto.Geysers.Add(new DtoGeyser
            {
                X = gy.Cell.X, Z = gy.Cell.Z, SurfaceY = gy.SurfaceY,
                LaunchDx = gy.LaunchDx, LaunchDz = gy.LaunchDz, LaunchDistance = gy.LaunchDistance,
                CycleOffset = gy.CycleOffset, IsPrimed = gy.IsPrimed
            });

        foreach (var u in s.Units)
        {
            dto.Units.Add(new DtoUnit
            {
                Id = u.Id,
                Name = u.Name,
                Team = (int)u.Team,
                Archetype = (int)u.Archetype,
                X = u.Position.X,
                Z = u.Position.Z,
                WorldY = u.WorldY,
                FloorLayer = u.FloorLayer,
                MaxHp = u.MaxHp,
                Hp = u.Hp,
                MaxAp = u.MaxAp,
                Ap = u.Ap,
                BlastCharges = u.BlastCharges,
                IsWet = u.IsWet,
                IsOnFire = u.IsOnFire,
                IsStunned = u.IsStunned,
                IsOverwatch = u.IsOverwatch,
                IsStaggered = u.IsStaggered,
                DashCooldown = u.DashCooldown
            });
        }

        dto.CombatLog.AddRange(s.CombatLog);
        foreach (var i in s.PendingEnemyIntents)
        {
            dto.PendingEnemyIntents.Add(new DtoIntent
            {
                EnemyId = i.EnemyId,
                Kind = (int)i.Kind,
                TargetX = i.TargetCell.X,
                TargetZ = i.TargetCell.Z,
                TargetUnitId = i.TargetUnitId,
                Summary = i.Summary,
                CutDir = (int)i.CutDir
            });
        }

        foreach (var tr in s.SpringTraps)
        {
            dto.SpringTraps.Add(new DtoTrap
            {
                OwnerUnitId = tr.OwnerUnitId,
                X = tr.Cell.X,
                Z = tr.Cell.Z,
                Orientation = (int)tr.Orientation
            });
        }

        if (includeReplayFrames)
            dto.ReplayFrames.AddRange(s.ReplayFramesJson);

        return dto;
    }

    private static GameState FromDto(DtoGameState dto)
    {
        var world = new TerrainWorld
        {
            Width = dto.Width > 0 ? dto.Width : TerrainWorld.GridWidth,
            Depth = dto.Depth > 0 ? dto.Depth : TerrainWorld.GridDepth,
            WaterLevel = dto.WaterLevel,
            ConservedWaterVolume = dto.ConservedWaterVolume,
            UpperWaterLevel = dto.UpperWaterLevel ?? double.NaN,
            UpperWaterVolume = dto.UpperWaterVolume,
            AqueductBreached = dto.AqueductBreached,
            ExitZone = dto.ExitZone is { Length: 4 }
                ? (dto.ExitZone[0], dto.ExitZone[1], dto.ExitZone[2], dto.ExitZone[3])
                : ProceduralArenaBuilder.GetExitZone((ArenaPreset)dto.Preset),
            ScorchOverlay = DecodeMesh(dto.ScorchOverlay),
            FrostOverlay = DecodeMesh(dto.FrostOverlay)
        };

        if (dto.SolidTerrain != null)
        {
            world.SetSolidTerrain(DecodeMesh(dto.SolidTerrain));
            world.SetWaterMesh(DecodeMesh(dto.WaterMesh));
            world.BedrockClipMesh = DecodeMesh(dto.BedrockClipMesh);
        }
        else
        {
            var legacyParts = new List<(DMesh3 Mesh, MaterialKind Material)>();
            foreach (MaterialKind kind in new[] { MaterialKind.Bedrock, MaterialKind.Earth, MaterialKind.Stone, MaterialKind.Wood, MaterialKind.Ice })
            {
                if (dto.Meshes.TryGetValue(kind.ToString(), out var mDto))
                {
                    DMesh3 decoded = DecodeMesh(mDto);
                    if (decoded.TriangleCount > 0)
                        legacyParts.Add((decoded, kind));
                    if (kind == MaterialKind.Bedrock)
                        world.BedrockClipMesh = decoded;
                }
            }
            world.SetSolidTerrain(TerrainMeshOps.UnionMultiMaterialExactChain(legacyParts, "SaveLoad:LegacySolid", world.Log));
            if (dto.Meshes.TryGetValue(MaterialKind.Water.ToString(), out var wDto))
                world.SetWaterMesh(DecodeMesh(wDto));
        }

        foreach (var f in dto.FireCells) world.FireCells.Add((f.X, f.Z));
        foreach (var s in dto.SteamClouds) world.SteamClouds[(s.X, s.Z)] = s.Value;
        foreach (var d in dto.DrainCells) world.DrainCells.Add((d.X, d.Z));
        foreach (var b in dto.BeaconCells) world.BeaconCells.Add(new GridCoord(b.X, b.Z));
        foreach (var a in dto.AqueductTriggerCells) world.AqueductTriggerCells.Add(new GridCoord(a.X, a.Z));
        foreach (var o in dto.OilCells) world.OilCells.Add((o.X, o.Z));
        foreach (var bo in dto.BurningOilCells) world.BurningOilCells[(bo.X, bo.Z)] = bo.Value;
        foreach (var b in dto.Boulders)
            world.Boulders.Add(new NaturalBoulder
            {
                Id = b.Id, Position = new Vector3d(b.X, b.Y, b.Z), Radius = b.Radius,
                ChockCell = new GridCoord(b.ChockX, b.ChockZ), InitialRollDir = new Vector3d(b.DirX, b.DirY, b.DirZ),
                Released = b.Released, Settled = b.Settled, Seed = b.Seed
            });
        foreach (var sk in dto.Sinkholes)
            world.Sinkholes.Add(new SinkholeTrap { Cell = new GridCoord(sk.X, sk.Z), SurfaceY = sk.SurfaceY, Thickness = sk.Thickness, Collapsed = sk.Collapsed });
        foreach (var gy in dto.Geysers)
            world.Geysers.Add(new ThermalGeyser
            {
                Cell = new GridCoord(gy.X, gy.Z), SurfaceY = gy.SurfaceY,
                LaunchDx = gy.LaunchDx, LaunchDz = gy.LaunchDz, LaunchDistance = gy.LaunchDistance,
                CycleOffset = gy.CycleOffset, IsPrimed = gy.IsPrimed
            });

        var state = new GameState(world, (ArenaPreset)dto.Preset, (MissionObjective)dto.Objective, dto.Seed)
        {
            Phase = (TurnPhase)dto.Phase,
            TurnNumber = dto.TurnNumber,
            SelectedUnitId = dto.SelectedUnitId,
            VictoryReason = dto.VictoryReason,
            ElementBonusDamage = dto.ElementBonusDamage,
            ElementBonusRange = dto.ElementBonusRange,
            TerrainEditsCount = dto.TerrainEditsCount,
            CollapsesCount = dto.CollapsesCount,
            EarthReserve = dto.EarthReserve,
            ActiveHazard = (HazardKind)dto.ActiveHazard,
            HazardCountdown = dto.HazardCountdown,
            DestroyedBeaconsProcessed = dto.DestroyedBeaconsProcessed,
            SquadBlastPool = dto.SquadBlastPool,
            ActiveSkirmish = dto.Skirmish == null ? null : new SkirmishConfig(
                dto.Skirmish.Seed,
                dto.Skirmish.WaterRatio,
                dto.Skirmish.ElevationTiers,
                dto.Skirmish.BridgeCount,
                dto.Skirmish.EnemyCount,
                (MissionObjective)dto.Skirmish.Objective,
                dto.Skirmish.MapSize > 0 ? dto.Skirmish.MapSize : 30,
                dto.Skirmish.Complexity > 0 ? dto.Skirmish.Complexity : 2,
                dto.Skirmish.IncludeAqueduct,
                dto.Skirmish.IncludeColossus)
        };

        foreach (var u in dto.Units)
        {
            var unit = new Unit(u.Id, u.Name, (Team)u.Team, new GridCoord(u.X, u.Z), u.MaxHp, u.MaxAp, u.BlastCharges, (UnitArchetype)u.Archetype)
            {
                WorldY = u.WorldY,
                FloorLayer = u.FloorLayer,
                Hp = u.Hp,
                Ap = u.Ap,
                IsWet = u.IsWet,
                IsOnFire = u.IsOnFire,
                IsStunned = u.IsStunned,
                IsOverwatch = u.IsOverwatch,
                IsStaggered = u.IsStaggered,
                DashCooldown = u.DashCooldown
            };
            state.Units.Add(unit);
        }

        state.CombatLog.AddRange(dto.CombatLog);
        foreach (var i in dto.PendingEnemyIntents)
        {
            state.PendingEnemyIntents.Add(new EnemyIntent(
                i.EnemyId,
                (IntentKind)i.Kind,
                new GridCoord(i.TargetX, i.TargetZ),
                i.TargetUnitId,
                i.Summary,
                (CutOrientation)i.CutDir));
        }

        foreach (var tr in dto.SpringTraps)
        {
            state.SpringTraps.Add(new SpringTrap(
                tr.OwnerUnitId,
                new GridCoord(tr.X, tr.Z),
                (CutOrientation)tr.Orientation));
        }

        state.ReplayFramesJson.AddRange(dto.ReplayFrames);

        world.RebuildAllTrees();
        return state;
    }
}
