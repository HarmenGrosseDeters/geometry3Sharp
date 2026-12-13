using System;
using System.Collections.Generic;
using System.Linq;
using Cleavestone.Core.Geometry;

namespace Cleavestone.Core.Rules;

public enum TurnPhase
{
    PlayerTurn = 0,
    EnemyTurn = 1,
    Victory = 2,
    Defeat = 3
}

public sealed record CellSurfaceInfo(
    bool Exists,
    double Y,
    MaterialKind Material,
    double WaterDepth,
    bool Walkable
);

public sealed record ActionResult(bool Success, string Message);

public sealed record SpringTrap(string OwnerUnitId, GridCoord Cell, CutOrientation Orientation);

public enum HazardKind
{
    None = 0,
    RisingTide = 1,
    Aftershock = 2
}

public sealed class GameState
{
    public const int AttackApCost = 2;
    public const int OverwatchApCost = 2;
    public const int EnvironmentalKillApRefund = 2;
    public const double AttackRange = 8.0;
    public const double RangerAttackRange = 11.0;
    public const double ColossusAttackRange = 9.5;
    public const int BaseAttackDamage = 4;
    public const int EnemyBaseAttackDamage = 3;
    public const double MaxStepHeight = 1.15;
    public const double MaxWadableWaterDepth = 1.0;

    public TerrainWorld World { get; set; }
    public ArenaPreset Preset { get; }
    public MissionObjective Objective { get; }
    public int Seed { get; }
    public List<Unit> Units { get; } = new();
    public TurnPhase Phase { get; set; } = TurnPhase.PlayerTurn;
    public int TurnNumber { get; set; } = 1;
    public string? SelectedUnitId { get; set; }
    public List<string> CombatLog { get; } = new();
    public List<EnemyIntent> PendingEnemyIntents { get; } = new();
    public List<GameEvent> RecentEvents { get; } = new();
    public string VictoryReason { get; set; } = "";
    public int ElementBonusDamage { get; set; }
    public double ElementBonusRange { get; set; }
    public int TerrainEditsCount { get; set; }
    public int CollapsesCount { get; set; }
    public double EarthReserve { get; set; } = 4.0;
    public List<SpringTrap> SpringTraps { get; } = new();
    public HazardKind ActiveHazard { get; set; } = HazardKind.None;
    public int HazardCountdown { get; set; }
    public int DestroyedBeaconsProcessed { get; set; }
    public int SquadBlastPool { get; set; } = -1;
    public SkirmishConfig? ActiveSkirmish { get; set; }
    public bool RecordReplayFrames { get; set; } = true;
    public List<string> ReplayFramesJson { get; } = new();

    private readonly Stack<TurnSnapshot> _undoStack = new();
    public int UndoCount => _undoStack.Count;

    public List<GameEvent> DrainEvents()
    {
        var copy = new List<GameEvent>(RecentEvents);
        RecentEvents.Clear();
        return copy;
    }

    public void Emit(GameEvent ev) => RecentEvents.Add(ev);

    public GameState(
        TerrainWorld world,
        ArenaPreset preset = ArenaPreset.TimberGorge,
        MissionObjective objective = MissionObjective.EliminateOrExtract,
        int seed = 42)
    {
        World = world;
        Preset = preset;
        Objective = objective;
        Seed = seed;
    }

    public static GameState CreateDefaultMatch() =>
        CreateMatch(ArenaPreset.TimberGorge, seed: 42);

    public static GameState CreateMatch(ArenaPreset preset, int seed = 42)
    {
        TerrainWorld world = ProceduralArenaBuilder.BuildArena(preset, seed);
        MissionObjective objective = ProceduralArenaBuilder.GetObjective(preset);
        var state = new GameState(world, preset, objective, seed);

        switch (preset)
        {
            case ArenaPreset.FloodedQuarry:
                state.Units.Add(new Unit("kael", "Kael", Team.Player, new GridCoord(4, 14), 12, 6, 2, UnitArchetype.Vanguard));
                state.Units.Add(new Unit("mira", "Mira", Team.Player, new GridCoord(4, 16), 10, 6, 2, UnitArchetype.Sapper));
                state.Units.Add(new Unit("crag1", "Crag-1", Team.Enemy, new GridCoord(14, 10), 8, 4, 1, UnitArchetype.Shieldbearer));
                state.Units.Add(new Unit("crag2", "Crag-2", Team.Enemy, new GridCoord(14, 19), 8, 4, 1, UnitArchetype.EnemySapper));
                state.Units.Add(new Unit("crag3", "Crag-3", Team.Enemy, new GridCoord(22, 12), 8, 4, 1, UnitArchetype.Pyromancer));
                state.Units.Add(new Unit("crag4", "Crag-4", Team.Enemy, new GridCoord(22, 18), 10, 4, 1, UnitArchetype.Sentinel));
                state.Log("Flooded Quarry: Shatter both Stone Beacons OR defeat all enemies.");
                break;

            case ArenaPreset.FrozenCauseway:
                state.Units.Add(new Unit("kael", "Kael", Team.Player, new GridCoord(4, 9), 12, 6, 2, UnitArchetype.Vanguard));
                state.Units.Add(new Unit("mira", "Mira", Team.Player, new GridCoord(4, 20), 10, 6, 2, UnitArchetype.Sapper));
                state.Units.Add(new Unit("crag1", "Crag-1", Team.Enemy, new GridCoord(21, 8), 8, 4, 1, UnitArchetype.Pyromancer));
                state.Units.Add(new Unit("crag2", "Crag-2", Team.Enemy, new GridCoord(21, 20), 8, 4, 1, UnitArchetype.Shieldbearer));
                state.Units.Add(new Unit("crag3", "Crag-3", Team.Enemy, new GridCoord(22, 16), 8, 4, 1, UnitArchetype.EnemySapper));
                state.Units.Add(new Unit("crag4", "Crag-4", Team.Enemy, new GridCoord(26, 14), 10, 4, 1, UnitArchetype.Sentinel));
                state.ActiveHazard = HazardKind.RisingTide;
                state.HazardCountdown = 3;
                state.Log("Frozen Causeway: Cross the ice spans to the Exit OR defeat all enemies.");
                break;

            case ArenaPreset.SunkenSpire:
                state.Units.Add(new Unit("kael", "Kael", Team.Player, new GridCoord(4, 13), 14, 6, 3, UnitArchetype.Vanguard));
                state.Units.Add(new Unit("mira", "Mira", Team.Player, new GridCoord(4, 16), 12, 6, 3, UnitArchetype.Sapper));
                state.Units.Add(new Unit("colossus", "Stone Colossus", Team.Enemy, new GridCoord(15, 15), 24, 4, 1, UnitArchetype.Colossus));
                state.Units.Add(new Unit("crag1", "Crag-1", Team.Enemy, new GridCoord(23, 10), 8, 4, 1, UnitArchetype.EnemySapper));
                state.Units.Add(new Unit("crag2", "Crag-2", Team.Enemy, new GridCoord(23, 20), 8, 4, 1, UnitArchetype.Pyromancer));
                state.ActiveHazard = HazardKind.Aftershock;
                state.HazardCountdown = 2;
                state.Log("The Sunken Spire: Shatter the spire supports or shock/blast the Stone Colossus to stagger it!");
                break;

            case ArenaPreset.IronAqueductCitadel:
                state.Units.Add(new Unit("kael", "Kael", Team.Player, new GridCoord(5, 25), 14, 7, 3, UnitArchetype.Vanguard));
                state.Units.Add(new Unit("mira", "Mira", Team.Player, new GridCoord(5, 31), 12, 7, 3, UnitArchetype.Sapper));
                state.Units.Add(new Unit("vex", "Vex", Team.Player, new GridCoord(6, 17), 10, 8, 1, UnitArchetype.Ranger));
                state.Units.Add(new Unit("orin", "Orin", Team.Player, new GridCoord(6, 40), 12, 7, 2, UnitArchetype.Geomancer));

                state.Units.Add(new Unit("crag1", "Gate-Shield", Team.Enemy, new GridCoord(13, 19), 9, 4, 1, UnitArchetype.Shieldbearer));
                state.Units.Add(new Unit("crag2", "Gate-Sapper", Team.Enemy, new GridCoord(13, 38), 8, 4, 1, UnitArchetype.EnemySapper));
                state.Units.Add(new Unit("crag3", "Gate-Watch", Team.Enemy, new GridCoord(13, 28), 8, 4, 1, UnitArchetype.Sentinel));
                state.Units.Add(new Unit("crag4", "Canyon-Sapper", Team.Enemy, new GridCoord(24, 34), 8, 4, 1, UnitArchetype.EnemySapper));
                state.Units.Add(new Unit("crag5", "Trench-Guard", Team.Enemy, new GridCoord(27, 42), 9, 4, 1, UnitArchetype.Shieldbearer));
                state.Units.Add(new Unit("crag6", "Terrace-Watch", Team.Enemy, new GridCoord(39, 14), 8, 4, 1, UnitArchetype.Sentinel));
                state.Units.Add(new Unit("crag7", "Citadel-Pyro", Team.Enemy, new GridCoord(47, 29), 10, 4, 1, UnitArchetype.Pyromancer));
                state.Units.Add(new Unit("colossus", "Citadel Colossus", Team.Enemy, new GridCoord(51, 29), 30, 4, 1, UnitArchetype.Colossus));

                state.ActiveHazard = HazardKind.Aftershock;
                state.HazardCountdown = 3;
                state.Log("Iron Aqueduct Citadel (60x60): Breach the Aqueduct to flood the canyon, shatter the 3 Beacons, or fell the Citadel Colossus!");
                break;

            case ArenaPreset.SpireCavern:
                state.SquadBlastPool = 6;
                state.Units.Add(new Unit("kael", "Kael", Team.Player, new GridCoord(4, 18), 14, 6, 2, UnitArchetype.Vanguard));
                state.Units.Add(new Unit("mira", "Mira", Team.Player, new GridCoord(4, 21), 12, 6, 2, UnitArchetype.Sapper));
                state.Units.Add(new Unit("vex", "Vex", Team.Player, new GridCoord(7, 13), 10, 7, 1, UnitArchetype.Ranger));
                state.Units.Add(new Unit("orin", "Orin", Team.Player, new GridCoord(7, 25), 12, 6, 1, UnitArchetype.Geomancer));

                state.Units.Add(new Unit("crag1", "Under-Guard", Team.Enemy, new GridCoord(10, 19), 9, 4, 1, UnitArchetype.Shieldbearer) { FloorLayer = 0, WorldY = 0.0, LastSnappedPosition = new GridCoord(10, 19) });
                state.Units.Add(new Unit("crag2", "Bridge-Sapper", Team.Enemy, new GridCoord(17, 26), 8, 4, 1, UnitArchetype.EnemySapper));
                state.Units.Add(new Unit("crag3", "Tunnel-Watch", Team.Enemy, new GridCoord(25, 20), 9, 4, 1, UnitArchetype.Sentinel) { FloorLayer = 0, WorldY = 4.0, LastSnappedPosition = new GridCoord(25, 20) });
                state.Units.Add(new Unit("crag4", "Ridge-Pyro", Team.Enemy, new GridCoord(24, 14), 10, 4, 1, UnitArchetype.Pyromancer));
                state.Units.Add(new Unit("crag5", "Balcony-Guard", Team.Enemy, new GridCoord(32, 15), 10, 4, 1, UnitArchetype.Shieldbearer));
                state.Units.Add(new Unit("colossus", "Bell-Tower Colossus", Team.Enemy, new GridCoord(37, 19), 30, 4, 1, UnitArchetype.Colossus));

                state.ActiveHazard = HazardKind.RisingTide;
                state.HazardCountdown = 4;
                state.Log("Vertical Spire Cavern (-6m to +18m): Climb via viaduct/tunnel or geysers, release perched boulders, and shatter the Beacons or Bell-Tower Colossus!");
                break;

            default:
                state.Units.Add(new Unit("kael", "Kael", Team.Player, new GridCoord(3, 18), 12, 6, 2, UnitArchetype.Vanguard));
                state.Units.Add(new Unit("mira", "Mira", Team.Player, new GridCoord(3, 13), 10, 6, 2, UnitArchetype.Sapper));
                state.Units.Add(new Unit("crag1", "Crag-1", Team.Enemy, new GridCoord(19, 8), 8, 4, 1, UnitArchetype.Shieldbearer));
                state.Units.Add(new Unit("crag2", "Crag-2", Team.Enemy, new GridCoord(19, 13), 8, 4, 1, UnitArchetype.Sentinel));
                state.Units.Add(new Unit("crag3", "Crag-3", Team.Enemy, new GridCoord(9, 22), 8, 4, 1, UnitArchetype.EnemySapper));
                state.Units.Add(new Unit("crag4", "Crag-4", Team.Enemy, new GridCoord(25, 5), 10, 4, 1, UnitArchetype.Pyromancer));
                state.Log("Turn 1: Player Turn. Reach the Exit or defeat all 4 enemies.");
                break;
        }

        state.SnapAllUnitsToSurface();
        state.SelectedUnitId = "kael";
        EnemyAI.PlanIntents(state);
        state.CaptureReplayFrame();
        return state;
    }

    public static GameState CreateSkirmish(SkirmishConfig config)
    {
        TerrainWorld world = ProceduralArenaBuilder.BuildSkirmish(config);
        var state = new GameState(world, ArenaPreset.CustomSkirmish, config.Objective, config.Seed)
        {
            ActiveSkirmish = config
        };

        int midZ = world.Depth / 2;
        int heroAp = world.Width >= 48 ? 7 : 6;
        state.Units.Add(new Unit("kael", "Kael", Team.Player, new GridCoord(3, midZ - 2), 12, heroAp, 2, UnitArchetype.Vanguard));
        state.Units.Add(new Unit("mira", "Mira", Team.Player, new GridCoord(3, midZ + 1), 10, heroAp, 2, UnitArchetype.Sapper));
        if (world.Width >= 48)
        {
            state.Units.Add(new Unit("vex", "Vex", Team.Player, new GridCoord(4, Math.Max(3, midZ - 6)), 10, 8, 1, UnitArchetype.Ranger));
            state.Units.Add(new Unit("orin", "Orin", Team.Player, new GridCoord(4, Math.Min(world.Depth - 4, midZ + 5)), 12, heroAp, 2, UnitArchetype.Geomancer));
        }

        var archetypes = new[]
        {
            UnitArchetype.Shieldbearer,
            UnitArchetype.Sentinel,
            UnitArchetype.EnemySapper,
            UnitArchetype.Pyromancer
        };
        int enemyCount = Math.Clamp(config.EnemyCount, 2, 8);
        var rng = new Random(config.Seed + 99);
        int baseEx = Math.Max(22, world.Width - 8);
        for (int i = 0; i < enemyCount; i++)
        {
            int ex = Math.Clamp(baseEx + (i % 3) * 2, 10, world.Width - 3);
            int ez = Math.Clamp(4 + (i * (world.Depth - 8)) / Math.Max(1, enemyCount) + rng.Next(-1, 2), 3, world.Depth - 4);
            var candidate = new GridCoord(ex, ez);
            if (!state.GetCellInfo(candidate).Walkable || state.GetAliveUnitAt(candidate) != null)
            {
                candidate = candidate.Neighbors4().FirstOrDefault(n =>
                    state.GetCellInfo(n).Walkable && state.GetAliveUnitAt(n) == null);
                if (candidate.X == 0) candidate = new GridCoord(world.Width - 4, Math.Clamp(5 + i * 3, 4, world.Depth - 4));
            }
            var arch = archetypes[i % archetypes.Length];
            state.Units.Add(new Unit($"crag{i + 1}", $"Crag-{i + 1}", Team.Enemy, candidate, 8 + (i / 4) * 2, 4, 1, arch));
        }

        if (config.IncludeColossus && world.Width >= 48)
        {
            state.Units.Add(new Unit("colossus", "Citadel Colossus", Team.Enemy, new GridCoord(world.Width - 6, midZ), 28, 4, 1, UnitArchetype.Colossus));
        }

        state.ActiveHazard = config.WaterRatio >= 0.4 ? HazardKind.RisingTide : HazardKind.None;
        state.HazardCountdown = state.ActiveHazard != HazardKind.None ? 3 : 0;
        state.SnapAllUnitsToSurface();
        state.SelectedUnitId = "kael";
        state.Log($"Custom Skirmish ({world.Width}x{world.Depth}, Seed {config.Seed}): {config.Objective}");
        EnemyAI.PlanIntents(state);
        state.CaptureReplayFrame();
        return state;
    }

    public void CaptureReplayFrame()
    {
        if (!RecordReplayFrames)
            return;
        if (ReplayFramesJson.Count >= 40)
            ReplayFramesJson.RemoveAt(0);
        ReplayFramesJson.Add(SaveLoadSystem.SerializeToJson(this, includeReplayFrames: false));
    }

    public TurnSnapshot BeginRollbackableAction()
    {
        TurnSnapshot snap = TurnSnapshot.Capture(this);
        if (Phase == TurnPhase.PlayerTurn)
            _undoStack.Push(snap);
        return snap;
    }

    public ActionResult RollbackFailedAction(TurnSnapshot rollbackSnap, string detail)
    {
        if (Phase == TurnPhase.PlayerTurn && _undoStack.Count > 0)
            _undoStack.Pop();

        RestoreSnapshot(rollbackSnap);
        string msg = detail.StartsWith("Action failed", StringComparison.OrdinalIgnoreCase)
            ? detail
            : $"Action failed: {detail}";
        Log(msg);

        Unit? actor = GetUnit(SelectedUnitId) ?? AlivePlayers.FirstOrDefault();
        if (actor != null && actor.IsAlive)
        {
            Emit(new FloatingTextEvent(
                new g3.Vector3d(actor.Position.X + 0.5, actor.WorldY + 2.1, actor.Position.Z + 0.5),
                "ACTION FAILED",
                "red"));
        }

        return new ActionResult(false, msg);
    }

    public HashSet<string> CaptureAliveEnemyIds() =>
        Units.Where(u => u.Team == Team.Enemy && u.IsAlive).Select(u => u.Id).ToHashSet();

    public int AwardEnvironmentalKillRefund(Unit? actor, HashSet<string> aliveEnemiesBefore, string cause)
    {
        if (actor == null || !actor.IsAlive || actor.Team != Team.Player || aliveEnemiesBefore.Count == 0)
            return 0;

        int kills = 0;
        foreach (string id in aliveEnemiesBefore)
        {
            Unit? u = GetUnit(id);
            if (u != null && !u.IsAlive)
                kills++;
        }

        if (kills <= 0)
            return 0;

        int refund = kills * EnvironmentalKillApRefund;
        actor.Ap += refund;
        Emit(new FloatingTextEvent(
            new g3.Vector3d(actor.Position.X + 0.5, actor.WorldY + 2.2, actor.Position.Z + 0.5),
            $"ENV KILL +{refund} AP!",
            "gold"));
        Log($"{actor.Name} earned +{refund} AP refund for {kills} environmental kill(s) ({cause})!");
        return refund;
    }

    public void PushUndoSnapshot()
    {
        if (Phase == TurnPhase.PlayerTurn)
            _undoStack.Push(TurnSnapshot.Capture(this));
    }

    public void ClearUndoStack() => _undoStack.Clear();

    public bool Undo()
    {
        if (Phase != TurnPhase.PlayerTurn || _undoStack.Count == 0)
            return false;

        RestoreSnapshot(_undoStack.Pop());
        return true;
    }

    public void RestoreSnapshot(TurnSnapshot snap)
    {
        World = snap.World;
        Units.Clear();
        Units.AddRange(snap.Units);
        Phase = snap.Phase;
        TurnNumber = snap.TurnNumber;
        SelectedUnitId = snap.SelectedUnitId;
        CombatLog.Clear();
        CombatLog.AddRange(snap.CombatLog);
        PendingEnemyIntents.Clear();
        PendingEnemyIntents.AddRange(snap.PendingEnemyIntents);
        VictoryReason = snap.VictoryReason;
        ElementBonusDamage = snap.ElementBonusDamage;
        ElementBonusRange = snap.ElementBonusRange;
        TerrainEditsCount = snap.TerrainEditsCount;
        CollapsesCount = snap.CollapsesCount;
        EarthReserve = snap.EarthReserve;
        SpringTraps.Clear();
        SpringTraps.AddRange(snap.SpringTraps);
        ActiveHazard = snap.ActiveHazard;
        HazardCountdown = snap.HazardCountdown;
        DestroyedBeaconsProcessed = snap.DestroyedBeaconsProcessed;
        SquadBlastPool = snap.SquadBlastPool;
        RecentEvents.Clear();
        ElementalSimulation.LastShockArcs.Clear();
    }

    public int GetAvailableBlastCharges(Unit unit) =>
        SquadBlastPool >= 0 && unit.Team == Team.Player ? SquadBlastPool : unit.BlastCharges;

    public bool TryConsumeBlastCharge(Unit unit)
    {
        if (SquadBlastPool >= 0 && unit.Team == Team.Player)
        {
            if (SquadBlastPool <= 0) return false;
            SquadBlastPool--;
            return true;
        }
        if (unit.BlastCharges <= 0) return false;
        unit.BlastCharges--;
        return true;
    }

    public void Log(string message)
    {
        CombatLog.Add(message);
        if (CombatLog.Count > 40)
            CombatLog.RemoveAt(0);
    }

    public Unit? GetUnit(string? id) =>
        string.IsNullOrEmpty(id) ? null : Units.FirstOrDefault(u => u.Id == id);

    public Unit? GetAliveUnitAt(GridCoord cell, int? layer = null, double? nearY = null)
    {
        if (layer == null && nearY == null)
            return Units.FirstOrDefault(u => u.IsAlive && u.Position == cell);

        return Units.FirstOrDefault(u => u.IsAlive && u.Position == cell &&
            ((nearY.HasValue && Math.Abs(u.WorldY - nearY.Value) <= 1.25) ||
             (layer.HasValue && u.FloorLayer == layer.Value)));
    }

    public IEnumerable<Unit> AlivePlayers => Units.Where(u => u.IsAlive && u.Team == Team.Player);
    public IEnumerable<Unit> AliveEnemies => Units.Where(u => u.IsAlive && u.Team == Team.Enemy);

    public void SnapAllUnitsToSurface()
    {
        foreach (var unit in Units)
        {
            if (!unit.IsAlive) continue;
            double wx = unit.Position.X + 0.5;
            double wz = unit.Position.Z + 0.5;
            bool isTeleportOrUnplaced = unit.FloorLayer < 0 ||
                (unit.LastSnappedPosition.HasValue && unit.Position.ManhattanDistance(unit.LastSnappedPosition.Value) > 1);

            var layers = World.GetWalkableSurfaces(wx, wz);
            SurfaceHit hit;
            if (layers.Count > 0)
            {
                var walkable = new List<SurfaceHit>(layers.Count);
                foreach (var h in layers)
                {
                    double wd = h.Material == MaterialKind.Ice ? 0.0 : World.GetWaterDepthAboveSurface(wx, wz, h.Y);
                    if (wd <= MaxWadableWaterDepth && (h.Material != MaterialKind.Bedrock || h.Y <= 0.6))
                        walkable.Add(h);
                }
                var candidates = walkable.Count > 0 ? walkable : layers;

                if (isTeleportOrUnplaced)
                {
                    hit = candidates[^1];
                }
                else
                {
                    hit = candidates[0];
                    double bestDiff = Math.Abs(hit.Y - unit.WorldY);
                    for (int i = 1; i < candidates.Count; i++)
                    {
                        double d = Math.Abs(candidates[i].Y - unit.WorldY);
                        if (d < bestDiff)
                        {
                            bestDiff = d;
                            hit = candidates[i];
                        }
                    }
                }

                int chosenIdx = layers.IndexOf(hit);
                unit.FloorLayer = chosenIdx >= 0 ? chosenIdx : 0;
            }
            else if (World.TryGetTopSolidSurface(wx, wz, out var topHit))
            {
                hit = topHit;
                unit.FloorLayer = 0;
            }
            else
            {
                continue;
            }

            unit.WorldY = hit.Y;
            unit.LastSnappedPosition = unit.Position;
            double waterDepth = hit.Material == MaterialKind.Ice
                ? 0.0
                : World.GetWaterDepthAboveSurface(wx, wz, hit.Y);
            if (waterDepth > 0.05)
            {
                unit.IsWet = true;
                unit.IsOnFire = false;
            }
        }
    }

    public CellSurfaceInfo GetCellInfoAtLayer(GridCoord cell, int layer)
    {
        if (cell.X < 1 || cell.X >= World.Width - 1 ||
            cell.Z < 1 || cell.Z >= World.Depth - 1)
        {
            return new CellSurfaceInfo(false, 0, MaterialKind.Bedrock, 0, false);
        }

        double wx = cell.X + 0.5;
        double wz = cell.Z + 0.5;
        if (!World.TryGetSurfaceForLayer(wx, wz, layer, out var hit))
            return new CellSurfaceInfo(false, 0, MaterialKind.Bedrock, 0, false);

        double waterDepth = hit.Material == MaterialKind.Ice
            ? 0.0
            : World.GetWaterDepthAboveSurface(wx, wz, hit.Y);

        bool slopeOk = hit.Normal.y >= 0.42;
        bool notDeepWater = waterDepth <= MaxWadableWaterDepth;
        bool notTallWall = hit.Material != MaterialKind.Bedrock || hit.Y <= 0.6;
        bool walkable = slopeOk && notDeepWater && notTallWall;
        return new CellSurfaceInfo(true, hit.Y, hit.Material, waterDepth, walkable);
    }

    public CellSurfaceInfo GetCellInfo(GridCoord cell)
    {
        if (cell.X < 1 || cell.X >= World.Width - 1 ||
            cell.Z < 1 || cell.Z >= World.Depth - 1)
        {
            return new CellSurfaceInfo(false, 0, MaterialKind.Bedrock, 0, false);
        }

        double wx = cell.X + 0.5;
        double wz = cell.Z + 0.5;

        if (!World.TryGetTopSolidSurface(wx, wz, out var hit))
            return new CellSurfaceInfo(false, 0, MaterialKind.Bedrock, 0, false);

        double waterDepth = hit.Material == MaterialKind.Ice
            ? 0.0
            : World.GetWaterDepthAboveSurface(wx, wz, hit.Y);

        bool slopeOk = hit.Normal.y >= 0.42;
        bool notDeepWater = waterDepth <= MaxWadableWaterDepth;
        bool notTallWall = hit.Material != MaterialKind.Bedrock || hit.Y <= 0.6;
        bool walkable = slopeOk && notDeepWater && notTallWall;

        return new CellSurfaceInfo(true, hit.Y, hit.Material, waterDepth, walkable);
    }

    public Dictionary<GridNode, (int ApCost, List<GridNode> Path)> ComputeReachableNodes(Unit unit)
    {
        var result = new Dictionary<GridNode, (int ApCost, List<GridNode> Path)>();
        if (!unit.IsAlive || unit.Ap <= 0)
            return result;

        double startWx = unit.Position.X + 0.5;
        double startWz = unit.Position.Z + 0.5;
        int startLayer = unit.FloorLayer >= 0
            ? unit.FloorLayer
            : (World.TryGetNearestWalkableSurface(startWx, startWz, unit.WorldY, out _, out int nl) ? nl : 0);

        var startNode = new GridNode(unit.Position.X, unit.Position.Z, startLayer);
        var startLayers = World.GetWalkableSurfaces(startWx, startWz);
        double startY = startLayers.Count > 0
            ? startLayers[Math.Clamp(startLayer, 0, startLayers.Count - 1)].Y
            : unit.WorldY;

        var dist = new Dictionary<GridNode, int> { [startNode] = 0 };
        var prev = new Dictionary<GridNode, GridNode>();
        var heights = new Dictionary<GridNode, double> { [startNode] = startY };
        var pq = new PriorityQueue<GridNode, int>();
        pq.Enqueue(startNode, 0);

        while (pq.Count > 0)
        {
            var cur = pq.Dequeue();
            int curCost = dist[cur];
            double curY = heights[cur];

            foreach (var nextCoord in cur.Coord.Neighbors4())
            {
                if (nextCoord.X < 1 || nextCoord.X >= World.Width - 1 ||
                    nextCoord.Z < 1 || nextCoord.Z >= World.Depth - 1)
                    continue;

                double nx = nextCoord.X + 0.5;
                double nz = nextCoord.Z + 0.5;
                var layers = World.GetWalkableSurfaces(nx, nz);
                for (int layerIdx = 0; layerIdx < layers.Count; layerIdx++)
                {
                    SurfaceHit layerHit = layers[layerIdx];
                    if (Math.Abs(layerHit.Y - curY) > MaxStepHeight)
                        continue;

                    double waterDepth = layerHit.Material == MaterialKind.Ice
                        ? 0.0
                        : World.GetWaterDepthAboveSurface(nx, nz, layerHit.Y);
                    if (waterDepth > MaxWadableWaterDepth)
                        continue;
                    if (layerHit.Material == MaterialKind.Bedrock && layerHit.Y > 0.6)
                        continue;

                    var nextNode = new GridNode(nextCoord.X, nextCoord.Z, layerIdx);
                    if (GetAliveUnitAt(nextCoord, layer: layerIdx, nearY: layerHit.Y) != null)
                        continue;

                    int stepCost = waterDepth > 0.1 ? 2 : 1;
                    int newCost = curCost + stepCost;
                    if (newCost > unit.Ap)
                        continue;

                    if (!dist.TryGetValue(nextNode, out int best) || newCost < best)
                    {
                        dist[nextNode] = newCost;
                        prev[nextNode] = cur;
                        heights[nextNode] = layerHit.Y;
                        pq.Enqueue(nextNode, newCost);
                    }
                }
            }
        }

        foreach (var kv in dist)
        {
            if (kv.Key == startNode)
                continue;

            var path = new List<GridNode>();
            var c = kv.Key;
            while (c != startNode)
            {
                path.Add(c);
                c = prev[c];
            }
            path.Reverse();
            result[kv.Key] = (kv.Value, path);
        }

        return result;
    }

    public Dictionary<GridCoord, (int ApCost, List<GridCoord> Path)> ComputeReachableCells(Unit unit)
    {
        var nodes = ComputeReachableNodes(unit);
        var result = new Dictionary<GridCoord, (int ApCost, List<GridCoord> Path)>();
        foreach (var kv in nodes)
        {
            GridCoord c = kv.Key.Coord;
            if (!result.TryGetValue(c, out var existing) || kv.Value.ApCost < existing.ApCost)
                result[c] = (kv.Value.ApCost, kv.Value.Path.ConvertAll(n => n.Coord));
        }
        return result;
    }

    public ActionResult MoveUnit(string unitId, GridCoord destination)
    {
        Unit? unit = GetUnit(unitId);
        if (unit == null || !unit.IsAlive)
            return new ActionResult(false, "Unit not found or defeated.");

        var nodes = ComputeReachableNodes(unit);
        GridNode? bestNode = null;
        int bestCost = int.MaxValue;
        double bestYDiff = double.PositiveInfinity;
        foreach (var kv in nodes)
        {
            if (kv.Key.Coord != destination) continue;
            double yDiff = World.TryGetSurfaceForLayer(destination.X + 0.5, destination.Z + 0.5, kv.Key.Layer, out var h)
                ? Math.Abs(h.Y - unit.WorldY)
                : 0.0;
            if (kv.Value.ApCost < bestCost || (kv.Value.ApCost == bestCost && yDiff < bestYDiff))
            {
                bestCost = kv.Value.ApCost;
                bestYDiff = yDiff;
                bestNode = kv.Key;
            }
        }

        if (bestNode == null)
            return new ActionResult(false, $"Cell {destination} is unreachable with {unit.Ap} AP.");

        return MoveUnitToNode(unitId, bestNode.Value);
    }

    public ActionResult MoveUnitToNode(string unitId, GridNode destination)
    {
        if (Phase is TurnPhase.Victory or TurnPhase.Defeat)
            return new ActionResult(false, "Match is already over.");

        Unit? unit = GetUnit(unitId);
        if (unit == null || !unit.IsAlive)
            return new ActionResult(false, "Unit not found or defeated.");

        var reachable = ComputeReachableNodes(unit);
        if (!reachable.TryGetValue(destination, out var step))
            return new ActionResult(false, $"Node {destination} is unreachable with {unit.Ap} AP.");

        PushUndoSnapshot();
        GridCoord oldPos = unit.Position;
        unit.Ap -= step.ApCost;

        var executedPath = new List<GridCoord>(step.Path.Count);
        var pathHeights = new List<double>(step.Path.Count);

        foreach (var node in step.Path)
        {
            if (!unit.IsAlive || Phase is TurnPhase.Victory or TurnPhase.Defeat)
                break;

            unit.Position = node.Coord;
            unit.FloorLayer = node.Layer;
            unit.LastSnappedPosition = node.Coord;
            if (World.TryGetSurfaceForLayer(node.X + 0.5, node.Z + 0.5, node.Layer, out var layerHit))
                unit.WorldY = layerHit.Y;
            SnapAllUnitsToSurface();
            executedPath.Add(node.Coord);
            pathHeights.Add(unit.WorldY);

            NaturalTrapSimulation.ResolveTriggeredTraps(this, unit);
            if (!unit.IsAlive || Phase is TurnPhase.Victory or TurnPhase.Defeat)
                break;
            if (TryTriggerSpringTraps(unit))
                break;
            if (TryTriggerOverwatch(unit) && !unit.IsAlive)
                break;
        }

        if (executedPath.Count == 0)
        {
            executedPath.Add(unit.Position);
            pathHeights.Add(unit.WorldY);
        }

        Emit(new MoveEvent(unit.Id, oldPos, unit.Position, executedPath, pathHeights));

        if (unit.IsAlive && World.FireCells.Contains((unit.Position.X, unit.Position.Z)))
        {
            unit.IsOnFire = true;
            unit.IsWet = false;
            Emit(new FloatingTextEvent(new g3.Vector3d(unit.Position.X + 0.5, unit.WorldY + 1.8, unit.Position.Z + 0.5), "BURNING!", "orange"));
        }
        if (unit.IsAlive && World.BurningOilCells.ContainsKey((unit.Position.X, unit.Position.Z)))
        {
            unit.IsOnFire = true;
            unit.Hp = Math.Max(0, unit.Hp - 2);
            Emit(new FloatingTextEvent(new g3.Vector3d(unit.Position.X + 0.5, unit.WorldY + 1.8, unit.Position.Z + 0.5), "OIL FIRE -2", "orange"));
        }

        Log($"{unit.Name} moved to {unit.Position} (-{step.ApCost} AP).");
        EvaluateVictoryDefeat();
        CaptureReplayFrame();
        return new ActionResult(true, $"Moved to {unit.Position}");
    }

    public ActionResult SetOverwatch(string unitId)
    {
        if (Phase is TurnPhase.Victory or TurnPhase.Defeat)
            return new ActionResult(false, "Match is already over.");

        Unit? unit = GetUnit(unitId);
        if (unit == null || !unit.IsAlive)
            return new ActionResult(false, "Unit not found or defeated.");
        if (unit.Ap < OverwatchApCost)
            return new ActionResult(false, $"Need {OverwatchApCost} AP for Overwatch.");

        PushUndoSnapshot();
        unit.Ap -= OverwatchApCost;
        unit.IsOverwatch = true;
        Emit(new FloatingTextEvent(new g3.Vector3d(unit.Position.X + 0.5, unit.WorldY + 2.0, unit.Position.Z + 0.5), "OVERWATCH", "yellow"));
        Log($"{unit.Name} enters Overwatch (-{OverwatchApCost} AP).");
        return new ActionResult(true, $"{unit.Name} entered Overwatch");
    }

    public bool TryTriggerOverwatch(Unit movingUnit)
    {
        if (!movingUnit.IsAlive)
            return false;

        foreach (var watcher in Units)
        {
            if (!watcher.IsAlive || !watcher.IsOverwatch || watcher.Team == movingUnit.Team)
                continue;
            if (watcher.Position.EuclideanDistance(movingUnit.Position) > GetEffectiveAttackRange(watcher, movingUnit))
                continue;

            int dmg = ComputeExpectedAttackDamage(watcher, movingUnit, out LosResult los);
            if (!los.HasLineOfSight)
                continue;

            watcher.IsOverwatch = false;
            movingUnit.Hp = Math.Max(0, movingUnit.Hp - dmg);
            var fromPt = new g3.Vector3d(watcher.Position.X + 0.5, watcher.WorldY + 1.25, watcher.Position.Z + 0.5);
            var toPt = new g3.Vector3d(movingUnit.Position.X + 0.5, movingUnit.WorldY + 1.0, movingUnit.Position.Z + 0.5);
            Emit(new OverwatchEvent(watcher.Id, movingUnit.Id, fromPt, toPt, dmg, false));
            Emit(new AttackEvent(watcher.Id, movingUnit.Id, fromPt, toPt, dmg, los.Cover));
            Emit(new FloatingTextEvent(toPt + new g3.Vector3d(0, 1.2, 0), dmg > 0 ? $"OVERWATCH -{dmg}" : "ARMORED 0", dmg > 0 ? "yellow" : "white"));
            Log($"OVERWATCH! {watcher.Name} intercepted {movingUnit.Name} for {dmg} dmg!");
            EvaluateVictoryDefeat();
            return true;
        }

        return false;
    }

    public bool TryTriggerSpringTraps(Unit movingUnit)
    {
        if (!movingUnit.IsAlive || SpringTraps.Count == 0)
            return false;

        int idx = SpringTraps.FindIndex(t => t.Cell == movingUnit.Position);
        if (idx < 0)
            return false;

        var trap = SpringTraps[idx];
        SpringTraps.RemoveAt(idx);

        // Execute zero-AP terrain cut at trap location using stored orientation
        TerrainActions.ExecuteFreeTrapCut(this, trap.Cell, trap.Orientation);
        Emit(new TrapTriggeredEvent(trap.OwnerUnitId, movingUnit.Id, trap.Cell, trap.Orientation));
        Emit(new FloatingTextEvent(
            new g3.Vector3d(movingUnit.Position.X + 0.5, movingUnit.WorldY + 2.0, movingUnit.Position.Z + 0.5),
            "SNAP TRAP!",
            "orange"));
        Log($"Spring-Cut Trap triggered under {movingUnit.Name} at {trap.Cell}!");
        EvaluateVictoryDefeat();
        return true;
    }

    public ActionResult Dash(string unitId)
    {
        if (Phase is TurnPhase.Victory or TurnPhase.Defeat)
            return new ActionResult(false, "Match is already over.");

        Unit? unit = GetUnit(unitId);
        if (unit == null || !unit.IsAlive)
            return new ActionResult(false, "Unit not found or defeated.");
        if (unit.DashCooldown > 0)
            return new ActionResult(false, $"Dash on cooldown ({unit.DashCooldown} turn(s) left).");

        PushUndoSnapshot();
        unit.Ap += 3;
        unit.DashCooldown = 2;
        Emit(new FloatingTextEvent(new g3.Vector3d(unit.Position.X + 0.5, unit.WorldY + 2.0, unit.Position.Z + 0.5), "DASH +3 AP!", "cyan"));
        Log($"{unit.Name} used Tactical Dash (+3 AP, 2-turn cooldown).");
        return new ActionResult(true, $"{unit.Name} dashed (+3 AP)");
    }

    public double GetEffectiveAttackRange(Unit attacker, Unit target)
    {
        double baseRange = attacker.Archetype == UnitArchetype.Colossus
            ? ColossusAttackRange
            : (attacker.Archetype == UnitArchetype.Ranger ? RangerAttackRange : AttackRange);
        var los = LineOfSight.Evaluate(World, attacker, target);
        return Math.Max(2.0, baseRange + los.ElevationRangeModifier);
    }

    public int ComputeExpectedAttackDamage(Unit attacker, Unit target, out LosResult los)
    {
        los = LineOfSight.Evaluate(World, attacker, target);
        if (target.Archetype == UnitArchetype.Colossus && !target.IsStaggered)
            return 0;
        int baseDmg = attacker.Team == Team.Enemy && attacker.Archetype != UnitArchetype.Colossus
            ? EnemyBaseAttackDamage
            : BaseAttackDamage;
        return Math.Max(1, baseDmg + los.ElevationDamageModifier - los.DamageReduction - target.RangedArmor);
    }

    public ActionResult Attack(string attackerId, string targetId)
    {
        if (Phase is TurnPhase.Victory or TurnPhase.Defeat)
            return new ActionResult(false, "Match is already over.");

        Unit? attacker = GetUnit(attackerId);
        Unit? target = GetUnit(targetId);
        if (attacker == null || !attacker.IsAlive || target == null || !target.IsAlive)
            return new ActionResult(false, "Invalid attacker or target.");
        if (attacker.Team == target.Team)
            return new ActionResult(false, "Cannot attack allied unit.");
        if (attacker.Ap < AttackApCost)
            return new ActionResult(false, $"Need {AttackApCost} AP to attack.");

        double maxRange = GetEffectiveAttackRange(attacker, target);
        double dist = attacker.Position.EuclideanDistance(target.Position);
        if (dist > maxRange)
            return new ActionResult(false, $"Target out of range ({dist:F1}m > {maxRange:F1}m).");

        int damage = ComputeExpectedAttackDamage(attacker, target, out LosResult los);
        if (!los.HasLineOfSight)
            return new ActionResult(false, "Line of sight is blocked by terrain.");

        PushUndoSnapshot();
        attacker.Ap -= AttackApCost;
        target.Hp = Math.Max(0, target.Hp - damage);

        var fromPt = new g3.Vector3d(attacker.Position.X + 0.5, attacker.WorldY + 1.25, attacker.Position.Z + 0.5);
        var toPt = new g3.Vector3d(target.Position.X + 0.5, target.WorldY + 1.0, target.Position.Z + 0.5);
        Emit(new AttackEvent(attacker.Id, target.Id, fromPt, toPt, damage, los.Cover));
        string popup = (target.Archetype == UnitArchetype.Colossus && !target.IsStaggered)
            ? "ARMORED 0 (Stagger first!)"
            : $"-{damage}";
        Emit(new FloatingTextEvent(toPt + new g3.Vector3d(0, 1.0, 0), popup, damage == 0 ? "yellow" : "red"));

        string armorNote = target.Archetype == UnitArchetype.Colossus && !target.IsStaggered
            ? ", Colossus Armor blocked! Use Blast/Collapse/Shock"
            : (target.RangedArmor > 0 ? ", Shield -1" : "");
        string elevNote = los.HasHighGround ? ", High Ground +1 dmg/+2m" : (los.HasLowGround ? ", Low Ground -1 dmg/-1.5m" : "");
        Log($"{attacker.Name} shot {target.Name} for {damage} dmg ({los.Cover} cover{elevNote}{armorNote}, {target.Hp}/{target.MaxHp} HP).");
        EvaluateVictoryDefeat();
        CaptureReplayFrame();
        return new ActionResult(true, damage == 0 ? $"{target.Name} armor deflected shot (Stagger via Blast/Collapse/Shock)" : $"Hit {target.Name} for {damage} dmg ({los.Cover} cover)");
    }

    public bool IsBeaconIntact(GridCoord b)
    {
        if (!World.TryGetTopSolidSurface(b.X + 0.5, b.Z + 0.5, out var hit) ||
            hit.Material != MaterialKind.Stone)
            return false;

        // Because ExactMesh.Union dissolves the interior horizontal seam beneath a beacon,
        // sample the 4 surrounding points outside the 1m column to determine its platform floor.
        double floorY = double.NegativeInfinity;
        ReadOnlySpan<(double x, double z)> probes =
        [
            (b.X - 0.35, b.Z + 0.5),
            (b.X + 1.35, b.Z + 0.5),
            (b.X + 0.5, b.Z - 0.35),
            (b.X + 0.5, b.Z + 1.35),
        ];
        foreach (var (px, pz) in probes)
        {
            if (World.TryGetTopSolidSurface(px, pz, out var neighborHit) &&
                neighborHit.Material != MaterialKind.Stone &&
                neighborHit.Y < hit.Y - 0.1 &&
                neighborHit.Y > floorY)
            {
                floorY = neighborHit.Y;
            }
        }

        if (double.IsNegativeInfinity(floorY))
        {
            floorY = World.TryGetUnderlyingSurfaceY(b.X + 0.5, b.Z + 0.5, MaterialKind.Stone, out double underY)
                ? underY
                : -1.5;
        }
        return hit.Y > floorY + 1.65;
    }

    public int CountRemainingBeacons() => World.BeaconCells.Count(IsBeaconIntact);

    public void EvaluateVictoryDefeat()
    {
        if (!AlivePlayers.Any())
        {
            Phase = TurnPhase.Defeat;
            VictoryReason = "All player units were defeated.";
            Log("DEFEAT: All player units were defeated.");
            return;
        }

        if (Objective == MissionObjective.SiegeCitadel)
        {
            if (World.BeaconCells.Count > 0)
            {
                int remaining = CountRemainingBeacons();
                int destroyedTotal = World.BeaconCells.Count - remaining;
                while (DestroyedBeaconsProcessed < destroyedTotal)
                {
                    DestroyedBeaconsProcessed++;
                    Unit? boss = GetUnit("colossus");
                    if (boss != null && boss.IsAlive)
                    {
                        boss.Hp = Math.Max(0, boss.Hp - 6);
                        boss.IsStaggered = true;
                        Emit(new FloatingTextEvent(new g3.Vector3d(boss.Position.X + 0.5, boss.WorldY + 3.0, boss.Position.Z + 0.5), "BEACON SHATTERED -6! STAGGER!", "gold"));
                        Log($"Citadel Beacon destroyed! Stone Colossus takes 6 dmg and is STAGGERED ({boss.Hp}/{boss.MaxHp} HP).");
                    }
                }
            }

            Unit? citadelBoss = GetUnit("colossus");
            bool bossDead = citadelBoss != null && !citadelBoss.IsAlive;
            bool allBeaconsGone = World.BeaconCells.Count > 0 && CountRemainingBeacons() == 0;
            if (bossDead || allBeaconsGone)
            {
                Phase = TurnPhase.Victory;
                VictoryReason = bossDead ? "Citadel Colossus shattered!" : "All Citadel Power Beacons destroyed!";
                Log($"VICTORY: {VictoryReason}");
                return;
            }
        }
        else if (Objective == MissionObjective.DefeatColossus)
        {
            Unit? colossus = GetUnit("colossus");
            if (colossus != null && !colossus.IsAlive)
            {
                Phase = TurnPhase.Victory;
                VictoryReason = "Stone Colossus shattered!";
                Log("VICTORY: Stone Colossus shattered!");
                return;
            }
        }

        if (!AliveEnemies.Any())
        {
            Phase = TurnPhase.Victory;
            VictoryReason = "All enemies defeated!";
            Log("VICTORY: All enemies defeated!");
            return;
        }

        if (Objective == MissionObjective.DestroyStoneBeacons)
        {
            if (World.BeaconCells.Count > 0 && CountRemainingBeacons() == 0)
            {
                Phase = TurnPhase.Victory;
                VictoryReason = "All Stone Beacons shattered!";
                Log("VICTORY: All Stone Beacons shattered!");
                return;
            }
        }
        else if (Objective == MissionObjective.EliminateOrExtract)
        {
            var ez = World.ExitZone;
            foreach (var p in AlivePlayers)
            {
                if (p.Position.X >= ez.MinX && p.Position.X <= ez.MaxX && p.Position.Z >= ez.MinZ && p.Position.Z <= ez.MaxZ)
                {
                    Phase = TurnPhase.Victory;
                    VictoryReason = $"{p.Name} reached the Exit Zone!";
                    Log($"VICTORY: {p.Name} reached the Exit Zone!");
                    return;
                }
            }
        }
    }

    public void EndPlayerTurn(Action<GameState>? enemyTurnRunner = null, Action<GameState>? roundTick = null)
    {
        if (Phase != TurnPhase.PlayerTurn)
            return;

        ClearUndoStack();
        Phase = TurnPhase.EnemyTurn;
        foreach (var e in AliveEnemies)
        {
            e.IsOverwatch = false;
            e.Ap = e.IsStunned ? 0 : e.MaxAp;
            if (e.IsStunned)
            {
                Log($"{e.Name} is stunned and skips its turn!");
                e.IsStunned = false;
            }
        }

        enemyTurnRunner?.Invoke(this);
        EvaluateVictoryDefeat();
        if (Phase is TurnPhase.Victory or TurnPhase.Defeat)
            return;

        (roundTick ?? ElementalSimulation.TickRoundElements).Invoke(this);
        EvaluateVictoryDefeat();
        if (Phase is TurnPhase.Victory or TurnPhase.Defeat)
            return;

        TickTurnHazard();
        EvaluateVictoryDefeat();
        if (Phase is TurnPhase.Victory or TurnPhase.Defeat)
            return;

        TurnNumber++;
        Phase = TurnPhase.PlayerTurn;
        foreach (var p in AlivePlayers)
        {
            p.IsOverwatch = false;
            p.DashCooldown = Math.Max(0, p.DashCooldown - 1);
            p.Ap = p.IsStunned ? 0 : p.MaxAp;
            if (p.IsStunned)
            {
                Log($"{p.Name} is stunned and loses AP this turn!");
                p.IsStunned = false;
            }
        }

        if (GetUnit(SelectedUnitId)?.IsAlive != true)
        {
            SelectedUnitId = AlivePlayers.FirstOrDefault()?.Id;
        }

        EnemyAI.PlanIntents(this);
        Log($"--- Turn {TurnNumber}: Player Turn ---");
        CaptureReplayFrame();
    }

    private void TickTurnHazard()
    {
        if (ActiveHazard == HazardKind.None)
            return;

        HazardCountdown--;
        if (HazardCountdown > 0)
            return;

        HazardCountdown = 2;
        if (ActiveHazard == HazardKind.RisingTide)
        {
            if (Preset == ArenaPreset.SpireCavern)
                HazardCountdown = 4;
            double boostVol = Math.Max(4.0, World.ConservedWaterVolume * 0.12);
            World.ConservedWaterVolume += boostVol;
            World.WaterLevel += 0.18;
            ElementalSimulation.UpdateWaterFill(this);
            Emit(new HazardEvent("RisingTide", $"Rising Tide raised water to {World.WaterLevel:F2}m!", World.WaterLevel));
            Log($"HAZARD — RISING TIDE! Water surged (+{boostVol:F1} m³, level {World.WaterLevel:F2}m).");
        }
        else if (ActiveHazard == HazardKind.Aftershock)
        {
            var stressed = TerrainAnalysis.ComputeStructuralStressMap(World, 0.95);
            if (stressed.Count > 0)
            {
                TerrainActions.ExecuteFreeTrapCut(this, stressed[0].Cell, CutOrientation.NorthSouth);
            }
            StructuralAnalysis.ResolveUnsupported(this);
            Emit(new HazardEvent("Aftershock", "Seismic Aftershock rattled thin structures!", World.WaterLevel));
            Log("HAZARD — AFTERSHOCK! Unstable supports rattled.");
        }
    }
}
