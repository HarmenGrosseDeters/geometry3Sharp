using System.Collections.Generic;
using System.Linq;
using Cleavestone.Core.Geometry;

namespace Cleavestone.Core.Rules;

public sealed class TurnSnapshot
{
    public TerrainWorld World { get; }
    public List<Unit> Units { get; }
    public TurnPhase Phase { get; }
    public int TurnNumber { get; }
    public string? SelectedUnitId { get; }
    public List<string> CombatLog { get; }
    public List<EnemyIntent> PendingEnemyIntents { get; }
    public string VictoryReason { get; }
    public int ElementBonusDamage { get; }
    public double ElementBonusRange { get; }
    public int TerrainEditsCount { get; }
    public int CollapsesCount { get; }
    public double EarthReserve { get; }
    public List<SpringTrap> SpringTraps { get; }
    public HazardKind ActiveHazard { get; }
    public int HazardCountdown { get; }
    public int DestroyedBeaconsProcessed { get; }
    public int SquadBlastPool { get; }

    private TurnSnapshot(
        TerrainWorld world,
        List<Unit> units,
        TurnPhase phase,
        int turnNumber,
        string? selectedUnitId,
        List<string> combatLog,
        List<EnemyIntent> pendingEnemyIntents,
        string victoryReason,
        int elementBonusDamage,
        double elementBonusRange,
        int terrainEditsCount,
        int collapsesCount,
        double earthReserve,
        List<SpringTrap> springTraps,
        HazardKind activeHazard,
        int hazardCountdown,
        int destroyedBeaconsProcessed,
        int squadBlastPool)
    {
        World = world;
        Units = units;
        Phase = phase;
        TurnNumber = turnNumber;
        SelectedUnitId = selectedUnitId;
        CombatLog = combatLog;
        PendingEnemyIntents = pendingEnemyIntents;
        VictoryReason = victoryReason;
        ElementBonusDamage = elementBonusDamage;
        ElementBonusRange = elementBonusRange;
        TerrainEditsCount = terrainEditsCount;
        CollapsesCount = collapsesCount;
        EarthReserve = earthReserve;
        SpringTraps = springTraps;
        ActiveHazard = activeHazard;
        HazardCountdown = hazardCountdown;
        DestroyedBeaconsProcessed = destroyedBeaconsProcessed;
        SquadBlastPool = squadBlastPool;
    }

    public static TurnSnapshot Capture(GameState state) => new(
        state.World.DeepClone(),
        state.Units.Select(u => u.Clone()).ToList(),
        state.Phase,
        state.TurnNumber,
        state.SelectedUnitId,
        new List<string>(state.CombatLog),
        new List<EnemyIntent>(state.PendingEnemyIntents),
        state.VictoryReason,
        state.ElementBonusDamage,
        state.ElementBonusRange,
        state.TerrainEditsCount,
        state.CollapsesCount,
        state.EarthReserve,
        new List<SpringTrap>(state.SpringTraps),
        state.ActiveHazard,
        state.HazardCountdown,
        state.DestroyedBeaconsProcessed,
        state.SquadBlastPool);
}
