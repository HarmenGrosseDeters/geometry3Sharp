using System;
using System.Collections.Generic;
using System.Linq;
using Cleavestone.Core.Geometry;
using g3;

namespace Cleavestone.Core.Rules;

public enum PreviewVerb
{
    Dig,
    Raise,
    Blast,
    Cut,
    Freeze,
    Ignite,
    Shock,
    Push,
    Reinforce,
    SpringCut,
    Tremor,
    PhaseSwap,
    Grapple,
    SpireBridge,
    TectonicSurge
}

public sealed record UnitImpactPreview(
    string UnitId,
    string UnitName,
    int HpDelta,
    bool Lethal,
    bool Stunned,
    bool Staggered,
    GridCoord FinalPos
);

public sealed record ConsequencePreview(
    bool Valid,
    string Summary,
    List<GridCoord> NewFloodedCells,
    List<GridCoord> DrainedCells,
    List<DMesh3> CollapsingChunks,
    List<UnitImpactPreview> UnitImpacts,
    List<string> CancelledIntentEnemyIds
)
{
    public static ConsequencePreview Invalid(string summary = "") => new(
        false,
        summary,
        new List<GridCoord>(),
        new List<GridCoord>(),
        new List<DMesh3>(),
        new List<UnitImpactPreview>(),
        new List<string>());
}

public static class ActionPreviewSimulator
{
    public static ConsequencePreview Simulate(
        GameState liveState,
        string unitId,
        PreviewVerb verb,
        GridCoord target,
        bool isRamp = false,
        RampFacing rampFacing = RampFacing.PosX,
        CutOrientation cutOrientation = CutOrientation.NorthSouth)
    {
        var waterBefore = CollectWaterCells(liveState.World);
        var hpBefore = liveState.Units.ToDictionary(u => u.Id, u => (u.Hp, u.IsStunned, u.IsStaggered, u.Position));

        // Build non-mutating sandbox clone with fresh throwaway GeometryLog and replay disabled
        TerrainWorld clonedWorld = liveState.World.DeepClone();
        var sandbox = new GameState(clonedWorld, liveState.Preset, liveState.Objective, liveState.Seed)
        {
            Phase = liveState.Phase,
            TurnNumber = liveState.TurnNumber,
            SelectedUnitId = liveState.SelectedUnitId,
            ElementBonusDamage = liveState.ElementBonusDamage,
            ElementBonusRange = liveState.ElementBonusRange,
            TerrainEditsCount = liveState.TerrainEditsCount,
            CollapsesCount = liveState.CollapsesCount,
            EarthReserve = liveState.EarthReserve,
            ActiveHazard = liveState.ActiveHazard,
            HazardCountdown = liveState.HazardCountdown,
            RecordReplayFrames = false
        };
        sandbox.Units.AddRange(liveState.Units.Select(u => u.Clone()));
        sandbox.SpringTraps.AddRange(liveState.SpringTraps);
        sandbox.PendingEnemyIntents.AddRange(liveState.PendingEnemyIntents);

        ActionResult res = verb switch
        {
            PreviewVerb.Dig => TerrainActions.Dig(sandbox, unitId, target),
            PreviewVerb.Raise => TerrainActions.Raise(sandbox, unitId, target, isRamp, rampFacing),
            PreviewVerb.Blast => TerrainActions.Blast(sandbox, unitId, target),
            PreviewVerb.Cut => TerrainActions.Cut(sandbox, unitId, target, cutOrientation),
            PreviewVerb.Freeze => ElementalSimulation.Freeze(sandbox, unitId, target),
            PreviewVerb.Ignite => ElementalSimulation.Ignite(sandbox, unitId, target),
            PreviewVerb.Shock => ElementalSimulation.Shock(sandbox, unitId, target),
            PreviewVerb.Push => TerrainActions.Push(sandbox, unitId, target),
            PreviewVerb.Reinforce => TerrainActions.Reinforce(sandbox, unitId, target),
            PreviewVerb.SpringCut => TerrainActions.SetSpringCut(sandbox, unitId, target, cutOrientation),
            PreviewVerb.Tremor => TerrainActions.Tremor(sandbox, unitId, target),
            PreviewVerb.PhaseSwap => TerrainActions.PhaseSwap(sandbox, unitId, target),
            PreviewVerb.Grapple => TerrainActions.Grapple(sandbox, unitId, target),
            PreviewVerb.SpireBridge => TerrainActions.SpireBridge(sandbox, unitId, target, cutOrientation),
            PreviewVerb.TectonicSurge => TerrainActions.TectonicSurge(sandbox, unitId, target),
            _ => new ActionResult(false, "Unknown verb")
        };

        if (!res.Success)
            return ConsequencePreview.Invalid(res.Message);

        var waterAfter = CollectWaterCells(sandbox.World);
        var newlyFlooded = waterAfter.Where(c => !waterBefore.Contains(c)).ToList();
        var drained = waterBefore.Where(c => !waterAfter.Contains(c)).ToList();

        var collapsingChunks = new List<DMesh3>();
        foreach (var ev in sandbox.RecentEvents)
        {
            if (ev is ChunkFallEvent cfe)
                collapsingChunks.Add(cfe.MeshBeforeDrop);
        }

        var impacts = new List<UnitImpactPreview>();
        foreach (var u in sandbox.Units)
        {
            if (!hpBefore.TryGetValue(u.Id, out var before))
                continue;
            int delta = u.Hp - before.Hp;
            if (delta != 0 || u.Position != before.Position ||
                (!before.IsStunned && u.IsStunned) || (!before.IsStaggered && u.IsStaggered))
            {
                impacts.Add(new UnitImpactPreview(
                    u.Id,
                    u.Name,
                    delta,
                    Lethal: before.Hp > 0 && u.Hp == 0,
                    Stunned: !before.IsStunned && u.IsStunned,
                    Staggered: !before.IsStaggered && u.IsStaggered,
                    u.Position));
            }
        }

        // Check which existing enemy telegraphed Shoot intents lose LOS or are neutralized
        var cancelledIntents = new List<string>();
        foreach (var intent in liveState.PendingEnemyIntents)
        {
            Unit? enemyAfter = sandbox.GetUnit(intent.EnemyId);
            if (enemyAfter == null || !enemyAfter.IsAlive || enemyAfter.IsStunned)
            {
                cancelledIntents.Add(intent.EnemyId);
                continue;
            }
            if (intent.Kind == IntentKind.Shoot && intent.TargetUnitId != null)
            {
                Unit? targetAfter = sandbox.GetUnit(intent.TargetUnitId);
                if (targetAfter == null || !targetAfter.IsAlive)
                {
                    cancelledIntents.Add(intent.EnemyId);
                    continue;
                }
                if (enemyAfter.Position.EuclideanDistance(targetAfter.Position) > sandbox.GetEffectiveAttackRange(enemyAfter, targetAfter) ||
                    !LineOfSight.Evaluate(sandbox.World, enemyAfter, targetAfter).HasLineOfSight)
                {
                    cancelledIntents.Add(intent.EnemyId);
                }
            }
        }

        var notes = new List<string> { res.Message };
        if (!liveState.World.AqueductBreached && sandbox.World.AqueductBreached) notes.Add("AQUEDUCT BREACH!");
        if (collapsingChunks.Count > 0) notes.Add($"COLLAPSE x{collapsingChunks.Count}");
        if (newlyFlooded.Count > 0) notes.Add($"Flood +{newlyFlooded.Count} cells");
        if (drained.Count > 0) notes.Add($"Drain -{drained.Count} cells");
        if (cancelledIntents.Count > 0) notes.Add($"Cancels {cancelledIntents.Count} enemy intent(s)");
        foreach (var imp in impacts.Where(i => i.Lethal || i.Staggered || i.Stunned || i.HpDelta < 0))
        {
            string tag = imp.Lethal ? "LETHAL" : (imp.Staggered ? "STAGGER" : (imp.Stunned ? "STUN" : $"{imp.HpDelta} HP"));
            notes.Add($"{imp.UnitName}: {tag}");
        }

        return new ConsequencePreview(
            true,
            string.Join(" | ", notes),
            newlyFlooded,
            drained,
            collapsingChunks,
            impacts,
            cancelledIntents);
    }

    private static HashSet<GridCoord> CollectWaterCells(TerrainWorld world)
    {
        var cells = new HashSet<GridCoord>();
        if (world.WaterMesh.TriangleCount == 0)
            return cells;

        for (int gx = 1; gx < world.Width - 1; gx++)
        {
            for (int gz = 1; gz < world.Depth - 1; gz++)
            {
                if (world.TryGetWaterSurface(gx + 0.5, gz + 0.5, out _))
                    cells.Add(new GridCoord(gx, gz));
            }
        }
        return cells;
    }
}