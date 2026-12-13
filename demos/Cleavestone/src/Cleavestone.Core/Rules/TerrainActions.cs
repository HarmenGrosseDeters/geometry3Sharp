using System;
using System.Collections.Generic;
using Cleavestone.Core.Geometry;
using g3;

namespace Cleavestone.Core.Rules;

public enum CutOrientation
{
    NorthSouth = 0, // Plane normal along X (slices across X)
    EastWest = 1    // Plane normal along Z (slices across Z)
}

public static class TerrainActions
{
    public const int DigApCost = 2;
    public const double DigRange = 5.0;

    public const int RaiseWallApCost = 2;
    public const int RaiseRampApCost = 3;
    public const double RaiseRange = 5.0;

    public const int BlastApCost = 4;
    public const double BlastRange = 6.0;
    public const double BlastRadius = 1.05;
    public const double BlastDamageRadius = 1.85;
    public const int BlastDamage = 4;

    public const int CutApCost = 3;
    public const double CutRange = 5.0;

    public const int PushApCost = 2;
    public const double PushRange = 1.8;

    public const int ReinforceApCost = 2;
    public const double ReinforceRange = 5.0;

    public const int SpringCutApCost = 2;
    public const double SpringCutRange = 5.0;

    public const int TremorApCost = 3;
    public const double TremorRange = 5.0;

    public const int TectonicSurgeApCost = 2;
    public const double TectonicSurgeRange = 6.0;
    public const double TectonicSurgeUplift = 1.65;

    public const int PhaseSwapApCost = 2;
    public const double PhaseSwapRange = 6.0;

    public const int GrappleApCost = 2;
    public const double GrappleRange = 9.0;

    public const int SpireBridgeApCost = 2;
    public const double SpireBridgeRange = 6.0;

    public static DMesh3 BuildDigTool(TerrainWorld world, GridCoord cell, out double surfaceY, out MaterialKind hitMat)
    {
        double wx = cell.X + 0.5;
        double wz = cell.Z + 0.5;
        if (!world.TryGetTopSolidSurface(wx, wz, out var hit))
        {
            surfaceY = 0.0;
            hitMat = MaterialKind.Bedrock;
            return new DMesh3();
        }

        surfaceY = hit.Y;
        hitMat = hit.Material;
        double minY = Math.Max(-1.95, surfaceY - 1.02);
        double maxY = surfaceY + 0.05;
        return TerrainMeshOps.CreateBox(cell.X, minY, cell.Z, cell.X + 1.0, maxY, cell.Z + 1.0);
    }

    public static DMesh3 BuildRaiseTool(TerrainWorld world, GridCoord cell, bool isRamp, RampFacing facing)
    {
        double wx = cell.X + 0.5;
        double wz = cell.Z + 0.5;
        double baseY = world.TryGetTopSolidSurface(wx, wz, out var hit) ? hit.Y : 0.0;
        double minY = baseY - 0.05;
        double maxY = baseY + 2.0;

        return isRamp
            ? TerrainMeshOps.CreateWedgeRamp(cell.X, minY, cell.Z, cell.X + 1.0, maxY, cell.Z + 1.0, facing)
            : TerrainMeshOps.CreateBox(cell.X, minY, cell.Z, cell.X + 1.0, maxY, cell.Z + 1.0);
    }

    public static DMesh3 BuildBlastTool(TerrainWorld world, GridCoord cell, out double centerY)
    {
        double wx = cell.X + 0.5;
        double wz = cell.Z + 0.5;
        double surfaceY = world.TryGetTopSolidSurface(wx, wz, out var hit) ? hit.Y : 0.0;
        // Keep blast above bedrock foundation (-2.0)
        centerY = Math.Max(-0.90, surfaceY - 0.15);
        return TerrainMeshOps.CreateSphere(new Vector3d(wx, centerY, wz), BlastRadius, edgeVertices: 5);
    }

    public static DMesh3 BuildCutTool(TerrainWorld world, GridCoord cell, CutOrientation orientation)
    {
        double wx = cell.X + 0.5;
        double wz = cell.Z + 0.5;
        double surfaceY = world.TryGetTopSolidSurface(wx, wz, out var hit) ? hit.Y : 0.0;
        double minY = Math.Max(-1.95, surfaceY - 2.0);
        double maxY = surfaceY + 2.2;
        const double halfThick = 0.06;
        const double halfSpan = 1.6;

        return orientation == CutOrientation.NorthSouth
            ? TerrainMeshOps.CreateBox(wx - halfThick, minY, wz - halfSpan, wx + halfThick, maxY, wz + halfSpan)
            : TerrainMeshOps.CreateBox(wx - halfSpan, minY, wz - halfThick, wx + halfSpan, maxY, wz + halfThick);
    }

    public static ActionResult Dig(GameState state, string unitId, GridCoord cell)
    {
        if (state.Phase is TurnPhase.Victory or TurnPhase.Defeat)
            return new ActionResult(false, "Match is already over.");

        Unit? unit = state.GetUnit(unitId);
        if (unit == null || !unit.IsAlive)
            return new ActionResult(false, "Unit not found or defeated.");
        if (unit.Ap < DigApCost)
            return new ActionResult(false, $"Need {DigApCost} AP to Dig.");
        if (unit.Position.EuclideanDistance(cell) > DigRange)
            return new ActionResult(false, $"Target cell {cell} is out of Dig range ({DigRange:F0}m).");
        if (!IsInsideArena(state.World, cell))
            return new ActionResult(false, "Cannot dig perimeter bedrock.");

        DMesh3 tool = BuildDigTool(state.World, cell, out double surfaceY, out MaterialKind hitMat);
        if (tool.TriangleCount == 0)
            return new ActionResult(false, "No terrain at target cell.");
        if (!MaterialProperties.IsDiggable(hitMat))
            return new ActionResult(false, $"Cannot Dig {hitMat} (use Blast or Cut on Stone; Bedrock is indestructible).");
        if (hitMat == MaterialKind.Earth && surfaceY <= -1.90)
            return new ActionResult(false, "Reached Bedrock floor.");

        TurnSnapshot snap = state.BeginRollbackableAction();
        if (state.World.BedrockClipMesh.TriangleCount > 0)
        {
            BooleanResult bedrockClipRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                tool,
                state.World.BedrockClipMesh,
                ExactMeshBoolean.Operations.Difference,
                hitMat,
                "Dig:ClipBedrock",
                state.World.Log);
            if (!bedrockClipRes.Success || bedrockClipRes.Mesh == null)
                return state.RollbackFailedAction(snap, bedrockClipRes.ErrorMessage);
            tool = bedrockClipRes.Mesh;
        }

        DMesh3? earthBefore = hitMat == MaterialKind.Earth && state.World.CountMaterialTriangles(MaterialKind.Earth) > 0
            ? state.World.ExtractMaterialMesh(MaterialKind.Earth)
            : null;

        if (tool.TriangleCount > 0 && state.World.SolidTerrain.TriangleCount > 0)
        {
            BooleanResult digRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                state.World.SolidTerrain,
                tool,
                ExactMeshBoolean.Operations.Difference,
                hitMat,
                "Dig",
                state.World.Log,
                preserveTriangleGroups: true,
                groupOffsets: new[] { 0, TerrainMeshOps.CutterGroupSentinel });
            if (!digRes.Success || digRes.Mesh == null)
                return state.RollbackFailedAction(snap, digRes.ErrorMessage);
            state.World.SetSolidTerrain(digRes.Mesh);
        }

        if (earthBefore != null)
        {
            var cropXZ = new AxisAlignedBox3d(
                new Vector3d(cell.X - 0.5, -3.0, cell.Z - 0.5),
                new Vector3d(cell.X + 1.5, 6.0, cell.Z + 1.5));
            DMesh3 earthAfter = state.World.ExtractMaterialMesh(MaterialKind.Earth);
            var (cutVol, _) = TerrainAnalysis.ComputeCutFillVolumes(earthBefore, earthAfter, cropXZ, state.World.Log);
            if (cutVol > 0.05)
                state.EarthReserve += Math.Min(4.0, cutVol);
        }

        unit.Ap -= DigApCost;
        state.TerrainEditsCount++;
        state.World.RebuildAllTrees();
        state.SnapAllUnitsToSurface();

        var aliveEnemiesBeforeEnv = state.CaptureAliveEnemyIds();
        StructuralAnalysis.ResolveUnsupported(state);

        // Apply ARAP physical bowing to surviving wood bridges or nearby non-beacon pillars
        bool arapDeformed = MeshDeformationOps.DeformComponentAtCellArap(state.World, MaterialKind.Wood, cell, sagMeters: 0.25);
        bool nearBeacon = false;
        foreach (var b in state.World.BeaconCells)
        {
            if (b.EuclideanDistance(cell) <= 2.0) { nearBeacon = true; break; }
        }
        if (!nearBeacon)
        {
            arapDeformed |= MeshDeformationOps.DeformComponentAtCellArap(
                state.World, MaterialKind.Stone, cell, sagMeters: 0.0, leanOffset: new Vector3d(0.24, 0.0, 0.14), twistRadians: 0.12);
        }
        if (arapDeformed)
        {
            state.World.RebuildAllTrees();
            state.SnapAllUnitsToSurface();
        }

        if (!ElementalSimulation.TryUpdateWaterFill(state, out _, out string waterFail))
            return state.RollbackFailedAction(snap, waterFail);
        if (!ElementalSimulation.TryCheckAndTriggerAqueductBreach(state, out string aqFail, cell) && !string.IsNullOrEmpty(aqFail))
            return state.RollbackFailedAction(snap, aqFail);

        state.AwardEnvironmentalKillRefund(unit, aliveEnemiesBeforeEnv, "Dig collapse/flood");
        NaturalTrapSimulation.ResolveTriggeredTraps(state, unit);
        state.EvaluateVictoryDefeat();
        state.Emit(new TerrainEditEvent("Dig", cell, hitMat, new Vector3d(cell.X + 0.5, surfaceY, cell.Z + 0.5)));
        state.Log($"{unit.Name} dug {hitMat} at {cell} (-{DigApCost} AP).");
        state.CaptureReplayFrame();
        return new ActionResult(true, $"Dug {hitMat} at {cell}");
    }

    /// <summary>
    /// Carves a 1.0 x 2.1 x 1.0 m walk-through tunnel bore at the caster's vertical elevation
    /// without removing any cliff plateau or bridge overhead.
    /// </summary>
    public static ActionResult DigTunnel(GameState state, string unitId, GridCoord cell)
    {
        if (state.Phase is TurnPhase.Victory or TurnPhase.Defeat)
            return new ActionResult(false, "Match is already over.");

        Unit? unit = state.GetUnit(unitId);
        if (unit == null || !unit.IsAlive)
            return new ActionResult(false, "Unit not found or defeated.");
        if (unit.Ap < DigApCost)
            return new ActionResult(false, $"Need {DigApCost} AP to Dig Tunnel.");
        if (unit.Position.EuclideanDistance(cell) > DigRange)
            return new ActionResult(false, $"Target cell {cell} is out of Dig Tunnel range ({DigRange:F0}m).");
        if (!IsInsideArena(state.World, cell))
            return new ActionResult(false, "Cannot dig tunnel outside arena.");

        double boreMinY = unit.WorldY - 0.05;
        double boreMaxY = unit.WorldY + 2.10;
        double wx = cell.X + 0.5;
        double wz = cell.Z + 0.5;
        double chestY = unit.WorldY + 1.05;

        // Odd-even vertical ray parity probe to confirm solid rock at caster chest height
        int crossingsAbove = 0;
        MaterialKind wallMaterial = MaterialKind.Earth;
        double rayY = 26.0;
        for (int iter = 0; iter < 16; iter++)
        {
            var probe = new Ray3d(new Vector3d(wx, rayY, wz), new Vector3d(0, -1, 0));
            int tid = state.World.SolidTerrainTree.FindNearestHitTriangle(probe, 56.0);
            if (tid == DMesh3.InvalidID) break;
            var intr = MeshQueries.TriangleIntersection(state.World.SolidTerrain, tid, probe);
            double hitY = rayY - intr.RayParameter;
            if (hitY <= chestY) break;
            crossingsAbove++;
            wallMaterial = state.World.GetTriangleMaterial(tid);
            rayY = hitY - 0.04;
        }
        if ((crossingsAbove & 1) == 0)
            return new ActionResult(false, "No tunnel wall at target cell.");
        if (!MaterialProperties.IsDiggable(wallMaterial))
            return new ActionResult(false, $"Cannot tunnel through {wallMaterial}.");

        TurnSnapshot snap = state.BeginRollbackableAction();
        DMesh3 boreBox = TerrainMeshOps.CreateBox(cell.X, boreMinY, cell.Z, cell.X + 1.0, boreMaxY, cell.Z + 1.0);
        if (state.World.BedrockClipMesh.TriangleCount > 0)
        {
            BooleanResult clip = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                boreBox, state.World.BedrockClipMesh, ExactMeshBoolean.Operations.Difference,
                wallMaterial, "DigTunnel:ClipBedrock", state.World.Log);
            if (!clip.Success || clip.Mesh == null)
                return state.RollbackFailedAction(snap, clip.ErrorMessage);
            boreBox = clip.Mesh;
        }

        if (boreBox.TriangleCount > 0 && state.World.SolidTerrain.TriangleCount > 0)
        {
            BooleanResult boreRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                state.World.SolidTerrain,
                boreBox,
                ExactMeshBoolean.Operations.Difference,
                wallMaterial,
                "DigTunnel",
                state.World.Log,
                preserveTriangleGroups: true,
                groupOffsets: new[] { 0, TerrainMeshOps.CutterGroupSentinel });
            if (!boreRes.Success || boreRes.Mesh == null)
                return state.RollbackFailedAction(snap, boreRes.ErrorMessage);
            state.World.SetSolidTerrain(boreRes.Mesh);
        }

        unit.Ap -= DigApCost;
        state.TerrainEditsCount++;
        state.World.RebuildAllTrees();
        state.SnapAllUnitsToSurface();

        var aliveEnemiesBeforeEnv = state.CaptureAliveEnemyIds();
        StructuralAnalysis.ResolveUnsupported(state);
        if (!ElementalSimulation.TryUpdateWaterFill(state, out _, out string waterFail))
            return state.RollbackFailedAction(snap, waterFail);
        state.AwardEnvironmentalKillRefund(unit, aliveEnemiesBeforeEnv, "Tunnel excavation");
        NaturalTrapSimulation.ResolveTriggeredTraps(state, unit);
        state.EvaluateVictoryDefeat();

        state.Emit(new TerrainEditEvent("DigTunnel", cell, wallMaterial, new Vector3d(wx, unit.WorldY + 1.0, wz)));
        state.Log($"{unit.Name} excavated a cliff tunnel at {cell} (Y={unit.WorldY:F1}m, -{DigApCost} AP).");
        state.CaptureReplayFrame();
        return new ActionResult(true, $"Dug tunnel at {cell}");
    }

    public static ActionResult Raise(GameState state, string unitId, GridCoord cell, bool isRamp, RampFacing facing)
    {
        if (state.Phase is TurnPhase.Victory or TurnPhase.Defeat)
            return new ActionResult(false, "Match is already over.");

        Unit? unit = state.GetUnit(unitId);
        if (unit == null || !unit.IsAlive)
            return new ActionResult(false, "Unit not found or defeated.");
        bool useReserve = isRamp && state.EarthReserve >= 2.0;
        int apCost = isRamp ? (useReserve ? RaiseWallApCost : RaiseRampApCost) : RaiseWallApCost;
        if (unit.Ap < apCost)
            return new ActionResult(false, $"Need {apCost} AP to Raise {(isRamp ? "Ramp" : "Wall")}.");
        if (unit.Position.EuclideanDistance(cell) > RaiseRange)
            return new ActionResult(false, $"Target cell {cell} is out of Raise range ({RaiseRange:F0}m).");
        if (!IsInsideArena(state.World, cell))
            return new ActionResult(false, "Cannot raise outside arena bounds.");
        if (state.GetAliveUnitAt(cell) != null)
            return new ActionResult(false, "Cannot raise terrain directly onto an occupied cell.");

        TurnSnapshot snap = state.BeginRollbackableAction();
        if (useReserve)
            state.EarthReserve = Math.Max(0.0, state.EarthReserve - 2.0);
        DMesh3 tool = BuildRaiseTool(state.World, cell, isRamp, facing);
        if (state.World.BedrockClipMesh.TriangleCount > 0)
        {
            BooleanResult clipRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                tool,
                state.World.BedrockClipMesh,
                ExactMeshBoolean.Operations.Difference,
                MaterialKind.Earth,
                "Raise:ClipBedrock",
                state.World.Log);
            if (!clipRes.Success || clipRes.Mesh == null)
                return state.RollbackFailedAction(snap, clipRes.ErrorMessage);
            tool = clipRes.Mesh;
        }

        DMesh3 taggedTool = TerrainMeshOps.TagMaterialGroup(tool, MaterialKind.Earth);
        BooleanResult unionRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
            state.World.SolidTerrain,
            taggedTool,
            ExactMeshBoolean.Operations.Union,
            MaterialKind.Earth,
            isRamp ? "RaiseRamp" : "RaiseWall",
            state.World.Log,
            preserveTriangleGroups: true,
            groupOffsets: new[] { 0, 0 });
        if (!unionRes.Success || unionRes.Mesh == null)
            return state.RollbackFailedAction(snap, unionRes.ErrorMessage);
        state.World.SetSolidTerrain(unionRes.Mesh);

        if (state.World.WaterMesh.TriangleCount > 0)
        {
            BooleanResult waterRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                state.World.WaterMesh,
                tool,
                ExactMeshBoolean.Operations.Difference,
                MaterialKind.Water,
                "Raise:DisplaceWater",
                state.World.Log);
            if (!waterRes.Success || waterRes.Mesh == null)
                return state.RollbackFailedAction(snap, waterRes.ErrorMessage);
            state.World.SetWaterMesh(waterRes.Mesh);
        }

        state.World.FireCells.Remove((cell.X, cell.Z));
        unit.Ap -= apCost;
        state.TerrainEditsCount++;
        state.World.RebuildAllTrees();
        state.SnapAllUnitsToSurface();

        double ry = state.World.TryGetTopSolidSurface(cell.X + 0.5, cell.Z + 0.5, out var rh) ? rh.Y : 1.0;
        state.Emit(new TerrainEditEvent("Raise", cell, MaterialKind.Earth, new Vector3d(cell.X + 0.5, ry, cell.Z + 0.5)));
        string shape = isRamp ? $"Earth ramp ({facing})" : "Earth wall";
        state.Log($"{unit.Name} raised {shape} at {cell} (-{apCost} AP).");
        return new ActionResult(true, $"Raised {shape} at {cell}");
    }

    public static ActionResult Blast(GameState state, string unitId, GridCoord cell)
    {
        if (state.Phase is TurnPhase.Victory or TurnPhase.Defeat)
            return new ActionResult(false, "Match is already over.");

        Unit? unit = state.GetUnit(unitId);
        if (unit == null || !unit.IsAlive)
            return new ActionResult(false, "Unit not found or defeated.");
        if (state.GetAvailableBlastCharges(unit) <= 0)
            return new ActionResult(false, "No Blast charges remaining.");
        if (unit.Ap < BlastApCost)
            return new ActionResult(false, $"Need {BlastApCost} AP to Blast.");
        if (unit.Position.EuclideanDistance(cell) > BlastRange)
            return new ActionResult(false, $"Target cell {cell} is out of Blast range ({BlastRange:F0}m).");
        if (!IsInsideArena(state.World, cell))
            return new ActionResult(false, "Cannot blast outside arena bounds.");

        TurnSnapshot snap = state.BeginRollbackableAction();
        DMesh3 sphere = BuildBlastTool(state.World, cell, out double centerY);
        if (state.World.BedrockClipMesh.TriangleCount > 0)
        {
            BooleanResult clipRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                sphere,
                state.World.BedrockClipMesh,
                ExactMeshBoolean.Operations.Difference,
                MaterialKind.Stone,
                "Blast:ClipBedrock",
                state.World.Log);
            if (!clipRes.Success || clipRes.Mesh == null)
                return state.RollbackFailedAction(snap, clipRes.ErrorMessage);
            sphere = clipRes.Mesh;
        }

        if (sphere.TriangleCount > 0 && state.World.SolidTerrain.TriangleCount > 0)
        {
            BooleanResult blastRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                state.World.SolidTerrain,
                sphere,
                ExactMeshBoolean.Operations.Difference,
                MaterialKind.Stone,
                "Blast",
                state.World.Log,
                preserveTriangleGroups: true,
                groupOffsets: new[] { 0, TerrainMeshOps.CutterGroupSentinel });
            if (!blastRes.Success || blastRes.Mesh == null)
                return state.RollbackFailedAction(snap, blastRes.ErrorMessage);
            state.World.SetSolidTerrain(blastRes.Mesh);
        }

        unit.Ap -= BlastApCost;
        state.TryConsumeBlastCharge(unit);
        state.TerrainEditsCount++;

        // AoE blast damage to units within 1.85m
        var center = new Vector3d(cell.X + 0.5, centerY, cell.Z + 0.5);
        state.Emit(new TerrainEditEvent("Blast", cell, MaterialKind.Stone, center));
        foreach (var target in state.Units)
        {
            if (!target.IsAlive) continue;
            var uPos = new Vector3d(target.Position.X + 0.5, target.WorldY + 0.5, target.Position.Z + 0.5);
            if (uPos.Distance(center) <= BlastDamageRadius)
            {
                target.Hp = Math.Max(0, target.Hp - BlastDamage);
                if (target.Archetype == UnitArchetype.Colossus)
                {
                    target.IsStaggered = true;
                    state.Emit(new FloatingTextEvent(uPos + new Vector3d(0, 2.2, 0), "STAGGERED!", "gold"));
                }
                state.Emit(new FloatingTextEvent(uPos + new Vector3d(0, 1.4, 0), $"BLAST -{BlastDamage}", "orange"));
                state.Log($"{target.Name} caught in Blast at {cell} (-{BlastDamage} HP)!");
            }
        }

        state.World.RebuildAllTrees();
        state.SnapAllUnitsToSurface();
        var aliveEnemiesBeforeCollapse = state.CaptureAliveEnemyIds();
        StructuralAnalysis.ResolveUnsupported(state);
        StructuralAnalysis.TryToppleTallPillar(state, cell, new Vector3d(cell.X - unit.Position.X, 0, cell.Z - unit.Position.Z), unit);
        NaturalTrapSimulation.TriggerSinkholesNear(state, cell, 2.2, unit);
        NaturalTrapSimulation.ResolveTriggeredTraps(state, unit);
        if (!ElementalSimulation.TryUpdateWaterFill(state, out _, out string waterFail))
            return state.RollbackFailedAction(snap, waterFail);
        if (!ElementalSimulation.TryCheckAndTriggerAqueductBreach(state, out string aqFail, cell) && !string.IsNullOrEmpty(aqFail))
            return state.RollbackFailedAction(snap, aqFail);
        state.AwardEnvironmentalKillRefund(unit, aliveEnemiesBeforeCollapse, "Blast collapse/flood");

        // Imprint scorch ring onto surviving terrain crater edges
        DMesh3 scorchCutter = TerrainMeshOps.CreateSphere(center, BlastRadius + 0.35, edgeVertices: 4);
        var scorchParts = new List<DMesh3>();
        if (state.World.ScorchOverlay.TriangleCount > 0)
            scorchParts.Add(state.World.ScorchOverlay);
        DMesh3 patch = TerrainMeshOps.ImprintSurfacePatch(
            state.World.SolidTerrain, scorchCutter, MaterialKind.Stone, "Blast:ImprintScorch", state.World.Log);
        if (patch.TriangleCount > 0)
            scorchParts.Add(patch);
        if (scorchParts.Count > 0)
            state.World.ScorchOverlay = TerrainMeshOps.CombineComponents(scorchParts);

        state.EvaluateVictoryDefeat();

        state.Log($"{unit.Name} blasted {cell} (-{BlastApCost} AP, {state.GetAvailableBlastCharges(unit)} charges left).");
        state.CaptureReplayFrame();
        return new ActionResult(true, $"Blasted {cell}");
    }

    public static ActionResult Cut(GameState state, string unitId, GridCoord cell, CutOrientation orientation)
    {
        if (state.Phase is TurnPhase.Victory or TurnPhase.Defeat)
            return new ActionResult(false, "Match is already over.");

        Unit? unit = state.GetUnit(unitId);
        if (unit == null || !unit.IsAlive)
            return new ActionResult(false, "Unit not found or defeated.");
        if (unit.Ap < CutApCost)
            return new ActionResult(false, $"Need {CutApCost} AP to Cut.");
        if (unit.Position.EuclideanDistance(cell) > CutRange)
            return new ActionResult(false, $"Target cell {cell} is out of Cut range ({CutRange:F0}m).");
        if (!IsInsideArena(state.World, cell))
            return new ActionResult(false, "Cannot cut outside arena bounds.");

        TurnSnapshot snap = state.BeginRollbackableAction();
        DMesh3 slab = BuildCutTool(state.World, cell, orientation);
        if (state.World.BedrockClipMesh.TriangleCount > 0)
        {
            BooleanResult clipRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                slab,
                state.World.BedrockClipMesh,
                ExactMeshBoolean.Operations.Difference,
                MaterialKind.Wood,
                "Cut:ClipBedrock",
                state.World.Log);
            if (!clipRes.Success || clipRes.Mesh == null)
                return state.RollbackFailedAction(snap, clipRes.ErrorMessage);
            slab = clipRes.Mesh;
        }

        if (slab.TriangleCount > 0 && state.World.SolidTerrain.TriangleCount > 0)
        {
            BooleanResult cutRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                state.World.SolidTerrain,
                slab,
                ExactMeshBoolean.Operations.Difference,
                MaterialKind.Wood,
                "Cut",
                state.World.Log,
                preserveTriangleGroups: true,
                groupOffsets: new[] { 0, TerrainMeshOps.CutterGroupSentinel });
            if (!cutRes.Success || cutRes.Mesh == null)
                return state.RollbackFailedAction(snap, cutRes.ErrorMessage);
            state.World.SetSolidTerrain(cutRes.Mesh);
        }

        unit.Ap -= CutApCost;
        state.TerrainEditsCount++;
        state.World.RebuildAllTrees();
        state.SnapAllUnitsToSurface();
        var aliveEnemiesBeforeEnv = state.CaptureAliveEnemyIds();
        StructuralAnalysis.ResolveUnsupported(state);

        // Apply ARAP physical bowing to surviving wood bridges or nearby non-beacon pillars
        bool arapDeformed = MeshDeformationOps.DeformComponentAtCellArap(state.World, MaterialKind.Wood, cell, sagMeters: 0.25);
        bool nearBeacon = false;
        foreach (var b in state.World.BeaconCells)
        {
            if (b.EuclideanDistance(cell) <= 2.0) { nearBeacon = true; break; }
        }
        if (!nearBeacon)
        {
            arapDeformed |= MeshDeformationOps.DeformComponentAtCellArap(
                state.World, MaterialKind.Stone, cell, sagMeters: 0.0, leanOffset: new Vector3d(0.24, 0.0, 0.14), twistRadians: 0.12);
        }
        if (arapDeformed)
        {
            state.World.RebuildAllTrees();
            state.SnapAllUnitsToSurface();
        }

        if (!ElementalSimulation.TryUpdateWaterFill(state, out _, out string waterFail))
            return state.RollbackFailedAction(snap, waterFail);
        if (!ElementalSimulation.TryCheckAndTriggerAqueductBreach(state, out string aqFail, cell) && !string.IsNullOrEmpty(aqFail))
            return state.RollbackFailedAction(snap, aqFail);

        state.AwardEnvironmentalKillRefund(unit, aliveEnemiesBeforeEnv, "Cut collapse/flood");
        NaturalTrapSimulation.ResolveTriggeredTraps(state, unit);
        state.EvaluateVictoryDefeat();
        double cy = state.World.TryGetTopSolidSurface(cell.X + 0.5, cell.Z + 0.5, out var ch) ? ch.Y : 0.0;
        state.Emit(new TerrainEditEvent("Cut", cell, ch?.Material ?? MaterialKind.Wood, new Vector3d(cell.X + 0.5, cy, cell.Z + 0.5)));
        state.Log($"{unit.Name} sliced {orientation} at {cell} (-{CutApCost} AP).");
        state.CaptureReplayFrame();
        return new ActionResult(true, $"Cut {orientation} at {cell}");
    }

    public static void ExecuteFreeTrapCut(GameState state, GridCoord cell, CutOrientation orientation)
    {
        TurnSnapshot snap = TurnSnapshot.Capture(state);
        DMesh3 slab = BuildCutTool(state.World, cell, orientation);
        if (state.World.BedrockClipMesh.TriangleCount > 0)
        {
            BooleanResult clipRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                slab,
                state.World.BedrockClipMesh,
                ExactMeshBoolean.Operations.Difference,
                MaterialKind.Wood,
                "TrapCut:ClipBedrock",
                state.World.Log);
            if (!clipRes.Success || clipRes.Mesh == null)
            {
                state.RestoreSnapshot(snap);
                state.Log($"Action failed: {clipRes.ErrorMessage}");
                return;
            }
            slab = clipRes.Mesh;
        }

        if (slab.TriangleCount > 0 && state.World.SolidTerrain.TriangleCount > 0)
        {
            BooleanResult trapRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                state.World.SolidTerrain,
                slab,
                ExactMeshBoolean.Operations.Difference,
                MaterialKind.Wood,
                "TrapCut",
                state.World.Log,
                preserveTriangleGroups: true,
                groupOffsets: new[] { 0, TerrainMeshOps.CutterGroupSentinel });
            if (!trapRes.Success || trapRes.Mesh == null)
            {
                state.RestoreSnapshot(snap);
                state.Log($"Action failed: {trapRes.ErrorMessage}");
                return;
            }
            state.World.SetSolidTerrain(trapRes.Mesh);
        }
        state.TerrainEditsCount++;
        state.World.RebuildAllTrees();
        state.SnapAllUnitsToSurface();
        StructuralAnalysis.ResolveUnsupported(state);

        // Apply ARAP physical bowing to surviving wood bridges or nearby non-beacon pillars
        bool arapDeformed = MeshDeformationOps.DeformComponentAtCellArap(state.World, MaterialKind.Wood, cell, sagMeters: 0.25);
        bool nearBeacon = false;
        foreach (var b in state.World.BeaconCells)
        {
            if (b.EuclideanDistance(cell) <= 2.0) { nearBeacon = true; break; }
        }
        if (!nearBeacon)
        {
            arapDeformed |= MeshDeformationOps.DeformComponentAtCellArap(
                state.World, MaterialKind.Stone, cell, sagMeters: 0.0, leanOffset: new Vector3d(0.24, 0.0, 0.14), twistRadians: 0.12);
        }
        if (arapDeformed)
        {
            state.World.RebuildAllTrees();
            state.SnapAllUnitsToSurface();
        }

        if (!ElementalSimulation.TryUpdateWaterFill(state, out _, out string wfFail))
        {
            state.RestoreSnapshot(snap);
            state.Log($"Action failed: {wfFail}");
            return;
        }
        if (!ElementalSimulation.TryCheckAndTriggerAqueductBreach(state, out string aqFail, cell) && !string.IsNullOrEmpty(aqFail))
        {
            state.RestoreSnapshot(snap);
            state.Log($"Action failed: {aqFail}");
        }
    }

    public static ActionResult Push(GameState state, string unitId, GridCoord targetCell)
    {
        if (state.Phase is TurnPhase.Victory or TurnPhase.Defeat)
            return new ActionResult(false, "Match is already over.");

        Unit? pusher = state.GetUnit(unitId);
        if (pusher == null || !pusher.IsAlive)
            return new ActionResult(false, "Unit not found or defeated.");
        if (pusher.Ap < PushApCost)
            return new ActionResult(false, $"Need {PushApCost} AP to Push.");
        if (pusher.Position.EuclideanDistance(targetCell) > PushRange || targetCell == pusher.Position)
            return new ActionResult(false, "Target must be an adjacent unit.");

        Unit? target = state.GetAliveUnitAt(targetCell);
        if (target == null)
            return new ActionResult(false, "No unit at target cell to push.");

        int dx = Math.Sign(targetCell.X - pusher.Position.X);
        int dz = Math.Sign(targetCell.Z - pusher.Position.Z);
        if (dx == 0 && dz == 0)
            return new ActionResult(false, "Invalid push direction.");

        state.PushUndoSnapshot();
        var aliveEnemiesBeforePush = state.CaptureAliveEnemyIds();
        pusher.Ap -= PushApCost;
        GridCoord startPos = target.Position;
        double startY = target.WorldY;
        int totalDmg = LaunchUnitAlongVector(state, target, dx, dz, 2, $"{pusher.Name} pushed {target.Name}", pusher);

        state.Emit(new PushEvent(target.Id, startPos, target.Position, startY, target.WorldY, totalDmg));
        state.AwardEnvironmentalKillRefund(pusher, aliveEnemiesBeforePush, "Push hazard");
        NaturalTrapSimulation.ResolveTriggeredTraps(state, pusher);
        state.EvaluateVictoryDefeat();
        state.Log($"{pusher.Name} pushed {target.Name} (-{PushApCost} AP).");
        state.CaptureReplayFrame();
        return new ActionResult(true, $"Pushed {target.Name}");
    }

    public static int LaunchUnitAlongVector(
        GameState state,
        Unit target,
        int dx,
        int dz,
        int distance,
        string sourceLabel,
        Unit? actor = null)
    {
        if (!target.IsAlive || (dx == 0 && dz == 0))
            return 0;

        int totalDmg = 0;
        int maxSteps = Math.Max(1, distance);
        bool slidedBonus = false;
        for (int step = 0; step < maxSteps; step++)
        {
            if (!target.IsAlive) break;
            var curCenter = new Vector3d(target.Position.X + 0.5, target.WorldY, target.Position.Z + 0.5);
            var sweptHit = TerrainAnalysis.ComputeSweptPushImpact(
                state.World, curCenter, new Vector3d(dx, 0.0, dz), state.World.Log);

            var next = new GridCoord(target.Position.X + dx, target.Position.Z + dz);
            if (!IsInsideArena(state.World, next) || state.GetAliveUnitAt(next, nearY: target.WorldY) != null ||
                (sweptHit.HitWall && sweptHit.ImpactFraction < 0.82))
            {
                target.Hp = Math.Max(0, target.Hp - 2);
                totalDmg += 2;
                state.Emit(new FloatingTextEvent(new Vector3d(target.Position.X + 0.5, target.WorldY + 2.0, target.Position.Z + 0.5), "SLAM -2", "orange"));
                state.Log($"{target.Name} slammed into obstacle from {sourceLabel} (-2 HP).");
                break;
            }

            if (!state.World.TryGetTopSolidSurface(next.X + 0.5, next.Z + 0.5, out var nextHit))
                break;

            if (nextHit.Y - target.WorldY > GameState.MaxStepHeight)
            {
                target.Hp = Math.Max(0, target.Hp - 2);
                totalDmg += 2;
                state.Emit(new FloatingTextEvent(new Vector3d(target.Position.X + 0.5, target.WorldY + 2.0, target.Position.Z + 0.5), "SLAM -2", "orange"));
                state.Log($"{target.Name} slammed into {nextHit.Material} wall from {sourceLabel} (-2 HP).");
                break;
            }

            double drop = target.WorldY - nextHit.Y;
            target.Position = next;
            target.WorldY = nextHit.Y;
            target.LastSnappedPosition = next;
            state.SnapAllUnitsToSurface();

            if (drop >= 1.2)
            {
                int fallDmg = 2 + (int)Math.Ceiling(drop);
                target.Hp = Math.Max(0, target.Hp - fallDmg);
                if (target.Archetype == UnitArchetype.Colossus)
                    target.IsStaggered = true;
                totalDmg += fallDmg;
                state.Emit(new FloatingTextEvent(new Vector3d(target.Position.X + 0.5, target.WorldY + 2.0, target.Position.Z + 0.5), $"FALL -{fallDmg}", "red"));
                state.Log($"{target.Name} fell {drop:F1}m off ledge (-{fallDmg} HP)!");
            }

            double waterDepth = nextHit.Material == MaterialKind.Ice
                ? 0.0
                : state.World.GetWaterDepthAboveSurface(next.X + 0.5, next.Z + 0.5, nextHit.Y);
            if (waterDepth > 1.0)
            {
                target.Hp = Math.Max(0, target.Hp - 3);
                totalDmg += 3;
                target.IsWet = true;
                target.IsStunned = true;
                state.Emit(new FloatingTextEvent(new Vector3d(target.Position.X + 0.5, target.WorldY + 2.1, target.Position.Z + 0.5), "SPLASH -3 STUN!", "cyan"));
                state.Log($"{target.Name} plunged into deep water (-3 HP, WET, STUNNED)!");
                break;
            }

            if (state.World.FireCells.Contains((next.X, next.Z)) || state.World.BurningOilCells.ContainsKey((next.X, next.Z)))
            {
                target.IsOnFire = true;
                target.IsWet = false;
                state.Emit(new FloatingTextEvent(new Vector3d(target.Position.X + 0.5, target.WorldY + 2.0, target.Position.Z + 0.5), "ON FIRE!", "orange"));
                state.Log($"{target.Name} was launched into Fire!");
            }

            if (step == maxSteps - 1 && !slidedBonus &&
                (nextHit.Material == MaterialKind.Ice || TerrainAnalysis.IsSteepSlope(nextHit.Normal, 20.0)))
            {
                slidedBonus = true;
                maxSteps++;
                state.Emit(new FloatingTextEvent(new Vector3d(next.X + 0.5, target.WorldY + 1.8, next.Z + 0.5), "SLIDE!", "cyan"));
            }
        }

        NaturalTrapSimulation.ResolveTriggeredTraps(state, actor);
        return totalDmg;
    }

    public static ActionResult Reinforce(GameState state, string unitId, GridCoord cell)
    {
        if (state.Phase is TurnPhase.Victory or TurnPhase.Defeat)
            return new ActionResult(false, "Match is already over.");

        Unit? unit = state.GetUnit(unitId);
        if (unit == null || !unit.IsAlive)
            return new ActionResult(false, "Unit not found or defeated.");
        if (unit.Ap < ReinforceApCost)
            return new ActionResult(false, $"Need {ReinforceApCost} AP to Reinforce.");
        if (unit.Position.EuclideanDistance(cell) > ReinforceRange)
            return new ActionResult(false, $"Target cell {cell} is out of Reinforce range ({ReinforceRange:F0}m).");
        if (!IsInsideArena(state.World, cell))
            return new ActionResult(false, "Cannot reinforce perimeter bedrock.");

        if (!state.World.TryGetTopSolidSurface(cell.X + 0.5, cell.Z + 0.5, out var hit) ||
            hit.Material == MaterialKind.Bedrock)
        {
            return new ActionResult(false, "Reinforce requires Earth, Wood, Stone, or Ice.");
        }

        DMesh3 targetMesh = state.World.ExtractMaterialMesh(hit.Material);
        if (targetMesh.TriangleCount == 0)
            return new ActionResult(false, "No reinforceable component found.");

        // Find the local component touching cell (keep operation fast on that component)
        var probe = new Vector3d(cell.X + 0.5, hit.Y, cell.Z + 0.5);
        DMesh3[] comps = MeshConnectedComponents.Separate(targetMesh);
        DMesh3? bestComp = null;
        double bestDist = double.PositiveInfinity;
        foreach (var c in comps)
        {
            if (c.TriangleCount == 0) continue;
            var tree = new DMeshAABBTree3(c, autoBuild: true);
            int tid = tree.FindNearestTriangle(probe);
            if (tid == DMesh3.InvalidID) continue;
            double d = MeshQueries.TriangleDistance(c, tid, probe).Get();
            if (d < bestDist)
            {
                bestDist = d;
                bestComp = c;
            }
        }

        if (bestComp == null || bestDist > 0.75)
            return new ActionResult(false, "No distinct terrain component to reinforce at cell.");

        // For large or non-closed material subsets, reinforce a closed 1.6m patch box instead
        DMesh3 seedPatch = bestComp.TriangleCount <= 80 && bestComp.IsClosed()
            ? bestComp
            : CreateBoxPatchAround(cell, hit.Y);

        TurnSnapshot snap = state.BeginRollbackableAction();
        DMesh3 shell = TerrainMeshOps.CreateReinforceShell(seedPatch, distance: 0.22, log: state.World.Log);
        if (state.World.BedrockClipMesh.TriangleCount > 0)
        {
            BooleanResult clipRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                shell, state.World.BedrockClipMesh, ExactMeshBoolean.Operations.Difference, hit.Material, "Reinforce:ClipBedrock", state.World.Log);
            if (!clipRes.Success || clipRes.Mesh == null)
                return state.RollbackFailedAction(snap, clipRes.ErrorMessage);
            shell = clipRes.Mesh;
        }
        shell = TerrainMeshOps.TagMaterialGroup(shell, hit.Material);
        BooleanResult reinfRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
            state.World.SolidTerrain,
            shell,
            ExactMeshBoolean.Operations.Union,
            hit.Material,
            "Reinforce:Union",
            state.World.Log,
            preserveTriangleGroups: true,
            groupOffsets: new[] { 0, 0 });
        if (!reinfRes.Success || reinfRes.Mesh == null)
            return state.RollbackFailedAction(snap, reinfRes.ErrorMessage);
        state.World.SetSolidTerrain(reinfRes.Mesh);

        unit.Ap -= ReinforceApCost;
        state.TerrainEditsCount++;
        state.World.RebuildAllTrees();
        state.SnapAllUnitsToSurface();
        state.Emit(new TerrainEditEvent("Reinforce", cell, hit.Material, new Vector3d(cell.X + 0.5, hit.Y, cell.Z + 0.5)));
        state.Emit(new FloatingTextEvent(new Vector3d(cell.X + 0.5, hit.Y + 1.5, cell.Z + 0.5), "REINFORCED!", "cyan"));
        state.Log($"{unit.Name} reinforced {hit.Material} at {cell} (-{ReinforceApCost} AP).");
        state.CaptureReplayFrame();
        return new ActionResult(true, $"Reinforced {hit.Material} at {cell}");
    }

    private static DMesh3 CreateBoxPatchAround(GridCoord cell, double topY) =>
        TerrainMeshOps.CreateBox(cell.X + 0.1, topY - 0.5, cell.Z + 0.1, cell.X + 0.9, topY + 0.1, cell.Z + 0.9);

    public static ActionResult SetSpringCut(GameState state, string unitId, GridCoord cell, CutOrientation orientation)
    {
        if (state.Phase is TurnPhase.Victory or TurnPhase.Defeat)
            return new ActionResult(false, "Match is already over.");

        Unit? unit = state.GetUnit(unitId);
        if (unit == null || !unit.IsAlive)
            return new ActionResult(false, "Unit not found or defeated.");
        if (unit.Ap < SpringCutApCost)
            return new ActionResult(false, $"Need {SpringCutApCost} AP for Spring-Cut Trap.");
        if (unit.Position.EuclideanDistance(cell) > SpringCutRange)
            return new ActionResult(false, $"Target cell {cell} is out of trap range ({SpringCutRange:F0}m).");
        if (!IsInsideArena(state.World, cell))
            return new ActionResult(false, "Cannot place trap outside arena bounds.");
        if (state.SpringTraps.Any(t => t.Cell == cell))
            return new ActionResult(false, "A Spring-Cut trap is already armed on this cell.");

        if (!state.World.TryGetTopSolidSurface(cell.X + 0.5, cell.Z + 0.5, out var hit) ||
            hit.Material is not (MaterialKind.Wood or MaterialKind.Ice))
        {
            return new ActionResult(false, "Spring-Cut Traps can only be rigged on Wood or Ice.");
        }

        state.PushUndoSnapshot();
        unit.Ap -= SpringCutApCost;
        state.SpringTraps.Add(new SpringTrap(unit.Id, cell, orientation));
        state.Emit(new FloatingTextEvent(new Vector3d(cell.X + 0.5, hit.Y + 1.4, cell.Z + 0.5), "TRAP ARMED", "orange"));
        state.Log($"{unit.Name} armed a Spring-Cut Trap at {cell} ({orientation}, -{SpringCutApCost} AP).");
        return new ActionResult(true, $"Armed Spring-Cut Trap at {cell}");
    }

    public static ActionResult Tremor(GameState state, string unitId, GridCoord cell)
    {
        if (state.Phase is TurnPhase.Victory or TurnPhase.Defeat)
            return new ActionResult(false, "Match is already over.");

        Unit? unit = state.GetUnit(unitId);
        if (unit == null || !unit.IsAlive)
            return new ActionResult(false, "Unit not found or defeated.");
        if (unit.Archetype != UnitArchetype.Vanguard)
            return new ActionResult(false, "Tremor is Kael's Vanguard signature skill.");
        if (unit.Ap < TremorApCost)
            return new ActionResult(false, $"Need {TremorApCost} AP for Tremor.");
        if (unit.Position.EuclideanDistance(cell) > TremorRange)
            return new ActionResult(false, $"Target cell {cell} is out of Tremor range ({TremorRange:F0}m).");
        if (!IsInsideArena(state.World, cell))
            return new ActionResult(false, "Cannot target outside arena.");

        TurnSnapshot snap = state.BeginRollbackableAction();
        unit.Ap -= TremorApCost;

        var stressed = TerrainAnalysis.ComputeStructuralStressMap(state.World, 1.30);
        int shatteredCount = 0;
        foreach (var sc in stressed)
        {
            if (sc.Cell.EuclideanDistance(cell) > 2.5)
                continue;
            DMesh3 smashBox = TerrainMeshOps.CreateBox(sc.Cell.X - 0.1, sc.WorldPos.y - 1.2, sc.Cell.Z - 0.1, sc.Cell.X + 1.1, sc.WorldPos.y + 1.5, sc.Cell.Z + 1.1);
            if (state.World.BedrockClipMesh.TriangleCount > 0)
            {
                BooleanResult clipRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                    smashBox, state.World.BedrockClipMesh, ExactMeshBoolean.Operations.Difference, sc.Material, "Tremor:ClipBedrock", state.World.Log);
                if (!clipRes.Success || clipRes.Mesh == null)
                    return state.RollbackFailedAction(snap, clipRes.ErrorMessage);
                smashBox = clipRes.Mesh;
            }
            if (smashBox.TriangleCount == 0)
                continue;
            BooleanResult crackRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                state.World.SolidTerrain,
                smashBox,
                ExactMeshBoolean.Operations.Difference,
                sc.Material,
                "Tremor:Crack",
                state.World.Log,
                preserveTriangleGroups: true,
                groupOffsets: new[] { 0, TerrainMeshOps.CutterGroupSentinel });
            if (!crackRes.Success || crackRes.Mesh == null)
                return state.RollbackFailedAction(snap, crackRes.ErrorMessage);
            state.World.SetSolidTerrain(crackRes.Mesh);
            shatteredCount++;
            if (shatteredCount >= 2) break;
        }

        state.TerrainEditsCount++;
        state.World.RebuildAllTrees();
        state.SnapAllUnitsToSurface();
        var aliveEnemiesBeforeEnv = state.CaptureAliveEnemyIds();
        StructuralAnalysis.ResolveUnsupported(state);

        // Apply ARAP physical bowing to surviving wood bridges or nearby non-beacon pillars
        bool arapDeformed = MeshDeformationOps.DeformComponentAtCellArap(state.World, MaterialKind.Wood, cell, sagMeters: 0.25);
        bool nearBeacon = false;
        foreach (var b in state.World.BeaconCells)
        {
            if (b.EuclideanDistance(cell) <= 2.0) { nearBeacon = true; break; }
        }
        if (!nearBeacon)
        {
            arapDeformed |= MeshDeformationOps.DeformComponentAtCellArap(
                state.World, MaterialKind.Stone, cell, sagMeters: 0.0, leanOffset: new Vector3d(0.24, 0.0, 0.14), twistRadians: 0.12);
        }
        if (arapDeformed)
        {
            state.World.RebuildAllTrees();
            state.SnapAllUnitsToSurface();
        }

        if (!ElementalSimulation.TryUpdateWaterFill(state, out _, out string waterFail))
            return state.RollbackFailedAction(snap, waterFail);
        if (!ElementalSimulation.TryCheckAndTriggerAqueductBreach(state, out string aqFail, cell) && !string.IsNullOrEmpty(aqFail))
            return state.RollbackFailedAction(snap, aqFail);
        state.AwardEnvironmentalKillRefund(unit, aliveEnemiesBeforeEnv, "Tremor collapse/flood");
        StructuralAnalysis.TryToppleTallPillar(state, cell, new Vector3d(cell.X - unit.Position.X, 0, cell.Z - unit.Position.Z), unit);
        NaturalTrapSimulation.TriggerSinkholesNear(state, cell, 2.2, unit);
        NaturalTrapSimulation.ResolveTriggeredTraps(state, unit);

        int hits = 0;
        foreach (var e in state.Units)
        {
            if (!e.IsAlive || e.Team == unit.Team) continue;
            if (e.Position.EuclideanDistance(cell) <= 2.2)
            {
                e.Hp = Math.Max(0, e.Hp - 2);
                if (e.Archetype == UnitArchetype.Colossus)
                    e.IsStaggered = true;
                hits++;
                state.Emit(new FloatingTextEvent(new Vector3d(e.Position.X + 0.5, e.WorldY + 1.9, e.Position.Z + 0.5),
                    e.Archetype == UnitArchetype.Colossus ? "TREMOR -2 STAGGER!" : "TREMOR -2", "gold"));
            }
        }

        double ty = state.World.TryGetTopSolidSurface(cell.X + 0.5, cell.Z + 0.5, out var th) ? th.Y : 0.0;
        state.Emit(new TerrainEditEvent("Tremor", cell, MaterialKind.Stone, new Vector3d(cell.X + 0.5, ty, cell.Z + 0.5)));
        state.EvaluateVictoryDefeat();
        state.Log($"{unit.Name} unleashed Tremor at {cell}: cracked {shatteredCount} support(s), hit {hits} enemy(s) (-{TremorApCost} AP).");
        state.CaptureReplayFrame();
        return new ActionResult(true, $"Tremor at {cell}");
    }

    public static ActionResult PhaseSwap(GameState state, string unitId, GridCoord cell)
    {
        if (state.Phase is TurnPhase.Victory or TurnPhase.Defeat)
            return new ActionResult(false, "Match is already over.");

        Unit? caster = state.GetUnit(unitId);
        if (caster == null || !caster.IsAlive)
            return new ActionResult(false, "Unit not found or defeated.");
        if (caster.Archetype != UnitArchetype.Sapper)
            return new ActionResult(false, "Phase Swap is Mira's Arcanist signature skill.");
        if (caster.Ap < PhaseSwapApCost)
            return new ActionResult(false, $"Need {PhaseSwapApCost} AP for Phase Swap.");
        if (caster.Position.EuclideanDistance(cell) > PhaseSwapRange || cell == caster.Position)
            return new ActionResult(false, $"Target must be a unit within {PhaseSwapRange:F0}m.");

        Unit? target = state.GetAliveUnitAt(cell);
        if (target == null)
            return new ActionResult(false, "Phase Swap requires a living unit on the target cell.");

        var los = LineOfSight.Evaluate(state.World, caster, target);
        if (!los.HasLineOfSight)
            return new ActionResult(false, "Phase Swap requires Line of Sight.");

        state.PushUndoSnapshot();
        caster.Ap -= PhaseSwapApCost;

        GridCoord casterOld = caster.Position;
        GridCoord targetOld = target.Position;
        caster.Position = targetOld;
        target.Position = casterOld;
        state.SnapAllUnitsToSurface();

        var aliveEnemiesBeforeTrap = state.CaptureAliveEnemyIds();
        state.TryTriggerSpringTraps(caster);
        state.TryTriggerSpringTraps(target);
        state.AwardEnvironmentalKillRefund(caster, aliveEnemiesBeforeTrap, "Phase Swap trap");

        state.Emit(new PushEvent(target.Id, targetOld, target.Position, target.WorldY, target.WorldY, 0));
        state.Emit(new FloatingTextEvent(new Vector3d(caster.Position.X + 0.5, caster.WorldY + 1.8, caster.Position.Z + 0.5), "PHASE SWAP!", "cyan"));
        state.Log($"{caster.Name} Phase-Swapped positions with {target.Name} (-{PhaseSwapApCost} AP).");
        state.EvaluateVictoryDefeat();
        state.CaptureReplayFrame();
        return new ActionResult(true, $"Swapped with {target.Name}");
    }

    public static DMesh3 BuildSpireBridgeTool(TerrainWorld world, Unit caster, GridCoord cell, CutOrientation orientation)
    {
        double wx = cell.X + 0.5;
        double wz = cell.Z + 0.5;
        double topY = Math.Max(caster.WorldY + 0.05, 0.15);
        double botY = topY - 0.45;
        return orientation == CutOrientation.NorthSouth
            ? TerrainMeshOps.CreateBox(wx - 0.75, botY, wz - 1.6, wx + 0.75, topY, wz + 1.6)
            : TerrainMeshOps.CreateBox(wx - 1.6, botY, wz - 0.75, wx + 1.6, topY, wz + 0.75);
    }

    public static ActionResult Grapple(GameState state, string unitId, GridCoord cell)
    {
        if (state.Phase is TurnPhase.Victory or TurnPhase.Defeat)
            return new ActionResult(false, "Match is already over.");

        Unit? ranger = state.GetUnit(unitId);
        if (ranger == null || !ranger.IsAlive)
            return new ActionResult(false, "Unit not found or defeated.");
        if (ranger.Archetype != UnitArchetype.Ranger)
            return new ActionResult(false, "Grapple is Vex's Ranger signature skill.");
        if (ranger.Ap < GrappleApCost)
            return new ActionResult(false, $"Need {GrappleApCost} AP to Grapple.");
        if (ranger.Position.EuclideanDistance(cell) > GrappleRange || cell == ranger.Position)
            return new ActionResult(false, $"Target must be within {GrappleRange:F0}m.");
        if (!IsInsideArena(state.World, cell))
            return new ActionResult(false, "Cannot grapple outside arena bounds.");
        if (state.GetAliveUnitAt(cell) != null)
            return new ActionResult(false, "Destination cell is occupied.");

        var info = state.GetCellInfo(cell);
        if (!info.Exists || !info.Walkable)
            return new ActionResult(false, "Target landing cell is not walkable.");

        state.PushUndoSnapshot();
        var fromPt = new Vector3d(ranger.Position.X + 0.5, ranger.WorldY + 1.2, ranger.Position.Z + 0.5);
        GridCoord oldPos = ranger.Position;
        ranger.Ap -= GrappleApCost;
        ranger.Position = cell;
        state.SnapAllUnitsToSurface();

        state.TryTriggerSpringTraps(ranger);
        state.TryTriggerOverwatch(ranger);

        var toPt = new Vector3d(ranger.Position.X + 0.5, ranger.WorldY + 1.0, ranger.Position.Z + 0.5);
        state.Emit(new GrappleEvent(ranger.Id, fromPt, toPt));
        state.Emit(new MoveEvent(ranger.Id, oldPos, ranger.Position, new[] { ranger.Position }, new[] { ranger.WorldY }));
        state.Emit(new FloatingTextEvent(toPt + new Vector3d(0, 1.2, 0), "GRAPPLE!", "cyan"));
        state.Log($"{ranger.Name} grappled up to {ranger.Position} (Y={ranger.WorldY:F1}m, -{GrappleApCost} AP).");
        state.EvaluateVictoryDefeat();
        state.CaptureReplayFrame();
        return new ActionResult(true, $"Grappled to {ranger.Position}");
    }

    public static ActionResult SpireBridge(GameState state, string unitId, GridCoord cell, CutOrientation orientation)
    {
        if (state.Phase is TurnPhase.Victory or TurnPhase.Defeat)
            return new ActionResult(false, "Match is already over.");

        Unit? caster = state.GetUnit(unitId);
        if (caster == null || !caster.IsAlive)
            return new ActionResult(false, "Unit not found or defeated.");
        if (caster.Archetype != UnitArchetype.Geomancer)
            return new ActionResult(false, "Spire Bridge is Orin's Geomancer signature skill.");
        if (caster.Ap < SpireBridgeApCost)
            return new ActionResult(false, $"Need {SpireBridgeApCost} AP for Spire Bridge.");
        if (caster.Position.EuclideanDistance(cell) > SpireBridgeRange)
            return new ActionResult(false, $"Target cell {cell} is out of Spire Bridge range ({SpireBridgeRange:F0}m).");
        if (!IsInsideArena(state.World, cell))
            return new ActionResult(false, "Cannot build bridge outside arena bounds.");

        TurnSnapshot snap = state.BeginRollbackableAction();
        DMesh3 slab = BuildSpireBridgeTool(state.World, caster, cell, orientation);
        if (state.World.BedrockClipMesh.TriangleCount > 0)
        {
            BooleanResult clipRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                slab, state.World.BedrockClipMesh, ExactMeshBoolean.Operations.Difference, MaterialKind.Stone, "SpireBridge:ClipBedrock", state.World.Log);
            if (!clipRes.Success || clipRes.Mesh == null)
                return state.RollbackFailedAction(snap, clipRes.ErrorMessage);
            slab = clipRes.Mesh;
        }
        slab = TerrainMeshOps.TagMaterialGroup(slab, MaterialKind.Stone);
        BooleanResult bridgeRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
            state.World.SolidTerrain,
            slab,
            ExactMeshBoolean.Operations.Union,
            MaterialKind.Stone,
            "SpireBridge",
            state.World.Log,
            preserveTriangleGroups: true,
            groupOffsets: new[] { 0, 0 });
        if (!bridgeRes.Success || bridgeRes.Mesh == null)
            return state.RollbackFailedAction(snap, bridgeRes.ErrorMessage);
        state.World.SetSolidTerrain(bridgeRes.Mesh);

        caster.Ap -= SpireBridgeApCost;
        state.TerrainEditsCount++;
        state.World.RebuildAllTrees();
        state.SnapAllUnitsToSurface();

        double by = state.World.TryGetTopSolidSurface(cell.X + 0.5, cell.Z + 0.5, out var bh) ? bh.Y : caster.WorldY;
        state.Emit(new TerrainEditEvent("SpireBridge", cell, MaterialKind.Stone, new Vector3d(cell.X + 0.5, by, cell.Z + 0.5)));
        state.Emit(new FloatingTextEvent(new Vector3d(cell.X + 0.5, by + 1.4, cell.Z + 0.5), "STONE SPAN!", "gold"));
        state.Log($"{caster.Name} extruded a 3m Stone Spire Bridge at {cell} (-{SpireBridgeApCost} AP).");
        state.CaptureReplayFrame();
        return new ActionResult(true, $"Built Stone Bridge at {cell}");
    }

    public static DMesh3 BuildTectonicSurgeTool(TerrainWorld world, GridCoord cell, GeometryLog? log = null)
    {
        double baseY = world.TryGetTopSolidSurface(cell.X + 0.5, cell.Z + 0.5, out var hit) ? hit.Y : 0.0;
        double minX = Math.Max(1.02, cell.X - 1.0);
        double maxX = Math.Min(world.Width - 1.02, cell.X + 2.0);
        double minZ = Math.Max(1.02, cell.Z - 1.0);
        double maxZ = Math.Min(world.Depth - 1.02, cell.Z + 2.0);
        DMesh3 patch = MeshDeformationOps.CreateSubdividedBox(minX, baseY - 0.55, minZ, maxX, baseY + 0.05, maxZ, edgeVertices: 7);
        var center = new Vector3d((minX + maxX) * 0.5, baseY + 0.05, (minZ + maxZ) * 0.5);
        double radius = Math.Min(maxX - minX, maxZ - minZ) * 0.5;
        return MeshDeformationOps.DeformTectonicMoundBiharmonic(patch, center, radius, TectonicSurgeUplift, log);
    }

    public static ActionResult TectonicSurge(GameState state, string unitId, GridCoord cell)
    {
        if (state.Phase is TurnPhase.Victory or TurnPhase.Defeat)
            return new ActionResult(false, "Match is already over.");

        Unit? caster = state.GetUnit(unitId);
        if (caster == null || !caster.IsAlive)
            return new ActionResult(false, "Unit not found or defeated.");
        if (caster.Ap < TectonicSurgeApCost)
            return new ActionResult(false, $"Need {TectonicSurgeApCost} AP for Tectonic Surge.");
        if (caster.Position.EuclideanDistance(cell) > TectonicSurgeRange)
            return new ActionResult(false, $"Target cell {cell} is out of Tectonic Surge range ({TectonicSurgeRange:F0}m).");
        if (!IsInsideArena(state.World, cell))
            return new ActionResult(false, "Cannot surge terrain outside arena bounds.");
        if (state.GetAliveUnitAt(cell) != null)
            return new ActionResult(false, "Cannot raise tectonic mound directly under a unit.");

        TurnSnapshot snap = state.BeginRollbackableAction();
        DMesh3 mound = BuildTectonicSurgeTool(state.World, cell, state.World.Log);
        if (state.World.BedrockClipMesh.TriangleCount > 0)
        {
            BooleanResult clipRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                mound, state.World.BedrockClipMesh, ExactMeshBoolean.Operations.Difference, MaterialKind.Earth, "TectonicSurge:ClipBedrock", state.World.Log);
            if (!clipRes.Success || clipRes.Mesh == null)
                return state.RollbackFailedAction(snap, clipRes.ErrorMessage);
            mound = clipRes.Mesh;
        }

        mound = TerrainMeshOps.TagMaterialGroup(mound, MaterialKind.Earth);
        BooleanResult surgeRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
            state.World.SolidTerrain,
            mound,
            ExactMeshBoolean.Operations.Union,
            MaterialKind.Earth,
            "TectonicSurge",
            state.World.Log,
            preserveTriangleGroups: true,
            groupOffsets: new[] { 0, 0 });
        if (!surgeRes.Success || surgeRes.Mesh == null)
            return state.RollbackFailedAction(snap, surgeRes.ErrorMessage);
        state.World.SetSolidTerrain(surgeRes.Mesh);

        caster.Ap -= TectonicSurgeApCost;
        state.TerrainEditsCount++;
        state.World.RebuildAllTrees();
        state.SnapAllUnitsToSurface();

        // Seismic shockwave hurts & staggers nearby enemies around the mound rim
        foreach (var e in state.Units)
        {
            if (!e.IsAlive || e.Team == caster.Team) continue;
            if (e.Position.EuclideanDistance(cell) <= 2.1)
            {
                e.Hp = Math.Max(0, e.Hp - 2);
                if (e.Archetype == UnitArchetype.Colossus)
                    e.IsStaggered = true;
                state.Emit(new FloatingTextEvent(new Vector3d(e.Position.X + 0.5, e.WorldY + 1.8, e.Position.Z + 0.5),
                    e.Archetype == UnitArchetype.Colossus ? "SURGE -2 STAGGER!" : "SURGE -2", "gold"));
            }
        }

        var aliveEnemiesBeforeEnv = state.CaptureAliveEnemyIds();
        if (!ElementalSimulation.TryUpdateWaterFill(state, out _, out string waterFail))
            return state.RollbackFailedAction(snap, waterFail);
        if (!ElementalSimulation.TryCheckAndTriggerAqueductBreach(state, out string aqFail, cell) && !string.IsNullOrEmpty(aqFail))
            return state.RollbackFailedAction(snap, aqFail);
        state.AwardEnvironmentalKillRefund(caster, aliveEnemiesBeforeEnv, "Tectonic Surge flood/collapse");

        double cy = state.World.TryGetTopSolidSurface(cell.X + 0.5, cell.Z + 0.5, out var ch) ? ch.Y : caster.WorldY;
        state.Emit(new TerrainEditEvent("TectonicSurge", cell, MaterialKind.Earth, new Vector3d(cell.X + 0.5, cy, cell.Z + 0.5)));
        state.Emit(new FloatingTextEvent(new Vector3d(cell.X + 0.5, cy + 1.2, cell.Z + 0.5), "TECTONIC SURGE!", "gold"));
        state.EvaluateVictoryDefeat();
        state.Log($"{caster.Name} raised a smooth Biharmonic Tectonic Surge at {cell} (-{TectonicSurgeApCost} AP).");
        state.CaptureReplayFrame();
        return new ActionResult(true, $"Tectonic Surge at {cell}");
    }

    public static bool IsInsideArena(TerrainWorld world, GridCoord cell) =>
        cell.X >= 1 && cell.X < world.Width - 1 &&
        cell.Z >= 1 && cell.Z < world.Depth - 1;

    public static bool IsInsideArena(GridCoord cell) =>
        cell.X >= 1 && cell.X < TerrainWorld.GridWidth - 1 &&
        cell.Z >= 1 && cell.Z < TerrainWorld.GridDepth - 1;
}
