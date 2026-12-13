using System;
using System.Collections.Generic;
using System.Linq;
using Cleavestone.Core.Rules;
using g3;

namespace Cleavestone.Core.Geometry;

public sealed record ShockArc(Vector3d From, Vector3d To);

public static class ElementalSimulation
{
    public const int FreezeApCost = 2;
    public const double FreezeRange = 6.0;

    public const int IgniteApCost = 2;
    public const double IgniteRange = 6.0;

    public const int ShockApCost = 3;
    public const double ShockRange = 7.0;
    public const int ShockDamage = 3;
    public const int MaxShockChainHops = 7;

    public static List<ShockArc> LastShockArcs { get; } = new();

    /// <summary>
    /// Floods any excavated dry cells horizontally connected to existing Water,
    /// solving equilibrium WaterLevel to conserve ConservedWaterVolume (and draining at DrainCells).
    /// Extinguishes any Fire in newly flooded cells and spawns SteamClouds.
    /// </summary>
    public static int UpdateWaterFill(GameState state, bool forceRebuild = false)
    {
        TryUpdateWaterFill(state, out int floodedCount, out _, forceRebuild);
        return floodedCount;
    }

    public static bool TryUpdateWaterFill(
        GameState state,
        out int floodedCount,
        out string failureReason,
        bool forceRebuild = false)
    {
        floodedCount = 0;
        failureReason = "";
        TerrainWorld world = state.World;
        DMesh3 waterMesh = world.WaterMesh;
        if (waterMesh.TriangleCount == 0 && world.ConservedWaterVolume <= 0.05)
            return true;

        // Preserve any upper aqueduct water reservoirs (above Y=2.0) when regenerating the lower basin
        var preservedUpperWater = new List<DMesh3>();
        if (!world.AqueductBreached && world.UpperWaterVolume > 0.1 && waterMesh.TriangleCount > 0)
        {
            foreach (var comp in MeshConnectedComponents.Separate(waterMesh))
            {
                if (comp.TriangleCount > 0 && comp.CachedBounds.Min.y > 2.0)
                    preservedUpperWater.Add(comp);
            }
        }

        if (world.ConservedWaterVolume <= 0.0 && waterMesh.TriangleCount > 0)
        {
            world.ConservedWaterVolume = TerrainMeshOps.ComputeSignedVolume(waterMesh);
        }

        double prevWaterLevel = world.WaterLevel;
        var waterSeeds = new Queue<GridCoord>();
        var existingWaterCells = new HashSet<GridCoord>();
        var visited = new HashSet<GridCoord>();

        for (int gx = 1; gx < world.Width - 1; gx++)
        {
            for (int gz = 1; gz < world.Depth - 1; gz++)
            {
                double wx = gx + 0.5;
                double wz = gz + 0.5;
                if (world.TryGetWaterSurface(wx, wz, out double wTop) && wTop <= prevWaterLevel + 0.45)
                {
                    var cell = new GridCoord(gx, gz);
                    existingWaterCells.Add(cell);
                    visited.Add(cell);
                    waterSeeds.Enqueue(cell);
                }
            }
        }

        // Also seed from lower-basin Ice-capped cells so water can flood past frozen patches
        if (world.CountMaterialTriangles(MaterialKind.Ice) > 0)
        {
            for (int gx = 1; gx < world.Width - 1; gx++)
            {
                for (int gz = 1; gz < world.Depth - 1; gz++)
                {
                    var cell = new GridCoord(gx, gz);
                    if (visited.Contains(cell)) continue;
                    if (world.TryGetTopSolidSurface(cell.X + 0.5, cell.Z + 0.5, out var hit) &&
                        hit.Material == MaterialKind.Ice && hit.Y <= prevWaterLevel + 0.45)
                    {
                        visited.Add(cell);
                        waterSeeds.Enqueue(cell);
                    }
                }
            }
        }

        var newlyFlooded = new List<GridCoord>();
        bool drainTriggered = false;

        while (waterSeeds.Count > 0)
        {
            var cur = waterSeeds.Dequeue();
            foreach (var next in cur.Neighbors4())
            {
                if (!TerrainActions.IsInsideArena(world, next) || visited.Contains(next))
                    continue;

                if (!world.TryGetTopSolidSurface(next.X + 0.5, next.Z + 0.5, out var hit))
                    continue;

                bool floodable = (hit.Material == MaterialKind.Ice && hit.Y <= prevWaterLevel + 0.45) || hit.Y < prevWaterLevel - 0.05;
                if (!floodable)
                    continue;

                visited.Add(next);
                waterSeeds.Enqueue(next);

                if (hit.Material != MaterialKind.Ice && !existingWaterCells.Contains(next))
                {
                    newlyFlooded.Add(next);
                }

                if (world.DrainCells.Contains((next.X, next.Z)) && hit.Y <= -1.45)
                {
                    drainTriggered = true;
                }
            }
        }

        // Also check if an existing water cell itself became a deep drain
        if (!drainTriggered)
        {
            foreach (var wc in visited)
            {
                if (world.DrainCells.Contains((wc.X, wc.Z)) &&
                    world.TryGetTopSolidSurface(wc.X + 0.5, wc.Z + 0.5, out var dHit) &&
                    dHit.Y <= -1.45)
                {
                    drainTriggered = true;
                    break;
                }
            }
        }

        if (!forceRebuild && newlyFlooded.Count == 0 && !drainTriggered)
            return true;

        if (drainTriggered && world.ConservedWaterVolume > 12.0)
        {
            double drained = world.ConservedWaterVolume - 10.0;
            world.ConservedWaterVolume = 10.0;
            state.Log($"Drain breached! {drained:F1} m³ of water drained out of the basin.");
        }

        // Extinguish fire and spawn Steam clouds in newly flooded cells
        foreach (var c in newlyFlooded)
        {
            if (world.FireCells.Remove((c.X, c.Z)))
            {
                world.SteamClouds[(c.X, c.Z)] = 2;
                state.Log($"Flooding extinguished fire at {c}, raising Steam cover!");
            }
        }

        // Sample floor heights on a 0.5m subgrid across all flooded cells to conserve water volume
        var floorSamples = new List<double>(visited.Count * 4);
        foreach (var c in visited)
        {
            for (int sx = 0; sx < 2; sx++)
            {
                for (int sz = 0; sz < 2; sz++)
                {
                    double wx = c.X + 0.25 + sx * 0.5;
                    double wz = c.Z + 0.25 + sz * 0.5;
                    double floorY = world.TryGetTopSolidSurface(wx, wz, out var hit, startY: prevWaterLevel + 0.05)
                        ? (hit.Material == MaterialKind.Ice ? prevWaterLevel - 0.35 : hit.Y)
                        : -2.0;
                    floorSamples.Add(floorY);
                }
            }
        }

        // Binary search equilibrium WaterLevel in [-1.95, 1.5]
        double lo = -1.95, hi = 1.50;
        for (int iter = 0; iter < 18; iter++)
        {
            double mid = 0.5 * (lo + hi);
            double vol = 0.0;
            for (int i = 0; i < floorSamples.Count; i++)
            {
                if (mid > floorSamples[i])
                    vol += (mid - floorSamples[i]) * 0.25;
            }
            if (vol < world.ConservedWaterVolume)
                lo = mid;
            else
                hi = mid;
        }

        double solvedLevel = 0.5 * (lo + hi);
        world.WaterLevel = solvedLevel;

        // Build row-merged closed boxes for the flooded basin up to solvedLevel
        var cellSet = new HashSet<(int X, int Z)>(visited.Select(c => (c.X, c.Z)));
        var envelopes = new List<DMesh3>();
        for (int gz = 1; gz < world.Depth - 1; gz++)
        {
            int gx = 1;
            while (gx < world.Width - 1)
            {
                if (!cellSet.Contains((gx, gz)))
                {
                    gx++;
                    continue;
                }
                int startX = gx;
                while (gx < world.Width - 1 && cellSet.Contains((gx, gz)))
                    gx++;
                envelopes.Add(TerrainMeshOps.CreateBox(startX, -1.95, gz, gx, solvedLevel, gz + 1.0));
            }
        }

        if (envelopes.Count > 0)
        {
            BooleanResult envRes = TerrainMeshOps.TryUnionMany(envelopes, MaterialKind.Water, "WaterFlood:Envelope", world.Log);
            if (!envRes.Success || envRes.Mesh == null)
            {
                failureReason = envRes.ErrorMessage;
                return false;
            }

            DMesh3 carvedWater = envRes.Mesh;
            if (world.SolidTerrain.TriangleCount > 0)
            {
                BooleanResult carveRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                    carvedWater,
                    world.SolidTerrain,
                    ExactMeshBoolean.Operations.Difference,
                    MaterialKind.Water,
                    "WaterFlood:MinusSolid",
                    world.Log);
                if (!carveRes.Success || carveRes.Mesh == null)
                {
                    failureReason = carveRes.ErrorMessage;
                    return false;
                }
                carvedWater = carveRes.Mesh;
            }
            if (preservedUpperWater.Count > 0)
            {
                if (carvedWater.TriangleCount > 0)
                    preservedUpperWater.Add(carvedWater);
                carvedWater = TerrainMeshOps.UnionMany(preservedUpperWater, MaterialKind.Water, "WaterFlood:CombineUpper", world.Log);
            }
            world.SetWaterMesh(carvedWater);
        }

        world.RebuildAllTrees();
        state.SnapAllUnitsToSurface();

        double totalVol = TerrainMeshOps.ComputeSignedVolume(world.WaterMesh);
        if (newlyFlooded.Count > 0)
        {
            var c0 = newlyFlooded[0];
            state.Emit(new ElementEvent("Flood", c0, new Vector3d(c0.X + 0.5, solvedLevel, c0.Z + 0.5), newlyFlooded.Count));
            state.Emit(new FloatingTextEvent(new Vector3d(c0.X + 0.5, solvedLevel + 1.2, c0.Z + 0.5), "FLOOD!", "cyan"));
        }
        state.Log($"Water adjusted to {solvedLevel:F2}m across {visited.Count} cells (volume: {totalVol:F2} m³).");
        floodedCount = newlyFlooded.Count;
        return true;
    }

    public static DMesh3 BuildFreezeTool(TerrainWorld world, GridCoord cell)
    {
        double topY = world.WaterLevel + 0.02;
        double botY = world.WaterLevel - 0.35;
        return TerrainMeshOps.CreateBox(cell.X - 1.0, botY, cell.Z - 1.0, cell.X + 2.0, topY, cell.Z + 2.0);
    }

    public static ActionResult Freeze(GameState state, string unitId, GridCoord cell)
    {
        if (state.Phase is TurnPhase.Victory or TurnPhase.Defeat)
            return new ActionResult(false, "Match is already over.");

        Unit? unit = state.GetUnit(unitId);
        if (unit == null || !unit.IsAlive)
            return new ActionResult(false, "Unit not found or defeated.");
        if (unit.Ap < FreezeApCost)
            return new ActionResult(false, $"Need {FreezeApCost} AP to Freeze.");
        double freezeRange = FreezeRange + state.ElementBonusRange;
        if (unit.Position.EuclideanDistance(cell) > freezeRange)
            return new ActionResult(false, $"Target cell {cell} is out of Freeze range ({freezeRange:F0}m).");

        DMesh3 water = state.World.WaterMesh;
        if (water.TriangleCount == 0)
            return new ActionResult(false, "No water to freeze.");

        TurnSnapshot snap = state.BeginRollbackableAction();
        DMesh3 freezeBox = BuildFreezeTool(state.World, cell);
        BooleanResult icePatchRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
            water,
            freezeBox,
            ExactMeshBoolean.Operations.Intersection,
            MaterialKind.Ice,
            "Freeze:IntersectWater",
            state.World.Log);
        if (!icePatchRes.Success || icePatchRes.Mesh == null)
            return state.RollbackFailedAction(snap, icePatchRes.ErrorMessage);

        DMesh3 icePatch = TerrainMeshOps.TagMaterialGroup(icePatchRes.Mesh, MaterialKind.Ice);
        double iceVol = TerrainMeshOps.ComputeSignedVolume(icePatch);
        if (icePatch.TriangleCount == 0 || iceVol < 0.05)
        {
            state.Undo();
            return new ActionResult(false, "No water in target 3x3 area to freeze.");
        }

        BooleanResult remWaterRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
            water,
            icePatch,
            ExactMeshBoolean.Operations.Difference,
            MaterialKind.Water,
            "Freeze:RemoveWater",
            state.World.Log);
        if (!remWaterRes.Success || remWaterRes.Mesh == null)
            return state.RollbackFailedAction(snap, remWaterRes.ErrorMessage);
        state.World.SetWaterMesh(remWaterRes.Mesh);

        BooleanResult addIceRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
            state.World.SolidTerrain,
            icePatch,
            ExactMeshBoolean.Operations.Union,
            MaterialKind.Ice,
            "Freeze:AddIce",
            state.World.Log,
            preserveTriangleGroups: true,
            groupOffsets: new[] { 0, 0 });
        if (!addIceRes.Success || addIceRes.Mesh == null)
            return state.RollbackFailedAction(snap, addIceRes.ErrorMessage);
        state.World.SetSolidTerrain(addIceRes.Mesh);
        state.World.ConservedWaterVolume = Math.Max(0.0, state.World.ConservedWaterVolume - iceVol);

        for (int dx = -1; dx <= 1; dx++)
            for (int dz = -1; dz <= 1; dz++)
                state.World.FireCells.Remove((cell.X + dx, cell.Z + dz));

        unit.Ap -= FreezeApCost;
        state.World.RebuildAllTrees();
        state.SnapAllUnitsToSurface();

        // Imprint frost rim on adjacent Earth shore
        DMesh3 earthMesh = state.World.ExtractMaterialMesh(MaterialKind.Earth);
        if (earthMesh.TriangleCount > 0)
        {
            DMesh3 frostCutter = TerrainMeshOps.CreateBox(cell.X - 1.2, state.World.WaterLevel - 0.5, cell.Z - 1.2, cell.X + 2.2, state.World.WaterLevel + 0.35, cell.Z + 2.2);
            DMesh3 frostPatch = TerrainMeshOps.ImprintSurfacePatch(
                earthMesh, frostCutter, MaterialKind.Earth, "Freeze:ImprintFrost", state.World.Log);
            if (frostPatch.TriangleCount > 0)
            {
                state.World.FrostOverlay = state.World.FrostOverlay.TriangleCount > 0
                    ? TerrainMeshOps.CombineComponents(new[] { state.World.FrostOverlay, frostPatch })
                    : frostPatch;
            }
        }

        state.Emit(new ElementEvent("Freeze", cell, new Vector3d(cell.X + 0.5, state.World.WaterLevel, cell.Z + 0.5), 1));
        state.Emit(new FloatingTextEvent(new Vector3d(cell.X + 0.5, state.World.WaterLevel + 1.1, cell.Z + 0.5), "FROZEN!", "cyan"));
        state.Log($"{unit.Name} froze water around {cell} into walkable Ice (-{FreezeApCost} AP).");
        return new ActionResult(true, $"Froze water at {cell}");
    }

    public static ActionResult Ignite(GameState state, string unitId, GridCoord cell)
    {
        if (state.Phase is TurnPhase.Victory or TurnPhase.Defeat)
            return new ActionResult(false, "Match is already over.");

        Unit? unit = state.GetUnit(unitId);
        if (unit == null || !unit.IsAlive)
            return new ActionResult(false, "Unit not found or defeated.");
        if (unit.Ap < IgniteApCost)
            return new ActionResult(false, $"Need {IgniteApCost} AP to Ignite.");
        double igniteRange = IgniteRange + state.ElementBonusRange;
        if (unit.Position.EuclideanDistance(cell) > igniteRange)
            return new ActionResult(false, $"Target cell {cell} is out of Ignite range ({igniteRange:F0}m).");
        if (!TerrainActions.IsInsideArena(state.World, cell))
            return new ActionResult(false, "Cannot ignite outside arena.");

        bool hasWater = state.World.GetWaterDepthAt(cell.X + 0.5, cell.Z + 0.5) > 0.05;
        bool hasSolid = state.World.TryGetTopSolidSurface(cell.X + 0.5, cell.Z + 0.5, out var hit);
        bool submerged = hasWater && (!hasSolid || hit!.Y <= state.World.WaterLevel + 0.05);

        // Fire melts Ice back into Water and emits a Steam cloud
        if (hasSolid && hit!.Material == MaterialKind.Ice)
        {
            TurnSnapshot snap = state.BeginRollbackableAction();
            DMesh3 meltBox = BuildClampedMaterialCutterBox(
                state.World,
                cell,
                MaterialKind.Ice,
                0.05,
                Math.Max(state.World.WaterLevel - 0.6, FindHighestNonMaterialYBelow(state.World, cell, MaterialKind.Ice, hit.Y, state.World.WaterLevel - 0.6)),
                Math.Max(state.World.WaterLevel + 0.2, hit.Y + 0.2));

            BooleanResult meltedRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                state.World.SolidTerrain,
                meltBox,
                ExactMeshBoolean.Operations.Intersection,
                MaterialKind.Ice,
                "FireMeltIce:Slice",
                state.World.Log);
            if (!meltedRes.Success || meltedRes.Mesh == null)
                return state.RollbackFailedAction(snap, meltedRes.ErrorMessage);
            DMesh3 melted = meltedRes.Mesh;

            BooleanResult remainingSolidRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                state.World.SolidTerrain,
                meltBox,
                ExactMeshBoolean.Operations.Difference,
                MaterialKind.Ice,
                "FireMeltIce:RemoveIce",
                state.World.Log,
                preserveTriangleGroups: true,
                groupOffsets: new[] { 0, TerrainMeshOps.CutterGroupSentinel });
            if (!remainingSolidRes.Success || remainingSolidRes.Mesh == null)
                return state.RollbackFailedAction(snap, remainingSolidRes.ErrorMessage);
            state.World.SetSolidTerrain(remainingSolidRes.Mesh);

            if (melted.TriangleCount > 0)
            {
                double meltedVol = TerrainMeshOps.ComputeSignedVolume(melted);
                BooleanResult restoredWaterRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                    state.World.WaterMesh,
                    melted,
                    ExactMeshBoolean.Operations.Union,
                    MaterialKind.Water,
                    "FireMeltIce:RestoreWater",
                    state.World.Log);
                if (!restoredWaterRes.Success || restoredWaterRes.Mesh == null)
                    return state.RollbackFailedAction(snap, restoredWaterRes.ErrorMessage);
                state.World.SetWaterMesh(restoredWaterRes.Mesh);
                state.World.ConservedWaterVolume += meltedVol;
            }

            state.World.SteamClouds[(cell.X, cell.Z)] = 2;
            unit.Ap -= IgniteApCost;
            state.World.RebuildAllTrees();
            state.SnapAllUnitsToSurface();
            StructuralAnalysis.ResolveUnsupported(state);
            state.Log($"{unit.Name} melted Ice at {cell} into Water & Steam (-{IgniteApCost} AP).");
            return new ActionResult(true, $"Melted Ice at {cell}");
        }

        // Igniting any natural Oil slick cell sets the entire connected slick ablaze for 2 turns
        if (state.World.OilCells.Contains((cell.X, cell.Z)))
        {
            state.PushUndoSnapshot();
            var slick = NaturalTrapSimulation.CollectConnectedOilCells(state.World, cell);
            int hitCount = 0;
            foreach (var oc in slick)
            {
                state.World.BurningOilCells[(oc.X, oc.Z)] = 2;
                state.World.SteamClouds[(oc.X, oc.Z)] = 2;
                var victim = state.GetAliveUnitAt(oc);
                if (victim != null)
                {
                    int oilDmg = 3 + state.ElementBonusDamage;
                    victim.Hp = Math.Max(0, victim.Hp - oilDmg);
                    victim.IsOnFire = true;
                    victim.IsWet = false;
                    hitCount++;
                    state.Emit(new FloatingTextEvent(new Vector3d(oc.X + 0.5, victim.WorldY + 1.8, oc.Z + 0.5), $"OIL FIRE -{oilDmg}!", "orange"));
                }
            }
            unit.Ap -= IgniteApCost;
            state.EvaluateVictoryDefeat();
            state.Emit(new ElementEvent("OilFire", cell, new Vector3d(cell.X + 0.5, state.World.WaterLevel + 0.1, cell.Z + 0.5), slick.Count));
            state.Emit(new FloatingTextEvent(new Vector3d(cell.X + 0.5, state.World.WaterLevel + 1.2, cell.Z + 0.5), $"OIL SLICK IGNITED x{slick.Count}!", "orange"));
            state.Log($"{unit.Name} ignited an oil slick at {cell} ({slick.Count} cells, {hitCount} unit(s) scorched, -{IgniteApCost} AP).");
            return new ActionResult(true, $"Ignited {slick.Count} connected oil slick cells");
        }

        // Fire hitting submerged water flash-boils a 3-cell Steam screen
        if (submerged)
        {
            state.PushUndoSnapshot();
            state.World.SteamClouds[(cell.X, cell.Z)] = 2;
            foreach (var nbr in cell.Neighbors4())
            {
                if (TerrainActions.IsInsideArena(state.World, nbr) && state.World.TryGetWaterSurface(nbr.X + 0.5, nbr.Z + 0.5, out _))
                    state.World.SteamClouds[(nbr.X, nbr.Z)] = 2;
            }
            unit.Ap -= IgniteApCost;
            state.Emit(new ElementEvent("Steam", cell, new Vector3d(cell.X + 0.5, state.World.WaterLevel, cell.Z + 0.5), 1));
            state.Emit(new FloatingTextEvent(new Vector3d(cell.X + 0.5, state.World.WaterLevel + 1.2, cell.Z + 0.5), "STEAM!", "white"));
            state.Log($"{unit.Name} flash-boiled Water at {cell} into Steam cover (-{IgniteApCost} AP).");
            return new ActionResult(true, $"Created Steam cloud at {cell}");
        }

        if (!hasSolid || hit!.Material != MaterialKind.Wood)
        {
            var targetUnit = state.GetAliveUnitAt(cell);
            if (targetUnit == null)
                return new ActionResult(false, "Ignite needs Wood, Ice, Water, or a unit.");

            state.PushUndoSnapshot();
            int scorchDmg = 2 + state.ElementBonusDamage;
            unit.Ap -= IgniteApCost;
            targetUnit.Hp = Math.Max(0, targetUnit.Hp - scorchDmg);
            targetUnit.IsOnFire = !targetUnit.IsWet;
            targetUnit.IsWet = false;
            state.EvaluateVictoryDefeat();
            state.Emit(new ElementEvent("Ignite", cell, new Vector3d(cell.X + 0.5, targetUnit.WorldY, cell.Z + 0.5), 1));
            state.Emit(new FloatingTextEvent(new Vector3d(cell.X + 0.5, targetUnit.WorldY + 1.8, cell.Z + 0.5), $"BURN -{scorchDmg}", "orange"));
            state.Log($"{unit.Name} scorched {targetUnit.Name} at {cell} (-{scorchDmg} HP).");
            return new ActionResult(true, $"Scorched {targetUnit.Name}");
        }

        state.PushUndoSnapshot();
        state.World.FireCells.Add((cell.X, cell.Z));
        var unitOnWood = state.GetAliveUnitAt(cell);
        if (unitOnWood != null)
        {
            unitOnWood.IsOnFire = true;
            unitOnWood.IsWet = false;
        }

        // Imprint scorch patch onto Wood
        DMesh3 woodMesh = state.World.ExtractMaterialMesh(MaterialKind.Wood);
        if (woodMesh.TriangleCount > 0)
        {
            DMesh3 scorchBox = TerrainMeshOps.CreateBox(cell.X - 0.1, hit.Y - 0.4, cell.Z - 0.1, cell.X + 1.1, hit.Y + 0.2, cell.Z + 1.1);
            DMesh3 woodScorch = TerrainMeshOps.ImprintSurfacePatch(
                woodMesh, scorchBox, MaterialKind.Wood, "Ignite:ImprintScorch", state.World.Log);
            if (woodScorch.TriangleCount > 0)
            {
                state.World.ScorchOverlay = state.World.ScorchOverlay.TriangleCount > 0
                    ? TerrainMeshOps.CombineComponents(new[] { state.World.ScorchOverlay, woodScorch })
                    : woodScorch;
            }
        }

        unit.Ap -= IgniteApCost;
        state.Log($"{unit.Name} ignited Wood at {cell} (-{IgniteApCost} AP).");
        return new ActionResult(true, $"Ignited Wood at {cell}");
    }

    public static void TickRoundElements(GameState state)
    {
        // Decay Steam clouds
        if (state.World.SteamClouds.Count > 0)
        {
            var keys = state.World.SteamClouds.Keys.ToList();
            foreach (var k in keys)
            {
                int rem = state.World.SteamClouds[k] - 1;
                if (rem <= 0) state.World.SteamClouds.Remove(k);
                else state.World.SteamClouds[k] = rem;
            }
        }

        // Burn units currently on fire
        foreach (var u in state.Units)
        {
            if (!u.IsAlive || !u.IsOnFire) continue;
            u.Hp = Math.Max(0, u.Hp - 2);
            state.Log($"{u.Name} takes 2 fire damage ({u.Hp}/{u.MaxHp} HP).");
            if (u.IsWet) u.IsOnFire = false;
        }

        if (state.World.FireCells.Count == 0)
        {
            NaturalTrapSimulation.TickRoundTraps(state);
            state.EvaluateVictoryDefeat();
            return;
        }

        var currentFires = state.World.FireCells.ToList();
        var nextFires = new HashSet<(int X, int Z)>();
        var burnBoxes = new List<DMesh3>();

        foreach (var (fx, fz) in currentFires)
        {
            if (!state.World.TryGetTopSolidSurface(fx + 0.5, fz + 0.5, out var hit) ||
                hit.Material != MaterialKind.Wood)
                continue;

            if (hit.Y <= state.World.WaterLevel + 0.05 &&
                state.World.GetWaterDepthAt(fx + 0.5, fz + 0.5) > 0.05)
            {
                state.World.SteamClouds[(fx, fz)] = 2;
                continue;
            }

            var coord = new GridCoord(fx, fz);
            double minY = Math.Max(hit.Y - 0.55, FindHighestNonMaterialYBelow(state.World, coord, MaterialKind.Wood, hit.Y, hit.Y - 0.55));
            burnBoxes.Add(BuildClampedMaterialCutterBox(state.World, coord, MaterialKind.Wood, 0.02, minY, hit.Y + 0.15));
            foreach (var nbr in coord.Neighbors4())
            {
                if (!TerrainActions.IsInsideArena(state.World, nbr)) continue;
                if (state.World.TryGetTopSolidSurface(nbr.X + 0.5, nbr.Z + 0.5, out var nhit) &&
                    nhit.Material == MaterialKind.Wood)
                {
                    if (nhit.Y <= state.World.WaterLevel + 0.05 &&
                        state.World.GetWaterDepthAt(nbr.X + 0.5, nbr.Z + 0.5) > 0.05)
                        continue;
                    nextFires.Add((nbr.X, nbr.Z));
                }
            }
        }

        if (burnBoxes.Count > 0 && state.World.CountMaterialTriangles(MaterialKind.Wood) > 0)
        {
            TurnSnapshot burnSnap = TurnSnapshot.Capture(state);
            BooleanResult burnUnionRes = TerrainMeshOps.TryUnionMany(burnBoxes, MaterialKind.Wood, "FireBurn:Union", state.World.Log);
            if (!burnUnionRes.Success || burnUnionRes.Mesh == null)
            {
                state.RestoreSnapshot(burnSnap);
                state.Log($"Action failed: {burnUnionRes.ErrorMessage}");
            }
            else
            {
                BooleanResult remSolidRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                    state.World.SolidTerrain,
                    burnUnionRes.Mesh,
                    ExactMeshBoolean.Operations.Difference,
                    MaterialKind.Wood,
                    "FireBurn:Subtract",
                    state.World.Log,
                    preserveTriangleGroups: true,
                    groupOffsets: new[] { 0, TerrainMeshOps.CutterGroupSentinel });
                if (!remSolidRes.Success || remSolidRes.Mesh == null)
                {
                    state.RestoreSnapshot(burnSnap);
                    state.Log($"Action failed: {remSolidRes.ErrorMessage}");
                }
                else
                {
                    state.World.SetSolidTerrain(remSolidRes.Mesh);
                    state.World.RebuildAllTrees();
                    state.SnapAllUnitsToSurface();
                    StructuralAnalysis.ResolveUnsupported(state);
                }
            }
        }

        state.World.FireCells.Clear();
        foreach (var c in currentFires.Concat(nextFires))
        {
            if (state.World.TryGetTopSolidSurface(c.X + 0.5, c.Z + 0.5, out var hit) &&
                hit.Material == MaterialKind.Wood)
            {
                if (hit.Y <= state.World.WaterLevel + 0.05 &&
                    state.World.GetWaterDepthAt(c.X + 0.5, c.Z + 0.5) > 0.05)
                {
                    state.World.SteamClouds[(c.X, c.Z)] = 2;
                    continue;
                }
                state.World.FireCells.Add(c);
                var u = state.GetAliveUnitAt(new GridCoord(c.X, c.Z));
                if (u != null) u.IsOnFire = true;
            }
        }

        NaturalTrapSimulation.TickRoundTraps(state);
        state.EvaluateVictoryDefeat();
    }

    public static ActionResult Shock(GameState state, string unitId, GridCoord cell)
    {
        if (state.Phase is TurnPhase.Victory or TurnPhase.Defeat)
            return new ActionResult(false, "Match is already over.");

        Unit? unit = state.GetUnit(unitId);
        if (unit == null || !unit.IsAlive)
            return new ActionResult(false, "Unit not found or defeated.");
        if (unit.Ap < ShockApCost)
            return new ActionResult(false, $"Need {ShockApCost} AP to Shock.");
        double shockRange = ShockRange + state.ElementBonusRange;
        if (unit.Position.EuclideanDistance(cell) > shockRange)
            return new ActionResult(false, $"Target cell {cell} is out of Shock range ({shockRange:F0}m).");

        state.PushUndoSnapshot();
        LastShockArcs.Clear();
        int dmg = ShockDamage + state.ElementBonusDamage;
        var casterOrigin = new Vector3d(unit.Position.X + 0.5, unit.WorldY + 1.1, unit.Position.Z + 0.5);
        var strikePoint = new Vector3d(cell.X + 0.5, state.World.WaterLevel, cell.Z + 0.5);
        if (state.World.TryGetTopSolidSurface(cell.X + 0.5, cell.Z + 0.5, out var sHit))
            strikePoint = new Vector3d(cell.X + 0.5, sHit.Y + 0.2, cell.Z + 0.5);

        LastShockArcs.Add(new ShockArc(casterOrigin, strikePoint));

        var hitUnits = new HashSet<string>();
        var waterConductedEnemies = new HashSet<string>();
        Unit? directTarget = state.GetAliveUnitAt(cell);
        bool directHitInWater = state.World.TryGetWaterSurface(cell.X + 0.5, cell.Z + 0.5, out _) || (directTarget?.IsWet == true);
        if (directTarget != null)
        {
            if (directHitInWater && directTarget.Team == Team.Enemy && directTarget.IsAlive)
                waterConductedEnemies.Add(directTarget.Id);
            directTarget.Hp = Math.Max(0, directTarget.Hp - dmg);
            if (directTarget.IsWet)
            {
                directTarget.IsStunned = true;
                if (directTarget.Archetype == UnitArchetype.Colossus)
                    directTarget.IsStaggered = true;
            }
            hitUnits.Add(directTarget.Id);
            state.Emit(new FloatingTextEvent(new Vector3d(directTarget.Position.X + 0.5, directTarget.WorldY + 1.9, directTarget.Position.Z + 0.5), $"-{dmg} SHOCK", "cyan"));
            state.Log($"{unit.Name} shocked {directTarget.Name} (-{dmg} HP).");
        }

        // Conduction capped at MaxShockChainHops along connected water cells
        DMesh3 waterMesh = state.World.WaterMesh;
        if (waterMesh.TriangleCount > 0)
        {
            bool cellInWater = state.World.TryGetWaterSurface(cell.X + 0.5, cell.Z + 0.5, out _) ||
                               (directTarget?.IsWet == true);

            if (cellInWater)
            {
                var reachedWaterCells = CollectWaterCellsWithinHops(state.World, cell, MaxShockChainHops);
                DMesh3[] waterComps = MeshConnectedComponents.Separate(waterMesh);
                var hitComps = new List<(DMesh3 Mesh, DMeshAABBTree3 Tree)>();
                var queryPt = new Vector3d(cell.X + 0.5, state.World.WaterLevel, cell.Z + 0.5);

                foreach (var wc in waterComps)
                {
                    if (wc.TriangleCount == 0) continue;
                    var tree = new DMeshAABBTree3(wc, autoBuild: true);
                    int tid = tree.FindNearestTriangle(queryPt);
                    if (tid != DMesh3.InvalidID && MeshQueries.TriangleDistance(wc, tid, queryPt).Get() <= 0.65)
                        hitComps.Add((wc, tree));
                }

                foreach (var other in state.Units)
                {
                    if (!other.IsAlive) continue;
                    if (!reachedWaterCells.Contains(other.Position)) continue;

                    var uPt = new Vector3d(other.Position.X + 0.5, other.WorldY, other.Position.Z + 0.5);
                    bool inSameWater = false;
                    foreach (var (wc, tree) in hitComps)
                    {
                        int tid = tree.FindNearestTriangle(uPt);
                        if (tid != DMesh3.InvalidID &&
                            MeshQueries.TriangleDistance(wc, tid, uPt).Get() <= (other.IsWet ? 0.55 : 0.25))
                        {
                            inSameWater = true;
                            break;
                        }
                    }

                    if (!inSameWater) continue;

                    if (other.Team == Team.Enemy && other.IsAlive)
                        waterConductedEnemies.Add(other.Id);

                    if (!hitUnits.Contains(other.Id))
                    {
                        other.Hp = Math.Max(0, other.Hp - dmg);
                        hitUnits.Add(other.Id);
                    }
                    other.IsStunned = true;
                    if (other.Archetype == UnitArchetype.Colossus)
                    {
                        other.IsStaggered = true;
                        state.Emit(new FloatingTextEvent(new Vector3d(other.Position.X + 0.5, other.WorldY + 2.5, other.Position.Z + 0.5), "STAGGERED!", "gold"));
                    }
                    LastShockArcs.Add(new ShockArc(strikePoint, new Vector3d(other.Position.X + 0.5, other.WorldY + 0.8, other.Position.Z + 0.5)));
                    state.Emit(new FloatingTextEvent(new Vector3d(other.Position.X + 0.5, other.WorldY + 2.0, other.Position.Z + 0.5), $"-{dmg} STUN!", "cyan"));
                    state.Log($"Lightning chained through water to {other.Name} (-{dmg} HP, STUNNED)!");
                }
            }
        }

        unit.Ap -= ShockApCost;
        state.AwardEnvironmentalKillRefund(unit, waterConductedEnemies, "Shock water conduction");
        state.Emit(new ElementEvent("Shock", cell, strikePoint, hitUnits.Count));
        state.EvaluateVictoryDefeat();
        return new ActionResult(true, $"Shock at {cell} hit {hitUnits.Count} unit(s)");
    }

    private static HashSet<GridCoord> CollectWaterCellsWithinHops(TerrainWorld world, GridCoord start, int maxHops)
    {
        var visited = new HashSet<GridCoord> { start };
        var queue = new Queue<(GridCoord Cell, int Hops)>();
        queue.Enqueue((start, 0));

        while (queue.Count > 0)
        {
            var (cur, hops) = queue.Dequeue();
            if (hops >= maxHops) continue;

            foreach (var next in cur.Neighbors4())
            {
                if (!TerrainActions.IsInsideArena(world, next) || visited.Contains(next))
                    continue;
                if (world.TryGetWaterSurface(next.X + 0.5, next.Z + 0.5, out _))
                {
                    visited.Add(next);
                    queue.Enqueue((next, hops + 1));
                }
            }
        }

        return visited;
    }

    public static bool CheckAndTriggerAqueductBreach(GameState state, GridCoord? editedCell = null) =>
        TryCheckAndTriggerAqueductBreach(state, out _, editedCell);

    public static bool TryCheckAndTriggerAqueductBreach(GameState state, out string failureReason, GridCoord? editedCell = null)
    {
        failureReason = "";
        TerrainWorld world = state.World;
        if (world.AqueductBreached || world.AqueductTriggerCells.Count == 0 || world.UpperWaterVolume <= 0.1)
            return false;

        bool breached = false;
        Vector3d breachPt = new(25.0, 4.2, 18.5);
        foreach (var trig in world.AqueductTriggerCells)
        {
            if (editedCell.HasValue && editedCell.Value == trig)
            {
                breached = true;
                breachPt = new Vector3d(trig.X + 0.5, 4.2, trig.Z + 0.5);
                break;
            }
            if (!world.TryGetTopSolidSurface(trig.X + 0.5, trig.Z + 0.5, out var hit) || hit.Y < 3.0)
            {
                breached = true;
                breachPt = new Vector3d(trig.X + 0.5, 4.2, trig.Z + 0.5);
                break;
            }
        }

        if (!breached)
            return false;

        world.AqueductBreached = true;
        double releaseVol = world.UpperWaterVolume;

        // Strip elevated aqueduct water components and surge lower canyon basin
        DMesh3 waterMesh = world.WaterMesh;
        if (waterMesh.TriangleCount > 0)
        {
            var lowerOnly = new List<DMesh3>();
            foreach (var comp in MeshConnectedComponents.Separate(waterMesh))
            {
                if (comp.TriangleCount > 0 && comp.CachedBounds.Min.y <= 2.0)
                    lowerOnly.Add(comp);
            }
            world.SetWaterMesh(TerrainMeshOps.UnionMany(lowerOnly, MaterialKind.Water, "AqueductBreach:LowerWater", world.Log));
        }

        world.ConservedWaterVolume += releaseVol;
        // Surge water level over the spillway weir (-0.10m) so UpdateWaterFill floods the dry canyon trenches!
        world.WaterLevel = Math.Max(world.WaterLevel + 0.55, 0.05);
        if (!TryUpdateWaterFill(state, out _, out failureReason, forceRebuild: true))
            return false;

        // Wash, stun & hydro-push units standing inside the flooded canyon downstream
        foreach (var u in state.Units.ToList())
        {
            if (!u.IsAlive) continue;
            if (u.WorldY <= world.WaterLevel + 0.25 &&
                world.GetWaterDepthAboveSurface(u.Position.X + 0.5, u.Position.Z + 0.5, u.WorldY) > 0.15)
            {
                u.Hp = Math.Max(0, u.Hp - 2);
                u.IsWet = true;
                u.IsOnFire = false;
                u.IsStunned = true;
                if (u.Archetype == UnitArchetype.Colossus)
                    u.IsStaggered = true;
                state.Emit(new FloatingTextEvent(new Vector3d(u.Position.X + 0.5, u.WorldY + 2.0, u.Position.Z + 0.5), "TORRENT -2 STUN!", "cyan"));

                double dx = u.Position.X + 0.5 - breachPt.x;
                double dz = u.Position.Z + 0.5 - breachPt.z;
                int pushDx = 0, pushDz = 0;
                if (Math.Abs(dx) > Math.Abs(dz))
                    pushDx = Math.Sign(dx);
                else
                    pushDz = dz == 0 ? 1 : Math.Sign(dz);
                TerrainActions.LaunchUnitAlongVector(state, u, pushDx, pushDz, 1, "Aqueduct Torrent");
            }
        }

        state.Emit(new AqueductBreachEvent(releaseVol, world.WaterLevel, breachPt));
        state.Emit(new FloatingTextEvent(breachPt + new Vector3d(0, 1.5, 0), $"AQUEDUCT BREACHED! +{releaseVol:F0}m³", "cyan"));
        state.Log($"AQUEDUCT BREACHED! {releaseVol:F1} m³ thundered into the lower canyon (Water level {world.WaterLevel:F2}m)!");
        state.EvaluateVictoryDefeat();
        return true;
    }

    private static DMesh3 BuildClampedMaterialCutterBox(
        TerrainWorld world,
        GridCoord cell,
        MaterialKind targetMaterial,
        double margin,
        double minY,
        double maxY)
    {
        double minX = IsNeighborTargetMaterial(world, cell.X - 1, cell.Z, targetMaterial) ? cell.X - margin : cell.X;
        double maxX = IsNeighborTargetMaterial(world, cell.X + 1, cell.Z, targetMaterial) ? cell.X + 1.0 + margin : cell.X + 1.0;
        double minZ = IsNeighborTargetMaterial(world, cell.X, cell.Z - 1, targetMaterial) ? cell.Z - margin : cell.Z;
        double maxZ = IsNeighborTargetMaterial(world, cell.X, cell.Z + 1, targetMaterial) ? cell.Z + 1.0 + margin : cell.Z + 1.0;
        if (maxY <= minY + 0.02) maxY = minY + 0.05;
        return TerrainMeshOps.CreateBox(minX, minY, minZ, maxX, maxY, maxZ);
    }

    private static bool IsNeighborTargetMaterial(TerrainWorld world, int gx, int gz, MaterialKind targetMaterial)
    {
        if (gx <= 0 || gz <= 0 || gx >= world.Width - 1 || gz >= world.Depth - 1)
            return false;
        return world.TryGetTopSolidSurface(gx + 0.5, gz + 0.5, out var hit) && hit.Material == targetMaterial;
    }

    private static double FindHighestNonMaterialYBelow(
        TerrainWorld world,
        GridCoord cell,
        MaterialKind targetMaterial,
        double topY,
        double fallbackMinY)
    {
        double bestY = fallbackMinY;
        DMesh3 solid = world.SolidTerrain;
        double x0 = cell.X + 0.02, x1 = cell.X + 0.98;
        double z0 = cell.Z + 0.02, z1 = cell.Z + 0.98;
        double maxAllowedY = topY - 0.02;

        foreach (int tid in solid.TriangleIndices())
        {
            if (world.GetTriangleMaterial(tid) == targetMaterial)
                continue;
            AxisAlignedBox3d tb = solid.GetTriBounds(tid);
            if (tb.Max.x < x0 || tb.Min.x > x1 || tb.Max.z < z0 || tb.Min.z > z1)
                continue;
            if (tb.Max.y > maxAllowedY || tb.Max.y < fallbackMinY)
                continue;
            if (tb.Max.y > bestY)
                bestY = tb.Max.y;
        }
        return bestY;
    }
}
