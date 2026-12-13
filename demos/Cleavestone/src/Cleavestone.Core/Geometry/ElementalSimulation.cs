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
        TerrainWorld world = state.World;
        DMesh3 waterMesh = world.Meshes[MaterialKind.Water];
        if (waterMesh.TriangleCount == 0 && world.ConservedWaterVolume <= 0.05)
            return 0;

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
        if (world.Meshes[MaterialKind.Ice].TriangleCount > 0)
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
            return 0;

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
            DMesh3 combinedEnv = TerrainMeshOps.UnionMany(envelopes, MaterialKind.Water, "WaterFlood:Envelope", world.Log);
            DMesh3 carvedWater = combinedEnv;
            foreach (MaterialKind solid in new[] { MaterialKind.Bedrock, MaterialKind.Earth, MaterialKind.Stone, MaterialKind.Wood, MaterialKind.Ice })
            {
                if (world.Meshes[solid].TriangleCount == 0) continue;
                carvedWater = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                    carvedWater,
                    world.Meshes[solid],
                    ExactMeshBoolean.Operations.Difference,
                    MaterialKind.Water,
                    $"WaterFlood:Minus{solid}",
                    world.Log);
                if (carvedWater.TriangleCount == 0)
                    break;
            }
            if (preservedUpperWater.Count > 0)
            {
                preservedUpperWater.Add(carvedWater);
                carvedWater = TerrainMeshOps.CombineComponents(preservedUpperWater);
            }
            world.SetMesh(MaterialKind.Water, carvedWater);
        }

        world.RebuildAllTrees();
        state.SnapAllUnitsToSurface();

        double totalVol = TerrainMeshOps.ComputeSignedVolume(world.Meshes[MaterialKind.Water]);
        if (newlyFlooded.Count > 0)
        {
            var c0 = newlyFlooded[0];
            state.Emit(new ElementEvent("Flood", c0, new Vector3d(c0.X + 0.5, solvedLevel, c0.Z + 0.5), newlyFlooded.Count));
            state.Emit(new FloatingTextEvent(new Vector3d(c0.X + 0.5, solvedLevel + 1.2, c0.Z + 0.5), "FLOOD!", "cyan"));
        }
        state.Log($"Water adjusted to {solvedLevel:F2}m across {visited.Count} cells (volume: {totalVol:F2} m³).");
        return newlyFlooded.Count;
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

        DMesh3 water = state.World.Meshes[MaterialKind.Water];
        if (water.TriangleCount == 0)
            return new ActionResult(false, "No water to freeze.");

        DMesh3 freezeBox = BuildFreezeTool(state.World, cell);
        DMesh3 icePatch = TerrainMeshOps.ApplyBooleanWithComponentFilter(
            water,
            freezeBox,
            ExactMeshBoolean.Operations.Intersection,
            MaterialKind.Ice,
            "Freeze:IntersectWater",
            state.World.Log);

        double iceVol = TerrainMeshOps.ComputeSignedVolume(icePatch);
        if (icePatch.TriangleCount == 0 || iceVol < 0.05)
            return new ActionResult(false, "No water in target 3x3 area to freeze.");

        state.PushUndoSnapshot();
        DMesh3 remainingWater = TerrainMeshOps.ApplyBooleanWithComponentFilter(
            water,
            icePatch,
            ExactMeshBoolean.Operations.Difference,
            MaterialKind.Water,
            "Freeze:RemoveWater",
            state.World.Log);
        state.World.SetMesh(MaterialKind.Water, remainingWater);

        DMesh3 updatedIce = TerrainMeshOps.ApplyBooleanWithComponentFilter(
            state.World.Meshes[MaterialKind.Ice],
            icePatch,
            ExactMeshBoolean.Operations.Union,
            MaterialKind.Ice,
            "Freeze:AddIce",
            state.World.Log);
        state.World.SetMesh(MaterialKind.Ice, updatedIce);
        state.World.ConservedWaterVolume = Math.Max(0.0, state.World.ConservedWaterVolume - iceVol);

        for (int dx = -1; dx <= 1; dx++)
            for (int dz = -1; dz <= 1; dz++)
                state.World.FireCells.Remove((cell.X + dx, cell.Z + dz));

        unit.Ap -= FreezeApCost;
        state.World.RebuildAllTrees();
        state.SnapAllUnitsToSurface();

        // Imprint frost rim on adjacent Earth/Wood shore
        DMesh3 frostCutter = TerrainMeshOps.CreateBox(cell.X - 1.2, state.World.WaterLevel - 0.5, cell.Z - 1.2, cell.X + 2.2, state.World.WaterLevel + 0.35, cell.Z + 2.2);
        DMesh3 frostPatch = TerrainMeshOps.ImprintSurfacePatch(
            state.World.Meshes[MaterialKind.Earth], frostCutter, MaterialKind.Earth, "Freeze:ImprintFrost", state.World.Log);
        if (frostPatch.TriangleCount > 0)
        {
            state.World.FrostOverlay = state.World.FrostOverlay.TriangleCount > 0
                ? TerrainMeshOps.CombineComponents(new[] { state.World.FrostOverlay, frostPatch })
                : frostPatch;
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
            state.PushUndoSnapshot();
            DMesh3 meltBox = TerrainMeshOps.CreateBox(cell.X - 0.05, state.World.WaterLevel - 0.6, cell.Z - 0.05, cell.X + 1.05, state.World.WaterLevel + 0.2, cell.Z + 1.05);
            DMesh3 melted = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                state.World.Meshes[MaterialKind.Ice],
                meltBox,
                ExactMeshBoolean.Operations.Intersection,
                MaterialKind.Ice,
                "FireMeltIce:Slice",
                state.World.Log);

            DMesh3 remainingIce = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                state.World.Meshes[MaterialKind.Ice],
                meltBox,
                ExactMeshBoolean.Operations.Difference,
                MaterialKind.Ice,
                "FireMeltIce:RemoveIce",
                state.World.Log);
            state.World.SetMesh(MaterialKind.Ice, remainingIce);

            if (melted.TriangleCount > 0)
            {
                double meltedVol = TerrainMeshOps.ComputeSignedVolume(melted);
                DMesh3 restoredWater = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                    state.World.Meshes[MaterialKind.Water],
                    melted,
                    ExactMeshBoolean.Operations.Union,
                    MaterialKind.Water,
                    "FireMeltIce:RestoreWater",
                    state.World.Log);
                state.World.SetMesh(MaterialKind.Water, restoredWater);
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
        DMesh3 scorchBox = TerrainMeshOps.CreateBox(cell.X - 0.1, hit.Y - 0.4, cell.Z - 0.1, cell.X + 1.1, hit.Y + 0.2, cell.Z + 1.1);
        DMesh3 woodScorch = TerrainMeshOps.ImprintSurfacePatch(
            state.World.Meshes[MaterialKind.Wood], scorchBox, MaterialKind.Wood, "Ignite:ImprintScorch", state.World.Log);
        if (woodScorch.TriangleCount > 0)
        {
            state.World.ScorchOverlay = state.World.ScorchOverlay.TriangleCount > 0
                ? TerrainMeshOps.CombineComponents(new[] { state.World.ScorchOverlay, woodScorch })
                : woodScorch;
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

            burnBoxes.Add(TerrainMeshOps.CreateBox(fx - 0.02, hit.Y - 0.55, fz - 0.02, fx + 1.02, hit.Y + 0.15, fz + 1.02));

            var coord = new GridCoord(fx, fz);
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

        if (burnBoxes.Count > 0 && state.World.Meshes[MaterialKind.Wood].TriangleCount > 0)
        {
            DMesh3 burnUnion = TerrainMeshOps.UnionMany(burnBoxes, MaterialKind.Wood, "FireBurn:Union", state.World.Log);
            DMesh3 remainingWood = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                state.World.Meshes[MaterialKind.Wood],
                burnUnion,
                ExactMeshBoolean.Operations.Difference,
                MaterialKind.Wood,
                "FireBurn:Subtract",
                state.World.Log);
            state.World.SetMesh(MaterialKind.Wood, remainingWood);
            state.World.RebuildAllTrees();
            state.SnapAllUnitsToSurface();
            StructuralAnalysis.ResolveUnsupported(state);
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
        Unit? directTarget = state.GetAliveUnitAt(cell);
        if (directTarget != null)
        {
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
        DMesh3 waterMesh = state.World.Meshes[MaterialKind.Water];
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

    public static bool CheckAndTriggerAqueductBreach(GameState state, GridCoord? editedCell = null)
    {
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
        DMesh3 waterMesh = world.Meshes[MaterialKind.Water];
        if (waterMesh.TriangleCount > 0)
        {
            var lowerOnly = new List<DMesh3>();
            foreach (var comp in MeshConnectedComponents.Separate(waterMesh))
            {
                if (comp.TriangleCount > 0 && comp.CachedBounds.Min.y <= 2.0)
                    lowerOnly.Add(comp);
            }
            world.SetMesh(MaterialKind.Water, TerrainMeshOps.CombineComponents(lowerOnly));
        }

        world.ConservedWaterVolume += releaseVol;
        // Surge water level over the spillway weir (-0.10m) so UpdateWaterFill floods the dry canyon trenches!
        world.WaterLevel = Math.Max(world.WaterLevel + 0.55, 0.05);
        UpdateWaterFill(state, forceRebuild: true);

        // Wash & stun units standing inside the flooded canyon
        foreach (var u in state.Units)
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
            }
        }

        state.Emit(new AqueductBreachEvent(releaseVol, world.WaterLevel, breachPt));
        state.Emit(new FloatingTextEvent(breachPt + new Vector3d(0, 1.5, 0), $"AQUEDUCT BREACHED! +{releaseVol:F0}m³", "cyan"));
        state.Log($"AQUEDUCT BREACHED! {releaseVol:F1} m³ thundered into the lower canyon (Water level {world.WaterLevel:F2}m)!");
        state.EvaluateVictoryDefeat();
        return true;
    }
}
