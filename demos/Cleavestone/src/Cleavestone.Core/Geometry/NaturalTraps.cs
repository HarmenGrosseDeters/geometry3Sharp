using System;
using System.Collections.Generic;
using System.Linq;
using Cleavestone.Core.Rules;
using g3;

namespace Cleavestone.Core.Geometry;

public sealed class NaturalBoulder
{
    public string Id { get; init; } = "";
    public Vector3d Position { get; set; }
    public double Radius { get; init; } = 0.72;
    public GridCoord ChockCell { get; init; }
    public Vector3d InitialRollDir { get; init; } = new(1, 0, 0);
    public bool Released { get; set; }
    public bool Settled { get; set; }
    public int Seed { get; init; } = 7;

    public NaturalBoulder Clone() => new()
    {
        Id = Id,
        Position = Position,
        Radius = Radius,
        ChockCell = ChockCell,
        InitialRollDir = InitialRollDir,
        Released = Released,
        Settled = Settled,
        Seed = Seed
    };
}

public sealed class SinkholeTrap
{
    public GridCoord Cell { get; init; }
    public double SurfaceY { get; init; }
    public double Thickness { get; init; } = 0.30;
    public bool Collapsed { get; set; }

    public SinkholeTrap Clone() => new()
    {
        Cell = Cell,
        SurfaceY = SurfaceY,
        Thickness = Thickness,
        Collapsed = Collapsed
    };
}

public sealed class ThermalGeyser
{
    public GridCoord Cell { get; init; }
    public double SurfaceY { get; init; }
    public int LaunchDx { get; init; }
    public int LaunchDz { get; init; }
    public int LaunchDistance { get; init; } = 3;
    public int CycleOffset { get; init; }
    public bool IsPrimed { get; set; }

    public ThermalGeyser Clone() => new()
    {
        Cell = Cell,
        SurfaceY = SurfaceY,
        LaunchDx = LaunchDx,
        LaunchDz = LaunchDz,
        LaunchDistance = LaunchDistance,
        CycleOffset = CycleOffset,
        IsPrimed = IsPrimed
    };
}

public static class NaturalTrapSimulation
{
    public static void ResolveTriggeredTraps(GameState state, Unit? actor = null)
    {
        var aliveEnemiesBefore = actor != null ? state.CaptureAliveEnemyIds() : null;

        ResolveBoulders(state);
        ResolveWeightSensitiveSinkholes(state);

        if (actor != null && aliveEnemiesBefore != null)
            state.AwardEnvironmentalKillRefund(actor, aliveEnemiesBefore, "Natural trap");
        state.EvaluateVictoryDefeat();
    }

    public static void TriggerSinkholesNear(GameState state, GridCoord center, double radius, Unit? actor = null)
    {
        var aliveEnemiesBefore = actor != null ? state.CaptureAliveEnemyIds() : null;
        bool anyCollapsed = false;

        foreach (var sink in state.World.Sinkholes)
        {
            if (sink.Collapsed) continue;
            if (sink.Cell.EuclideanDistance(center) <= radius)
            {
                if (CollapseSinkhole(state, sink))
                    anyCollapsed = true;
            }
        }

        if (anyCollapsed)
        {
            state.World.RebuildAllTrees();
            state.SnapAllUnitsToSurface();
            ElementalSimulation.TryUpdateWaterFill(state, out _, out _);
            if (actor != null && aliveEnemiesBefore != null)
                state.AwardEnvironmentalKillRefund(actor, aliveEnemiesBefore, "Sinkhole collapse");
            state.EvaluateVictoryDefeat();
        }
    }

    public static void TickRoundTraps(GameState state)
    {
        TerrainWorld world = state.World;

        // 1. Burn units standing inside BurningOilCells and refresh thick black smoke LOS blockers
        if (world.BurningOilCells.Count > 0)
        {
            var expired = new List<(int X, int Z)>();
            var keys = world.BurningOilCells.Keys.ToList();
            foreach (var cell in keys)
            {
                var gc = new GridCoord(cell.X, cell.Z);
                foreach (var u in state.Units)
                {
                    if (!u.IsAlive || u.Position != gc) continue;
                    u.Hp = Math.Max(0, u.Hp - 3);
                    u.IsOnFire = true;
                    state.Emit(new FloatingTextEvent(new Vector3d(gc.X + 0.5, u.WorldY + 1.8, gc.Z + 0.5), "OIL BURN -3", "orange"));
                    state.Log($"{u.Name} burned in flaming oil at {gc} (-3 HP).");
                }

                world.SteamClouds[cell] = 2;
                int rem = world.BurningOilCells[cell] - 1;
                if (rem <= 0)
                    expired.Add(cell);
                else
                    world.BurningOilCells[cell] = rem;
            }
            foreach (var k in expired)
                world.BurningOilCells.Remove(k);
        }

        // 2. Cycle ThermalGeysers: Primed -> Erupt, Idle -> Primed
        foreach (var geyser in world.Geysers)
        {
            if (geyser.IsPrimed)
            {
                geyser.IsPrimed = false;
                var victims = state.Units
                    .Where(u => u.IsAlive && u.Position == geyser.Cell && Math.Abs(u.WorldY - geyser.SurfaceY) <= 1.0)
                    .ToList();

                var launched = new List<(string UnitId, GridCoord LandedCell)>();
                foreach (var victim in victims)
                {
                    TerrainActions.LaunchUnitAlongVector(
                        state, victim, geyser.LaunchDx, geyser.LaunchDz, geyser.LaunchDistance, "Thermal Geyser", null);
                    launched.Add((victim.Id, victim.Position));
                }

                var origin = new Vector3d(geyser.Cell.X + 0.5, geyser.SurfaceY, geyser.Cell.Z + 0.5);
                var dir = new Vector3d(geyser.LaunchDx, 1.0, geyser.LaunchDz).Normalized;
                state.Emit(new GeyserEruptEvent(geyser.Cell, origin, dir, launched));
                state.Emit(new FloatingTextEvent(origin + new Vector3d(0, 1.4, 0), "GEYSER ERUPTION!", "gold"));
                state.Log($"Thermal Geyser at {geyser.Cell} erupted" +
                          (launched.Count > 0 ? $", launching {launched.Count} unit(s)!" : "!"));
            }
            else if ((state.TurnNumber + geyser.CycleOffset) % 2 == 1)
            {
                geyser.IsPrimed = true;
                var origin = new Vector3d(geyser.Cell.X + 0.5, geyser.SurfaceY + 0.8, geyser.Cell.Z + 0.5);
                state.Emit(new FloatingTextEvent(origin, "GEYSER PRIMED", "orange"));
                state.Log($"Thermal Geyser at {geyser.Cell} is bubbling and primed for eruption!");
            }
        }

        ResolveTriggeredTraps(state);
    }

    public static List<GridCoord> CollectConnectedOilCells(TerrainWorld world, GridCoord seed)
    {
        var visited = new HashSet<GridCoord>();
        var list = new List<GridCoord>();
        if (!world.OilCells.Contains((seed.X, seed.Z)))
            return list;

        var queue = new Queue<GridCoord>();
        visited.Add(seed);
        queue.Enqueue(seed);

        while (queue.Count > 0)
        {
            var cur = queue.Dequeue();
            list.Add(cur);
            foreach (var n in cur.Neighbors4())
            {
                if (!visited.Contains(n) && world.OilCells.Contains((n.X, n.Z)))
                {
                    visited.Add(n);
                    queue.Enqueue(n);
                }
            }
        }
        return list;
    }

    private static void ResolveWeightSensitiveSinkholes(GameState state)
    {
        bool anyCollapsed = false;
        foreach (var sink in state.World.Sinkholes)
        {
            if (sink.Collapsed) continue;
            bool heavyTrigger = state.Units.Any(u =>
                u.IsAlive &&
                u.IsHeavyUnit &&
                u.Position == sink.Cell &&
                Math.Abs(u.WorldY - sink.SurfaceY) <= 0.75);

            if (heavyTrigger && CollapseSinkhole(state, sink))
                anyCollapsed = true;
        }

        if (anyCollapsed)
        {
            state.World.RebuildAllTrees();
            state.SnapAllUnitsToSurface();
            ElementalSimulation.TryUpdateWaterFill(state, out _, out _);
        }
    }

    private static bool CollapseSinkhole(GameState state, SinkholeTrap sink)
    {
        TerrainWorld world = state.World;
        sink.Collapsed = true;
        if (world.SolidTerrain.TriangleCount == 0)
            return false;

        DMesh3 cutter = TerrainMeshOps.CreateBox(
            sink.Cell.X + 0.04, sink.SurfaceY - sink.Thickness - 0.35, sink.Cell.Z + 0.04,
            sink.Cell.X + 0.96, sink.SurfaceY + 0.25, sink.Cell.Z + 0.96);

        if (world.BedrockClipMesh.TriangleCount > 0)
        {
            BooleanResult clip = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                cutter, world.BedrockClipMesh, ExactMeshBoolean.Operations.Difference, MaterialKind.Earth, "Sinkhole:ClipBedrock", world.Log);
            if (clip.Success && clip.Mesh != null)
                cutter = clip.Mesh;
        }

        if (cutter.TriangleCount > 0)
        {
            BooleanResult cutRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                world.SolidTerrain,
                cutter,
                ExactMeshBoolean.Operations.Difference,
                MaterialKind.Earth,
                "Sinkhole:CaveIn",
                world.Log,
                preserveTriangleGroups: true,
                groupOffsets: new[] { 0, TerrainMeshOps.CutterGroupSentinel });
            if (cutRes.Success && cutRes.Mesh != null)
                world.SetSolidTerrain(cutRes.Mesh);
        }

        var droppedIds = new List<string>();
        foreach (var u in state.Units)
        {
            if (!u.IsAlive || u.Position != sink.Cell) continue;
            if (Math.Abs(u.WorldY - sink.SurfaceY) > 0.75) continue;

            double prevY = u.WorldY;
            u.FloorLayer = 0;
            double landingY = world.TryGetTopSolidSurface(u.Position.X + 0.5, u.Position.Z + 0.5, out var landHit, startY: sink.SurfaceY - 0.05)
                ? landHit.Y
                : -6.0;
            double dropDist = Math.Max(0.0, prevY - landingY);
            u.WorldY = landingY;
            int dmg = dropDist > 0.6 ? 2 + (int)Math.Ceiling(dropDist * 0.75) : 0;
            if (dmg > 0)
            {
                u.Hp = Math.Max(0, u.Hp - dmg);
                if (u.Archetype == UnitArchetype.Colossus)
                    u.IsStaggered = true;
            }
            droppedIds.Add(u.Id);
            state.Emit(new FloatingTextEvent(new Vector3d(sink.Cell.X + 0.5, prevY + 1.4, sink.Cell.Z + 0.5),
                dmg > 0 ? $"CAVE-IN -{dmg}!" : "CAVE-IN!", "red"));
            state.Log($"{u.Name} fell into a collapsing sinkhole at {sink.Cell} (-{dmg} HP)!");
        }

        state.Emit(new SinkholeCollapseEvent(
            sink.Cell, new Vector3d(sink.Cell.X + 0.5, sink.SurfaceY, sink.Cell.Z + 0.5), droppedIds));
        return true;
    }

    private static void ResolveBoulders(GameState state)
    {
        TerrainWorld world = state.World;
        foreach (var boulder in world.Boulders)
        {
            if (boulder.Released)
                continue;

            bool chockBroken = !world.TryGetTopSolidSurface(boulder.ChockCell.X + 0.5, boulder.ChockCell.Z + 0.5, out var chockHit) ||
                               chockHit.Y < boulder.Position.y - 0.25;
            if (!chockBroken)
                continue;

            LaunchBoulder(state, boulder);
        }
    }

    private static void LaunchBoulder(GameState state, NaturalBoulder boulder)
    {
        TerrainWorld world = state.World;
        boulder.Released = true;

        Vector3d dir = boulder.InitialRollDir;
        if (dir.LengthSquared < 1e-6) dir = new Vector3d(1, 0, 0);
        dir.Normalize();

        Vector3d pos = boulder.Position;
        Vector3d vel = dir * 5.2;
        var path = new List<Vector3d> { pos };
        var damagedMap = new Dictionary<string, int>();
        var smashedWood = new HashSet<GridCoord>();
        const double dt = 0.05;

        for (int step = 0; step < 64; step++)
        {
            bool hasGround = world.TryGetTopSolidSurface(pos.x, pos.z, out var groundHit, startY: pos.y + boulder.Radius + 0.35);
            double groundY = hasGround ? groundHit.Y : -6.0;
            Vector3d n = hasGround ? groundHit.Normal : Vector3d.AxisY;

            // Steep downhill gradient pushes horizontal acceleration deterministically along the mesh normal
            Vector3d slopeAccel = new Vector3d(n.x, 0.0, n.z) * (n.y >= 0.35 ? 18.0 : 6.0);
            double wDepth = hasGround ? world.GetWaterDepthAboveSurface(pos.x, pos.z, groundY) : 0.0;
            double friction = hasGround && groundHit.Material == MaterialKind.Ice
                ? 0.99
                : (wDepth > 0.15 ? 0.85 : 0.935);

            vel = (vel + slopeAccel * dt) * friction;
            Vector3d nextPos = new(
                Math.Clamp(pos.x + vel.x * dt, 1.3, world.Width - 1.3),
                groundY + boulder.Radius * 0.90,
                Math.Clamp(pos.z + vel.z * dt, 1.3, world.Depth - 1.3));

            if (world.TryGetTopSolidSurface(nextPos.x, nextPos.z, out var aheadHit, startY: pos.y + boulder.Radius + 3.0) &&
                aheadHit.Y > pos.y + 0.45)
            {
                var wallCell = new GridCoord((int)Math.Floor(nextPos.x), (int)Math.Floor(nextPos.z));
                if (aheadHit.Material == MaterialKind.Wood)
                {
                    smashedWood.Add(wallCell);
                    vel *= 0.68;
                }
                else
                {
                    vel = new Vector3d(-vel.x * 0.35, 0.0, -vel.z * 0.35);
                    nextPos.x = pos.x;
                    nextPos.z = pos.z;
                    if (vel.LengthSquared < 1.5)
                        break;
                }
            }

            pos = nextPos;
            path.Add(pos);

            // Crush ANY unit in path regardless of team (100% symmetric hazard)
            foreach (var u in state.Units)
            {
                if (!u.IsAlive || damagedMap.ContainsKey(u.Id)) continue;
                var uCenter = new Vector3d(u.Position.X + 0.5, u.WorldY + 0.7, u.Position.Z + 0.5);
                double horizDistSq = (uCenter.x - pos.x) * (uCenter.x - pos.x) + (uCenter.z - pos.z) * (uCenter.z - pos.z);
                double hitRad = boulder.Radius + 0.72;
                if (horizDistSq <= hitRad * hitRad && Math.Abs(uCenter.y - pos.y) <= 2.1)
                {
                    int dmg = 4 + (int)Math.Floor(vel.Length * 0.55);
                    u.Hp = Math.Max(0, u.Hp - dmg);
                    if (u.Archetype == UnitArchetype.Colossus)
                        u.IsStaggered = true;
                    damagedMap[u.Id] = dmg;
                    state.Emit(new FloatingTextEvent(uCenter + new Vector3d(0, 1.4, 0), $"CRUSH -{dmg}!", "red"));
                    state.Log($"{u.Name} was crushed by rolling boulder {boulder.Id} (-{dmg} HP)!");
                }
            }

            if (step >= 10 && vel.LengthSquared < 0.45)
                break;
        }

        if (smashedWood.Count > 0 && world.CountMaterialTriangles(MaterialKind.Wood) > 0)
        {
            var woodCutters = smashedWood
                .Select(c => TerrainMeshOps.CreateBox(c.X, -2.0, c.Z, c.X + 1.0, pos.y + boulder.Radius + 1.0, c.Z + 1.0))
                .ToList();
            BooleanResult smashedUnion = TerrainMeshOps.TryUnionMany(woodCutters, MaterialKind.Wood, "Boulder:SmashWoodEnv", world.Log);
            if (smashedUnion.Success && smashedUnion.Mesh != null)
            {
                BooleanResult smashRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                    world.SolidTerrain, smashedUnion.Mesh, ExactMeshBoolean.Operations.Difference,
                    MaterialKind.Wood, "Boulder:SmashWood", world.Log,
                    preserveTriangleGroups: true, groupOffsets: new[] { 0, TerrainMeshOps.CutterGroupSentinel });
                if (smashRes.Success && smashRes.Mesh != null)
                    world.SetSolidTerrain(smashRes.Mesh);
            }
        }

        // Union settled faceted Stone boulder directly into SolidTerrain as permanent tactical cover
        DMesh3 rockMesh = TerrainMeshOps.CreateFacetedRock(pos, boulder.Radius, boulder.Seed);
        if (world.BedrockClipMesh.TriangleCount > 0)
        {
            BooleanResult clip = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                rockMesh, world.BedrockClipMesh, ExactMeshBoolean.Operations.Difference, MaterialKind.Stone, "Boulder:ClipBedrock", world.Log);
            if (clip.Success && clip.Mesh != null && clip.Mesh.TriangleCount > 0)
                rockMesh = clip.Mesh;
        }

        if (rockMesh.TriangleCount > 0)
        {
            DMesh3 taggedRock = TerrainMeshOps.TagMaterialGroup(rockMesh, MaterialKind.Stone);
            BooleanResult rockUnion = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                world.SolidTerrain, taggedRock, ExactMeshBoolean.Operations.Union, MaterialKind.Stone,
                "Boulder:SettleUnion", world.Log, preserveTriangleGroups: true, groupOffsets: new[] { 0, 0 });
            if (rockUnion.Success && rockUnion.Mesh != null)
                world.SetSolidTerrain(rockUnion.Mesh);
        }

        boulder.Position = pos;
        boulder.Settled = true;
        world.RebuildAllTrees();
        state.SnapAllUnitsToSurface();

        var dmgList = damagedMap.Select(kv => (kv.Key, kv.Value)).ToList();
        state.Emit(new BoulderRollEvent(boulder.Id, path, boulder.Radius, dmgList));
        state.Emit(new FloatingTextEvent(pos + new Vector3d(0, boulder.Radius + 1.2, 0), "ROCKFALL!", "orange"));
        state.Log($"Boulder {boulder.Id} thundered downhill ({dmgList.Count} unit(s) hit)!");
    }
}
