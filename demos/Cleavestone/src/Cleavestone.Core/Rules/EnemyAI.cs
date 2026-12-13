using System;
using System.Collections.Generic;
using System.Linq;
using Cleavestone.Core.Geometry;
using g3;

namespace Cleavestone.Core.Rules;

public static class EnemyAI
{
    public static void PlanIntents(GameState state)
    {
        state.PendingEnemyIntents.Clear();
        var players = state.AlivePlayers.OrderBy(p => p.Id, StringComparer.Ordinal).ToList();
        if (players.Count == 0) return;

        List<GridCoord>? thinDikes = null;

        foreach (var enemy in state.AliveEnemies.OrderBy(e => e.Id, StringComparer.Ordinal))
        {
            if (enemy.IsStunned) continue;

            // 1. Push adjacent player off ledge / into deep water / wall slam
            if (TryFindPushTarget(state, enemy, players, out Unit? pushTarget))
            {
                state.PendingEnemyIntents.Add(new EnemyIntent(
                    enemy.Id, IntentKind.Push, pushTarget!.Position, pushTarget.Id,
                    $"{enemy.Name} -> Push {pushTarget.Name} at {pushTarget.Position}"));
                continue;
            }

            // 2. Cut bridge/catwalk under or beside an enemy-crossed span
            if (TryFindCutBridgeTarget(state, enemy, players, out GridCoord bridgeCutCell, out CutOrientation cutDir, out string bridgeNote))
            {
                state.PendingEnemyIntents.Add(new EnemyIntent(
                    enemy.Id, IntentKind.CutBridge, bridgeCutCell, null,
                    $"{enemy.Name} -> Cut {bridgeNote} {bridgeCutCell}", cutDir));
                continue;
            }

            // 3. EnemySapper: look for a thin dike to breach if a player is near a dry lower basin
            if (enemy.Archetype == UnitArchetype.EnemySapper &&
                players.Any(p => p.Position.EuclideanDistance(enemy.Position) <= 18.0))
            {
                thinDikes ??= TerrainAnalysis.FindThinDikeCells(state.World);
                foreach (var dike in thinDikes)
                {
                    if (enemy.Position.EuclideanDistance(dike) <= TerrainActions.DigRange)
                    {
                        bool playerNearBasin = players.Any(p =>
                            p.Position.EuclideanDistance(dike) <= 4.5 &&
                            p.WorldY <= state.World.WaterLevel + 0.25);
                        if (playerNearBasin)
                        {
                            state.PendingEnemyIntents.Add(new EnemyIntent(
                                enemy.Id, IntentKind.DigDike, dike, null,
                                $"{enemy.Name} -> Breach dike {dike}"));
                            goto nextEnemy;
                        }
                    }
                }
            }

            // 3b. Break perched boulder chock when a hero stands in the downhill rockfall lane
            if (TryFindTriggerTrapTarget(state, enemy, players, out GridCoord trapCell, out string trapNote))
            {
                state.PendingEnemyIntents.Add(new EnemyIntent(
                    enemy.Id, IntentKind.TriggerTrap, trapCell, null,
                    $"{enemy.Name} -> Release {trapNote} at {trapCell}"));
                continue;
            }

            // 4. Pyromancer: ignite Wood under/near hero OR connected Oil slick near hero
            if (TryFindBurnBridgeTarget(state, enemy, players, out GridCoord burnCell, out Unit? burnUnit))
            {
                string tgtText = burnUnit != null ? $"{burnUnit.Name} at {burnCell}" : $"bridge {burnCell}";
                state.PendingEnemyIntents.Add(new EnemyIntent(
                    enemy.Id, IntentKind.Ignite, burnCell, burnUnit?.Id,
                    $"{enemy.Name} -> Burn {tgtText}"));
                continue;
            }

            // 5. Shoot if in effective range with LOS
            Unit? shootTarget = FindBestTarget(state, enemy, players);
            if (shootTarget != null)
            {
                string verb = enemy.Archetype == UnitArchetype.Colossus ? "Hurl Boulder ->" : "Shoot";
                state.PendingEnemyIntents.Add(new EnemyIntent(
                    enemy.Id, IntentKind.Shoot, shootTarget.Position, shootTarget.Id,
                    $"{enemy.Name} -> {verb} {shootTarget.Name}"));
                continue;
            }

            // 6. Otherwise telegraph Advance toward nearest player
            Unit nearest = players.OrderBy(p => enemy.Position.EuclideanDistance(p.Position)).First();
            state.PendingEnemyIntents.Add(new EnemyIntent(
                enemy.Id, IntentKind.Advance, nearest.Position, nearest.Id,
                $"{enemy.Name} -> Advance toward {nearest.Name}"));

            nextEnemy:;
        }
    }

    public static void ExecuteEnemyTurn(GameState state)
    {
        var intentsById = state.PendingEnemyIntents.ToDictionary(i => i.EnemyId);
        var enemies = state.AliveEnemies.OrderBy(e => e.Id, StringComparer.Ordinal).ToList();
        foreach (var enemy in enemies)
        {
            if (!enemy.IsAlive || enemy.Ap <= 0)
                continue;
            if (state.Phase is TurnPhase.Victory or TurnPhase.Defeat)
                break;

            intentsById.TryGetValue(enemy.Id, out EnemyIntent? intent);
            RunSingleEnemy(state, enemy, intent);
        }
    }

    private static void RunSingleEnemy(GameState state, Unit enemy, EnemyIntent? plannedIntent)
    {
        var players = state.AlivePlayers.OrderBy(p => p.Id, StringComparer.Ordinal).ToList();
        if (players.Count == 0) return;

        bool actedOffensively = false;

        // Try executing telegraphed intent first (can be countered by player walls/movement/push!)
        if (plannedIntent != null)
        {
            switch (plannedIntent.Kind)
            {
                case IntentKind.Push:
                    if (TerrainActions.Push(state, enemy.Id, plannedIntent.TargetCell).Success)
                        actedOffensively = true;
                    break;

                case IntentKind.CutBridge:
                    if (TerrainActions.Cut(state, enemy.Id, plannedIntent.TargetCell, plannedIntent.CutDir).Success)
                        actedOffensively = true;
                    break;

                case IntentKind.DigDike:
                    if (TerrainActions.Dig(state, enemy.Id, plannedIntent.TargetCell).Success)
                        actedOffensively = true;
                    break;

                case IntentKind.Ignite:
                    if (ElementalSimulation.Ignite(state, enemy.Id, plannedIntent.TargetCell).Success)
                        actedOffensively = true;
                    break;

                case IntentKind.TriggerTrap:
                    if (TerrainActions.Dig(state, enemy.Id, plannedIntent.TargetCell).Success)
                        actedOffensively = true;
                    break;

                case IntentKind.Shoot when plannedIntent.TargetUnitId != null:
                    Unit? t = state.GetUnit(plannedIntent.TargetUnitId);
                    if (t != null && t.IsAlive && state.Attack(enemy.Id, t.Id).Success)
                        actedOffensively = true;
                    else
                    {
                        state.Emit(new FloatingTextEvent(new Vector3d(enemy.Position.X + 0.5, enemy.WorldY + 2.1, enemy.Position.Z + 0.5), "COUNTERED!", "gold"));
                        state.Log($"{enemy.Name}'s telegraphed shot was countered!");
                    }
                    break;
            }
        }

        // If didn't act yet: check adjacent Push, bridge cut/burn, or open covered shot
        if (!actedOffensively && enemy.IsAlive && state.Phase == TurnPhase.EnemyTurn)
        {
            players = state.AlivePlayers.OrderBy(p => p.Id, StringComparer.Ordinal).ToList();
            if (TryFindPushTarget(state, enemy, players, out Unit? pushTgt) &&
                TerrainActions.Push(state, enemy.Id, pushTgt!.Position).Success)
            {
                actedOffensively = true;
            }
            else if (TryFindCutBridgeTarget(state, enemy, players, out GridCoord bCell, out CutOrientation bDir, out _) &&
                     TerrainActions.Cut(state, enemy.Id, bCell, bDir).Success)
            {
                actedOffensively = true;
            }
            else if (TryFindTriggerTrapTarget(state, enemy, players, out GridCoord trapCellNow, out _) &&
                     TerrainActions.Dig(state, enemy.Id, trapCellNow).Success)
            {
                actedOffensively = true;
            }
            else if (TryFindBurnBridgeTarget(state, enemy, players, out GridCoord fireCell, out _) &&
                     ElementalSimulation.Ignite(state, enemy.Id, fireCell).Success)
            {
                actedOffensively = true;
            }
        }

        if (!actedOffensively && enemy.IsAlive && enemy.Ap >= GameState.AttackApCost)
        {
            Unit? bestImmediateTarget = FindBestTarget(state, enemy, players);
            if (bestImmediateTarget != null)
            {
                var myCover = LineOfSight.Evaluate(state.World, bestImmediateTarget, enemy).Cover;
                if (myCover is CoverLevel.Half or CoverLevel.Full || enemy.Ap < GameState.AttackApCost + 1)
                {
                    if (state.Attack(enemy.Id, bestImmediateTarget.Id).Success)
                        actedOffensively = true;
                }
            }
        }

        // Move to best tactical cell
        if (enemy.IsAlive && enemy.Ap > 0 && state.Phase == TurnPhase.EnemyTurn)
        {
            var reachable = state.ComputeReachableCells(enemy);
            if (reachable.Count > 0)
            {
                GridCoord? bestCell = PickBestMoveCell(state, enemy, players, reachable, canStillAttackAfter: !actedOffensively);
                if (bestCell.HasValue)
                {
                    state.MoveUnit(enemy.Id, bestCell.Value);
                }
            }
        }

        // Post-move offensive action: push, bridge cut/burn, or shot if haven't acted yet
        if (!actedOffensively && enemy.IsAlive && state.Phase == TurnPhase.EnemyTurn)
        {
            players = state.AlivePlayers.OrderBy(p => p.Id, StringComparer.Ordinal).ToList();
            if (TryFindPushTarget(state, enemy, players, out Unit? postPush) &&
                TerrainActions.Push(state, enemy.Id, postPush!.Position).Success)
            {
                actedOffensively = true;
            }
            else if (TryFindCutBridgeTarget(state, enemy, players, out GridCoord postCutCell, out CutOrientation postCutDir, out _) &&
                     TerrainActions.Cut(state, enemy.Id, postCutCell, postCutDir).Success)
            {
                actedOffensively = true;
            }
            else if (TryFindTriggerTrapTarget(state, enemy, players, out GridCoord postTrapCell, out _) &&
                     TerrainActions.Dig(state, enemy.Id, postTrapCell).Success)
            {
                actedOffensively = true;
            }
            else if (TryFindBurnBridgeTarget(state, enemy, players, out GridCoord postFireCell, out _) &&
                     ElementalSimulation.Ignite(state, enemy.Id, postFireCell).Success)
            {
                actedOffensively = true;
            }
            else if (enemy.Ap >= GameState.AttackApCost)
            {
                Unit? targetAfterMove = FindBestTarget(state, enemy, players);
                if (targetAfterMove != null && state.Attack(enemy.Id, targetAfterMove.Id).Success)
                    actedOffensively = true;
            }
        }

        // Terrain manipulation fallback if blocked or exposed
        if (!actedOffensively && enemy.IsAlive && enemy.Ap >= TerrainActions.DigApCost && state.Phase == TurnPhase.EnemyTurn)
        {
            players = state.AlivePlayers.OrderBy(p => p.Id, StringComparer.Ordinal).ToList();
            Unit? nearest = players.OrderBy(p => enemy.Position.EuclideanDistance(p.Position)).FirstOrDefault();
            if (nearest != null)
            {
                if (!TryDigObstacleToward(state, enemy, nearest))
                {
                    TryRaiseCoverAgainst(state, enemy, nearest);
                }
            }
        }
    }

    private static bool TryFindPushTarget(GameState state, Unit enemy, List<Unit> players, out Unit? target)
    {
        target = null;
        if (enemy.Ap < TerrainActions.PushApCost)
            return false;

        foreach (var p in players)
        {
            if (!p.IsAlive || p.Position == enemy.Position) continue;
            if (enemy.Position.EuclideanDistance(p.Position) > TerrainActions.PushRange) continue;

            int dx = Math.Sign(p.Position.X - enemy.Position.X);
            int dz = Math.Sign(p.Position.Z - enemy.Position.Z);
            if (dx == 0 && dz == 0) continue;

            var next = new GridCoord(p.Position.X + dx, p.Position.Z + dz);
            bool wallSlam = !TerrainActions.IsInsideArena(state.World, next) || state.GetAliveUnitAt(next) != null;
            bool ledgeDrop = false;
            bool waterOrFire = false;
            if (!wallSlam && state.World.TryGetTopSolidSurface(next.X + 0.5, next.Z + 0.5, out var nextHit))
            {
                if (nextHit.Y - p.WorldY > GameState.MaxStepHeight)
                    wallSlam = true;
                else if (p.WorldY - nextHit.Y >= 1.2)
                    ledgeDrop = true;

                double wDepth = nextHit.Material == MaterialKind.Ice ? 0.0 : state.World.GetWaterDepthAboveSurface(next.X + 0.5, next.Z + 0.5, nextHit.Y);
                if (wDepth > 0.5 || state.World.FireCells.Contains((next.X, next.Z)) || state.World.BurningOilCells.ContainsKey((next.X, next.Z)))
                    waterOrFire = true;
                bool trapHazard = state.World.Geysers.Any(g => g.IsPrimed && g.Cell == next) ||
                                  state.World.Sinkholes.Any(s => !s.Collapsed && s.Cell == next);
                if (trapHazard)
                    waterOrFire = true;
            }

            if (wallSlam || ledgeDrop || waterOrFire)
            {
                target = p;
                return true;
            }
        }

        return false;
    }

    private static bool TryFindCutBridgeTarget(
        GameState state,
        Unit enemy,
        List<Unit> players,
        out GridCoord targetCell,
        out CutOrientation orientation,
        out string note)
    {
        targetCell = default;
        orientation = CutOrientation.NorthSouth;
        note = "bridge";

        if (enemy.Archetype is not (UnitArchetype.EnemySapper or UnitArchetype.Sentinel))
            return false;
        if (enemy.Ap < TerrainActions.CutApCost)
            return false;

        int maxR = (int)Math.Ceiling(TerrainActions.CutRange);
        var bestInterior = default((GridCoord Cell, CutOrientation Dir, string Note, double PlayerDist, bool HasTarget)?);
        var bestFallback = default((GridCoord Cell, CutOrientation Dir, string Note, double PlayerDist, bool HasTarget)?);

        for (int dx = -maxR; dx <= maxR; dx++)
        {
            for (int dz = -maxR; dz <= maxR; dz++)
            {
                var c = new GridCoord(enemy.Position.X + dx, enemy.Position.Z + dz);
                if (!TerrainActions.IsInsideArena(state.World, c)) continue;
                if (enemy.Position.EuclideanDistance(c) > TerrainActions.CutRange) continue;

                Unit? occ = state.GetAliveUnitAt(c);
                if (occ != null && occ.Team == Team.Enemy) continue;

                if (!state.World.TryGetTopSolidSurface(c.X + 0.5, c.Z + 0.5, out var hit)) continue;
                bool isBridgeWood = hit.Material == MaterialKind.Wood &&
                                    (hit.Y > state.World.WaterLevel + 0.15 || state.World.TryGetWaterSurface(c.X + 0.5, c.Z + 0.5, out _));
                bool isIceSpan = hit.Material == MaterialKind.Ice;
                if (!isBridgeWood && !isIceSpan) continue;

                // Never drop the cutter itself
                if (Math.Abs(enemy.WorldY - hit.Y) <= 0.45 && enemy.Position.EuclideanDistance(c) <= 1.2)
                    continue;

                double minPlayerDist = double.PositiveInfinity;
                foreach (var p in players)
                {
                    if (!p.IsAlive || Math.Abs(p.WorldY - hit.Y) > 1.25) continue;
                    double pd = p.Position.EuclideanDistance(c);
                    if (pd > 4.0) continue;
                    if (state.World.TryGetTopSolidSurface(p.Position.X + 0.5, p.Position.Z + 0.5, out var pHit) &&
                        (pHit.Material == MaterialKind.Wood || pHit.Material == MaterialKind.Ice) &&
                        pd < minPlayerDist)
                    {
                        minPlayerDist = pd;
                    }
                }
                if (double.IsInfinity(minPlayerDist)) continue;

                int xSpan = CountMaterialNeighborsAlongAxis(state.World, c, hit.Material, axisX: true);
                int zSpan = CountMaterialNeighborsAlongAxis(state.World, c, hit.Material, axisX: false);
                CutOrientation dir = xSpan >= zSpan ? CutOrientation.NorthSouth : CutOrientation.EastWest;
                string candNote = hit.Material == MaterialKind.Ice ? "ice span" : "bridge";

                bool isInterior = dir == CutOrientation.NorthSouth
                    ? (HasSameMaterialNeighbor(state.World, c, hit.Material, -1, 0) && HasSameMaterialNeighbor(state.World, c, hit.Material, 1, 0))
                    : (HasSameMaterialNeighbor(state.World, c, hit.Material, 0, -1) && HasSameMaterialNeighbor(state.World, c, hit.Material, 0, 1));

                var candidate = (Cell: c, Dir: dir, Note: candNote, PlayerDist: minPlayerDist, HasTarget: true);
                if (isInterior)
                {
                    if (!bestInterior.HasValue || candidate.PlayerDist < bestInterior.Value.PlayerDist)
                        bestInterior = candidate;
                }
                else if (!bestFallback.HasValue || candidate.PlayerDist < bestFallback.Value.PlayerDist)
                {
                    bestFallback = candidate;
                }
            }
        }

        var chosen = bestInterior ?? bestFallback;
        if (chosen.HasValue)
        {
            targetCell = chosen.Value.Cell;
            orientation = chosen.Value.Dir;
            note = chosen.Value.Note;
            return true;
        }

        return false;
    }

    private static bool HasSameMaterialNeighbor(TerrainWorld world, GridCoord c, MaterialKind mat, int dx, int dz)
    {
        var n = new GridCoord(c.X + dx, c.Z + dz);
        return TerrainActions.IsInsideArena(world, n) &&
               world.TryGetTopSolidSurface(n.X + 0.5, n.Z + 0.5, out var nh) &&
               nh.Material == mat;
    }

    private static int CountMaterialNeighborsAlongAxis(TerrainWorld world, GridCoord c, MaterialKind mat, bool axisX)
    {
        int count = 0;
        for (int s = -2; s <= 2; s++)
        {
            if (s == 0) continue;
            var n = axisX ? new GridCoord(c.X + s, c.Z) : new GridCoord(c.X, c.Z + s);
            if (!TerrainActions.IsInsideArena(world, n)) continue;
            if (world.TryGetTopSolidSurface(n.X + 0.5, n.Z + 0.5, out var nh) && nh.Material == mat)
                count++;
        }
        return count;
    }

    private static bool TryFindTriggerTrapTarget(
        GameState state,
        Unit enemy,
        List<Unit> players,
        out GridCoord chockCell,
        out string note)
    {
        chockCell = default;
        note = "boulder";
        if (enemy.Ap < TerrainActions.DigApCost || state.World.Boulders.Count == 0)
            return false;

        foreach (var b in state.World.Boulders)
        {
            if (b.Released) continue;
            if (enemy.Position.EuclideanDistance(b.ChockCell) > TerrainActions.DigRange) continue;
            if (!state.World.TryGetTopSolidSurface(b.ChockCell.X + 0.5, b.ChockCell.Z + 0.5, out var chHit) ||
                !MaterialProperties.IsDiggable(chHit.Material))
                continue;

            Vector3d dir = new Vector3d(b.InitialRollDir.x, 0.0, b.InitialRollDir.z);
            if (dir.LengthSquared < 1e-6) continue;
            dir.Normalize();

            bool enemyInLane = state.AliveEnemies.Any(ae =>
                InBoulderLane(ae.Position, b.Position, dir, b.Radius + 1.4));
            if (enemyInLane) continue;

            bool heroInLane = players.Any(p =>
                p.IsAlive && InBoulderLane(p.Position, b.Position, dir, b.Radius + 1.8));
            if (!heroInLane) continue;

            chockCell = b.ChockCell;
            note = $"rockfall {b.Id}";
            return true;
        }
        return false;
    }

    private static bool InBoulderLane(GridCoord cell, Vector3d origin, Vector3d dirXZ, double maxLateral)
    {
        double rx = (cell.X + 0.5) - origin.x;
        double rz = (cell.Z + 0.5) - origin.z;
        double proj = rx * dirXZ.x + rz * dirXZ.z;
        if (proj < 1.0 || proj > 14.0) return false;
        double perp = Math.Abs(rx * (-dirXZ.z) + rz * dirXZ.x);
        return perp <= maxLateral;
    }

    private static bool TryFindBurnBridgeTarget(
        GameState state,
        Unit enemy,
        List<Unit> players,
        out GridCoord targetCell,
        out Unit? directPlayer)
    {
        targetCell = default;
        directPlayer = null;
        if (enemy.Archetype != UnitArchetype.Pyromancer)
            return false;
        if (enemy.Ap < ElementalSimulation.IgniteApCost)
            return false;

        foreach (var (ox, oz) in state.World.OilCells)
        {
            if (state.World.BurningOilCells.ContainsKey((ox, oz))) continue;
            var oc = new GridCoord(ox, oz);
            if (enemy.Position.EuclideanDistance(oc) > ElementalSimulation.IgniteRange) continue;
            var slick = NaturalTrapSimulation.CollectConnectedOilCells(state.World, oc);
            bool heroOnSlick = slick.Any(s => players.Any(p => p.IsAlive && p.Position == s));
            if (heroOnSlick)
            {
                targetCell = oc;
                directPlayer = players.FirstOrDefault(p => p.IsAlive && slick.Contains(p.Position));
                return true;
            }
        }

        foreach (var p in players)
        {
            if (p.IsAlive &&
                !state.World.FireCells.Contains((p.Position.X, p.Position.Z)) &&
                enemy.Position.EuclideanDistance(p.Position) <= ElementalSimulation.IgniteRange &&
                state.World.TryGetTopSolidSurface(p.Position.X + 0.5, p.Position.Z + 0.5, out var pHit) &&
                pHit.Material == MaterialKind.Wood)
            {
                targetCell = p.Position;
                directPlayer = p;
                return true;
            }
        }

        int maxR = (int)Math.Ceiling(ElementalSimulation.IgniteRange);
        for (int dx = -maxR; dx <= maxR; dx++)
        {
            for (int dz = -maxR; dz <= maxR; dz++)
            {
                var c = new GridCoord(enemy.Position.X + dx, enemy.Position.Z + dz);
                if (!TerrainActions.IsInsideArena(state.World, c)) continue;
                if (state.World.FireCells.Contains((c.X, c.Z))) continue;
                if (enemy.Position.EuclideanDistance(c) > ElementalSimulation.IgniteRange) continue;
                if (!state.World.TryGetTopSolidSurface(c.X + 0.5, c.Z + 0.5, out var hit)) continue;
                if (hit.Material != MaterialKind.Wood || hit.Y <= state.World.WaterLevel + 0.05) continue;

                bool playerOnWood = players.Any(p =>
                    p.IsAlive &&
                    p.Position.EuclideanDistance(c) <= 3.0 &&
                    state.World.TryGetTopSolidSurface(p.Position.X + 0.5, p.Position.Z + 0.5, out var pHit) &&
                    pHit.Material == MaterialKind.Wood);
                if (!playerOnWood) continue;

                targetCell = c;
                return true;
            }
        }

        return false;
    }

    private static Unit? FindBestTarget(GameState state, Unit attacker, List<Unit> players)
    {
        Unit? best = null;
        int bestScore = int.MinValue;

        foreach (var p in players)
        {
            if (!p.IsAlive) continue;
            double range = state.GetEffectiveAttackRange(attacker, p);
            double dist = attacker.Position.EuclideanDistance(p.Position);
            if (dist > range) continue;

            int dmg = state.ComputeExpectedAttackDamage(attacker, p, out var los);
            if (!los.HasLineOfSight) continue;

            int score = dmg * 10 + (p.Hp <= dmg ? 50 : 0) - (int)dist;
            if (score > bestScore)
            {
                bestScore = score;
                best = p;
            }
        }

        return best;
    }

    private static GridCoord? PickBestMoveCell(
        GameState state,
        Unit enemy,
        List<Unit> players,
        Dictionary<GridCoord, (int ApCost, List<GridCoord> Path)> reachable,
        bool canStillAttackAfter)
    {
        Unit nearest = players.OrderBy(p => enemy.Position.EuclideanDistance(p.Position)).First();
        double currentScore = ScorePosition(state, enemy, enemy.Position, enemy.WorldY, players, nearest, canAttackAfter: true);

        GridCoord? bestCell = null;
        double bestScore = currentScore + 2.0;

        foreach (var (cell, info) in reachable)
        {
            var surface = state.GetCellInfo(cell);
            if (!surface.Exists || !surface.Walkable) continue;

            bool hasAttackAp = canStillAttackAfter && (enemy.Ap - info.ApCost >= GameState.AttackApCost);
            double score = ScorePosition(state, enemy, cell, surface.Y, players, nearest, hasAttackAp) - info.ApCost * 0.5;
            if (score > bestScore)
            {
                bestScore = score;
                bestCell = cell;
            }
        }

        return bestCell;
    }

    private static double ScorePosition(
        GameState state,
        Unit enemy,
        GridCoord cell,
        double cellY,
        List<Unit> players,
        Unit nearestPlayer,
        bool canAttackAfter)
    {
        double score = 0.0;

        if (state.World.FireCells.Contains((cell.X, cell.Z)))
            score -= 100.0;
        if (state.World.BurningOilCells.ContainsKey((cell.X, cell.Z)))
            score -= 95.0;
        if (state.World.Geysers.Any(g => g.IsPrimed && g.Cell == cell && Math.Abs(g.SurfaceY - cellY) <= 0.8))
            score -= 85.0;
        if (enemy.IsHeavyUnit && state.World.Sinkholes.Any(s => !s.Collapsed && s.Cell == cell && Math.Abs(s.SurfaceY - cellY) <= 0.8))
            score -= 80.0;
        if (state.World.GetWaterDepthAboveSurface(cell.X + 0.5, cell.Z + 0.5, cellY) > 0.05)
            score -= 18.0;

        var incomingLos = LineOfSight.EvaluateCells(state.World, nearestPlayer.Position, nearestPlayer.WorldY, cell, cellY);
        score += incomingLos.Cover switch
        {
            CoverLevel.Full => 28.0,
            CoverLevel.Half => 18.0,
            CoverLevel.Blocked => 12.0,
            _ => 0.0
        };

        bool anyShot = false;
        foreach (var p in players)
        {
            double dist = cell.EuclideanDistance(p.Position);
            if (dist <= GameState.AttackRange)
            {
                var outLos = LineOfSight.EvaluateCells(state.World, cell, cellY, p.Position, p.WorldY);
                if (outLos.HasLineOfSight)
                {
                    anyShot = true;
                    double shotBonus = canAttackAfter ? 45.0 : 18.0;
                    shotBonus -= outLos.DamageReduction * 8.0;
                    score += shotBonus;
                    break;
                }
            }
        }

        score += cellY * 3.0;
        if (!anyShot)
            score -= cell.EuclideanDistance(nearestPlayer.Position) * 3.2;

        return score;
    }

    private static bool TryDigObstacleToward(GameState state, Unit enemy, Unit target)
    {
        var los = LineOfSight.Evaluate(state.World, enemy, target);
        if (los.HasLineOfSight) return false;

        Vector3d origin = new(enemy.Position.X + 0.5, enemy.WorldY + 1.1, enemy.Position.Z + 0.5);
        Vector3d dest = new(target.Position.X + 0.5, target.WorldY + 1.1, target.Position.Z + 0.5);
        Vector3d dir = dest - origin;
        double len = dir.Length;
        if (len < 1e-4) return false;

        var ray = new Ray3d(origin, dir / len);
        if (state.World.RaycastAnySolid(ray, Math.Min(len - 0.3, TerrainActions.DigRange), out double hitDist, out MaterialKind hitMat))
        {
            if (MaterialProperties.IsDiggable(hitMat))
            {
                Vector3d hitPt = ray.PointAt(hitDist + 0.05);
                var cell = new GridCoord((int)Math.Floor(hitPt.x), (int)Math.Floor(hitPt.z));
                if (TerrainActions.IsInsideArena(state.World, cell) && enemy.Position.EuclideanDistance(cell) <= TerrainActions.DigRange)
                {
                    return TerrainActions.Dig(state, enemy.Id, cell).Success;
                }
            }
        }

        return false;
    }

    private static bool TryRaiseCoverAgainst(GameState state, Unit enemy, Unit threat)
    {
        var incoming = LineOfSight.Evaluate(state.World, threat, enemy);
        if (incoming.Cover != CoverLevel.None)
            return false;

        int dx = Math.Sign(threat.Position.X - enemy.Position.X);
        int dz = Math.Sign(threat.Position.Z - enemy.Position.Z);

        var candidates = new List<GridCoord>();
        if (dx != 0) candidates.Add(new GridCoord(enemy.Position.X + dx, enemy.Position.Z));
        if (dz != 0) candidates.Add(new GridCoord(enemy.Position.X, enemy.Position.Z + dz));

        foreach (var c in candidates)
        {
            if (!TerrainActions.IsInsideArena(state.World, c)) continue;
            if (state.GetAliveUnitAt(c) != null) continue;
            var info = state.GetCellInfo(c);
            if (!info.Exists || !info.Walkable) continue;
            if (Math.Abs(info.Y - enemy.WorldY) > 0.5) continue;

            if (TerrainActions.Raise(state, enemy.Id, c, isRamp: false, RampFacing.PosX).Success)
                return true;
        }

        return false;
    }
}
