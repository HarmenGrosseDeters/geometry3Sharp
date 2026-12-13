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
        var players = state.AlivePlayers.ToList();
        if (players.Count == 0) return;

        List<GridCoord>? thinDikes = null;

        foreach (var enemy in state.AliveEnemies)
        {
            if (enemy.IsStunned) continue;

            // 1. EnemySapper: look for a thin dike to breach if a player is near a dry lower basin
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

            // 2. Pyromancer: ignite Wood under or adjacent to a player if in range
            if (enemy.Archetype == UnitArchetype.Pyromancer)
            {
                foreach (var p in players)
                {
                    if (enemy.Position.EuclideanDistance(p.Position) <= ElementalSimulation.IgniteRange &&
                        state.World.TryGetTopSolidSurface(p.Position.X + 0.5, p.Position.Z + 0.5, out var pHit) &&
                        pHit.Material == MaterialKind.Wood)
                    {
                        state.PendingEnemyIntents.Add(new EnemyIntent(
                            enemy.Id, IntentKind.Ignite, p.Position, p.Id,
                            $"{enemy.Name} -> Ignite {p.Name} at {p.Position}"));
                        goto nextEnemy;
                    }
                }
            }

            // 3. Shoot if in range with LOS
            Unit? shootTarget = FindBestTarget(state, enemy, players);
            if (shootTarget != null)
            {
                string verb = enemy.Archetype == UnitArchetype.Colossus ? "Hurl Boulder ->" : "Shoot";
                state.PendingEnemyIntents.Add(new EnemyIntent(
                    enemy.Id, IntentKind.Shoot, shootTarget.Position, shootTarget.Id,
                    $"{enemy.Name} -> {verb} {shootTarget.Name}"));
                continue;
            }

            // 4. Otherwise telegraph Advance toward nearest player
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
        var enemies = state.AliveEnemies.ToList();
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
        var players = state.AlivePlayers.ToList();
        if (players.Count == 0) return;

        bool actedOffensively = false;

        // Try executing telegraphed intent first (can be countered by player walls/movement/push!)
        if (plannedIntent != null)
        {
            switch (plannedIntent.Kind)
            {
                case IntentKind.DigDike:
                    if (TerrainActions.Dig(state, enemy.Id, plannedIntent.TargetCell).Success)
                        actedOffensively = true;
                    break;

                case IntentKind.Ignite:
                    if (ElementalSimulation.Ignite(state, enemy.Id, plannedIntent.TargetCell).Success)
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

        // If didn't shoot yet and has an open shot while in cover, take it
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

        // Shoot after moving only if haven't attacked this turn yet
        if (!actedOffensively && enemy.IsAlive && enemy.Ap >= GameState.AttackApCost && state.Phase == TurnPhase.EnemyTurn)
        {
            players = state.AlivePlayers.ToList();
            Unit? targetAfterMove = FindBestTarget(state, enemy, players);
            if (targetAfterMove != null)
            {
                if (state.Attack(enemy.Id, targetAfterMove.Id).Success)
                    actedOffensively = true;
            }
        }

        // Terrain manipulation fallback if blocked or exposed
        if (!actedOffensively && enemy.IsAlive && enemy.Ap >= TerrainActions.DigApCost && state.Phase == TurnPhase.EnemyTurn)
        {
            players = state.AlivePlayers.ToList();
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

    private static Unit? FindBestTarget(GameState state, Unit attacker, List<Unit> players)
    {
        Unit? best = null;
        int bestScore = int.MinValue;
        double range = attacker.Archetype == UnitArchetype.Colossus ? GameState.ColossusAttackRange : GameState.AttackRange;

        foreach (var p in players)
        {
            if (!p.IsAlive) continue;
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
        double currentScore = ScorePosition(state, enemy.Position, enemy.WorldY, players, nearest, canAttackAfter: true);

        GridCoord? bestCell = null;
        double bestScore = currentScore + 2.0;

        foreach (var (cell, info) in reachable)
        {
            var surface = state.GetCellInfo(cell);
            if (!surface.Exists || !surface.Walkable) continue;

            bool hasAttackAp = canStillAttackAfter && (enemy.Ap - info.ApCost >= GameState.AttackApCost);
            double score = ScorePosition(state, cell, surface.Y, players, nearest, hasAttackAp) - info.ApCost * 0.5;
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
        GridCoord cell,
        double cellY,
        List<Unit> players,
        Unit nearestPlayer,
        bool canAttackAfter)
    {
        double score = 0.0;

        if (state.World.FireCells.Contains((cell.X, cell.Z)))
            score -= 100.0;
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
