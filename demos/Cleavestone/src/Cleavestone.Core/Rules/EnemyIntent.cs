namespace Cleavestone.Core.Rules;

public enum IntentKind
{
    Shoot = 0,
    Ignite = 1,
    DigDike = 2,
    Blast = 3,
    Advance = 4
}

public sealed record EnemyIntent(
    string EnemyId,
    IntentKind Kind,
    GridCoord TargetCell,
    string? TargetUnitId,
    string Summary
);
