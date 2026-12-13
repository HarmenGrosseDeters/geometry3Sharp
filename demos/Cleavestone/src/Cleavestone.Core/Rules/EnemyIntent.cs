namespace Cleavestone.Core.Rules;

public enum IntentKind
{
    Shoot = 0,
    Ignite = 1,
    DigDike = 2,
    Blast = 3,
    Advance = 4,
    Push = 5,
    CutBridge = 6,
    TriggerTrap = 7
}

public sealed record EnemyIntent(
    string EnemyId,
    IntentKind Kind,
    GridCoord TargetCell,
    string? TargetUnitId,
    string Summary,
    CutOrientation CutDir = CutOrientation.NorthSouth
);
