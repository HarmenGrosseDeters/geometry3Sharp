using System.Collections.Generic;
using Cleavestone.Core.Geometry;
using g3;

namespace Cleavestone.Core.Rules;

public abstract record GameEvent;

public sealed record MoveEvent(
    string UnitId,
    GridCoord From,
    GridCoord To,
    IReadOnlyList<GridCoord> Path,
    IReadOnlyList<double> PathHeights
) : GameEvent;

public sealed record AttackEvent(
    string AttackerId,
    string TargetId,
    Vector3d From,
    Vector3d To,
    int Damage,
    CoverLevel Cover
) : GameEvent;

public sealed record TerrainEditEvent(
    string Kind,
    GridCoord Cell,
    MaterialKind Material,
    Vector3d Center
) : GameEvent;

public sealed record ChunkFallEvent(
    MaterialKind Material,
    DMesh3 MeshBeforeDrop,
    double DropDistance,
    Vector3d LandingCenter
) : GameEvent;

public sealed record PushEvent(
    string TargetId,
    GridCoord From,
    GridCoord To,
    double FromY,
    double ToY,
    int TotalDamage
) : GameEvent;

public sealed record ElementEvent(
    string Kind,
    GridCoord Cell,
    Vector3d Center,
    int AffectedCount
) : GameEvent;

public sealed record FloatingTextEvent(
    Vector3d WorldPos,
    string Text,
    string ColorTag
) : GameEvent;

public sealed record OverwatchEvent(
    string WatcherId,
    string TargetId,
    Vector3d From,
    Vector3d To,
    int Damage,
    bool BlockedByCover
) : GameEvent;

public sealed record TrapTriggeredEvent(
    string OwnerUnitId,
    string VictimId,
    GridCoord Cell,
    CutOrientation Orientation
) : GameEvent;

public sealed record HazardEvent(
    string Kind,
    string Description,
    double WaterLevelAfter
) : GameEvent;

public sealed record RubbleShatterEvent(
    MaterialKind Material,
    int ShardCount,
    Vector3d Center
) : GameEvent;

public sealed record AqueductBreachEvent(
    double ReleasedVolume,
    double NewWaterLevel,
    Vector3d Origin
) : GameEvent;

public sealed record GrappleEvent(
    string UnitId,
    Vector3d From,
    Vector3d To
) : GameEvent;

public sealed record BoulderRollEvent(
    string BoulderId,
    IReadOnlyList<Vector3d> Path,
    double Radius,
    IReadOnlyList<(string UnitId, int Damage)> DamagedUnits
) : GameEvent;

public sealed record SinkholeCollapseEvent(
    GridCoord Cell,
    Vector3d Center,
    IReadOnlyList<string> DroppedUnitIds
) : GameEvent;

public sealed record GeyserEruptEvent(
    GridCoord Cell,
    Vector3d Origin,
    Vector3d Direction,
    IReadOnlyList<(string UnitId, GridCoord LandedCell)> LaunchedUnits
) : GameEvent;

public sealed record PillarToppleEvent(
    GridCoord BaseCell,
    Vector3d HingeOrigin,
    Vector3d FallDirection,
    double ToppleAngleDeg,
    IReadOnlyList<(string UnitId, int Damage)> DamagedUnits
) : GameEvent;
