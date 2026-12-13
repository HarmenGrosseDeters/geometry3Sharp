namespace Cleavestone.Core.Rules;

public enum Team
{
    Player = 0,
    Enemy = 1
}

public enum UnitArchetype
{
    Vanguard = 0,
    Sapper = 1,
    Shieldbearer = 2,
    Pyromancer = 3,
    EnemySapper = 4,
    Sentinel = 5,
    Colossus = 6,
    Ranger = 7,
    Geomancer = 8
}

public sealed class Unit
{
    public string Id { get; }
    public string Name { get; }
    public Team Team { get; }
    public UnitArchetype Archetype { get; }
    public GridCoord Position { get; set; }
    public double WorldY { get; set; }
    public int FloorLayer { get; set; } = -1;
    internal GridCoord? LastSnappedPosition { get; set; }
    public int MaxHp { get; set; }
    public int Hp { get; set; }
    public int MaxAp { get; set; }
    public int Ap { get; set; }
    public int BlastCharges { get; set; }
    public bool IsWet { get; set; }
    public bool IsOnFire { get; set; }
    public bool IsStunned { get; set; }
    public bool IsOverwatch { get; set; }
    public bool IsStaggered { get; set; }
    public int DashCooldown { get; set; }

    public bool IsAlive => Hp > 0;
    public int FootprintRadius => Archetype == UnitArchetype.Colossus ? 1 : 0;
    public bool IsHeavyUnit => Archetype is UnitArchetype.Vanguard or UnitArchetype.Shieldbearer or UnitArchetype.Colossus;
    public int RangedArmor => Archetype switch
    {
        UnitArchetype.Colossus => IsStaggered ? 0 : 99,
        UnitArchetype.Shieldbearer => 1,
        _ => 0
    };

    public Unit(
        string id,
        string name,
        Team team,
        GridCoord position,
        int maxHp,
        int maxAp,
        int blastCharges,
        UnitArchetype archetype = UnitArchetype.Vanguard)
    {
        Id = id;
        Name = name;
        Team = team;
        Position = position;
        MaxHp = maxHp;
        Hp = maxHp;
        MaxAp = maxAp;
        Ap = maxAp;
        BlastCharges = blastCharges;
        Archetype = archetype;
    }

    public Unit Clone() => new(Id, Name, Team, Position, MaxHp, MaxAp, BlastCharges, Archetype)
    {
        WorldY = WorldY,
        FloorLayer = FloorLayer,
        LastSnappedPosition = LastSnappedPosition,
        Hp = Hp,
        Ap = Ap,
        IsWet = IsWet,
        IsOnFire = IsOnFire,
        IsStunned = IsStunned,
        IsOverwatch = IsOverwatch,
        IsStaggered = IsStaggered,
        DashCooldown = DashCooldown
    };
}
