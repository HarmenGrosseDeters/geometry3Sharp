namespace Cleavestone.Core.Geometry;

public enum MaterialKind
{
    Bedrock = 0,
    Earth = 1,
    Wood = 2,
    Stone = 3,
    Ice = 4,
    Water = 5
}

public static class MaterialProperties
{
    public static bool IsSolidTerrain(MaterialKind kind) => kind != MaterialKind.Water;

    public static bool IsDiggable(MaterialKind kind) =>
        kind is MaterialKind.Earth or MaterialKind.Wood or MaterialKind.Ice;

    public static bool IsBlastable(MaterialKind kind) =>
        kind is MaterialKind.Earth or MaterialKind.Wood or MaterialKind.Stone or MaterialKind.Ice;

    public static bool IsCuttable(MaterialKind kind) =>
        kind is MaterialKind.Earth or MaterialKind.Wood or MaterialKind.Stone or MaterialKind.Ice;

    public static bool IsFlammable(MaterialKind kind) => kind == MaterialKind.Wood;

    public static string DisplayName(MaterialKind kind) => kind switch
    {
        MaterialKind.Bedrock => "Bedrock (Indestructible)",
        MaterialKind.Earth => "Earth (Dig / Raise / Blast / Cut)",
        MaterialKind.Wood => "Wood (Dig / Blast / Cut / Burns)",
        MaterialKind.Stone => "Stone (Blast / Cut only)",
        MaterialKind.Ice => "Ice (Walkable / Cuttable / Melts)",
        MaterialKind.Water => "Water (Freezes / Conducts Lightning)",
        _ => kind.ToString()
    };
}
