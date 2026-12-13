using System.Collections.Generic;

namespace Cleavestone.Core.Rules;

public enum CombatVerb
{
    Move = 0,
    Attack = 1,
    Dig = 2,
    Raise = 3,
    Blast = 4,
    Cut = 5,
    Freeze = 6,
    Ignite = 7,
    Shock = 8,
    Push = 9,
    Reinforce = 10,
    Overwatch = 11,
    SpringCut = 12,
    TectonicSurge = 13,
    HeroSpecial = 14
}

public static class HeroLoadouts
{
    private static readonly CombatVerb[] VanguardVerbs =
    {
        CombatVerb.Move,
        CombatVerb.Dig,
        CombatVerb.Blast,
        CombatVerb.Push,
        CombatVerb.HeroSpecial
    };

    private static readonly CombatVerb[] SapperVerbs =
    {
        CombatVerb.Move,
        CombatVerb.Cut,
        CombatVerb.Ignite,
        CombatVerb.Shock,
        CombatVerb.HeroSpecial
    };

    private static readonly CombatVerb[] RangerVerbs =
    {
        CombatVerb.Move,
        CombatVerb.Attack,
        CombatVerb.Overwatch,
        CombatVerb.SpringCut,
        CombatVerb.HeroSpecial
    };

    private static readonly CombatVerb[] GeomancerVerbs =
    {
        CombatVerb.Move,
        CombatVerb.Raise,
        CombatVerb.Freeze,
        CombatVerb.TectonicSurge,
        CombatVerb.HeroSpecial
    };

    private static readonly CombatVerb[] DefaultVerbs =
    {
        CombatVerb.Move,
        CombatVerb.Attack,
        CombatVerb.Dig,
        CombatVerb.Raise,
        CombatVerb.Blast
    };

    public static IReadOnlyList<CombatVerb> GetLoadout(UnitArchetype archetype) => archetype switch
    {
        UnitArchetype.Vanguard => VanguardVerbs,
        UnitArchetype.Sapper => SapperVerbs,
        UnitArchetype.Ranger => RangerVerbs,
        UnitArchetype.Geomancer => GeomancerVerbs,
        _ => DefaultVerbs
    };

    public static bool HasVerb(Unit? unit, CombatVerb verb)
    {
        if (unit == null)
            return false;
        var loadout = GetLoadout(unit.Archetype);
        for (int i = 0; i < loadout.Count; i++)
        {
            if (loadout[i] == verb)
                return true;
        }
        return false;
    }

    public static int GetSlotIndex(UnitArchetype archetype, CombatVerb verb)
    {
        var loadout = GetLoadout(archetype);
        for (int i = 0; i < loadout.Count; i++)
        {
            if (loadout[i] == verb)
                return i;
        }
        return -1;
    }
}
