using System;
using System.Collections.Generic;
using System.Linq;
using Cleavestone.Core.Geometry;

namespace Cleavestone.Core.Rules;

public enum UpgradeKind
{
    ExtraBlastCharge = 0,
    ReinforcedArmor = 1,
    TacticalAgility = 2,
    OverchargedElements = 3
}

public sealed record MissionSpec(
    int Index,
    ArenaPreset Preset,
    int Seed,
    string Title,
    int EnemyBonusHp
);

public sealed class CampaignState
{
    public static readonly IReadOnlyList<MissionSpec> Missions = new MissionSpec[]
    {
        new(0, ArenaPreset.TimberGorge, 42, "Timber Gorge", 0),
        new(1, ArenaPreset.FloodedQuarry, 101, "Flooded Quarry", 0),
        new(2, ArenaPreset.FrozenCauseway, 202, "Frozen Causeway", 2),
        new(3, ArenaPreset.SunkenSpire, 303, "The Sunken Spire", 0),
        new(4, ArenaPreset.IronAqueductCitadel, 505, "Iron Aqueduct Citadel", 0),
        new(5, ArenaPreset.SpireCavern, 606, "Vertical Spire Cavern", 0)
    };

    public int CurrentMissionIndex { get; set; }
    public List<UpgradeKind> AppliedUpgrades { get; set; } = new();
    public bool IsCampaignComplete { get; set; }
    public int TotalTurns { get; set; }
    public int TotalEnemiesDefeated { get; set; }
    public int TotalTerrainEdits { get; set; }
    public int TotalCollapses { get; set; }

    public int TotalMissions => Missions.Count;
    public MissionSpec CurrentMission => Missions[Math.Clamp(CurrentMissionIndex, 0, Missions.Count - 1)];

    public static CampaignState StartNewCampaign() => new()
    {
        CurrentMissionIndex = 0,
        AppliedUpgrades = new List<UpgradeKind>(),
        IsCampaignComplete = false
    };

    public GameState CreateCurrentMissionState()
    {
        MissionSpec spec = CurrentMission;
        GameState state = GameState.CreateMatch(spec.Preset, spec.Seed);
        ApplyUpgradesToState(state);

        if (spec.EnemyBonusHp > 0)
        {
            foreach (var e in state.Units.Where(u => u.Team == Team.Enemy))
            {
                e.Hp += spec.EnemyBonusHp;
            }
        }

        state.Log($"Campaign Mission {spec.Index + 1}/{TotalMissions}: {spec.Title}");
        return state;
    }

    public void ApplyUpgradesToState(GameState state)
    {
        state.ElementBonusDamage = 0;
        state.ElementBonusRange = 0.0;

        foreach (UpgradeKind upg in AppliedUpgrades)
        {
            switch (upg)
            {
                case UpgradeKind.ExtraBlastCharge:
                    foreach (var p in state.Units.Where(u => u.Team == Team.Player))
                        p.BlastCharges += 1;
                    break;

                case UpgradeKind.ReinforcedArmor:
                    foreach (var p in state.Units.Where(u => u.Team == Team.Player))
                    {
                        p.MaxHp += 2;
                        p.Hp += 2;
                    }
                    break;

                case UpgradeKind.TacticalAgility:
                    foreach (var p in state.Units.Where(u => u.Team == Team.Player))
                    {
                        p.MaxAp += 1;
                        p.Ap += 1;
                    }
                    break;

                case UpgradeKind.OverchargedElements:
                    state.ElementBonusDamage += 1;
                    state.ElementBonusRange += 1.0;
                    break;
            }
        }
    }

    public IReadOnlyList<UpgradeKind> GetAvailableUpgradeChoices()
    {
        var all = Enum.GetValues<UpgradeKind>().ToList();
        var unchosen = all.Where(u => !AppliedUpgrades.Contains(u)).ToList();
        var choices = new List<UpgradeKind>(3);
        foreach (var u in unchosen)
        {
            if (choices.Count < 3) choices.Add(u);
        }
        foreach (var u in all)
        {
            if (choices.Count < 3 && !choices.Contains(u)) choices.Add(u);
        }
        return choices;
    }

    public void CompleteCurrentMission(GameState finishedState, UpgradeKind? chosenUpgrade = null)
    {
        TotalTurns += finishedState.TurnNumber;
        TotalEnemiesDefeated += finishedState.Units.Count(u => u.Team == Team.Enemy && !u.IsAlive);
        TotalTerrainEdits += finishedState.TerrainEditsCount;
        TotalCollapses += finishedState.CollapsesCount;

        if (CurrentMissionIndex + 1 < Missions.Count)
        {
            if (chosenUpgrade.HasValue)
                AppliedUpgrades.Add(chosenUpgrade.Value);
            CurrentMissionIndex++;
        }
        else
        {
            IsCampaignComplete = true;
        }
    }

    public static string DescribeUpgrade(UpgradeKind kind) => kind switch
    {
        UpgradeKind.ExtraBlastCharge => "+1 Blast Charge (both units)",
        UpgradeKind.ReinforcedArmor => "+2 Max HP & Heal (both units)",
        UpgradeKind.TacticalAgility => "+1 Max AP (both units)",
        UpgradeKind.OverchargedElements => "+1 Element Dmg & +1m Range",
        _ => kind.ToString()
    };
}
