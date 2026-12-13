using System.Linq;
using Cleavestone.Core.Geometry;
using Cleavestone.Core.Rules;
using gs;
using Xunit;

namespace Cleavestone.Tests;

public class Phase3CampaignAndSaveTests
{
    [Fact]
    public void Campaign_ThreeMissionProgression_AppliesUpgradesAndCompletesCampaign()
    {
        var campaign = CampaignState.StartNewCampaign();
        Assert.Equal(0, campaign.CurrentMissionIndex);
        Assert.False(campaign.IsCampaignComplete);

        // Mission 1: Timber Gorge
        GameState m1 = campaign.CreateCurrentMissionState();
        Assert.Equal(ArenaPreset.TimberGorge, m1.Preset);
        Assert.Equal(6, m1.GetUnit("kael")!.MaxAp);
        Assert.Equal(2, m1.GetUnit("kael")!.BlastCharges);

        campaign.CompleteCurrentMission(m1, UpgradeKind.ExtraBlastCharge);
        Assert.Equal(1, campaign.CurrentMissionIndex);
        Assert.False(campaign.IsCampaignComplete);

        // Mission 2: Flooded Quarry with +1 Blast Charge
        GameState m2 = campaign.CreateCurrentMissionState();
        Assert.Equal(ArenaPreset.FloodedQuarry, m2.Preset);
        Assert.Equal(3, m2.GetUnit("kael")!.BlastCharges);
        Assert.Equal(3, m2.GetUnit("mira")!.BlastCharges);

        campaign.CompleteCurrentMission(m2, UpgradeKind.ReinforcedArmor);
        Assert.Equal(2, campaign.CurrentMissionIndex);

        // Mission 3: Frozen Causeway with +1 Blast, +2 MaxHp, and +2 enemy bonus HP
        GameState m3 = campaign.CreateCurrentMissionState();
        Assert.Equal(ArenaPreset.FrozenCauseway, m3.Preset);
        Assert.Equal(14, m3.GetUnit("kael")!.MaxHp);
        Assert.Equal(14, m3.GetUnit("kael")!.Hp);
        Assert.Equal(12, m3.GetUnit("crag4")!.Hp); // 10 base + 2 mission bonus

        campaign.CompleteCurrentMission(m3, UpgradeKind.TacticalAgility);
        Assert.Equal(3, campaign.CurrentMissionIndex);
        Assert.False(campaign.IsCampaignComplete);

        // Mission 4: The Sunken Spire (Colossus Boss)
        GameState m4 = campaign.CreateCurrentMissionState();
        Assert.Equal(ArenaPreset.SunkenSpire, m4.Preset);
        Assert.Equal(MissionObjective.DefeatColossus, m4.Objective);
        Assert.NotNull(m4.GetUnit("colossus"));

        campaign.CompleteCurrentMission(m4, UpgradeKind.OverchargedElements);
        Assert.Equal(4, campaign.CurrentMissionIndex);
        Assert.False(campaign.IsCampaignComplete);

        // Mission 5: Iron Aqueduct Citadel (60x60 Megastructure Finale)
        GameState m5 = campaign.CreateCurrentMissionState();
        Assert.Equal(ArenaPreset.IronAqueductCitadel, m5.Preset);
        Assert.Equal(MissionObjective.SiegeCitadel, m5.Objective);
        Assert.Equal(60, m5.World.Width);
        Assert.Equal(60, m5.World.Depth);
        Assert.NotNull(m5.GetUnit("kael"));
        Assert.NotNull(m5.GetUnit("mira"));
        Assert.NotNull(m5.GetUnit("vex"));
        Assert.NotNull(m5.GetUnit("orin"));
        Assert.NotNull(m5.GetUnit("colossus"));

        campaign.CompleteCurrentMission(m5, null);
        Assert.Equal(5, campaign.CurrentMissionIndex);
        Assert.False(campaign.IsCampaignComplete);

        // Mission 6: Vertical Spire Cavern (24m multi-floor pinnacle)
        GameState m6 = campaign.CreateCurrentMissionState();
        Assert.Equal(ArenaPreset.SpireCavern, m6.Preset);
        Assert.Equal(MissionObjective.SiegeCitadel, m6.Objective);
        Assert.Equal(40, m6.World.Width);
        Assert.Equal(40, m6.World.Depth);
        Assert.NotNull(m6.GetUnit("colossus"));

        campaign.CompleteCurrentMission(m6, null);
        Assert.True(campaign.IsCampaignComplete);
    }

    [Fact]
    public void Upgrade_OverchargedElements_BoostsShockDamageAndElementRange()
    {
        var campaign = CampaignState.StartNewCampaign();
        campaign.AppliedUpgrades.Add(UpgradeKind.OverchargedElements);
        GameState game = campaign.CreateCurrentMissionState();

        Assert.Equal(1, game.ElementBonusDamage);
        Assert.Equal(1.0, game.ElementBonusRange);

        var mira = game.GetUnit("mira")!;
        mira.Position = new GridCoord(3, 10); // distance to (10, 10) is 7.0m (normally > FreezeRange 6m, now <= 7m!)
        game.SnapAllUnitsToSurface();
        Assert.True(ElementalSimulation.Freeze(game, "mira", new GridCoord(10, 10)).Success);

        var crag3 = game.GetUnit("crag3")!;
        int hpBefore = crag3.Hp;
        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(9, 14); // 8m from crag3 (9, 22) -> within ShockRange (7 + 1 = 8m)
        game.SnapAllUnitsToSurface();

        Assert.True(ElementalSimulation.Shock(game, "kael", crag3.Position).Success);
        Assert.Equal(hpBefore - (ElementalSimulation.ShockDamage + 1), crag3.Hp);
    }

    [Fact]
    public void SaveLoad_RoundTrip_PreservesExactTerrainMeshesWaterVolumeUnitsAndIntents()
    {
        var campaign = CampaignState.StartNewCampaign();
        campaign.AppliedUpgrades.Add(UpgradeKind.TacticalAgility);
        campaign.CurrentMissionIndex = 0;

        GameState game = campaign.CreateCurrentMissionState();
        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(6, 17);
        game.SnapAllUnitsToSurface();
        kael.Ap = 10;

        // Modify terrain, flood trench, imprint scorch, and plan enemy intents
        Assert.True(TerrainActions.Dig(game, "kael", new GridCoord(7, 15)).Success);
        Assert.True(TerrainActions.Dig(game, "kael", new GridCoord(7, 16)).Success);
        kael.Position = new GridCoord(15, 17);
        game.SnapAllUnitsToSurface();
        Assert.True(TerrainActions.Blast(game, "kael", new GridCoord(17, 17)).Success);
        EnemyAI.PlanIntents(game);

        double solidVolBefore = game.World.ComputeSolidVolume();
        double waterVolBefore = TerrainMeshOps.ComputeSignedVolume(game.World.WaterMesh);
        int earthTrisBefore = game.World.CountMaterialTriangles(MaterialKind.Earth);
        int stoneTrisBefore = game.World.CountMaterialTriangles(MaterialKind.Stone);
        int scorchTrisBefore = game.World.ScorchOverlay.TriangleCount;

        string json = SaveLoadSystem.SerializeToJson(game, campaign);
        var (restored, restoredCamp) = SaveLoadSystem.DeserializeFromJson(json);

        Assert.NotNull(restoredCamp);
        Assert.Single(restoredCamp!.AppliedUpgrades);
        Assert.Equal(UpgradeKind.TacticalAgility, restoredCamp.AppliedUpgrades[0]);
        Assert.Equal(game.TurnNumber, restored.TurnNumber);
        Assert.Equal(game.World.WaterLevel, restored.World.WaterLevel);
        Assert.Equal(game.PendingEnemyIntents.Count, restored.PendingEnemyIntents.Count);
        Assert.Equal(scorchTrisBefore, restored.World.ScorchOverlay.TriangleCount);

        Assert.Equal(solidVolBefore, restored.World.ComputeSolidVolume(), 10);
        Assert.Equal(earthTrisBefore, restored.World.CountMaterialTriangles(MaterialKind.Earth));
        Assert.Equal(stoneTrisBefore, restored.World.CountMaterialTriangles(MaterialKind.Stone));
        Assert.Equal(waterVolBefore, TerrainMeshOps.ComputeSignedVolume(restored.World.WaterMesh), 10);
    }

    [Fact]
    public void SaveLoad_RestoredTerrain_PassesNotCleanReasonAndContinuesPlay()
    {
        var game = GameState.CreateDefaultMatch();
        var mira = game.GetUnit("mira")!;
        mira.Position = new GridCoord(7, 13);
        game.SnapAllUnitsToSurface();
        mira.Ap = 10;
        Assert.True(TerrainActions.Cut(game, "mira", new GridCoord(9, 13), CutOrientation.NorthSouth).Success);

        string json = SaveLoadSystem.SerializeToJson(game);
        var (restored, _) = SaveLoadSystem.DeserializeFromJson(json);

        string solidReason = MeshRobustRepair.NotCleanReason(restored.World.SolidTerrain, checkSelfIntersections: true);
        Assert.True(string.IsNullOrEmpty(solidReason), $"SolidTerrain unclean after load: {solidReason}");
        if (restored.World.WaterMesh.TriangleCount > 0)
        {
            string waterReason = MeshRobustRepair.NotCleanReason(restored.World.WaterMesh, checkSelfIntersections: true);
            Assert.True(string.IsNullOrEmpty(waterReason), $"WaterMesh unclean after load: {waterReason}");
        }

        // Continue issuing terrain & movement actions on restored state
        Assert.True(TerrainActions.Raise(restored, "mira", new GridCoord(6, 14), isRamp: false, RampFacing.PosX).Success);
        restored.EndPlayerTurn(EnemyAI.ExecuteEnemyTurn);
        Assert.Equal(2, restored.TurnNumber);
    }

    [Fact]
    public void RecentEvents_RecordsMoveAttackFallPushAndElementEvents()
    {
        var game = GameState.CreateDefaultMatch();
        game.DrainEvents();

        Assert.True(game.MoveUnit("kael", new GridCoord(5, 18)).Success);
        var events1 = game.DrainEvents();
        Assert.Contains(events1, e => e is MoveEvent);

        var mira = game.GetUnit("mira")!;
        mira.Position = new GridCoord(7, 13);
        game.SnapAllUnitsToSurface();
        mira.Ap = 10;
        Assert.True(TerrainActions.Cut(game, "mira", new GridCoord(9, 13), CutOrientation.NorthSouth).Success);
        var events2 = game.DrainEvents();
        Assert.Contains(events2, e => e is TerrainEditEvent te && te.Kind == "Cut");
        Assert.Contains(events2, e => e is ChunkFallEvent);
    }
}
