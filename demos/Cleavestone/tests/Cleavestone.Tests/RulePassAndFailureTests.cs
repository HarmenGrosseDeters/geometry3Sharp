using System;
using System.Collections.Generic;
using System.Linq;
using Cleavestone.Core.Geometry;
using Cleavestone.Core.Rules;
using g3;
using gs;
using Xunit;

namespace Cleavestone.Tests;

public class RulePassAndFailureTests
{
    [Fact]
    public void InjectedFailingBoolean_RollsBackViaUndoSnapshot_AndEmitsActionFailed()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(5, 18);
        game.SnapAllUnitsToSurface();
        game.DrainEvents();

        int undoBefore = game.UndoCount;
        int apBefore = kael.Ap;
        int blastsBefore = kael.BlastCharges;
        double reserveBefore = game.EarthReserve;
        double solidVolBefore = game.World.ComputeSolidVolume();
        int solidTrisBefore = game.World.SolidTerrain.TriangleCount;

        ActionResult digResult;
        ActionResult blastResult;
        var failEvents = new List<FloatingTextEvent>();
        try
        {
            TerrainMeshOps.TestBooleanHook = (_, _, _, _, opName) =>
                opName == "Dig" || opName == "Blast"
                    ? new BooleanResult(BooleanResultStatus.BooleanFailed, null, $"Simulated {opName} solver failure")
                    : null;

            digResult = TerrainActions.Dig(game, "kael", new GridCoord(7, 15));
            failEvents.AddRange(game.DrainEvents().OfType<FloatingTextEvent>().Where(e => e.Text == "ACTION FAILED" && e.ColorTag == "red"));

            blastResult = TerrainActions.Blast(game, "kael", new GridCoord(6, 18));
            failEvents.AddRange(game.DrainEvents().OfType<FloatingTextEvent>().Where(e => e.Text == "ACTION FAILED" && e.ColorTag == "red"));
        }
        finally
        {
            TerrainMeshOps.TestBooleanHook = null;
        }

        Assert.False(digResult.Success);
        Assert.Contains("Action failed", digResult.Message, StringComparison.OrdinalIgnoreCase);
        Assert.False(blastResult.Success);
        Assert.Contains("Action failed", blastResult.Message, StringComparison.OrdinalIgnoreCase);

        Assert.Equal(undoBefore, game.UndoCount);
        Assert.Equal(apBefore, kael.Ap);
        Assert.Equal(blastsBefore, kael.BlastCharges);
        Assert.Equal(reserveBefore, game.EarthReserve, 6);
        Assert.Equal(solidTrisBefore, game.World.SolidTerrain.TriangleCount);
        Assert.InRange(game.World.ComputeSolidVolume(), solidVolBefore - 1e-6, solidVolBefore + 1e-6);

        Assert.Equal(2, failEvents.Count);
    }

    [Fact]
    public void UncleanRepair_CountsAsBooleanFailure_AndRollsBackRaise()
    {
        DMesh3 boxA = TerrainMeshOps.CreateBox(0, 0, 0, 2, 2, 2);
        DMesh3 boxB = TerrainMeshOps.CreateBox(1, 0, 0, 3, 2, 2);
        BooleanResult directRes;
        try
        {
            TerrainMeshOps.TestNotCleanReasonHook = _ => "simulated non-manifold edge";
            directRes = TerrainMeshOps.ExecuteExactBoolean(
                boxA, boxB, ExactMeshBoolean.Operations.Union, MaterialKind.Earth, "Test:UncleanRepair", null);
        }
        finally
        {
            TerrainMeshOps.TestNotCleanReasonHook = null;
        }

        Assert.False(directRes.Success);
        Assert.Equal(BooleanResultStatus.UncleanResult, directRes.Status);
        Assert.Null(directRes.Mesh);
        Assert.True(directRes.UsedRobustRepair);
        Assert.Contains("unclean", directRes.ErrorMessage, StringComparison.OrdinalIgnoreCase);

        // Also verify full game-action rollback when repair leaves an unclean mesh
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        int apBefore = kael.Ap;
        int editsBefore = game.TerrainEditsCount;
        int solidTrisBefore = game.World.SolidTerrain.TriangleCount;
        ActionResult raiseRes;
        try
        {
            TerrainMeshOps.TestNotCleanReasonHook = _ => "simulated post-repair self-intersection";
            raiseRes = TerrainActions.Raise(game, "kael", new GridCoord(5, 18), isRamp: false, RampFacing.PosX);
        }
        finally
        {
            TerrainMeshOps.TestNotCleanReasonHook = null;
        }

        Assert.False(raiseRes.Success);
        Assert.Contains("Action failed", raiseRes.Message, StringComparison.OrdinalIgnoreCase);
        Assert.Equal(apBefore, kael.Ap);
        Assert.Equal(editsBefore, game.TerrainEditsCount);
        Assert.Equal(solidTrisBefore, game.World.SolidTerrain.TriangleCount);
        Assert.Equal(0, game.UndoCount);
    }

    [Fact]
    public void LateBooleanFailure_AfterInitialBooleanMutatesState_RestoresVolumesApAndEarthReserve()
    {
        // Case 1: Dig mutates SolidTerrain, EarthReserve, AP, and TerrainEditsCount before post-edit WaterFlood fails
        var digGame = GameState.CreateDefaultMatch();
        var kaelDig = digGame.GetUnit("kael")!;
        kaelDig.Position = new GridCoord(5, 16);
        digGame.SnapAllUnitsToSurface();
        digGame.DrainEvents();

        int digApBefore = kaelDig.Ap;
        double digReserveBefore = digGame.EarthReserve;
        int digEditsBefore = digGame.TerrainEditsCount;
        int digUndoBefore = digGame.UndoCount;
        int digSolidTrisBefore = digGame.World.SolidTerrain.TriangleCount;
        double digSolidVolBefore = digGame.World.ComputeSolidVolume();
        double digWaterVolBefore = TerrainMeshOps.ComputeSignedVolume(digGame.World.WaterMesh);
        double digWaterLevelBefore = digGame.World.WaterLevel;

        bool sawDigOp = false;
        bool sawFloodOp = false;
        ActionResult digFailRes;
        try
        {
            TerrainMeshOps.TestBooleanHook = (_, _, _, _, opName) =>
            {
                if (opName == "Dig")
                    sawDigOp = true;
                if (opName.StartsWith("WaterFlood:", StringComparison.Ordinal))
                {
                    sawFloodOp = true;
                    return new BooleanResult(BooleanResultStatus.BooleanFailed, null, "Injected late flood boolean failure");
                }
                return null;
            };

            // Dig dike cell (7, 15) connecting pond to dry trench -> Dig succeeds, then WaterFlood runs and fails
            digFailRes = TerrainActions.Dig(digGame, "kael", new GridCoord(7, 15));
        }
        finally
        {
            TerrainMeshOps.TestBooleanHook = null;
        }

        Assert.True(sawDigOp, "Expected primary Dig boolean to run and mutate terrain before flood failure.");
        Assert.True(sawFloodOp, "Expected WaterFlood boolean to trigger after breaching the dike.");
        Assert.False(digFailRes.Success);
        Assert.Contains("Action failed", digFailRes.Message, StringComparison.OrdinalIgnoreCase);
        Assert.Contains(digGame.DrainEvents().OfType<FloatingTextEvent>(), e => e.Text == "ACTION FAILED" && e.ColorTag == "red");

        Assert.Equal(digApBefore, digGame.GetUnit("kael")!.Ap);
        Assert.Equal(digReserveBefore, digGame.EarthReserve, 6);
        Assert.Equal(digEditsBefore, digGame.TerrainEditsCount);
        Assert.Equal(digUndoBefore, digGame.UndoCount);
        Assert.Equal(digSolidTrisBefore, digGame.World.SolidTerrain.TriangleCount);
        Assert.InRange(digGame.World.ComputeSolidVolume(), digSolidVolBefore - 1e-6, digSolidVolBefore + 1e-6);
        Assert.InRange(TerrainMeshOps.ComputeSignedVolume(digGame.World.WaterMesh), digWaterVolBefore - 1e-6, digWaterVolBefore + 1e-6);
        Assert.Equal(digWaterLevelBefore, digGame.World.WaterLevel, 6);

        // Case 2: Raise ramp inside pond overlaps WaterMesh: consumes EarthReserve and unions RaiseRamp into SolidTerrain before Raise:DisplaceWater fails
        var raiseGame = GameState.CreateDefaultMatch();
        raiseGame.EarthReserve = 4.0;
        var kaelRaise = raiseGame.GetUnit("kael")!;
        kaelRaise.Position = new GridCoord(6, 15);
        raiseGame.SnapAllUnitsToSurface();
        raiseGame.DrainEvents();

        int raiseApBefore = kaelRaise.Ap;
        double raiseReserveBefore = raiseGame.EarthReserve;
        int raiseEditsBefore = raiseGame.TerrainEditsCount;
        int raiseUndoBefore = raiseGame.UndoCount;
        int raiseSolidTrisBefore = raiseGame.World.SolidTerrain.TriangleCount;
        double raiseSolidVolBefore = raiseGame.World.ComputeSolidVolume();
        double raiseWaterVolBefore = TerrainMeshOps.ComputeSignedVolume(raiseGame.World.WaterMesh);

        bool sawRaiseRampOp = false;
        bool sawDisplaceWaterOp = false;
        ActionResult raiseFailRes;
        try
        {
            TerrainMeshOps.TestBooleanHook = (_, _, _, _, opName) =>
            {
                if (opName == "RaiseRamp")
                    sawRaiseRampOp = true;
                if (opName == "Raise:DisplaceWater")
                {
                    sawDisplaceWaterOp = true;
                    return new BooleanResult(BooleanResultStatus.BooleanFailed, null, "Injected Raise:DisplaceWater failure");
                }
                return null;
            };

            raiseFailRes = TerrainActions.Raise(raiseGame, "kael", new GridCoord(8, 15), isRamp: true, RampFacing.PosX);
        }
        finally
        {
            TerrainMeshOps.TestBooleanHook = null;
        }

        Assert.True(sawRaiseRampOp, "Expected RaiseRamp union to succeed and mutate SolidTerrain before water displacement.");
        Assert.True(sawDisplaceWaterOp, "Expected Raise:DisplaceWater to execute and fail.");
        Assert.False(raiseFailRes.Success);
        Assert.Contains("Action failed", raiseFailRes.Message, StringComparison.OrdinalIgnoreCase);

        Assert.Equal(raiseApBefore, raiseGame.GetUnit("kael")!.Ap);
        Assert.Equal(raiseReserveBefore, raiseGame.EarthReserve, 6);
        Assert.Equal(raiseEditsBefore, raiseGame.TerrainEditsCount);
        Assert.Equal(raiseUndoBefore, raiseGame.UndoCount);
        Assert.Equal(raiseSolidTrisBefore, raiseGame.World.SolidTerrain.TriangleCount);
        Assert.InRange(raiseGame.World.ComputeSolidVolume(), raiseSolidVolBefore - 1e-6, raiseSolidVolBefore + 1e-6);
        Assert.InRange(TerrainMeshOps.ComputeSignedVolume(raiseGame.World.WaterMesh), raiseWaterVolBefore - 1e-6, raiseWaterVolBefore + 1e-6);
    }

    [Fact]
    public void HighGroundAndLowGround_ModifyAttackDamageAndEffectiveRange()
    {
        var world = new TerrainWorld();
        DMesh3 bed = TerrainMeshOps.CreateBox(0, -1, 0, 30, 0, 30);
        DMesh3 plat = TerrainMeshOps.CreateBox(4, 0, 12, 8, 2.2, 16);
        world.BedrockClipMesh = bed;
        world.SetSolidTerrain(TerrainMeshOps.UnionMultiMaterialExactChain(
            new[] { (bed, MaterialKind.Bedrock), (plat, MaterialKind.Earth) },
            "Test:HighGroundTerrain",
            world.Log));
        world.RebuildAllTrees();

        var state = new GameState(world, ArenaPreset.TimberGorge, MissionObjective.EliminateOrExtract, seed: 77);
        var highShooter = new Unit("kael", "Kael", Team.Player, new GridCoord(6, 14), 12, 6, 2, UnitArchetype.Vanguard);
        var flatTarget = new Unit("crag1", "Crag-1", Team.Enemy, new GridCoord(15, 14), 10, 4, 1, UnitArchetype.Sentinel);
        var lowShootersTarget = new Unit("crag2", "Crag-2", Team.Enemy, new GridCoord(13, 14), 10, 4, 1, UnitArchetype.Sentinel);
        state.Units.Add(highShooter);
        state.Units.Add(flatTarget);
        state.Units.Add(lowShootersTarget);
        state.SnapAllUnitsToSurface();

        // High ground -> flat at 9.0m (beyond base 8.0m, inside 8.0 + 2.0 = 10.0m)
        Assert.Equal(GameState.AttackRange + LineOfSight.HighGroundRangeBonus, state.GetEffectiveAttackRange(highShooter, flatTarget), 6);
        int highDmg = state.ComputeExpectedAttackDamage(highShooter, flatTarget, out var highLos);
        Assert.True(highLos.HasHighGround);
        Assert.Equal(GameState.BaseAttackDamage + LineOfSight.HighGroundDamageBonus, highDmg);
        Assert.True(state.Attack("kael", "crag1").Success, "High-ground 9.0m shot should succeed with +2m range bonus");
        Assert.Equal(5, flatTarget.Hp);

        // Low ground -> uphill at 7.0m (within base 8.0m, outside 8.0 - 1.5 = 6.5m)
        Assert.Equal(GameState.AttackRange + LineOfSight.LowGroundRangePenalty, state.GetEffectiveAttackRange(lowShootersTarget, highShooter), 6);
        int lowDmg = state.ComputeExpectedAttackDamage(lowShootersTarget, highShooter, out var lowLos);
        Assert.True(lowLos.HasLowGround);
        Assert.Equal(GameState.EnemyBaseAttackDamage + LineOfSight.LowGroundDamagePenalty, lowDmg);
        var uphillFar = state.Attack("crag2", "kael");
        Assert.False(uphillFar.Success, "Uphill 7.0m shot should fail due to -1.5m low-ground penalty");

        // Close uphill at 5.0m succeeds but deals -1 low-ground damage penalty
        lowShootersTarget.Position = new GridCoord(11, 14);
        state.SnapAllUnitsToSurface();
        Assert.True(state.Attack("crag2", "kael").Success);
        Assert.Equal(12 - lowDmg, highShooter.Hp);
    }

    [Fact]
    public void HeroLoadouts_ProvideFourToFiveCombatVerbs_AndExcludeUtilities()
    {
        var squadArchetypes = new[]
        {
            UnitArchetype.Vanguard,
            UnitArchetype.Sapper,
            UnitArchetype.Ranger,
            UnitArchetype.Geomancer
        };

        var covered = new HashSet<CombatVerb>();
        foreach (var arch in squadArchetypes)
        {
            var loadout = HeroLoadouts.GetLoadout(arch);
            Assert.InRange(loadout.Count, 4, 5);
            Assert.Equal(loadout.Count, loadout.Distinct().Count());
            Assert.Equal(CombatVerb.Move, loadout[0]);
            Assert.Equal(CombatVerb.HeroSpecial, loadout[^1]);
            foreach (var v in loadout)
                covered.Add(v);
        }

        // Core asymmetrical roles are split cleanly across the squad
        Assert.Contains(CombatVerb.Dig, covered);
        Assert.Contains(CombatVerb.Blast, covered);
        Assert.Contains(CombatVerb.Push, covered);
        Assert.Contains(CombatVerb.Cut, covered);
        Assert.Contains(CombatVerb.Ignite, covered);
        Assert.Contains(CombatVerb.Shock, covered);
        Assert.Contains(CombatVerb.Attack, covered);
        Assert.Contains(CombatVerb.Freeze, covered);
        Assert.Contains(CombatVerb.TectonicSurge, covered);
        Assert.False(HeroLoadouts.HasVerb(new Unit("kael", "Kael", Team.Player, new GridCoord(1, 1), 10, 6, 2, UnitArchetype.Vanguard), CombatVerb.Freeze));
    }

    [Fact]
    public void EnemyAI_ExecutesPush_CutBridge_AndBurnBridge()
    {
        // 1. Enemy AI pushes an adjacent player off bridge into water (bridge is Z=12..13, Y=2.15; water is Z=14)
        var pushGame = GameState.CreateDefaultMatch();
        foreach (var u in pushGame.Units.ToList())
            if (u.Id is not ("kael" or "crag2")) u.Hp = 0;

        var pUnit = pushGame.GetUnit("kael")!;
        var pusher = pushGame.GetUnit("crag2")!;
        pusher.Position = new GridCoord(12, 12); // North lane of bridge (Y=2.15)
        pUnit.Position = new GridCoord(12, 13);  // South lane of bridge (Y=2.15) -> pushing +Z knocks to (12, 14) water!
        pushGame.SnapAllUnitsToSurface();
        EnemyAI.PlanIntents(pushGame);

        Assert.Contains(pushGame.PendingEnemyIntents, i => i.EnemyId == "crag2" && i.Kind == IntentKind.Push);
        var posBeforePush = pUnit.Position;
        pushGame.EndPlayerTurn(EnemyAI.ExecuteEnemyTurn);
        Assert.NotEqual(posBeforePush, pUnit.Position);

        // 2. EnemySapper cuts a wooden bridge holding a hero
        var cutGame = GameState.CreateDefaultMatch();
        foreach (var u in cutGame.Units.ToList())
            if (u.Id is not ("mira" or "crag3")) u.Hp = 0;

        var bridgeHero = cutGame.GetUnit("mira")!;
        var sapper = cutGame.GetUnit("crag3")!;
        bridgeHero.Position = new GridCoord(11, 13);
        sapper.Position = new GridCoord(9, 16);
        cutGame.SnapAllUnitsToSurface();
        EnemyAI.PlanIntents(cutGame);

        Assert.Contains(cutGame.PendingEnemyIntents, i => i.EnemyId == "crag3" && i.Kind == IntentKind.CutBridge);
        int woodTrisBeforeCut = cutGame.World.CountMaterialTriangles(MaterialKind.Wood);
        double solidVolBeforeCut = cutGame.World.ComputeSolidVolume();
        cutGame.EndPlayerTurn(EnemyAI.ExecuteEnemyTurn);
        Assert.True(cutGame.World.ComputeSolidVolume() < solidVolBeforeCut - 0.05 ||
                    cutGame.World.CountMaterialTriangles(MaterialKind.Wood) != woodTrisBeforeCut);

        // 3. Pyromancer burns a wooden bridge cell near a hero
        var burnGame = GameState.CreateDefaultMatch();
        foreach (var u in burnGame.Units.ToList())
            if (u.Id is not ("mira" or "crag4")) u.Hp = 0;

        var pyroHero = burnGame.GetUnit("mira")!;
        var pyro = burnGame.GetUnit("crag4")!;
        pyroHero.Position = new GridCoord(10, 13);
        pyro.Position = new GridCoord(14, 15);
        burnGame.SnapAllUnitsToSurface();
        EnemyAI.PlanIntents(burnGame);

        Assert.Contains(burnGame.PendingEnemyIntents, i => i.EnemyId == "crag4" && i.Kind == IntentKind.Ignite);
        burnGame.EndPlayerTurn(EnemyAI.ExecuteEnemyTurn);
        Assert.Contains("Fire", string.Join("\n", burnGame.CombatLog), StringComparison.OrdinalIgnoreCase);
    }

    [Fact]
    public void EnvironmentalKills_RefundApOnPushLethalAndWaterShock()
    {
        // 1. Push off 2.5m Sunken Spire ledge (-2.7m drop -> 5 fall dmg) -> +2 AP refund
        var game = GameState.CreateMatch(ArenaPreset.SunkenSpire, seed: 42);
        var kael = game.GetUnit("kael")!;
        var crag1 = game.GetUnit("crag1")!;
        kael.Position = new GridCoord(14, 14);
        crag1.Position = new GridCoord(14, 13); // North rim of Y=2.5m spire -> pushed -Z to (14,12) Y=-0.20 (5 fall dmg)
        crag1.Hp = 4;
        game.SnapAllUnitsToSurface();

        int apBefore = kael.Ap;
        var res = TerrainActions.Push(game, "kael", crag1.Position);
        Assert.True(res.Success, res.Message);
        Assert.False(crag1.IsAlive);
        Assert.Equal(apBefore - TerrainActions.PushApCost + GameState.EnvironmentalKillApRefund, kael.Ap);

        // 2. Water-conducted Shock kill -> +2 AP refund
        var shockGame = GameState.CreateDefaultMatch();
        var mira = shockGame.GetUnit("mira")!;
        var victim = shockGame.GetUnit("crag1")!;
        mira.Position = new GridCoord(7, 11);
        victim.Position = new GridCoord(13, 11);
        victim.Hp = 3;
        shockGame.SnapAllUnitsToSurface();

        int shockApBefore = mira.Ap;
        var shockRes = ElementalSimulation.Shock(shockGame, "mira", new GridCoord(10, 11));
        Assert.True(shockRes.Success, shockRes.Message);
        Assert.False(victim.IsAlive);
        Assert.Equal(shockApBefore - ElementalSimulation.ShockApCost + GameState.EnvironmentalKillApRefund, mira.Ap);
    }

    [Fact]
    public void RulePassSequence_WithHighGroundEnvKillsAndEnemyTerrainAI_HasBitIdenticalReplay()
    {
        var runReplays = new List<List<string>>();
        var finalSaves = new List<string>();

        for (int run = 0; run < 2; run++)
        {
            var game = GameState.CreateMatch(ArenaPreset.SunkenSpire, seed: 303);
            game.RecordReplayFrames = true;

            var kael = game.GetUnit("kael")!;
            var mira = game.GetUnit("mira")!;
            var crag1 = game.GetUnit("crag1")!;
            kael.Position = new GridCoord(14, 14);
            crag1.Position = new GridCoord(14, 13);
            crag1.Hp = 4;
            mira.Position = new GridCoord(4, 15);
            game.SnapAllUnitsToSurface();

            // Environmental push kill (+2 AP refund), high-ground terrain & AI turn
            Assert.True(TerrainActions.Push(game, "kael", crag1.Position).Success);
            Assert.True(TerrainActions.Dig(game, "kael", new GridCoord(13, 12)).Success);
            game.EndPlayerTurn(EnemyAI.ExecuteEnemyTurn);

            runReplays.Add(new List<string>(game.ReplayFramesJson));
            finalSaves.Add(SaveLoadSystem.SerializeToJson(game));
        }

        Assert.Equal(runReplays[0].Count, runReplays[1].Count);
        Assert.True(runReplays[0].Count >= 3);
        for (int i = 0; i < runReplays[0].Count; i++)
            Assert.Equal(runReplays[0][i], runReplays[1][i]);

        Assert.Equal(finalSaves[0], finalSaves[1]);
    }

    [Fact]
    public void SolidTerrain_UsesPreserveTriangleGroupsAndGroupOffsets_AcrossMultiMaterialBooleans()
    {
        var tg = GameState.CreateMatch(ArenaPreset.TimberGorge, seed: 42);
        Assert.True(tg.World.SolidTerrain.HasTriangleGroups);
        Assert.True(tg.World.CountMaterialTriangles(MaterialKind.Bedrock) > 0);
        Assert.True(tg.World.CountMaterialTriangles(MaterialKind.Earth) > 0);
        Assert.True(tg.World.CountMaterialTriangles(MaterialKind.Stone) > 0);
        Assert.True(tg.World.CountMaterialTriangles(MaterialKind.Wood) > 0);

        var kael = tg.GetUnit("kael")!;
        kael.Ap = 12;
        kael.BlastCharges = 2;
        Assert.True(TerrainActions.Dig(tg, "kael", new GridCoord(5, 18)).Success);
        Assert.True(TerrainActions.Raise(tg, "kael", new GridCoord(6, 18), isRamp: false, RampFacing.PosX).Success);
        kael.Position = new GridCoord(15, 17);
        tg.SnapAllUnitsToSurface();
        Assert.True(TerrainActions.Blast(tg, "kael", new GridCoord(17, 17)).Success);

        string cleanReason = MeshRobustRepair.NotCleanReason(tg.World.SolidTerrain, checkSelfIntersections: true);
        Assert.True(string.IsNullOrEmpty(cleanReason), $"SolidTerrain unclean after multi-material edits: {cleanReason}");
        Assert.True(tg.World.TryGetTopSolidSurface(13.5, 19.5, out var bedrockHit) && bedrockHit.Material == MaterialKind.Bedrock);
        Assert.True(tg.World.TryGetTopSolidSurface(6.5, 18.5, out var raisedHit) && raisedHit.Material == MaterialKind.Earth);
        Assert.True(tg.World.TryGetTopSolidSurface(17.5, 6.5, out var stoneHit) && stoneHit.Material == MaterialKind.Stone);
        Assert.True(tg.World.TryGetTopSolidSurface(12.0, 13.0, out var woodHit) && woodHit.Material == MaterialKind.Wood);

        // Verify FrozenCauseway also preserves Ice group inside unified SolidTerrain
        var fc = GameState.CreateMatch(ArenaPreset.FrozenCauseway, seed: 77);
        Assert.True(fc.World.CountMaterialTriangles(MaterialKind.Ice) > 0);
        Assert.True(fc.World.TryGetTopSolidSurface(14.5, 8.5, out var iceHit) && iceHit.Material == MaterialKind.Ice);
        Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(fc.World.SolidTerrain, checkSelfIntersections: true)));
    }

    [Fact]
    public void FlushJointAssemblies_UseExactMeshUnion_AndStayCleanWithoutSelfIntersections()
    {
        var citadel = GameState.CreateMatch(ArenaPreset.IronAqueductCitadel, seed: 123);
        string citadelClean = MeshRobustRepair.NotCleanReason(citadel.World.SolidTerrain, checkSelfIntersections: true);
        Assert.True(string.IsNullOrEmpty(citadelClean), $"Citadel SolidTerrain unclean: {citadelClean}");
        string citadelWaterClean = MeshRobustRepair.NotCleanReason(citadel.World.WaterMesh, checkSelfIntersections: true);
        Assert.True(string.IsNullOrEmpty(citadelWaterClean), $"Citadel WaterMesh unclean: {citadelWaterClean}");

        // Flush joints along X=16, X=34, X=45 should have no hairline void
        Assert.True(citadel.World.TryGetTopSolidSurface(16.0, 25.0, out var seam16));
        Assert.InRange(seam16.Y, -1.6, 0.05);
        Assert.True(citadel.World.TryGetTopSolidSurface(34.0, 28.5, out var seam34));
        Assert.InRange(seam34.Y, -0.2, 0.35);
        Assert.True(citadel.World.TryGetTopSolidSurface(45.0, 25.0, out var seam45));
        Assert.InRange(seam45.Y, 3.9, 4.1);

        // Sluice gate Wood meets Aqueduct Stone flush at X=24.4..25.6, Z=19.4..20.0 with unified connectivity
        Assert.True(citadel.World.TryGetTopSolidSurface(25.0, 19.7, out var sluiceHit) && sluiceHit.Material == MaterialKind.Wood);

        var skirmish48 = GameState.CreateSkirmish(new SkirmishConfig(Seed: 55, MapSize: 48, IncludeAqueduct: true));
        string skClean = MeshRobustRepair.NotCleanReason(skirmish48.World.SolidTerrain, checkSelfIntersections: true);
        Assert.True(string.IsNullOrEmpty(skClean), $"Skirmish 48x48 SolidTerrain unclean: {skClean}");
    }
}
