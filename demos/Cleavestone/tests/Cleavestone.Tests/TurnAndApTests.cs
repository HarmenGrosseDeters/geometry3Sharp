using System.Linq;
using Cleavestone.Core.Rules;
using Xunit;

namespace Cleavestone.Tests;

public class TurnAndApTests
{
    [Fact]
    public void MoveUnit_DeductsAp_AndRespectsStepHeightAndDeepWater()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        int initialAp = kael.Ap;

        var reachable = game.ComputeReachableCells(kael);
        Assert.Contains(new GridCoord(5, 18), reachable.Keys);

        // Deep pond water at (10, 11) must not be reachable
        Assert.DoesNotContain(new GridCoord(10, 11), reachable.Keys);

        var moveRes = game.MoveUnit("kael", new GridCoord(5, 18));
        Assert.True(moveRes.Success);
        Assert.Equal(initialAp - 2, kael.Ap);
        Assert.Equal(new GridCoord(5, 18), kael.Position);
    }

    [Fact]
    public void EndPlayerTurn_RestoresAp_AndAdvancesTurn()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        game.MoveUnit("kael", new GridCoord(5, 18));
        Assert.True(kael.Ap < kael.MaxAp);

        game.EndPlayerTurn();
        Assert.Equal(2, game.TurnNumber);
        Assert.Equal(TurnPhase.PlayerTurn, game.Phase);
        Assert.Equal(kael.MaxAp, kael.Ap);
    }

    [Fact]
    public void Attack_InRangeWithLos_DealsDamageAndCostsAp()
    {
        var game = GameState.CreateDefaultMatch();
        var mira = game.GetUnit("mira")!;
        // Place Mira on upper bridge end (16, 13) looking at Crag-2 (19, 13)
        mira.Position = new GridCoord(16, 13);
        game.SnapAllUnitsToSurface();

        var crag2 = game.GetUnit("crag2")!;
        int hpBefore = crag2.Hp;

        var res = game.Attack("mira", "crag2");
        Assert.True(res.Success, res.Message);
        Assert.True(crag2.Hp < hpBefore);
        Assert.Equal(mira.MaxAp - GameState.AttackApCost, mira.Ap);
    }

    [Fact]
    public void PlayerReachingExitZone_TriggersVictory()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(25, 3);
        game.SnapAllUnitsToSurface();

        var res = game.MoveUnit("kael", new GridCoord(26, 3));
        Assert.True(res.Success);
        Assert.Equal(TurnPhase.Victory, game.Phase);
        Assert.Contains("Exit Zone", game.VictoryReason);
    }
}
