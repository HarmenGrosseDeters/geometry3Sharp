using Cleavestone.Core.Geometry;
using Cleavestone.Core.Rules;
using Xunit;

namespace Cleavestone.Tests;

public class LineOfSightAndCoverTests
{
    [Fact]
    public void StoneWall_BlocksLineOfSight_FromLowerTerraceToUpperBehindWall()
    {
        var world = ProceduralArenaBuilder.BuildArena();

        // Lower terrace at (14, 7) vs upper terrace behind stone wall (X:17..18, Y:2..4, Z:4..11) at (19, 8)
        world.TryGetTopSolidSurface(14.5, 7.5, out var lower);
        world.TryGetTopSolidSurface(19.5, 8.5, out var upper);

        var los = LineOfSight.EvaluateCells(world, new GridCoord(14, 7), lower.Y, new GridCoord(19, 8), upper.Y);
        Assert.Equal(CoverLevel.Blocked, los.Cover);
        Assert.False(los.HasLineOfSight);
    }

    [Fact]
    public void WoodenCrate_ProvidesPartialCover_WhenShootingAcrossIt()
    {
        var world = ProceduralArenaBuilder.BuildArena();

        // Crate at (4, 0, 10) -> (4..5, 0..1, 10..11)
        // Shooter on lower terrace at (2, 10), target right behind crate at (5, 10)
        world.TryGetTopSolidSurface(2.5, 10.5, out var a);
        world.TryGetTopSolidSurface(5.5, 10.5, out var b);

        var los = LineOfSight.EvaluateCells(world, new GridCoord(2, 10), a.Y, new GridCoord(5, 10), b.Y);
        Assert.True(los.HasLineOfSight);
        Assert.True(los.Cover is CoverLevel.Half or CoverLevel.Full, $"Expected Half/Full cover behind 1m crate, got {los.Cover}");
    }

    [Fact]
    public void OpenBridge_HasClearLineOfSight_ToUpperTerraceGap()
    {
        var world = ProceduralArenaBuilder.BuildArena();

        // From bridge at (13, 13) to upper terrace gap at (19, 13) (gap between stone walls Z=4..11 and Z=15..20)
        world.TryGetTopSolidSurface(13.5, 13.5, out var a);
        world.TryGetTopSolidSurface(19.5, 13.5, out var b);

        var los = LineOfSight.EvaluateCells(world, new GridCoord(13, 13), a.Y, new GridCoord(19, 13), b.Y);
        Assert.Equal(CoverLevel.None, los.Cover);
        Assert.True(los.HasLineOfSight);
    }
}
