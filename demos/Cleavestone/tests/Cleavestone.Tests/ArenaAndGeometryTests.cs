using System;
using Cleavestone.Core.Geometry;
using g3;
using gs;
using Xunit;

namespace Cleavestone.Tests;

public class ArenaAndGeometryTests
{
    [Fact]
    public void BuildArena_AllMaterialMeshes_AreClosedCleanAndFinite()
    {
        TerrainWorld world = ProceduralArenaBuilder.BuildArena();

        foreach (MaterialKind kind in new[]
                 {
                     MaterialKind.Bedrock,
                     MaterialKind.Earth,
                     MaterialKind.Stone,
                     MaterialKind.Wood,
                 })
        {
            Assert.True(world.CountMaterialTriangles(kind) > 0, $"{kind} should have triangles in SolidTerrain");
        }

        Assert.True(world.SolidTerrain.TriangleCount > 0);
        Assert.True(world.SolidTerrain.HasTriangleGroups);
        Assert.True(world.SolidTerrain.CheckValidity(eFailMode: FailMode.ReturnOnly), "SolidTerrain failed CheckValidity");
        string solidReason = MeshRobustRepair.NotCleanReason(world.SolidTerrain, checkSelfIntersections: true);
        Assert.True(string.IsNullOrEmpty(solidReason), $"SolidTerrain not clean: {solidReason}");
        Assert.True(world.ComputeSolidVolume() > 0.0, "SolidTerrain should have positive volume");

        DMesh3 water = world.WaterMesh;
        Assert.True(water.TriangleCount > 0, "Water should have triangles");
        Assert.True(water.CheckValidity(eFailMode: FailMode.ReturnOnly), "Water failed CheckValidity");
        string waterReason = MeshRobustRepair.NotCleanReason(water, checkSelfIntersections: true);
        Assert.True(string.IsNullOrEmpty(waterReason), $"Water not clean: {waterReason}");
        Assert.True(TerrainMeshOps.ComputeSignedVolume(water) > 0.0, "Water should have positive volume");
    }

    [Fact]
    public void BuildArena_PondWaterVolume_MatchesExactExcavatedBasin()
    {
        TerrainWorld world = ProceduralArenaBuilder.BuildArena();
        DMesh3 water = world.WaterMesh;

        double volume = TerrainMeshOps.ComputeSignedVolume(water);
        // Pond footprint 8m x 8m (X: 8..16, Z: 9..17), depth from -1.2 to -0.15 = 1.05m -> 67.2 m^3
        Assert.InRange(volume, 67.19, 67.21);
    }

    [Fact]
    public void BuildArena_SurfaceHeights_MatchTerracesBridgeAndPond()
    {
        TerrainWorld world = ProceduralArenaBuilder.BuildArena();

        // Lower terrace
        Assert.True(world.TryGetTopSolidSurface(3.5, 18.5, out var lowerHit));
        Assert.Equal(MaterialKind.Earth, lowerHit.Material);
        Assert.InRange(lowerHit.Y, -0.01, 0.01);

        // Upper terrace
        Assert.True(world.TryGetTopSolidSurface(25.5, 5.5, out var upperHit));
        Assert.Equal(MaterialKind.Earth, upperHit.Material);
        Assert.InRange(upperHit.Y, 1.99, 2.01);

        // Wooden bridge over pond
        Assert.True(world.TryGetTopSolidSurface(12.5, 13.0, out var bridgeHit));
        Assert.Equal(MaterialKind.Wood, bridgeHit.Material);
        Assert.InRange(bridgeHit.Y, 2.14, 2.16);

        // Pond water surface (away from bridge)
        Assert.True(world.TryGetWaterSurface(12.5, 10.5, out double waterY));
        Assert.InRange(waterY, -0.16, -0.14);
        Assert.InRange(world.GetWaterDepthAt(12.5, 10.5), 1.04, 1.06);

        // Dry trench has no water initially
        Assert.False(world.TryGetWaterSurface(5.5, 16.0, out _));
        Assert.True(world.TryGetTopSolidSurface(5.5, 16.0, out var trenchHit));
        Assert.InRange(trenchHit.Y, -1.01, -0.99);
    }

    [Fact]
    public void CreateWedgeRamp_AllFacings_AreCleanPositiveVolume()
    {
        foreach (RampFacing facing in Enum.GetValues<RampFacing>())
        {
            DMesh3 ramp = TerrainMeshOps.CreateWedgeRamp(0, 0, 0, 1, 2, 1, facing);
            string reason = MeshRobustRepair.NotCleanReason(ramp, checkSelfIntersections: true);
            Assert.True(string.IsNullOrEmpty(reason), $"Ramp {facing} not clean: {reason}");
            double vol = TerrainMeshOps.ComputeSignedVolume(ramp);
            Assert.InRange(vol, 0.999, 1.001);
        }
    }
}
