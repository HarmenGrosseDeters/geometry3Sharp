using System;
using System.Linq;
using Cleavestone.Core.Geometry;
using Cleavestone.Core.Rules;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace Cleavestone.Tests;

public class LibraryStressTests
{
    private readonly ITestOutputHelper _output;

    public LibraryStressTests(ITestOutputHelper output)
    {
        _output = output;
    }

    [Fact]
    public void LazyExactMeshChain_MatchesEagerBooleanVolume_AndProducesCleanSolid()
    {
        var log = new GeometryLog();

        DMesh3 lower = TerrainMeshOps.CreateBox(1, -2.0, 1, 17, 0.0, 29);
        DMesh3 upper = TerrainMeshOps.CreateBox(17, -2.0, 1, 29, 2.0, 29);
        DMesh3 ramp = TerrainMeshOps.CreateWedgeRamp(14, 0.0, 21, 17, 2.0, 24, RampFacing.PosX);
        DMesh3 pond = TerrainMeshOps.CreateBox(8, -1.2, 9, 16, 0.5, 17);

        // Eager sequence
        DMesh3 eagerAdd = TerrainMeshOps.UnionMany(new[] { lower, upper, ramp }, MaterialKind.Earth, "EagerAdd", log);
        var eagerFinalRes = TerrainMeshOps.ExecuteExactBoolean(eagerAdd, pond, ExactMeshBoolean.Operations.Difference, MaterialKind.Earth, "EagerDiff", log);
        Assert.True(eagerFinalRes.Success && eagerFinalRes.Mesh != null, eagerFinalRes.ErrorMessage);
        DMesh3 eagerFinal = eagerFinalRes.Mesh!;

        // Lazy single-rounding ExactMesh chain
        ExactMesh lazyExpr = ExactMesh.FromDMesh(lower)
            .Union(ExactMesh.FromDMesh(upper))
            .Union(ExactMesh.FromDMesh(ramp))
            .Difference(ExactMesh.FromDMesh(pond));
        DMesh3 lazyFinal = TerrainMeshOps.EvaluateLazyExactChain(lazyExpr, MaterialKind.Earth, "LazyChain", log);

        double vEager = TerrainMeshOps.ComputeSignedVolume(eagerFinal);
        double vLazy = TerrainMeshOps.ComputeSignedVolume(lazyFinal);
        Assert.InRange(vLazy, vEager - 1e-4, vEager + 1e-4);
        Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(lazyFinal, true)));

        foreach (var r in log.Records)
            _output.WriteLine($"{r.OperationType}: {r.ElapsedMs:F2} ms (Out={r.OutputTris} tris)");
    }

    [Fact]
    public void ExactMeshImprint_OnBlastAndFreeze_ProducesNonEmptyCleanOverlays()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(15, 17);
        game.SnapAllUnitsToSurface();
        kael.Ap = 10;

        Assert.True(TerrainActions.Blast(game, "kael", new GridCoord(17, 17)).Success);
        Assert.True(game.World.ScorchOverlay.TriangleCount > 0, "Blast should imprint scorch triangles onto Earth/Stone");

        var mira = game.GetUnit("mira")!;
        mira.Position = new GridCoord(7, 11);
        game.SnapAllUnitsToSurface();
        Assert.True(ElementalSimulation.Freeze(game, "mira", new GridCoord(9, 10)).Success);
        Assert.True(game.World.FrostOverlay.TriangleCount > 0, "Freeze should imprint frost rim onto nearby shore");

        var imprints = game.World.Log.Records.Where(r => r.OperationType.Contains("Imprint")).ToList();
        Assert.NotEmpty(imprints);
        Assert.All(imprints, r => Assert.Equal("Success", r.Status));
    }

    [Fact]
    public void MeshWallThickness_DetectsThinDikeCellsBetweenPondAndTrench()
    {
        var world = ProceduralArenaBuilder.BuildArena();
        var dikes = TerrainAnalysis.FindThinDikeCells(world);

        Assert.Contains(new GridCoord(7, 15), dikes);
        Assert.Contains(new GridCoord(7, 16), dikes);
    }

    [Fact]
    public void MeshGeodesicDistance_ComputesFinitePathAcrossFloodedPondAndTrench()
    {
        var game = GameState.CreateDefaultMatch();
        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(3, 16);
        game.SnapAllUnitsToSurface();
        kael.Ap = 10;

        Assert.True(TerrainActions.Dig(game, "kael", new GridCoord(7, 15)).Success);
        Assert.True(TerrainActions.Dig(game, "kael", new GridCoord(7, 16)).Success);

        double geoDist = TerrainAnalysis.ComputeWaterGeodesicDistance(
            game.World.WaterMesh,
            new Vector3d(5.0, game.World.WaterLevel, 16.0),
            new Vector3d(14.0, game.World.WaterLevel, 11.0));

        Assert.True(double.IsFinite(geoDist), $"Expected finite geodesic distance across flooded water, got {geoDist}");
        Assert.True(geoDist >= 9.0 && geoDist < 20.0, $"Unexpected geodesic distance: {geoDist}");
    }
}
