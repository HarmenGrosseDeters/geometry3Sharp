using System;
using System.Linq;
using Cleavestone.Core.Geometry;
using Cleavestone.Core.Rules;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace Cleavestone.Tests;

public class Phase6UvAtlasAndDeformationTests
{
    private readonly ITestOutputHelper _output;

    public Phase6UvAtlasAndDeformationTests(ITestOutputHelper output)
    {
        _output = output;
    }

    [Fact]
    public void UvAtlasGenerator_OnBooleanCarvedTerrainAndBeacon_ProducesOverlapFreePackedCharts()
    {
        GameState game = GameState.CreateMatch(ArenaPreset.FloodedQuarry, seed: 202);
        var kael = game.GetUnit("kael")!;
        kael.Position = new GridCoord(13, 9);
        kael.Ap = 10;
        game.SnapAllUnitsToSurface();
        Assert.True(TerrainActions.Blast(game, "kael", new GridCoord(15, 9)).Success);

        DMesh3 carvedStone = game.World.ExtractMaterialMesh(MaterialKind.Stone);
        UvAtlasBundle stoneAtlas = MeshDeformationOps.BuildUvAtlas(carvedStone, MaterialKind.Stone, "Test:UVAtlasStone", game.World.Log);

        _output.WriteLine($"Carved Stone UVAtlas: status={stoneAtlas.Status}, charts={stoneAtlas.ChartCount}, coverage={stoneAtlas.Coverage:P1}, overlaps={stoneAtlas.OverlappingPairs}, maxConf={stoneAtlas.MaxConformalDistortion:F3}");
        Assert.True(stoneAtlas.Status is UVAtlasStatus.Success or UVAtlasStatus.DistortionLimitExceeded, $"Unexpected UVAtlas status: {stoneAtlas.Status}");
        Assert.True(stoneAtlas.IsInjective, $"Expected injective UVs with 0 overlaps, got {stoneAtlas.OverlappingPairs} pairs");
        Assert.Equal(0, stoneAtlas.OverlappingPairs);
        Assert.True(stoneAtlas.ChartCount >= 2);
        Assert.True(stoneAtlas.Coverage > 0.10);
        Assert.Equal(carvedStone.TriangleCount, stoneAtlas.AtlasMesh.TriangleCount);

        foreach (int vid in stoneAtlas.AtlasMesh.VertexIndices())
        {
            Vector2d uv = stoneAtlas.Uvs[vid];
            Assert.InRange(uv.x, -1e-6, 1.0 + 1e-6);
            Assert.InRange(uv.y, -1e-6, 1.0 + 1e-6);
        }

        var logRec = game.World.Log.LastRecord!;
        Assert.Equal("Success", logRec.Status);
        Assert.True(logRec.RoundingClean);
        Assert.Equal(carvedStone.TriangleCount, logRec.OutputTris);
    }

    [Fact]
    public void ArapBridgeSag_DeformsSubdividedBridgeSmoothly_PreservesClosedManifoldAndPinsEnds()
    {
        var log = new GeometryLog();
        DMesh3 bridge = MeshDeformationOps.CreateSubdividedBox(8.0, 0.0, 12.0, 16.0, 0.30, 14.0, edgeVertices: 8);
        double minYBefore = bridge.CachedBounds.Min.y;

        DMesh3 sagged = MeshDeformationOps.DeformBridgeSagArap(bridge, sagMeters: 0.36, log);
        string clean = MeshRobustRepair.NotCleanReason(sagged, checkSelfIntersections: true);
        Assert.True(string.IsNullOrEmpty(clean), $"ARAP sagged bridge unclean: {clean}");
        Assert.True(TerrainMeshOps.ComputeSignedVolume(sagged) > 0.0);

        double centerYDelta = double.MaxValue;
        double maxEndDrift = 0.0;
        foreach (int vid in sagged.VertexIndices())
        {
            Vector3d orig = bridge.GetVertex(vid);
            Vector3d def = sagged.GetVertex(vid);
            double t = (orig.x - 8.0) / 8.0;
            if (t <= 0.14 || t >= 0.86)
                maxEndDrift = Math.Max(maxEndDrift, orig.Distance(def));
            if (Math.Abs(orig.x - 12.0) < 0.6)
                centerYDelta = Math.Min(centerYDelta, def.y - orig.y);
        }

        Assert.True(maxEndDrift < 1e-5, $"Bridge ends should stay pinned, drifted {maxEndDrift}");
        Assert.True(centerYDelta <= -0.25, $"Bridge midspan should sag <= -0.25m, got {centerYDelta:F3}m");
        Assert.True(sagged.CachedBounds.Min.y < minYBefore - 0.20);
        _output.WriteLine($"ARAP Bridge Sag: {log.LastRecord!.ElapsedMs:F2} ms ({sagged.TriangleCount} tris), centerDrop={centerYDelta:F3}m");
    }

    [Fact]
    public void ArapPillarLeanAndColossusRecoil_DeformCleanlyWithTwistAndRemainManifold()
    {
        var log = new GeometryLog();
        DMesh3 torso = MeshDeformationOps.CreateSubdividedBox(-0.48, 0.72, -0.36, 0.48, 1.78, 0.36, edgeVertices: 7);
        DMesh3 recoiled = MeshDeformationOps.DeformPillarLeanArap(torso, new Vector3d(0.0, -0.18, 0.34), twistRadians: 0.24, log, MaterialKind.Stone);

        string clean = MeshRobustRepair.NotCleanReason(recoiled, checkSelfIntersections: true);
        Assert.True(string.IsNullOrEmpty(clean), $"ARAP Colossus recoil unclean: {clean}");
        Assert.True(TerrainMeshOps.ComputeSignedVolume(recoiled) > 0.5);
        Assert.Equal("Success", log.LastRecord!.Status);
        Assert.True(log.LastRecord.RoundingClean);
        Assert.Equal(torso.TriangleCount, log.LastRecord.OutputTris);

        // Verify base stays pinned while top shoulders recoil forward (+Z) and drop (-Y)
        double maxTopZ = double.MinValue;
        double baseDrift = 0.0;
        foreach (int vid in recoiled.VertexIndices())
        {
            Vector3d orig = torso.GetVertex(vid);
            Vector3d def = recoiled.GetVertex(vid);
            if (orig.y <= 0.85)
                baseDrift = Math.Max(baseDrift, orig.Distance(def));
            if (orig.y >= 1.65)
                maxTopZ = Math.Max(maxTopZ, def.z);
        }
        Assert.True(baseDrift < 1e-5);
        Assert.True(maxTopZ > torso.CachedBounds.Max.z + 0.20);
        _output.WriteLine($"ARAP Colossus Recoil: {log.LastRecord!.ElapsedMs:F2} ms ({recoiled.TriangleCount} tris)");
    }

    [Fact]
    public void BiharmonicTectonicMound_UpliftsSmoothWalkableHill_PinsPerimeterAndStaysClean()
    {
        var log = new GeometryLog();
        DMesh3 patch = MeshDeformationOps.CreateSubdividedBox(5.0, -0.5, 5.0, 8.0, 0.0, 8.0, edgeVertices: 7);
        DMesh3 hill = MeshDeformationOps.DeformTectonicMoundBiharmonic(patch, new Vector3d(6.5, 0.0, 6.5), radius: 1.5, upliftMeters: 1.65, log);

        string clean = MeshRobustRepair.NotCleanReason(hill, checkSelfIntersections: true);
        Assert.True(string.IsNullOrEmpty(clean), $"Biharmonic mound unclean: {clean}");
        Assert.True(hill.CachedBounds.Max.y >= 1.45, $"Expected uplifted peak >= 1.45m, got {hill.CachedBounds.Max.y:F3}m");

        // Perimeter edges must remain flat at rest so boolean union into Earth stays clean
        double maxPerimDrift = 0.0;
        int intermediateCount = 0;
        foreach (int vid in hill.VertexIndices())
        {
            Vector3d o = patch.GetVertex(vid);
            Vector3d d = hill.GetVertex(vid);
            bool perim = Math.Abs(o.x - 5.0) < 0.02 || Math.Abs(o.x - 8.0) < 0.02 ||
                         Math.Abs(o.z - 5.0) < 0.02 || Math.Abs(o.z - 8.0) < 0.02;
            if (perim)
                maxPerimDrift = Math.Max(maxPerimDrift, o.Distance(d));
            else if (d.y > 0.15 && d.y < 1.35)
                intermediateCount++;
        }

        Assert.True(maxPerimDrift < 1e-5, $"Perimeter drifted {maxPerimDrift}");
        Assert.True(intermediateCount >= 4, "Biharmonic solve should produce smooth intermediate shoulder vertices");
        Assert.Equal("Success", log.LastRecord!.Status);
        Assert.True(log.LastRecord.RoundingClean);
        Assert.Equal(patch.TriangleCount, log.LastRecord.OutputTris);
        _output.WriteLine($"Biharmonic Tectonic Mound: {log.LastRecord!.ElapsedMs:F2} ms ({hill.TriangleCount} tris), peakY={hill.CachedBounds.Max.y:F2}m");
    }

    [Fact]
    public void TectonicSurgeAction_CreatesWalkableBiharmonicHill_StaggersColossusAndUndoRestores()
    {
        // Test Sunken Spire Colossus stagger + smooth mound + Undo volume preservation
        GameState spire = GameState.CreateMatch(ArenaPreset.SunkenSpire, seed: 404);
        var kael = spire.GetUnit("kael")!;
        kael.Position = new GridCoord(11, 15);
        kael.Ap = 10;
        spire.SnapAllUnitsToSurface();

        var colossus = spire.GetUnit("colossus")!;
        int colHpBefore = colossus.Hp;
        double solidVolBefore = spire.World.ComputeSolidVolume();

        // Cast Tectonic Surge at (13, 15) — within 2.1m of Colossus at (15, 15)
        ActionResult res = TerrainActions.TectonicSurge(spire, "kael", new GridCoord(13, 15));
        Assert.True(res.Success, res.Message);
        Assert.Equal(colHpBefore - 2, colossus.Hp);
        Assert.True(colossus.IsStaggered, "Tectonic Surge adjacent to Colossus should stagger it");

        double solidVolAfter = spire.World.ComputeSolidVolume();
        Assert.True(solidVolAfter > solidVolBefore + 1.0);

        string clean = MeshRobustRepair.NotCleanReason(spire.World.SolidTerrain, checkSelfIntersections: true);
        Assert.True(string.IsNullOrEmpty(clean), $"SolidTerrain unclean after TectonicSurge: {clean}");

        Assert.True(spire.World.TryGetTopSolidSurface(13.5, 15.5, out var moundHit));
        Assert.Equal(MaterialKind.Earth, moundHit.Material);
        Assert.True(moundHit.Y > 0.8);

        Assert.True(spire.Undo());
        Assert.Equal(colHpBefore, spire.GetUnit("colossus")!.Hp);
        Assert.False(spire.GetUnit("colossus")!.IsStaggered);
        Assert.Equal(solidVolBefore, spire.World.ComputeSolidVolume(), 5);
    }

    [Fact]
    public void UvAtlasOnArapDeformedMesh_TransfersAndPacksCleanlyWithoutOverlaps()
    {
        var log = new GeometryLog();
        DMesh3 rest = MeshDeformationOps.CreateSubdividedBox(-0.48, 0.72, -0.36, 0.48, 1.78, 0.36, edgeVertices: 7);
        UvAtlasBundle restAtlas = MeshDeformationOps.BuildUvAtlas(rest, MaterialKind.Stone, "Test:ColossusRestAtlas", log);
        Assert.True(restAtlas.IsInjective);

        DMesh3 bent = MeshDeformationOps.DeformPillarLeanArap(rest, new Vector3d(0.0, -0.18, 0.34), twistRadians: 0.24, log, MaterialKind.Stone);
        DMesh3 transferred = MeshDeformationOps.ApplyPositionsToAtlas(bent, restAtlas);
        Assert.Equal(restAtlas.AtlasMesh.TriangleCount, transferred.TriangleCount);
        Assert.True(transferred.EdgeIndices().Any(eid => transferred.IsBoundaryEdge(eid)), "Atlas mesh should expose UV seam boundary edges");

        // Fresh UV unwrap directly on the ARAP-bent mesh also succeeds with zero overlaps
        UvAtlasBundle bentAtlas = MeshDeformationOps.BuildUvAtlas(bent, MaterialKind.Stone, "Test:ColossusBentAtlas", log);
        Assert.True(bentAtlas.Status is UVAtlasStatus.Success or UVAtlasStatus.DistortionLimitExceeded);
        Assert.True(bentAtlas.IsInjective, $"UV overlap on bent ARAP mesh: {bentAtlas.OverlappingPairs}");
        Assert.Equal(0, bentAtlas.OverlappingPairs);
        _output.WriteLine($"ARAP Bent UVAtlas: {log.LastRecord!.ElapsedMs:F2} ms, charts={bentAtlas.ChartCount}, coverage={bentAtlas.Coverage:P1}");
    }
}
