using System;
using System.Collections.Generic;
using Cleavestone.Core.Rules;
using g3;

namespace Cleavestone.Core.Geometry;

public sealed record SurfaceHit(double Y, MaterialKind Material, Vector3d Normal);

public sealed class TerrainWorld
{
    public const int GridWidth = 30;
    public const int GridDepth = 30;
    public const double DefaultWaterLevel = -0.15;

    public int Width { get; set; } = GridWidth;
    public int Depth { get; set; } = GridDepth;
    public double WaterLevel { get; set; } = DefaultWaterLevel;
    public double ConservedWaterVolume { get; set; }
    public double UpperWaterLevel { get; set; } = double.NaN;
    public double UpperWaterVolume { get; set; }
    public bool AqueductBreached { get; set; }
    public List<GridCoord> AqueductTriggerCells { get; } = new();
    public (int MinX, int MaxX, int MinZ, int MaxZ) ExitZone { get; set; } = ProceduralArenaBuilder.DefaultExitZone;
    public GeometryLog Log { get; }

    /// <summary>
    /// Unified multi-material solid terrain mesh with TriangleGroups encoding (int)MaterialKind.
    /// </summary>
    public DMesh3 SolidTerrain { get; private set; } = CreateEmptyGroupedMesh();
    public DMeshAABBTree3 SolidTerrainTree { get; private set; } = new(new DMesh3(), autoBuild: true);

    public DMesh3 WaterMesh { get; private set; } = new();
    public DMeshAABBTree3 WaterTree { get; private set; } = new(new DMesh3(), autoBuild: true);

    /// <summary>
    /// Indestructible Bedrock clip volume used to protect arena perimeter/foundation from player edits.
    /// </summary>
    public DMesh3 BedrockClipMesh { get; set; } = new();

    public HashSet<(int X, int Z)> FireCells { get; } = new();
    public Dictionary<(int X, int Z), int> SteamClouds { get; } = new();
    public HashSet<(int X, int Z)> DrainCells { get; } = new();
    public List<GridCoord> BeaconCells { get; } = new();

    public DMesh3 ScorchOverlay { get; set; } = new();
    public DMesh3 FrostOverlay { get; set; } = new();

    public TerrainWorld(GeometryLog? log = null)
    {
        Log = log ?? new GeometryLog();
    }

    private static DMesh3 CreateEmptyGroupedMesh()
    {
        var m = new DMesh3();
        m.EnableTriangleGroups((int)MaterialKind.Earth);
        return m;
    }

    public void SetSolidTerrain(DMesh3 mesh)
    {
        if (mesh == null || mesh.TriangleCount == 0)
        {
            SolidTerrain = CreateEmptyGroupedMesh();
            SolidTerrainTree = new DMeshAABBTree3(SolidTerrain, autoBuild: true);
            return;
        }

        if (!mesh.HasTriangleGroups)
            mesh.EnableTriangleGroups((int)MaterialKind.Earth);
        SolidTerrain = mesh;
        SolidTerrainTree = new DMeshAABBTree3(SolidTerrain, autoBuild: true);
    }

    public void SetWaterMesh(DMesh3 mesh)
    {
        WaterMesh = mesh ?? new DMesh3();
        WaterTree = new DMeshAABBTree3(WaterMesh, autoBuild: true);
    }

    public void RebuildAllTrees()
    {
        SolidTerrainTree = new DMeshAABBTree3(SolidTerrain, autoBuild: true);
        WaterTree = new DMeshAABBTree3(WaterMesh, autoBuild: true);
    }

    public int CountMaterialTriangles(MaterialKind kind)
    {
        if (kind == MaterialKind.Water)
            return WaterMesh.TriangleCount;

        if (SolidTerrain.TriangleCount == 0)
            return 0;

        int target = (int)kind;
        int count = 0;
        foreach (int tid in SolidTerrain.TriangleIndices())
        {
            if (GetTriangleMaterial(tid) == kind)
                count++;
        }
        return count;
    }

    public DMesh3 ExtractMaterialMesh(MaterialKind kind)
    {
        if (kind == MaterialKind.Water)
            return new DMesh3(WaterMesh);

        if (SolidTerrain.TriangleCount == 0)
            return new DMesh3();

        var tids = new List<int>();
        foreach (int tid in SolidTerrain.TriangleIndices())
        {
            if (GetTriangleMaterial(tid) == kind)
                tids.Add(tid);
        }

        if (tids.Count == 0)
            return new DMesh3();

        var sub = new DSubmesh3(SolidTerrain, tids);
        return sub.SubMesh;
    }

    public double ComputeSolidVolume() => TerrainMeshOps.ComputeSignedVolume(SolidTerrain);

    public MaterialKind GetTriangleMaterial(int tid)
    {
        if (!SolidTerrain.HasTriangleGroups)
            return MaterialKind.Earth;
        int gid = SolidTerrain.GetTriangleGroup(tid);
        return gid is >= 0 and <= (int)MaterialKind.Ice
            ? (MaterialKind)gid
            : MaterialKind.Earth;
    }

    public bool TryGetTopSolidSurface(double x, double z, out SurfaceHit hit, double startY = 12.0)
    {
        if (SolidTerrain.TriangleCount == 0)
        {
            hit = default!;
            return false;
        }

        var ray = new Ray3d(new Vector3d(x, startY, z), new Vector3d(0, -1, 0));
        int tid = SolidTerrainTree.FindNearestHitTriangle(ray);
        if (tid == DMesh3.InvalidID)
        {
            hit = default!;
            return false;
        }

        var intr = MeshQueries.TriangleIntersection(SolidTerrain, tid, ray);
        hit = new SurfaceHit(startY - intr.RayParameter, GetTriangleMaterial(tid), SolidTerrain.GetTriNormal(tid));
        return true;
    }

    /// <summary>
    /// Casts downward skipping triangles of <paramref name="skipMaterial"/> to find the underlying floor elevation.
    /// </summary>
    public bool TryGetUnderlyingSurfaceY(double x, double z, MaterialKind skipMaterial, out double y)
    {
        y = -2.0;
        double curStartY = 12.0;
        for (int step = 0; step < 8; step++)
        {
            var ray = new Ray3d(new Vector3d(x, curStartY, z), new Vector3d(0, -1, 0));
            int tid = SolidTerrainTree.FindNearestHitTriangle(ray, 30.0);
            if (tid == DMesh3.InvalidID)
                return false;

            var intr = MeshQueries.TriangleIntersection(SolidTerrain, tid, ray);
            double hitY = curStartY - intr.RayParameter;
            MaterialKind mat = GetTriangleMaterial(tid);
            if (mat != skipMaterial)
            {
                y = hitY;
                return true;
            }
            curStartY = hitY - 0.02;
        }
        return false;
    }

    public bool TryGetWaterSurface(double x, double z, out double waterTopY, double startY = 12.0)
    {
        waterTopY = 0.0;
        if (WaterMesh.TriangleCount == 0)
            return false;

        var ray = new Ray3d(new Vector3d(x, startY, z), new Vector3d(0, -1, 0));
        int tid = WaterTree.FindNearestHitTriangle(ray);
        if (tid == DMesh3.InvalidID)
            return false;

        var intr = MeshQueries.TriangleIntersection(WaterMesh, tid, ray);
        waterTopY = startY - intr.RayParameter;
        return true;
    }

    public double GetWaterDepthAt(double x, double z)
    {
        if (!TryGetWaterSurface(x, z, out double waterTopY))
            return 0.0;

        double floorY = TryGetTopSolidSurface(x, z, out var solidHit, waterTopY + 0.02)
            ? solidHit.Y
            : -2.0;

        return Math.Max(0.0, waterTopY - floorY);
    }

    public double GetWaterDepthAboveSurface(double x, double z, double surfaceY)
    {
        if (!TryGetWaterSurface(x, z, out double waterTopY))
            return 0.0;

        return waterTopY > surfaceY + 0.01 ? waterTopY - surfaceY : 0.0;
    }

    public bool RaycastAnySolid(Ray3d ray, double maxDistance, out double hitDistance, out MaterialKind hitMaterial)
    {
        hitDistance = double.PositiveInfinity;
        hitMaterial = MaterialKind.Bedrock;
        if (SolidTerrain.TriangleCount == 0)
            return false;

        int tid = SolidTerrainTree.FindNearestHitTriangle(ray, maxDistance);
        if (tid == DMesh3.InvalidID)
            return false;

        var intr = MeshQueries.TriangleIntersection(SolidTerrain, tid, ray);
        if (intr.RayParameter >= 0.0 && intr.RayParameter < maxDistance)
        {
            hitDistance = intr.RayParameter;
            hitMaterial = GetTriangleMaterial(tid);
            return true;
        }

        return false;
    }

    public TerrainWorld DeepClone()
    {
        var copy = new TerrainWorld(Log.Clone())
        {
            Width = Width,
            Depth = Depth,
            WaterLevel = WaterLevel,
            ConservedWaterVolume = ConservedWaterVolume,
            UpperWaterLevel = UpperWaterLevel,
            UpperWaterVolume = UpperWaterVolume,
            AqueductBreached = AqueductBreached,
            ExitZone = ExitZone,
            BedrockClipMesh = new DMesh3(BedrockClipMesh),
            ScorchOverlay = new DMesh3(ScorchOverlay),
            FrostOverlay = new DMesh3(FrostOverlay)
        };
        copy.SetSolidTerrain(new DMesh3(SolidTerrain));
        copy.SetWaterMesh(new DMesh3(WaterMesh));
        foreach (var cell in FireCells)
            copy.FireCells.Add(cell);
        foreach (var kv in SteamClouds)
            copy.SteamClouds[kv.Key] = kv.Value;
        foreach (var cell in DrainCells)
            copy.DrainCells.Add(cell);
        copy.BeaconCells.AddRange(BeaconCells);
        copy.AqueductTriggerCells.AddRange(AqueductTriggerCells);
        return copy;
    }
}
