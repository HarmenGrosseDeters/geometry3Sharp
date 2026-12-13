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

    public Dictionary<MaterialKind, DMesh3> Meshes { get; } = new();
    public Dictionary<MaterialKind, DMeshAABBTree3> Trees { get; } = new();

    public HashSet<(int X, int Z)> FireCells { get; } = new();
    public Dictionary<(int X, int Z), int> SteamClouds { get; } = new();
    public HashSet<(int X, int Z)> DrainCells { get; } = new();
    public List<GridCoord> BeaconCells { get; } = new();

    public DMesh3 ScorchOverlay { get; set; } = new();
    public DMesh3 FrostOverlay { get; set; } = new();

    public TerrainWorld(GeometryLog? log = null)
    {
        Log = log ?? new GeometryLog();
        foreach (MaterialKind kind in Enum.GetValues<MaterialKind>())
        {
            Meshes[kind] = new DMesh3();
            Trees[kind] = new DMeshAABBTree3(Meshes[kind], autoBuild: true);
        }
    }

    public void SetMesh(MaterialKind kind, DMesh3 mesh)
    {
        Meshes[kind] = mesh;
        Trees[kind] = new DMeshAABBTree3(mesh, autoBuild: true);
    }

    public void RebuildAllTrees()
    {
        foreach (MaterialKind kind in Enum.GetValues<MaterialKind>())
        {
            Trees[kind] = new DMeshAABBTree3(Meshes[kind], autoBuild: true);
        }
    }

    public bool TryGetTopSolidSurface(double x, double z, out SurfaceHit hit, double startY = 12.0)
    {
        var ray = new Ray3d(new Vector3d(x, startY, z), new Vector3d(0, -1, 0));
        double bestDist = double.PositiveInfinity;
        MaterialKind bestMat = MaterialKind.Bedrock;
        Vector3d bestNormal = Vector3d.AxisY;
        bool found = false;

        foreach (MaterialKind kind in Enum.GetValues<MaterialKind>())
        {
            if (!MaterialProperties.IsSolidTerrain(kind))
                continue;

            var mesh = Meshes[kind];
            if (mesh.TriangleCount == 0)
                continue;

            var tree = Trees[kind];
            int tid = tree.FindNearestHitTriangle(ray);
            if (tid == DMesh3.InvalidID)
                continue;

            var intr = MeshQueries.TriangleIntersection(mesh, tid, ray);
            if (intr.RayParameter < bestDist)
            {
                bestDist = intr.RayParameter;
                bestMat = kind;
                bestNormal = mesh.GetTriNormal(tid);
                found = true;
            }
        }

        if (!found)
        {
            hit = default!;
            return false;
        }

        hit = new SurfaceHit(startY - bestDist, bestMat, bestNormal);
        return true;
    }

    public bool TryGetWaterSurface(double x, double z, out double waterTopY, double startY = 12.0)
    {
        waterTopY = 0.0;
        var waterMesh = Meshes[MaterialKind.Water];
        if (waterMesh.TriangleCount == 0)
            return false;

        var ray = new Ray3d(new Vector3d(x, startY, z), new Vector3d(0, -1, 0));
        int tid = Trees[MaterialKind.Water].FindNearestHitTriangle(ray);
        if (tid == DMesh3.InvalidID)
            return false;

        var intr = MeshQueries.TriangleIntersection(waterMesh, tid, ray);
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

    /// <summary>
    /// Water depth above a given standing surface elevation (returns 0 on dry bridges/platforms above WaterLevel).
    /// </summary>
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
        bool any = false;

        foreach (MaterialKind kind in Enum.GetValues<MaterialKind>())
        {
            if (!MaterialProperties.IsSolidTerrain(kind))
                continue;

            var mesh = Meshes[kind];
            if (mesh.TriangleCount == 0)
                continue;

            int tid = Trees[kind].FindNearestHitTriangle(ray);
            if (tid == DMesh3.InvalidID)
                continue;

            var intr = MeshQueries.TriangleIntersection(mesh, tid, ray);
            if (intr.RayParameter >= 0.0 && intr.RayParameter < maxDistance && intr.RayParameter < hitDistance)
            {
                hitDistance = intr.RayParameter;
                hitMaterial = kind;
                any = true;
            }
        }

        return any;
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
            ScorchOverlay = new DMesh3(ScorchOverlay),
            FrostOverlay = new DMesh3(FrostOverlay)
        };
        foreach (var kv in Meshes)
        {
            copy.SetMesh(kv.Key, new DMesh3(kv.Value));
        }
        foreach (var cell in FireCells)
        {
            copy.FireCells.Add(cell);
        }
        foreach (var kv in SteamClouds)
        {
            copy.SteamClouds[kv.Key] = kv.Value;
        }
        foreach (var cell in DrainCells)
        {
            copy.DrainCells.Add(cell);
        }
        copy.BeaconCells.AddRange(BeaconCells);
        copy.AqueductTriggerCells.AddRange(AqueductTriggerCells);
        return copy;
    }
}
