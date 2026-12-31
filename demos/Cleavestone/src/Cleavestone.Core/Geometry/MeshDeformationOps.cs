using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using Cleavestone.Core.Rules;
using g3;
using gs;

namespace Cleavestone.Core.Geometry;

public sealed record UvAtlasBundle(
    DMesh3 AtlasMesh,
    Vector2d[] Uvs,
    int[] TriangleChart,
    int[] AtlasToInputVertex,
    int ChartCount,
    double Coverage,
    double MaxConformalDistortion,
    UVAtlasStatus Status,
    int OverlappingPairs,
    bool IsInjective
);

public static class MeshDeformationOps
{
    public static DMesh3 CreateSubdividedBox(
        double minX, double minY, double minZ,
        double maxX, double maxY, double maxZ,
        int edgeVertices = 7)
    {
        var center = new Vector3d((minX + maxX) * 0.5, (minY + maxY) * 0.5, (minZ + maxZ) * 0.5);
        var extent = new Vector3d((maxX - minX) * 0.5, (maxY - minY) * 0.5, (maxZ - minZ) * 0.5);
        return new GridBox3Generator
        {
            Box = new Box3d(center, extent),
            EdgeVertices = Math.Max(3, edgeVertices),
            NoSharedVertices = false
        }.Generate().MakeDMesh();
    }

    public static UvAtlasBundle BuildUvAtlas(
        DMesh3 mesh,
        MaterialKind material,
        string opName,
        GeometryLog? log = null,
        UVAtlasGenerator.Methods method = UVAtlasGenerator.Methods.Charts)
    {
        if (mesh == null || mesh.TriangleCount == 0)
        {
            return new UvAtlasBundle(
                new DMesh3(),
                Array.Empty<Vector2d>(),
                Array.Empty<int>(),
                Array.Empty<int>(),
                0,
                0.0,
                1.0,
                UVAtlasStatus.InvalidMesh,
                0,
                false);
        }

        var sw = Stopwatch.StartNew();
        var atlas = new UVAtlasGenerator(mesh)
        {
            Method = method,
            MaxNormalAngle = 50.0,
            MaxAreaDistortion = 0.35,
            MaxConformalDistortion = 1.35,
            Padding = 0.015,
            MaxCharts = 96,
            Pack = true
        };
        atlas.Compute();
        sw.Stop();

        int overlaps = atlas.Overlap?.OverlappingPairs ?? 0;
        bool injective = atlas.Overlap?.IsInjective ?? false;
        bool validStatus = atlas.Status is UVAtlasStatus.Success or UVAtlasStatus.DistortionLimitExceeded or UVAtlasStatus.ChartLimitExceeded;

        string cleanReason = validStatus && injective
            ? ""
            : (!validStatus ? $"Status={atlas.Status} ({atlas.Error})" : $"UVOverlaps={overlaps}");

        DMesh3 outMesh = atlas.AtlasMesh ?? new DMesh3();
        log?.Record(
            opName,
            material,
            mesh.TriangleCount,
            0,
            outMesh.TriangleCount,
            sw.Elapsed.TotalMilliseconds,
            validStatus ? "Success" : atlas.Status.ToString(),
            injective,
            cleanReason,
            usedRobustRepair: false);

        return new UvAtlasBundle(
            outMesh,
            atlas.UV ?? Array.Empty<Vector2d>(),
            atlas.TriangleChart ?? Array.Empty<int>(),
            atlas.AtlasToInputVertex ?? Array.Empty<int>(),
            atlas.ChartCount,
            atlas.Coverage,
            atlas.Distortion?.MaxConformal ?? 1.0,
            atlas.Status,
            overlaps,
            injective);
    }

    public static DMesh3 ApplyPositionsToAtlas(DMesh3 deformedInput, UvAtlasBundle restAtlas)
    {
        var copy = new DMesh3(restAtlas.AtlasMesh);
        int[] map = restAtlas.AtlasToInputVertex;
        foreach (int avid in copy.VertexIndices())
        {
            if (avid < map.Length)
            {
                int ivid = map[avid];
                if (deformedInput.IsVertex(ivid))
                    copy.SetVertex(avid, deformedInput.GetVertex(ivid));
            }
        }
        return copy;
    }

    public static DMesh3 DeformBridgeSagArap(
        DMesh3 bridgeMesh,
        double sagMeters,
        GeometryLog? log = null)
    {
        if (bridgeMesh.TriangleCount == 0 || bridgeMesh.VertexCount < 16 || Math.Abs(sagMeters) < 1e-4)
            return new DMesh3(bridgeMesh);

        AxisAlignedBox3d bounds = bridgeMesh.CachedBounds;
        bool alongX = bounds.Width >= bounds.Depth;
        double spanMin = alongX ? bounds.Min.x : bounds.Min.z;
        double spanLen = Math.Max(1e-4, alongX ? bounds.Width : bounds.Depth);

        var handles = new Dictionary<int, Vector3d>();
        foreach (int vid in bridgeMesh.VertexIndices())
        {
            Vector3d v = bridgeMesh.GetVertex(vid);
            double t = ((alongX ? v.x : v.z) - spanMin) / spanLen;
            if (t <= 0.14 || t >= 0.86)
            {
                handles[vid] = v;
            }
            else if (Math.Abs(t - 0.5) <= 0.12)
            {
                double falloff = 1.0 - Math.Abs(t - 0.5) / 0.20;
                handles[vid] = v - new Vector3d(0.0, sagMeters * Math.Clamp(falloff, 0.75, 1.0), 0.0);
            }
        }

        if (handles.Count < 4)
            return new DMesh3(bridgeMesh);

        var sw = Stopwatch.StartNew();
        var deformer = new ArapMeshDeformer(bridgeMesh)
        {
            Options =
            {
                MaxIterations = 35,
                RelativeTolerance = 1e-6,
                AccelerationDepth = 5
            }
        };
        var res = deformer.Compute(handles);
        sw.Stop();

        bool ok = (res.Status is ArapMeshDeformer.Status.Success or ArapMeshDeformer.Status.MaxIterations) && res.Mesh != null;
        DMesh3 output = ok ? res.Mesh! : new DMesh3(bridgeMesh);
        string cleanReason = ok ? MeshRobustRepair.NotCleanReason(output, checkSelfIntersections: true) : $"ARAP={res.Status}";

        log?.Record(
            "Arap:BridgeSag",
            MaterialKind.Wood,
            bridgeMesh.TriangleCount,
            0,
            output.TriangleCount,
            sw.Elapsed.TotalMilliseconds,
            ok ? "Success" : res.Status.ToString(),
            true,
            cleanReason,
            usedRobustRepair: false);

        return string.IsNullOrEmpty(cleanReason) ? output : new DMesh3(bridgeMesh);
    }

    public static DMesh3 DeformPillarLeanArap(
        DMesh3 pillarMesh,
        Vector3d topOffset,
        double twistRadians = 0.0,
        GeometryLog? log = null,
        MaterialKind material = MaterialKind.Stone)
    {
        if (pillarMesh.TriangleCount == 0 || pillarMesh.VertexCount < 16)
            return new DMesh3(pillarMesh);

        AxisAlignedBox3d bounds = pillarMesh.CachedBounds;
        double h = Math.Max(1e-4, bounds.Height);
        double minY = bounds.Min.y;
        double maxY = bounds.Max.y;
        double cx = bounds.Center.x;
        double cz = bounds.Center.z;
        double cosT = Math.Cos(twistRadians);
        double sinT = Math.Sin(twistRadians);

        var handles = new Dictionary<int, Vector3d>();
        foreach (int vid in pillarMesh.VertexIndices())
        {
            Vector3d v = pillarMesh.GetVertex(vid);
            if (v.y <= minY + 0.15 * h)
            {
                handles[vid] = v;
            }
            else if (v.y >= maxY - 0.15 * h)
            {
                double dx = v.x - cx;
                double dz = v.z - cz;
                double rx = dx * cosT - dz * sinT;
                double rz = dx * sinT + dz * cosT;
                handles[vid] = new Vector3d(cx + rx + topOffset.x, v.y + topOffset.y, cz + rz + topOffset.z);
            }
        }

        if (handles.Count < 4)
            return new DMesh3(pillarMesh);

        var sw = Stopwatch.StartNew();
        var deformer = new ArapMeshDeformer(pillarMesh)
        {
            Options =
            {
                MaxIterations = 35,
                RelativeTolerance = 1e-6,
                AccelerationDepth = 5
            }
        };
        var res = deformer.Compute(handles);
        sw.Stop();

        bool ok = (res.Status is ArapMeshDeformer.Status.Success or ArapMeshDeformer.Status.MaxIterations) && res.Mesh != null;
        DMesh3 output = ok ? res.Mesh! : new DMesh3(pillarMesh);
        string cleanReason = ok ? MeshRobustRepair.NotCleanReason(output, checkSelfIntersections: true) : $"ARAP={res.Status}";

        log?.Record(
            "Arap:PillarLean",
            material,
            pillarMesh.TriangleCount,
            0,
            output.TriangleCount,
            sw.Elapsed.TotalMilliseconds,
            ok ? "Success" : res.Status.ToString(),
            true,
            cleanReason,
            usedRobustRepair: false);

        return string.IsNullOrEmpty(cleanReason) ? output : new DMesh3(pillarMesh);
    }

    public static DMesh3 DeformTectonicMoundBiharmonic(
        DMesh3 patchMesh,
        Vector3d peakCenter,
        double radius,
        double upliftMeters,
        GeometryLog? log = null)
    {
        if (patchMesh.TriangleCount == 0 || patchMesh.VertexCount < 20)
            return new DMesh3(patchMesh);

        AxisAlignedBox3d bounds = patchMesh.CachedBounds;
        double h = Math.Max(1e-4, bounds.Height);
        double minY = bounds.Min.y;
        double maxY = bounds.Max.y;
        double coreRadius = Math.Max(0.35, radius * 0.38);

        var handles = new Dictionary<int, Vector3d>();
        foreach (int vid in patchMesh.VertexIndices())
        {
            Vector3d v = patchMesh.GetVertex(vid);
            bool isPerimeter =
                Math.Abs(v.x - bounds.Min.x) < 0.04 ||
                Math.Abs(v.x - bounds.Max.x) < 0.04 ||
                Math.Abs(v.z - bounds.Min.z) < 0.04 ||
                Math.Abs(v.z - bounds.Max.z) < 0.04;

            if (v.y <= minY + 0.14 * h || isPerimeter)
            {
                handles[vid] = v;
                continue;
            }

            if (v.y >= maxY - 0.06)
            {
                double distXZ = Math.Sqrt((v.x - peakCenter.x) * (v.x - peakCenter.x) + (v.z - peakCenter.z) * (v.z - peakCenter.z));
                if (distXZ <= coreRadius)
                {
                    double factor = Math.Cos((distXZ / (coreRadius * 1.15)) * (Math.PI * 0.42));
                    handles[vid] = v + new Vector3d(0.0, upliftMeters * Math.Clamp(factor, 0.25, 1.0), 0.0);
                }
            }
        }

        if (handles.Count < 6)
            return new DMesh3(patchMesh);

        var sw = Stopwatch.StartNew();
        var deformer = new BiharmonicMeshDeformer(patchMesh);
        var res = deformer.Compute(handles);
        sw.Stop();

        bool ok = res.Status == BiharmonicMeshDeformer.Status.Success && res.Mesh != null;
        DMesh3 output = ok ? res.Mesh! : new DMesh3(patchMesh);
        string cleanReason = ok ? MeshRobustRepair.NotCleanReason(output, checkSelfIntersections: true) : $"Biharmonic={res.Status}";

        log?.Record(
            "Biharmonic:TectonicMound",
            MaterialKind.Earth,
            patchMesh.TriangleCount,
            0,
            output.TriangleCount,
            sw.Elapsed.TotalMilliseconds,
            ok ? "Success" : res.Status.ToString(),
            true,
            cleanReason,
            usedRobustRepair: false);

        return string.IsNullOrEmpty(cleanReason) ? output : new DMesh3(patchMesh);
    }

    public static bool DeformComponentAtCellArap(
        TerrainWorld world,
        MaterialKind mat,
        GridCoord cell,
        double sagMeters,
        Vector3d? leanOffset = null,
        double twistRadians = 0.0)
    {
        DMesh3 full = world.SolidTerrain;
        if (full.TriangleCount == 0)
            return false;

        var cellBox = new AxisAlignedBox3d(cell.X - 0.4, -10.0, cell.Z - 0.4, cell.X + 1.4, 20.0, cell.Z + 1.4);
        var components = MeshConnectedComponents.Separate(full).ToList();
        int targetIdx = -1;
        int matGroup = (int)mat;
        for (int i = 0; i < components.Count; i++)
        {
            DMesh3 compCand = components[i];
            if (compCand.TriangleCount == 0 || !compCand.CachedBounds.Intersects(cellBox))
                continue;
            if (compCand.HasTriangleGroups)
            {
                bool allSameGroup = true;
                foreach (int tid in compCand.TriangleIndices())
                {
                    if (compCand.GetTriangleGroup(tid) != matGroup)
                    {
                        allSameGroup = false;
                        break;
                    }
                }
                if (!allSameGroup)
                    continue;
            }
            var b = compCand.CachedBounds;
            if (sagMeters > 0 && Math.Max(b.Width, b.Depth) >= 2.2)
            {
                targetIdx = i;
                break;
            }
            if (leanOffset.HasValue && b.Height >= 1.1 && Math.Max(b.Width, b.Depth) <= 3.5)
            {
                targetIdx = i;
                break;
            }
        }

        if (targetIdx < 0)
            return false;

        DMesh3 comp = components[targetIdx];
        AxisAlignedBox3d cb = comp.CachedBounds;
        // Skip downward bridge sag if the component already rests on or near ground/basin floor
        if (sagMeters > 0)
        {
            double minClearance = double.PositiveInfinity;
            for (int i = 0; i < components.Count; i++)
            {
                if (i == targetIdx || components[i].TriangleCount == 0) continue;
                AxisAlignedBox3d ob = components[i].CachedBounds;
                if (ob.Max.x < cb.Min.x || ob.Min.x > cb.Max.x || ob.Max.z < cb.Min.z || ob.Min.z > cb.Max.z)
                    continue;
                if (ob.Max.y <= cb.Min.y + 0.05)
                    minClearance = Math.Min(minClearance, cb.Min.y - ob.Max.y);
                else if (ob.Min.y < cb.Min.y && ob.Max.y > cb.Min.y - sagMeters)
                    minClearance = 0.0;
            }
            if (minClearance <= sagMeters + 0.05)
                return false;
        }

        DMesh3 work = comp.VertexCount < 48
            ? CreateSubdividedBox(cb.Min.x, cb.Min.y, cb.Min.z, cb.Max.x, cb.Max.y, cb.Max.z, edgeVertices: 6)
            : comp;

        DMesh3 deformed = sagMeters > 0
            ? DeformBridgeSagArap(work, sagMeters, world.Log)
            : DeformPillarLeanArap(work, leanOffset!.Value, twistRadians, world.Log, mat);

        if (!string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(deformed, checkSelfIntersections: true)))
            return false;

        components[targetIdx] = TerrainMeshOps.TagMaterialGroup(deformed, mat);
        DMesh3 recombined = TerrainMeshOps.CombineComponents(components);
        if (!string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(recombined, checkSelfIntersections: true)))
            return false;
        world.SetSolidTerrain(recombined);
        return true;
    }
}
