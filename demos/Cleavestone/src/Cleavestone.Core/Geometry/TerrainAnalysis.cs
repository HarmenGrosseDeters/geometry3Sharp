using System;
using System.Collections.Generic;
using System.Diagnostics;
using Cleavestone.Core.Rules;
using g3;
using gs;

namespace Cleavestone.Core.Geometry;

public sealed record ContourSegment(Vector3d A, Vector3d B, double Elevation, bool IsWaterline);
public sealed record StressedCell(GridCoord Cell, Vector3d WorldPos, double Thickness, MaterialKind Material);

public static class TerrainAnalysis
{
    /// <summary>
    /// Uses MeshWallThickness (Ray) on the Earth mesh to locate thin earthen dikes
    /// (thickness &lt;= 1.25 m) separating existing Water from an adjacent lower dry basin.
    /// </summary>
    public static List<GridCoord> FindThinDikeCells(TerrainWorld world, double maxThickness = 1.25)
    {
        var result = new List<GridCoord>();
        DMesh3 earth = world.Meshes[MaterialKind.Earth];
        if (earth.TriangleCount == 0 || world.Meshes[MaterialKind.Water].TriangleCount == 0)
            return result;

        var wt = new MeshWallThickness(earth)
        {
            Method = MeshWallThickness.Methods.Ray,
            MaxDistance = 4.0,
            ComputeVertices = false,
            ComputeTriangles = true
        };
        if (!wt.Compute() || wt.TriangleThickness == null)
            return result;

        var candidateCells = new HashSet<GridCoord>();
        foreach (int tid in earth.TriangleIndices())
        {
            double thick = wt.TriangleThickness[tid];
            if (double.IsNaN(thick) || thick > maxThickness || thick <= 0.05)
                continue;

            Vector3d n = earth.GetTriNormal(tid);
            // Focus on vertical wall faces (dike sides)
            if (Math.Abs(n.y) > 0.35)
                continue;

            Vector3d c = earth.GetTriCentroid(tid);
            if (c.y < -1.5 || c.y > 0.8)
                continue;

            // Step slightly inward from face into the wall cell
            Vector3d inside = c - n * 0.25;
            var cell = new GridCoord((int)Math.Floor(inside.x), (int)Math.Floor(inside.z));
            if (TerrainActions.IsInsideArena(world, cell))
                candidateCells.Add(cell);
        }

        foreach (var cell in candidateCells)
        {
            if (!world.TryGetTopSolidSurface(cell.X + 0.5, cell.Z + 0.5, out var selfHit) ||
                selfHit.Material != MaterialKind.Earth ||
                selfHit.Y < world.WaterLevel)
                continue;

            bool touchesWater = false;
            bool touchesDryBasin = false;
            foreach (var nbr in cell.Neighbors4())
            {
                if (!TerrainActions.IsInsideArena(world, nbr)) continue;
                if (world.TryGetWaterSurface(nbr.X + 0.5, nbr.Z + 0.5, out _))
                {
                    touchesWater = true;
                }
                else if (world.TryGetTopSolidSurface(nbr.X + 0.5, nbr.Z + 0.5, out var nhit) &&
                         nhit.Y < world.WaterLevel - 0.10)
                {
                    touchesDryBasin = true;
                }
            }

            if (touchesWater && touchesDryBasin)
                result.Add(cell);
        }

        result.Sort((a, b) => a.X != b.X ? a.X.CompareTo(b.X) : a.Z.CompareTo(b.Z));
        return result;
    }

    /// <summary>
    /// Uses MeshGeodesicDistance (heat method) on the connected Water component to compute
    /// surface geodesic distance between two world points across water.
    /// </summary>
    public static double ComputeWaterGeodesicDistance(DMesh3 waterMesh, Vector3d start, Vector3d end)
    {
        if (waterMesh.TriangleCount == 0)
            return double.PositiveInfinity;

        DMesh3[] comps = MeshConnectedComponents.Separate(waterMesh);
        DMesh3? bestComp = null;
        double bestDist = double.PositiveInfinity;
        int startVid = DMesh3.InvalidID;

        foreach (var c in comps)
        {
            if (c.TriangleCount == 0) continue;
            var tree = new DMeshAABBTree3(c, autoBuild: true);
            int vid = tree.FindNearestVertex(start);
            if (vid == DMesh3.InvalidID) continue;
            double d = c.GetVertex(vid).Distance(start);
            if (d < bestDist)
            {
                bestDist = d;
                bestComp = c;
                startVid = vid;
            }
        }

        if (bestComp == null || startVid == DMesh3.InvalidID)
            return double.PositiveInfinity;

        var endTree = new DMeshAABBTree3(bestComp, autoBuild: true);
        int endVid = endTree.FindNearestVertex(end);
        if (endVid == DMesh3.InvalidID)
            return double.PositiveInfinity;

        var geo = new MeshGeodesicDistance(bestComp);
        if (!geo.Compute(new[] { startVid }))
            return double.PositiveInfinity;

        double dist = geo.Distance[endVid];
        return double.IsNaN(dist) ? double.PositiveInfinity : dist;
    }

    public static double ComputeSweptDropDistance(
        DMesh3 movingMesh,
        DMesh3 obstacleMesh,
        double maxDrop,
        GeometryLog? log = null)
    {
        if (movingMesh == null || movingMesh.TriangleCount == 0 ||
            obstacleMesh == null || obstacleMesh.TriangleCount == 0 ||
            maxDrop <= 0.0)
        {
            return Math.Max(0.0, maxDrop);
        }

        var endA = new Vector3d[movingMesh.MaxVertexID];
        foreach (int vid in movingMesh.VertexIndices())
            endA[vid] = movingMesh.GetVertex(vid) + new Vector3d(0.0, -maxDrop, 0.0);

        var endB = new Vector3d[obstacleMesh.MaxVertexID];
        foreach (int vid in obstacleMesh.VertexIndices())
            endB[vid] = obstacleMesh.GetVertex(vid);

        var sw = Stopwatch.StartNew();
        var sweep = new MeshSweepCollision(movingMesh, endA, obstacleMesh, endB)
        {
            SubSteps = 4,
            Parallel = false
        };
        MeshSweepStatus status = sweep.Compute();
        sw.Stop();

        log?.Record(
            "MeshSweepCollision:Drop",
            MaterialKind.Stone,
            movingMesh.TriangleCount,
            obstacleMesh.TriangleCount,
            sweep.Contacts.Count,
            sw.Elapsed.TotalMilliseconds,
            status.ToString(),
            true,
            "",
            false);

        if (status == MeshSweepStatus.Collision &&
            double.IsFinite(sweep.EarliestTimeOfImpact) &&
            sweep.EarliestTimeOfImpact >= 0.0 &&
            sweep.EarliestTimeOfImpact <= 1.0)
        {
            return Math.Max(0.0, sweep.EarliestTimeOfImpact * maxDrop);
        }

        return maxDrop;
    }

    public static (bool HitWall, double ImpactFraction, Vector3d ImpactPoint) ComputeSweptPushImpact(
        TerrainWorld world,
        Vector3d startCenter,
        Vector3d pushVector,
        GeometryLog? log = null)
    {
        if (pushVector.LengthSquared < 1e-8)
            return (false, 1.0, startCenter);

        double cx = startCenter.x;
        double cy = startCenter.y;
        double cz = startCenter.z;
        // Start torso proxy above the unit's current floor (+0.25m to +1.45m) so flat floor isn't hit at t=0
        DMesh3 proxy = TerrainMeshOps.CreateBox(cx - 0.27, cy + 0.25, cz - 0.27, cx + 0.27, cy + 1.45, cz + 0.27);
        var endA = new Vector3d[proxy.MaxVertexID];
        foreach (int vid in proxy.VertexIndices())
            endA[vid] = proxy.GetVertex(vid) + pushVector;

        AxisAlignedBox3d sweptBounds = proxy.CachedBounds;
        sweptBounds.Contain(new AxisAlignedBox3d(
            sweptBounds.Min + pushVector,
            sweptBounds.Max + pushVector));
        sweptBounds.Expand(0.15);

        var obstacles = new List<DMesh3>();
        foreach (MaterialKind mat in new[] { MaterialKind.Bedrock, MaterialKind.Earth, MaterialKind.Wood, MaterialKind.Stone, MaterialKind.Ice })
        {
            DMesh3 m = world.Meshes[mat];
            if (m.TriangleCount == 0 || !m.CachedBounds.Intersects(sweptBounds))
                continue;
            foreach (var comp in MeshConnectedComponents.Separate(m))
            {
                if (comp.TriangleCount > 0 && comp.CachedBounds.Intersects(sweptBounds))
                    obstacles.Add(comp);
            }
        }

        if (obstacles.Count == 0)
            return (false, 1.0, startCenter + pushVector);

        DMesh3 combinedObs = TerrainMeshOps.CombineComponents(obstacles);
        var endB = new Vector3d[combinedObs.MaxVertexID];
        foreach (int vid in combinedObs.VertexIndices())
            endB[vid] = combinedObs.GetVertex(vid);

        var sw = Stopwatch.StartNew();
        var sweep = new MeshSweepCollision(proxy, endA, combinedObs, endB)
        {
            SubSteps = 4,
            Parallel = false
        };
        MeshSweepStatus status = sweep.Compute();
        sw.Stop();

        log?.Record(
            "MeshSweepCollision:Push",
            MaterialKind.Earth,
            proxy.TriangleCount,
            combinedObs.TriangleCount,
            sweep.Contacts.Count,
            sw.Elapsed.TotalMilliseconds,
            status.ToString(),
            true,
            "",
            false);

        if (status == MeshSweepStatus.Collision &&
            double.IsFinite(sweep.EarliestTimeOfImpact) &&
            sweep.EarliestTimeOfImpact >= 0.0 &&
            sweep.EarliestTimeOfImpact <= 1.0)
        {
            double frac = sweep.EarliestTimeOfImpact;
            return (true, frac, startCenter + pushVector * frac);
        }

        return (false, 1.0, startCenter + pushVector);
    }

    public static DMesh3 ExtractTopHeightFieldZUp(
        DMesh3 solidMesh,
        AxisAlignedBox3d cropXZ,
        double step = 0.25)
    {
        var tin = new DMesh3();
        if (solidMesh == null || solidMesh.TriangleCount == 0)
            return tin;

        var tree = new DMeshAABBTree3(solidMesh, autoBuild: true);
        int nx = Math.Max(2, (int)Math.Ceiling((cropXZ.Max.x - cropXZ.Min.x) / step) + 1);
        int nz = Math.Max(2, (int)Math.Ceiling((cropXZ.Max.z - cropXZ.Min.z) / step) + 1);
        double dx = (cropXZ.Max.x - cropXZ.Min.x) / (nx - 1);
        double dz = (cropXZ.Max.z - cropXZ.Min.z) / (nz - 1);

        var vids = new int[nx, nz];
        for (int ix = 0; ix < nx; ix++)
        {
            double x = cropXZ.Min.x + ix * dx;
            for (int iz = 0; iz < nz; iz++)
            {
                double z = cropXZ.Min.z + iz * dz;
                double elev = -2.0;
                var ray = new Ray3d(new Vector3d(x, 12.0, z), new Vector3d(0.0, -1.0, 0.0));
                int tid = tree.FindNearestHitTriangle(ray, 30.0);
                if (tid != DMesh3.InvalidID)
                {
                    var intr = MeshQueries.TriangleIntersection(solidMesh, tid, ray);
                    if (intr.RayParameter >= 0.0)
                        elev = 12.0 - intr.RayParameter;
                }
                // TerrainVolumeDifference expects Z-up heightfields: horizontal = (x, z), elevation = y
                vids[ix, iz] = tin.AppendVertex(new Vector3d(x, z, elev));
            }
        }

        for (int ix = 0; ix < nx - 1; ix++)
        {
            for (int iz = 0; iz < nz - 1; iz++)
            {
                int v00 = vids[ix, iz];
                int v10 = vids[ix + 1, iz];
                int v11 = vids[ix + 1, iz + 1];
                int v01 = vids[ix, iz + 1];
                tin.AppendTriangle(v00, v10, v11);
                tin.AppendTriangle(v00, v11, v01);
            }
        }

        return tin;
    }

    public static (double CutVolume, double FillVolume) ComputeCutFillVolumes(
        DMesh3 beforeMesh,
        DMesh3 afterMesh,
        AxisAlignedBox3d cropXZ,
        GeometryLog? log = null)
    {
        if (beforeMesh == null || beforeMesh.TriangleCount == 0 ||
            afterMesh == null || afterMesh.TriangleCount == 0)
            return (0.0, 0.0);

        DMesh3 beforeTin = ExtractTopHeightFieldZUp(beforeMesh, cropXZ, step: 0.25);
        DMesh3 afterTin = ExtractTopHeightFieldZUp(afterMesh, cropXZ, step: 0.25);

        var sw = Stopwatch.StartNew();
        var tvd = new TerrainVolumeDifference(beforeTin, afterTin)
        {
            RequireHeightField = true
        };
        bool ok = tvd.Compute();
        sw.Stop();

        log?.Record(
            "TerrainVolumeDifference",
            MaterialKind.Earth,
            beforeTin.TriangleCount,
            afterTin.TriangleCount,
            ok ? 1 : 0,
            sw.Elapsed.TotalMilliseconds,
            ok ? "Success" : $"Overlaps:{tvd.BeforeOverlaps}/{tvd.AfterOverlaps}",
            true,
            "",
            false);

        return ok ? (tvd.CutVolume, tvd.FillVolume) : (0.0, 0.0);
    }

    public static bool IsSteepSlope(Vector3d surfaceNormal, double degrees = 20.0)
    {
        if (surfaceNormal.LengthSquared < 1e-10)
            return false;
        Vector3d n = surfaceNormal.Normalized;
        if (n.y < 0.08)
            return false; // vertical cliff, not a walkable slope
        double gradient = Math.Sqrt(n.x * n.x + n.z * n.z) / Math.Max(1e-6, n.y);
        return gradient >= SlopeSpec.Degrees(degrees).S;
    }

    public static List<ContourSegment> ComputeIsoContours(TerrainWorld world, double stepY = 0.5)
    {
        var segments = new List<ContourSegment>();
        var levels = new List<(double Level, bool IsWaterline)>();
        for (double y = -1.5; y <= 4.01; y += stepY)
        {
            if (Math.Abs(y - world.WaterLevel) > 0.08)
                levels.Add((y, false));
        }
        levels.Add((world.WaterLevel, true));

        foreach (MaterialKind mat in new[] { MaterialKind.Earth, MaterialKind.Stone })
        {
            DMesh3 mesh = world.Meshes[mat];
            if (mesh.TriangleCount == 0) continue;

            foreach (var (level, isWaterline) in levels)
            {
                var iso = new MeshIsoCurves(mesh, p => p.y - level);
                iso.Compute();
                if (iso.Status != MeshIsoCurves.ComputeStatus.Ok || iso.Graph == null)
                    continue;

                Vector3d a = Vector3d.Zero, b = Vector3d.Zero;
                foreach (int eid in iso.Graph.EdgeIndices())
                {
                    if (!iso.Graph.GetEdgeV(eid, ref a, ref b))
                        continue;
                    if (a.DistanceSquared(b) < 1e-6)
                        continue;
                    segments.Add(new ContourSegment(a, b, level, isWaterline));
                }
            }
        }

        return segments;
    }

    public static List<Vector3d> ComputeSurfaceGeodesicPolyline(
        DMesh3 mesh,
        Vector3d start,
        Vector3d end,
        GeometryLog? log = null)
    {
        if (mesh == null || mesh.TriangleCount == 0 || start.DistanceSquared(end) < 1e-6)
            return new List<Vector3d> { start, end };

        var sw = Stopwatch.StartNew();
        DMesh3[] comps = MeshConnectedComponents.Separate(mesh);
        foreach (var comp in comps)
        {
            if (comp.TriangleCount == 0) continue;
            AxisAlignedBox3d b = comp.CachedBounds;
            b.Expand(1.2);
            if (!b.Contains(start) || !b.Contains(end))
                continue;

            var tree = new DMeshAABBTree3(comp, autoBuild: true);
            int vStart = tree.FindNearestVertex(start);
            int vEnd = tree.FindNearestVertex(end);
            if (vStart == DMesh3.InvalidID || vEnd == DMesh3.InvalidID || vStart == vEnd)
                continue;

            if (comp.GetVertex(vStart).Distance(start) > 1.35 || comp.GetVertex(vEnd).Distance(end) > 1.35)
                continue;

            var geo = new MeshGeodesicPath(comp);
            GeodesicPathStatus st = geo.Compute(vStart, vEnd);
            sw.Stop();
            log?.Record(
                "MeshGeodesicPath",
                MaterialKind.Earth,
                comp.TriangleCount,
                0,
                geo.Path.Count,
                sw.Elapsed.TotalMilliseconds,
                st.ToString(),
                true,
                "",
                false);

            if (st == GeodesicPathStatus.Success && geo.Path.Count >= 2)
                return new List<Vector3d>(geo.Path);
        }

        return new List<Vector3d> { start, end };
    }

    public static List<StressedCell> ComputeStructuralStressMap(TerrainWorld world, double maxThickness = 1.25)
    {
        var stressed = new List<StressedCell>();
        var seenCells = new HashSet<(GridCoord, MaterialKind)>();

        foreach (MaterialKind mat in new[] { MaterialKind.Earth, MaterialKind.Wood, MaterialKind.Stone })
        {
            DMesh3 mesh = world.Meshes[mat];
            if (mesh.TriangleCount == 0) continue;

            var wt = new MeshWallThickness(mesh)
            {
                Method = MeshWallThickness.Methods.Ray,
                MaxDistance = 4.0,
                ComputeVertices = false,
                ComputeTriangles = true
            };
            if (!wt.Compute() || wt.TriangleThickness == null)
                continue;

            foreach (int tid in mesh.TriangleIndices())
            {
                double thick = wt.TriangleThickness[tid];
                if (double.IsNaN(thick) || thick > maxThickness || thick <= 0.04)
                    continue;

                Vector3d n = mesh.GetTriNormal(tid);
                Vector3d c = mesh.GetTriCentroid(tid);
                Vector3d inside = c - n * 0.25;
                var cell = new GridCoord((int)Math.Floor(inside.x), (int)Math.Floor(inside.z));
                if (!TerrainActions.IsInsideArena(world, cell))
                    continue;

                // Elevated spans or thin vertical walls above floor base
                if (c.y < -1.2 && mat == MaterialKind.Earth)
                    continue;

                if (seenCells.Add((cell, mat)))
                {
                    stressed.Add(new StressedCell(cell, new Vector3d(cell.X + 0.5, Math.Max(0.2, c.y), cell.Z + 0.5), thick, mat));
                }
            }
        }

        stressed.Sort((a, b) => a.Thickness.CompareTo(b.Thickness));
        return stressed;
    }
}
