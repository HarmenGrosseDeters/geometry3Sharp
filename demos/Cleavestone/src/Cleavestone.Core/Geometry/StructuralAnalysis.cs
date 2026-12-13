using System;
using System.Collections.Generic;
using Cleavestone.Core.Rules;
using g3;

namespace Cleavestone.Core.Geometry;

public sealed record FallEvent(
    MaterialKind Material,
    int TriangleCount,
    double DropDistance,
    Vector3d CenterAfter,
    List<(string UnitId, int Damage)> DamagedUnits
);

public static class StructuralAnalysis
{
    private const double ContactTolerance = 0.06;

    private sealed class ComponentNode
    {
        public required MaterialKind Material { get; init; }
        public required DMesh3 Mesh { get; init; }
        public required DMeshAABBTree3 Tree { get; init; }
        public required AxisAlignedBox3d Bounds { get; init; }
        public bool Grounded { get; set; }
        public bool ReplacedByShards { get; set; }
        public bool IsCantilever { get; set; }
    }

    public static List<FallEvent> ResolveUnsupported(GameState state)
    {
        var world = state.World;
        var events = new List<FallEvent>();
        if (world.SolidTerrain.TriangleCount == 0)
            return events;

        // Step A: Detach cantilevered Wood / Stone overhangs from solid supports inside SolidTerrain
        var cantileverCenters = DetachCantileversInSolidTerrain(world);

        // Step B: Connected-component grounding check across unified SolidTerrain
        DMesh3 water = world.WaterMesh;
        DMeshAABBTree3 waterTree = world.WaterTree;
        DMeshAABBTree3? bedrockTree = world.BedrockClipMesh.TriangleCount > 0
            ? new DMeshAABBTree3(world.BedrockClipMesh, autoBuild: true)
            : null;

        DMesh3[] comps = MeshConnectedComponents.Separate(world.SolidTerrain);
        var nodes = new List<ComponentNode>(comps.Length);
        foreach (var comp in comps)
        {
            if (comp.TriangleCount == 0) continue;
            var tree = new DMeshAABBTree3(comp, autoBuild: true);
            var bounds = comp.CachedBounds;
            ClassifyComponentGroups(comp, out MaterialKind domMat, out bool hasBedrock, out bool hasIce);

            bool grounded = hasBedrock;
            if (!grounded && bedrockTree != null)
            {
                // Component touching external BedrockClipMesh reference is anchored
                if (AreMeshesTouching(comp, tree, world.BedrockClipMesh, bedrockTree))
                    grounded = true;
            }
            if (!grounded && hasIce && water.TriangleCount > 0)
            {
                if (AreMeshesTouching(comp, tree, water, waterTree, tolerance: 0.12))
                    grounded = true;
            }

            bool isCantilever = false;
            Vector3d compCenter = bounds.Center;
            foreach (var cc in cantileverCenters)
            {
                if (cc.Distance(compCenter) <= Math.Max(1.0, bounds.DiagonalLength))
                {
                    isCantilever = true;
                    break;
                }
            }

            nodes.Add(new ComponentNode
            {
                Material = domMat,
                Mesh = comp,
                Tree = tree,
                Bounds = bounds,
                Grounded = grounded,
                IsCantilever = isCantilever
            });
        }

        // Propagate support across touching solid components via BFS
        var queue = new Queue<int>();
        for (int i = 0; i < nodes.Count; i++)
        {
            if (nodes[i].Grounded)
                queue.Enqueue(i);
        }

        while (queue.Count > 0)
        {
            int curIdx = queue.Dequeue();
            var cur = nodes[curIdx];
            var expanded = cur.Bounds;
            expanded.Expand(ContactTolerance * 2.0);

            for (int j = 0; j < nodes.Count; j++)
            {
                if (nodes[j].Grounded) continue;
                if (!expanded.Intersects(nodes[j].Bounds)) continue;

                if (AreMeshesTouching(cur.Mesh, cur.Tree, nodes[j].Mesh, nodes[j].Tree))
                {
                    nodes[j].Grounded = true;
                    queue.Enqueue(j);
                }
            }
        }

        var unsupported = new List<ComponentNode>();
        var groundedTrees = new List<(DMesh3 Mesh, DMeshAABBTree3 Tree)>();

        foreach (var n in nodes)
        {
            if (n.Grounded)
                groundedTrees.Add((n.Mesh, n.Tree));
            else
                unsupported.Add(n);
        }

        if (unsupported.Count == 0)
            return events;

        var addedRubble = new List<ComponentNode>();
        foreach (var node in unsupported)
        {
            double drop = ComputeDropDistance(node.Mesh, node.Bounds, groundedTrees, node.IsCantilever, world.Log);
            if (drop <= 0.04)
                continue;

            var meshBefore = new DMesh3(node.Mesh);
            AxisAlignedBox3d oldBounds = node.Bounds;
            MeshTransforms.Translate(node.Mesh, 0.0, -drop, 0.0);

            var damaged = new List<(string UnitId, int Damage)>();
            foreach (var unit in state.Units)
            {
                if (!unit.IsAlive) continue;
                double ux = unit.Position.X + 0.5;
                double uz = unit.Position.Z + 0.5;
                bool insideFootprint =
                    ux >= oldBounds.Min.x - 0.15 && ux <= oldBounds.Max.x + 0.15 &&
                    uz >= oldBounds.Min.z - 0.15 && uz <= oldBounds.Max.z + 0.15;

                if (!insideFootprint) continue;

                if (unit.WorldY >= oldBounds.Max.y - 0.35)
                {
                    int fallDmg = 2 + (int)Math.Ceiling(drop);
                    unit.Hp = Math.Max(0, unit.Hp - fallDmg);
                    if (unit.Archetype == UnitArchetype.Colossus)
                        unit.IsStaggered = true;
                    damaged.Add((unit.Id, fallDmg));
                    state.Emit(new FloatingTextEvent(new Vector3d(ux, unit.WorldY + 1.8, uz), $"FALL -{fallDmg}!", "red"));
                    state.Log($"{unit.Name} fell {drop:F1}m with collapsing {node.Material} (-{fallDmg} HP).");
                }
                else if (unit.WorldY <= oldBounds.Min.y + 0.25)
                {
                    int crushDmg = 3 + (int)Math.Ceiling(drop * 1.5);
                    unit.Hp = Math.Max(0, unit.Hp - crushDmg);
                    if (unit.Archetype == UnitArchetype.Colossus)
                    {
                        unit.IsStaggered = true;
                        state.Emit(new FloatingTextEvent(new Vector3d(ux, unit.WorldY + 2.4, uz), "STAGGERED!", "gold"));
                    }
                    damaged.Add((unit.Id, crushDmg));
                    state.Emit(new FloatingTextEvent(new Vector3d(ux, unit.WorldY + 1.8, uz), $"CRUSH -{crushDmg}!", "red"));
                    state.Log($"{unit.Name} was crushed by falling {node.Material} (-{crushDmg} HP)!");
                }
            }

            Vector3d centerAfter = node.Mesh.GetBounds().Center;
            events.Add(new FallEvent(node.Material, node.Mesh.TriangleCount, drop, centerAfter, damaged));
            state.CollapsesCount++;
            state.Emit(new ChunkFallEvent(node.Material, meshBefore, drop, centerAfter));
            state.Log($"Unsupported {node.Material} chunk ({node.Mesh.TriangleCount} tris) fell {drop:F2}m!");

            // Shatter large fallen Stone blocks into irregular closed-manifold rubble half-cover shards
            double fallenVol = TerrainMeshOps.ComputeSignedVolume(node.Mesh);
            if (node.Material == MaterialKind.Stone && drop > 0.6 && fallenVol > 1.2)
            {
                List<DMesh3> shards = TerrainMeshOps.ShatterIntoRubble(
                    node.Mesh,
                    shardCount: 3,
                    seed: state.Seed + state.TurnNumber + state.CollapsesCount,
                    log: world.Log);
                if (shards.Count > 1)
                {
                    var rng = new Random(state.Seed + state.CollapsesCount * 17);
                    node.ReplacedByShards = true;
                    for (int s = 0; s < shards.Count; s++)
                    {
                        DMesh3 shard = TerrainMeshOps.TagMaterialGroup(shards[s], MaterialKind.Stone);
                        double dx = (rng.NextDouble() - 0.5) * 0.55;
                        double dz = (rng.NextDouble() - 0.5) * 0.55;
                        MeshTransforms.Translate(shard, dx, 0.0, dz);
                        addedRubble.Add(new ComponentNode
                        {
                            Material = MaterialKind.Stone,
                            Mesh = shard,
                            Tree = new DMeshAABBTree3(shard, autoBuild: true),
                            Bounds = shard.CachedBounds,
                            Grounded = true
                        });
                    }
                    state.Emit(new RubbleShatterEvent(MaterialKind.Stone, shards.Count, centerAfter));
                    state.Emit(new FloatingTextEvent(centerAfter + new Vector3d(0, 1.3, 0), $"SHATTERED x{shards.Count}!", "orange"));
                }
            }
        }

        // Union dropped/sharded components back into grounded SolidTerrain via ExactMesh.Union
        var groundedParts = new List<DMesh3>(nodes.Count);
        var landedParts = new List<(DMesh3 Mesh, MaterialKind Material)>();
        foreach (var n in nodes)
        {
            if (n.ReplacedByShards || n.Mesh.TriangleCount == 0)
                continue;
            if (n.Grounded)
                groundedParts.Add(n.Mesh);
            else
                landedParts.Add((n.Mesh, n.Material));
        }
        foreach (var r in addedRubble)
        {
            if (r.Mesh.TriangleCount > 0)
                landedParts.Add((r.Mesh, r.Material));
        }

        DMesh3 solidResult = TerrainMeshOps.CombineComponents(groundedParts);
        foreach (var (partMesh, partMat) in landedParts)
        {
            DMesh3 taggedPart = TerrainMeshOps.TagMaterialGroup(partMesh, partMat);
            BooleanResult landUnionRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                solidResult,
                taggedPart,
                ExactMeshBoolean.Operations.Union,
                partMat,
                "Structural:LandUnion",
                world.Log,
                preserveTriangleGroups: true,
                groupOffsets: new[] { 0, 0 });
            if (landUnionRes.Success && landUnionRes.Mesh != null)
                solidResult = landUnionRes.Mesh;
            else
                solidResult = TerrainMeshOps.CombineComponents(new[] { solidResult, taggedPart });
        }
        world.SetSolidTerrain(solidResult);

        world.RebuildAllTrees();
        state.SnapAllUnitsToSurface();
        ElementalSimulation.CheckAndTriggerAqueductBreach(state);
        state.EvaluateVictoryDefeat();
        return events;
    }

    private static List<Vector3d> DetachCantileversInSolidTerrain(TerrainWorld world)
    {
        var detachedCenters = new List<Vector3d>();
        DMesh3 solid = world.SolidTerrain;
        if (!solid.HasTriangleGroups || solid.TriangleCount == 0)
            return detachedCenters;

        var visited = new HashSet<int>();
        var cutSlabs = new List<DMesh3>();

        foreach (int startTid in solid.TriangleIndices())
        {
            if (visited.Contains(startTid)) continue;
            MaterialKind mat = world.GetTriangleMaterial(startTid);
            if (mat is not (MaterialKind.Wood or MaterialKind.Stone))
                continue;

            int targetGroup = solid.GetTriangleGroup(startTid);
            var patchTris = new List<int>();
            var queue = new Queue<int>();
            visited.Add(startTid);
            queue.Enqueue(startTid);

            while (queue.Count > 0)
            {
                int cur = queue.Dequeue();
                patchTris.Add(cur);
                Index3i nbrs = solid.GetTriNeighbourTris(cur);
                for (int k = 0; k < 3; k++)
                {
                    int nTid = nbrs[k];
                    if (nTid == DMesh3.InvalidID || visited.Contains(nTid) || !solid.IsTriangle(nTid))
                        continue;
                    if (solid.GetTriangleGroup(nTid) == targetGroup)
                    {
                        visited.Add(nTid);
                        queue.Enqueue(nTid);
                    }
                }
            }

            if (patchTris.Count < 4)
                continue;

            AxisAlignedBox3d patchBounds = AxisAlignedBox3d.Empty;
            var patchTriSet = new HashSet<int>(patchTris);
            var patchVerts = new HashSet<int>();
            foreach (int tid in patchTris)
            {
                patchBounds.Contain(solid.GetTriBounds(tid));
                Index3i tri = solid.GetTriangle(tid);
                patchVerts.Add(tri.a);
                patchVerts.Add(tri.b);
                patchVerts.Add(tri.c);
            }

            double span = Math.Max(patchBounds.Width, patchBounds.Depth);
            if (patchBounds.Min.y <= 0.45 || span <= 2.5)
                continue;

            double supMinX = double.PositiveInfinity, supMaxX = double.NegativeInfinity;
            double supMinY = double.PositiveInfinity, supMaxY = double.NegativeInfinity;
            double supMinZ = double.PositiveInfinity, supMaxZ = double.NegativeInfinity;
            int supportVerts = 0;

            foreach (int vid in patchVerts)
            {
                bool touchesOtherMaterial = false;
                foreach (int vTid in solid.VtxTrianglesItr(vid))
                {
                    if (patchTriSet.Contains(vTid))
                        continue;
                    MaterialKind otherMat = world.GetTriangleMaterial(vTid);
                    if (otherMat == MaterialKind.Bedrock || otherMat == MaterialKind.Earth ||
                        (mat == MaterialKind.Stone && otherMat == MaterialKind.Wood))
                    {
                        touchesOtherMaterial = true;
                        break;
                    }
                }

                if (!touchesOtherMaterial)
                    continue;

                Vector3d v = solid.GetVertex(vid);
                supportVerts++;
                if (v.x < supMinX) supMinX = v.x;
                if (v.x > supMaxX) supMaxX = v.x;
                if (v.y < supMinY) supMinY = v.y;
                if (v.y > supMaxY) supMaxY = v.y;
                if (v.z < supMinZ) supMinZ = v.z;
                if (v.z > supMaxZ) supMaxZ = v.z;
            }

            if (supportVerts == 0)
                continue;

            Vector3d center = patchBounds.Center;
            double dx = center.x < supMinX ? supMinX - center.x : (center.x > supMaxX ? center.x - supMaxX : 0.0);
            double dz = center.z < supMinZ ? supMinZ - center.z : (center.z > supMaxZ ? center.z - supMaxZ : 0.0);
            double outsideDist = Math.Sqrt(dx * dx + dz * dz);
            if (outsideDist <= 0.22 * span)
                continue;

            // Construct a clean 0.10m neck-slice box right past the support contact so it detaches without grazing Earth/Bedrock
            DMesh3 neckCut;
            if (supMaxY - supMinY <= 0.08 &&
                supMaxY <= patchBounds.Min.y + 0.08 &&
                (supMaxX - supMinX > 0.25 || supMaxZ - supMinZ > 0.25))
            {
                // Flat bottom stilt/pier support (e.g. Stone Spire on single surviving corner stilt)
                neckCut = TerrainMeshOps.CreateBox(
                    supMinX - 0.04, supMaxY - 0.01, supMinZ - 0.04,
                    supMaxX + 0.04, supMaxY + 0.08, supMaxZ + 0.04);
            }
            else if (dx >= dz)
            {
                double sliceX0 = center.x >= supMaxX ? supMaxX + 0.01 : supMinX - 0.11;
                double sliceX1 = sliceX0 + 0.10;
                neckCut = TerrainMeshOps.CreateBox(
                    sliceX0, patchBounds.Min.y - 0.05, patchBounds.Min.z - 0.05,
                    sliceX1, patchBounds.Max.y + 0.05, patchBounds.Max.z + 0.05);
            }
            else
            {
                double sliceZ0 = center.z >= supMaxZ ? supMaxZ + 0.01 : supMinZ - 0.11;
                double sliceZ1 = sliceZ0 + 0.10;
                neckCut = TerrainMeshOps.CreateBox(
                    patchBounds.Min.x - 0.05, patchBounds.Min.y - 0.05, sliceZ0,
                    patchBounds.Max.x + 0.05, patchBounds.Max.y + 0.05, sliceZ1);
            }

            cutSlabs.Add(neckCut);
            detachedCenters.Add(center);
        }

        if (cutSlabs.Count == 0)
            return detachedCenters;

        DMesh3 cutter = TerrainMeshOps.UnionMany(cutSlabs, MaterialKind.Stone, "Structural:DetachCantileverEnv", world.Log);
        if (world.BedrockClipMesh.TriangleCount > 0)
        {
            BooleanResult clipRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                cutter, world.BedrockClipMesh, ExactMeshBoolean.Operations.Difference, MaterialKind.Stone, "Structural:ClipBedrock", world.Log);
            if (clipRes.Success && clipRes.Mesh != null)
                cutter = clipRes.Mesh;
        }
        if (cutter.TriangleCount > 0)
        {
            BooleanResult cutRes = TerrainMeshOps.ApplyBooleanWithComponentFilter(
                world.SolidTerrain,
                cutter,
                ExactMeshBoolean.Operations.Difference,
                MaterialKind.Stone,
                "Structural:DetachCantilever",
                world.Log,
                preserveTriangleGroups: true,
                groupOffsets: new[] { 0, TerrainMeshOps.CutterGroupSentinel });
            if (cutRes.Success && cutRes.Mesh != null)
                world.SetSolidTerrain(cutRes.Mesh);
        }

        return detachedCenters;
    }

    private static void ClassifyComponentGroups(
        DMesh3 mesh,
        out MaterialKind dominantMaterial,
        out bool hasBedrock,
        out bool hasIce)
    {
        hasBedrock = false;
        hasIce = false;
        dominantMaterial = MaterialKind.Earth;
        if (!mesh.HasTriangleGroups || mesh.TriangleCount == 0)
            return;

        Span<int> counts = stackalloc int[6];
        foreach (int tid in mesh.TriangleIndices())
        {
            int g = mesh.GetTriangleGroup(tid);
            if (g >= 0 && g < counts.Length)
                counts[g]++;
        }

        hasBedrock = counts[(int)MaterialKind.Bedrock] > 0;
        hasIce = counts[(int)MaterialKind.Ice] > 0;

        int bestCount = -1;
        foreach (MaterialKind m in new[] { MaterialKind.Bedrock, MaterialKind.Stone, MaterialKind.Wood, MaterialKind.Earth, MaterialKind.Ice })
        {
            if (counts[(int)m] > bestCount)
            {
                bestCount = counts[(int)m];
                dominantMaterial = m;
            }
        }
    }

    private static bool AreMeshesTouching(
        DMesh3 meshA,
        DMeshAABBTree3 treeA,
        DMesh3 meshB,
        DMeshAABBTree3 treeB,
        double tolerance = ContactTolerance)
    {
        if (treeA.TestIntersection(treeB))
            return true;

        treeA.FindNearestTriangles(treeB, null, out double dist, max_dist: tolerance * 1.5);
        return dist <= tolerance;
    }

    private static double ComputeDropDistance(
        DMesh3 comp,
        AxisAlignedBox3d bounds,
        List<(DMesh3 Mesh, DMeshAABBTree3 Tree)> groundedTrees,
        bool isCantilever,
        GeometryLog? log = null)
    {
        double maxDrop = Math.Max(0.0, bounds.Min.y - (-2.0));
        if (maxDrop <= 0.04)
            return maxDrop;

        if (!isCantilever)
        {
            var sweptBounds = new AxisAlignedBox3d(
                new Vector3d(bounds.Min.x - 0.1, bounds.Min.y - maxDrop - 0.1, bounds.Min.z - 0.1),
                new Vector3d(bounds.Max.x + 0.1, bounds.Max.y + 0.1, bounds.Max.z + 0.1));

            var overlappingObstacles = new List<DMesh3>();
            foreach (var (mesh, _) in groundedTrees)
            {
                if (mesh.TriangleCount > 0 && mesh.CachedBounds.Intersects(sweptBounds))
                    overlappingObstacles.Add(mesh);
            }

            if (overlappingObstacles.Count > 0)
            {
                DMesh3 obs = overlappingObstacles.Count == 1
                    ? overlappingObstacles[0]
                    : TerrainMeshOps.CombineComponents(overlappingObstacles);
                double swept = TerrainAnalysis.ComputeSweptDropDistance(comp, obs, maxDrop, log);
                if (double.IsFinite(swept) && swept > 0.04 && swept <= maxDrop)
                    return swept;
            }
        }

        double minDrop = double.PositiveInfinity;
        var sampleOrigins = new List<Vector3d>();

        // Sample bottom vertices
        foreach (int vid in comp.VertexIndices())
        {
            Vector3d v = comp.GetVertex(vid);
            if (v.y <= bounds.Min.y + 0.20)
                sampleOrigins.Add(new Vector3d(v.x, v.y - 0.002, v.z));
        }

        // Also sample grid points across the footprint at bounds.Min.y
        double stepX = Math.Max(0.4, bounds.Width / 4.0);
        double stepZ = Math.Max(0.4, bounds.Depth / 4.0);
        for (double x = bounds.Min.x + 0.1; x <= bounds.Max.x - 0.1; x += stepX)
        {
            for (double z = bounds.Min.z + 0.1; z <= bounds.Max.z - 0.1; z += stepZ)
            {
                sampleOrigins.Add(new Vector3d(x, bounds.Min.y - 0.002, z));
            }
        }

        var down = new Vector3d(0, -1, 0);
        foreach (var orig in sampleOrigins)
        {
            var ray = new Ray3d(orig, down);
            foreach (var (mesh, tree) in groundedTrees)
            {
                int tid = tree.FindNearestHitTriangle(ray, 30.0);
                if (tid == DMesh3.InvalidID) continue;
                var intr = MeshQueries.TriangleIntersection(mesh, tid, ray);
                double trueGap = intr.RayParameter + 0.002;
                if (intr.RayParameter >= 0.0 && trueGap < minDrop)
                    minDrop = trueGap;
            }
        }

        if (double.IsInfinity(minDrop))
            return maxDrop;

        return Math.Max(0.0, minDrop);
    }
}
