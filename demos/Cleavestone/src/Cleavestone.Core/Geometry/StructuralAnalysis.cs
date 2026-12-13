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

        DMesh3 bedrock = world.Meshes[MaterialKind.Bedrock];
        var bedrockTree = world.Trees[MaterialKind.Bedrock];
        DMesh3 water = world.Meshes[MaterialKind.Water];
        var waterTree = world.Trees[MaterialKind.Water];

        var nodes = new List<ComponentNode>();
        foreach (MaterialKind mat in new[] { MaterialKind.Earth, MaterialKind.Wood, MaterialKind.Stone, MaterialKind.Ice })
        {
            DMesh3 matMesh = world.Meshes[mat];
            if (matMesh.TriangleCount == 0)
                continue;

            DMesh3[] comps = MeshConnectedComponents.Separate(matMesh);
            foreach (var comp in comps)
            {
                if (comp.TriangleCount == 0) continue;
                var tree = new DMeshAABBTree3(comp, autoBuild: true);
                var bounds = comp.CachedBounds;
                bool grounded = bedrock.TriangleCount > 0 && AreMeshesTouching(comp, tree, bedrock, bedrockTree);

                // Ice floats on water
                if (!grounded && mat == MaterialKind.Ice && water.TriangleCount > 0)
                {
                    if (AreMeshesTouching(comp, tree, water, waterTree, tolerance: 0.12))
                        grounded = true;
                }

                nodes.Add(new ComponentNode
                {
                    Material = mat,
                    Mesh = comp,
                    Tree = tree,
                    Bounds = bounds,
                    Grounded = grounded
                });
            }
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

        // Cantilever / overhang check: elevated spans whose XZ centroid falls well outside their support base topple
        for (int i = 0; i < nodes.Count; i++)
        {
            var node = nodes[i];
            if (!node.Grounded) continue;
            if (node.Material is not (MaterialKind.Wood or MaterialKind.Stone)) continue;
            double span = Math.Max(node.Bounds.Width, node.Bounds.Depth);
            if (node.Bounds.Min.y <= 0.45 || span <= 2.5) continue;

            if (IsCantileverUnstable(node, i, nodes, bedrock, bedrockTree))
            {
                node.Grounded = false;
                node.IsCantilever = true;
            }
        }

        var unsupported = new List<ComponentNode>();
        var groundedTrees = new List<(DMesh3 Mesh, DMeshAABBTree3 Tree)>();
        if (bedrock.TriangleCount > 0)
            groundedTrees.Add((bedrock, bedrockTree));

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
                    // Riding on top of falling component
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
                    // Crushed beneath falling component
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
                        DMesh3 shard = shards[s];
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

        // Recombine per material and rebuild spatial trees
        foreach (MaterialKind mat in new[] { MaterialKind.Earth, MaterialKind.Wood, MaterialKind.Stone, MaterialKind.Ice })
        {
            var matComps = new List<DMesh3>();
            foreach (var n in nodes)
            {
                if (n.Material == mat && !n.ReplacedByShards && n.Mesh.TriangleCount > 0)
                    matComps.Add(n.Mesh);
            }
            foreach (var r in addedRubble)
            {
                if (r.Material == mat && r.Mesh.TriangleCount > 0)
                    matComps.Add(r.Mesh);
            }
            world.SetMesh(mat, TerrainMeshOps.CombineComponents(matComps));
        }

        world.RebuildAllTrees();
        state.SnapAllUnitsToSurface();
        ElementalSimulation.CheckAndTriggerAqueductBreach(state);
        state.EvaluateVictoryDefeat();
        return events;
    }

    private static bool IsCantileverUnstable(
        ComponentNode node,
        int selfIndex,
        List<ComponentNode> allNodes,
        DMesh3 bedrock,
        DMeshAABBTree3 bedrockTree)
    {
        var supportTrees = new List<(DMesh3 Mesh, DMeshAABBTree3 Tree)>();
        if (bedrock.TriangleCount > 0)
            supportTrees.Add((bedrock, bedrockTree));

        var expanded = node.Bounds;
        expanded.Expand(0.18);
        for (int j = 0; j < allNodes.Count; j++)
        {
            if (j == selfIndex || !allNodes[j].Grounded) continue;
            if (!expanded.Intersects(allNodes[j].Bounds)) continue;
            supportTrees.Add((allNodes[j].Mesh, allNodes[j].Tree));
        }

        double supMinX = double.PositiveInfinity, supMaxX = double.NegativeInfinity;
        double supMinZ = double.PositiveInfinity, supMaxZ = double.NegativeInfinity;
        int supportVerts = 0;

        foreach (int vid in node.Mesh.VertexIndices())
        {
            Vector3d v = node.Mesh.GetVertex(vid);
            bool nearSupport = false;
            foreach (var (sMesh, sTree) in supportTrees)
            {
                if (sTree.IsInside(v))
                {
                    nearSupport = true;
                    break;
                }
                int tid = sTree.FindNearestTriangle(v, ContactTolerance + 0.02);
                if (tid != DMesh3.InvalidID && MeshQueries.TriangleDistance(sMesh, tid, v).Get() <= ContactTolerance)
                {
                    nearSupport = true;
                    break;
                }
            }

            if (nearSupport)
            {
                supportVerts++;
                if (v.x < supMinX) supMinX = v.x;
                if (v.x > supMaxX) supMaxX = v.x;
                if (v.z < supMinZ) supMinZ = v.z;
                if (v.z > supMaxZ) supMaxZ = v.z;
            }
        }

        if (supportVerts == 0)
            return true;

        Vector3d center = node.Bounds.Center;
        double dx = center.x < supMinX ? supMinX - center.x : (center.x > supMaxX ? center.x - supMaxX : 0.0);
        double dz = center.z < supMinZ ? supMinZ - center.z : (center.z > supMaxZ ? center.z - supMaxZ : 0.0);
        double outsideDist = Math.Sqrt(dx * dx + dz * dz);
        double span = Math.Max(node.Bounds.Width, node.Bounds.Depth);

        return outsideDist > 0.22 * span;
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
