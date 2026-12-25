using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

namespace Cleavestone.Core.Geometry;

public enum RampFacing
{
    PosX = 0,
    NegX = 1,
    PosZ = 2,
    NegZ = 3
}

public enum BooleanResultStatus
{
    Success = 0,
    RepairedSuccess = 1,
    BooleanFailed = 2,
    RepairFailed = 3,
    UncleanResult = 4
}

public sealed record BooleanResult(
    BooleanResultStatus Status,
    DMesh3? Mesh,
    string ErrorMessage = "",
    bool UsedRobustRepair = false)
{
    public bool Success => Status is BooleanResultStatus.Success or BooleanResultStatus.RepairedSuccess;
}

public static class TerrainMeshOps
{
    public const int CutterGroupSentinel = 1000;

    /// <summary>
    /// Returns a copy of <paramref name="mesh"/> with TriangleGroups enabled and every triangle tagged with <paramref name="material"/>.
    /// </summary>
    public static DMesh3 TagMaterialGroup(DMesh3 mesh, MaterialKind material)
    {
        var copy = new DMesh3(mesh);
        if (!copy.HasTriangleGroups)
            copy.EnableTriangleGroups((int)material);
        int gid = (int)material;
        foreach (int tid in copy.TriangleIndices())
            copy.SetTriangleGroup(tid, gid);
        return copy;
    }

    public static void SetAllTriangleGroups(DMesh3 mesh, MaterialKind material)
    {
        if (!mesh.HasTriangleGroups)
            mesh.EnableTriangleGroups((int)material);
        int gid = (int)material;
        foreach (int tid in mesh.TriangleIndices())
            mesh.SetTriangleGroup(tid, gid);
    }
    private static readonly System.Threading.AsyncLocal<Func<DMesh3, DMesh3, ExactMeshBoolean.Operations, MaterialKind, string, BooleanResult?>?> _testBooleanHook = new();
    private static readonly System.Threading.AsyncLocal<Func<DMesh3, string>?> _testNotCleanReasonHook = new();

    /// <summary>
    /// Optional per-async-flow test hook to simulate a failing or unclean boolean without modifying geometry3Sharp.
    /// Always reset to null in a finally block after the test.
    /// </summary>
    public static Func<DMesh3, DMesh3, ExactMeshBoolean.Operations, MaterialKind, string, BooleanResult?>? TestBooleanHook
    {
        get => _testBooleanHook.Value;
        set => _testBooleanHook.Value = value;
    }

    /// <summary>
    /// Optional per-async-flow test hook to override post-boolean cleanliness validation (e.g., inject an unclean repair result).
    /// Always reset to null in a finally block after the test.
    /// </summary>
    public static Func<DMesh3, string>? TestNotCleanReasonHook
    {
        get => _testNotCleanReasonHook.Value;
        set => _testNotCleanReasonHook.Value = value;
    }
    public static DMesh3 CreateBox(double minX, double minY, double minZ, double maxX, double maxY, double maxZ)
    {
        var center = new Vector3d((minX + maxX) * 0.5, (minY + maxY) * 0.5, (minZ + maxZ) * 0.5);
        var extent = new Vector3d((maxX - minX) * 0.5, (maxY - minY) * 0.5, (maxZ - minZ) * 0.5);
        return new TrivialBox3Generator
        {
            Box = new Box3d(center, extent),
            NoSharedVertices = false
        }.Generate().MakeDMesh();
    }

    public static DMesh3 CreateSphere(Vector3d center, double radius, int edgeVertices = 5)
    {
        return new Sphere3Generator_NormalizedCube
        {
            Box = new Box3d(center, Vector3d.One),
            Radius = radius,
            EdgeVertices = edgeVertices,
            NoSharedVertices = false
        }.Generate().MakeDMesh();
    }

    public static DMesh3 CreateFacetedRock(Vector3d center, double radius, int seed = 7)
    {
        DMesh3 sphere = CreateSphere(center, radius, edgeVertices: 3);
        foreach (int vid in sphere.VertexIndices())
        {
            Vector3d d = sphere.GetVertex(vid) - center;
            double len = d.Length;
            if (len < 1e-8) continue;
            d /= len;
            double h = Math.Sin(d.x * (12.9898 + seed) + d.y * 78.233 + d.z * 37.719) * 43758.5453;
            double frac = h - Math.Floor(h);
            double scale = 0.84 + 0.28 * frac;
            sphere.SetVertex(vid, center + d * (radius * scale));
        }
        return sphere;
    }

    /// <summary>
    /// Creates a closed, manifold triangular-prism ramp rising from minY to maxY in the specified direction.
    /// </summary>
    public static DMesh3 CreateWedgeRamp(
        double minX, double minY, double minZ,
        double maxX, double maxY, double maxZ,
        RampFacing facing)
    {
        var mesh = new DMesh3();
        int b00 = mesh.AppendVertex(new Vector3d(minX, minY, minZ));
        int b10 = mesh.AppendVertex(new Vector3d(maxX, minY, minZ));
        int b11 = mesh.AppendVertex(new Vector3d(maxX, minY, maxZ));
        int b01 = mesh.AppendVertex(new Vector3d(minX, minY, maxZ));

        // Bottom face (-Y normal)
        mesh.AppendTriangle(b00, b10, b11);
        mesh.AppendTriangle(b00, b11, b01);

        switch (facing)
        {
            case RampFacing.PosX:
            {
                int t10 = mesh.AppendVertex(new Vector3d(maxX, maxY, minZ));
                int t11 = mesh.AppendVertex(new Vector3d(maxX, maxY, maxZ));
                mesh.AppendTriangle(b10, t10, t11);
                mesh.AppendTriangle(b10, t11, b11);
                mesh.AppendTriangle(b00, b01, t11);
                mesh.AppendTriangle(b00, t11, t10);
                mesh.AppendTriangle(b00, t10, b10);
                mesh.AppendTriangle(b01, b11, t11);
                break;
            }
            case RampFacing.NegX:
            {
                int t00 = mesh.AppendVertex(new Vector3d(minX, maxY, minZ));
                int t01 = mesh.AppendVertex(new Vector3d(minX, maxY, maxZ));
                mesh.AppendTriangle(b01, t01, t00);
                mesh.AppendTriangle(b01, t00, b00);
                mesh.AppendTriangle(b11, b10, t00);
                mesh.AppendTriangle(b11, t00, t01);
                mesh.AppendTriangle(b10, b00, t00);
                mesh.AppendTriangle(b11, t01, b01);
                break;
            }
            case RampFacing.PosZ:
            {
                int t01 = mesh.AppendVertex(new Vector3d(minX, maxY, maxZ));
                int t11 = mesh.AppendVertex(new Vector3d(maxX, maxY, maxZ));
                mesh.AppendTriangle(b11, t11, t01);
                mesh.AppendTriangle(b11, t01, b01);
                mesh.AppendTriangle(b10, b00, t01);
                mesh.AppendTriangle(b10, t01, t11);
                mesh.AppendTriangle(b00, b01, t01);
                mesh.AppendTriangle(b10, t11, b11);
                break;
            }
            case RampFacing.NegZ:
            {
                int t00 = mesh.AppendVertex(new Vector3d(minX, maxY, minZ));
                int t10 = mesh.AppendVertex(new Vector3d(maxX, maxY, minZ));
                mesh.AppendTriangle(b00, t00, t10);
                mesh.AppendTriangle(b00, t10, b10);
                mesh.AppendTriangle(b01, b11, t10);
                mesh.AppendTriangle(b01, t10, t00);
                mesh.AppendTriangle(b00, b01, t00);
                mesh.AppendTriangle(b10, t10, b11);
                break;
            }
            default:
                throw new ArgumentOutOfRangeException(nameof(facing), facing, null);
        }

        return mesh;
    }

    public static DMesh3 CombineComponents(IEnumerable<DMesh3> meshes)
    {
        var list = meshes.Where(m => m != null && m.TriangleCount > 0).ToList();
        var combined = new DMesh3();
        if (list.Count == 0)
            return combined;

        if (list.Any(m => m.HasTriangleGroups))
            combined.EnableTriangleGroups(0);

        var editor = new MeshEditor(combined);
        foreach (var m in list)
            editor.AppendMesh(m);

        return combined;
    }

    public static double ComputeSignedVolume(DMesh3? mesh)
    {
        if (mesh == null || mesh.TriangleCount == 0)
            return 0.0;
        return MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x;
    }

    public static BooleanResult ApplyBooleanWithComponentFilter(
        DMesh3? target,
        DMesh3 tool,
        ExactMeshBoolean.Operations operation,
        MaterialKind material,
        string operationName,
        GeometryLog? log,
        bool preserveTriangleGroups = false,
        int[]? groupOffsets = null)
    {
        if (tool.TriangleCount == 0)
            return new BooleanResult(BooleanResultStatus.Success, target != null ? new DMesh3(target) : new DMesh3());

        if (target == null || target.TriangleCount == 0)
        {
            if (operation != ExactMeshBoolean.Operations.Union)
                return new BooleanResult(BooleanResultStatus.Success, new DMesh3());

            DMesh3 initial = preserveTriangleGroups && !tool.HasTriangleGroups
                ? TagMaterialGroup(tool, material)
                : new DMesh3(tool);
            return new BooleanResult(BooleanResultStatus.Success, initial);
        }

        AxisAlignedBox3d toolBounds = tool.CachedBounds;
        toolBounds.Expand(1e-3);

        DMesh3[] components = MeshConnectedComponents.Separate(target);
        var untouched = new List<DMesh3>();
        var overlapping = new List<DMesh3>();

        foreach (var comp in components)
        {
            if (comp.TriangleCount == 0) continue;
            if (comp.CachedBounds.Intersects(toolBounds))
                overlapping.Add(comp);
            else
                untouched.Add(comp);
        }

        if (overlapping.Count == 0)
        {
            if (operation == ExactMeshBoolean.Operations.Union)
            {
                DMesh3 taggedTool = preserveTriangleGroups && !tool.HasTriangleGroups
                    ? TagMaterialGroup(tool, material)
                    : new DMesh3(tool);
                untouched.Add(taggedTool);
                return new BooleanResult(BooleanResultStatus.Success, CombineComponents(untouched));
            }
            if (operation == ExactMeshBoolean.Operations.Intersection)
            {
                return new BooleanResult(BooleanResultStatus.Success, new DMesh3());
            }
            // Difference with no overlap leaves target unchanged
            return new BooleanResult(BooleanResultStatus.Success, new DMesh3(target));
        }

        DMesh3 activeTarget = overlapping.Count == 1
            ? overlapping[0]
            : CombineComponents(overlapping);

        BooleanResult boolRes = ExecuteExactBoolean(
            activeTarget,
            tool,
            operation,
            material,
            operationName,
            log,
            preserveTriangleGroups,
            groupOffsets);

        if (!boolRes.Success || boolRes.Mesh == null)
            return boolRes;

        if (operation == ExactMeshBoolean.Operations.Intersection)
            return boolRes;

        if (untouched.Count == 0)
            return boolRes;

        untouched.Add(boolRes.Mesh);
        return new BooleanResult(boolRes.Status, CombineComponents(untouched), boolRes.ErrorMessage, boolRes.UsedRobustRepair);
    }

    public static BooleanResult ExecuteExactBoolean(
        DMesh3 meshA,
        DMesh3 meshB,
        ExactMeshBoolean.Operations operation,
        MaterialKind material,
        string operationName,
        GeometryLog? log,
        bool preserveTriangleGroups = false,
        int[]? groupOffsets = null)
    {
        int trisA = meshA.TriangleCount;
        int trisB = meshB.TriangleCount;

        if (TestBooleanHook != null)
        {
            BooleanResult? injected = TestBooleanHook(meshA, meshB, operation, material, operationName);
            if (injected != null)
            {
                log?.Record(
                    operationName,
                    material,
                    trisA,
                    trisB,
                    injected.Mesh?.TriangleCount ?? 0,
                    0.0,
                    injected.Status.ToString(),
                    injected.Success,
                    injected.ErrorMessage,
                    injected.UsedRobustRepair);
                return injected;
            }
        }

        var sw = Stopwatch.StartNew();
        var op = new ExactMeshBoolean(meshA, meshB, operation)
        {
            SafeRounding = true,
            PreserveTriangleGroups = preserveTriangleGroups,
            GroupOffsets = groupOffsets
        };
        bool computed = op.Compute();
        sw.Stop();

        DMesh3? result = computed ? op.Result : null;
        if (!computed || result == null)
        {
            string failMsg = $"ExactMeshBoolean failed ({op.Status})";
            log?.Record(
                operationName,
                material,
                trisA,
                trisB,
                0,
                sw.Elapsed.TotalMilliseconds,
                op.Status.ToString(),
                false,
                failMsg,
                false);
            return new BooleanResult(BooleanResultStatus.BooleanFailed, null, failMsg);
        }

        if (preserveTriangleGroups && operation == ExactMeshBoolean.Operations.Difference && groupOffsets != null && result.HasTriangleGroups)
        {
            AssignCutterFaceMaterials(result, material);
        }

        string cleanReason = CheckMeshCleanliness(result);
        if (op.RoundingClean && string.IsNullOrEmpty(cleanReason))
        {
            log?.Record(
                operationName,
                material,
                trisA,
                trisB,
                result.TriangleCount,
                sw.Elapsed.TotalMilliseconds,
                op.Status.ToString(),
                true,
                "",
                false);
            return new BooleanResult(BooleanResultStatus.Success, result);
        }

        if (result.TriangleCount > 0)
        {
            DMesh3 preRepairRef = result;
            var repair = new MeshRobustRepair(new DMesh3(result)) { WrapInput = MeshRobustRepair.InputWraps.None };
            if (repair.Apply() && repair.Mesh != null)
            {
                DMesh3 repaired = repair.Mesh;
                if (preserveTriangleGroups && !repaired.HasTriangleGroups && preRepairRef.HasTriangleGroups)
                    RestoreTriangleGroupsFromReference(repaired, preRepairRef);

                string postClean = CheckMeshCleanliness(repaired);
                if (!string.IsNullOrEmpty(postClean))
                {
                    string uncleanMsg = $"Repair left unclean mesh: {postClean}";
                    log?.Record(
                        operationName,
                        material,
                        trisA,
                        trisB,
                        repaired.TriangleCount,
                        sw.Elapsed.TotalMilliseconds,
                        BooleanResultStatus.UncleanResult.ToString(),
                        false,
                        uncleanMsg,
                        true);
                    return new BooleanResult(BooleanResultStatus.UncleanResult, null, uncleanMsg, UsedRobustRepair: true);
                }

                log?.Record(
                    operationName,
                    material,
                    trisA,
                    trisB,
                    repaired.TriangleCount,
                    sw.Elapsed.TotalMilliseconds,
                    BooleanResultStatus.RepairedSuccess.ToString(),
                    true,
                    "",
                    true);
                return new BooleanResult(BooleanResultStatus.RepairedSuccess, repaired, "", UsedRobustRepair: true);
            }
        }

        string repairFailMsg = string.IsNullOrEmpty(cleanReason)
            ? $"Rounding unclean and MeshRobustRepair failed ({op.Status})"
            : $"MeshRobustRepair failed: {cleanReason}";
        log?.Record(
            operationName,
            material,
            trisA,
            trisB,
            result.TriangleCount,
            sw.Elapsed.TotalMilliseconds,
            BooleanResultStatus.RepairFailed.ToString(),
            false,
            repairFailMsg,
            true);
        return new BooleanResult(BooleanResultStatus.RepairFailed, null, repairFailMsg, UsedRobustRepair: true);
    }

    private static void AssignCutterFaceMaterials(DMesh3 mesh, MaterialKind fallbackMaterial)
    {
        if (!mesh.HasTriangleGroups || mesh.TriangleCount == 0)
            return;

        var queue = new Queue<int>();
        foreach (int tid in mesh.TriangleIndices())
        {
            int g = mesh.GetTriangleGroup(tid);
            if (g < CutterGroupSentinel)
                queue.Enqueue(tid);
        }

        while (queue.Count > 0)
        {
            int cur = queue.Dequeue();
            int curGroup = mesh.GetTriangleGroup(cur);
            Index3i nbrs = mesh.GetTriNeighbourTris(cur);
            for (int k = 0; k < 3; k++)
            {
                int nTid = nbrs[k];
                if (nTid == DMesh3.InvalidID || !mesh.IsTriangle(nTid)) continue;
                int ng = mesh.GetTriangleGroup(nTid);
                if (ng >= CutterGroupSentinel)
                {
                    mesh.SetTriangleGroup(nTid, curGroup);
                    queue.Enqueue(nTid);
                }
            }
        }

        int fallback = (int)fallbackMaterial;
        foreach (int tid in mesh.TriangleIndices())
        {
            if (mesh.GetTriangleGroup(tid) >= CutterGroupSentinel)
                mesh.SetTriangleGroup(tid, fallback);
        }
    }

    private static void RestoreTriangleGroupsFromReference(DMesh3 target, DMesh3 reference)
    {
        if (!reference.HasTriangleGroups || reference.TriangleCount == 0)
            return;

        target.EnableTriangleGroups(0);
        var tree = new DMeshAABBTree3(reference, autoBuild: true);
        foreach (int tid in target.TriangleIndices())
        {
            Vector3d c = target.GetTriCentroid(tid);
            int refTid = tree.FindNearestTriangle(c);
            if (refTid != DMesh3.InvalidID)
                target.SetTriangleGroup(tid, reference.GetTriangleGroup(refTid));
        }
    }

    private static string CheckMeshCleanliness(DMesh3 mesh)
    {
        if (TestNotCleanReasonHook != null)
        {
            string injected = TestNotCleanReasonHook(mesh);
            if (!string.IsNullOrEmpty(injected))
                return injected;
        }
        return mesh.TriangleCount > 0
            ? MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true)
            : "";
    }

    public static BooleanResult TryUnionMany(
        IReadOnlyList<DMesh3> meshes,
        MaterialKind material,
        string operationName,
        GeometryLog? log,
        bool preserveTriangleGroups = false,
        int[]? groupOffsets = null)
    {
        if (meshes.Count == 0) return new BooleanResult(BooleanResultStatus.Success, new DMesh3());
        if (meshes.Count == 1)
        {
            DMesh3 single = preserveTriangleGroups && !meshes[0].HasTriangleGroups
                ? TagMaterialGroup(meshes[0], material)
                : new DMesh3(meshes[0]);
            return new BooleanResult(BooleanResultStatus.Success, single);
        }

        if (TestBooleanHook != null)
        {
            BooleanResult? injected = TestBooleanHook(meshes[0], meshes[1], ExactMeshBoolean.Operations.Union, material, operationName);
            if (injected != null)
            {
                log?.Record(
                    operationName,
                    material,
                    meshes.Sum(m => m.TriangleCount),
                    0,
                    injected.Mesh?.TriangleCount ?? 0,
                    0.0,
                    injected.Status.ToString(),
                    injected.Success,
                    injected.ErrorMessage,
                    injected.UsedRobustRepair);
                return injected;
            }
        }

        ExactMesh expr = ExactMesh.FromDMesh(meshes[0]);
        for (int i = 1; i < meshes.Count; i++)
            expr = expr.Union(ExactMesh.FromDMesh(meshes[i]));

        return EvaluateLazyExactChainResult(expr, material, operationName, log, preserveTriangleGroups, groupOffsets);
    }

    public static DMesh3 UnionMany(
        IReadOnlyList<DMesh3> meshes,
        MaterialKind material,
        string operationName,
        GeometryLog? log,
        bool preserveTriangleGroups = false,
        int[]? groupOffsets = null)
    {
        BooleanResult res = TryUnionMany(meshes, material, operationName, log, preserveTriangleGroups, groupOffsets);
        if (!res.Success || res.Mesh == null)
            throw new InvalidOperationException($"{operationName} failed: {res.ErrorMessage}");
        return res.Mesh;
    }

    public static DMesh3 UnionMultiMaterialExactChain(
        IReadOnlyList<(DMesh3 Mesh, MaterialKind Material)> parts,
        string operationName,
        GeometryLog? log)
    {
        var nonEmpty = parts.Where(p => p.Mesh != null && p.Mesh.TriangleCount > 0).ToList();
        if (nonEmpty.Count == 0)
            return new DMesh3();

        if (nonEmpty.Count == 1)
            return TagMaterialGroup(nonEmpty[0].Mesh, nonEmpty[0].Material);

        DMesh3 CloneWithoutGroups(DMesh3 src)
        {
            var copy = new DMesh3(src);
            if (copy.HasTriangleGroups)
                copy.DiscardTriangleGroups();
            return copy;
        }

        int[] groupOffsets = nonEmpty.Select(p => (int)p.Material).ToArray();
        ExactMesh expr = ExactMesh.FromDMesh(CloneWithoutGroups(nonEmpty[0].Mesh));
        for (int i = 1; i < nonEmpty.Count; i++)
            expr = expr.Union(ExactMesh.FromDMesh(CloneWithoutGroups(nonEmpty[i].Mesh)));

        return EvaluateLazyExactChain(
            expr,
            nonEmpty[0].Material,
            operationName,
            log,
            preserveTriangleGroups: true,
            groupOffsets: groupOffsets);
    }

    public static BooleanResult EvaluateLazyExactChainResult(
        ExactMesh expression,
        MaterialKind material,
        string operationName,
        GeometryLog? log,
        bool preserveTriangleGroups = false,
        int[]? groupOffsets = null)
    {
        var sw = Stopwatch.StartNew();
        ExactMeshBoolean op = expression.ToBoolean();
        op.SafeRounding = true;
        op.PreserveTriangleGroups = preserveTriangleGroups;
        if (groupOffsets != null)
            op.GroupOffsets = groupOffsets;
        bool computed = op.Compute();
        sw.Stop();

        int inputTris = 0;
        foreach (var src in expression.Sources)
            inputTris += src.TriangleCount;

        DMesh3? result = computed ? op.Result : null;
        if (!computed || result == null)
        {
            string failMsg = $"ExactMesh chain failed ({op.Status})";
            log?.Record(operationName, material, inputTris, 0, 0, sw.Elapsed.TotalMilliseconds, op.Status.ToString(), false, failMsg, false);
            return new BooleanResult(BooleanResultStatus.BooleanFailed, null, failMsg);
        }

        if (preserveTriangleGroups && !result.HasTriangleGroups)
            SetAllTriangleGroups(result, material);

        string cleanReason = CheckMeshCleanliness(result);
        if (op.RoundingClean && string.IsNullOrEmpty(cleanReason))
        {
            log?.Record(operationName, material, inputTris, 0, result.TriangleCount, sw.Elapsed.TotalMilliseconds, op.Status.ToString(), true, "", false);
            return new BooleanResult(BooleanResultStatus.Success, result);
        }

        if (result.TriangleCount > 0)
        {
            DMesh3 preRepairRef = result;
            var repair = new MeshRobustRepair(new DMesh3(result)) { WrapInput = MeshRobustRepair.InputWraps.None };
            if (repair.Apply() && repair.Mesh != null)
            {
                DMesh3 repaired = repair.Mesh;
                if (preserveTriangleGroups && !repaired.HasTriangleGroups && preRepairRef.HasTriangleGroups)
                    RestoreTriangleGroupsFromReference(repaired, preRepairRef);

                string postClean = CheckMeshCleanliness(repaired);
                if (!string.IsNullOrEmpty(postClean))
                {
                    string uncleanMsg = $"LazyExactChain repair left unclean mesh: {postClean}";
                    log?.Record(operationName, material, inputTris, 0, repaired.TriangleCount, sw.Elapsed.TotalMilliseconds, BooleanResultStatus.UncleanResult.ToString(), false, uncleanMsg, true);
                    return new BooleanResult(BooleanResultStatus.UncleanResult, null, uncleanMsg, UsedRobustRepair: true);
                }

                log?.Record(operationName, material, inputTris, 0, repaired.TriangleCount, sw.Elapsed.TotalMilliseconds, BooleanResultStatus.RepairedSuccess.ToString(), true, "", true);
                return new BooleanResult(BooleanResultStatus.RepairedSuccess, repaired, "", UsedRobustRepair: true);
            }
        }

        string repairFailMsg = $"LazyExactChain repair failed: {cleanReason}";
        log?.Record(operationName, material, inputTris, 0, result.TriangleCount, sw.Elapsed.TotalMilliseconds, BooleanResultStatus.RepairFailed.ToString(), false, repairFailMsg, true);
        return new BooleanResult(BooleanResultStatus.RepairFailed, null, repairFailMsg, UsedRobustRepair: true);
    }

    public static DMesh3 EvaluateLazyExactChain(
        ExactMesh expression,
        MaterialKind material,
        string operationName,
        GeometryLog? log,
        bool preserveTriangleGroups = false,
        int[]? groupOffsets = null)
    {
        BooleanResult res = EvaluateLazyExactChainResult(expression, material, operationName, log, preserveTriangleGroups, groupOffsets);
        if (!res.Success || res.Mesh == null)
            throw new InvalidOperationException($"{operationName} failed: {res.ErrorMessage}");
        return res.Mesh;
    }

    public static DMesh3 ImprintSurfacePatch(
        DMesh3 target,
        DMesh3 cutter,
        MaterialKind material,
        string operationName,
        GeometryLog? log,
        double normalLift = 0.018)
    {
        if (target.TriangleCount == 0 || cutter.TriangleCount == 0)
            return new DMesh3();

        AxisAlignedBox3d cutterBounds = cutter.CachedBounds;
        cutterBounds.Expand(1e-3);

        DMesh3[] components = MeshConnectedComponents.Separate(target);
        var active = new List<DMesh3>();
        foreach (var comp in components)
        {
            if (comp.TriangleCount > 0 && comp.CachedBounds.Intersects(cutterBounds))
                active.Add(comp);
        }
        if (active.Count == 0)
            return new DMesh3();

        DMesh3 subTarget = active.Count == 1 ? active[0] : CombineComponents(active);
        var sw = Stopwatch.StartNew();
        var imprint = new ExactMeshImprint
        {
            Target = subTarget,
            Cutter = cutter,
            SafeRounding = true
        };
        bool computed = imprint.Compute();
        sw.Stop();

        log?.Record(
            operationName,
            material,
            subTarget.TriangleCount,
            cutter.TriangleCount,
            computed && imprint.Result != null ? imprint.Result.TriangleCount : 0,
            sw.Elapsed.TotalMilliseconds,
            imprint.Status.ToString(),
            imprint.RoundingClean,
            "",
            false);

        if (!computed || imprint.Result == null || imprint.Result.TriangleCount == 0)
            return new DMesh3();

        var cutterTree = new DMeshAABBTree3(cutter, autoBuild: true);
        var patchTris = new List<int>();
        foreach (int tid in imprint.Result.TriangleIndices())
        {
            Vector3d c = imprint.Result.GetTriCentroid(tid);
            if (cutterBounds.Contains(c) && cutterTree.IsInside(c))
            {
                patchTris.Add(tid);
            }
        }

        if (patchTris.Count == 0)
            return new DMesh3();

        var sub = new DSubmesh3(imprint.Result, patchTris);
        DMesh3 patch = sub.SubMesh;
        foreach (int vid in patch.VertexIndices())
        {
            Vector3d v = patch.GetVertex(vid);
            Vector3d n = Vector3d.Zero;
            int cnt = 0;
            foreach (int tid in patch.VtxTrianglesItr(vid))
            {
                n += patch.GetTriNormal(tid);
                cnt++;
            }
            if (cnt > 0 && n.LengthSquared > 1e-12)
            {
                n.Normalize();
                patch.SetVertex(vid, v + n * normalLift);
            }
        }
        return patch;
    }

    public static List<DMesh3> ShatterIntoRubble(
        DMesh3 piece,
        int shardCount = 3,
        int seed = 42,
        GeometryLog? log = null)
    {
        if (piece == null || piece.TriangleCount == 0)
            return new List<DMesh3>();

        double pieceVol = ComputeSignedVolume(piece);
        if (pieceVol < 0.08)
            return new List<DMesh3> { new DMesh3(piece) };

        var sw = Stopwatch.StartNew();
        var rng = new Random(seed);
        var shards = new List<DMesh3> { new DMesh3(piece) };
        int splits = Math.Clamp(shardCount - 1, 1, 3);
        bool usedRepair = false;

        for (int s = 0; s < splits; s++)
        {
            // Pick largest current shard to split
            int bestIdx = -1;
            double bestVol = 0.0;
            for (int i = 0; i < shards.Count; i++)
            {
                double v = ComputeSignedVolume(shards[i]);
                if (v > bestVol && v > 0.08)
                {
                    bestVol = v;
                    bestIdx = i;
                }
            }
            if (bestIdx < 0)
                break;

            DMesh3 candidate = shards[bestIdx];
            Vector3d center = candidate.CachedBounds.Center;
            Vector3d normal = new Vector3d(
                rng.NextDouble() * 2.0 - 1.0,
                (rng.NextDouble() - 0.5) * 0.45,
                rng.NextDouble() * 2.0 - 1.0);
            if (normal.LengthSquared < 1e-6)
                normal = new Vector3d(1, 0.15, 0.4);
            normal.Normalize();

            var halfNeg = TryPlaneCutHalf(candidate, center, normal, ref usedRepair);
            var halfPos = TryPlaneCutHalf(candidate, center, -normal, ref usedRepair);
            if (halfNeg != null && halfPos != null &&
                ComputeSignedVolume(halfNeg) > 0.02 &&
                ComputeSignedVolume(halfPos) > 0.02)
            {
                shards.RemoveAt(bestIdx);
                shards.Add(halfNeg);
                shards.Add(halfPos);
            }
        }

        sw.Stop();
        int totalOutTris = 0;
        foreach (var sh in shards) totalOutTris += sh.TriangleCount;
        log?.Record(
            "ShatterRubble",
            MaterialKind.Stone,
            piece.TriangleCount,
            splits,
            totalOutTris,
            sw.Elapsed.TotalMilliseconds,
            shards.Count > 1 ? "Success" : "Fallback",
            !usedRepair,
            "",
            usedRepair);

        return shards;
    }

    private static DMesh3? TryPlaneCutHalf(DMesh3 source, Vector3d origin, Vector3d normalToRemove, ref bool usedRepair)
    {
        var cutMesh = new DMesh3(source);
        var planeCut = new MeshPlaneCut(cutMesh, origin, normalToRemove)
        {
            CollapseDegenerateEdgesOnCut = true
        };
        if (!planeCut.Cut())
            return null;

        planeCut.FillHoles();
        if (cutMesh.TriangleCount == 0)
            return null;

        string clean = MeshRobustRepair.NotCleanReason(cutMesh, checkSelfIntersections: true);
        if (!string.IsNullOrEmpty(clean))
        {
            var repair = new MeshRobustRepair(new DMesh3(cutMesh)) { WrapInput = MeshRobustRepair.InputWraps.None };
            if (repair.Apply() && repair.Mesh != null && repair.Mesh.TriangleCount > 0)
            {
                cutMesh = repair.Mesh;
                usedRepair = true;
            }
        }

        if (ComputeSignedVolume(cutMesh) < 0)
            cutMesh.ReverseOrientation();

        string finalClean = MeshRobustRepair.NotCleanReason(cutMesh, checkSelfIntersections: true);
        if (!string.IsNullOrEmpty(finalClean))
            return null;

        return cutMesh;
    }

    public static DMesh3 CreateReinforceShell(
        DMesh3 targetComponent,
        double distance = 0.22,
        GeometryLog? log = null)
    {
        if (targetComponent == null || targetComponent.TriangleCount == 0)
            return new DMesh3();

        var sw = Stopwatch.StartNew();
        var offsetOp = new MeshOffset(targetComponent, distance)
        {
            RelativeCellSize = 0.5,
            MaxCellRefinements = 1,
            MaxGridNodes = 250000,
            RefineMissingSurface = false     // a coarse shell for show: thin leftovers would need up to a million triangles
        };

        bool ok = offsetOp.Compute();
        sw.Stop();
        if (ok && offsetOp.ResultStatus == MeshOffset.Status.Success &&
            offsetOp.Result != null && offsetOp.Result.TriangleCount > 0)
        {
            DMesh3 shell = offsetOp.Result;
            string reason = MeshRobustRepair.NotCleanReason(shell, checkSelfIntersections: true);
            bool usedRepair = false;
            if (!string.IsNullOrEmpty(reason))
            {
                var repair = new MeshRobustRepair(new DMesh3(shell)) { WrapInput = MeshRobustRepair.InputWraps.None };
                if (repair.Apply() && repair.Mesh != null)
                {
                    shell = repair.Mesh;
                    usedRepair = true;
                }
            }
            log?.Record(
                "MeshOffset:Reinforce",
                MaterialKind.Ice,
                targetComponent.TriangleCount,
                0,
                shell.TriangleCount,
                sw.Elapsed.TotalMilliseconds,
                offsetOp.ResultStatus.ToString(),
                offsetOp.SelfIntersectionFree,
                reason,
                usedRepair);
            return shell;
        }

        // Fallback to MeshAlphaWrap
        var wrapSw = Stopwatch.StartNew();
        var wrap = new MeshAlphaWrap(targetComponent)
        {
            Alpha = 0.45,
            Offset = Math.Max(0.10, distance * 0.6),
            MaxEstimatedTriangles = 1200
        };
        bool wrapped = wrap.Compute();
        wrapSw.Stop();

        DMesh3 wrappedMesh = (wrapped && wrap.Result != null && wrap.Result.TriangleCount > 0)
            ? wrap.Result
            : new DMesh3(targetComponent);

        string wrapClean = MeshRobustRepair.NotCleanReason(wrappedMesh, checkSelfIntersections: true);
        log?.Record(
            "MeshAlphaWrap:Reinforce",
            MaterialKind.Ice,
            targetComponent.TriangleCount,
            0,
            wrappedMesh.TriangleCount,
            wrapSw.Elapsed.TotalMilliseconds,
            wrap.Status.ToString(),
            wrap.Status == MeshAlphaWrap.WrapStatus.Success,
            wrapClean,
            false);

        return wrappedMesh;
    }

    public static DMesh3 CreateRubbleDomeWrap(
        IEnumerable<DMesh3> rubblePieces,
        GeometryLog? log = null)
    {
        DMesh3 combined = CombineComponents(rubblePieces);
        if (combined.TriangleCount == 0)
            return new DMesh3();

        var sw = Stopwatch.StartNew();
        var wrap = new MeshAlphaWrap(combined)
        {
            Alpha = 0.55,
            Offset = 0.14,
            MaxEstimatedTriangles = 1200
        };
        bool ok = wrap.Compute();
        sw.Stop();

        DMesh3 result = (ok && wrap.Result != null && wrap.Result.TriangleCount > 0)
            ? wrap.Result
            : combined;
        log?.Record(
            "MeshAlphaWrap:Dome",
            MaterialKind.Stone,
            combined.TriangleCount,
            0,
            result.TriangleCount,
            sw.Elapsed.TotalMilliseconds,
            wrap.Status.ToString(),
            wrap.Status == MeshAlphaWrap.WrapStatus.Success,
            "",
            false);
        return result;
    }
}
