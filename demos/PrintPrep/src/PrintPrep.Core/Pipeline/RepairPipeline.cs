using System.Diagnostics;
using g3;
using gs;

namespace PrintPrep.Core.Pipeline;

public sealed record LoadResult(
    bool Ok,
    DMesh3? Mesh,
    string Error,
    int InputTriangles,
    int InputVertices,
    double ElapsedSeconds);

public sealed record RepairResult(
    bool Applied,
    DMesh3? Mesh,
    MeshRobustRepair.ResultPaths ResultPath,
    string ResultReason,
    string NotCleanReason,
    int ComponentsFlippedByNesting,
    int OutputTriangles,
    int OutputVertices,
    double ElapsedSeconds,
    bool Cancelled,
    string? ExceptionMessage);

public static class RepairPipeline
{
    public static LoadResult LoadMesh(string path)
    {
        var sw = Stopwatch.StartNew();
        try
        {
            DMesh3 mesh = StandardMeshReader.ReadMesh(path);
            sw.Stop();
            if (mesh == null || mesh.TriangleCount == 0)
                return new LoadResult(false, null, "empty or unreadable mesh", 0, 0, sw.Elapsed.TotalSeconds);
            return new LoadResult(true, mesh, "", mesh.TriangleCount, mesh.VertexCount, sw.Elapsed.TotalSeconds);
        }
        catch (Exception ex)
        {
            sw.Stop();
            return new LoadResult(false, null, $"{ex.GetType().Name}: {ex.Message}", 0, 0, sw.Elapsed.TotalSeconds);
        }
    }

    public static RepairResult Repair(DMesh3 input, Func<bool>? cancelF = null)
    {
        var sw = Stopwatch.StartNew();
        bool cancelled = false;
        try
        {
            var copy = new DMesh3(input);
            var repair = new MeshRobustRepair(copy)
            {
                CheckSelfIntersections = true,
                CancelF = () =>
                {
                    if (cancelF != null && cancelF())
                    {
                        cancelled = true;
                        return true;
                    }
                    return false;
                }
            };
            bool applied = repair.Apply();
            sw.Stop();

            DMesh3? result = repair.Mesh;
            string notClean = (result != null && result.TriangleCount > 0)
                ? MeshRobustRepair.NotCleanReason(result, checkSelfIntersections: true)
                : "empty";

            return new RepairResult(
                applied,
                result,
                repair.ResultPath,
                repair.ResultReason ?? "",
                notClean,
                repair.ComponentsFlippedByNesting,
                result?.TriangleCount ?? 0,
                result?.VertexCount ?? 0,
                sw.Elapsed.TotalSeconds,
                cancelled,
                null);
        }
        catch (Exception ex)
        {
            sw.Stop();
            return new RepairResult(
                false,
                null,
                MeshRobustRepair.ResultPaths.None,
                "",
                "",
                0,
                0,
                0,
                sw.Elapsed.TotalSeconds,
                cancelled,
                $"{ex.GetType().Name}: {ex.Message}");
        }
    }
}
