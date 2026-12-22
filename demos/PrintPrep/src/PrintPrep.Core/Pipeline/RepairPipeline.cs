using System.Diagnostics;
using System.Text.RegularExpressions;
using g3;
using gs;

namespace PrintPrep.Core.Pipeline;

public sealed record LoadResult(
    bool Ok,
    DMesh3? Mesh,
    string Error,
    int InputTriangles,
    int InputVertices,
    double ElapsedSeconds,
    int Meshes = 0,
    int FirstMeshTriangles = 0);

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
    /// <summary>The file was read and holds no triangle; a reader error has the reader's own message.</summary>
    public const string EmptyMesh = "no triangles";

    public static LoadResult LoadMesh(string path)
    {
        var sw = Stopwatch.StartNew();
        try
        {
            var builder = new DMesh3Builder();
            IOReadResult read = StandardMeshReader.ReadFile(path, ReadOptions.Defaults, builder);
            if (read.code != IOCode.Ok && read.code != IOCode.GarbageDataError)
                return new LoadResult(false, null, $"{read.code}: {Reason(read.message)}", 0, 0, sw.Elapsed.TotalSeconds);
            DMesh3 mesh = builder.Meshes.Count > 0 ? builder.Meshes[0] : new DMesh3();
            // an ASCII STL gives one mesh per solid: the model is all of them
            int meshes = builder.Meshes.Count(m => m.TriangleCount > 0), first = mesh.TriangleCount;
            foreach (DMesh3 more in builder.Meshes.Skip(1)) MeshEditor.Append(mesh, more);
            sw.Stop();
            if (mesh.TriangleCount == 0)
                return new LoadResult(false, null, EmptyMesh, 0, 0, sw.Elapsed.TotalSeconds);
            return new LoadResult(true, mesh, "", mesh.TriangleCount, mesh.VertexCount, sw.Elapsed.TotalSeconds, meshes, first);
        }
        catch (Exception ex)
        {
            sw.Stop();
            return new LoadResult(false, null, ex.GetType().Name, 0, 0, sw.Elapsed.TotalSeconds);
        }
    }

    /// <summary>
    /// The reader's message up to the first quoted piece of the file or of its path. The readers append the bad line after a
    /// colon or in brackets; result rows are uploaded and must not hold geometry.
    /// </summary>
    internal static string Reason(string message) =>
        Regex.Match(message, """^(?:[\w ]*line \d+: )?[^:('"/\\]*""").Value.TrimEnd();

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
