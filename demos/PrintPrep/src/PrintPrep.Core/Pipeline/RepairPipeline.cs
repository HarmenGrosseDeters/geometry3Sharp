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
                return new LoadResult(false, null, Reason(read), 0, 0, sw.Elapsed.TotalSeconds);
            DMesh3 mesh = builder.Meshes.Count > 0 ? builder.Meshes[0] : new DMesh3();
            // an ASCII STL gives one mesh per solid: the model is all of them
            int meshes = builder.Meshes.Count(m => m.TriangleCount > 0), first = mesh.TriangleCount;
            foreach (DMesh3 more in builder.Meshes.Skip(1)) MeshEditor.Append(mesh, more);
            // glTF has y up, a printer z
            if (Path.GetExtension(path).ToLowerInvariant() is ".glb" or ".gltf")
                foreach (int v in mesh.VertexIndices()) { Vector3d p = mesh.GetVertex(v); mesh.SetVertex(v, new Vector3d(p.x, -p.z, p.y)); }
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
    /// The error code and, where the reader names it, the line number. Never the reader's words: they can quote the file (a bad
    /// line, a solid's name, a header word) or its path, and result rows are uploaded.
    /// </summary>
    internal static string Reason(IOReadResult read)
    {
        Match line = Regex.Match(read.message ?? "", @"^(?:OBJ|OFF|ASCII STL) (line \d+):");
        return line.Success ? $"{read.code}: {line.Groups[1].Value}" : read.code.ToString();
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
