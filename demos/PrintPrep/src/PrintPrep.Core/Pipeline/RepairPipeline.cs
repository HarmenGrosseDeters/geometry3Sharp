using System.Diagnostics;
using System.Text.RegularExpressions;
using g3;
using gs;
using PrintPrep.Core.Checks;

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
    string? ExceptionMessage)
{
    /// <summary>Hollow spaces of the file that are solid in the part: the number by the library, and each with its volume and place (RepairForPrint).</summary>
    public int HollowSpacesFilled { get; init; }
    public IReadOnlyList<FilledHollows.Space> Filled { get; init; } = [];
    /// <summary>measurement of KeepExactOnLoss (#3248)</summary>
    public string Measured { get; init; } = "";
}

public static class RepairPipeline
{
    /// <summary>The file was read and holds no triangle; a reader error has the reader's own message.</summary>
    public const string EmptyMesh = "no triangles";

    /// <summary>the arm of the measurement</summary>
    const bool KeepExactDefault = false;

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

    public static RepairResult Repair(DMesh3 input, Func<bool>? cancelF = null) => Repair(input, cancelF, print: false, null);

    /// <summary>
    /// The repair of a file that is printed (#3248): small hollow spaces inside may be filled, and Filled says which. Which may not: FilledHollows.MayStay.
    /// setUp: for the tests.
    /// </summary>
    public static RepairResult RepairForPrint(DMesh3 input, Func<bool>? cancelF = null) => Repair(input, cancelF, print: true, null);

    internal static RepairResult Repair(DMesh3 input, Func<bool>? cancelF, bool print, Action<MeshRobustRepair>? setUp)
    {
        var sw = Stopwatch.StartNew();
        bool cancelled = false;
        try
        {
            var copy = new DMesh3(input);
            var repair = new MeshRobustRepair(copy)
            {
                CheckSelfIntersections = true,
                RefuseFilledHollows = !print,
                KeepExactOnLoss = Environment.GetEnvironmentVariable("KEEP_EXACT") != "0" && KeepExactDefault, MeasureFilledSpace = true, MeasureAddedSurface = true,
                WrapInput = MeshRobustRepair.InputWraps.None,   // its plates are 0.07 % of the diagonal, too thin to print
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
            setUp?.Invoke(repair);
            bool applied = repair.Apply();
            string reason = repair.ResultReason ?? "";
            List<FilledHollows.Space> filled = [];
            if (print && applied && !FilledHollows.MayStay(input, repair, out filled)) (applied, reason) = (false, MeshRobustRepair.HollowFilled);
            sw.Stop();

            DMesh3? result = repair.Mesh;
            string notClean = (result != null && result.TriangleCount > 0)
                ? MeshRobustRepair.NotCleanReason(result, checkSelfIntersections: true)
                : "empty";

            return new RepairResult(
                applied,
                result,
                repair.ResultPath,
                reason,
                notClean,
                repair.ComponentsFlippedByNesting,
                result?.TriangleCount ?? 0,
                result?.VertexCount ?? 0,
                sw.Elapsed.TotalSeconds,
                cancelled,
                null)
            {
                HollowSpacesFilled = repair.HollowSpacesFilled,
                Filled = filled,
                Measured = string.Create(System.Globalization.CultureInfo.InvariantCulture, $"kept={repair.ExactKeptOnLoss} keepMs={repair.PhaseMilliseconds.Where(p => p.Key.EndsWith("keep_exact")).Sum(p => p.Value)} losses={repair.ResultLosses} lost={repair.LostSurfaceShare:g4} added={repair.AddedSurfaceShare:g4} filledSpace={repair.FilledSpaceShare:g4} volume={(result == null ? 0 : MeshMeasurements.VolumeArea(result, result.TriangleIndices(), result.GetVertex).x):g8} bodiesLost={repair.BodiesLost}")
            };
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
                $"{ex.GetType().Name}");
        }
    }
}
