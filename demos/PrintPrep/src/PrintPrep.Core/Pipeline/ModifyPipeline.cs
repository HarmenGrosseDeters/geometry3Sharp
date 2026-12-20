using System.Diagnostics;
using g3;
using gs;
using PrintPrep.Core.Oracles;
using PrintPrep.Core.Text;

namespace PrintPrep.Core.Pipeline;

public sealed record BooleanStageResult(
    bool Ok,
    DMesh3? Mesh,
    SolidBooleanPipeline.PipelineStatus Status,
    SolidBooleanResultKind ResultKind,
    bool Clean,
    string NotCleanReason,
    double ExactVolumeMin,
    double ExactVolumeMax,
    double OracleVolume,
    bool ExactVolumeBracketHolds,
    double ElapsedSeconds,
    string? ExceptionMessage);

public sealed record SimplifyStageResult(
    bool Ok,
    DMesh3? Mesh,
    int InputTriangles,
    int OutputTriangles,
    bool Clean,
    string NotCleanReason,
    double ElapsedSeconds,
    string? ExceptionMessage);

public static class ModifyPipeline
{
    private static readonly Lazy<PolygonFont2d> DefaultFont = new(ProceduralFontBuilder.CreateDefaultFont);

    /// <summary>
    /// Builds a closed outward-oriented vertical cylinder/frustum aligned along +Z.
    /// </summary>
    public static DMesh3 BuildDrainHoleCylinder(
        Vector2d centerXY,
        double zBottom,
        double zTop,
        double bottomRadius,
        double topRadius,
        int slices = 16)
    {
        var m = new DMesh3();
        int botCenter = m.AppendVertex(new Vector3d(centerXY.x, centerXY.y, zBottom));
        int topCenter = m.AppendVertex(new Vector3d(centerXY.x, centerXY.y, zTop));

        var botRing = new int[slices];
        var topRing = new int[slices];
        for (int i = 0; i < slices; i++)
        {
            double ang = 2.0 * Math.PI * i / slices;
            double c = Math.Cos(ang), s = Math.Sin(ang);
            botRing[i] = m.AppendVertex(new Vector3d(centerXY.x + bottomRadius * c, centerXY.y + bottomRadius * s, zBottom));
            topRing[i] = m.AppendVertex(new Vector3d(centerXY.x + topRadius * c, centerXY.y + topRadius * s, zTop));
        }

        for (int i = 0; i < slices; i++)
        {
            int next = (i + 1) % slices;
            // Side wall (outward)
            m.AppendTriangle(botRing[i], botRing[next], topRing[next]);
            m.AppendTriangle(botRing[i], topRing[next], topRing[i]);
            // Bottom cap (-Z)
            m.AppendTriangle(botCenter, botRing[next], botRing[i]);
            // Top cap (+Z)
            m.AppendTriangle(topCenter, topRing[i], topRing[next]);
        }

        return m;
    }

    public static DMesh3 BuildDrainHolePair(DMesh3 hollowSolid, double wallThickness)
    {
        AxisAlignedBox3d b = hollowSolid.CachedBounds;
        Vector3d c = b.Center;
        double spanX = b.Width;
        double radius = Math.Max(0.75 * wallThickness, 0.01 * b.DiagonalLength);
        double offsetX = Math.Min(0.18 * spanX, 2.5 * radius);
        if (offsetX < 0.5 * radius)
            offsetX = 0.0;

        double zBot = b.Min.z - 0.5 * wallThickness;
        double zTop = b.Min.z + 2.5 * wallThickness;

        DMesh3 left = BuildDrainHoleCylinder(new Vector2d(c.x - offsetX, c.y), zBot, zTop, radius, radius * 0.9, 16);
        if (offsetX == 0.0)
            return left;

        DMesh3 right = BuildDrainHoleCylinder(new Vector2d(c.x + offsetX, c.y), zBot, zTop, radius, radius * 0.9, 16);
        var combined = new DMesh3(left);
        var map = new Dictionary<int, int>(right.VertexCount);
        foreach (int vid in right.VertexIndices())
            map[vid] = combined.AppendVertex(right.GetVertex(vid));
        foreach (int tid in right.TriangleIndices())
        {
            Index3i t = right.GetTriangle(tid);
            combined.AppendTriangle(map[t.a], map[t.b], map[t.c]);
        }
        return combined;
    }

    public static BooleanStageResult ApplyDrainHoles(DMesh3 hollowSolid, double wallThickness, Func<bool>? cancelF = null)
    {
        DMesh3 cutters = BuildDrainHolePair(hollowSolid, wallThickness);
        return RunBoolean(hollowSolid, cutters, ExactMeshBoolean.Operations.Difference, cancelF);
    }

    public static BooleanStageResult ApplyEmbossedText(
        DMesh3 solid,
        string label,
        double wallThickness,
        Func<bool>? cancelF = null)
    {
        AxisAlignedBox3d b = solid.CachedBounds;
        Vector3d c = b.Center;
        double charHeight = Math.Max(2.0 * wallThickness, Math.Min(b.Height, b.Width) * 0.14);
        double zBot = b.Max.z - 0.5 * wallThickness;
        double zTop = b.Max.z + 0.5 * wallThickness;

        DMesh3 textMesh = ProceduralFontBuilder.BuildTextSolid(
            DefaultFont.Value,
            label,
            charHeight,
            new Vector2d(c.x, c.y),
            zBot,
            zTop);

        if (textMesh.TriangleCount == 0)
        {
            return new BooleanStageResult(
                false, null, SolidBooleanPipeline.PipelineStatus.InvalidInput,
                SolidBooleanResultKind.None, false, "empty text mesh", 0, 0, 0, false, 0, null);
        }

        return RunBoolean(solid, textMesh, ExactMeshBoolean.Operations.Union, cancelF);
    }

    public static BooleanStageResult RunBoolean(
        DMesh3 meshA,
        DMesh3 meshB,
        ExactMeshBoolean.Operations op,
        Func<bool>? cancelF = null)
    {
        var sw = Stopwatch.StartNew();
        try
        {
            var pipeline = new SolidBooleanPipeline(new DMesh3(meshA), new DMesh3(meshB), op)
            {
                PreventSelfIntersections = true,
                Verification = SolidBooleanPipeline.VerificationModes.ExactQuantities,
                Cancellation = cancelF != null && cancelF() ? new CancellationToken(canceled: true) : CancellationToken.None
            };
            bool ok = pipeline.Compute();
            sw.Stop();

            DMesh3? result = pipeline.Result;
            if (!ok || result == null || result.TriangleCount == 0)
            {
                return new BooleanStageResult(
                    false,
                    result,
                    pipeline.Status,
                    pipeline.Report.ResultKind,
                    false,
                    pipeline.Report.NotCleanReason ?? pipeline.Status.ToString(),
                    pipeline.Report.ExactVolumeMin,
                    pipeline.Report.ExactVolumeMax,
                    0.0,
                    false,
                    sw.Elapsed.TotalSeconds,
                    null);
            }

            CleanlinessCheckResult clean = MeshCleanlinessOracle.Check(result, checkSelfIntersections: true);
            double oracleVol = ExactVolumeOracle.ComputeSignedVolume(result).ToDouble();
            double vMin = pipeline.Report.ExactVolumeMin;
            double vMax = pipeline.Report.ExactVolumeMax;
            double tol = Math.Max(1e-6 * Math.Max(Math.Abs(vMin), Math.Abs(vMax)), 1e-12);
            bool bracketOk = vMin <= vMax && oracleVol >= vMin - tol && oracleVol <= vMax + tol;

            return new BooleanStageResult(
                clean.Clean,
                result,
                pipeline.Status,
                pipeline.Report.ResultKind,
                clean.Clean,
                clean.Reason,
                vMin,
                vMax,
                oracleVol,
                bracketOk,
                sw.Elapsed.TotalSeconds,
                null);
        }
        catch (Exception ex)
        {
            sw.Stop();
            return new BooleanStageResult(
                false,
                null,
                SolidBooleanPipeline.PipelineStatus.BooleanFailed,
                SolidBooleanResultKind.None,
                false,
                "",
                0,
                0,
                0,
                false,
                sw.Elapsed.TotalSeconds,
                $"{ex.GetType().Name}: {ex.Message}");
        }
    }

    public static SimplifyStageResult ApplyReduce(DMesh3 mesh, double targetFraction = 0.75)
    {
        var sw = Stopwatch.StartNew();
        int inputTris = mesh.TriangleCount;
        try
        {
            var copy = new DMesh3(mesh);
            int targetTris = Math.Max(12, (int)Math.Round(inputTris * targetFraction));
            var reducer = new Reducer(copy)
            {
                PreventSelfIntersections = true,
                MinCollapseTriangleQuality = 0.05
            };
            reducer.ReduceToTriangleCount(targetTris);
            sw.Stop();

            CleanlinessCheckResult clean = MeshCleanlinessOracle.Check(copy, checkSelfIntersections: true);
            return new SimplifyStageResult(
                clean.Clean,
                copy,
                inputTris,
                copy.TriangleCount,
                clean.Clean,
                clean.Reason,
                sw.Elapsed.TotalSeconds,
                null);
        }
        catch (Exception ex)
        {
            sw.Stop();
            return new SimplifyStageResult(
                false,
                null,
                inputTris,
                0,
                false,
                "",
                sw.Elapsed.TotalSeconds,
                $"{ex.GetType().Name}: {ex.Message}");
        }
    }
}
