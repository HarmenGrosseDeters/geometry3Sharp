using System.Globalization;
using g3;
using gs;

namespace PrintPrep.Core.Probes;

/// <summary>Diagnostics of a TooThin refusal (#3126): the independent inscribed radius and the MeshOffset status at k * t.</summary>
public sealed record ThinDiagnostics(double RLowerOverT, double RUpperOverT, string StatusAtK)
{
    public static readonly double[] Ks = [0.5, 0.8, 0.9, 1.0, 1.1];

    public static ThinDiagnostics Measure(DMesh3 mesh, PreregistrationConfig config, int maxGridCells = 250, double[]? ks = null)
    {
        double diag = mesh.CachedBounds.DiagonalLength;
        double t = config.Parameters.WallThicknessRatio * diag;
        InscribedRadius ir = InscribedRadiusProbe.Measure(mesh, Math.Max(t / 4, diag / maxGridCells));
        var parts = new List<string>();
        foreach (double k in ks ?? Ks)
        {
            var off = new MeshOffset(mesh, -k * t)
            {
                RelativeCellSize = config.Parameters.OffsetRelativeCellSize,
                MaxGridNodes = config.Parameters.OffsetMaxGridNodes,
                MaxStoredNodes = config.Parameters.OffsetMaxStoredNodes,
                RefineUncertified = true,
                FallbackToFinerCell = true,
                UseParallel = true
            };
            off.Compute();
            parts.Add(k.ToString("0.0#", CultureInfo.InvariantCulture) + ":" + off.ResultStatus);
        }
        return new ThinDiagnostics(ir.LowerBound / t, ir.UpperBound / t, string.Join(";", parts));
    }
}
