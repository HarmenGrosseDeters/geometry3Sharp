using System.Diagnostics;
using g3;
using gs;
using PrintPrep.Core.Oracles;

namespace PrintPrep.Core.Checks;

public sealed record ThinWallReport(
    bool Ok,
    double MinThickness,
    double MedianThickness,
    int ThinTriangleCount,
    int ValidTriangleCount,
    int InvalidOrNaNCount,
    double ElapsedSeconds,
    double ThinAreaFraction = 0.0);

public sealed record OverhangReport(
    double OverhangArea,
    double TotalArea,
    double OverhangFraction);

public static class PrintabilityChecks
{
    public static OverhangReport ComputeOverhangMap(DMesh3 mesh, double maxOverhangDeg)
    {
        double total = 0.0;
        double overhang = 0.0;
        double threshold = -Math.Cos(maxOverhangDeg * Math.PI / 180.0);

        foreach (int tid in mesh.TriangleIndices())
        {
            double area = mesh.GetTriArea(tid);
            total += area;
            Vector3d n = mesh.GetTriNormal(tid);
            if (n.z < threshold)
                overhang += area;
        }

        double frac = total > 0.0 ? overhang / total : 0.0;
        return new OverhangReport(overhang, total, frac);
    }

    public static ThinWallReport ComputeThinWallsMedialAxis(DMesh3 mesh, double minWallThreshold, Func<bool>? cancelF = null)
    {
        var sw = Stopwatch.StartNew();
        var wt = new MeshWallThickness(mesh)
        {
            Method = MeshWallThickness.Methods.InscribedSphere,
            ComputeVertices = false,
            ComputeTriangles = true,
            CancelF = cancelF ?? (() => false)
        };

        bool ok = wt.Compute();
        sw.Stop();
        if (!ok || wt.TriangleThickness == null)
            return new ThinWallReport(false, double.NaN, double.NaN, 0, 0, 0, sw.Elapsed.TotalSeconds);

        var valid = new List<double>();
        int thinCount = 0;
        int nanCount = 0;
        double minVal = double.PositiveInfinity;
        double area = 0.0, thinArea = 0.0;

        foreach (int tid in mesh.TriangleIndices())
        {
            double val = wt.TriangleThickness[tid];
            if (!double.IsFinite(val))
            {
                nanCount++;
                continue;
            }
            valid.Add(val);
            double a = mesh.GetTriArea(tid);
            area += a;
            if (val < minVal)
                minVal = val;
            if (val < minWallThreshold)
            {
                thinCount++;
                thinArea += a;
            }
        }

        if (valid.Count == 0)
            return new ThinWallReport(true, double.NaN, double.NaN, 0, 0, nanCount, sw.Elapsed.TotalSeconds);

        valid.Sort();
        double median = valid[valid.Count / 2];
        return new ThinWallReport(true, minVal, median, thinCount, valid.Count, nanCount, sw.Elapsed.TotalSeconds, area > 0 ? thinArea / area : 0.0);
    }
}
