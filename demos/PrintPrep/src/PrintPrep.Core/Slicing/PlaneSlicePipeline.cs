using System.Diagnostics;
using g3;

namespace PrintPrep.Core.Slicing;

public sealed record SliceResult(
    double ZPlane,
    List<Polygon2d> Rings,
    bool CutLoopsFailed,
    bool FoundOpenSpans,
    double ElapsedSeconds);

public static class PlaneSlicePipeline
{
    /// <summary>
    /// Slices an isolated copy of <paramref name="mesh"/> with the horizontal plane z = zPlane
    /// using MeshPlaneCut (removing the +Z side) and returns the projected 2D cut loops.
    /// </summary>
    public static SliceResult SliceAtZ(DMesh3 mesh, double zPlane)
    {
        var sw = Stopwatch.StartNew();
        var copy = new DMesh3(mesh);
        var cutter = new MeshPlaneCut(copy, new Vector3d(0.0, 0.0, zPlane), Vector3d.AxisZ)
        {
            CollapseDegenerateEdgesOnCut = false
        };
        cutter.Cut();

        var rings = new List<Polygon2d>();
        if (!cutter.CutLoopsFailed && cutter.CutLoops != null)
        {
            foreach (EdgeLoop loop in cutter.CutLoops)
            {
                var pts = new Vector2d[loop.VertexCount];
                for (int i = 0; i < loop.VertexCount; i++)
                {
                    Vector3d v = copy.GetVertex(loop.Vertices[i]);
                    pts[i] = new Vector2d(v.x, v.y);
                }
                rings.Add(new Polygon2d(pts));
            }
        }

        sw.Stop();
        return new SliceResult(zPlane, rings, cutter.CutLoopsFailed, cutter.FoundOpenSpans, sw.Elapsed.TotalSeconds);
    }

    public static List<double> GenerateLayerHeights(AxisAlignedBox3d bounds, double layerHeight, int maxLayers)
    {
        double zMin = bounds.Min.z;
        double zMax = bounds.Max.z;
        double span = zMax - zMin;
        if (span <= 0 || layerHeight <= 0 || maxLayers <= 0)
            return [];

        int count = Math.Min(maxLayers, Math.Max(1, (int)Math.Floor(span / layerHeight)));
        double step = span / count;
        var heights = new List<double>(count);
        for (int i = 0; i < count; i++)
            heights.Add(zMin + (i + 0.5) * step);
        return heights;
    }
}
