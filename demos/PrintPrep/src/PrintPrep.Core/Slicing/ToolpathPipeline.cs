using g3;
using g3.Clipper2;
using PrintPrep.Core.Oracles;

namespace PrintPrep.Core.Slicing;

public sealed record LayerToolpath(
    int LayerIndex,
    double ZPlane,
    List<GeneralPolygon2d> BasePolygons,
    List<List<GeneralPolygon2d>> PerimeterLevels,
    List<PolyLine2d> InfillSegments,
    PerimeterCheckResult NestingCheck,
    int IslandCount);

public static class ToolpathPipeline
{
    /// <summary>
    /// Converts raw closed XY loops from MeshPlaneCut into properly nested GeneralPolygon2d solids
    /// using exact point-in-polygon parity (even depth = CCW outer, odd depth = CW hole).
    /// </summary>
    public static List<GeneralPolygon2d> BuildGeneralPolygons(IReadOnlyList<Polygon2d> rawRings)
    {
        var rings = new List<(Polygon2d poly, BigRational absArea)>(rawRings.Count);
        foreach (Polygon2d r in rawRings)
        {
            if (r.VertexCount < 3)
                continue;
            BigRational area = BigRational.Abs(ExactSliceAreaOracle.ComputeRingSignedArea(r));
            if (area.IsZero)
                continue;
            rings.Add((new Polygon2d(r), area));
        }

        if (rings.Count == 0)
            return [];

        // Sort largest area first so any enclosing ring appears before its children.
        rings.Sort((a, b) => b.absArea.CompareTo(a.absArea));

        var depths = new int[rings.Count];
        var parents = new int[rings.Count];
        Array.Fill(parents, -1);

        for (int i = 0; i < rings.Count; i++)
        {
            Vector2d probe = rings[i].poly[0];
            for (int j = i - 1; j >= 0; j--)
            {
                if (PerimeterTopologyOracle.PointStrictlyInRing(probe, rings[j].poly))
                {
                    depths[i] = depths[j] + 1;
                    parents[i] = j;
                    break;
                }
            }
        }

        var outers = new Dictionary<int, GeneralPolygon2d>();
        for (int i = 0; i < rings.Count; i++)
        {
            if (depths[i] % 2 == 0)
            {
                Polygon2d outer = rings[i].poly;
                if (ExactSliceAreaOracle.ComputeRingSignedArea(outer).Sign < 0)
                    outer.Reverse();
                outers[i] = new GeneralPolygon2d(outer);
            }
        }

        for (int i = 0; i < rings.Count; i++)
        {
            if (depths[i] % 2 == 1 && parents[i] >= 0 && outers.TryGetValue(parents[i], out GeneralPolygon2d? parent))
            {
                Polygon2d hole = rings[i].poly;
                if (ExactSliceAreaOracle.ComputeRingSignedArea(hole).Sign > 0)
                    hole.Reverse();
                parent.AddHole(hole);
            }
        }

        return outers.Values.ToList();
    }

    public static bool TryComputeSharedFrame(
        AxisAlignedBox3d meshBounds,
        double margin,
        int precisionBits,
        out ClipperFrame frame)
    {
        var box2 = new AxisAlignedBox2d(
            new Vector2d(meshBounds.Min.x, meshBounds.Min.y),
            new Vector2d(meshBounds.Max.x, meshBounds.Max.y));
        return ClipperFrame.ForBounds(box2, Math.Max(margin, 0.0), precisionBits, out frame);
    }

    public static LayerToolpath GenerateLayerToolpath(
        int layerIndex,
        double zPlane,
        IReadOnlyList<GeneralPolygon2d> basePolygons,
        double extrusionWidth,
        int perimeterCount,
        double infillSpacing,
        ClipperFrame frame,
        IReadOnlyList<GeneralPolygon2d>? previousLayerPolygons,
        bool validateTopology)
    {
        var opts = new Clipper2Options { Frame = frame, JoinType = JoinType.Round };
        var levels = new List<List<GeneralPolygon2d>>();

        // Normalize base layer through Clipper2 with the shared frame so coordinates lie on the exact integer grid.
        Clipper2Result norm = Clipper2Polygons.Union(basePolygons, null, opts);
        List<GeneralPolygon2d> currentBase = norm.Ok ? norm.Polygons : [];
        levels.Add(currentBase);

        for (int p = 1; p <= perimeterCount; p++)
        {
            if (currentBase.Count == 0)
                break;
            double delta = -p * extrusionWidth;
            Clipper2Result inset = Clipper2Polygons.Offset(currentBase, delta, opts);
            if (!inset.Ok || inset.Polygons.Count == 0)
                break;
            levels.Add(inset.Polygons);
        }

        // Infill region is inset one more half-extrusion past the innermost perimeter.
        var infillSegments = new List<PolyLine2d>();
        if (infillSpacing > 0 && levels.Count > 1 && levels[^1].Count > 0)
        {
            Clipper2Result infillRegion = Clipper2Polygons.Offset(levels[^1], -0.5 * extrusionWidth, opts);
            if (infillRegion.Ok && infillRegion.Polygons.Count > 0)
            {
                List<PolyLine2d> grid = BuildRectilinearLines(infillRegion.Polygons, infillSpacing, layerIndex % 2 == 0);
                if (grid.Count > 0)
                {
                    Clipper2Result clipped = Clipper2Polygons.ClipPolyLines(ClipType.Intersection, grid, infillRegion.Polygons, opts);
                    if (clipped.Ok)
                        infillSegments = clipped.PolyLines;
                }
            }
        }

        PerimeterCheckResult nestCheck = validateTopology
            ? PerimeterTopologyOracle.ValidateNestedLevels(levels)
            : new PerimeterCheckResult(true, "");

        int islands = 0;
        if (layerIndex > 0 && previousLayerPolygons != null && currentBase.Count > 0)
        {
            islands = CountUnsupportedIslands(currentBase, previousLayerPolygons, opts);
        }

        return new LayerToolpath(layerIndex, zPlane, currentBase, levels, infillSegments, nestCheck, islands);
    }

    public static int CountUnsupportedIslands(
        IReadOnlyList<GeneralPolygon2d> currentLayer,
        IReadOnlyList<GeneralPolygon2d> previousLayer,
        Clipper2Options opts)
    {
        if (previousLayer.Count == 0)
            return currentLayer.Count;

        int unsupported = 0;
        foreach (GeneralPolygon2d poly in currentLayer)
        {
            Clipper2Result overlap = Clipper2Polygons.Intersection([poly], previousLayer, opts);
            if (!overlap.Ok || overlap.Area <= 0.0)
                unsupported++;
        }
        return unsupported;
    }

    private static List<PolyLine2d> BuildRectilinearLines(
        IReadOnlyList<GeneralPolygon2d> region,
        double spacing,
        bool alongX)
    {
        AxisAlignedBox2d bounds = AxisAlignedBox2d.Empty;
        foreach (GeneralPolygon2d gp in region)
            bounds.Contain(gp.Bounds);

        if (bounds.Min.x > bounds.Max.x || bounds.Min.y > bounds.Max.y || spacing <= 0)
            return [];

        var lines = new List<PolyLine2d>();
        double pad = spacing * 0.5;
        if (alongX)
        {
            for (double y = bounds.Min.y + pad; y < bounds.Max.y; y += spacing)
                lines.Add(new PolyLine2d([new Vector2d(bounds.Min.x - pad, y), new Vector2d(bounds.Max.x + pad, y)]));
        }
        else
        {
            for (double x = bounds.Min.x + pad; x < bounds.Max.x; x += spacing)
                lines.Add(new PolyLine2d([new Vector2d(x, bounds.Min.y - pad), new Vector2d(x, bounds.Max.y + pad)]));
        }
        return lines;
    }
}
