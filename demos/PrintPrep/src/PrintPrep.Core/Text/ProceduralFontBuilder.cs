using g3;
using g3.Clipper2;

namespace PrintPrep.Core.Text;

/// <summary>
/// Clean-room procedural outline font builder populating g3.PolygonFont2d (no external font files)
/// and extruding GeneralPolygon2d glyphs into closed outward-oriented manifold prism meshes.
/// </summary>
public static class ProceduralFontBuilder
{
    private static readonly Dictionary<char, string[]> GlyphBitmaps = new()
    {
        ['A'] = ["01110", "10001", "10001", "11111", "10001", "10001", "10001"],
        ['B'] = ["11110", "10001", "10001", "11110", "10001", "10001", "11110"],
        ['C'] = ["01111", "10000", "10000", "10000", "10000", "10000", "01111"],
        ['D'] = ["11110", "10001", "10001", "10001", "10001", "10001", "11110"],
        ['E'] = ["11111", "10000", "10000", "11110", "10000", "10000", "11111"],
        ['F'] = ["11111", "10000", "10000", "11110", "10000", "10000", "10000"],
        ['G'] = ["01111", "10000", "10000", "10111", "10001", "10001", "01110"],
        ['H'] = ["10001", "10001", "10001", "11111", "10001", "10001", "10001"],
        ['I'] = ["01110", "00100", "00100", "00100", "00100", "00100", "01110"],
        ['J'] = ["00111", "00010", "00010", "00010", "10010", "10010", "01100"],
        ['K'] = ["10001", "10010", "10100", "11000", "10100", "10010", "10001"],
        ['L'] = ["10000", "10000", "10000", "10000", "10000", "10000", "11111"],
        ['M'] = ["10001", "11011", "10101", "10101", "10001", "10001", "10001"],
        ['N'] = ["10001", "11001", "10101", "10011", "10001", "10001", "10001"],
        ['O'] = ["01110", "10001", "10001", "10001", "10001", "10001", "01110"],
        ['P'] = ["11110", "10001", "10001", "11110", "10000", "10000", "10000"],
        ['Q'] = ["01110", "10001", "10001", "10001", "10101", "10010", "01101"],
        ['R'] = ["11110", "10001", "10001", "11110", "10100", "10010", "10001"],
        ['S'] = ["01111", "10000", "10000", "01110", "00001", "00001", "11110"],
        ['T'] = ["11111", "00100", "00100", "00100", "00100", "00100", "00100"],
        ['U'] = ["10001", "10001", "10001", "10001", "10001", "10001", "01110"],
        ['V'] = ["10001", "10001", "10001", "10001", "10001", "01010", "00100"],
        ['W'] = ["10001", "10001", "10001", "10101", "10101", "11011", "10001"],
        ['X'] = ["10001", "10001", "01010", "00100", "01010", "10001", "10001"],
        ['Y'] = ["10001", "10001", "01010", "00100", "00100", "00100", "00100"],
        ['Z'] = ["11111", "00001", "00010", "00100", "01000", "10000", "11111"],
        ['0'] = ["01110", "10001", "10011", "10101", "11001", "10001", "01110"],
        ['1'] = ["00100", "01100", "00100", "00100", "00100", "00100", "01110"],
        ['2'] = ["01110", "10001", "00001", "00110", "01000", "10000", "11111"],
        ['3'] = ["11110", "00001", "00001", "01110", "00001", "00001", "11110"],
        ['4'] = ["00010", "00110", "01010", "10010", "11111", "00010", "00010"],
        ['5'] = ["11111", "10000", "11110", "00001", "00001", "10001", "01110"],
        ['6'] = ["01110", "10000", "11110", "10001", "10001", "10001", "01110"],
        ['7'] = ["11111", "00001", "00010", "00100", "01000", "01000", "01000"],
        ['8'] = ["01110", "10001", "10001", "01110", "10001", "10001", "01110"],
        ['9'] = ["01110", "10001", "10001", "01111", "00001", "00001", "01110"],
        ['-'] = ["00000", "00000", "00000", "11111", "00000", "00000", "00000"]
    };

    public static PolygonFont2d CreateDefaultFont()
    {
        var font = new PolygonFont2d();
        // Slight overlap between adjacent pixel cells ensures shared strokes merge cleanly into manifold outlines.
        const double pad = 0.02;

        foreach (var (ch, rows) in GlyphBitmaps)
        {
            var rects = new List<GeneralPolygon2d>();
            int h = rows.Length;
            for (int r = 0; r < h; r++)
            {
                string row = rows[r];
                double y0 = (h - 1 - r) - pad;
                double y1 = (h - r) + pad;
                for (int c = 0; c < row.Length; c++)
                {
                    if (row[c] != '1')
                        continue;
                    double x0 = c - pad;
                    double x1 = (c + 1) + pad;
                    rects.Add(new GeneralPolygon2d(new Polygon2d([
                        new Vector2d(x0, y0),
                        new Vector2d(x1, y0),
                        new Vector2d(x1, y1),
                        new Vector2d(x0, y1)
                    ])));
                }
            }

            if (rects.Count == 0)
                continue;

            Clipper2Result merged = Clipper2Polygons.Union(rects, null, new Clipper2Options { PrecisionBits = 24 });
            if (merged.Ok && merged.Polygons.Count > 0)
                font.AddCharacter(ch.ToString(), merged.Polygons.ToArray());
        }

        return font;
    }

    /// <summary>
    /// Builds a closed manifold mesh containing extruded 3D text prisms centered in XY at
    /// <paramref name="centerXY"/> spanning [zBottom, zTop].
    /// </summary>
    public static DMesh3 BuildTextSolid(
        PolygonFont2d font,
        string text,
        double charHeight,
        Vector2d centerXY,
        double zBottom,
        double zTop)
    {
        double scale = charHeight / 7.0;
        double advance = 6.5 * scale;
        string upper = text.ToUpperInvariant();
        double totalWidth = upper.Length * advance - 1.5 * scale;
        double startX = centerXY.x - 0.5 * totalWidth;
        double startY = centerXY.y - 0.5 * charHeight;

        var combined = new DMesh3();
        for (int i = 0; i < upper.Length; i++)
        {
            char ch = upper[i];
            if (ch == ' ' || !font.HasCharacter(ch))
                continue;

            double ox = startX + i * advance;
            foreach (GeneralPolygon2d raw in font.GetCharacter(ch))
            {
                GeneralPolygon2d gp = raw.Duplicate();
                gp.Scale(new Vector2d(scale, scale), Vector2d.Zero);
                gp.Translate(new Vector2d(ox, startY));
                DMesh3 prism = ExtrudeGeneralPolygon(gp, zBottom, zTop);
                AppendMesh(combined, prism);
            }
        }
        return combined;
    }

    public static DMesh3 ExtrudeGeneralPolygon(GeneralPolygon2d poly, double zBottom, double zTop)
    {
        GeneralPolygon2d gp = poly.Duplicate();
        if (gp.Outer.SignedArea < 0)
            gp.Outer.Reverse();
        foreach (Polygon2d hole in gp.Holes)
        {
            if (hole.SignedArea > 0)
                hole.Reverse();
        }

        var gen = new TriangulatedPolygonGenerator { Polygon = gp };
        gen.Generate();
        DMesh3 cap = gen.MakeDMesh();

        // Build closed solid by sharing boundary vertices between bottom cap, top cap, and side walls.
        var solid = new DMesh3();
        var botMap = new Dictionary<int, int>(cap.VertexCount);
        var topMap = new Dictionary<int, int>(cap.VertexCount);

        foreach (int vid in cap.VertexIndices())
        {
            Vector3d p = cap.GetVertex(vid);
            botMap[vid] = solid.AppendVertex(new Vector3d(p.x, p.y, zBottom));
            topMap[vid] = solid.AppendVertex(new Vector3d(p.x, p.y, zTop));
        }

        // Top cap (+Z normal) and bottom cap (-Z normal).
        foreach (int tid in cap.TriangleIndices())
        {
            Index3i t = cap.GetTriangle(tid);
            Vector3d a = cap.GetVertex(t.a), b = cap.GetVertex(t.b), c = cap.GetVertex(t.c);
            double nz = Vector3d.Cross(b - a, c - a).z;
            if (nz >= 0)
            {
                solid.AppendTriangle(topMap[t.a], topMap[t.b], topMap[t.c]);
                solid.AppendTriangle(botMap[t.a], botMap[t.c], botMap[t.b]);
            }
            else
            {
                solid.AppendTriangle(topMap[t.a], topMap[t.c], topMap[t.b]);
                solid.AppendTriangle(botMap[t.a], botMap[t.b], botMap[t.c]);
            }
        }

        // Stitch boundary edges with outward-facing side quads.
        foreach (int eid in cap.BoundaryEdgeIndices())
        {
            Index2i ev = cap.GetEdgeV(eid);
            Index2i et = cap.GetEdgeT(eid);
            Index3i tri = cap.GetTriangle(et.a);
            // Determine directed boundary orientation of the cap triangle matching +Z normal.
            Vector3d p0 = cap.GetVertex(tri.a), p1 = cap.GetVertex(tri.b), p2 = cap.GetVertex(tri.c);
            bool ccw = Vector3d.Cross(p1 - p0, p2 - p0).z >= 0;
            int u = ev.a, v = ev.b;
            bool forward = (tri.a == u && tri.b == v) || (tri.b == u && tri.c == v) || (tri.c == u && tri.a == v);
            if (forward != ccw)
                (u, v) = (v, u);

            int b0 = botMap[u], b1 = botMap[v], t0 = topMap[u], t1 = topMap[v];
            solid.AppendTriangle(b0, b1, t1);
            solid.AppendTriangle(b0, t1, t0);
        }

        return solid;
    }

    private static void AppendMesh(DMesh3 target, DMesh3 src)
    {
        var map = new Dictionary<int, int>(src.VertexCount);
        foreach (int vid in src.VertexIndices())
            map[vid] = target.AppendVertex(src.GetVertex(vid));
        foreach (int tid in src.TriangleIndices())
        {
            Index3i t = src.GetTriangle(tid);
            target.AppendTriangle(map[t.a], map[t.b], map[t.c]);
        }
    }
}
