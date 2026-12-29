using System.Diagnostics;
using System.Text.Json;
using g3;
using gs;
using PrintPrep.Core.Checks;
using PrintPrep.Core.Pipeline;

// WrapLossProbe <list.csv or ids> <meshes dir> <out.jsonl> [modes]     one row per file and setting (#4466, loss mark)
string dir = args[1], outPath = args[2];
string[] modes = args.Length > 3 ? args[3].Split(',') : ["fine", "d20", "d20fit", "d100", "d100fit"];
foreach (string id in args[0].Split(','))
{
    DMesh3 input;
    string name = id;
    if (id.StartsWith('@')) input = Canary(id);
    else
    {
        string path = Directory.GetFiles(dir, id + ".*")[0];
        if (RepairPipeline.LoadMesh(path) is not { Ok: true, Mesh: { } m }) { Console.WriteLine(id + " not readable"); continue; }
        input = m;
    }
    double diag = MeshRepairMetrics.TriangleBounds(input).DiagonalLength, extent = input.GetBounds().MaxDim;
    double unit = extent / PrintableCheck.ReadSizeMm(extent);
    foreach (string mode in modes)
    {
        var wrap = new MeshAlphaWrap(input) { MaxThreads = 1 };
        if (mode == "fine") { double u = 1 / WrapUnit(input); wrap.Alpha = WrapCorrection.CoarseDetailMm * u; wrap.Offset = WrapCorrection.DistanceMm * u; }
        if (mode.StartsWith("d100")) wrap.RelativeAlpha = 100;
        wrap.FitToInput = mode.EndsWith("fit");
        var sw = Stopwatch.StartNew();
        bool ok = wrap.Compute() && wrap.Status == MeshAlphaWrap.WrapStatus.Success;
        double wrapTime = sw.Elapsed.TotalSeconds;
        var row = new Dictionary<string, object> { ["model"] = name, ["mode"] = mode, ["ok"] = ok, ["tris"] = input.TriangleCount, ["wrap_s"] = wrapTime, ["diag_mm"] = diag / unit, ["alpha_d"] = wrap.UsedAlpha / diag, ["offset_d"] = wrap.UsedOffset / diag };
        if (ok)
        {
            row["wrap_tris"] = wrap.Result.TriangleCount;
            row["measure_s"] = wrap.PhaseMilliseconds["lost_surface"] / 1000.0;
            row["wrap_s"] = wrapTime - wrap.PhaseMilliseconds["lost_surface"] / 1000.0;
            row["share"] = wrap.LostSurfaceShare;
            row["lost"] = wrap.LostSurface;
        }
        string line = JsonSerializer.Serialize(row);
        Console.WriteLine("ROW " + line);
        File.AppendAllText(outPath, line + "\n");
    }
}

static double WrapUnit(DMesh3 m) { double e = m.GetBounds().MaxDim; return PrintableCheck.ReadSizeMm(e) / e; }

static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1, bool reverse = false)
{
    var g = new TrivialBox3Generator { Box = new Box3d(new Vector3d((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), new Vector3d((x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2)) };
    var m = g.Generate().MakeDMesh();
    if (reverse) m.ReverseOrientation();
    return m;
}

// @cube; @hollow; @slotNARROW: block 40 x 20 x 20 with a slot of that width (tenths of a mm), 10 deep, across
static DMesh3 Canary(string id)
{
    if (id == "@cube") return Box(0, 0, 0, 20, 20, 20);
    if (id == "@hollow") { var m = Box(0, 0, 0, 20, 20, 20); MeshEditor.Append(m, Box(5, 5, 5, 15, 15, 15, true)); return m; }
    double w = int.Parse(id[5..]) / 10.0;
    var poly = new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(40, 0), new Vector2d(40, 20), new Vector2d(20 + w / 2, 20), new Vector2d(20 + w / 2, 10), new Vector2d(20 - w / 2, 10), new Vector2d(20 - w / 2, 20), new Vector2d(0, 20) });
    var gen = new TriangulatedPolygonGenerator { Polygon = new GeneralPolygon2d(poly) };
    DMesh3 mesh = gen.Generate().MakeDMesh();
    MeshExtrudeMesh ext = new MeshExtrudeMesh(mesh) { ExtrudedPositionF = (v, n, vid) => v + 20 * Vector3d.AxisZ };
    ext.Extrude();
    return mesh;
}
