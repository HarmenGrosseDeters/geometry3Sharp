using System.Diagnostics;
using System.Text.Json;
using g3;
using gs;
using PrintPrep.Core.Checks;
using PrintPrep.Core.Pipeline;

// WrapLossProbe <list.csv or ids> <meshes dir> <out.jsonl> [modes]     one row per file and setting (#4466, loss mark)
if (Environment.GetEnvironmentVariable("DIRS") is { } dd) AlphaWrapLostSurface.Directions = int.Parse(dd);
if (Environment.GetEnvironmentVariable("FAR") is { } ff) AlphaWrapLostSurface.MaxFar = int.Parse(ff);
string dir = args[1], outPath = args[2];
string[] modes = args.Length > 3 ? args[3].Split(',') : ["fine", "d20", "d100"];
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
        if (mode == "d100") wrap.RelativeAlpha = 100;
        var sw = Stopwatch.StartNew();
        bool ok = wrap.Compute() && wrap.Status == MeshAlphaWrap.WrapStatus.Success;
        double wrapTime = sw.Elapsed.TotalSeconds;
        var row = new Dictionary<string, object> { ["model"] = name, ["mode"] = mode, ["ok"] = ok, ["tris"] = input.TriangleCount, ["wrap_s"] = wrapTime, ["diag_mm"] = diag / unit, ["alpha_d"] = wrap.UsedAlpha / diag, ["offset_d"] = wrap.UsedOffset / diag };
        if (ok)
        {
            double t = wrap.UsedOffset + 0.01 * diag;
            sw.Restart();
            AlphaWrapLostSurface.Sample(input, wrap.Result, t, t, null, () => false, out _, out _, out _);
            row["measure_s"] = sw.Elapsed.TotalSeconds;
            row["wrap_tris"] = wrap.Result.TriangleCount;
            // distances in full up to a tenth of the diagonal; surface that is seen in more directions is asked from half a percent on
            AlphaWrapLostSurface.Sample(input, wrap.Result, wrap.UsedOffset + 0.1 * diag, wrap.UsedOffset + 0.0025 * diag, null, () => false, out byte[] seen, out double[] d, out int[] w);
            double asked = 0, all = 0;
            for (int i = 0; i < d.Length; i++) { asked += w[i]; all += seen[i] * w[i]; }
            row["seen"] = all / asked;
            foreach ((string key, double tol) in new[] { ("o+.25", wrap.UsedOffset + 0.0025 * diag), ("o+.5", wrap.UsedOffset + 0.005 * diag), ("o+1", t), ("o+2", wrap.UsedOffset + 0.02 * diag) })
            {
                double lost = 0;
                for (int i = 0; i < d.Length; i++) if (d[i] > tol) lost += seen[i] * w[i];
                row[key] = all > 0 ? lost / all : -1;
            }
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
