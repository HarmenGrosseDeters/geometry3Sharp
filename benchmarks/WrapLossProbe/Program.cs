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
            if (mode == "fine") { row["buried"] = Buried(input, wrap.Result, wrap.UsedOffset + 0.005 * diag, diag, out double oneSide, out double twoSided); row["one_side"] = oneSide; row["two_sided"] = twoSided; }
        }
        string line = JsonSerializer.Serialize(row);
        Console.WriteLine("ROW " + line);
        File.AppendAllText(outPath, line + "\n");
    }
}

// a second way to tell what was closed over, with nothing of the library's measure: from random points, along each random direction in which the input lets one out, how far is it until one leaves the wrap?
// share of the points one can see from where that is more than reach in every such direction
static double Buried(DMesh3 input, DMesh3 wrap, double reach, double diag, out double oneSide, out double twoSided)
{
    var rnd = new Random(7);
    int[] ids = input.TriangleIndices().ToArray();
    var upTo = new double[ids.Length];
    double total = 0;
    for (int i = 0; i < ids.Length; ++i) { double a = input.GetTriArea(ids[i]); if (a > 0) total += a; upTo[i] = total; }
    var directions = new Vector3d[200];
    for (int i = 0; i < directions.Length; ++i) { double z = 2 * rnd.NextDouble() - 1, t = 2 * Math.PI * rnd.NextDouble(), h = Math.Sqrt(1 - z * z); directions[i] = new Vector3d(h * Math.Cos(t), h * Math.Sin(t), z); directions[i].Normalize(); }
    var points = new Vector3d[10000];
    var normals = new Vector3d[10000];
    for (int i = 0; i < points.Length; ++i)
    {
        int k = Array.BinarySearch(upTo, rnd.NextDouble() * total);
        if (k < 0) k = Math.Min(~k, ids.Length - 1);
        normals[i] = input.GetTriNormal(ids[k]);
        double u = Math.Sqrt(rnd.NextDouble()), v = rnd.NextDouble();
        points[i] = (1 - u) * input.GetTriVertex(ids[k], 0) + u * (1 - v) * input.GetTriVertex(ids[k], 1) + u * v * input.GetTriVertex(ids[k], 2);
    }
    var inputTree = new DMeshAABBTree3(input, true);
    var wrapTree = new DMeshAABBTree3(wrap, true);
    int seen = 0, buried = 0, one = 0, two = 0;
    Parallel.For(0, points.Length, i =>
    {
        // for each side of the triangle: does one see out, and is the wrap within reach there (straight ahead, or in a direction that leads out)?
        var sees = new bool[2];
        var near = new bool[2];
        for (int side = 0; side < 2; ++side)
        {
            Vector3d n = side == 0 ? normals[i] : -normals[i];
            var ray = new Ray3d(points[i] + 1e-6 * diag * n, n, true);
            int t = wrapTree.FindNearestHitTriangle(ray, reach);
            if (t != DMesh3.InvalidID)
            {
                double way = MeshQueries.TriangleIntersection(wrap, t, ray).RayParameter;
                near[side] = inputTree.FindNearestHitTriangle(ray, way) == DMesh3.InvalidID;
            }
        }
        foreach (Vector3d d in directions)
        {
            int side = d.Dot(normals[i]) > 0 ? 0 : 1;
            if (sees[side] && near[side]) continue;
            var ray = new Ray3d(points[i] + 1e-6 * diag * d, d, true);
            if (inputTree.FindNearestHitTriangle(ray) != DMesh3.InvalidID) continue;
            sees[side] = true;
            if (wrapTree.FindNearestHitTriangle(ray, reach) != DMesh3.InvalidID) near[side] = true;
        }
        bool lost0 = sees[0] && !near[0], lost1 = sees[1] && !near[1], any = sees[0] || sees[1];
        if (any) Interlocked.Increment(ref seen);
        if (any && !(sees[0] && near[0]) && !(sees[1] && near[1])) Interlocked.Increment(ref buried);
        if (sees[0] && sees[1]) Interlocked.Increment(ref two);
        if (sees[0] && sees[1] && lost0 != lost1) Interlocked.Increment(ref one);
    });
    oneSide = seen == 0 ? -1 : (double)one / seen;
    twoSided = seen == 0 ? -1 : (double)two / seen;
    return seen == 0 ? -1 : (double)buried / seen;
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
    if (id == "@sheets")
    {
        var m = new DMesh3();
        foreach (double x in new[] { 0, 0.3 })
        {
            int a = m.AppendVertex(new Vector3d(x, 0, 0)), b = m.AppendVertex(new Vector3d(x, 20, 0)), c = m.AppendVertex(new Vector3d(x, 20, 20)), d = m.AppendVertex(new Vector3d(x, 0, 20));
            m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d);
        }
        return m;
    }
    if (id == "@hollow") { var m = Box(0, 0, 0, 20, 20, 20); MeshEditor.Append(m, Box(5, 5, 5, 15, 15, 15, true)); return m; }
    double w = id == "@blades" ? 0 : int.Parse(id[5..]) / 10.0;
    var poly = id == "@blades" ? new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(40, 0), new Vector2d(40, 10), new Vector2d(20.25, 10), new Vector2d(20.25, 20), new Vector2d(20.15, 20), new Vector2d(20.15, 10), new Vector2d(19.85, 10), new Vector2d(19.85, 20), new Vector2d(19.75, 20), new Vector2d(19.75, 10), new Vector2d(0, 10) }) : new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(40, 0), new Vector2d(40, 20), new Vector2d(20 + w / 2, 20), new Vector2d(20 + w / 2, 10), new Vector2d(20 - w / 2, 10), new Vector2d(20 - w / 2, 20), new Vector2d(0, 20) });
    var gen = new TriangulatedPolygonGenerator { Polygon = new GeneralPolygon2d(poly) };
    DMesh3 mesh = gen.Generate().MakeDMesh();
    MeshExtrudeMesh ext = new MeshExtrudeMesh(mesh) { ExtrudedPositionF = (v, n, vid) => v + 20 * Vector3d.AxisZ };
    ext.Extrude();
    return mesh;
}
