using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

static partial class Program
{
    static HeightGrid LoadGrid(string path)
    {
        var r = GeoTiffReader.ReadFile(path);
        return r.Grid ?? throw new Exception("grid not read: " + r.Message);
    }

    static HeightGrid CanaryGrid(double relief = 1)
    {
        const int n = 97;
        var z = new double[n * n];
        for (int j = 0; j < n; j++)
            for (int i = 0; i < n; i++)
                z[i + n * j] = 100 + relief * (0.3 * i + 3 * Math.Sin(i * 0.23) * Math.Cos(j * 0.19));
        return new HeightGrid(z, n, n, 500000, 5000000, 10);
    }

    // ---------------- tiles

    static Verdict Tiles(HeightGrid g, int plant)
    {
        var sw = Stopwatch.StartNew();
        var pyr = new TerrainTilePyramid { Grid = g, TileSize = 32 * (g.NX > 200 ? 4 : 1), LevelCount = 4 };
        bool ok = pyr.Compute();
        long ms = sw.ElapsedMilliseconds;
        if (!ok) return Verdict.Refused(ms, pyr.Status + ": " + pyr.Message);
        double cs = g.CellSize;
        var seamHeights = new Dictionary<(int, int, int), TileHeights>();
        // the tiles must cover the whole grid without gap or overlap (planted fault 2: the last column is forgotten)
        int tilesX = plant == 2 ? pyr.TilesX - 1 : pyr.TilesX;
        for (int l = 0; l < 4; l++) {
            int atY = 0;
            for (int ty = 0; ty < pyr.TilesY; ty++) {
                int atX = 0;
                for (int tx = 0; tx < tilesX; tx++) {
                    var t = pyr.GetTile(tx, ty, l);
                    if (t.CellX0 != atX || t.CellY0 != atY) return Verdict.Wrong(ms, $"tile {tx},{ty} level {l} does not start where its neighbour ends");
                    atX = t.CellX1;
                    if (tx == tilesX - 1) { if (atX != g.NX - 1) return Verdict.Wrong(ms, $"the tiles end at column {atX} of {g.NX - 1}"); }
                }
                atY = pyr.GetTile(0, ty, l).CellY1;
            }
            if (atY != g.NY - 1) return Verdict.Wrong(ms, $"the tiles end at row {atY} of {g.NY - 1}");
        }
        double worst = 0;
        for (int ty = 0; ty < pyr.TilesY; ty++)
            for (int tx = 0; tx < pyr.TilesX; tx++)
                for (int l = 0; l < 4; l++) {
                    TerrainTile t = pyr.GetTile(tx, ty, l);
                    var mesh = t.SurfaceMesh;
                    var verts = mesh.VertexIndices().ToDictionary(v => v, v => mesh.GetVertex(v));
                    // fault of the canary: one vertex of one tile far off
                    if (plant == 1 && tx == 0 && ty == 0 && l == 0) { int v = verts.Keys.First(); var p = verts[v]; p.z += 2 * t.GuaranteedError + 1; verts[v] = p; }
                    double asked = pyr.HeightError * Math.Pow(4, l);
                    if (Math.Abs(t.GuaranteedError - asked) > 1e-12 * asked) return Verdict.Wrong(ms, $"stated bound {t.GuaranteedError:g4} instead of {asked:g4}");
                    int down = mesh.TriangleIndices().Count(i => { var x = mesh.GetTriangle(i); Vector3d a = verts[x.a], b = verts[x.b], c = verts[x.c]; return (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y) <= 0; });
                    if (down > 0) return Verdict.Wrong(ms, $"tile {tx},{ty} level {l}: {down} triangles face down or are flat seen from above");
                    var h = new TileHeights(g, t, mesh.TriangleIndices().Select(mesh.GetTriangle).Select(x => (verts[x.a], verts[x.b], verts[x.c])).ToList());
                    seamHeights[(tx, ty, l)] = h;
                    double err = h.MaxError(out string cover);
                    if (cover != null) return Verdict.Wrong(ms, $"tile {tx},{ty} level {l}: {cover}");
                    if (!t.HasData) continue;
                    if (err > t.GuaranteedError * (1 + 1e-9) + 1e-9) return Verdict.Wrong(ms, $"tile {tx},{ty} level {l}: error {err:g4} above the bound {t.GuaranteedError:g4}");
                    if (err > t.SurfaceError + 1e-6 * Math.Max(1, t.SurfaceError)) return Verdict.Wrong(ms, $"tile {tx},{ty} level {l}: error {err:g4} above the stated {t.SurfaceError:g4}");
                    worst = Math.Max(worst, err / t.GuaranteedError);
                }
        // walls stand on the tile's sides and face away from it (planted fault 4: turned inwards)
        foreach (var key in seamHeights.Keys) {
            var t = pyr.GetTile(key.Item1, key.Item2, key.Item3);
            var full = t.MeshWithWalls;
            double x0 = g.X(t.CellX0), x1 = g.X(t.CellX1), y0 = g.Y(t.CellY0), y1 = g.Y(t.CellY1), tol = 1e-6 * cs;
            int inward = 0;
            foreach (int id in full.TriangleIndices()) {
                var x = full.GetTriangle(id);
                Vector3d a = full.GetVertex(x.a), b = full.GetVertex(x.b), c = full.GetVertex(x.c), n = (b - a).Cross(c - a);
                if (n.Length == 0 || Math.Abs(n.z) > 1e-6 * n.Length) continue;   // surface triangle
                if (plant == 4) n = -n;
                bool On(double u, double v, double w) => Math.Abs(u - w) <= tol && Math.Abs(v - w) <= tol;
                bool west = On(a.x, b.x, x0) && Math.Abs(c.x - x0) <= tol, east = On(a.x, b.x, x1) && Math.Abs(c.x - x1) <= tol;
                bool south = On(a.y, b.y, y0) && Math.Abs(c.y - y0) <= tol, north = On(a.y, b.y, y1) && Math.Abs(c.y - y1) <= tol;
                if (!(west || east || south || north)) return Verdict.Wrong(ms, $"tile {key}: a vertical triangle is not on a side of the tile");
                if (west && n.x >= 0 || east && n.x <= 0 || south && n.y >= 0 || north && n.y <= 0) inward++;
            }
            if (inward > 0) return Verdict.Wrong(ms, $"tile {key}: {inward} wall triangles face into the tile");
        }
        // cracks: along every shared side, each level against each level of the neighbour
        var walls = new Dictionary<(int, int, int), List<(Vector3d, Vector3d)>>();
        foreach (var key in seamHeights.Keys) {
            var m = pyr.GetTile(key.Item1, key.Item2, key.Item3).MeshWithWalls;
            if (plant == 3) { walls[key] = new List<(Vector3d, Vector3d)>(); continue; }   // the walls are gone
            walls[key] = m.EdgeIndices().Select(e => m.GetEdgeV(e)).Select(ev => (m.GetVertex(ev.a), m.GetVertex(ev.b))).ToList();
        }
        for (int ty = 0; ty < pyr.TilesY; ty++)
            for (int tx = 0; tx < pyr.TilesX; tx++)
                foreach (var (nx, ny, alongY) in new[] { (tx + 1, ty, true), (tx, ty + 1, false) }) {
                    if (nx >= pyr.TilesX || ny >= pyr.TilesY) continue;
                    for (int la = 0; la < 4; la++)
                        for (int lb = 0; lb < 4; lb++) {
                            string c = Crack(g, pyr.GetTile(tx, ty, la), seamHeights[(tx, ty, la)], walls[(tx, ty, la)], seamHeights[(nx, ny, lb)], walls[(nx, ny, lb)], alongY);
                            if (c != null) return Verdict.Wrong(ms, $"tiles {tx},{ty} L{la} and {nx},{ny} L{lb}: {c}");
                        }
                }
        return Verdict.Right(ms, $"{pyr.TilesX}x{pyr.TilesY} tiles, largest error/bound {worst:f3}");
    }

    static string Crack(HeightGrid g, TerrainTile a, TileHeights ha, List<(Vector3d, Vector3d)> wa, TileHeights hb, List<(Vector3d, Vector3d)> wb, bool alongY)
    {
        double cs = g.CellSize;
        double line = alongY ? g.X(a.CellX1) : g.Y(a.CellY1);
        int from = alongY ? a.CellY0 : a.CellX0, to = alongY ? a.CellY1 : a.CellX1;
        double tol = 1e-7 * cs;
        bool OnLine((Vector3d, Vector3d) e) => Math.Abs((alongY ? e.Item1.x : e.Item1.y) - line) <= tol && Math.Abs((alongY ? e.Item2.x : e.Item2.y) - line) <= tol;
        var ea = ha.Edges().Where(OnLine).ToList(); var eb = hb.Edges().Where(OnLine).ToList();
        var la = wa.Where(OnLine).ToList(); var lb = wb.Where(OnLine).ToList();
        for (int k = 0; k < to - from; k++) {
            // where both sides have a cell
            int ci = alongY ? a.CellX1 : from + k, cj = alongY ? from + k : a.CellY1;
            if (!CellValid(g, alongY ? ci - 1 : ci, alongY ? cj : cj - 1) || !CellValid(g, ci, cj)) continue;
            foreach (double f in new[] { 0.001, 0.25, 0.5, 0.75, 0.999 }) {
                double s = (alongY ? g.Y(from + k) : g.X(from + k)) + f * cs;
                double za = SeamZ(ea, s, alongY), zb = SeamZ(eb, s, alongY);
                if (double.IsNaN(za) || double.IsNaN(zb)) return "no surface edge on the shared side";
                if (Math.Abs(za - zb) <= 1e-6) continue;
                bool aHigher = za > zb;
                double bottom = LowestEdge(aHigher ? la : lb, s, alongY);
                if (bottom > Math.Min(za, zb) + 1e-6) return $"gap of {Math.Abs(za - zb):g4} not closed by a wall";
            }
        }
        return null;
    }

    static double SeamZ(List<(Vector3d, Vector3d)> edges, double s, bool alongY)
    {
        foreach (var (p, q) in edges) {
            double sp = alongY ? p.y : p.x, sq = alongY ? q.y : q.x;
            if (s >= Math.Min(sp, sq) && s <= Math.Max(sp, sq) && sp != sq) return p.z + (q.z - p.z) * (s - sp) / (sq - sp);
        }
        return double.NaN;
    }

    // wall triangles have slanted edges; the bottom line is the lowest of all edges over s
    static double LowestEdge(List<(Vector3d, Vector3d)> edges, double s, bool alongY)
    {
        double best = double.PositiveInfinity;
        foreach (var (p, q) in edges) {
            double sp = alongY ? p.y : p.x, sq = alongY ? q.y : q.x;
            if (s >= Math.Min(sp, sq) && s <= Math.Max(sp, sq) && sp != sq) best = Math.Min(best, p.z + (q.z - p.z) * (s - sp) / (sq - sp));
        }
        return best;
    }

    static bool CellValid(HeightGrid g, int i, int j) =>
        i >= 0 && j >= 0 && i < g.NX - 1 && j < g.NY - 1 && HeightGrid.IsData(g[i, j]) && HeightGrid.IsData(g[i + 1, j]) && HeightGrid.IsData(g[i, j + 1]) && HeightGrid.IsData(g[i + 1, j + 1]);

    /// <summary>A tile's triangles in grid index coordinates, bucketed by cell.</summary>
    sealed class TileHeights
    {
        readonly HeightGrid g;
        readonly TerrainTile t;
        readonly List<(Vector3d, Vector3d, Vector3d)> tris;
        readonly List<int>[] bucket;
        readonly int w, h;
        List<(Vector3d, Vector3d)> edges;

        public TileHeights(HeightGrid g, TerrainTile t, List<(Vector3d, Vector3d, Vector3d)> tris)
        {
            this.g = g; this.t = t; this.tris = tris;
            w = t.CellX1 - t.CellX0; h = t.CellY1 - t.CellY0;
            bucket = new List<int>[w * h];
            for (int i = 0; i < tris.Count; i++) {
                var (a, b, c) = tris[i];
                int x0 = Cell(Math.Min(a.x, Math.Min(b.x, c.x)), true), x1 = Cell(Math.Max(a.x, Math.Max(b.x, c.x)), true);
                int y0 = Cell(Math.Min(a.y, Math.Min(b.y, c.y)), false), y1 = Cell(Math.Max(a.y, Math.Max(b.y, c.y)), false);
                for (int y = y0; y <= y1; y++)
                    for (int x = x0; x <= x1; x++) (bucket[x + w * y] ??= new List<int>()).Add(i);
            }
        }

        int Cell(double v, bool isX)
        {
            double f = (v - (isX ? g.X0 : g.Y0)) / g.CellSize - (isX ? t.CellX0 : t.CellY0);
            return Math.Max(0, Math.Min((isX ? w : h) - 1, (int)Math.Floor(f)));
        }

        public IEnumerable<(Vector3d, Vector3d)> Edges() => edges ??= tris.SelectMany(x => new[] { (x.Item1, x.Item2), (x.Item2, x.Item3), (x.Item3, x.Item1) }).ToList();

        double Z(double x, double y)
        {
            var list = bucket[Cell(x, true) + w * Cell(y, false)];
            if (list == null) return double.NaN;
            double bestZ = double.NaN, bestOut = 1e-6;
            foreach (int i in list) {
                var (a, b, c) = tris[i];
                double d = (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y);
                if (d == 0) continue;
                double u = ((x - a.x) * (c.y - a.y) - (c.x - a.x) * (y - a.y)) / d;
                double v = ((b.x - a.x) * (y - a.y) - (x - a.x) * (b.y - a.y)) / d;
                double outside = Math.Max(0, Math.Max(-u, Math.Max(-v, u + v - 1)));
                if (outside < bestOut) { bestOut = outside; bestZ = a.z + u * (b.z - a.z) + v * (c.z - a.z); }
            }
            return bestZ;
        }

        /// <summary>Largest difference between mesh and grid surface: at all nodes, mesh vertices and crossings of mesh edges with grid lines and diagonals.</summary>
        public double MaxError(out string cover)
        {
            cover = null;
            double cs = g.CellSize, max = 0, area = 0, want = 0;
            for (int j = t.CellY0; j < t.CellY1; j++)
                for (int i = t.CellX0; i < t.CellX1; i++) {
                    if (!CellValid(g, i, j)) continue;
                    want += cs * cs;
                    foreach (var (ii, jj) in new[] { (i, j), (i + 1, j), (i, j + 1), (i + 1, j + 1) }) {
                        double z = Z(g.X(ii) + (i + 0.5 - ii) * cs * 1e-9, g.Y(jj) + (j + 0.5 - jj) * cs * 1e-9);
                        if (double.IsNaN(z)) { cover = "a node of a data cell has no surface"; return 0; }
                        max = Math.Max(max, Math.Abs(z - g[ii, jj]) - 1e-6 * cs);
                    }
                }
            foreach (var (a, b, c) in tris) area += Math.Abs((b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y)) / 2;
            if (Math.Abs(area - want) > 1e-6 * Math.Max(want, cs * cs)) { cover = $"covered area {area / (cs * cs):f3} cells instead of {want / (cs * cs):f0}"; return 0; }
            var ts = new List<double>();
            foreach (var (p, q) in Edges()) {
                double ax = (p.x - g.X0) / cs, ay = (p.y - g.Y0) / cs, bx = (q.x - g.X0) / cs, by = (q.y - g.Y0) / cs;
                ts.Clear();
                ts.Add(0); ts.Add(1);
                Lines(ax, bx, ts); Lines(ay, by, ts); Lines(ax - ay, bx - by, ts);
                foreach (double s in ts) {
                    double x = p.x + (q.x - p.x) * s, y = p.y + (q.y - p.y) * s;
                    double grid = g.Height(x, y);
                    if (double.IsNaN(grid)) continue;
                    max = Math.Max(max, Math.Abs(p.z + (q.z - p.z) * s - grid));
                }
            }
            return max;
        }

        static void Lines(double a, double b, List<double> ts)
        {
            if (a == b) return;
            for (double k = Math.Ceiling(Math.Min(a, b)); k <= Math.Max(a, b); k++) ts.Add((k - a) / (b - a));
        }
    }

    // ---------------- building pads

    static Verdict Pads(HeightGrid g, string id, int plant)
    {
        var rnd = new Random(id.Aggregate(17, (h, c) => h * 31 + c));
        var notes = new List<string>();
        long ms = 0;
        int okCount = 0, refused = 0;
        for (int k = 0; k < 3; k++) {
            double half = (3 + rnd.Next(6)) * g.CellSize;
            double cx = g.X0 + (0.35 + 0.3 * rnd.NextDouble()) * (g.X1 - g.X0), cy = g.Y0 + (0.35 + 0.3 * rnd.NextDouble()) * (g.Y1 - g.Y0);
            var poly = new Polygon2d(new[] { new Vector2d(cx - half, cy - half * 0.7), new Vector2d(cx + half, cy - half * 0.7), new Vector2d(cx + half, cy + half * 0.7), new Vector2d(cx - half, cy + half * 0.7) });
            if (plant == 3) {   // the library gets an outline one cell larger than the judge's
                double w = half + g.CellSize, d = half * 0.7 + g.CellSize;
                poly = new Polygon2d(new[] { new Vector2d(cx - w, cy - d), new Vector2d(cx + w, cy - d), new Vector2d(cx + w, cy + d), new Vector2d(cx - w, cy + d) });
            }
            var pad = new TerrainBuildingPad { Grid = g, Polygon = poly, SwellFactor = 1.0 };
            var sw = Stopwatch.StartNew();
            bool ok = pad.Compute();
            ms += sw.ElapsedMilliseconds;
            if (!ok) { refused++; notes.Add(pad.Status.ToString()); continue; }
            okCount++;
            var m = pad.BuildModifiedGrid();
            double h = pad.PadElevation;
            if (plant == 1) { int i = (int)Math.Round((cx - g.X0) / g.CellSize), j = (int)Math.Round((cy - g.Y0) / g.CellSize); m[i, j] = h + 0.5; }
            if (plant == 2)   // vertical walls: every slope outside the level footprint is missing
                for (int j = 0; j < g.NY; j++)
                    for (int i = 0; i < g.NX; i++)
                        if (Math.Abs(m[i, j] - h) > 1e-6) m[i, j] = g[i, j];
            string why = PadSurface(g, m, h, cx - half, cx + half, cy - half * 0.7, cy + half * 0.7);
            if (why != null) return Verdict.Wrong(ms, $"pad {k}: {why}");
            double cut = 0, fill = 0;
            for (int j = 0; j < g.NY - 1; j++)
                for (int i = 0; i < g.NX - 1; i++) {
                    if (!CellValid(g, i, j)) continue;
                    double d00 = m[i, j] - g[i, j], d10 = m[i + 1, j] - g[i + 1, j], d11 = m[i + 1, j + 1] - g[i + 1, j + 1], d01 = m[i, j + 1] - g[i, j + 1];
                    Split(d00, d10, d11, g.CellSize, ref cut, ref fill);
                    Split(d00, d11, d01, g.CellSize, ref cut, ref fill);
                }
            double scale = Math.Max(1, Math.Max(cut, fill));
            if (Math.Abs(cut - pad.CutVolume) > 1e-5 * scale || Math.Abs(fill - pad.FillVolume) > 1e-5 * scale)
                return Verdict.Wrong(ms, $"pad {k}: stated cut/fill {pad.CutVolume:g6}/{pad.FillVolume:g6}, recomputed {cut:g6}/{fill:g6}");
            if (Math.Abs(cut - fill) > 2e-3 * scale) return Verdict.Wrong(ms, $"pad {k}: not balanced, cut {cut:g6} fill {fill:g6}");
        }
        if (okCount == 0) return Verdict.Refused(ms, string.Join(" ", notes));
        return Verdict.Right(ms, $"{okCount} of 3 pads computed and right" + (refused > 0 ? ", refused: " + string.Join(" ", notes) : ""));
    }

    /// <summary>
    /// The documented pad, node for node: every corner of a grid triangle under the rectangle is level; every other node is either
    /// untouched or the ground clamped to the slope cones (cut 1:1, fill 1:1.5) of its distance to the level nodes; and no node
    /// next to a graded one still needs a slope. Missing data never appears.
    /// </summary>
    static string PadSurface(HeightGrid g, HeightGrid m, double h, double x0, double x1, double y0, double y1)
    {
        int nx = g.NX, ny = g.NY;
        double cs = g.CellSize, eps = 1e-6;
        var level = new bool[nx * ny];
        for (int j = 0; j < ny - 1; j++)
            for (int i = 0; i < nx - 1; i++) {
                double u0 = Math.Max(0, (x0 - g.X(i)) / cs), u1 = Math.Min(1, (x1 - g.X(i)) / cs), v0 = Math.Max(0, (y0 - g.Y(j)) / cs), v1 = Math.Min(1, (y1 - g.Y(j)) / cs);
                if (u0 >= u1 || v0 >= v1) continue;
                if (u1 > v0) level[i + nx * j] = level[i + 1 + nx * j] = level[i + 1 + nx * (j + 1)] = true;
                if (v1 > u0) level[i + nx * j] = level[i + nx * (j + 1)] = level[i + 1 + nx * (j + 1)] = true;
            }
        var core = new List<(int, int)>();
        for (int j = 0; j < ny; j++)
            for (int i = 0; i < nx; i++) {
                if (!HeightGrid.IsData(g[i, j])) continue;
                if (!HeightGrid.IsData(m[i, j])) return "a node lost its height";
                if (level[i + nx * j]) {
                    if (Math.Abs(m[i, j] - h) > eps) return $"a node under the outline is {Math.Abs(m[i, j] - h):g3} off level";
                    core.Add((i, j));
                }
            }
        var isCore = new HashSet<(int, int)>(core);
        double Clamped(int i, int j)
        {
            double d = double.MaxValue;
            foreach (var (a, b) in core) d = Math.Min(d, (double)(a - i) * (a - i) + (double)(b - j) * (b - j));
            d = Math.Sqrt(d) * cs;
            return Math.Max(h - d / 1.5, Math.Min(h + d, g[i, j]));
        }
        for (int j = 0; j < ny; j++)
            for (int i = 0; i < nx; i++) {
                if (isCore.Contains((i, j)) || !HeightGrid.IsData(g[i, j]) || m[i, j] == g[i, j]) continue;
                double want = Clamped(i, j);
                if (Math.Abs(m[i, j] - want) > eps) return $"a graded node is {Math.Abs(m[i, j] - want):g3} off the asked slope";
            }
        for (int j = 0; j < ny; j++)
            for (int i = 0; i < nx; i++) {
                if (!isCore.Contains((i, j)) && (!HeightGrid.IsData(g[i, j]) || m[i, j] == g[i, j])) continue;
                for (int dj = -1; dj <= 1; dj++)
                    for (int di = -1; di <= 1; di++) {
                        int a = i + di, b = j + dj;
                        if (a < 0 || b < 0 || a >= nx || b >= ny || isCore.Contains((a, b)) || !HeightGrid.IsData(g[a, b]) || m[a, b] != g[a, b]) continue;
                        double off = Math.Abs(Clamped(a, b) - g[a, b]);
                        if (off > eps) return $"the slope stops: an untouched node next to graded ground is {off:g3} outside it";
                    }
            }
        return null;
    }

    /// <summary>Volumes of the positive and negative part of a linear function over half a cell.</summary>
    static void Split(double a, double b, double c, double cs, ref double cut, ref double fill)
    {
        double area = cs * cs / 2, mean = (a + b + c) / 3;
        double[] v = { a, b, c };
        Array.Sort(v);
        double pos;
        if (v[0] >= 0) pos = mean * area;
        else if (v[2] <= 0) pos = 0;
        else if (v[1] <= 0) pos = area * v[2] * v[2] * v[2] / (3 * (v[2] - v[0]) * (v[2] - v[1]));
        else pos = mean * area + area * (-v[0]) * (-v[0]) * (-v[0]) / (3 * (v[1] - v[0]) * (v[2] - v[0]));
        fill += pos;
        cut += pos - mean * area;
    }
}
