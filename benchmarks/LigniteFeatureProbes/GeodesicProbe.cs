// Geodesic distances on real terrain (#3204): sheets with a real height profile, which unroll to a plane (exact reference), and the surfaces of the blocks, held between two bounds:
// a path over the surface through points on the edges (never shorter than the shortest) and the library's own path, measured and checked against the triangles it crosses.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;
using LigniteDesktop;

static partial class Program
{
    /// <summary> length of the shortest path from the source to every vertex through the corners and <paramref name="k"/> points inside every edge: a path on the surface, so never shorter than the true distance </summary>
    static double[] EdgePointDistance(DMesh3 m, int source, int k)
    {
        int nv = m.MaxVertexID, n = nv + m.MaxEdgeID * k; var p = new Vector3d[n]; var d = new double[n]; Array.Fill(d, double.PositiveInfinity);
        foreach (int v in m.VertexIndices()) p[v] = m.GetVertex(v); foreach (int e in m.EdgeIndices()) { var v = m.GetEdgeV(e); for (int i = 0; i < k; ++i) p[nv + e * k + i] = p[v.a] + (p[v.b] - p[v.a]) * ((i + 1.0) / (k + 1)); }
        int[] Nodes(int t) { var r = new List<int>(); var v = m.GetTriangle(t); var e = m.GetTriEdges(t); for (int i = 0; i < 3; ++i) { r.Add(v[i]); for (int j = 0; j < k; ++j) r.Add(nv + e[i] * k + j); } return r.ToArray(); }
        var nodes = new int[m.MaxTriangleID][]; foreach (int t in m.TriangleIndices()) nodes[t] = Nodes(t);
        var q = new PriorityQueue<int, double>(); d[source] = 0; q.Enqueue(source, 0);
        while (q.TryDequeue(out int x, out double dx)) {
            if (dx > d[x]) continue; IEnumerable<int> ts; if (x < nv) ts = m.VtxTrianglesItr(x); else { var t = m.GetEdgeT((x - nv) / k); ts = t.b >= 0 ? new[] { t.a, t.b } : new[] { t.a }; }
            foreach (int t in ts) foreach (int y in nodes[t]) { double s = dx + (p[y] - p[x]).Length; if (s < d[y]) { d[y] = s; q.Enqueue(y, s); } }
        }
        return d;
    }

    /// <summary> the largest relative error against bounds: 0 where low <= d <= high; a missing distance is infinite </summary>
    static double WorstError(DMesh3 m, double[] d, Func<int, double> low, Func<int, double> high)
    {
        double w = 0; foreach (int v in m.VertexIndices()) { double a = low(v), b = high(v); if (double.IsInfinity(b)) continue; double x = d[v]; if (double.IsNaN(x)) return double.PositiveInfinity; w = Math.Max(w, Math.Max(a - x, x - b) / Math.Max(b, 1)); } return w;
    }

    static void GeodesicSheets(DgmTileStore s, int id, Block b)
    {
        foreach (bool alongX in new[] { true, false }) foreach (double stretch in new[] { 1.0, 40.0 }) {
            // the real heights along a line of 97 m, drawn out sideways: 24 rows 1 m apart, or 40 m apart (long thin triangles of 1 x 40 m)
            int nx = 97, ny = 25; var h = Enumerable.Range(0, nx).Select(i => H(s, b.X + (alongX ? i - 48 : 0), b.Y + (alongX ? 0 : i - 48))).ToArray(); var arc = new double[nx]; for (int i = 1; i < nx; ++i) arc[i] = arc[i - 1] + Math.Sqrt(1 + (h[i] - h[i - 1]) * (h[i] - h[i - 1]));
            GeodesicSheet(id, b.Class, (alongX ? "x" : "y") + " rows " + stretch, h, arc, nx, ny, stretch);
        }
    }

    static void GeodesicSheetsDry() { var h = Enumerable.Range(0, 97).Select(i => WavyHeight(i - 48, 0)).ToArray(); var arc = new double[97]; for (int i = 1; i < 97; ++i) arc[i] = arc[i - 1] + Math.Sqrt(1 + (h[i] - h[i - 1]) * (h[i] - h[i - 1])); foreach (double stretch in new[] { 1.0, 40.0 }) GeodesicSheet(-1, "canary", "x rows " + stretch, h, arc, 97, 25, stretch); }

    static void GeodesicSheet(int id, string cls, string name, double[] h, double[] arc, int nx, int ny, double stretch)
    {
        var m = new DMesh3(); for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) m.AppendVertex(new Vector3d(i, j * stretch, h[i]));
        for (int j = 0; j + 1 < ny; ++j) for (int i = 0; i + 1 < nx; ++i) { int a = i + j * nx, c = a + nx; if (((i + j) & 1) == 0) { m.AppendTriangle(a, a + 1, c + 1); m.AppendTriangle(a, c + 1, c); } else { m.AppendTriangle(a, a + 1, c); m.AppendTriangle(a + 1, c + 1, c); } }
        foreach (int src in new[] { nx / 2 + ny / 2 * nx, 3 + 2 * nx }) {
            double Exact(int v) => Math.Sqrt((arc[v % nx] - arc[src % nx]) * (arc[v % nx] - arc[src % nx]) + stretch * stretch * (v / nx - src / nx) * (v / nx - src / nx));
            var g = new PolyhedralGeodesicDistance(m); var sw = Stopwatch.StartNew(); var st = g.Compute(new[] { src }); double ms = sw.Elapsed.TotalMilliseconds; bool ok = st == PolyhedralGeodesicStatus.Ok; double err = ok ? WorstError(m, g.Distance, Exact, Exact) : double.NaN;
            bool seen = ok && new[] { 1 + 1e-9, 1 - 1e-9 }.All(f => WorstError(m, g.Distance.Select(x => x * f).ToArray(), Exact, Exact) > 1e-10);
            Row(new { kind = "geo-sheet", verdict = Verdict("geodesic sheet, polyhedral", ok, err <= 1e-12, seen), id, cls, name, src, status = st.ToString(), ms = Math.Round(ms), vertices = m.VertexCount, worstRel = err, bound = g.MaxErrorBound, perVertex = (double)g.Windows / m.VertexCount });
            Heat(id, cls, "sheet " + name, m, src, v => Exact(v), stretch == 1);
            Paths(id, cls, "sheet " + name, m, src, Exact, true);
        }
    }

    static void Heat(int id, string cls, string name, DMesh3 m, int src, Func<int, double> want, bool promised)
    {
        var g = new MeshGeodesicDistance(m); var sw = Stopwatch.StartNew(); bool ok = g.Compute(new[] { src }); double ms = sw.Elapsed.TotalMilliseconds, edge = m.EdgeIndices().Average(e => { var v = m.GetEdgeV(e); return (m.GetVertex(v.a) - m.GetVertex(v.b)).Length; });
        // the documented accuracy is "about 2 %" (up to 3.5 % on coarse curved surfaces) plus one mean edge length near borders: right within 3.5 % plus one edge
        double Off(double f) => m.VertexIndices().Max(v => double.IsInfinity(want(v)) ? 0 : double.IsNaN(g.Distance[v]) ? double.PositiveInfinity : Math.Abs(f * g.Distance[v] - want(v)) / (0.035 * want(v) + edge)); double share = ok ? m.VertexIndices().Count(v => Math.Abs(g.Distance[v] - want(v)) > 0.02 * want(v) + edge) / (double)m.VertexCount : double.NaN;
        // that accuracy is promised for smooth, nearly uniform meshes; for solids with sharp creases and for long thin triangles the guide states 5 to 40 %: measured there, not judged
        Row(new { kind = promised ? "geo-heat" : "geo-heat-measured", verdict = promised ? Verdict("geodesic heat", ok, ok && Off(1) <= 1, ok && Off(1.3) > 1 && Off(0.7) > 1) : "outside the promise", id, cls, name, src, ms = Math.Round(ms), vertices = m.VertexCount, worstOfAllowed = ok ? Off(1) : double.NaN, worstRelBeyondAnEdge = ok ? m.VertexIndices().Max(v => double.IsInfinity(want(v)) || want(v) < 5 * edge ? 0 : (Math.Abs(g.Distance[v] - want(v)) - edge) / want(v)) : double.NaN, shareOver2Percent = share });
    }

    static void Paths(int id, string cls, string name, DMesh3 m, int src, Func<int, double> want, bool exact)
    {
        var rng = new SplitMix(5); var vs = m.VertexIndices().Where(v => v != src && !double.IsInfinity(want(v)) && !double.IsNaN(want(v))).ToArray(); var o = new DistanceOracle(m, Math.Max(1, m.GetBounds().DiagonalLength / 60)); int bad = 0, longer = 0, notOk = 0; double most = 1, off = 0, lengthOff = 0, reportedOff = 0; string first = ""; var sw = new Stopwatch(); bool seen = true;
        for (int i = 0; i < 12; ++i) {
            int v = vs[(int)(rng.Next() * vs.Length)]; var g = new MeshGeodesicPath(m); sw.Start(); var st = g.Compute(src, v); sw.Stop(); if (st != GeodesicPathStatus.Success) { ++notOk; if (first == "") first = st.ToString(); continue; }
            double len = 0, away = 0; for (int k = 0; k + 1 < g.Path.Count; ++k) { len += (g.Path[k + 1] - g.Path[k]).Length; for (int q = 0; q <= 4; ++q) away = Math.Max(away, o.Distance(g.Path[k] + (g.Path[k + 1] - g.Path[k]) * (q / 4.0))); }
            // the points are traced within 1e-6 of an edge length (MeshGeodesicPath.trace_tolerance), so their length may differ from the reported one by that
            bool Good(double l, double a) => a < 1e-7 && Math.Abs(l / g.Length - 1) < 1e-6 && g.Length > want(v) * (1 - 1e-9) && l > want(v) * (1 - 1e-6) && (!exact || g.Length < want(v) * (1 + 1e-9)); lengthOff = Math.Max(lengthOff, Math.Abs(len / g.Length - 1)); reportedOff = Math.Max(reportedOff, exact ? Math.Abs(g.Length / want(v) - 1) : 0); if (!Good(len, away)) { ++bad; if (first == "") first = $"length {len} reported {g.Length} want {want(v)} away {away}"; }
            seen &= !Good((m.GetVertex(src) - m.GetVertex(v)).Length * 0.999, away) && !Good(len * 1.001, away) && !Good(len, 0.01); off = Math.Max(off, away); double r = len / want(v); most = Math.Max(most, r); if (r > 1 + 2e-6) ++longer;
        }
        Row(new { kind = "geo-path", verdict = Verdict("geodesic path", notOk == 0, bad == 0, seen), id, cls, name, src, bad, notOk, longerThanShortest = longer, longestRatio = most, awayFromSurface = off, pointsAgainstReported = lengthOff, reportedAgainstExact = exact ? reportedOff : double.NaN, first, ms = Math.Round(sw.Elapsed.TotalMilliseconds / 12, 1) });
    }

    /// <summary> the distance of a point from a triangle </summary>
    static double OffTriangle(DMesh3 m, int t, Vector3d p) { var tri = new Triangle3d(); m.GetTriVertices(t, ref tri.V0, ref tri.V1, ref tri.V2); var q = new DistPoint3Triangle3(p, tri); q.GetSquared(); return (q.TriangleClosest - p).Length; }       // (the square itself carries rounding of 1e-14, which is 1e-7 in the distance)

    static void GeodesicGround(Ground g)
    {
        var m = g.Mesh; var rng = new SplitMix((ulong)(900 + g.Id)); int src = m.VertexIndices().OrderBy(v => (m.GetVertex(v).xy - new Vector2d(20 * rng.Next() - 10, 20 * rng.Next() - 10)).LengthSquared).ThenByDescending(v => m.GetVertex(v).z).First();
        var up = EdgePointDistance(m, src, 8); var p = new PolyhedralGeodesicDistance(m); var sw = Stopwatch.StartNew(); var st = p.Compute(new[] { src }); double ms = sw.Elapsed.TotalMilliseconds; bool ok = st == PolyhedralGeodesicStatus.Ok;
        // two bounds that need no accuracy of their own: the path through edge points is a path on the surface, so a longer distance is too long; and the traced path of every vertex, checked
        // segment by segment to lie in its triangle and to have the reported length, is a path too, so a distance equal to its length is not too short. What lies between is reported (gap).
        int traced = 0, badTrace = 0, tooLong = 0; double gap = 0; string first = "";
        string why = "";
        double Along(int v)
        {
            if (v == src) return 0; var t = p.TracePath(v); why = t.Status.ToString(); if (t.Status != PolyhedralGeodesicPathStatus.Ok) return double.NaN;
            if (t.Points[0].Position != m.GetVertex(src) || t.Points[^1].Position != m.GetVertex(v)) { why = "ends elsewhere"; return double.NaN; }
            double len = 0; for (int k = 0; k + 1 < t.Points.Count; ++k) { Vector3d x = t.Points[k].Position, y = t.Points[k + 1].Position; double e = Math.Max(OffTriangle(m, t.Faces[k], x), OffTriangle(m, t.Faces[k], y)); if (e > 1e-9 * (1 + x.Length)) { why = $"segment {k} of {t.Points.Count - 1}, {(y - x).Length:E1} long, {e:E1} off its triangle"; return double.NaN; } len += (y - x).Length; } return len;
        }
        // (a traced path ends at a vertex that is within 1e-9 of the extent, GEODESICS.md A.8)
        double extent = m.GetBounds().DiagonalLength, worst = 0; bool Same(double d, double len) => Math.Abs(d - len) <= 1e-9 * extent; bool seen = ok, longerSeen = false; double farthest = 0; int far = src;
        if (ok) foreach (int v in m.VertexIndices()) {
            double d = p.Distance[v]; if (double.IsNaN(d)) continue; if (d > farthest) { farthest = d; far = v; }
            double len = Along(v); ++traced; worst = Math.Max(worst, Math.Abs(d - len)); longerSeen |= d * 1.02 > up[v] * (1 + 1e-9) && v != src; if (!Same(d, len)) { ++badTrace; if (first == "") first = $"v {v} length {len:R} distance {d:R} {why}"; } if (d > up[v] * (1 + 1e-9)) { ++tooLong; if (first == "") first = $"v {v} distance {d:R} known path {up[v]:R}"; } if (v != src) gap = Math.Max(gap, up[v] / d - 1);
        }
        // planted: a distance 1e-6 shorter is not the length of its path; all distances 2 % longer are beaten by a known path
        if (ok) seen = far != src && !Same(farthest * (1 - 1e-6), Along(far)) && longerSeen;
        int missing = ok ? m.VertexIndices().Count(v => double.IsNaN(p.Distance[v]) != double.IsInfinity(up[v])) : -1;
        Row(new { kind = "geo-ground", verdict = Verdict("geodesic ground, polyhedral", ok, badTrace == 0 && tooLong == 0 && missing == 0, seen), g.Id, g.Class, ground = g.Kind, status = st.ToString(), ms = Math.Round(ms), vertices = m.VertexCount, gapToKnownPath = gap, bound = p.MaxErrorBound, windowsPerVertex = (double)p.Windows / m.VertexCount, traced, worstTrace = worst, badTrace, tooLong, missing, first });
        double Want(int v) => ok && !double.IsNaN(p.Distance[v]) ? p.Distance[v] : double.PositiveInfinity; if (!ok) return;
        Heat(g.Id, g.Class, "ground " + g.Kind, m, src, Want, false); Paths(g.Id, g.Class, "ground " + g.Kind, m, src, Want, false);
    }

    static void GeodesicCanaries()
    {
        // a cube: from a corner to the opposite corner the shortest way over the surface is sqrt(5); over the edge points it is a little longer
        var c = BoxMesh(BoxPts(0, 0, 0, 1, 1, 1)); var up = EdgePointDistance(c, 0, 5); Expect("edge-point-distance", up[6] >= Math.Sqrt(5) - 1e-12 && up[6] < Math.Sqrt(5) * 1.01, new { got = up[6], want = Math.Sqrt(5) });
    }
}
