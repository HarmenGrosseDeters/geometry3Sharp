// PROBE #2965 (never merge): through how wide an opening is the space reached in which nearly equal wraps differ?
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;

static class BandProbe
{
    static readonly (int, int, int)[] N6 = { (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1) };

    // widest path (max of the smallest clearance) on a grid from the seeds; parent chain and the node of the smallest clearance
    static void Widest(float[] d, int nx, int ny, int nz, float floor, IEnumerable<int> seeds, float[] b, int[] parent, int stopAt = -1)
    {
        Array.Fill(b, -1f); Array.Fill(parent, -1);
        var q = new PriorityQueue<int, float>();
        // (grown by the own clearance of the nodes, a maximum spanning tree: a chain is the widest way in every part, not only at its bottleneck)
        foreach (int s in seeds) if (d[s] >= floor) { b[s] = d[s]; q.Enqueue(s, -d[s]); }
        while (q.TryDequeue(out int c, out _)) {
            if (c == stopAt) return;
            int x = c % nx, y = c / nx % ny, z = c / nx / ny;
            foreach (var (ex, ey, ez) in N6) {
                int X = x + ex, Y = y + ey, Z = z + ez;
                if (X < 0 || Y < 0 || Z < 0 || X >= nx || Y >= ny || Z >= nz) continue;
                int n = X + nx * (Y + ny * Z);
                if (d[n] < floor || b[n] >= 0) continue;
                b[n] = Math.Min(b[c], d[n]); parent[n] = c; q.Enqueue(n, -d[n]);
            }
        }
    }

    // the largest clearance near p (pattern search down to 0.001 of the grid step; memoized per grid node)
    static readonly Dictionary<Vector3d, double> peaks = new Dictionary<Vector3d, double>();
    static double Peak(DMeshAABBTree3 tree, Vector3d p, double h)
    {
        if (peaks.TryGetValue(p, out double r)) return r;
        double D(Vector3d v) { tree.FindNearestTriangle(v, out double q); return Math.Sqrt(q); }
        Vector3d x = p; double best = D(x);
        for (double s = h / 2; s > 0.001 * h;) {
            bool up = false;
            for (int i = -1; i <= 1; ++i) for (int j = -1; j <= 1; ++j) for (int k = -1; k <= 1; ++k) {
                Vector3d v = x + s * new Vector3d(i, j, k); if ((v - p).Length > 2 * h) continue;
                double q = D(v); if (q > best) { best = q; x = v; up = true; }
            }
            if (!up) s /= 2;
        }
        return peaks[p] = best;
    }

    static float[] Clearance(DMeshAABBTree3 tree, Vector3d o, double h, int nx, int ny, int nz)
    {
        var d = new float[(long)nx * ny * nz];
        Parallel.For(0, nz, z => {
            for (int y = 0; y < ny; ++y)
                for (int x = 0; x < nx; ++x) {
                    tree.FindNearestTriangle(o + h * new Vector3d(x, y, z), out double q);
                    d[x + nx * (y + ny * z)] = (float)Math.Sqrt(q);
                }
        });
        return d;
    }

    // inside per grid point by the crossings of the x line through it (closed meshes; the grid origin is irrational against the mesh)
    static bool[] Inside(DMesh3 m, Vector3d o, double h, int nx, int ny, int nz)
    {
        var cross = new List<double>[ny * nz];
        foreach (int t in m.TriangleIndices()) {
            Vector3d a = Vector3d.Zero, b = a, c = a; m.GetTriVertices(t, ref a, ref b, ref c);
            int y0 = Math.Max(0, (int)Math.Ceiling((Math.Min(a.y, Math.Min(b.y, c.y)) - o.y) / h)), y1 = Math.Min(ny - 1, (int)Math.Floor((Math.Max(a.y, Math.Max(b.y, c.y)) - o.y) / h));
            int z0 = Math.Max(0, (int)Math.Ceiling((Math.Min(a.z, Math.Min(b.z, c.z)) - o.z) / h)), z1 = Math.Min(nz - 1, (int)Math.Floor((Math.Max(a.z, Math.Max(b.z, c.z)) - o.z) / h));
            double A = (b.y - a.y) * (c.z - a.z) - (b.z - a.z) * (c.y - a.y);
            if (A == 0) continue;
            for (int z = z0; z <= z1; ++z) for (int y = y0; y <= y1; ++y) {
                double Y = o.y + h * y, Z = o.z + h * z;
                double u = ((b.y - Y) * (c.z - Z) - (b.z - Z) * (c.y - Y)) / A, v = ((c.y - Y) * (a.z - Z) - (c.z - Z) * (a.y - Y)) / A, w = 1 - u - v;
                if (u < 0 || v < 0 || w < 0) continue;
                (cross[y + ny * z] ??= new List<double>()).Add(u * a.x + v * b.x + w * c.x);
            }
        }
        var r = new bool[(long)nx * ny * nz];
        for (int i = 0; i < cross.Length; ++i) {
            if (cross[i] == null) continue;
            cross[i].Sort();
            for (int k = 0; k + 1 < cross[i].Count; k += 2)
                for (int x = Math.Max(0, (int)Math.Ceiling((cross[i][k] - o.x) / h)); x < nx && o.x + h * x < cross[i][k + 1]; ++x) r[x + nx * i] = true;
        }
        return r;
    }

    static int Best(float[] d, int n, int c, int r)
    {
        int x = c % n, y = c / n % n, z = c / n / n, best = c;
        for (int Z = Math.Max(0, z - r); Z <= Math.Min(n - 1, z + r); ++Z) for (int Y = Math.Max(0, y - r); Y <= Math.Min(n - 1, y + r); ++Y)
            for (int X = Math.Max(0, x - r); X <= Math.Min(n - 1, x + r); ++X) { int k = X + n * (Y + n * Z); if (d[k] > d[best]) best = k; }
        return best;
    }

    public static void Run(Dictionary<string, object> row, string key, DMeshAABBTree3 tree, List<DMesh3> wraps, double alpha, double offset)
    {
        var box = AxisAlignedBox3d.Empty; foreach (var w in wraps) box.Contain(w.CachedBounds);
        double h = alpha / 5; Vector3d o; int nx, ny, nz;
        for (;;) {
            o = box.Min - (2 * alpha + 0.3183 * h) * Vector3d.One; Vector3d e = box.Max + 2 * alpha * Vector3d.One - o;
            nx = (int)(e.x / h) + 2; ny = (int)(e.y / h) + 2; nz = (int)(e.z / h) + 2;
            if ((double)nx * ny * nz <= 40e6) break;
            h *= 1.1;
        }
        row[key + "h"] = Math.Round(h / alpha, 3); row[key + "nodes"] = (long)nx * ny * nz; row[key + "band_top"] = Math.Round(1 + offset / alpha, 4);
        float[] d = Clearance(tree, o, h, nx, ny, nz);
        var ins = wraps.Select(w => Inside(w, o, h, nx, ny, nz)).ToList();
        row[key + "vols"] = ins.Select(a => Math.Round(a.Count(v => v) * h * h * h, 3)).ToArray();
        var b = new float[d.Length]; var parent = new int[d.Length];
        Widest(d, nx, ny, nz, (float)(0.4 * alpha), new[] { 0 }, b, parent);
        int R = (int)Math.Ceiling(alpha / h);
        var ball = new List<(int, int, int)>();
        for (int i = -R; i <= R; ++i) for (int j = -R; j <= R; ++j) for (int k = -R; k <= R; ++k) if ((i * i + j * j + k * k) * h * h <= alpha * alpha) ball.Add((i, j, k));
        var groups = new Dictionary<int, (long n, int node, long core)>(); long openCore = 0, thin = 0, unreached = 0, changed = 0;
        for (int c = 0; c < d.Length; ++c) {
            bool f = ins[0][c], diff = false; foreach (var a in ins) diff |= a[c] != f;
            if (!diff) continue;
            changed++;
            int x = c % nx, y = c / nx % ny, z = c / nx / ny, best = -1; bool fits = false;
            foreach (var (i, j, k) in ball) {
                int X = x + i, Y = y + j, Z = z + k; if (X < 0 || Y < 0 || Z < 0 || X >= nx || Y >= ny || Z >= nz) continue;
                int n = X + nx * (Y + ny * Z);
                if (d[n] < alpha - 0.5 * h) continue;
                fits = true;
                if (b[n] > 0 && (best < 0 || b[n] > b[best])) best = n;
            }
            if (!fits) { thin++; continue; }
            if (best < 0) { unreached++; continue; }
            int g = best; while (d[g] > b[best]) g = parent[g];
            if (g == best) {      // the ball position itself is the narrowest place: the grid can miss its peak, so climb to it
                double pk = Peak(tree, o + h * new Vector3d(best % nx, best / nx % ny, best / nx / ny), h);
                if (pk < alpha) { thin++; continue; }
            }
            groups.TryGetValue(g, out var old); groups[g] = (old.n + 1, old.n == 0 ? best : old.node, old.core + (d[c] >= alpha ? 1 : 0));
            if (d[c] >= alpha + offset && b[c] >= alpha + offset) openCore++;   // (the proof says: never)
        }
        double cell = h * h * h;
        row[key + "changed"] = Math.Round(changed * cell, 3); row[key + "thin"] = Math.Round(thin * cell, 3); row[key + "unreached"] = Math.Round(unreached * cell, 3);
        var cache = new Dictionary<int, (double v, HashSet<int> nodes)>(); var clock = System.Diagnostics.Stopwatch.StartNew();
        double open = 0; var list = new List<object>();
        foreach (var kv in groups.OrderByDescending(p => p.Value.n)) {
            // fringe of space that is open anyway: the coarse grid already proves it
            if (b[kv.Value.node] >= alpha + offset) { open += kv.Value.n * cell; continue; }
            if ((list.Count >= 120 || clock.ElapsedMilliseconds > 200000)) { row[key + "rest"] = Math.Round((double)(row.TryGetValue(key + "rest", out object r0) ? r0 : 0.0) + kv.Value.n * cell, 3); continue; }
            var chain = new List<int>(); for (int c = kv.Value.node; c >= 0; c = parent[c]) chain.Add(c);
            double val = double.MaxValue; var done = new bool[chain.Count];
            for (int it = 0; it < 12; ++it) {
                int m = -1; for (int i = 0; i < chain.Count; ++i) if (!done[i] && (m < 0 || d[chain[i]] < d[chain[m]])) m = i;
                if (m < 0 || d[chain[m]] >= val) break;
                if (cache.TryGetValue(chain[m], out var hit)) { val = Math.Min(val, hit.v); for (int i = 0; i < chain.Count; ++i) if (hit.nodes.Contains(chain[i])) done[i] = true; done[m] = true; continue; }
                Vector3d P(int c) => o + h * new Vector3d(c % nx, c / nx % ny, c / nx / ny);
                Vector3d ctr = P(chain[m]); double half = 0.5 * alpha, hf = alpha / 50; int nf = 2 * (int)(half / hf) + 1; Vector3d of = ctr - hf * (nf / 2) * Vector3d.One;
                bool In(int c) { Vector3d v = P(c) - ctr; return Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z))) <= half - hf; }
                int s = m, t = m; while (s + 1 < chain.Count && In(chain[s + 1])) s++; while (t > 0 && In(chain[t - 1])) t--;
                for (int i = t; i <= s; ++i) done[i] = true;
                float[] df = Clearance(tree, of, hf, nf, nf, nf); var bf = new float[df.Length]; var pf = new int[df.Length];
                int F(int c) { Vector3d v = (P(c) - of) / hf; return (int)Math.Round(v.x) + nf * ((int)Math.Round(v.y) + nf * (int)Math.Round(v.z)); }
                // from the best fine node within one step of each end (an end can lie beside the ridge)
                int S = Best(df, nf, F(chain[s]), (int)Math.Ceiling(h / hf)), T = Best(df, nf, F(chain[t]), (int)Math.Ceiling(h / hf));
                Widest(df, nf, nf, nf, 0f, new[] { S }, bf, pf, T);
                double got = Math.Max(bf[T], d[chain[m]]); val = Math.Min(val, got);
                cache[chain[m]] = (got, new HashSet<int>(chain.GetRange(t, s - t + 1)));
            }
            list.Add(new[] { Math.Round(kv.Value.n * cell, 3), Math.Round(b[kv.Value.node] / alpha, 3), Math.Round(val / alpha, 3), Math.Round(kv.Value.core * cell, 3) });
        }
        row[key + "refined"] = cache.Count; row[key + "s"] = clock.ElapsedMilliseconds / 1000; row[key + "open_core"] = Math.Round(openCore * cell, 3); row[key + "open"] = Math.Round(open, 3); row[key + "groups"] = list;   // (volume, coarse and refined width of the way in, in alphas)
    }

    // a room with walls of 3 and a square hole of half width w (alpha 10): the known answer is w
    public static void SelfTest(Dictionary<string, object> row)
    {
        DMesh3 B(Vector3d lo, Vector3d hi) { var g = new TrivialBox3Generator { Box = new Box3d((lo + hi) / 2, (hi - lo) / 2) }; g.Generate(); return g.MakeDMesh(); }
        foreach (double w in new[] { 9.0, 9.8, 10.5, 12.0 }) {
            var outer = B(new Vector3d(-33, -33, -33), new Vector3d(33, 33, 33)); var inner = B(new Vector3d(-30, -30, -30), new Vector3d(30, 30, 30));
            var hole = B(new Vector3d(-w + 1.234, -w - 2.345, 20), new Vector3d(w + 1.234, w - 2.345, 40));
            var b1 = new ExactMeshBoolean(outer, inner, ExactMeshBoolean.Operations.Difference); b1.Compute();
            var b2 = new ExactMeshBoolean(b1.Result, hole, ExactMeshBoolean.Operations.Difference); b2.Compute();
            Run(row, "self" + w + "_", new DMeshAABBTree3(b2.Result, true), new List<DMesh3> { outer, b2.Result }, 10, 1);
        }
    }
}
