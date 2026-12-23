using System;
using System.Collections.Generic;
using System.Linq;

namespace TetCdtReference
{
    /// <summary>Checks of the recut of flat faces (#3297) on procedural shapes: closed and consistently oriented as before, the same volume, no crossing faces
    /// (exact), needles gone, and a recut that does make two very close faces cross is seen by the exact check.</summary>
    static class FlatFlipTests
    {
        static int fails;
        static void Check(bool ok, string what) { Console.WriteLine((ok ? "PASS " : "FAIL ") + what); if (!ok) fails++; }

        // the top or bottom of a slab as an n x m grid, z from the function, diagonals all one way
        static void Grid(List<double[]> p, List<(int, int, int)> t, int n, int m, Func<int, int, double[]> at, bool up, bool diag)
        {
            int s = p.Count;
            for (int j = 0; j <= m; j++) for (int i = 0; i <= n; i++) p.Add(at(i, j));
            for (int j = 0; j < m; j++) for (int i = 0; i < n; i++)
            {
                int a = s + j * (n + 1) + i, b = a + 1, c = a + n + 1, d = c + 1;
                var two = diag ? new[] { (a, b, d), (a, d, c) } : new[] { (a, b, c), (b, d, c) };
                foreach (var (x, y, z) in two) t.Add(up ? (x, y, z) : (x, z, y));
            }
        }
        static void Walls(List<(int, int, int)> t, int n, int m, int lo, int hi)
        {
            var ring = new List<int>();
            for (int i = 0; i < n; i++) ring.Add(i);
            for (int j = 0; j < m; j++) ring.Add(j * (n + 1) + n);
            for (int i = n; i > 0; i--) ring.Add(m * (n + 1) + i);
            for (int j = m; j > 0; j--) ring.Add(j * (n + 1));
            for (int k = 0; k < ring.Count; k++) { int a = ring[k], b = ring[(k + 1) % ring.Count]; t.Add((lo + a, lo + b, hi + b)); t.Add((lo + a, hi + b, hi + a)); }
        }
        // slab with a thickness and a waviness of its two faces (both the same wave), sheared grid lines so the first diagonals are poor; f32: coordinates of an STL file
        static (List<double[]>, List<(int, int, int)>) Slab(double thick, double wave, double jitter, double tilt, bool f32, double at = 0, double size = 1, bool inward = false, bool twin = false)
        {
            var p = new List<double[]>(); var t = new List<(int, int, int)>(); int n = 6, m = 5;
            // the grid points inside, moved once; the top face moves by the same amount plus, for a twin, a hundredth of a cell (enough to change a Delaunay choice)
            var rnd = new Random(5); var jx = new double[2, (n + 1) * (m + 1)]; for (int k = 0; k < jx.GetLength(1); k++) { jx[0, k] = rnd.NextDouble() - 0.5; jx[1, k] = rnd.NextDouble() - 0.5; }
            double[] Pos(int i, int j, double z)
            {
                bool edge = i == 0 || j == 0 || i == n || j == m;
                double x = at + size * (i + (edge ? 0 : jitter * jx[0, j * (n + 1) + i] + (twin && z > 0 ? 0.01 * ((i + j) % 2 * 2 - 1) : 0))) / n, y = at + size * (j + (edge ? 0 : jitter * jx[1, j * (n + 1) + i])) / m;
                z = at + z + (edge ? 0 : wave * (((i * 7 + j * 3) % 5) / 4.0 - 0.5));
                double c = Math.Cos(tilt), s = Math.Sin(tilt); var q = new[] { c * x - s * z, y, s * x + c * z };
                return f32 ? q.Select(v => (double)(float)v).ToArray() : q;
            }
            Grid(p, t, n, m, (i, j) => Pos(i, j, 0), false, true); int hi = p.Count;
            Grid(p, t, n, m, (i, j) => Pos(i, j, thick), true, twin);
            Walls(t, n, m, 0, hi);
            if (inward) t = t.Select(q => (q.Item1, q.Item3, q.Item2)).ToList();
            return (p, t);
        }
        static bool Crosses(List<double[]> p, List<(int, int, int)> t)
        {
            try { Facets.CheckPlc(MeshRun.Scale(p, out _), MeshRun.Segments(t), t); return false; } catch (InvalidPlc) { return true; }
        }
        static bool Closed(List<(int, int, int)> t)
        {
            var e = new HashSet<(int, int)>();
            foreach (var (a, b, c) in t) if (!e.Add((a, b)) || !e.Add((b, c)) || !e.Add((c, a))) return false;
            return e.All(x => e.Contains((x.Item2, x.Item1)));
        }
        static double Needle(List<double[]> p, List<(int, int, int)> t)
        {
            double L(int a, int b) { double x = p[a][0] - p[b][0], y = p[a][1] - p[b][1], z = p[a][2] - p[b][2]; return Math.Sqrt(x * x + y * y + z * z); }
            return t.Max(q => Math.Max(L(q.Item1, q.Item2), Math.Max(L(q.Item2, q.Item3), L(q.Item3, q.Item1))) / Math.Min(L(q.Item1, q.Item2), Math.Min(L(q.Item2, q.Item3), L(q.Item3, q.Item1))));
        }
        static void Case(string name, List<double[]> p, List<(int, int, int)> t, double ratio, bool mustCross = false)
        {
            var p2 = new List<double[]>(p); var t2 = new List<(int, int, int)>(t);
            Check(Closed(t) && !Crosses(p, t), name + ": the input is closed and free of crossings");
            var f = new FlatFlips(p2, t2, 1e-6); f.FlipAll(); if (ratio > 0) f.Refine(ratio, 100000);
            double v = FlatFlips.Volume(p, t), v2 = FlatFlips.Volume(p2, t2);
            bool x = Crosses(p2, t2);
            Console.WriteLine("     flips " + f.Flips + ", splits " + f.Splits + ", largest height " + f.MaxHeight.ToString("E1") + ", volume change " + (v2 / v - 1).ToString("E1") + ", crosses " + x);
            Check(f.Flips > 0 && Closed(t2) && f.MaxHeight <= 1e-6, name + ": flips happen, closed, height within the tolerance");
            if (mustCross) { Check(x, name + ": the crossing is seen by the exact check"); return; }
            Check(!x && Math.Abs(v2 - v) < 6 * 1e-6 * p.Max(q => Math.Abs(q[0]) + Math.Abs(q[1])), name + ": no crossing, volume kept (up to area times tolerance)");
            if (ratio > 0) Check(Needle(p2, t2) <= ratio, name + ": no needle left");
        }

        public static int Run()
        {
            fails = 0;
            foreach (double tilt in new[] { 0, 0.65 }) foreach (bool f32 in new[] { false, true })
            {
                string s = " (tilt " + tilt + (f32 ? ", 32 bit" : "") + ")";
                var (p, t) = Slab(0.3, 0, 0.5, tilt, f32); Case("block" + s, p, t, 4);
                (p, t) = Slab(1e-3, 0, 0.5, tilt, f32); Case("slab of 1/1000" + s, p, t, 0);
                // a block with a closed hollow space inside
                (p, t) = Slab(1, 0, 0.5, tilt, f32); var (q, u) = Slab(0.4, 0, 0.5, tilt, f32, 0.3, 0.4, true);
                int off = p.Count; p.AddRange(q); t.AddRange(u.Select(w => (w.Item1 + off, w.Item2 + off, w.Item3 + off))); Case("hollow block" + s, p, t, 4);
            }
            { var (p, t) = Slab(2e-5, 1e-6, 0.5, 0, false); Case("wavy slab, thicker than the tolerance", p, t, 0); }
            { var (p, t) = Slab(1e-8, 1e-6, 0, 0, false, twin: true); Case("wavy slab, far thinner than the tolerance", p, t, 0, true); }
            Console.WriteLine(fails == 0 ? "FLIPTESTS OK" : "FLIPTESTS FAILED " + fails);
            return fails;
        }
    }
}
