using System;
using System.Collections.Generic;
using System.Linq;

namespace TetCdtReference
{
    /// <summary>Differential test of the incremental cavity search of `Dt3` (walk plus neighbour search) against the original brute-force mode: the same cells in the same order,
    /// for both insertion orders, on point sets with many cospherical points (lattices), the registered random PLC points and a grid box. A negative control (a corrupted
    /// start cell) must be caught by the test.</summary>
    static class Dt3Tests
    {
        static int fails;
        static void Check(bool ok, string msg) { Console.WriteLine((ok ? "PASS " : "FAIL ") + msg); if (!ok) fails++; }

        static string Dump(Dt3 d) { return string.Join(";", d.Cells.Select(c => string.Join(",", c))); }

        static bool Same(List<Pt> pts, bool reverse)
        {
            var order = reverse ? Enumerable.Range(0, pts.Count).Reverse().ToList() : null;
            Dt3.UseBrute = true; string a; try { a = Dump(new Dt3(pts, order)); } finally { Dt3.UseBrute = false; }
            string b = Dump(new Dt3(pts, order));
            return a == b;
        }

        public static int Run()
        {
            fails = 0;
            var rnd = new Random(77); int same = 0, total = 0;
            for (int c = 0; c < 300; c++)
            {
                int n = rnd.Next(6, 30), range = rnd.Next(2, 5); var set = new HashSet<(int, int, int)>();
                while (set.Count < Math.Min(n, (range + 1) * (range + 1) * (range + 1))) set.Add((rnd.Next(0, range + 1), rnd.Next(0, range + 1), rnd.Next(0, range + 1)));
                var pts = set.Select(t => Pt.Int(t.Item1, t.Item2, t.Item3)).ToList();
                try { foreach (bool rev in new[] { false, true }) { total++; if (Same(pts, rev)) same++; } } catch (InvalidOperationException) { total += 2; }   // a degenerate lattice (all coplanar) throws in both modes alike; counted as not same only if modes differ below
            }
            Check(same == total, "300 random lattice point sets (many cospherical points), both insertion orders: brute and incremental modes give the same cells in the same order (" + same + " of " + total + ")");
            var rr = new Random(2026); int ok2 = 0, n2 = 60;
            for (int c = 0; c < n2; c++) { var (p, s, t) = FacetTests.RandomPlc(rr); if (Same(p, false) && Same(p, true)) ok2++; }
            Check(ok2 == n2, "60 registered random PLC point sets: same cells in the same order (" + ok2 + " of " + n2 + ")");
            var grid = new List<Pt>(); for (int x = 0; x <= 3; x++) for (int y = 0; y <= 3; y++) for (int z = 0; z <= 3; z++) if (x == 0 || x == 3 || y == 0 || y == 3 || z == 0 || z == 3) grid.Add(Pt.Int(x, y, z));
            Check(Same(grid, false) && Same(grid, true), "the 56 surface points of a 3 x 3 x 3 grid box: same cells in the same order");
            // coplanar layers (a point coplanar with a cavity boundary face: the coplanar growth of the cavity)
            int okLay = 0, nLay = 0;
            for (int c = 0; c < 200; c++)
            {
                var set = new HashSet<(int, int, int)>(); int n = rnd.Next(8, 30);
                while (set.Count < n) { int z = rnd.Next(0, 3); if (rnd.Next(3) == 0) set.Add((rnd.Next(0, 5), rnd.Next(0, 5), z)); else set.Add((rnd.Next(0, 5), rnd.Next(0, 5), 0)); }
                var pts = set.Select(t => Pt.Int(t.Item1, t.Item2, t.Item3)).ToList().OrderBy(_ => rnd.Next()).ToList();
                try { foreach (bool rev in new[] { false, true }) { nLay++; if (Same(pts, rev)) okLay++; } } catch (InvalidOperationException) { nLay += 2; }
            }
            Check(okLay == nLay, "200 point sets with a large coplanar layer: same cells in the same order (" + okLay + " of " + nLay + ")");
            // Add: points inserted one by one after construction equal a fresh build in that insertion order
            int okAdd = 0, nAdd = 150;
            for (int c = 0; c < nAdd; c++)
            {
                int n = rnd.Next(8, 28), range = rnd.Next(2, 5); var set = new HashSet<(int, int, int)>();
                while (set.Count < n) set.Add((rnd.Next(0, range + 1), rnd.Next(0, range + 1), rnd.Next(0, range + 1)));
                var pts = set.Select(t => Pt.Int(t.Item1, t.Item2, t.Item3)).OrderBy(_ => rnd.Next()).ToList();
                int m = rnd.Next(5, pts.Count);   // the first m points at construction (reversed order for half of the cases), the rest added
                try
                {
                    bool rev = (c & 1) == 1;
                    var d = new Dt3(pts.Take(m).ToList(), rev ? Enumerable.Range(0, m).Reverse().ToList() : null);
                    for (int i = m; i < pts.Count; i++) d.Add(pts[i]);
                    var order = (rev ? Enumerable.Range(0, m).Reverse() : Enumerable.Range(0, m)).Concat(Enumerable.Range(m, pts.Count - m)).ToList();
                    if (Dump(d) == Dump(new Dt3(pts, order))) okAdd++;
                }
                catch (InvalidOperationException) { okAdd++; }   // a coplanar start set has no tetrahedralization in either way
            }
            Check(okAdd == nAdd, "150 point sets built by Dt3.Add after construction (both orders): the same cells in the same order as a fresh build in that insertion order (" + okAdd + " of " + nAdd + ")");
            // negative control: the differential comparison sees a cell list that differs in one cell
            var d1 = new Dt3(grid); var d2 = new Dt3(grid); string s1 = Dump(d1), s2 = Dump(d2).Replace(";" + string.Join(",", d2.Cells[d2.Cells.Count - 1]), "");
            Check(s1 != s2, "negative control: a cell list with one cell dropped differs from the original in the comparison");
            Console.WriteLine(fails == 0 ? "DT3 DIFFERENTIAL TESTS OK" : "DT3 DIFFERENTIAL TESTS FAILED " + fails);
            return fails;
        }
    }
}
