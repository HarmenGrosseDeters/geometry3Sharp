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
            // IsEdge by the edge counts equals the scan of the cells
            int okEdge = 0, nEdge = 100;
            for (int c = 0; c < nEdge; c++)
            {
                int n = rnd.Next(8, 28), range = rnd.Next(2, 5); var set = new HashSet<(int, int, int)>();
                while (set.Count < n) set.Add((rnd.Next(0, range + 1), rnd.Next(0, range + 1), rnd.Next(0, range + 1)));
                var pts = set.Select(t => Pt.Int(t.Item1, t.Item2, t.Item3)).ToList();
                try
                {
                    var d = new Dt3(pts); bool all = true;
                    for (int u = 0; u < pts.Count && all; u++) for (int v = u + 1; v < pts.Count; v++)
                        { bool scan = d.Cells.Any(t => Array.IndexOf(t, u + 4) >= 0 && Array.IndexOf(t, v + 4) >= 0); if (scan != d.IsEdge(u, v)) { all = false; break; } }
                    if (all) okEdge++;
                }
                catch (InvalidOperationException) { okEdge++; }
            }
            Check(okEdge == nEdge, "IsEdge from the edge counts equals the scan of all cells for every pair (" + okEdge + " of " + nEdge + " point sets)");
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
            // a point on the plane of a far-tetrahedron face (z = c - span with c = 1 and span = 3000000 for the 4x4x4 grid) is outside the hull: Add must refuse it in the walk and in the brute mode (kills the mutant that drops the hull-face coplanar check of the walk)
            foreach (bool brute in new[] { false, true })
            {
                bool threw = false; bool was = Dt3.UseBrute; Dt3.UseBrute = brute;
                try { var dfar = new Dt3(grid); dfar.Add(Pt.Int(1, 1, 1 - 3000000)); }
                catch (InvalidOperationException e) { threw = e.Message.Contains("outside"); }
                finally { Dt3.UseBrute = was; }
                Check(threw, "a point on a far-tetrahedron face plane is refused (" + (brute ? "brute" : "walk") + " mode)");
            }
            // negative control: the differential comparison sees a cell list that differs in one cell
            var d1 = new Dt3(grid); var d2 = new Dt3(grid); string s1 = Dump(d1), s2 = Dump(d2).Replace(";" + string.Join(",", d2.Cells[d2.Cells.Count - 1]), "");
            Check(s1 != s2, "negative control: a cell list with one cell dropped differs from the original in the comparison");
            // the Gabriel cache of segment recovery: the same points and chains as the version that re-tests everything; the stale-cache mutant must differ
            string RunRec(IList<Pt> p, IList<(int, int)> sg)
            {
                try { var r = Recovery.Run(p, sg); return string.Join(";", r.Points.Select(q => q.ToString())) + "|" + string.Join(";", r.Chains.Select(c => string.Join(",", c))); }
                catch (NotTerminated) { return "capped"; } catch (InvalidPlc) { return "invalid"; }
            }
            var inputs = new List<(List<Pt>, List<(int, int)>)>();
            var rg = new Random(2026); for (int c = 0; c < 200; c++) { var (p, sg, t) = FacetTests.RandomPlc(rg); inputs.Add((p, sg)); }
            { // the surface of a 3 x 3 x 3 grid box as a mesh: vertices on the lattice, quads split into triangles, edges as segments
                var vid = new Dictionary<(int, int, int), int>(); var vl = new List<Pt>(); var es = new HashSet<(int, int)>();
                int V(int x, int y, int z) { if (!vid.TryGetValue((x, y, z), out int i)) { i = vl.Count; vid[(x, y, z)] = i; vl.Add(Pt.Int(x, y, z)); } return i; }
                void E(int a, int b) { es.Add(a < b ? (a, b) : (b, a)); }
                void Quad(int ox, int oy, int oz, int ux, int uy, int uz, int vx, int vy, int vz)
                {
                    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++)
                    {
                        int a = V(ox + ux * i + vx * j, oy + uy * i + vy * j, oz + uz * i + vz * j), b = V(ox + ux * (i + 1) + vx * j, oy + uy * (i + 1) + vy * j, oz + uz * (i + 1) + vz * j);
                        int c = V(ox + ux * (i + 1) + vx * (j + 1), oy + uy * (i + 1) + vy * (j + 1), oz + uz * (i + 1) + vz * (j + 1)), d = V(ox + ux * i + vx * (j + 1), oy + uy * i + vy * (j + 1), oz + uz * i + vz * (j + 1));
                        E(a, b); E(b, c); E(c, d); E(d, a); E(a, c);
                    }
                }
                Quad(0, 0, 0, 1, 0, 0, 0, 1, 0); Quad(0, 0, 3, 1, 0, 0, 0, 1, 0); Quad(0, 0, 0, 1, 0, 0, 0, 0, 1); Quad(0, 3, 0, 1, 0, 0, 0, 0, 1); Quad(0, 0, 0, 0, 1, 0, 0, 0, 1); Quad(3, 0, 0, 0, 1, 0, 0, 0, 1);
                inputs.Add((vl, es.OrderBy(x => x).ToList()));
            }
            int cap = Recovery.Cap; Recovery.Cap = 400; int okG = 0, killed = 0;
            try
            {
                foreach (var (p, sg) in inputs)
                {
                    Recovery.NoGabrielCache = true; string a = RunRec(p, sg); Recovery.NoGabrielCache = false; string b = RunRec(p, sg);
                    if (a == b) okG++;
                    Recovery.StaleGabrielCache = true; try { if (RunRec(p, sg) != a) killed++; } finally { Recovery.StaleGabrielCache = false; }
                }
            }
            finally { Recovery.Cap = cap; Recovery.NoGabrielCache = false; Recovery.StaleGabrielCache = false; }
            Check(okG == inputs.Count, "segment recovery with the Gabriel cache gives the same points and chains as the version that re-tests every pass (" + okG + " of " + inputs.Count + ": 200 registered PLCs and a 3 x 3 x 3 grid box)");
            Check(killed > 0, "negative control: the stale-cache mutant (a cached Gabriel result is never re-tested against new points) changes the result on " + killed + " inputs");
            Console.WriteLine(fails == 0 ? "DT3 DIFFERENTIAL TESTS OK" : "DT3 DIFFERENTIAL TESTS FAILED " + fails);
            return fails;
        }
    }
}
