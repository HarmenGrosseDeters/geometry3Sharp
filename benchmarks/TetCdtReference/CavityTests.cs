using System;
using System.Collections.Generic;
using System.Linq;

namespace TetCdtReference
{
    /// <summary>Milestone 3 checks (pre-registration: issue 2736, "Step 1, milestone 3").</summary>
    static class CavityTests
    {
        static int fails;
        static void Check(bool ok, string what) { Console.WriteLine((ok ? "PASS " : "FAIL ") + what); if (!ok) fails++; }

        public static int Run()
        {
            fails = 0;
            Known(); Controls(); Registered(); Prism(); Mutants();
            Console.WriteLine(fails == 0 ? "CAVITY SELFTEST OK" : "CAVITY SELFTEST FAILED " + fails);
            return fails;
        }

        static (Cavity.Result, RecoveryResult, List<string>) Go(List<Pt> p, List<(int, int)> s, List<(int, int, int)> t)
        {
            var seg = Recovery.Run(p, s);
            var cr = Cavity.Run(seg.Points, t, s);
            return (cr, seg, Cavity.Verify(seg.Points, t, seg.Chains, cr));
        }

        static void Known()
        {
            foreach (var (name, (p, s, t)) in new[] { ("pierced corner", FacetTests.PiercedCorner()), ("pierced acute triangle", FacetTests.PiercedAcute()), ("pierced right triangle", FacetTests.PiercedRight()) })
            {
                var (cr, seg, bad) = Go(p, s, t);
                var m2 = Facets.Run(p, s, t);
                Check(cr.Failed.Count == 0 && cr.Recovered == 1 && bad.Count == 0 && seg.Steiner == 0 && m2.Steiner >= 1,
                      "known gain, " + name + ": recovered by the cavity route with 0 Steiner points, checks hold (milestone 2 needs " + m2.Steiner + ")");
            }
            // one facet pierced by two and by three free edges
            var (pc, sc, tc) = FacetTests.PiercedCorner();
            var extra = new[] { Pt.Int(5, 1, 2), Pt.Int(5, 1, -2), Pt.Int(1, 5, 3), Pt.Int(1, 5, -3) };
            for (int k = 1; k <= 2; k++)
            {
                var pp = new List<Pt>(pc); for (int i = 0; i < 2 * k; i++) pp.Add(extra[i]);
                var (cm, sgm, bm) = Go(pp, sc, tc);
                Check(cm.Failed.Count == 0 && bm.Count == 0 && cm.Recovered == 1, "one facet pierced by " + (k + 1) + " free edges: recovered by the cavity route, checks hold (" + sgm.Steiner + " Steiner points)");
            }
            var (p5, s5, t5) = FacetTests.Five();
            var (c5, seg5, bad5) = Go(p5, s5, t5);
            Check(c5.Failed.Count == 0 && bad5.Count == 0, "five cospherical points: checks hold (" + c5.Recovered + " recovered, " + c5.Present + " present)");
        }

        static void Controls()
        {
            // unit tetrahedron: canary with a known result, the one cell (0,1,2,3) and nothing recovered
            var tp = new List<Pt> { Pt.Int(0, 0, 0), Pt.Int(1, 0, 0), Pt.Int(0, 1, 0), Pt.Int(0, 0, 1) };
            var tt = new List<(int, int, int)> { (0, 1, 2), (0, 1, 3), (0, 2, 3), (1, 2, 3) };
            var ts = new List<(int, int)> { (0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3) };
            var (ct, _, bt) = Go(tp, ts, tt);
            Check(ct.Failed.Count == 0 && ct.Recovered == 0 && ct.Present == 4 && bt.Count == 0 && ct.Cells.Any(c => c.OrderBy(x => x).SequenceEqual(new[] { 4, 5, 6, 7 })), "canary, unit tetrahedron: all 4 faces present, the cell (0,1,2,3) exists, checks hold");
            // cube, 64 diagonal patterns: nothing missing, nothing recovered
            var cube = Enumerable.Range(0, 8).Select(i => Pt.Int(i & 1, (i >> 1) & 1, (i >> 2) & 1)).ToList();
            int bad = 0, rec = 0;
            for (int pat = 0; pat < 64; pat++)
            {
                var tris = new List<(int, int, int)>(); int bit = 0;
                for (int axis = 0; axis < 3; axis++)
                    for (int side = 0; side < 2; side++)
                    {
                        int o1 = (axis + 1) % 3, o2 = (axis + 2) % 3;
                        Func<int, int, int> corner = (u, v) => (side << axis) | (u << o1) | (v << o2);
                        int c00 = corner(0, 0), c10 = corner(1, 0), c11 = corner(1, 1), c01 = corner(0, 1);
                        if (((pat >> bit++) & 1) == 0) { tris.Add((c00, c10, c11)); tris.Add((c00, c11, c01)); } else { tris.Add((c00, c10, c01)); tris.Add((c10, c11, c01)); }
                    }
                var set = new SortedSet<(int, int)>(); foreach (var (a, b, c) in tris) foreach (var (x, y) in new[] { (a, b), (b, c), (c, a) }) set.Add(x < y ? (x, y) : (y, x));
                var (cr, seg, bd) = Go(cube, set.ToList(), tris);
                if (cr.Failed.Count > 0 || bd.Count > 0) bad++; rec += cr.Recovered;
            }
            Check(bad == 0, "cube with each of the 64 diagonal patterns: facets recovered or present, checks hold (" + bad + " failures, " + rec + " facets needed the cavity)");
        }

        static void Registered()
        {
            var rnd = new Random(2026); int ok = 0, present = 0, recovered = 0, failed = 0, verify = 0; var sw = System.Diagnostics.Stopwatch.StartNew();
            var capped13 = new HashSet<int> { 7, 12, 16, 24, 26, 34, 44, 61, 100, 120, 145, 176, 180 }; int capOk = 0;
            for (int c = 0; c < 200; c++)
            {
                var (p, s, t) = FacetTests.RandomPlc(rnd);
                var (cr, seg, bad) = Go(p, s, t);
                if (cr.Failed.Count > 0) failed++; else if (bad.Count > 0) verify++; else { ok++; if (cr.Recovered > 0) recovered++; else present++; if (capped13.Contains(c)) capOk++; }
            }
            Check(ok == 200 && failed == 0 && verify == 0, "200 seeded random PLCs (registered generator): all recovered with the facets of segment recovery's points only, checks hold (" + present + " facets already present, " + recovered + " needed the cavity route, " + failed + " need a Steiner point, " + verify + " verify failures, " + sw.ElapsedMilliseconds + " ms)");
            Check(capOk == 13 && recovered == 49, "the 13 cases at which milestone 2 hit its cap all recover (" + capOk + " of 13); the cavity route works on exactly the " + recovered + " cases where the facet stage of milestone 2 acted (pinned 49)");
        }

        static void Prism()
        {
            // twisted prism of milestone 1 with a free point inside: both diagonal choices, facets as triangles
            var bot = new[] { (5000, 0), (-2500, 4330), (-2500, -4330) }; var top = new[] { (4000, 3000), (-4598, 1964), (598, -4964) };
            var pts = new List<Pt>(); foreach (var q in bot) pts.Add(Pt.Int(q.Item1, q.Item2, 0)); foreach (var q in top) pts.Add(Pt.Int(q.Item1, q.Item2, 4000)); pts.Add(Pt.Int(100, 100, 2000));
            bool all = true; string info = "";
            for (int choice = 0; choice < 2; choice++)
            {
                var tris = new List<(int, int, int)> { (0, 1, 2), (3, 4, 5) };
                for (int i = 0; i < 3; i++) { int j = (i + 1) % 3; if (choice == 0) { tris.Add((i, j, 3 + (i + 1) % 3)); tris.Add((i, 3 + (i + 1) % 3, 3 + i)); } else { tris.Add((i, j, 3 + i)); tris.Add((j, 3 + j, 3 + i)); } }
                var set = new SortedSet<(int, int)>(); foreach (var (a, b, c) in tris) foreach (var (x, y) in new[] { (a, b), (b, c), (c, a) }) set.Add(x < y ? (x, y) : (y, x));
                try { var (cr, seg, bad) = Go(pts, set.ToList(), tris); all &= cr.Failed.Count == 0 && bad.Count == 0; info += " choice " + choice + ": " + seg.Steiner + " segment Steiner, " + cr.Recovered + " recovered, " + cr.Failed.Count + " failed;"; }
                catch (Exception e) { all = false; info += " choice " + choice + ": " + e.GetType().Name + ";"; }
            }
            Check(all, "twisted prism with a free point inside, both diagonal choices: checks hold," + info);
        }

        static void Mutants()
        {
            foreach (CMutant m in Enum.GetValues(typeof(CMutant)))
            {
                if (m == CMutant.None) continue;
                Cavity.Mutation = m; bool killed = false; string why = "";
                try
                {
                    var (p, s, t) = FacetTests.PiercedCorner();
                    var (cr, seg, bad) = Go(p, s, t);
                    if (cr.Failed.Count > 0 || bad.Count > 0 || cr.Recovered != 1) { killed = true; why += " pierced-corner"; }
                    var rnd = new Random(2026); (List<Pt>, List<(int, int)>, List<(int, int, int)>) c = default; for (int i = 0; i <= 12; i++) c = FacetTests.RandomPlc(rnd);
                    var (cr2, seg2, bad2) = Go(c.Item1, c.Item2, c.Item3);
                    if (cr2.Failed.Count > 0 || bad2.Count > 0) { killed = true; why += " plc-case-12"; }
                }
                finally { Cavity.Mutation = CMutant.None; }
                Check(killed, "hand mutant " + m + " is killed by:" + why);
            }
            // negative control: a result with one cell dropped fails the volume check
            var (p0, s0, t0) = FacetTests.PiercedCorner();
            var (cr0, seg0, bad0) = Go(p0, s0, t0);
            cr0.Cells.RemoveAt(cr0.Cells.Count - 1);
            Check(Cavity.Verify(seg0.Points, t0, seg0.Chains, cr0).Count > 0, "negative control: a tetrahedralization with one cell missing is flagged by the exact volume and face checks");
        }
    }
}
