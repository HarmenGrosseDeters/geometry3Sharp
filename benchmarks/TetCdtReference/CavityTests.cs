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
            Console.WriteLine("commit " + (Environment.GetEnvironmentVariable("GITHUB_SHA") ?? "(local run, not logged)"));
            Known(); Controls(); Registered(); Orphans(); LargeFacet(); Cocircular(); Prism(); Mutants(); Controls2(); fails += Dt3Tests.Run();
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
            Check(ok == 200 && failed == 0 && verify == 0, "200 seeded random PLCs (registered generator): all recovered with the facets of segment recovery's points only, checks hold (" + present + " facets already present, " + recovered + " needed the cavity route, " + failed + " failed, " + verify + " verify failures, " + sw.ElapsedMilliseconds + " ms)");
            Check(capOk == 13 && recovered == 49, "the 13 cases at which milestone 2 hit its cap all recover (" + capOk + " of 13); the cavity route works on exactly the " + recovered + " cases where the facet stage of milestone 2 acted (pinned 49)");
        }

        // an input vertex that lies strictly inside the cavity (all its cells cross the facet) must stay a vertex
        static (List<Pt>, List<(int, int)>, List<(int, int, int)>) OrphanInput()
        {
            var p = new List<Pt> { Pt.Int(-100, -100, 0), Pt.Int(100, -100, 0), Pt.Int(0, 100, 0), Pt.Int(0, 0, 1), Pt.Int(0, 0, 50) };
            foreach (var (x, y) in new[] { (5, 0), (2, 4), (-2, 4), (-5, 0), (-2, -4), (2, -4) }) p.Add(Pt.Int(x, y, -1));
            return (p, new List<(int, int)> { (0, 1), (1, 2), (2, 0) }, new List<(int, int, int)> { (0, 1, 2) });
        }

        static void Orphans()
        {
            var (p, s, t) = OrphanInput();
            var (cr, seg, bad) = Go(p, s, t);
            var inCell = new HashSet<int>(); foreach (var cell in cr.Cells) foreach (int v in cell) inCell.Add(v);
            bool allUsed = true; for (int i = 4; i < cr.Points.Count; i++) allUsed &= inCell.Contains(i);
            Check(allUsed, "orphan input: every point is a vertex of some cell (checked without Verify)");
            Check(cr.Failed.Count == 0 && bad.Count == 0 && cr.Recovered == 1, "a free point whose cells all cross the facet stays a vertex (the input of the review: free points (0,0,1) and (0,0,50) above, a ring of six below): recovered, checks hold (" + string.Join("; ", bad) + ")");
            // a facet pierced by 2 to 5 free edges, 300 seeded cases
            var rnd = new Random(5); int ok = 0, fail = 0, rec = 0; var reasons = new Dictionary<string, int>();
            for (int c = 0; c < 300; c++)
            {
                var pp = new List<Pt> { Pt.Int(-100, -100, 0), Pt.Int(100, -100, 0), Pt.Int(0, 100, 0) };
                var used = new HashSet<(int, int)>(); int k = rnd.Next(2, 6);
                while (used.Count < k) used.Add((rnd.Next(-40, 41), rnd.Next(-40, 41)));
                foreach (var (x, y) in used) { int z = rnd.Next(1, 6); pp.Add(Pt.Int(x, y, z)); pp.Add(Pt.Int(x, y, -rnd.Next(1, 6))); }
                var ss = new List<(int, int)> { (0, 1), (1, 2), (2, 0) }; var tt = new List<(int, int, int)> { (0, 1, 2) };
                try
                {
                    var (cr2, seg2, bad2) = Go(pp, ss, tt);
                    if (cr2.Failed.Count == 0 && bad2.Count == 0) { ok++; rec += cr2.Recovered; } else { fail++; foreach (var r in cr2.FailReasons.Concat(bad2)) { reasons.TryGetValue(r, out int n); reasons[r] = n + 1; } }
                }
                catch (NotTerminated) { fail++; }
            }
            Check(fail == 0, "300 seeded facets pierced by 2 to 5 free edges: all recover and verify, no point lost (" + ok + " ok, " + rec + " needed the cavity route, " + fail + " failed" + (reasons.Count > 0 ? ": " + string.Join(", ", reasons.Select(kv => kv.Key + " x" + kv.Value)) : "") + ")");
        }

        static void Cocircular() { var (fail, cases, why) = CocircularRun(); Check(fail == 0, "cocircular in-plane rectangles and circle-lattice 8/12-gons, piercing free edges, both 2D tie-breaks (" + cases + " cases): all recover and verify (" + fail + " failed" + (why.Count > 0 ? ": " + string.Join(", ", why.Select(kv => kv.Key + " x" + kv.Value)) : "") + ")"); }

        static (int, int, Dictionary<string, int>) CocircularRun()
        {
            // review N1: in-plane points on a rectangle (cocircular), a piercing free edge, both 2D tie-breaks; a partially present facet whose 3D diagonal differs from the 2D one must still recover
            var rnd = new Random(11); int fail = 0, cases = 0; var why = new Dictionary<string, int>();
            foreach (bool nonStrict in new[] { false, true })
                for (int c = 0; c < 300; c++)
                {
                    int x0 = rnd.Next(-60, -5), x1 = rnd.Next(5, 60), y0 = rnd.Next(-40, -5), y1 = rnd.Next(5, 50);
                    var pp = new List<Pt> { Pt.Int(-200, -200, 0), Pt.Int(200, -200, 0), Pt.Int(0, 300, 0), Pt.Int(x0, y0, 0), Pt.Int(x1, y0, 0), Pt.Int(x1, y1, 0), Pt.Int(x0, y1, 0) };
                    int k = rnd.Next(1, 4); var used = new HashSet<(int, int)>();
                    while (used.Count < k) used.Add((rnd.Next(x0 + 1, x1), rnd.Next(y0 + 1, y1)));
                    foreach (var (x, y) in used) { pp.Add(Pt.Int(x, y, rnd.Next(1, 6))); pp.Add(Pt.Int(x, y, -rnd.Next(1, 6))); }
                    Cavity.TwoDNonStrict = nonStrict; cases++;
                    try
                    {
                        var (cr, seg, bad) = Go(pp, new List<(int, int)> { (0, 1), (1, 2), (2, 0) }, new List<(int, int, int)> { (0, 1, 2) });
                        if (cr.Failed.Count != 0 || bad.Count != 0) { fail++; foreach (var r in cr.FailReasons.Concat(bad)) { why.TryGetValue(r, out int n); why[r] = n + 1; } }
                    }
                    catch (NotTerminated) { fail++; }
                    finally { Cavity.TwoDNonStrict = false; }
                }
            // regular-polygon-like cases: 8 and 12 lattice points of one circle (r = 325 has 60), several seeds
            var circle = new List<(int, int)>(); const int R = 325;
            for (int x = -R; x <= R; x++) for (int y = -R; y <= R; y++) if (x * x + y * y == R * R) circle.Add((x, y));
            var rp = new Random(23);
            foreach (bool nonStrict in new[] { false, true })
                foreach (int n in new[] { 8, 12 })
                    for (int c = 0; c < 100; c++)
                    {
                        var pp = new List<Pt> { Pt.Int(-3000, -3000, 0), Pt.Int(3000, -3000, 0), Pt.Int(0, 4000, 0) };
                        var pick = circle.OrderBy(_ => rp.Next()).Take(n).ToList();
                        foreach (var (x, y) in pick) pp.Add(Pt.Int(x, y, 0));
                        int k = rp.Next(1, 4); var used = new HashSet<(int, int)>();
                        while (used.Count < k) { int x = rp.Next(-150, 151), y = rp.Next(-150, 151); if (!pick.Contains((x, y))) used.Add((x, y)); }
                        foreach (var (x, y) in used) { pp.Add(Pt.Int(x, y, rp.Next(1, 6))); pp.Add(Pt.Int(x, y, -rp.Next(1, 6))); }
                        Cavity.TwoDNonStrict = nonStrict; cases++;
                        try
                        {
                            var (cr, seg, bad) = Go(pp, new List<(int, int)> { (0, 1), (1, 2), (2, 0) }, new List<(int, int, int)> { (0, 1, 2) });
                            if (cr.Failed.Count != 0 || bad.Count != 0) { fail++; foreach (var r in cr.FailReasons.Concat(bad)) { why.TryGetValue(r, out int m2); why[r] = m2 + 1; } }
                        }
                        catch (NotTerminated) { fail++; }
                        finally { Cavity.TwoDNonStrict = false; }
                    }
            return (fail, cases, why);
        }

        static void LargeFacet()
        {
            // review N2: a large facet with an in-plane point near an edge, pierced by one free edge (the fixed super triangle of scale 1000 failed here)
            foreach (int L in new[] { 200, 2000, 20000 })
            {
                var pp = new List<Pt> { Pt.Int(0, 0, 0), Pt.Int(L, 0, 0), Pt.Int(0, L, 0), Pt.Int(L / 2, 1, 0), Pt.Int(L / 10, L / 10, 3), Pt.Int(L / 10, L / 10, -3) };
                var (cr, seg, bad) = Go(pp, new List<(int, int)> { (0, 1), (1, 2), (2, 0) }, new List<(int, int, int)> { (0, 1, 2) });
                Check(cr.Failed.Count == 0 && bad.Count == 0, "large facet, scale " + L + ": recovers, checks hold (" + string.Join("; ", cr.FailReasons.Concat(bad)) + ")");
            }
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

        // the other tie-break of the 2D triangulation must not matter: facet presence is decided by area
        static void Controls2()
        {
            int fail = 0; Cavity.TwoDNonStrict = true;
            try { var rnd = new Random(2026); for (int c = 0; c < 200; c++) { var (p, s, t) = FacetTests.RandomPlc(rnd); var (cr, seg, bad) = Go(p, s, t); if (cr.Failed.Count > 0 || bad.Count > 0) fail++; } }
            finally { Cavity.TwoDNonStrict = false; }
            Check(fail == 0, "200 registered PLCs with the other tie-break of the 2D triangulation (cocircular points inside the circle): all still recover and verify (" + fail + " failures)");
            // negative control per sub-check of Verify: the message of the sub-check must be among the failures
            var (pc, sc, tc) = FacetTests.PiercedCorner();
            var (cr0, seg0, bad0) = Go(pc, sc, tc);
            Func<Cavity.Result, string, bool> flagged = (r, msg) => Cavity.Verify(seg0.Points, tc, seg0.Chains, r).Any(m => m.Contains(msg));
            Cavity.Result Copy() { return new Cavity.Result { Points = cr0.Points.ToList(), Cells = cr0.Cells.Select(x => (int[])x.Clone()).ToList() }; }
            var flip = Copy(); { var x = flip.Cells[flip.Cells.Count - 1]; (x[0], x[1]) = (x[1], x[0]); }
            Check(flagged(flip, "not positive"), "negative control, positivity: a cell with two vertices swapped is flagged");
            var delaunay = new Cavity.Result { Points = cr0.Points.ToList(), Cells = new Dt3(seg0.Points).Cells.Select(x => (int[])x.Clone()).ToList() };
            Check(flagged(delaunay, "not covered"), "negative control, coverage: the original Delaunay tetrahedralization of the pierced corner is flagged (the facet is not covered)");
            var orphan = Copy(); orphan.Points.Add(Pt.Int(1, 1, 1));
            Check(flagged(orphan, "not a vertex"), "negative control, vertices: a point that is in no cell is flagged");
            var dup = Copy(); dup.Cells.Add((int[])dup.Cells[0].Clone());
            Check(flagged(dup, "a face is in"), "negative control, faces: a duplicated cell is flagged (a face in more than two cells)");
            var drop = Copy(); drop.Cells.RemoveAt(drop.Cells.Count - 1);
            Check(flagged(drop, "volumes"), "negative control, volume: a result with one cell missing is flagged");
            var chains = seg0.Chains.Select(ch => ch.ToList()).ToList(); chains[0] = new List<int> { 0, 2 };   // claims the sub-segment (0,2), which is a diagonal of the facet, not an edge
            Check(Cavity.Verify(seg0.Points, tc, chains, cr0).Any(m => m.Contains("sub-segment")) || Cavity.Verify(seg0.Points, tc, new List<List<int>> { new List<int> { 0, 7 }, chains[1], chains[2] }, cr0).Any(m => m.Contains("sub-segment")), "negative control, sub-segments: a chain that claims a non-edge is flagged");
            // registered canary: the unit cube, the volume inside the hull of the points is exactly the cube's (6 times 1)
            var cube = Enumerable.Range(0, 8).Select(i => Pt.Int(i & 1, (i >> 1) & 1, (i >> 2) & 1)).ToList();
            var ct = new List<(int, int, int)> { (0, 1, 3), (0, 3, 2), (4, 5, 7), (4, 7, 6), (0, 1, 5), (0, 5, 4), (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 3, 7), (1, 7, 5) };
            var cs = new SortedSet<(int, int)>(); foreach (var (a, b, c) in ct) foreach (var (x, y) in new[] { (a, b), (b, c), (c, a) }) cs.Add(x < y ? (x, y) : (y, x));
            var (ccr, cseg, cbad) = Go(cube, cs.ToList(), ct);
            var vol = Cavity.InteriorVolume6(ccr);
            Check(cbad.Count == 0 && vol.Item1 == 6 * vol.Item2, "canary: the unit cube with its 12 triangles: checks hold and the volume inside the hull is exactly 1 (6 V = " + vol.Item1 + "/" + vol.Item2 + ")");
            // the reduced fraction sums: the cube corners plus edge and face midpoints (weights 2 and 4, so the cell volumes have different denominators); the sum must come out reduced as exactly 6/1 (kills a missing gcd step, which only costs time and has no other visible effect)
            var mp = cube.ToList(); mp.Add(Pt.Midpoint(cube[0], cube[1])); mp.Add(Pt.Midpoint(cube[0], cube[2])); mp.Add(Pt.Midpoint(cube[3], cube[7])); mp.Add(Pt.Midpoint(cube[0], cube[3])); mp.Add(Pt.Midpoint(cube[4], cube[7])); mp.Add(Pt.Midpoint(cube[0], cube[7]));
            var dtm = new Dt3(mp); var rm = new Cavity.Result { Points = dtm.Points.ToList(), Cells = dtm.Cells.Select(c => (int[])c.Clone()).ToList() };
            var vm = Cavity.InteriorVolume6(rm);
            Check(mp.Skip(8).All(q => q.W > 1) && vm.Item1 == 6 && vm.Item2 == 1, "reduced sums: interior volume of the cube with 6 weighted midpoints is exactly 6/1 in lowest terms (got " + vm.Item1 + "/" + vm.Item2 + ")");
            Check(Cavity.AddFracForTest((1, 6), (1, 6)) is var af && af.Item1 == 1 && af.Item2 == 3, "AddFrac reduces 1/6 + 1/6 to 1/3");
            // Triangulate2D cover sum must also be reduced: facet with odd side length 9 and weighted edge points (W = 2, 4), pierced by (2,2,+/-1) so Triangulate2D runs
            var fp = new List<Pt> { Pt.Int(0, 0, 0), Pt.Int(9, 0, 0), Pt.Int(0, 9, 0), Pt.Int(2, 2, 1), Pt.Int(2, 2, -1) };
            fp.Add(Pt.Midpoint(fp[0], fp[1])); fp.Add(Pt.Midpoint(fp[0], fp[2])); fp.Add(Pt.Midpoint(fp[1], fp[2])); fp.Add(Pt.Lerp(fp[0], fp[1], 1, 4));
            Cavity.LastTri2DTotForTest = (0, 0);
            var fcr = Cavity.Run(fp, new List<(int, int, int)> { (0, 1, 2) }, new List<(int, int)> { (0, 1), (1, 2), (2, 0) });
            var ftot = Cavity.LastTri2DTotForTest;
            Check(fp.Skip(5).All(q => q.W > 1) && fcr.Recovered == 1 && fcr.Failed.Count == 0 && ftot.Item1 == 81 && ftot.Item2 == 1,
                "reduced sums: Triangulate2D area cover sum with weighted facet points is 81/1 in lowest terms (got " + ftot.Item1 + "/" + ftot.Item2 + ")");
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
                    var (po, so, to) = OrphanInput(); var (cro, sego, bado) = Go(po, so, to);
                    if (cro.Failed.Count > 0 || bado.Count > 0) { killed = true; why += " orphan"; }
                    if (m == CMutant.NoConflictCells && CocircularRun().Item1 > 0) { killed = true; why += " cocircular"; }
                    if (m == CMutant.PresentByTriangles)
                    {
                        Cavity.TwoDNonStrict = true;
                        try { var rr = new Random(2026); for (int ci = 0; ci < 200 && !killed; ci++) { var (pq, sq, tq) = FacetTests.RandomPlc(rr); var (cq, segq, badq) = Go(pq, sq, tq); if (cq.Failed.Count > 0 || badq.Count > 0) { killed = true; why += " tie-break plc-" + ci; } } }
                        finally { Cavity.TwoDNonStrict = false; }
                    }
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
