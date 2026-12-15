using System;
using System.Collections.Generic;
using System.Linq;

namespace TetCdtReference
{
    /// <summary>Milestone 1 of step 1 (pre-registration: issue 2736, comment "Step 1, milestone 1"): property checks, known-result cases and hand mutants.</summary>
    static class SelfTest
    {
        static int fails;
        static void Check(bool ok, string what) { Console.WriteLine((ok ? "PASS " : "FAIL ") + what); if (!ok) fails++; }

        public static int Run()
        {
            Predicates();
            Conflicts();
            RandomCases();
            Cube();
            Schoenhardt();
            Mutants();
            Console.WriteLine(fails == 0 ? "SELFTEST OK" : "SELFTEST FAILED " + fails);
            return fails == 0 ? 0 : 1;
        }

        static void Conflicts()
        {
            var p = new List<Pt> { Pt.Int(0, 0, 0), Pt.Int(5, 0, 0), Pt.Int(2, 3, 0), Pt.Int(3, -2, 0), Pt.Int(2, 0, 0), Pt.Int(2, 0, 4), Pt.Int(9, 0, 0), Pt.Int(7, 0, 0), Pt.Int(0, 5, 0), Pt.Int(5, 5, 0), Pt.Int(5, 5, 3) };
            bool C(int a, int b, int c, int d) { return Recovery.SegmentsConflict(p, (a, b), (c, d)); }
            Check(!C(0, 1, 0, 2) && !C(0, 1, 1, 2), "segments sharing one endpoint do not conflict");
            Check(C(0, 1, 2, 3) && C(0, 1, 3, 2), "crossing at parameters 2.6/5 and 3/5, neither a power of two: conflict, whichever way round the second segment is given");
            Check(C(0, 1, 4, 5), "T-touch: a segment ending in the interior of another conflicts");
            Check(!C(0, 1, 7, 6) && C(0, 6, 7, 1), "collinear on the x axis: [0,5] and [7,9] do not conflict, [0,9] and [5,7] do (overlap)");
            Check(!C(0, 1, 1, 6), "collinear segments [0,5] and [5,9] touching only at their shared vertex do not conflict");
            Check(!C(0, 1, 8, 9) && !C(0, 1, 9, 10), "a parallel separated segment and a skew one do not conflict");
            bool thrown = false; try { Recovery.Run(p, new List<(int, int)> { (0, 1), (2, 3) }); } catch (InvalidPlc) { thrown = true; }
            Check(thrown, "Run throws InvalidPlc for crossing segments, before any splitting");
        }

        static void Predicates()
        {
            var o = Pt.Int(0, 0, 0); var x = Pt.Int(1, 0, 0); var y = Pt.Int(0, 1, 0); var z = Pt.Int(0, 0, 1);
            Check(Pt.Orient(o, x, y, z) > 0 && Pt.Orient(o, y, x, z) < 0 && Pt.Orient(o, x, y, Pt.Int(3, 4, 0)) == 0, "Orient: unit tetrahedron positive, swapped negative, coplanar zero");
            Check(Pt.InSphere(o, x, y, z, new Pt(1, 1, 1, 2)) > 0 && Pt.InSphere(o, x, y, z, Pt.Int(2, 2, 2)) < 0 && Pt.InSphere(o, x, y, z, Pt.Int(1, 1, 1)) == 0, "InSphere: centre inside, (2,2,2) outside, (1,1,1) on the sphere");
            Check(Pt.InSphere(o, y, x, z, new Pt(1, 1, 1, 2)) < 0, "InSphere flips with the orientation of the first four points");
            Check(Pt.Midpoint(Pt.Int(0, 0, 0), Pt.Int(1, 0, 0)).Equals(new Pt(2, 0, 0, 4)), "points are kept in reduced form");
            var big = new Pt(System.Numerics.BigInteger.Pow(10, 30) + 1, 0, 0, 3);
            var neg = new Pt(-1, -1, -1, -2);
            Check(neg.Equals(new Pt(1, 1, 1, 2)) && neg.W.Sign > 0 && Pt.InSphere(o, x, y, z, neg) > 0, "a point given with a negative w is normalised (-1/-2 = 1/2: centre of the unit tetrahedron's sphere, inside)");
            Check(Pt.InSphere(o, x, y, z, big) < 0 && Pt.Orient(o, x, y, big) == 0, "BigInteger coordinates (no overflow)");
        }

        public static (List<Pt>, List<(int, int)>) RandomCasePublic(Random rnd) { return RandomCase(rnd); }
        static (List<Pt>, List<(int, int)>) RandomCase(Random rnd)
        {
            int n = rnd.Next(6, 11);
            var set = new HashSet<(int, int, int)>();
            while (set.Count < n) set.Add((rnd.Next(0, 5), rnd.Next(0, 5), rnd.Next(0, 5)));
            var pts = set.Select(t => Pt.Int(t.Item1, t.Item2, t.Item3)).ToList();
            int m = rnd.Next(3, 6);
            var segs = new List<(int, int)>();
            while (segs.Count < m)
            {
                int u = rnd.Next(n), v = rnd.Next(n);
                if (u == v || segs.Contains((u, v)) || segs.Contains((v, u))) continue;
                segs.Add((u, v));
            }
            return (pts, segs);
        }

        // returns (cases run, cases skipped as invalid PLC, failures); cases that hit the cap are counted in `capped` and must contain an acute pair
        static int cappedLast;
        static (int ran, int skipped, List<string> bad) Many(int count, int seed)
        {
            var rnd = new Random(seed); int ran = 0, skipped = 0; var bad = new List<string>(); cappedLast = 0;
            for (int c = 0; c < count; c++)
            {
                var (pts, segs) = RandomCase(rnd);
                var sw = System.Diagnostics.Stopwatch.StartNew();
                try
                {
                    var r = Recovery.Run(pts, segs);
                    ran++;
                    foreach (var b in Recovery.Verify(pts, segs, r)) bad.Add("case " + c + ": " + b);
                }
                catch (InvalidPlc) { skipped++; }
                catch (NotTerminated) { cappedLast++; bad.Add("case " + c + ": cap reached (acute pair: " + Recovery.HasAcutePair(pts, segs) + ")"); }
                finally { if (sw.ElapsedMilliseconds > 3000) Console.WriteLine("SLOW case " + c + ": " + sw.ElapsedMilliseconds + " ms, acute " + Recovery.HasAcutePair(pts, segs) + ", mutant " + Recovery.Mutation); }
            }
            return (ran, skipped, bad);
        }

        static void RandomCases()
        {
            var (ran, skipped, bad) = Many(200, 2026);
            Check(bad.Count == 0 && ran >= 100, "200 seeded random point sets with random segments: " + ran + " terminated and verified, " + skipped + " skipped (invalid PLC), " + cappedLast + " hit the cap, failures " + bad.Count + (bad.Count > 0 ? ": " + bad[0] : ""));
            // acute pairs: the registered rule needs them to terminate (shell splitting): 8.1 and 4.9 degree pairs of unequal length at an input vertex
            foreach (var tip in new[] { Pt.Int(70, 10, 0), Pt.Int(35, 3, 0) })
            {
                // unequal lengths 100 and about 70 (or 35) at 8.1 (or 4.9) degrees: midpoint splitting goes on forever here (the NoShell mutant must hit the cap)
                var tp = new List<Pt> { Pt.Int(0, 0, 0), Pt.Int(100, 0, 0), tip, Pt.Int(0, 0, 50), Pt.Int(40, 40, 40) };
                var ts = new List<(int, int)> { (0, 1), (0, 2) };
                bool done = true; List<string> bd = null; int st = -1;
                Recovery.GabrielOnly = true;
                try { var rr = Recovery.Run(tp, ts); bd = Recovery.Verify(tp, ts, rr); st = rr.Steiner; } catch (NotTerminated) { done = false; } finally { Recovery.GabrielOnly = false; }
                Check(Recovery.HasAcutePair(tp, ts) && done && bd.Count == 0, "two segments of unequal length at an acute input angle (tip " + tip + "): terminate, checks hold (" + (done ? st + " Steiner points" : "cap reached") + ")");
            }
            // collinear grid: a line of points with a segment across it, plus off-line points
            var pts = new List<Pt>(); for (int i = 0; i < 6; i++) pts.Add(Pt.Int(i, 0, 0));
            pts.Add(Pt.Int(2, 3, 1)); pts.Add(Pt.Int(3, 1, 4)); pts.Add(Pt.Int(1, 2, 3));
            var segs = new List<(int, int)> { (0, 5), (6, 7), (7, 8) };   // (0,5) passes through the input points 1 to 4 (no other segment ends on it: that would be a T-touch, a conflict by the definition used here)
            var res = Recovery.Run(pts, segs);
            var badg = Recovery.Verify(pts, segs, res);
            Check(badg.Count == 0 && res.Chains[0].Count >= 6, "collinear grid: the segment through 4 input points is cut at all of them, checks hold (chain " + res.Chains[0].Count + ", " + string.Join("; ", badg) + ")");
        }

        static List<Pt> CubePts() { return Enumerable.Range(0, 8).Select(i => Pt.Int(i & 1, (i >> 1) & 1, (i >> 2) & 1)).ToList(); }

        static void Cube()
        {
            var pts = CubePts();
            var edges = new List<(int, int)>();
            for (int a = 0; a < 8; a++) for (int b = a + 1; b < 8; b++) { int d = a ^ b; if (d == 1 || d == 2 || d == 4) edges.Add((a, b)); }
            var r = Recovery.Run(pts, edges);
            Check(edges.Count == 12 && r.Steiner == 0 && Recovery.Verify(pts, edges, r).Count == 0, "cube, its 12 edges as constraints: 0 Steiner points (got " + r.Steiner + "), checks hold");
            // all 64 face-diagonal patterns: edges plus one chosen diagonal per face
            int bad = 0, steiner = 0, ran = 0;
            for (int pat = 0; pat < 64; pat++)
            {
                var segs = new List<(int, int)>(edges);
                int bit = 0;
                for (int axis = 0; axis < 3; axis++)
                    for (int side = 0; side < 2; side++)
                    {
                        // the face with coordinate `axis` = side; its two diagonals join corners that differ in the other two coordinates
                        var corner = Enumerable.Range(0, 8).Where(i => ((i >> axis) & 1) == side).ToList();
                        var d0 = corner.Where(i => System.Numerics.BitOperations.PopCount((uint)(i ^ corner[0])) == 2).ToList();   // corner[0] and its opposite
                        int a = corner[0], b = d0[0];
                        int c = corner.First(i => i != a && i != b && PopOpp(i, a) == 1), d = corner.First(i => i != a && i != b && i != c);
                        segs.Add(((pat >> bit++) & 1) == 0 ? (a, b) : (c, d));
                    }
                try
                {
                    var rr = Recovery.Run(pts, segs);
                    ran++; steiner += rr.Steiner;
                    if (Recovery.Verify(pts, segs, rr).Count != 0) bad++;
                }
                catch (InvalidPlc) { /* two diagonals of different faces never cross, so this should not happen */ bad++; }
            }
            Check(bad == 0 && ran == 64, "cube with every one of the 64 face-diagonal patterns: all 64 recovered, checks hold (" + bad + " failures, " + steiner + " Steiner points in total)");
        }
        static int PopOpp(int i, int a) { return System.Numerics.BitOperations.PopCount((uint)(i ^ a)) == 1 ? 1 : 0; }

        static void Schoenhardt()
        {
            // bottom triangle (scaled by 5) and the top one rotated by the angle with cos 4/5, sin 3/5 (36.87 degrees), integer coordinates
            var bot = new[] { (5000, 0), (-2500, 4330), (-2500, -4330) };
            var top = new[] { (4000, 3000), (-4598, 1964), (598, -4964) };
            var pts = new List<Pt>();
            foreach (var p in bot) pts.Add(Pt.Int(p.Item1, p.Item2, 0));
            foreach (var p in top) pts.Add(Pt.Int(p.Item1, p.Item2, 4000));
            var common = new List<(int, int)> { (0, 1), (1, 2), (2, 0), (3, 4), (4, 5), (5, 3), (0, 3), (1, 4), (2, 5) };
            var counts = new int[2]; var ok = true;
            for (int choice = 0; choice < 2; choice++)
            {
                var segs = new List<(int, int)>(common);
                for (int i = 0; i < 3; i++) segs.Add(choice == 0 ? (i, 3 + (i + 1) % 3) : ((i + 1) % 3, 3 + i));
                var r = Recovery.Run(pts, segs);
                counts[choice] = r.Steiner;
                ok &= Recovery.Verify(pts, segs, r).Count == 0;
            }
            Check(ok, "twisted prism, both diagonal choices: checks hold");
            Check(counts.Min() == 0 && counts.Max() >= 1, "twisted prism: one diagonal choice needs 0 Steiner points and the other at least 1 (got " + counts[0] + " and " + counts[1] + ")");
        }

        static void Mutants()
        {
            // each hand mutant must be killed by at least one check of the suite above; the suite is re-run with the mutant switched on, with a low cap so
            // that the mutants that never finish (NoShell, SplitPresent loops) are caught quickly
            int savedCap = Recovery.Cap; Recovery.Cap = 60;
            try { MutantsInner(); } finally { Recovery.Cap = savedCap; }
        }

        static void MutantsInner()
        {
            foreach (Mutant m in Enum.GetValues(typeof(Mutant)))
            {
                if (m == Mutant.None) continue;
                Recovery.Mutation = m;
                bool killed = false;
                try
                {
                    var (ran, skipped, bad) = Many(60, 2026);
                    killed |= bad.Count > 0;
                    var pts = CubePts();
                    var edges = new List<(int, int)>();
                    for (int a = 0; a < 8; a++) for (int b = a + 1; b < 8; b++) { int d = a ^ b; if (d == 1 || d == 2 || d == 4) edges.Add((a, b)); }
                    var r = Recovery.Run(pts, edges);
                    killed |= r.Steiner != 0 || Recovery.Verify(pts, edges, r).Count != 0;
                    var tp = new List<Pt> { Pt.Int(0, 0, 0), Pt.Int(100, 0, 0), Pt.Int(70, 10, 0), Pt.Int(0, 0, 50), Pt.Int(40, 40, 40) };
                    var ts = new List<(int, int)> { (0, 1), (0, 2) };
                    Recovery.GabrielOnly = true;
                    try { var rr = Recovery.Run(tp, ts); killed |= Recovery.Verify(tp, ts, rr).Count != 0; } finally { Recovery.GabrielOnly = false; }
                }
                catch (Exception) { killed = true; }
                finally { Recovery.Mutation = Mutant.None; }
                Check(killed, "hand mutant " + m + " is killed by the suite");
            }
        }
    }
}
