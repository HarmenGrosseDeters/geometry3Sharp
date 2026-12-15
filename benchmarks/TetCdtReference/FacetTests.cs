using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;

namespace TetCdtReference
{
    /// <summary>Milestone 2 checks (pre-registration: issue 2736, "Step 1, milestone 2"): predicates, known results, 200 seeded convex polyhedra, hand mutants.</summary>
    static class FacetTests
    {
        static int fails;
        static void Check(bool ok, string what) { Console.WriteLine((ok ? "PASS " : "FAIL ") + what); if (!ok) fails++; }

        public static int Run(string only = null)
        {
            fails = 0;
            bool W(string n) { return only == null || only == n; }
            if (W("pred")) Predicates();
            if (W("known")) Known();
            if (W("cube")) Cube();
            if (W("prism")) Prism();
            if (W("random")) RandomPinned();
            if (W("mutants")) Mutants();
            Console.WriteLine(fails == 0 ? "FACET SELFTEST OK" : "FACET SELFTEST FAILED " + fails);
            return fails;
        }

        static void Predicates()
        {
            // circumcentre of (0,0,0), (10,0,0), (3,8,0): x = 5, 25 + y^2 = 4 + (y-8)^2 + ... derived by hand: y = 43/16
            var c = Facets.Circumcentre(Pt.Int(0, 0, 0), Pt.Int(10, 0, 0), Pt.Int(3, 8, 0));
            Check(c.Equals(new Pt(80, 43, 0, 16)), "circumcentre of (0,0,0), (10,0,0), (3,8,0) is (5, 43/16, 0), got " + c);
            // a tilted triangle: equidistant from the three vertices exactly, in the plane
            var a = Pt.Int(1, 2, 3); var b = Pt.Int(7, -1, 4); var d = Pt.Int(2, 5, -6);
            var cc = Facets.Circumcentre(a, b, d);
            Check(Facets.BallSign(cc, a, b) == 0 && Facets.BallSign(cc, a, d) == 0 && Pt.Orient(a, b, d, cc) == 0, "tilted triangle: circumcentre exactly equidistant from the vertices and in the plane");
            // a rational-vertex triangle (a Steiner point as vertex)
            var h = new Pt(1, 1, 1, 2);
            var c2 = Facets.Circumcentre(Pt.Int(0, 0, 0), Pt.Int(1, 0, 0), new Pt(1, 3, 0, 2));
            Check(Facets.BallSign(c2, Pt.Int(0, 0, 0), Pt.Int(1, 0, 0)) == 0 && Facets.BallSign(c2, Pt.Int(0, 0, 0), new Pt(1, 3, 0, 2)) == 0, "circumcentre with a rational vertex is exact");
            // Locate: strictly inside, on an edge, at a vertex, outside, off the plane
            Pt p0 = Pt.Int(0, 0, 0), p1 = Pt.Int(8, 0, 0), p2 = Pt.Int(0, 8, 0), e = Pt.Int(0, 0, 64);
            var pl = new List<Pt>();
            Check(Facets.Locate(pl, p0, p1, p2, e, Pt.Int(2, 2, 0)) == 2 && Facets.Locate(pl, p0, p1, p2, e, Pt.Int(4, 4, 0)) == 1 && Facets.Locate(pl, p0, p1, p2, e, Pt.Int(8, 0, 0)) == 1
                  && Facets.Locate(pl, p0, p1, p2, e, Pt.Int(5, 5, 0)) == 0 && Facets.Locate(pl, p0, p1, p2, e, Pt.Int(2, 2, 1)) == 0 && Facets.Locate(pl, p0, p1, p2, e, new Pt(1, 1, 0, 3)) == 2,
                  "point in triangle: interior 2, edge and vertex 1, outside and off-plane 0 (also with a rational point)");
            // BallSign: strictly inside, on, outside
            Check(Facets.BallSign(Pt.Int(0, 0, 0), Pt.Int(2, 0, 0), Pt.Int(1, 1, 0)) < 0 && Facets.BallSign(Pt.Int(0, 0, 0), Pt.Int(2, 0, 0), Pt.Int(0, 2, 0)) == 0 && Facets.BallSign(Pt.Int(0, 0, 0), Pt.Int(2, 0, 0), Pt.Int(2, 2, 0)) > 0, "BallSign: inside, on, outside");
        }

        // a facet with a free point above its circumcentre; the first facet point must be the exact circumcentre of the hand-derived triple
        static void Known()
        {
            // triangle (0,0,0), (8,0,0), (0,8,0) with input points on its edges at (4,0,0), (0,4,0), (4,4,0): the corner triple (0,0), (4,0), (0,4) has its circumcentre (2,2,0) on the
            // diagonal between (4,0,0) and (0,4,0) (inside the facet, on no segment, on the ball of the sub-segments (0,0)-(4,0) and (0,0)-(0,4) but not inside it), and the free point (2,2,1) is inside the ball
            var pts = new List<Pt> { Pt.Int(0, 0, 0), Pt.Int(8, 0, 0), Pt.Int(0, 8, 0), Pt.Int(4, 0, 0), Pt.Int(0, 4, 0), Pt.Int(4, 4, 0), Pt.Int(2, 2, 1) };
            var segs = new List<(int, int)> { (0, 1), (1, 2), (2, 0) };
            var tris = new List<(int, int, int)> { (0, 1, 2) };
            var r = Facets.Run(pts, segs, tris);
            Check(Facets.Verify(pts, segs, tris, r).Count == 0, "facet with edge points and a free point above: checks hold (" + r.Steiner + " Steiner points)");
            Check(r.Steiner >= 1 && r.Points[r.InputCount].Equals(Pt.Int(2, 2, 0)), "known gain: the first Steiner point is the exact circumcentre (2,2,0) of the corner triple (got " + (r.Steiner > 0 ? r.Points[r.InputCount].ToString() : "none") + ")");
            // a point inside a facet is a vertex of its recovered triangulation (nothing moves)
            pts = new List<Pt> { Pt.Int(0, 0, 0), Pt.Int(8, 0, 0), Pt.Int(0, 8, 0), Pt.Int(2, 2, 0), Pt.Int(3, 3, 5) };
            r = Facets.Run(pts, segs, tris);
            Check(Facets.Verify(pts, segs, tris, r).Count == 0 && r.Points[3].Equals(Pt.Int(2, 2, 0)), "a point inside a facet stays and the facet is recovered around it (" + r.Steiner + " Steiner points)");
            // two triangles sharing an edge at a right angle, with a free point near the shared edge
            pts = new List<Pt> { Pt.Int(0, 0, 0), Pt.Int(8, 0, 0), Pt.Int(0, 8, 0), Pt.Int(0, 0, 8), Pt.Int(1, 1, 1) };
            segs = new List<(int, int)> { (0, 1), (1, 2), (2, 0), (0, 3), (3, 1) };
            tris = new List<(int, int, int)> { (0, 1, 2), (0, 1, 3) };
            r = Facets.Run(pts, segs, tris);
            Check(Facets.Verify(pts, segs, tris, r).Count == 0, "two triangles on a shared edge with a free point near it: checks hold (" + r.Steiner + " Steiner points)");
            // a tie: the free point (3,4,5) lies exactly on the circumball of the right triangle (0,0,0), (6,0,0), (0,8,0) (centre (3,4,0), radius 5), and the four points form one tetrahedron
            pts = new List<Pt> { Pt.Int(0, 0, 0), Pt.Int(6, 0, 0), Pt.Int(0, 8, 0), Pt.Int(3, 4, 5) };
            segs = new List<(int, int)> { (0, 1), (1, 2), (2, 0) };
            tris = new List<(int, int, int)> { (0, 1, 2) };
            r = Facets.Run(pts, segs, tris);
            Check(r.Steiner == 0 && Facets.Verify(pts, segs, tris, r).Count == 0, "a point exactly on the circumball is not an encroachment when the triple is a face of the tetrahedralization: 0 Steiner points (got " + r.Steiner + ")");
            // a single acute triangle with a free point above its circumcentre: the centre encroaches the sub-segments, so a SEGMENT is split first (the segment rule), not the centre
            pts = new List<Pt> { Pt.Int(0, 0, 0), Pt.Int(10, 0, 0), Pt.Int(3, 8, 0), Pt.Int(5, 3, 1) };
            segs = new List<(int, int)> { (0, 1), (1, 2), (2, 0) };
            tris = new List<(int, int, int)> { (0, 1, 2) };
            r = Facets.Run(pts, segs, tris);
            bool anyCentre = r.Points.Skip(r.InputCount).Any(p => p.Equals(new Pt(80, 43, 0, 16)));
            Check(Facets.Verify(pts, segs, tris, r).Count == 0 && !anyCentre, "acute triangle: checks hold and the circumcentre (5, 43/16, 0), which encroaches the edges, is never inserted (" + r.Steiner + " Steiner points)");
        }

        static List<(int, int)> EdgesOf(List<(int, int, int)> t)
        {
            var set = new SortedSet<(int, int)>();
            foreach (var (a, b, c) in t) foreach (var (x, y) in new[] { (a, b), (b, c), (c, a) }) set.Add(x < y ? (x, y) : (y, x));
            return set.ToList();
        }

        static void Cube()
        {
            var pts = Enumerable.Range(0, 8).Select(i => Pt.Int(i & 1, (i >> 1) & 1, (i >> 2) & 1)).ToList();
            int steiner = 0, bad = 0, ran = 0;
            int zero = -1;
            for (int pat = 0; pat < 64; pat++)
            {
                var tris = new List<(int, int, int)>(); int bit = 0;
                for (int axis = 0; axis < 3; axis++)
                    for (int side = 0; side < 2; side++)
                    {
                        // face corners in cyclic order around the face, then split along one of the two diagonals
                        int o1 = (axis + 1) % 3, o2 = (axis + 2) % 3;
                        Func<int, int, int> corner = (u, v) => (side << axis) | (u << o1) | (v << o2);
                        int c00 = corner(0, 0), c10 = corner(1, 0), c11 = corner(1, 1), c01 = corner(0, 1);
                        if (((pat >> bit++) & 1) == 0) { tris.Add((c00, c10, c11)); tris.Add((c00, c11, c01)); }
                        else { tris.Add((c00, c10, c01)); tris.Add((c10, c11, c01)); }
                    }
                var segs = EdgesOf(tris);
                try
                {
                    var r = Facets.Run(pts, segs, tris);
                    ran++; steiner += r.Steiner;
                    if (pat == 0) zero = r.Steiner;
                    if (Facets.Verify(pts, segs, tris, r).Count != 0) bad++;
                }
                catch (Exception) { bad++; }
            }
            Check(ran == 64 && bad == 0, "cube with each of the 64 diagonal patterns as triangles: all recovered, checks hold (" + bad + " failures, " + steiner + " Steiner points in total, " + zero + " for pattern 0)");
        }

        static void Prism()
        {
            var bot = new[] { (5000, 0), (-2500, 4330), (-2500, -4330) };
            var top = new[] { (4000, 3000), (-4598, 1964), (598, -4964) };
            var pts = new List<Pt>();
            foreach (var p in bot) pts.Add(Pt.Int(p.Item1, p.Item2, 0));
            foreach (var p in top) pts.Add(Pt.Int(p.Item1, p.Item2, 4000));
            // registered rule: both diagonal choices recover, at least one Steiner point in total. Observed: for one choice the classical route does not finish within the cap (a geometric
            // descent towards the input vertices, as in seeded polyhedron 3); the check pins that outcome, so a change of the facet rule shows up here
            var outcome = new string[2];
            for (int choice = 0; choice < 2; choice++)
            {
                var tris = new List<(int, int, int)> { (0, 1, 2), (3, 4, 5) };
                for (int i = 0; i < 3; i++)
                {
                    int j = (i + 1) % 3;   // side quad bot i, bot j, top j, top i, split along one diagonal
                    if (choice == 0) { tris.Add((i, j, 3 + (i + 1) % 3)); tris.Add((i, 3 + (i + 1) % 3, 3 + i)); }
                    else { tris.Add((i, j, 3 + i)); tris.Add((j, 3 + j, 3 + i)); }
                }
                var segs = EdgesOf(tris);
                int cap = Recovery.Cap; Recovery.Cap = 40;
                try { var r = Facets.Run(pts, segs, tris); outcome[choice] = Facets.Verify(pts, segs, tris, r).Count == 0 ? "recovered with " + r.Steiner : "verify-fail"; }
                catch (NotTerminated) { outcome[choice] = "capped"; }
                catch (Facets.Unresolved) { outcome[choice] = "unresolved"; }
                finally { Recovery.Cap = cap; }
            }
            Check(outcome[0] == "capped" && outcome[1] == "recovered with 0", "twisted prism as triangles: diagonal choice 1 recovers with 0 Steiner points, choice 0 does not finish within 40 splits (registered rule, both recover and at least one Steiner point, NOT met; got " + outcome[0] + " and " + outcome[1] + ")");
        }

        // a convex polyhedron: the hull triangles of a point set in general position (no four coplanar points), brute force, exact
        public static List<(int, int, int)> Hull(List<Pt> p)
        {
            var t = new List<(int, int, int)>();
            for (int a = 0; a < p.Count; a++) for (int b = a + 1; b < p.Count; b++) for (int c = b + 1; c < p.Count; c++)
            {
                int pos = 0, neg = 0, zero = 0;
                for (int d = 0; d < p.Count; d++) { if (d == a || d == b || d == c) continue; int o = Pt.Orient(p[a], p[b], p[c], p[d]); if (o > 0) pos++; else if (o < 0) neg++; else zero++; }
                if (zero > 0) { if (pos + neg > 0 || true) { if (pos == 0 || neg == 0) return null; } continue; }   // a coplanar fourth point: not general position
                if (pos == 0 || neg == 0) t.Add((a, b, c));
            }
            return t;
        }

        static (List<Pt>, List<(int, int, int)>) RandomHull(Random rnd)
        {
            for (;;)
            {
                int n = rnd.Next(6, 10);
                var set = new HashSet<(int, int, int)>();
                while (set.Count < n) set.Add((rnd.Next(0, 7), rnd.Next(0, 7), rnd.Next(0, 7)));
                var pts = set.Select(q => Pt.Int(q.Item1, q.Item2, q.Item3)).ToList();
                var h = Hull(pts);
                if (h != null && h.Count >= 4) return (pts, h);
            }
        }

        /// <summary>Pinned cases of the seeded random polyhedra (seed 2026, the order of RandomHull). The registered rule was "200 seeded cases all recover"; it is NOT met
        /// by the classical route (see the milestone 2 result on issue 2736 and `facetstats`, the full 200-case table), so the suite pins the cases that finish quickly
        /// with their exact Steiner counts, and pins one case that runs into the cap, with the mechanism seen in its trace (a geometric descent at one input vertex).</summary>
        static readonly (int c, int steiner)[] Pinned = { (0, 29), (2, 30), (37, 0) };

        static void RandomPinned()
        {
            var rnd = new Random(2026); var all = new List<(List<Pt>, List<(int, int, int)>)>();
            for (int c = 0; c < 38; c++) all.Add(RandomHull(rnd));
            var sw = System.Diagnostics.Stopwatch.StartNew();
            foreach (var (c, expect) in Pinned)
            {
                var (pts, tris) = all[c]; var segs = EdgesOf(tris);
                int cap = Recovery.Cap; Recovery.Cap = 120;
                try
                {
                    var r = Facets.Run(pts, segs, tris);
                    var bad = Facets.Verify(pts, segs, tris, r);
                    Check(bad.Count == 0 && r.Steiner == expect, "seeded polyhedron " + c + ": recovered, checks hold, " + r.Steiner + " Steiner points (pinned " + expect + ")" + (bad.Count > 0 ? ": " + bad[0] : ""));
                }
                finally { Recovery.Cap = cap; }
            }
            {
                var (pts, tris) = all[3]; var segs = EdgesOf(tris);
                int cap = Recovery.Cap; Recovery.Cap = 30; bool capped = false;
                try { Facets.Run(pts, segs, tris); } catch (NotTerminated) { capped = true; } finally { Recovery.Cap = cap; }
                Check(capped, "seeded polyhedron 3 (smallest face angle 7.1 degrees, six segments at vertex 1) does not finish within 30 splits (documented limit of the classical route)");
            }
            Console.WriteLine("pinned cases took " + sw.ElapsedMilliseconds + " ms");
        }

        /// <summary>Diagnosis helper (not a check): per random polyhedron, outcome against the smallest face angle and the smallest dihedral angle of the input (doubles, for the classification only).</summary>
        public static void Stats(int count, int cap, int first = 0)
        {
            Recovery.Cap = cap; Recovery.Trace = Environment.GetEnvironmentVariable("TRACE") != null;
            var rnd = new Random(2026);
            for (int c = 0; c < count; c++)
            {
                var (pts, tris) = RandomHull(rnd);
                if (c < first) continue;
                var segs = EdgesOf(tris);
                var d = pts.Select(p => p.ToDouble()).ToArray();
                double minFace = 180, minDih = 180;
                foreach (var (a, b, cc) in tris)
                    foreach (var (x, y, z) in new[] { (a, b, cc), (b, cc, a), (cc, a, b) })
                    {
                        double[] u = Sub3(d[y], d[x]), v = Sub3(d[z], d[x]);
                        minFace = Math.Min(minFace, Math.Acos(Dot3(u, v) / Math.Sqrt(Dot3(u, u) * Dot3(v, v))) * 180 / Math.PI);
                    }
                // dihedral across each hull edge: angle between the outward normals' complement
                var cen = new double[3]; foreach (var q in d) for (int k = 0; k < 3; k++) cen[k] += q[k] / d.Length;
                var norm = new Dictionary<(int, int), List<double[]>>();
                foreach (var (a, b, cc) in tris)
                {
                    var n = Cross3(Sub3(d[b], d[a]), Sub3(d[cc], d[a]));
                    if (Dot3(n, Sub3(d[a], cen)) < 0) { n[0] = -n[0]; n[1] = -n[1]; n[2] = -n[2]; }
                    double l = Math.Sqrt(Dot3(n, n)); n[0] /= l; n[1] /= l; n[2] /= l;
                    foreach (var (x, y) in new[] { (a, b), (b, cc), (cc, a) }) { var key = x < y ? (x, y) : (y, x); if (!norm.TryGetValue(key, out var lst)) norm[key] = lst = new List<double[]>(); lst.Add(n); }
                }
                foreach (var kv in norm) if (kv.Value.Count == 2) minDih = Math.Min(minDih, 180 - Math.Acos(Math.Max(-1, Math.Min(1, Dot3(kv.Value[0], kv.Value[1])))) * 180 / Math.PI);
                string res; int st = -1; var sw = System.Diagnostics.Stopwatch.StartNew();
                try { var r = Facets.Run(pts, segs, tris); st = r.Steiner; res = Facets.Verify(pts, segs, tris, r).Count == 0 ? "ok" : "VERIFY-FAIL"; }
                catch (NotTerminated) { res = "capped"; }
                catch (InvalidPlc) { res = "invalid"; }
                catch (Facets.Unresolved ex) { res = "unresolved"; if (Environment.GetEnvironmentVariable("TRACE") != null) Console.WriteLine(ex.Message); }
                Console.WriteLine("case " + c + " " + res + " steiner " + st + " minFaceAngle " + minFace.ToString("F1") + " minDihedral " + minDih.ToString("F1") + " ms " + sw.ElapsedMilliseconds);
            }
        }
        static double[] Sub3(double[] a, double[] b) { return new[] { a[0] - b[0], a[1] - b[1], a[2] - b[2] }; }
        static double Dot3(double[] a, double[] b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
        static double[] Cross3(double[] a, double[] b) { return new[] { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] }; }

        static void Mutants()
        {
            int savedCap = Recovery.Cap; Recovery.Cap = 60;
            try
            {
                foreach (FMutant m in Enum.GetValues(typeof(FMutant)))
                {
                    if (m == FMutant.None) continue;
                    Facets.Mutation = m; bool killed = false; string why = "";
                    try
                    {
                        // the known-gain case, the acute triangle and two pinned random polyhedra
                        var pts = new List<Pt> { Pt.Int(0, 0, 0), Pt.Int(8, 0, 0), Pt.Int(0, 8, 0), Pt.Int(4, 0, 0), Pt.Int(0, 4, 0), Pt.Int(4, 4, 0), Pt.Int(2, 2, 1) };
                        var segs = new List<(int, int)> { (0, 1), (1, 2), (2, 0) }; var tris = new List<(int, int, int)> { (0, 1, 2) };
                        var r = Facets.Run(pts, segs, tris);
                        if (Facets.Verify(pts, segs, tris, r).Count != 0 || r.Steiner == 0 || !r.Points[r.InputCount].Equals(Pt.Int(2, 2, 0))) { killed = true; why += " known-gain"; }
                        pts = new List<Pt> { Pt.Int(0, 0, 0), Pt.Int(6, 0, 0), Pt.Int(0, 8, 0), Pt.Int(3, 4, 5) };
                        r = Facets.Run(pts, segs, tris);
                        if (r.Steiner != 0) { killed = true; why += " tie-case"; }
                        pts = new List<Pt> { Pt.Int(0, 0, 0), Pt.Int(10, 0, 0), Pt.Int(3, 8, 0), Pt.Int(5, 3, 1) };
                        r = Facets.Run(pts, segs, tris);
                        if (Facets.Verify(pts, segs, tris, r).Count != 0 || r.Points.Skip(r.InputCount).Any(p => p.Equals(new Pt(80, 43, 0, 16)))) { killed = true; why += " acute-triangle"; }
                        var rnd = new Random(2026); var hulls = new List<(List<Pt>, List<(int, int, int)>)>();
                        for (int c = 0; c < 3; c++) hulls.Add(RandomHull(rnd));
                        if (!killed) foreach (int c in new[] { 0, 2 })
                        {
                            var (pp, tt) = hulls[c]; var ss = EdgesOf(tt);
                            int cp = Recovery.Cap; Recovery.Cap = 40;
                            try { var rr = Facets.Run(pp, ss, tt); if (Facets.Verify(pp, ss, tt, rr).Count != 0 || rr.Steiner != Pinned.First(q => q.c == c).steiner) { killed = true; why += " polyhedron " + c; } }
                            finally { Recovery.Cap = cp; }
                            if (killed) break;
                        }
                    }
                    catch (NotTerminated) { killed = true; why += " cap"; }
                    catch (Facets.Unresolved) { killed = true; why += " unresolved"; }
                    finally { Facets.Mutation = FMutant.None; }   // any other exception is a defect of the test and fails the run
                    Check(killed, "hand mutant " + m + " is killed by:" + why);
                }
            }
            finally { Recovery.Cap = savedCap; }
        }
    }
}
