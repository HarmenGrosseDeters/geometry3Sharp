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

        public static int NoOp() { return 0; }

        public static int Run(string only = null)
        {
            fails = 0;
            bool W(string n) { return only == null || only == n; }
            if (W("pred")) Predicates();
            if (W("known")) Known();
            if (W("cube")) Cube();
            if (W("prism")) Prism();
            if (W("random")) { HullPinned(); RandomRegistered(); PlcCase7(); }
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

        static (List<Pt>, List<(int, int)>, List<(int, int, int)>) Tri(params Pt[] pts)
        {
            return (pts.ToList(), new List<(int, int)> { (0, 1), (1, 2), (2, 0) }, new List<(int, int, int)> { (0, 1, 2) });
        }

        // the known-gain input: the facet is MISSING from the Delaunay tetrahedralization of the segment-recovered points because a free edge (2,2,1)-(2,2,-1) pierces it
        public static (List<Pt>, List<(int, int)>, List<(int, int, int)>) PiercedCorner()
        {
            return Tri(Pt.Int(0, 0, 0), Pt.Int(8, 0, 0), Pt.Int(0, 8, 0), Pt.Int(4, 0, 0), Pt.Int(0, 4, 0), Pt.Int(4, 4, 0), Pt.Int(2, 2, 1), Pt.Int(2, 2, -1));
        }
        public static (List<Pt>, List<(int, int)>, List<(int, int, int)>) PiercedAcute()
        {
            return Tri(Pt.Int(0, 0, 0), Pt.Int(10, 0, 0), Pt.Int(3, 8, 0), Pt.Int(5, 2, 1), Pt.Int(5, 2, -1));
        }
        public static (List<Pt>, List<(int, int)>, List<(int, int, int)>) PiercedRight()
        {
            return Tri(Pt.Int(0, 0, 0), Pt.Int(80, 0, 0), Pt.Int(0, 80, 0), Pt.Int(10, 10, 5), Pt.Int(10, 10, -5));
        }

        /// <summary>Five cospherical points: the triangle (5,0,0), (-3,4,0), (-3,-4,0) has circumcentre (0,0,0) and radius 5, and the two poles (0,0,+-5) lie on its ball; the pole edge pierces the triangle. After segment recovery (0 Steiner points) the face is present in one insertion order and missing in the other.</summary>
        public static (List<Pt>, List<(int, int)>, List<(int, int, int)>) Five()
        {
            return Tri(Pt.Int(5, 0, 0), Pt.Int(-3, 4, 0), Pt.Int(-3, -4, 0), Pt.Int(0, 0, 5), Pt.Int(0, 0, -5));
        }

        const int NineSteiner = 7;

        static void Known()
        {
            // 1. corner triple (0,0), (4,0), (0,4) of a facet with edge points (4,0), (0,4), (4,4); the free edge pierces it at (2,2,0), its circumcentre, which lies on no
            //    segment (on the ball of the sub-segments (0,0)-(4,0) and (0,0)-(0,4), not inside): the first Steiner point must be that exact circumcentre
            var (pts, segs, tris) = PiercedCorner();
            var seg0 = Recovery.Run(pts, segs); var seg0Bad = Recovery.Verify(pts, segs, seg0);
            var r = Facets.Run(pts, segs, tris);
            Check(Facets.Verify(pts, segs, tris, r).Count == 0 && r.Steiner >= 1 && r.Points[r.InputCount].Equals(Pt.Int(2, 2, 0)),
                  "known gain 1 (facet pierced by a free edge): recovered, checks hold, the first Steiner point is the exact circumcentre (2,2,0) (" + r.Steiner + " Steiner points; segment recovery alone gives " + seg0.Steiner + ")");
            Check(Facets.VerifyFails(pts, segs, tris, seg0.Points, seg0.Chains, seg0.InputCount), "negative control: the points of segment recovery alone do NOT cover the facet; Verify says so (an unrecovered facet is not accepted)");
            // 2. an acute triangle pierced near its centre: the circumcentre (5, 43/16, 0) encroaches the edges, so the first Steiner point is the MIDPOINT (5,0,0) of the first sub-segment, and the centre is never inserted
            (pts, segs, tris) = PiercedAcute();
            r = Facets.Run(pts, segs, tris);
            Check(Facets.Verify(pts, segs, tris, r).Count == 0 && r.Steiner >= 1 && r.Points[r.InputCount].Equals(Pt.Int(5, 0, 0)) && !r.Points.Skip(r.InputCount).Any(q => q.Equals(new Pt(80, 43, 0, 16))),
                  "known gain 2 (acute triangle pierced): recovered, the first Steiner point is the midpoint (5,0,0), the encroaching circumcentre (5, 43/16, 0) is never inserted (" + r.Steiner + " Steiner points)");
            // 3. right triangle: the circumcentre (40,40,0) is the midpoint of the hypotenuse, on a segment: the segment is split there
            (pts, segs, tris) = PiercedRight();
            r = Facets.Run(pts, segs, tris);
            Check(Facets.Verify(pts, segs, tris, r).Count == 0 && r.Steiner >= 1 && r.Points[r.InputCount].Equals(Pt.Int(40, 40, 0)), "known gain 3 (right triangle pierced): recovered, the first Steiner point is the hypotenuse midpoint (40,40,0) (" + r.Steiner + " Steiner points)");
            // 4. five cospherical points: the face is present in one insertion order and missing in the other (segment recovery needs 0 Steiner points); the circumcentre (0,0,0)
            //    encroaches the first sub-segment, whose midpoint (1,2,0) is the one Steiner point
            (pts, segs, tris) = Five();
            var s5 = Recovery.Run(pts, segs); r = Facets.Run(pts, segs, tris);
            Check(s5.Steiner == 0 && Facets.VerifyFails(pts, segs, tris, s5.Points, s5.Chains, s5.InputCount) && r.Steiner == 1 && r.Points[r.InputCount].Equals(Pt.Int(1, 2, 0)) && Facets.Verify(pts, segs, tris, r).Count == 0,
                  "five cospherical points: segment recovery (0 Steiner points) leaves the face missing in the second insertion order and Verify says so; the facet stage adds exactly the midpoint (1,2,0)");
            // a moved input vertex is flagged by Verify
            var moved = new List<Pt>(r.Points); moved[0] = Pt.Int(5, 1, 0);
            Check(Facets.VerifyFails(pts, segs, tris, moved, r.Chains, r.InputCount), "negative control: Verify flags a moved input vertex");
            // 5. cost-only mutant TieAlwaysEncroached: this 9-point input needs 7 Steiner points (8 with the mutant)
            pts = new List<Pt> { Pt.Int(0, 0, 0), Pt.Int(7, 2, 0), Pt.Int(-2, 7, 0), Pt.Int(0, 2, 2), Pt.Int(0, 3, -3), Pt.Int(2, 3, 1), Pt.Int(2, 2, -1), Pt.Int(2, 5, 2), Pt.Int(3, 4, -3) };
            segs = new List<(int, int)> { (0, 1), (1, 2), (2, 0) }; tris = new List<(int, int, int)> { (0, 1, 2) };
            r = Facets.Run(pts, segs, tris);
            Check(Facets.Verify(pts, segs, tris, r).Count == 0 && r.Steiner == NineSteiner, "9-point triangle with free points on and near its circumball: recovered, exactly " + NineSteiner + " Steiner points (the tie rule decides the count; got " + r.Steiner + ")");
            // facets that are already present get no facet point: a point inside a facet, shared-edge triangles, the tie case
            pts = new List<Pt> { Pt.Int(0, 0, 0), Pt.Int(8, 0, 0), Pt.Int(0, 8, 0), Pt.Int(2, 2, 0), Pt.Int(3, 3, 5) };
            segs = new List<(int, int)> { (0, 1), (1, 2), (2, 0) }; tris = new List<(int, int, int)> { (0, 1, 2) };
            r = Facets.Run(pts, segs, tris);
            Check(Facets.Verify(pts, segs, tris, r).Count == 0 && r.Points[3].Equals(Pt.Int(2, 2, 0)) && r.Steiner == 0, "a point inside a facet stays and the facet is recovered around it, no Steiner point (" + r.Steiner + ")");
            pts = new List<Pt> { Pt.Int(0, 0, 0), Pt.Int(8, 0, 0), Pt.Int(0, 8, 0), Pt.Int(0, 0, 8), Pt.Int(1, 1, 1) };
            segs = new List<(int, int)> { (0, 1), (1, 2), (2, 0), (0, 3), (3, 1) };
            tris = new List<(int, int, int)> { (0, 1, 2), (0, 1, 3) };
            r = Facets.Run(pts, segs, tris);
            var s2 = Recovery.Run(pts, segs);
            Check(Facets.Verify(pts, segs, tris, r).Count == 0 && r.Steiner == s2.Steiner, "two triangles on a shared edge with a free point near it: recovered; the facet stage adds nothing to segment recovery (" + r.Steiner + " and " + s2.Steiner + ")");
            pts = new List<Pt> { Pt.Int(0, 0, 0), Pt.Int(6, 0, 0), Pt.Int(0, 8, 0), Pt.Int(3, 4, 5) };
            segs = new List<(int, int)> { (0, 1), (1, 2), (2, 0) }; tris = new List<(int, int, int)> { (0, 1, 2) };
            r = Facets.Run(pts, segs, tris);
            Check(r.Steiner == 0 && Facets.Verify(pts, segs, tris, r).Count == 0, "tie: (3,4,5) lies exactly on the circumball of the right triangle (0,0,0), (6,0,0), (0,8,0) and the four points form one tetrahedron: 0 Steiner points (got " + r.Steiner + ")");
            // PLC rejection (exact)
            bool a1 = false, a2 = false, a3 = false;
            try { var q = Tri(Pt.Int(0, 0, 0), Pt.Int(8, 0, 0), Pt.Int(0, 8, 0), Pt.Int(2, 2, 3), Pt.Int(2, 2, -3)); var s = q.Item2; s.Add((3, 4)); Facets.Run(q.Item1, s, q.Item3); } catch (InvalidPlc) { a1 = true; }
            try
            {   // a second triangle (3,4,5) crossing the first through its interior
                var q = Tri(Pt.Int(0, 0, 0), Pt.Int(8, 0, 0), Pt.Int(0, 8, 0), Pt.Int(2, 2, 3), Pt.Int(2, 2, -3), Pt.Int(5, 5, 0));
                var s = q.Item2; s.Add((3, 4)); s.Add((4, 5)); s.Add((5, 3)); var t = q.Item3; t.Add((3, 4, 5)); Facets.Run(q.Item1, s, t);
            } catch (InvalidPlc) { a2 = true; }
            try { var q = Tri(Pt.Int(0, 0, 0), Pt.Int(8, 0, 0), Pt.Int(0, 8, 0), Pt.Int(0, 0, 8)); var s = q.Item2; s.Add((0, 3)); s.Add((3, 1)); var t = q.Item3; t.Add((0, 1, 3)); Facets.Run(q.Item1, s, t); a3 = true; } catch (InvalidPlc) { a3 = false; }
            Check(a1 && a2 && a3, "PLC check: a segment through a facet and a triangle through a facet are rejected, two triangles sharing an edge are accepted");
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
            int steiner = 0, bad = 0, ran = 0; bool same = true;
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
                    var so = Recovery.Run(pts, segs);
                    ran++; steiner += r.Steiner; same &= r.Steiner == so.Steiner;
                    if (pat == 0) zero = r.Steiner;
                    if (Facets.Verify(pts, segs, tris, r).Count != 0) bad++;
                }
                catch (Exception) { bad++; }
            }
            Check(ran == 64 && bad == 0 && same && steiner == 192, "cube with each of the 64 diagonal patterns as triangles: all recovered, checks hold, the facet stage adds no point to segment recovery (all facets are present; " + bad + " failures, " + steiner + " Steiner points in total, " + zero + " for pattern 0)");
        }

        static void Prism()
        {
            var bot = new[] { (5000, 0), (-2500, 4330), (-2500, -4330) };
            var top = new[] { (4000, 3000), (-4598, 1964), (598, -4964) };
            var pts = new List<Pt>();
            foreach (var p in bot) pts.Add(Pt.Int(p.Item1, p.Item2, 0));
            foreach (var p in top) pts.Add(Pt.Int(p.Item1, p.Item2, 4000));
            var counts = new int[2]; var same = new bool[2]; bool ok = true;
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
                try { var r = Facets.Run(pts, segs, tris); counts[choice] = r.Steiner; ok &= Facets.Verify(pts, segs, tris, r).Count == 0; same[choice] = r.Steiner == Recovery.Run(pts, segs).Steiner; }
                catch (Exception e) { ok = false; Console.WriteLine("prism " + choice + ": " + e.GetType().Name + " " + e.Message); }
            }
            Check(ok && same[0] && same[1] && counts.Min() == 0 && counts.Max() >= 1, "twisted prism as triangles: both diagonal choices recover, checks hold, the facet stage adds nothing to segment recovery; Steiner points " + counts[0] + " and " + counts[1] + " (one choice needs none, the other at least one)");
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

        /// <summary>The registered generator: 6 to 9 integer points in 0..6, 1 to 3 random triangles on them, the triangle edges as segments; invalid PLCs are skipped (exact check).</summary>
        public static int Redraws;   // invalid draws, counted (registration rule 1)
        public static (List<Pt>, List<(int, int)>, List<(int, int, int)>) RandomPlc(Random rnd)
        {
            for (;;)
            {
                int n = rnd.Next(6, 10);
                var set = new HashSet<(int, int, int)>();
                while (set.Count < n) set.Add((rnd.Next(0, 7), rnd.Next(0, 7), rnd.Next(0, 7)));
                var pts = set.Select(q => Pt.Int(q.Item1, q.Item2, q.Item3)).ToList();
                int k = rnd.Next(1, 4); var tris = new List<(int, int, int)>();
                while (tris.Count < k)
                {
                    int a = rnd.Next(n), b = rnd.Next(n), c = rnd.Next(n);
                    if (a == b || b == c || a == c) continue;
                    var t = (a, b, c);
                    tris.Add(t);
                }
                var segs = EdgesOf(tris);
                try { Facets.CheckPlc(pts, segs, tris); } catch (InvalidPlc) { Redraws++; continue; }   // a collinear triangle also throws InvalidPlc here
                try { Recovery.Run(pts, segs); } catch (InvalidPlc) { Redraws++; continue; }   // crossing or touching segments
                catch (NotTerminated) { }
                return (pts, segs, tris);
            }
        }

        static int FacetPoints(Facets.FacetResult r) { var on = new HashSet<int>(r.Chains.SelectMany(c => c)); return Enumerable.Range(r.InputCount, r.Points.Count - r.InputCount).Count(i => !on.Contains(i)); }

        /// <summary>Per registered-generator case: outcome, Steiner points, facet points, time (diagnosis, no checks); cases `first` to `count - 1`.</summary>
        public static void PlcStats(int count, int cap, int first)
        {
            Recovery.Cap = cap; var rnd = new Random(2026);
            for (int c = 0; c < count; c++)
            {
                var (pts, segs, tris) = RandomPlc(rnd);
                if (c < first) continue;
                string res; int st = -1, fp = -1, acts = -1; int segOnly = -1; var sw = System.Diagnostics.Stopwatch.StartNew();
                try { var r = Facets.Run(pts, segs, tris); st = r.Steiner; fp = FacetPoints(r); acts = r.Actions; res = Facets.Verify(pts, segs, tris, r).Count == 0 ? "ok" : "VERIFY-FAIL"; }
                catch (NotTerminated) { res = "capped"; }
                catch (Facets.Unresolved) { res = "unresolved"; }
                long ms = sw.ElapsedMilliseconds;
                try { segOnly = Recovery.Run(pts, segs).Steiner; } catch (NotTerminated) { segOnly = -2; }
                if (c == count - 1) Console.WriteLine("redraws so far " + Redraws);
                Console.WriteLine("case " + c + " " + res + " steiner " + st + " facetpts " + fp + " segmentsOnly " + segOnly + " actions " + acts + " ms " + ms);
            }
        }

        public static int RegisteredCount = 7;
        static void RandomRegistered()
        {
            var rnd = new Random(2026); int ran = 0, needed = 0, facetPts = 0, maxSt = 0; var bad = new List<string>(); var sw = System.Diagnostics.Stopwatch.StartNew();
            for (int c = 0; c < RegisteredCount; c++)
            {
                var (pts, segs, tris) = RandomPlc(rnd);
                var sw1 = System.Diagnostics.Stopwatch.StartNew();
                try
                {
                    var r = Facets.Run(pts, segs, tris);
                    if (Environment.GetEnvironmentVariable("TRACE") != null) Console.WriteLine("case " + c + " steiner " + r.Steiner + " facetpts " + FacetPoints(r) + " ms " + sw1.ElapsedMilliseconds);
                    ran++; int fp = FacetPoints(r); facetPts += fp; if (fp > 0) needed++; maxSt = Math.Max(maxSt, r.Steiner);
                    foreach (var b in Facets.Verify(pts, segs, tris, r)) bad.Add("case " + c + ": " + b);
                }
                catch (NotTerminated) { bad.Add("case " + c + ": cap"); }
                catch (Facets.Unresolved e) { bad.Add("case " + c + ": unresolved " + e.Message); }
                catch (InvalidPlc e) { bad.Add("case " + c + ": invalid " + e.Message); }
            }
            Check(bad.Count == 0 && ran == RegisteredCount, "the first " + RegisteredCount + " of the 200 seeded random PLCs (registered generator: 6 to 9 points, 1 to 3 triangles; invalid ones are redrawn): all recover and verify (" + bad.Count + " failures" + (bad.Count > 0 ? ", " + bad[0] : "") + "); " + needed + " of them needed a facet point (" + facetPts + " in total), at most " + maxSt + " Steiner points in one case, " + sw.ElapsedMilliseconds + " ms");
        }

        /// <summary>Case 7 of the registered generator: a facet that IS missing after segment recovery; the classical route ends in a descent at the input vertex 3 (four segments meet there).</summary>
        static void PlcCase7()
        {
            var rnd = new Random(2026); (List<Pt>, List<(int, int)>, List<(int, int, int)>) c = default;
            for (int i = 0; i <= 7; i++) c = RandomPlc(rnd);
            int cap = Recovery.Cap; Recovery.Cap = 25; bool capped = false; int segOnly = -1;
            try { Facets.Run(c.Item1, c.Item2, c.Item3); } catch (NotTerminated) { capped = true; } finally { Recovery.Cap = cap; }
            segOnly = Recovery.Run(c.Item1, c.Item2).Steiner;
            Check(capped && segOnly == 0, "registered-generator case 7 (the facet is missing after segment recovery, which alone needs " + segOnly + " Steiner points): the facet stage does not finish within 25 splits (documented limit)");
        }

        /// <summary>Convex hulls of 6 to 9 points (the generator of the first version of this PR): every facet is present in the tetrahedralization, so no facet point is needed.</summary>
        static void HullPinned()
        {
            var rnd = new Random(2026); int ok = 0, facetPts = 0;
            for (int c = 0; c < 5; c++)
            {
                var (pts, tris) = RandomHull(rnd); var segs = EdgesOf(tris);
                int cap = Recovery.Cap; Recovery.Cap = 40;
                try { var r = Facets.Run(pts, segs, tris); if (Facets.Verify(pts, segs, tris, r).Count == 0) ok++; facetPts += FacetPoints(r); } finally { Recovery.Cap = cap; }
            }
            Check(ok == 5 && facetPts == 0, "5 seeded convex polyhedra (hull triangles): recovered, no facet point needed (" + ok + " ok, " + facetPts + " facet points)");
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
                if (c == count - 1) Console.WriteLine("redraws so far " + Redraws);
                Console.WriteLine("case " + c + " " + res + " steiner " + st + " minFaceAngle " + minFace.ToString("F1") + " minDihedral " + minDih.ToString("F1") + " ms " + sw.ElapsedMilliseconds);
            }
        }
        static double[] Sub3(double[] a, double[] b) { return new[] { a[0] - b[0], a[1] - b[1], a[2] - b[2] }; }
        static double Dot3(double[] a, double[] b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
        static double[] Cross3(double[] a, double[] b) { return new[] { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] }; }

        static void Mutants()
        {
            int savedCap = Recovery.Cap; Recovery.Cap = 40;
            try
            {
                foreach (FMutant m in Enum.GetValues(typeof(FMutant)))
                {
                    if (m == FMutant.None) continue;
                    Facets.Mutation = m; bool killed = false; string why = "";
                    void Mark(bool k, string w) { if (k) { killed = true; why += " " + w; } }
                    try
                    {
                        var (pts, segs, tris) = PiercedCorner(); var r = Facets.Run(pts, segs, tris);
                        Mark(Facets.Verify(pts, segs, tris, r).Count != 0 || r.Steiner == 0 || !r.Points[r.InputCount].Equals(Pt.Int(2, 2, 0)), "known-gain-1");
                        (pts, segs, tris) = PiercedAcute(); r = Facets.Run(pts, segs, tris);
                        Mark(Facets.Verify(pts, segs, tris, r).Count != 0 || r.Steiner == 0 || !r.Points[r.InputCount].Equals(Pt.Int(5, 0, 0)) || r.Points.Skip(r.InputCount).Any(q => q.Equals(new Pt(80, 43, 0, 16))), "known-gain-2");
                        (pts, segs, tris) = PiercedRight(); r = Facets.Run(pts, segs, tris);
                        Mark(Facets.Verify(pts, segs, tris, r).Count != 0 || r.Steiner == 0 || !r.Points[r.InputCount].Equals(Pt.Int(40, 40, 0)), "known-gain-3");
                        pts = new List<Pt> { Pt.Int(0, 0, 0), Pt.Int(6, 0, 0), Pt.Int(0, 8, 0), Pt.Int(3, 4, 5) };
                        segs = new List<(int, int)> { (0, 1), (1, 2), (2, 0) }; tris = new List<(int, int, int)> { (0, 1, 2) };
                        r = Facets.Run(pts, segs, tris);
                        Mark(r.Steiner != 0, "tie-case");
                        (pts, segs, tris) = Five();
                        r = Facets.Run(pts, segs, tris);
                        Mark(r.Steiner != 1 || !r.Points[r.InputCount].Equals(Pt.Int(1, 2, 0)) || Facets.Verify(pts, segs, tris, r).Count != 0, "five-point");
                        pts = new List<Pt> { Pt.Int(0, 0, 0), Pt.Int(7, 2, 0), Pt.Int(-2, 7, 0), Pt.Int(0, 2, 2), Pt.Int(0, 3, -3), Pt.Int(2, 3, 1), Pt.Int(2, 2, -1), Pt.Int(2, 5, 2), Pt.Int(3, 4, -3) };
                        segs = new List<(int, int)> { (0, 1), (1, 2), (2, 0) }; tris = new List<(int, int, int)> { (0, 1, 2) };
                        r = Facets.Run(pts, segs, tris);
                        Mark(r.Steiner != NineSteiner || Facets.Verify(pts, segs, tris, r).Count != 0, "nine-point");
                        { var rr = new Random(2026); (List<Pt>, List<(int, int)>, List<(int, int, int)>) c46 = default; for (int ci = 0; ci <= 46; ci++) c46 = RandomPlc(rr);
                          var r46 = Facets.Run(c46.Item1, c46.Item2, c46.Item3); Mark(r46.Steiner != 3 || Facets.Verify(c46.Item1, c46.Item2, c46.Item3, r46).Count != 0, "plc-case-46"); }
                        var rnd = new Random(2026); var (hp, ht) = RandomHull(rnd); var hs = EdgesOf(ht);
                        var hr = Facets.Run(hp, hs, ht);
                        Mark(hr.Steiner != Recovery.Run(hp, hs).Steiner || Facets.Verify(hp, hs, ht, hr).Count != 0, "hull-0 (a present facet gets no point)");
                    }
                    catch (NotTerminated) { killed = true; why += " cap"; }
                    catch (Facets.Unresolved) { killed = true; why += " unresolved"; }
                    finally { Facets.Mutation = FMutant.None; }   // any other exception is a defect of the test and fails the run
                    Check(killed, "hand mutant " + m + " is killed by:" + why);
                }
                // verifier mutants: the negative control (segment recovery only, the facet is not covered) must be flagged by an unmutated Verify and missed by the mutants
                foreach (Facets.VMutant vm in new[] { Facets.VMutant.AcceptBelow, Facets.VMutant.OneOrder })
                {
                    var (pts, segs, tris) = vm == Facets.VMutant.OneOrder ? Five() : PiercedCorner(); var s0 = Recovery.Run(pts, segs);
                    Facets.VerifyMutation = vm; bool flagged;
                    try { flagged = Facets.VerifyFails(pts, segs, tris, s0.Points, s0.Chains, s0.InputCount); } finally { Facets.VerifyMutation = Facets.VMutant.None; }
                    Check(!flagged, "verifier mutant " + vm + " is killed by the negative control (it accepts the unrecovered facet)");
                }
            }
            finally { Recovery.Cap = savedCap; }
        }
    }
}
