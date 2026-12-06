using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// ExactTriangulation2 on its own, with exact integer predicates: random points (many on the edges of the outer
    /// triangle and on common lines) and non-crossing constraint segments, checked against the definition of a
    /// constrained Delaunay triangulation; and the documented exceptions for input that breaks the preconditions.
    /// Found with the mutation tests (tests/mutation, stryker-mesh-planar.json): the class was only tested through
    /// the boolean, where the arrangement never hands it collinear points or invalid input.
    /// </summary>
    public class ExactTriangulation2Tests
    {
        sealed class Points
        {
            public readonly List<(long x, long y)> P = new List<(long, long)>();
            public int Add(long x, long y) { P.Add((x, y)); return P.Count - 1; }

            public int Orient(int a, int b, int c)
            {
                var (ax, ay) = P[a]; var (bx, by) = P[b]; var (cx, cy) = P[c];
                return Math.Sign((bx - ax) * (cy - ay) - (by - ay) * (cx - ax));
            }

            // +1 if d is inside the circle through counter-clockwise a, b, c
            public int InCircle(int a, int b, int c, int d)
            {
                var (dx, dy) = P[d];
                BigInteger[] r = new[] { a, b, c }.Select(i => {
                    BigInteger x = P[i].x - dx, y = P[i].y - dy;
                    return new[] { x, y, x * x + y * y };
                }).SelectMany(v => v).ToArray();
                BigInteger det = r[0] * (r[4] * r[8] - r[5] * r[7]) - r[1] * (r[3] * r[8] - r[5] * r[6]) + r[2] * (r[3] * r[7] - r[4] * r[6]);
                return det.Sign;
            }

            // p on the closed segment (a, b)
            public bool OnSegment(int p, int a, int b)
            {
                if (Orient(a, b, p) != 0) return false;
                return Math.Min(P[a].x, P[b].x) <= P[p].x && P[p].x <= Math.Max(P[a].x, P[b].x)
                    && Math.Min(P[a].y, P[b].y) <= P[p].y && P[p].y <= Math.Max(P[a].y, P[b].y);
            }

            // the open segments (a, b) and (c, d) cross or overlap
            public bool Intersect(int a, int b, int c, int d)
            {
                if (a == c || a == d || b == c || b == d) {
                    // sharing an end: only an overlap along a common line counts
                    int s = (a == c || a == d) ? a : b, e1 = (s == a) ? b : a, e2 = (s == c) ? d : c;
                    return Orient(s, e1, e2) == 0 && (OnSegment(e1, s, e2) || OnSegment(e2, s, e1));
                }
                int o1 = Orient(a, b, c), o2 = Orient(a, b, d), o3 = Orient(c, d, a), o4 = Orient(c, d, b);
                if (o1 * o2 < 0 && o3 * o4 < 0) return true;
                return OnSegment(c, a, b) || OnSegment(d, a, b) || OnSegment(a, c, d) || OnSegment(b, c, d);
            }

            public ExactTriangulation2 Triangulation(int c0, int c1, int c2) =>
                new ExactTriangulation2(c0, c1, c2, Orient, InCircle);
        }

        static void AssertConstrainedDelaunay(Points pts, ExactTriangulation2 tr, IEnumerable<int> vertices, int[] outer,
            List<(int, int)> constraints, bool delaunay)
        {
            var tris = tr.Triangles().ToList();
            var directed = new Dictionary<(int, int), int>();
            foreach (Index3i t in tris) {
                // counter-clockwise, never flat
                Assert.Equal(1, pts.Orient(t.a, t.b, t.c));
                for (int k = 0; k < 3; ++k) {
                    var e = (t[k], t[(k + 1) % 3]);
                    Assert.False(directed.ContainsKey(e), $"edge {e} twice");
                    directed[e] = t[(k + 2) % 3];
                }
            }
            // the triangles tile the outer triangle: twice the areas add up, and every edge is an inner edge (both
            // directions) or on the outer boundary
            Func<int, int, int, long> area2 = (a, b, c) =>
                (pts.P[b].x - pts.P[a].x) * (pts.P[c].y - pts.P[a].y) - (pts.P[b].y - pts.P[a].y) * (pts.P[c].x - pts.P[a].x);
            Assert.Equal(area2(outer[0], outer[1], outer[2]), tris.Sum(t => area2(t.a, t.b, t.c)));
            foreach (var e in directed.Keys)
                if (directed.ContainsKey((e.Item2, e.Item1)) == false)
                    Assert.True(pts.OnSegment(e.Item1, outer[0], outer[1]) && pts.OnSegment(e.Item2, outer[0], outer[1])
                        || pts.OnSegment(e.Item1, outer[1], outer[2]) && pts.OnSegment(e.Item2, outer[1], outer[2])
                        || pts.OnSegment(e.Item1, outer[2], outer[0]) && pts.OnSegment(e.Item2, outer[2], outer[0]), $"boundary edge {e} inside");
            // exactly the inserted points are vertices
            var used = new HashSet<int>(tris.SelectMany(t => new[] { t.a, t.b, t.c }));
            Assert.True(used.SetEquals(vertices), "vertices");
            // the constraints are edges
            var cset = new HashSet<(int, int)>();
            foreach (var (u, v) in constraints) {
                Assert.True(directed.ContainsKey((u, v)) || directed.ContainsKey((v, u)), $"constraint ({u}, {v}) missing");
                cset.Add((Math.Min(u, v), Math.Max(u, v)));
            }
            if (delaunay == false)
                return;
            // every inner edge that is not a constraint is locally Delaunay
            foreach (var kv in directed) {
                var (a, b) = kv.Key;
                int d;
                if (directed.TryGetValue((b, a), out d) == false || cset.Contains((Math.Min(a, b), Math.Max(a, b))))
                    continue;
                Assert.True(pts.InCircle(a, b, kv.Value, d) <= 0, $"edge ({a}, {b}) not Delaunay");
            }
        }

        // the outer triangle (0, 0), (n, 0), (0, n) and random grid points in it (closed: some on its edges, many on
        // common lines), random non-crossing constraints between them that pass through no other point
        static (Points, int[], List<int>, List<(int, int)>) RandomInput(int seed, int n, int count, int constraintCount)
        {
            var rnd = new Random(seed);
            var pts = new Points();
            int[] outer = { pts.Add(0, 0), pts.Add(n, 0), pts.Add(0, n) };
            var seen = new HashSet<(long, long)> { (0, 0), (n, 0), (0, n) };
            var inner = new List<int>();
            while (inner.Count < count) {
                long x = rnd.Next(n + 1), y = rnd.Next(n + 1 - (int)x);
                // a third on the outer edges
                switch (rnd.Next(9)) {
                    case 0: y = 0; break;
                    case 1: x = 0; break;
                    case 2: y = n - x; break;
                }
                if (seen.Add((x, y)))
                    inner.Add(pts.Add(x, y));
            }
            var all = outer.Concat(inner).ToList();
            var constraints = new List<(int, int)>();
            for (int tries = 0; constraints.Count < constraintCount && tries < 50 * constraintCount; ++tries) {
                int u = inner[rnd.Next(inner.Count)], v = inner[rnd.Next(inner.Count)];
                if (u == v) continue;
                if (all.Any(p => p != u && p != v && pts.OnSegment(p, u, v))) continue;
                if (constraints.Any(c => pts.Intersect(u, v, c.Item1, c.Item2))) continue;
                constraints.Add((u, v));
            }
            return (pts, outer, inner, constraints);
        }

        [Theory]
        [InlineData(1, 12, 20, 6)]
        [InlineData(2, 30, 80, 25)]
        [InlineData(3, 8, 25, 10)]          // dense: most points on common lines
        [InlineData(4, 1000, 200, 40)]
        public void RandomPointsAndConstraints_ConstrainedDelaunay(int seed, int n, int count, int constraintCount)
        {
            var (pts, outer, inner, constraints) = RandomInput(seed, n, count, constraintCount);
            Assert.True(constraints.Count >= constraintCount / 2, "too few constraints generated");
            var tr = pts.Triangulation(outer[0], outer[1], outer[2]);
            foreach (int p in inner)
                tr.InsertPoint(p);
            // inserting a point again changes nothing
            tr.InsertPoint(inner[0]);
            AssertConstrainedDelaunay(pts, tr, outer.Concat(inner), outer, new List<(int, int)>(), true);
            foreach (var (u, v) in constraints)
                tr.InsertConstraint(u, v);
            // a constraint twice, or of length zero, changes nothing
            tr.InsertConstraint(constraints[0].Item1, constraints[0].Item2);
            tr.InsertConstraint(inner[1], inner[1]);
            AssertConstrainedDelaunay(pts, tr, outer.Concat(inner), outer, constraints, false);
            tr.MakeDelaunay();
            AssertConstrainedDelaunay(pts, tr, outer.Concat(inner), outer, constraints, true);
        }

        [Fact]
        public void ConstraintAcrossManyEdges_Inserted()
        {
            // a fan of points above and below a long segment, which crosses all the edges between them
            var pts = new Points();
            int[] outer = { pts.Add(-100, -100), pts.Add(200, -100), pts.Add(-100, 200) };
            int u = pts.Add(-50, 0), v = pts.Add(50, 0);
            var inner = new List<int> { u, v };
            for (int i = -9; i <= 9; i += 2) {
                inner.Add(pts.Add(5 * i, 1 + (i + 9) % 3));
                inner.Add(pts.Add(5 * i + 1, -1 - (i + 9) % 4));
            }
            var tr = pts.Triangulation(outer[0], outer[1], outer[2]);
            foreach (int p in inner)
                tr.InsertPoint(p);
            var c = new List<(int, int)> { (u, v) };
            tr.InsertConstraint(u, v);
            tr.MakeDelaunay();
            AssertConstrainedDelaunay(pts, tr, outer.Concat(inner), outer, c, true);
            Assert.Equal(0, tr.LinearSearches);
        }

        // decimal in-circle for the large inputs below (exact: coordinate differences stay below 2^17, so every term is below 2^96)
        static Func<int, int, int, int, int> FastInCircle(Points pts) => (a, b, c, d) => {
            var (dx, dy) = pts.P[d];
            decimal[] r = new decimal[9];
            int[] ids = { a, b, c };
            for (int i = 0; i < 3; ++i) {
                decimal x = pts.P[ids[i]].x - dx, y = pts.P[ids[i]].y - dy;
                r[3 * i] = x; r[3 * i + 1] = y; r[3 * i + 2] = x * x + y * y;
            }
            decimal det = r[0] * (r[4] * r[8] - r[5] * r[7]) - r[1] * (r[3] * r[8] - r[5] * r[6]) + r[2] * (r[3] * r[7] - r[4] * r[6]);
            return det == 0 ? 0 : (det > 0 ? 1 : -1);
        };

        static (Points pts, int[] outer, List<int> inner) ZigZagColumns(int columns)
        {
            // two points per column, above and below the line y = 0, so a segment along y = 0 crosses at least one edge per gap
            var pts = new Points();
            int[] outer = { pts.Add(-10, -100), pts.Add(8 * columns + 100, -100), pts.Add(-10, 8 * columns + 100) };
            var inner = new List<int>();
            for (int i = 1; i <= columns; ++i) {
                inner.Add(pts.Add(4 * i, 1 + (i * 7) % 3));
                inner.Add(pts.Add(4 * i + 1, -1 - (i * 5) % 3));
            }
            return (pts, outer, inner);
        }

        [Fact]
        public void MakeDelaunay_MoreThan26000Triangles_Terminates()
        {
            // the guard limit of MakeDelaunay is 1000 + 100 * stack.Count * sqrt(stack.Count) with stack.Count = 3 * triangles:
            // in int arithmetic it wraps negative at about 26 000 triangles and valid input threw "do not terminate"
            var (pts, outer, inner) = ZigZagColumns(7000);
            var tr = new ExactTriangulation2(outer[0], outer[1], outer[2], pts.Orient, FastInCircle(pts));
            foreach (int p in inner)
                tr.InsertPoint(p);
            Assert.True(tr.Triangles().Count() > 26000);
            tr.MakeDelaunay();
            Assert.Equal(2 * inner.Count + 1, tr.Triangles().Count());
        }

        [Fact]
        public void ConstraintAcrossMoreThan6554Edges_Inserted()
        {
            // the guard limit of InsertConstraint is 100 + 50 * q * q: in int arithmetic it wraps negative at q = 6554
            // (4000 columns: the segment crosses about 8 000 edges, where 50 * q * q is negative in int arithmetic; beyond
            // q = 9 266 it wraps back to a positive number)
            const int Columns = 4000;
            var (pts, outer, inner) = ZigZagColumns(Columns);
            int u = pts.Add(0, 0), v = pts.Add(4 * Columns + 3, 0);
            var tr = new ExactTriangulation2(outer[0], outer[1], outer[2], pts.Orient, FastInCircle(pts));
            tr.InsertPoint(u); tr.InsertPoint(v);
            foreach (int p in inner)
                tr.InsertPoint(p);
            tr.InsertConstraint(u, v);
            // the constraint is an edge of the triangulation
            Assert.Contains(tr.Triangles(), t => (t.a == u || t.b == u || t.c == u) && (t.a == v || t.b == v || t.c == v));
        }

        static void AssertThrows(string reason, Action a)
        {
            var ex = Assert.Throws<InvalidOperationException>(a);
            Assert.Contains(reason, ex.Message);
        }

        [Fact]
        public void InvalidInput_Throws()
        {
            var pts = new Points();
            int[] outer = { pts.Add(0, 0), pts.Add(10, 0), pts.Add(0, 10) };
            int p = pts.Add(2, 2), q = pts.Add(6, 2), r = pts.Add(4, 2), s = pts.Add(4, 0), t = pts.Add(4, 5);
            int outside = pts.Add(8, 8), copy = pts.Add(2, 2), notInserted = pts.Add(1, 1);

            var tr = pts.Triangulation(outer[0], outer[1], outer[2]);
            AssertThrows("outside of the outer triangle", () => tr.InsertPoint(outside));
            tr.InsertPoint(p);
            AssertThrows("coincides with a vertex", () => tr.InsertPoint(copy));
            // (a corner of the outer triangle at another index)
            AssertThrows("coincides with a vertex", () => tr.InsertPoint(pts.Add(10, 0)));
            tr.InsertPoint(q); tr.InsertPoint(r); tr.InsertPoint(s); tr.InsertPoint(t);
            AssertThrows("endpoint is not a vertex", () => tr.InsertConstraint(p, notInserted));
            AssertThrows("endpoint is not a vertex", () => tr.InsertConstraint(notInserted, p));
            // through the point r
            AssertThrows("was not inserted", () => tr.InsertConstraint(p, q));
            // crossing a constraint (without r, which (s, t) would pass through)
            var tr2 = pts.Triangulation(outer[0], outer[1], outer[2]);
            foreach (int k in new[] { p, q, s, t }) tr2.InsertPoint(k);
            tr2.InsertConstraint(s, t);
            AssertThrows("constraint segments cross", () => tr2.InsertConstraint(p, q));
        }

        [Fact]
        public void EnsureDelaunay_SkipsWhenAlreadyDelaunay_AndFlipsAfterCrossingConstraint()
        {
            // Points arranged so a long diagonal constraint (u, v) crosses existing Delaunay edges and leaves a
            // non-Delaunay edge in the flipped cavity until EnsureDelaunay / MakeDelaunay runs.
            var pts = new Points();
            int[] outer = { pts.Add(-30, -30), pts.Add(120, -30), pts.Add(-30, 120) };
            int u = pts.Add(0, 20), v = pts.Add(40, 20);
            int topL = pts.Add(14, 38), topR = pts.Add(26, 38);
            int[] inner = {
                u, v, topL, topR,
                pts.Add(6, 21), pts.Add(6, 19),
                pts.Add(13, 22), pts.Add(13, 18),
                pts.Add(20, 24), pts.Add(20, 16),
                pts.Add(27, 22), pts.Add(27, 18),
                pts.Add(34, 21), pts.Add(34, 19)
            };

            int incircleCalls = 0;
            Func<int, int, int, int, int> countedInCircle = (a, b, c, d) => {
                incircleCalls++;
                return pts.InCircle(a, b, c, d);
            };

            var tr = new ExactTriangulation2(outer[0], outer[1], outer[2], pts.Orient, countedInCircle, inner.Length);
            var reference = new ExactTriangulation2(outer[0], outer[1], outer[2], pts.Orient, pts.InCircle, inner.Length);
            foreach (int p in inner) {
                tr.InsertPoint(p);
                reference.InsertPoint(p);
            }
            Assert.False(tr.NeedsDelaunay);
            int beforeEnsure = incircleCalls;
            tr.EnsureDelaunay();
            Assert.Equal(beforeEnsure, incircleCalls); // skipped redundant sweep
            reference.MakeDelaunay();
            Assert.Equal(reference.Triangles().ToList(), tr.Triangles().ToList());

            // Constraining an already-present Delaunay edge that does not cross (u, v) keeps NeedsDelaunay == false.
            tr.InsertConstraint(topL, topR);
            reference.InsertConstraint(topL, topR);
            Assert.False(tr.NeedsDelaunay);

            // Constraining (u, v) crosses edges and flips them, setting NeedsDelaunay == true.
            tr.InsertConstraint(u, v);
            reference.InsertConstraint(u, v);
            Assert.True(tr.NeedsDelaunay);
            List<Index3i> beforeFix = tr.Triangles().ToList();
            reference.MakeDelaunay();
            List<Index3i> refAfter = reference.Triangles().ToList();
            Assert.NotEqual(refAfter, beforeFix); // at least one Delaunay flip is needed after the crossing constraint

            tr.EnsureDelaunay();
            Assert.False(tr.NeedsDelaunay);
            Assert.Equal(refAfter, tr.Triangles().ToList());
            AssertConstrainedDelaunay(pts, tr, outer.Concat(inner), outer,
                new List<(int, int)> { (topL, topR), (u, v) }, delaunay: true);
        }

        [Fact]
        public void Reset_ReusesInstanceAcrossDirtyAndExceptionStates_BitIdenticalToFresh()
        {
            var reusable = new ExactTriangulation2();

            // Round 1: leave NeedsDelaunay == true, a constrained interior edge (du, dv), and LinearSearches > 0.
            var ptsDirty = new Points();
            int[] outerD = { ptsDirty.Add(-20, -20), ptsDirty.Add(60, -20), ptsDirty.Add(-20, 60) };
            int du = ptsDirty.Add(0, 10), dv = ptsDirty.Add(20, 10);
            int[] innerD = { du, dv, ptsDirty.Add(10, 11), ptsDirty.Add(10, 9), ptsDirty.Add(5, 12), ptsDirty.Add(15, 8) };
            int outsidePt = ptsDirty.Add(200, 200);
            reusable.Reset(outerD[0], outerD[1], outerD[2], ptsDirty.Orient, ptsDirty.InCircle);
            foreach (int p in innerD) reusable.InsertPoint(p);
            reusable.InsertConstraint(du, dv);
            Assert.True(reusable.NeedsDelaunay);
            Assert.Throws<InvalidOperationException>(() => reusable.InsertPoint(outsidePt));
            Assert.True(reusable.LinearSearches > 0);

            // Round 2: reuse point IDs (du, dv) = (3, 4) where edge (3, 4) is NOT constrained and MUST flip to Delaunay.
            // Kills omitting constrained.Clear(), LinearSearches = 0, and needDelaunay = false in Reset.
            var ptsFlip = new Points();
            int[] outerF = { ptsFlip.Add(-50, -50), ptsFlip.Add(150, -50), ptsFlip.Add(-50, 150) };
            // IDs 3 and 4 match du and dv from Round 1. Put (3, 4) as the long diagonal of a flat diamond, with 5 and 6
            // very close above and below it so (3, 4) is created first and then MUST flip to (5, 6).
            int p3 = ptsFlip.Add(0, 20), p4 = ptsFlip.Add(40, 20);
            Assert.Equal(du, p3);
            Assert.Equal(dv, p4);
            int p5 = ptsFlip.Add(20, 21), p6 = ptsFlip.Add(20, 19);
            reusable.Reset(outerF[0], outerF[1], outerF[2], ptsFlip.Orient, ptsFlip.InCircle);
            Assert.False(reusable.NeedsDelaunay);
            Assert.Equal(0, reusable.LinearSearches);
            var freshFlip = new ExactTriangulation2(outerF[0], outerF[1], outerF[2], ptsFlip.Orient, ptsFlip.InCircle);
            foreach (int p in new[] { p3, p4, p5, p6 }) {
                reusable.InsertPoint(p);
                freshFlip.InsertPoint(p);
            }
            Assert.Equal(freshFlip.Triangles().ToList(), reusable.Triangles().ToList());
            AssertConstrainedDelaunay(ptsFlip, reusable, outerF.Concat(new[] { p3, p4, p5, p6 }), outerF, new List<(int, int)>(), delaunay: true);

            // Round 3: exception thrown inside incircle mid-legalize leaves legalStack dirty; Reset must clear it.
            bool throwArmed = false;
            Func<int, int, int, int, int> throwingInCircle = (a, b, c, d) => {
                if (throwArmed) throw new InvalidOperationException("injected");
                return ptsFlip.InCircle(a, b, c, d);
            };
            reusable.Reset(outerF[0], outerF[1], outerF[2], ptsFlip.Orient, throwingInCircle);
            reusable.InsertPoint(p3);
            reusable.InsertPoint(p4);
            reusable.InsertPoint(p5);
            throwArmed = true;
            Assert.Throws<InvalidOperationException>(() => reusable.InsertPoint(p6));

            // Round 4: dense integer grid with many points landing on existing interior edges.
            // Comparing orient call trace and slot-for-slot triangles against fresh kills omitting rng reset and legalStack.Clear().
            var (ptsGrid, outerG, innerG, constraintsG) = RandomInput(seed: 3, n: 8, count: 25, constraintCount: 10);
            var traceR = new List<Index3i>();
            var traceF = new List<Index3i>();
            Func<int, int, int, int> orientR = (a, b, c) => { traceR.Add(new Index3i(a, b, c)); return ptsGrid.Orient(a, b, c); };
            Func<int, int, int, int> orientF = (a, b, c) => { traceF.Add(new Index3i(a, b, c)); return ptsGrid.Orient(a, b, c); };
            reusable.Reset(outerG[0], outerG[1], outerG[2], orientR, ptsGrid.InCircle);
            var freshGrid = new ExactTriangulation2(outerG[0], outerG[1], outerG[2], orientF, ptsGrid.InCircle);
            foreach (int p in innerG) {
                reusable.InsertPoint(p);
                freshGrid.InsertPoint(p);
            }
            foreach (var (u, v) in constraintsG) {
                reusable.InsertConstraint(u, v);
                freshGrid.InsertConstraint(u, v);
            }
            reusable.EnsureDelaunay();
            freshGrid.MakeDelaunay();
            Assert.Equal(traceF, traceR);
            Assert.Equal(freshGrid.LinearSearches, reusable.LinearSearches);
            Assert.Equal(freshGrid.TriangleSlotCount, reusable.TriangleSlotCount);
            for (int s = 0; s < freshGrid.TriangleSlotCount; ++s) {
                bool okF = freshGrid.TryGetTriangle(s, out Index3i fF);
                bool okR = reusable.TryGetTriangle(s, out Index3i fR);
                Assert.Equal(okF, okR);
                if (okF) Assert.Equal(fF, fR);
            }
        }

        [Fact]
        public void Legalize_GuardTrip_SetsNeedsDelaunayAndClearsStack_EnsureDelaunayRestores()
        {
            // Insert points so inserting pTrigger triggers multiple cascading Delaunay flips in legalize().
            // With LegalizeGuardForTests = 1, legalize stops early leaving edges on legalStack, sets NeedsDelaunay = true,
            // and clears legalStack so a later unrelated InsertPoint does not pop stale edges.
            var pts = new Points();
            int[] outer = { pts.Add(-50, -50), pts.Add(200, -50), pts.Add(-50, 200) };
            // Long thin corridor of points followed by a central point that invalidates multiple circumcircles at once.
            int[] basePts = {
                pts.Add(0, 20), pts.Add(40, 20),
                pts.Add(10, 21), pts.Add(10, 19),
                pts.Add(20, 22), pts.Add(20, 18),
                pts.Add(30, 21), pts.Add(30, 19)
            };
            int pTrigger = pts.Add(20, 20);
            int pFar = pts.Add(-30, 140);

            var tr = new ExactTriangulation2(outer[0], outer[1], outer[2], pts.Orient, pts.InCircle);
            var reference = new ExactTriangulation2(outer[0], outer[1], outer[2], pts.Orient, pts.InCircle);
            foreach (int p in basePts) {
                tr.InsertPoint(p);
                reference.InsertPoint(p);
            }
            Assert.False(tr.NeedsDelaunay);

            tr.LegalizeGuardForTests = 1;
            tr.InsertPoint(pTrigger);
            reference.InsertPoint(pTrigger);
            Assert.True(tr.NeedsDelaunay);
            List<Index3i> afterTrip = tr.Triangles().ToList();
            List<Index3i> refBeforeFar = reference.Triangles().ToList();
            Assert.NotEqual(refBeforeFar, afterTrip); // guard stopped before all flips completed

            // Restore guard and insert a far-away point whose local edges are already Delaunay:
            // if legalStack was NOT cleared on guard trip, the stale queued edges would be flipped here.
            tr.LegalizeGuardForTests = 10000;
            tr.InsertPoint(pFar);
            reference.InsertPoint(pFar);
            Assert.NotEqual(reference.Triangles().ToList(), tr.Triangles().ToList());

            tr.EnsureDelaunay();
            Assert.False(tr.NeedsDelaunay);
            AssertConstrainedDelaunay(pts, tr, outer.Concat(basePts).Concat(new[] { pTrigger, pFar }),
                outer, new List<(int, int)>(), delaunay: true);
        }
    }
}
