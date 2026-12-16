using System;
using System.Collections.Generic;
using System.Linq;
using Clipper2Lib;
// the addon's enums (since 2.0 its own types; Clipper2Lib has the same names)
using ClipType = g3.Clipper2.ClipType;
using EndType = g3.Clipper2.EndType;
using FillRule = g3.Clipper2.FillRule;
using JoinType = g3.Clipper2.JoinType;
using g3;
using g3.Clipper2;
using geometry3Sharp.Tests;
using Xunit;
using static geometry3Sharp.Clipper2.Tests.Oracle;
using V = g3.Clipper2.Vendored;

namespace geometry3Sharp.Clipper2.Tests
{
    /// <summary>
    /// FINDINGS item 5: a boolean of self-intersecting rings with exact degeneracies (a vertex on another edge) returned
    /// a region that neither input fills. Cause, in the vendored Clipper2 2.0.0 (Clipper.Engine.cs, DoSplitOp): a hole
    /// of an output path that touches the path at a vertex becomes a crossing once a nearby intersection point is
    /// rounded to the grid; FixSelfIntersects splits there, and DoSplitOp dropped the split-off triangle because its area
    /// has the other sign than the path's (taken for a figure-eight twist), which filled the hole. The fix keeps such a
    /// triangle as a path of its own if it lies inside the rest of the path.
    /// The oracle is the exact area of the region by its definition (ExactRegionArea: winding numbers, rational slabs),
    /// on the grid integers the adapter feeds to Clipper2; Clipper2 rounds its intersection points to the grid, so its
    /// area may differ from the exact one by rounding. Nonempty results use the output-perimeter allowance;
    /// only an empty result retains the input-boundary allowance for vanished regions.
    /// </summary>
    public class Clipper2DegenerateUnionTests
    {
        internal static bool Fill(FillRule rule, int w)
            => rule == FillRule.EvenOdd ? (w & 1) != 0 : rule == FillRule.NonZero ? w != 0 : rule == FillRule.Positive ? w > 0 : w < 0;

        internal static Func<int[], bool> Predicate(ClipType op, FillRule rule) => w => {
            bool a = Fill(rule, w[0]), b = Fill(rule, w[1]);
            return op == ClipType.Union ? a || b : op == ClipType.Intersection ? a && b : op == ClipType.Difference ? a && !b : a != b;
        };

        static (long x, long y)[] Grid(Path64 path) => path.Select(q => (q.X, q.Y)).ToArray();

        /// <summary>
        /// |result area - exact area| in grid units, and its rounding allowance. Nonempty output retains the
        /// original output-perimeter allowance, including conversion back to doubles. Only empty output gets
        /// an input-boundary allowance, because its vanished region has no returned perimeter.
        /// This area allowance is not a topology certificate. Recovery checks independently test the lost slivers.
        /// </summary>
        internal static (double error, double slack, Clipper2Result result) Check(ClipType op, FillRule rule, Polygon2d a, Polygon2d b, Random samples = null)
        {
            Clipper2Result r = Clipper2Polygons.BooleanPaths(op, new[] { a }, new[] { b }, new Clipper2Options { FillRule = rule });
            return CheckResult(op, rule, a, b, r, samples);
        }

        // Also accepts deliberately wrong results, so negative controls exercise the actual oracle.
        internal static (double error, double slack, Clipper2Result result) CheckResult(ClipType op, FillRule rule,
            Polygon2d a, Polygon2d b, Clipper2Result r, Random samples = null)
        {
            Assert.True(r.Ok, r.ToString());
            // well-formed: orientation, holes inside their outer ring, no two result polygons overlap (a hole put at the
            // wrong level of the tree comes out as an extra outer polygon on top of its holder)
            var box = new AxisAlignedBox2d(a.Bounds); box.Contain(b.Bounds);
            CheckWellFormed(r, samples == null ? null : Samples(samples, box, 64).ToList());
            ClipperFrame f = r.Frame;
            double exact = ExactRegionArea.Area(new[] { new[] { Grid(f.ToPath64(a)) }, new[] { Grid(f.ToPath64(b)) } }, Predicate(op, rule));
            double area = 0, perimeter = 0;
            foreach (GeneralPolygon2d g in r.Polygons)
                foreach (Polygon2d ring in new[] { g.Outer }.Concat(g.Holes)) {
                    Path64 p = f.ToPath64(ring);
                    double ringArea = Math.Abs(Clipper.Area(p));
                    area += ring == g.Outer ? ringArea : -ringArea;
                    for (int i = 0; i < p.Count; ++i) {
                        Point64 s = p[i], t = p[(i + 1) % p.Count];
                        perimeter += Math.Sqrt((double)(t.X - s.X) * (t.X - s.X) + (double)(t.Y - s.Y) * (t.Y - s.Y));
                    }
                }
            double far = r.Polygons.SelectMany(g => new[] { g.Outer }.Concat(g.Holes)).SelectMany(q => q.Vertices)
                .Select(v => Math.Max(Math.Abs(v.x), Math.Abs(v.y))).DefaultIfEmpty(0).Max();
            double inputBoundary = 0;
            if (r.Polygons.Count == 0) {
                foreach (Path64 path in new[] { f.ToPath64(a), f.ToPath64(b) })
                    for (int i = 0; i < path.Count; ++i) {
                        Point64 u = path[i], v = path[(i + 1) % path.Count];
                        inputBoundary += Math.Abs((double)v.X - u.X) + Math.Abs((double)v.Y - u.Y);
                    }
            }
            double backRounding = Ulp(far) * f.Scale;
            return (Math.Abs(area - exact), inputBoundary + perimeter * (1 + 2 * backRounding) + 1, r);
        }

        static Polygon2d Lattice(Random rand, int n, int range)
            => new Polygon2d(Enumerable.Range(0, n).Select(_ => new Vector2d(rand.Next(-range, range + 1), rand.Next(-range, range + 1))));

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AreaAllowance_RejectsDroppedCompactRegion(bool empty)
        {
            Polygon2d Square(double x, double side) => Ring(x, 0, x + side, 0, x + side, side, x, side);
            // Empty: area 81 is just above input perimeter 72 + 1.
            // Nonempty: losing a 64x64 square costs 4096, just above returned perimeter 4000 + 1.
            // Unconditionally adding the input perimeter would incorrectly accept the nonempty loss.
            var a = Square(0, empty ? 9 : 1000);
            var b = empty ? Square(0, 9) : Square(2000, 64);
            var wrong = new Clipper2Result { Status = Clipper2Status.Success, Frame = new ClipperFrame(Vector2d.Zero, 1) };
            if (!empty) wrong.Polygons.Add(new GeneralPolygon2d(a));
            var check = CheckResult(ClipType.Union, FillRule.NonZero, a, b, wrong);
            Assert.True(check.error > check.slack, "oracle must reject a dropped compact region just above its allowance");
            Assert.Equal(empty ? 73d : 4001d, check.slack, 8);
            Assert.Equal(empty ? 81 : 4096, check.error);
        }

        // ---- the oracle ----

        [Fact]
        public void ExactRegionArea_KnownRegions()
        {
            (long, long)[] R(params long[] c) => Enumerable.Range(0, c.Length / 2).Select(i => (c[2 * i], c[2 * i + 1])).ToArray();
            var square = R(0, 0, 4, 0, 4, 4, 0, 4);
            var bowtie = R(0, 0, 2, 2, 2, 0, 0, 2);   // two lobes of winding -1 and +1, area 1 each
            var inner = R(1, 1, 1, 3, 3, 3, 3, 1);    // clockwise
            Func<int[], bool> any = w => w[0] != 0, pos = w => w[0] > 0, neg = w => w[0] < 0, odd = w => (w[0] & 1) != 0;
            Assert.Equal(16, ExactRegionArea.Area(new[] { new[] { square } }, any));
            Assert.Equal(16, ExactRegionArea.Area(new[] { new[] { square } }, pos));
            Assert.Equal(0, ExactRegionArea.Area(new[] { new[] { square } }, neg));
            Assert.Equal(2, ExactRegionArea.Area(new[] { new[] { bowtie } }, any));
            Assert.Equal(1, ExactRegionArea.Area(new[] { new[] { bowtie } }, pos));
            Assert.Equal(1, ExactRegionArea.Area(new[] { new[] { bowtie } }, neg));
            Assert.Equal(12, ExactRegionArea.Area(new[] { new[] { square, inner } }, any));
            Assert.Equal(12, ExactRegionArea.Area(new[] { new[] { square, inner } }, odd));
            var twice = R(0, 0, 4, 0, 4, 4, 0, 4, 0, 0, 4, 0, 4, 4, 0, 4);   // around twice: winding 2
            Assert.Equal(0, ExactRegionArea.Area(new[] { new[] { twice } }, odd));
            Assert.Equal(16, ExactRegionArea.Area(new[] { new[] { twice } }, w => w[0] == 2));
            // two operands, and a crossing at a rational point: triangles (0,0) (6,0) (0,6) and (0,0) (6,0) (6,6) meet in
            // (3,3); their union is 18 + 18 - 9
            var t1 = R(0, 0, 6, 0, 0, 6);
            var t2 = R(0, 0, 6, 0, 6, 6);
            Assert.Equal(27, ExactRegionArea.Area(new[] { new[] { t1 }, new[] { t2 } }, w => w[0] != 0 || w[1] != 0));
            Assert.Equal(9, ExactRegionArea.Area(new[] { new[] { t1 }, new[] { t2 } }, w => w[0] != 0 && w[1] != 0));
            // rational crossings of a self-intersecting ring against winding samples (Oracle.Winding, sharing no code)
            var star = R(0, 0, 7, 3, 1, 5, 5, -2, 4, 6);
            var ring = new Polygon2d(star.Select(p => new Vector2d(p.Item1, p.Item2)));
            int inside = 0, n = 400;
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j)
                    if (Winding(ring, new Vector2d(0 + 7.0 * (i + 0.5) / n, -2 + 8.0 * (j + 0.5) / n)) != 0) ++inside;
            double sampled = 56.0 * inside / (n * n), area = ExactRegionArea.Area(new[] { new[] { star } }, any);
            Assert.True(Math.Abs(sampled - area) < 0.2, sampled + " sampled, " + area + " exact");
        }

        // ---- the defect ----

        [Fact]
        public void TouchingHole_IsKept()
        {
            // the smallest case of the campaign: a vertex of A, (-2, 0), lies on an edge of B; the triangle
            // (-3.09, -2.73) (-2, 0) (-1.45, -0.44) of winding 0 in both is a hole of the union, which was filled
            Polygon2d a = Ring(2, -2, -2, 0, 3, -4, 1, 3, -4, -4);
            Polygon2d b = Ring(-1, 2, -4, 0, -3, -3, -1, 3);
            var (error, slack, r) = Check(ClipType.Union, FillRule.NonZero, a, b);
            Assert.True(error <= slack, "area off by " + error + " grid units, more than the rounding " + slack);
            CheckWellFormed(r);
            // (since the port of PolyClipping/Clipper2 f774daf the engine rounds the intersection points, and this hole no
            // longer comes out as a split-off triangle but inside an outer ring that touches itself: the region is the same;
            // the fix itself is pinned by TouchingHole_IsKept_At2To50 below)
            double exact = ExactRegionArea.Area(new[] { new[] { Grid(R64(a)) }, new[] { Grid(R64(b)) } }, w => w[0] != 0 || w[1] != 0);
            Assert.True(Math.Abs(exact - r.Area) < 1e-7, r.Area + " against " + exact);   // 23.6474; 24.4246 before the fix
            // a point of the hole is outside the result
            Assert.Equal(0, ResultCount(r.Polygons, new Vector2d(-2.05, -0.6)));
            Assert.Equal(1, ResultCount(r.Polygons, new Vector2d(-2.3, -0.6)));
        }

        static Path64 R64(Polygon2d p) => new Path64(p.Vertices.Select(v => new Point64((long)v.x, (long)v.y)));

        [Fact]
        public void TouchingHole_IsKept_InTheEngine()
        {
            // the same on the vendored engine directly, flat paths and PolyTree (the hole was a path of its own before the
            // port of f774daf, see above)
            V.Path64 P(params long[] c) => new V.Path64(Enumerable.Range(0, c.Length / 2).Select(i => new V.Point64(c[2 * i] << 20, c[2 * i + 1] << 20)));
            var clipper = new V.Clipper64();
            clipper.AddSubject(P(2, -2, -2, 0, 3, -4, 1, 3, -4, -4));
            clipper.AddClip(P(-1, 2, -4, 0, -3, -3, -1, 3));
            var flat = new V.Paths64();
            Assert.True(clipper.Execute(V.ClipType.Union, V.FillRule.NonZero, flat));
            var tree = new V.PolyTree64();
            Assert.True(clipper.Execute(V.ClipType.Union, V.FillRule.NonZero, tree));
            double scale = Math.Pow(2, 40);
            Assert.True(Math.Abs(tree.Area() / scale - 23.647358369184996) < 1e-4, (tree.Area() / scale).ToString());   // 24.4246 before
            Assert.Equal(flat.Sum(p => V.Clipper.Area(p)), tree.Area());
        }

        [Fact]
        public void TouchingHole_IsKept_At2To50()
        {
            // since the port of f774daf the smallest case that still needs the fix (shrunk from random 6- and 16-gons on
            // -2..2 times 2^50, the adapter's largest grid): Xor Negative, exact 16/3; 5.5 with the triangle dropped
            V.Path64 P(params long[] c) => new V.Path64(Enumerable.Range(0, c.Length / 2).Select(i => new V.Point64(c[2 * i] << 50, c[2 * i + 1] << 50)));
            var clipper = new V.Clipper64();
            clipper.AddSubject(P(2, 2, -1, 0, 2, -2));
            clipper.AddClip(P(-1, -1, -2, 1, 0, 2, 2, -1, -2, 1, 0, 1, -1, 0, 0, 0));
            var flat = new V.Paths64();
            Assert.True(clipper.Execute(V.ClipType.Xor, V.FillRule.Negative, flat));
            Assert.True(Math.Abs(flat.Sum(p => V.Clipper.Area(p)) / Math.Pow(2, 100) - 16.0 / 3) < 1e-9);
        }

        [Fact]
        public void KeptHole_IsNestedUnderItsPath_OnALattice()
        {
            // since the port of f774daf the input of KeptHole_IsNestedUnderItsPath no longer keeps a hole; this one does
            // (found by a search, a lattice of step 2 grid units): the Union NonZero keeps the triangle (-2,1) (-2.5,-2)
            // (-3.5,2.5) as a hole, and the PolyTree must nest it under its path (with its path's owner it came out as a
            // negative path at the top level)
            V.Path64 P(params long[] c) => new V.Path64(Enumerable.Range(0, c.Length / 2).Select(i => new V.Point64(2 * c[2 * i], 2 * c[2 * i + 1])));
            var clipper = new V.Clipper64();
            clipper.AddSubject(P(-4, 4, -2, -4, -3, -3));
            clipper.AddClip(P(0, 0, -4, 3, -2, 1, -3, -4));
            var tree = new V.PolyTree64();
            Assert.True(clipper.Execute(V.ClipType.Union, V.FillRule.NonZero, tree));
            Assert.Equal(1, tree.Count);
            var outer = (V.PolyPath64)tree.Child(0);
            Assert.True(V.Clipper.Area(outer.Polygon!) > 0);
            Assert.Equal(1, outer.Count);
            Assert.True(outer.Child(0).IsHole);
            Assert.Equal(-2.625 * 4, V.Clipper.Area(outer.Child(0).Polygon!));
            var a = new[] { (-8L, 8L), (-4L, -8L), (-6L, -6L) };
            var b = new[] { (0L, 0L), (-8L, 6L), (-4L, 2L), (-6L, -8L) };
            double exact = ExactRegionArea.Area(new[] { new[] { a }, new[] { b } }, w => w[0] != 0 || w[1] != 0);
            Assert.True(Math.Abs(tree.Area() - exact) <= 20, tree.Area() + " against " + exact);   // within the rounding
        }

        [Fact]
        public void KeptHole_IsNestedUnderItsPath()
        {
            // found in the review of the fix: the kept triangle (0,1) (-1.667,-0.667) (-2,0) was given its path's owner, so the
            // PolyTree put it beside its path; the adapter then turned it into a filled outer polygon on top of its holder
            // (area 10.7166, overlapping polygons; 9.8832 with the hole filled before the fix; exact 9.0499)
            Polygon2d a = Ring(3, 4, 1, -3, 3, -3, -2, -1, -1, -3, -3, 2, 0, -4, 1, 0, -4, -3, 0, 1, 4, 3, -2, 0);
            Polygon2d b = Ring(-1, -1, -3, -4, 1, -4, 4, 0, -3, 3, -4, -3, 1, -3, -3, -3, -2, -3, 1, 3, -1, -3, -4, 0);
            var (error, slack, r) = Check(ClipType.Intersection, FillRule.NonZero, a, b, new Random(1));
            Assert.True(error <= slack, "area off by " + error + " grid units, more than the rounding " + slack);
            var hole = new Vector2d((0 - 1.6666667 - 2) / 3, (1 - 0.6666667 + 0) / 3);   // the triangle's centroid
            Assert.Equal(0, ResultCount(r.Polygons, hole));
            Assert.True(ResultCount(r.Polygons, new Vector2d(-1.205, 0.279)) <= 1);
            // the engine's tree: every hole node has negative area, every outer node positive
            V.Path64 P(Polygon2d p) => new V.Path64(p.Vertices.Select(v => new V.Point64((long)v.x << 20, (long)v.y << 20)));
            var clipper = new V.Clipper64();
            clipper.AddSubject(P(a));
            clipper.AddClip(P(b));
            var tree = new V.PolyTree64();
            Assert.True(clipper.Execute(V.ClipType.Intersection, V.FillRule.NonZero, tree));
            void Walk(V.PolyPath64 node)
            {
                for (int i = 0; i < node.Count; ++i) {
                    V.PolyPath64 child = node.Child(i);
                    Assert.True(child.IsHole == (V.Clipper.Area(child.Polygon) < 0), "tree node of area " + V.Clipper.Area(child.Polygon) + " with IsHole " + child.IsHole);
                    Walk(child);
                }
            }
            Walk(tree);
        }

        [Fact]
        public void FindingsRepro_UnionIsExact()
        {
            // the repro of FINDINGS item 5 (coordinates k / 256), at the default precision of 40 bits, where it failed
            Polygon2d a = Ring(0, 0, 0.125, 0, 0.125, 0.125, 0, 0.125, 0.5703125, 0.5703125, 0.6953125, 0.5703125, 0.125, 0.125, 0, 0.125);
            Polygon2d b = Ring(0.33984375, 0.08984375, -0.58984375, -0.58984375, 0.22265625, 0.21484375, 0.48828125, -0.02734375, 0.21484375, 0.08984375, 0.78515625, 0.66015625);
            var (error, slack, r) = Check(ClipType.Union, FillRule.NonZero, a, b);
            Assert.True(error <= slack, "area off by " + error + " grid units, more than the rounding " + slack);
            CheckWellFormed(r);
            // the probe point of the finding: filled by neither input, so not by the union
            var p = new Vector2d(0.25463542, 0.20286458);
            Assert.Equal(0, Winding(a, p));
            Assert.Equal(0, Winding(b, p));
            Assert.Equal(0, ResultCount(r.Polygons, p));
        }

        [Theory]
        [InlineData(FillRule.NonZero, 0)]
        [InlineData(FillRule.NonZero, 1)]
        [InlineData(FillRule.EvenOdd, 0)]
        [InlineData(FillRule.EvenOdd, 1)]
        public void RandomDegenerateRings_UnionIsExact(FillRule rule, int half)
        {
            // 16-gons on the lattice -4..4: many vertices on other edges and collinear overlaps; 600 pairs split into
            // two 300-pair halves (identical RNG sequence) so each test case stays well under the 5 s CI limit.
            // Before the fix 2 to 5 of each 600 were off (0.04 to 4 percent of the area)
            var rand = new Random(rule == FillRule.NonZero ? 41 : 42);
            var failures = new List<string>();
            int lo = half * 300, hi = lo + 300;
            for (int i = 0; i < 600; ++i) {
                Polygon2d a = Lattice(rand, 16, 4), b = Lattice(rand, 16, 4);
                if (i < lo || i >= hi) continue;
                var (error, slack, _) = Check(ClipType.Union, rule, a, b, rand);
                if (error > slack)
                    failures.Add("pair " + i + ": off by " + error + " grid units");
            }
            Assert.True(failures.Count == 0, string.Join("; ", failures));
        }

        [Theory]
        [InlineData(ClipType.Intersection, 0)]
        [InlineData(ClipType.Intersection, 1)]
        [InlineData(ClipType.Difference, 0)]
        [InlineData(ClipType.Difference, 1)]
        [InlineData(ClipType.Xor, 0)]
        [InlineData(ClipType.Xor, 1)]
        public void RandomDegenerateRings_OtherOperations(ClipType op, int half)
        {
            // the fix acts in the output cleanup shared by all operations: 100 pairs of 12-gons, every fill rule,
            // split into two 50-pair halves (identical RNG sequence) to stay well under the 5 s CI limit.
            var rand = new Random(43 + (int)op);
            var failures = new List<string>();
            int lo = half * 50, hi = lo + 50;
            for (int i = 0; i < 100; ++i) {
                Polygon2d a = Lattice(rand, 12, 4), b = Lattice(rand, 12, 4);
                if (i < lo || i >= hi) continue;
                foreach (FillRule rule in new[] { FillRule.EvenOdd, FillRule.NonZero, FillRule.Positive, FillRule.Negative }) {
                    var (error, slack, _) = Check(op, rule, a, b, rand);
                    if (error > slack)
                        failures.Add(rule + " pair " + i + ": off by " + error + " grid units");
                }
            }
            Assert.True(failures.Count == 0, string.Join("; ", failures));
        }

        // ---- invariance ----

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void TouchingHole_UnderSimilarity(string name)
        {
            // What is invariant: Clipper2 computes on the grid integers of the adapter's frame. A power-of-two scale gives
            // the same integers, so the same result, scaled, bit for bit. Any other similarity gives other integers (the
            // touch of the hole is then no longer exact in general), so the claim is the area: exact for the snapped input,
            // up to the grid rounding, and the area of the unmapped result up to that rounding.
            Similarity s = Similarity.ByName(name);
            Polygon2d a = Ring(2, -2, -2, 0, 3, -4, 1, 3, -4, -4);
            Polygon2d b = Ring(-1, 2, -4, 0, -3, -3, -1, 3);
            Polygon2d Map(Polygon2d p) => new Polygon2d(p.Vertices.Select(s.Apply2d));
            var (_, _, plain) = Check(ClipType.Union, FillRule.NonZero, a, b);
            var (error, slack, mapped) = Check(ClipType.Union, FillRule.NonZero, Map(a), Map(b));
            Assert.True(error <= slack, name + ": area off by " + error + " grid units, more than the rounding " + slack);
            CheckWellFormed(mapped);
            double rounding = slack / (mapped.Frame.Scale * mapped.Frame.Scale);   // in mapped units
            Assert.True(Math.Abs(mapped.Area - s.Scale * s.Scale * plain.Area) <= rounding + 1e-9 * s.Scale * s.Scale * plain.Area,
                name + ": area " + mapped.Area + " against " + s.Scale * s.Scale * plain.Area);
            if (s.Angle2d == 0 && s.Translation.x == 0 && s.Translation.y == 0 && IsPowerOfTwo(s.Scale)) {
                Assert.Equal(plain.Polygons.Count, mapped.Polygons.Count);
                for (int i = 0; i < plain.Polygons.Count; ++i) {
                    var p = plain.Polygons[i]; var m = mapped.Polygons[i];
                    Assert.Equal(p.Holes.Count, m.Holes.Count);
                    foreach (var (rp, rm) in new[] { p.Outer }.Concat(p.Holes).Zip(new[] { m.Outer }.Concat(m.Holes), (x, y) => (x, y)))
                        Assert.Equal(rp.Vertices.Select(v => s.Scale * v), rm.Vertices);
                }
            }
        }

        static double Ulp(double x) => BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(x) + 1) - x;

        internal static bool IsPowerOfTwo(double x)
        {
            long bits = BitConverter.DoubleToInt64Bits(x);
            return x > 0 && (bits & 0xFFFFFFFFFFFFFL) == 0;
        }
    }
}
