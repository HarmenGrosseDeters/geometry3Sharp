using System;
using System.Collections.Generic;
using System.Threading;
using g3;
using gs;
using Xunit;
using Check = gs.SolidBooleanPipeline.ResultCheck;
using Number = gs.SolidBooleanPipeline.ResultCheck.WindingNumber;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The check of a result takes a fast sum with a proven bound for the winding number of a file with many open edges (#1786, a pair of 105000 and 112000 triangles ran into 300 s): every answer must be
    /// the one of the full sum
    /// </summary>
    public class SolidBooleanPipelineResultCheckWindingTests
    {
        const int Never = int.MaxValue;

        static DMesh3 Ball(Vector3d center, double radius, int rows)
        {
            var g = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = rows };
            DMesh3 m = g.Generate().MakeDMesh();
            MeshTransforms.Translate(m, center);
            return m;
        }

        // every triangle by itself and shrunk a little about its centre, so that no edge of it matches another; it encloses the ball by the sum of its triangles only
        static void AddLoose(DMesh3 to, DMesh3 m, double shrink = 1e-3)
        {
            foreach (int t in m.TriangleIndices()) {
                Vector3d c = m.GetTriCentroid(t);
                Index3i v = m.GetTriangle(t);
                Func<int, int> add = i => to.AppendVertex(c + (1 - shrink) * (m.GetVertex(i) - c));
                to.AppendTriangle(add(v.a), add(v.b), add(v.c));
            }
        }

        static DMesh3 Loose(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                AddLoose(m, p);
            return m;
        }

        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                MeshEditor.Append(m, p);
            return m;
        }

        static int Side(double w) { return Math.Abs(w) >= 0.5 ? Math.Sign(w) : 0; }
        static bool Clear(double w) { return Math.Abs(w - Math.Round(w)) <= Number.ClearDistance; }

        // a ball in a ball in the same direction (2 inside), and one the other way around (0 inside)
        static DMesh3 Nested()
        {
            DMesh3 turned = Ball(new Vector3d(5, 0.2, 0.1), 1, 14);
            turned.ReverseOrientation();
            return Loose(Ball(Vector3d.Zero, 2, 16), Ball(new Vector3d(0.3, 0.1, 0.2), 1, 14), Ball(new Vector3d(5, 0, 0), 2, 16), turned);
        }

        static IEnumerable<Vector3d> Points(DMesh3 m, int n)
        {
            var rnd = new Random(7);
            AxisAlignedBox3d b = m.CachedBounds;
            b.Expand(0.2 * b.MaxDim);
            for (int i = 0; i < n; ++i)
                yield return b.Min + new Vector3d(rnd.NextDouble() * b.Width, rnd.NextDouble() * b.Height, rnd.NextDouble() * b.Depth);
        }

        [Fact]
        public void EveryComparisonIsTheOneOfTheFullSum()
        {
            DMesh3 m = Nested();
            var w = new Number(m);
            Assert.True(w.Fast);
            int fast = 0, all = 0;
            var seen = new HashSet<int>();
            foreach (Vector3d p in Points(m, 1500)) {
                double full = w.Exact(p), half = w.At(p, false, out double halfBound), clear = w.At(p, true, out double clearBound);
                Assert.True(Math.Abs(half - full) <= halfBound + 1e-12, $"{half} {full} {halfBound}");
                Assert.True(Math.Abs(clear - full) <= clearBound + 1e-12, $"{clear} {full} {clearBound}");
                Assert.Equal(Math.Abs(full) >= 0.5, Math.Abs(half) >= 0.5);
                Assert.Equal(Side(full), Side(clear));
                Assert.Equal(Clear(full), Clear(clear));
                seen.Add((int)Math.Round(full));
                all++;
                fast += halfBound > 0 ? 1 : 0;
            }
            Assert.True(seen.Contains(0) && seen.Contains(1) && seen.Contains(2));
            // (else the check is as slow as before)
            Assert.True(fast > 0.9 * all, $"{fast} of {all}");
        }

        static int SideOf(double w, double low, double high) { return w > high ? 1 : w < low ? -1 : 0; }

        // the corners and centres of some triangles, points beside them, and points anywhere
        static IEnumerable<Vector3d> PointsOnAndAround(DMesh3 m, double size)
        {
            foreach (int t in m.TriangleIndices()) {
                if (t % 41 != 0)
                    continue;
                yield return m.GetVertex(m.GetTriangle(t).a);
                yield return m.GetTriCentroid(t);
                yield return m.GetTriCentroid(t) + 1e-3 * size * m.GetTriNormal(t);
                yield return m.GetTriCentroid(t) - 1e-3 * size * m.GetTriNormal(t);
            }
            foreach (Vector3d p in Points(m, 400))
                yield return p;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SideIsTheOneOfTheFullSum_LooseTrianglesAndAnOpenSurface(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 open = Ball(Vector3d.Zero, 2, 24);
            // (a checkerboard of holes in the lower half: a long boundary, but fewer open edges than triangles)
            foreach (int t in new List<int>(open.TriangleIndices()))
                if (open.GetTriCentroid(t).z < 0 && t % 5 == 0)
                    open.RemoveTriangle(t);
            foreach (DMesh3 scene in new[] { Nested(), Cup(Vector3d.Zero), open }) {
                DMesh3 m = Invariance.Transformed(scene, s);
                var w = new Number(m);
                Assert.Equal(scene != open, w.Fast);
                Assert.Equal(scene != open, new DMeshAABBTree3(m, true).GetExactWindingCache().UseDirectSum);
                var seen = new HashSet<int>();
                int all = 0;
                Number.FullSumsOfSide = 0;
                foreach (Vector3d p in PointsOnAndAround(m, m.CachedBounds.MaxDim)) {
                    int side = SideOf(w.Exact(p), 0.25, 0.75);
                    Assert.Equal(side, w.Side(p, 0.25, 0.75));
                    seen.Add(side);
                    ++all;
                }
                Assert.True(seen.Contains(-1) && seen.Contains(0) && seen.Contains(1), name);
                // (else it is as slow as the full sum)
                Assert.True(Number.FullSumsOfSide < 0.35 * all, $"{Number.FullSumsOfSide} of {all}");
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void IsAtLeast_AsTheFullSum_InBothDirections(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 reversed = Nested();
            reversed.ReverseOrientation();
            foreach (DMesh3 scene in new[] { Nested(), Cup(Vector3d.Zero), reversed }) {
                DMesh3 m = Invariance.Transformed(scene, s);
                var w = new Number(m);
                Assert.True(w.Fast);
                int all = 0, yes = 0, turned = 0;
                Number.FullSumsOfSide = 0;
                foreach (Vector3d p in PointsOnAndAround(m, m.CachedBounds.MaxDim)) {
                    double full = w.Exact(p);
                    bool at = w.IsAtLeast(p, 0.75);
                    Assert.Equal(Math.Abs(full) >= 0.75, at);
                    ++all;
                    yes += at ? 1 : 0;
                    turned += at && full < 0 ? 1 : 0;
                }
                Assert.True(yes > 50 && yes < all - 50, $"{yes} of {all}");
                Assert.Equal(scene == reversed ? yes : 0, turned);
                // (else it is as slow as the full sum)
                Assert.True(Number.FullSumsOfSide < 0.35 * all, $"{Number.FullSumsOfSide} of {all}");
            }
        }

        [Fact]
        public void IsAtLeast_NextToTheLimitAndAtIt()
        {
            DMesh3 cup = Cup(Vector3d.Zero), other = new DMesh3(cup);
            other.ReverseOrientation();
            foreach (DMesh3 m in new[] { cup, other }) {
                var w = new Number(m);
                int found = 0;
                foreach ((Vector3d a, Vector3d b) in Across(40))
                    if (Border(a, b, x => Math.Abs(w.Exact(x)) > 0.75, out Vector3d p, out Vector3d q)) {
                        ++found;
                        foreach (Vector3d x in new[] { p, q, p + 1e-6 * (a - b), q - 1e-6 * (a - b), p + 1e-3 * (a - b), q - 1e-3 * (a - b) }) {
                            double full = Math.Abs(w.Exact(x));
                            Assert.Equal(full >= 0.75, w.IsAtLeast(x, 0.75));
                            Assert.True(w.IsAtLeast(x, full));
                            Assert.False(w.IsAtLeast(x, full * (1 + 1e-15)));
                        }
                    }
                Assert.True(found > 20, $"{found}");
            }
            Assert.False(new Number(new DMesh3()).IsAtLeast(Vector3d.Zero, 0.75));
        }

        // in the plane of a large triangle, close beside its edge: the two sums round its term differently, by up to ten times the bound of the fast one
        [Fact]
        public void IsAtLeast_InThePlaneOfATriangle()
        {
            var random = new Random(5);
            const int size = 1 << 22;
            Func<double, Vector3d> any = r => new Vector3d(Math.Round(r * (2 * random.NextDouble() - 1)), Math.Round(r * (2 * random.NextDouble() - 1)), Math.Round(r * (2 * random.NextDouble() - 1)));
            int asked = 0;
            for (int k = 0; k < 40; ++k) {
                Vector3d a = any(1 << 26), u = any(1000), v = any(1000), far = (1 << 30) * u.Cross(v).Normalized;
                var m = new DMesh3();
                m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(a + size * u), m.AppendVertex(a + size * v));
                // (the fast sum is asked from 65 triangles on: small ones, far away)
                for (int t = 0; t < 70; ++t) {
                    Vector3d at = a + random.Next(1, size) * u + random.Next(1, size) * v + far;
                    m.AppendTriangle(m.AppendVertex(at), m.AppendVertex(at + 8 * u), m.AppendVertex(at + 8 * v));
                }
                var w = new Number(m, 1);
                Assert.True(w.Fast);
                for (int q = 0; q < 250; ++q) {
                    Vector3d p = a + random.Next(1, size) * u - random.Next(1, 20) * v;
                    double full = Math.Abs(w.Exact(p));
                    if (full == 0)
                        continue;
                    ++asked;
                    Assert.True(w.IsAtLeast(p, full), $"{k} {q} {full:R}");
                    Assert.False(w.IsAtLeast(p, full * (1 + 1e-15)), $"{k} {q} {full:R}");
                }
            }
            Assert.True(asked > 5000, asked.ToString());
        }

        [Fact]
        public void SideNextToALimit_IsTheOneOfTheFullSum()
        {
            var w = new Number(Cup(Vector3d.Zero));
            int found = 0;
            foreach ((Vector3d a, Vector3d b) in Across(40))
                foreach (double limit in new[] { 0.25, 0.75 })
                    if (Border(a, b, x => w.Exact(x) > limit, out Vector3d p, out Vector3d q)) {
                        ++found;
                        foreach (Vector3d x in new[] { p, q, p + 1e-6 * (a - b), q - 1e-6 * (a - b), p + 1e-3 * (a - b), q - 1e-3 * (a - b) })
                            Assert.Equal(SideOf(w.Exact(x), 0.25, 0.75), w.Side(x, 0.25, 0.75));
                    }
            Assert.True(found > 40, $"{found}");
        }

        [Fact]
        public void AtTheLimitItself_NeitherAboveNorBelow()
        {
            DMesh3 m = Ball(Vector3d.Zero, 1, 6);
            var w = new Number(m);
            Vector3d inside = new Vector3d(0.01, 0.02, 0.03);
            Assert.Equal(1.0, w.Exact(inside));
            Assert.Equal(0, w.Side(inside, 1.0, 1.0));
            Assert.Equal(1, w.Side(inside, 0.5, 0.75));
            Assert.Equal(-1, w.Side(new Vector3d(5, 0, 0), 0.25, 0.75));
            Assert.Equal(-1, new Number(new DMesh3()).Side(inside, 0.25, 0.75));
            // (the same where every triangle has a term)
            var loose = new Number(Loose(Ball(Vector3d.Zero, 1, 6)));
            double at = loose.Exact(inside);
            Assert.InRange(at, 0.9, 1.0);
            Assert.Equal(0, loose.Side(inside, at, at));
        }

        // a big ball of loose triangles without its top: the winding number falls from 1 to 0 across the opening without a jump
        static DMesh3 Cup(Vector3d center, double radius = 2)
        {
            DMesh3 m = Ball(center, radius, 24);
            foreach (int t in new List<int>(m.TriangleIndices()))
                if (m.GetTriCentroid(t).z > center.z + 0.4 * radius)
                    m.RemoveTriangle(t);
            return Loose(m);
        }

        // two points next to each other on both sides of the place between a and b where the answer changes
        static bool Border(Vector3d a, Vector3d b, Func<Vector3d, bool> answer, out Vector3d p, out Vector3d q)
        {
            p = a;
            q = b;
            bool at = answer(a);
            if (at == answer(b))
                return false;
            for (int i = 0; i < 40; ++i) {
                Vector3d mid = 0.5 * (p + q);
                if (answer(mid) == at)
                    p = mid;
                else
                    q = mid;
            }
            return true;
        }

        static IEnumerable<(Vector3d a, Vector3d b)> Across(int n)
        {
            var rnd = new Random(3);
            for (int i = 0; i < n; ++i) {
                double x = 1.2 * rnd.NextDouble() - 0.6, y = 1.2 * rnd.NextDouble() - 0.6;
                yield return (new Vector3d(x, y, -0.5), new Vector3d(x, y, 4));
            }
        }

        [Fact]
        public void NextToALimitTheAnswerIsTheOneOfTheFullSum()
        {
            var w = new Number(Cup(Vector3d.Zero));
            Assert.True(w.Fast);
            int borders = 0;
            foreach (var (a, b) in Across(40)) {
                Vector3d p, q;
                if (Border(a, b, x => Math.Abs(w.Exact(x)) >= 0.5, out p, out q))
                    foreach (Vector3d x in new[] { p, q }) {
                        Assert.Equal(Math.Abs(w.Exact(x)) >= 0.5, Math.Abs(w.At(x)) >= 0.5);
                        Assert.Equal(Side(w.Exact(x)), Side(w.At(x, true)));
                        borders++;
                    }
                // (0.85 on the way out, and 0.15 from the far end)
                Vector3d half = p;
                foreach (Vector3d end in new[] { a, b })
                    if (Border(half, end, x => Clear(w.Exact(x)), out p, out q))
                        foreach (Vector3d x in new[] { p, q }) {
                            Assert.Equal(Clear(w.Exact(x)), Clear(w.At(x, true)));
                            borders++;
                        }
            }
            Assert.True(borders > 150, $"{borders}");
        }

        [Theory]
        [InlineData("own")]
        [InlineData("whole")]
        [InlineData("twin")]
        public void WhereTheBoundsAddUpToADoubtTheFullSumsDecide(string which)
        {
            // the part is a ball around the place where the rest of the file (the cup) has 1/2, so with the part it is solid and without it nobody knows without the full sum
            DMesh3 cup = Cup(Vector3d.Zero), part = Loose(Ball(new Vector3d(0, 0, 1), 3.5, 24));
            var parts = new List<DMesh3> { cup, part };
            if (which == "twin")
                parts.Add(part);
            DMesh3 file = Join(parts.ToArray());
            Func<string, DMesh3, Number> number = (n, m) => new Number(m, which == n ? Number.FastTerms : Never);
            Number own = number("own", part), whole = number("whole", file), other = new Number(part, which == "twin" ? Number.FastTerms : Never);
            Assert.True((which == "own" ? own : which == "whole" ? whole : other).Fast);
            Number slowOwn = new Number(part, Never), slowWhole = new Number(file, Never), slowOther = new Number(part, Never);
            Func<Vector3d, Number, Number, Number, bool> decides = (x, o, w, t) => {
                var others = new List<(int, Number)>();
                if (which == "twin")
                    others.Add((0, t));
                return Check.Decides(x, 0, o, others, new List<Number> { w }, Ops.Union, out _, out _);
            };
            int borders = 0;
            foreach (var (a, b) in Across(30))
                if (Border(a, b, x => decides(x, slowOwn, slowWhole, slowOther), out Vector3d p, out Vector3d q))
                    foreach (Vector3d x in new[] { p, q }) {
                        Assert.Equal(decides(x, slowOwn, slowWhole, slowOther), decides(x, own, whole, other));
                        borders++;
                    }
            Assert.True(borders >= 50, $"{borders}");
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ATwinWhoseSideIsInDoubtIsAskedAgain(bool turned)
        {
            // the twin is a cup far away that opens towards +x: its winding number changes its sign near x = 0, and only one with the sign of the part counts
            DMesh3 twin = Cup(Vector3d.Zero);
            MeshTransforms.Rotate(twin, Vector3d.Zero, Quaterniond.AxisAngleD(Vector3d.AxisY, 90));
            MeshTransforms.Translate(twin, new Vector3d(0, 9, 0));
            if (turned)
                twin.ReverseOrientation();
            DMesh3 part = Ball(new Vector3d(0, 0, 1), 3.5, 4), file = Join(Cup(Vector3d.Zero), part);
            Number own = new Number(part), whole = new Number(file, Never), fast = new Number(twin), slow = new Number(twin, Never);
            Assert.True(fast.Fast);
            Func<Vector3d, Number, bool> decides = (x, t) => Check.Decides(x, 0, own, new List<(int, Number)> { (0, t) }, new List<Number> { whole }, Ops.Union, out _, out _);
            int doubts = 0;
            foreach (double y in new[] { -0.4, 0.3 }) {
                Func<double, Vector3d[]> border = x => {
                    Assert.True(Border(new Vector3d(x, y, -0.5), new Vector3d(x, y, 3.5), v => decides(v, slow), out Vector3d p, out Vector3d q));
                    return new[] { p, q };
                };
                double lo = -1, hi = 1;
                bool side = slow.Exact(border(lo)[0]) > 0;
                Assert.NotEqual(side, slow.Exact(border(hi)[0]) > 0);
                for (int i = 0; i < 24; ++i) {
                    double mid = 0.5 * (lo + hi);
                    if (slow.Exact(border(mid)[0]) > 0 == side)
                        lo = mid;
                    else
                        hi = mid;
                }
                foreach (double d in new[] { 1e-5, 1e-4, 3e-4, 1e-3, 3e-3, 1e-2 })
                    foreach (double x in new[] { lo - d, lo + d })
                        foreach (Vector3d v in border(x)) {
                            Assert.Equal(decides(v, slow), decides(v, fast));
                            doubts += slow.Exact(v) > 0 != fast.At(v) > 0 ? 1 : 0;
                        }
            }
            Assert.True(doubts > 0);
        }

        [Fact]
        public void OnATriangleTheRuleOfTheFullSumCounts()
        {
            // two sheets at the same place that face each other cancel: the point on both is inside the ball around them, by the full sum too
            DMesh3 sheet = new DMesh3();
            int a = sheet.AppendVertex(new Vector3d(-0.5, -0.5, 0)), b = sheet.AppendVertex(new Vector3d(0.5, -0.5, 0)), c = sheet.AppendVertex(new Vector3d(0, 0.5, 0));
            sheet.AppendTriangle(a, b, c);
            DMesh3 back = new DMesh3(sheet);
            back.ReverseOrientation();
            foreach (bool both in new[] { false, true }) {
                DMesh3 m = Loose(Ball(Vector3d.Zero, 2, 24));
                AddLoose(m, sheet, 0);
                if (both)
                    AddLoose(m, back, 0);
                var w = new Number(m);
                Assert.True(w.Fast);
                int fast = 0;
                for (int i = 0; i < 50; ++i) {
                    var p = new Vector3d(-0.2 + 0.008 * i, -0.3 + 0.004 * i, 0);
                    double full = w.Exact(p), near = w.At(p, false, out double bound);
                    Assert.InRange(full, 0.9, 1.1);
                    Assert.True(Math.Abs(near - full) <= bound + 1e-12, $"{near} {full} {bound}");
                    fast += bound > 0 ? 1 : 0;
                }
                Assert.Equal(50, fast);
            }
        }

        [Fact]
        public void OnATriangleNextToALimitTheAnswerIsTheOneOfTheFullSum()
        {
            // a sheet through the opening of the cup: on it the plain sum is off by a half, and the limits lie on it where the cup alone has them
            DMesh3 m = Cup(Vector3d.Zero), sheet = new DMesh3();
            sheet.AppendTriangle(sheet.AppendVertex(new Vector3d(0.1, -9, -9)), sheet.AppendVertex(new Vector3d(0.1, 9, -9)), sheet.AppendVertex(new Vector3d(0.1, 0, 20)));
            AddLoose(m, sheet, 0);
            var w = new Number(m);
            Assert.True(w.Fast);
            int borders = 0;
            for (int i = 0; i < 40; ++i) {
                double y = -0.6 + 0.03 * i;
                Vector3d a = new Vector3d(0.1, y, -0.5), b = new Vector3d(0.1, y, 4);
                foreach (bool clear in new[] { false, true }) {
                    Func<double, bool> answer = v => clear ? Clear(v) : Math.Abs(v) >= 0.5;
                    if (Border(a, clear ? new Vector3d(0.1, y, 1) : b, x => answer(w.Exact(x)), out Vector3d p, out Vector3d q))
                        foreach (double d in new[] { 0, 1e-6, 1e-4, 1e-3 })
                            foreach (Vector3d x in new[] { p - d * Vector3d.AxisZ, q + d * Vector3d.AxisZ }) {
                                Assert.Equal(answer(w.Exact(x)), answer(w.At(x, clear)));
                                borders++;
                            }
                }
            }
            Assert.True(borders > 300, $"{borders}");
        }

        [Fact]
        public void FewTermsTakeTheFullSum()
        {
            Assert.False(new Number(Ball(Vector3d.Zero, 1, 30)).Fast);           // (closed: no open edge)
            Assert.False(new Number(Loose(Ball(Vector3d.Zero, 1, 6))).Fast);
            Assert.False(new Number(new DMesh3(), 0).Fast);
            Assert.Equal(0, new Number(new DMesh3(), 0).At(Vector3d.Zero));
        }

        // 100 balls with a third of their triangles missing (4000 open edges, fewer than triangles), and from triangle first on needles: closed, 0.3 long and thinner than width. Four triangles each
        static DMesh3 BallsAndNeedles(double width, out int first)
        {
            var m = new DMesh3();
            for (int i = 0; i < 100; ++i) {
                DMesh3 ball = Ball(new Vector3d(3 * (i % 10), 3 * (i / 10), 0), 1, 4);
                foreach (int t in new List<int>(ball.TriangleIndices()))
                    if (t % 3 == 0)
                        ball.RemoveTriangle(t);
                MeshEditor.Append(m, ball);
            }
            first = m.MaxTriangleID;
            var rnd = new Random(3);
            Func<Vector3d> direction = () => new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5).Normalized;
            for (int i = 0; i < 200; ++i) {
                Vector3d a = new Vector3d(30 * rnd.NextDouble(), 30 * rnd.NextDouble(), 2 + rnd.NextDouble()), along = 0.3 * direction();
                Vector3d b = a + along, c = a + 0.4 * along + width * direction(), d = a + 0.6 * along + width * direction();
                if ((b - a).Cross(c - a).Dot(d - a) > 0)
                    (b, c) = (c, b);
                int ia = m.AppendVertex(a), ib = m.AppendVertex(b), ic = m.AppendVertex(c), id = m.AppendVertex(d);
                m.AppendTriangle(ia, ib, ic);
                m.AppendTriangle(ia, id, ib);
                m.AppendTriangle(ib, id, ic);
                m.AppendTriangle(ic, id, ia);
            }
            return m;
        }

        [Theory]
        [InlineData(1e-3)]
        [InlineData(1e-5)]
        [InlineData(1e-7)]
        public void OnThinClosedPartsNextToOpenOnesTheAnswerIsTheOneOfTheFullSum(double width)
        {
            // what the real web pairs have in common that counted 1 to 4 lost parts too many (10, 60, 106, 154, 180): sample points on a thin part, where the last digits decide the sign of a term
            DMesh3 m = BallsAndNeedles(width, out int first);
            var number = new Number(m);
            var rnd = new Random(5);
            for (int t = first; t < m.MaxTriangleID; ++t)
                for (int k = 0; k < 5; ++k) {
                    double u = rnd.NextDouble(), v = rnd.NextDouble() * (1 - u);
                    Vector3d p = u * m.GetTriVertex(t, 0) + v * m.GetTriVertex(t, 1) + (1 - u - v) * m.GetTriVertex(t, 2);
                    double full = number.Exact(p), w = number.At(p);
                    Assert.True(Side(full) == Side(w) && Clear(full) == Clear(w), $"triangle {t}: {w} for {full}");
                }
        }

        [Fact]
        public void AFileWithMoreTrianglesThanOpenEdgesTakesTheFullSum()
        {
            // 16000 open edges: the ray and the edges are faster there, and right on a triangle, where a term of the fast sum can have the wrong sign (real web pairs 10, 60, 106, 154 and 180)
            var m = new DMesh3();
            for (int i = 0; i < 400; ++i) {
                DMesh3 ball = Ball(new Vector3d(3 * (i % 20), 3 * (i / 20), 0), 1, 4);
                foreach (int t in new List<int>(ball.TriangleIndices()))
                    if (t % 3 == 0)
                        ball.RemoveTriangle(t);
                MeshEditor.Append(m, ball);
            }
            ExactWindingCache cache = new DMeshAABBTree3(m, true).GetExactWindingCache();
            Assert.True(cache.BoundaryCount > 2 * Number.FastTerms && !cache.UseDirectSum, $"{cache.BoundaryCount} {cache.TriangleCount}");
            Assert.False(new Number(m).Fast);
        }

        static string Text(Check c)
        {
            return string.Join(" ", c.Solid, c.Wrong, c.FileSolid, c.FileWrong, c.FileAny, c.FileClear, c.ClearSolid, c.ClearWrong, c.ClearInsideOut, c.LostParts, c.NothingByBoxes);
        }

        // the loose balls, and small balls whose triangles match; the result has lost some of them
        static (List<DMesh3> given, DMesh3 result) Scene(Func<DMesh3, DMesh3> map)
        {
            var small = new List<DMesh3>();
            for (int i = 0; i < 12; ++i) {
                DMesh3 s = Ball(new Vector3d(-4 + 1.1 * i, 3.2, 0.3 * (i % 3)), 0.4, 4);
                if (i % 2 == 0)
                    s.RemoveTriangle(5);
                small.Add(s);
            }
            // (some of them inside the big ball or twice at the same place: they decide nothing alone)
            small.Add(Ball(new Vector3d(0.2, 0.1, -1.3), 0.3, 4));
            small.Add(new DMesh3(small[3]));
            DMesh3 a = Join(Nested(), Join(small.ToArray())), b = Loose(Ball(new Vector3d(1.5, 0.4, 0), 1.7, 20));
            small.RemoveRange(2, 5);
            DMesh3 result = Join(Ball(Vector3d.Zero, 2, 16), Ball(new Vector3d(5, 0, 0), 2, 16), Ball(new Vector3d(1.5, 0.4, 0), 1.7, 20), Join(small.ToArray()));
            return (new List<DMesh3> { map(a), map(b) }, map(result));
        }

        [Theory]
        [InlineData(Ops.Union)]
        [InlineData(Ops.Intersection)]
        [InlineData(Ops.Difference)]
        public void TheCheckCountsTheSame(Ops op)
        {
            var (given, result) = Scene(m => m);
            string slow = Text(Check.Run(given, op, result, 0.01, CancellationToken.None, fastTerms: Never));
            Check fast = Check.Run(given, op, result, 0.01, CancellationToken.None, fastTerms: 1000);
            Assert.Equal(slow, Text(fast));
            Assert.Equal(slow, Text(Check.Run(given, op, result, 0.01, CancellationToken.None, serial: true, fastTerms: 1000)));
            Assert.True(fast.Solid > 0);
            if (op == Ops.Union)
                Assert.True(fast.LostParts > 0);
        }

        [Fact]
        public void TheSameInEveryFrameOfAPowerOfTwo()
        {
            var (given, result) = Scene(m => m);
            string one = Text(Check.Run(given, Ops.Union, result, 0.01, CancellationToken.None, fastTerms: 1000));
            foreach (double s in new[] { Math.Pow(2, -20), Math.Pow(2, 13) }) {
                var (g, r) = Scene(m => { MeshTransforms.Scale(m, s); return m; });
                Assert.Equal(one, Text(Check.Run(g, Ops.Union, r, 0.01, CancellationToken.None, fastTerms: 1000)));
            }
        }
    }
}
