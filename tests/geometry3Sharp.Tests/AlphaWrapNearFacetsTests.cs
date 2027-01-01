using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshAlphaWrap.SkipNearFacets (internal, on by default, #4708): facets that stay within two offsets of the input are not refined. The wrap
    /// has to enter the same gaps with far fewer triangles.
    /// </summary>
    public class AlphaWrapNearFacetsTests
    {
        static MeshAlphaWrap Wrap(DMesh3 input, double alpha, double offset, bool near, int threads = 0)
        {
            var w = new MeshAlphaWrap(input) { Alpha = alpha, Offset = offset, SkipNearFacets = near, MaxThreads = threads };
            Assert.True(w.Compute(), w.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(w.Result));
            return w;
        }

        static long Count(MeshAlphaWrap w, string key) { return w.Counts.TryGetValue(key, out long n) ? n : 0; }

        // a block with slots of the given widths, 20 deep, 40 long; the middle of slot k is at Middle(widths, k)
        static DMesh3 Slotted(double[] widths)
        {
            var poly = new List<Vector2d> { new Vector2d(0, 0) };
            double end = 10 + widths.Sum() + 10 * widths.Length;
            poly.Add(new Vector2d(end, 0)); poly.Add(new Vector2d(end, 30));
            double x = end;
            for (int k = widths.Length - 1; k >= 0; --k) {
                x -= 10;
                poly.Add(new Vector2d(x, 30)); poly.Add(new Vector2d(x, 10));
                x -= widths[k];
                poly.Add(new Vector2d(x, 10)); poly.Add(new Vector2d(x, 30));
            }
            poly.Add(new Vector2d(0, 30));
            DMesh3 m = new TriangulatedPolygonGenerator { Polygon = new GeneralPolygon2d(new Polygon2d(poly)) }.Generate().MakeDMesh();
            new MeshExtrudeMesh(m) { ExtrudedPositionF = (v, n, i) => v + new Vector3d(0, 0, 40) }.Extrude();
            return m;
        }
        static Vector3d Middle(double[] widths, int k) { return new Vector3d(10 + 10 * k + widths.Take(k).Sum() + widths[k] / 2, 20, 20); }

        static bool Inside(DMesh3 wrap, Vector3d p) { return Math.Abs(new DMeshAABBTree3(wrap, true).FastWindingNumber(p)) > 0.5; }

        // slots around the width of the ball (2 alpha): every slot open without the option is open with it. (Long slots between about
        // 1.4 and 1.7 alpha open with it and not without: larger triangles across the slot have larger circumcircles)
        [Fact]
        public void Slots_NoneLost_FarFewerTriangles()
        {
            const double alpha = 2, offset = 0.07;
            double[] widths = { 1, 2, 3, 5, 6, 8 };
            DMesh3 m = Slotted(widths);
            MeshAlphaWrap plain = Wrap(m, alpha, offset, false), near = Wrap(m, alpha, offset, true);
            for (int k = 0; k < widths.Length; ++k) {
                bool filled = Inside(near.Result, Middle(widths, k));
                Assert.True(!filled || Inside(plain.Result, Middle(widths, k)), $"slot {widths[k]} wide: filled only with the option");
                if (widths[k] <= alpha) Assert.True(filled, $"slot {widths[k]} wide is open");
                if (widths[k] > 2 * alpha) Assert.False(filled, $"slot {widths[k]} wide is filled");
            }
            Assert.True(Count(near, "gates_near") > 0);
            Assert.True(3 * near.Result.TriangleCount < plain.Result.TriangleCount, $"{near.Result.TriangleCount} against {plain.Result.TriangleCount} triangles");
            AssertNoPlaceOutOfReach(m, near);
        }

        // a box of single sheets with a round hole in the lid: the wrap goes in where the hole is wider than the ball, and stays out below
        [Theory]
        [InlineData(1.8, false)]
        [InlineData(2.2, true)]
        public void RoundHole_EnteredOnlyWhereTheBallFits(double diameterInAlpha, bool open)
        {
            const double alpha = 3;
            var hole = Polygon2d.MakeCircle(diameterInAlpha * alpha / 2, 24);
            for (int i = 0; i < hole.VertexCount; ++i) hole[i] += new Vector2d(15.3, 14.6);
            hole.Reverse();
            var lid = new GeneralPolygon2d(new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(30, 0), new Vector2d(30, 30), new Vector2d(0, 30) }));
            lid.AddHole(hole);
            DMesh3 m = new TriangulatedPolygonGenerator { Polygon = lid }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices().ToArray()) m.SetVertex(v, new Vector3d(m.GetVertex(v).x, m.GetVertex(v).y, 30));
            Action<Vector3d, Vector3d, Vector3d, Vector3d> quad = (a, b, c, d) => {
                int i = m.AppendVertex(a), j = m.AppendVertex(b), k = m.AppendVertex(c), l = m.AppendVertex(d);
                m.AppendTriangle(i, j, k); m.AppendTriangle(i, k, l);
            };
            Vector3d o = Vector3d.Zero, x = new Vector3d(30, 0, 0), y = new Vector3d(0, 30, 0), z = new Vector3d(0, 0, 30);
            quad(o, y, x + y, x); quad(o, x, x + z, z); quad(x, x + y, x + y + z, x + z); quad(x + y, y, y + z, x + y + z); quad(y, o, z, y + z);
            foreach (bool near in new[] { false, true })
                Assert.Equal(open, !Inside(Wrap(m, alpha, 0.1, near).Result, new Vector3d(15, 15, 15)));
        }

        // the promise: no point of the wrap is a place where the ball fits. Points spread over every result facet: within alpha + offset
        // of the input (a facet with Phi <= alpha: its points are within alpha of a vertex, which is at the offset).
        // The facets of cells the manifold step moved have no such bound; on these inputs they keep it too
        static void AssertNoPlaceOutOfReach(DMesh3 input, MeshAlphaWrap w)
        {
            var tree = new DMeshAABBTree3(input, true);
            double reach = w.UsedAlpha + w.UsedOffset;
            foreach (int tid in w.Result.TriangleIndices()) {
                Index3i t = w.Result.GetTriangle(tid);
                Vector3d a = w.Result.GetVertex(t.a), b = w.Result.GetVertex(t.b), c = w.Result.GetVertex(t.c);
                int n = Math.Min(40, 1 + (int)Math.Ceiling(4 * Math.Max(a.Distance(b), Math.Max(b.Distance(c), c.Distance(a))) / w.UsedAlpha));
                for (int i = 0; i <= n; ++i)
                    for (int j = 0; i + j <= n; ++j) {
                        Vector3d p = (i * a + j * b + (n - i - j) * c) / n;
                        tree.FindNearestTriangle(p, out double sq);
                        double d = Math.Sqrt(sq);
                        Assert.True(d <= reach * (1 + 1e-9), $"a point of the wrap is {d / w.UsedAlpha} alpha from the input");
                        Assert.True(d <= w.ResultDistanceBound * (1 + 1e-9), $"a point of the wrap is {d} from the input, the bound is {w.ResultDistanceBound}");
                    }
            }
        }

        // soups where large outside cells pinch: without the full rule around them the manifold step fills them with flat bridges, up to
        // 8.4 (soup 28) and 2.7 alpha (soup 37) from the input. The angle pass brings such cells out
        [Theory]
        [InlineData(28)]
        [InlineData(37)]
        public void Soups_NoBridgeOverAGap(int seed)
        {
            DMesh3 m = AlphaWrapTests.RandomSoup(seed);
            MeshAlphaWrap w = Wrap(m, 0.02, 0.002, true);
            Assert.True(Count(w, "near_full_rule_rounds") > 0);
            AlphaWrapTests.CheckWrap(w, AlphaWrapTests.Vertices(m));
            AssertNoPlaceOutOfReach(m, w);
        }

        // near is only said where every point of the triangle is near (points of a fine grid as judge), and far only with a point beyond
        [Fact]
        public void FacetReachesBeyond_AgreesWithSampledPoints()
        {
            var rnd = new Random(4708);
            DMesh3 soup = AlphaWrapTests.RandomSoup(5);
            var pts = new List<Vector3d>();
            foreach (int t in soup.TriangleIndices()) { Index3i q = soup.GetTriangle(t); pts.Add(soup.GetVertex(q.a)); pts.Add(soup.GetVertex(q.b)); pts.Add(soup.GetVertex(q.c)); }
            var oracle = new AlphaWrapOracle(pts, new List<Vector3d> { new Vector3d(0.5, 0.5, 0.5) });
            int near = 0, far = 0;
            for (int k = 0; k < 3000; ++k) {
                // corners close to an input triangle, so that both answers are common
                int s = 3 * rnd.Next(pts.Count / 3);
                Func<Vector3d> corner = () => {
                    double u = rnd.NextDouble(), v = (1 - u) * rnd.NextDouble();
                    return pts[s] * (1 - u - v) + pts[s + 1] * u + pts[s + 2] * v + 0.03 * new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
                };
                Vector3d a = corner(), b = corner(), c = corner();
                double d = 0.004 + 0.03 * rnd.NextDouble();
                int na = -1, nb = -1, nc = -1;
                bool beyond = oracle.FacetReachesBeyond(a, b, c, d, out bool limit, ref na, ref nb, ref nc);
                double most = 0;
                const int n = 12;
                for (int i = 0; i <= n; ++i)
                    for (int j = 0; i + j <= n; ++j)
                        most = Math.Max(most, oracle.Distance((i * a + j * b + (n - i - j) * c) / n));
                double step = Math.Max(a.Distance(b), Math.Max(b.Distance(c), c.Distance(a))) / n;
                if (!beyond) { near++; Assert.True(most <= d * (1 + 1e-12), $"near, but a point is {most} away, d {d}"); }
                else if (!limit) { far++; Assert.True(most + step > d, $"far, but no point is beyond {d}: {most}"); }
            }
            Assert.True(near > 300 && far > 300, $"{near} near, {far} far");
            // points only: no primitive settles a triangle, so the bound over the way moved has to
            var grid = new List<Vector3d>();
            for (int i = 0; i <= 10; ++i) for (int j = 0; j <= 10; ++j) grid.Add(new Vector3d(0.1 * i, 0.1 * j, 0));
            var points = new AlphaWrapOracle(new List<Vector3d>(), grid);
            near = far = 0;
            for (int k = 0; k < 2000; ++k) {
                Vector3d o = new Vector3d(0.3 + 0.4 * rnd.NextDouble(), 0.3 + 0.4 * rnd.NextDouble(), 0);
                Func<Vector3d> corner = () => o + 0.3 * new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, 0);
                Vector3d a = corner(), b = corner(), c = corner();
                double d = 0.06 + 0.02 * rnd.NextDouble(), most = 0;     // (the farthest place between the points is 0.0707 away)
                int na = -1, nb = -1, nc = -1;
                if (points.FacetReachesBeyond(a, b, c, d, out _, ref na, ref nb, ref nc)) { far++; continue; }
                near++;
                for (int i = 0; i <= 30; ++i)
                    for (int j = 0; i + j <= 30; ++j)
                        most = Math.Max(most, points.Distance((i * a + j * b + (30 - i - j) * c) / 30));
                Assert.True(most <= d * (1 + 1e-12), $"near, but a point is {most} away, d {d}");
            }
            Assert.True(near > 300 && far > 300, $"points: {near} near, {far} far");
        }

        // the midpoints a test remembers: the same distance and primitive as a search of its own, whatever the hint. Lattice points
        // and the halves between them: many primitives at exactly the same distance, so the hint decides which one the search gives
        [Fact]
        public void RememberedMidpoints_AnswerAsTheSearch_AtTies()
        {
            var points = new List<Vector3d>();
            for (int i = 0; i < 8; ++i) for (int j = 0; j < 8; ++j) for (int k = 0; k < 2; ++k) points.Add(new Vector3d(i, j, k));
            var oracle = new AlphaWrapOracle(new List<Vector3d>(), points);
            var rnd = new Random(4708);
            var seen = new Dictionary<Vector3d, AlphaWrapOracle.Midpoint>();
            int tiedHints = 0, movedHints = 0;
            for (int n = 0; n < 40000; ++n) {
                var p = new Vector3d(rnd.Next(1, 13) * 0.5, rnd.Next(1, 13) * 0.5, rnd.Next(0, 3) * 0.5);
                // (half of the hints among the points at the smallest distance or near it)
                int hint = rnd.Next(points.Count);
                if (n % 2 == 0) {
                    int i = Math.Min(7, (int)Math.Floor(p.x + rnd.Next(2) * 0.5)), j = Math.Min(7, (int)Math.Floor(p.y + rnd.Next(2) * 0.5));
                    var wanted = new Vector3d(i, j, Math.Min(1, (int)p.z + rnd.Next(2)));
                    hint = points.IndexOf(wanted);
                }
                int expected = hint, actual = hint;
                double d = oracle.nearest_primitive(p, ref expected);
                double e = oracle.nearest_midpoint(p, ref actual, seen);
                Assert.Equal(BitConverter.DoubleToInt64Bits(d), BitConverter.DoubleToInt64Bits(e));
                Assert.Equal(expected, actual);
                if (expected == hint) tiedHints++; else movedHints++;
            }
            Assert.True(tiedHints > 1000 && movedHints > 1000, $"{tiedHints} hints kept, {movedHints} replaced");
            Assert.True(seen.Count < 1000, $"{seen.Count} midpoints: they have to come back");
        }

        // the remembered midpoints belong to one test: the same triangle against another input, on the same thread
        [Fact]
        public void RememberedMidpoints_NotKeptForTheNextTest()
        {
            var fine = new List<Vector3d>();
            for (int i = 0; i <= 20; ++i) for (int j = 0; j <= 20; ++j) fine.Add(new Vector3d(0.1 * i, 0.1 * j, 0));
            var dense = new AlphaWrapOracle(new List<Vector3d>(), fine);
            Vector3d a = new Vector3d(0.1, 0.1, 0), b = new Vector3d(1.9, 0.2, 0), c = new Vector3d(0.3, 1.8, 0);
            // (points at the corners and at the centroid only: the midpoints of the edges are far from them)
            var sparse = new AlphaWrapOracle(new List<Vector3d>(), new List<Vector3d> { a, b, c, (a + b + c) / 3.0 });
            int na = -1, nb = -1, nc = -1;
            Assert.True(dense.FacetReachesBeyond(a, b, c, 0.0708, out bool limit, ref na, ref nb, ref nc));
            Assert.True(limit);
            na = nb = nc = -1;
            Assert.True(sparse.FacetReachesBeyond(a, b, c, 0.0708, out limit, ref na, ref nb, ref nc));
            Assert.False(limit);
        }

        // the remembered answers about facets change nothing, neither the wrap nor the reported distance
        [Theory]
        [InlineData(1)]
        [InlineData(4)]
        public void RememberedAnswers_SameWrapAndBound(int threads)
        {
            var box = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 0.8, 0.5)), EdgeVertices = 4 }.Generate().MakeDMesh();
            var cases = new[] {
                (Slotted(new double[] { 1, 3, 6 }), 30.0, 900.0), (AlphaWrapTests.RandomSoup(17), 30.0, 900.0), (AlphaWrapTests.RandomSoup(28), 30.0, 900.0),
                // (a remembered answer must not pass by the full rule around a cell that the manifold step would fill)
                (AlphaWrapTests.RandomSoup(23), 8.0, 40.0),
                // (an answer that ran out of splits is "beyond")
                (box, 20.0, 1200.0)
            };
            foreach (var (m, alphaShare, offsetShare) in cases) {
                double diagonal = m.CachedBounds.DiagonalLength;
                MeshAlphaWrap with = Wrap(m, diagonal / alphaShare, diagonal / offsetShare, true, threads);
                var without = new MeshAlphaWrap(m) { Alpha = diagonal / alphaShare, Offset = diagonal / offsetShare, MaxThreads = threads, RememberNearFacets = false };
                Assert.True(without.Compute(), without.Error);
                Assert.True(Count(with, "gates_near") > 0);
                Assert.Equal("", Invariance.Difference(without.Result, with.Result));
                Assert.Equal(BitConverter.DoubleToInt64Bits(without.ResultDistanceBound), BitConverter.DoubleToInt64Bits(with.ResultDistanceBound));
            }
        }

        // no answer about one input is used for the next: the same box with and without its lid share many points
        [Fact]
        public void RememberedAnswers_NotKeptForTheNextInput()
        {
            DMesh3 closed = Slotted(new double[] { 3 });
            DMesh3 open = new DMesh3(closed);
            foreach (int t in open.TriangleIndices().ToArray())
                if (open.GetTriNormal(t).z > 0.9) open.RemoveTriangle(t);
            foreach (var pair in new[] { (closed, open), (open, closed) }) {
                var used = Wrap(pair.Item1, 2, 0.07, true);
                used.Mesh = pair.Item2;
                Assert.True(used.Compute(), used.Error);
                MeshAlphaWrap fresh = Wrap(pair.Item2, 2, 0.07, true);
                Assert.True(fresh.RememberedFacets > 0);
                Assert.Equal(fresh.RememberedFacets, used.RememberedFacets);
                Assert.Equal("", Invariance.Difference(fresh.Result, used.Result));
                Assert.Equal(BitConverter.DoubleToInt64Bits(fresh.ResultDistanceBound), BitConverter.DoubleToInt64Bits(used.ResultDistanceBound));
            }
        }

        [Fact]
        public void Threads_RepeatedAndReused_SameWrap()
        {
            DMesh3 m = AlphaWrapTests.RandomSoup(17);
            MeshAlphaWrap one = Wrap(m, 0.03, 0.003, true, 1), four = Wrap(m, 0.03, 0.003, true, 4);
            Assert.Equal("", Invariance.Difference(one.Result, four.Result));
            DMesh3 first = new DMesh3(four.Result);
            Assert.True(four.Compute(), four.Error);
            Assert.Equal("", Invariance.Difference(first, four.Result));
            // (after a wrap of another input on the same instance: no nearest primitive or marked place of the first is left)
            DMesh3 pinched = AlphaWrapTests.RandomSoup(28), small = new DMesh3();
            small.AppendTriangle(small.AppendVertex(new Vector3d(0, 0, 0)), small.AppendVertex(new Vector3d(1, 0, 0)), small.AppendVertex(new Vector3d(0, 1, 0.1)));
            foreach (DMesh3 next in new[] { m, small }) {
                var used = Wrap(pinched, 0.02, 0.002, true);
                Assert.True(Count(used, "near_full_rule_rounds") > 0);
                used.Mesh = next;
                Assert.True(used.Compute(), used.Error);
                Assert.Equal("", Invariance.Difference(Wrap(next, 0.02, 0.002, true).Result, used.Result));
            }
        }

        // many input triangles in reach of each vertex: the search for its nearest one takes long, so threads meet in it. (A search that
        // ran on the shared entry itself gave another wrap in most runs on real files, never on the soups above)
        [Fact]
        public void ThreadsMeetInOneVertex_SameWrap()
        {
            var gen = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 45 };
            DMesh3 m = gen.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                m.SetVertex(v, p * (1 + 0.1 * Math.Sin(5 * p.x) * Math.Sin(6 * p.y) * Math.Sin(7 * p.z)));
            }
            DMesh3 one = Wrap(m, 0.05, 0.002, true, 1).Result;
            for (int k = 0; k < 3; ++k)
                Assert.Equal("", Invariance.Difference(one, Wrap(m, 0.05, 0.002, true, 4).Result));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Similarities(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = AlphaWrapTests.RandomSoup(17);
            MeshAlphaWrap w0 = Wrap(m, 0.05, 0.005, true);
            MeshAlphaWrap w = Wrap(Invariance.Transformed(m, s), s.ApplyLength(w0.UsedAlpha), s.ApplyLength(w0.UsedOffset), true);
            DMesh3 back = Invariance.MappedBack(w.Result, s);
            if (s.IsExact)
                Assert.Equal("", Invariance.GeometricDifference(w0.Result, back));
            double v0 = Invariance.Volume(w0.Result), v = Invariance.Volume(back);
            Assert.True(Math.Abs(v - v0) < 0.03 * v0, $"{name}: volume {v} against {v0}");
        }

        // an offset of about alpha or more: a near facet could be one the ball goes through, so the option does nothing
        // alpha not well above the offset: the option has no effect. (A ball of radius alpha would then pass facets within two offsets of the
        // input everywhere: at alpha = offset / 2 a prototype without this limit closed 39 of 40 passages)
        [Theory]
        [InlineData(0.1, 0.05)]
        [InlineData(0.05, 0.05)]
        [InlineData(0.05, 0.1)]
        public void AlphaNearOrBelowTheOffset_SameAsWithout(double alpha, double offset)
        {
            DMesh3 m = AlphaWrapTests.RandomSoup(3);
            MeshAlphaWrap a = Wrap(m, alpha, offset, false), b = Wrap(m, alpha, offset, true);
            Assert.Equal(0, Count(b, "gates_near"));
            Assert.Equal("", Invariance.Difference(a.Result, b.Result));
        }

        // the defaults: alpha and offset a hundredth and a three thousandth of the diagonal, with the option on
        [Fact]
        public void Defaults_FineAndWithTheOption()
        {
            DMesh3 m = Slotted(new double[] { 3 });
            var w = new MeshAlphaWrap(m);
            Assert.True(w.Compute(), w.Error);
            double diagonal = m.CachedBounds.DiagonalLength;
            Assert.Equal(diagonal / 100, w.UsedAlpha, 12);
            Assert.Equal(diagonal / 3000, w.UsedOffset, 12);
            Assert.True(Count(w, "gates_near") > 0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(w.Result));
            Assert.False(Inside(w.Result, Middle(new double[] { 3 }, 0)));
            AssertNoPlaceOutOfReach(m, w);
            // the way back to a coarse block, as the guide gives it
            var coarse = new MeshAlphaWrap(m) { RelativeAlpha = 20, RelativeOffset = 600 };
            Assert.True(coarse.Compute(), coarse.Error);
            Assert.True(Inside(coarse.Result, Middle(new double[] { 3 }, 0)));
        }

        // the classes that make a wrap of their own keep the refinement of every facet
        [Fact]
        public void Tetrahedralization_WrapWithoutTheOption()
        {
            DMesh3 m = Slotted(new double[] { 5 });
            Assert.True(Count(Wrap(m, 2, 0.07, true), "gates_near") > 0);

            var tets = new MeshTetrahedralization(m) { RelativeAlpha = 15, RelativeOffset = 300 };
            tets.Compute();
            Assert.NotNull(tets.Wrap);
            Assert.True(Count(tets.Wrap, "steiner_points") > 0);
            Assert.Equal(0, Count(tets.Wrap, "gates_near"));
        }

        [Fact]
        public void RobustRepair_WrapWithoutTheOption()
        {
            DMesh3 m = Slotted(new double[] { 5 });
            var repair = new MeshRobustRepair(AlphaWrapTests.RandomSoup(3)) { WrapRelativeAlpha = 20, WrapRelativeOffset = 600 };
            repair.Apply();
            Assert.NotNull(repair.AlphaWrap);
            Assert.True(Count(repair.AlphaWrap, "steiner_points") > 0);
            Assert.Equal(0, Count(repair.AlphaWrap, "gates_near"));
            // the wrap of the file as given (WrapInput)
            MeshAlphaWrap given = new MeshRobustRepair(m).wrap_of(m, m.CachedBounds.DiagonalLength, 6);
            Assert.True(Count(given, "steiner_points") > 0);
            Assert.Equal(0, Count(given, "gates_near"));
        }

        [Fact]
        public void PassageWrap_WrapWithoutTheOption()
        {
            var passage = new PassageWrap(PassageWrapTests.Part("cross"));
            passage.Pins.Add(new PassagePin(PassageWrapTests.Axis("cross"), 1.5));
            Assert.True(passage.Compute(), passage.Error);
            Assert.True(passage.WrapCounts["steiner_points"] > 0);
            Assert.False(passage.WrapCounts.ContainsKey("gates_near"));
        }

        [Fact]
        public void PointCloudNormals_WrapWithoutTheOption()
        {
            var points = new List<Vector3d>();
            for (int i = 0; i <= 10; ++i)
                for (int j = 0; j <= 10; ++j)
                    for (int k = 0; k <= 10; ++k)
                        if (i % 10 == 0 || j % 10 == 0 || k % 10 == 0) points.Add(new Vector3d(i, j, k));
            // (an offset at which the wrap between the points is within two offsets of them, else the option has nothing to do)
            var normals = new PointCloudNormals(points) { Alpha = 1, Offset = 0.4 };
            normals.Compute();
            Assert.NotNull(normals.Wrap);
            DMesh3 own(bool near) {
                var w = new MeshAlphaWrap(points) { Alpha = normals.UsedAlpha, Offset = normals.UsedOffset, SkipNearFacets = near };
                Assert.True(w.Compute(), w.Error);
                return w.Result;
            }
            Assert.Equal("", Invariance.Difference(own(false), normals.Wrap));
            Assert.NotEqual("", Invariance.Difference(own(true), normals.Wrap));
        }

        // the triangle budget with the option: kept, and the second pass uses more of it
        [Fact]
        public void TriangleBudget_IsKept_TheSecondPassUsesMoreOfIt()
        {
            DMesh3 m = Slotted(new double[] { 5, 8 });
            const int budget = 3000;
            var one = new MeshAlphaWrap(m) { MaxEstimatedTriangles = budget };
            var two = new MeshAlphaWrap(m) { MaxEstimatedTriangles = budget, TwoPassBudget = true };
            Assert.True(one.Compute(), one.Error);
            Assert.True(two.Compute(), two.Error);
            Assert.True(one.Result.TriangleCount <= budget && one.AlphaCoarsening > 1, $"{one.Result.TriangleCount} triangles, factor {one.AlphaCoarsening}");
            Assert.True(two.Result.TriangleCount <= 1.3 * budget, $"{two.Result.TriangleCount} triangles");
            Assert.True(two.AlphaCoarsening < 0.8 * one.AlphaCoarsening, $"{two.AlphaCoarsening} after {one.AlphaCoarsening}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(two.Result));
        }

        // the bound of the class: large triangles near the input don't raise it
        [Fact]
        public void ResultDistanceBound_IsNotRaisedByLargeNearTriangles()
        {
            double[] widths = { 1, 5 };
            DMesh3 m = Slotted(widths);
            MeshAlphaWrap w = Wrap(m, 2, 0.07, true);
            Assert.True(w.Result.TriangleIndices().Max(t => { Index3i v = w.Result.GetTriangle(t);
                return MeshAlphaWrap.EnclosingRadius(w.Result.GetVertex(v.a), w.Result.GetVertex(v.b), w.Result.GetVertex(v.c)); }) > 4);
            AssertNoPlaceOutOfReach(m, w);
            Assert.True(w.ResultDistanceBound <= 1.1 * (2 + 0.07), $"bound {w.ResultDistanceBound}");
        }

        // FitToInput: without the check, a flip takes a large triangle off the end of the sheet it covers, a place of the input is left farther
        // away than the plain wrap leaves any, and the comparison at the end returns the plain wrap
        [Theory]
        [InlineData(218, 2)]
        [InlineData(293, 6)]
        [InlineData(57, 8)]      // needs the test of the old edge's middle
        public void Fit_LeavesNoPlaceOfTheInputUncovered(int seed, int count)
        {
            var r = new Random(seed);
            var m = new DMesh3();
            for (int k = 0; k < count; ++k) {
                var c = new Vector3d(r.NextDouble(), r.NextDouble(), r.NextDouble());
                double size = 0.3 + 0.7 * r.NextDouble();
                Func<int> corner = () => m.AppendVertex(c + size * new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5));
                m.AppendTriangle(corner(), corner(), corner());
            }
            foreach (bool check in new[] { true, false }) {
                var w = new MeshAlphaWrap(m) { Alpha = 0.1, Offset = 0.1 / 30, SkipNearFacets = true, FitToInput = true };
                if (!check) w.ConfigureFit = p => p.CheckUncovered = false;
                Assert.True(w.Compute(), w.Error);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(w.Result));
                Assert.Equal(!check, w.FitReport.KeptPlainWrap);
                // (not a number of offsets: seed 57 has a slot that the plain wrap closes, 4.6 offsets deep, and the fitted one too, 4 offsets)
                Assert.Equal(check, w.FitReport.InputToFittedMax <= w.FitReport.InputToWrapMax);
            }
        }

        // the angle pass goes on where the facets are far from the input, and leaves the near ones: with it on all of them the slotted block gets
        // more than a third of the triangles it has without the option
        [Fact]
        public void AnglePass_WorksOnFarFacetsOnly()
        {
            DMesh3 m = Slotted(new double[] { 1, 2, 3, 5, 6, 8 });
            MeshAlphaWrap w = Wrap(m, 2, 0.07, true);
            Assert.True(Count(w, "quality_points") > 0);
            var off = new MeshAlphaWrap(m) { Alpha = 2, Offset = 0.07, SkipNearFacets = true, RefineMinAngleDegrees = 0 };
            Assert.True(off.Compute(), off.Error);
            Assert.True(w.Result.TriangleCount < 1.25 * off.Result.TriangleCount, $"{w.Result.TriangleCount} with the angle pass, {off.Result.TriangleCount} without");
        }

        // a shallow groove: every facet is near, but its middle is farther from the input than any vertex. The bound has to hold it
        [Fact]
        public void ResultDistanceBound_HoldsInsideNearTriangles()
        {
            const double alpha = 2, offset = 0.2;
            var poly = new Polygon2d(new[] { new Vector2d(0, 0), new Vector2d(20, 0), new Vector2d(20, 10), new Vector2d(10.6, 10), new Vector2d(10, 9.85), new Vector2d(9.4, 10), new Vector2d(0, 10) });
            DMesh3 m = new TriangulatedPolygonGenerator { Polygon = new GeneralPolygon2d(poly) }.Generate().MakeDMesh();
            new MeshExtrudeMesh(m) { ExtrudedPositionF = (v, n, i) => v + new Vector3d(0, 0, 20) }.Extrude();
            MeshAlphaWrap w = Wrap(m, alpha, offset, true);
            var tree = new DMeshAABBTree3(m, true);
            double farthest = 0;
            foreach (int tid in w.Result.TriangleIndices()) {
                Index3i t = w.Result.GetTriangle(tid);
                for (int i = 0; i <= 20; ++i)
                    for (int j = 0; i + j <= 20; ++j) {
                        Vector3d p = (i * w.Result.GetVertex(t.a) + j * w.Result.GetVertex(t.b) + (20 - i - j) * w.Result.GetVertex(t.c)) / 20;
                        tree.FindNearestTriangle(p, out double sq);
                        farthest = Math.Max(farthest, Math.Sqrt(sq));
                    }
            }
            Assert.True(farthest > 1.2 * offset, $"the groove does not test the bound: {farthest / offset} offsets");
            Assert.True(farthest <= w.ResultDistanceBound * (1 + 1e-9), $"{farthest} from the input, bound {w.ResultDistanceBound}");
        }

        // out of splits: the answer has to be "beyond", else an opening could be lost
        [Fact]
        public void FacetReachesBeyond_OutOfSplits_CountsAsBeyond()
        {
            var grid = new List<Vector3d>();
            for (int i = 0; i <= 20; ++i) for (int j = 0; j <= 20; ++j) grid.Add(new Vector3d(0.1 * i, 0.1 * j, 0));
            var points = new AlphaWrapOracle(new List<Vector3d>(), grid);
            int na = -1, nb = -1, nc = -1;
            // (the farthest place between the points is 0.070711 away: no point is beyond 0.0708, but showing it takes many splits)
            Assert.True(points.FacetReachesBeyond(new Vector3d(0.1, 0.1, 0), new Vector3d(1.9, 0.2, 0), new Vector3d(0.3, 1.8, 0), 0.0708, out bool limit, ref na, ref nb, ref nc));
            Assert.True(limit);
        }
    }
}
