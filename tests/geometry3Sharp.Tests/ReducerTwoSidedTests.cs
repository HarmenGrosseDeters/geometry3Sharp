using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Reducer.MaxDeviationTwoSided (docs/design/BOUNDED_SIMPLIFICATION.md): the input stays within MaxDeviation of the
    /// result (h(M, S)), on top of MaxDeviation's h(S, M). Checked with MeshHausdorffDistance's certified bounds; the
    /// one-sided reduction of the same inputs is shown to violate h(M, S), so the tests exercise the option.
    /// </summary>
    public class ReducerTwoSidedTests
    {
        // a sphere with three narrow spikes of height 0.3 (a feature thinner than the tolerance), w the cap of 1 - cos
        static DMesh3 Spiky(int n, double w = 0.01)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = n }.Generate().MakeDMesh();
            var dirs = new[] { new Vector3d(1, 0.2, 0.1).Normalized, new Vector3d(-0.3, 1, 0.2).Normalized, new Vector3d(0.1, -0.4, -1).Normalized };
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v).Normalized;
                double s = 1;
                foreach (Vector3d d in dirs) { double c = p.Dot(d); if (c > 1 - w) s += 0.3 * (c - (1 - w)) / w; }
                m.SetVertex(v, p * s);
            }
            return m;
        }

        // an open heightfield on [0, 1]^2: its rim is where the one-sided reduction pulls away from the input
        static DMesh3 Terrain(int n)
        {
            var m = new DMesh3();
            int[,] ids = new int[n + 1, n + 1];
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i) {
                    double x = (double)i / n, y = (double)j / n;
                    ids[i, j] = m.AppendVertex(new Vector3d(x, y, 0.08 * Math.Sin(6 * x) * Math.Cos(5 * y) + 0.01 * Math.Sin(40 * x + 13 * y)));
                }
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    m.AppendTriangle(ids[i, j], ids[i + 1, j], ids[i + 1, j + 1]);
                    m.AppendTriangle(ids[i, j], ids[i + 1, j + 1], ids[i, j + 1]);
                }
            return m;
        }

        static DMesh3 Reduce(DMesh3 input, double eps, bool twoSided, out Reducer r, int target = 4)
        {
            var m = new DMesh3(input);
            r = new Reducer(m) { MaxDeviation = eps, MaxDeviationTwoSided = twoSided };
            r.ReduceToTriangleCount(target);
            return m;
        }

        static MeshHausdorffDistance Hausdorff(DMesh3 from, DMesh3 to, double tol)
        {
            var h = new MeshHausdorffDistance(from, to) { Symmetric = false, Tolerance = tol };
            Assert.True(h.Compute());
            return h;
        }

        // both directions within eps (certified upper bounds, to tol), and the result is valid
        static void AssertTwoSided(DMesh3 input, DMesh3 result, double eps, string what)
        {
            double tol = 1e-3 * eps;
            var back = Hausdorff(input, result, tol);
            var fwd = Hausdorff(result, input, tol);
            Assert.True(back.UpperBound <= eps + tol, $"{what}: h(input, result) <= {back.UpperBound / eps} eps");
            Assert.True(fwd.UpperBound <= eps + tol, $"{what}: h(result, input) <= {fwd.UpperBound / eps} eps");
            Assert.True(result.CheckValidity(eFailMode: FailMode.ReturnOnly), what);
            foreach (int v in result.VertexIndices()) Assert.True(result.GetVertex(v).IsFinite, what);
            Assert.Equal(input.IsClosed(), result.IsClosed());
            if (input.IsClosed())
                Assert.Equal("", MeshRobustRepair.NotCleanReason(result));
        }

        static void AssertSame(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.TriangleCount, b.TriangleCount);
            Assert.Equal(a.MaxVertexID, b.MaxVertexID);
            foreach (int v in a.VertexIndices()) Assert.Equal(a.GetVertex(v), b.GetVertex(v));
            foreach (int t in a.TriangleIndices()) Assert.Equal(a.GetTriangle(t), b.GetTriangle(t));
        }

        /// <summary> the one-sided reduction cuts the spikes and pulls away from the terrain's rim; the two-sided one does not </summary>
        /// (the cases are ones where the one-sided reduction provably leaves the input farther than eps: 1.015-1.18 eps)
        // Guide claim: remeshing-and-deformation#reducer
        [Theory]
        [InlineData("spiky", 16, 1e-2)]
        [InlineData("spiky", 16, 3e-3)]
        [InlineData("terrain", 14, 1e-2)]
        [InlineData("terrain", 20, 1e-3)]
        public void TwoSided_InputStaysWithinTolerance(string name, int n, double rel)
        {
            DMesh3 input = name == "spiky" ? Spiky(n) : Terrain(n);
            double eps = rel * input.CachedBounds.DiagonalLength;
            DMesh3 one = Reduce(input, eps, false, out Reducer _);
            DMesh3 two = Reduce(input, eps, true, out Reducer r);
            Assert.True(Hausdorff(input, one, 1e-3 * eps).LowerBound > eps, "the one-sided reduction keeps the input within eps: the case does not exercise the option");
            AssertTwoSided(input, two, eps, name);
            // it still reduces as far as the bound allows: few collapses are lost against the one-sided reduction
            Assert.True(two.TriangleCount < input.TriangleCount && two.TriangleCount <= 1.1 * one.TriangleCount + 8, $"{two.TriangleCount} (one-sided {one.TriangleCount}) of {input.TriangleCount} triangles");
            Assert.True(r.reverseCoverage.Refused > 0 && r.reverseCoverage.Committed > 0);
        }

        /// <summary> the invariant itself: every input triangle is within eps of the output triangles it keeps, all current </summary>
        [Fact]
        public void TwoSided_EveryInputTriangleWithinItsSet()
        {
            DMesh3 input = Terrain(14);
            double eps = 1e-2 * input.CachedBounds.DiagonalLength;
            DMesh3 two = Reduce(input, eps, true, out Reducer r);
            Assert.True(two.TriangleCount < 0.5 * input.TriangleCount);
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            foreach (int t in input.TriangleIndices()) {
                int[] deps = r.reverseCoverage.DependenciesOf(t);
                Assert.True(deps.Length > 0);
                var set = new DMesh3();
                foreach (int d in deps) {
                    Assert.True(two.IsTriangle(d), $"input {t}: {d} is not a triangle of the result");
                    two.GetTriVertices(d, ref a, ref b, ref c);
                    set.AppendTriangle(set.AppendVertex(a), set.AppendVertex(b), set.AppendVertex(c));
                }
                var single = new DMesh3();
                input.GetTriVertices(t, ref a, ref b, ref c);
                single.AppendTriangle(single.AppendVertex(a), single.AppendVertex(b), single.AppendVertex(c));
                var h = Hausdorff(single, set, 1e-3 * eps);
                Assert.True(h.UpperBound <= eps * (1 + 1e-3), $"input {t}: {h.UpperBound / eps} eps from its set");
            }
        }

        /// <summary> the certificate: a corner-only test would accept a triangle whose corners are near and whose middle is far </summary>
        [Fact]
        public void Within_ChecksTheInteriorNotOnlyTheCorners()
        {
            Vector3d p0 = new Vector3d(0, 0, 0), p1 = new Vector3d(1, 0, 0), p2 = new Vector3d(0, 1, 0);
            var corners = new List<Triangle3d>();
            foreach (Vector3d p in new[] { p0, p1, p2 })
                corners.Add(new Triangle3d(p + new Vector3d(-0.01, -0.01, 0), p + new Vector3d(0.01, -0.01, 0), p + new Vector3d(0, 0.01, 0)));
            var used = new List<int>();
            Assert.False(ReducerReverseCoverage.Within(p0, p1, p2, corners, 0.05, 6, used));
            // the same triangle under a plane at 0.04: within 0.05 (one candidate, by convexity), not within 0.03
            var plane = new List<Triangle3d> { new Triangle3d(new Vector3d(-1, -1, 0.04), new Vector3d(3, -1, 0.04), new Vector3d(-1, 3, 0.04)) };
            used.Clear();
            Assert.True(ReducerReverseCoverage.Within(p0, p1, p2, plane, 0.05, 0, used));
            Assert.Equal(new[] { 0 }, used.ToArray());
            Assert.False(ReducerReverseCoverage.Within(p0, p1, p2, plane, 0.03, 6, used));
            // two halves of the plane meeting under the triangle: no single one covers it, the subdivision (or covering) does
            var halves = new List<Triangle3d> {
                new Triangle3d(new Vector3d(-1, -1, 0.04), new Vector3d(3, -1, 0.04), new Vector3d(-1, 3, 0.04)),
                new Triangle3d(new Vector3d(3, -1, 0.04), new Vector3d(3, 3, 0.04), new Vector3d(-1, 3, 0.04)) };
            // (crosses the seam x + y = 2: corner sums 1.8, 2.1, 2.1)
            var small = new[] { new Vector3d(0.9, 0.9, 0), new Vector3d(1.2, 0.9, 0), new Vector3d(0.9, 1.2, 0) };
            used.Clear();
            Assert.False(ReducerReverseCoverage.Within(small[0], small[1], small[2], new List<Triangle3d> { halves[0] }, 0.05, 6, used));
            used.Clear();
            Assert.True(ReducerReverseCoverage.Within(small[0], small[1], small[2], halves, 0.05, 6, used));
            Assert.Contains(0, used); Assert.Contains(1, used);
            // without subdivision only the covering bound accepts this one: each corner lies on its own small candidate,
            // which is 1.49 or more from the other corners, and every point is within the circumradius 0.866 of a corner
            var q = new[] { new Vector3d(0, 0, 0), new Vector3d(1.5, 0, 0), new Vector3d(0.75, 0.75 * Math.Sqrt(3), 0) };
            var dots = new List<Triangle3d>();
            foreach (Vector3d p in q)
                dots.Add(new Triangle3d(p + new Vector3d(-0.01, -0.01, 0), p + new Vector3d(0.01, -0.01, 0), p + new Vector3d(0, 0.01, 0)));
            used.Clear();
            Assert.True(ReducerReverseCoverage.Within(q[0], q[1], q[2], dots, 1, 0, used));
            Assert.Equal(new[] { 0, 1, 2 }, used.OrderBy(k => k).ToArray());
            Assert.False(ReducerReverseCoverage.Within(q[0], q[1], q[2], dots, 0.8, 0, new List<int>()));
            Assert.False(ReducerReverseCoverage.Within(p0, p1, p2, new List<Triangle3d>(), 1, 6, new List<int>()));
        }

        /// <summary>
        /// a triangle across the edge between two candidates, at almost eps from both: cut along that edge each part has one candidate. (Splitting
        /// into 4 needs pieces of the size of the margin all along the edge, and gave up at the depth limit.)
        /// </summary>
        [Fact]
        public void Within_AcrossTheEdgesOfTheCandidates_NeedsNoSubdivision()
        {
            var p = new[] { new Vector3d(0.1, 0.2, 0), new Vector3d(1.9, 0.3, 0), new Vector3d(0.8, 1.7, 0) };
            // a fan of 8 around (1, 0.8), all at the height 0.04, and one far away
            Vector3d center = new Vector3d(1, 0.8, 0.04);
            var fan = new List<Triangle3d>();
            for (int i = 0; i < 8; ++i) {
                double a = 0.2 + i * Math.PI / 4, b = a + Math.PI / 4;
                fan.Add(new Triangle3d(center, center + 3 * new Vector3d(Math.Cos(a), Math.Sin(a), 0), center + 3 * new Vector3d(Math.Cos(b), Math.Sin(b), 0)));
            }
            fan.Add(new Triangle3d(new Vector3d(9, 9, 0), new Vector3d(10, 9, 0), new Vector3d(9, 10, 0)));
            var used = new List<int>();
            Assert.True(ReducerReverseCoverage.Within(p[0], p[1], p[2], fan, 0.04 * (1 + 1e-9), 1, used));
            Assert.Equal(Enumerable.Range(0, 8), used.Distinct().OrderBy(k => k));
            Assert.False(ReducerReverseCoverage.Within(p[0], p[1], p[2], fan, 0.04 * (1 - 1e-9), 10, new List<int>()));
            // one triangle of the fan missing: the hole is found
            for (int i = 0; i < 8; ++i) {
                var hole = new List<Triangle3d>(fan);
                hole.RemoveAt(i);
                Assert.False(ReducerReverseCoverage.Within(p[0], p[1], p[2], hole, 0.05, 8, new List<int>()), $"without {i}");
                // no more parts allowed after the first few: the subdivision decides, on both the fan and the hole
                for (int parts = 1; parts < 8; ++parts) {
                    Assert.False(ReducerReverseCoverage.Within(p[0], p[1], p[2], hole, 0.05, 8, new List<int>(), parts), $"without {i}, {parts} parts");
                    var usedParts = new List<int>();
                    Assert.True(ReducerReverseCoverage.Within(p[0], p[1], p[2], fan, 0.05, 8, usedParts, parts), $"{parts} parts");
                    Assert.Equal(Enumerable.Range(0, 8), usedParts.Distinct().OrderBy(k => k));
                }
            }
        }

        /// <summary> a corner of the triangle on the line of a cut belongs to both sides: the gap that begins at it is found on either </summary>
        [Fact]
        public void Within_GapAtACornerOnTheLineOfACut_IsFound()
        {
            Triangle3d tri(double ax, double ay, double bx, double by, double cx, double cy) => new Triangle3d(new Vector3d(ax, ay, 0), new Vector3d(bx, by, 0), new Vector3d(cx, cy, 0));
            void check(Triangle3d t, Triangle3d full, Triangle3d gap, Triangle3d whole) {
                foreach (bool swap in new[] { false, true }) {
                    var used = new List<int>();
                    List<Triangle3d> pair(Triangle3d a, Triangle3d b) => swap ? new List<Triangle3d> { b, a } : new List<Triangle3d> { a, b };
                    Assert.False(ReducerReverseCoverage.Within(t.V0, t.V1, t.V2, pair(full, gap), 0.1, 6, used));
                    Assert.True(ReducerReverseCoverage.Within(t.V0, t.V1, t.V2, pair(full, whole), 0.1, 1, used));
                }
            }
            // the line x = y through the corner (0, 0): below it one candidate, above it one that begins only at (1, 1)
            check(tri(0, 0, 4, 0, 0, 2), tri(-1, -1, 9, 9, 9, -1), tri(1, 1, 2, 2, 0, 2), tri(-1, -1, 9, 9, -1, 9));
            // and the candidate over the middle of the triangle is the one that begins at (1, 1)
            check(tri(0, 0, 5, 0.5, 4, 5), tri(-1, -1, 9, 9, -1, 9), tri(1, 1, 5, 5, 6, 0), tri(-1, -1, 9, 9, 9, -1));
        }

        // the certificate before the cuts (four-way splitting only)
        static bool Split(Vector3d p0, Vector3d p1, Vector3d p2, List<Triangle3d> tris, double eps, int depth)
        {
            double[] d(Vector3d p) => tris.Select(t => Math.Sqrt(new DistPoint3Triangle3(p, t).GetSquared())).ToArray();
            double[] a = d(p0), b = d(p1), c = d(p2);
            if (!(a.Min() <= eps && b.Min() <= eps && c.Min() <= eps)) return false;
            for (int k = 0; k < a.Length; ++k)
                if (Math.Max(a[k], Math.Max(b[k], c[k])) <= eps) return true;
            if (depth == 0) return false;
            Vector3d x = 0.5 * (p0 + p1), y = 0.5 * (p1 + p2), z = 0.5 * (p2 + p0);
            return Split(p0, x, z, tris, eps, depth - 1) && Split(x, p1, y, tris, eps, depth - 1) && Split(z, y, p2, tris, eps, depth - 1) && Split(x, y, z, tris, eps, depth - 1);
        }

        /// <summary> on rough fans: accepts all that the splitting accepts, and what it accepts holds at sample points, with the used candidates alone </summary>
        [Fact]
        public void Within_AcceptsWhatTheSplittingAccepts_AndOnlyWhatIsCovered()
        {
            var rnd = new Random(7);
            double r(double w) => w * (2 * rnd.NextDouble() - 1);
            int accepted = 0, refused = 0, more = 0, several = 0;
            for (int round = 0; round < 600; ++round) {
                int n = 3 + rnd.Next(6);
                double rough = 0.02 + 0.15 * rnd.NextDouble(), eps = 0.1;
                Vector3d center = new Vector3d(r(0.5), r(0.5), r(rough));
                var rim = Enumerable.Range(0, n).Select(i => { double a = (i + 0.6 * rnd.NextDouble()) * 2 * Math.PI / n, l = 0.6 + 1.5 * rnd.NextDouble(); return new Vector3d(l * Math.Cos(a), l * Math.Sin(a), r(rough)); }).ToArray();
                var fan = Enumerable.Range(0, n).Select(i => new Triangle3d(center, rim[i], rim[(i + 1) % n])).ToList();
                Vector3d p0 = new Vector3d(r(0.8), r(0.8), r(0.05)), p1 = new Vector3d(r(0.8), r(0.8), r(0.05)), p2 = new Vector3d(r(0.8), r(0.8), r(0.05));
                var used = new List<int>();
                bool now = ReducerReverseCoverage.Within(p0, p1, p2, fan, eps, 6, used), before = Split(p0, p1, p2, fan, eps, 6);
                Assert.True(now || !before, $"round {round}: the splitting accepts it");
                if (now && !before) more++;
                if (!now) { refused++; continue; }
                accepted++;
                if (used.Distinct().Count() > 1) several++;
                var kept = used.Distinct().Select(k => fan[k]).ToList();
                for (int i = 0; i <= 24; ++i)
                    for (int j = 0; i + j <= 24; ++j) {
                        Vector3d q = p0 + (i / 24.0) * (p1 - p0) + (j / 24.0) * (p2 - p0);
                        Assert.True(kept.Min(t => new DistPoint3Triangle3(q, t).GetSquared()) <= eps * eps * (1 + 1e-9), $"round {round}: a point is not covered");
                    }
            }
            Assert.True(accepted > 100 && refused > 100 && several > 50, $"{accepted} accepted ({several} by several), {refused} refused, {more} more than before");
        }

        /// <summary> invariance: the guarantee at every similarity, and the 2^k scales give the same reduction, scaled, bit for bit </summary>
        // Guide claim: remeshing-and-deformation#reducer
        [Fact]
        public void TwoSided_Invariance()
        {
            DMesh3 input = Terrain(16);
            double eps = 1e-2 * input.CachedBounds.DiagonalLength;
            DMesh3 baseRes = Reduce(input, eps, true, out Reducer _);
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 moved = new DMesh3(input);
                foreach (int v in moved.VertexIndices()) moved.SetVertex(v, sim.Apply(moved.GetVertex(v)));
                double e = sim.ApplyLength(eps);
                DMesh3 r = Reduce(moved, e, true, out Reducer _);
                AssertTwoSided(moved, r, e, sim.Name);
                Assert.True(r.TriangleCount < 0.5 * input.TriangleCount, $"{sim.Name}: {r.TriangleCount}");
                if (sim.IsExact) {
                    Assert.Equal(baseRes.TriangleCount, r.TriangleCount);
                    foreach (int v in baseRes.VertexIndices()) Assert.Equal(sim.Apply(baseRes.GetVertex(v)), r.GetVertex(v));
                }
            }
        }

        /// <summary> reuse: repeated reductions on one Reducer stay within eps of the original, in both directions </summary>
        [Fact]
        public void TwoSided_RepeatedReductions_StayWithinToleranceOfTheOriginal()
        {
            // (a terrain whose one-sided reduction leaves its rim farther than eps, small enough to stay well under 5 s)
            DMesh3 input = Terrain(14);
            double eps = 1e-2 * input.CachedBounds.DiagonalLength;
            var m = new DMesh3(input);
            var r = new Reducer(m) { MaxDeviation = eps, MaxDeviationTwoSided = true };
            r.ReduceToTriangleCount(input.TriangleCount / 2);
            int first = m.TriangleCount;
            AssertTwoSided(input, m, eps, "first");
            r.ReduceToEdgeLength(0.1 * input.CachedBounds.DiagonalLength);
            r.ReduceToTriangleCount(4);
            Assert.True(m.TriangleCount < first);
            AssertTwoSided(input, m, eps, "after three reductions");
        }

        /// <summary> determinism: the per-input certificates run in parallel; serial gives the same mesh, and so do repeated runs </summary>
        [Fact]
        public void TwoSided_ParallelEqualsSerial_AndRepeatable()
        {
            DMesh3 input = Spiky(16);
            double eps = 1e-2 * input.CachedBounds.DiagonalLength;
            DMesh3 p1 = Reduce(input, eps, true, out Reducer r1), p2 = Reduce(input, eps, true, out Reducer _), serial;
            gParallel.SerialOnThisThread = true;
            try { serial = Reduce(input, eps, true, out Reducer _); } finally { gParallel.SerialOnThisThread = false; }
            AssertSame(p1, p2);
            AssertSame(p1, serial);
            // (at 8 or more affected inputs a collapse certifies them through gParallel)
            Assert.True(r1.reverseCoverage.Certified >= 8 * (r1.reverseCoverage.Committed + r1.reverseCoverage.Refused), "the parallel path is taken");
        }

        /// <summary> on by default: the same result bit for bit as set to true; without MaxDeviation it does nothing </summary>
        [Fact]
        public void TwoSided_OnByDefault_AndNoEffectWithoutMaxDeviation()
        {
            Assert.True(new Reducer(new DMesh3()).MaxDeviationTwoSided);
            DMesh3 input = Spiky(10);
            double eps = 3e-3 * input.CachedBounds.DiagonalLength;
            var a = new DMesh3(input); var ra = new Reducer(a) { MaxDeviation = eps }; ra.ReduceToTriangleCount(4);
            DMesh3 b = Reduce(input, eps, true, out Reducer _);
            AssertSame(a, b);
            Assert.True(ra.DeviationIsTwoSided);
            AssertTwoSided(input, a, eps, "default");
            var c = new DMesh3(input); var rc = new Reducer(c); rc.ReduceToTriangleCount(50);
            var d = new DMesh3(input); new Reducer(d) { MaxDeviationTwoSided = false }.ReduceToTriangleCount(50);
            AssertSame(c, d);
            Assert.False(rc.DeviationIsTwoSided);
            Assert.Null(rc.reverseCoverage);
        }

        /// <summary> where the second direction cannot be kept, the default reduces as with it switched off, and says so </summary>
        [Fact]
        public void TwoSided_ByDefault_ReducesOneSidedWhereItCannotKeepTheBound()
        {
            DMesh3 input = Terrain(10);
            double eps = 3e-3 * input.CachedBounds.DiagonalLength;
            Action<string, Func<DMesh3, Reducer>, Action<Reducer>> same = (what, make, act) => {
                var a = new DMesh3(input); var ra = make(a); act(ra);
                var b = new DMesh3(input); var rb = make(b); rb.MaxDeviationTwoSided = false; act(rb);
                AssertSame(a, b);
                Assert.False(ra.DeviationIsTwoSided, what);
                Assert.True(a.TriangleCount < input.TriangleCount, what);
            };
            Func<DMesh3, Reducer> plain = m => new Reducer(m) { MaxDeviation = eps };
            Action<Reducer> all = r => r.ReduceToTriangleCount(4);
            same("projection after", m => { var r = plain(m); r.SetProjectionTarget(new MeshProjectionTarget(new DMesh3(input), null)); return r; }, all);
            same("own reference", m => { var r = plain(m); r.SetDeviationReference(input); return r; }, all);
            same("reference between", plain, r => { r.ReduceToTriangleCount(100); r.SetDeviationReference(input); all(r); });
            same("derived class", m => new EditingReducer(m, edit: false) { MaxDeviation = eps }, all);
            same("pairing", m => new Reducer(m) { MaxDeviation = eps, PairCoincidentVertices = true }, all);

            // a change between two reductions: the second one is one-sided
            foreach (Action<Reducer> change in new Action<Reducer>[] { r => r.MaxDeviation = 2 * eps,
                    r => { int v = r.Mesh.VertexIndices().First(); r.Mesh.SetVertex(v, r.Mesh.GetVertex(v) + new Vector3d(0, 0, 1e-9)); } }) {
                var r = plain(new DMesh3(input));
                r.ReduceToTriangleCount(180);
                Assert.True(r.DeviationIsTwoSided);
                change(r);
                all(r);
                Assert.False(r.DeviationIsTwoSided);
                Assert.True(r.Mesh.TriangleCount < 180, $"{r.Mesh.TriangleCount}");
            }
        }

        /// <summary> the cases where the bound cannot be kept are refused with a clear message, before any change </summary>
        [Fact]
        public void TwoSided_RefusesWhatItCannotKeep()
        {
            DMesh3 input = Terrain(10);
            double eps = 3e-3 * input.CachedBounds.DiagonalLength;
            Action<Action<Reducer>, Action<Reducer>> refused = (setup, act) => {
                var m = new DMesh3(input);
                var r = new Reducer(m) { MaxDeviation = eps, MaxDeviationTwoSided = true };
                setup(r);
                int stamp = m.ShapeTimestamp;
                var ex = Assert.Throws<InvalidOperationException>(() => act(r));
                Assert.Contains("MaxDeviationTwoSided", ex.Message);
                Assert.Equal(stamp, m.ShapeTimestamp);
            };
            refused(r => r.SetProjectionTarget(new MeshProjectionTarget(new DMesh3(input), null)), r => r.FastCollapsePass(0.5));
            refused(r => r.SetDeviationReference(input), r => r.ReduceToTriangleCount(4));
            refused(r => { r.ReduceToTriangleCount(100); r.SetDeviationReference(input); }, r => r.ReduceToTriangleCount(4));
            refused(r => { r.MaxDeviationTwoSided = false; r.ReduceToTriangleCount(100); r.MaxDeviationTwoSided = true; }, r => r.ReduceToTriangleCount(4));
            refused(r => { r.ReduceToTriangleCount(100); r.MaxDeviation = 2 * eps; }, r => r.ReduceToTriangleCount(4));
            refused(r => { r.ReduceToTriangleCount(100); r.Mesh.SetVertex(r.Mesh.VertexIndices().First(), Vector3d.Zero); }, r => r.ReduceToTriangleCount(4));
            refused(r => r.SetProjectionTarget(new MeshProjectionTarget(new DMesh3(input), null)), r => r.ReduceToTriangleCount(4));
            Assert.Throws<ArgumentException>(() => new PartitionedReducer { Configure = r => r.MaxDeviationTwoSided = true }.Reduce(input, 1e-3));
        }

        static DMesh3 FastPass(DMesh3 input, double eps, bool twoSided, double len) { return FastPass(input, eps, twoSided, len, out Reducer _); }

        static DMesh3 FastPass(DMesh3 input, double eps, bool twoSided, double len, out Reducer r)
        {
            var m = new DMesh3(input);
            r = new Reducer(m) { MaxDeviation = eps, MaxDeviationTwoSided = twoSided };
            r.FastCollapsePass(len, 5);
            return m;
        }

        /// <summary> FastCollapsePass (midpoint collapses of short edges) keeps the bound too; one-sided it cuts the spikes and the rim </summary>
        /// (cases where the one-sided pass provably leaves the input farther than eps: 1.03 and 1.37 eps)
        [Theory]
        [InlineData("spiky", 16)]
        [InlineData("terrain", 20)]
        public void TwoSided_FastCollapsePass_InputStaysWithinTolerance(string name, int n)
        {
            DMesh3 input = name == "spiky" ? Spiky(n) : Terrain(n);
            double diag = input.CachedBounds.DiagonalLength, eps = 1e-2 * diag;
            DMesh3 one = FastPass(input, eps, false, 0.05 * diag), two = FastPass(input, eps, true, 0.05 * diag, out Reducer r);
            Assert.True(Hausdorff(input, one, 1e-3 * eps).LowerBound > eps, "the one-sided pass keeps the input within eps: the case does not exercise the option");
            AssertTwoSided(input, two, eps, name);
            Assert.True(two.TriangleCount < 0.5 * input.TriangleCount && two.TriangleCount <= 1.1 * one.TriangleCount + 8, $"{two.TriangleCount} (one-sided {one.TriangleCount}) of {input.TriangleCount} triangles");
            Assert.True(r.reverseCoverage.Refused > 0 && r.reverseCoverage.Committed > 0);
        }

        /// <summary> the closed hint on an open mesh lets the pass move the rim: one-sided far off, two-sided within eps </summary>
        [Fact]
        public void TwoSided_FastCollapsePass_ClosedHintOnAnOpenMesh()
        {
            DMesh3 input = Terrain(20);
            double diag = input.CachedBounds.DiagonalLength, eps = 1e-2 * diag;
            var one = new DMesh3(input); new Reducer(one) { MaxDeviation = eps, MaxDeviationTwoSided = false }.FastCollapsePass(0.1 * diag, 5, true);
            var two = new DMesh3(input); new Reducer(two) { MaxDeviation = eps, MaxDeviationTwoSided = true }.FastCollapsePass(0.1 * diag, 5, true);
            Assert.True(Hausdorff(input, one, 1e-3 * eps).LowerBound > eps);
            AssertTwoSided(input, two, eps, "closed hint");
            Assert.True(two.TriangleCount < input.TriangleCount);
        }

        /// <summary> determinism of the fast pass: parallel equals serial, repeated runs equal </summary>
        [Fact]
        public void TwoSided_FastCollapsePass_ParallelEqualsSerial_AndRepeatable()
        {
            DMesh3 input = Spiky(16);
            double diag = input.CachedBounds.DiagonalLength, eps = 1e-2 * diag;
            DMesh3 p1 = FastPass(input, eps, true, 0.05 * diag, out Reducer r1), p2 = FastPass(input, eps, true, 0.05 * diag), serial;
            gParallel.SerialOnThisThread = true;
            try { serial = FastPass(input, eps, true, 0.05 * diag); } finally { gParallel.SerialOnThisThread = false; }
            AssertSame(p1, p2);
            AssertSame(p1, serial);
            // (at 8 or more affected inputs a collapse certifies them through gParallel)
            Assert.True(r1.reverseCoverage.Certified >= 8 * (r1.reverseCoverage.Committed + r1.reverseCoverage.Refused), "the parallel path is taken");
        }

        /// <summary> reuse across entry points: a fast pass, then a quadric reduction on the same Reducer, both within eps of the original </summary>
        [Fact]
        public void TwoSided_FastCollapsePassThenReduction()
        {
            DMesh3 input = Terrain(14);
            double diag = input.CachedBounds.DiagonalLength, eps = 1e-2 * diag;
            var m = new DMesh3(input);
            var r = new Reducer(m) { MaxDeviation = eps, MaxDeviationTwoSided = true };
            r.FastCollapsePass(0.2 * diag, 5);
            int afterFast = m.TriangleCount;
            Assert.True(afterFast < input.TriangleCount);
            AssertTwoSided(input, m, eps, "after the fast pass");
            r.ReduceToTriangleCount(m.TriangleCount * 3 / 4);
            int afterReduce = m.TriangleCount;
            Assert.True(afterReduce < afterFast);
            AssertTwoSided(input, m, eps, "after the reduction");
            // and the other order: a fast pass (twice) after a reduction, still against the original
            r.FastCollapsePass(0.3 * diag, 5);
            r.FastCollapsePass(0.4 * diag, 5);
            AssertTwoSided(input, m, eps, "after two more fast passes");
            r.ReduceToTriangleCount(4);
            AssertTwoSided(input, m, eps, "at the end");
            Assert.True(m.TriangleCount < afterReduce);
        }

        /// <summary> invariance of the fast pass: the guarantee at every similarity, 2^k scales bit for bit </summary>
        [Fact]
        public void TwoSided_FastCollapsePass_Invariance()
        {
            DMesh3 input = Terrain(16);
            double diag = input.CachedBounds.DiagonalLength, eps = 1e-2 * diag;
            DMesh3 baseRes = FastPass(input, eps, true, 0.05 * diag);
            Assert.True(baseRes.TriangleCount < 0.5 * input.TriangleCount);
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 moved = new DMesh3(input);
                foreach (int v in moved.VertexIndices()) moved.SetVertex(v, sim.Apply(moved.GetVertex(v)));
                DMesh3 r = FastPass(moved, sim.ApplyLength(eps), true, sim.ApplyLength(0.05 * diag));
                AssertTwoSided(moved, r, sim.ApplyLength(eps), sim.Name);
                if (sim.IsExact) {
                    Assert.Equal(baseRes.TriangleCount, r.TriangleCount);
                    foreach (int v in baseRes.VertexIndices()) Assert.Equal(sim.Apply(baseRes.GetVertex(v)), r.GetVertex(v));
                }
            }
        }

        // a subclass that edits the mesh in OnEdgeCollapse, and one with its own pass that calls CollapseEdge directly
        sealed class EditingReducer : Reducer
        {
            int n;
            readonly bool edit;
            public EditingReducer(DMesh3 m, bool edit = true) : base(m) { this.edit = edit; }
            protected override void OnEdgeCollapse(int edgeID, int va, int vb, DMesh3.EdgeCollapseInfo info)
            {
                if (edit && ++n == 5) mesh.SetVertex(va, mesh.GetVertex(va));
            }
        }

        sealed class OwnPassReducer : Reducer
        {
            public OwnPassReducer(DMesh3 m) : base(m) { }
            public void CollapseFirstEdge() { CollapseEdge(mesh.EdgeIndices().First(), Vector3d.Zero, out int _); }
        }

        /// <summary> edits the coverage cannot see are refused when they happen, not silently passed </summary>
        [Fact]
        public void TwoSided_RefusesEditsBySubclasses()
        {
            DMesh3 input = Terrain(10);
            double eps = 3e-3 * input.CachedBounds.DiagonalLength;
            var e = new EditingReducer(new DMesh3(input)) { MaxDeviation = eps, MaxDeviationTwoSided = true };
            var ex = Assert.Throws<InvalidOperationException>(() => e.ReduceToTriangleCount(4));
            Assert.Contains("OnEdgeCollapse", ex.Message);
            var o = new OwnPassReducer(new DMesh3(input)) { MaxDeviation = eps, MaxDeviationTwoSided = true };
            ex = Assert.Throws<InvalidOperationException>(() => o.CollapseFirstEdge());
            Assert.Contains("MaxDeviationTwoSided", ex.Message);
        }

        // A large reduction makes millions of certificates: they reuse their lists (#4171). Before, this reduction allocated 1,157 MB, now 835 MB.
        [Fact]
        public void TwoSidedReductionAllocatesLittle()
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 41 }.Generate().MakeDMesh();
            gParallel.SerialOnThisThread = true;
            try {
                var r = new Reducer(m) { MaxDeviation = 0.01, MaxDeviationTwoSided = true };
                long before = GC.GetAllocatedBytesForCurrentThread();
                r.ReduceToTriangleCount(4);
                long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
                Assert.InRange(m.TriangleCount, 50, 5000);
                Assert.True(bytes < 1_000_000_000, $"{bytes} bytes");
            } finally { gParallel.SerialOnThisThread = false; }
        }

        /// <summary> a non-finite vertex elsewhere does not stop the option: the finite part reduces, both directions within eps </summary>
        [Fact]
        public void TwoSided_InputWithANonFiniteTriangle()
        {
            DMesh3 input = Terrain(14);
            DMesh3 finite = new DMesh3(input);
            double eps = 1e-2 * input.CachedBounds.DiagonalLength;
            int a = input.AppendVertex(new Vector3d(5, 5, 0)), b = input.AppendVertex(new Vector3d(6, 5, 0)), c = input.AppendVertex(new Vector3d(5, double.NaN, 0));
            int bad = input.AppendTriangle(a, b, c);
            var m = new DMesh3(input);
            var r = new Reducer(m) { MaxDeviation = eps, MaxDeviationTwoSided = true };
            r.ReduceToTriangleCount(4);
            Assert.True(m.IsTriangle(bad));
            m.RemoveTriangle(bad, true, false);
            Assert.True(m.TriangleCount < 0.5 * finite.TriangleCount, $"{m.TriangleCount}");
            AssertTwoSided(finite, m, eps, "finite part");
        }
    }
}
