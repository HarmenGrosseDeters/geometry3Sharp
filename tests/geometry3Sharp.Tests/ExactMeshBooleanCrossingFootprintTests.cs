using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Reflection;
using g3;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2409 B1: the crossing grid of carried_crossings drops the candidates whose footprint in the input triangle's plane
    /// (U meet plane(t)) the step cannot meet, and those on one side of both ends. The filter must change no step: the verify
    /// mode of the operation runs every step on all candidates as well and throws where the two differ. The footprint
    /// itself is checked against exact arithmetic (it contains the exact ends of U meet plane(t)).
    /// </summary>
    public class ExactMeshBooleanCrossingFootprintTests
    {
        // the operation without the filter, with it, and with it in the verify mode (a step that differs from all candidates throws)
        static ExactMeshBoolean Both(DMesh3 a, DMesh3 b, Ops op)
        {
            ExactMeshBoolean off = Run(a, b, op, false), on = Run(a, b, op, true), verified = Run(a, b, op, true, verify: true);
            AssertSame(off, on);
            Assert.Equal("", Invariance.Difference(off.Result, verified.Result));
            return on;
        }

        static ExactMeshBoolean Run(DMesh3 a, DMesh3 b, Ops op, bool footprint, bool verify = false)
        {
            var s = new ExactMeshBoolean(a, b, op) { AllowOpenMeshes = true, TracedOpenWinding = true, PerPatchOpenWinding = false,
                CrossingFootprint = footprint, VerifyCrossingFootprint = verify };
            Assert.True(s.Compute(), s.Error);
            return s;
        }

        static readonly string[] StepCounts = { "l2_traced", "l2_carried", "l2_direct", "l2_cross_steps", "l2_cross_fallbacks", "l2_exact_centroids" };

        static void AssertSame(ExactMeshBoolean off, ExactMeshBoolean on)
        {
            Assert.Equal("", Invariance.Difference(off.Result, on.Result));
            foreach (string c in StepCounts)
                Assert.Equal(off.Counts[c], on.Counts[c]);
            // (the filter decides sides the visitor would have computed: never more exact ones)
            Assert.True(on.Counts["l2_exact_sides"] <= off.Counts["l2_exact_sides"], $"{on.Counts["l2_exact_sides"]} exact sides with the filter, {off.Counts["l2_exact_sides"]} without");
            // (the filter only splits the candidates the grid finds into those visited and those dropped; none off)
            Assert.Equal(0, off.TracedGridSkipped);
            Assert.Equal(off.TracedGridVisited, on.TracedGridVisited + on.TracedGridSkipped);
        }

        // ---- the lattice boxes: coordinates of whole numbers, so that centroids and corners meet other triangles' planes exactly ----
        // a box [lo, lo + size] with k x k cells per face (size a multiple of k), the +z face left out where open
        internal static DMesh3 LatticeBox(Vector3i lo, int size, int k, bool open, bool flipDiagonals = false, double shiftX = 0)
        {
            var m = new DMesh3();
            var ids = new Dictionary<(int, int, int), int>();
            Func<int, int, int, int> vertex = (x, y, z) => {
                int id;
                if (ids.TryGetValue((x, y, z), out id) == false)
                    ids[(x, y, z)] = id = m.AppendVertex(new Vector3d(shiftX + lo.x + x * size / (double)k, lo.y + y * size / (double)k, lo.z + z * size / (double)k));
                return id;
            };
            for (int a = 0; a < 3; ++a)
                for (int side = 0; side < 2; ++side) {
                    if (open && a == 2 && side == 1)
                        continue;
                    int bb = (a + 1) % 3, cc = (a + 2) % 3;
                    Func<int, int, int> at = (u, v) => {
                        var c = new int[3];
                        c[a] = side * k; c[bb] = u; c[cc] = v;
                        return vertex(c[0], c[1], c[2]);
                    };
                    for (int u = 0; u < k; ++u)
                        for (int v = 0; v < k; ++v) {
                            int p00 = at(u, v), p10 = at(u + 1, v), p11 = at(u + 1, v + 1), p01 = at(u, v + 1);
                            bool diag = ((u + v) % 2 == 0) != flipDiagonals;
                            int[][] t = diag ? new[] { new[] { p00, p10, p11 }, new[] { p00, p11, p01 } } : new[] { new[] { p00, p10, p01 }, new[] { p10, p11, p01 } };
                            foreach (int[] f in t)
                                m.AppendTriangle(side == 1 ? new Index3i(f[0], f[1], f[2]) : new Index3i(f[0], f[2], f[1]));
                        }
                }
            return m;
        }

        public static IEnumerable<object[]> LatticeCases()
        {
            // (open box A, box B: its corner, size and the cells per face; shifts that put B's faces on A's lattice planes or between them)
            int n = 0;
            foreach (Ops op in new[] { Ops.Union, Ops.Difference })
                foreach (var (ox, oy, oz) in new[] { (3, 3, 3), (2, 4, 0), (4, 2, 5), (0, 3, 3), (3, 3, -2), (5, 5, 4) })
                    foreach (int sb in new[] { 12 })
                        yield return new object[] { op, ox, oy, oz, sb, true, n++ % 3 == 0 ? 0.37 : 0.0 };
        }

        [Theory]
        [MemberData(nameof(LatticeCases))]
        public void LatticeBoxes_FilterChangesNoStep(Ops op, int ox, int oy, int oz, int sb, bool open, double shiftX)
        {
            DMesh3 a = LatticeBox(new Vector3i(0, 0, 0), 12, 6, true), b = LatticeBox(new Vector3i(ox, oy, oz), sb, 6, open, true, shiftX);
            ExactMeshBoolean on = Both(a, b, op);
            // (a shift of 0.37 in x leaves the planes of y and z on the lattice: some candidates are dropped, some are on a plane)
            if (shiftX != 0 && ox == 3 && op == Ops.Union) {
                Assert.Equal(102, on.TracedGridVisited);
                Assert.Equal(25, on.TracedGridSkipped);
            }
        }

        static readonly Dictionary<(string, Ops), (long, long)> PinnedCounts = new Dictionary<(string, Ops), (long, long)> {
            [("open spheres", Ops.Union)] = (332, 452), [("open spheres", Ops.Intersection)] = (332, 452), [("open spheres", Ops.Difference)] = (332, 452),
            [("near a hole", Ops.Union)] = (44, 71), [("near a hole", Ops.Intersection)] = (44, 84), [("near a hole", Ops.Difference)] = (44, 71),
            [("duplicate triangles", Ops.Union)] = (210, 254), [("duplicate triangles", Ops.Intersection)] = (210, 424), [("duplicate triangles", Ops.Difference)] = (210, 254),
        };

        public static IEnumerable<object[]> Cases()
        {
            foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference })
                foreach (string name in new[] { "open spheres", "near a hole", "duplicate triangles" })
                    yield return new object[] { name, op };
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void TracedCases_FilterChangesNoStep(string name, Ops op)
        {
            (DMesh3 a, DMesh3 b) = ExactMeshBooleanTestsTraced.Inputs(name);
            ExactMeshBoolean on = Both(a, b, op);
            // pinned: the candidates the grids pass (visited) and drop (skipped). A weaker filter lowers the second, a defect that drops
            // more lowers the first; every case is checked against all candidates in the verify mode above
            (long visited, long skipped) = PinnedCounts[(name, op)];
            Assert.Equal(visited, on.TracedGridVisited);
            Assert.Equal(skipped, on.TracedGridSkipped);
        }

        // Slow: the knot, the case of the pinned counts (5 s with the verify mode)
        [Trait("Category", "Slow")]
        [Fact]
        public void Knot_FilterChangesNoStep_AndNoExactSideIsAdded()
        {
            (DMesh3 a, DMesh3 b) = ExactMeshBooleanTestsTraced.Inputs("knot");
            Both(a, b, Ops.Difference);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Filter_ChangesNoResult_UnderSimilarity(string name)
        {
            Similarity sim = Similarity.ByName(name);
            (DMesh3 a, DMesh3 b) = ExactMeshBooleanTestsTraced.Inputs("open spheres");
            DMesh3 ta = Invariance.Transformed(a, sim), tb = Invariance.Transformed(b, sim);
            ExactMeshBoolean on = Both(ta, tb, Ops.Union);
            if (sim.IsExact) {
                // (a power of two: the same result, scaled, bit for bit)
                ExactMeshBoolean plain = Run(a, b, Ops.Union, true);
                Assert.Equal("", Invariance.Difference(plain.Result, Invariance.MappedBack(on.Result, sim)));
                foreach (string c in StepCounts)
                    Assert.Equal(plain.Counts[c], on.Counts[c]);
            }
        }

        [Fact]
        public void Filter_SerialEqualsParallel_RepeatedAndReused()
        {
            (DMesh3 a, DMesh3 b) = ExactMeshBooleanTestsTraced.Inputs("near a hole");
            ExactMeshBoolean serial;
            gParallel.SerialOnThisThread = true;
            try {
                serial = Run(a, b, Ops.Union, true);
            } finally {
                gParallel.SerialOnThisThread = false;
            }
            var reused = new ExactMeshBoolean(a, b, Ops.Union) { AllowOpenMeshes = true, TracedOpenWinding = true, PerPatchOpenWinding = false, CrossingFootprint = true };
            for (int run = 0; run < 3; ++run) {
                Assert.True(reused.Compute(), reused.Error);
                Assert.Equal("", Invariance.Difference(serial.Result, reused.Result));
                foreach (string c in StepCounts.Concat(new[] { "l2_exact_sides" }))
                    Assert.Equal(serial.Counts[c], reused.Counts[c]);
                Assert.Equal(serial.TracedGridVisited, reused.TracedGridVisited);
                Assert.Equal(serial.TracedGridSkipped, reused.TracedGridSkipped);
            }
        }

        // ---- the grid ----
        static T F<T>(object o, string name)
        {
            return (T)o.GetType().GetField(name, BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public).GetValue(o);
        }

        // the exact end of U meet plane(t) on the edge k -> l (null: the edge does not meet the plane), W = 1 corners
        static ExactPoint3 CrossingPoint(ExactMeshArrangement arr, ExactMeshArrangement.InputTriangle t, int ck, int cl, out bool onlyK)
        {
            ExactPoint3 a = arr.Exact(ck), b = arr.Exact(cl);
            Assert.True(a.W.IsOne && b.W.IsOne, "corner with W != 1");
            BigInteger na = t.NX * a.X + t.NY * a.Y + t.NZ * a.Z - t.P.D, nb = t.NX * b.X + t.NY * b.Y + t.NZ * b.Z - t.P.D;
            onlyK = false;
            if (na.Sign == 0) { onlyK = true; return a; }
            if (nb.Sign == 0 || na.Sign == nb.Sign)
                return default(ExactPoint3);
            BigInteger den = na - nb;
            BigInteger x = na * b.X - nb * a.X, y = na * b.Y - nb * a.Y, z = na * b.Z - nb * a.Z;
            if (den.Sign < 0) { x = -x; y = -y; z = -z; den = -den; }
            return ExactPoint3.Create(x, y, z, den);
        }

        // the footprint of every partner of every triangle contains the exact ends of U meet plane(t): the box and the interval of n . x
        static void AssertFootprintsContainTheExactEnds(ExactMeshBoolean op, ExactMeshArrangement arr, int minEnds, int minThin, int minVertexOnPlane)
        {
            int checkedEnds = 0, boxes = 0, narrow = 0, onPlane = 0;
            for (int ti = 0; ti < arr.Triangles.Count; ++ti) {
                var t = arr.Triangles[ti];
                if (t.Degenerate)
                    continue;
                for (int m = 0; m < 2; ++m) {
                    var grid = new ExactMeshBoolean.CrossingGrid(op, t, m);
                    int[] tri = F<int[]>(grid, "tri");
                    double[] fp = F<double[]>(grid, "fp");
                    bool[] has = F<bool[]>(grid, "hasFp");
                    int ci = F<int>(grid, "i"), cj = F<int>(grid, "j");
                    for (int k = 0; k < tri.Length; ++k) {
                        var U = arr.Triangles[tri[k]];
                        Assert.True(has[k], "no footprint for a finite triangle");
                        ++boxes;
                        int o = 9 * k;
                        double x0 = fp[o], y0 = fp[o + 1], x1 = fp[o + 2], y1 = fp[o + 3], nx = fp[o + 4], ny = fp[o + 5], lo = fp[o + 6], hi = fp[o + 7];
                        if (x0 <= x1 && hi - lo < 1e-3 * fp[o + 8])
                            ++narrow;       // (a thin hull: the footprint is a segment, not the box of the triangle)
                        int[] c = { U.Corners[0], U.Corners[1], U.Corners[2] };
                        for (int e = 0; e < 3; ++e) {
                            bool onlyK;
                            ExactPoint3 p = CrossingPoint(arr, t, c[e], c[(e + 1) % 3], out onlyK);
                            if (p.W.IsZero)
                                continue;
                            if (onlyK)
                                ++onPlane;
                            ++checkedEnds;
                            Assert.True(ExactBooleanBoundValueTests.CompareToDouble(p, ci, x0) >= 0 && ExactBooleanBoundValueTests.CompareToDouble(p, ci, x1) <= 0, $"t {ti} U {tri[k]}: end outside the box in x");
                            Assert.True(ExactBooleanBoundValueTests.CompareToDouble(p, cj, y0) >= 0 && ExactBooleanBoundValueTests.CompareToDouble(p, cj, y1) <= 0, $"t {ti} U {tri[k]}: end outside the box in y");
                            // n . x in [lo, hi], exactly: (Sx X + Sy Y) / W against the scaled bounds
                            BigInteger sx = ExactBooleanBoundValueTests.Scaled(nx), sy = ExactBooleanBoundValueTests.Scaled(ny);
                            BigInteger px = ci == 0 ? p.X : ci == 1 ? p.Y : p.Z, py = cj == 0 ? p.X : cj == 1 ? p.Y : p.Z;
                            BigInteger v = sx * px + sy * py;
                            Assert.True(v >= ExactBooleanBoundValueTests.Scaled(lo) * p.W && v <= ExactBooleanBoundValueTests.Scaled(hi) * p.W, $"t {ti} U {tri[k]}: end outside the interval of n . x");
                        }
                    }
                }
            }
            Assert.True(checkedEnds >= minEnds, $"{checkedEnds} ends checked");
            Assert.True(narrow >= minThin, $"{narrow} of {boxes} footprints are thin");
            Assert.True(onPlane >= minVertexOnPlane, $"{onPlane} corners on the plane");
        }

        [Fact]
        public void Footprint_ContainsTheExactEndsOfTheIntersectionWithThePlane()
        {
            var f = ExactBooleanBoundValueTests.Fixture.Generic.Value;
            AssertFootprintsContainTheExactEnds(f.Op, f.Arr, 50, 10, 0);
        }

        // corners of U exactly on plane(t) (lattice boxes: the faces of one lie on planes of the other), where the side of the corner is undecided
        [Fact]
        public void Footprint_ContainsTheExactEnds_WhereCornersLieOnThePlane()
        {
            DMesh3 a = LatticeBox(new Vector3i(0, 0, 0), 12, 6, true), b = LatticeBox(new Vector3i(4, 2, 6), 12, 6, true, true, 0.37);
            ExactMeshBoolean op = Run(a, b, Ops.Union, true);
            AssertFootprintsContainTheExactEnds(op, op.Arrangement, 100, 10, 20);
        }

        // a face of the second box in the plane of a face of the first: every corner of that partner is undecided, its footprint is the
        // triangle itself (the boxes of its corners)
        [Fact]
        public void Footprint_ContainsTheExactEnds_OfACoplanarPartner()
        {
            DMesh3 a = LatticeBox(new Vector3i(0, 0, 0), 12, 6, true), b = LatticeBox(new Vector3i(4, 2, 0), 12, 6, true, true, 0.37);
            ExactMeshBoolean op = Run(a, b, Ops.Union, true);
            AssertFootprintsContainTheExactEnds(op, op.Arrangement, 100, 0, 20);
        }

        // the axis normal to the footprint: a query box in the corner of the box of a diagonal footprint that the segment does not reach is a
        // miss, the box around the middle of the footprint is not
        [Fact]
        public void FootprintMisses_TheNormalAxisSeparatesTheCornerOfTheBoxOfADiagonalFootprint()
        {
            var f = ExactBooleanBoundValueTests.Fixture.Generic.Value;
            var arr = f.Arr;
            MethodInfo misses = typeof(ExactMeshBoolean.CrossingGrid).GetMethod("footprint_misses", BindingFlags.Instance | BindingFlags.NonPublic);
            int separated = 0, diagonal = 0;
            for (int ti = 0; ti < arr.Triangles.Count; ++ti) {
                var t = arr.Triangles[ti];
                if (t.Degenerate)
                    continue;
                for (int m = 0; m < 2; ++m) {
                    var grid = new ExactMeshBoolean.CrossingGrid(f.Op, t, m);
                    double[] fp = F<double[]>(grid, "fp");
                    int n = F<int[]>(grid, "tri").Length;
                    for (int k = 0; k < n; ++k) {
                        int o = 9 * k;
                        double x0 = fp[o], y0 = fp[o + 1], x1 = fp[o + 2], y1 = fp[o + 3], nx = fp[o + 4], ny = fp[o + 5], lo = fp[o + 6], hi = fp[o + 7];
                        if (!(x0 <= x1) || !(hi - lo < 1e-3 * fp[o + 8]) || Math.Abs(nx) < 0.2 * Math.Abs(ny) || Math.Abs(ny) < 0.2 * Math.Abs(nx))
                            continue;
                        ++diagonal;
                        Func<double, double, double, double, bool> miss = (ax, ay, bx, by) => (bool)misses.Invoke(grid, new object[] { k, ax, ay, bx, by });
                        double w = (x1 - x0) * 0.01, h = (y1 - y0) * 0.01;
                        // (the middle of the footprint: its projection is inside [lo, hi])
                        double mid = (lo + hi) / 2;
                        // the corner whose projection is farthest from the interval, as a box of a hundredth of the box
                        double bestGap = 0, cx = 0, cy = 0;
                        foreach (double x in new[] { x0, x1 })
                            foreach (double y in new[] { y0, y1 }) {
                                double gap = Math.Abs(nx * x + ny * y - mid) - (hi - lo) / 2;
                                if (gap > bestGap) { bestGap = gap; cx = x; cy = y; }
                            }
                        double ax0 = cx == x0 ? x0 : x1 - w, ay0 = cy == y0 ? y0 : y1 - h;
                        if (miss(ax0, ay0, ax0 + w, ay0 + h))
                            ++separated;
                        else
                            Assert.True(bestGap < 1e-3 * fp[o + 8], "a corner of the box beyond the interval of the normal axis is not separated");
                    }
                }
            }
            Assert.True(diagonal > 5 && separated > 5, $"{separated} separated of {diagonal} diagonal footprints");
        }

        // footprint_misses at the sides of the box of a footprint: touching is not a miss, one step beyond is (the query box covers the other axis)
        static double Up(double v) { return BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(v) + (v >= 0 ? 1 : -1)); }
        static double Down(double v) { return BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(v) - (v > 0 ? 1 : -1)); }

        [Fact]
        public void FootprintMisses_TouchingTheBoxIsNoMiss_OneStepBeyondIs()
        {
            var f = ExactBooleanBoundValueTests.Fixture.Generic.Value;
            var arr = f.Arr;
            MethodInfo misses = typeof(ExactMeshBoolean.CrossingGrid).GetMethod("footprint_misses", BindingFlags.Instance | BindingFlags.NonPublic);
            int tested = 0;
            for (int ti = 0; ti < arr.Triangles.Count; ++ti) {
                var t = arr.Triangles[ti];
                if (t.Degenerate)
                    continue;
                for (int m = 0; m < 2; ++m) {
                    var grid = new ExactMeshBoolean.CrossingGrid(f.Op, t, m);
                    double[] fp = F<double[]>(grid, "fp");
                    int n = F<int[]>(grid, "tri").Length;
                    for (int k = 0; k < n; ++k) {
                        double x0 = fp[9 * k], y0 = fp[9 * k + 1], x1 = fp[9 * k + 2], y1 = fp[9 * k + 3];
                        if (!(x0 <= x1) || !(y0 <= y1))
                            continue;
                        double bigx = 4 * (Math.Abs(x0) + Math.Abs(x1) + 1), bigy = 4 * (Math.Abs(y0) + Math.Abs(y1) + 1);
                        Func<double, double, double, double, bool> miss = (ax, ay, bx, by) => (bool)misses.Invoke(grid, new object[] { k, ax, ay, bx, by });
                        // (right, left, top and bottom side: the query box reaches over the whole other axis)
                        Assert.False(miss(x1, y0 - bigy, x1 + bigx, y1 + bigy));
                        Assert.True(miss(Up(x1), y0 - bigy, x1 + bigx, y1 + bigy));
                        Assert.False(miss(x0 - bigx, y0 - bigy, x0, y1 + bigy));
                        Assert.True(miss(x0 - bigx, y0 - bigy, Down(x0), y1 + bigy));
                        Assert.False(miss(x0 - bigx, y1, x1 + bigx, y1 + bigy));
                        Assert.True(miss(x0 - bigx, Up(y1), x1 + bigx, y1 + bigy));
                        Assert.False(miss(x0 - bigx, y0 - bigy, x1 + bigx, y0));
                        Assert.True(miss(x0 - bigx, y0 - bigy, x1 + bigx, Down(y0)));
                        ++tested;
                    }
                }
            }
            Assert.True(tested > 30, $"{tested} footprints");
        }

        // where every side is undecided (a large error), no candidate is dropped
        [Fact]
        public void Grid_DropsNothingWhereTheSidesAreUndecided()
        {
            var f = ExactBooleanBoundValueTests.Fixture.Generic.Value;
            var arr = f.Arr;
            int candidates = 0;
            for (int ti = 0; ti < arr.Triangles.Count; ++ti) {
                var t = arr.Triangles[ti];
                if (t.Degenerate)
                    continue;
                for (int m = 0; m < 2; ++m) {
                    var grid = new ExactMeshBoolean.CrossingGrid(f.Op, t, m);
                    Vector3d a = arr.Approx(t.Corners[0]), b = arr.Approx(t.Corners[1]), c = arr.Approx(t.Corners[2]);
                    Vector3d p = 0.5 * a + 0.25 * b + 0.25 * c, q = 0.2 * a + 0.3 * b + 0.5 * c;
                    double error = 1e17;            // (the grid's units are about 1e16 per unit length: every plane is within the error)
                    var all = new ListVisitor { Seen = new List<int>() };
                    var kept = new ListVisitor { Seen = new List<int>() };
                    grid.Footprint = false;
                    grid.Query(p, q, error, ref all);
                    grid.Footprint = true;
                    grid.Query(p, q, error, ref kept);
                    Assert.Equal(all.Seen, kept.Seen);
                    candidates += all.Seen.Count;
                }
            }
            Assert.True(candidates > 50, $"{candidates} candidates");
        }

        // the filter drops candidates: fewer visits, a subset, and what is dropped is dropped for a reason that the verify mode checks
        [Fact]
        public void Grid_FilteredQueryVisitsFewerCandidates_ASubsetOfAll()
        {
            var f = ExactBooleanBoundValueTests.Fixture.Generic.Value;
            var arr = f.Arr;
            long all = 0, kept = 0;
            for (int ti = 0; ti < arr.Triangles.Count; ++ti) {
                var t = arr.Triangles[ti];
                if (t.Degenerate)
                    continue;
                for (int m = 0; m < 2; ++m) {
                    var grid = new ExactMeshBoolean.CrossingGrid(f.Op, t, m);
                    // (steps between points in the triangle: its corners' weights)
                    Vector3d a = arr.Approx(t.Corners[0]), b = arr.Approx(t.Corners[1]), c = arr.Approx(t.Corners[2]);
                    var pts = new List<Vector3d>();
                    foreach (var w in new[] { (0.5, 0.25, 0.25), (0.2, 0.3, 0.5), (0.1, 0.1, 0.8), (0.4, 0.4, 0.2), (0.34, 0.33, 0.33) })
                        pts.Add(w.Item1 * a + w.Item2 * b + w.Item3 * c);
                    for (int x = 0; x < pts.Count; ++x)
                        for (int y = x + 1; y < pts.Count; ++y) {
                            var vAll = new ListVisitor { Seen = new List<int>() };
                            var vKept = new ListVisitor { Seen = new List<int>() };
                            grid.Footprint = false;
                            grid.Query(pts[x], pts[y], 1e-9, ref vAll);
                            grid.Footprint = true;
                            grid.Query(pts[x], pts[y], 1e-9, ref vKept);
                            Assert.All(vKept.Seen, i => Assert.Contains(i, vAll.Seen));
                            all += vAll.Seen.Count; kept += vKept.Seen.Count;
                        }
                }
            }
            Assert.True(all > 200, $"{all} candidates");
            Assert.True(kept < all, $"{kept} of {all}");
        }

        struct ListVisitor : TriangleBoxTree.IIndexVisitor
        {
            public List<int> Seen;
            public void Visit(int i) { Seen.Add(i); }
        }
    }
}
