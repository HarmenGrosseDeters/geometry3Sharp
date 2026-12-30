using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2409 B1: CrossingGrid keeps a candidate of carried_crossings only where the 2D segment U ∩ plane(t) can meet the
    /// step's box (CrossingFootprint), bit-identical to the box test alone. Whole operations against the box-only run, and
    /// the grid's footprints against the geometry they must contain (the mutants of the review: pad, near-parallel fallback,
    /// plane guard, box test, raster).
    /// </summary>
    public class ExactMeshBooleanTestsFootprint
    {
        struct ListVisitor : TriangleBoxTree.IIndexVisitor
        {
            public List<int> Seen;
            public void Visit(int i) { Seen.Add(i); }
        }

        // (a fixture of our own: the shared one is read by tests that run beside this class)
        static readonly Lazy<ExactBooleanBoundValueTests.Fixture> Generic = new Lazy<ExactBooleanBoundValueTests.Fixture>(ExactBooleanBoundValueTests.Fixture.MakeGeneric);

        static T F<T>(object o, string name) { return ExactBooleanBoundValueTests.GetField<T>(o, name); }

        static ExactMeshBoolean Run(DMesh3 a, DMesh3 b, Ops op, bool footprint, bool surfaceCarry)
        {
            var s = new ExactMeshBoolean(a, b, op) { AllowOpenMeshes = true, CrossingFootprint = footprint, CountFootprint = true, VerifyCrossingFootprint = true, TracedSurfaceCarry = surfaceCarry, RecordOpenWinding = true };
            Assert.True(s.Compute(), s.Error);
            return s;
        }

        // the footprint changes which candidates get their exact tests (l2_exact_sides), and nothing else
        static void AssertSame(ExactMeshBoolean on, ExactMeshBoolean off, string what)
        {
            Assert.Equal("", Invariance.Difference(off.Result, on.Result));
            Assert.Equal(off.OpenWindingPerPiece.Length, on.OpenWindingPerPiece.Length);
            for (int i = 0; i < off.OpenWindingPerPiece.Length; ++i)
                Assert.True(off.OpenWindingPerPiece[i].SequenceEqual(on.OpenWindingPerPiece[i]), $"{what}: piece {i}");
            foreach (var kv in off.Counts)
                if (kv.Key != "l2_exact_sides")
                    Assert.True(kv.Value == on.Counts[kv.Key], $"{what}: {kv.Key} {kv.Value} / {on.Counts[kv.Key]}");
        }

        public static IEnumerable<object[]> Cases()
        {
            foreach (string name in new[] { "knot", "near a hole", "open spheres" })
                foreach (Ops op in new[] { Ops.Union, Ops.Difference })
                    foreach (bool surface in new[] { false, true })
                        yield return new object[] { name, op, surface };
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void Footprint_SameResultAsBoxOnly_AndFewerExactSides(string name, Ops op, bool surfaceCarry)
        {
            (DMesh3 a, DMesh3 b) = ExactMeshBooleanTestsTraced.Inputs(name);
            ExactMeshBoolean off = Run(a, b, op, false, surfaceCarry);
            ExactMeshBoolean on = Run(a, b, op, true, surfaceCarry);
            AssertSame(on, off, name);
            // (the box test's candidates are the same; the footprint only moves some of them from passed to dropped)
            Assert.Equal(0L, off.FootprintDropped);
            Assert.True(off.FootprintPassed > 0);
            Assert.Equal(off.FootprintPassed, on.FootprintPassed + on.FootprintDropped);
            Assert.True(on.FootprintDropped * 2 > off.FootprintPassed, $"{name}: dropped {on.FootprintDropped} of {off.FootprintPassed}");
            Assert.True(on.Counts["l2_exact_sides"] <= off.Counts["l2_exact_sides"]);
        }

        [Fact]
        public void Footprint_Reuse_SerialEqualsParallel_AndSimilarityInvariance()
        {
            (DMesh3 a, DMesh3 b) = ExactMeshBooleanTestsTraced.Inputs("open spheres");
            // reuse: two computes on one instance
            var op = new ExactMeshBoolean(a, b, Ops.Union) { AllowOpenMeshes = true, TracedSurfaceCarry = false, RecordOpenWinding = true };
            Assert.True(op.Compute(), op.Error);
            DMesh3 first = new DMesh3(op.Result);
            long sides = op.Counts["l2_exact_sides"];
            Assert.True(op.Compute(), op.Error);
            Assert.Equal("", Invariance.Difference(first, op.Result));
            Assert.Equal(sides, op.Counts["l2_exact_sides"]);
            // serial equals parallel (mesh and counters)
            bool prev = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = true;
            try {
                var serial = new ExactMeshBoolean(a, b, Ops.Union) { AllowOpenMeshes = true, TracedSurfaceCarry = false, RecordOpenWinding = true };
                Assert.True(serial.Compute(), serial.Error);
                Assert.Equal("", Invariance.Difference(first, serial.Result));
                Assert.Equal(sides, serial.Counts["l2_exact_sides"]);
            } finally {
                gParallel.SerialOnThisThread = prev;
            }
            // the 2^k scales give the same result bit for bit; the other similarities the result of the box-only run
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 ta = Invariance.Transformed(a, sim), tb = Invariance.Transformed(b, sim);
                ExactMeshBoolean r = Run(ta, tb, Ops.Union, true, false);
                if (sim.IsExact)
                    Assert.Equal("", Invariance.Difference(first, Invariance.MappedBack(r.Result, sim)));
                else
                    AssertSame(r, Run(ta, tb, Ops.Union, false, false), sim.Name);
            }
        }

        // ---------------------------------------------------------------------------------------------------------------
        // the grid itself, on the turned boxes of the bound-value tests (approximate corners, every plane coefficient nonzero)
        // ---------------------------------------------------------------------------------------------------------------
        static List<int> Query(ExactMeshBoolean.CrossingGrid grid, Vector3d p, Vector3d q, double ep, double eq, bool armed)
        {
            var v = new ListVisitor { Seen = new List<int>() };
            if (armed)
                grid.ArmFootprint(ep, eq);
            grid.Query(p, q, Math.Max(ep, eq), ref v);
            return v.Seen;
        }

        // a point of plane(t) with the grid coordinates (x, y) in the projection (i, j)
        static Vector3d OnPlane(double[] pt, int axis, int gi, int gj, double x, double y)
        {
            var v = new Vector3d();
            v[gi] = x; v[gj] = y;
            // (A x + B y + C z - D = 0 for the dropped coordinate z)
            v[axis] = (pt[3] - pt[gi] * x - pt[gj] * y) / pt[axis];
            return v;
        }

        // two boxes whose faces share planes (z = 0 and z = 1, partly overlapping), and whose corners lie in the other's planes: coplanar
        // partners and corners exactly on plane(t), where no footprint exists
        static ExactBooleanBoundValueTests.Fixture Coplanar()
        {
            DMesh3 box(Vector3d lo, Vector3d hi) { return new TrivialBox3Generator() { Box = new Box3d((lo + hi) * 0.5, (hi - lo) * 0.5) }.Generate().MakeDMesh(); }
            var op = new ExactMeshBoolean(box(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1)), box(new Vector3d(0.5, 0.25, 0), new Vector3d(1.5, 1.25, 1)), Ops.Union) { KeepArrangementTouch = true };
            Assert.True(op.Compute(), op.Error);
            var arr = (ExactMeshArrangement)ExactBooleanBoundValueTests.Field(typeof(ExactMeshBoolean), "arr").GetValue(op);
            return new ExactBooleanBoundValueTests.Fixture { Op = op, Arr = arr };
        }

        [Fact]
        public void Footprint_Grid_CoplanarPartnersAndCornersOnThePlane_HaveNoFootprint_AndKeepTheBoxTest()
        {
            int without = GridChecks(Coplanar(), out int with);
            Assert.True(without > 10, $"{without} candidates without a footprint ({with} with)");
        }

        [Fact]
        public void Footprint_Grid_KeepsWhatTheFootprintContains_DropsTheRestOfTheBox_AndGuardsThePlane()
        {
            int without = GridChecks(Generic.Value, out int with, true);
            Assert.True(with > 20, $"{with} footprints ({without} without)");
        }

        // returns the count of candidates without a footprint
        static int GridChecks(ExactBooleanBoundValueTests.Fixture f, out int withFootprint, bool requireDrops = false)
        {
            var arr = f.Arr;
            int withFp = 0, withoutFp = 0, keptMid = 0, keptEnd = 0, keptBeyond = 0, dropped = 0, guarded = 0;
            for (int ti = 0; ti < arr.Triangles.Count; ++ti) {
                var t = arr.Triangles[ti];
                if (t.Degenerate || t.Partners.Count == 0) continue;
                double[] pt = t.PlaneApprox;
                for (int m = 0; m < 2; ++m) {
                    var grid = new ExactMeshBoolean.CrossingGrid(f.Op, t, m);
                    int[] tri = F<int[]>(grid, "tri");
                    double[] box = F<double[]>(grid, "box"), fp = F<double[]>(grid, "fp");
                    int gi = F<int>(grid, "i"), gj = F<int>(grid, "j");
                    for (int k = 0; k < tri.Length; ++k) {
                        if (double.IsNaN(fp[6 * k])) {
                            // (no footprint: the clipped box alone decides, whatever the query)
                            ++withoutFp;
                            Vector3d c = OnPlane(pt, t.Axis, gi, gj, (box[4 * k] + box[4 * k + 2]) / 2, (box[4 * k + 1] + box[4 * k + 3]) / 2);
                            Assert.Equal(Query(grid, c, c, 0, 0, false), Query(grid, c, c, 0, 0, true));
                            continue;
                        }
                        ++withFp;
                        double c1x = fp[6 * k], c1y = fp[6 * k + 1], c2x = fp[6 * k + 2], c2y = fp[6 * k + 3], rx = fp[6 * k + 4], ry = fp[6 * k + 5];
                        double r = Math.Max(rx, ry);
                        // the middle and the ends of the footprint: kept (error 0: the pad of the query is the rounding alone)
                        double mx = (c1x + c2x) / 2, my = (c1y + c2y) / 2;
                        bool inBox(double x, double y) { return x >= box[4 * k] && x <= box[4 * k + 2] && y >= box[4 * k + 1] && y <= box[4 * k + 3]; }
                        if (inBox(mx, my)) {
                            Vector3d p = OnPlane(pt, t.Axis, gi, gj, mx, my);
                            Assert.Contains(tri[k], Query(grid, p, p, 0, 0, true));
                            ++keptMid;
                        }
                        double len = Math.Sqrt((c2x - c1x) * (c2x - c1x) + (c2y - c1y) * (c2y - c1y));
                        if (!(len > 0)) continue;
                        double ux = (c2x - c1x) / len, uy = (c2y - c1y) / len;
                        foreach (int end in new[] { 0, 1 }) {
                            double ex = end == 0 ? c1x : c2x, ey = end == 0 ? c1y : c2y, sg = end == 0 ? -1 : 1;
                            // half the pad beyond an end (the footprint's end lies in the pad): kept
                            double bx = ex + sg * ux * 0.5 * r, by = ey + sg * uy * 0.5 * r;
                            if (inBox(bx, by)) {
                                Vector3d p = OnPlane(pt, t.Axis, gi, gj, bx, by);
                                Assert.Contains(tri[k], Query(grid, p, p, 0, 0, true));
                                ++keptEnd;
                            }
                            // far beyond an end but on U's plane, a centroid there may be in U's plane: kept by the guard
                            double gx = ex + sg * ux * 10 * r, gy = ey + sg * uy * 10 * r;
                            if (inBox(gx, gy)) {
                                Vector3d p = OnPlane(pt, t.Axis, gi, gj, gx, gy);
                                Assert.Contains(tri[k], Query(grid, p, p, 10 * r, 10 * r, true));
                                ++guarded;
                            }
                        }
                        // a corner of the clipped box away from the footprint's line, a centroid off U's plane: dropped
                        for (int cc = 0; cc < 4; ++cc) {
                            double qx = (cc & 1) == 0 ? box[4 * k] : box[4 * k + 2], qy = (cc & 2) == 0 ? box[4 * k + 1] : box[4 * k + 3];
                            double dist = Math.Abs((qx - c1x) * uy - (qy - c1y) * ux);
                            // (beyond the ends too: the corner's distance to the segment)
                            double along = (qx - c1x) * ux + (qy - c1y) * uy;
                            double segDist = along < 0 ? Math.Sqrt((qx - c1x) * (qx - c1x) + (qy - c1y) * (qy - c1y))
                                : along > len ? Math.Sqrt((qx - c2x) * (qx - c2x) + (qy - c2y) * (qy - c2y)) : dist;
                            if (!(segDist > 1000 * r) || !(dist > 1000 * r)) continue;
                            Vector3d p = OnPlane(pt, t.Axis, gi, gj, qx, qy);
                            List<int> unarmed = Query(grid, p, p, 0, 0, false), armed = Query(grid, p, p, 0, 0, true);
                            Assert.Contains(tri[k], unarmed);
                            Assert.DoesNotContain(tri[k], armed);
                            ++dropped;
                        }
                    }
                }
            }
            if (withFp > 0)
                Assert.True(keptMid > (requireDrops ? 10 : 0) && keptEnd > (requireDrops ? 10 : 0) && guarded > 0 && (dropped > 10 || !requireDrops), $"mid {keptMid}, end {keptEnd}, guarded {guarded}, dropped {dropped}");
            _ = keptBeyond;
            withFootprint = withFp;
            return withoutFp;
        }

        // the footprint holds the exact segment U ∩ plane(t): its exact corner points (a rational point of the edge) lie in the
        // padded footprint, and the 2D box of the segment is met by the armed query at the exact point
        [Fact]
        public void Footprint_ContainsTheExactIntersectionOfEveryPartnerWithThePlane()
        {
            var f = Generic.Value;
            var arr = f.Arr;
            int checkedEnds = 0;
            for (int ti = 0; ti < arr.Triangles.Count; ++ti) {
                var t = arr.Triangles[ti];
                if (t.Degenerate || t.Partners.Count == 0) continue;
                for (int m = 0; m < 2; ++m) {
                    var grid = new ExactMeshBoolean.CrossingGrid(f.Op, t, m);
                    int[] tri = F<int[]>(grid, "tri");
                    double[] fp = F<double[]>(grid, "fp");
                    int gi = F<int>(grid, "i"), gj = F<int>(grid, "j");
                    for (int k = 0; k < tri.Length; ++k) {
                        if (double.IsNaN(fp[6 * k])) continue;
                        var U = arr.Triangles[tri[k]];
                        // the exact signs of U's corners against plane(t): the edges of the footprint
                        var xs = new[] { arr.Exact(U.Corners[0]), arr.Exact(U.Corners[1]), arr.Exact(U.Corners[2]) };
                        var s = new int[3];
                        for (int c = 0; c < 3; ++c) {
                            var pl = t.P;
                            var v = pl.A * xs[c].X + pl.B * xs[c].Y + pl.C * xs[c].Z - pl.D * xs[c].W;
                            s[c] = xs[c].W.Sign >= 0 ? v.Sign : -v.Sign;
                        }
                        Assert.True(!(s[0] == s[1] && s[1] == s[2]) && s.All(x => x != 0), "footprint of a triangle that does not cross the plane");
                        int a = s[1] == s[2] ? 0 : s[0] == s[2] ? 1 : 2;
                        foreach (int b in new[] { (a + 1) % 3, (a + 2) % 3 }) {
                            // the point of the edge a-b in the plane: da * xb - db * xa over (da - db), in doubles of the exact
                            // integers (rounded: the footprint's pad is far above the rounding)
                            var pl = t.P;
                            Func<ExactPoint3, double> dist = (x) => (double)(pl.A * x.X + pl.B * x.Y + pl.C * x.Z - pl.D * x.W) / (double)x.W;
                            double da = dist(xs[a]), db = dist(xs[b]);
                            double sPar = da / (da - db);
                            Vector3d pa = Approx(arr, U.Corners[a], xs[a]), pb = Approx(arr, U.Corners[b], xs[b]);
                            double px = pa[gi] + sPar * (pb[gi] - pa[gi]), py = pa[gj] + sPar * (pb[gj] - pa[gj]);
                            double c1x = fp[6 * k], c1y = fp[6 * k + 1], c2x = fp[6 * k + 2], c2y = fp[6 * k + 3], rx = fp[6 * k + 4], ry = fp[6 * k + 5];
                            // (within the padded hull of the two centres: on the segment of the centres, widened by (rx, ry))
                            double dx = c2x - c1x, dy = c2y - c1y, len2 = dx * dx + dy * dy;
                            double lam = len2 > 0 ? Math.Max(0, Math.Min(1, ((px - c1x) * dx + (py - c1y) * dy) / len2)) : 0;
                            Assert.True(Math.Abs(px - (c1x + lam * dx)) <= rx && Math.Abs(py - (c1y + lam * dy)) <= ry,
                                $"triangle {ti} mesh {m} partner {tri[k]}: the exact end ({px}, {py}) outside the footprint");
                            ++checkedEnds;
                        }
                    }
                }
            }
            Assert.True(checkedEnds > 40, $"{checkedEnds} ends checked");
        }


        // ---------------------------------------------------------------------------------------------------------------
        // the predicate itself: the padded segment against a point box, at 0.5 and 3 pads along and across the footprint; the
        // interval of an end; no footprint where a corner's side of plane(t) is zero
        // ---------------------------------------------------------------------------------------------------------------
        [Fact]
        public void Footprint_Predicate_KeepsHalfAPadAway_MissesThreePadsAway_AlongAndAcross()
        {
            var f = Generic.Value;
            var arr = f.Arr;
            int along = 0, across = 0;
            for (int ti = 0; ti < arr.Triangles.Count; ++ti) {
                var t = arr.Triangles[ti];
                if (t.Degenerate || t.Partners.Count == 0) continue;
                for (int m = 0; m < 2; ++m) {
                    var grid = new ExactMeshBoolean.CrossingGrid(f.Op, t, m);
                    double[] fp = F<double[]>(grid, "fp");
                    for (int k = 0; 6 * k < fp.Length; ++k) {
                        if (double.IsNaN(fp[6 * k])) continue;
                        double c1x = fp[6 * k], c1y = fp[6 * k + 1], c2x = fp[6 * k + 2], c2y = fp[6 * k + 3], rx = fp[6 * k + 4], ry = fp[6 * k + 5];
                        double len = Math.Sqrt((c2x - c1x) * (c2x - c1x) + (c2y - c1y) * (c2y - c1y));
                        double ux = (c2x - c1x) / len, uy = (c2y - c1y) / len;
                        if (!(len > 100 * Math.Max(rx, ry)) || Math.Abs(ux) < 0.3 || Math.Abs(uy) < 0.3) continue;
                        // (a point box beyond an end on the line of the segment: the box of the ends decides)
                        foreach (int end in new[] { 0, 1 }) {
                            double ex = end == 0 ? c1x : c2x, ey = end == 0 ? c1y : c2y, sg = end == 0 ? -1 : 1;
                            // (the pad in the direction: the box (rx, ry) expanded by the direction's components)
                            double near = 0.5 * Math.Min(rx / Math.Abs(ux), ry / Math.Abs(uy)), far = 1.5 * Math.Max(rx / Math.Abs(ux), ry / Math.Abs(uy)) + 1e-9 * Math.Abs(ex);
                            Assert.False(grid.footprint_misses(k, ex + sg * ux * near, ey + sg * uy * near, ex + sg * ux * near, ey + sg * uy * near));
                            Assert.True(grid.footprint_misses(k, ex + sg * ux * far, ey + sg * uy * far, ex + sg * ux * far, ey + sg * uy * far));
                            ++along;
                        }
                        // (across the segment's middle: the line test decides, the box of the ends is met)
                        double mx = (c1x + c2x) / 2, my = (c1y + c2y) / 2, nx = -uy, ny = ux;
                        double padAcross = Math.Abs(nx) * rx + Math.Abs(ny) * ry;      // (the padded box's half-extent across the line, at most)
                        double nearA = 0.5 * Math.Min(rx / Math.Abs(nx), ry / Math.Abs(ny)), farA = 1.5 * Math.Max(rx / Math.Abs(nx), ry / Math.Abs(ny)) + 1e-9 * Math.Abs(mx);
                        foreach (double sg in new[] { -1.0, 1.0 }) {
                            Assert.False(grid.footprint_misses(k, mx + sg * nx * nearA, my + sg * ny * nearA, mx + sg * nx * nearA, my + sg * ny * nearA));
                            Assert.True(grid.footprint_misses(k, mx + sg * nx * farA, my + sg * ny * farA, mx + sg * nx * farA, my + sg * ny * farA));
                            ++across;
                        }
                        _ = padAcross;
                    }
                }
            }
            Assert.True(along > 10 && across > 10, $"along {along}, across {across}");
        }

        // the footprint's end: the box holds every point of the edge between the parameters of the distances' error bounds, widened
        // by the corners' errors
        [Fact]
        public void Footprint_End_HoldsTheEdgeBetweenTheBoundsOfItsParameter_AndTheCornerErrors()
        {
            var f = Generic.Value;
            var t = f.Arr.Triangles.First(x => !x.Degenerate && x.Partners.Count > 0);
            var grid = new ExactMeshBoolean.CrossingGrid(f.Op, t, 0);
            int gi = F<int>(grid, "i"), gj = F<int>(grid, "j");
            var ca = new Vector3d(); var cb = new Vector3d();
            ca[gi] = 0.25; ca[gj] = -0.5; cb[gi] = 4.25; cb[gj] = 3.5;      // (the edge, 4 long in both coordinates)
            double ga = 3.0, gb = 5.0, ea = 1.0, eb = 0.5, ua = 0.01, ub = 0.02;
            var args = new object[] { ca, cb, ga, gb, ea, eb, ua, ub, 0.0, 0.0, 0.0, 0.0 };
            ExactBooleanBoundValueTests.Invoke(typeof(ExactMeshBoolean.CrossingGrid).GetMethod("foot_end", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Public), grid, args);
            double cx = (double)args[8], cy = (double)args[9], rx = (double)args[10], ry = (double)args[11];
            // the parameter of the exact point is in [2 / (2 + 5.5), 4 / (4 + 4.5)] = [0.2667, 0.4706] (distances 3 +- 1 and 5 +- 0.5)
            double lo = (ga - ea) / ((ga - ea) + (gb + eb)), hi = (ga + ea) / ((ga + ea) + (gb - eb));
            foreach (double s in new[] { lo, hi, (lo + hi) / 2 })
                foreach (double dx in new[] { -ub, 0, ub }) {
                    double x = ca[gi] + s * (cb[gi] - ca[gi]) + dx, y = ca[gj] + s * (cb[gj] - ca[gj]) + dx;
                    Assert.True(Math.Abs(x - cx) <= rx && Math.Abs(y - cy) <= ry, $"s {s}, offset {dx}: ({x}, {y}) outside ({cx} +- {rx}, {cy} +- {ry})");
                }
            // (not much wider than that: the interval's half-width 0.1 of the edge, plus the corner error)
            Assert.True(rx < 0.5 && ry < 0.5, $"{rx}, {ry}");
        }


        // the predicate on a synthetic footprint (centres (0, 0) and (10, 7), half-extents 0.1 and 0.2), where the pad is far above the
        // margin of the roundings: along the segment's line, across it, and at the box's own extent
        [Fact]
        public void Footprint_Predicate_SyntheticSegment_PadAndBoxExtentAreTheDocumentedOnes()
        {
            var f = Generic.Value;
            ExactMeshBoolean.CrossingGrid grid = null;
            double[] fp = new double[0];
            foreach (var t in f.Arr.Triangles.Where(x => !x.Degenerate && x.Partners.Count > 0))
                for (int m = 0; m < 2 && fp.Length < 6; ++m) {
                    grid = new ExactMeshBoolean.CrossingGrid(f.Op, t, m);
                    fp = F<double[]>(grid, "fp");
                }
            Assert.True(fp.Length >= 6, "no candidates");
            double[] save = fp.Take(6).ToArray();
            try {
                fp[0] = 0; fp[1] = 0; fp[2] = 10; fp[3] = 7; fp[4] = 0.1; fp[5] = 0.2;
                // beyond the end (10, 7) along x: the pad rx = 0.1 (point box)
                Assert.False(grid.footprint_misses(0, 10.09, 7, 10.09, 7));
                Assert.True(grid.footprint_misses(0, 10.2, 7, 10.2, 7));
                // along y: the pad ry = 0.2
                Assert.False(grid.footprint_misses(0, 10, 7.19, 10, 7.19));
                Assert.True(grid.footprint_misses(0, 10, 7.4, 10, 7.4));
                // a box whose edge is 0.09 / 0.11 beyond the end: met / missed (rx = 0.1)
                Assert.False(grid.footprint_misses(0, 10.09, 6.9, 10.19, 7.0));
                Assert.True(grid.footprint_misses(0, 10.11, 6.9, 10.21, 7.0));
                // across the middle (5, 3.5): the line x * 7 - y * 10 = 0, |(7, -10)| = 12.21; a point 0.1 * 7 + 0.2 * 10 = 2.7 / 12.21 = 0.22 beside it
                // (the padded box's reach across the line is (rx |dy| + ry |dx|) / |d| = (0.1 * 7 + 0.2 * 10) / 12.2 = 0.221)
                Assert.False(grid.footprint_misses(0, 5.0 + 7.0 / 12.2066 * 0.2, 3.5 - 10.0 / 12.2066 * 0.2, 5.0 + 7.0 / 12.2066 * 0.2, 3.5 - 10.0 / 12.2066 * 0.2));
                Assert.True(grid.footprint_misses(0, 5.0 + 7.0 / 12.2066 * 0.3, 3.5 - 10.0 / 12.2066 * 0.3, 5.0 + 7.0 / 12.2066 * 0.3, 3.5 - 10.0 / 12.2066 * 0.3));
                // a box of half-extent (0.5, 0.5) at 0.5 * (7 + 10) / 12.2 = 0.696 + 0.221 beside: met at 0.85, missed at 1.0
                double nx = 7.0 / 12.2066, ny = -10.0 / 12.2066;
                Assert.False(grid.footprint_misses(0, 5 + nx * 0.85 - 0.5, 3.5 + ny * 0.85 - 0.5, 5 + nx * 0.85 + 0.5, 3.5 + ny * 0.85 + 0.5));
                Assert.True(grid.footprint_misses(0, 5 + nx * 1.0 - 0.5, 3.5 + ny * 1.0 - 0.5, 5 + nx * 1.0 + 0.5, 3.5 + ny * 1.0 + 0.5));
                // NaN or missing footprint: kept
                fp[0] = double.NaN;
                Assert.False(grid.footprint_misses(0, 1000, 1000, 1001, 1001));
            } finally {
                Array.Copy(save, fp, 6);
            }
        }

        // a candidate with a corner exactly in plane(t), or whose corners are alike, has no footprint
        [Fact]
        public void Footprint_NoneWhereACornerLiesInThePlane()
        {
            var f = Coplanar();
            var arr = f.Arr;
            int zero = 0, with = 0;
            for (int ti = 0; ti < arr.Triangles.Count; ++ti) {
                var t = arr.Triangles[ti];
                if (t.Degenerate || t.Partners.Count == 0) continue;
                for (int m = 0; m < 2; ++m) {
                    var grid = new ExactMeshBoolean.CrossingGrid(f.Op, t, m);
                    int[] tri = F<int[]>(grid, "tri");
                    double[] fp = F<double[]>(grid, "fp");
                    for (int k = 0; k < tri.Length; ++k) {
                        var U = arr.Triangles[tri[k]];
                        var pl = t.P;
                        bool onPlane = false;
                        foreach (int c in new[] { U.Corners[0], U.Corners[1], U.Corners[2] }) {
                            var x = arr.Exact(c);
                            if ((pl.A * x.X + pl.B * x.Y + pl.C * x.Z - pl.D * x.W).IsZero) onPlane = true;
                        }
                        if (onPlane) {
                            Assert.True(double.IsNaN(fp[6 * k]), $"triangle {ti} partner {tri[k]}: a footprint with a corner in the plane");
                            ++zero;
                        } else if (!double.IsNaN(fp[6 * k]))
                            ++with;
                    }
                }
            }
            Assert.True(zero > 10 && with > 0, $"{zero} candidates with a corner in the plane, {with} footprints");
        }

        // a step whose one centroid is off U's plane and the other in it (on the line of U and t, beyond the footprint): kept, in
        // either order (the guard looks at both)
        [Fact]
        public void Footprint_Guard_LooksAtBothCentroids()
        {
            var f = Generic.Value;
            var arr = f.Arr;
            int cases = 0;
            for (int ti = 0; ti < arr.Triangles.Count; ++ti) {
                var t = arr.Triangles[ti];
                if (t.Degenerate || t.Partners.Count == 0) continue;
                double[] pt = t.PlaneApprox;
                for (int m = 0; m < 2; ++m) {
                    var grid = new ExactMeshBoolean.CrossingGrid(f.Op, t, m);
                    int[] tri = F<int[]>(grid, "tri");
                    double[] box = F<double[]>(grid, "box"), fp = F<double[]>(grid, "fp");
                    int gi = F<int>(grid, "i"), gj = F<int>(grid, "j");
                    for (int k = 0; k < tri.Length; ++k) {
                        if (double.IsNaN(fp[6 * k])) continue;
                        double c1x = fp[6 * k], c1y = fp[6 * k + 1], c2x = fp[6 * k + 2], c2y = fp[6 * k + 3], r = Math.Max(fp[6 * k + 4], fp[6 * k + 5]);
                        double len = Math.Sqrt((c2x - c1x) * (c2x - c1x) + (c2y - c1y) * (c2y - c1y));
                        if (!(len > 0)) continue;
                        double ux = (c2x - c1x) / len, uy = (c2y - c1y) / len;
                        double gx = c2x + ux * 10 * r, gy = c2y + uy * 10 * r;          // (on U's plane, beyond the end)
                        if (gx < box[4 * k] || gx > box[4 * k + 2] || gy < box[4 * k + 1] || gy > box[4 * k + 3]) continue;
                        foreach (double sg in new[] { -1.0, 1.0 }) {
                            // (the other centroid beside the first, off U's plane, so that the step's box misses the footprint)
                            double fx = gx - sg * uy * 300 * r, fy = gy + sg * ux * 300 * r;
                            double bx0 = Math.Min(gx, fx) - 3 * r, bx1 = Math.Max(gx, fx) + 3 * r, by0 = Math.Min(gy, fy) - 3 * r, by1 = Math.Max(gy, fy) + 3 * r;
                            if (!grid.footprint_misses(k, bx0, by0, bx1, by1)) continue;
                            Vector3d onU = OnPlane(pt, t.Axis, gi, gj, gx, gy), off = OnPlane(pt, t.Axis, gi, gj, fx, fy);
                            Assert.Contains(tri[k], Query(grid, onU, off, 2 * r, 0, true));
                            Assert.Contains(tri[k], Query(grid, off, onU, 0, 2 * r, true));
                            ++cases;
                        }
                    }
                }
            }
            Assert.True(cases > 3, $"{cases} cases");
        }

        // (from the exact review of #2525)
        [Fact]
        public void Footprint_FinOnATetrahedronFace_CornersExactlyInPlaneWithNonzeroRoundedDistance_HaveNoFootprint()
        {
            var r = new Random(2525);
            int onPlane = 0, nonzeroG = 0, footprints = 0, missed = 0;
            System.Reflection.MethodInfo pd = typeof(ExactMeshBoolean.CrossingGrid).GetMethod("plane_dist", System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.NonPublic);
            for (int it = 0; it < 40; ++it) {
                Func<Vector3d> rnd = () => new Vector3d(r.NextDouble(), r.NextDouble(), r.NextDouble());
                Vector3d A = rnd(), B = rnd(), C = rnd();
                Vector3d n = (B - A).Cross(C - A);
                Vector3d E = (A + B + C) / 3 - n.Normalized * 0.5;      // tetra apex below
                Vector3d D = (A + B) / 2 + n.Normalized * 0.4 + (C - (A + B) / 2) * 0.3;  // fin apex above, over the face
                var a = new DMesh3();
                int ia = a.AppendVertex(A), ib = a.AppendVertex(B), ic = a.AppendVertex(C), ie = a.AppendVertex(E);
                // (outward: E is below the face (n side up), so the face A B C has normal n outward)
                a.AppendTriangle(ia, ib, ic); a.AppendTriangle(ia, ie, ib); a.AppendTriangle(ib, ie, ic); a.AppendTriangle(ic, ie, ia);
                var b = new DMesh3();
                b.AppendTriangle(b.AppendVertex(A), b.AppendVertex(B), b.AppendVertex(D));
                var op = new ExactMeshBoolean(a, b, Ops.Union) { AllowOpenMeshes = true };
                if (!op.Compute()) continue;
                var arr = (ExactMeshArrangement)ExactBooleanBoundValueTests.Field(typeof(ExactMeshBoolean), "arr").GetValue(op);
                for (int ti = 0; ti < arr.Triangles.Count; ++ti) {
                    var t = arr.Triangles[ti];
                    if (t.Degenerate || t.Partners.Count == 0) continue;
                    for (int m = 0; m < 2; ++m) {
                        var grid = new ExactMeshBoolean.CrossingGrid(op, t, m);
                        int[] tri = F<int[]>(grid, "tri");
                        double[] fp = F<double[]>(grid, "fp");
                        for (int k = 0; k < tri.Length; ++k) {
                            var U = arr.Triangles[tri[k]];
                            var pl = t.P;
                            bool on = false;
                            foreach (int c in new[] { U.Corners[0], U.Corners[1], U.Corners[2] }) {
                                var x = arr.Exact(c);
                                if ((pl.A * x.X + pl.B * x.Y + pl.C * x.Z - pl.D * x.W).IsZero) {
                                    on = true;
                                    var args = new object[] { t.PlaneApprox, arr.Approx(c), arr.ApproxError(c), 0.0 };
                                    double g = (double)pd.Invoke(null, args);
                                    if (g != 0) ++nonzeroG;
                                }
                            }
                            if (on) {
                                ++onPlane;
                                if (!double.IsNaN(fp[6 * k])) {
                                    ++footprints;
                                    int gi = F<int>(grid, "i"), gj = F<int>(grid, "j");
                                    double c1x = fp[6 * k], c1y = fp[6 * k + 1], c2x = fp[6 * k + 2], c2y = fp[6 * k + 3], rx = fp[6 * k + 4], ry = fp[6 * k + 5];
                                    foreach (int c in new[] { U.Corners[0], U.Corners[1], U.Corners[2] }) {
                                        var x = arr.Exact(c);
                                        if (!(pl.A * x.X + pl.B * x.Y + pl.C * x.Z - pl.D * x.W).IsZero) continue;
                                        Vector3d q = arr.Approx(c);
                                        double dx = c2x - c1x, dy = c2y - c1y, len2 = dx * dx + dy * dy;
                                        double lam = len2 > 0 ? Math.Max(0, Math.Min(1, ((q[gi] - c1x) * dx + (q[gj] - c1y) * dy) / len2)) : 0;
                                        if (!(Math.Abs(q[gi] - (c1x + lam * dx)) <= rx && Math.Abs(q[gj] - (c1y + lam * dy)) <= ry)) ++missed;
                                    }
                                }
                            }
                        }
                    }
                }
            }
            Assert.True(onPlane > 0 && nonzeroG > 0, $"onPlane {onPlane}, nonzero g {nonzeroG}");
            Assert.True(footprints == 0, $"{missed} in-plane corners outside; {footprints} footprints of {onPlane} candidates with a corner in the plane ({nonzeroG} nonzero g)");
        }
    
        // a centroid 1e-7 off U's plane with an error bound of 1e-6, 1e-4 beyond the footprint's end on the line of U and t: the
        // guard must keep U (the centroid may lie in U's plane); the box of the step misses the footprint
        [Fact]
        public void Footprint_Guard_UsesTheCentroidErrors()
        {
            var f = Generic.Value;
            var arr = f.Arr;
            int cases = 0;
            for (int ti = 0; ti < arr.Triangles.Count; ++ti) {
                var t = arr.Triangles[ti];
                if (t.Degenerate || t.Partners.Count == 0) continue;
                double[] pt = t.PlaneApprox;
                for (int m = 0; m < 2; ++m) {
                    var grid = new ExactMeshBoolean.CrossingGrid(f.Op, t, m);
                    int[] tri = F<int[]>(grid, "tri");
                    double[] box = F<double[]>(grid, "box"), fp = F<double[]>(grid, "fp");
                    int gi = F<int>(grid, "i"), gj = F<int>(grid, "j");
                    for (int k = 0; k < tri.Length; ++k) {
                        if (double.IsNaN(fp[6 * k])) continue;
                        double c1x = fp[6 * k], c1y = fp[6 * k + 1], c2x = fp[6 * k + 2], c2y = fp[6 * k + 3];
                        double len = Math.Sqrt((c2x - c1x) * (c2x - c1x) + (c2y - c1y) * (c2y - c1y));
                        if (!(len > 0)) continue;
                        double A = 0.01 * len, C = 1e-4 * len, E = 1e-3 * len;
                        double ux = (c2x - c1x) / len, uy = (c2y - c1y) / len;
                        foreach (int end in new[] { 0, 1 }) {
                            double ex = end == 0 ? c1x : c2x, ey = end == 0 ? c1y : c2y, sg = end == 0 ? -1 : 1;
                            double x = ex + sg * ux * A - uy * C, y = ey + sg * uy * A + ux * C;
                            if (x - E < box[4 * k] || x + E > box[4 * k + 2] || y - E < box[4 * k + 1] || y + E > box[4 * k + 3]) continue;
                            var v = new Vector3d();
                            v[gi] = x; v[gj] = y;
                            v[t.Axis] = (pt[3] - pt[gi] * x - pt[gj] * y) / pt[t.Axis];
                            Assert.True(grid.footprint_misses(k, x - E, y - E, x + E, y + E));
                            var vis = new ListVisitor { Seen = new List<int>() };
                            grid.ArmFootprint(E, E);
                            grid.Query(v, v, E, ref vis);
                            Assert.Contains(tri[k], vis.Seen);
                            ++cases;
                        }
                    }
                }
            }
            Assert.True(cases > 5, $"{cases} cases");
        }

        static Vector3d Approx(ExactMeshArrangement arr, int id, ExactPoint3 x)
        {
            return arr.Approx(id);
        }
    }
}
