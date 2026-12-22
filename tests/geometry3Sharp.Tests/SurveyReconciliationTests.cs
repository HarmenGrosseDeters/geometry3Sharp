using System;
using System.Linq;
using g3;
using LigniteDesktop;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary> Survey reconciliation by exact boolean (issue 2958): canaries with a known volume, coplanar and frame cases </summary>
    public class SurveyReconciliationTests
    {
        readonly ITestOutputHelper _out;
        public SurveyReconciliationTests(ITestOutputHelper o) { _out = o; }

        static double Flat = 50.0;   // the nominal ground; the store quantises heights to its grid step, so tests use GroundOf(store)
        static double GroundOf(DgmTileStore s) => s.CellHeight(5, 5);
        // chunks (cx, cy) 1..3 around the sample columns 20..60 / 20..50: a rectangle of 41 x 31 sample columns
        static (int, int, int, int) Range => (0, 0, 5, 5);

        static Func<int, int, double> Rect(double z, double baseZ, int x0, int x1, int y0, int y1)
            => (x, y) => x >= x0 && x <= x1 && y >= y0 && y <= y1 ? z : baseZ;

        static DgmTileStore Store(double shift = 0) => DgmTileStore.CreateFlatForTest(-300 + shift, 150 + shift, Flat + shift, tiles: 1, digMode: DigMode.ExactBoolean);

        // the log of a run on real terrain gives the heights of the bands relative to a height of the block (issue 2904); by default they are absolute, as in the UI
        [Fact]
        public void Summary_GivesTheBandsRelativeToTheReference()
        {
            var r = new SurveyReport();
            r.Bands.Add(new SurveyBand { Name = "low", ZLo = double.NegativeInfinity, ZHi = 113.5 });
            r.Bands.Add(new SurveyBand { Name = "high", ZLo = 113.5, ZHi = 119.5 });
            Assert.Contains("high: z 113.5..119.5:", r.Summary());
            string relative = r.Summary(100);
            Assert.Contains("high: z 13.5..19.5:", relative);
            Assert.DoesNotContain("113.5", relative);
        }

        [Fact]
        public void Canary_PlanBelowGround_IsUnderExcavationOfKnownVolume()
        {
            var store = Store(); double g = GroundOf(store);
            var r = SurveyReconciliation.Reconcile(store, Rect(g - 1.5, g, 20, 60, 20, 50), chunkRange: Range);
            _out.WriteLine(r.Summary());
            Assert.True(r.Clean, string.Join("; ", r.Chunks.Where(c => c.Failure.Length > 0)));
            // every sample column of the rectangle lowers the piecewise-linear surface by 1.5 m over one 1 m2 hat: 41 * 31 * 1.5
            Assert.Equal(41 * 31 * 1.5, r.UnderM3, 6);
            Assert.Equal(0.0, r.OverM3, 9);
            Assert.Equal(r.UnderM3, r.RefUnderM3, 6);
        }

        [Fact]
        public void Canary_PlanAboveGround_IsOverExcavationOfKnownVolume()
        {
            var store = Store(); double g = GroundOf(store);
            var r = SurveyReconciliation.Reconcile(store, Rect(g + 1.5, g, 20, 60, 20, 50), chunkRange: Range);
            Assert.True(r.Clean, string.Join("; ", r.Chunks.Where(c => c.Failure.Length > 0)));
            Assert.Equal(41 * 31 * 1.5, r.OverM3, 6);
            Assert.Equal(0.0, r.UnderM3, 9);
        }

        [Fact]
        public void Canary_BandsSplitTheVolumeExactly()
        {
            // plan = ground - 1.5 m over the whole region (3 x 3 chunks of 16 x 16 m): every band holds area x thickness
            var store = Store(); double g = GroundOf(store);
            var bands = new[] { ("below plan", double.NegativeInfinity, g - 1.5), ("low", g - 1.5, g - 1.0), ("mid", g - 1.0, g - 0.5), ("high", g - 0.5, double.PositiveInfinity) };
            var r = SurveyReconciliation.Reconcile(store, (x, y) => store.CellHeight(x, y) - 1.5, bands, chunkRange: (0, 0, 2, 2));
            Assert.True(r.Clean, string.Join("; ", r.Chunks.Where(c => c.Failure.Length > 0)));
            Assert.Equal(0.0, r.Bands[0].UnderM3, 9);
            for (int k = 1; k <= 3; ++k) Assert.Equal(48.0 * 48.0 * 0.5, r.Bands[k].UnderM3, 6);
            Assert.Equal(r.UnderM3, r.Bands.Sum(b => b.UnderM3), 6);
            Assert.Equal(48.0 * 48.0 * 1.5, r.UnderM3, 6);
        }

        [Fact]
        public void IdenticalSurfaces_GiveZeroAndAreComputedCleanly()
        {
            var store = Store();
            var r = SurveyReconciliation.Reconcile(store, (x, y) => store.CellHeight(x, y), computeUntouched: true, chunkRange: (0, 0, 2, 2));
            Assert.Equal(9, r.ChunksComputed);
            Assert.True(r.Clean, string.Join("; ", r.Chunks.Where(c => c.Failure.Length > 0)));
            Assert.Equal(0.0, r.OverM3);
            Assert.Equal(0.0, r.UnderM3);
        }

        [Fact]
        public void NearlyCoplanar_PlanOneMillimetreBelow_GivesThinSlabEverywhere()
        {
            var store = Store();
            double eps = 0.001;
            var r = SurveyReconciliation.Reconcile(store, (x, y) => store.CellHeight(x, y) - eps, computeUntouched: true, chunkRange: (0, 0, 2, 2));
            _out.WriteLine(r.Summary());
            Assert.True(r.Clean, string.Join("; ", r.Chunks.Where(c => c.Failure.Length > 0)));
            Assert.Equal(0.0, r.OverM3, 9);
            Assert.Equal(48.0 * 48.0 * eps, r.UnderM3, 6);   // (ground and plan are the same grid, so the offset is exactly eps)   // 3 x 3 chunks of 16 x 16 m
        }

        [Fact]
        public void FrameShift_ByPowerOfTwo_ChangesNoVolume()
        {
            // plan = the ground lowered by 1.5 m in a rectangle; the grid quantises heights from its own ZMin, so each frame uses its own ground
            var s0 = Store(0); var s1 = Store(2048);
            var a = SurveyReconciliation.Reconcile(s0, Rect(GroundOf(s0) - 1.5, GroundOf(s0), 20, 60, 20, 50), chunkRange: Range);
            var b = SurveyReconciliation.Reconcile(s1, Rect(GroundOf(s1) - 1.5, GroundOf(s1), 20, 60, 20, 50), chunkRange: Range);
            Assert.True(a.Clean && b.Clean);
            Assert.InRange(Math.Abs(a.UnderM3 - b.UnderM3), 0.0, 1e-9 * a.UnderM3);   // the shifted heights differ in the last bits of the doubles (ulp at 2e3 m), not more
            Assert.Equal(a.OverM3, b.OverM3, 9);
        }

        [Fact]
        public void MinedGround_AgainstPlan_ReconcilesWithThePrismReference()
        {
            // a real exact cut (curved batter, chunk seams) against a flat plan at the floor level: over = nothing is gone below the plan, under = ground still above it
            var store = Store();
            store.Carve(512.0, 512.0, 0.0, Math.PI, Math.PI, 0.0, 45.0, 35.0, 30.0, 1.2, out _);
            Assert.True(store.DigLog[^1].Clean, store.DigLog[^1].Reason);
            var r = SurveyReconciliation.Reconcile(store, (x, y) => store.CellHeight(x, y) < 35.0 ? store.CellHeight(x, y) : 35.0, computeUntouched: false, chunkRange: (31, 31, 33, 33));
            _out.WriteLine(r.Summary());
            Assert.True(r.Clean, string.Join("; ", r.Chunks.Where(c => c.Failure.Length > 0)));
            // the prism reference (no Boolean, walls included) must agree with the two exact differences
            Assert.Equal(r.RefUnderM3, r.UnderM3, 5);
            Assert.Equal(r.RefOverM3, r.OverM3, 5);
            Assert.True(r.UnderM3 > 1.0, r.Summary());
            Assert.All(r.Chunks.Where(c => !c.Skipped), c => Assert.InRange(Math.Abs(c.IdentityMissM3), 0.0, 1e-6 * Math.Max(1.0, c.OverM3 + c.UnderM3) + 1e-6));
        }

        [Theory]
        [InlineData(1, 1, 1, 0.5)]
        [InlineData(-1, -1, -1, 0.0)]
        [InlineData(1, 0, -1, 0.5 * 1.0 / (3.0 * 2.0 * 1.0))]       // one corner above
        public void PositivePart_MatchesClosedForms(double a, double b, double c, double expected)
        {
            Assert.Equal(expected, SurveyReconciliation.PositivePart(a, b, c), 12);
        }

        [Fact]
        public void PositivePart_MatchesSampling()
        {
            var rng = new Random(5);
            for (int k = 0; k < 20; ++k) {
                double a = rng.NextDouble() * 2 - 1, b = rng.NextDouble() * 2 - 1, c = rng.NextDouble() * 2 - 1;
                int n = 400; double s = 0;
                for (int i = 0; i < n; ++i)
                    for (int j = 0; j < n - i; ++j) {
                        // barycentric centroid of the sub triangles (two per cell)
                        double u0 = (i + 1.0 / 3) / n, v0 = (j + 1.0 / 3) / n; s += Math.Max(0, a * (1 - u0 - v0) + b * u0 + c * v0);
                        if (i + j < n - 1) { double u1 = (i + 2.0 / 3) / n, v1 = (j + 2.0 / 3) / n; s += Math.Max(0, a * (1 - u1 - v1) + b * u1 + c * v1); }
                    }
                s *= 0.5 / ((double)n * n);
                Assert.Equal(s, SurveyReconciliation.PositivePart(a, b, c), 3);
            }
        }

        [Fact]
        public void SingleStrip_BatterWedgeIsTheOverExcavation()
        {
            // flat ground 100 m; one strip rIn 5 .. rOut 40, floor 80 m, batter 1:1 up to the ground at r = 60. The plan is the nominal strip (vertical wall at 40 m),
            // so the machine took the batter wedge beyond it: over = ang * int r (60 - r) dr over 40..60
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 100, tiles: 1, digMode: DigMode.ExactBoolean);
            store.CaptureOriginal();
            store.Carve(500, 500, 0.0, 0.8, 0.8, 5.0, 40.0, 80.0, 40.0, 1.0, out _);
            var rec = store.DigLog[^1];
            Assert.True(rec.Clean, rec.Reason);
            var plan = new SurveyPlan(store.Original);
            plan.AddCut(rec);
            var r = SurveyReconciliation.Reconcile(store, plan.Height, chunkRange: plan.ChunkRange(ExactDigWorld.ChunkCells));
            _out.WriteLine(r.Summary());
            Assert.True(r.Clean, string.Join("; ", r.Chunks.Where(c => c.Failure.Length > 0)));
            double wedge = 1.6 * (60.0 * (60 * 60 - 40 * 40) / 2.0 - (Math.Pow(60, 3) - Math.Pow(40, 3)) / 3.0);
            Assert.InRange(r.OverM3 / wedge, 0.97, 1.03);   // the plan wall is a 1 m ramp on the sample grid, the mined wall is exact
            Assert.InRange(r.UnderM3, 0.0, 0.03 * wedge);
            Assert.All(r.Chunks.Where(c => !c.Skipped), c => Assert.InRange(Math.Abs(c.IdentityMissM3), 0.0, 1e-6));
        }

        [Fact]
        [Trait("Category", "Slow")]   // up to 6 s on a loaded runner: 12 overlapping strips through the exact cut, then the reconciliation of every touched chunk
        public void ProceduralStrips_OnFlatGround_ReconcileCleanWithTheVolumeIdentity()
        {
            // one stand, two 6 m slices, six overlapping strips per slice: the shape of the demo's planned blocks, on flat ground
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 100, tiles: 1, digMode: DigMode.ExactBoolean);
            store.CaptureOriginal();
            var plan = new SurveyPlan(store.Original);
            var rng = new Random(11);
            for (int round = 0; round < 1; ++round) {   // one stand, two slices: the 3 x 4 version took 13.6 s, the identity and the clean result are per chunk
                double px = 300 + 250 * rng.NextDouble(), py = 300 + 250 * rng.NextDouble();
                for (int slice = 0; slice < 2; ++slice) {
                    double floor = 100 - 6 * (slice + 1), axis = rng.NextDouble() * 6.28;
                    double[] e = CutBlockPlan.StripEdges(-0.7, 0.7, 6);
                    for (int k = 0; k < 6; ++k) {
                        double a0 = e[k] - (k > 0 ? CutBlockPlan.StripOverlapRad : 0), a1 = e[k + 1], mid = axis + 0.5 * (a0 + a1), half = 0.5 * (a1 - a0);
                        store.Carve(px, py, mid, half, half, 0.0, 55.0, floor, 30.0, 1.2, out _);
                        plan.AddCut(store.DigLog[^1]);
                    }
                }
            }
            var r = SurveyReconciliation.Reconcile(store, plan.Height, chunkRange: plan.ChunkRange(ExactDigWorld.ChunkCells));
            _out.WriteLine(r.Summary());
            Assert.True(r.Clean, string.Join("; ", r.Chunks.Where(c => c.Failure.Length > 0)));
            Assert.True(r.ChunksComputed > 15);
            Assert.All(r.Chunks.Where(c => !c.Skipped), c => Assert.InRange(Math.Abs(c.IdentityMissM3), 0.0, 1e-6 * Math.Max(1.0, c.OverM3 + c.UnderM3) + 1e-6));
        }

        [Fact]
        public void TouchingSurfaces_AreCleanWithContacts()
        {
            // a checkerboard plan 1 m below the ground: the lowered cells touch each other only at points, so the exact difference touches itself (Contacts > 0,
            // NotCleanReason "self-intersections" by design) and is accepted; the volume is the ground-plan gap of the cells
            var store = Store();
            var r = SurveyReconciliation.Reconcile(store, (x, y) => ((x + y) & 1) == 0 ? store.CellHeight(x, y) - 1.0 : store.CellHeight(x, y), computeUntouched: true, chunkRange: (0, 0, 1, 1));
            _out.WriteLine(r.Summary());
            Assert.True(r.Clean, string.Join("; ", r.Chunks.Where(c => c.Failure.Length > 0)));
            Assert.True(r.Chunks.Sum(c => c.Contacts) > 0);
            Assert.Equal(r.UnderM3, r.RefUnderM3, 6);
            Assert.True(r.UnderM3 > 100);
        }

        [Fact]
        public void Volume_UsesALocalOrigin()
        {
            // a unit box at UTM-like coordinates: the sum about the world origin loses digits to cancellation, about the local origin it is exact
            double x0 = 5.64e6, y0 = 3.24e5;
            var m = new DMesh3();
            var v = new int[8];
            for (int i = 0; i < 8; ++i) v[i] = m.AppendVertex(new Vector3d(x0 + ((i & 1) == 0 ? 0 : 1.0), y0 + ((i & 2) == 0 ? 0 : 1.0), (i & 4) == 0 ? 0 : 1.0));
            int[][] q = { new[] { 0, 2, 3, 1 }, new[] { 4, 5, 7, 6 }, new[] { 0, 1, 5, 4 }, new[] { 2, 6, 7, 3 }, new[] { 0, 4, 6, 2 }, new[] { 1, 3, 7, 5 } };
            foreach (var f in q) { m.AppendTriangle(v[f[0]], v[f[1]], v[f[2]]); m.AppendTriangle(v[f[0]], v[f[2]], v[f[3]]); }
            double local = Math.Abs(SurveyReconciliation.Volume(m, x0, y0));
            Assert.Equal(1.0, local, 12);
        }

        [Fact]
        public void SurveyPlan_NeverRaisesTheGround_AndKeepsTheLowestFloor()
        {
            var store = Store(); double g = GroundOf(store);
            var plan = new SurveyPlan(store);
            plan.AddStrip(500, 500, 0.0, 0.5, 0.5, 5.0, 40.0, g + 5.0);   // a floor above the ground plans no fill
            Assert.Equal(g, plan.Height(520, 500), 9);
            plan.AddStrip(500, 500, 0.0, 0.5, 0.5, 5.0, 40.0, g - 3.0);
            plan.AddStrip(500, 500, 0.0, 0.5, 0.5, 5.0, 40.0, g - 1.0);   // a higher floor over the same cells does not raise the plan
            Assert.Equal(g - 3.0, plan.Height(520, 500), 9);
            Assert.Equal(g, plan.Height(520, 560), 9);                      // outside the strip
            Assert.Equal(g, plan.Height(450, 500), 9);                      // behind the stand (outside the sector)
            Assert.Equal(3, plan.Cuts);
        }

        [Theory]
        [InlineData("", true, 0, "")]
        [InlineData("", false, 0, "")]
        [InlineData("self-intersections", true, 3, "")]                                        // contacts of the exact result: accepted
        [InlineData("self-intersections", true, 0, "self-intersections")]                     // crossings without contacts: a defect
        [InlineData("self-intersections", false, 3, "self-intersections (rounding not clean)")]
        [InlineData("degenerate triangles", true, 5, "degenerate triangles")]
        [InlineData("degenerate triangles", false, 0, "degenerate triangles (rounding not clean)")]
        public void CleanReason_AcceptsOnlyContactsOfAnExactResult(string reason, bool roundingClean, int contacts, string expected)
        {
            Assert.Equal(expected, SurveyReconciliation.CleanReason(reason, roundingClean, contacts));
        }

        [Fact]
        public void IdentityBreak_FlagsAWrongDifferenceAndAcceptsRounding()
        {
            Assert.Equal("", SurveyReconciliation.IdentityBreak(1000.0, 900.0, 105.0, 5.0));
            Assert.Equal("", SurveyReconciliation.IdentityBreak(1000.0, 900.0, 105.0, 5.0 + 5e-5));   // 5e-5 m3 off: rounding of the doubles
            Assert.NotEqual("", SurveyReconciliation.IdentityBreak(1000.0, 900.0, 105.0, 5.5));        // half a cubic metre missing
            Assert.NotEqual("", SurveyReconciliation.IdentityBreak(1000.0, 900.0, 5.0, 105.0));        // over and under swapped
        }

        static DMesh3 Box(double x0, double x1, double y0, double y1, double z0, double z1)
        {
            var m = new DMesh3();
            var v = new int[8];
            for (int i = 0; i < 8; ++i) v[i] = m.AppendVertex(new Vector3d((i & 1) == 0 ? x0 : x1, (i & 2) == 0 ? y0 : y1, (i & 4) == 0 ? z0 : z1));
            int[][] q = { new[] { 0, 2, 3, 1 }, new[] { 4, 5, 7, 6 }, new[] { 0, 1, 5, 4 }, new[] { 2, 6, 7, 3 }, new[] { 0, 4, 6, 2 }, new[] { 1, 3, 7, 5 } };
            foreach (var f in q) { m.AppendTriangle(v[f[0]], v[f[1]], v[f[2]]); m.AppendTriangle(v[f[0]], v[f[2]], v[f[3]]); }
            if (ExactDigWorld.SignedVolume(m) < 0) m.ReverseOrientation();
            return m;
        }

        [Fact]
        public void Difference_AtUtmLikeCoordinates_KeepsTheVolumeExact_AndChecksTheBandSum()
        {
            // chunk at sample column (5640000, 324000): the plan box is 2 m high, the mined box 1 m, so plan minus mined is a 10 x 10 x 1 m slab of 100 m3.
            // About the world origin the triple products are of the order 1e19 and lose all digits; about the local origin the volume is exact
            const int x0 = 5640000, y0 = 324000;
            DMesh3 plan = Box(x0 + 0.5, x0 + 10.5, y0 + 0.5, y0 + 10.5, 0, 2), mined = Box(x0 + 0.5, x0 + 10.5, y0 + 0.5, y0 + 10.5, 0, 1);
            var bands = new[] { ("lower", double.NegativeInfinity, 1.5), ("upper", 1.5, double.PositiveInfinity) };
            var per = new double[2]; int contacts = 0;
            string why = SurveyReconciliation.Difference(plan, mined, bands, null, x0, x0 + 10, y0, y0 + 10, -10.0, out double v, per, ref contacts);
            Assert.Equal("", why);
            Assert.Equal(100.0, v, 9);
            Assert.Equal(50.0, per[0], 9);
            Assert.Equal(50.0, per[1], 9);
            // bands with a gap do not add up to the whole: refused
            var gap = new[] { ("lower", double.NegativeInfinity, 1.2), ("upper", 1.5, double.PositiveInfinity) };
            why = SurveyReconciliation.Difference(plan, mined, gap, null, x0, x0 + 10, y0, y0 + 10, -10.0, out _, new double[2], ref contacts);
            Assert.Contains("bands add up", why);
        }

        // a 20 x 20 m block, 10 m high, whose top rises to a peak of 0.5 m; the tip is a thin triangle (edges 3.9e-4, 3.3e-4 and 6.7e-5 m, height about 3e-7 m, the edges steep), as where two terrain
        // surfaces nearly meet. Its area is below the degenerate limit of the rounding repair, its shortest edge below the default bound (1e-5 of the diagonal, 3e-4 m)
        static DMesh3 BlockWithThinTip()
        {
            DMesh3 m = Box(0, 20, 0, 20, 0, 10);
            int top = m.TriangleIndices().First(t => { Index3i f = m.GetTriangle(t); return m.GetVertex(f.a).z == 10 && m.GetVertex(f.b).z == 10 && m.GetVertex(f.c).z == 10; });
            Index3i o = m.GetTriangle(top);
            Vector3d c = (m.GetVertex(o.a) + m.GetVertex(o.b) + m.GetVertex(o.c)) / 3 + new Vector3d(0, 0, 0.5);
            int p = m.AppendVertex(c), q = m.AppendVertex(c + new Vector3d(2e-4, 0, -3.4e-4)), r = m.AppendVertex(c + new Vector3d(1.66e-4, 4e-7, -2.82e-4));
            // (the corner of the outer triangle nearest in direction to each corner of the tip: any choice that keeps the order is a closed, simple surface)
            int[] outer = { o.a, o.b, o.c }, tip = { p, q, r };
            m.RemoveTriangle(top, false);
            m.AppendTriangle(p, q, r);
            for (int i = 0; i < 3; ++i) {
                int j = (i + 1) % 3;
                m.AppendTriangle(outer[i], outer[j], tip[i]);
                m.AppendTriangle(outer[j], tip[j], tip[i]);
            }
            return m;
        }

        [Fact]
        public void Difference_GivesEveryBooleanTheSurveyBound()
        {
            // (configure sees each boolean after its bound is set: the difference and the slab of each of the two bands)
            DMesh3 plan = BlockWithThinTip(), mined = Box(0, 20, 0, 20, 0, 9.5);
            var seen = new System.Collections.Generic.List<double>();
            int contacts = 0;
            var bands = new[] { ("low", double.NegativeInfinity, 10.0), ("high", 10.0, double.PositiveInfinity) };
            Assert.Equal("", SurveyReconciliation.Difference(plan, mined, bands, b => seen.Add(b.RoundingMaxDisplacement), 0, 20, 0, 20, -10.0, out _, new double[2], ref contacts));
            Assert.Equal(new[] { 1e-6, 1e-6, 1e-6 }, seen.ToArray());
        }

        [Fact]
        public void Difference_ThinTriangle_KeepsTheVolumeIdentity()
        {
            // #2978, chunk (126,232): with the library's default bound the rounding repair contracts the short edge and moves the volume by more than the identity allows
            DMesh3 plan = BlockWithThinTip(), mined = Box(0, 20, 0, 20, 0, 9.5);
            Assert.True(plan.IsClosed());
            Assert.Equal(0, gs.MeshRepairMetrics.SelfIntersections(plan));
            double vPlan = SurveyReconciliation.Volume(plan, 0, 0), vMined = SurveyReconciliation.Volume(mined, 0, 0);
            var all = new[] { ("all", double.NegativeInfinity, double.PositiveInfinity) };
            string Balance(double bound)
            {
                int contacts = 0;
                Action<ExactMeshBoolean> configure = null;
                if (bound > 0) configure = b => b.RoundingMaxDisplacement = bound;
                Assert.Equal("", SurveyReconciliation.Difference(plan, mined, all, configure, 0, 20, 0, 20, -10.0, out double over, new double[1], ref contacts));
                Assert.Equal("", SurveyReconciliation.Difference(mined, plan, all, configure, 0, 20, 0, 20, -10.0, out double under, new double[1], ref contacts));
                return SurveyReconciliation.IdentityBreak(vPlan, vMined, over, under);
            }
            Assert.Contains("volume identity broken", Balance(1e-5));   // (the library's default, the bound of the survey before)
            Assert.Equal("", Balance(0));
            // the lower side is pinned as a number: on the terrain list a tenth of it leaves a needle that the repair cannot remove (one chunk more fails); 3,693 random tips
            // of this block gave no such case, so there is no procedural one
            Assert.Equal(1e-6, SurveyReconciliation.RoundingDisplacement);
        }

        [Fact]
        public void Reconcile_IsDeterministic_SerialEqualsParallel_AndRepeatable()
        {
            var store = Store(); double g = GroundOf(store);
            var bands = new[] { ("low", double.NegativeInfinity, g - 1.0), ("high", g - 1.0, double.PositiveInfinity) };
            var plan = Rect(g - 1.5, g, 20, 60, 20, 50);
            var serial = SurveyReconciliation.Reconcile(store, plan, bands, chunkRange: Range, maxParallel: 1);
            var par = SurveyReconciliation.Reconcile(store, plan, bands, chunkRange: Range, maxParallel: 4);
            var again = SurveyReconciliation.Reconcile(store, plan, bands, chunkRange: Range, maxParallel: 4);
            foreach (var other in new[] { par, again }) {
                Assert.Equal(serial.OverM3, other.OverM3);      // bit for bit: the sums run in chunk order after the parallel part
                Assert.Equal(serial.UnderM3, other.UnderM3);
                for (int b = 0; b < serial.Bands.Count; ++b) { Assert.Equal(serial.Bands[b].UnderM3, other.Bands[b].UnderM3); Assert.Equal(serial.Bands[b].OverM3, other.Bands[b].OverM3); }
                for (int i = 0; i < serial.Chunks.Count; ++i) { Assert.Equal(serial.Chunks[i].UnderM3, other.Chunks[i].UnderM3); Assert.Equal(serial.Chunks[i].Contacts, other.Chunks[i].Contacts); }
            }
        }

        [Fact]
        public void PrismReference_MatchesAClosedFormWithAWall()
        {
            // plan: flat top z = 2.2 over [0,10]^2. Mined: a mined top of two triangles (a,b,d) with heights 0, 2, 2.5 and (b,c,d) with 2, 3, 2.5 (area 30 each, mean 1.5 and 2.5, on a 10 x 6 rectangle: not symmetric about a diagonal).
            // Over (plan above mined) = 21.376 and under = 9.376 (positive and negative part of 2.2 - z over the two triangles, closed form per triangle; over - under = 2.2 * 60 - 120 = 12 checks the sum). The plan crosses the mined top, so the position of the zero line matters. The plan's diagonal differs, so the triangles are clipped into pieces
            var plan = Box(0, 10, 0, 6, -1, 2.2);
            var mined = new DMesh3();
            int a = mined.AppendVertex(new Vector3d(0, 0, 0)), b = mined.AppendVertex(new Vector3d(10, 0, 2)), c = mined.AppendVertex(new Vector3d(10, 6, 3)), d = mined.AppendVertex(new Vector3d(0, 6, 2.5));
            int a0 = mined.AppendVertex(new Vector3d(0, 0, -1)), b0 = mined.AppendVertex(new Vector3d(10, 0, -1)), c0 = mined.AppendVertex(new Vector3d(10, 6, -1)), d0 = mined.AppendVertex(new Vector3d(0, 6, -1));
            mined.AppendTriangle(a, b, d); mined.AppendTriangle(b, c, d);                      // top, facing up, the other diagonal than the plan's so the triangles are clipped
            mined.AppendTriangle(a0, c0, b0); mined.AppendTriangle(a0, d0, c0);                // bottom
            mined.AppendTriangle(a, a0, b0); mined.AppendTriangle(a, b0, b);
            mined.AppendTriangle(b, b0, c0); mined.AppendTriangle(b, c0, c);
            mined.AppendTriangle(c, c0, d0); mined.AppendTriangle(c, d0, d);
            mined.AppendTriangle(d, d0, a0); mined.AppendTriangle(d, a0, a);
            SurveyReconciliation.PrismReference(mined, plan, out double over, out double under);
            Assert.Equal(21.376, over, 9);
            Assert.Equal(9.376, under, 9);
            SurveyReconciliation.PrismReference(plan, mined, out double over2, out double under2);   // roles swapped: over and under exchange
            Assert.Equal(9.376, over2, 9);
            Assert.Equal(21.376, under2, 9);
        }

        [Fact]
        public void FailedChunk_IsCountedAtThePrismValue_NotInTheBands()
        {
            // a boolean that throws (the configure hook) fails every chunk; the totals must then be the prism-reference values, flagged, and the bands stay empty
            var store = Store(); double g = GroundOf(store);
            var bands = new[] { ("low", double.NegativeInfinity, g - 1.0), ("high", g - 1.0, double.PositiveInfinity) };
            var r = SurveyReconciliation.Reconcile(store, Rect(g - 1.5, g, 20, 60, 20, 50), bands, configure: op => throw new InvalidOperationException("forced"), chunkRange: Range);
            Assert.True(r.ChunksFailed > 0);
            Assert.Equal(r.ChunksFailed, r.ChunksComputed);
            Assert.All(r.Chunks.Where(c => !c.Skipped), c => { Assert.True(c.FellBack); Assert.Contains("forced", c.Failure); Assert.Equal(c.RefUnderM3, c.UnderM3); Assert.Equal(c.RefOverM3, c.OverM3); });
            Assert.Equal(41 * 31 * 1.5, r.UnderM3, 6);        // the prism value of the whole rectangle
            Assert.Equal(0.0, r.OverM3, 9);
            Assert.All(r.Bands, b => { Assert.Equal(0.0, b.UnderM3); Assert.Equal(0.0, b.OverM3); });
        }

        // piecewise linear column top of a rectangle [0,w] x [0,h] from four corner heights, diagonal a-c (a = (0,0), c = (w,h)) or b-d (b = (w,0), d = (0,h))
        static DMesh3 Column(double w, double h, double za, double zb, double zc, double zd, bool diagAC)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, za)), b = m.AppendVertex(new Vector3d(w, 0, zb)), c = m.AppendVertex(new Vector3d(w, h, zc)), d = m.AppendVertex(new Vector3d(0, h, zd));
            int a0 = m.AppendVertex(new Vector3d(0, 0, -1)), b0 = m.AppendVertex(new Vector3d(w, 0, -1)), c0 = m.AppendVertex(new Vector3d(w, h, -1)), d0 = m.AppendVertex(new Vector3d(0, h, -1));
            if (diagAC) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); } else { m.AppendTriangle(a, b, d); m.AppendTriangle(b, c, d); }
            m.AppendTriangle(a0, c0, b0); m.AppendTriangle(a0, d0, c0);
            m.AppendTriangle(a, a0, b0); m.AppendTriangle(a, b0, b); m.AppendTriangle(b, b0, c0); m.AppendTriangle(b, c0, c);
            m.AppendTriangle(c, c0, d0); m.AppendTriangle(c, d0, d); m.AppendTriangle(d, d0, a0); m.AppendTriangle(d, a0, a);
            return m;
        }

        static double TopZ(double w, double h, double za, double zb, double zc, double zd, bool diagAC, double x, double y)
        {
            // plane through the three corners of the triangle that holds (x, y), solved independently of the library's barycentric code
            (double x, double y, double z) p0, p1, p2;
            bool first = diagAC ? y * w <= x * h : h * x + w * y <= w * h;
            if (diagAC) { if (first) { p0 = (0, 0, za); p1 = (w, 0, zb); p2 = (w, h, zc); } else { p0 = (0, 0, za); p1 = (w, h, zc); p2 = (0, h, zd); } }
            else { if (first) { p0 = (0, 0, za); p1 = (w, 0, zb); p2 = (0, h, zd); } else { p0 = (w, 0, zb); p1 = (w, h, zc); p2 = (0, h, zd); } }
            double ux = p1.x - p0.x, uy = p1.y - p0.y, uz = p1.z - p0.z, vx = p2.x - p0.x, vy = p2.y - p0.y, vz = p2.z - p0.z;
            double nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
            return p0.z - (nx * (x - p0.x) + ny * (y - p0.y)) / nz;
        }

        [Fact]
        public void PrismReference_TiltedPlanAgainstTiltedGround_MatchesSampling()
        {
            // both surfaces tilted and crossing each other, different diagonals: no symmetry argument can hide a wrong weight or a wrong clip
            const double w = 10, h = 6;
            DMesh3 plan = Column(w, h, 1.0, 3.0, 1.5, 2.8, true), mined = Column(w, h, 0.5, 2.0, 3.0, 2.5, false);
            SurveyReconciliation.PrismReference(mined, plan, out double over, out double under);
            int nx = 800, ny = 480; double dA = w * h / ((double)nx * ny), eo = 0, eu = 0;
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    double x = (i + 0.5) * w / nx, y = (j + 0.5) * h / ny;
                    double dz = TopZ(w, h, 1.0, 3.0, 1.5, 2.8, true, x, y) - TopZ(w, h, 0.5, 2.0, 3.0, 2.5, false, x, y);
                    if (dz > 0) eo += dz * dA; else eu -= dz * dA;
                }
            Assert.True(eo > 5 && eu > 5, "the surfaces must cross");
            Assert.Equal(eo, over, 1);   // midpoint sampling error of a kinked integrand, about 1e-2
            Assert.Equal(eu, under, 1);
        }
    }
}
