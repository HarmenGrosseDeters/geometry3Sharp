using System.Linq;
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using g3;
using gs;
using LigniteDesktop;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    public class ExactDigTests
    {
        readonly ITestOutputHelper _out;
        public ExactDigTests(ITestOutputHelper o) { _out = o; }

        [Fact]
        public void Cutter_IsClosedOutwardAndMatchesSectorVolume()
        {
            DMesh3 c = ExactDigWorld.BuildCutter(500, 500, 0.3, 0.8, 0.8, 5, 40, 10, 20, 1.0, -300);
            Assert.NotNull(c);
            double v = ExactDigWorld.SignedVolume(c);
            if (v < 0) { c.ReverseOrientation(); v = -v; }
            Assert.Equal("", MeshRobustRepair.NotCleanReason(c));
            // analytic: floor slab r in [5,40] + batter wedge to r = 60 (height 20 at slope 1)
            double ang = 1.6;
            double slab = 0.5 * ang * (40 * 40 - 5 * 5) * 20.0;
            double wedge = ang * (0.5 * (60 * 60 - 40 * 40) * 20.0 - (Math.Pow(60, 3) - Math.Pow(40, 3)) / 3.0 + 40.0 * 0.5 * (60 * 60 - 40 * 40) * 0.0) ;
            // wedge height at r is (20 - (r-40)) for r in 40..60: integral of r*(60-r) dr
            wedge = ang * (60.0 * (60 * 60 - 40 * 40) / 2.0 - (Math.Pow(60, 3) - Math.Pow(40, 3)) / 3.0);
            double expected = slab + wedge;
            Assert.InRange(v / expected, 0.998, 1.0);   // chord polygon is inscribed
        }

        [Fact]
        public void FlatCut_ExactVolumeMatchesAnalyticSweep_AndGridFollows()
        {
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1, digMode: DigMode.ExactBoolean);
            var touched = store.Carve(500, 500, 0.0, 1.0, 1.0, 0.0, 60.0, 30.0, 40.0, 1.0, out double removed);
            var rec = store.DigLog[^1];
            _out.WriteLine(rec.ToString());
            Assert.Equal(DigMode.ExactBoolean, rec.UsedMode);
            Assert.True(rec.Clean, rec.Reason);
            Assert.Equal(0, rec.SeamMismatches);
            Assert.InRange(rec.ExactRemovedM3 / rec.AnalyticSweepM3, 0.995, 1.005);
            Assert.InRange(rec.GridRemovedM3 / rec.AnalyticSweepM3, 0.97, 1.03);   // column sampling of a sloped face
            Assert.InRange(removed / rec.ExactRemovedM3, 0.99, 1.01);              // booked per 1 m2 column
            Assert.True(removed > 0 && touched.Count > 0);
            Assert.True(store.SampleHeight(500 + 30, 500) < 31.0);
            Assert.Equal(50.0, store.SampleHeight(500 + 150, 500), 1);
            // mass balance: ExcavatedM3 equals the booked classes
            double sum = 0; foreach (double d in store.RemovedByClass) sum += d;
            Assert.Equal(store.ExcavatedM3, sum, 6);
        }

        [Fact]
        public void CutAcrossChunkSeams_SeamsAreIdentical_AndSecondCutUsesTheSolid()
        {
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1, digMode: DigMode.ExactBoolean);
            // 64 m chunks: a cut centred at the corner of four chunks (x = y = 512)
            store.Carve(512.0, 512.0, 0.0, Math.PI, Math.PI, 0.0, 45.0, 35.0, 30.0, 1.2, out _);   // r_in 0.5: cutter vertices exactly on the seam planes x, y = 512.5
            var r1 = store.DigLog[^1];
            _out.WriteLine(r1.ToString());
            Assert.True(r1.Clean, r1.Reason);
            Assert.True(r1.ChunksCut >= 4);
            Assert.Equal(0, r1.ChunksResynced);
            Assert.Equal(0, r1.SeamMismatches);
            // the seam faces are real (the cut reaches 35 m on a 50 m ground) and identical on all four shared planes around the corner
            var w = store.ExactWorld;
            int k = 512 / ExactDigWorld.ChunkCells;   // 512 is a seam for every power-of-two chunk size up to 512
            foreach (var (a, b, xAxis) in new[] { ((k - 1, k - 1), (k, k - 1), true), ((k - 1, k), (k, k), true), ((k - 1, k - 1), (k - 1, k), false), ((k, k - 1), (k, k), false) }) {
                DMesh3 ma = w.ChunkMesh(a.Item1, a.Item2), mb = w.ChunkMesh(b.Item1, b.Item2);
                Assert.True(ExactDigWorld.SeamsAgree(ma, mb, xAxis, 512.5, out string d), d);
                var (verts, area2) = ExactDigWorld.SeamFace(ma, xAxis, 512.5);
                Assert.True(verts.Count > 4 && area2 > 0);
                Assert.Contains(verts, q => Math.Abs(q.Item2 - 35.0) < 1e-9);   // the cut floor reaches the seam
            }
            store.Carve(540.0, 512.5, Math.PI, 0.7, 0.7, 0.0, 30.0, 28.0, 30.0, 1.2, out _);
            var r2 = store.DigLog[^1];
            _out.WriteLine(r2.ToString());
            Assert.True(r2.Clean, r2.Reason);
            Assert.Equal(0, r2.SeamMismatches);
        }

        [Fact]
        public void SeamCheck_DetectsAChunkCutByADifferentCutter()
        {
            // mutant of the seam contract: the right chunk is cut by a cutter 1 micrometre off; the seam faces must then disagree
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1, digMode: DigMode.ExactBoolean);
            var w = new ExactDigWorld(store);
            DMesh3 a = w.ChunkMesh(0, 0), b = w.ChunkMesh(1, 0);
            double seam = ExactDigWorld.ChunkCells + 0.5;
            DMesh3 c0 = ExactDigWorld.BuildCutter(seam, 0.5 * ExactDigWorld.ChunkCells, Math.PI / 2, 0.6, 0.6, 0.0, 20.0, 40.0, 20.0, 1.0, -300);
            DMesh3 c1 = new DMesh3(c0); MeshTransforms.Translate(c1, new Vector3d(0, 1e-6, 0));
            foreach (var c in new[] { c0, c1 }) if (ExactDigWorld.SignedVolume(c) < 0) c.ReverseOrientation();
            DMesh3 Cut(DMesh3 m, DMesh3 cutter) { var op = new ExactMeshBoolean(m, cutter, ExactMeshBoolean.Operations.Difference) { SafeRounding = true }; Assert.True(op.Compute()); return op.Result; }
            DMesh3 ra = Cut(a, c0), rb = Cut(b, c0), rbMut = Cut(b, c1);
            Assert.True(ExactDigWorld.SeamFace(ra, true, seam).verts.Count > 4);
            Assert.True(ExactDigWorld.SeamsAgree(ra, rb, true, seam, out string d), d);
            Assert.False(ExactDigWorld.SeamsAgree(ra, rbMut, true, seam, out _));
        }

        /// <summary> rough ground near a seam: 50 m minus a smooth wave of up to 0.6 m (lowered cell by cell) </summary>
        static DgmTileStore RoughStore()
        {
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1, digMode: DigMode.ExactBoolean);
            double span = store.ZMax - store.ZMin;
            var touched = new HashSet<int>();
            for (int y = 400; y < 600; ++y)
                for (int x = 400; x < 600; ++x)
                    store.ApplyCutHeight(x, y, 49.4 + 0.3 * (1 + Math.Sin(0.7 * x + 0.3 * y)) * (0.5 + 0.5 * Math.Cos(1.3 * y - 0.2 * x)), span, touched, out _, book: false);
            return store;
        }

        // an up-facing and a down-facing unit triangle over the same plan area, the down one dz above the up one (not a closed solid: OverhangArea reads the faces only)
        static DMesh3 SheetPair(double dz, double shiftX = 0)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 10)), b = m.AppendVertex(new Vector3d(1, 0, 10)), c = m.AppendVertex(new Vector3d(0, 1, 10));
            int d = m.AppendVertex(new Vector3d(shiftX, 0, 10 + dz)), e = m.AppendVertex(new Vector3d(shiftX + 1, 0, 10 + dz)), f = m.AppendVertex(new Vector3d(shiftX, 1, 10 + dz));
            m.AppendTriangle(a, b, c);      // counter-clockwise from above: faces up
            m.AppendTriangle(d, f, e);      // clockwise: faces down
            return m;
        }

        [Theory]
        [InlineData(0.0, 0.0)]
        [InlineData(1e-6, 0.0)]
        [InlineData(-1e-6, 0.0)]
        [InlineData(9e-5, 0.0)]
        [InlineData(0.0, 0.1)]       // the down sheet lies over most of the up one, its centroid inside it
        public void CoplanarCrack_IsNotAnOverhang(double dz, double shiftX)
        {
            Assert.Equal(0.0, ExactDigWorld.OverhangArea(SheetPair(dz, shiftX), 0.0));
        }

        [Theory]
        [InlineData(2e-4, 0.0)]      // a gap of 0.2 mm is already a roof
        [InlineData(0.5, 0.0)]
        [InlineData(0.0, 5.0)]       // coplanar but not above the up face in plan: a roof over nothing
        public void RealRoof_StaysAnOverhang(double dz, double shiftX)
        {
            Assert.Equal(0.5, ExactDigWorld.OverhangArea(SheetPair(dz, shiftX), 0.0), 12);
        }

        [Theory]
        [InlineData(1e-6, 0.0, 0.0)]
        [InlineData(0.5, 0.0, 0.5)]
        public void NewOverhangArea_NetsCracksToo(double dz, double shiftX, double expected)
        {
            // the cut-time check (what refuses a cut) judges the new down faces of the result, not OverhangArea: the same crack rule applies there
            var result = SheetPair(dz, shiftX);
            var input = new DMesh3();
            Assert.Equal(expected, ExactDigWorld.NewOverhangArea(result, input, 0.0), 12);
        }

        [Fact]
        public void DownSheetWithoutAnyUpFace_StaysAnOverhang_AndBelowTheToleranceIsNotLookedAt()
        {
            var m = SheetPair(0.0);
            m.RemoveTriangle(0);
            Assert.Equal(0.5, ExactDigWorld.OverhangArea(m, 0.0), 12);
            // a sliver below the tolerance is returned as before, with or without a partner
            var n = new DMesh3();
            n.AppendTriangle(n.AppendVertex(new Vector3d(0, 0, 1)), n.AppendVertex(new Vector3d(0, 1e-2, 1)), n.AppendVertex(new Vector3d(1e-2, 0, 1)));
            Assert.Equal(0.5e-4, ExactDigWorld.OverhangArea(n, 0.0), 15);
        }

        [Fact]
        public void CutterFaceGrazingASeamCorner_KeepsSeamsIdentical()
        {
            // the case found on the Hambach block: a vertical cutter face passes a fraction of a millimetre from the point where a seam plane meets a row of the
            // sample grid, so one chunk gets two intersection points 0.5 mm apart next to the seam. A per-chunk rounding repair (SafeRounding) contracted that
            // sliver in one chunk only and moved its seam vertex; the seams must stay identical and the cut clean.
            int c = ExactDigWorld.ChunkCells;
            double seam = 512 + 0.5;
            int fails = 0, cuts = 0;
            foreach (double d in new[] { 4.5e-4, -4.5e-4, 1e-4, 2e-3, -7e-4 })
                foreach (double th in new[] { 0.6435, 2.2, -0.9 }) {
                    var store = RoughStore();
                    double cx = seam, cy = 512 + 0.5 + (cuts % 3) - 1;     // a sample row on the seam
                    double ux = Math.Cos(th), uy = Math.Sin(th);
                    double px = cx - 50 * ux - d * uy, py = cy - 50 * uy + d * ux;   // the side face th passes (cx, cy) at distance |d|
                    store.Carve(px, py, th + 0.3, 0.3, 0.3, 5.0, 80.0, 47.0, 10.0, 1.0, out _);
                    var r = store.DigLog[^1];
                    ++cuts;
                    if (!r.Clean || r.SeamMismatches > 0) { ++fails; _out.WriteLine(r.ToString() + " " + r.Reason); }
                    Assert.True(r.ExactRemovedM3 > 0, r.ToString());
                }
            Assert.Equal(0, fails);
        }

        [Theory]
        [InlineData(false, 2.4e-4, 1.2, 2)]
        [InlineData(false, -2.4e-4, 0.6435, 0)]
        [InlineData(false, 1e-4, 1.2, 2)]
        [InlineData(false, -5e-5, 0.6435, 0)]
        [InlineData(false, -3e-4, 0.6435, 0)]
        [InlineData(true, 1e-4, -2.4, 4)]
        [InlineData(true, 3e-4, 3.9, 3)]
        public void RoundingRepairNextToASeam_AddsNoTriangleToTheSeam(bool ySeam, double d, double th, int row)
        {
            // the cause of the seam mismatches of the long Hambach run: the cutter face crosses the top triangles a fraction of a millimetre from a grid vertex
            // on the seam, leaving a vertex just off the seam plane next to two seam vertices. The rounding repair contracted it into a seam vertex (seam
            // vertices are fixed), which turned the sliver into a new seam triangle in one chunk only: same seam vertices, seam area +1e-5 m2. Every edge at
            // a seam vertex is locked now. (Before the fix each of these cases fell back with "seam mismatch"; 9 of 160 in the sweep they come from.)
            var store = RoughStore();
            double cx = ySeam ? 500.5 + row : 512.5, cy = ySeam ? 512.5 : 500.5 + row;
            double ux = Math.Cos(th), uy = Math.Sin(th);
            double px = cx - 50 * ux - d * uy, py = cy - 50 * uy + d * ux;
            store.Carve(px, py, th + 0.3, 0.3, 0.3, 5.0, 80.0, 47.0, 10.0, 1.0, out _);
            var r = store.DigLog[^1];
            _out.WriteLine(r.ToString());
            Assert.True(r.Clean, r.Reason);
            Assert.Equal(0, r.SeamMismatches);
            Assert.True(r.ExactRemovedM3 > 1000);
        }

        static readonly (double px, double py, double a, double h)[] ImprintCuts = {
            (475.13438625500277, 476.6181715329262, 0.3365896687547628, 0.030465900493537028),
            (475.13438625500277, 476.6181715329262, 0.3915214697418369, 0.032009443120569664),
            (475.13438625500277, 476.6181715329262, 0.44954035598297615, 0.02897591940126192),
            (475.13438625500277, 476.6181715329262, 0.5014921947855, 0.023004720143044704),
            (475.13438625500277, 476.6181715329262, 0.5415016350715893, 0.030239339634421904),
            (475.13438625500277, 476.6181715329262, 0.5959803143404332, 0.03576929516939879),
            (475.13438625500277, 476.6181715329262, 0.6615189046792308, 0.029073463827405808),
            (475.13438625500277, 476.6181715329262, 0.7136658323340423, 0.05163028435438419),
            (475.13438625500277, 476.6181715329262, 0.8109264010428108, 0.046552958645649706),
            (475.13438625500277, 476.6181715329262, 0.8980323183341101, 0.02885678908780999),
            (476.52681451031344, 482.45436408919204, 0.3365896687547628, 0.03918589522139444),
            (476.52681451031344, 482.45436408919204, 0.40896145919755167, 0.047806302559937494),
            (476.52681451031344, 482.45436408919204, 0.4985740643174267, 0.032132356536170636),
            (476.52681451031344, 482.45436408919204, 0.556838777389768, 0.037541061080312854),
            (476.52681451031344, 482.45436408919204, 0.6259208995503937, 0.023525866090564927),
            (476.52681451031344, 482.45436408919204, 0.6669726317315235, 0.025531980640502636),
            (476.52681451031344, 482.45436408919204, 0.7120365930125289, 0.05189430847898792),
            (476.52681451031344, 482.45436408919204, 0.8098252099705046, 0.04720853183800752),
            (476.52681451031344, 482.45436408919204, 0.8982422736465197, 0.046319292796458716),
            (476.52681451031344, 482.45436408919204, 0.9848808592394372, 0.025768586456202242),
            (477.91924276562406, 488.29055664545785, 0.3365896687547628, 0.0244011788793845),
            (477.91924276562406, 488.29055664545785, 0.3793920265135318, 0.05038422193908329),
            (477.91924276562406, 488.29055664545785, 0.47416047039169834, 0.026468606506226868),
            (477.91924276562406, 488.29055664545785, 0.5210976834041521, 0.026673808851127422),
            (477.91924276562406, 488.29055664545785, 0.5684453011064068, 0.050934114433794336)
        };

        // Slow: 3.7 s alone (exact cuts on a four-frame mirror theory) (#1928)
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        [Trait("Category", "Slow")]
        public void CutterTouchingTheNeighbourOnly_ImprintIsAddedToTheNeighbourSeam(bool mirrorX, bool mirrorY = false)
        {
            // a stand sweeping strips on one floor, three passes 6 m apart (like the planner's pendulum): the 25th cut's cutter crosses a micrometre bump of
            // one chunk next to a seam but only touches the old floor of the neighbour, so the Boolean imprints a seam vertex on one side only. It lies exactly
            // on the neighbour's seam edge; the exact split there makes both seams identical (before: "seam mismatch"). Mirrored about a seam (x or y =
            // 512.5) the imprint is on the other chunk of the pair, which the seam step visits second: both directions of the split are covered (mirrorY
            // kept as a parameter for probing; the y mirror keeps the imprint on the first side).
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1, digMode: DigMode.ExactBoolean);
            double span = store.ZMax - store.ZMin;
            var touched = new HashSet<int>();
            for (int y = 400; y < 640; ++y)
                for (int x = 400; x < 640; ++x)
                    store.ApplyCutHeight(mirrorX ? 1024 - x : x, mirrorY ? 1024 - y : y, 49.4 + 0.3 * (1 + Math.Sin(0.7 * x + 0.3 * y)) * (0.5 + 0.5 * Math.Cos(1.3 * y - 0.2 * x)), span, touched, out _, book: false);
            double floor = 48.388174517959435;
            int splits = 0;
            foreach (var (px, py, a, h) in ImprintCuts) {
                double mpx = mirrorX ? 1025 - px : px, mpy = mirrorY ? 1025 - py : py;
                double ma = mirrorX ? Math.PI - a : mirrorY ? -a : a;
                store.Carve(mpx, mpy, ma, h, h, 8.0, 70.0, floor, 9.0, 0.78, out _);
                var r = store.DigLog[^1];
                Assert.True(r.Clean, r.ToString() + " " + r.Reason);
                splits += r.SeamSplits;
            }
            _out.WriteLine($"splits {splits}");
            Assert.True(splits >= 1);
            Assert.Equal(0, store.ExactWorld.WorldOverhangColumns());
        }

        [Fact]
        public void RibBetweenCutDownSamples_CrossingASeam_IsCutOnBothSides()
        {
            // two cuts leave a rib 0.4 m wide between two sample columns, running across the seam y = 512.5; every sample near it is cut 1 m below the floor
            // of a third cut that takes the rib: its north end reaches uncut ground (chunk 32 north of the seam is cut), while in the chunk south of
            // the seam it meets only cut-down samples. The grid alone (heights at the sample points) skipped that chunk, so the rib was cut on one side of
            // the seam only ("seam mismatch"; Hambach, cut 2808 of the 480 h replay). A built chunk counts by its mesh's highest point.
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1, digMode: DigMode.ExactBoolean);
            double px = 501, py = 482.5, floor = 45;
            double side = Math.Atan2(0.2, 30);
            store.Carve(px, py, Math.PI / 2 + side + 0.1, 0.1, 0.1, 20.0, 40.0, floor - 1, 10.0, 0.0, out _);
            Assert.True(store.DigLog[^1].Clean, store.DigLog[^1].ToString());
            store.Carve(px, py, Math.PI / 2 - side - 0.1, 0.1, 0.1, 20.0, 40.0, floor - 1, 10.0, 0.0, out _);
            Assert.True(store.DigLog[^1].Clean, store.DigLog[^1].ToString());
            Assert.True(store.CellHeight(500, 512) < floor - 0.9 && store.CellHeight(501, 512) < floor - 0.9);
            store.Carve(px, py, Math.PI / 2, 0.012, 0.012, 25.0, 45.0, floor, 10.0, 0.0, out _);
            var r = store.DigLog[^1];
            _out.WriteLine(r.ToString());
            Assert.True(r.Clean, r.ToString());
            Assert.Equal(0, r.SeamMismatches);
            Assert.True(r.ChunksChanged >= 2, $"{r.ChunksChanged} chunks changed");
            Assert.Equal(0, store.ExactWorld.WorldOverhangColumns());
        }

        static void RoughCuts(DgmTileStore store)
        {
            store.Carve(480.3, 470.1, 1.2, 0.25, 0.25, 5.0, 60.0, 48.0, 10.0, 1.0, out _);
            store.Carve(482.7, 468.9, 1.5, 0.2, 0.3, 5.0, 60.0, 47.5, 10.0, 1.0, out _);
            store.Carve(476.2, 474.4, 0.9, 0.3, 0.2, 5.0, 55.0, 48.5, 10.0, 0.8, out _);
        }

        [Fact]
        public void SameCuts_GiveBitIdenticalChunks()
        {
            // determinism: the chunk Booleans and repairs run in parallel; two runs of the same cuts give the same chunk meshes bit for bit
            var a = RoughStore(); var b = RoughStore();
            RoughCuts(a); RoughCuts(b);
            Assert.All(a.DigLog, r => Assert.True(r.Clean, r.ToString()));
            int compared = 0;
            for (int cy = 27; cy <= 36; ++cy)
                for (int cx = 27; cx <= 36; ++cx) {
                    DMesh3 ma = a.ExactWorld.ChunkMesh(cx, cy), mb = b.ExactWorld.ChunkMesh(cx, cy);
                    Assert.Equal(ma.VertexCount, mb.VertexCount);
                    Assert.Equal(ma.TriangleCount, mb.TriangleCount);
                    foreach (int v in ma.VertexIndices()) Assert.Equal(ma.GetVertex(v), mb.GetVertex(v));
                    foreach (int tid in ma.TriangleIndices()) Assert.Equal(ma.GetTriangle(tid), mb.GetTriangle(tid));
                    ++compared;
                }
            Assert.Equal(100, compared);
        }

        [Fact]
        public void CutsInAClone_LeaveTheLiveWorldAsItWas()
        {
            // a what-if run digs in a clone that shares the live store's chunks: the live chunks must not change (no rebuild from the grid, same meshes)
            var live = RoughStore();
            live.Carve(480.3, 470.1, 1.2, 0.25, 0.25, 5.0, 60.0, 48.0, 10.0, 1.0, out _);
            Assert.True(live.DigLog[^1].Clean, live.DigLog[^1].ToString());
            var before = new Dictionary<(int, int), DMesh3>();
            for (int cy = 27; cy <= 36; ++cy)
                for (int cx = 27; cx <= 36; ++cx) before[(cx, cy)] = live.ExactWorld.ChunkMesh(cx, cy);
            long resynced = live.ExactWorld.ResyncedChunks;
            var copy = live.Clone();
            copy.Carve(482.7, 468.9, 1.5, 0.2, 0.3, 5.0, 60.0, 47.5, 10.0, 1.0, out _);
            copy.Carve(476.2, 474.4, 0.9, 0.3, 0.2, 5.0, 55.0, 48.5, 10.0, 0.8, out _);
            Assert.All(copy.DigLog, r => Assert.True(r.Clean && r.ChunksChanged > 0, r.ToString()));
            foreach (var kv in before) Assert.Same(kv.Value, live.ExactWorld.ChunkMesh(kv.Key.Item1, kv.Key.Item2));
            Assert.Equal(resynced, live.ExactWorld.ResyncedChunks);
        }

        [Fact]
        public void NeighbourWithAChangedGrid_IsRebuiltBeforeTheCut()
        {
            // a cut across the seam x = 512.5 gives chunks (31,31) and (32,31) exact detail there; then the grid changes under (32,31) (a grid edit) and a
            // second cut changes (31,31) only. The seam steps read the neighbour: rebuilt from the grid only then, it would also rebuild (31,31) after that
            // chunk's result was computed from its old mesh, and the seams would disagree (a fall-back). Existing neighbours are brought up to date first.
            var store = RoughStore();
            store.Carve(500, 504, 0.0, 0.2, 0.2, 5.0, 20.0, 47.0, 10.0, 0.0, out _);
            var a = store.DigLog[^1];
            Assert.True(a.Clean && a.ChunksChanged >= 2, a.ToString());
            store.ApplyCutHeight(526, 508, store.CellHeight(526, 508) - 0.5, store.ZMax - store.ZMin, new HashSet<int>(), out _, book: false);
            long resynced = store.ExactWorld.ResyncedChunks;
            store.Carve(504, 504, Math.PI / 2, 0.3, 0.3, 2.0, 5.0, 47.0, 10.0, 0.0, out _);
            var b = store.DigLog[^1];
            _out.WriteLine(b.ToString());
            Assert.True(b.Clean && b.ChunksChanged >= 1, b.ToString() + " " + b.Reason);
            Assert.Equal(0, b.SeamMismatches);
            Assert.True(store.ExactWorld.ResyncedChunks > resynced);
            Assert.Equal(0, store.ExactWorld.WorldOverhangColumns());
        }

        [Fact]
        public void CutWithABrokenChunkResult_FallsBackToTheGrid_AndCommitsNoChunk()
        {
            // a chunk result that is not clean (here: one triangle taken out after the Boolean, through the test hook) makes the whole cut fall back to the
            // height grid: no chunk is committed, the grid is lowered, the fall-back is counted and named
            var store = RoughStore();
            var before = new Dictionary<(int, int), DMesh3>();
            for (int cy = 29; cy <= 33; ++cy)
                for (int cx = 30; cx <= 33; ++cx) before[(cx, cy)] = store.EnsureExactWorld().ChunkMesh(cx, cy);
            bool broke = false;
            store.EnsureExactWorld().TestHook = (stage, cx, cy, m) => { if (stage == "result" && !broke) { m.RemoveTriangle(m.TriangleIndices().First()); broke = true; } };
            double h0 = store.CellHeight(510, 504);
            store.Carve(500, 504, 0.0, 0.2, 0.2, 5.0, 20.0, 47.0, 10.0, 0.0, out double removed);
            var r = store.DigLog[^1];
            _out.WriteLine(r.ToString() + " " + r.Reason);
            Assert.True(broke);
            Assert.True(r.FellBack, r.ToString());
            Assert.Equal(DigMode.HeightGrid, r.UsedMode);
            Assert.Equal(1, store.FallbackCuts);
            Assert.StartsWith("chunk (", store.LastFallbackReason);
            Assert.True(removed > 100 && store.CellHeight(510, 504) < h0 - 1.0, $"{removed} m3, {h0} -> {store.CellHeight(510, 504)}");
            store.ExactWorld.TestHook = null;
            foreach (var kv in before) {
                // nothing of the Boolean was committed: an untouched chunk is the same object, a chunk under the grid cut is rebuilt from the grid
                DMesh3 now = store.ExactWorld.ChunkMesh(kv.Key.Item1, kv.Key.Item2);
                Assert.True(ReferenceEquals(now, kv.Value) || now.TriangleCount == 4 * ExactDigWorld.ChunkCells * ExactDigWorld.ChunkCells + 8 * ExactDigWorld.ChunkCells, $"chunk {kv.Key}");
            }
        }

        [Fact]
        public void ChunkResultsThatDisagreeOnASeam_AreNotCommitted()
        {
            // the seam check is the last guard: one seam vertex of one chunk's result moved 1 mm off the seam plane (test hook) leaves the seams different;
            // the cut is counted as a seam mismatch and falls back
            var store = RoughStore();
            bool moved = false;
            store.EnsureExactWorld().TestHook = (stage, cx, cy, m) => {
                if (stage != "result" || moved || cx != 31) return;
                foreach (int v in m.VertexIndices()) {
                    Vector3d q = m.GetVertex(v);
                    if (q.x == 512.5 && q.y > 497 && q.y < 511 && q.z > 47.5) { m.SetVertex(v, new Vector3d(512.499, q.y, q.z)); moved = true; return; }
                }
            };
            store.Carve(500, 504, 0.0, 0.2, 0.2, 5.0, 20.0, 47.0, 10.0, 0.0, out _);
            var r = store.DigLog[^1];
            _out.WriteLine(r.ToString() + " " + r.Reason);
            Assert.True(moved);
            Assert.True(r.FellBack, r.ToString());
            Assert.True(r.SeamMismatches > 0);
            Assert.Contains("seam mismatch", r.Reason);
        }

        [Fact]
        public void VerticalCutterFacesThroughASeam_LeaveOneValuePerLine()
        {
            // a vertical cutter face crossing the seam x = 512.5 meets it in one exact vertical line; its points (where terrain edges and other cuts cross it)
            // round to y values a few ulps apart, which zigzags the line and can fold the sliver next to it (Hambach, cut 8677 of the 480 h replay). Seam
            // vertices closer than SeamLineSnap in y are put on one line, the same on both sides
            var store = RoughStore();
            foreach (var (px, py, a, h, fl) in new[] { (490.3, 470.7, 0.62, 0.21, 48.2), (491.1, 469.9, 0.98, 0.17, 47.6), (489.7, 471.3, 0.41, 0.19, 47.9), (490.9, 470.2, 0.8, 0.25, 47.3) }) {
                store.Carve(px, py, a, h, h, 4.0, 40.0, fl, 10.0, 0.0, out _);
                Assert.True(store.DigLog[^1].Clean, store.DigLog[^1].ToString());
            }
            int lines = 0;
            for (int cy = 29; cy <= 33; ++cy) {
                var (verts, _) = ExactDigWorld.SeamFace(store.ExactWorld.ChunkMesh(31, cy), true, 512.5);
                var us = new SortedSet<double>(); foreach (var (u, z) in verts) us.Add(u);
                double prev = double.NaN;
                foreach (double u in us) {
                    Assert.False(u - prev < ExactDigWorld.SeamLineSnap, $"chunk (31,{cy}): seam vertices at y {prev:R} and {u:R}");
                    prev = u;
                }
                lines += us.Count;
                Assert.True(ExactDigWorld.SeamsAgree(store.ExactWorld.ChunkMesh(31, cy), store.ExactWorld.ChunkMesh(32, cy), true, 512.5, out string d), d);
            }
            Assert.True(lines > 0);
            Assert.Equal(0, store.ExactWorld.WorldOverhangColumns());
        }

        [Theory]
        [InlineData(0.0, true)]
        [InlineData(1e-10, true)]
        [InlineData(-4e-7, true)]
        [InlineData(2e-6, false)]
        public void SeamVertexTheOtherSideLacks_SplitsTheEdgeItLiesOn(double off, bool split)
        {
            // a seam vertex one chunk has and the other lacks lies on a seam edge of the other; the side that made it may have rounded it a hair off that
            // edge (Hambach, cut 23455 of the 480 h replay). The nearest seam edge within the twin distance is split there, and the new vertex takes the
            // point's position, so both seams have the same vertices. Farther off it is not this edge's point: nothing is split (the seam check decides)
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0.5, 0, 0)), b = m.AppendVertex(new Vector3d(0.5, 3, -2.2)), c = m.AppendVertex(new Vector3d(0.5, 0, -5));
            int d = m.AppendVertex(new Vector3d(-1, 1, -1));
            m.AppendTriangle(a, b, c); m.AppendTriangle(a, d, b);
            double u = 1.3, z = -2.2 * u / 3 + off;
            int n = ExactDigWorld.SplitSeamEdgesAt(m, true, 0.5, new List<(double, double)> { (u, z) });
            Assert.Equal(split ? 1 : 0, n);
            var (verts, _) = ExactDigWorld.SeamFace(m, true, 0.5);
            Assert.Equal(split, verts.Contains((u, z)));
            Assert.Equal(split ? 4 : 2, m.TriangleCount);
        }

        [Fact]
        public void SeamPointNextToAChunkCorner_IsSnappedOntoTheCornerVertex()
        {
            // the cutter passes 1.8e-10 m from a chunk corner: one chunk's result has a seam vertex that close to its corner vertex, the other chunk has
            // nothing there (Hambach, cut 29810 of the 480 h replay). The edge split cannot place it (too close to the edge's end), so the point is
            // snapped onto the corner vertex, which never moves (it is on the other seam plane too); the test hook puts such a point into one result
            var store = RoughStore();
            bool put = false;
            store.EnsureExactWorld().TestHook = (stage, cx, cy, m) => {
                if (stage != "result" || put || cx != 31 || cy != 31) return;
                foreach (int c in m.VertexIndices()) {
                    Vector3d q = m.GetVertex(c);
                    if (q.x != 512.5 || q.y != 512.5) continue;
                    foreach (int e in m.VtxEdgesItr(c)) {
                        int o = m.edge_other_v(e, c);
                        Vector3d p = m.GetVertex(o);
                        if (p.y != 512.5 || p.x >= 512.5) continue;
                        double t = 1.8e-10 / (512.5 - p.x);
                        if (m.SplitEdge(c, o, out DMesh3.EdgeSplitInfo info) != MeshResult.Ok) continue;
                        m.SetVertex(info.vNew, new Vector3d(512.5 + (p.x - 512.5) * t, 512.5, q.z + (p.z - q.z) * t));
                        put = true;
                        return;
                    }
                }
            };
            store.Carve(508, 508, 0.8, 0.3, 0.3, 3.0, 12.0, 47.0, 10.0, 0.0, out _);
            var r = store.DigLog[^1];
            _out.WriteLine(r.ToString() + " " + r.Reason + $" snaps {r.SeamSnaps}");
            Assert.True(put);
            Assert.True(r.Clean, r.ToString() + " " + r.Reason);
            Assert.True(r.SeamSnaps > 0);
            foreach (var (a, b, xAxis, v) in new[] { ((31, 31), (31, 32), false, 512.5), ((31, 31), (32, 31), true, 512.5), ((32, 31), (32, 32), false, 512.5), ((31, 32), (32, 32), true, 512.5) })
                Assert.True(ExactDigWorld.SeamsAgree(store.ExactWorld.ChunkMesh(a.Item1, a.Item2), store.ExactWorld.ChunkMesh(b.Item1, b.Item2), xAxis, v, out string d), d);
        }

        [Theory]
        [InlineData("flat", true)]          // a flat shell touching the solid at a vertex: removed
        [InlineData("apart", false)]        // the same shell 1 mm away from the solid: kept (the defect check decides)
        [InlineData("void", false)]         // a void of 1e-9 m3 touching the solid: kept (it holds volume)
        [InlineData("chip", false)]         // a chip of 1e-9 m3 touching the solid: kept
        [InlineData("seam", false)]         // a flat shell with a face on the seam plane: kept (it continues in the neighbour)
        [InlineData("open", false)]         // a flat open sheet (3 of the 4 faces): kept
        [InlineData("large", false)]        // a flat shell 2 m across: kept
        public void FlatShellTouchingTheSolid_IsRemovedAfterTheBoolean(string kind, bool removed)
        {
            // the Boolean result of a cut grazing the ground had a separate 6-triangle sliver of 2.7e-20 m3 next to a seam, touching the solid at two
            // vertices (Hambach, cut 24611 of the 480 h replay); at world coordinates its volume was -6e-9 m3 of cancellation noise, so the defect check
            // called it inside out. Placed at Hambach coordinates here, so a volume summed about the world origin decides wrongly
            var box = new TrivialBox3Generator { Box = new Box3d(new Vector3d(776.5, 4040.5, 100), new Vector3d(8, 8, 100)) }.Generate().MakeDMesh();
            var m = new DMesh3(box, false, MeshComponents.None);   // (the solid itself: one component, corners at x 768.5 / 784.5, y 4032.5 / 4048.5, z 0 / 200)
            double leg = kind == "large" ? 1.5 : 0.01;
            double h = kind == "void" || kind == "chip" ? 6e-9 / (leg * leg) : 6e-17 / (leg * leg);   // tetrahedron volume leg * leg * h / 6
            bool seam = kind == "seam";
            var o = seam ? new Vector3d(768.5, 4048.5, 200) : new Vector3d(784.5, 4048.5, 200);   // a corner of the box: the shell touches the solid there
            if (kind == "apart") o += new Vector3d(-1e-3, -1e-3, -1e-3);
            double sx = seam ? 1 : -1;   // legs into the box
            var p = new[] { o, o + new Vector3d(0, -leg, 0), o + new Vector3d(0, 0, -leg), o + new Vector3d(sx * h, 0, 0) };
            int[] v = p.Select(q => m.AppendVertex(q)).ToArray();
            bool flip = (kind == "void") ^ (sx < 0);
            void Tri(int a, int b, int c) { if (!flip) m.AppendTriangle(v[a], v[b], v[c]); else m.AppendTriangle(v[a], v[c], v[b]); }
            Tri(0, 2, 1); Tri(0, 1, 3); Tri(0, 3, 2);
            if (kind != "open") Tri(1, 2, 3);
            int boxTris = box.TriangleCount, added = m.TriangleCount - boxTris;
            int n = ExactDigWorld.DropEmptyShells(m, q => q.x == 768.5);
            Assert.Equal(removed ? 1 : 0, n);
            Assert.Equal(boxTris + (removed ? 0 : added), m.TriangleCount);
        }

        [Fact]
        public void FlatShellInACutResult_IsRemoved_AndTheCutIsClean()
        {
            // end to end: the test hook adds a flat shell touching a top-surface vertex to one chunk's Boolean result; the cut removes it, counts it and
            // commits one solid
            var store = RoughStore();
            int chunkX = -1, chunkY = -1;
            store.EnsureExactWorld().TestHook = (stage, cx, cy, m) => {
                if (stage != "result" || chunkX >= 0) return;
                foreach (int vid in m.VertexIndices()) {
                    Vector3d q = m.GetVertex(vid);
                    if (q.z < 49 || Math.Abs(q.x - (cx * 16 + 8.5)) > 6 || Math.Abs(q.y - (cy * 16 + 8.5)) > 6) continue;   // a top vertex well inside the chunk
                    var p = new[] { q, q + new Vector3d(0.01, 0, 0), q + new Vector3d(0, 0.01, 0), q + new Vector3d(0, 0, 6e-13) };
                    int[] v = p.Select(r => m.AppendVertex(r)).ToArray();
                    m.AppendTriangle(v[0], v[2], v[1]); m.AppendTriangle(v[0], v[1], v[3]); m.AppendTriangle(v[0], v[3], v[2]); m.AppendTriangle(v[1], v[2], v[3]);
                    chunkX = cx; chunkY = cy;
                    return;
                }
            };
            store.Carve(500, 504, 0.0, 0.2, 0.2, 5.0, 20.0, 47.0, 10.0, 0.0, out _);
            var r = store.DigLog[^1];
            _out.WriteLine(r.ToString() + " " + r.Reason + $" shells {r.EmptyShells}");
            Assert.True(chunkX >= 0);
            Assert.True(r.Clean, r.ToString() + " " + r.Reason);
            Assert.Equal(1, r.EmptyShells);
            var comps = new MeshConnectedComponents(store.ExactWorld.ChunkMesh(chunkX, chunkY));
            comps.FindConnectedT();
            Assert.Equal(1, comps.Count);
        }

        [Fact]
        public void SeamLinePointAFewUlpsOff_IsPutBackOnTheLine()
        {
            // a point of a vertical seam line rounded 2 ulps off the line in one chunk (Hambach, cut 8677 of the 480 h replay: 3 ulps); the twin snap moves
            // its partner in the neighbour to it, so without the line snap the line zigzags on both sides. The test hook moves such a point
            var store = RoughStore();
            var cuts = new[] { (490.3, 470.7, 0.62, 0.21, 48.2), (491.1, 469.9, 0.98, 0.17, 47.6), (489.7, 471.3, 0.41, 0.19, 47.9), (490.9, 470.2, 0.8, 0.25, 47.3) };
            bool moved = false, armed = false;
            store.EnsureExactWorld().TestHook = (stage, cx, cy, m) => {
                if (!armed || stage != "result" || moved || cx != 31) return;
                var byU = new Dictionary<double, List<int>>();
                foreach (int vid in m.VertexIndices()) {
                    Vector3d q = m.GetVertex(vid);
                    if (q.x != 512.5 || q.y == cy * 16 + 0.5 || q.y == cy * 16 + 16.5) continue;   // seam x = 512.5, not on a corner line
                    if (!byU.TryGetValue(q.y, out var l)) byU[q.y] = l = new List<int>();
                    l.Add(vid);
                }
                foreach (var kv in byU) {
                    if (kv.Value.Count < 2 || kv.Key == Math.Floor(kv.Key) + 0.5) continue;   // a line of a cut face (not a sample column)
                    Vector3d q = m.GetVertex(kv.Value[0]);
                    m.SetVertex(kv.Value[0], new Vector3d(q.x, Math.BitDecrement(Math.BitDecrement(q.y)), q.z));
                    moved = true;
                    return;
                }
            };
            for (int k = 0; k < cuts.Length; ++k) {
                var (px, py, a, h, fl) = cuts[k];
                armed = k == cuts.Length - 1;
                store.Carve(px, py, a, h, h, 4.0, 40.0, fl, 10.0, 0.0, out _);
                Assert.True(store.DigLog[^1].Clean, store.DigLog[^1].ToString() + " " + store.DigLog[^1].Reason);
            }
            Assert.True(moved);
            for (int cy = 29; cy <= 33; ++cy) {
                var (verts, _) = ExactDigWorld.SeamFace(store.ExactWorld.ChunkMesh(31, cy), true, 512.5);
                var us = new SortedSet<double>(); foreach (var (u, z) in verts) us.Add(u);
                double prev = double.NaN;
                foreach (double u in us) { Assert.False(u - prev < ExactDigWorld.SeamLineSnap, $"chunk (31,{cy}): seam vertices at y {prev:R} and {u:R}"); prev = u; }
                Assert.True(ExactDigWorld.SeamsAgree(store.ExactWorld.ChunkMesh(31, cy), store.ExactWorld.ChunkMesh(32, cy), true, 512.5, out string d), d);
            }
        }

        [Fact]
        public void VertexJustOffASeam_IsPutOnTheSeamVertex()
        {
            // a vertex 2e-7 m off the seam next to a seam vertex (Hambach) goes onto it; one 2e-6 m away and the seam vertices stay where they are
            var m = new DMesh3();
            int s0 = m.AppendVertex(new Vector3d(0.5, 0, 0)), s1 = m.AppendVertex(new Vector3d(0.5, 1, 0));
            int n = m.AppendVertex(new Vector3d(0.5 - 2e-7, 1e-7, 0)), f = m.AppendVertex(new Vector3d(0.5 - 2e-6, 1, 0)), o = m.AppendVertex(new Vector3d(-1, 0.5, 0));
            m.AppendTriangle(s0, s1, n); m.AppendTriangle(n, s1, f); m.AppendTriangle(n, f, o);
            Assert.Equal(1, ExactDigWorld.SnapNearSeam(m, q => q.x == 0.5));
            // ... and is merged into it, so no two seam vertices share a position (two coincident edges there were a crossing the repair could not touch;
            // Hambach, cut 8677 of the 480 h replay): the zero-area triangle goes, the others keep their shape
            Assert.False(m.IsVertex(n));
            Assert.Equal(new Vector3d(0.5, 0, 0), m.GetVertex(s0));
            Assert.Equal(2, m.TriangleCount);
            Assert.NotEqual(DMesh3.InvalidID, m.FindTriangle(s0, s1, f));
            Assert.Equal(new Vector3d(0.5 - 2e-6, 1, 0), m.GetVertex(f));
            Assert.Equal(new Vector3d(0.5, 1, 0), m.GetVertex(s1));
        }

        // a box whose wall at x = 0.5 has a fold in its top edge: the vertex there is split in two at one position, and the slit is closed by two triangles on the same three
        // positions, one in each direction, with a third corner r on the wall that nothing else uses (the crossing at hour 68 of the 78 h record, #2904)
        static DMesh3 BoxWithAFoldInTheSeamWall(double rz, out Vector3d r)
        {
            var m = new DMesh3();
            int V(double x, double y, double z) => m.AppendVertex(new Vector3d(x, y, z));
            int a = V(0.5, 0, 0), w = V(0.5, 7.9999, 0), v1 = V(0.5, 8, 0), v2 = V(0.5, 8, 0), y = V(0.5, 8.0001, 0), b = V(0.5, 16, 0), a0 = V(0.5, 0, -10), b0 = V(0.5, 16, -10);
            int c = V(-15.5, 0, 0), d = V(-15.5, 16, 0), c0 = V(-15.5, 0, -10), d0 = V(-15.5, 16, -10), rv = V(0.5, 8.00004, rz);
            r = m.GetVertex(rv);
            foreach (int[] t in new[] {
                new[]{a0,b0,b}, new[]{a0,b,y}, new[]{a0,y,v1}, new[]{a0,v1,w}, new[]{a0,w,a},     // the wall
                new[]{c,a,w}, new[]{c,w,v2}, new[]{c,v2,y}, new[]{c,y,b}, new[]{c,b,d},           // the top
                new[]{v1,v2,w}, new[]{v1,rv,v2}, new[]{v1,y,rv}, new[]{v2,rv,y},                  // the fold
                new[]{c0,a0,a}, new[]{c0,a,c}, new[]{d0,d,b}, new[]{d0,b,b0}, new[]{c0,c,d}, new[]{c0,d,d0}, new[]{a0,c0,d0}, new[]{a0,d0,b0} })
                Assert.True(m.AppendTriangle(t[0], t[1], t[2]) >= 0);
            Assert.True(m.IsClosed());
            return m;
        }

        // the repair removes the fold and with it the vertex r, which the neighbour chunk still has: it is put back on the wall's edge, so the chunk is clean and its wall has the same vertices
        [Theory]
        [InlineData(-5e-8)]
        [InlineData(5e-8)]
        public void AFoldInTheSeamWall_IsRepaired_AndTheWallKeepsItsVertices(double rz)
        {
            DMesh3 m = BoxWithAFoldInTheSeamWall(rz, out Vector3d r);
            var (verts, area2) = ExactDigWorld.SeamFace(m, true, 0.5);
            Assert.Contains((r.y, r.z), verts);
            Assert.True(MeshRepairMetrics.SelfIntersectionPairs(m).Count > 0);
            string why = ExactDigWorld.RepairAndCheck(m, q => q.x == 0.5, new[] { (true, 0.5) }, -10, out _, out _, out long crossings, out _);
            Assert.Equal("", why);
            Assert.True(crossings > 0);
            var (after, area2After) = ExactDigWorld.SeamFace(m, true, 0.5);
            Assert.Equal(verts, after);
            Assert.Equal(area2, area2After, 9);
            Assert.True(m.IsClosed());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Single(m.VertexIndices(), v => m.GetVertex(v) == r);
        }

        // the vertex that is put back lifts the edge by 5e-7 m into the tip of a second solid 2e-7 m above it: the result is judged after that step, not before. A tip beside the seam is
        // moved out of the way; one on the seam plane is fixed, so the crossing stays and the chunk is reported
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AVertexPutBack_IsJudgedAgain(bool tipOnSeam)
        {
            DMesh3 m = BoxWithAFoldInTheSeamWall(5e-7, out Vector3d r);
            int V(double x, double y, double z) => m.AppendVertex(new Vector3d(x, y, z));
            int tip = tipOnSeam ? V(0.5, r.y + 2e-6, 2e-7) : V(0.5 - 5e-6, r.y, 2e-7), p = V(-2, 7, 3), q = V(-1, 9, 3), o = V(-3, 9, 3);
            foreach (int[] t in new[] { new[]{p,q,o}, new[]{tip,q,p}, new[]{tip,o,q}, new[]{tip,p,o} }) Assert.True(m.AppendTriangle(t[0], t[1], t[2]) >= 0);
            Assert.True(m.IsClosed());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            var before = ExactDigWorld.SeamFace(m, true, 0.5);
            string why = ExactDigWorld.RepairAndCheck(m, x => x.x == 0.5, new[] { (true, 0.5) }, -10, out _, out _, out _, out _);
            Assert.Equal(before.verts, ExactDigWorld.SeamFace(m, true, 0.5).verts);
            if (tipOnSeam) { Assert.Contains("crossing pairs after the rounding", why); return; }
            Assert.Equal("", why);
            Assert.Empty(MeshRepairMetrics.SelfIntersectionPairs(m));
        }

        // a vertex farther from the wall's edge than the seam snap is not put back: the fold stays and the cut falls back as before
        [Fact]
        public void RestoreSeamVertices_LeavesAVertexFartherThanTheSnapOut()
        {
            DMesh3 m = BoxWithAFoldInTheSeamWall(-5e-8, out Vector3d r);
            var planes = new[] { (true, 0.5) };
            var have = ExactDigWorld.SeamFace(m, true, 0.5);
            Assert.Equal(0, ExactDigWorld.RestoreSeamVertices(m, planes, new[] { have }));      // (nothing lost)
            var far = new List<(double, double)>(have.verts) { (12.0, 2e-6) };
            Assert.Equal(0, ExactDigWorld.RestoreSeamVertices(m, planes, new[] { (far, have.area2) }));
            var near = new List<(double, double)>(have.verts) { (12.0, 5e-7) };
            Assert.Equal(1, ExactDigWorld.RestoreSeamVertices(m, planes, new[] { (near, have.area2) }));
            Assert.Contains((12.0, 5e-7), ExactDigWorld.SeamFace(m, true, 0.5).verts);
        }

        [Fact]
        public void GridEditNextToACutSeam_ResyncsTheNeighbour_AndTheNextCutIsClean()
        {
            // a non-Boolean edit (here a height-grid cut) inside one chunk rebuilds it from the grid; its cut neighbour keeps an exact seam that no longer
            // matches, so the neighbour must be rebuilt too, or the next exact cut across that seam would find (and reject) a mismatch
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1, digMode: DigMode.ExactBoolean);
            int c = ExactDigWorld.ChunkCells;
            double seam = 32 * c + 0.5;
            double row = 18 * c + 12.3;                                                             // a narrow cut along this row crosses the seam x = 32 c + 0.5
            store.Carve(seam - 30, row, 0.0, 0.05, 0.05, 0.0, 45.0, 40.0, 20.0, 1.0, out _);
            Assert.True(store.DigLog[^1].Clean, store.DigLog[^1].Reason);
            store.DigMode = DigMode.HeightGrid;
            store.Carve(seam + 0.5 * c, 18 * c + 4.0, 0.0, Math.PI, Math.PI, 0.0, 2.5, 45.0, 10.0, 0.0, out double gridRemoved);   // a pit inside the right chunk only
            Assert.True(gridRemoved > 0);
            store.DigMode = DigMode.ExactBoolean;
            store.Carve(seam - 30, row + 0.4, 0.0, 0.05, 0.05, 0.0, 45.0, 38.0, 20.0, 1.0, out _);   // across the same seam again
            var r = store.DigLog[^1];
            _out.WriteLine(r.ToString());
            Assert.True(r.Clean, r.Reason);
            Assert.True(r.ChunksResynced >= 2, "resynced " + r.ChunksResynced);
        }

        [Fact]
        public void CutterFloorJustBelowTheGroundOfOneChunk_CutsBothSidesOfTheSeam()
        {
            // the chunk right of the seam has ground 1 cm above the cutter floor, the left one 1 m: both must be cut, or the left seam face loses a band
            // the right one keeps (a chunk may be skipped only where no material can be above the floor, the grid's rounding included)
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 51, tiles: 1, digMode: DigMode.ExactBoolean);
            double span = store.ZMax - store.ZMin;
            var touched = new HashSet<int>();
            for (int y = 400; y < 640; ++y)
                for (int x = 512; x < 640; ++x)
                    store.ApplyCutHeight(x, y, 50.0, span, touched, out _, book: false);
            double ground = store.SampleHeight(530.5, 520.5);
            store.Carve(500.3, 520.7, 0.0, 0.2, 0.2, 0.0, 40.0, ground - 0.01, 5.0, 0.0, out _);
            var r = store.DigLog[^1];
            _out.WriteLine(r.ToString());
            Assert.True(r.Clean, r.Reason);
            Assert.True(r.ExactRemovedM3 > 0);
        }

        [Fact]
        public void ReachBelowTerrain_IsRefused_AndNothingChanges()
        {
            // owner rule 2026-12-15: a digital simulation never applies a physically impossible state. A reach band 10..30 under ground at 50 would leave a
            // 20 m slab floating over a cave: the cut is refused whole, with no grid fall-back.
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1, digMode: DigMode.ExactBoolean);
            double h0 = store.CellHeight(500, 500);
            var cls0 = (double[])store.RemovedByClass.Clone();
            var tiles = store.Carve(500, 500, 0.0, Math.PI, Math.PI, 0.0, 30.0, 10.0, 20.0, 0.0, out double removed);
            var rec = store.DigLog[^1];
            _out.WriteLine(rec.ToString());
            Assert.True(rec.Refused);
            Assert.False(rec.FellBack);
            Assert.Contains("overhanging", rec.Reason);
            Assert.True(rec.OverhangAreaM2 > 2000, $"{rec.OverhangAreaM2}");   // the whole disc of radius 30 is roof (~2827 m2)
            Assert.Equal(0.0, removed);
            Assert.Empty(tiles);
            Assert.Equal(1, store.RefusedCuts);
            Assert.Equal(0, store.FallbackCuts);
            Assert.Equal(0, store.GridCuts);
            Assert.Contains("REFUSED", store.DigSummary());
            Assert.Equal(h0, store.CellHeight(500, 500));
            Assert.Equal(cls0, store.RemovedByClass);
            Assert.Equal(0.0, store.ExcavatedM3);
            Assert.Equal(0, store.ExactWorld.WorldOverhangColumns());
            // the same cut with its top at the ground (band 40..50 and 40..60) is possible and is made, leaving no overhang
            foreach (double window in new[] { 10.0, 20.0 }) {
                store.Carve(500, 500, 0.0, Math.PI, Math.PI, 0.0, 30.0, 40.0, window, 0.0, out double ok);
                var r = store.DigLog[^1];
                _out.WriteLine(r.ToString());
                Assert.True(r.Clean, r.Reason);
                Assert.Equal(0, r.OverhangCells);
                Assert.True(r.OverhangAreaM2 <= ExactDigWorld.OverhangToleranceM2, $"{r.OverhangAreaM2}");
            }
            Assert.Equal(0, store.ExactWorld.WorldOverhangColumns());
            Assert.InRange(store.ExcavatedM3 / (Math.PI * 900 * 10.0), 0.99, 1.0);
        }

        [Fact]
        public void CutUnderAHillside_IsRefused_ButTheSameCutBelowTheReachTopIsMade()
        {
            // ground rising 0.5 m per metre in x (a 27 deg slope), 55 m at the centre, 58 m at the uphill rim of a 6 m disc; a band 50..55 would undercut the
            // uphill half
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 60, tiles: 1, digMode: DigMode.ExactBoolean);
            var touched = new HashSet<int>();
            for (int y = 450; y < 550; ++y)
                for (int x = 450; x < 550; ++x)
                    store.ApplyCutHeight(x, y, Math.Min(60.0, 50.0 + 0.5 * (x + 0.5 - 490.5)), store.ZMax - store.ZMin, touched, out _, book: false);
            double g = store.CellHeight(500, 500);
            // the planner's cheap pre-check sees the same: ground at grid samples above the top inside the cut, none when the top is above the ground
            Assert.True(ExactDigWorld.CertainlyOverhangs(store, 500, 500, 0.0, Math.PI, Math.PI, 0.0, 6.0, g - 5.0, 5.0, 0.0));
            Assert.False(ExactDigWorld.CertainlyOverhangs(store, 500, 500, 0.0, Math.PI, Math.PI, 0.0, 6.0, g - 5.0, 9.0, 0.0));
            store.Carve(500, 500, 0.0, Math.PI, Math.PI, 0.0, 6.0, g - 5.0, 5.0, 0.0, out double removed);
            var rec = store.DigLog[^1];
            _out.WriteLine(rec.ToString());
            Assert.True(rec.Refused, rec.ToString());
            Assert.True(rec.OverhangAreaM2 > 1.0, $"{rec.OverhangAreaM2}");
            Assert.Equal(0.0, removed);
            // with the top above the highest ground in the footprint (g + 3, plus a metre) the cut is made
            store.Carve(500, 500, 0.0, Math.PI, Math.PI, 0.0, 6.0, g - 5.0, 9.0, 0.0, out double removed2);
            var r2 = store.DigLog[^1];
            _out.WriteLine(r2.ToString());
            Assert.True(r2.Clean, r2.Reason);
            Assert.True(removed2 > 100);
            Assert.Equal(0, r2.OverhangCells);
            Assert.Equal(0, store.ExactWorld.WorldOverhangColumns());
        }

        [Fact]
        public void OverhangRefusal_CountsOnlyTheRoofTheCutAdds_NotDownwardFacesAlreadyInTheChunk()
        {
            // Hambach 24 h run with planned blocks: 8 cuts with no ground above their top were refused, each with the refused area equal to the downward area
            // already in the chunks (sub-millimetre folds earlier repairs had committed). A small cave (0.1 m square ceiling, 1e-2 m2) stands in for such a
            // fold: a cut through the chunk with its top above the ground must be made, and it must leave the cave as it was; a cut that does make a roof is
            // still refused (ReachBelowTerrain_IsRefused_AndNothingChanges).
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1, digMode: DigMode.ExactBoolean);
            int c = ExactDigWorld.ChunkCells;
            var w = store.EnsureExactWorld();
            DMesh3 m = w.ChunkMesh(31, 31);
            var cave = new TrivialBox3Generator { Box = new Box3d(new Vector3d(31.5 * c, 31.5 * c, 30.0), new Vector3d(0.05, 0.05, 0.05)) }.Generate().MakeDMesh();
            cave.ReverseOrientation();
            new MeshEditor(m).AppendMesh(cave);
            double pre = ExactDigWorld.OverhangArea(m, store.ZMin);
            Assert.InRange(pre, 0.01 - 1e-9, 0.01 + 1e-9);
            store.Carve(31.5 * c - 4.0, 31.5 * c, 0.0, Math.PI, Math.PI, 0.0, 8.0, 45.0, 10.0, 0.0, out double removed);
            var r = store.DigLog[^1];
            _out.WriteLine(r.ToString());
            Assert.True(r.Clean, r.Reason);
            Assert.True(r.OverhangAreaM2 <= ExactDigWorld.OverhangToleranceM2, $"{r.OverhangAreaM2}");
            Assert.InRange(removed / (Math.PI * 64 * 5.0), 0.98, 1.0);
            Assert.InRange(ExactDigWorld.OverhangArea(w.ChunkMesh(31, 31), store.ZMin), 0.01 - 1e-6, 0.01 + 1e-6);   // the cave is kept, unchanged
            // ... and it stays visible: logged on the cut as old fold area, and in the world count (the cave's ceiling: 2 triangles, one chunk)
            Assert.InRange(r.OldFoldAreaM2, 0.01 - 1e-6, 0.01 + 1e-6);
            var folds = w.WorldFolds();
            Assert.Equal(1, folds.chunks);
            Assert.InRange(folds.totalM2, 0.01 - 1e-6, 0.01 + 1e-6);
            Assert.InRange(folds.maxTriangleM2, 0.005 - 1e-6, 0.005 + 1e-6);
            // the roof measure itself: a result identical to its input adds nothing, a copy with its triangles renumbered and rotated adds nothing either
            Assert.Equal(0.0, ExactDigWorld.NewOverhangArea(m, m, store.ZMin));
            var shuffled = new DMesh3();
            var map = new Dictionary<int, int>();
            foreach (int v in m.VertexIndices().Reverse()) map[v] = shuffled.AppendVertex(m.GetVertex(v));
            foreach (int t in m.TriangleIndices()) { var tri = m.GetTriangle(t); shuffled.AppendTriangle(map[tri.b], map[tri.c], map[tri.a]); }
            Assert.Equal(0.0, ExactDigWorld.NewOverhangArea(shuffled, m, store.ZMin));
            Assert.InRange(ExactDigWorld.NewOverhangArea(m, new DMesh3(), store.ZMin), 0.01 - 1e-9, 0.01 + 1e-9);
        }

        [Fact]
        public void OverhangChecks_SeeACaveUnderGround()
        {
            // the state checks the invariant list reuses: a closed cave inside a chunk (a reversed box 10 m under ground) is a roof over empty space
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1, digMode: DigMode.ExactBoolean);
            store.Carve(500, 500, 0.0, Math.PI, Math.PI, 0.0, 10.0, 45.0, 10.0, 0.0, out _);
            var w = store.ExactWorld;
            Assert.Equal(0, w.WorldOverhangColumns());
            int c = ExactDigWorld.ChunkCells;
            DMesh3 m = w.ChunkMesh(2, 2);   // far from the cut, untouched
            Assert.True(ExactDigWorld.OverhangArea(m, store.ZMin) <= ExactDigWorld.OverhangToleranceM2);
            var box = new TrivialBox3Generator { Box = new Box3d(new Vector3d(2.5 * c, 2.5 * c, 30.0), new Vector3d(0.25 * c, 0.25 * c, 5.0)) }.Generate().MakeDMesh();
            box.ReverseOrientation();
            new MeshEditor(m).AppendMesh(box);
            Assert.InRange(ExactDigWorld.OverhangArea(m, store.ZMin), 0.25 * c * c - 1e-6, 0.25 * c * c + 1e-6);   // the cave's ceiling, (c/2)^2 m2
            Assert.True(w.WorldOverhangColumns() >= (c / 2 - 1) * (c / 2 - 1), $"{w.WorldOverhangColumns()}");
        }

        [Fact]
        public void HeightGridMode_StillWorks_AndLogs()
        {
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1, digMode: DigMode.ExactBoolean);
            store.DigMode = DigMode.HeightGrid;
            store.Carve(500, 500, 0.0, 1.0, 1.0, 0.0, 60.0, 30.0, 40.0, 1.0, out double removed);
            Assert.True(removed > 1000);
            Assert.Equal(DigMode.HeightGrid, store.DigLog[^1].UsedMode);
            Assert.False(store.DigLog[^1].FellBack);
        }

        static DgmTileStore BuildTwoBenchExactPit(double dx = 0.0, double dy = 0.0, bool overlapping = false)
        {
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 70.0, tiles: 2, digMode: DigMode.ExactBoolean);
            // West bench wall at x ~ 355+dx, y ~ 450..650+dy (height +22 m)
            store.DumpTerrace(355.0 + dx, 500.0 + dy, 92.0, 1_400_000.0, 1.2, out _);
            store.DumpTerrace(355.0 + dx, 600.0 + dy, 92.0, 1_400_000.0, 1.2, out _);
            if (!overlapping) {
                // Far-disjoint East bench wall at x ~ 1455+dx, y ~ 450..650+dy (separated by > 1 km)
                store.DumpTerrace(1455.0 + dx, 500.0 + dy, 92.0, 1_400_000.0, 1.2, out _);
                store.DumpTerrace(1455.0 + dx, 600.0 + dy, 92.0, 1_400_000.0, 1.2, out _);
            }
            return store;
        }

        static AutoMineCoordinator StartTwoExcavatorExactRig(
            DgmTileStore store, ConveyorNetwork net, bool parallelCuts, double dx = 0.0, double dy = 0.0, bool overlapping = false)
        {
            var spec = G3Demos.Demos.ExcavatorSpec.Bagger288;
            var opts = new MiningOptions {
                Method = MiningMethod.FullBlockParallel,
                Kind = CutKind.High,
                FaceRight = true,
                CutDepth = 6f,
                HighWindow = 28f,
                DeepWindow = 0f,
                SweepTotalDeg = 70f,
                BatterDeg = 42f,
                Terraces = 0,
                TopDown = true,
                BothDirections = true,
                Spec = spec
            };

            var line0 = new List<Vector2> { new Vector2((float)(295.0 + dx), (float)(470.0 + dy)), new Vector2((float)(295.0 + dx), (float)(620.0 + dy)) };
            var line1 = overlapping
                ? new List<Vector2> { new Vector2((float)(295.0 + dx), (float)(500.0 + dy)), new Vector2((float)(295.0 + dx), (float)(650.0 + dy)) }
                : new List<Vector2> { new Vector2((float)(1395.0 + dx), (float)(470.0 + dy)), new Vector2((float)(1395.0 + dx), (float)(620.0 + dy)) };

            var stations0 = MiningPlan.Build(line0, opts).SelectMany(p => p.Stations).ToList();
            var stations1 = MiningPlan.Build(line1, opts).SelectMany(p => p.Stations).ToList();

            var excInputs = new List<(string id, Vector2 pos, IReadOnlyList<Vector2> benchLine, bool faceRight)> {
                ("Bagger_1", stations0[0].Pivot, line0, true),
                ("Bagger_2", stations1[0].Pivot, line1, true)
            };
            var dumpLine = new List<Vector2> { new Vector2((float)(820.0 + dx), (float)(1350.0 + dy)), new Vector2((float)(1020.0 + dx), (float)(1350.0 + dy)) };
            var spInputs = new List<(string id, IReadOnlyList<Vector2> dumpLine)> { ("Absetzer_1", dumpLine) };
            net.BuildMultiTopology(store, excInputs, spInputs,
                new Vector2((float)(900.0 + dx), (float)(200.0 + dy)),
                new Vector2((float)(900.0 + dx), (float)(320.0 + dy)));

            var coord = new AutoMineCoordinator {
                ParallelExcavatorCuts = parallelCuts,
                Flow = new FlowModelOptions { Interlocks = true, UseAvailability = false, ExcavatorPerformanceFactor = 1.0 }
            };
            var optResult = new OptimizationResult { Summary = "Synthetic two-bench test rig" };
            optResult.SelectedBenches.Add(new BenchCandidatePlan { BenchLine = line0, Stations = stations0, Options = opts });
            optResult.SelectedBenches.Add(new BenchCandidatePlan { BenchLine = line1, Stations = stations1, Options = opts });
            coord.StartOptimized(store, net, optResult, spreaderCount: 1, dumpZone: null);
            return coord;
        }

        // Twelve 6 s steps bring both excavators to their first station, then five 1 s steps dig. The bench lines stand close enough to the walls that
        // these steps remove ground and load the belts, so the comparisons below are not between zeros; each rig asserts that (#1928).
        const int RigSteps = 17;

        static void StepRig(AutoMineCoordinator coord, DgmTileStore store, ConveyorNetwork net)
        {
            for (int step = 0; step < RigSteps; ++step)
                coord.Step(step < 12 ? 6f : 1f, 0f, store, net, out _);
        }

        static void AssertBitIdenticalExactRun(DgmTileStore serialStore, ConveyorNetwork serialNet, DgmTileStore parallelStore, ConveyorNetwork parallelNet)
        {
            Assert.Equal(MinePlan.TerrainRefOf(serialStore).Id, MinePlan.TerrainRefOf(parallelStore).Id);
            Assert.Equal(serialStore.DigLog.Count, parallelStore.DigLog.Count);
            Assert.True(serialStore.DigLog.Count >= 4, $"Expected multiple exact cuts, got {serialStore.DigLog.Count}.");
            Assert.True(serialStore.ExcavatedM3 > 50.0 && serialNet.TotalEnqueuedBankM3 > 50.0, $"Expected ground on the belts, got {serialStore.ExcavatedM3} m3.");
            Assert.Equal(serialStore.ExactCuts, parallelStore.ExactCuts);
            Assert.Equal(serialStore.RefusedCuts, parallelStore.RefusedCuts);
            Assert.Equal(serialStore.FallbackCuts, parallelStore.FallbackCuts);
            Assert.Equal(serialStore.UnreachableStrips, parallelStore.UnreachableStrips);
            Assert.Equal(BitConverter.DoubleToInt64Bits(serialStore.ExcavatedM3), BitConverter.DoubleToInt64Bits(parallelStore.ExcavatedM3));
            for (int c = 0; c < serialStore.RemovedByClass.Length; ++c)
                Assert.Equal(BitConverter.DoubleToInt64Bits(serialStore.RemovedByClass[c]), BitConverter.DoubleToInt64Bits(parallelStore.RemovedByClass[c]));

            for (int i = 0; i < serialStore.DigLog.Count; ++i) {
                var a = serialStore.DigLog[i];
                var b = parallelStore.DigLog[i];
                Assert.Equal(a.Seq, b.Seq);
                Assert.Equal(a.RequestedMode, b.RequestedMode);
                Assert.Equal(a.UsedMode, b.UsedMode);
                Assert.Equal(a.FellBack, b.FellBack);
                Assert.Equal(a.Refused, b.Refused);
                Assert.Equal(a.Reason, b.Reason);
                Assert.Equal(a.ChunksCut, b.ChunksCut);
                Assert.Equal(a.ChunksChanged, b.ChunksChanged);
                Assert.Equal(a.TrisBefore, b.TrisBefore);
                Assert.Equal(a.TrisAfter, b.TrisAfter);
                Assert.Equal(a.OverhangCells, b.OverhangCells);
                Assert.Equal(a.SeamMismatches, b.SeamMismatches);
                Assert.Equal(a.ChunksResynced, b.ChunksResynced);
                Assert.Equal(a.SeamSplits, b.SeamSplits);
                Assert.Equal(a.SeamSnaps, b.SeamSnaps);
                Assert.Equal(a.EmptyShells, b.EmptyShells);
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.ExactRemovedM3), BitConverter.DoubleToInt64Bits(b.ExactRemovedM3));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.BookedM3), BitConverter.DoubleToInt64Bits(b.BookedM3));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.AnalyticSweepM3), BitConverter.DoubleToInt64Bits(b.AnalyticSweepM3));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.GridRemovedM3), BitConverter.DoubleToInt64Bits(b.GridRemovedM3));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.OverhangAreaM2), BitConverter.DoubleToInt64Bits(b.OverhangAreaM2));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.Px), BitConverter.DoubleToInt64Bits(b.Px));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.Py), BitConverter.DoubleToInt64Bits(b.Py));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.Axis), BitConverter.DoubleToInt64Bits(b.Axis));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.ROut), BitConverter.DoubleToInt64Bits(b.ROut));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.FloorZ), BitConverter.DoubleToInt64Bits(b.FloorZ));
            }

            Assert.Equal(serialStore.ExactWorld.ChunkCount, parallelStore.ExactWorld.ChunkCount);
            Assert.Equal(serialStore.ExactWorld.TotalTriangles, parallelStore.ExactWorld.TotalTriangles);
            Assert.Equal(0, parallelStore.ExactWorld.WorldOverhangColumns());
            Assert.Equal(BitConverter.DoubleToInt64Bits(serialNet.TotalEnqueuedBankM3), BitConverter.DoubleToInt64Bits(parallelNet.TotalEnqueuedBankM3));
            Assert.Equal(BitConverter.DoubleToInt64Bits(serialNet.QueuedBankM3), BitConverter.DoubleToInt64Bits(parallelNet.QueuedBankM3));
        }

        [Fact]
        public void ParallelExcavatorCuts_DisjointChunkSets_AreBitIdenticalToSerial_AndExerciseParallelBatches()
        {
            var baseTerrain = BuildTwoBenchExactPit(overlapping: false);
            var storeSerial = baseTerrain.Clone();
            var storeParallel = baseTerrain.Clone();
            var netSerial = new ConveyorNetwork();
            var netParallel = new ConveyorNetwork();

            var coordSerial = StartTwoExcavatorExactRig(storeSerial, netSerial, parallelCuts: false, overlapping: false);
            var coordParallel = StartTwoExcavatorExactRig(storeParallel, netParallel, parallelCuts: true, overlapping: false);

            StepRig(coordSerial, storeSerial, netSerial);
            StepRig(coordParallel, storeParallel, netParallel);

            Assert.Equal(0, coordSerial.ParallelCutBatches);
            Assert.True(coordParallel.ParallelCutBatches > 0, "Expected disjoint excavators to run parallel cut batches.");
            Assert.True(coordParallel.ParallelPreparedExcavatorSteps >= 2 * coordParallel.ParallelCutBatches);
            Assert.Equal(0, coordParallel.SerialOverlapFallbacks);
            // the cuts prepared ahead are really used (not all recomputed serially), and the serial run never prepares any
            Assert.True(storeParallel.ExactWorld.SpeculativeCutsUsed > 0, "Expected cuts prepared in parallel to be used by the serial step.");
            Assert.Equal(0, storeSerial.ExactWorld.SpeculativeCutsUsed + storeSerial.ExactWorld.SpeculativeCutsDiscarded);
            AssertBitIdenticalExactRun(storeSerial, netSerial, storeParallel, netParallel);
        }

        // One exact cut prepared ahead (speculative context, as the parallel excavator step does) and offered to the world; between the preparation and the
        // cut, `edit` changes the store. The cut must equal the same cut on a clone that never had a prepared one, bit for bit, and use the prepared one
        // only when nothing it read changed.
        static void SpeculativeCutCase(Action<DgmTileStore> edit, bool expectUsed, bool buildChunksFirst = true)
        {
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1, digMode: DigMode.ExactBoolean);
            store.CaptureOriginal();
            store.Carve(200, 200, 0.0, 0.5, 0.5, 5.0, 30.0, 40.0, 30.0, 1.0, out _);   // makes the exact world and the reference level
            Assert.NotNull(store.ExactWorld);
            int c = ExactDigWorld.ChunkCells;
            if (buildChunksFirst)   // build the chunks around the cut, so it has existing neighbours outside its footprint (else the preparation builds its own from the cells)
                for (int cy = 480 / c - 3; cy <= 520 / c + 3; ++cy)
                    for (int cx = 500 / c - 3; cx <= 570 / c + 3; ++cx) store.ExactWorld.ChunkMesh(cx, cy);
            var reference = store.Clone();
            var spec = store.Clone();
            // reach 36 m + 10 m of batter (window 20 m above the floor at 34 m, slope 2, below the store's face limit, which Carve applies): the footprint ends at x = 546
            double[] a = { 500.0, 500.0, 0.0, 0.3, 0.3, 5.0, 36.0, 34.0, 20.0, 2.0 };
            var ctx = new ExactDigWorld.ParallelCutContext(spec, spec.ExactWorld);
            var prep = spec.ExactWorld.PrepareCut(ctx, a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7], a[8], a[9]);
            Assert.True(prep.Succeeded);
            spec.ExactWorld.OfferSpeculativeCut(prep);
            edit(reference); edit(spec);
            reference.Carve(a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7], a[8], a[9], out double removedRef);
            spec.Carve(a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7], a[8], a[9], out double removedSpec);
            spec.ExactWorld.ClearSpeculativeCuts();
            Assert.Equal(expectUsed ? 1 : 0, spec.ExactWorld.SpeculativeCutsUsed);
            Assert.Equal(expectUsed ? 0 : 1, spec.ExactWorld.SpeculativeCutsDiscarded);

            Assert.True(removedRef > 100.0);
            Assert.Equal(BitConverter.DoubleToInt64Bits(removedRef), BitConverter.DoubleToInt64Bits(removedSpec));
            DigCutRecord r = reference.DigLog[reference.DigLog.Count - 1], s = spec.DigLog[spec.DigLog.Count - 1];
            Assert.True(r.UsedMode == DigMode.ExactBoolean && r.Clean, r.ToString());
            Assert.Equal(r.Seq, s.Seq);
            Assert.Equal(r.UsedMode, s.UsedMode);
            Assert.Equal(r.Refused, s.Refused);
            Assert.Equal(r.ChunksCut, s.ChunksCut);
            Assert.Equal(r.ChunksChanged, s.ChunksChanged);
            Assert.Equal(r.ChunksResynced, s.ChunksResynced);
            Assert.Equal(r.TrisBefore, s.TrisBefore);
            Assert.Equal(r.TrisAfter, s.TrisAfter);
            Assert.Equal(BitConverter.DoubleToInt64Bits(r.BookedM3), BitConverter.DoubleToInt64Bits(s.BookedM3));
            Assert.Equal(BitConverter.DoubleToInt64Bits(r.ExactRemovedM3), BitConverter.DoubleToInt64Bits(s.ExactRemovedM3));
            Assert.Equal(BitConverter.DoubleToInt64Bits(r.GridRemovedM3), BitConverter.DoubleToInt64Bits(s.GridRemovedM3));
            Assert.Equal(BitConverter.DoubleToInt64Bits(reference.ExcavatedM3), BitConverter.DoubleToInt64Bits(spec.ExcavatedM3));
            for (int k = 0; k < reference.RemovedByClass.Length; ++k)
                Assert.Equal(BitConverter.DoubleToInt64Bits(reference.RemovedByClass[k]), BitConverter.DoubleToInt64Bits(spec.RemovedByClass[k]));
            Assert.Equal(MinePlan.TerrainRefOf(reference).Id, MinePlan.TerrainRefOf(spec).Id);
            Assert.Equal(reference.ExactWorld.ChunkCount, spec.ExactWorld.ChunkCount);
            Assert.Equal(reference.ExactWorld.TotalTriangles, spec.ExactWorld.TotalTriangles);
            Assert.Equal(reference.ExactWorld.ResyncedChunks, spec.ExactWorld.ResyncedChunks);
        }

        [Fact]
        public void SpeculativeCut_UnchangedReads_IsUsed_AndEqualsTheSerialCut()
            => SpeculativeCutCase(_ => { }, expectUsed: true);

        [Fact]
        public void SpeculativeCut_CellInItsFootprintChanged_IsNotUsed_AndTheCutEqualsTheSerialCut()
            // a grid cut through the footprint: cells the preparation read are lower now, and the serial cut resyncs their chunks first
            => SpeculativeCutCase(st => st.CarveSector(520, 500, 0.0, 0.2, 0.2, 0.0, 6.0, 44.0, 30.0, 100.0, out _), expectUsed: false);

        [Fact]
        public void SpeculativeCut_CellOfAChunkNotBuiltYetChanged_IsNotUsed_AndTheCutEqualsTheSerialCut()
            // no chunk there yet: the preparation built its chunks from the cells, the serial cut builds them from the edited cells (only the cell log sees it)
            => SpeculativeCutCase(st => st.CarveSector(520, 500, 0.0, 0.2, 0.2, 0.0, 6.0, 44.0, 30.0, 100.0, out _), expectUsed: false, buildChunksFirst: false);

        [Fact]
        public void SpeculativeCut_ChunkReplacedWithTheSameCells_IsNotUsed_AndTheCutEqualsTheSerialCut()
            // an exact cut 5 mm deep (less than half the grid quantum, so no cell changes and no chunk hash either) replaces chunk solids the preparation read:
            // only the chunk identity check sees it
            => SpeculativeCutCase(st => {
                double h = st.CellHeight(520, 500);
                st.Carve(520, 500, 0.0, 0.15, 0.15, 0.0, 9.0, h - 0.005, 10.0, 2.0, out double shaved);
                var last = st.DigLog[st.DigLog.Count - 1];
                Assert.True(last.UsedMode == DigMode.ExactBoolean && last.Clean && last.ChunksChanged > 0 && last.GridRemovedM3 == 0.0 && shaved > 0.0, last.ToString());
            }, expectUsed: false);

        [Fact]
        public void SpeculativeCut_StaleNeighbourOutsideItsFootprint_IsNotUsed_AndTheCutEqualsTheSerialCut()
            // a grid edit in an existing neighbour chunk (x 560..576) away from every cell the preparation read: the serial cut resyncs that neighbour
            // (ChunksResynced), the prepared cut did not, so it must not be used
            => SpeculativeCutCase(st => st.CarveSector(567.5, 500.5, 0.0, Math.PI, Math.PI, 0.0, 1.2, 44.0, 30.0, 100.0, out _), expectUsed: false);

        [Fact]
        public void ParallelExcavatorCuts_OverlappingChunkSets_FallBackToSerial_AndStayBitIdentical()
        {
            var baseTerrain = BuildTwoBenchExactPit(overlapping: true);
            var storeSerial = baseTerrain.Clone();
            var storeParallel = baseTerrain.Clone();
            var netSerial = new ConveyorNetwork();
            var netParallel = new ConveyorNetwork();

            var coordSerial = StartTwoExcavatorExactRig(storeSerial, netSerial, parallelCuts: false, overlapping: true);
            var coordParallel = StartTwoExcavatorExactRig(storeParallel, netParallel, parallelCuts: true, overlapping: true);

            StepRig(coordSerial, storeSerial, netSerial);
            StepRig(coordParallel, storeParallel, netParallel);

            Assert.True(coordParallel.SerialOverlapFallbacks > 0,
                "Overlapping excavator chunk envelopes must trigger serial overlap fallback.");
            Assert.Equal(0, coordParallel.ParallelCutBatches);
            AssertBitIdenticalExactRun(storeSerial, netSerial, storeParallel, netParallel);
        }

        [Fact]
        public void ParallelExcavatorCuts_RepeatedRuns_And_Reuse_AreDeterministic()
        {
            var baseTerrain = BuildTwoBenchExactPit(overlapping: false);
            var storeA = baseTerrain.Clone();
            var storeB = baseTerrain.Clone();
            var netA = new ConveyorNetwork();
            var netB = new ConveyorNetwork();

            var coord = StartTwoExcavatorExactRig(storeA, netA, parallelCuts: true, overlapping: false);
            StepRig(coord, storeA, netA);
            long batchesA = coord.ParallelCutBatches;
            Assert.True(batchesA > 0);

            // Reuse the same AutoMineCoordinator instance after Clear() on an identical terrain clone.
            coord.Clear();
            var spec = G3Demos.Demos.ExcavatorSpec.Bagger288;
            var opts = new MiningOptions {
                Method = MiningMethod.FullBlockParallel, Kind = CutKind.High, FaceRight = true,
                CutDepth = 6f, HighWindow = 28f, DeepWindow = 0f, SweepTotalDeg = 70f, BatterDeg = 42f,
                Terraces = 0, TopDown = true, BothDirections = true, Spec = spec
            };
            var line0 = new List<Vector2> { new Vector2(295f, 470f), new Vector2(295f, 620f) };
            var line1 = new List<Vector2> { new Vector2(1395f, 470f), new Vector2(1395f, 620f) };
            var optResult = new OptimizationResult { Summary = "Reuse check" };
            optResult.SelectedBenches.Add(new BenchCandidatePlan { BenchLine = line0, Stations = MiningPlan.Build(line0, opts).SelectMany(p => p.Stations).ToList(), Options = opts });
            optResult.SelectedBenches.Add(new BenchCandidatePlan { BenchLine = line1, Stations = MiningPlan.Build(line1, opts).SelectMany(p => p.Stations).ToList(), Options = opts });
            coord.StartOptimized(storeB, netB, optResult, spreaderCount: 1, dumpZone: null);
            Assert.Equal(0, coord.ParallelCutBatches);
            StepRig(coord, storeB, netB);

            Assert.Equal(batchesA, coord.ParallelCutBatches);
            AssertBitIdenticalExactRun(storeA, netA, storeB, netB);
        }

        [Fact]
        public void ParallelExcavatorCuts_ChunkAlignedTranslation_ProducesMatchingExcavationAndSerialBitIdentity()
        {
            // Shift both benches by an exact multiple of ChunkCells (64 m, 96 m) so the discrete chunk grid stays aligned.
            double shiftX = 4 * ExactDigWorld.ChunkCells;
            double shiftY = 6 * ExactDigWorld.ChunkCells;

            var storeOrig = BuildTwoBenchExactPit(dx: 0.0, dy: 0.0, overlapping: false);
            var storeShiftedSerial = BuildTwoBenchExactPit(dx: shiftX, dy: shiftY, overlapping: false);
            var storeShiftedParallel = storeShiftedSerial.Clone();

            var netOrig = new ConveyorNetwork();
            var netShiftedSerial = new ConveyorNetwork();
            var netShiftedParallel = new ConveyorNetwork();

            var coordOrig = StartTwoExcavatorExactRig(storeOrig, netOrig, parallelCuts: true, dx: 0.0, dy: 0.0, overlapping: false);
            var coordShiftedSerial = StartTwoExcavatorExactRig(storeShiftedSerial, netShiftedSerial, parallelCuts: false, dx: shiftX, dy: shiftY, overlapping: false);
            var coordShiftedParallel = StartTwoExcavatorExactRig(storeShiftedParallel, netShiftedParallel, parallelCuts: true, dx: shiftX, dy: shiftY, overlapping: false);

            StepRig(coordOrig, storeOrig, netOrig);
            StepRig(coordShiftedSerial, storeShiftedSerial, netShiftedSerial);
            StepRig(coordShiftedParallel, storeShiftedParallel, netShiftedParallel);

            Assert.True(coordShiftedParallel.ParallelCutBatches > 0);
            AssertBitIdenticalExactRun(storeShiftedSerial, netShiftedSerial, storeShiftedParallel, netShiftedParallel);
            Assert.Equal(coordOrig.ParallelCutBatches, coordShiftedParallel.ParallelCutBatches);
            Assert.Equal(storeOrig.DigLog.Count, storeShiftedParallel.DigLog.Count);
            Assert.InRange(Math.Abs(storeOrig.ExcavatedM3 - storeShiftedParallel.ExcavatedM3), 0.0, 1e-3 * Math.Max(1.0, storeOrig.ExcavatedM3));
        }

        [Fact]
        public void ExactCutAtlas_ExtractsOnlyExposedCutFaces_AndBuildsValidPackedUvAtlas()
        {
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1, digMode: DigMode.ExactBoolean);
            store.CaptureOriginal();
            store.Carve(500, 500, 0.0, 0.9, 0.9, 5.0, 36.0, 34.0, 30.0, 1.0, out double removed);
            Assert.True(removed > 1000);
            Assert.NotNull(store.ExactWorld);

            var chunks = store.ExactWorld.SnapshotChunks();
            Assert.NotEmpty(chunks);

            int builtCount = 0;
            foreach (var c in chunks) {
                DMesh3 surface = ExactCutAtlasBuilder.ExtractExposedCutSurface(c.Mesh, c.X0, c.X1, c.Y0, c.Y1, store.ZMin, store);
                if (surface.TriangleCount == 0) continue;

                // No flat bottom or vertical seam-wall triangles (at sample centres x0+0.5..x1+0.5, y0+0.5..y1+0.5) may leak
                double wx0 = c.X0 + 0.5, wx1 = c.X1 + 0.5, wy0 = c.Y0 + 0.5, wy1 = c.Y1 + 0.5;
                foreach (int tid in surface.TriangleIndices()) {
                    Index3i t = surface.GetTriangle(tid);
                    Vector3d a = surface.GetVertex(t.a), b = surface.GetVertex(t.b), p = surface.GetVertex(t.c);
                    Assert.False(a.z <= store.ZMin + 1e-3 && b.z <= store.ZMin + 1e-3 && p.z <= store.ZMin + 1e-3);
                    Assert.False(Math.Abs(a.x - wx0) <= 1e-4 && Math.Abs(b.x - wx0) <= 1e-4 && Math.Abs(p.x - wx0) <= 1e-4);
                    Assert.False(Math.Abs(a.x - wx1) <= 1e-4 && Math.Abs(b.x - wx1) <= 1e-4 && Math.Abs(p.x - wx1) <= 1e-4);
                    Assert.False(Math.Abs(a.y - wy0) <= 1e-4 && Math.Abs(b.y - wy0) <= 1e-4 && Math.Abs(p.y - wy0) <= 1e-4);
                    Assert.False(Math.Abs(a.y - wy1) <= 1e-4 && Math.Abs(b.y - wy1) <= 1e-4 && Math.Abs(p.y - wy1) <= 1e-4);
                }

                ExactCutAtlasMesh atlas = ExactCutAtlasBuilder.BuildAtlas(surface);
                Assert.True(atlas.Ok, $"UVAtlas failed for chunk ({c.Cx},{c.Cy}): {atlas.Status}");
                Assert.True(atlas.ChartCount >= 1);
                Assert.True(atlas.Coverage > 0.0 && atlas.Coverage <= 1.0);
                Assert.True(atlas.Indices.Length > 0 && atlas.Indices.Length % 3 == 0);
                Assert.Equal(atlas.Positions.Length, atlas.Normals.Length);
                Assert.Equal(atlas.Positions.Length, atlas.UVs.Length);

                for (int i = 0; i < atlas.Positions.Length; ++i) {
                    var pos = atlas.Positions[i];
                    var n = atlas.Normals[i];
                    var uv = atlas.UVs[i];
                    Assert.True(float.IsFinite(pos.X) && float.IsFinite(pos.Y) && float.IsFinite(pos.Z));
                    Assert.InRange(n.Length(), 0.99f, 1.01f);
                    Assert.InRange(uv.X, 0f, 1f);
                    Assert.InRange(uv.Y, 0f, 1f);
                }
                ++builtCount;
            }
            Assert.True(builtCount >= 2, $"Expected multiple cut chunks to produce UV atlases, got {builtCount}");

            // Untouched chunk far from the cut must produce zero fresh-cut faces
            DMesh3 untouched = store.ExactWorld.ChunkMesh(2, 2);
            int cc = ExactDigWorld.ChunkCells;
            DMesh3 emptySurface = ExactCutAtlasBuilder.ExtractExposedCutSurface(untouched, 2 * cc, 3 * cc, 2 * cc, 3 * cc, store.ZMin, store);
            Assert.Equal(0, emptySurface.TriangleCount);
        }

        [Fact]
        public void ExactCutAtlas_IsDeterministic_AndTranslationInvariant()
        {
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1, digMode: DigMode.ExactBoolean);
            store.CaptureOriginal();
            store.Carve(500, 500, 0.0, 0.7, 0.7, 5.0, 28.0, 36.0, 25.0, 1.0, out _);

            DMesh3 surface = null;
            foreach (var c in store.ExactWorld.SnapshotChunks()) {
                var s = ExactCutAtlasBuilder.ExtractExposedCutSurface(c.Mesh, c.X0, c.X1, c.Y0, c.Y1, store.ZMin, store);
                if (s.TriangleCount >= 20) { surface = s; break; }
            }
            Assert.NotNull(surface);

            var a1 = ExactCutAtlasBuilder.BuildAtlas(surface);
            var a2 = ExactCutAtlasBuilder.BuildAtlas(surface);
            Assert.True(a1.Ok && a2.Ok);
            Assert.Equal(a1.ChartCount, a2.ChartCount);
            Assert.Equal(a1.Indices, a2.Indices);
            Assert.Equal(a1.UVs, a2.UVs);
            Assert.Equal(a1.Normals, a2.Normals);

            // Rigid translation invariance: normals, shifted positions, chart count, and packed UV coverage are preserved
            var shifted = new DMesh3(surface);
            var delta = new Vector3d(1250.0, -780.0, 310.0);
            foreach (int vid in shifted.VertexIndices())
                shifted.SetVertex(vid, shifted.GetVertex(vid) + delta);
            var aShift = ExactCutAtlasBuilder.BuildAtlas(shifted);
            Assert.True(aShift.Ok);
            Assert.Equal(a1.ChartCount, aShift.ChartCount);
            Assert.Equal(a1.Indices.Length, aShift.Indices.Length);
            Assert.InRange(Math.Abs(a1.Coverage - aShift.Coverage), 0.0, 0.02);
            for (int i = 0; i < a1.Normals.Length; ++i) {
                Assert.InRange((a1.Normals[i] - aShift.Normals[i]).Length(), 0f, 1e-4f);
                var expectedPos = a1.Positions[i] + new System.Numerics.Vector3((float)delta.x, (float)delta.y, (float)delta.z);
                Assert.InRange((expectedPos - aShift.Positions[i]).Length(), 0f, 1e-2f);
                Assert.InRange(aShift.UVs[i].X, 0f, 1f);
                Assert.InRange(aShift.UVs[i].Y, 0f, 1f);
            }
        }

        [Fact]
        public void ExactCutAtlas_TextureAndInvalidInputs_BehaveAsContracted()
        {
            byte[] t1 = ExactCutAtlasBuilder.GenerateCutFaceTextureRgba(64);
            byte[] t2 = ExactCutAtlasBuilder.GenerateCutFaceTextureRgba(64);
            Assert.Equal(64 * 64 * 4, t1.Length);
            Assert.Equal(t1, t2);
            byte minR = 255, maxR = 0;
            for (int i = 0; i < t1.Length; i += 4) {
                if (t1[i] < minR) minR = t1[i];
                if (t1[i] > maxR) maxR = t1[i];
            }
            Assert.True(minR >= 100 && maxR <= 255 && maxR - minR >= 20, $"Unexpected texture range [{minR}, {maxR}]");

            // grain only: a line pattern shows as rows or columns whose mean brightness differs (the former grooves gave a row spread of about 9 levels)
            const int n = 256;
            byte[] big = ExactCutAtlasBuilder.GenerateCutFaceTextureRgba(n);
            foreach (bool rows in new[] { true, false }) {
                var means = new double[n];
                for (int y = 0; y < n; ++y)
                    for (int x = 0; x < n; ++x)
                        means[rows ? y : x] += big[(y * n + x) * 4] / (double)n;
                double mean = 0, var = 0;
                foreach (double m in means) mean += m / n;
                foreach (double m in means) var += (m - mean) * (m - mean) / n;
                Assert.InRange(Math.Sqrt(var), 0.0, 3.0);
            }
            Assert.Throws<ArgumentOutOfRangeException>(() => ExactCutAtlasBuilder.GenerateCutFaceTextureRgba(8));
            Assert.Throws<ArgumentOutOfRangeException>(() => ExactCutAtlasBuilder.GenerateCutFaceTextureRgba(4096));

            var invalidNull = ExactCutAtlasBuilder.BuildAtlas(null);
            Assert.False(invalidNull.Ok);
            Assert.Equal(UVAtlasStatus.InvalidMesh, invalidNull.Status);

            var invalidEmpty = ExactCutAtlasBuilder.BuildAtlas(new DMesh3());
            Assert.False(invalidEmpty.Ok);
            Assert.Equal(UVAtlasStatus.InvalidMesh, invalidEmpty.Status);
        }

        [Fact]
        public void CutAtlasWorker_BatchesChunksDeterministically_WithValidIndexOffsets_AndSplitsOnVertexCap()
        {
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1, digMode: DigMode.ExactBoolean);
            store.CaptureOriginal();
            store.Carve(500, 500, 0.0, 0.9, 0.9, 5.0, 36.0, 34.0, 30.0, 1.0, out _);

            var surfaces = new List<(int Cx, int Cy, ulong Hash, DMesh3 Surface)>();
            foreach (var c in store.ExactWorld.SnapshotChunks()) {
                var s = ExactCutAtlasBuilder.ExtractExposedCutSurface(c.Mesh, c.X0, c.X1, c.Y0, c.Y1, store.ZMin, store);
                if (s.TriangleCount > 0) surfaces.Add((c.Cx, c.Cy, c.Hash, s));
            }
            Assert.True(surfaces.Count >= 3, $"Expected >= 3 cut chunks, got {surfaces.Count}");

            // Single-batch merge in forward order
            using var w1 = new CutAtlasWorker(startThread: false, maxVerticesPerBatch: 120_000, maxChunksPerPublish: 32);
            w1.SubmitChunkDelta(w1.Epoch, surfaces, null);
            while (w1.DrainOnceForTest()) { }
            BatchedCutAtlasSnapshot s1 = w1.LatestSnapshot;
            Assert.Equal(surfaces.Count, s1.ChunkCount);
            Assert.Single(s1.Batches);
            Assert.True(s1.TriangleCount > 0 && s1.ChartCount >= surfaces.Count);

            // Every merged triangle index must be in range and refer to distinct vertices (catches missing baseV offset),
            // and Normals/UVs must match Positions in length and finite validity (kills M4)
            var b0 = s1.Batches[0];
            Assert.Equal(s1.TriangleCount * 3, b0.Indices.Length);
            Assert.Equal(b0.Positions.Length, b0.Normals.Length);
            Assert.Equal(b0.Positions.Length, b0.UVs.Length);
            for (int v = 0; v < b0.Positions.Length; ++v) {
                float nLen = b0.Normals[v].Length();
                Assert.InRange(nLen, 0.99f, 1.01f);
                Assert.True(float.IsFinite(b0.UVs[v].X) && float.IsFinite(b0.UVs[v].Y));
                Assert.InRange(b0.UVs[v].X, -1e-4f, 1.0001f);
                Assert.InRange(b0.UVs[v].Y, -1e-4f, 1.0001f);
            }
            for (int i = 0; i < b0.Indices.Length; i += 3) {
                uint ia = b0.Indices[i], ib = b0.Indices[i + 1], ic = b0.Indices[i + 2];
                Assert.True(ia < b0.Positions.Length && ib < b0.Positions.Length && ic < b0.Positions.Length);
                Assert.True(ia != ib && ib != ic && ic != ia);
            }
            // Highest vertex index must reach the last chunk (not collapsed onto chunk 0)
            uint maxIdx = 0;
            foreach (uint ix in b0.Indices) if (ix > maxIdx) maxIdx = ix;
            Assert.Equal((uint)(b0.Positions.Length - 1), maxIdx);

            // Reverse submission order with multi-batch maxChunksPerPublish=2 throttling must still yield bit-identical batched output (sorted by Cy, Cx)
            var reversed = new List<(int Cx, int Cy, ulong Hash, DMesh3 Surface)>(surfaces);
            reversed.Reverse();
            using var w2 = new CutAtlasWorker(startThread: false, maxVerticesPerBatch: 120_000, maxChunksPerPublish: 2);
            w2.SubmitChunkDelta(w2.Epoch, reversed, null);
            int drainRounds = 0;
            while (w2.DrainOnceForTest()) drainRounds++;
            Assert.True(drainRounds >= 2, $"Expected multi-round throttled drain, got {drainRounds}");
            BatchedCutAtlasSnapshot s2 = w2.LatestSnapshot;
            Assert.Equal(s1.ChunkCount, s2.ChunkCount);
            Assert.Equal(s1.ChartCount, s2.ChartCount);
            Assert.Equal(s1.TriangleCount, s2.TriangleCount);
            Assert.Single(s2.Batches);
            Assert.Equal(s1.Batches[0].Positions, s2.Batches[0].Positions);
            Assert.Equal(s1.Batches[0].Normals, s2.Batches[0].Normals);
            Assert.Equal(s1.Batches[0].UVs, s2.Batches[0].UVs);
            Assert.Equal(s1.Batches[0].Indices, s2.Batches[0].Indices);

            // Tight vertex cap splits into multiple batches preserving total chunks, charts, normals, UVs, and triangles
            using var wSplit = new CutAtlasWorker(startThread: false, maxVerticesPerBatch: 40, maxChunksPerPublish: 32);
            wSplit.SubmitChunkDelta(wSplit.Epoch, surfaces, null);
            while (wSplit.DrainOnceForTest()) { }
            BatchedCutAtlasSnapshot sSplit = wSplit.LatestSnapshot;
            Assert.True(sSplit.Batches.Length >= 2, $"Expected multiple batches under tight cap, got {sSplit.Batches.Length}");
            Assert.Equal(s1.ChunkCount, sSplit.ChunkCount);
            Assert.Equal(s1.ChartCount, sSplit.ChartCount);
            Assert.Equal(s1.TriangleCount, sSplit.TriangleCount);
            int sumIndices = 0;
            foreach (var b in sSplit.Batches) {
                Assert.Equal(b.Positions.Length, b.Normals.Length);
                Assert.Equal(b.Positions.Length, b.UVs.Length);
                sumIndices += b.Indices.Length;
                foreach (uint ix in b.Indices) Assert.True(ix < b.Positions.Length);
            }
            Assert.Equal(s1.TriangleCount * 3, sumIndices);

            // Defensive public static guard
            Assert.Throws<ArgumentOutOfRangeException>(() => CutAtlasWorker.BuildBatchedSnapshot(1, 1, null, maxVerticesPerBatch: 2));
        }

        [Fact]
        public void CutAtlasWorker_CoalescesOverwrite_EvictsRemovedChunks_AndDiscardsStaleEpochs()
        {
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1, digMode: DigMode.ExactBoolean);
            store.CaptureOriginal();
            store.Carve(500, 500, 0.0, 0.7, 0.7, 5.0, 28.0, 36.0, 25.0, 1.0, out _);

            (int Cx, int Cy, ulong Hash, DMesh3 Surface) first = default;
            foreach (var c in store.ExactWorld.SnapshotChunks()) {
                var s = ExactCutAtlasBuilder.ExtractExposedCutSurface(c.Mesh, c.X0, c.X1, c.Y0, c.Y1, store.ZMin, store);
                if (s.TriangleCount >= 10) { first = (c.Cx, c.Cy, c.Hash, s); break; }
            }
            Assert.NotNull(first.Surface);

            using var w = new CutAtlasWorker(startThread: false, maxVerticesPerBatch: 120_000, maxChunksPerPublish: 8);
            long ep1 = w.Epoch;

            // Coalescing: submitting two revisions of the same chunk key leaves PendingCount == 1
            w.SubmitChunkDelta(ep1, new[] { (first.Cx, first.Cy, 1UL, new DMesh3()) }, null);
            w.SubmitChunkDelta(ep1, new[] { first }, null);
            Assert.Equal(1, w.PendingCount);
            Assert.True(w.DrainOnceForTest());
            Assert.Equal(1, w.LatestSnapshot.ChunkCount);
            Assert.Single(w.LatestSnapshot.Batches);

            // Reset on a NON-EMPTY worker (2 chunks) immediately publishes an empty snapshot (kills M5a) and clears _built for the new epoch (kills M5b)
            w.SubmitChunkDelta(ep1, new[] { (first.Cx + 1, first.Cy, first.Hash, first.Surface) }, null);
            Assert.True(w.DrainOnceForTest());
            Assert.Equal(2, w.LatestSnapshot.ChunkCount);
            Assert.Single(w.LatestSnapshot.Batches);

            long ep2 = w.Reset();
            Assert.True(ep2 > ep1);
            Assert.Equal(ep2, w.LatestSnapshot.Epoch);
            Assert.Equal(0, w.LatestSnapshot.ChunkCount);
            Assert.Empty(w.LatestSnapshot.Batches);

            // Stale-epoch submission is ignored
            w.SubmitChunkDelta(ep1, new[] { first }, null);
            Assert.Equal(0, w.PendingCount);
            Assert.False(w.DrainOnceForTest());
            Assert.Equal(0, w.LatestSnapshot.ChunkCount);

            // New-epoch submission with a different chunk key must contain ONLY the new chunk (old _built entry was cleared on epoch change)
            w.SubmitChunkDelta(ep2, new[] { first }, null);
            Assert.True(w.DrainOnceForTest());
            Assert.Equal(1, w.LatestSnapshot.ChunkCount);
            Assert.Equal(ep2, w.LatestSnapshot.Epoch);

            // Removal evicts chunk and empties batches
            w.SubmitChunkDelta(ep2, null, new[] { (first.Cx, first.Cy) });
            Assert.True(w.DrainOnceForTest());
            Assert.Equal(0, w.LatestSnapshot.ChunkCount);
            Assert.Empty(w.LatestSnapshot.Batches);

            // Live background thread completes and disposes cleanly without stalling caller
            using var live = new CutAtlasWorker(startThread: true);
            live.SubmitChunkDelta(live.Epoch, new[] { first }, null);
            var sw = Stopwatch.StartNew();
            while (live.LatestSnapshot.ChunkCount == 0 && sw.ElapsedMilliseconds < 5000)
                System.Threading.Thread.Sleep(10);
            Assert.Equal(1, live.LatestSnapshot.ChunkCount);
            Assert.Single(live.LatestSnapshot.Batches);
        }

        [Fact]
        public void FrameTimeTracker_ComputesExactPercentiles_WrapsRingBuffer_AndResets()
        {
            Assert.Throws<ArgumentOutOfRangeException>(() => new FrameTimeTracker(0));

            var t = new FrameTimeTracker(100);
            Assert.Equal(0, t.Snapshot().SampleCount);

            for (int i = 1; i <= 100; ++i) t.Record(i, i * 0.25);
            t.Record(double.NaN, 1.0);
            t.Record(-5.0, 1.0);
            var snap = t.Snapshot();
            Assert.Equal(100, snap.SampleCount);
            Assert.Equal(50.0, snap.P50Ms, 6);
            Assert.Equal(95.0, snap.P95Ms, 6);
            Assert.Equal(100.0, snap.MaxMs, 6);
            Assert.Equal(12.5, snap.CpuP50Ms, 6);
            Assert.Equal(23.75, snap.CpuP95Ms, 6);

            // Ring buffer wrap: capacity 20 keeps only samples 21..40
            var ring = new FrameTimeTracker(20);
            for (int i = 1; i <= 40; ++i) ring.Record(i, i);
            var rs = ring.Snapshot();
            Assert.Equal(20, rs.SampleCount);
            Assert.Equal(30.0, rs.P50Ms, 6);
            Assert.Equal(39.0, rs.P95Ms, 6);
            Assert.Equal(40.0, rs.MaxMs, 6);

            ring.Reset();
            Assert.Equal(0, ring.Snapshot().SampleCount);

            // Invalid cpuMs (NaN, negative, +Infinity) with finite frameMs clamps cpuMs to 0.0 (kills M6b), and post-Reset recording works
            ring.Record(16.0, double.NaN);
            ring.Record(16.0, -5.0);
            ring.Record(16.0, double.PositiveInfinity);
            var afterReset = ring.Snapshot();
            Assert.Equal(3, afterReset.SampleCount);
            Assert.Equal(16.0, afterReset.P50Ms, 6);
            Assert.Equal(0.0, afterReset.CpuP50Ms, 6);
            Assert.Equal(0.0, afterReset.CpuP95Ms, 6);
        }

        [Fact]
        public void CutAtlasWorker_ResetClearsPending_RetriesExceptions_PinsRowMajorOrder_AndHandlesRemoveThenResubmit()
        {
            var store = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1, digMode: DigMode.ExactBoolean);
            store.CaptureOriginal();
            store.Carve(500, 500, 0.0, 0.7, 0.7, 5.0, 28.0, 36.0, 25.0, 1.0, out _);

            (int Cx, int Cy, ulong Hash, DMesh3 Surface) sample = default;
            foreach (var c in store.ExactWorld.SnapshotChunks()) {
                var s = ExactCutAtlasBuilder.ExtractExposedCutSurface(c.Mesh, c.X0, c.X1, c.Y0, c.Y1, store.ZMin, store);
                if (s.TriangleCount >= 10) { sample = (c.Cx, c.Cy, c.Hash, s); break; }
            }
            Assert.NotNull(sample.Surface);

            // S1: Submit WITHOUT draining, call Reset(), verify pending queue is cleared and DrainOnceForTest produces 0 chunks
            using (var w = new CutAtlasWorker(startThread: false)) {
                long ep1 = w.Epoch;
                w.SubmitChunkDelta(ep1, new[] { sample }, null);
                Assert.Equal(1, w.PendingCount);
                long ep2 = w.Reset();
                Assert.True(ep2 > ep1);
                Assert.Equal(0, w.PendingCount);
                Assert.False(w.DrainOnceForTest());
                Assert.Equal(0, w.LatestSnapshot.ChunkCount);
                Assert.Empty(w.LatestSnapshot.Batches);
                // Re-submitting the same chunk key under the new epoch must work (catches leaked _pending entry without _pendingOrder)
                w.SubmitChunkDelta(ep2, new[] { sample }, null);
                Assert.Equal(1, w.PendingCount);
                Assert.True(w.DrainOnceForTest());
                Assert.Equal(1, w.LatestSnapshot.ChunkCount);
            }

            // S2: Pin deterministic (Cy, Cx) row-major batch ordering vs Cx-major
            ExactCutAtlasMesh MakeTriMesh(float xMarker) => new ExactCutAtlasMesh {
                Ok = true,
                ChartCount = 1,
                Positions = new[] { new System.Numerics.Vector3(xMarker, 0, 0), new System.Numerics.Vector3(xMarker + 1, 0, 0), new System.Numerics.Vector3(xMarker, 1, 0) },
                Normals = new[] { System.Numerics.Vector3.UnitZ, System.Numerics.Vector3.UnitZ, System.Numerics.Vector3.UnitZ },
                UVs = new[] { System.Numerics.Vector2.Zero, System.Numerics.Vector2.UnitX, System.Numerics.Vector2.UnitY },
                Indices = new uint[] { 0, 1, 2 }
            };
            var orderChunks = new Dictionary<(int Cx, int Cy), ExactCutAtlasMesh> {
                [(0, 1)] = MakeTriMesh(90f),
                [(1, 0)] = MakeTriMesh(10f)
            };
            var orderedSnap = CutAtlasWorker.BuildBatchedSnapshot(1, 1, orderChunks);
            Assert.Single(orderedSnap.Batches);
            Assert.Equal(10f, orderedSnap.Batches[0].Positions[0].X); // (Cx=1, Cy=0) precedes (Cx=0, Cy=1)
            Assert.Equal(90f, orderedSnap.Batches[0].Positions[3].X);

            // S3: Remove then resubmit in the same window must cancel pending removal (chunk stays built while another chunk drains first)
            using (var w = new CutAtlasWorker(startThread: false, maxChunksPerPublish: 1)) {
                long ep = w.Epoch;
                var kA = (sample.Cx, sample.Cy);
                var kB = (sample.Cx + 1, sample.Cy);
                w.SubmitChunkDelta(ep, new[] { sample }, null);
                Assert.True(w.DrainOnceForTest());
                Assert.Equal(1, w.LatestSnapshot.ChunkCount);

                // Enqueue removal of kA, then enqueue kB (ahead in FIFO), then resubmit kA before any drain
                w.SubmitChunkDelta(ep, null, new[] { kA });
                w.SubmitChunkDelta(ep, new[] { (kB.Item1, kB.Item2, sample.Hash, sample.Surface) }, null);
                w.SubmitChunkDelta(ep, new[] { sample }, null);

                // First drain builds kB (maxChunksPerPublish=1); kA must NOT have been prematurely evicted by stale _pendingRemovals
                Assert.True(w.DrainOnceForTest());
                Assert.Equal(2, w.LatestSnapshot.ChunkCount);
                Assert.True(w.DrainOnceForTest());
                Assert.Equal(2, w.LatestSnapshot.ChunkCount);
            }

            // Finding 1: Per-item BuildAtlas exception does not abort sibling chunks, retries once, and evicts stale mesh on permanent failure
            int transientCalls = 0;
            using (var w = new CutAtlasWorker(startThread: false, maxChunksPerPublish: 8, buildAtlas: surf => {
                if (ReferenceEquals(surf, sample.Surface) && ++transientCalls == 1)
                    throw new InvalidOperationException("simulated transient UVAtlas failure");
                return ExactCutAtlasBuilder.BuildAtlas(surf);
            })) {
                long ep = w.Epoch;
                var siblingSurface = new DMesh3(sample.Surface);
                w.SubmitChunkDelta(ep, new[] {
                    sample,
                    (sample.Cx + 1, sample.Cy, sample.Hash, siblingSurface)
                }, null);

                // Batch 1: chunk 0 throws (re-enqueued for 1 retry), sibling chunk 1 still succeeds and publishes!
                Assert.True(w.DrainOnceForTest());
                Assert.Equal(1, w.FailedChunkCount);
                Assert.Equal(1, w.LatestSnapshot.ChunkCount);
                Assert.Equal(1, w.PendingCount);

                // Batch 2: retried chunk 0 succeeds -> both chunks present
                Assert.True(w.DrainOnceForTest());
                Assert.Equal(2, w.LatestSnapshot.ChunkCount);
                Assert.Equal(0, w.PendingCount);
            }

            // Permanent failure after retry budget evicts stale previous chunk geometry and terminates (no infinite loop)
            bool failAll = false;
            using (var w = new CutAtlasWorker(startThread: false, maxChunksPerPublish: 8, buildAtlas: surf => {
                if (failAll) throw new InvalidOperationException("simulated permanent UVAtlas failure");
                return ExactCutAtlasBuilder.BuildAtlas(surf);
            })) {
                long ep = w.Epoch;
                w.SubmitChunkDelta(ep, new[] { sample }, null);
                Assert.True(w.DrainOnceForTest());
                Assert.Equal(1, w.LatestSnapshot.ChunkCount);

                failAll = true;
                w.SubmitChunkDelta(ep, new[] { (sample.Cx, sample.Cy, sample.Hash + 1, sample.Surface) }, null);
                Assert.True(w.DrainOnceForTest()); // attempt 1 fails -> re-enqueued
                Assert.Equal(1, w.FailedChunkCount);
                Assert.Equal(1, w.PendingCount);
                Assert.True(w.DrainOnceForTest()); // retry fails -> exhausted, stale chunk evicted
                Assert.Equal(2, w.FailedChunkCount);
                Assert.Equal(0, w.PendingCount);
                Assert.Equal(0, w.LatestSnapshot.ChunkCount);
                Assert.False(w.DrainOnceForTest()); // no infinite retry loop
            }
        }
    }
}
