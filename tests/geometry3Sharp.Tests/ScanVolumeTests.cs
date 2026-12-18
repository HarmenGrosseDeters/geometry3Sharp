using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using g3;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Point cloud to solid for survey volumes (docs/design/LIGNITE_POINT_CLOUD_SURFACE.md, pre-registration #2959): canary with a known volume, scale and frame behaviour, simulated scan, optional real NRW laser-scan ground points. </summary>
    /// <summary> A fact that is reported as skipped (not green) when the real laser-scan window is not given: the real-data figures are manual measurements (G3_LIDAR_XYZ, G3_LIDAR_WINDOW). </summary>
    public sealed class LaserScanFactAttribute : FactAttribute
    {
        public LaserScanFactAttribute()
        {
            if (string.IsNullOrEmpty(Environment.GetEnvironmentVariable("G3_LIDAR_XYZ")) || string.IsNullOrEmpty(Environment.GetEnvironmentVariable("G3_LIDAR_WINDOW")))
                Skip = "manual real-data measurement: set G3_LIDAR_XYZ (tools/lidar_ground_points.py output) and G3_LIDAR_WINDOW=x0,y0,size,cell";
        }
    }

    public class ScanVolumeTests
    {
        const double E0 = 324300.0, N0 = 5642300.0;        // real UTM 32N frame of the Hambach pit area

        /// <summary> paraboloid heap on a plateau: exact volume above the datum is size^2 (zb - datum) + pi/2 R^2 h </summary>
        static (Func<double, double, double> h, double exact) Heap(ScanVolume.Window w, double datum)
        {
            double zb = 100, hh = 40, R = 0.4 * w.Size, cx = w.X0 + w.Size / 2, cy = w.Y0 + w.Size / 2;
            return ((x, y) => zb + hh * Math.Max(0, 1 - ((x - cx) * (x - cx) + (y - cy) * (y - cy)) / (R * R)),
                    w.Size * w.Size * (zb - datum) + Math.PI / 2 * R * R * hh);
        }

        [Fact]
        public void Canary_Heap_InUtmFrame_IsClosedCleanAndWithinHalfPercentOfTheExactVolume()
        {
            var w = new ScanVolume.Window(E0, N0, 256, 4);
            var (h, exact) = Heap(w, 90);
            var r = ScanVolume.WrapVolume(ScanVolume.SimulateScan(h, w, 0, 7), w, 90);
            Assert.True(r.Ok, $"status {r.Status}, not clean: {r.NotClean}");
            Assert.True(r.Mesh.IsClosed());
            Assert.True(Math.Abs(r.Volume - exact) / exact < 0.005, $"volume {r.Volume} vs exact {exact}");
            Assert.True(Math.Abs(r.GridVolume - exact) / exact < 0.005, "the grid reference itself must be near the exact volume");
        }

        [Fact]
        public void Wrap_IsBitIdenticalUnderPowerOfTwoScale_AndWithinOnePercentUnderTranslation()
        {
            var w = new ScanVolume.Window(E0, N0, 256, 4);
            var (h, _) = Heap(w, 90);
            var scan = ScanVolume.SimulateScan(h, w, 0.05, 3);
            var utm = ScanVolume.WrapVolume(scan, w, 90);
            // scale by 2: the same wrap, bit for bit (volume scales by 8)
            var w2 = new ScanVolume.Window(E0 * 2, N0 * 2, 512, 8);
            var scan2 = scan.Select(p => p * 2.0).ToList();
            var x2 = ScanVolume.WrapVolume(scan2, w2, 180);
            Assert.True(utm.Ok && x2.Ok);
            Assert.Equal(utm.Mesh.TriangleCount, x2.Mesh.TriangleCount);
            Assert.Equal(utm.Volume * 8, x2.Volume);
            // translation to the window centre: no bit-for-bit promise (the wrap is not translation invariant), the result must stay clean and close
            var local = scan.Select(p => new Vector3d(p.x - E0 - 128, p.y - N0 - 128, p.z)).ToList();
            var wl = new ScanVolume.Window(-128, -128, 256, 4);
            var loc = ScanVolume.WrapVolume(local, wl, 90);
            Assert.True(loc.Ok, loc.NotClean);
            Assert.True(Math.Abs(loc.Volume - utm.Volume) / utm.Volume < 0.01, $"{loc.Volume} vs {utm.Volume}");
        }

        [Fact]
        public void SimulatedScan_OfARollingTerrainWithNoise_GivesAClosedCleanSolidNearTheGridVolume()
        {
            var w = new ScanVolume.Window(E0, N0, 200, 2);
            Func<double, double, double> terrain = (x, y) => 60 + 12 * Math.Sin((x - E0) / 23.0) * Math.Cos((y - N0) / 31.0) + 0.08 * (x - E0);
            var r = ScanVolume.WrapVolume(ScanVolume.SimulateScan(terrain, w, 0.06, 11), w, 30);
            Assert.True(r.Ok, $"status {r.Status}, not clean: {r.NotClean}");
            Assert.True(Math.Abs(r.RelativeError) < 0.01, $"relative error {r.RelativeError}");
            Assert.True(r.Seconds < 20, $"wrap took {r.Seconds} s");
        }

        [Fact]
        public void CellHeights_FillsEmptyCellsFromTheNearestRing_AndCountsThem()
        {
            var w = new ScanVolume.Window(0, 0, 8, 2);        // 4 x 4 cells
            var pts = new List<Vector3d> { new Vector3d(1, 1, 10), new Vector3d(7, 7, 20) };
            int empty = ScanVolume.CellHeights(pts, w, out double[,] z);
            Assert.Equal(14, empty);
            Assert.Equal(10, z[0, 0]); Assert.Equal(20, z[3, 3]);
            Assert.Equal(10, z[1, 0]);                                // nearest ring around (1,0): only the cell (0,0) has a point
        }

        [Fact]
        public void BlockPoints_PutAPointInEveryCell_AndAHeightOnTheRim()
        {
            var w = new ScanVolume.Window(E0, N0, 8, 2);
            var scan = new List<Vector3d> { new Vector3d(E0 + 1, N0 + 1, 10), new Vector3d(E0 + 7, N0 + 7, 20) };
            ScanVolume.CellHeights(scan, w, out double[,] z);
            var pts = ScanVolume.BlockPoints(scan, w, z, 0);
            for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++)
                Assert.Contains(pts, p => p.z > 0 && Math.Floor((p.x - E0) / 2) == i && Math.Floor((p.y - N0) / 2) == j);
            Assert.Contains(pts, p => p.x == E0 && p.y == N0 + 4 && p.z == 10);       // wall top at the nearest cell height
            Assert.Contains(pts, p => p.x == E0 + 8 && p.y == N0 + 8 && p.z == 0);     // datum lattice reaches the corner
        }

        [Fact]
        public void Volume_IsSummedAboutTheBlockCentre_NotTheWorldOrigin()
        {
            var w = new ScanVolume.Window(E0, N0, 16, 1);
            var (h, _) = Heap(w, 90);
            var r = ScanVolume.WrapVolume(ScanVolume.SimulateScan(h, w, 0, 5), w, 90);
            Assert.True(r.Ok, r.NotClean);
            Assert.Equal(ScanVolume.VolumeAbout(r.Mesh, new Vector3d(E0 + 8, N0 + 8, 90)), r.Volume);
            // the same mesh summed about the world origin carries the cancellation of E 3e5 / N 5.6e6: it must differ by more than the centred sum's own rounding
            double naive = ScanVolume.VolumeAbout(r.Mesh, Vector3d.Zero);
            Assert.True(Math.Abs(naive - r.Volume) > 1e-9 * r.Volume, $"naive {naive} centred {r.Volume}");
        }

        /// <summary> benched pit (15 m benches: 20 m berm, 65 degree face, sharp crests and toes), the canary of the height-field paths </summary>
        static Func<double, double, double> BenchedPit(ScanVolume.Window w)
        {
            double cx = w.X0 + w.Size / 2, cy = w.Y0 + w.Size / 2;
            return (x, y) => {
                double s = 0.45 * w.Size - Math.Sqrt((x - cx) * (x - cx) + (y - cy) * (y - cy));
                if (s <= 0) return 100;
                double f = s % 27, depth = Math.Floor(s / 27) * 15 + (f > 20 ? (f - 20) / 7.0 * 15 : 0);
                return 100 - Math.Min(150, depth);
            };
        }

        [Fact]
        public void HeightFieldPaths_OnABenchedPit_AreCleanKeepTheVolumeAndDualContouringTracksTheEdgesBest()
        {
            var w = new ScanVolume.Window(E0, N0, 256, 4);
            var scan = ScanVolume.SimulateScan(BenchedPit(w), w, 0.06, 7);
            ScanVolume.CellHeights(scan, w, out double[,] cz);
            double datum = 20, refVol = 0;
            for (int i = 0; i < w.N; i++) for (int j = 0; j < w.N; j++) refVol += (cz[i, j] - datum) * w.Cell * w.Cell;
            HeightGrid g = ScanVolume.CellGrid(cz, w);
            var meshes = new Dictionary<string, DMesh3> {
                ["greedy"] = ScanVolume.GreedyTin(g, 0.2), ["gridtin"] = ScanVolume.GridTin(g, 0.2), ["dc"] = ScanVolume.DualContour(scan, w, 0.15) };
            var p99 = new Dictionary<string, double>();
            foreach (var kv in meshes) {
                Assert.NotNull(kv.Value);
                double vol = ScanVolume.HeightFieldVolume(kv.Value, datum, out double foot, out int flipped);
                Assert.Equal(0, flipped);
                Assert.True(Math.Abs(vol / foot - refVol / (w.Size * w.Size)) / (refVol / (w.Size * w.Size)) < 0.01, $"{kv.Key}: mean height over {foot} m2 off by more than 1 %");
                if (kv.Key != "dc") Assert.True(ScanVolume.NodeError(kv.Value, g, w) <= 0.2 + 1e-6, $"{kv.Key}: node error {ScanVolume.NodeError(kv.Value, g, w)} above the bound");
                p99[kv.Key] = ScanVolume.RawP99(kv.Value, scan, w);
            }
            // the grid paths snap every point to its cell centre (the slope of a 65 degree face times half a cell), dual contouring fits the points themselves
            Assert.True(p99["dc"] < 0.75 * p99["greedy"] && p99["dc"] < 0.75 * p99["gridtin"], $"raw p99 dc {p99["dc"]}, greedy {p99["greedy"]}, gridtin {p99["gridtin"]}");
            // far fewer triangles than the wrapped solid of the same points
            var wrapped = ScanVolume.WrapVolume(scan, w, datum);
            Assert.True(wrapped.Ok);
            Assert.True(meshes["greedy"].TriangleCount * 3 < wrapped.Mesh.TriangleCount, $"greedy {meshes["greedy"].TriangleCount} vs wrap {wrapped.Mesh.TriangleCount}");
        }

        [Fact]
        public void CellGrid_PutsTheNodesAtTheCellCentres()
        {
            var w = new ScanVolume.Window(E0, N0, 8, 2);
            ScanVolume.CellHeights(new List<Vector3d> { new Vector3d(E0 + 1, N0 + 5, 7) }, w, out double[,] z);
            HeightGrid g = ScanVolume.CellGrid(z, w);
            Assert.Equal(E0 + 1, g.X(0)); Assert.Equal(N0 + 7, g.Y(3));
            Assert.Equal(4, g.NX); Assert.Equal(7, g[0, 2]);
        }

        [Fact]
        public void DualContour_ReportsTheGapArea_AndTheFillCoversIt()
        {
            var w = new ScanVolume.Window(E0, N0, 128, 4);
            var scan = ScanVolume.SimulateScan(BenchedPit(w), w, 0.06, 5)
                .Where(p => !(p.x > E0 + 40 && p.x < E0 + 72 && p.y > N0 + 40 && p.y < N0 + 72)).ToList();   // a 32 x 32 m patch without points (8 x 8 cells, a building)
            var mid = new Vector3d(E0 + 56, N0 + 56, 0);
            DMesh3 filled = ScanVolume.DualContour(scan, w, 0.15, out double gapFilled);
            DMesh3 open = ScanVolume.DualContour(scan, w, 0.15, out double gapOpen, fillGaps: false);
            Assert.InRange(gapFilled, 32 * 32 - 4 * 4 * 8, 32 * 32 + 4 * 4 * 8);   // the patch edge is not cell aligned: 8 x 8 cells plus or minus one row
            Assert.Equal(gapFilled, gapOpen);
            Assert.NotNull(ScanVolume.HeightLookup(filled, w)(mid.x, mid.y));
            Assert.NotNull(open);   // without the fill the library may or may not bridge a gap, depending on the cells around it (the real 500 m window left one uncovered): only the reported area is certain
            ScanVolume.HeightFieldVolume(filled, 0, out _, out int flipped);
            Assert.Equal(0, flipped);
        }

        [Fact]
        public void FillGaps_AddsOnePointPerEmptyCell_AtTheFilledHeight_AndReportsTheArea()
        {
            var w = new ScanVolume.Window(E0, N0, 8, 2);
            var scan = new List<Vector3d> { new Vector3d(E0 + 1, N0 + 1, 10), new Vector3d(E0 + 7, N0 + 7, 20) };
            var filled = ScanVolume.FillGaps(scan, w, out double area);
            Assert.Equal(14 * 4, area);
            Assert.Equal(2 + 14, filled.Count);
            Assert.Contains(filled, p => p.x == E0 + 3 && p.y == N0 + 1 && p.z == 10);   // cell (1,0): nearest ring has only the point of cell (0,0)
        }

        [Fact]
        public void DualContour_WithTheFill_CoversAGapAtTheEdgeThatTheContouringAloneLeavesOpen()
        {
            var w = new ScanVolume.Window(E0, N0, 128, 4);
            var scan = ScanVolume.SimulateScan(BenchedPit(w), w, 0.06, 9).Where(p => p.x >= E0 + 24).ToList();   // no points in the 24 m strip along the west edge: the contouring ends where the points end
            DMesh3 filled = ScanVolume.DualContour(scan, w, 0.15, out double gap);
            DMesh3 open = ScanVolume.DualContour(scan, w, 0.15, out double gapOpen, fillGaps: false);
            Assert.Equal(24 * 128, gap, 1e-9); Assert.Equal(gap, gapOpen);
            Assert.NotNull(ScanVolume.HeightLookup(filled, w)(E0 + 8, N0 + 64));
            Assert.Null(ScanVolume.HeightLookup(open, w)(E0 + 8, N0 + 64));
        }

        [Fact]
        public void ScanSurvey_SimulatedScanOfTheGround_InUtm_GivesCleanRowsNearTheIndependentVolume()
        {
            Func<double, double, double> ground = (x, y) => 60 + 10 * Math.Sin(x / 21.0) * Math.Cos(y / 29.0) + 0.05 * x - (x > 100 && x < 160 && y > 80 && y < 140 ? 12 : 0);   // store frame: a rolling field with a stepped pit
            var rep = ScanSurvey.Run(ground, E0, N0, 20, 20, 192, 3, 0.05, 11, null, new[] { "wrap", "greedy", "gridtin", "dual", "bogus" });
            Assert.Equal(E0 + 20, rep.EastingOfWindow);
            Assert.NotEqual(rep.GridVolumeM3, rep.ReferenceVolumeM3);      // the reference is the ground function on a 1 m lattice, not the grid of the scan points
            Assert.True(Math.Abs(rep.GridVolumeM3 / rep.ReferenceVolumeM3 - 1) < 0.01);
            Assert.Equal(5, rep.Rows.Count);
            foreach (var row in rep.Rows.Where(r => r.Path != "bogus")) {
                Assert.Equal("ok", row.Status);
                Assert.True(row.Triangles > 0 && row.Seconds < 20, row.Path);
                Assert.True(Math.Abs(row.VolumeVsReference) < 0.02, $"{row.Path}: {row.VolumeVsReference:P2} off the independent volume");
            }
            Assert.Equal("unknown path", rep.Rows[4].Status);
            Assert.True(rep.Rows[3].RawP99M > 0 && rep.Rows[1].RawP99M > 0 && rep.Rows[3].RawP99M < 3, "the vertical error against the points is reported");
        }

        [Fact]
        public void ScanSurvey_FileScan_MarksTheReferenceAsTheGridOfTheScanPoints()
        {
            Func<double, double, double> ground = (x, y) => 60 + 0.05 * x + 4 * Math.Sin(y / 17.0);
            var w = new ScanVolume.Window(E0 + 20, N0 + 20, 96, 3);
            var scan = ScanVolume.SimulateScan((x, y) => ground(x - E0, y - N0), w, 0.05, 3);
            var file = ScanSurvey.Run(null, E0, N0, w.X0, w.Y0, 96, 3, 0, 0, scan, new[] { "dual" });
            Assert.True(file.ReferenceIsGrid);
            Assert.Equal(file.GridVolumeM3, file.ReferenceVolumeM3);
            var sim = ScanSurvey.Run(ground, E0, N0, 20, 20, 96, 3, 0.05, 3, null, new[] { "dual" });
            Assert.False(sim.ReferenceIsGrid);
        }

        [Fact]
        public void ScanSurvey_Cancel_StopsBeforeTheNextPath_AndFlagsTheReport()
        {
            Func<double, double, double> ground = (x, y) => 60 + 0.05 * x + 4 * Math.Sin(y / 17.0);
            var all = ScanSurvey.Run(ground, E0, N0, 20, 20, 96, 3, 0.05, 3, null, new[] { "dual", "greedy", "gridtin" });
            Assert.False(all.Cancelled);
            Assert.Equal(3, all.Rows.Count);
            var early = ScanSurvey.Run(ground, E0, N0, 20, 20, 96, 3, 0.05, 3, null, new[] { "dual", "greedy" }, () => true);
            Assert.True(early.Cancelled);
            Assert.DoesNotContain(early.Rows, r => r.Status == "ok");
            int calls = 0;
            var mid = ScanSurvey.Run(ground, E0, N0, 20, 20, 96, 3, 0.05, 3, null, new[] { "dual", "greedy", "gridtin" }, () => ++calls > 2);
            Assert.True(mid.Cancelled);
            Assert.True(mid.Rows.Count < 3 || mid.Rows.Any(r => r.Status == "cancelled"));
        }

        [Fact]
        public void ScanSurvey_RefusesAWindowWithTooManyCells()
        {
            Assert.Throws<ArgumentException>(() => ScanSurvey.Run((x, y) => 0, E0, N0, 0, 0, 2000, 2, 0, 1, null, new[] { "wrap" }));
        }

        [Fact]
        public void ScanSurvey_OnTheDemoStore_ScansTheCarvedPit()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -300.0, zMax: 150.0, flatZ: 80.0);
            store.CarveSector(500.0, 500.0, 0.0, Math.PI, Math.PI, 0.0, 260.0, -40.0, 120.0, 0.8, out _);
            var rep = ScanSurvey.Run((x, y) => store.SampleHeight(x, y), store.OriginEasting, store.OriginNorthing, 384, 384, 256, 4, 0.05, 1, null, new[] { "wrap", "dual" });
            Assert.All(rep.Rows, r => Assert.Equal("ok", r.Status));
            Assert.All(rep.Rows, r => Assert.True(Math.Abs(r.VolumeVsReference) < 0.02, $"{r.Path}: {r.VolumeVsReference:P2}"));
            Assert.True(rep.ReferenceVolumeM3 > 0);
        }

        [Fact]
        public void HeightFieldPaths_GiveTheSameMeshInTheUtmFrameAndAfterATranslation()
        {
            var w = new ScanVolume.Window(E0, N0, 128, 4);
            var scan = ScanVolume.SimulateScan(BenchedPit(w), w, 0.06, 3);
            var wl = new ScanVolume.Window(-64, -64, 128, 4);
            var local = scan.Select(p => new Vector3d(p.x - E0 - 64, p.y - N0 - 64, p.z - 20)).ToList();
            ScanVolume.CellHeights(scan, w, out double[,] c1); ScanVolume.CellHeights(local, wl, out double[,] c2);
            Assert.Equal(ScanVolume.GreedyTin(ScanVolume.CellGrid(c1, w), 0.2).TriangleCount, ScanVolume.GreedyTin(ScanVolume.CellGrid(c2, wl), 0.2).TriangleCount);
            Assert.Equal(ScanVolume.GridTin(ScanVolume.CellGrid(c1, w), 0.2).TriangleCount, ScanVolume.GridTin(ScanVolume.CellGrid(c2, wl), 0.2).TriangleCount);
            Assert.Equal(ScanVolume.DualContour(scan, w, 0.15).TriangleCount, ScanVolume.DualContour(local, wl, 0.15).TriangleCount);
        }

        /// <summary> Real NRW laser-scanning ground points (tools/lidar_ground_points.py output); set G3_LIDAR_XYZ=file and G3_LIDAR_WINDOW=x0,y0,size,cell. Not part of the normal run. </summary>
        [Trait("Category", "Nightly")]
        [LaserScanFact]
        public void RealLaserScan_Window_IsClosedCleanWithinOnePercentOfTheGridVolumeAndTwentySeconds()
        {
            string file = Environment.GetEnvironmentVariable("G3_LIDAR_XYZ"), win = Environment.GetEnvironmentVariable("G3_LIDAR_WINDOW");
            double[] v = win.Split(',').Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray();
            var w = new ScanVolume.Window(v[0], v[1], v[2], v[3]);
            var pts = ScanVolume.ReadXyzF64(file);
            double datum = Math.Floor(pts.Min(p => p.z)) - 10;
            var r = ScanVolume.WrapVolume(pts, w, datum);
            Console.WriteLine($"real scan: {r.InputPoints} input points, {r.Mesh?.TriangleCount} triangles, {r.Seconds:F1} s, volume {r.Volume:F1} vs grid {r.GridVolume:F1} ({r.RelativeError:P3}), status {r.Status}, not clean '{r.NotClean}'");
            Assert.True(r.Ok, $"status {r.Status}, not clean: {r.NotClean}");
            Assert.True(Math.Abs(r.RelativeError) < 0.01, $"relative error {r.RelativeError}");
            Assert.True(r.Seconds < 20, $"wrap took {r.Seconds} s");
        }
    }
}
