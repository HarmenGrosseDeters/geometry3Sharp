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

        /// <summary> Real NRW laser-scanning ground points (tools/lidar_ground_points.py output); set G3_LIDAR_XYZ=file and G3_LIDAR_WINDOW=x0,y0,size,cell. Not part of the normal run. </summary>
        [Trait("Category", "Nightly")]
        [Fact]
        public void RealLaserScan_Window_IsClosedCleanWithinOnePercentOfTheGridVolumeAndTwentySeconds()
        {
            string file = Environment.GetEnvironmentVariable("G3_LIDAR_XYZ"), win = Environment.GetEnvironmentVariable("G3_LIDAR_WINDOW");
            if (string.IsNullOrEmpty(file) || string.IsNullOrEmpty(win)) return;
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
