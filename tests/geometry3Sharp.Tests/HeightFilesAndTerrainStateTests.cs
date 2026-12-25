using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // package 15 of the class-by-class bug hunt (#3898): height files and terrain queries that gave a wrong value without a message, or refused what the library itself
    // had written
    public class HeightFilesAndTerrainStateTests
    {
        static HeightGrid Grid(int nx, int ny, double x0, double y0, double cell, Func<int, int, double> f)
        {
            var z = new double[nx * ny];
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i)
                    z[i + nx * j] = f(i, j);
            return new HeightGrid(z, nx, ny, x0, y0, cell);
        }

        static HeightGridReadResult Xyz(string text, HeightGridReadOptions options = null) { return HeightGridReader.ReadXyz(new StringReader(text), options); }

        // ---- XYZ: which character separates

        [Theory]
        [InlineData("500000;5700000;12,5")]                 // (was height 12)
        [InlineData("500000;5700000;12,5;7")]
        [InlineData("500000,5;5700000;12")]
        [InlineData("500000 5700000 12,5")]
        [InlineData("500000\t5700000\t12,5")]
        [InlineData("500000 5700000 ,5")]                   // (0.5 without its zero)
        [InlineData("500000, 5700000, 12,5")]
        [InlineData("500000 , 5700000 , 12,5")]
        [InlineData("500000,5700000 12")]
        [InlineData("500000;5700000;1.234,5")]              // (a thousands point)
        [InlineData("500.000,5;5700000;12")]
        [InlineData("-500.000,5;5700000;12")]
        [InlineData("500000;5700000;+123.456,7")]
        [InlineData("500000,5700000;12")]
        [InlineData("500000,5 ,5;12")]
        [InlineData("500000.5;5700000,1;12")]            // (the point is in the field before)
        [InlineData("500000, 5700000,12 7")]
        [InlineData("500000.5 ,5700000;12")]
        [InlineData("500000;5700000;;12")]                  // (no height: was the fourth column)
        [InlineData("500000,5700000,,12")]
        [InlineData("500000, 5700000, , 12")]
        [InlineData(";500000;5700000;12")]
        [InlineData("500000;;5700000;12")]
        public void Xyz_ACommaThatMayBeADecimalComma_OrAnEmptyField_IsABadLine(string line)
        {
            HeightGridReadResult r = Xyz(line + "\n500001 5700000 1\n500000 5700001 1\n500001 5700001 1\n");
            Assert.Equal(HeightGridStatus.BadLine, r.Status);
            Assert.Contains("line 1 ", r.Message);
            Assert.Null(r.Grid);
        }

        [Theory]
        [InlineData("500000, 5700000, 12.5")]               // (was a BadLine)
        [InlineData("500000 , 5700000 , 12.5")]
        [InlineData("500000,\t5700000,\t12.5")]
        [InlineData("500000,5700000,12.5")]
        [InlineData("500000,5700000,12.5 ")]                // (a blank at the end; was a BadLine)
        [InlineData("  500000,5700000,12.5\r")]
        [InlineData("500000,5700000,12.5,7,,8")]
        [InlineData("500000;5700000;12.5")]
        [InlineData("500000; 5700000; 12.5;")]
        [InlineData("500000 ; 5700000 ; 12.5 ;; a,b")]
        [InlineData("500000;5700000;12.5;a,b")]
        [InlineData("500000   5700000\t 12.5 a,b")]
        [InlineData("500000 5700000 1.25e1")]
        [InlineData("500000 5700000 12.5,")]
        [InlineData("500000;5700000;12.5,255")]             // (a number with a decimal point has no decimal comma)
        [InlineData("500000.0,5700000.00;12.5")]
        [InlineData("500000.0000,5700000.0 12.5")]
        [InlineData("500000.000,5700000.000;12.5")]         // (no thousands point after six digits)
        [InlineData("500000,5700000,12.5,255;128;0")]       // (a number has one decimal comma at most)
        [InlineData("500000,5700000,12.5;7")]
        [InlineData("500000,5700000,12.5;")]
        [InlineData("500000.000,5700000.000,12.500,2024-01-01 10:00")]
        public void Xyz_ClearSeparatorsAreRead_AndFurtherColumnsDoNotMatter(string line)
        {
            HeightGridReadResult r = Xyz(line + "\n500001 5700000 1\n500000 5700001 2\n500001 5700001 3\n");
            Assert.True(r.Ok, r.Message);
            Assert.Equal(new[] { 12.5, 1, 2, 3 }, r.Grid.Z);
        }

        // ---- cells that are square only nearly

        static string Points(int nx, int ny, double dx, double dy, Func<int, int, double> jitterY = null)
        {
            var sb = new StringBuilder();
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i)
                    sb.Append((i * dx).ToString("R", CultureInfo.InvariantCulture)).Append(' ')
                        .Append((j * dy + (jitterY != null ? jitterY(i, j) : 0)).ToString("R", CultureInfo.InvariantCulture)).Append(" 1\n");
            return sb.ToString();
        }

        [Theory]
        [InlineData(101, 101, 1, 1.0009, false)]            // (0.09 cells at the far end; was Ok)
        [InlineData(101, 101, 1.0009, 1, false)]
        [InlineData(3, 101, 1, 1.0009, true)]               // (the long side gives the cell size)
        [InlineData(101, 3, 1, 1.0009, true)]
        [InlineData(101, 101, 1, 1.000009, true)]
        [InlineData(101, 101, 1, 1.00003, true)]            // (a cell size between the two fits both)
        [InlineData(101, 101, 1, 1.000039, true)]
        [InlineData(101, 101, 1, 1.000041, false)]
        [InlineData(101, 101, 0.1, 0.10000000000000002, true)]
        public void Xyz_EveryPointIsAtItsNode_OrTheCellsAreNotSquare(int nx, int ny, double dx, double dy, bool ok)
        {
            HeightGridReadResult r = Xyz(Points(nx, ny, dx, dy));
            Assert.Equal(ok ? HeightGridStatus.Ok : HeightGridStatus.NonSquareCells, r.Status);
            if (ok) {
                Assert.Equal(nx, r.Grid.NX); Assert.Equal(ny, r.Grid.NY);
                double tol = 1.0001e-3 * Math.Max(dx, dy);
                for (int i = 0; i < nx; ++i) Assert.True(Math.Abs(r.Grid.X(i) - i * dx) <= tol, "column " + i);
                for (int j = 0; j < ny; ++j) Assert.True(Math.Abs(r.Grid.Y(j) - j * dy) <= tol, "row " + j);
                if (nx == ny && dy < 1.00001) Assert.Equal(Vector2d.Zero, new Vector2d(r.Grid.X0, r.Grid.Y0));       // (the first point stays the origin where that fits)
            }
            // a caller who accepts more says so
            HeightGridReadResult wide = Xyz(Points(nx, ny, dx, dy), new HeightGridReadOptions { GridTolerance = 0.05 });
            Assert.True(wide.Ok, wide.Message);
        }

        [Fact]
        public void Xyz_JitterAtTheEndsOfTheShortSide_IsStillWithinTheTolerance()
        {
            // rows at 0.0009, 1 and 1.9991: spacing 0.9991 by the ends, but every row is within 0.001 of a lattice of spacing 1 (that starts at 0, not at the first row)
            HeightGridReadResult r = Xyz(Points(50, 3, 1, 1, (i, j) => j == 0 ? 0.0009 : j == 2 ? -0.0009 : 0));
            Assert.True(r.Ok, r.Message);
            Assert.Equal(1, r.Grid.CellSize);
            Assert.Equal(0, r.Grid.Y0, 12);
        }

        [Theory]
        [InlineData(0.7071, 3, 30, 30)]
        [InlineData(5.123, 2, 10, 10)]                      // (0.98 of the tolerance)
        [InlineData(0.512345, 3, 10, 10)]
        [InlineData(6.1234, 2, 5, 5)]
        [InlineData(5.123, 2, 40, 3)]
        public void Xyz_CoordinatesRoundedByNearlyTheTolerance_AreSquare(double cell, int decimals, int nx, int ny)
        {
            var rng = new Random(1);
            for (int run = 0; run < 200; ++run) {
                double x0 = 500000 + rng.NextDouble() * 100, y0 = 5700000 + rng.NextDouble() * 100;
                double[] xs = Enumerable.Range(0, nx).Select(i => Math.Round(x0 + i * cell, decimals)).ToArray(), ys = Enumerable.Range(0, ny).Select(j => Math.Round(y0 + j * cell, decimals)).ToArray();
                var sb = new StringBuilder();
                foreach (double y in ys) foreach (double x in xs) sb.Append(x.ToString("R", CultureInfo.InvariantCulture)).Append(' ').Append(y.ToString("R", CultureInfo.InvariantCulture)).Append(" 1\n");
                HeightGridReadResult r = Xyz(sb.ToString());
                Assert.True(r.Ok, "run " + run + ": " + r.Message);
                double tol = 1e-3 * r.Grid.CellSize + 1e-8;
                for (int i = 0; i < nx; ++i) Assert.True(Math.Abs(r.Grid.X(i) - xs[i]) <= tol, "run " + run + ", column " + i);
                for (int j = 0; j < ny; ++j) Assert.True(Math.Abs(r.Grid.Y(j) - ys[j]) <= tol, "run " + run + ", row " + j);
            }
        }

        [Fact]
        public void Xyz_EveryPointWithItsOwnDeviation_LiesWithinTheToleranceOfTheGrid()
        {
            var rng = new Random(2);
            int common = 0;
            for (int run = 0; run < 100; ++run) {
                int nx = 30 + run % 5, ny = 32;
                var pts = new List<Vector2d>();
                var sb = new StringBuilder();
                for (int j = 0; j < ny; ++j)
                    for (int i = 0; i < nx; ++i) {
                        // (the first row and column are exact, so that the deviations of the others count)
                        double off = i == 0 || j == 0 ? 0 : 0.0005;
                        var p = new Vector2d(1000 + i * 1.00007 + off * (2 * rng.NextDouble() - 1), 2000 + j + off * (2 * rng.NextDouble() - 1));
                        pts.Add(p);
                        sb.Append(p.x.ToString("R", CultureInfo.InvariantCulture)).Append(' ').Append(p.y.ToString("R", CultureInfo.InvariantCulture)).Append(" 1\n");
                    }
                HeightGridReadResult r = Xyz(sb.ToString());
                if (!r.Ok) { Assert.True(r.Status == HeightGridStatus.NonSquareCells, r.Message); continue; }
                ++common;
                for (int k = 0; k < pts.Count; ++k) {
                    double ex = Math.Abs(r.Grid.X(k % nx) - pts[k].x), ey = Math.Abs(r.Grid.Y(k / nx) - pts[k].y);
                    Assert.True(Math.Max(ex, ey) <= 1.0001e-3, "run " + run + ", point " + k + ": " + ex + ", " + ey);
                }
            }
            Assert.True(common > 20 && common < 80, common + " grids read");
        }

        [Fact]
        public void Xyz_WithATinyTolerance_TheRoundingOfLargeCoordinatesIsNoDeviation()
        {
            var sb = new StringBuilder();
            for (int j = 0; j < 60; ++j)
                for (int i = 0; i < 59; ++i)
                    sb.Append((0.3 + i * 0.1).ToString("R", CultureInfo.InvariantCulture)).Append(' ').Append((5700000.7 + j * 0.1).ToString("R", CultureInfo.InvariantCulture)).Append(" 1\n");
            HeightGridReadResult r = Xyz(sb.ToString(), new HeightGridReadOptions { GridTolerance = 1e-9 });
            Assert.True(r.Ok, r.Message);
        }

        static int FindTag(byte[] b, int tag)
        {
            int ifd = BitConverter.ToInt32(b, 4), n = BitConverter.ToUInt16(b, ifd);
            for (int k = 0; k < n; ++k)
                if (BitConverter.ToUInt16(b, ifd + 2 + 12 * k) == tag) return ifd + 2 + 12 * k;
            return -1;
        }

        static byte[] Tiff(HeightGrid g, GeoTiffWriteOptions options = null)
        {
            var ms = new MemoryStream();
            GeoTiffWriteResult w = HeightGridWriter.WriteGeoTiff(ms, g, options);
            Assert.True(w.Ok, w.Message);
            return ms.ToArray();
        }

        [Theory]
        [InlineData(101, 101, 1.0009, false)]               // (0.045 cells at the far end; was Ok)
        [InlineData(101, 101, 0.9991, false)]
        [InlineData(3, 101, 1.0005, false)]                 // (the long side decides)
        [InlineData(101, 3, 1.0005, false)]
        [InlineData(101, 101, 1.000018, true)]
        [InlineData(101, 101, 1.000022, false)]
        [InlineData(3, 3, 1.0007, true)]
        public void GeoTiff_EveryPixelIsAtItsNode_OrTheCellsAreNotSquare(int nx, int ny, double sy, bool ok)
        {
            // the writer's file with another y scale; its tie point (0, ny - 1) is the center of the top left pixel
            byte[] b = Tiff(Grid(nx, ny, 0, 0, 1, (i, j) => i + 1000 * j));
            BitConverter.GetBytes(sy).CopyTo(b, BitConverter.ToInt32(b, FindTag(b, 33550) + 8) + 8);
            HeightGridReadResult r = HeightGridReader.ReadGeoTiff(b);
            Assert.Equal(ok ? HeightGridStatus.Ok : HeightGridStatus.NonSquareCells, r.Status);
            if (ok) {
                Assert.True(Math.Abs(r.Grid.X(nx - 1) - (nx - 1)) <= 1.0001e-3 * sy);
                Assert.True(Math.Abs(r.Grid.Y(0) - (ny - 1 - (ny - 1) * sy)) <= 1.0001e-3 * sy);
            }
            Assert.True(HeightGridReader.ReadGeoTiff(b, new HeightGridReadOptions { GridTolerance = 0.05 }).Ok);
        }

        // ---- what the library writes, it reads

        [Theory]
        [InlineData(1024, GeoTiffCompression.None, GeoTiffSampleType.Float64)]       // (was TooLarge: more than 512 x 512 for a small image)
        [InlineData(1024, GeoTiffCompression.Deflate, GeoTiffSampleType.Float64)]
        [InlineData(2048, GeoTiffCompression.Deflate, GeoTiffSampleType.Float32)]
        [InlineData(512, GeoTiffCompression.None, GeoTiffSampleType.Float32)]
        public void GeoTiff_ATileLargerThanTheImage_ReadsBack(int tileSize, GeoTiffCompression compression, GeoTiffSampleType type)
        {
            HeightGrid g = Grid(100, 70, 500000, 5700000, 1, (i, j) => i == 3 && j == 4 ? double.NaN : i + 0.25 * j);
            byte[] b = Tiff(g, new GeoTiffWriteOptions { Tiled = true, TileSize = tileSize, Compression = compression, SampleType = type });
            HeightGridReadResult r = HeightGridReader.ReadGeoTiff(b);
            Assert.True(r.Ok, r.Status + " " + r.Message);
            Assert.Equal(g.Z, r.Grid.Z);
            // MaxNodes limits the nodes of the grid, not the padding
            Assert.True(HeightGridReader.ReadGeoTiff(b, new HeightGridReadOptions { MaxNodes = 7000 }).Ok);
            Assert.Equal(HeightGridStatus.TooLarge, HeightGridReader.ReadGeoTiff(b, new HeightGridReadOptions { MaxNodes = 6999 }).Status);
        }

        [Theory]
        [InlineData(65536u, 65536u, HeightGridStatus.TooLarge)]
        [InlineData(4294967280u, 4294967280u, HeightGridStatus.TooLarge)]
        [InlineData(4294967280u, 1u, HeightGridStatus.TooLarge)]
        [InlineData(8192u, 8192u, HeightGridStatus.Truncated)]          // (not in the file)
        [InlineData(16384u, 16383u, HeightGridStatus.Truncated)]        // (just below 2^31 bytes)
        [InlineData(16384u, 16384u, HeightGridStatus.TooLarge)]
        public void GeoTiff_ATileThatIsNotInTheFile_IsRefused(uint width, uint height, HeightGridStatus expected)
        {
            byte[] b = Tiff(Grid(10, 10, 0, 0, 1, (i, j) => 1), new GeoTiffWriteOptions { Tiled = true, TileSize = 16 });
            BitConverter.GetBytes(width).CopyTo(b, FindTag(b, 322) + 8);
            BitConverter.GetBytes(height).CopyTo(b, FindTag(b, 323) + 8);
            Assert.Equal(expected, HeightGridReader.ReadGeoTiff(b).Status);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void GeoTiff_HasTheTagsThatTiffRequires(bool tiled)
        {
            byte[] b = Tiff(Grid(3, 3, 0, 0, 1, (i, j) => 1), new GeoTiffWriteOptions { Tiled = tiled, TileSize = 16 });
            foreach (int tag in new[] { 256, 257, 258, 259, 262, 277 }) Assert.True(FindTag(b, tag) >= 0, "no tag " + tag);
            Assert.Equal(1, BitConverter.ToUInt16(b, FindTag(b, 262) + 8));       // BlackIsZero
            int ifd = BitConverter.ToInt32(b, 4), n = BitConverter.ToUInt16(b, ifd);
            for (int k = 1; k < n; ++k) Assert.True(BitConverter.ToUInt16(b, ifd + 2 + 12 * k) > BitConverter.ToUInt16(b, ifd + 2 + 12 * (k - 1)), "the tags are not in ascending order");
        }

        [Theory]
        [InlineData("nan", true)]
        [InlineData("NaN", true)]
        [InlineData("-9999", true)]
        [InlineData("inf", false)]
        [InlineData("none", false)]
        public void Esri_NoDataValueNan(string noData, bool ok)
        {
            string s = "ncols 2\nnrows 2\nxllcenter 500000\nyllcenter 5700000\ncellsize 1\nNODATA_value " + noData + "\n1 2\n" + (ok ? noData : "3") + " 4\n";
            HeightGridReadResult r = HeightGridReader.ReadEsriAscii(new StringReader(s));
            Assert.Equal(ok ? HeightGridStatus.Ok : HeightGridStatus.BadHeader, r.Status);
            if (ok) Assert.Equal(new[] { double.NaN, 4, 1, 2 }, r.Grid.Z);
            // nan in the header does not switch off the caller's value
            r = HeightGridReader.ReadEsriAscii(new StringReader(s.Replace("\n1 2\n", "\n1 -77\n")), new HeightGridReadOptions { NoDataValue = -77 });
            if (ok) Assert.Equal(noData.StartsWith("-") ? -77 : double.NaN, r.Grid[1, 1]);
            foreach (string entry in new[] { "cellsize 1", "ncols 2", "xllcenter 500000" })
                Assert.Equal(HeightGridStatus.BadHeader, HeightGridReader.ReadEsriAscii(new StringReader(s.Replace(entry, entry.Split(' ')[0] + " nan"))).Status);
        }

        [Fact]
        public void ValidNodeCount_OfAnEmptyGrid() { Assert.Equal(0, new HeightGrid().ValidNodeCount()); }

        // ---- TerrainBasins.TryLevelForVolume

        // a rim of 10, two pits of depth 0, a saddle at 5 between them
        static TerrainBasins TwoPits(out TerrainBasinNode inner, out TerrainBasinNode leaf)
        {
            HeightGrid g = Grid(7, 5, 0, 0, 1, (i, j) => i == 0 || j == 0 || i == 6 || j == 4 ? 10 : j == 2 && i == 3 ? 5 : j == 2 && (i == 2 || i == 4) ? 0 : 9);
            var b = new TerrainBasins { Terrain = g.BuildMesh() };
            Assert.True(b.Compute());
            inner = b.Nodes.Single(n => !n.IsLeaf && !n.IsOpen);
            leaf = b.Nodes.First(n => n.IsLeaf && !n.IsOutside && n.MinHeight == 0);
            Assert.Equal(5, inner.Level);
            return b;
        }

        [Fact]
        public void TryLevelForVolume_NothingAndLess()
        {
            TerrainBasins b = TwoPits(out TerrainBasinNode inner, out TerrainBasinNode leaf);
            Assert.True(b.VolumeBelow(inner.Id, 5) > 0);
            // the lake of the inner node begins with what its two pits hold
            Assert.False(b.TryLevelForVolume(inner.Id, 0, out double level));
            Assert.Equal(5, level);
            Assert.True(b.TryLevelForVolume(inner.Id, b.VolumeBelow(inner.Id, 5), out level));
            Assert.Equal(5, level, 9);
            Assert.True(b.TryLevelForVolume(leaf.Id, 0, out level));
            Assert.Equal(0, level);
            foreach (TerrainBasinNode n in new[] { inner, leaf })
                foreach (double volume in new[] { -1, -1e-300, double.NegativeInfinity }) {
                    Assert.False(b.TryLevelForVolume(n.Id, volume, out level), "volume " + volume);
                    Assert.Equal(n == inner ? 5 : 0, level);
                }
        }

        // ---- TerrainGridTin.ErrorOfTin

        [Theory]
        [InlineData(0, 0, 1.0)]
        [InlineData(500000, 5700000, 0.1)]
        [InlineData(500000, 5700000, 0.2)]
        [InlineData(-500000.3, 5700000.7, 0.3)]
        [InlineData(0.1, 0.2, 0.7)]
        [InlineData(4194305, 4194305, 0.1)]                 // (just above a power of two the rounding is largest)
        [InlineData(4194305, 4194305, 0.3)]
        public void ErrorOfTin_SeesEveryNode(double x0, double y0, double cell)
        {
            const int n = 12;
            HeightGrid g = Grid(n, n, x0, y0, cell, (i, j) => 100);
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    if (i > 0 && j > 0 && i < n - 1 && j < n - 1 && (i + j) % 5 != 0) continue;
                    DMesh3 tin = g.BuildMesh();
                    int v = tin.VertexIndices().Single(w => Math.Abs(tin.GetVertex(w).x - g.X(i)) < cell / 4 && Math.Abs(tin.GetVertex(w).y - g.Y(j)) < cell / 4);
                    tin.SetVertex(v, tin.GetVertex(v) + Vector3d.AxisZ);
                    TerrainGridTin.ErrorOfTin(g, tin, out double nodeError, out double surfaceError);
                    Assert.True(Math.Abs(nodeError - 1) < 1e-9 && Math.Abs(surfaceError - 1) < 1e-6, "node (" + i + ", " + j + "): " + nodeError + ", " + surfaceError);
                }
        }

        [Fact]
        public void ErrorOfTin_BesideTheData_IsNoError()
        {
            double nan = double.NaN;
            // only the corners are missing: four cells without a surface, five nodes with a height, joined by grid lines
            DMesh3 cover = Grid(2, 2, 0, 0, 2, (i, j) => 0).BuildMesh();
            double nodeError, surfaceError;
            foreach (DMesh3 tin in new[] { cover, Grid(3, 3, 0, 0, 1, (i, j) => 0).BuildMesh() }) {      // (the second one has vertices at the five nodes)
                TerrainGridTin.ErrorOfTin(Grid(3, 3, 0, 0, 1, (i, j) => i != 1 && j != 1 ? nan : 10), tin, out nodeError, out surfaceError);
                Assert.Equal(0, nodeError);
                Assert.Equal(0, surfaceError);
            }

            // cells with data in the south west only: the row and the column of data that lead away from them do not count, their own border does
            cover = Grid(2, 2, 0, 0, 6, (i, j) => 0).BuildMesh();
            HeightGrid g = Grid(7, 7, 0, 0, 1, (i, j) => i <= 2 && j <= 2 ? 3 : i == 2 || j == 2 ? 50 : nan);
            for (int j = 0; j < 7; ++j)
                for (int i = 0; i < 7; ++i)
                    Assert.Equal(i > 2 || j > 2, double.IsNaN(g.Height(i == 0 ? 0 : i - 0.5, j == 0 ? 0 : j - 0.5)));
            TerrainGridTin.ErrorOfTin(g, cover, out nodeError, out surfaceError);
            Assert.Equal(3, nodeError, 12);
            Assert.Equal(3, surfaceError, 12);
            // the largest height at the north east corner of the data, whose other three cells are empty
            g[2, 2] = 4;
            TerrainGridTin.ErrorOfTin(g, cover, out nodeError, out surfaceError);
            Assert.Equal(4, nodeError, 12);
            Assert.Equal(4, surfaceError, 12);
        }

        // ---- TerrainCellVolumes

        [Fact]
        public void CellVolumes_OverlapsOfAnEarlierRunAreGone()
        {
            HeightGrid g = Grid(3, 3, 0, 0, 1, (i, j) => 0);
            DMesh3 flat = g.BuildMesh(), two = Grid(3, 3, 0, 0, 1, (i, j) => 1).BuildMesh();
            two.AppendTriangle(two.AppendVertex(new Vector3d(0, 0, 2)), two.AppendVertex(new Vector3d(1, 0, 2)), two.AppendVertex(new Vector3d(0, 1, 2)));
            foreach (bool before in new[] { false, true }) {
                var v = TerrainCellVolumes.ForGridCells(before ? two : flat, before ? flat : two, g);
                Assert.False(v.Compute());
                Assert.True((before ? v.BeforeOverlaps : v.AfterOverlaps) > 0);
                v.After = null;
                Assert.False(v.Compute());
                Assert.Equal(0, v.BeforeOverlaps + v.AfterOverlaps);
            }
        }
    }
}
