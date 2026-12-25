using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Net.Http;
using System.Threading.Tasks;

namespace LigniteDesktop
{
    /// <summary>
    /// Copernicus DEM GLO-30 (30 m surface model, TanDEM-X flights 2011 to 2015) as a second, older epoch for the lignite demo.
    /// Downloaded at run time from the public open-data bucket into the app-data cache; no file of it is part of the repository.
    /// Licence: WorldDEM-30 licence (free, attribution and disclaimer duties, see <see cref="AttributionNotice"/>); owner decision 2026-12-15.
    /// Wherever the data or a result derived from it is shown, <see cref="Credit"/> is shown with it.
    /// </summary>
    public sealed class CopernicusDem
    {
        /// <summary> Notice for unmodified data (Art. 6(a) of the licence; wording compared 2026-12-15 with a summary of the licence text published at documentation.dataspace.copernicus.eu, License-COPDEM-30.pdf; NOT yet verified against the PDF itself). </summary>
        public const string AttributionNotice = "© DLR e.V. 2010-2014 and © Airbus Defence and Space GmbH 2014-2018 provided under COPERNICUS by the European Union and ESA; all rights reserved.";
        /// <summary> Notice for adapted or compared data (Art. 6(b)): the demo derives numbers and difference maps from the data. </summary>
        public const string ModifiedNotice = "Produced using Copernicus WorldDEM-30 © DLR e.V. 2010-2014 and © Airbus Defence and Space GmbH 2014-2018 provided under COPERNICUS by the European Union and ESA; all rights reserved.";
        /// <summary> Disclaimer to pass on (Art. 6(c)). </summary>
        public const string Disclaimer = "The organisations in charge of the Copernicus programme by law or by delegation do not incur any liability for any use of the Copernicus WorldDEM-30.";
        /// <summary> No endorsement (Art. 6(d)). </summary>
        public const string NoEndorsement = "This demo is not endorsed by the data provider, the licensor or any Copernicus body.";
        /// <summary> The text for a panel or a report: notice, disclaimer, no endorsement, product facts. </summary>
        public static string Credit => ModifiedNotice + " " + Disclaimer + " " + NoEndorsement
            + " Surface model (includes vegetation and buildings), flights 2011 to 2015, absolute height error below 4 m (90 %).";

        const long MaxSide = 100000, MaxSamples = 64L * 1024 * 1024;

        public int Width { get; }
        public int Height { get; }
        /// <summary> longitude of the west edge and latitude of the north edge of the raster, degrees (pixel is area: the sample at (col, row) is the centre of its cell) </summary>
        public double West { get; }
        public double North { get; }
        public double DLon { get; }
        public double DLat { get; }
        readonly float[] _z;

        public CopernicusDem(int width, int height, double west, double north, double dLon, double dLat, float[] z)
        {
            if (z == null || z.Length != width * height) throw new ArgumentException("size mismatch");
            Width = width; Height = height; West = west; North = north; DLon = dLon; DLat = dLat; _z = z;
        }

        public float this[int col, int row] => _z[row * Width + col];

        /// <summary> Bilinear height at a position, or NaN outside the raster or next to a void (-32767 / NaN). </summary>
        public double Sample(double lonDeg, double latDeg)
        {
            double fx = (lonDeg - West) / DLon - 0.5, fy = (North - latDeg) / DLat - 0.5;
            int x0 = (int)Math.Floor(fx), y0 = (int)Math.Floor(fy);
            if (x0 < 0 || y0 < 0 || x0 + 1 >= Width || y0 + 1 >= Height) return double.NaN;
            double tx = fx - x0, ty = fy - y0;
            double a = _z[y0 * Width + x0], b = _z[y0 * Width + x0 + 1], c = _z[(y0 + 1) * Width + x0], d = _z[(y0 + 1) * Width + x0 + 1];
            if (!(IsValid(a) && IsValid(b) && IsValid(c) && IsValid(d))) return double.NaN;
            return (a * (1 - tx) + b * tx) * (1 - ty) + (c * (1 - tx) + d * tx) * ty;
        }

        /// <summary> <see cref="Sample"/> at a UTM 32N position (metres): NaN outside the raster or next to a void. </summary>
        public double SampleUtm(double easting, double northing)
        {
            Utm32ToLonLat(easting, northing, out double lon, out double lat);
            return Sample(lon, lat);
        }

        static bool IsValid(double v) => !double.IsNaN(v) && v > -1000.0;

        // ---- UTM zone 32 (ETRS89 / WGS84, central meridian 9 deg E) -----------------------------------------------------

        const double A = 6378137.0, F = 1.0 / 298.257222101, K0 = 0.9996, FalseE = 500000.0, Lon0 = 9.0 * Math.PI / 180.0;

        /// <summary> UTM 32N easting and northing to longitude and latitude in degrees (Krueger series, error below a millimetre in the zone). </summary>
        public static void Utm32ToLonLat(double easting, double northing, out double lonDeg, out double latDeg)
        {
            double n = F / (2 - F);
            double A_ = A / (1 + n) * (1 + n * n / 4 + n * n * n * n / 64);
            double[] beta = {
                n / 2 - 2 * n * n / 3 + 37 * n * n * n / 96 - n * n * n * n / 360,
                n * n / 48 + n * n * n / 15 - 437 * n * n * n * n / 1440,
                17 * n * n * n / 480 - 37 * n * n * n * n / 840,
                4397 * n * n * n * n / 161280 };
            double[] delta = {
                2 * n - 2 * n * n / 3 - 2 * n * n * n,
                7 * n * n / 3 - 8 * n * n * n / 5,
                56 * n * n * n / 15 };
            double xi = northing / (K0 * A_), eta = (easting - FalseE) / (K0 * A_);
            double xiP = xi, etaP = eta;
            for (int j = 1; j <= 4; ++j) {
                xiP -= beta[j - 1] * Math.Sin(2 * j * xi) * Math.Cosh(2 * j * eta);
                etaP -= beta[j - 1] * Math.Cos(2 * j * xi) * Math.Sinh(2 * j * eta);
            }
            double chi = Math.Asin(Math.Sin(xiP) / Math.Cosh(etaP));
            double lat = chi;
            for (int j = 1; j <= 3; ++j) lat += delta[j - 1] * Math.Sin(2 * j * chi);
            double lon = Lon0 + Math.Atan2(Math.Sinh(etaP), Math.Cos(xiP));
            lonDeg = lon * 180.0 / Math.PI; latDeg = lat * 180.0 / Math.PI;
        }

        // ---- GeoTIFF (classic, tiled, deflate, floating-point predictor) ------------------------------------------------

        /// <summary> Decodes a GLO-30 tile (classic little-endian TIFF, tiled, deflate, predictor 1 or 3, one 32 bit float band, geographic). Returns null and a message on anything else. </summary>
        public static CopernicusDem Decode(byte[] tiff, out string error)
        {
            error = null;
            try {
                if (tiff == null || tiff.Length < 16 || tiff[0] != 'I' || tiff[1] != 'I' || BitConverter.ToUInt16(tiff, 2) != 42) { error = "not a classic little-endian TIFF"; return null; }
                int ifd = checked((int)BitConverter.ToUInt32(tiff, 4));
                int count = BitConverter.ToUInt16(tiff, ifd);
                var tags = new Dictionary<int, (int type, int n, int valueOffset)>();
                for (int i = 0; i < count; ++i) {
                    int p = ifd + 2 + 12 * i;
                    tags[BitConverter.ToUInt16(tiff, p)] = (BitConverter.ToUInt16(tiff, p + 2), checked((int)BitConverter.ToUInt32(tiff, p + 4)), p + 8);
                }
                long wl = ReadUInts(tiff, tags, 256)[0], hl = ReadUInts(tiff, tags, 257)[0];
                if (wl < 1 || hl < 1 || wl > MaxSide || hl > MaxSide || wl * hl > MaxSamples) { error = "raster size " + wl + " x " + hl + " is outside the accepted range"; return null; }
                int width = (int)wl, height = (int)hl;
                int comp = (int)ReadUInts(tiff, tags, 259)[0];
                int predictor = tags.ContainsKey(317) ? (int)ReadUInts(tiff, tags, 317)[0] : 1;
                long twl = ReadUInts(tiff, tags, 322)[0], thl = ReadUInts(tiff, tags, 323)[0];
                if (twl < 1 || thl < 1 || twl > 4096 || thl > 4096) { error = "tile size " + twl + " x " + thl + " is outside the accepted range"; return null; }
                int tw = (int)twl, th = (int)thl;
                if (tags.ContainsKey(277) && ReadUInts(tiff, tags, 277)[0] != 1) { error = "more than one band"; return null; }
                if (tags.ContainsKey(284) && ReadUInts(tiff, tags, 284)[0] != 1) { error = "planar configuration is not chunky"; return null; }
                var offs = ReadUInts(tiff, tags, 324); var cnts = ReadUInts(tiff, tags, 325);
                if (comp != 8 && comp != 32946) { error = "compression " + comp + " not supported"; return null; }
                if (predictor != 1 && predictor != 3) { error = "predictor " + predictor + " not supported"; return null; }
                if ((int)ReadUInts(tiff, tags, 258)[0] != 32 || (tags.ContainsKey(339) && (int)ReadUInts(tiff, tags, 339)[0] != 3)) { error = "not a 32 bit float raster"; return null; }
                var scale = ReadDoubles(tiff, tags, 33550); var tie = ReadDoubles(tiff, tags, 33922);
                if (scale.Length < 2 || tie.Length < 5 || !(scale[0] > 0) || !(scale[1] > 0) || double.IsNaN(tie[3]) || double.IsNaN(tie[4])) { error = "geo transform tags are missing or invalid"; return null; }
                int tilesX = (width + tw - 1) / tw, tilesY = (height + th - 1) / th;
                if (offs.Length != tilesX * tilesY || cnts.Length != offs.Length) { error = "tile table does not match the raster"; return null; }
                var z = new float[checked(width * height)];
                var buf = new byte[tw * th * 4];
                for (int ty = 0; ty < tilesY; ++ty)
                    for (int tx = 0; tx < tilesX; ++tx) {
                        int k = ty * tilesX + tx;
                        if (offs[k] < 0 || cnts[k] < 2 || offs[k] + cnts[k] > tiff.Length) { error = "tile " + k + " lies outside the file"; return null; }
                        int off = (int)offs[k], len = (int)cnts[k];
                        using (var ms = new MemoryStream(tiff, off + 2, Math.Max(0, len - 2)))   // zlib header (2 bytes); the adler trailer is ignored
                        using (var ds = new DeflateStream(ms, CompressionMode.Decompress)) {
                            int got = 0, r;
                            while (got < buf.Length && (r = ds.Read(buf, got, buf.Length - got)) > 0) got += r;
                            if (got != buf.Length) { error = "tile " + k + " is short"; return null; }
                        }
                        if (predictor == 3) UndoFloatPredictor(buf, tw, th);
                        for (int row = 0; row < th; ++row) {
                            int y = ty * th + row; if (y >= height) break;
                            for (int col = 0; col < tw; ++col) {
                                int x = tx * tw + col; if (x >= width) break;
                                z[y * width + x] = BitConverter.ToSingle(buf, (row * tw + col) * 4);
                            }
                        }
                    }
                return new CopernicusDem(width, height, tie[3], tie[4], scale[0], scale[1], z);
            } catch (Exception e) when (!(e is OutOfMemoryException)) {
                error = "damaged TIFF: " + e.Message; return null;
            }
        }

        /// <summary> Floating-point predictor (TIFF technical note 3): per row, bytes are differenced and stored most significant byte plane first; the result is written back as little-endian floats in place. </summary>
        static void UndoFloatPredictor(byte[] buf, int w, int h)
        {
            var row = new byte[w * 4];
            for (int r = 0; r < h; ++r) {
                int o = r * w * 4;
                for (int i = 1; i < row.Length; ++i) buf[o + i] = unchecked((byte)(buf[o + i] + buf[o + i - 1]));
                for (int c = 0; c < w; ++c) {
                    row[c * 4 + 3] = buf[o + c];           // most significant plane first
                    row[c * 4 + 2] = buf[o + w + c];
                    row[c * 4 + 1] = buf[o + 2 * w + c];
                    row[c * 4 + 0] = buf[o + 3 * w + c];
                }
                Buffer.BlockCopy(row, 0, buf, o, row.Length);
            }
        }

        static long[] ReadUInts(byte[] d, Dictionary<int, (int type, int n, int valueOffset)> tags, int tag)
        {
            var (type, n, vo) = tags[tag];
            int size = type == 3 ? 2 : type == 4 ? 4 : throw new InvalidDataException("tag " + tag + " has type " + type);
            if (n < 1 || n > 1_000_000) throw new InvalidDataException("tag " + tag + " has an invalid count");
            int at = (long)n * size <= 4 ? vo : checked((int)BitConverter.ToUInt32(d, vo));
            if (n < 1 || n > 1_000_000 || (long)n * size > d.Length) throw new InvalidDataException("tag " + tag + " has an invalid count");
            var r = new long[n];
            for (int i = 0; i < n; ++i) r[i] = size == 2 ? BitConverter.ToUInt16(d, at + 2 * i) : BitConverter.ToUInt32(d, at + 4 * i);
            return r;
        }

        static double[] ReadDoubles(byte[] d, Dictionary<int, (int type, int n, int valueOffset)> tags, int tag)
        {
            var (type, n, vo) = tags[tag];
            if (type != 12) throw new InvalidDataException("tag " + tag + " is not double");
            int at = checked((int)BitConverter.ToUInt32(d, vo));
            var r = new double[n];
            for (int i = 0; i < n; ++i) r[i] = BitConverter.ToDouble(d, at + 8 * i);
            return r;
        }

        // ---- download ---------------------------------------------------------------------------------------------------

        /// <summary> URL of the 1 x 1 degree tile whose south-west corner is (latDeg, lonDeg) in the public open-data bucket. </summary>
        public static string TileUrl(int latDeg, int lonDeg)
        {
            string name = string.Format(CultureInfo.InvariantCulture, "Copernicus_DSM_COG_10_{0}{1:00}_00_{2}{3:000}_00_DEM",
                latDeg >= 0 ? "N" : "S", Math.Abs(latDeg), lonDeg >= 0 ? "E" : "W", Math.Abs(lonDeg));
            return "https://copernicus-dem-30m.s3.amazonaws.com/" + name + "/" + name + ".tif";
        }

        /// <summary> Fetches (or reads from the cache) the tile that contains the position and decodes it. The cache lives in the app-data folder, never in the repository. </summary>
        public static async Task<CopernicusDem> DownloadAsync(double lonDeg, double latDeg, Action<string> progress = null)
        {
            int la = (int)Math.Floor(latDeg), lo = (int)Math.Floor(lonDeg);
            string cacheDir = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "G3Lignite", "copernicus_glo30");
            Directory.CreateDirectory(cacheDir);
            string path = Path.Combine(cacheDir, Path.GetFileName(TileUrl(la, lo)));
            if (!File.Exists(path)) {
                progress?.Invoke("Fetching Copernicus DEM GLO-30 tile ...");
                using (var http = new HttpClient { Timeout = TimeSpan.FromMinutes(10) }) {
                    byte[] bytes = await http.GetByteArrayAsync(TileUrl(la, lo));
                    string tmp = path + ".part";
                    File.WriteAllBytes(tmp, bytes);
                    if (File.Exists(path)) File.Delete(path);
                    File.Move(tmp, path);
                }
            }
            var dem = Decode(File.ReadAllBytes(path), out string err);
            if (dem == null) {
                try { File.Delete(path); } catch (IOException) { }   // a damaged cache file must not stay for ever
                throw new InvalidDataException("Copernicus DEM tile: " + err);
            }
            progress?.Invoke(AttributionNotice);
            return dem;
        }
    }

    /// <summary> Terrain change between the older Copernicus surface model and a DGM1 store, on a 30 m grid, with the pre-registered cut/fill threshold. </summary>
    public sealed class EpochDifference
    {
        /// <summary> Default change threshold against GLO-30: about twice its stated height error (docs/internal/design/LIGNITE_TIME_MODEL_VALIDATION.md, 6.3). </summary>
        public const double DefaultThresholdM = 8.0;

        public double ThresholdM;
        public double CellM;
        public int Cells, ValidCells, CutCells, FillCells;
        public double CutVolumeM3, FillVolumeM3, CutAreaM2, FillAreaM2;
        public double MedianDiffM, P05DiffM, P95DiffM;

        /// <summary> Difference d = new - old over a window of the store given in store metres (x0..x1, y0..y1), cells of <paramref name="cellM"/>. A cell counts as cut if d &lt; -T, fill if d &gt; +T. </summary>
        public static EpochDifference Compute(DgmTileStore store, CopernicusDem old, double x0, double y0, double x1, double y1, double cellM = 30.0, double thresholdM = DefaultThresholdM)
        {
            var r = new EpochDifference { ThresholdM = thresholdM, CellM = cellM };
            var diffs = new List<double>();
            for (double y = y0 + cellM / 2; y < y1; y += cellM)
                for (double x = x0 + cellM / 2; x < x1; x += cellM) {
                    ++r.Cells;
                    CopernicusDem.Utm32ToLonLat(store.OriginEasting + x, store.OriginNorthing + y, out double lon, out double lat);
                    double zOld = old.Sample(lon, lat);
                    if (double.IsNaN(zOld)) continue;   // outside the downloaded 1 degree tile or next to a void: counted in Cells, not in ValidCells
                    double d = store.SampleHeight((float)x, (float)y) - zOld;
                    ++r.ValidCells; diffs.Add(d);
                    double a = cellM * cellM;
                    if (d < -thresholdM) { ++r.CutCells; r.CutVolumeM3 += -d * a; r.CutAreaM2 += a; }
                    else if (d > thresholdM) { ++r.FillCells; r.FillVolumeM3 += d * a; r.FillAreaM2 += a; }
                }
            if (diffs.Count > 0) {
                diffs.Sort();
                r.MedianDiffM = diffs[diffs.Count / 2]; r.P05DiffM = diffs[(int)(diffs.Count * 0.05)]; r.P95DiffM = diffs[Math.Min(diffs.Count - 1, (int)(diffs.Count * 0.95))];
            }
            return r;
        }
    }

    /// <summary> The comparison with its credit, as one JSON text for the MCP tool and reports. Every output carries the notice, the disclaimer and the non-certified label. </summary>
    public static class EpochComparison
    {
        public static async Task<string> RunJsonAsync(DgmTileStore store, double thresholdM = EpochDifference.DefaultThresholdM, double cellM = 30.0, double intervalYears = 10.4)
        {
            if (store == null || store.Tiles == null) throw new InvalidOperationException("terrain not loaded");
            if (!(thresholdM > 0) || !(cellM >= 5) || !(intervalYears > 0)) throw new ArgumentException("thresholdM > 0, cellM >= 5, intervalYears > 0 required");
            CopernicusDem.Utm32ToLonLat(store.OriginEasting + store.WidthMetres / 2, store.OriginNorthing + store.HeightMetres / 2, out double lon, out double lat);
            var dem = await CopernicusDem.DownloadAsync(lon, lat);
            var r = EpochDifference.Compute(store, dem, 0, 0, store.WidthMetres, store.HeightMetres, cellM, thresholdM);
            var o = new System.Text.Json.Nodes.JsonObject {
                ["thresholdM"] = r.ThresholdM, ["cellM"] = r.CellM, ["intervalYears"] = intervalYears,
                ["cells"] = r.Cells, ["validCells"] = r.ValidCells,
                ["cutVolumeMm3PerYear"] = r.CutVolumeM3 / 1e6 / intervalYears, ["fillVolumeMm3PerYear"] = r.FillVolumeM3 / 1e6 / intervalYears,
                ["cutAreaKm2PerYear"] = r.CutAreaM2 / 1e6 / intervalYears, ["fillAreaKm2PerYear"] = r.FillAreaM2 / 1e6 / intervalYears,
                ["medianDiffM"] = r.MedianDiffM, ["p05DiffM"] = r.P05DiffM, ["p95DiffM"] = r.P95DiffM,
                ["note"] = "Older epoch: Copernicus DEM GLO-30 surface model (flights 2011 to 2015, height error below 4 m); newer: the loaded terrain. Non-certified, illustration only. Cut and fill are gross sums over the loaded window, not whole-mine figures.",
                ["credit"] = CopernicusDem.Credit
            };
            return o.ToJsonString(new System.Text.Json.JsonSerializerOptions { WriteIndented = true });
        }
    }
}

