using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using g3;

namespace LigniteDesktop
{
    /// <summary>Outcome of <see cref="DgmGeoTiffImport"/>: a store, or a refusal that says what to change.</summary>
    public sealed class DgmGeoTiffImportResult
    {
        public DgmTileStore Store;
        /// <summary> null on success; otherwise one message for the user (what is wrong with which file, and what is accepted) </summary>
        public string Refusal;
        /// <summary> samples that carry no height (nodata) and are filled with the lowest height </summary>
        public long NoDataSamples;
        public bool Ok => Store != null;
    }

    /// <summary>
    /// Loads NRW DGM1 GeoTIFF tiles (1000 x 1000 samples, 1 m cells, one float band, UTM 32 coordinates aligned to the 1 km grid) with
    /// <see cref="GeoTiffReader"/> into a <see cref="DgmTileStore"/>. No WPF or DirectX: the window only calls this and shows the message.
    /// Several files must form a full rectangle of tiles. Every refusal is one message; nothing throws on bad input.
    /// </summary>
    public static class DgmGeoTiffImport
    {
        /// <summary> a file above this size is refused before it is read (a 1000 x 1000 float tile is about 4 MB, deflate-compressed less) </summary>
        public const long MaxFileBytes = 64L * 1024 * 1024;
        /// <summary> the most tiles in one block (about 2 MB packed each, plus the unpacked floats while loading) </summary>
        public const int MaxTiles = 100;

        const string Accepted = "Accepted: NRW DGM1 GeoTIFF tiles (1000 x 1000 samples, 1 m cells, one 32 or 64 bit float band, classic TIFF, uncompressed or deflate, UTM 32 on the 1 km grid).";

        public static DgmGeoTiffImportResult LoadFiles(IReadOnlyList<string> paths)
        {
            if (paths == null || paths.Count == 0) return Refuse("No file selected.");
            var items = new List<(string, byte[])>(paths.Count);
            foreach (string p in paths) {
                string name = Path.GetFileName(p ?? "");
                try {
                    long len = new FileInfo(p).Length;
                    if (len > MaxFileBytes)
                        return Refuse($"{name}: the file is {len / (1024.0 * 1024.0):F0} MiB, more than the {MaxFileBytes / (1024 * 1024)} MiB the GeoTIFF reader accepts. " + Accepted);
                    items.Add((name, File.ReadAllBytes(p)));
                } catch (Exception e) when (e is IOException || e is UnauthorizedAccessException || e is ArgumentException || e is NotSupportedException) {
                    return Refuse($"{name}: the file cannot be read ({(e is FileNotFoundException || e is DirectoryNotFoundException ? "not found" : e is UnauthorizedAccessException ? "access denied" : "I/O error")}).");   // the exception text holds the full path: not shown
                }
            }
            return Load(items);
        }

        public static DgmGeoTiffImportResult Load(IReadOnlyList<(string Name, byte[] Bytes)> files)
        {
            if (files == null || files.Count == 0) return Refuse("No file selected.");
            if (files.Count > MaxTiles) return Refuse($"{files.Count} files selected; at most {MaxTiles} tiles are loaded at once.");

            var tiles = new Dictionary<(int e, int n), float[]>();
            var names = new Dictionary<(int e, int n), string>();
            long noData = 0;
            foreach (var (name, bytes) in files) {
                if (bytes == null || bytes.LongLength > MaxFileBytes)
                    return Refuse($"{name}: the file is larger than {MaxFileBytes / (1024 * 1024)} MiB. " + Accepted);
                var opt = new HeightGridReadOptions { MaxNodes = (long)DgmTileStore.TileSize * DgmTileStore.TileSize };
                HeightGridReadResult r = GeoTiffReader.Read(bytes, opt);
                if (r.Status != HeightGridStatus.Ok || r.Grid == null)
                    return Refuse($"{name}: {Describe(r.Status)}{(string.IsNullOrEmpty(r.Message) ? "" : " (" + r.Message + ")")}. " + Accepted);
                HeightGrid g = r.Grid;
                if (g.NX != DgmTileStore.TileSize || g.NY != DgmTileStore.TileSize)
                    return Refuse($"{name}: the raster is {g.NX} x {g.NY} samples, a DGM1 tile has {DgmTileStore.TileSize} x {DgmTileStore.TileSize}. " + Accepted);
                if (Math.Abs(g.CellSize - 1.0) > 1e-9)
                    return Refuse($"{name}: the cell size is {g.CellSize.ToString("R", CultureInfo.InvariantCulture)} m, a DGM1 tile has 1 m cells. " + Accepted);
                // node centres: the tile's south-west corner is half a cell west and south of node (0, 0)
                double e = (g.X0 - 0.5) / 1000.0, n = (g.Y0 - 0.5) / 1000.0;
                if (Math.Abs(e - Math.Round(e)) > 1e-6 || Math.Abs(n - Math.Round(n)) > 1e-6 || Math.Round(e) < 0 || Math.Round(n) < 0)
                    return Refuse($"{name}: the tile is not aligned to the 1 km grid (south-west corner {g.X0 - 0.5:F3} / {g.Y0 - 0.5:F3}). " + Accepted);
                var key = ((int)Math.Round(e), (int)Math.Round(n));
                if (tiles.ContainsKey(key))
                    return Refuse($"{name}: covers the same tile 32_{key.Item1}_{key.Item2} as {names[key]}.");
                int ts = DgmTileStore.TileSize;
                var raw = new float[ts * ts];
                for (int j = 0; j < ts; ++j) {
                    int dstRow = (ts - 1 - j) * ts;   // the store keeps the northern row first
                    for (int i = 0; i < ts; ++i) {
                        double z = g[i, j];
                        float f = (float)z;
                        if (!(f > -1000f && f < 9000f)) ++noData;   // NaN, infinite and implausible heights are no data
                        raw[dstRow + i] = f;
                    }
                }
                tiles[key] = raw;
                names[key] = name;
            }

            int e0 = tiles.Keys.Min(k => k.e), e1 = tiles.Keys.Max(k => k.e);
            int n0 = tiles.Keys.Min(k => k.n), n1 = tiles.Keys.Max(k => k.n);
            int tx = e1 - e0 + 1, ty = n1 - n0 + 1;
            if (tx * ty > MaxTiles) return Refuse($"The tiles span {tx} x {ty} km; at most {MaxTiles} tiles are loaded at once.");
            var missing = new List<string>();
            for (int n = n0; n <= n1; ++n)
                for (int e = e0; e <= e1; ++e)
                    if (!tiles.ContainsKey((e, n))) missing.Add($"32_{e}_{n}");
            if (missing.Count > 0)
                return Refuse($"The tiles do not form a full rectangle ({tx} x {ty} km); missing: {string.Join(", ", missing.Take(6))}{(missing.Count > 6 ? ", ..." : "")}.");
            if (noData == (long)tx * ty * DgmTileStore.TileSize * DgmTileStore.TileSize)
                return Refuse("The raster contains no valid elevation samples.");

            var ordered = new float[tx * ty][];
            for (int j = 0; j < ty; ++j)
                for (int i = 0; i < tx; ++i)
                    ordered[j * tx + i] = tiles[(e0 + i, n0 + j)];
            DgmTileStore store = DgmTileStore.FromRasterTiles(tx, ty, ordered, e0, n0,
                $"GeoTIFF DGM1 {tx} x {ty} km ({tx * ty} tile{(tx * ty == 1 ? "" : "s")}, 1.0 m native, SW corner 32_{e0}_{n0})");
            return new DgmGeoTiffImportResult { Store = store, NoDataSamples = noData };
        }

        static DgmGeoTiffImportResult Refuse(string msg) => new DgmGeoTiffImportResult { Refusal = msg };

        static string Describe(HeightGridStatus s)
        {
            switch (s) {
                case HeightGridStatus.TooLarge: return "the file is too large for one DGM1 tile";
                case HeightGridStatus.UnsupportedFormat: return "this TIFF variant is not supported (BigTIFF, compression, integer or multi-band samples, or a rotated transform)";
                case HeightGridStatus.NonSquareCells: return "the cells are not square";
                case HeightGridStatus.BadHeader: return "this is not a valid GeoTIFF";
                case HeightGridStatus.Truncated: return "the file is truncated";
                case HeightGridStatus.IoError: return "the file cannot be read";
                case HeightGridStatus.EmptyInput: return "the file holds no heights";
                default: return "the file cannot be read (" + s + ")";
            }
        }
    }
}
