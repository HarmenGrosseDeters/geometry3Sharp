using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Text.Json;
using System.Text.RegularExpressions;
using System.Threading;
using System.Threading.Tasks;

namespace LigniteDesktop
{
    // Surface textures of the demo: real aerial photos of untouched ground (NRW digital orthophotos, licence dl-de/zero-2.0)
    // and CC0 PBR colour maps (ambientCG) for dug, dumped and exposed material. Nothing is committed: both are downloaded at runtime
    // into the app-data cache (like the DGM tiles). This file has no UI and no GPU code, so the tests compile it as well.

    /// <summary> decodes a JPEG 2000 file into 8-bit RGB (row 0 = north); returns false on failure </summary>
    public delegate bool OrthoDecoder(byte[] data, out int width, out int height, out byte[] rgb);

    /// <summary> aerial photo tiles of a window of the DGM block: one RGBA tile (north-up, row 0 = north) per 1 km DGM tile; alpha 0 = no photo </summary>
    public sealed class OrthoMosaic
    {
        public int Tx0, Ty0, Nx, Ny;
        public int TexSize;
        /// <summary> index = (ty - Ty0) * Nx + (tx - Tx0), TexSize * TexSize * 4 bytes each </summary>
        public byte[][] Tiles;
        public int ValidTiles;
    }

    public static class OrthophotoStore
    {
        /// <summary> edge length in texels of one 1 km tile (about 1 m per texel) </summary>
        public const int TexSize = 1024;
        /// <summary> the photo covers at most this many tiles per side (centred on the DGM block): 8 x 8 x 4 MB + mips stays near 350 MB of video memory </summary>
        public const int MaxTilesPerSide = 8;
        public const string IndexUrl = "https://www.opengeodata.nrw.de/produkte/geobasis/lusat/akt/dop/dop_jp2_f10/index.json";
        public const string TileUrlBase = "https://www.opengeodata.nrw.de/produkte/geobasis/lusat/akt/dop/dop_jp2_f10/";
        /// <summary> how many halvings of the 10 cm resolution are decoded: 3 = 1250 px per km tile, about 0.8 m per pixel </summary>
        public const int Jp2Halvings = 3;
        /// <summary> a decoded tile outside this edge length is refused (a full 10 cm decode is 100 Mpx) </summary>
        public const int Jp2MinEdge = 600, Jp2MaxEdge = 3000;

        /// <summary>
        /// number of wavelet decomposition levels in the main header of a JPEG 2000 codestream (COD marker 0xFF52), or -1.
        /// The decoder option "res" counts from the smallest image (0) up to this number (the original), so the level to decode is levels - halvings.
        /// </summary>
        public static int Jp2DecompositionLevels(byte[] data)
        {
            if (data == null) return -1;
            // codestream start: SOC (FF4F) directly followed by SIZ (FF51); a JP2 file wraps it in boxes
            int p = -1;
            int scan = Math.Min(data.Length - 4, 1 << 16);
            for (int i = 0; i < scan; ++i)
                if (data[i] == 0xFF && data[i + 1] == 0x4F && data[i + 2] == 0xFF && data[i + 3] == 0x51) { p = i + 2; break; }
            if (p < 0) return -1;
            // walk the main header segments (marker, length incl. the length field) up to COD
            while (p + 4 <= data.Length) {
                if (data[p] != 0xFF) return -1;
                int marker = data[p + 1];
                if (marker == 0x90 || marker == 0x93) return -1;   // SOT / SOD: the main header ended without COD
                int len = (data[p + 2] << 8) | data[p + 3];
                if (marker == 0x52) {
                    if (len < 12 || p + 10 > data.Length) return -1;
                    int levels = data[p + 2 + 7];   // Lcod(2) Scod(1) progression(1) layers(2) mct(1), then the level count
                    return levels <= 32 ? levels : -1;
                }
                if (len < 2) return -1;
                p += 2 + len;
            }
            return -1;
        }

        public static string DefaultCacheDir =>
            Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "G3Lignite", "nrw_dop");

        /// <summary> the window of tiles that gets a photo: at most MaxTilesPerSide per side, centred in the block </summary>
        public static void Window(int tilesX, int tilesY, out int tx0, out int ty0, out int nx, out int ny)
        {
            nx = Math.Min(tilesX, MaxTilesPerSide);
            ny = Math.Min(tilesY, MaxTilesPerSide);
            tx0 = (tilesX - nx) / 2;
            ty0 = (tilesY - ny) / 2;
        }

        /// <summary> file name of a tile in the NRW index: dop10rgbi_32_{east km}_{north km}_1_nw_{year}.jp2 </summary>
        public static Dictionary<(int e, int n), string> ParseIndex(string indexJson)
        {
            var map = new Dictionary<(int, int), string>();
            if (string.IsNullOrEmpty(indexJson)) return map;
            foreach (Match m in Regex.Matches(indexJson, "\"name\"\\s*:\\s*\"(dop10rgbi_32_(\\d{3})_(\\d{4})_1_nw_\\d{4}\\.jp2)\"")) {
                int e = int.Parse(m.Groups[2].Value, CultureInfo.InvariantCulture);
                int n = int.Parse(m.Groups[3].Value, CultureInfo.InvariantCulture);
                // a newer flight year wins (names sort by year)
                if (!map.TryGetValue((e, n), out string old) || string.CompareOrdinal(m.Groups[1].Value, old) > 0)
                    map[(e, n)] = m.Groups[1].Value;
            }
            return map;
        }

        public static string CachePath(string cacheDir, int e, int n) => Path.Combine(cacheDir, $"dop_{e}_{n}_v1_{TexSize}.g3dop");
        /// <summary> a tile that failed to download or decode is not tried again for this long (the marker file is the cache path + ".fail") </summary>
        public static readonly TimeSpan RetryAfterFailure = TimeSpan.FromHours(24);

        static bool RecentlyFailed(string path)
        {
            try { return File.Exists(path + ".fail") && DateTime.UtcNow - File.GetLastWriteTimeUtc(path + ".fail") < RetryAfterFailure; }
            catch (Exception) { return false; }
        }

        /// <summary> bilinear resample of an 8-bit RGB image to TexSize^2 RGBA (alpha 255); pixel centres map onto pixel centres </summary>
        public static byte[] ToTile(byte[] rgb, int w, int h)
        {
            if (w < 2 || h < 2 || rgb == null || rgb.Length < w * h * 3) throw new ArgumentException("invalid image");
            var dst = new byte[TexSize * TexSize * 4];
            Parallel.For(0, TexSize, y => {
                double sy = (y + 0.5) * h / TexSize - 0.5;
                int y0 = Math.Clamp((int)Math.Floor(sy), 0, h - 1), y1 = Math.Min(y0 + 1, h - 1);
                double fy = Math.Clamp(sy - y0, 0, 1);
                for (int x = 0; x < TexSize; ++x) {
                    double sx = (x + 0.5) * w / TexSize - 0.5;
                    int x0 = Math.Clamp((int)Math.Floor(sx), 0, w - 1), x1 = Math.Min(x0 + 1, w - 1);
                    double fx = Math.Clamp(sx - x0, 0, 1);
                    int o = (y * TexSize + x) * 4;
                    for (int c = 0; c < 3; ++c) {
                        double a = rgb[(y0 * w + x0) * 3 + c] * (1 - fx) + rgb[(y0 * w + x1) * 3 + c] * fx;
                        double b = rgb[(y1 * w + x0) * 3 + c] * (1 - fx) + rgb[(y1 * w + x1) * 3 + c] * fx;
                        dst[o + c] = (byte)Math.Clamp((int)Math.Round(a * (1 - fy) + b * fy), 0, 255);
                    }
                    dst[o + 3] = 255;
                }
            });
            return dst;
        }

        static void SaveTile(string path, byte[] rgba)
        {
            string tmp = path + "." + Guid.NewGuid().ToString("N") + ".tmp";   // unique: two app instances never share a temp file
            try {
                using (var fs = File.Create(tmp))
                using (var gz = new GZipStream(fs, CompressionLevel.Fastest))
                    gz.Write(rgba, 0, rgba.Length);
                File.Move(tmp, path, true);
            } finally { try { if (File.Exists(tmp)) File.Delete(tmp); } catch (Exception) { } }
        }

        static byte[] TryLoadTile(string path)
        {
            if (!File.Exists(path)) return null;
            try {
                var buf = new byte[TexSize * TexSize * 4];
                using var fs = File.OpenRead(path);
                using var gz = new GZipStream(fs, CompressionMode.Decompress);
                int got = 0, r;
                while (got < buf.Length && (r = gz.Read(buf, got, buf.Length - got)) > 0) got += r;
                if (got != buf.Length || gz.ReadByte() != -1) return null;   // reading to the end checks the gzip CRC and refuses a wrong size
                return buf;
            } catch (Exception) { return null; }
        }

        /// <summary>
        /// loads the photo tiles of the window from the cache, else downloads and decodes them (a 1 km tile is about 33 MB as JPEG 2000; only the
        /// downsampled tile of about 3 MB is kept). Tiles that fail stay transparent, so the terrain falls back to the procedural colours there.
        /// <paramref name="download"/> returns the bytes of a URL (null: offline).
        /// </summary>
        public static async Task<OrthoMosaic> LoadAsync(double originEasting, double originNorthing, int tilesX, int tilesY, string cacheDir,
            OrthoDecoder decoder, Func<string, Task<byte[]>> download, Action<string> progress = null, int parallelism = 3)
        {
            Window(tilesX, tilesY, out int tx0, out int ty0, out int nx, out int ny);
            Directory.CreateDirectory(cacheDir);
            int e0 = (int)Math.Round(originEasting / 1000.0), n0 = (int)Math.Round(originNorthing / 1000.0);
            var mosaic = new OrthoMosaic { Tx0 = tx0, Ty0 = ty0, Nx = nx, Ny = ny, TexSize = TexSize, Tiles = new byte[nx * ny][] };

            // the index is needed only for tiles that are not cached
            Dictionary<(int e, int n), string> index = null;
            async Task<Dictionary<(int e, int n), string>> GetIndex()
            {
                if (index != null) return index;
                progress?.Invoke("Fetching NRW orthophoto index ...");
                byte[] b = null;
                try { b = await download(IndexUrl); } catch (Exception) { }
                index = ParseIndex(b == null ? null : System.Text.Encoding.UTF8.GetString(b));
                return index;
            }
            var indexLock = new SemaphoreSlim(1);

            var gate = new SemaphoreSlim(Math.Max(1, parallelism));
            int done = 0, total = nx * ny;
            var tasks = new List<Task>();
            for (int sy = 0; sy < ny; ++sy)
                for (int sx = 0; sx < nx; ++sx) {
                    int slot = sy * nx + sx;
                    int e = e0 + tx0 + sx, n = n0 + ty0 + sy;
                    tasks.Add(Task.Run(async () => {
                        await gate.WaitAsync();
                        try {
                            string path = CachePath(cacheDir, e, n);
                            byte[] tile = TryLoadTile(path);
                            if (tile == null && !RecentlyFailed(path)) {
                                string name;
                                await indexLock.WaitAsync();
                                try { name = (await GetIndex()).TryGetValue((e, n), out string nm) ? nm : null; } finally { indexLock.Release(); }
                                if (name != null) {
                                    byte[] jp2 = null;
                                    try { jp2 = await download(TileUrlBase + name); } catch (Exception) { }
                                    if (jp2 != null && decoder(jp2, out int w, out int h, out byte[] rgb)) {
                                        tile = ToTile(rgb, w, h);
                                        try { SaveTile(path, tile); } catch (Exception) { }
                                    }
                                }
                            }
                            if (tile == null) {
                                try { File.WriteAllText(path + ".fail", DateTime.UtcNow.ToString("o")); } catch (Exception) { }
                                tile = new byte[TexSize * TexSize * 4];   // alpha 0: no photo
                            }
                            mosaic.Tiles[slot] = tile;
                            if (tile[3] != 0) Interlocked.Increment(ref mosaic.ValidTiles);
                            int cur = Interlocked.Increment(ref done);
                            progress?.Invoke($"Aerial photo tiles: {cur}/{total} ...");
                        } finally { gate.Release(); }
                    }));
                }
            await Task.WhenAll(tasks);
            return mosaic;
        }
    }

    /// <summary> CC0 colour maps for the strata classes, as JPEG bytes, in the order of SurfaceMaterialStore.Slots </summary>
    public sealed class SurfaceMaterialSet
    {
        public string[] Names;
        public byte[][] Jpeg;      // null entry: not available, the shader keeps the procedural colour for that class
        public string[] Sources;   // "ambientCG assetId (CC0 1.0)" per slot, "" if missing
    }

    public static class SurfaceMaterialStore
    {
        /// <summary> slot = layer index in the shader (MatLayerForDepth in the terrain shader): the ambientCG search keywords tried in order </summary>
        public static readonly (string name, string[] keywords)[] Slots = {
            ("sand",   new[] { "sand" }),
            ("gravel", new[] { "gravel" }),
            ("soil",   new[] { "dirt", "ground" }),
            ("clay",   new[] { "clay", "rock" }),
            ("coal",   new[] { "coal", "charcoal", "asphalt" }),
        };

        public const string Licence = "CC0 1.0";
        const string ApiBase = "https://ambientcg.com/api/v2/full_json?type=Material&sort=Popular&limit=8&include=downloadData&q=";

        public static string DefaultCacheDir =>
            Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "G3Lignite", "materials");

        /// <summary> first asset of an ambientCG API answer with a 1K JPG zip: its id and download link (null if none) </summary>
        public static (string id, string url)? PickDownload(string json)
        {
            try {
                using var doc = JsonDocument.Parse(json);
                if (!doc.RootElement.TryGetProperty("foundAssets", out var assets) || assets.ValueKind != JsonValueKind.Array) return null;
                foreach (var a in assets.EnumerateArray()) {
                    if (!a.TryGetProperty("assetId", out var idEl) || idEl.ValueKind != JsonValueKind.String) continue;
                    string id = idEl.GetString();
                    if (!Regex.IsMatch(id, "^[A-Za-z0-9]+$")) continue;
                    if (!a.TryGetProperty("downloadFolders", out var f1) || !f1.TryGetProperty("default", out var f2)
                        || !f2.TryGetProperty("downloadFiletypeCategories", out var f3) || !f3.TryGetProperty("zip", out var f4)
                        || !f4.TryGetProperty("downloads", out var dls) || dls.ValueKind != JsonValueKind.Array) continue;
                    foreach (var d in dls.EnumerateArray()) {
                        if (d.TryGetProperty("attribute", out var at) && at.GetString() == "1K-JPG"
                            && d.TryGetProperty("downloadLink", out var lk) && lk.ValueKind == JsonValueKind.String) {
                            string url = lk.GetString();
                            if (url.StartsWith("https://ambientcg.com/", StringComparison.Ordinal)) return (id, url);
                        }
                    }
                }
            } catch (Exception) { }
            return null;
        }

        /// <summary> the colour map (name contains "Color") of a material zip; null if there is none </summary>
        public static byte[] ExtractColor(byte[] zip)
        {
            try {
                using var za = new ZipArchive(new MemoryStream(zip), ZipArchiveMode.Read);
                foreach (var e in za.Entries) {
                    if (!e.FullName.EndsWith(".jpg", StringComparison.OrdinalIgnoreCase) || e.FullName.IndexOf("_Color", StringComparison.OrdinalIgnoreCase) < 0) continue;
                    if (e.Length > 32 * 1024 * 1024) continue;
                    using var s = e.Open();
                    using var ms = new MemoryStream();
                    s.CopyTo(ms);
                    return ms.ToArray();
                }
            } catch (Exception) { }
            return null;
        }

        /// <summary> loads each slot from the cache, else searches ambientCG, downloads and caches the colour map with a source note. Missing slots stay null. </summary>
        public static async Task<SurfaceMaterialSet> LoadAsync(string cacheDir, Func<string, Task<byte[]>> download, Action<string> progress = null)
        {
            Directory.CreateDirectory(cacheDir);
            var set = new SurfaceMaterialSet { Names = new string[Slots.Length], Jpeg = new byte[Slots.Length][], Sources = new string[Slots.Length] };
            for (int i = 0; i < Slots.Length; ++i) {
                set.Names[i] = Slots[i].name;
                set.Sources[i] = "";
                string jpgPath = Path.Combine(cacheDir, Slots[i].name + "_color.jpg");
                string srcPath = Path.Combine(cacheDir, Slots[i].name + "_source.txt");
                if (File.Exists(jpgPath) && File.Exists(srcPath)) {
                    try {
                        set.Jpeg[i] = await File.ReadAllBytesAsync(jpgPath);
                        set.Sources[i] = (await File.ReadAllTextAsync(srcPath)).Trim();
                        continue;
                    } catch (Exception) { set.Jpeg[i] = null; }
                }
                foreach (string kw in Slots[i].keywords) {
                    try {
                        progress?.Invoke($"Looking up a CC0 {Slots[i].name} material ...");
                        byte[] api = await download(ApiBase + Uri.EscapeDataString(kw));
                        if (api == null) break;   // offline
                        var pick = PickDownload(System.Text.Encoding.UTF8.GetString(api));
                        if (pick == null) continue;
                        byte[] zip = await download(pick.Value.url);
                        byte[] color = zip == null ? null : ExtractColor(zip);
                        if (color == null) continue;
                        string src = $"ambientCG {pick.Value.id} ({Licence}), https://ambientcg.com/a/{pick.Value.id}";
                        string tmp = jpgPath + "." + Guid.NewGuid().ToString("N") + ".tmp";
                        await File.WriteAllBytesAsync(tmp, color);
                        File.Move(tmp, jpgPath, true);                 // the source note goes last: a jpg without it is not trusted
                        await File.WriteAllTextAsync(srcPath, src);
                        set.Jpeg[i] = color; set.Sources[i] = src;
                        break;
                    } catch (Exception) { }
                }
            }
            return set;
        }
    }
}
