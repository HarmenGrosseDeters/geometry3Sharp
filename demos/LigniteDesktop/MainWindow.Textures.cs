using System.IO;
using System.Windows;
using System.Windows.Media;
using System.Windows.Media.Imaging;

namespace LigniteDesktop
{
    public partial class MainWindow
    {
        static readonly string[] AllowedTextureHosts = {
            "opengeodata.nrw.de",
            "api.openstreetmap.org",
            "ambientcg.com",
            "struffelproductions.com"
        };
        const long MaxTextureDownloadBytes = 80L * 1024L * 1024L;
        const long MaxOsmJsonBytes = 10L * 1024L * 1024L;
        SurfaceMaterialSet _cc0Materials;
        AerialMaterialExtractor.DerivedSet _aerialDerivedMaterials;

        static bool IsValidJsonPayload(string json)
        {
            if (string.IsNullOrWhiteSpace(json) || json.Length <= 500) return false;
            try {
                using var doc = System.Text.Json.JsonDocument.Parse(json);
                return doc.RootElement.ValueKind == System.Text.Json.JsonValueKind.Object;
            } catch {
                return false;
            }
        }

        static async Task<string> LoadOrDownloadOsmHambachJsonAsync()
        {
            string dir = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "G3Lignite", "osm");
            Directory.CreateDirectory(dir);
            string cachePath = Path.Combine(dir, "relation_2606647.json");
            if (File.Exists(cachePath)) {
                try {
                    if (new FileInfo(cachePath).Length <= MaxOsmJsonBytes) {
                        string cached = await File.ReadAllTextAsync(cachePath);
                        if (IsValidJsonPayload(cached)) return cached;
                    }
                    try { File.Delete(cachePath); } catch { }
                } catch (Exception) { }
            }
            try {
                byte[] bytes = await NrwGroundwaterCalibration.DownloadBytesSafeAsync(
                    new Uri("https://api.openstreetmap.org/api/0.6/relation/2606647/full.json"),
                    AllowedTextureHosts, MaxOsmJsonBytes);
                if (bytes != null && bytes.Length > 500) {
                    string json = System.Text.Encoding.UTF8.GetString(bytes);
                    if (IsValidJsonPayload(json)) {
                        string tmp = cachePath + "." + Guid.NewGuid().ToString("N") + ".tmp";
                        try {
                            await File.WriteAllTextAsync(tmp, json);
                            File.Move(tmp, cachePath, true);
                        } finally {
                            try { if (File.Exists(tmp)) File.Delete(tmp); } catch { }
                        }
                        return json;
                    }
                }
            } catch (Exception) { }
            return null;
        }

        static async Task<byte[]> TextureDownload(string url)
        {
            try {
                return await NrwGroundwaterCalibration.DownloadBytesSafeAsync(
                    new Uri(url), AllowedTextureHosts, MaxTextureDownloadBytes);
            } catch (Exception) {
                return null;
            }
        }

        static void SaveDerivedMaterialPngs(AerialMaterialExtractor.DerivedSet derived)
        {
            if (derived?.Rgba == null) return;
            try {
                string dir = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "G3Lignite", "materials_dop");
                Directory.CreateDirectory(dir);
                int s = derived.Size;
                for (int i = 0; i < derived.Rgba.Length; ++i) {
                    byte[] rgba = derived.Rgba[i];
                    if (rgba == null || rgba.Length != s * s * 4) continue;
                    var bgra = new byte[rgba.Length];
                    for (int p = 0; p < rgba.Length; p += 4) {
                        bgra[p] = rgba[p + 2]; bgra[p + 1] = rgba[p + 1]; bgra[p + 2] = rgba[p]; bgra[p + 3] = 255;
                    }
                    var bmp = BitmapSource.Create(s, s, 96, 96, PixelFormats.Bgra32, null, bgra, s * 4);
                    var enc = new PngBitmapEncoder();
                    enc.Frames.Add(BitmapFrame.Create(bmp));
                    using var fs = File.Create(Path.Combine(dir, derived.Names[i] + "_dop.png"));
                    enc.Save(fs);
                }
            } catch (Exception) { }
        }

        void ApplySelectedMaterialSource()
        {
            bool useAerial = DeriveMaterialsFromOrthoCheck?.IsChecked == true;
            if (useAerial && _aerialDerivedMaterials != null) {
                Viewport.SetSurfaceMaterialsRgba(_aerialDerivedMaterials.Rgba, _aerialDerivedMaterials.Size);
                Say("Material source: derived from NRW aerial photos (" + string.Join(", ", _aerialDerivedMaterials.Names) + ").");
            } else if (_cc0Materials != null) {
                Viewport.SetSurfaceMaterials(_cc0Materials);
                Say("Material source: CC0 ambientCG materials.");
            }
        }

        void MaterialSource_Changed(object sender, RoutedEventArgs e) => ApplySelectedMaterialSource();

        /// <summary>
        /// loads the aerial photo of the block (NRW DOP, tiles cached after the first run) and the CC0 material maps in the background; the terrain
        /// shows the procedural colours until they are there. Environment variable G3_LIGNITE_TEXTURES=0 skips all downloads.
        /// </summary>
        async Task LoadSurfaceTexturesAsync(DgmTileStore store)
        {
            if (Environment.GetEnvironmentVariable("G3_LIGNITE_TEXTURES") == "0") return;
            try {
                Action<string> say = msg => Dispatcher.BeginInvoke(() => { if (ReferenceEquals(_store, store)) Say(msg); });
                var materials = await SurfaceMaterialStore.LoadAsync(SurfaceMaterialStore.DefaultCacheDir, TextureDownload, say);
                if (!ReferenceEquals(_store, store)) return;
                _cc0Materials = materials;
                if (DeriveMaterialsFromOrthoCheck?.IsChecked != true)
                    Viewport.SetSurfaceMaterials(materials);
                int have = materials.Jpeg.Count(j => j != null);

                int photo = 0;
                double? osmFocusX = null, osmFocusY = null;
                if (store.OriginEasting > 0 && store.OriginNorthing > 0) {
                    try {
                        string osmJson = await LoadOrDownloadOsmHambachJsonAsync();
                        if (!ReferenceEquals(_store, store)) return;
                        if (!string.IsNullOrEmpty(osmJson)) {
                            var (mask, cx, cy, rings) = await Task.Run(() => {
                                var rList = OsmFootprints.LoadRelationOuterRings(osmJson, store.OriginEasting, store.OriginNorthing);
                                if (rList.Count == 0) return (null, double.NaN, double.NaN, rList);
                                double x0 = double.PositiveInfinity, x1 = double.NegativeInfinity, y0 = double.PositiveInfinity, y1 = double.NegativeInfinity;
                                foreach (var r in rList) foreach (var pt in r) {
                                    if (pt.X < x0) x0 = pt.X; if (pt.X > x1) x1 = pt.X;
                                    if (pt.Y < y0) y0 = pt.Y; if (pt.Y > y1) y1 = pt.Y;
                                }
                                byte[] m = OsmFootprints.RasterizeClipMask(rList, store.WidthMetres, store.HeightMetres, 1024, marginMetres: 250.0);
                                return (m, 0.5 * (x0 + x1), 0.5 * (y0 + y1), rList);
                            });
                            if (!ReferenceEquals(_store, store)) return;
                            if (mask != null && rings.Count > 0) {
                                _osmHambachRings = rings;
                                Viewport.SetTerrainClipMask(mask, 1024);
                                Viewport.ClipToOsmBoundary = ClipOsmCheck?.IsChecked == true;
                                if (store.TilesX > OrthophotoStore.MaxTilesPerSide || store.TilesY > OrthophotoStore.MaxTilesPerSide) {
                                    osmFocusX = cx; osmFocusY = cy;
                                }
                            }
                        }
                    } catch (Exception) { /* OSM clip mask is optional; keep loading aerial orthophotos */ }

                    var mosaic = await OrthophotoStore.LoadAsync(store.OriginEasting, store.OriginNorthing, store.TilesX, store.TilesY,
                        OrthophotoStore.DefaultCacheDir, Jp2Decoder.Decode, TextureDownload, say, parallelism: 6,
                        focusCenterX: osmFocusX, focusCenterY: osmFocusY);
                    if (!ReferenceEquals(_store, store)) return;
                    Viewport.SetOrthophoto(mosaic);
                    photo = mosaic.ValidTiles;
                    if (mosaic.ValidTiles > 0) {
                        var derived = await Task.Run(() => AerialMaterialExtractor.Extract(mosaic, (x, y) => store.SampleHeight(x, y), store.ZRef));
                        if (!ReferenceEquals(_store, store)) return;
                        _aerialDerivedMaterials = derived;
                        SaveDerivedMaterialPngs(derived);
                        if (DeriveMaterialsFromOrthoCheck?.IsChecked == true)
                            Viewport.SetSurfaceMaterialsRgba(derived.Rgba, derived.Size);
                    }
                }
                Say($"Surface textures: {have}/{materials.Jpeg.Length} CC0 materials, {photo} aerial photo tiles (aerial-derived materials ready).");
            } catch (Exception ex) {
                Say("Surface textures not loaded: " + ex.Message);
            }
        }
    }
}
