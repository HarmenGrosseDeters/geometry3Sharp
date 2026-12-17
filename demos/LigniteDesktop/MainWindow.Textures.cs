using System.Windows;

namespace LigniteDesktop
{
    public partial class MainWindow
    {
        static readonly HttpClient TextureHttp = new HttpClient { Timeout = TimeSpan.FromMinutes(10) };

        static async Task<byte[]> TextureDownload(string url)
        {
            using var resp = await TextureHttp.GetAsync(url);
            return resp.IsSuccessStatusCode ? await resp.Content.ReadAsByteArrayAsync() : null;
        }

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
                Viewport.SetSurfaceMaterials(materials);
                int have = materials.Jpeg.Count(j => j != null);

                int photo = 0;
                if (store.OriginEasting > 0 && store.OriginNorthing > 0) {
                    var mosaic = await OrthophotoStore.LoadAsync(store.OriginEasting, store.OriginNorthing, store.TilesX, store.TilesY,
                        OrthophotoStore.DefaultCacheDir, Jp2Decoder.Decode, TextureDownload, say);
                    if (!ReferenceEquals(_store, store)) return;
                    Viewport.SetOrthophoto(mosaic);
                    photo = mosaic.ValidTiles;
                }
                Say($"Surface textures: {have}/{materials.Jpeg.Length} CC0 materials, {photo} aerial photo tiles.");
            } catch (Exception ex) {
                Say("Surface textures not loaded: " + ex.Message);
            }
        }
    }
}
