using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Net.Http;
using System.Security.Cryptography;
using System.Text.Json;
using System.Threading.Tasks;
using g3;

namespace TerrainTilesBenchmark
{
    public sealed record TerrainSpec(
        string Name,
        string Description,
        int Epsg,
        double MinX,
        double MinY,
        int Size,
        bool RequireNoData = false);

    public sealed record TerrainManifestEntry(
        string Name,
        string Description,
        string Url,
        int Epsg,
        double X0,
        double Y0,
        double CellSize,
        int NX,
        int NY,
        int ValidNodes,
        int NoDataNodes,
        double MinZ,
        double MaxZ,
        double MeanAbsDz,
        long FileBytes,
        string Sha256,
        string Attribution);

    public static class UsgsFetcher
    {
        public const string Attribution =
            "Map services and data available from U.S. Geological Survey, National Geospatial Program (3DEP 1m DEM, U.S. Public Domain, 17 U.S.C. 105).";

        // 513 x 513 nodes => 512 x 512 cells => 4 x 4 tiles of TileSize = 128 cells.
        // We also fetch a 600 x 600 crop check or crop 513 -> 450 x 410 for uneven division checks.
        public const int DefaultSize = 513;

        public static readonly TerrainSpec[] Specs =
        {
            // Red River Valley near Grand Forks, MN/ND (NAD83 / UTM 14N)
            new("flat", "Red River Valley plain, MN/ND", 26914, 642000, 5302000, DefaultSize),
            // Blue Ridge Mountains near Asheville, NC (NAD83 / UTM 17N)
            new("hilly", "Blue Ridge hills, NC", 26917, 346000, 3926000, DefaultSize),
            // Yosemite Valley cliffs near El Capitan, CA (NAD83 / UTM 11N)
            new("steep", "Yosemite Valley cliffs, CA", 26911, 267500, 4180200, DefaultSize),
            // Maine rocky coast (NAD83 / UTM 19N) — real NoData ocean cells
            new("coast", "Maine coast with ocean NoData", 26919, 561000, 4911000, DefaultSize, RequireNoData: true),
            // San Francisco urban hills & embankments (NAD83 / UTM 10N)
            new("city", "San Francisco urban terrain, CA", 26910, 552000, 4182000, DefaultSize),
        };

        // Fallback coastal windows if the primary Maine box happens to be all land or all water.
        static readonly (string desc, int epsg, double minX, double minY)[] CoastCandidates =
        {
            ("Maine coast (Bar Harbor / Frenchman Bay)", 26919, 561000, 4911000),
            ("Maine coast (Acadia south shore)", 26919, 563000, 4908000),
            ("Maine coast (Mt Desert island edge)", 26919, 559000, 4909000),
            ("Maine coast (Winter Harbor)", 26919, 571000, 4915000),
            ("San Francisco Ocean Beach coast", 26910, 543000, 4178500),
            ("Seattle Puget Sound shoreline", 26910, 548000, 5271000),
        };

        public static string BuildUrl(int epsg, double minX, double minY, int size)
        {
            double maxX = minX + size;
            double maxY = minY + size;
            return string.Format(
                CultureInfo.InvariantCulture,
                "https://elevation.nationalmap.gov/arcgis/rest/services/3DEPElevation/ImageServer/exportImage" +
                "?bbox={0},{1},{2},{3}&bboxSR={4}&imageSR={4}&size={5},{5}&format=tiff&pixelType=F32&noData=-9999&f=image",
                minX, minY, maxX, maxY, epsg, size);
        }

        public static async Task<List<TerrainManifestEntry>> FetchAllAsync(string dataDir)
        {
            Directory.CreateDirectory(dataDir);
            string manifestPath = Path.Combine(dataDir, "manifest.json");
            using var http = new HttpClient { Timeout = TimeSpan.FromSeconds(120) };
            http.DefaultRequestHeaders.UserAgent.ParseAdd("geometry3Sharp-TerrainTilesBenchmark/1.0");

            var entries = new List<TerrainManifestEntry>();
            foreach (TerrainSpec spec in Specs)
            {
                string tifPath = Path.Combine(dataDir, spec.Name + ".tif");
                if (spec.RequireNoData && !File.Exists(tifPath))
                {
                    TerrainManifestEntry picked = await FetchCoastWithNoDataAsync(http, spec, tifPath);
                    entries.Add(picked);
                    continue;
                }

                string url = BuildUrl(spec.Epsg, spec.MinX, spec.MinY, spec.Size);
                if (!File.Exists(tifPath))
                {
                    Console.WriteLine($"Downloading {spec.Name} ({spec.Description})...");
                    await DownloadAsync(http, url, tifPath);
                }
                entries.Add(InspectTile(spec.Name, spec.Description, url, spec.Epsg, tifPath));
            }

            File.WriteAllText(manifestPath, JsonSerializer.Serialize(entries, new JsonSerializerOptions { WriteIndented = true }));
            return entries;
        }

        static async Task<TerrainManifestEntry> FetchCoastWithNoDataAsync(HttpClient http, TerrainSpec spec, string tifPath)
        {
            foreach (var cand in CoastCandidates)
            {
                string url = BuildUrl(cand.epsg, cand.minX, cand.minY, spec.Size);
                string tmp = tifPath + ".cand.tif";
                Console.WriteLine($"Probing coast candidate: {cand.desc}...");
                try
                {
                    await DownloadAsync(http, url, tmp);
                    var entry = InspectTile(spec.Name, cand.desc, url, cand.epsg, tmp);
                    double noDataFrac = (double)entry.NoDataNodes / (entry.NX * entry.NY);
                    Console.WriteLine($"  valid={entry.ValidNodes}, noData={entry.NoDataNodes} ({noDataFrac:P1}), z=[{entry.MinZ:F2}, {entry.MaxZ:F2}]");
                    if (noDataFrac >= 0.05 && noDataFrac <= 0.85 && entry.ValidNodes > 10000)
                    {
                        File.Move(tmp, tifPath, overwrite: true);
                        return entry;
                    }
                }
                catch (Exception ex)
                {
                    Console.WriteLine($"  candidate failed: {ex.Message}");
                }
                finally
                {
                    if (File.Exists(tmp)) File.Delete(tmp);
                }
            }
            throw new InvalidOperationException("No coast candidate contained between 5% and 85% genuine NoData pixels.");
        }

        static async Task DownloadAsync(HttpClient http, string url, string path)
        {
            string part = path + ".part";
            using HttpResponseMessage resp = await http.GetAsync(url);
            resp.EnsureSuccessStatusCode();
            byte[] bytes = await resp.Content.ReadAsByteArrayAsync();
            await File.WriteAllBytesAsync(part, bytes);
            File.Move(part, path, overwrite: true);
        }

        public static HeightGrid LoadGrid(string dataDir, string name)
        {
            string tifPath = Path.Combine(dataDir, name + ".tif");
            HeightGridReadResult res = HeightGridReader.ReadGeoTiffFile(tifPath, new HeightGridReadOptions
            {
                NoDataValue = -9999.0,
                MaxNodes = 1L << 24
            });
            if (!res.Ok)
                throw new InvalidOperationException($"Failed to read {tifPath}: {res.Status} {res.Message}");
            if (res.GeographicPositions)
                throw new InvalidOperationException($"{tifPath} has geographic coordinates instead of projected UTM meters.");
            return res.Grid;
        }

        static TerrainManifestEntry InspectTile(string name, string desc, string url, int epsg, string tifPath)
        {
            byte[] raw = File.ReadAllBytes(tifPath);
            string sha = Convert.ToHexString(SHA256.HashData(raw)).ToLowerInvariant();
            HeightGridReadResult res = HeightGridReader.ReadGeoTiff(raw, new HeightGridReadOptions
            {
                NoDataValue = -9999.0,
                MaxNodes = 1L << 24
            });
            if (!res.Ok)
                throw new InvalidOperationException($"GeoTiffReader failed for {name}: {res.Status} {res.Message}");
            if (res.GeographicPositions)
                throw new InvalidOperationException($"{name} has geographic positions (expected projected UTM meters).");

            HeightGrid g = res.Grid;
            // Some USGS coastal rasters encode ocean as exact 0.0 or -9999 or -3.4e38; report exact NaN count.
            int valid = 0, nodata = 0;
            double minZ = double.PositiveInfinity, maxZ = double.NegativeInfinity;
            double sumDz = 0; long cntDz = 0;
            for (int j = 0; j < g.NY; ++j)
            {
                for (int i = 0; i < g.NX; ++i)
                {
                    double z = g[i, j];
                    if (!HeightGrid.IsData(z) || z < -1000.0)
                    {
                        nodata++;
                        continue;
                    }
                    valid++;
                    if (z < minZ) minZ = z;
                    if (z > maxZ) maxZ = z;
                    if (i + 1 < g.NX && HeightGrid.IsData(g[i + 1, j]) && g[i + 1, j] >= -1000.0)
                    {
                        sumDz += Math.Abs(g[i + 1, j] - z);
                        cntDz++;
                    }
                    if (j + 1 < g.NY && HeightGrid.IsData(g[i, j + 1]) && g[i, j + 1] >= -1000.0)
                    {
                        sumDz += Math.Abs(g[i, j + 1] - z);
                        cntDz++;
                    }
                }
            }
            return new TerrainManifestEntry(
                name, desc, url, epsg, g.X0, g.Y0, g.CellSize, g.NX, g.NY,
                valid, nodata, valid > 0 ? minZ : double.NaN, valid > 0 ? maxZ : double.NaN,
                cntDz > 0 ? sumDz / cntDz : 0.0, raw.Length, sha, Attribution);
        }
    }
}
