using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text.Json;
using System.Threading.Tasks;
using g3;
using gs;

namespace TerrainTilesBenchmark
{
    public sealed record GridTinBaselineEntry(
        string Name,
        double Epsilon,
        string Status,
        int Vertices,
        int Triangles,
        double SurfaceError,
        double NodeError,
        int Rounds,
        int LockedCreases,
        double BuildSeconds,
        string MeshHash);

    internal static class Program
    {
        static async Task<int> Main(string[] args)
        {
            CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
            if (OperatingSystem.IsWindows() && Environment.ProcessorCount >= 2)
            {
                int half = Math.Max(1, Environment.ProcessorCount / 2);
                long mask = (1L << Math.Min(half, 62)) - 1;
                Process.GetCurrentProcess().ProcessorAffinity = (IntPtr)mask;
            }

            string mode = args.Length > 0 ? args[0] : "help";
            string dataDir = Path.GetFullPath(Path.Combine(AppContext.BaseDirectory, "..", "..", "..", "data"));
            string resultsDir = Path.GetFullPath(Path.Combine(AppContext.BaseDirectory, "..", "..", "..", "results"));
            Directory.CreateDirectory(dataDir);

            if (mode == "stage1")
                return Stage1Runner.Run(dataDir, resultsDir, includeBaselineVerify: true);

            if (mode == "diag")
            {
                Diagnose.Run(dataDir);
                return 0;
            }

            if (mode == "fetch")
            {
                var entries = await UsgsFetcher.FetchAllAsync(dataDir);
                Console.WriteLine();
                Console.WriteLine("Downloaded & verified 5 USGS 3DEP 1m GeoTIFF tiles:");
                foreach (var e in entries)
                {
                    Console.WriteLine($"  {e.Name,-6} EPSG:{e.Epsg} {e.NX}x{e.NY} cell={e.CellSize} valid={e.ValidNodes} nodata={e.NoDataNodes} " +
                        $"z=[{e.MinZ:F2}, {e.MaxZ:F2}] mean|dz|={e.MeanAbsDz:F3}m bytes={e.FileBytes} sha256={e.Sha256[..12]}...");
                }
                Console.WriteLine("Attribution: " + UsgsFetcher.Attribution);
                return 0;
            }

            if (mode == "baseline-save" || mode == "baseline-verify")
            {
                double[] epsList = { 0.1, 0.2, 0.4, 0.8 };
                string path = Path.Combine(dataDir, "baseline_gridtin.json");
                var results = new List<GridTinBaselineEntry>();
                foreach (var spec in UsgsFetcher.Specs)
                {
                    HeightGrid g = UsgsFetcher.LoadGrid(dataDir, spec.Name);
                    foreach (double eps in epsList)
                    {
                        var sw = Stopwatch.StartNew();
                        var tin = new TerrainGridTin { Grid = g, Epsilon = eps };
                        bool ok = tin.Compute();
                        sw.Stop();
                        if (!ok)
                            throw new InvalidOperationException($"TerrainGridTin failed on {spec.Name} eps={eps}: {tin.Status} {tin.Message}");
                        string hash = HashUtil.HashMesh(tin.Result).ToString("x16");
                        results.Add(new GridTinBaselineEntry(
                            spec.Name, eps, tin.Status.ToString(),
                            tin.Result.VertexCount, tin.Result.TriangleCount,
                            tin.SurfaceError, tin.NodeError, tin.Rounds, tin.LockedCreases,
                            sw.Elapsed.TotalSeconds, hash));
                        Console.WriteLine($"  {spec.Name,-6} eps={eps:F2} v={tin.Result.VertexCount,6} t={tin.Result.TriangleCount,6} " +
                            $"surf={tin.SurfaceError:F6} node={tin.NodeError:F6} r={tin.Rounds,2} lc={tin.LockedCreases,3} " +
                            $"t={sw.Elapsed.TotalSeconds:F2}s hash={hash}");
                    }
                }
                if (mode == "baseline-save")
                {
                    File.WriteAllText(path, JsonSerializer.Serialize(results, new JsonSerializerOptions { WriteIndented = true }));
                    Console.WriteLine($"Saved baseline hashes to {path}");
                }
                else
                {
                    var expected = JsonSerializer.Deserialize<List<GridTinBaselineEntry>>(File.ReadAllText(path));
                    if (expected.Count != results.Count)
                        throw new InvalidOperationException($"Baseline count mismatch: {expected.Count} vs {results.Count}");
                    int mismatches = 0;
                    for (int i = 0; i < expected.Count; ++i)
                    {
                        var a = expected[i];
                        var b = results[i];
                        bool eq = a.Name == b.Name && a.Epsilon == b.Epsilon && a.Status == b.Status &&
                                  a.Vertices == b.Vertices && a.Triangles == b.Triangles &&
                                  BitConverter.DoubleToInt64Bits(a.SurfaceError) == BitConverter.DoubleToInt64Bits(b.SurfaceError) &&
                                  BitConverter.DoubleToInt64Bits(a.NodeError) == BitConverter.DoubleToInt64Bits(b.NodeError) &&
                                  a.Rounds == b.Rounds && a.LockedCreases == b.LockedCreases &&
                                  a.MeshHash == b.MeshHash;
                        if (!eq)
                        {
                            Console.WriteLine($"MISMATCH {a.Name} eps={a.Epsilon}: {a.MeshHash} != {b.MeshHash}");
                            mismatches++;
                        }
                    }
                    Console.WriteLine($"Baseline parity check: {results.Count - mismatches}/{results.Count} bit-identical.");
                    return mismatches == 0 ? 0 : 1;
                }
                return 0;
            }

            Console.WriteLine("Usage: TerrainTilesBenchmark <fetch|baseline-save|baseline-verify>");
            return 1;
        }
    }
}
