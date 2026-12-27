// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Diagnostics;
using g3;

// Benchmark for MeshLayoutOptimizer (Forsyth 2006 post-transform vertex cache + first-use fetch remap)
// on procedural ~50k and ~200k triangle meshes in natural and deterministically shuffled triangle orders.
static class Program
{
    const int CacheSize = 32;
    const int Rounds = 3;

    static void Main(string[] args)
    {
        int[] edgeSizes = args.Length > 0 ? ParseSizes(args) : new[] { 65, 130 };
        Console.WriteLine("mesh,triangles,order,cache,before_acmr_lru,after_acmr_lru,before_atvr_lru,after_atvr_lru,before_acmr_fifo,after_acmr_fifo,median_ms,target_pass");

        bool allPassed = true;
        for (int i = 0; i < edgeSizes.Length; ++i) {
            int ev = edgeSizes[i];
            DMesh3 sphere = new Sphere3Generator_NormalizedCube {
                Radius = 1.0,
                EdgeVertices = ev
            }.Generate().MakeDMesh();

            int[] natural = ExtractIndices(sphere);
            int[] shuffled = (int[])natural.Clone();
            ShuffleTriangles(shuffled, 17 + ev);

            allPassed &= RunCase($"sphere_ev{ev}", sphere.MaxVertexID, natural, "natural");
            allPassed &= RunCase($"sphere_ev{ev}", sphere.MaxVertexID, shuffled, "shuffled");
        }

        if (!allPassed)
            Environment.ExitCode = 1;
    }

    static bool RunCase(string name, int vertexCount, int[] indices, string orderName)
    {
        int triCount = indices.Length / 3;
        VertexCacheStats before = MeshLayoutOptimizer.EvaluateVertexCache(indices, CacheSize);

        var opt = new MeshLayoutOptimizer {
            CacheSize = CacheSize,
            OptimizeVertexFetch = true
        };
        opt.SetIndices(indices, vertexCount);

        // Warm-up run.
        if (!opt.Compute() || opt.Status != MeshLayoutOptimizerStatus.Success)
            throw new InvalidOperationException($"Optimization failed on {name}/{orderName}: {opt.Error}");

        var times = new double[Rounds];
        for (int r = 0; r < Rounds; ++r) {
            var sw = Stopwatch.StartNew();
            if (!opt.Compute() || opt.Status != MeshLayoutOptimizerStatus.Success)
                throw new InvalidOperationException($"Optimization failed on {name}/{orderName}: {opt.Error}");
            sw.Stop();
            times[r] = sw.Elapsed.TotalMilliseconds;
        }
        Array.Sort(times);
        double medianMs = times[Rounds / 2];

        VertexCacheStats after = opt.AfterStats;
        bool pass = after.TriangleCount == triCount && after.AcmrLru < 0.75;
        Console.WriteLine(
            $"{name},{triCount},{orderName},{CacheSize}," +
            $"{before.AcmrLru:F4},{after.AcmrLru:F4}," +
            $"{before.AtvrLru:F4},{after.AtvrLru:F4}," +
            $"{before.AcmrFifo:F4},{after.AcmrFifo:F4}," +
            $"{medianMs:F2},{(pass ? "PASS" : "FAIL")}");
        return pass;
    }

    static int[] ExtractIndices(DMesh3 mesh)
    {
        var idx = new int[mesh.TriangleCount * 3];
        int p = 0;
        foreach (int tid in mesh.TriangleIndices()) {
            Index3i tv = mesh.GetTriangle(tid);
            idx[p++] = tv.a;
            idx[p++] = tv.b;
            idx[p++] = tv.c;
        }
        return idx;
    }

    static void ShuffleTriangles(int[] indices, int seed)
    {
        int triCount = indices.Length / 3;
        var rng = new Random(seed);
        for (int i = triCount - 1; i > 0; --i) {
            int j = rng.Next(i + 1);
            int bi = 3 * i;
            int bj = 3 * j;
            for (int k = 0; k < 3; ++k) {
                int tmp = indices[bi + k];
                indices[bi + k] = indices[bj + k];
                indices[bj + k] = tmp;
            }
        }
    }

    static int[] ParseSizes(string[] args)
    {
        string[] parts = args[0].Split(',', StringSplitOptions.RemoveEmptyEntries);
        if (parts.Length == 0)
            throw new ArgumentException("At least one positive EdgeVertices value is required.");
        var sizes = new int[parts.Length];
        for (int i = 0; i < parts.Length; ++i) {
            int val = int.Parse(parts[i], System.Globalization.CultureInfo.InvariantCulture);
            if (val <= 0)
                throw new ArgumentOutOfRangeException(nameof(args), $"EdgeVertices must be positive, got {val}.");
            sizes[i] = val;
        }
        return sizes;
    }
}
