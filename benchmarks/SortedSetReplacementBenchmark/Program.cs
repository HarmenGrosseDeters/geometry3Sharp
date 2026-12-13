// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using g3;
using gs;

/// <summary>
/// Timing of the operations whose SortedSet priority queues and ordered sets became binary heaps and bit arrays
/// (RemeshSizing.FromCurvature, MeshDiscCut, MeshGeodesicPath, Remesher with MaxDeviation / PreventSelfIntersections).
/// Procedural meshes; best of 5 runs; one line per case: name, milliseconds, a hash of the result (equal before and after).
/// Run it once on the base library and once on the changed one, on the same machine (see README.md).
/// </summary>
static class Program
{
    static DMesh3 Torus(double R, double r, int nu, int nv)
    {
        var mesh = new DMesh3();
        for (int i = 0; i < nu; ++i)
            for (int j = 0; j < nv; ++j) {
                double u = 2 * Math.PI * ((double)i / nu), v = 2 * Math.PI * ((double)j / nv);
                double rr = r * (1 + 0.15 * Math.Sin(3 * u) * Math.Cos(2 * v));
                mesh.AppendVertex(new Vector3d((R + rr * Math.Cos(v)) * Math.Cos(u), (R + rr * Math.Cos(v)) * Math.Sin(u), rr * Math.Sin(v)));
            }
        for (int i = 0; i < nu; ++i)
            for (int j = 0; j < nv; ++j) {
                int i1 = (i + 1) % nu, j1 = (j + 1) % nv;
                int a = i * nv + j, b = i1 * nv + j, c = i1 * nv + j1, d = i * nv + j1;
                mesh.AppendTriangle(a, b, c);
                mesh.AppendTriangle(a, c, d);
            }
        return mesh;
    }

    static DMesh3 Grid(int n)
    {
        var m = new DMesh3();
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i) {
                double x = (double)i / (n - 1), y = (double)j / (n - 1);
                m.AppendVertex(new Vector3d(x, y, 0.1 * Math.Sin(7 * x) * Math.Cos(5 * y)));
            }
        for (int j = 0; j + 1 < n; ++j)
            for (int i = 0; i + 1 < n; ++i) {
                int a = j * n + i, b = a + 1, c = a + n + 1, d = a + n;
                if (((i + j) & 1) == 0) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
                else { m.AppendTriangle(a, b, d); m.AppendTriangle(b, c, d); }
            }
        return m;
    }

    static ulong H(ulong h, ulong x) { return (h ^ x) * 1099511628211UL; }
    static ulong Bits(double d) { return (ulong)BitConverter.DoubleToInt64Bits(d); }

    static ulong HashMesh(DMesh3 m)
    {
        ulong h = 14695981039346656037UL;
        foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); h = H(H(H(h, Bits(p.x)), Bits(p.y)), Bits(p.z)); }
        foreach (int t in m.TriangleIndices()) { Index3i x = m.GetTriangle(t); h = H(H(H(h, (ulong)(uint)x.a), (ulong)(uint)x.b), (ulong)(uint)x.c); }
        return h;
    }

    static void Run(string name, Func<ulong> f)
    {
        f();        // warm-up
        double best = double.MaxValue; ulong hash = 0;
        for (int k = 0; k < 5; ++k) {
            var sw = Stopwatch.StartNew();
            hash = f();
            best = Math.Min(best, sw.Elapsed.TotalMilliseconds);
        }
        Console.WriteLine("{0,-44} {1,10:F1} ms  hash {2:x16}", name, best, hash);
    }

    static int Main(string[] args)
    {
        DMesh3 torus = Torus(2, 0.7, 300, 120);        // 36k vertices
        DMesh3 grid = Grid(200);                        // 40k vertices
        Run("FromCurvature torus 36k vertices", () => {
            var f = RemeshSizing.FromCurvature(torus, 0.002);
            ulong h = 1469598103934665603UL;
            foreach (int v in torus.VertexIndices()) h = H(h, Bits(f(torus.GetVertex(v))));
            return h;
        });
        Run("MeshDiscCut torus 36k vertices", () => {
            var cut = new MeshDiscCut(torus);
            cut.Compute();
            return HashMesh(cut.CutMesh) ^ Bits(cut.SeamLength);
        });
        Run("MeshDiscCut grid 40k vertices (FeatureWeight 1)", () => {
            var cut = new MeshDiscCut(grid) { FeatureWeight = 1 };
            cut.Compute();
            return HashMesh(cut.CutMesh) ^ Bits(cut.SeamLength);
        });
        Run("MeshGeodesicPath one long path, grid 40k", () => {
            var gp = new MeshGeodesicPath(grid);
            gp.Compute(0, grid.MaxVertexID - 1);
            return Bits(gp.Length);
        });
        Run("MeshGeodesicPath 20 short legs, grid 40k", () => {
            var gp = new MeshGeodesicPath(grid);
            ulong h = 1469598103934665603UL;
            for (int k = 0; k < 20; ++k) {
                int a = 1000 + 97 * k, b = a + 3 + (k % 5) * 201;
                gp.Compute(a, b);
                h = H(h, Bits(gp.Length));
            }
            return h;
        });
        Run("Remesher MaxDeviation, grid 40k, 2 passes", () => {
            DMesh3 m = new DMesh3(grid);
            var r = new Remesher(m) { MinTriangleQuality = 0, PreventSelfIntersections = false, SmoothSpeedT = 1.0, MaxDeviation = 1e-4, EnableParallelSmooth = false, EnableParallelProjection = false };
            r.SetTargetEdgeLength(0.006);
            r.BasicRemeshPass(); r.BasicRemeshPass();
            return HashMesh(m);
        });
        Run("Remesher PreventSelfIntersections, grid 10k, 2 passes", () => {
            DMesh3 m = Grid(100);
            var r = new Remesher(m) { MinTriangleQuality = 0, SmoothSpeedT = 1.0, PreventSelfIntersections = true, EnableParallelSmooth = false, EnableParallelProjection = false };
            r.SetTargetEdgeLength(0.012);
            r.BasicRemeshPass(); r.BasicRemeshPass();
            return HashMesh(m);
        });
        return 0;
    }
}
