// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// The search for crossing pairs of a whole mesh, once through MeshRoundingRepair (without repairing) and once through MeshRepairMetrics
// (#4018, case 4: one search for both). Public members only, so the same code runs with an older library.
//   ... -- rounding [runs=5] [file=<mesh>] only=none
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using g3;
using gs;

static class RoundingSearch
{
    static DMesh3 Turned(DMesh3 m, double degrees)
    {
        MeshTransforms.Rotate(m, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, degrees));
        return m;
    }

    static DMesh3 Both(DMesh3 a, DMesh3 b) { MeshEditor.Append(a, b); return a; }

    static DMesh3 Ball(int k, double radius = 1) { return new Sphere3Generator_NormalizedCube { EdgeVertices = k, Radius = radius }.Generate().MakeDMesh(); }

    // a pipe with walls of long thin triangles
    static DMesh3 Pipe(int n)
    {
        var m = new DMesh3();
        for (int i = 0; i < n; ++i)
            for (int k = 0; k < 4; ++k) {
                double t = 2 * Math.PI * i / n, r = k == 0 || k == 3 ? 1 : 0.9;
                m.AppendVertex(new Vector3d(r * Math.Cos(t), r * Math.Sin(t), k < 2 ? 0 : 30));
            }
        for (int i = 0; i < n; ++i)
            for (int k = 0; k < 4; ++k) {
                int j = (i + 1) % n, l = (k + 1) % 4;
                m.AppendTriangle(4 * i + k, 4 * i + l, 4 * j + l);
                m.AppendTriangle(4 * i + k, 4 * j + l, 4 * j + k);
            }
        return m;
    }

    // a flat ring with two faces of thin triangles (or, open, one face of several rings)
    static DMesh3 Ring(int n, int rows, bool closed)
    {
        var m = new DMesh3();
        for (int k = 0; k <= rows - (closed ? 1 : 0); ++k)
            for (int i = 0; i < n; ++i) {
                double t = 2 * Math.PI * i / n, r = closed ? (k == 0 || k == 3 ? 1 : 0.5) : 0.2 + 0.8 * k / rows;
                m.AppendVertex(new Vector3d(r * Math.Cos(t), r * Math.Sin(t), closed && k >= 2 ? 0.1 : 0));
            }
        for (int k = 0; k < rows; ++k)
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n, l = closed ? (k + 1) % 4 : k + 1;
                m.AppendTriangle(k * n + i, l * n + j, k * n + j);
                m.AppendTriangle(k * n + i, l * n + i, l * n + j);
            }
        return m;
    }

    static DMesh3 Layers(int count, int k, int turned)
    {
        var m = new DMesh3();
        for (int i = 0; i < count; ++i)
            MeshEditor.Append(m, i == turned ? Turned(Ball(k, 1 - 1e-4 * i), 7) : Ball(k, 1 - 1e-4 * i));
        return m;
    }

    public static void Run(int runs, string file)
    {
        Console.WriteLine("| rounding search | triangles | rounding, ms | metrics, ms | pairs (rounding, metrics) |");
        Console.WriteLine("|---|---:|---:|---:|---|");
        if (string.IsNullOrEmpty(file) == false) {
            Case("file", StandardMeshReader.ReadMergedMesh(file), runs);
            return;
        }
        Case("ball", Ball(160), runs);
        Case("two crossing balls", Both(Ball(80), Turned(Ball(80, 1.01), 20)), runs);
        Case("turned pipe", Turned(Pipe(5000), 33), runs);
        DMesh3 beside = Ball(40);
        MeshTransforms.Translate(beside, new Vector3d(5, 0, 0));
        Case("turned pipe beside a ball", Both(Turned(Pipe(1500), 33), beside), runs);
        Case("two crossing turned pipes", Both(Turned(Pipe(3000), 33), Turned(Pipe(3000), 70)), runs);
        Case("close layers", Layers(24, 24, -1), runs);
        Case("close layers, one turned", Layers(24, 20, 7), runs);
        Case("washer", Ring(512, 4, true), runs);
        Case("large washer", Ring(6000, 4, true), runs);
        Case("large washer, turned", Turned(Ring(6000, 4, true), 33), runs);
        Case("open flat disk", Ring(6000, 4, false), runs);
        Case("open flat disk, turned", Turned(Ring(6000, 4, false), 33), runs);
    }

    static void Case(string name, DMesh3 mesh, int runs)
    {
        double rounding = double.MaxValue, metrics = double.MaxValue;
        int a = 0, b = 0;
        for (int run = 0; run <= runs; ++run) {     // (the first one warms up)
            var repair = new MeshRoundingRepair(new DMesh3(mesh)) { MaxPasses = 0, RemoveTinyComponents = false };
            var w = Stopwatch.StartNew();
            repair.Apply();
            double t = w.Elapsed.TotalMilliseconds;
            w.Restart();
            b = MeshRepairMetrics.SelfIntersections(mesh);
            double u = w.Elapsed.TotalMilliseconds;
            a = repair.InitialIntersections;
            if (run == 0) continue;
            rounding = Math.Min(rounding, t); metrics = Math.Min(metrics, u);
        }
        Console.WriteLine($"| {name} | {mesh.TriangleCount} | {rounding:F0} | {metrics:F0} | {a}, {b} |");
    }
}
