using System;
using System.Collections.Generic;
using System.Linq;
using g3;

// V2 of lever S2 (docs/internal/design/PLANAR_SIMPLIFY_REGIONS.md section 9): the simplify phase of ExactMeshBoolean with the kernel ears,
// SimplifyKernelEars = true (the default) against the ear clip (false, the code before V2), both followed by the same local Lawson pass,
// in one process, alternating, on the fan-cap unions of #2257 (a fan-capped cylinder of n wedges and a ball on the top hub).
//   dotnet run --project benchmarks/BooleanComparison -c Release -- simplify-ab [n,n,...] [reps]
static class SimplifyAB
{
    static DMesh3 FanCylinder(int n)
    {
        var m = new DMesh3();
        int bc = m.AppendVertex(new Vector3d(0, 0, 0)), tc = m.AppendVertex(new Vector3d(0, 0, 10));
        var lo = new int[n];
        var hi = new int[n];
        for (int i = 0; i < n; ++i) {
            double a = 2 * Math.PI * i / n;
            lo[i] = m.AppendVertex(new Vector3d(50 * Math.Cos(a), 50 * Math.Sin(a), 0));
            hi[i] = m.AppendVertex(new Vector3d(50 * Math.Cos(a), 50 * Math.Sin(a), 10));
        }
        for (int i = 0; i < n; ++i) {
            int j = (i + 1) % n;
            m.AppendTriangle(lo[i], hi[j], hi[i]); m.AppendTriangle(lo[i], lo[j], hi[j]);
            m.AppendTriangle(tc, hi[i], hi[j]); m.AppendTriangle(bc, lo[j], lo[i]);
        }
        return m;
    }

    public static int Run(string[] args)
    {
        int[] sizes = args.Length > 0 ? args[0].Split(',').Select(int.Parse).ToArray() : new[] { 4000, 16000 };
        int reps = args.Length > 1 ? int.Parse(args[1]) : 3;
        DMesh3 ball = new Sphere3Generator_NormalizedCube() { Radius = 6, EdgeVertices = 4 }.Generate().MakeDMesh();
        MeshTransforms.Translate(ball, new Vector3d(0, 0, 10));
        Console.WriteLine("| fan cap triangles | run | ear clip: simplify ms | V2: simplify ms | removed (both) | result triangles (both) |");
        Console.WriteLine("|---:|---:|---:|---:|---:|---:|");
        foreach (int n in sizes) {
            DMesh3 cyl = FanCylinder(n);
            for (int run = 0; run < reps; ++run) {
                var ms = new long[2];
                var removed = new int[2];
                var tris = new int[2];
                foreach (int v2 in new[] { 0, 1 }) {
                    var b = new ExactMeshBoolean(cyl, ball, ExactMeshBoolean.Operations.Union) { SimplifyKernelEars = v2 == 1 };
                    if (b.Compute() == false) {
                        Console.Error.WriteLine("failed: " + b.Error);
                        return 1;
                    }
                    if (v2 == 1 && b.SimplifyKernelFallbacks != 0) {
                        Console.Error.WriteLine("kernel ear fallbacks: " + b.SimplifyKernelFallbacks);
                        return 1;
                    }
                    ms[v2] = b.PhaseMilliseconds["simplify"];
                    removed[v2] = b.RemovedVertices;
                    tris[v2] = b.Result.TriangleCount;
                }
                if (removed[0] != removed[1] || tris[0] != tris[1]) {
                    Console.Error.WriteLine("removals or triangle counts differ");
                    return 1;
                }
                Console.WriteLine($"| {4 * n} | {run + 1} | {ms[0]} | {ms[1]} | {removed[1]} | {tris[1]} |");
            }
        }
        return 0;
    }
}
