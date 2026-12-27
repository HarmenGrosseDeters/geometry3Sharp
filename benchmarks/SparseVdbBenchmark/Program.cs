#nullable enable
using System;
using System.Diagnostics;
using g3;

namespace SparseVdbBenchmark
{
    internal static class Program
    {
        private static void Main(string[] args)
        {
            int[] resolutions = args.Length > 0 && int.TryParse(args[0], out int single)
                ? new[] { single }
                : new[] { 256, 512 };

            Console.WriteLine("SparseVoxelGrid<float> vs DenseGrid3f equivalent memory & timing benchmark");
            Console.WriteLine($"Runtime: {System.Runtime.InteropServices.RuntimeInformation.FrameworkDescription} | Cores: {Environment.ProcessorCount} | Base: bf7e8d92");
            Console.WriteLine("Note: sparse bytes report post-build retained tree memory (EstimatedMemoryBytes), not transient peak.");
            Console.WriteLine("========================================================================");

            // Warmup JIT paths before timing.
            DMesh3 warmMesh = BuildSphere(0.35, 8);
            SparseVoxelGrid<float> warmGrid = SparseMeshSdfBuilder.BuildFloat(
                warmMesh, 1.0 / 64.0, halfWidthVoxels: 3, origin: new Vector3d(-0.5, -0.5, -0.5), allowParallel: true);
            GC.KeepAlive(new SparseMarchingCubes { AllowParallel = true }.Extract(warmGrid));

            foreach (int n in resolutions) {
                RunCase("Sphere (r=0.35)", BuildSphere(0.35, 24), n, halfWidth: 3);
                RunCase("HollowBox (outer=0.76, inner=0.44)", BuildHollowBox(0.76, 0.44), n, halfWidth: 3);
            }
        }

        private static void RunCase(string name, DMesh3 mesh, int res, int halfWidth)
        {
            double voxelSize = 1.0 / res;
            var origin = new Vector3d(-0.5, -0.5, -0.5);
            long denseBytes = (long)res * res * res * sizeof(float);

            var swBuild = Stopwatch.StartNew();
            SparseVoxelGrid<float> grid = SparseMeshSdfBuilder.BuildFloat(
                mesh, voxelSize, halfWidthVoxels: halfWidth, origin: origin, allowParallel: true);
            swBuild.Stop();

            var mc = new SparseMarchingCubes { AllowParallel = true };
            var swMc = Stopwatch.StartNew();
            DMesh3 extracted = mc.Extract(grid);
            swMc.Stop();

            string cleanNoSi = gs.MeshRobustRepair.NotCleanReason(extracted, checkSelfIntersections: false);
            long sparseBytes = grid.EstimatedMemoryBytes;
            double ratio = (double)denseBytes / Math.Max(1L, sparseBytes);

            // Measure dense baseline only at <= 256^3 to avoid huge transient allocations on constrained runners;
            // report exact analytical DenseGrid3f byte count at 512^3 (512 MiB).
            string denseTime = "n/a (analytical 512 MiB)";
            if (res <= 256) {
                var swDense = Stopwatch.StartNew();
                var dense = new DenseGrid3f(res, res, res, (float)(halfWidth * voxelSize));
                swDense.Stop();
                denseTime = $"{swDense.Elapsed.TotalMilliseconds:F1} ms alloc";
                GC.KeepAlive(dense);
            }

            Console.WriteLine(
                $"{name,-36} | {res}^3 | " +
                $"dense={denseBytes / (1024.0 * 1024.0),6:F1} MiB ({denseTime}) | " +
                $"sparse={sparseBytes / (1024.0 * 1024.0),6:F2} MiB ({ratio,5:F1}x smaller) | " +
                $"leaves={grid.LeafCount,6} | build={swBuild.Elapsed.TotalMilliseconds,7:F1} ms | " +
                $"mc={swMc.Elapsed.TotalMilliseconds,6:F1} ms | tris={extracted.TriangleCount,8} | " +
                $"cleanNoSi={(cleanNoSi == "" ? "OK" : cleanNoSi)}");
        }

        private static DMesh3 BuildSphere(double radius, int edgeVertices)
        {
            return new Sphere3Generator_NormalizedCube {
                Radius = radius,
                EdgeVertices = edgeVertices
            }.Generate().MakeDMesh();
        }

        private static DMesh3 BuildHollowBox(double outerSize, double innerSize)
        {
            DMesh3 outer = new TrivialBox3Generator {
                Box = new Box3d(Vector3d.Zero, 0.5 * outerSize * Vector3d.One)
            }.Generate().MakeDMesh();
            DMesh3 inner = new TrivialBox3Generator {
                Box = new Box3d(Vector3d.Zero, 0.5 * innerSize * Vector3d.One)
            }.Generate().MakeDMesh();
            inner.ReverseOrientation();
            new MeshEditor(outer).AppendMesh(inner);
            return outer;
        }
    }
}
