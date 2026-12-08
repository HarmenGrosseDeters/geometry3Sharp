// Procedural benchmark for #2142 lever 2a (certified empty-rest solid-angle cover + component-box sampling).
// Usage: dotnet run -c Release --project benchmarks/MeshRepairBenchmark -- --empty-rest-bench [--reps 3]
// Runs PlateScene(17, 18, 20, 32) (whole repair, full cluster repair, VolumeIoUAtLeast self & blob),
// dense volume checks (CubeGrid100_half, DenseSphere_closed, DenseSphere_open) with Wilson 4-sigma intervals,
// and a 20,000-triangle soup guard (sample_region + VolumeIoU). Uses only APIs present on master so the
// exact same harness runs before and after lever 2a.
using System;
using System.Diagnostics;
using System.Globalization;
using g3;
using gs;

namespace MeshRepairBenchmark
{
    internal static class EmptyRestBench
    {
        static DMesh3 PlatePart(int seed, Vector3d at)
        {
            var rnd = new Random(seed);
            var m = new DMesh3();
            for (int i = 0; i < 4; ++i) {
                var c = new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble());
                var e = new Vector3d(0.3 + 0.2 * rnd.NextDouble(), 0.02 + 0.03 * rnd.NextDouble(), 0.3);
                var b = new TrivialBox3Generator { Box = new Box3d(c, e) }.Generate().MakeDMesh();
                var axis = new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5).Normalized;
                MeshTransforms.Rotate(b, c, Quaterniond.AxisAngleD(axis, 360 * rnd.NextDouble()));
                if (i == 0)
                    b.RemoveTriangle(3, true, false);
                MeshTransforms.Translate(b, at);
                MeshEditor.Append(m, b);
            }
            return m;
        }

        static DMesh3 PlateScene(int parts)
        {
            var m = new DMesh3();
            for (int p = 0; p < parts; ++p)
                MeshEditor.Append(m, PlatePart(100 + p, new Vector3d(40 * p, 0, 0)));
            return m;
        }

        static DMesh3 Blobs(int parts, double g)
        {
            var m = new DMesh3();
            for (int p = 0; p < parts; ++p) {
                AxisAlignedBox3d b = MeshRepairMetrics.TriangleBounds(PlatePart(100 + p, new Vector3d(40 * p, 0, 0)));
                b.Expand(g);
                MeshEditor.Append(m, new TrivialBox3Generator { Box = new Box3d(b) }.Generate().MakeDMesh());
            }
            return m;
        }

        static DMesh3 Cube(Vector3d c, double h)
        {
            return new TrivialBox3Generator { Box = new Box3d(c, new Vector3d(h, h, h)) }.Generate().MakeDMesh();
        }

        static DMesh3 CubeGrid(int n, double h, double pitch, Func<int, bool> keep)
        {
            var m = new DMesh3();
            for (int i = 0; i < n * n; ++i)
                if (keep == null || keep(i))
                    MeshEditor.Append(m, Cube(new Vector3d(pitch * (i % n), pitch * (i / n), 0), h));
            return m;
        }

        static DMesh3 Soup(int count)
        {
            var rnd = new Random(42);
            var m = new DMesh3();
            for (int i = 0; i < count; ++i) {
                var p = new Vector3d(rnd.NextDouble() * 10.0, rnd.NextDouble() * 10.0, rnd.NextDouble() * 10.0);
                int a = m.AppendVertex(p);
                int b = m.AppendVertex(p + new Vector3d(0.05, 0, 0));
                int c = m.AppendVertex(p + new Vector3d(0, 0.05, 0));
                m.AppendTriangle(a, b, c);
            }
            return m;
        }

        static double BestMs(int reps, Action action)
        {
            action(); // JIT warm-up
            double best = double.MaxValue;
            for (int r = 0; r < reps; ++r) {
                var sw = Stopwatch.StartNew();
                action();
                sw.Stop();
                if (sw.Elapsed.TotalMilliseconds < best)
                    best = sw.Elapsed.TotalMilliseconds;
            }
            return best;
        }

        public static int Run(string[] args)
        {
            int reps = 3;
            for (int i = 0; i + 1 < args.Length; ++i)
                if (args[i] == "--reps")
                    reps = Math.Max(1, int.Parse(args[i + 1], CultureInfo.InvariantCulture));

            Console.WriteLine("| case | metric | ms (best of " + reps + ") | samples | verdict | IoU | 4s interval | notes |");
            Console.WriteLine("|---|---|---:|---:|---|---:|---|---|");

            foreach (int n in new[] { 17, 18, 20, 32 }) {
                DMesh3 scene = PlateScene(n);
                DMesh3 copy = new DMesh3(scene);
                DMesh3 blob = Blobs(n, 0.5);

                // Whole repair (NoClusterRepair; matches VolumeIoUSparseSceneTests.FarApartPlates_TheRepairDoesNotAcceptTheBlob)
                bool wholeOk = false;
                long wholeVolMs = 0;
                double wholeMs = BestMs(reps, () => {
                    var rep = new MeshRobustRepair(new DMesh3(scene)) { ExactResolve = false, SolidifyResolution = 16, MeasureResultVolumeIoU = true, NoClusterRepair = true };
                    wholeOk = rep.Apply();
                    rep.PhaseMilliseconds.TryGetValue("volume", out wholeVolMs);
                });
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                    "| PlateScene({0}) | whole repair | {1:F1} | - | {2} | - | - | vol {3} ms |",
                    n, wholeMs, wholeOk ? "ok" : "refused", wholeVolMs));

                // Full repair (with clusters)
                bool fullOk = false;
                string fullNotes = "";
                double fullIoU = double.NaN;
                double fullMs = BestMs(reps, () => {
                    var rep = new MeshRobustRepair(new DMesh3(scene)) { ExactResolve = false, SolidifyResolution = 16, MeasureResultVolumeIoU = true };
                    fullOk = rep.Apply();
                    fullIoU = rep.ResultVolumeIoU;
                    fullNotes = fullOk
                        ? string.Format(CultureInfo.InvariantCulture, "{0}, clusters={1}", rep.ResultPath, rep.ClusterCount)
                        : string.Format(CultureInfo.InvariantCulture, "stop={0}", rep.ClusterStop);
                });
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                    "| PlateScene({0}) | full repair | {1:F1} | - | {2} | {3:F4} | - | {4} |",
                    n, fullMs, fullOk ? "ok" : "refused", fullIoU, fullNotes));

                // Direct VolumeIoUAtLeast self & blob
                var inRef = new MeshRepairMetrics.SolidReference(scene);
                var copyRef = MeshRepairMetrics.SolidReference.Unoriented(copy);
                var blobRef = MeshRepairMetrics.SolidReference.Unoriented(blob);

                bool selfOk = false; double selfIoU = 0; MeshRepairMetrics.VolumeCheckStats selfSt = null;
                double selfMs = BestMs(reps, () => {
                    selfSt = new MeshRepairMetrics.VolumeCheckStats();
                    selfOk = MeshRepairMetrics.VolumeIoUAtLeast(inRef, copyRef, 0.99, out selfIoU, stats: selfSt, useCells: false);
                });
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                    "| PlateScene({0}) | VolumeIoUAtLeast self | {1:F1} | {2} | {3} | {4:F4} | [{5:F4}, {6:F4}] | - |",
                    n, selfMs, selfSt.Samples, selfOk, selfIoU, selfSt.IoULow, selfSt.IoUHigh));

                bool blobOk = false; double blobIoU = 0; MeshRepairMetrics.VolumeCheckStats blobSt = null;
                double blobMs = BestMs(reps, () => {
                    blobSt = new MeshRepairMetrics.VolumeCheckStats();
                    blobOk = MeshRepairMetrics.VolumeIoUAtLeast(inRef, blobRef, 0.99, out blobIoU, stats: blobSt, useCells: false);
                });
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                    "| PlateScene({0}) | VolumeIoUAtLeast blob | {1:F1} | {2} | {3} | {4:F4} | [{5:F4}, {6:F4}] | - |",
                    n, blobMs, blobSt.Samples, blobOk, blobIoU, blobSt.IoULow, blobSt.IoUHigh));
            }

            // Dense cases
            RunDense("CubeGrid100_half", CubeGrid(10, 0.4, 1.0, null), CubeGrid(10, 0.4, 1.0, i => i < 50), reps);

            DMesh3 sphA = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 16 }.Generate().MakeDMesh();
            DMesh3 sphB = new DMesh3(sphA);
            MeshTransforms.Translate(sphB, new Vector3d(0.05, 0, 0));
            RunDense("DenseSphere_closed", sphA, sphB, reps);

            DMesh3 sphOpen = new DMesh3(sphA);
            sphOpen.RemoveTriangle(0, true, false);
            RunDense("DenseSphere_open", sphOpen, sphB, reps);

            // 20,000-triangle soup guard
            DMesh3 soup = Soup(20000);
            MeshRepairMetrics.SampleRegion soupReg = null;
            double regMs = BestMs(reps, () => { soupReg = MeshRepairMetrics.sample_region(soup, soup); });
            double soupIoU = double.NaN;
            double viouMs = BestMs(reps, () => { soupIoU = MeshRepairMetrics.VolumeIoU(soup, soup, out _, out _); });
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "| Soup20k | sample_region | {0:F1} | - | WholeBox={1} | - | - | 20,000 disjoint tris |",
                regMs, soupReg.WholeBox));
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "| Soup20k | VolumeIoU | {0:F1} | - | NaN={1} | {2:F4} | - | 20,000 disjoint tris |",
                viouMs, double.IsNaN(soupIoU), soupIoU));

            return 0;
        }

        static void RunDense(string name, DMesh3 a, DMesh3 b, int reps)
        {
            var refA = new MeshRepairMetrics.SolidReference(a);
            var refB = MeshRepairMetrics.SolidReference.Unoriented(b);
            bool ok = false; double iou = 0; MeshRepairMetrics.VolumeCheckStats st = null;
            double ms = BestMs(reps, () => {
                st = new MeshRepairMetrics.VolumeCheckStats();
                ok = MeshRepairMetrics.VolumeIoUAtLeast(refA, refB, 0.99, out iou, stats: st, useCells: false);
            });
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "| {0} | VolumeIoUAtLeast | {1:F1} | {2} | {3} | {4:F4} | [{5:F4}, {6:F4}] | union={7} |",
                name, ms, st.Samples, ok, iou, st.IoULow, st.IoUHigh, st.UnionSamples));
        }
    }
}
