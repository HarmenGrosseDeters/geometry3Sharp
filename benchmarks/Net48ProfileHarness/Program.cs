using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Runtime.InteropServices;
using System.Text.Json;
using g3;
using gs;

namespace Net48ProfileHarness
{
    sealed class CaseResult
    {
        public string Name { get; set; }
        public string Group { get; set; }
        public int Calls { get; set; }
        public int Warmup { get; set; }
        public int Repeats { get; set; }
        public double MedianMs { get; set; }
        public double MinMs { get; set; }
        public double MaxMs { get; set; }
        public long MedianAllocBytes { get; set; }
        public string Hash { get; set; }
        public string Detail { get; set; }
    }

    sealed class RunReport
    {
        public string Runtime { get; set; }
        public string FrameworkDescription { get; set; }
        public string LibraryAssembly { get; set; }
        public string OS { get; set; }
        public int ProcessorCount { get; set; }
        public int KernelCalls { get; set; }
        public int Warmup { get; set; }
        public int Repeats { get; set; }
        public string BooleanOp { get; set; }
        public bool CenterOverlap { get; set; }
        public List<CaseResult> Results { get; set; } = new List<CaseResult>();
    }

    sealed class PairSpec
    {
        public string Label;
        public string PathA;
        public string PathB;
        public DMesh3 MeshA;
        public DMesh3 MeshB;
    }

    static class Program
    {
        public const ulong FnvOffset = 14695981039346656037UL;
        const ulong FnvPrime = 1099511628211UL;

        public static ulong Mix(ulong h, ulong value)
        {
            h ^= value;
            h *= FnvPrime;
            return h;
        }

        public static ulong MixDouble(ulong h, double value)
        {
            return Mix(h, (ulong)BitConverter.DoubleToInt64Bits(value));
        }

        static double Median(List<double> xs)
        {
            var sorted = xs.OrderBy(x => x).ToList();
            int n = sorted.Count;
            if (n == 0) return 0;
            return (n % 2 == 1) ? sorted[n / 2] : 0.5 * (sorted[n / 2 - 1] + sorted[n / 2]);
        }

        static long Median(List<long> xs)
        {
            var sorted = xs.OrderBy(x => x).ToList();
            int n = sorted.Count;
            if (n == 0) return 0;
            return (n % 2 == 1) ? sorted[n / 2] : (sorted[n / 2 - 1] + sorted[n / 2]) / 2;
        }

        static void PrintUsage()
        {
            Console.WriteLine("Net48ProfileHarness: net48 vs net10.0 timing & parity harness (no library changes).");
            Console.WriteLine("Usage:");
            Console.WriteLine("  Net48ProfileHarness [options] [--pair <meshA> <meshB>]... [mesh0 mesh1 ...]");
            Console.WriteLine("Options:");
            Console.WriteLine("  --pair <A> <B>       Add a mesh pair for ExactMeshBoolean (repeatable; 5 pairs typical).");
            Console.WriteLine("                       Even positional mesh paths are also paired sequentially.");
            Console.WriteLine("  --synthetic          Run 5 procedural solid pairs if no --pair / mesh files are given.");
            Console.WriteLine("  --op <op>            Exact boolean op: union (default), intersection, difference.");
            Console.WriteLine("  --raw-coords         Keep model coordinates as loaded (default: center both at origin and");
            Console.WriteLine("                       offset B by (0.15, 0.10, 0.05) * maxDim so arbitrary models overlap).");
            Console.WriteLine("  --warmup <N>         Warm-up runs per case (default: 2).");
            Console.WriteLine("  --repeats <N>        Timed repeats per case (default: 7; recommend >= 5).");
            Console.WriteLine("  --kernel-calls <N>   Shared call count for winding & BigInteger share cases (default: 20000).");
            Console.WriteLine("  --filter <substr>    Run only cases whose name contains <substr> (repeatable).");
            Console.WriteLine("  --out <path.json>    Save JSON report for comparison.");
            Console.WriteLine("  --compare <base.json> Compare timings (this/base) and hashes against a saved report.");
            Console.WriteLine("  --help               Show this help.");
        }

        static int Main(string[] args)
        {
            int warmup = 2;
            int repeats = 7;
            int kernelCalls = 20000;
            bool synthetic = false;
            bool centerOverlap = true;
            var op = ExactMeshBoolean.Operations.Union;
            string outPath = null;
            string comparePath = null;
            var filters = new List<string>();
            var pairs = new List<PairSpec>();
            var positionals = new List<string>();

            for (int i = 0; i < args.Length; ++i)
            {
                string a = args[i];
                switch (a)
                {
                    case "--help":
                    case "-h":
                        PrintUsage();
                        return 0;
                    case "--pair":
                        if (i + 2 >= args.Length) { Console.Error.WriteLine("--pair requires 2 paths."); return 2; }
                        pairs.Add(new PairSpec
                        {
                            PathA = args[++i],
                            PathB = args[++i],
                            Label = string.Format(CultureInfo.InvariantCulture, "exact-bool-{0}-{1}+{2}",
                                pairs.Count + 1, Path.GetFileNameWithoutExtension(args[i - 1]), Path.GetFileNameWithoutExtension(args[i]))
                        });
                        break;
                    case "--synthetic":
                        synthetic = true;
                        break;
                    case "--raw-coords":
                        centerOverlap = false;
                        break;
                    case "--op":
                        if (++i >= args.Length) { Console.Error.WriteLine("--op requires a value."); return 2; }
                        string opName = args[i].ToLowerInvariant();
                        if (opName == "union") op = ExactMeshBoolean.Operations.Union;
                        else if (opName == "intersection") op = ExactMeshBoolean.Operations.Intersection;
                        else if (opName == "difference") op = ExactMeshBoolean.Operations.Difference;
                        else { Console.Error.WriteLine("Unknown --op: " + args[i]); return 2; }
                        break;
                    case "--warmup":
                        if (++i >= args.Length || !int.TryParse(args[i], out warmup) || warmup < 0)
                        { Console.Error.WriteLine("Invalid --warmup."); return 2; }
                        break;
                    case "--repeats":
                        if (++i >= args.Length || !int.TryParse(args[i], out repeats) || repeats < 1)
                        { Console.Error.WriteLine("Invalid --repeats."); return 2; }
                        break;
                    case "--kernel-calls":
                        if (++i >= args.Length || !int.TryParse(args[i], out kernelCalls) || kernelCalls < 1)
                        { Console.Error.WriteLine("Invalid --kernel-calls."); return 2; }
                        break;
                    case "--filter":
                        if (++i >= args.Length) { Console.Error.WriteLine("--filter requires a value."); return 2; }
                        filters.Add(args[i]);
                        break;
                    case "--out":
                        if (++i >= args.Length) { Console.Error.WriteLine("--out requires a path."); return 2; }
                        outPath = args[i];
                        break;
                    case "--compare":
                        if (++i >= args.Length) { Console.Error.WriteLine("--compare requires a path."); return 2; }
                        comparePath = args[i];
                        break;
                    default:
                        if (a.StartsWith("-")) { Console.Error.WriteLine("Unknown option: " + a); return 2; }
                        positionals.Add(a);
                        break;
                }
            }

            if (positionals.Count > 0)
            {
                if (positionals.Count % 2 != 0)
                {
                    Console.Error.WriteLine("Positional model paths must be an even count (paired sequentially), or use --pair A B.");
                    return 2;
                }
                for (int i = 0; i < positionals.Count; i += 2)
                {
                    pairs.Add(new PairSpec
                    {
                        PathA = positionals[i],
                        PathB = positionals[i + 1],
                        Label = string.Format(CultureInfo.InvariantCulture, "exact-bool-{0}-{1}+{2}",
                            pairs.Count + 1, Path.GetFileNameWithoutExtension(positionals[i]), Path.GetFileNameWithoutExtension(positionals[i + 1]))
                    });
                }
            }

            if (repeats < 5)
                Console.Error.WriteLine("WARNING: repeats=" + repeats + " (< 5 recommended).");

            if (pairs.Count == 0 && synthetic)
                pairs.AddRange(BuildSyntheticPairs());

            // Pre-load file meshes outside timed loops so I/O does not contaminate boolean timings.
            foreach (PairSpec p in pairs)
            {
                if (p.MeshA == null)
                {
                    if (!File.Exists(p.PathA)) { Console.Error.WriteLine("Missing mesh file: " + p.PathA); return 2; }
                    if (!File.Exists(p.PathB)) { Console.Error.WriteLine("Missing mesh file: " + p.PathB); return 2; }
                    p.MeshA = StandardMeshReader.ReadMesh(p.PathA);
                    p.MeshB = StandardMeshReader.ReadMesh(p.PathB);
                    if (p.MeshA == null || p.MeshB == null)
                    {
                        Console.Error.WriteLine("Failed to read pair: " + p.PathA + " / " + p.PathB);
                        return 2;
                    }
                    if (centerOverlap)
                        PrepareCenteredOverlap(p.MeshA, p.MeshB);
                }
            }

            if (!RunCanary())
                return 1;

            var report = new RunReport
            {
#if NETFRAMEWORK
                Runtime = "net48",
#else
                Runtime = "net10.0",
#endif
                FrameworkDescription = RuntimeInformation.FrameworkDescription,
                LibraryAssembly = typeof(DMesh3).Assembly.Location,
                OS = RuntimeInformation.OSDescription,
                ProcessorCount = Environment.ProcessorCount,
                KernelCalls = kernelCalls,
                Warmup = warmup,
                Repeats = repeats,
                BooleanOp = op.ToString(),
                CenterOverlap = centerOverlap
            };

            bool Selected(string name) => filters.Count == 0 || filters.Any(f => name.IndexOf(f, StringComparison.OrdinalIgnoreCase) >= 0);

            var work = new List<(string Name, string Group, int Calls, Func<(string Hash, string Detail)> Run)>();

            // 1. MeshAutoRepairReportTests workload (split into Apply, HasSelfIntersections, VolumeIoU).
            if (Selected("repair-report-apply"))
                work.Add(("repair-report-apply", "repair-report", 6, RunRepairReportApply));
            if (Selected("repair-report-self-intersect"))
                work.Add(("repair-report-self-intersect", "repair-report", 5, RunRepairReportSelfIntersect));
            if (Selected("repair-report-volume-iou"))
                work.Add(("repair-report-volume-iou", "repair-report", 5, RunRepairReportVolumeIoU));

            // 2. DMesh3PropertyTests workload (open + closed seeded random edit suites).
            if (Selected("dmesh-property-open"))
                work.Add(("dmesh-property-open", "dmesh-property", 40, () => { string r = DMeshPropertyWork.RunOpenSuite(); return (r, "40 seq x 160 steps"); }));
            if (Selected("dmesh-property-closed"))
                work.Add(("dmesh-property-closed", "dmesh-property", 4, () => { string r = DMeshPropertyWork.RunClosedSuite(); return (r, "4 seq x 160 steps"); }));

            // 3. ExactMeshBoolean on supplied pairs (or 5 procedural pairs with --synthetic).
            foreach (PairSpec pair in pairs)
            {
                if (!Selected(pair.Label)) continue;
                PairSpec captured = pair;
                work.Add((captured.Label, "exact-boolean", 1, () => RunExactBooleanPair(captured.MeshA, captured.MeshB, op)));
            }

            // 4. Separate share cases with the EXACT SAME call count (kernelCalls).
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { EdgeVertices = 16 }.Generate().MakeDMesh();
            var tree = new DMeshAABBTree3(sphere, autoBuild: true);
            Vector3d[] queryPoints = BuildQueryPoints(kernelCalls);
            // Build cache once outside timing so repeated queries measure query cost, not cache init.
            tree.WindingNumber(queryPoints[0]);
            tree.FastWindingNumber(queryPoints[0]);

            var inSphereInputs = BuildNearlyCosphericalInputs(kernelCalls);
            var orientInputs = BuildNearlyCoplanarInputs(kernelCalls);

            if (Selected("share-winding-exact"))
                work.Add(("share-winding-exact", "kernel-share", kernelCalls, () => RunExactWinding(tree, queryPoints)));
            if (Selected("share-winding-fast"))
                work.Add(("share-winding-fast", "kernel-share", kernelCalls, () => RunFastWinding(tree, queryPoints)));
            if (Selected("share-pred-insphere-bigint"))
                work.Add(("share-pred-insphere-bigint", "kernel-share", kernelCalls, () => RunInSphereBigInt(inSphereInputs)));
            if (Selected("share-pred-orient3d-exact"))
                work.Add(("share-pred-orient3d-exact", "kernel-share", kernelCalls, () => RunOrient3dExact(orientInputs)));

            // 5. Control case: plain vertex loop (uses neither winding nor BigInteger nor exact predicates).
            if (Selected("control-vertex-loop"))
            {
                DMesh3 controlMesh = new Sphere3Generator_NormalizedCube { EdgeVertices = 48 }.Generate().MakeDMesh();
                const int passes = 200;
                work.Add(("control-vertex-loop", "control", controlMesh.VertexCount * passes, () => RunControlVertexLoop(controlMesh, passes)));
            }

            Console.WriteLine("Runtime: " + report.Runtime + " (" + report.FrameworkDescription + ")");
            Console.WriteLine("OS: " + report.OS + " | Cores: " + report.ProcessorCount + " | Warmup: " + warmup + " | Repeats: " + repeats + " | KernelCalls: " + kernelCalls);
            if (pairs.Count == 0)
                Console.WriteLine("Note: no --pair paths given (exact-boolean cases skipped; pass 5 --pair A B or --synthetic).");
            Console.WriteLine();
            Console.WriteLine("| Case | Group | Calls | Median ms | Min ms | Max ms | Median Alloc B | Hash | Detail |");
            Console.WriteLine("|---|---:|---:|---:|---:|---:|---:|---|---|");

            foreach (var item in work)
            {
                string firstHash = null;
                string detail = "";
                for (int w = 0; w < warmup; ++w)
                {
                    var wr = item.Run();
                    if (firstHash == null) { firstHash = NetCompat.Sha256Hex16(wr.Hash); detail = wr.Detail; }
                    else
                    {
                        string wh = NetCompat.Sha256Hex16(wr.Hash);
                        if (wh != firstHash)
                            throw new InvalidOperationException("Non-deterministic hash during warmup for " + item.Name + ": " + firstHash + " vs " + wh);
                    }
                }

                var times = new List<double>(repeats);
                var allocs = new List<long>(repeats);
                for (int r = 0; r < repeats; ++r)
                {
                    GC.Collect();
                    GC.WaitForPendingFinalizers();
                    GC.Collect();
                    long a0 = NetCompat.AllocatedBytes();
                    var sw = Stopwatch.StartNew();
                    var res = item.Run();
                    sw.Stop();
                    long a1 = NetCompat.AllocatedBytes();
                    string h = NetCompat.Sha256Hex16(res.Hash);
                    if (firstHash == null) { firstHash = h; detail = res.Detail; }
                    else if (h != firstHash)
                        throw new InvalidOperationException("Non-deterministic hash for " + item.Name + ": " + firstHash + " vs " + h);
                    times.Add(sw.Elapsed.TotalMilliseconds);
                    allocs.Add(Math.Max(0L, a1 - a0));
                }

                var cr = new CaseResult
                {
                    Name = item.Name,
                    Group = item.Group,
                    Calls = item.Calls,
                    Warmup = warmup,
                    Repeats = repeats,
                    MedianMs = Median(times),
                    MinMs = times.Min(),
                    MaxMs = times.Max(),
                    MedianAllocBytes = Median(allocs),
                    Hash = firstHash,
                    Detail = detail
                };
                report.Results.Add(cr);
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                    "| {0} | {1} | {2} | {3:F3} | {4:F3} | {5:F3} | {6} | `{7}` | {8} |",
                    cr.Name, cr.Group, cr.Calls, cr.MedianMs, cr.MinMs, cr.MaxMs, cr.MedianAllocBytes, cr.Hash, cr.Detail));
            }

            if (outPath != null)
            {
                var opts = new JsonSerializerOptions { WriteIndented = true };
                File.WriteAllText(outPath, JsonSerializer.Serialize(report, opts));
                Console.WriteLine();
                Console.WriteLine("Saved JSON report: " + outPath);
            }

            if (comparePath != null)
            {
                if (!File.Exists(comparePath))
                {
                    Console.Error.WriteLine("Baseline report not found: " + comparePath);
                    return 2;
                }
                RunReport baseline = JsonSerializer.Deserialize<RunReport>(File.ReadAllText(comparePath));
                var baseByName = baseline.Results.ToDictionary(r => r.Name, StringComparer.Ordinal);
                Console.WriteLine();
                Console.WriteLine("### Comparison (" + report.Runtime + " / " + baseline.Runtime + ")");
                Console.WriteLine();
                Console.WriteLine("| Case | " + baseline.Runtime + " ms | " + report.Runtime + " ms | Ratio | Hash |");
                Console.WriteLine("|---|---:|---:|---:|---|");
                int mismatches = 0;
                foreach (CaseResult cr in report.Results)
                {
                    if (!baseByName.TryGetValue(cr.Name, out CaseResult br)) continue;
                    double ratio = br.MedianMs > 0 ? cr.MedianMs / br.MedianMs : double.NaN;
                    bool same = cr.Hash == br.Hash;
                    if (!same) mismatches++;
                    Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "| {0} | {1:F3} | {2:F3} | {3:F2}x | {4} |",
                        cr.Name, br.MedianMs, cr.MedianMs, ratio, same ? "OK" : "MISMATCH (" + br.Hash + " vs " + cr.Hash + ")"));
                }
                if (mismatches > 0)
                {
                    Console.Error.WriteLine("HASH MISMATCH COUNT: " + mismatches);
                    return 1;
                }
            }

            return 0;
        }

        // --- Canary check: union of two known boxes [0,2]^3 and [1,3]x[0,2]^2 has exact volume 8 + 8 - 4 = 12 ---
        static bool RunCanary()
        {
            DMesh3 MakeBox(Vector3d min, Vector3d max)
            {
                Vector3d center = 0.5 * (min + max);
                Vector3d half = 0.5 * (max - min);
                var m = new GridBox3Generator { Box = new Box3d(center, half), EdgeVertices = 2 }.Generate().MakeDMesh();
                new MergeCoincidentEdges(m).Apply();
                return new DMesh3(m, true);
            }
            DMesh3 a = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2));
            DMesh3 b = MakeBox(new Vector3d(1, 0, 0), new Vector3d(3, 2, 2));
            var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
            bool ok = op.Compute();
            if (!ok || op.Status != ExactMeshBoolean.BooleanStatus.Success || op.Result == null)
            {
                Console.Error.WriteLine("CANARY FAIL: box union status=" + op.Status + " ok=" + ok);
                return false;
            }
            bool valid = op.Result.CheckValidity(false, FailMode.ReturnOnly);
            bool closed = op.Result.IsClosed();
            double vol = MeshMeasurements.VolumeArea(op.Result, op.Result.TriangleIndices(), op.Result.GetVertex).x;
            const double expected = 12.0;
            const double tol = 1e-9;
            if (!valid || !closed || double.IsNaN(vol) || Math.Abs(vol - expected) > tol)
            {
                Console.Error.WriteLine(string.Format(CultureInfo.InvariantCulture,
                    "CANARY FAIL: volume={0:R} (expected {1}), closed={2}, valid={3}", vol, expected, closed, valid));
                return false;
            }
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "CANARY PASS: box union volume={0:F9} (expected {1:F1}), closed={2}, valid={3}", vol, expected, closed, valid));
            return true;
        }

        // --- Helpers for exact overlap preparation ---
        static void PrepareCenteredOverlap(DMesh3 a, DMesh3 b)
        {
            AxisAlignedBox3d ba = a.CachedBounds;
            AxisAlignedBox3d bb = b.CachedBounds;
            if (ba.Min.x <= ba.Max.x)
                MeshTransforms.Translate(a, -ba.Center);
            if (bb.Min.x <= bb.Max.x)
                MeshTransforms.Translate(b, -bb.Center);
            double scale = Math.Max(ba.MaxDim, bb.MaxDim);
            if (scale > 0 && !double.IsNaN(scale) && !double.IsInfinity(scale))
                MeshTransforms.Translate(b, new Vector3d(0.15 * scale, 0.10 * scale, 0.05 * scale));
        }

        static List<PairSpec> BuildSyntheticPairs()
        {
            DMesh3 MakeSphere(double r, int n, Vector3d c)
            {
                var m = new Sphere3Generator_NormalizedCube { Radius = r, EdgeVertices = n }.Generate().MakeDMesh();
                MeshTransforms.Translate(m, c);
                return m;
            }
            DMesh3 MakeBox(Vector3d c, Vector3d half, int n)
            {
                var m = new GridBox3Generator { Box = new Box3d(c, half), EdgeVertices = n }.Generate().MakeDMesh();
                new MergeCoincidentEdges(m).Apply();
                return new DMesh3(m, true);
            }
            DMesh3 MakeCyl(double r, double h, int slices, Vector3d c)
            {
                var m = new CappedCylinderGenerator { BaseRadius = (float)r, TopRadius = (float)r, Height = (float)h, Slices = slices }.Generate().MakeDMesh();
                MeshTransforms.Translate(m, c);
                return m;
            }

            return new List<PairSpec>
            {
                new PairSpec { Label = "exact-bool-1-synth-spheres", MeshA = MakeSphere(1.0, 12, Vector3d.Zero), MeshB = MakeSphere(1.0, 12, new Vector3d(0.6, 0.2, 0.1)) },
                new PairSpec { Label = "exact-bool-2-synth-boxes", MeshA = MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1), 6), MeshB = MakeBox(new Vector3d(0.5, 0.4, 0.3), new Vector3d(0.8, 0.9, 0.7), 6) },
                new PairSpec { Label = "exact-bool-3-synth-cyl-sphere", MeshA = MakeCyl(0.7, 2.4, 24, new Vector3d(0, -1.2, 0)), MeshB = MakeSphere(1.0, 12, new Vector3d(0.25, 0.0, 0.1)) },
                new PairSpec { Label = "exact-bool-4-synth-box-cyl", MeshA = MakeBox(Vector3d.Zero, new Vector3d(1, 0.8, 0.9), 8), MeshB = MakeCyl(0.65, 2.2, 24, new Vector3d(0.3, -1.1, 0.2)) },
                new PairSpec { Label = "exact-bool-5-synth-coplanar-boxes", MeshA = MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1), 5), MeshB = MakeBox(new Vector3d(0.5, 0.0, 0.0), new Vector3d(1, 1, 1), 5) }
            };
        }

        // --- MeshAutoRepairReportTests workloads ---
        static DMesh3 ReportBox(Vector3d center, double half, int edgeVertices = 4)
        {
            DMesh3 m = new GridBox3Generator { Box = new Box3d(center, half * Vector3d.One), EdgeVertices = edgeVertices }.Generate().MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            return new DMesh3(new DMesh3(m, true), false, MeshComponents.None);
        }

        static DMesh3 ReportScene(string name)
        {
            DMesh3 m = ReportBox(Vector3d.Zero, 1);
            switch (name)
            {
                case "hole":
                    m.RemoveTriangle(3);
                    break;
                case "crossing":
                    MeshEditor.Append(m, ReportBox(new Vector3d(1.1, 0.9, 0.7), 0.6));
                    m.RemoveTriangle(3);
                    break;
                case "hollow":
                {
                    DMesh3 inner = ReportBox(Vector3d.Zero, 0.5);
                    inner.ReverseOrientation();
                    MeshEditor.Append(m, inner);
                    break;
                }
                case "half open":
                    foreach (int t in m.TriangleIndices().ToArray())
                        if (m.GetTriCentroid(t).z > 0.999)
                            m.RemoveTriangle(t);
                    break;
                case "whole":
                    break;
                default:
                    throw new ArgumentException(name);
            }
            return new DMesh3(m, true);
        }

        static (string Hash, string Detail) RunRepairReportApply()
        {
            var cases = new (string Scene, bool KeepHollow)[]
            {
                ("whole", true), ("hole", true), ("half open", true),
                ("hollow", true), ("hollow", false), ("crossing", true)
            };
            ulong h = FnvOffset;
            foreach (var c in cases)
            {
                var r = new MeshAutoRepair(ReportScene(c.Scene))
                {
                    CheckSelfIntersections = true,
                    ResultVolumeSamples = 20000,
                    KeepHollowSpaces = c.KeepHollow
                };
                bool ok = r.Apply();
                h = Mix(h, ok ? 1UL : 0UL);
                h = Mix(h, r.ResultSelfIntersects == true ? 1UL : (r.ResultSelfIntersects == false ? 2UL : 3UL));
                h = MixDouble(h, r.MeasuredVolumeIoU);
                h = MixDouble(h, r.ResultVolumeMissing);
                h = MixDouble(h, r.ResultVolumeExtra);
                h = Mix(h, (ulong)r.Mesh.VertexCount);
                h = Mix(h, (ulong)r.Mesh.TriangleCount);
            }
            return (h.ToString("X16", CultureInfo.InvariantCulture), "6 scenes, 20k vol samples");
        }

        static (string Hash, string Detail) RunRepairReportSelfIntersect()
        {
            string[] scenes = { "whole", "hole", "half open", "hollow", "crossing" };
            ulong h = FnvOffset;
            int hits = 0;
            foreach (string s in scenes)
            {
                var r = new MeshAutoRepair(ReportScene(s)) { CheckSelfIntersections = false };
                r.Apply();
                bool crosses = MeshRepairMetrics.HasSelfIntersections(r.Mesh);
                if (crosses) hits++;
                h = Mix(h, crosses ? 1UL : 0UL);
            }
            return (h.ToString("X16", CultureInfo.InvariantCulture), hits + "/5 self-intersect");
        }

        static (string Hash, string Detail) RunRepairReportVolumeIoU()
        {
            string[] scenes = { "whole", "hole", "half open", "hollow", "crossing" };
            ulong h = FnvOffset;
            foreach (string s in scenes)
            {
                DMesh3 given = ReportScene(s);
                var r = new MeshAutoRepair(new DMesh3(given)) { CheckSelfIntersections = false };
                r.Apply();
                double iou = MeshRepairMetrics.VolumeIoU(given, r.Mesh, out double missing, out double extra, 20000, 1);
                h = MixDouble(h, iou);
                h = MixDouble(h, missing);
                h = MixDouble(h, extra);
            }
            return (h.ToString("X16", CultureInfo.InvariantCulture), "5 scenes, 20k samples");
        }

        // --- Exact boolean workload ---
        static (string Hash, string Detail) RunExactBooleanPair(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations op)
        {
            var bCopy = new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), op);
            bool ok = bCopy.Compute();
            ulong h = FnvOffset;
            h = Mix(h, ok ? 1UL : 0UL);
            h = Mix(h, (ulong)bCopy.Status);
            int nv = 0, nt = 0;
            if (bCopy.Result != null)
            {
                nv = bCopy.Result.VertexCount;
                nt = bCopy.Result.TriangleCount;
                h = Mix(h, (ulong)nv);
                h = Mix(h, (ulong)nt);
                foreach (int v in bCopy.Result.VertexIndices())
                {
                    Vector3d p = bCopy.Result.GetVertex(v);
                    h = MixDouble(h, p.x);
                    h = MixDouble(h, p.y);
                    h = MixDouble(h, p.z);
                }
                foreach (int t in bCopy.Result.TriangleIndices())
                {
                    Index3i tv = bCopy.Result.GetTriangle(t);
                    h = Mix(h, (ulong)tv.a);
                    h = Mix(h, (ulong)tv.b);
                    h = Mix(h, (ulong)tv.c);
                }
            }
            return (h.ToString("X16", CultureInfo.InvariantCulture), bCopy.Status + " V=" + nv + " T=" + nt);
        }

        // --- Kernel share micro-cases (identical call count) ---
        static Vector3d[] BuildQueryPoints(int count)
        {
            var rng = new Random(20261228);
            var pts = new Vector3d[count];
            for (int i = 0; i < count; ++i)
            {
                // Mix of inside, near-surface, outside, and axis-aligned rays.
                double r = (i % 4 == 0) ? 0.5 : (i % 4 == 1) ? 1.0 + (rng.NextDouble() - 0.5) * 0.02 : 2.2;
                double u = rng.NextDouble() * 2.0 - 1.0;
                double phi = rng.NextDouble() * Math.PI * 2.0;
                double s = Math.Sqrt(Math.Max(0.0, 1.0 - u * u));
                pts[i] = new Vector3d(r * s * Math.Cos(phi), r * s * Math.Sin(phi), r * u);
            }
            return pts;
        }

        struct FivePoints { public Vector3d A, B, C, D, E; }
        struct FourPoints { public Vector3d A, B, C, D; }

        static FivePoints[] BuildNearlyCosphericalInputs(int count)
        {
            // Five distinct integer points on the sphere of radius 13 (x^2+y^2+z^2=169) scaled by s,
            // perturbed by +/- 2^-47 * s so the double is distinct yet below InSphere's filter bound,
            // forcing insphere_bigint (System.Numerics.BigInteger) on every call with mixed +1/-1/0 signs.
            var pts = new FivePoints[count];
            double eps = Math.Pow(2.0, -47);
            for (int i = 0; i < count; ++i)
            {
                double s = 1.0 + (i % 7) * 0.25;
                double d = ((i % 3) - 1) * eps * s;
                pts[i] = new FivePoints
                {
                    A = new Vector3d(13.0 * s, 0.0, 0.0),
                    B = new Vector3d(-13.0 * s, 0.0, 0.0),
                    C = new Vector3d(0.0, 13.0 * s, 0.0),
                    D = new Vector3d(0.0, 0.0, 13.0 * s),
                    E = new Vector3d(3.0 * s, 4.0 * s, 12.0 * s + d)
                };
            }
            return pts;
        }

        static FourPoints[] BuildNearlyCoplanarInputs(int count)
        {
            var pts = new FourPoints[count];
            double eps = Math.Pow(2.0, -47);
            for (int i = 0; i < count; ++i)
            {
                double s = 1.0 + (i % 7) * 0.25;
                double d = ((i % 3) - 1) * eps * s;
                pts[i] = new FourPoints
                {
                    A = new Vector3d(0.0, 0.0, 0.0),
                    B = new Vector3d(1.0 * s, 2.0 * s, 3.0 * s),
                    C = new Vector3d(2.0 * s, 5.0 * s, 7.0 * s),
                    D = new Vector3d(3.0 * s, 7.0 * s, 10.0 * s + d)
                };
            }
            return pts;
        }

        static (string Hash, string Detail) RunExactWinding(DMeshAABBTree3 tree, Vector3d[] pts)
        {
            ulong h = FnvOffset;
            double sum = 0;
            for (int i = 0; i < pts.Length; ++i)
            {
                double w = tree.WindingNumber(pts[i]);
                sum += w;
                h = MixDouble(h, w);
            }
            return (h.ToString("X16", CultureInfo.InvariantCulture), string.Format(CultureInfo.InvariantCulture, "sum={0:F2}", sum));
        }

        static (string Hash, string Detail) RunFastWinding(DMeshAABBTree3 tree, Vector3d[] pts)
        {
            ulong h = FnvOffset;
            double sum = 0;
            for (int i = 0; i < pts.Length; ++i)
            {
                double w = tree.FastWindingNumber(pts[i]);
                sum += w;
                h = MixDouble(h, w);
            }
            return (h.ToString("X16", CultureInfo.InvariantCulture), string.Format(CultureInfo.InvariantCulture, "sum={0:F2}", sum));
        }

        static (string Hash, string Detail) RunInSphereBigInt(FivePoints[] inputs)
        {
            ulong h = FnvOffset;
            int pos = 0, neg = 0, zero = 0;
            for (int i = 0; i < inputs.Length; ++i)
            {
                var p = inputs[i];
                int s = ExactPredicates.InSphere(p.A, p.B, p.C, p.D, p.E);
                if (s > 0) pos++; else if (s < 0) neg++; else zero++;
                h = Mix(h, (ulong)(s + 2));
            }
            return (h.ToString("X16", CultureInfo.InvariantCulture), string.Format(CultureInfo.InvariantCulture, "+{0}/-{1}/0:{2}", pos, neg, zero));
        }

        static (string Hash, string Detail) RunOrient3dExact(FourPoints[] inputs)
        {
            ulong h = FnvOffset;
            int pos = 0, neg = 0, zero = 0;
            for (int i = 0; i < inputs.Length; ++i)
            {
                var p = inputs[i];
                int s = ExactPredicates.Orient3d(p.A, p.B, p.C, p.D);
                if (s > 0) pos++; else if (s < 0) neg++; else zero++;
                h = Mix(h, (ulong)(s + 2));
            }
            return (h.ToString("X16", CultureInfo.InvariantCulture), string.Format(CultureInfo.InvariantCulture, "+{0}/-{1}/0:{2}", pos, neg, zero));
        }

        // --- Control case: plain vertex loop (no winding, no BigInteger, no exact predicates) ---
        static (string Hash, string Detail) RunControlVertexLoop(DMesh3 mesh, int passes)
        {
            int maxV = mesh.MaxVertexID;
            double sx = 0, sy = 0, sz = 0;
            for (int p = 0; p < passes; ++p)
            {
                for (int vid = 0; vid < maxV; ++vid)
                {
                    if (!mesh.IsVertex(vid)) continue;
                    Vector3d v = mesh.GetVertex(vid);
                    sx += v.x;
                    sy += v.y;
                    sz += v.z;
                }
            }
            ulong h = FnvOffset;
            h = MixDouble(h, sx);
            h = MixDouble(h, sy);
            h = MixDouble(h, sz);
            return (h.ToString("X16", CultureInfo.InvariantCulture), maxV + " verts x " + passes);
        }
    }
}
