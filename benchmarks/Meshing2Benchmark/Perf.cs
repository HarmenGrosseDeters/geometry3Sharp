using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using g3;

namespace Meshing2Acceptance
{
    /// <summary>
    /// Timing of the M1 kernel alone (spec 3.1): procedural inputs, the median of several runs, allocated bytes per run.
    /// One sample per size is validated by <see cref="TriangulationMesh2.IsValid"/>; the oracle is far too slow for these sizes.
    /// </summary>
    static class Perf
    {
        static Vector2d[] Points(string kind, int n)
        {
            var p = new Vector2d[n];
            ulong s = 0x2545F4914F6CDD1DUL ^ (ulong)n;
            double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }
            switch (kind) {
                case "uniform":
                    for (int i = 0; i < n; ++i) p[i] = new Vector2d(Next(), Next());
                    break;
                case "utm":   // uniform in a 1 km tile at UTM northing, cm resolution
                    for (int i = 0; i < n; ++i) p[i] = new Vector2d(500000 + Math.Floor(Next() * 100000) / 100, 5700000 + Math.Floor(Next() * 100000) / 100);
                    break;
                case "grid": { // cocircular everywhere: the tie rule on every cell
                    int side = (int)Math.Ceiling(Math.Sqrt(n));
                    for (int i = 0; i < n; ++i) p[i] = new Vector2d(i % side, i / side);
                    break;
                }
                case "clustered": // 1% of the points as dense clusters
                    for (int i = 0; i < n; ++i) {
                        if (i % 100 < 50) p[i] = new Vector2d(Next(), Next());
                        else { double cx = (i / 100 % 17) / 17.0, cy = (i / 100 % 13) / 13.0; p[i] = new Vector2d(cx + Next() * 1e-6, cy + Next() * 1e-6); }
                    }
                    break;
                case "lineGrid": // 8 parallel horizontal lines
                    for (int i = 0; i < n; ++i) p[i] = new Vector2d(Next() * 1000.0, i % 8);
                    break;
                case "twoHLines": // 2 parallel horizontal lines
                    for (int i = 0; i < n; ++i) p[i] = new Vector2d(Next() * 1000.0, (i & 1) == 0 ? 0.0 : 1.0);
                    break;
                case "twoVLines": // 2 parallel vertical lines
                    for (int i = 0; i < n; ++i) p[i] = new Vector2d((i & 1) == 0 ? 0.0 : 1.0, Next() * 1000.0);
                    break;
                case "onCutX": // heavy concentration on x = 0.5 cut line plus uniform background
                    for (int i = 0; i < n; ++i) p[i] = (i % 3 == 0) ? new Vector2d(0.5, Next()) : new Vector2d(Next(), Next());
                    break;
                case "hugeRange": { // log-scale coordinates spanning 2^-500 to 2^200
                    for (int i = 0; i < n; ++i) {
                        int exp = -500 + (int)(Next() * 700);
                        double s2 = Math.Pow(2.0, exp);
                        p[i] = new Vector2d((1.0 + Next()) * s2, (1.0 + Next()) * s2);
                    }
                    break;
                }
                case "circleNear": { // points on/near unit circle
                    for (int i = 0; i < n; ++i) {
                        double a = 2.0 * Math.PI * i / n;
                        double r = 1.0 + (Next() - 0.5) * 1e-6;
                        p[i] = new Vector2d(r * Math.Cos(a), r * Math.Sin(a));
                    }
                    break;
                }
                default: throw new FormatException("unknown kind " + kind);
            }
            return p;
        }

        /// <summary> constrained inputs: a coastline ring, crossing segments, a parcel grid of rings, a jittered column (<c>--kinds column</c>) </summary>
        static ConstrainedMesh2Input Constrained(string kind, int n)
        {
            var input = new ConstrainedMesh2Input();
            ulong s = 0x9E3779B97F4A7C15UL ^ (ulong)n;
            double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }
            switch (kind) {
                case "coastline": {   // a star-shaped ring of n points at UTM coordinates, cm grid, radius 10 km with 1 % noise
                    var ring = new int[n];
                    for (int i = 0; i < n; ++i) {
                        double a = 2 * Math.PI * i / n, r = 10000 * (1 + 0.01 * (Next() - 0.5));
                        input.Points.Add(new Vector2d(Math.Round(500000 + r * Math.Cos(a), 2), Math.Round(5700000 + r * Math.Sin(a), 2)));
                        ring[i] = i;
                    }
                    input.Rings.Add(new Mesh2Ring(ring));
                    break;
                }
                case "column": {   // a near-vertical road with noise in x: the ring (0,0)-(1,0)-(1,n)-(0,n) and n points whose x lie within 0.3 tolerance, 0.9 apart in y (no pair in the box of the tolerance, an x window as long as the input)
                    input.Points.Add(new Vector2d(0, 0)); input.Points.Add(new Vector2d(1, 0)); input.Points.Add(new Vector2d(1, n)); input.Points.Add(new Vector2d(0, n));
                    input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
                    double tol = n * ConstrainedDelaunayMesh2.AutoToleranceFactor;
                    for (int i = 0; i < n; ++i) input.Points.Add(new Vector2d(0.5 + 0.3 * tol * Next(), 1 + 0.9 * i));
                    break;
                }
                case "crossings": {   // n/2 random segments in a unit square: about n^2/40 crossings, so n stays small
                    for (int i = 0; i < n / 2; ++i) {
                        input.Points.Add(new Vector2d(Next(), Next())); input.Points.Add(new Vector2d(Next(), Next()));
                        input.Segments.Add(new Mesh2Segment(2 * i, 2 * i + 1, i % 7));
                    }
                    break;
                }
                case "terrain": { // side x side jittered UTM point cloud with horizontal contour and diagonal road breaklines
                    int side = Math.Max(16, (int)Math.Round(Math.Sqrt(n)));
                    for (int j = 0; j < side; ++j)
                        for (int i = 0; i < side; ++i)
                            input.Points.Add(new Vector2d(300000.0 + i * 2.0 + (Next() - 0.5) * 0.4, 5600000.0 + j * 2.0 + (Next() - 0.5) * 0.4));
                    for (int row = 16; row < side - 16; row += 16)
                        for (int i = 8; i + 8 < side - 8; i += 8)
                            input.Segments.Add(new Mesh2Segment(row * side + i, row * side + i + 8, 1));
                    for (int col = 16; col < side - 16; col += 16)
                        for (int j = 8; j + 8 < side - 8; j += 8)
                            input.Segments.Add(new Mesh2Segment(j * side + col, (j + 8) * side + col + 2, 2));
                    break;
                }
                case "parcels": {   // parcels: a grid of square rings sharing their borders, plus one random point inside each
                    int side = Math.Max(1, (int)Math.Sqrt(n / 2.0));
                    for (int j = 0; j <= side; ++j) for (int i = 0; i <= side; ++i) input.Points.Add(new Vector2d(300000 + 20 * i, 5600000 + 20 * j));
                    for (int j = 0; j < side; ++j)
                        for (int i = 0; i < side; ++i) {
                            int a = j * (side + 1) + i;
                            input.Rings.Add(new Mesh2Ring(new[] { a, a + 1, a + side + 2, a + side + 1 }, false, j * side + i));
                            input.Points.Add(new Vector2d(300000 + 20 * i + 20 * Next(), 5600000 + 20 * j + 20 * Next()));
                        }
                    break;
                }
                default: throw new FormatException("unknown kind " + kind);
            }
            return input;
        }

        static int RunConstrained(string[] args, Func<string[], string, string> arg)
        {
            var sizes = (arg(args, "--sizes") ?? "1000,10000,100000,400000").Split(',').Select(t => int.Parse(t, CultureInfo.InvariantCulture)).ToArray();
            var kinds = (arg(args, "--kinds") ?? "coastline,parcels,crossings").Split(',');
            int repeats = Math.Max(1, int.Parse(arg(args, "--repeats") ?? "3", CultureInfo.InvariantCulture));
            var threadList = (arg(args, "--threads") ?? "0").Split(',').Select(t => int.Parse(t, CultureInfo.InvariantCulture)).ToArray();
            int maxThreads = threadList[0];
            bool ab = args.Contains("--ab");
            Console.WriteLine("runtime " + System.Runtime.InteropServices.RuntimeInformation.FrameworkDescription + ", " + Environment.ProcessorCount + " cores");
            if (ab) {
                Console.WriteLine("kind,n,threads,vertices,triangles,subsegments,serial_med_ms,dc_med_ms,speedup,serial_alloc_mb,dc_alloc_mb,seam_fb,degen_fb,status");
                foreach (var kind in kinds)
                    foreach (int n in sizes) {
                        if (kind == "crossings" && n > 4000) continue;
                        var input = Constrained(kind, n);
                        foreach (int threads in threadList) {
                            (ConstrainedTriangulation2Result res, double ms, long bytes, int sFb, int dFb) MeasureOne(bool useDc)
                            {
                                GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
                                long before = TotalAllocatedBytes();
                                var sw = Stopwatch.StartNew();
                                var r = new ConstrainedDelaunayMesh2 { DivideAndConquer = useDc, MaxThreads = threads }.Compute(input);
                                sw.Stop();
                                long after = TotalAllocatedBytes();
                                return (r, sw.Elapsed.TotalMilliseconds, after - before,
                                    ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread,
                                    ConstrainedDelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);
                            }

                            var wA = MeasureOne(false);
                            var wB = MeasureOne(true);
                            int seamFb = wB.sFb, degenFb = wB.dFb;
                            if (wA.res.Status != wB.res.Status
                                || (wA.res.Mesh?.Vertices.Count ?? 0) != (wB.res.Mesh?.Vertices.Count ?? 0)
                                || (wA.res.Mesh?.TriangleCount ?? 0) != (wB.res.Mesh?.TriangleCount ?? 0)
                                || (wA.res.Mesh?.Subsegments.Count ?? 0) != (wB.res.Mesh?.Subsegments.Count ?? 0)) {
                                throw new InvalidOperationException("A/B mismatch on " + kind + " n=" + n);
                            }

                            var tA = new List<double>(repeats);
                            var tB = new List<double>(repeats);
                            var allocA = new List<long>(repeats);
                            var allocB = new List<long>(repeats);
                            ConstrainedTriangulation2Result lastB = wB.res;
                            for (int r = 0; r < repeats; ++r) {
                                if ((r & 1) == 0) {
                                    var mA = MeasureOne(false);
                                    var mB = MeasureOne(true);
                                    tA.Add(mA.ms); allocA.Add(mA.bytes);
                                    tB.Add(mB.ms); allocB.Add(mB.bytes);
                                    lastB = mB.res;
                                } else {
                                    var mB = MeasureOne(true);
                                    var mA = MeasureOne(false);
                                    tB.Add(mB.ms); allocB.Add(mB.bytes);
                                    tA.Add(mA.ms); allocA.Add(mA.bytes);
                                    lastB = mB.res;
                                }
                            }
                            tA.Sort(); tB.Sort(); allocA.Sort(); allocB.Sort();
                            double medA = tA[tA.Count / 2], medB = tB[tB.Count / 2];
                            var m = lastB.Mesh;
                            Console.WriteLine(string.Join(",", kind, input.Points.Count.ToString(CultureInfo.InvariantCulture), threads.ToString(CultureInfo.InvariantCulture),
                                (m?.Vertices.Count ?? 0).ToString(CultureInfo.InvariantCulture), (m?.TriangleCount ?? 0).ToString(CultureInfo.InvariantCulture),
                                (m?.Subsegments.Count ?? 0).ToString(CultureInfo.InvariantCulture),
                                medA.ToString("F1", CultureInfo.InvariantCulture), medB.ToString("F1", CultureInfo.InvariantCulture),
                                (medA / medB).ToString("F2", CultureInfo.InvariantCulture),
                                (allocA[allocA.Count / 2] / 1048576.0).ToString("F1", CultureInfo.InvariantCulture),
                                (allocB[allocB.Count / 2] / 1048576.0).ToString("F1", CultureInfo.InvariantCulture),
                                seamFb.ToString(CultureInfo.InvariantCulture), degenFb.ToString(CultureInfo.InvariantCulture), lastB.Status));
                        }
                    }
                return 0;
            }

            Console.WriteLine("producer,kind,n,vertices,triangles,subsegments,median_ms,min_ms,allocated_mb,status");
            foreach (var kind in kinds)
                foreach (int n in sizes) {
                    if (kind == "crossings" && n > 4000) continue;   // quadratic output by construction
                    var input = Constrained(kind, n);
                    var times = new List<double>();
                    long allocated = 0;
                    ConstrainedTriangulation2Result result = null;
                    for (int r = 0; r < repeats + 1; ++r) {
                        GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
                        long before = TotalAllocatedBytes();
                        var sw = Stopwatch.StartNew();
                        result = new ConstrainedDelaunayMesh2 { MaxThreads = maxThreads }.Compute(input);
                        sw.Stop();
                        long after = TotalAllocatedBytes();
                        if (r == 0) continue;
                        times.Add(sw.Elapsed.TotalMilliseconds);
                        allocated = after - before;
                    }
                    times.Sort();
                    var m = result.Mesh;
                    Console.WriteLine(string.Join(",", "g3-constrained", kind, input.Points.Count.ToString(CultureInfo.InvariantCulture),
                        (m?.Vertices.Count ?? 0).ToString(CultureInfo.InvariantCulture), (m?.TriangleCount ?? 0).ToString(CultureInfo.InvariantCulture),
                        (m?.Subsegments.Count ?? 0).ToString(CultureInfo.InvariantCulture),
                        times[times.Count / 2].ToString("F1", CultureInfo.InvariantCulture), times[0].ToString("F1", CultureInfo.InvariantCulture),
                        (allocated / 1048576.0).ToString("F1", CultureInfo.InvariantCulture), result.Status));
                }
            return 0;
        }

        /// <summary> a side x side grid of square rings sharing their borders, the inner corners jittered by a quarter of a cell (a fixed seed):
        /// the parcels of a cadastre, the proxy for the Herne tiles (which are not in the repository) </summary>
        static ConstrainedMesh2Input JitteredParcels(int side)
        {
            var rnd = new Random(7);
            var input = new ConstrainedMesh2Input();
            for (int i = 0; i <= side; ++i)
                for (int j = 0; j <= side; ++j) {
                    bool edge = i == 0 || j == 0 || i == side || j == side;
                    input.Points.Add(new Vector2d(i + (edge ? 0 : (rnd.NextDouble() - 0.5) * 0.5), j + (edge ? 0 : (rnd.NextDouble() - 0.5) * 0.5)));
                }
            for (int i = 0; i < side; ++i)
                for (int j = 0; j < side; ++j) {
                    int a = i * (side + 1) + j;
                    input.Rings.Add(new Mesh2Ring(new[] { a, a + side + 1, a + side + 2, a + 1 }, false, i * side + j));
                }
            return input;
        }

        /// <summary> the quality mesher on jittered parcels, with and without a snap pixel of 1/64 cell (--quality; sides in --sizes) </summary>
        static int RunQuality(string[] args, Func<string[], string, string> arg)
        {
            var sides = (arg(args, "--sizes") ?? "30,60,120").Split(',').Select(t => int.Parse(t, CultureInfo.InvariantCulture)).ToArray();
            int repeats = Math.Max(1, int.Parse(arg(args, "--repeats") ?? "1", CultureInfo.InvariantCulture));
            double angle = double.Parse(arg(args, "--angle") ?? "30", CultureInfo.InvariantCulture);
            Console.WriteLine("runtime " + System.Runtime.InteropServices.RuntimeInformation.FrameworkDescription + ", " + Environment.ProcessorCount + " cores");
            Console.WriteLine("producer,kind,side,triangles,median_ms,min_ms,status");
            foreach (var snap in new[] { 1.0 / 64, 0.0 })
                foreach (int side in sides) {
                    var input = JitteredParcels(side);
                    var times = new List<double>();
                    ConstrainedTriangulation2Result result = null;
                    for (int r = 0; r < repeats + 1; ++r) {
                        GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
                        var sw = Stopwatch.StartNew();
                        result = new QualityMesh2 { MinAngle = angle, SnapTolerance = snap, SteinerLimit = 3000000 }.Compute(input);
                        sw.Stop();
                        if (r > 0) times.Add(sw.Elapsed.TotalMilliseconds);
                    }
                    times.Sort();
                    Console.WriteLine(string.Join(",", "g3-quality", snap > 0 ? "parcels-snap" : "parcels", side.ToString(CultureInfo.InvariantCulture),
                        (result.Mesh?.TriangleCount ?? 0).ToString(CultureInfo.InvariantCulture),
                        times[times.Count / 2].ToString("F0", CultureInfo.InvariantCulture), times[0].ToString("F0", CultureInfo.InvariantCulture), result.Status));
                }
            return 0;
        }

        static long TotalAllocatedBytes()
        {
#if NET
            return GC.GetTotalAllocatedBytes(true);
#else
            return GC.GetAllocatedBytesForCurrentThread();
#endif
        }

        static int RunOptionCPhases(string[] args, Func<string[], string, string> arg)
        {
            var sizes = (arg(args, "--sizes") ?? "1000000").Split(',').Select(t => int.Parse(t, CultureInfo.InvariantCulture)).ToArray();
            var kinds = (arg(args, "--kinds") ?? "uniform,clustered,grid").Split(',');
            var threadsList = (arg(args, "--threads") ?? "1,2").Split(',').Select(t => int.Parse(t, CultureInfo.InvariantCulture)).ToArray();
            int repeats = Math.Max(1, int.Parse(arg(args, "--repeats") ?? "3", CultureInfo.InvariantCulture));
            Console.WriteLine("runtime " + System.Runtime.InteropServices.RuntimeInformation.FrameworkDescription + ", " + Environment.ProcessorCount + " cores");
            Console.WriteLine("kind,n,threads,leaves,copy_val_ms,partition_ms,leaf_build_ms,flat_assemble_ms,merge_tree_ms,publish_ms,total_ms,allocated_mb,seam_fb,valid");

            foreach (var kind in kinds) {
                foreach (int n in sizes) {
                    var pts = Points(kind, n);
                    int k = DelaunayMesh2.LeafCountFor(n);
                    foreach (int threads in threadsList) {
                        var tCopy = new List<double>();
                        var tPart = new List<double>();
                        var tLeaf = new List<double>();
                        var tFlat = new List<double>();
                        var tMerge = new List<double>();
                        var tPub = new List<double>();
                        var tTot = new List<double>();
                        long allocated = 0;
                        int seamFb = 0;
                        string valid = "-";

                        for (int r = 0; r < repeats + 1; ++r) {
                            GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
                            long bAlloc = TotalAllocatedBytes();
                            using (var runner = threads > 1 ? new DelaunayKernel2.ParallelRunner(threads) : null) {
                                var swAll = Stopwatch.StartNew();
                                var sw = Stopwatch.StartNew();
                                var vertices = runner != null
                                    ? DelaunayMesh2.CopyAndValidateParallel(pts, runner)
                                    : DelaunayMesh2.CopyAndValidateSerial(pts);
                                double msCopy = sw.Elapsed.TotalMilliseconds;

                                sw.Restart();
                                var items = DelaunayMesh2.PartitionAlternatingCutsPacked(vertices, k, runner, out var cuts, out var leafLo, out var leafHi);
                                double msPart = sw.Elapsed.TotalMilliseconds;

                                sw.Restart();
                                var assembly = DelaunayMesh2.BuildAndAssembleFlatLeaves(items, cuts, leafLo, leafHi, runner, default);
                                double msLeaf = sw.Elapsed.TotalMilliseconds;
                                double msFlat = 0.0;

                                sw.Restart();
                                var kernel = DelaunayMesh2.MergeTree(assembly, runner, default, out bool hasArea);
                                double msMerge = sw.Elapsed.TotalMilliseconds;

                                sw.Restart();
                                var result = DelaunayMesh2.Publish(kernel, vertices, hasArea, null, runner);
                                double msPub = sw.Elapsed.TotalMilliseconds;
                                swAll.Stop();

                                if (r == 0) {
                                    valid = result.Status == Triangulation2Status.Success && result.Mesh.IsValid(out _) ? "yes" : "NO";
                                    seamFb = DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread;
                                }
                                long aAlloc = TotalAllocatedBytes();
                                if (r == 0) continue;
                                tCopy.Add(msCopy); tPart.Add(msPart); tLeaf.Add(msLeaf); tFlat.Add(msFlat);
                                tMerge.Add(msMerge); tPub.Add(msPub);
                                tTot.Add(swAll.Elapsed.TotalMilliseconds);
                                allocated = aAlloc - bAlloc;
                            }
                        }
                        double Med(List<double> l) { l.Sort(); return l[l.Count / 2]; }
                        Console.WriteLine(string.Join(",", kind, n.ToString(CultureInfo.InvariantCulture), threads.ToString(CultureInfo.InvariantCulture),
                            k.ToString(CultureInfo.InvariantCulture),
                            Med(tCopy).ToString("F1", CultureInfo.InvariantCulture),
                            Med(tPart).ToString("F1", CultureInfo.InvariantCulture),
                            Med(tLeaf).ToString("F1", CultureInfo.InvariantCulture),
                            Med(tFlat).ToString("F1", CultureInfo.InvariantCulture),
                            Med(tMerge).ToString("F1", CultureInfo.InvariantCulture),
                            Med(tPub).ToString("F1", CultureInfo.InvariantCulture),
                            Med(tTot).ToString("F1", CultureInfo.InvariantCulture),
                            (allocated / 1048576.0).ToString("F1", CultureInfo.InvariantCulture),
                            seamFb.ToString(CultureInfo.InvariantCulture), valid));
                    }
                }
            }
            return 0;
        }

        static int RunOptionCAb(string[] args, Func<string[], string, string> arg)
        {
            var sizes = (arg(args, "--sizes") ?? "1000000").Split(',').Select(t => int.Parse(t, CultureInfo.InvariantCulture)).ToArray();
            var kinds = (arg(args, "--kinds") ?? "uniform,grid,utm,clustered").Split(',');
            var threadsList = (arg(args, "--threads") ?? "1,2,4").Split(',').Select(t => int.Parse(t, CultureInfo.InvariantCulture)).ToArray();
            int repeats = Math.Max(1, int.Parse(arg(args, "--repeats") ?? "5", CultureInfo.InvariantCulture));
            Console.WriteLine("runtime " + System.Runtime.InteropServices.RuntimeInformation.FrameworkDescription + ", " + Environment.ProcessorCount + " cores, " + (Environment.Is64BitProcess ? "x64" : "x86"));
            Console.WriteLine("kind,n,threads,single_tree_ms,option_c_ms,speedup,single_tree_mb,option_c_mb,seam_fb,valid");
            foreach (var kind in kinds) {
                foreach (int n in sizes) {
                    var pts = Points(kind, n);
                    foreach (int threads in threadsList) {
                        var tA = new List<double>(repeats);
                        var tB = new List<double>(repeats);
                        long allocA = 0, allocB = 0;
                        int seamFb = 0;
                        string valid = "-";

                        (double ms, long alloc, Triangulation2Result res, int fb) RunOne(bool useDc)
                        {
                            GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
                            long b0 = TotalAllocatedBytes();
                            var sw = Stopwatch.StartNew();
                            var res = new DelaunayMesh2 { DivideAndConquer = useDc, MaxThreads = threads }.Compute(pts);
                            sw.Stop();
                            long a0 = TotalAllocatedBytes();
                            int fb = useDc ? DelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread : 0;
                            return (sw.Elapsed.TotalMilliseconds, a0 - b0, res, fb);
                        }

                        var wA = RunOne(false);
                        var wB = RunOne(true);
                        valid = wA.res.Status == Triangulation2Status.Success && wA.res.Mesh != null
                            && wB.res.Status == Triangulation2Status.Success && wB.res.Mesh != null
                            && wB.res.Mesh.IsValid(out _) && wA.res.Mesh.TriangleCount == wB.res.Mesh.TriangleCount ? "yes" : "NO";
                        seamFb = wB.fb;

                        for (int r = 0; r < repeats; ++r) {
                            if ((r & 1) == 0) {
                                var a = RunOne(false);
                                var b = RunOne(true);
                                tA.Add(a.ms); tB.Add(b.ms); allocA = a.alloc; allocB = b.alloc;
                            } else {
                                var b = RunOne(true);
                                var a = RunOne(false);
                                tA.Add(a.ms); tB.Add(b.ms); allocA = a.alloc; allocB = b.alloc;
                            }
                        }
                        tA.Sort(); tB.Sort();
                        double medA = tA[tA.Count / 2], medB = tB[tB.Count / 2];
                        Console.WriteLine(string.Join(",", kind, n.ToString(CultureInfo.InvariantCulture), threads.ToString(CultureInfo.InvariantCulture),
                            medA.ToString("F1", CultureInfo.InvariantCulture), medB.ToString("F1", CultureInfo.InvariantCulture),
                            (medA / medB).ToString("F2", CultureInfo.InvariantCulture) + "x",
                            (allocA / 1048576.0).ToString("F1", CultureInfo.InvariantCulture),
                            (allocB / 1048576.0).ToString("F1", CultureInfo.InvariantCulture),
                            seamFb.ToString(CultureInfo.InvariantCulture), valid));
                    }
                }
            }
            return 0;
        }

        internal static int Run(string[] args, Func<string[], string, string> arg)
        {
            if (args.Contains("--dc-phases")) return RunOptionCPhases(args, arg);
            if (args.Contains("--quality")) return RunQuality(args, arg);
            if (args.Contains("--m2")) return RunConstrained(args, arg);
            if (args.Contains("--ab")) return RunOptionCAb(args, arg);
            var sizes = (arg(args, "--sizes") ?? "1000,4096,65536,1000000").Split(',').Select(t => int.Parse(t, CultureInfo.InvariantCulture)).ToArray();
            var kinds = (arg(args, "--kinds") ?? "uniform,grid,utm,clustered").Split(',');
            int repeats = int.Parse(arg(args, "--repeats") ?? "5", CultureInfo.InvariantCulture);
            int maxThreads = int.Parse(arg(args, "--threads") ?? "0", CultureInfo.InvariantCulture);
            Console.WriteLine("runtime " + System.Runtime.InteropServices.RuntimeInformation.FrameworkDescription + ", " + Environment.ProcessorCount + " cores, " + (Environment.Is64BitProcess ? "x64" : "x86"));
            Console.WriteLine("producer,kind,n,triangles,median_ms,min_ms,allocated_mb,valid");
            foreach (var kind in kinds) {
                foreach (int n in sizes) {
                    var pts = Points(kind, n);
                    var times = new List<double>();
                    long allocated = 0;
                    int triangles = 0;
                    string valid = "-";
                    for (int r = 0; r < repeats + 1; ++r) {
                        GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
                        long before = TotalAllocatedBytes();
                        var sw = Stopwatch.StartNew();
                        var result = new DelaunayMesh2 { MaxThreads = maxThreads }.Compute(pts);
                        sw.Stop();
                        triangles = result.Mesh.TriangleCount;
                        if (r == 0) valid = result.Status == Triangulation2Status.Success && result.Mesh.IsValid(out _) ? "yes" : "NO";
                        long after = TotalAllocatedBytes();
                        if (r == 0) continue;   // warm-up
                        times.Add(sw.Elapsed.TotalMilliseconds);
                        allocated = after - before;
                    }
                    times.Sort();
                    Console.WriteLine(string.Join(",", "g3-delaunay", kind, n.ToString(CultureInfo.InvariantCulture), triangles.ToString(CultureInfo.InvariantCulture),
                        times[times.Count / 2].ToString("F1", CultureInfo.InvariantCulture), times[0].ToString("F1", CultureInfo.InvariantCulture),
                        (allocated / 1048576.0).ToString("F1", CultureInfo.InvariantCulture), valid));
                }
            }
            return 0;
        }
    }
}
