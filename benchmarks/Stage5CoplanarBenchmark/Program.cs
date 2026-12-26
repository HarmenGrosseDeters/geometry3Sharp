using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Security.Cryptography;
using g3;

// Stage 5 (4B-1) A/B benchmark (docs/internal/design/COPLANAR_REGION_CLIPPING.md section 10, #1630, #2193):
// Compares ExactMeshBoolean with ArrangementLinearCoplanarPairs = false vs true (both RegionClipping = true)
// on Case S (2 ulp shift), Case R (0.25 shift) for rings 61..961, crossing spheres (n = 30, 60, 120),
// many meshes on one plane (K x K touching FineBox(n = 3) + 1 slab, Union), disjoint-sheet allocations,
// and the LongHoleGrid sequential hole chain (N x N 20-gon cylinder holes in a plate, Difference).
//   dotnet run --project benchmarks/Stage5CoplanarBenchmark -c Release -- [--rings 61,121,241,481,961] [--grid 4,16,22] [--sheets 2048] [--holes 15] [--reps 3] [--spheres-only] [--grid-only] [--sheets-only] [--holes-only] [--legacy-961] [--fancap-2230] [--fan-slices 2000,4000,8000,16000]
static class Program
{
    static DMesh3 Cylinder(int K, double r = 0.5, double h = 1.0)
    {
        var points = new List<Vector2d>();
        for (int k = -K; k <= K; ++k) { double t = (double)k / K; points.Add(new Vector2d(r * (1 - t * t) / (1 + t * t), r * 2 * t / (1 + t * t))); }
        for (int k = -K + 1; k < K; ++k) { double t = (double)k / K; points.Add(new Vector2d(-r * (1 - t * t) / (1 + t * t), -r * 2 * t / (1 + t * t))); }
        points.Sort((a, b) => Math.Atan2(a.y, a.x).CompareTo(Math.Atan2(b.y, b.x)));
        var ring = new List<Vector2d>();
        foreach (Vector2d p in points)
            if (ring.Count == 0 || ring[ring.Count - 1] != p)
                ring.Add(p);
        if (ring[0] == ring[ring.Count - 1])
            ring.RemoveAt(ring.Count - 1);
        int n = ring.Count;
        var m = new DMesh3();
        for (int i = 0; i < n; ++i) m.AppendVertex(new Vector3d(ring[i].x, 0, ring[i].y));
        for (int i = 0; i < n; ++i) m.AppendVertex(new Vector3d(ring[i].x, h, ring[i].y));
        int c0 = m.AppendVertex(new Vector3d(0, 0, 0)), c1 = m.AppendVertex(new Vector3d(0, h, 0));
        for (int i = 0; i < n; ++i) {
            int j = (i + 1) % n;
            m.AppendTriangle(c0, i, j); m.AppendTriangle(c1, n + j, n + i);
            m.AppendTriangle(i, n + j, j); m.AppendTriangle(i, n + i, n + j);
        }
        return m;
    }

    static DMesh3 Shifted(DMesh3 a, double dx)
    {
        if (dx == 0) {
            double maxAbs = a.VertexIndices().Max(v => Math.Abs(a.GetVertex(v).x));
            dx = 2 * (BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(maxAbs) + 1) - maxAbs);
        }
        var b = new DMesh3(a);
        foreach (int vid in b.VertexIndices().ToList()) { Vector3d v = b.GetVertex(vid); v.x += dx; b.SetVertex(vid, v); }
        return b;
    }

    static DMesh3 Sphere(int n, Vector3d c)
    {
        var m = new Sphere3Generator_NormalizedCube() { Radius = 0.5, EdgeVertices = n }.Generate().MakeDMesh();
        MeshTransforms.Translate(m, c);
        return m;
    }

    static DMesh3 FineBox(double x0, double y0, double z0, double x1, double y1, double z1, int n)
    {
        return new GridBox3Generator() {
            Box = new Box3d(
                new Vector3d((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2),
                new Vector3d((x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2)),
            EdgeVertices = n
        }.Generate().MakeDMesh();
    }

    static List<DMesh3> TouchingFineBoxGridPlusSlab(int K, int n = 3)
    {
        var list = new List<DMesh3>(K * K + 1);
        for (int ix = 0; ix < K; ++ix)
            for (int iy = 0; iy < K; ++iy)
                list.Add(FineBox(ix, iy, 0, ix + 1, iy + 1, 1, n));
        list.Add(FineBox(-0.5, -0.5, 1, K + 0.5, K + 0.5, 2, n));
        return list;
    }

    static List<DMesh3> DisjointSheets(int count)
    {
        var list = new List<DMesh3>(count);
        for (int i = 0; i < count; ++i) {
            var m = new DMesh3();
            double z = i * 2.0;
            int v0 = m.AppendVertex(new Vector3d(0, 0, z));
            int v1 = m.AppendVertex(new Vector3d(1, 0, z));
            int v2 = m.AppendVertex(new Vector3d(1, 1, z));
            int v3 = m.AppendVertex(new Vector3d(0, 1, z));
            int vc = m.AppendVertex(new Vector3d(0.5, 0.5, z));
            m.AppendTriangle(v0, v1, vc);
            m.AppendTriangle(v1, v2, vc);
            m.AppendTriangle(v2, v3, vc);
            m.AppendTriangle(v3, v0, vc);
            list.Add(m);
        }
        return list;
    }

    static string MeshHash(DMesh3 mesh)
    {
        using var sha = SHA256.Create();
        var buf = new List<byte>(mesh.VertexCount * 24 + mesh.TriangleCount * 12 + 16);
        void PutInt(int v) { buf.Add((byte)v); buf.Add((byte)(v >> 8)); buf.Add((byte)(v >> 16)); buf.Add((byte)(v >> 24)); }
        void PutDouble(double d) { long bits = BitConverter.DoubleToInt64Bits(d); for (int s = 0; s < 64; s += 8) buf.Add((byte)(bits >> s)); }
        PutInt(mesh.VertexCount); PutInt(mesh.TriangleCount);
        foreach (int vid in mesh.VertexIndices()) { PutInt(vid); var p = mesh.GetVertex(vid); PutDouble(p.x); PutDouble(p.y); PutDouble(p.z); }
        foreach (int tid in mesh.TriangleIndices()) { PutInt(tid); var t = mesh.GetTriangle(tid); PutInt(t.a); PutInt(t.b); PutInt(t.c); }
        return BitConverter.ToString(sha.ComputeHash(buf.ToArray())).Replace("-", "");
    }

    struct RunResult
    {
        public double TotalMs;
        public long ArrClassMs;
        public long PairsMs;
        public long IntersectMs;
        public long StacksUs;
        public long RoundAsmMs;
        public int CandidatePairs;
        public int IntersectingPairs;
        public bool UsedLinear;
        public string Hash; // full 256-bit (64 hex char) SHA-256
    }

    static RunResult RunOnce(IList<DMesh3> meshes, bool linear)
    {
        var b = new ExactMeshBoolean(meshes, ExactMeshBoolean.Operations.Union) {
            RegionClipping = true,
            ArrangementLinearCoplanarPairs = linear
        };
        var sw = Stopwatch.StartNew();
        if (!b.Compute())
            throw new Exception(b.Error);
        double ms = sw.Elapsed.TotalMilliseconds;
        long arrCls = 0, rnd = 0, pairsMs = 0, interMs = 0, stacksUs = 0;
        if (b.PhaseMilliseconds != null) {
            foreach (var kv in b.PhaseMilliseconds) {
                if (kv.Key == "rounding" || kv.Key == "assembly" || kv.Key == "simplify")
                    rnd += kv.Value;
                else if (kv.Key.Contains(".") == false)
                    arrCls += kv.Value;
                else if (kv.Key == "intersections.pairs")
                    pairsMs = kv.Value;
                else if (kv.Key == "intersections.intersect")
                    interMs = kv.Value;
                else if (kv.Key == "classification.stacks_us")
                    stacksUs = kv.Value;
            }
        }
        return new RunResult {
            TotalMs = ms,
            ArrClassMs = arrCls,
            PairsMs = pairsMs,
            IntersectMs = interMs,
            StacksUs = stacksUs,
            RoundAsmMs = rnd,
            CandidatePairs = b.Arrangement.CandidatePairs,
            IntersectingPairs = b.Arrangement.IntersectingPairs,
            UsedLinear = b.Arrangement.UsedLinearCoplanarPairs,
            Hash = MeshHash(b.Result)
        };
    }

    // Order-balanced A/B measurement (alternates legacy/stage5 per rep after 2 warmups each to settle Tier-1 JIT).
    // Verifies full 256-bit SHA-256 hash agreement across ALL repetitions of both legacy and stage5.
    static (RunResult legacy, RunResult stage5, bool hashesOk, string hashReport) MeasureAB(IList<DMesh3> meshes, int reps, bool runLegacy)
    {
        for (int w = 0; w < 2; ++w) {
            RunOnce(meshes, true);
            if (runLegacy) RunOnce(meshes, false);
        }

        var legRuns = new List<RunResult>(reps);
        var linRuns = new List<RunResult>(reps);
        for (int r = 0; r < reps; ++r) {
            if ((r & 1) == 0) {
                linRuns.Add(RunOnce(meshes, true));
                if (runLegacy) legRuns.Add(RunOnce(meshes, false));
            } else {
                if (runLegacy) legRuns.Add(RunOnce(meshes, false));
                linRuns.Add(RunOnce(meshes, true));
            }
        }

        string expected = runLegacy ? legRuns[0].Hash : linRuns[0].Hash;
        bool hashesOk = true;
        string mismatch = null;
        if (runLegacy) {
            for (int r = 0; r < legRuns.Count; ++r) {
                if (legRuns[r].Hash != expected) {
                    hashesOk = false;
                    mismatch = $"MISMATCH leg[{r}] {legRuns[r].Hash.Substring(0, 12)}!={expected.Substring(0, 12)}";
                    break;
                }
            }
        }
        if (hashesOk) {
            for (int r = 0; r < linRuns.Count; ++r) {
                if (linRuns[r].Hash != expected) {
                    hashesOk = false;
                    mismatch = $"MISMATCH s5[{r}] {linRuns[r].Hash.Substring(0, 12)}!={expected.Substring(0, 12)}";
                    break;
                }
            }
        }

        RunResult Median(List<RunResult> list)
        {
            list.Sort((x, y) => x.TotalMs.CompareTo(y.TotalMs));
            RunResult res = list[list.Count / 2];
            var arrs = list.Select(x => x.ArrClassMs).OrderBy(x => x).ToList();
            var pairs = list.Select(x => x.PairsMs).OrderBy(x => x).ToList();
            var inters = list.Select(x => x.IntersectMs).OrderBy(x => x).ToList();
            var stacks = list.Select(x => x.StacksUs).OrderBy(x => x).ToList();
            var rnds = list.Select(x => x.RoundAsmMs).OrderBy(x => x).ToList();
            res.ArrClassMs = arrs[arrs.Count / 2];
            res.PairsMs = pairs[pairs.Count / 2];
            res.IntersectMs = inters[inters.Count / 2];
            res.StacksUs = stacks[stacks.Count / 2];
            res.RoundAsmMs = rnds[rnds.Count / 2];
            return res;
        }
        RunResult medLin = Median(linRuns);
        RunResult medLeg = runLegacy ? Median(legRuns) : new RunResult { TotalMs = double.NaN };
        string shortExp = expected.Substring(0, 12);
        string hashReport = !hashesOk ? mismatch : (runLegacy ? $"OK ({shortExp})" : shortExp);
        return (medLeg, medLin, hashesOk, hashReport);
    }

    static void MeasureDisjointSheets(int count)
    {
        List<DMesh3> sheets = DisjointSheets(count);
        bool prevSerial = gParallel.SerialOnThisThread;
        gParallel.SerialOnThisThread = true;
        try {
            new ExactMeshArrangement(DisjointSheets(16)) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = false }.Compute();
            new ExactMeshArrangement(DisjointSheets(16)) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = true }.Compute();

            double legMiB = 0, linMiB = 0, legMs = 0, linMs = 0;
            bool usedLin = false;
            foreach (bool lin in new[] { false, true }) {
                GC.Collect();
                GC.WaitForPendingFinalizers();
                GC.Collect();
                long b0 = GC.GetAllocatedBytesForCurrentThread();
                var sw = Stopwatch.StartNew();
                var arr = new ExactMeshArrangement(sheets) { SelfIntersections = true, RegionClipping = true, LinearCoplanarPairs = lin };
                arr.Compute();
                double ms = sw.Elapsed.TotalMilliseconds;
                long b1 = GC.GetAllocatedBytesForCurrentThread();
                double mib = (b1 - b0) / (1024.0 * 1024.0);
                if (lin) { linMiB = mib; linMs = ms; usedLin = arr.UsedLinearCoplanarPairs; }
                else { legMiB = mib; legMs = ms; }
            }
            Console.WriteLine("\nDisjoint sheets (serial, SelfIntersections = true, 0 candidate pairs):");
            Console.WriteLine("| sheets | linear | legacy MiB | stage5 MiB | legacy ms | stage5 ms |");
            Console.WriteLine("| --- | --- | --- | --- | --- | --- |");
            Console.WriteLine($"| {count} | {(usedLin ? "yes" : "no")} | {legMiB:F2} | {linMiB:F2} | {legMs:F1} | {linMs:F1} |");
        } finally {
            gParallel.SerialOnThisThread = prevSerial;
        }
    }

    static DMesh3 HoleGridBox(Vector3d min, Vector3d max)
    {
        return new TrivialBox3Generator() {
            Box = new Box3d((min + max) * 0.5, (max - min) * 0.5),
            NoSharedVertices = false
        }.Generate().MakeDMesh();
    }

    static DMesh3 HoleGridCylinder(double cx, double cy, double z0, double height, double radius, int slices)
    {
        var m = new CappedCylinderGenerator() {
            BaseRadius = (float)radius,
            TopRadius = (float)radius,
            Height = (float)height,
            Slices = slices,
            NoSharedVertices = false
        }.Generate().MakeDMesh();
        // CappedCylinderGenerator axis is +Y; rotate +Y -> +Z and place base at (cx, cy, z0)
        MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(Vector3d.AxisX, 90));
        MeshTransforms.Translate(m, new Vector3d(cx, cy, z0));
        return m;
    }

    static bool MeasureHoleGridChain(int n)
    {
        // Warmup a 2x2 chain for both modes to settle JIT.
        foreach (bool lin in new[] { false, true }) {
            DMesh3 wCur = HoleGridBox(Vector3d.Zero, new Vector3d(30, 30, 5));
            for (int i = 0; i < 2; ++i)
                for (int j = 0; j < 2; ++j) {
                    var wb = new ExactMeshBoolean(wCur, HoleGridCylinder(10 + 10 * i, 10 + 10 * j, -1, 6, 2.5, 20), ExactMeshBoolean.Operations.Difference) {
                        RegionClipping = true,
                        ArrangementLinearCoplanarPairs = lin
                    };
                    if (!wb.Compute()) throw new Exception(wb.Error);
                    wCur = wb.Result;
                }
        }

        double legTotal = 0, linTotal = 0;
        long legFirst = 0, legLast = 0, linFirst = 0, linLast = 0;
        int linUsedSteps = 0;
        string legHash = null, linHash = null;

        foreach (bool lin in new[] { false, true }) {
            DMesh3 cur = HoleGridBox(Vector3d.Zero, new Vector3d(10 * n + 10, 10 * n + 10, 5));
            var times = new List<long>(n * n);
            int used = 0;
            var swTotal = Stopwatch.StartNew();
            for (int i = 0; i < n; ++i) {
                for (int j = 0; j < n; ++j) {
                    var sw = Stopwatch.StartNew();
                    var b = new ExactMeshBoolean(cur, HoleGridCylinder(10 + 10 * i, 10 + 10 * j, -1, 6, 2.5, 20), ExactMeshBoolean.Operations.Difference) {
                        RegionClipping = true,
                        ArrangementLinearCoplanarPairs = lin
                    };
                    if (!b.Compute())
                        throw new Exception($"Hole ({i},{j}) linear={lin}: {b.Error}");
                    cur = b.Result;
                    times.Add(sw.ElapsedMilliseconds);
                    if (b.Arrangement.UsedLinearCoplanarPairs)
                        used++;
                }
            }
            double totMs = swTotal.Elapsed.TotalMilliseconds;
            int win = Math.Min(50, Math.Max(1, times.Count / 4));
            int skip = times.Count >= 60 ? 5 : 0;
            long first = times.Skip(skip).Take(win).Sum();
            long last = times.Skip(times.Count - win).Sum();
            string h = MeshHash(cur);
            if (lin) {
                linTotal = totMs; linFirst = first; linLast = last; linUsedSteps = used; linHash = h;
            } else {
                legTotal = totMs; legFirst = first; legLast = last; legHash = h;
            }
        }

        bool ok = legHash == linHash;
        string hashStr = ok ? $"OK ({legHash.Substring(0, 12)})" : $"MISMATCH {legHash.Substring(0, 12)}!={linHash.Substring(0, 12)}";
        double legRatio = legFirst > 0 ? (double)legLast / legFirst : 0;
        double linRatio = linFirst > 0 ? (double)linLast / linFirst : 0;
        Console.WriteLine($"\nLongHoleGrid ({n}x{n} = {n * n} sequential 20-gon cylinder holes in plate, Difference):");
        Console.WriteLine("| grid | steps | lin steps | legacy ms | stage5 ms | ratio | leg last/first | s5 last/first | sha256 |");
        Console.WriteLine("| --- | --- | --- | --- | --- | --- | --- | --- | --- |");
        Console.WriteLine($"| {n}x{n} | {n * n} | {linUsedSteps} | {legTotal:F0} | {linTotal:F0} | x{linTotal / Math.Max(legTotal, 0.1):F2} | x{legRatio:F2} ({legLast}/{legFirst}) | x{linRatio:F2} ({linLast}/{linFirst}) | {hashStr} |");
        return ok;
    }

    static DMesh3 FanCylinder(int n)
    {
        var m = new DMesh3();
        int bc = m.AppendVertex(new Vector3d(0, 0, 0)), tc = m.AppendVertex(new Vector3d(0, 0, 10));
        var lo = new int[n];
        var hi = new int[n];
        for (int i = 0; i < n; ++i) {
            double a = 2 * Math.PI * i / n;
            lo[i] = m.AppendVertex(new Vector3d(50 * g3.CoreMathPort.CoreMath.Cos(a), 50 * g3.CoreMathPort.CoreMath.Sin(a), 0));
            hi[i] = m.AppendVertex(new Vector3d(50 * g3.CoreMathPort.CoreMath.Cos(a), 50 * g3.CoreMathPort.CoreMath.Sin(a), 10));
        }
        for (int i = 0; i < n; ++i) {
            int j = (i + 1) % n;
            m.AppendTriangle(lo[i], hi[j], hi[i]); m.AppendTriangle(lo[i], lo[j], hi[j]);
            m.AppendTriangle(tc, hi[i], hi[j]); m.AppendTriangle(bc, lo[j], lo[i]);
        }
        return m;
    }

    static void MeasureFanCap2230(int[] fanSlices, int reps)
    {
        Console.WriteLine($"\nFan-capped cylinder union with sphere on top cap hub (#2230 / #2257 A/B: Step A vs Step B, reps={reps}):");
        Console.WriteLine("| n | cyl tris | total ms (A -> B) | simplify ms (A -> B) | speedup | RemoveDegreeSum (A -> B) | DelaunayScans (A -> B) | removed (A -> B) | tris (A -> B) | sha256 B (32-hex) |");
        Console.WriteLine("| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |");
        DMesh3 ball = new Sphere3Generator_NormalizedCube() { Radius = 6, EdgeVertices = 4 }.Generate().MakeDMesh();
        MeshTransforms.Translate(ball, new Vector3d(0, 0, 10));

        // warmup both modes
        foreach (bool md in new[] { false, true }) {
            var warm = new ExactMeshBoolean(FanCylinder(500), ball, ExactMeshBoolean.Operations.Union) { SimplifyMinDegreeOrder = md };
            if (!warm.Compute())
                throw new Exception(warm.Error);
        }

        var inv = System.Globalization.CultureInfo.InvariantCulture;
        foreach (int n in fanSlices) {
            DMesh3 cyl = FanCylinder(n);
            var totA = new List<double>(reps); var totB = new List<double>(reps);
            var simpA = new List<double>(reps); var simpB = new List<double>(reps);
            long degA = 0, degB = 0, scanA = 0, scanB = 0;
            int remA = 0, remB = 0, triA = 0, triB = 0;
            string hashB = null;
            for (int r = 0; r < reps; ++r) {
                bool[] order = (r % 2 == 0) ? new[] { false, true } : new[] { true, false };
                foreach (bool md in order) {
                    var b = new ExactMeshBoolean(cyl, ball, ExactMeshBoolean.Operations.Union) { SimplifyMinDegreeOrder = md };
                    var sw = Stopwatch.StartNew();
                    if (!b.Compute())
                        throw new Exception(b.Error);
                    double totMs = sw.Elapsed.TotalMilliseconds;
                    double simpMs = b.PhaseMilliseconds != null && b.PhaseMilliseconds.TryGetValue("assembly.simplify_us", out long us)
                        ? us / 1000.0
                        : (b.PhaseMilliseconds != null && b.PhaseMilliseconds.TryGetValue("simplify", out long ms) ? ms : 0);
                    string h = MeshHash(b.Result).Substring(0, 32);
                    if (md) {
                        if (hashB != null && hashB != h)
                            throw new Exception($"Non-deterministic hash at n={n}: {h} != {hashB}");
                        hashB = h;
                        totB.Add(totMs); simpB.Add(simpMs);
                        degB = b.SimplifyRemoveDegreeSum; scanB = b.SimplifyDelaunayScans;
                        remB = b.RemovedVertices; triB = b.Result.TriangleCount;
                    } else {
                        totA.Add(totMs); simpA.Add(simpMs);
                        degA = b.SimplifyRemoveDegreeSum; scanA = b.SimplifyDelaunayScans;
                        remA = b.RemovedVertices; triA = b.Result.TriangleCount;
                    }
                }
            }
            totA.Sort(); totB.Sort(); simpA.Sort(); simpB.Sort();
            double mTotA = totA[reps / 2], mTotB = totB[reps / 2];
            double mSimpA = simpA[reps / 2], mSimpB = simpB[reps / 2];
            Console.WriteLine(string.Format(inv,
                "| {0} | {1} | {2:F1} -> {3:F1} | {4:F1} -> {5:F1} | x{6:F1} | {7:N0} -> {8:N0} | {9:N0} -> {10:N0} | {11} -> {12} | {13} -> {14} | `{15}` |",
                n, 4 * n, mTotA, mTotB, mSimpA, mSimpB, mSimpA / Math.Max(mSimpB, 0.01),
                degA, degB, scanA, scanB, remA, remB, triA, triB, hashB));
        }
    }

    static bool MeasureSimplifyGateAB(int n, int reps)
    {
        // Build the N x N LongHoleGrid chain once, recording exact per-step assembly.simplify_us of the full chain,
        // and run order-balanced in-process A/B (ParallelGate = false vs true vs Parallel = false) on ExactPlanarSimplify
        // over (a) growing large planar plates with a localized removable patch (mirroring LongHoleGrid) and
        // (b) a multi-component subdivided box that takes the parallel path.
        int totalSteps = n * n;
        int win = Math.Min(50, Math.Max(1, totalSteps / 4));
        int skip = totalSteps >= 60 ? 5 : 0;
        DMesh3 cur = HoleGridBox(Vector3d.Zero, new Vector3d(10 * n + 10, 10 * n + 10, 5));
        double totalSimpMs = 0, firstSimpMs = 0, lastSimpMs = 0;
        long totalChainMs = 0;
        var swChain = Stopwatch.StartNew();
        for (int idx = 0; idx < totalSteps; ++idx) {
            int i = idx / n, j = idx % n;
            DMesh3 cyl = HoleGridCylinder(10 + 10 * i, 10 + 10 * j, -1, 6, 2.5, 20);
            var b = new ExactMeshBoolean(cur, cyl, ExactMeshBoolean.Operations.Difference) {
                RegionClipping = true,
                ArrangementLinearCoplanarPairs = true
            };
            if (!b.Compute())
                throw new Exception($"Hole ({i},{j}): {b.Error}");
            double sMs = b.PhaseMilliseconds != null && b.PhaseMilliseconds.TryGetValue("assembly.simplify_us", out long sus)
                ? sus / 1000.0
                : (b.PhaseMilliseconds != null && b.PhaseMilliseconds.TryGetValue("simplify", out long sms) ? sms : 0.0);
            totalSimpMs += sMs;
            if (idx >= skip && idx < skip + win) firstSimpMs += sMs;
            if (idx >= totalSteps - win) lastSimpMs += sMs;
            cur = b.Result;
        }
        totalChainMs = swChain.ElapsedMilliseconds;
        string chainHash = MeshHash(cur);
        Console.WriteLine($"\nLongHoleGrid ({n}x{n}) chain (gated): total={totalChainMs} ms, simplify={totalSimpMs:F1} ms, first{win} simp={firstSimpMs:F1} ms, last{win} simp={lastSimpMs:F1} ms (x{lastSimpMs / Math.Max(firstSimpMs, 0.1):F2}), sha256={chainHash.Substring(0, 12)}");
        Console.WriteLine("\nExactPlanarSimplify try_run_parallel A/B (median ms over reps, fresh ExactPlanarSimplify per call):");
        Console.WriteLine("| case | tris | ungated ms | gated ms | serial ms | speedup (ungated/gated) | bfsVisited (ungated -> gated) | gateSkipped | comps | bitIdentical |");
        Console.WriteLine("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |");

        bool allOk = true;
        var cases = new List<(string name, DMesh3 mesh, Func<Vector3d, bool> keepF)>();
        foreach (int gridN in new[] { 20, 40, 60 }) {
            // Two-sided planar slab (top z=5 + bottom z=0, each gridN x gridN quads) with removable candidates ONLY
            // in two small localized 4x4 patches (top & bottom corner), mirroring LongHoleGrid's 2-plate localized hole.
            var slab = new DMesh3();
            for (int side = 0; side < 2; ++side) {
                double z = side == 0 ? 5.0 : 0.0;
                int vBase = slab.VertexCount;
                for (int iy = 0; iy <= gridN; ++iy)
                    for (int ix = 0; ix <= gridN; ++ix)
                        slab.AppendVertex(new Vector3d(ix, iy, z));
                for (int iy = 0; iy < gridN; ++iy)
                    for (int ix = 0; ix < gridN; ++ix) {
                        int a = vBase + iy * (gridN + 1) + ix;
                        int b = a + 1;
                        int c = a + (gridN + 1) + 1;
                        int d = a + (gridN + 1);
                        if (side == 0) { slab.AppendTriangle(a, b, c); slab.AppendTriangle(a, c, d); }
                        else { slab.AppendTriangle(a, c, b); slab.AppendTriangle(a, d, c); }
                    }
            }
            int gN = gridN;
            cases.Add(($"localized_2plates_{gN}x{gN}", slab,
                (p) => !(p.x >= 1 && p.x <= 4 && p.y >= 1 && p.y <= 4)));
        }
        // Multi-component parallel case: 6-face subdivided box (div=10) with interior vertices removable (6 parallel components)
        {
            int div = 10;
            var box = new DMesh3();
            var map = new Dictionary<(int, int, int), int>();
            Func<int, int, int, int> vert = (ix, iy, iz) => {
                var key = (ix, iy, iz);
                if (map.TryGetValue(key, out int id)) return id;
                id = box.AppendVertex(new Vector3d(2.0 * ix / div, 2.0 * iy / div, 2.0 * iz / div));
                map[key] = id;
                return id;
            };
            Action<int, int, int, int> quad = (a, b, c, d) => { box.AppendTriangle(a, b, c); box.AppendTriangle(a, c, d); };
            for (int u = 0; u < div; ++u)
                for (int v = 0; v < div; ++v) {
                    quad(vert(u, v, 0), vert(u, v + 1, 0), vert(u + 1, v + 1, 0), vert(u + 1, v, 0));
                    quad(vert(u, v, div), vert(u + 1, v, div), vert(u + 1, v + 1, div), vert(u, v + 1, div));
                    quad(vert(u, 0, v), vert(u + 1, 0, v), vert(u + 1, 0, v + 1), vert(u, 0, v + 1));
                    quad(vert(u, div, v), vert(u, div, v + 1), vert(u + 1, div, v + 1), vert(u + 1, div, v));
                    quad(vert(0, u, v), vert(0, u, v + 1), vert(0, u + 1, v + 1), vert(0, u + 1, v));
                    quad(vert(div, u, v), vert(div, u + 1, v), vert(div, u + 1, v + 1), vert(div, u, v + 1));
                }
            cases.Add(("multi_comp_6faces", box,
                (p) => ((p.x == 0 || p.x == 2 ? 1 : 0) + (p.y == 0 || p.y == 2 ? 1 : 0) + (p.z == 0 || p.z == 2 ? 1 : 0)) >= 2));
        }

        foreach (var item in cases) {
            DMesh3 mesh = item.mesh;
            var arrU = new ExactMeshArrangement(new List<DMesh3> { mesh });
            arrU.Compute();
            var tris = new List<Index3i>(mesh.TriangleCount);
            var src = new List<int>(mesh.TriangleCount);
            var flp = new List<bool>(mesh.TriangleCount);
            var keep = new bool[arrU.PointCount];
            foreach (int vid in mesh.VertexIndices())
                keep[arrU.Canonical(arrU.VertexPoints[0][vid])] = item.keepF(mesh.GetVertex(vid));
            for (int t = 0; t < mesh.TriangleCount; ++t) {
                Index3i f = mesh.GetTriangle(t);
                tris.Add(new Index3i(arrU.Canonical(arrU.VertexPoints[0][f.a]), arrU.Canonical(arrU.VertexPoints[0][f.b]), arrU.Canonical(arrU.VertexPoints[0][f.c])));
                src.Add(arrU.MeshTriangles[0][t]);
                flp.Add(false);
            }

            var ungTimes = new List<double>();
            var gatTimes = new List<double>();
            var serTimes = new List<double>();
            int ungBfs = 0, gatBfs = 0, gatComps = 0;
            bool gatSkipped = false;
            List<Index3i> refRes = null;
            bool stepOk = true;

            for (int r = 0; r < Math.Max(reps, 3) + 1; ++r) {
                int[] order = (r % 2 == 0) ? new[] { 0, 1, 2 } : new[] { 2, 1, 0 };
                foreach (int mode in order) {
                    var simp = new ExactPlanarSimplify(arrU, tris, src, flp) {
                        Parallel = mode != 2,
                        ParallelGate = mode == 1
                    };
                    var sw = Stopwatch.StartNew();
                    simp.Run(keep);
                    double ms = sw.Elapsed.TotalMilliseconds;
                    List<Index3i> res = simp.Result();
                    if (refRes == null) {
                        refRes = res;
                    } else if (refRes.Count != res.Count) {
                        stepOk = false;
                    } else {
                        for (int k = 0; k < res.Count; ++k)
                            if (refRes[k] != res[k]) { stepOk = false; break; }
                    }
                    if (r == 0) continue; // warmup
                    if (mode == 0) { ungTimes.Add(ms); ungBfs = simp.ParallelBfsVisited; }
                    else if (mode == 1) { gatTimes.Add(ms); gatBfs = simp.ParallelBfsVisited; gatSkipped = simp.ParallelGateSkipped; gatComps = simp.ParallelComponents; }
                    else { serTimes.Add(ms); }
                }
            }
            if (!stepOk) allOk = false;
            ungTimes.Sort(); gatTimes.Sort(); serTimes.Sort();
            double mUng = ungTimes[ungTimes.Count / 2];
            double mGat = gatTimes[gatTimes.Count / 2];
            double mSer = serTimes[serTimes.Count / 2];
            Console.WriteLine($"| {item.name} | {mesh.TriangleCount} | {mUng:F2} | {mGat:F2} | {mSer:F2} | x{mUng / Math.Max(mGat, 0.01):F2} | {ungBfs} -> {gatBfs} | {(gatSkipped ? "yes" : "no")} | {gatComps} | {(stepOk ? "OK" : "MISMATCH")} |");
        }
        return allOk;
    }

    static bool TryParsePositiveIntList(string raw, out int[] values)
    {
        values = null;
        if (string.IsNullOrWhiteSpace(raw))
            return false;
        string[] parts = raw.Split(',');
        var res = new int[parts.Length];
        for (int i = 0; i < parts.Length; ++i) {
            if (!int.TryParse(parts[i], out int v) || v < 1)
                return false;
            res[i] = v;
        }
        values = res;
        return res.Length > 0;
    }

    static int Main(string[] args)
    {
        int reps = 3;
        int[] rings = { 61, 121, 241, 481, 961 };
        int[] grids = { 4, 16, 22 };
        int sheets = 2048;
        int holes = 15;
        bool spheresOnly = args.Contains("--spheres-only");
        bool gridOnly = args.Contains("--grid-only");
        bool sheetsOnly = args.Contains("--sheets-only");
        bool holesOnly = args.Contains("--holes-only");
        bool simplifyGate = args.Contains("--simplify-gate");
        bool legacy961 = args.Contains("--legacy-961");
        bool fancap2230 = args.Contains("--fancap-2230");
        int[] fanSlices = { 2000, 4000, 8000, 16000 };

        for (int i = 0; i < args.Length; ++i) {
            if (args[i] == "--reps") {
                if (i + 1 >= args.Length || !int.TryParse(args[i + 1], out reps) || reps < 1) {
                    Console.Error.WriteLine("Error: --reps must be an integer >= 1.");
                    return 1;
                }
                i++;
            } else if (args[i] == "--fan-slices") {
                if (i + 1 >= args.Length || !TryParsePositiveIntList(args[i + 1], out fanSlices) || fanSlices.Any(v => v < 3)) {
                    Console.Error.WriteLine("Error: --fan-slices requires a comma-separated list of integers >= 3.");
                    return 1;
                }
                i++;
            } else if (args[i] == "--rings") {
                if (i + 1 >= args.Length || !TryParsePositiveIntList(args[i + 1], out rings)) {
                    Console.Error.WriteLine("Error: --rings requires a comma-separated list of integers >= 1.");
                    return 1;
                }
                i++;
            } else if (args[i] == "--grid") {
                if (i + 1 >= args.Length || !TryParsePositiveIntList(args[i + 1], out grids)) {
                    Console.Error.WriteLine("Error: --grid requires a comma-separated list of integers >= 1.");
                    return 1;
                }
                i++;
            } else if (args[i] == "--sheets") {
                if (i + 1 >= args.Length || !int.TryParse(args[i + 1], out sheets) || sheets < 1) {
                    Console.Error.WriteLine("Error: --sheets must be an integer >= 1.");
                    return 1;
                }
                i++;
            } else if (args[i] == "--holes") {
                if (i + 1 >= args.Length || !int.TryParse(args[i + 1], out holes) || holes < 2) {
                    Console.Error.WriteLine("Error: --holes must be an integer >= 2.");
                    return 1;
                }
                i++;
            }
        }

        if (fancap2230) {
            MeasureFanCap2230(fanSlices, reps);
            return 0;
        }

        if (simplifyGate)
            Console.WriteLine($"cores={Environment.ProcessorCount}, order-balanced A/B (+1 warmup each; reps={Math.Max(reps, 3)})");
        else
            Console.WriteLine($"cores={Environment.ProcessorCount}, order-balanced A/B (+2 warmups each; reps={reps}, capped to 1 at ring>=961; full 256-bit SHA-256 checked across all reps, 12-hex prefix shown)");

        bool anyMismatch = false;
        bool runAll = !spheresOnly && !gridOnly && !sheetsOnly && !holesOnly && !simplifyGate;

        if (runAll) {
            foreach (double dx in new[] { 0.0, 0.25 }) {
                Console.WriteLine(dx == 0 ? "\nCase S (shift of 2 ulps):" : "\nCase R (shift of 0.25):");
                Console.WriteLine("| ring | reps | linear | legacy ms | stage5 ms | ratio | stage5 growth | arr+cls ms | pairs (leg -> s5) | rnd+asm ms | cand pairs (leg -> s5) | inter pairs (leg -> s5) | sha256 |");
                Console.WriteLine("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |");
                double prevTot = 0;
                foreach (int ring in rings) {
                    DMesh3 a = Cylinder((ring + 2) / 4), b = Shifted(a, dx);
                    var meshes = new[] { a, b };
                    bool runLeg = legacy961 || ring <= 481;
                    int rUse = ring >= 961 ? Math.Min(reps, 1) : reps;
                    var (leg, lin, ok, hashStr) = MeasureAB(meshes, rUse, runLeg);
                    if (!ok) anyMismatch = true;
                    string legStr = runLeg ? $"{leg.TotalMs:F0}" : "-";
                    string ratioStr = runLeg ? $"x{lin.TotalMs / Math.Max(leg.TotalMs, 0.1):F2}" : "-";
                    string gTot = prevTot > 0 ? $"x{lin.TotalMs / prevTot:F2}" : "-";
                    string pairsMsStr = runLeg ? $"{leg.PairsMs} -> {lin.PairsMs}" : $"- -> {lin.PairsMs}";
                    string candStr = runLeg ? $"{leg.CandidatePairs} -> {lin.CandidatePairs}" : $"- -> {lin.CandidatePairs}";
                    string interStr = runLeg ? $"{leg.IntersectingPairs} -> {lin.IntersectingPairs}" : $"- -> {lin.IntersectingPairs}";
                    Console.WriteLine($"| {ring} | {rUse} | {(lin.UsedLinear ? "yes" : "no")} | {legStr} | {lin.TotalMs:F0} | {ratioStr} | {gTot} | {lin.ArrClassMs} | {pairsMsStr} | {lin.RoundAsmMs} | {candStr} | {interStr} | {hashStr} |");
                    prevTot = lin.TotalMs;
                }
            }
        }

        if (runAll || spheresOnly) {
            Console.WriteLine("\nCrossing spheres (non-coplanar fallback overhead):");
            Console.WriteLine("| n | triangles | reps | linear | legacy ms | stage5 ms | ratio | arr+cls (leg -> s5) | pairs ms (leg -> s5) | sha256 |");
            Console.WriteLine("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |");
            foreach (int n in new[] { 30, 60, 120 }) {
                var meshes = new[] { Sphere(n, Vector3d.Zero), Sphere(n, new Vector3d(0.3, 0.1, 0.05)) };
                int tris = meshes[0].TriangleCount + meshes[1].TriangleCount;
                var (leg, lin, ok, hashStr) = MeasureAB(meshes, reps, true);
                if (!ok) anyMismatch = true;
                Console.WriteLine($"| {n} | {tris} | {reps} | {(lin.UsedLinear ? "yes" : "no")} | {leg.TotalMs:F0} | {lin.TotalMs:F0} | x{lin.TotalMs / Math.Max(leg.TotalMs, 0.1):F2} | {leg.ArrClassMs} -> {lin.ArrClassMs} | {leg.PairsMs} -> {lin.PairsMs} | {hashStr} |");
            }
        }

        if (runAll || gridOnly) {
            Console.WriteLine("\nMany meshes on one plane (K x K touching FineBox(n = 3) + 1 slab, Union):");
            Console.WriteLine("| K | meshes | reps | linear | legacy ms | stage5 ms | ratio | pairs (leg -> s5) | intersect (leg -> s5) | stacks ms (leg -> s5) | sha256 |");
            Console.WriteLine("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |");
            foreach (int K in grids) {
                List<DMesh3> meshes = TouchingFineBoxGridPlusSlab(K, 3);
                var (leg, lin, ok, hashStr) = MeasureAB(meshes, reps, true);
                if (!ok) anyMismatch = true;
                Console.WriteLine($"| {K} | {meshes.Count} | {reps} | {(lin.UsedLinear ? "yes" : "no")} | {leg.TotalMs:F0} | {lin.TotalMs:F0} | x{lin.TotalMs / Math.Max(leg.TotalMs, 0.1):F2} | {leg.PairsMs} -> {lin.PairsMs} | {leg.IntersectMs} -> {lin.IntersectMs} | {leg.StacksUs / 1000.0:F1} -> {lin.StacksUs / 1000.0:F1} | {hashStr} |");
            }
        }

        if (runAll || sheetsOnly)
            MeasureDisjointSheets(sheets);

        if (runAll || holesOnly) {
            if (!MeasureHoleGridChain(holes))
                anyMismatch = true;
        }

        if (simplifyGate) {
            if (!MeasureSimplifyGateAB(holes, reps))
                anyMismatch = true;
        }

        if (anyMismatch) {
            Console.Error.WriteLine(simplifyGate
                ? "Error: bit-identity mismatch detected in --simplify-gate A/B."
                : "Error: hash mismatch detected between legacy and Stage 5.");
            return 1;
        }
        return 0;
    }
}
