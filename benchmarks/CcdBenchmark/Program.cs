// Benchmark of ContinuousCollision and MeshSweepCollision (docs/internal/design/CCD.md).
//   dotnet run -c Release -- synthetic            random and near-contact queries (filter vs interval path), sphere sweeps
//   dotnet run -c Release -- blade                a blade of 16 triangles against a sphere of 192 to 9,408, one short step
//   dotnet run -c Release -- passing              two spheres that pass or meet on a way of 50 diameters (first contact)
//   dotnet run -c Release -- sample <dir> [ms]    the Apache-2.0 sample of the ToI dataset, fetched by fetch_sample.sh
//                                                 (false negatives, false positives, time per query against the ground truth)
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using g3;

static class Program
{
    static int Main(string[] args)
    {
        if (args.Length >= 1 && args[0] == "synthetic") { Synthetic(); return 0; }
        if (args.Length >= 1 && args[0] == "exact") { Exact(); return 0; }
        if (args.Length >= 1 && args[0] == "passing") return Passing(args.Skip(1).Select(int.Parse).ToArray());
        if (args.Length >= 1 && args[0] == "blade") return Blade();
        if (args.Length >= 2 && args[0] == "sweep") return Sweep(args[1], args.Length >= 3 ? double.Parse(args[2], CultureInfo.InvariantCulture) : 0);
        if (args.Length >= 2 && args[0] == "sample") return Sample(args[1], args.Length >= 3 ? double.Parse(args[2], CultureInfo.InvariantCulture) : 0);
        Console.Error.WriteLine("usage: synthetic | exact | passing [edgeVertices ..] | blade | sample <dir> [minSeparation] | sweep <dir> [minSeparation]");
        return 2;
    }

    static Vector3d V(double x, double y, double z) => new Vector3d(x, y, z);

    // ---- synthetic: the queries of the stage-1 probe (CCD.md section 7.1), now through the library
    static void Synthetic()
    {
        var rnd = new Random(1);
        const int n = 20000;
        Console.WriteLine("kind,offset,class,path,us_per_query,boxes_per_query,collisions");
        foreach (bool easy in new[] { false, true })
            foreach (double offset in new[] { 0.0, 632117.25 })
                foreach (bool vf in new[] { true, false }) {
                    var qs = new List<double[]>();
                    for (int i = 0; i < n; ++i) qs.Add(query(rnd, vf, easy, offset));
                    foreach (bool intervals in new[] { false, true }) {
                        var solver = new CcdSolver { ForceIntervals = intervals };
                        var o = new CcdOptions();
                        long boxes = 0; int hits = 0;
                        // warm-up
                        for (int i = 0; i < 200; ++i) run(solver, qs[i], vf, o);
                        var sw = Stopwatch.StartNew();
                        foreach (var q in qs) { var r = run(solver, q, vf, o); boxes += r.Iterations; if (r.Status != CcdStatus.NoCollision) ++hits; }
                        sw.Stop();
                        Console.WriteLine(FormattableString.Invariant($"{(vf ? "VF" : "EE")},{offset},{(easy ? "random" : "near")},{(intervals ? "interval" : "filter")},{sw.Elapsed.TotalMilliseconds * 1000 / n:F2},{boxes / (double)n:F1},{hits}"));
                    }
                }
        Console.WriteLine();
        Console.WriteLine("sweep,tightening,triangles_each,candidate_pairs,serial_ms,parallel_ms,earliest_toi,earliest_near,max_iterations,mean_iterations");
        foreach (int tighten in new[] { 256, 1024, 4096 })
        foreach (int ev in new[] { 8, 16, 32 }) {
            DMesh3 a = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = ev }.Generate().MakeDMesh();
            DMesh3 b = new DMesh3(a);
            MeshTransforms.Translate(b, V(2.1, 0.2, 0.1));
            var endA = new Vector3d[a.MaxVertexID];
            foreach (int vid in a.VertexIndices()) { Vector3d p = a.GetVertex(vid); endA[vid] = p + V(0.6, 0.05 * p.y, 0.02 * p.z); }
            var endB = new Vector3d[b.MaxVertexID];
            foreach (int vid in b.VertexIndices()) endB[vid] = b.GetVertex(vid) - V(0.3, 0, 0);
            foreach (double ms in new[] { 0.0, 0.01 }) {
                double[] t = new double[2];
                MeshSweepCollision last = null;
                for (int k = 0; k < 2; ++k) {
                    var s = new MeshSweepCollision(a, endA, b, endB) { Parallel = k == 1, CollectAll = true, Options = new CcdOptions { MinSeparation = ms, MaxTighteningIterations = tighten } };
                    s.Compute();     // warm-up
                    var sw = Stopwatch.StartNew();
                    s.Compute();
                    t[k] = sw.Elapsed.TotalMilliseconds;
                    last = s;
                }
                Console.WriteLine(FormattableString.Invariant($"ms={ms},{tighten},{a.TriangleCount},{last.CandidatePairs},{t[0]:F1},{t[1]:F1},{last.EarliestTimeOfImpact:R},{last.EarliestNearContactTime:R},{last.Contacts.Max(c => c.Result.Iterations)},{last.Contacts.Average(c => c.Result.Iterations):F1}"));
            }
        }
    }

    static CcdResult run(CcdSolver s, double[] q, bool vf, CcdOptions o)
    {
        s.Set(V(q[0], q[1], q[2]), V(q[3], q[4], q[5]), V(q[6], q[7], q[8]), V(q[9], q[10], q[11]),
              V(q[12], q[13], q[14]), V(q[15], q[16], q[17]), V(q[18], q[19], q[20]), V(q[21], q[22], q[23]));
        return s.Solve(vf, o);
    }

    static ExactCcdResult runExact(double[] q, bool vf)
    {
        return vf
            ? ExactContinuousCollision.VertexTriangle(
                V(q[0], q[1], q[2]), V(q[3], q[4], q[5]), V(q[6], q[7], q[8]), V(q[9], q[10], q[11]),
                V(q[12], q[13], q[14]), V(q[15], q[16], q[17]), V(q[18], q[19], q[20]), V(q[21], q[22], q[23]))
            : ExactContinuousCollision.EdgeEdge(
                V(q[0], q[1], q[2]), V(q[3], q[4], q[5]), V(q[6], q[7], q[8]), V(q[9], q[10], q[11]),
                V(q[12], q[13], q[14]), V(q[15], q[16], q[17]), V(q[18], q[19], q[20]), V(q[21], q[22], q[23]));
    }

    static void Exact()
    {
        var rnd = new Random(1);
        const int n = 2000;
        Console.WriteLine("kind,offset,class,cons_us,exact_us,cons_hits,exact_hits,fp_removed");
        foreach (bool easy in new[] { false, true })
            foreach (double offset in new[] { 0.0, 632117.25 })
                foreach (bool vf in new[] { true, false }) {
                    var qs = new List<double[]>();
                    for (int i = 0; i < n; ++i) qs.Add(query(rnd, vf, easy, offset));
                    var solver = new CcdSolver();
                    var o = new CcdOptions();
                    for (int i = 0; i < 100; ++i) { run(solver, qs[i], vf, o); runExact(qs[i], vf); }
                    int cHits = 0, eHits = 0;
                    const int rounds = 3;
                    var cMs = new double[rounds];
                    var eMs = new double[rounds];
                    for (int r = 0; r < rounds; ++r) {
                        var swC = Stopwatch.StartNew();
                        int ch = 0;
                        foreach (var q in qs) { if (run(solver, q, vf, o).Status != CcdStatus.NoCollision) ++ch; }
                        swC.Stop();
                        cMs[r] = swC.Elapsed.TotalMilliseconds;
                        cHits = ch;
                        var swE = Stopwatch.StartNew();
                        int eh = 0;
                        foreach (var q in qs) { if (runExact(q, vf).Status == ExactCcdStatus.Collision) ++eh; }
                        swE.Stop();
                        eMs[r] = swE.Elapsed.TotalMilliseconds;
                        eHits = eh;
                    }
                    Array.Sort(cMs);
                    Array.Sort(eMs);
                    Console.WriteLine(FormattableString.Invariant($"{(vf ? "VF" : "EE")},{offset},{(easy ? "random" : "near")},{cMs[rounds / 2] * 1000 / n:F2},{eMs[rounds / 2] * 1000 / n:F2},{cHits},{eHits},{cHits - eHits}"));
                }

        Console.WriteLine();
        Console.WriteLine("sweep,triangles_each,candidate_pairs,cons_serial_ms,exact_serial_ms,cons_parallel_ms,exact_parallel_ms,cons_toi,exact_lo,exact_hi,cons_contacts,exact_contacts");
        foreach (int ev in new[] { 8, 16 }) {
            DMesh3 a = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = ev }.Generate().MakeDMesh();
            DMesh3 b = new DMesh3(a);
            MeshTransforms.Translate(b, V(2.1, 0.2, 0.1));
            var endA = new Vector3d[a.MaxVertexID];
            foreach (int vid in a.VertexIndices()) { Vector3d p = a.GetVertex(vid); endA[vid] = p + V(0.6, 0.05 * p.y, 0.02 * p.z); }
            var endB = new Vector3d[b.MaxVertexID];
            foreach (int vid in b.VertexIndices()) endB[vid] = b.GetVertex(vid) - V(0.3, 0, 0);
            double[] ms = new double[4];
            MeshSweepCollision lastC = null, lastE = null;
            for (int k = 0; k < 4; ++k) {
                bool exact = (k & 1) == 1;
                bool parallel = (k & 2) == 2;
                var s = new MeshSweepCollision(a, endA, b, endB) { Parallel = parallel, ExactCertification = exact, CollectAll = false };
                s.Compute();
                var sw = Stopwatch.StartNew();
                s.Compute();
                ms[k] = sw.Elapsed.TotalMilliseconds;
                if (exact) lastE = s; else lastC = s;
            }
            Console.WriteLine(FormattableString.Invariant($"ms=0,{a.TriangleCount},{lastC.CandidatePairs},{ms[0]:F1},{ms[1]:F1},{ms[2]:F1},{ms[3]:F1},{lastC.EarliestTimeOfImpact:R},{lastE.EarliestTimeOfImpact:R},{lastE.EarliestNearContactTime:R},{lastC.Contacts.Count},{lastE.Contacts.Count}"));
        }

        // Adversarial close-root row (~2^-1747.5 root separation, iterative Sturm stack).
        double p2m999 = ExactPoint3.ScaleB(1.0, -999);
        double p2m1000 = ExactPoint3.ScaleB(1.0, -1000);
        double p2p999 = ExactPoint3.ScaleB(1.0, 999);
        double p2p500 = ExactPoint3.ScaleB(1.0, 500);
        Vector3d ap0 = V(0, 0.25, p2m1000), aa0 = V(0, 0, 0), ab0 = V(1, 0, -p2m999), ac0 = V(0, 1, 0);
        Vector3d ap1 = V(p2p999, 0.25, p2p500), aa1 = V(0, 0, 0), ab1 = V(1, 0, p2p999), ac1 = V(0, 1, 0);
        // Warm up
        ExactContinuousCollision.VertexTriangle(ap0, aa0, ab0, ac0, ap1, aa1, ab1, ac1);
        const int advRounds = 3;
        var advMs = new double[advRounds];
        ExactCcdResult advRes = default;
        for (int r = 0; r < advRounds; ++r) {
            var sw = Stopwatch.StartNew();
            advRes = ExactContinuousCollision.VertexTriangle(ap0, aa0, ab0, ac0, ap1, aa1, ab1, ac1);
            sw.Stop();
            advMs[r] = sw.Elapsed.TotalMilliseconds;
        }
        Array.Sort(advMs);
        Console.WriteLine();
        Console.WriteLine("adversarial,sep_bits,status,median_ms,lo,hi");
        Console.WriteLine(FormattableString.Invariant($"deep_close_roots,1747.5,{advRes.Status},{advMs[advRounds / 2]:F3},{advRes.TimeLo:R},{advRes.TimeHi:R}"));
    }

    // q[0..11] the four points at t = 0, q[12..23] at t = 1 (as the stage-1 probe)
    static double[] query(Random rnd, bool vf, bool easy, double offset)
    {
        var q = new double[24];
        for (int j = 0; j < 24; ++j) q[j] = rnd.NextDouble() - 0.5;
        if (easy) {
            for (int j = 12; j < 24; ++j) q[j] = q[j - 12] + (rnd.NextDouble() - 0.5) * 0.1;
        } else if (vf) {
            for (int ax = 0; ax < 3; ++ax) {
                double cen = (q[3 + ax] + q[6 + ax] + q[9 + ax]) / 3;
                q[ax] = cen + (ax == 2 ? 0.6 : 0) + (rnd.NextDouble() - 0.5) * 0.4;
                q[12 + ax] = cen - (ax == 2 ? 0.6 : 0) + (rnd.NextDouble() - 0.5) * 0.4;
                for (int k = 1; k < 4; ++k) q[12 + 3 * k + ax] = q[3 * k + ax] + (rnd.NextDouble() - 0.5) * 0.05;
            }
        } else {
            for (int k = 2; k < 4; ++k) for (int ax = 0; ax < 3; ++ax) q[12 + 3 * k + ax] = q[3 * k + ax] + (rnd.NextDouble() - 0.5) * 0.05;
            for (int ax = 0; ax < 3; ++ax) {
                double m = (q[6 + ax] + q[9 + ax]) / 2, s = ax == 2 ? 0.6 : 0;
                q[ax] = m + s + (rnd.NextDouble() - .5) * .6; q[3 + ax] = m + s - (rnd.NextDouble() - .5) * .6;
                q[12 + ax] = q[ax] - 2 * s; q[15 + ax] = q[3 + ax] - 2 * s;
            }
        }
        for (int j = 0; j < 24; ++j) q[j] += offset;
        return q;
    }

    // ---- sample: the ToI dataset sample (queries/*.csv: 8 rows per query, 3 rationals per row; mma_bool/*.json)
    static int Sample(string dir, double ms)
    {
        var files = Directory.GetFiles(dir, "*.csv", SearchOption.AllDirectories).Where(f => f.Contains(Path.DirectorySeparatorChar + "queries" + Path.DirectorySeparatorChar)).OrderBy(f => f, StringComparer.Ordinal).ToList();
        if (files.Count == 0) { Console.Error.WriteLine($"no queries under {dir} (run fetch_sample.sh first)"); return 2; }
        Console.WriteLine("scene,file,kind,path,queries,collide_truth,false_negatives,false_positives,iteration_limits,us_per_query,us_max,boxes_mean,boxes_max");
        long fnTotal = 0;
        foreach (string f in files) {
            string scene = Path.GetFileName(Path.GetDirectoryName(Path.GetDirectoryName(f)));
            string name = Path.GetFileNameWithoutExtension(f);
            bool vf = name.EndsWith("vf");
            string truthFile = Path.Combine(Path.GetDirectoryName(Path.GetDirectoryName(f)), "mma_bool", name + "_mma_bool.json");
            bool[] truth = File.ReadAllText(truthFile).Trim().TrimStart('[').TrimEnd(']').Split(',').Select(s => s.Trim() == "true").ToArray();
            List<double[]> qs = read_queries(f);
            if (qs.Count != truth.Length) { Console.Error.WriteLine($"{f}: {qs.Count} queries, {truth.Length} truths"); return 1; }
            foreach (bool intervals in new[] { false, true }) {
                var solver = new CcdSolver { ForceIntervals = intervals };
                var o = new CcdOptions { MinSeparation = ms };
                int fn = 0, fp = 0, lim = 0, coll = 0;
                long boxes = 0; int boxesMax = 0; double tMax = 0;
                for (int i = 0; i < qs.Count; ++i) {
                    long t0 = Stopwatch.GetTimestamp();
                    CcdResult r = run(solver, qs[i], vf, o);
                    double us = (Stopwatch.GetTimestamp() - t0) * 1e6 / Stopwatch.Frequency;
                    tMax = Math.Max(tMax, us);
                    bool hit = r.Status != CcdStatus.NoCollision;
                    if (truth[i]) ++coll;
                    if (truth[i] && hit == false) ++fn;
                    if (truth[i] == false && hit) ++fp;
                    if (r.Status == CcdStatus.IterationLimit) ++lim;
                    boxes += r.Iterations; boxesMax = Math.Max(boxesMax, r.Iterations);
                }
                // time the whole file once more, without per-query timers
                var all = Stopwatch.StartNew();
                for (int i = 0; i < qs.Count; ++i) run(solver, qs[i], vf, o);
                double usPer = all.Elapsed.TotalMilliseconds * 1000 / qs.Count;
                if (ms == 0) fnTotal += fn;
                Console.WriteLine(FormattableString.Invariant($"{scene},{name},{(vf ? "VF" : "EE")},{(intervals ? "interval" : "filter")},{qs.Count},{coll},{fn},{fp},{lim},{usPer:F2},{tMax:F0},{boxes / (double)qs.Count:F1},{boxesMax}"));
            }
        }
        if (ms == 0 && fnTotal > 0) { Console.Error.WriteLine($"{fnTotal} false negatives"); return 1; }
        return 0;
    }

    // ---- sweep: the self sweep of each scene's two frames (frames/*.ply of the sample; same topology), the time of the
    // broad and the narrow phase, serial and parallel
    // two equal spheres, one at rest, the other on a way of 50 diameters through it (hit: they meet at the time 0.48) or beside it
    static int Passing(int[] sizes)
    {
        Console.WriteLine("triangles_each,case,mode,candidate_pairs,ms,status,earliest_toi");
        Vector3d dir = V(1, 0.37, -0.29).Normalized, beside = 1.02 * dir.Cross(Vector3d.AxisZ).Normalized;
        bool ok = true;
        foreach (int ev in sizes.Length > 0 ? sizes : new[] { 12, 32, 64, 96 })
            foreach (bool hit in new[] { true, false })
                foreach (bool parallel in new[] { false, true }) {
                    DMesh3 b = new Sphere3Generator_NormalizedCube() { Radius = 0.5, EdgeVertices = ev }.Generate().MakeDMesh(), a = new DMesh3(b);
                    MeshTransforms.Translate(a, -25 * dir + (hit ? Vector3d.Zero : beside));
                    var endA = new Vector3d[a.MaxVertexID];
                    foreach (int vid in a.VertexIndices()) endA[vid] = a.GetVertex(vid) + 50 * dir;
                    var endB = new Vector3d[b.MaxVertexID];
                    foreach (int vid in b.VertexIndices()) endB[vid] = b.GetVertex(vid);
                    var s = new MeshSweepCollision(a, endA, b, endB) { Parallel = parallel };
                    double best = double.PositiveInfinity;
                    for (int k = 0; k < 4 && (k < 2 || best < 5000); ++k) {
                        var sw = Stopwatch.StartNew();
                        s.Compute();
                        best = Math.Min(best, sw.Elapsed.TotalMilliseconds);
                    }
                    // the known answer: a run with another one is not valid
                    ok &= hit ? s.Status == MeshSweepStatus.Collision && Math.Abs(s.EarliestTimeOfImpact - 0.48) < 0.002 : s.Status == MeshSweepStatus.NoCollision;
                    Console.WriteLine(FormattableString.Invariant($"{a.TriangleCount},{(hit ? "hit" : "miss")},{(parallel ? "parallel" : "serial")},{s.CandidatePairCount},{best:F1},{s.Status},{s.EarliestTimeOfImpact:R}"));
                }
        if (ok == false) Console.Error.WriteLine("wrong answer");
        return ok ? 0 : 1;
    }

    // a small sweeper against a large part (#3756): the median of single calls, each with a new object, after a warm-up
    static int Blade()
    {
        Console.WriteLine("part_triangles,case,total_us,prepare_us,pairs_us,candidate_pairs,kb_per_call,status,earliest_toi");
        bool ok = true;
        foreach (double x in new[] { 0, 0.24 })
            foreach (int ev in new[] { 5, 8, 15, 29 }) {
                var blade = new DMesh3();
                for (int i = 0; i <= 8; ++i) {
                    blade.AppendVertex(V(x - 0.025, -0.3, 0.9 * i / 8 - 0.45));
                    blade.AppendVertex(V(x + 0.025, -0.3, 0.9 * i / 8 - 0.45));
                }
                for (int i = 0; i < 8; ++i) {
                    blade.AppendTriangle(2 * i, 2 * i + 1, 2 * i + 3);
                    blade.AppendTriangle(2 * i, 2 * i + 3, 2 * i + 2);
                }
                DMesh3 part = new Sphere3Generator_NormalizedCube() { Radius = 0.2, EdgeVertices = ev }.Generate().MakeDMesh();
                Vector3d[] endA = blade.Vertices().Select(p => p + V(0, 0.25, 0)).ToArray(), endB = part.Vertices().ToArray();
                const int calls = 1000;
                double[] total = new double[calls], prepare = new double[calls], pairs = new double[calls];
                MeshSweepCollision s = null;
                long bytes = 0;
                for (int k = -2000; k < calls; ++k) {
                    long b0 = GC.GetAllocatedBytesForCurrentThread(), t0 = Stopwatch.GetTimestamp();
                    s = new MeshSweepCollision(blade, endA, part, endB) { Parallel = false };
                    s.Compute();
                    double us = (Stopwatch.GetTimestamp() - t0) * 1e6 / Stopwatch.Frequency;
                    if (k < 0) continue;
                    bytes = GC.GetAllocatedBytesForCurrentThread() - b0;
                    total[k] = us; prepare[k] = 1e6 * s.PrepareSeconds; pairs[k] = 1e6 * s.PairsSeconds;
                }
                foreach (double[] t in new[] { total, prepare, pairs }) Array.Sort(t);
                bool hit = x == 0;
                ok &= hit ? s.Status == MeshSweepStatus.Collision && s.EarliestTimeOfImpact >= 0.399 && s.EarliestTimeOfImpact < 0.41 : s.Status == MeshSweepStatus.NoCollision;
                Console.WriteLine(FormattableString.Invariant($"{part.TriangleCount},{(hit ? "hit" : "miss")},{total[calls / 2]:F0},{prepare[calls / 2]:F0},{pairs[calls / 2]:F0},{s.CandidatePairCount},{bytes / 1024},{s.Status},{s.EarliestTimeOfImpact:R}"));
            }
        if (ok == false) Console.Error.WriteLine("wrong answer");
        return ok ? 0 : 1;
    }

    static int Sweep(string dir, double ms)
    {
        Console.WriteLine("scene,vertices,triangles,mode,candidate_pairs,prepare_ms,pairs_ms,candidates_ms,total_ms,prepare_share,status,earliest_toi,sub_steps,contacts");
        string only = Environment.GetEnvironmentVariable("G3_SWEEP_SCENES");
        foreach (string scene in Directory.GetDirectories(dir).OrderBy(d => d, StringComparer.Ordinal)) {
            if (only != null && only.Split(',').Contains(Path.GetFileName(scene)) == false) continue;
            string frames = Path.Combine(scene, "frames");
            if (Directory.Exists(frames) == false) continue;
            var plys = Directory.GetFiles(frames, "*.ply").OrderBy(f => f, StringComparer.Ordinal).ToArray();
            if (plys.Length < 2) continue;
            DMesh3 m0 = StandardMeshReader.ReadMesh(plys[0]), m1 = StandardMeshReader.ReadMesh(plys[1]);
            if (m0 == null || m1 == null || m0.MaxVertexID != m1.MaxVertexID) { Console.Error.WriteLine($"{scene}: cannot read or different topology"); continue; }
            var end = new Vector3d[m0.MaxVertexID];
            foreach (int vid in m1.VertexIndices()) end[vid] = m1.GetVertex(vid);
            foreach (bool parallel in new[] { false, true }) {
                var s = new MeshSweepCollision(m0, end) { Parallel = parallel, Options = new CcdOptions { MinSeparation = ms } };
                // (G3_SWEEP_ALL=1: every pair, CollectAll; the other settings act on that search only)
                s.CollectAll = Environment.GetEnvironmentVariable("G3_SWEEP_ALL") == "1";
                // (experiments: G3_SWEEP_BLOCK, G3_SWEEP_TASKS override the job sizes, G3_SWEEP_SUBSTEPS the sub-steps)
                if (int.TryParse(Environment.GetEnvironmentVariable("G3_SWEEP_BLOCK"), out int blk) && blk > 0) s.BlockSize = blk;
                if (int.TryParse(Environment.GetEnvironmentVariable("G3_SWEEP_TASKS"), out int tsk) && tsk > 0) s.SelfTasks = tsk;
                if (int.TryParse(Environment.GetEnvironmentVariable("G3_SWEEP_SUBSTEPS"), out int sub) && sub > 0) s.SubSteps = sub;
                // (G3_SWEEP_TREE_DOUBLES: the budget of the sub-step tree, 0 for the filter on the whole-step pairs)
                if (long.TryParse(Environment.GetEnvironmentVariable("G3_SWEEP_TREE_DOUBLES"), out long td) && td >= 0) s.MaxTreeDoubles = td;
                s.Compute();      // warm-up
                var sw = Stopwatch.StartNew();
                s.Compute();
                double total = sw.Elapsed.TotalMilliseconds;
                Console.WriteLine(FormattableString.Invariant($"{Path.GetFileName(scene)},{m0.VertexCount},{m0.TriangleCount},{(parallel ? "parallel" : "serial")},{s.CandidatePairs},{s.PrepareSeconds * 1000:F1},{s.PairsSeconds * 1000:F1},{s.CandidateSeconds * 1000:F1},{total:F1},{s.PrepareSeconds * 1000 / total:F2},{s.Status},{s.EarliestTimeOfImpact:R},{s.SubSteps},{s.Contacts.Count}"));
            }
        }
        return 0;
    }

    static List<double[]> read_queries(string file)
    {
        var rows = new List<double[]>();
        foreach (string line in File.ReadLines(file)) {
            if (line.Length == 0) continue;
            string[] c = line.Split(',');
            var row = new double[3];
            for (int k = 0; k < 3; ++k) row[k] = rational(c[2 * k].Trim(), c[2 * k + 1].Trim());
            rows.Add(row);
        }
        var qs = new List<double[]>();
        for (int i = 0; i + 8 <= rows.Count; i += 8) {
            var q = new double[24];
            for (int r = 0; r < 8; ++r) for (int k = 0; k < 3; ++k) q[3 * r + k] = rows[i + r][k];
            qs.Add(q);
        }
        return qs;
    }

    // num / den with den a power of two and |num| < 2^53: exact in doubles above the subnormal range (else the
    // benchmark stops)
    static double rational(string num, string den)
    {
        var n = System.Numerics.BigInteger.Parse(num, CultureInfo.InvariantCulture);
        var d = System.Numerics.BigInteger.Parse(den, CultureInfo.InvariantCulture);
        if (d.Sign <= 0 || (d & (d - 1)) != 0 || System.Numerics.BigInteger.Abs(n) >= (System.Numerics.BigInteger.One << 53))
            throw new InvalidDataException($"not an exact double: {num}/{den}");
        int k = (int)(d.GetBitLength() - 1);
        double r = (double)n;
        while (k > 0) {
            int step = Math.Min(k, 1000);
            r *= BitConverter.Int64BitsToDouble((long)(1023 - step) << 52);   // 2^-step, exact while r stays normal
            k -= step;
        }
        if (r != 0 && Math.Abs(r) < 2.2250738585072014e-308)
            throw new InvalidDataException($"subnormal: {num}/{den}");
        return r;
    }
}
