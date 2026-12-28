// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Reflection;
using g3;
using gs;

// Measures the cost of exact self-intersection checking after ArapMeshDeformer and BiharmonicMeshDeformer
// on real Thingi10K meshes (compatible with .github/workflows/real-data-run.yml).
// Reads DeformerCrossingChecker.LastCheckTicks via reflection for noise-free check-only timings.
// Usage: DeformerCrossingBenchmark <data-dir>
class Program
{
    static FieldInfo lastCheckTicksField;

    static double LastCheckMs()
    {
        if (lastCheckTicksField == null) return double.NaN;
        long ticks = (long)lastCheckTicksField.GetValue(null);
        return ticks * (1000.0 / Stopwatch.Frequency);
    }

    static Dictionary<int, Vector3d> MakeHandles(DMesh3 m, double frac, double pinBottomFrac = 0.05)
    {
        var b = m.GetBounds();
        double zLo = b.Min.z + pinBottomFrac * b.Depth;
        double zHi = b.Max.z - 0.05 * b.Depth;
        double shift = frac * b.DiagonalLength;
        var h = new Dictionary<int, Vector3d>();
        foreach (int vid in m.VertexIndices()) {
            Vector3d p = m.GetVertex(vid);
            if (p.z <= zLo) h[vid] = p;
            else if (p.z >= zHi) h[vid] = p + new Vector3d(shift, 0, 0);
        }
        return h;
    }

    static bool RunCanary()
    {
        var bar = new GridBox3Generator {
            Box = new Box3d(new Vector3d(2, 0.5, 0.5), new Vector3d(2, 0.5, 0.5)),
            EdgeVertices = 3
        }.Generate().MakeDMesh();
        var b = bar.GetBounds();
        Dictionary<int, Vector3d> H(double dx)
        {
            var h = new Dictionary<int, Vector3d>();
            foreach (int vid in bar.VertexIndices()) {
                Vector3d p = bar.GetVertex(vid);
                if (p.x <= b.Min.x + 0.05 * b.Width) h[vid] = p;
                else if (p.x >= b.Max.x - 0.05 * b.Width) h[vid] = p + new Vector3d(dx, 0, 0);
            }
            return h;
        }
        Dictionary<int, Vector3d> HCross()
        {
            var h = H(-3.5);
            foreach (int vid in bar.VertexIndices()) {
                Vector3d p = bar.GetVertex(vid);
                if (p.x >= b.Max.x - 0.05 * b.Width) h[vid] = p + new Vector3d(-3.5, 0.2, 0.15);
                else if (Math.Abs(p.x - b.Center.x) < 0.05 * b.Width) h[vid] = p;
            }
            return h;
        }
        var arap = new ArapMeshDeformer(bar);
        arap.Options.CheckSelfIntersections = true;
        var ac = arap.Compute(H(0.2));
        var ax = arap.Compute(HCross());
        if (ac.SelfIntersections != ArapMeshDeformer.SelfIntersectionStatus.Clean ||
            ax.SelfIntersections != ArapMeshDeformer.SelfIntersectionStatus.Intersects ||
            !MeshRepairMetrics.HasSelfIntersections(ax.Mesh)) {
            Console.WriteLine("CANARY FAIL arap");
            return false;
        }
        var bih = new BiharmonicMeshDeformer(bar);
        bih.Options.CheckSelfIntersections = true;
        var bc = bih.Compute(H(0.2));
        var bx = bih.Compute(HCross());
        if (bc.SelfIntersections != BiharmonicMeshDeformer.SelfIntersectionStatus.Clean ||
            bx.SelfIntersections != BiharmonicMeshDeformer.SelfIntersectionStatus.Intersects ||
            !MeshRepairMetrics.HasSelfIntersections(bx.Mesh)) {
            Console.WriteLine("CANARY FAIL biharmonic");
            return false;
        }
        Console.WriteLine("CANARY PASS");
        return true;
    }

    static double Median(List<double> v)
    {
        if (v.Count == 0) return double.NaN;
        var s = v.OrderBy(x => x).ToList();
        int n = s.Count;
        return n % 2 == 1 ? s[n / 2] : 0.5 * (s[n / 2 - 1] + s[n / 2]);
    }

    static int Main(string[] args)
    {
        string dataDir = args.Length > 0 ? args[args.Length - 1] : null;
        if (string.IsNullOrEmpty(dataDir) || !Directory.Exists(dataDir)) {
            Console.Error.WriteLine("usage: DeformerCrossingBenchmark <data-dir>");
            return 2;
        }
        Type checkerType = typeof(ArapMeshDeformer).Assembly.GetType("g3.DeformerCrossingChecker");
        lastCheckTicksField = checkerType?.GetField("LastCheckTicks", BindingFlags.Static | BindingFlags.NonPublic);
        if (lastCheckTicksField == null) {
            Console.Error.WriteLine("warning: LastCheckTicks field not found");
        }
        if (!RunCanary())
            return 1;

        var files = Directory.GetFiles(dataDir)
            .Where(f => {
                string ext = Path.GetExtension(f).ToLowerInvariant();
                return ext == ".stl" || ext == ".obj" || ext == ".ply" || ext == ".off" || ext == ".3mf";
            })
            .OrderBy(f => Path.GetFileName(f), StringComparer.Ordinal)
            .ToList();

        Console.WriteLine($"processor_count={Environment.ProcessorCount} files={files.Count}");
        Console.WriteLine("model,tris,deformer,mode,off_ms,plain_ms,fast_ms,plain_pct,fast_pct,verdict,parity");

        var plainPct = new Dictionary<string, List<double>>();
        var fastPct = new Dictionary<string, List<double>>();
        void Record(string key, double p, double f)
        {
            if (!plainPct.ContainsKey(key)) { plainPct[key] = new List<double>(); fastPct[key] = new List<double>(); }
            plainPct[key].Add(p);
            fastPct[key].Add(f);
        }

        int passed = 0;
        int parityFailures = 0;

        foreach (var file in files) {
            string name = Path.GetFileNameWithoutExtension(file);
            DMesh3 m;
            try {
                m = new DMesh3(StandardMeshReader.ReadMergedMesh(file), true);
            } catch (Exception ex) {
                Console.WriteLine($"{name},0,load,skip,0,0,0,0,0,{ex.GetType().Name},n/a");
                passed++;
                continue;
            }
            int tris = m.TriangleCount;
            if (tris < 4) {
                Console.WriteLine($"{name},{tris},load,skip_small,0,0,0,0,0,ok,n/a");
                passed++;
                continue;
            }
            int reps = tris <= 40000 ? 3 : 1;
            bool? lazyRestSi = null;
            bool PlainRestSi()
            {
                if (!lazyRestSi.HasValue) lazyRestSi = MeshRepairMetrics.HasSelfIntersections(m);
                return lazyRestSi.Value;
            }
            bool modelOk = true;

            // ARAP single-shot small (0.01) & large (0.15)
            foreach (var (mode, frac) in new[] { ("small", 0.01), ("large", 0.15) }) {
                var h = MakeHandles(m, frac);
                var offTimes = new List<double>(reps);
                var pTimes = new List<double>(reps);
                var fTimes = new List<double>(reps);
                ArapMeshDeformer.SelfIntersectionStatus fVerdict = ArapMeshDeformer.SelfIntersectionStatus.NotChecked;
                ArapMeshDeformer.SelfIntersectionStatus pVerdict = ArapMeshDeformer.SelfIntersectionStatus.NotChecked;
                ArapMeshDeformer.Status st = ArapMeshDeformer.Status.InvalidInput;
                for (int r = 0; r < reps; r++) {
                    var sw = Stopwatch.StartNew();
                    var rOff = new ArapMeshDeformer(m).Compute(h);
                    sw.Stop();
                    st = rOff.Status;
                    if (rOff.Mesh == null) break;
                    offTimes.Add(sw.Elapsed.TotalMilliseconds);

                    sw.Restart();
                    bool pSi = MeshRepairMetrics.HasSelfIntersections(rOff.Mesh);
                    pVerdict = !pSi ? ArapMeshDeformer.SelfIntersectionStatus.Clean
                        : (PlainRestSi() ? ArapMeshDeformer.SelfIntersectionStatus.InputIntersects : ArapMeshDeformer.SelfIntersectionStatus.Intersects);
                    sw.Stop();
                    pTimes.Add(sw.Elapsed.TotalMilliseconds);

                    var dFast = new ArapMeshDeformer(m);
                    dFast.Options.CheckSelfIntersections = true;
                    var rFast = dFast.Compute(h);
                    fTimes.Add(LastCheckMs());
                    fVerdict = rFast.SelfIntersections;
                }
                if (offTimes.Count == 0) {
                    Console.WriteLine($"{name},{tris},ARAP,{mode},0,0,0,0,0,{st},n/a");
                    continue;
                }
                bool parity = fVerdict == pVerdict;
                if (!parity) { parityFailures++; modelOk = false; }
                double offMs = Median(offTimes), pMs = Median(pTimes), fMs = Median(fTimes);
                double pp = offMs > 0 ? 100.0 * pMs / offMs : 0;
                double fp = offMs > 0 ? 100.0 * fMs / offMs : 0;
                Record($"ARAP/{mode}", pp, fp);
                Console.WriteLine($"{name},{tris},ARAP,{mode},{offMs:F1},{pMs:F1},{fMs:F1},{pp:F1}%,{fp:F1}%,{fVerdict},{(parity ? "OK" : "MISMATCH")}");
            }

            // ARAP interactive drag5 (global & local)
            foreach (var (mode, pinFrac) in new[] { ("drag5", 0.05), ("drag5_local", 0.80) }) {
                var h0 = MakeHandles(m, 0.01, pinFrac);
                if (h0.Count >= m.VertexCount) {
                    Console.WriteLine($"{name},{tris},ARAP,{mode},0,0,0,0,0,all_handles,n/a");
                    continue;
                }
                var dOff = new ArapMeshDeformer(m);
                var prepOff = dOff.Prepare(h0.Keys);
                if (prepOff.Status != ArapMeshDeformer.Status.Success) {
                    Console.WriteLine($"{name},{tris},ARAP,{mode},0,0,0,0,0,{prepOff.Status},n/a");
                    continue;
                }
                var dFast = new ArapMeshDeformer(m);
                dFast.Options.CheckSelfIntersections = true;
                var prepFast = dFast.Prepare(h0.Keys);
                double offSum = 0, pSum = 0, fSum = 0;
                int hits = 0;
                bool parity = true;
                for (int s = 1; s <= 5; s++) {
                    var h = MakeHandles(m, 0.01 * s, pinFrac);
                    var sw = Stopwatch.StartNew();
                    var rOff = dOff.Solve(prepOff, h);
                    sw.Stop();
                    offSum += sw.Elapsed.TotalMilliseconds;
                    var pVerdict = ArapMeshDeformer.SelfIntersectionStatus.NotChecked;
                    if (rOff.Mesh != null) {
                        sw.Restart();
                        bool pSi = MeshRepairMetrics.HasSelfIntersections(rOff.Mesh);
                        if (pSi) hits++;
                        pVerdict = !pSi ? ArapMeshDeformer.SelfIntersectionStatus.Clean
                            : (PlainRestSi() ? ArapMeshDeformer.SelfIntersectionStatus.InputIntersects : ArapMeshDeformer.SelfIntersectionStatus.Intersects);
                        sw.Stop();
                        pSum += sw.Elapsed.TotalMilliseconds;
                    }
                    var rFast = dFast.Solve(prepFast, h);
                    fSum += LastCheckMs();
                    if (rFast.SelfIntersections != pVerdict) { parity = false; parityFailures++; modelOk = false; }
                }
                double pp = offSum > 0 ? 100.0 * pSum / offSum : 0;
                double fp = offSum > 0 ? 100.0 * fSum / offSum : 0;
                Record($"ARAP/{mode}", pp, fp);
                Console.WriteLine($"{name},{tris},ARAP,{mode},{offSum:F1},{pSum:F1},{fSum:F1},{pp:F1}%,{fp:F1}%,hits={hits},{(parity ? "OK" : "MISMATCH")}");
            }

            // Biharmonic single-shot small & large
            foreach (var (mode, frac) in new[] { ("small", 0.01), ("large", 0.15) }) {
                var h = MakeHandles(m, frac);
                var offTimes = new List<double>(reps);
                var pTimes = new List<double>(reps);
                var fTimes = new List<double>(reps);
                BiharmonicMeshDeformer.SelfIntersectionStatus fVerdict = BiharmonicMeshDeformer.SelfIntersectionStatus.NotChecked;
                BiharmonicMeshDeformer.SelfIntersectionStatus pVerdict = BiharmonicMeshDeformer.SelfIntersectionStatus.NotChecked;
                BiharmonicMeshDeformer.Status st = BiharmonicMeshDeformer.Status.InvalidInput;
                for (int r = 0; r < reps; r++) {
                    var sw = Stopwatch.StartNew();
                    var rOff = new BiharmonicMeshDeformer(m).Compute(h);
                    sw.Stop();
                    st = rOff.Status;
                    if (rOff.Mesh == null) break;
                    offTimes.Add(sw.Elapsed.TotalMilliseconds);

                    sw.Restart();
                    bool pSi = MeshRepairMetrics.HasSelfIntersections(rOff.Mesh);
                    pVerdict = !pSi ? BiharmonicMeshDeformer.SelfIntersectionStatus.Clean
                        : (PlainRestSi() ? BiharmonicMeshDeformer.SelfIntersectionStatus.InputIntersects : BiharmonicMeshDeformer.SelfIntersectionStatus.Intersects);
                    sw.Stop();
                    pTimes.Add(sw.Elapsed.TotalMilliseconds);

                    var dFast = new BiharmonicMeshDeformer(m);
                    dFast.Options.CheckSelfIntersections = true;
                    var rFast = dFast.Compute(h);
                    fTimes.Add(LastCheckMs());
                    fVerdict = rFast.SelfIntersections;
                }
                if (offTimes.Count == 0) {
                    Console.WriteLine($"{name},{tris},Biharmonic,{mode},0,0,0,0,0,{st},n/a");
                    continue;
                }
                bool parity = fVerdict == pVerdict;
                if (!parity) { parityFailures++; modelOk = false; }
                double offMs = Median(offTimes), pMs = Median(pTimes), fMs = Median(fTimes);
                double pp = offMs > 0 ? 100.0 * pMs / offMs : 0;
                double fp = offMs > 0 ? 100.0 * fMs / offMs : 0;
                Record($"Biharmonic/{mode}", pp, fp);
                Console.WriteLine($"{name},{tris},Biharmonic,{mode},{offMs:F1},{pMs:F1},{fMs:F1},{pp:F1}%,{fp:F1}%,{fVerdict},{(parity ? "OK" : "MISMATCH")}");
            }

            // Biharmonic drag5 (global & local)
            foreach (var (mode, pinFrac) in new[] { ("drag5", 0.05), ("drag5_local", 0.80) }) {
                var dOff = new BiharmonicMeshDeformer(m);
                var dFast = new BiharmonicMeshDeformer(m);
                dFast.Options.CheckSelfIntersections = true;
                double offSum = 0, pSum = 0, fSum = 0;
                int okCnt = 0, hits = 0;
                bool parity = true;
                for (int s = 1; s <= 5; s++) {
                    var h = MakeHandles(m, 0.01 * s, pinFrac);
                    var sw = Stopwatch.StartNew();
                    var rOff = dOff.Compute(h);
                    sw.Stop();
                    offSum += sw.Elapsed.TotalMilliseconds;
                    if (rOff.Mesh != null) {
                        okCnt++;
                        sw.Restart();
                        bool pSi = MeshRepairMetrics.HasSelfIntersections(rOff.Mesh);
                        if (pSi) hits++;
                        var pVerdict = !pSi ? BiharmonicMeshDeformer.SelfIntersectionStatus.Clean
                            : (PlainRestSi() ? BiharmonicMeshDeformer.SelfIntersectionStatus.InputIntersects : BiharmonicMeshDeformer.SelfIntersectionStatus.Intersects);
                        sw.Stop();
                        pSum += sw.Elapsed.TotalMilliseconds;
                        var rFast = dFast.Compute(h);
                        fSum += LastCheckMs();
                        if (rFast.SelfIntersections != pVerdict) { parity = false; parityFailures++; modelOk = false; }
                    }
                }
                if (okCnt == 5) {
                    double pp = offSum > 0 ? 100.0 * pSum / offSum : 0;
                    double fp = offSum > 0 ? 100.0 * fSum / offSum : 0;
                    Record($"Biharmonic/{mode}", pp, fp);
                    Console.WriteLine($"{name},{tris},Biharmonic,{mode},{offSum:F1},{pSum:F1},{fSum:F1},{pp:F1}%,{fp:F1}%,hits={hits},{(parity ? "OK" : "MISMATCH")}");
                } else {
                    Console.WriteLine($"{name},{tris},Biharmonic,{mode},{offSum:F1},0,0,0,0,ok={okCnt}/5,n/a");
                }
            }

            if (modelOk) passed++;
        }

        Console.WriteLine("=== MEDIAN OVERHEAD % (plain vs fast reused checker, check-only ms) ===");
        foreach (var k in plainPct.Keys.OrderBy(x => x))
            Console.WriteLine($"{k,-22} plain={Median(plainPct[k]):F1}%  fast={Median(fastPct[k]):F1}%  (n={plainPct[k].Count})");

        Console.WriteLine($"REAL-DATA SUMMARY: cases={files.Count} passed={passed} parity_failures={parityFailures}");
        return parityFailures == 0 && passed == files.Count ? 0 : 1;
    }
}
