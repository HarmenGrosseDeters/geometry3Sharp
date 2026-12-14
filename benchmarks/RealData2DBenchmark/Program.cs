using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Text.Json;
using System.Threading;
using g3;
using g3.Clipper2;

namespace RealData2DBenchmark
{
    public sealed class SubcaseStats
    {
        public string module { get; set; }
        public string name { get; set; }
        public int cases { get; set; }
        public int ok { get; set; }
        public int empty { get; set; }
        public int refused { get; set; }
        public int defect { get; set; }
        public int exception { get; set; }
        public int timeout { get; set; }
        public int over_20s { get; set; }
        public double total_ms { get; set; }
        public double max_ms { get; set; }
        public int pow2_checked { get; set; }
        public int pow2_failed { get; set; }
        public int option_c_cases { get; set; }
        public int max_input_verts { get; set; }
        public int repair_calls { get; set; }
        public int repair_events { get; set; }
        public double repair_sum_abs_delta_grid_sq { get; set; }
        public double repair_sum_signed_delta_grid_sq { get; set; }
        public double repair_max_abs_delta_grid_sq { get; set; }
        public double repair_sum_abs_delta_world { get; set; }
        public double repair_max_abs_delta_world { get; set; }
        public double repair_max_rel_delta { get; set; }
        public List<double> repair_event_abs_grid_sq { get; set; } = new List<double>();
        public List<double> repair_event_signed_grid_sq { get; set; } = new List<double>();
        public List<double> repair_event_abs_world { get; set; } = new List<double>();
        public List<double> repair_event_rel { get; set; } = new List<double>();
        public Dictionary<string, int> refused_kinds { get; set; } = new Dictionary<string, int>();
        public Dictionary<string, int> defect_kinds { get; set; } = new Dictionary<string, int>();
        public Dictionary<string, int> exception_types { get; set; } = new Dictionary<string, int>();
    }

    public sealed class ModelRow
    {
        public string model_id { get; set; }
        public string stratum { get; set; }
        public string load_status { get; set; }
        public int mesh_tris { get; set; }
        public int mesh_verts { get; set; }
        public int submeshes { get; set; }
        public bool is_closed { get; set; }
        public int slices_extracted { get; set; }
        public int slices_nonempty { get; set; }
        public int vertex_height_slices { get; set; }
        public double total_ms { get; set; }
        public bool timed_out_budget { get; set; }
        public int total_cases { get; set; }
        public int total_ok { get; set; }
        public int total_empty { get; set; }
        public int total_refused { get; set; }
        public int total_defect { get; set; }
        public int total_exception { get; set; }
        public int total_timeout { get; set; }
        public int over_20s { get; set; }
        public int pow2_checked { get; set; }
        public int pow2_failed { get; set; }
        public int option_c_cases { get; set; }
        public Dictionary<string, SubcaseStats> subcases { get; set; } = new Dictionary<string, SubcaseStats>();
        public List<string> notable_failures { get; set; } = new List<string>();
    }

    public static class Program
    {
        private static readonly FieldInfo RepairEventLogField =
            typeof(Clipper2Polygons).Assembly
                .GetType("g3.Clipper2.Vendored.ClipperPlanarRepair")?
                .GetField("RepairEventLog", BindingFlags.NonPublic | BindingFlags.Static);

        public static int Main(string[] args)
        {
            if (args.Length == 0)
            {
                Console.Error.WriteLine("Usage: RealData2DBenchmark <canary|selftest|scaling|run> [args...]");
                return 2;
            }

            string cmd = args[0].ToLowerInvariant();
            switch (cmd)
            {
                case "canary":
                    return Canary.RunCanary();
                case "selftest":
                    return Canary.RunOracleSelfTest();
                case "scaling":
                    return RunScalingProbes();
                case "run":
                    if (args.Length < 2)
                    {
                        Console.Error.WriteLine("Usage: RealData2DBenchmark run <mesh_path> [model_id] [stratum] [budget_s]");
                        return 2;
                    }
                    string path = args[1];
                    string modelId = args.Length >= 3 ? args[2] : Path.GetFileNameWithoutExtension(path);
                    string stratum = args.Length >= 4 ? args[3] : "unknown";
                    int budgetS = args.Length >= 5 && int.TryParse(args[4], NumberStyles.Integer, CultureInfo.InvariantCulture, out int bs) ? bs : 120;
                    return RunModel(path, modelId, stratum, budgetS);
                default:
                    Console.Error.WriteLine($"Unknown subcommand: {cmd}");
                    return 2;
            }
        }

        private static int RunScalingProbes()
        {
            var asm = typeof(Clipper2Polygons).Assembly;
            var tRepair = asm.GetType("g3.Clipper2.Vendored.ClipperPlanarRepair", false);
            if (tRepair == null)
            {
                Console.Error.WriteLine("ClipperPlanarRepair not present in this build.");
                return 2;
            }
            var tPoint64 = asm.GetType("g3.Clipper2.Vendored.Point64", true)!;
            var tPath64 = asm.GetType("g3.Clipper2.Vendored.Path64", true)!;
            var tPaths64 = asm.GetType("g3.Clipper2.Vendored.Paths64", true)!;
            var tPolyTree64 = asm.GetType("g3.Clipper2.Vendored.PolyTree64", true)!;
            var tPolyPath64 = asm.GetType("g3.Clipper2.Vendored.PolyPath64", true)!;

            var ctorPt = tPoint64.GetConstructor(new[] { typeof(long), typeof(long) })!;
            var ctorPath = tPath64.GetConstructor(new[] { typeof(int) })!;
            var addPt = tPath64.GetMethod("Add", new[] { tPoint64 })!;
            var ctorPaths = tPaths64.GetConstructor(new[] { typeof(int) })!;
            var addPath = tPaths64.GetMethod("Add", new[] { tPath64 })!;
            var ctorTree = tPolyTree64.GetConstructor(Type.EmptyTypes)!;
            var treeAddChild = tPolyPath64.GetMethod("AddChild", new[] { tPath64 })!;

            var tClipper64 = asm.GetType("g3.Clipper2.Vendored.Clipper64", true)!;
            var tClipType = asm.GetType("g3.Clipper2.Vendored.ClipType", true)!;
            var tFillRule = asm.GetType("g3.Clipper2.Vendored.FillRule", true)!;
            var ctorClipper = tClipper64.GetConstructor(Type.EmptyTypes)!;
            var addSubject = tClipper64.GetMethod("AddSubject", new[] { tPaths64 })!;
            var addClip = tClipper64.GetMethod("AddClip", new[] { tPaths64 })!;
            var executePaths = tClipper64.GetMethod("Execute", new[] { tClipType, tFillRule, tPaths64 })!;
            object clipUnion = Enum.Parse(tClipType, "Union");
            object clipXor = Enum.Parse(tClipType, "Xor");
            object fillNonZero = Enum.Parse(tFillRule, "NonZero");

            var repairPaths = tRepair.GetMethod("RepairPaths", BindingFlags.Public | BindingFlags.Static, null, new[] { tPaths64, typeof(bool), typeof(int) }, null)!;
            var hasDefectTree = tRepair.GetMethod("HasDefect", BindingFlags.Public | BindingFlags.Static, null, new[] { tPolyTree64 }, null)!;
            var hasDefectPaths = tRepair.GetMethod("HasDefect", BindingFlags.Public | BindingFlags.Static, null, new[] { tPaths64 }, null)!;
            var fOutOps = tRepair.GetField("LastOutsideFaceSweepOps", BindingFlags.NonPublic | BindingFlags.Static)!;
            var fDefOps = tRepair.GetField("LastHasDefectSweepOps", BindingFlags.NonPublic | BindingFlags.Static)!;
            var fEdgeOps = tRepair.GetField("LastHasDefectEdgeSweepOps", BindingFlags.NonPublic | BindingFlags.Static)!;
            var fPhase2aOps = tRepair.GetField("LastRepairPhase2aOps", BindingFlags.NonPublic | BindingFlags.Static);
            var fPhase2bOps = tRepair.GetField("LastRepairPhase2bOps", BindingFlags.NonPublic | BindingFlags.Static);
            var fTrig = tRepair.GetField("RepairTriggerCount", BindingFlags.NonPublic | BindingFlags.Static);
            var fDisable = tRepair.GetField("DisableForTesting", BindingFlags.NonPublic | BindingFlags.Static);

            object MakePath(params long[] coords)
            {
                object p = ctorPath.Invoke(new object[] { coords.Length / 2 });
                var ptArgs = new object[2];
                var addArgs = new object[1];
                for (int i = 0; i < coords.Length; i += 2)
                {
                    ptArgs[0] = coords[i];
                    ptArgs[1] = coords[i + 1];
                    addArgs[0] = ctorPt.Invoke(ptArgs);
                    addPt.Invoke(p, addArgs);
                }
                return p;
            }

            object BuildIslands(int c)
            {
                object paths = ctorPaths.Invoke(new object[] { c + 1 });
                addPath.Invoke(paths, new[] { MakePath(-20, 0, -10, 10, -10, 0, -20, 10) });
                for (int i = 0; i < c; ++i)
                {
                    long x0 = i * 10L;
                    addPath.Invoke(paths, new[] { MakePath(x0, 0, x0 + 4, 0, x0 + 4, 4, x0, 4) });
                }
                return paths;
            }

            object BuildOuterWithHoles(int nVerts, int mHoles)
            {
                object outer = ctorPath.Invoke(new object[] { nVerts });
                const double R = 10000000.0;
                var ptArgs = new object[2];
                var addArgs = new object[1];
                for (int i = 0; i < nVerts; ++i)
                {
                    double ang = (2.0 * Math.PI * i) / nVerts;
                    ptArgs[0] = (long)Math.Round(R * Math.Cos(ang));
                    ptArgs[1] = (long)Math.Round(R * Math.Sin(ang));
                    addArgs[0] = ctorPt.Invoke(ptArgs);
                    addPt.Invoke(outer, addArgs);
                }
                object tree = ctorTree.Invoke(null);
                object outerNode = treeAddChild.Invoke(tree, new[] { outer })!;
                int cols = 100;
                for (int k = 0; k < mHoles; ++k)
                {
                    int gx = k % cols;
                    int gy = k / cols;
                    long hx = -4000000L + gx * 80000L;
                    long hy = -4000000L + gy * 80000L;
                    treeAddChild.Invoke(outerNode, new[] { MakePath(hx, hy, hx, hy + 1000L, hx + 1000L, hy + 1000L, hx + 1000L, hy) });
                }
                return tree;
            }

            object BuildDiagonalStrips(int mStrips)
            {
                const long L = 1000000L;
                object paths = ctorPaths.Invoke(new object[] { mStrips });
                for (int k = 0; k < mStrips; ++k)
                {
                    long shift = k * 4L;
                    addPath.Invoke(paths, new[] {
                        MakePath(shift, 0L, shift + 2L, 0L, L + shift + 2L, L, L + shift, L)
                    });
                }
                return paths;
            }

            // JIT warmup
            repairPaths.Invoke(null, new[] { BuildIslands(100), (object)false, (object)20 });
            hasDefectTree.Invoke(null, new[] { BuildOuterWithHoles(200, 20) });
            hasDefectPaths.Invoke(null, new[] { BuildDiagonalStrips(100) });
            {
                object cw = ctorClipper.Invoke(null);
                addSubject.Invoke(cw, new[] { BuildDiagonalStrips(100) });
                executePaths.Invoke(cw, new[] { clipUnion, fillNonZero, ctorPaths.Invoke(new object[] { 100 }) });
            }

            Console.WriteLine("=== ExtractBoundaryCyclesDcel (Islands + Bowtie) Scaling ===");
            foreach (int c in new[] { 2000, 4000, 8000, 16000, 32000 })
            {
                object paths = BuildIslands(c);
                var sw = Stopwatch.StartNew();
                bool ok = (bool)repairPaths.Invoke(null, new[] { paths, (object)false, (object)20 })!;
                sw.Stop();
                long ops = (long)fOutOps.GetValue(null)!;
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "C={0,5}: ok={1}, ms={2,8:F2}, sweepOps={3,10}", c, ok, sw.Elapsed.TotalMilliseconds, ops));
            }

            Console.WriteLine("=== HasDefect(PolyTree64) (OuterVerts, HoleCount) Scaling ===");
            foreach (var (n, m) in new[] { (5000, 1000), (10000, 2000), (20000, 4000), (40000, 8000) })
            {
                object tree = BuildOuterWithHoles(n, m);
                var sw = Stopwatch.StartNew();
                bool defect = (bool)hasDefectTree.Invoke(null, new[] { tree })!;
                sw.Stop();
                long ops = (long)fDefOps.GetValue(null)!;
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "(n={0,5}, m={1,4}): defect={2}, ms={3,8:F2}, sweepOps={4,10}", n, m, defect, sw.Elapsed.TotalMilliseconds, ops));
            }

            Console.WriteLine("=== HasEdgePairDefect (Parallel Diagonal Strips) Scaling ===");
            foreach (int m in new[] { 1000, 2000, 4000, 8000 })
            {
                object strips = BuildDiagonalStrips(m);
                var swDef = Stopwatch.StartNew();
                bool defect = (bool)hasDefectPaths.Invoke(null, new[] { strips })!;
                swDef.Stop();
                long edgeOps = fEdgeOps != null ? (long)fEdgeOps.GetValue(null)! : -1L;

                object outOn = ctorPaths.Invoke(new object[] { m });
                object cOn = ctorClipper.Invoke(null);
                addSubject.Invoke(cOn, new[] { strips });
                var swOn = Stopwatch.StartNew();
                bool okOn = (bool)executePaths.Invoke(cOn, new[] { clipUnion, fillNonZero, outOn })!;
                swOn.Stop();
                int cntOn = ((System.Collections.ICollection)outOn).Count;

                double offMs = -1.0;
                bool okOff = true;
                int cntOff = m;
                if (fDisable != null)
                {
                    bool prev = (bool)fDisable.GetValue(null)!;
                    fDisable.SetValue(null, true);
                    try
                    {
                        object outOff = ctorPaths.Invoke(new object[] { m });
                        object cOff = ctorClipper.Invoke(null);
                        addSubject.Invoke(cOff, new[] { strips });
                        var swOff = Stopwatch.StartNew();
                        okOff = (bool)executePaths.Invoke(cOff, new[] { clipUnion, fillNonZero, outOff })!;
                        swOff.Stop();
                        cntOff = ((System.Collections.ICollection)outOff).Count;
                        offMs = swOff.Elapsed.TotalMilliseconds;
                    }
                    finally
                    {
                        fDisable.SetValue(null, prev);
                    }
                }

                Console.WriteLine(string.Format(
                    CultureInfo.InvariantCulture,
                    "m={0,4}: defect={1}, hasDefectMs={2,8:F2}, edgeSweepOps={3,10}, execOnMs={4,8:F2} (ok={5}, out={6}), execOffMs={7,8:F2} (ok={8}, out={9})",
                    m, defect, swDef.Elapsed.TotalMilliseconds, edgeOps, swOn.Elapsed.TotalMilliseconds, okOn, cntOn, offMs, okOff, cntOff));

                if (defect || !okOn || cntOn != m || !okOff || cntOff != m)
                {
                    Console.Error.WriteLine($"Diagonal strip scaling check failed at m={m}: defect={defect}, okOn={okOn}, cntOn={cntOn}, okOff={okOff}, cntOff={cntOff}");
                    return 2;
                }
            }

            object BuildDiagonalStrips1e7(int mStrips)
            {
                const long L10 = 10_000_000L;
                object paths = ctorPaths.Invoke(new object[] { mStrips });
                for (int k = 0; k < mStrips; ++k)
                {
                    long shift = k * 4L;
                    addPath.Invoke(paths, new[] {
                        MakePath(shift, 0L, shift + 2L, 0L, L10 + shift + 2L, L10, L10 + shift, L10)
                    });
                }
                return paths;
            }

            if (fPhase2aOps != null && fPhase2bOps != null)
            {
                Console.WriteLine("=== RepairPaths (Diagonal Strips + Bowtie) Scaling ===");
                foreach (int m in new[] { 1000, 2000, 4000, 8000 })
                {
                    object paths = BuildDiagonalStrips1e7(m);
                    addPath.Invoke(paths, new[] { MakePath(-100L, 0L, -90L, 10L, -90L, 0L, -100L, 10L) });
                    var sw = Stopwatch.StartNew();
                    bool ok = (bool)repairPaths.Invoke(null, new[] { paths, (object)false, (object)20 })!;
                    sw.Stop();
                    bool def = (bool)hasDefectPaths.Invoke(null, new[] { paths })!;
                    long p2a = (long)fPhase2aOps.GetValue(null)!;
                    long p2b = (long)fPhase2bOps.GetValue(null)!;
                    Console.WriteLine(string.Format(
                        CultureInfo.InvariantCulture,
                        "m={0,4}: ok={1}, defect={2}, ms={3,8:F2}, phase2aOps={4,9}, phase2bOps={5,9}",
                        m, ok, def, sw.Elapsed.TotalMilliseconds, p2a, p2b));
                    if (!ok || def)
                    {
                        Console.Error.WriteLine($"RepairPaths diagonal strip scaling failed at m={m}");
                        return 2;
                    }
                }

                Console.WriteLine("=== Execute(Xor, NonZero) (Diagonal Strips + Xor Witness) Scaling ===");
                foreach (int m in new[] { 1000, 2000, 4000, 8000 })
                {
                    object subXor = BuildDiagonalStrips1e7(m);
                    addPath.Invoke(subXor, new[] { MakePath(-994L, 6L, -1003L, 3L, -1003L, 6L, -994L, -6L) });
                    object clipW = ctorPaths.Invoke(new object[] { 1 });
                    addPath.Invoke(clipW, new[] { MakePath(-1006L, 0L, -997L, 6L, -1000L, -3L, -1003L, 3L, -994L, 6L, -994L, -6L, -994L, 6L, -1000L, -3L) });

                    object cXor = ctorClipper.Invoke(null);
                    addSubject.Invoke(cXor, new[] { subXor });
                    addClip.Invoke(cXor, new[] { clipW });
                    object outXor = ctorPaths.Invoke(new object[] { m + 4 });
                    int trigBefore = fTrig != null ? (int)fTrig.GetValue(null)! : 0;
                    var swOn = Stopwatch.StartNew();
                    bool okXor = (bool)executePaths.Invoke(cXor, new[] { clipXor, fillNonZero, outXor })!;
                    swOn.Stop();
                    int trigDelta = fTrig != null ? (int)fTrig.GetValue(null)! - trigBefore : -1;
                    bool defXor = (bool)hasDefectPaths.Invoke(null, new[] { outXor })!;
                    long p2a = (long)fPhase2aOps.GetValue(null)!;
                    long p2b = (long)fPhase2bOps.GetValue(null)!;

                    double offMs = -1.0;
                    if (fDisable != null)
                    {
                        bool prev = (bool)fDisable.GetValue(null)!;
                        fDisable.SetValue(null, true);
                        try
                        {
                            object cOff = ctorClipper.Invoke(null);
                            addSubject.Invoke(cOff, new[] { subXor });
                            addClip.Invoke(cOff, new[] { clipW });
                            object outOff = ctorPaths.Invoke(new object[] { m + 4 });
                            var swOff = Stopwatch.StartNew();
                            executePaths.Invoke(cOff, new[] { clipXor, fillNonZero, outOff });
                            swOff.Stop();
                            offMs = swOff.Elapsed.TotalMilliseconds;
                        }
                        finally
                        {
                            fDisable.SetValue(null, prev);
                        }
                    }

                    Console.WriteLine(string.Format(
                        CultureInfo.InvariantCulture,
                        "m={0,4}: execOnMs={1,8:F2}, execOffMs={2,8:F2}, phase2aOps={3,9}, phase2bOps={4,9}, triggerDelta={5}, ok={6}, defect={7}",
                        m, swOn.Elapsed.TotalMilliseconds, offMs, p2a, p2b, trigDelta, okXor, defXor));
                    if (!okXor || defXor || trigDelta != 1)
                    {
                        Console.Error.WriteLine($"Execute(Xor) diagonal strip scaling failed at m={m}");
                        return 2;
                    }
                }
            }
            return 0;
        }

        private static double Pow2Near(double x)
        {
            if (!(x > 0) || !double.IsFinite(x)) return Math.ScaleB(1.0, -10);
            int exp = (int)Math.Round(Math.Log2(x));
            exp = Math.Clamp(exp, -80, 80);
            return Math.ScaleB(1.0, exp);
        }

        private static int RunModel(string path, string modelId, string stratum, int budgetSeconds)
        {
            var totalSw = Stopwatch.StartNew();
            var row = new ModelRow
            {
                model_id = modelId,
                stratum = stratum
            };

            SubcaseStats GetStats(string module, string name)
            {
                string key = $"{module}:{name}";
                if (!row.subcases.TryGetValue(key, out var s))
                {
                    s = new SubcaseStats { module = module, name = name };
                    row.subcases[key] = s;
                }
                return s;
            }

            void IncDict(Dictionary<string, int> dict, string key)
            {
                if (string.IsNullOrEmpty(key)) key = "Unknown";
                dict[key] = dict.TryGetValue(key, out int c) ? c + 1 : 1;
            }

            void NoteFailure(string text)
            {
                if (row.notable_failures.Count < 16)
                    row.notable_failures.Add(text);
            }

            using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(Math.Max(5, budgetSeconds)));
            CancellationToken token = cts.Token;

            DMesh3 mesh = Generators.LoadCompactMesh(path, out int submeshes, out string loadErr);
            if (mesh == null)
            {
                row.load_status = "load_failed";
                NoteFailure(string.IsNullOrEmpty(loadErr) ? "ReadFailed" : "ReadFailed");
                totalSw.Stop();
                row.total_ms = Math.Round(totalSw.Elapsed.TotalMilliseconds, 3);
                Console.WriteLine(JsonSerializer.Serialize(row));
                return 0;
            }

            row.load_status = "ok";
            row.mesh_tris = mesh.TriangleCount;
            row.mesh_verts = mesh.VertexCount;
            row.submeshes = submeshes;
            row.is_closed = mesh.IsClosed();

            // Helper wrappers to run timed library + oracle checks cleanly
            void RunDelaunayCase(string name, IReadOnlyList<Vector2d> pts, bool allowScaleCheck)
            {
                var st = GetStats("DelaunayMesh2", name);
                st.cases++;
                row.total_cases++;
                st.max_input_verts = Math.Max(st.max_input_verts, pts.Count);
                if (pts.Count >= 16384)
                {
                    st.option_c_cases++;
                    row.option_c_cases++;
                }

                if (token.IsCancellationRequested)
                {
                    st.timeout++;
                    row.total_timeout++;
                    row.timed_out_budget = true;
                    return;
                }

                var callSw = Stopwatch.StartNew();
                Triangulation2Result res;
                try
                {
                    res = new DelaunayMesh2().Compute(pts, token);
                }
                catch (OperationCanceledException)
                {
                    callSw.Stop();
                    st.timeout++;
                    row.total_timeout++;
                    row.timed_out_budget = true;
                    return;
                }
                catch (Exception ex)
                {
                    callSw.Stop();
                    st.exception++;
                    row.total_exception++;
                    IncDict(st.exception_types, ex.GetType().Name);
                    NoteFailure($"{name}:exc:{ex.GetType().Name}");
                    return;
                }
                callSw.Stop();
                double ms = callSw.Elapsed.TotalMilliseconds;
                st.total_ms += ms;
                if (ms > st.max_ms) st.max_ms = ms;
                if (ms > 20000.0) { st.over_20s++; row.over_20s++; NoteFailure($"{name}:over20s:{ms:F0}ms"); }

                if (res.Status == Triangulation2Status.Failed)
                {
                    st.refused++;
                    row.total_refused++;
                    IncDict(st.refused_kinds, res.FailureKind.ToString());
                    NoteFailure($"{name}:refused:{res.FailureKind}");
                    return;
                }

                if (res.Status == Triangulation2Status.Empty)
                {
                    // Check collinearity oracle so non-collinear Empty returns are caught!
                    if (res.Mesh != null)
                    {
                        var emptyRep = ExactOracles.VerifyDelaunay(pts, res.Mesh);
                        if (!emptyRep.Ok)
                        {
                            st.defect++;
                            row.total_defect++;
                            foreach (var fk in emptyRep.FailureKinds) IncDict(st.defect_kinds, fk);
                            NoteFailure($"{name}:defect:{string.Join(",", emptyRep.FailureKinds)}");
                            return;
                        }
                    }
                    st.empty++;
                    row.total_empty++;
                    return;
                }

                var rep = ExactOracles.VerifyDelaunay(pts, res.Mesh);
                if (!rep.Ok)
                {
                    st.defect++;
                    row.total_defect++;
                    foreach (var fk in rep.FailureKinds) IncDict(st.defect_kinds, fk);
                    NoteFailure($"{name}:defect:{string.Join(",", rep.FailureKinds)}");
                    return;
                }

                st.ok++;
                row.total_ok++;

                if (allowScaleCheck && !token.IsCancellationRequested)
                {
                    foreach (double sc in new[] { Math.ScaleB(1.0, -10), Math.ScaleB(1.0, 10) })
                    {
                        if (token.IsCancellationRequested) break;
                        st.pow2_checked++;
                        row.pow2_checked++;
                        try
                        {
                            var sr = new DelaunayMesh2().Compute(Generators.ScalePoints(pts, sc), token);
                            if (sr.Status != res.Status || !ExactOracles.CheckScaleBitIdentity(res.Mesh, sr.Mesh, sc))
                            {
                                st.pow2_failed++;
                                row.pow2_failed++;
                                NoteFailure($"{name}:pow2_fail:{sc}");
                            }
                        }
                        catch (OperationCanceledException) { row.timed_out_budget = true; break; }
                        catch
                        {
                            st.pow2_failed++;
                            row.pow2_failed++;
                        }
                    }
                }
            }

            void RunCdtCase(
                string moduleName,
                string name,
                ConstrainedMesh2Input cdtInput,
                double snapTol,
                double wedgeTol,
                int? decPlaces,
                bool hasBoundaryRings,
                bool hadBoundaryCrossings,
                bool checkAreaParity,
                bool skipOriginHalfPixelCheck,
                bool checkPow2,
                ConstrainedMesh2Input oracleVerifyInput = null,
                bool allowCarvedRingEdges = false)
            {
                var st = GetStats(moduleName, name);
                st.cases++;
                row.total_cases++;
                st.max_input_verts = Math.Max(st.max_input_verts, cdtInput.Points.Count);
                if (cdtInput.Points.Count >= 16384)
                {
                    st.option_c_cases++;
                    row.option_c_cases++;
                }

                if (token.IsCancellationRequested)
                {
                    st.timeout++;
                    row.total_timeout++;
                    row.timed_out_budget = true;
                    return;
                }

                ConstrainedDelaunayMesh2 MakeCdt() => new ConstrainedDelaunayMesh2
                {
                    ResolveCrossings = true,
                    SnapTolerance = snapTol,
                    WedgeTolerance = wedgeTol,
                    OutputDecimalPlaces = decPlaces
                };

                var callSw = Stopwatch.StartNew();
                ConstrainedTriangulation2Result res;
                try
                {
                    res = MakeCdt().Compute(cdtInput, token);
                }
                catch (OperationCanceledException)
                {
                    callSw.Stop();
                    st.timeout++;
                    row.total_timeout++;
                    row.timed_out_budget = true;
                    return;
                }
                catch (Exception ex)
                {
                    callSw.Stop();
                    st.exception++;
                    row.total_exception++;
                    IncDict(st.exception_types, ex.GetType().Name);
                    NoteFailure($"{name}:exc:{ex.GetType().Name}");
                    return;
                }
                callSw.Stop();
                double ms = callSw.Elapsed.TotalMilliseconds;
                st.total_ms += ms;
                if (ms > st.max_ms) st.max_ms = ms;
                if (ms > 20000.0) { st.over_20s++; row.over_20s++; NoteFailure($"{name}:over20s:{ms:F0}ms"); }

                if (res.Status == Triangulation2Status.Failed)
                {
                    st.refused++;
                    row.total_refused++;
                    IncDict(st.refused_kinds, res.FailureKind.ToString());
                    NoteFailure($"{name}:refused:{res.FailureKind}");
                    return;
                }

                if (res.Status == Triangulation2Status.Empty)
                {
                    st.empty++;
                    row.total_empty++;
                    return;
                }

                bool isSnappedOrCollapsed = snapTol > 0 || decPlaces.HasValue || wedgeTol > 0;
                bool autoMerged = res.Diagnostics != null &&
                    res.Diagnostics.Any(d => d.Contains("automatic tolerance", StringComparison.OrdinalIgnoreCase));
                bool hasOverlapDiag = res.Diagnostics != null &&
                    res.Diagnostics.Any(d => d.Contains("overlap without nesting", StringComparison.OrdinalIgnoreCase));
                var verifyIn = oracleVerifyInput ?? cdtInput;
                var cdtRep = ExactOracles.VerifyCdt(
                    verifyIn, res.Mesh,
                    hasBoundaryRings: hasBoundaryRings,
                    isSnappedOrCollapsed: isSnappedOrCollapsed,
                    hadBoundaryCrossings: hadBoundaryCrossings,
                    checkAreaParity: checkAreaParity,
                    allowApproxAreaParity: autoMerged,
                    allowCarvedRingEdges: allowCarvedRingEdges && (hasOverlapDiag || autoMerged));

                OracleReport srrRep = null;
                if (snapTol > 0 || decPlaces.HasValue)
                {
                    int dp = decPlaces ?? -1;
                    double w = dp >= 0 ? (1.0 / Math.Pow(10.0, dp)) : snapTol;
                    srrRep = ExactOracles.VerifySnapRoundingTopology(
                        res.Mesh, w, dp, cdtInput.Points, skipOriginHalfPixelCheck);
                }

                if (!cdtRep.Ok || (srrRep != null && !srrRep.Ok))
                {
                    st.defect++;
                    row.total_defect++;
                    foreach (var fk in cdtRep.FailureKinds) IncDict(st.defect_kinds, fk);
                    if (srrRep != null)
                        foreach (var fk in srrRep.FailureKinds) IncDict(st.defect_kinds, fk);
                    var allKinds = cdtRep.FailureKinds.Union(srrRep?.FailureKinds ?? Enumerable.Empty<string>());
                    NoteFailure($"{name}:defect:{string.Join(",", allKinds)}");
                    return;
                }

                st.ok++;
                row.total_ok++;

                if (checkPow2 && !decPlaces.HasValue && !token.IsCancellationRequested)
                {
                    foreach (double sc in new[] { Math.ScaleB(1.0, -10), Math.ScaleB(1.0, 10) })
                    {
                        if (token.IsCancellationRequested) break;
                        st.pow2_checked++;
                        row.pow2_checked++;
                        try
                        {
                            var cdtScaled = new ConstrainedDelaunayMesh2
                            {
                                ResolveCrossings = true,
                                SnapTolerance = snapTol * sc,
                                WedgeTolerance = wedgeTol * sc
                            };
                            var sr = cdtScaled.Compute(Generators.ScaleInput(cdtInput, sc), token);
                            if (sr.Status != res.Status || !ExactOracles.CheckScaleBitIdentity(res.Mesh, sr.Mesh, sc))
                            {
                                st.pow2_failed++;
                                row.pow2_failed++;
                                NoteFailure($"{name}:pow2_fail:{sc}");
                            }
                        }
                        catch (OperationCanceledException) { row.timed_out_budget = true; break; }
                        catch
                        {
                            st.pow2_failed++;
                            row.pow2_failed++;
                        }
                    }
                }
            }

            Clipper2Result RunClipperCase(string name, int vertHint, Func<Clipper2Result> call, Func<double, Clipper2Result> scaleCall = null)
            {
                var st = GetStats("Clipper2", name);
                st.cases++;
                row.total_cases++;
                st.max_input_verts = Math.Max(st.max_input_verts, vertHint);

                if (token.IsCancellationRequested)
                {
                    st.timeout++;
                    row.total_timeout++;
                    row.timed_out_budget = true;
                    return null;
                }

                List<double> repairLog = null;
                object prevRepairLog = null;
                if (RepairEventLogField != null)
                {
                    prevRepairLog = RepairEventLogField.GetValue(null);
                    repairLog = new List<double>();
                    RepairEventLogField.SetValue(null, repairLog);
                }

                var callSw = Stopwatch.StartNew();
                Clipper2Result res;
                try
                {
                    res = call();
                }
                catch (Exception ex)
                {
                    callSw.Stop();
                    st.exception++;
                    row.total_exception++;
                    IncDict(st.exception_types, ex.GetType().Name);
                    NoteFailure($"{name}:exc:{ex.GetType().Name}");
                    return null;
                }
                finally
                {
                    if (RepairEventLogField != null)
                        RepairEventLogField.SetValue(null, prevRepairLog);
                }
                callSw.Stop();
                double ms = callSw.Elapsed.TotalMilliseconds;
                st.total_ms += ms;
                if (ms > st.max_ms) st.max_ms = ms;
                if (ms > 20000.0) { st.over_20s++; row.over_20s++; NoteFailure($"{name}:over20s:{ms:F0}ms"); }

                if (!res.Ok)
                {
                    st.refused++;
                    row.total_refused++;
                    IncDict(st.refused_kinds, res.Status.ToString());
                    NoteFailure($"{name}:refused:{res.Status}");
                    return res;
                }

                if (repairLog != null && repairLog.Count >= 4)
                {
                    double scale = res != null && double.IsFinite(res.Frame.Scale) && res.Frame.Scale > 0.0 ? res.Frame.Scale : 0.0;
                    double invScaleSq = scale > 0.0 ? 1.0 / (scale * scale) : 0.0;
                    int evCount = 0;
                    for (int ri = 0; ri + 3 < repairLog.Count; ri += 4)
                    {
                        double preGridSq = repairLog[ri];
                        double postGridSq = repairLog[ri + 1];
                        double absDeltaGridSq = repairLog[ri + 2];
                        double signedDeltaGridSq = repairLog[ri + 3];
                        if (!double.IsFinite(absDeltaGridSq) || !double.IsFinite(signedDeltaGridSq)) continue;
                        double absDeltaWorld = absDeltaGridSq * invScaleSq;
                        if (!double.IsFinite(absDeltaWorld)) absDeltaWorld = 0.0;
                        double denom = Math.Max(Math.Abs(postGridSq), Math.Abs(preGridSq));
                        double rel = denom > 0.0 ? absDeltaGridSq / denom : 0.0;
                        if (!double.IsFinite(rel)) rel = 0.0;
                        evCount++;
                        st.repair_events++;
                        st.repair_sum_abs_delta_grid_sq += absDeltaGridSq;
                        st.repair_sum_signed_delta_grid_sq += signedDeltaGridSq;
                        if (absDeltaGridSq > st.repair_max_abs_delta_grid_sq) st.repair_max_abs_delta_grid_sq = absDeltaGridSq;
                        st.repair_sum_abs_delta_world += absDeltaWorld;
                        if (absDeltaWorld > st.repair_max_abs_delta_world) st.repair_max_abs_delta_world = absDeltaWorld;
                        if (rel > st.repair_max_rel_delta) st.repair_max_rel_delta = rel;
                        st.repair_event_abs_grid_sq.Add(absDeltaGridSq);
                        st.repair_event_signed_grid_sq.Add(signedDeltaGridSq);
                        st.repair_event_abs_world.Add(absDeltaWorld);
                        st.repair_event_rel.Add(rel);
                    }
                    if (evCount > 0) st.repair_calls++;
                }

                var rep = ExactOracles.VerifyClipper2(res.Polygons);
                if (!rep.Ok)
                {
                    st.defect++;
                    row.total_defect++;
                    foreach (var fk in rep.FailureKinds) IncDict(st.defect_kinds, fk);
                    NoteFailure($"{name}:defect:{string.Join(",", rep.FailureKinds)}");
                    return res;
                }

                if (res.Polygons.Count == 0)
                {
                    st.empty++;
                    row.total_empty++;
                }
                else
                {
                    st.ok++;
                    row.total_ok++;
                }

                if (scaleCall != null && !token.IsCancellationRequested)
                {
                    foreach (double sc in new[] { Math.ScaleB(1.0, -10), Math.ScaleB(1.0, 10) })
                    {
                        if (token.IsCancellationRequested) break;
                        st.pow2_checked++;
                        row.pow2_checked++;
                        try
                        {
                            var sr = scaleCall(sc);
                            if (sr.Status != res.Status || !ExactOracles.CheckScaleBitIdentity(res.Polygons, sr.Polygons, sc))
                            {
                                st.pow2_failed++;
                                row.pow2_failed++;
                                NoteFailure($"{name}:pow2_fail:{sc}");
                            }
                        }
                        catch
                        {
                            st.pow2_failed++;
                            row.pow2_failed++;
                        }
                    }
                }
                return res;
            }

            // ------------------ Extract slices & silhouettes ------------------
            var heights = Generators.ComputeSliceHeights(mesh, includeVertexLevel: true);
            var slices = new List<SliceCase>(heights.Count);
            double[] fracs = { 0.10, 0.30, 0.50, 0.70, 0.90 };
            for (int i = 0; i < heights.Count; ++i)
            {
                if (token.IsCancellationRequested) { row.timed_out_budget = true; break; }
                bool isVtx = i >= fracs.Length;
                if (isVtx) row.vertex_height_slices++;
                string tag = isVtx ? "vtx_med" : $"f{fracs[i]:0.00}";
                SliceCase sc = Generators.ExtractSlice(mesh, heights[i], tag, isVtx);
                slices.Add(sc);
                row.slices_extracted++;
                if (sc.RawLoops.Count > 0 || sc.OpenSegments.Count > 0)
                    row.slices_nonempty++;
            }

            SilhouetteCase silZ = !token.IsCancellationRequested ? Generators.ExtractSilhouette(mesh, Vector3d.AxisZ, "sil_z") : null;
            SilhouetteCase silT = !token.IsCancellationRequested ? Generators.ExtractSilhouette(mesh, new Vector3d(1, 2, 3), "sil_tilted") : null;

            // ------------------ Group A: DelaunayMesh2 ------------------
            {
                var xyPts = new List<Vector2d>(mesh.VertexCount);
                foreach (int vid in mesh.VertexIndices())
                {
                    Vector3d v = mesh.GetVertex(vid);
                    xyPts.Add(ExactMath.CanonicalPoint(new Vector2d(v.x, v.y)));
                }
                if (xyPts.Count > 0)
                    RunDelaunayCase("dt_xy", xyPts, allowScaleCheck: xyPts.Count <= 50000);

                var midSlice = slices.FirstOrDefault(s => s.Tag == "f0.50") ?? slices.FirstOrDefault(s => s.RawCdtInput?.Points.Count > 0);
                if (midSlice?.RawCdtInput != null && midSlice.RawCdtInput.Points.Count > 0)
                    RunDelaunayCase("dt_slice_mid", midSlice.RawCdtInput.Points, allowScaleCheck: midSlice.RawCdtInput.Points.Count <= 50000);
            }

            // ------------------ Group B: Clipper2Polygons ------------------
            SliceCase richestValidSlice = null;
            int richestVertCount = 0;

            foreach (var sc in slices)
            {
                if (token.IsCancellationRequested) break;
                if (sc.RawLoops.Count == 0) continue;
                int vcount = sc.RawLoops.Sum(l => l.VertexCount);
                // ClipperResolveResult already executed inside ExtractSlice! Record it cleanly via RunClipperCase with precomputed/re-run?
                // Run via RunClipperCase on the exact BooleanPaths call so timing & exceptions are strictly measured per case.
                var clRes = RunClipperCase("clip_slice_resolve", vcount,
                    () => Clipper2Polygons.BooleanPaths(ClipType.Union, sc.RawLoops, Array.Empty<Polygon2d>(), new Clipper2Options { FillRule = FillRule.EvenOdd }));
                if (clRes != null && clRes.Ok && clRes.Polygons.Count > 0 && ExactOracles.VerifyClipper2(clRes.Polygons).Ok)
                {
                    sc.ResolvedPolygons = clRes.Polygons;
                    sc.ClipperCdtInput = Generators.BuildInputFromGeneralPolygons(clRes.Polygons);
                    int nVerts = clRes.Polygons.Sum(g => g.Outer.VertexCount + g.Holes.Sum(h => h.VertexCount));
                    if (nVerts > richestVertCount)
                    {
                        richestVertCount = nVerts;
                        richestValidSlice = sc;
                    }
                }
            }

            if (silZ != null && silZ.FrontTriangles.Count > 0)
            {
                RunClipperCase("clip_silhouette_z", silZ.FrontTriangles.Count * 3,
                    () => Clipper2Polygons.BooleanPaths(ClipType.Union, silZ.FrontTriangles, Array.Empty<Polygon2d>(), new Clipper2Options { FillRule = FillRule.NonZero }));
            }
            if (silT != null && silT.FrontTriangles.Count > 0)
            {
                RunClipperCase("clip_silhouette_tilted", silT.FrontTriangles.Count * 3,
                    () => Clipper2Polygons.BooleanPaths(ClipType.Union, silT.FrontTriangles, Array.Empty<Polygon2d>(), new Clipper2Options { FillRule = FillRule.NonZero }));
            }

            // Offsets on richest valid slice, capturing ±0.01*D Round and Miter outputs for Group C CDT
            var offsetResultsForCdt = new List<(string tag, List<GeneralPolygon2d> polys)>();
            if (richestValidSlice != null)
            {
                var polys = richestValidSlice.ResolvedPolygons;
                double diag = Generators.BoundingBoxDiag(polys);
                if (diag > 0)
                {
                    double[] fracsOff = { 0.002, -0.002, 0.01, -0.01, 0.05, -0.05 };
                    JoinType[] joins = { JoinType.Round, JoinType.Miter, JoinType.Bevel };
                    foreach (double fr in fracsOff)
                    {
                        foreach (var jt in joins)
                        {
                            if (token.IsCancellationRequested) break;
                            double delta = fr * diag;
                            bool checkPow2 = Math.Abs(Math.Abs(fr) - 0.01) < 1e-9 && (jt == JoinType.Round || jt == JoinType.Miter);
                            var res = RunClipperCase($"clip_offset_{jt.ToString().ToLowerInvariant()}", richestVertCount,
                                () => Clipper2Polygons.Offset(polys, delta, new Clipper2Options { JoinType = jt, MiterLimit = 4.0 }),
                                checkPow2
                                    ? (sc => Clipper2Polygons.Offset(Generators.ScalePolygons(polys, sc), delta * sc, new Clipper2Options { JoinType = jt, MiterLimit = 4.0 }))
                                    : null);
                            if (checkPow2 && res != null && res.Ok && res.Polygons.Count > 0)
                                offsetResultsForCdt.Add(($"cdt_offset_{jt.ToString().ToLowerInvariant()}", res.Polygons));
                        }
                    }
                }
            }

            // Binary Booleans between f0.30 and f0.70 (or first & last non-empty valid resolved slices)
            var validResolved = slices.Where(s => s.ResolvedPolygons != null && s.ResolvedPolygons.Count > 0).ToList();
            if (validResolved.Count >= 2)
            {
                var sA = validResolved.FirstOrDefault(s => s.Tag == "f0.30") ?? validResolved[0];
                var sB = validResolved.FirstOrDefault(s => s.Tag == "f0.70") ?? validResolved[^1];
                if (ReferenceEquals(sA, sB) && validResolved.Count >= 2)
                    sB = ReferenceEquals(sA, validResolved[0]) ? validResolved[1] : validResolved[0];
                int vhint = sA.ResolvedPolygons.Sum(g => g.Outer.VertexCount) + sB.ResolvedPolygons.Sum(g => g.Outer.VertexCount);
                foreach (ClipType op in new[] { ClipType.Union, ClipType.Intersection, ClipType.Difference, ClipType.Xor })
                {
                    bool checkPow2 = op == ClipType.Difference;
                    RunClipperCase($"clip_boolean_{op.ToString().ToLowerInvariant()}", vhint,
                        () => Clipper2Polygons.Boolean(op, sA.ResolvedPolygons, sB.ResolvedPolygons),
                        checkPow2
                            ? (sc => Clipper2Polygons.Boolean(op, Generators.ScalePolygons(sA.ResolvedPolygons, sc), Generators.ScalePolygons(sB.ResolvedPolygons, sc)))
                            : null);
                }
            }

            // ------------------ Group C: ConstrainedDelaunayMesh2 (unsnapped) ------------------
            SliceCase richestRawSlice = null;
            int maxRawVerts = 0;

            foreach (var sc in slices)
            {
                if (token.IsCancellationRequested) break;
                if (sc.RawCdtInput == null || sc.RawCdtInput.Points.Count == 0) continue;
                bool hasOuterRing = sc.RawCdtInput.Rings.Any(r => !r.Hole);
                if (sc.RawCdtInput.Points.Count > maxRawVerts)
                {
                    maxRawVerts = sc.RawCdtInput.Points.Count;
                    richestRawSlice = sc;
                }

                // When an unclean open-path slice also contains outer rings, open segments outside outer rings may be discarded by ring domain fill;
                // build oracle verification view without outside Segments when both Rings and OpenSegments are present.
                ConstrainedMesh2Input rawVerifyIn = sc.RawCdtInput;
                if (hasOuterRing && sc.HasOpenPaths)
                {
                    rawVerifyIn = new ConstrainedMesh2Input();
                    rawVerifyIn.Points.AddRange(sc.RawCdtInput.Points);
                    rawVerifyIn.Rings.AddRange(sc.RawCdtInput.Rings);
                }

                RunCdtCase(
                    "CDT", "cdt_slice_raw", sc.RawCdtInput,
                    snapTol: 0, wedgeTol: 0, decPlaces: null,
                    hasBoundaryRings: hasOuterRing,
                    hadBoundaryCrossings: sc.HasRawCrossings || sc.HasOpenPaths,
                    checkAreaParity: hasOuterRing && !sc.HasOpenPaths && !sc.HasRawCrossings,
                    skipOriginHalfPixelCheck: false,
                    checkPow2: false,
                    oracleVerifyInput: rawVerifyIn,
                    allowCarvedRingEdges: true);
            }

            foreach (var sc in slices)
            {
                if (token.IsCancellationRequested) break;
                if (sc.ClipperCdtInput == null || sc.ClipperCdtInput.Points.Count == 0) continue;
                RunCdtCase(
                    "CDT", "cdt_slice_clipper", sc.ClipperCdtInput,
                    snapTol: 0, wedgeTol: 0, decPlaces: null,
                    hasBoundaryRings: true,
                    hadBoundaryCrossings: false,
                    checkAreaParity: true,
                    skipOriginHalfPixelCheck: false,
                    checkPow2: ReferenceEquals(sc, richestValidSlice) && sc.ClipperCdtInput.Points.Count <= 50000);
            }

            foreach (var (tag, polys) in offsetResultsForCdt)
            {
                if (token.IsCancellationRequested) break;
                var offIn = Generators.BuildInputFromGeneralPolygons(polys);
                if (offIn.Points.Count == 0) continue;
                RunCdtCase(
                    "CDT", tag, offIn,
                    snapTol: 0, wedgeTol: 0, decPlaces: null,
                    hasBoundaryRings: true,
                    hadBoundaryCrossings: false,
                    checkAreaParity: true,
                    skipOriginHalfPixelCheck: false,
                    checkPow2: false);
            }

            if (silZ?.EdgeCdtInput != null && silZ.EdgeCdtInput.Points.Count > 0 && silZ.EdgeCdtInput.Segments.Count > 0)
            {
                RunCdtCase(
                    "CDT", "cdt_silhouette_z", silZ.EdgeCdtInput,
                    snapTol: 0, wedgeTol: 0, decPlaces: null,
                    hasBoundaryRings: false,
                    hadBoundaryCrossings: silZ.HasEdgeCrossings,
                    checkAreaParity: false,
                    skipOriginHalfPixelCheck: false,
                    checkPow2: false);
            }
            if (silT?.EdgeCdtInput != null && silT.EdgeCdtInput.Points.Count > 0 && silT.EdgeCdtInput.Segments.Count > 0)
            {
                RunCdtCase(
                    "CDT", "cdt_silhouette_tilted", silT.EdgeCdtInput,
                    snapTol: 0, wedgeTol: 0, decPlaces: null,
                    hasBoundaryRings: false,
                    hadBoundaryCrossings: silT.HasEdgeCrossings,
                    checkAreaParity: false,
                    skipOriginHalfPixelCheck: false,
                    checkPow2: false);
            }

            // ------------------ Group D: SnapRounding2 via ConstrainedDelaunayMesh2 ------------------
            void RunSnapSuite(string prefix, ConstrainedMesh2Input src, bool hasRings, bool hadCrossings)
            {
                if (src == null || src.Points.Count == 0 || (src.Segments.Count == 0 && src.Rings.Count == 0))
                    return;
                double diag = Generators.BoundingBoxDiag(src);
                if (!(diag > 0)) return;

                double wCoarse = Pow2Near(1e-3 * diag);
                double wFine = Pow2Near(1e-6 * diag);
                bool allowScale = src.Points.Count <= 30000;

                RunCdtCase(
                    "SnapRounding2", $"{prefix}_bin_coarse", src,
                    snapTol: wCoarse, wedgeTol: 0, decPlaces: null,
                    hasBoundaryRings: hasRings, hadBoundaryCrossings: hadCrossings,
                    checkAreaParity: false, skipOriginHalfPixelCheck: false, checkPow2: allowScale);

                RunCdtCase(
                    "SnapRounding2", $"{prefix}_bin_fine", src,
                    snapTol: wFine, wedgeTol: 0, decPlaces: null,
                    hasBoundaryRings: hasRings, hadBoundaryCrossings: hadCrossings,
                    checkAreaParity: false, skipOriginHalfPixelCheck: false, checkPow2: allowScale);

                var normIn = Generators.NormalizeInput(src, 100.0, Vector2d.Zero, out _);
                RunCdtCase(
                    "SnapRounding2", $"{prefix}_dec_norm", normIn,
                    snapTol: 0, wedgeTol: 0, decPlaces: 2,
                    hasBoundaryRings: hasRings, hadBoundaryCrossings: true,
                    checkAreaParity: false, skipOriginHalfPixelCheck: false, checkPow2: false);

                var utmIn = Generators.NormalizeInput(src, 100.0, new Vector2d(632117.25, 5712043.5), out _);
                RunCdtCase(
                    "SnapRounding2", $"{prefix}_dec_utm", utmIn,
                    snapTol: 0, wedgeTol: 0, decPlaces: 2,
                    hasBoundaryRings: hasRings, hadBoundaryCrossings: true,
                    checkAreaParity: false, skipOriginHalfPixelCheck: false, checkPow2: false);

                RunCdtCase(
                    "SnapRounding2", $"{prefix}_wedge", src,
                    snapTol: wCoarse, wedgeTol: 2.0 * wCoarse, decPlaces: null,
                    hasBoundaryRings: hasRings, hadBoundaryCrossings: hadCrossings,
                    checkAreaParity: false, skipOriginHalfPixelCheck: true, checkPow2: false);
            }

            if (richestRawSlice?.RawCdtInput != null)
            {
                bool hasRings = richestRawSlice.RawCdtInput.Rings.Any(r => !r.Hole);
                RunSnapSuite("snap_slice", richestRawSlice.RawCdtInput, hasRings, richestRawSlice.HasRawCrossings || richestRawSlice.HasOpenPaths);
            }
            if (silT?.EdgeCdtInput != null)
            {
                RunSnapSuite("snap_sil", silT.EdgeCdtInput, false, silT.HasEdgeCrossings);
            }

            totalSw.Stop();
            row.total_ms = Math.Round(totalSw.Elapsed.TotalMilliseconds, 3);
            Console.WriteLine(JsonSerializer.Serialize(row));
            return 0;
        }
    }
}
