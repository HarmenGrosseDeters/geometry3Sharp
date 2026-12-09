using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text.Json;
using g3;
using gs;

namespace MeshRepairBenchmark
{
    // A/B measurement for the opt-in localized replay prototype in Reducer (#2429 solidify Pass 2 and #2226 wrap simplify).
    // Usage:
    //   MeshRepairBenchmark --replay-bench solidify <meshfile>   (respects BENCH_SAFE_ROUNDING=0)
    //   MeshRepairBenchmark --replay-bench wrappipe <meshfile>   (respects BENCH_WRAP_ALPHA, BENCH_WRAP_OFFSET, BENCH_WRAP_THREADS)
    // Prints one JSON line with baseline vs localized-replay times, NotCleanReason, certified symmetric Hausdorff deviation
    // between the two results, and Reducer.LocalizedReplayStats diagnostics.
    internal static class ReplayBench
    {
        public static int Run(string[] args)
        {
            if (args.Length < 2) {
                Console.Error.WriteLine("usage: --replay-bench <solidify|wrappipe> <meshfile>");
                return 2;
            }
            string mode = args[0];
            string file = args[1];
            var r = new Dictionary<string, object>();
            r["bench"] = "replay";
            r["mode"] = mode;
            r["file"] = Path.GetFileName(file);
            try {
                DMesh3 input = LoadMesh(file);
                if (input == null || input.TriangleCount == 0) {
                    r["status"] = "load_failed";
                    Emit(r);
                    return 0;
                }
                r["input_tris"] = input.TriangleCount;
                r["input_diag"] = MeshRepairMetrics.TriangleBounds(input).DiagonalLength;

                if (mode == "solidify")
                    RunSolidify(input, r);
                else if (mode == "wrappipe")
                    RunWrapPipe(input, r);
                else {
                    Console.Error.WriteLine("unknown --replay-bench mode: " + mode);
                    return 2;
                }
                r["status"] = "ok";
            } catch (Exception e) {
                r["status"] = "exception";
                r["error"] = e.GetType().Name + ": " + e.Message;
            }
            Emit(r);
            return 0;
        }

        static DMesh3 LoadMesh(string file)
        {
            var builder = new DMesh3Builder();
            IOReadResult rr = StandardMeshReader.ReadFile(file, new ReadOptions(), builder);
            if (rr.code != IOCode.Ok || builder.Meshes.Count == 0)
                return null;
            DMesh3 m = builder.Meshes[0];
            for (int i = 1; i < builder.Meshes.Count; ++i)
                MeshEditor.Append(m, builder.Meshes[i]);
            return m;
        }

        static void WarmupSolidify()
        {
            var gen = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 8 };
            DMesh3 outer = gen.Generate().MakeDMesh();
            DMesh3 inner = new Sphere3Generator_NormalizedCube { Radius = 0.985, EdgeVertices = 8 }.Generate().MakeDMesh();
            inner.ReverseOrientation();
            new MeshEditor(outer).AppendMesh(inner);
            bool prev = WindingContouring.UseLocalizedReplay;
            try {
                WindingContouring.UseLocalizedReplay = false;
                WindingContouring.PostProcess(new DMesh3(outer), false, 0.5, 0.16, () => false, (_) => { });
                WindingContouring.UseLocalizedReplay = true;
                WindingContouring.PostProcess(new DMesh3(outer), false, 0.5, 0.16, () => false, (_) => { });
            } finally {
                WindingContouring.UseLocalizedReplay = prev;
            }
        }

        static void RunSolidify(DMesh3 input, Dictionary<string, object> r)
        {
            bool safeRounding = Environment.GetEnvironmentVariable("BENCH_SAFE_ROUNDING") != "0";
            r["safe_rounding"] = safeRounding;
            WarmupSolidify();

            bool prev = WindingContouring.UseLocalizedReplay;
            DMesh3 baseRes = null, replayRes = null;
            try {
                // Baseline (legacy path: UseLocalizedReplay = false)
                WindingContouring.UseLocalizedReplay = false;
                var sw = Stopwatch.StartNew();
                var repBase = new MeshRobustRepair(new DMesh3(input)) { SafeRounding = safeRounding };
                bool baseOk = repBase.Apply();
                long baseTotalMs = sw.ElapsedMilliseconds;
                baseRes = repBase.Mesh;
                r["base_ok"] = baseOk;
                r["base_total_ms"] = baseTotalMs;
                r["base_used_solidify"] = repBase.UsedSolidify;
                r["base_used_wrap"] = repBase.UsedAlphaWrap;
                r["base_used_exact"] = repBase.UsedExactResolve;
                r["base_result_reason"] = repBase.ResultReason;
                r["base_solidify_reason"] = repBase.SolidifyReason;
                r["base_solidify_ms"] = Phase(repBase.PhaseMilliseconds, "solidify");
                r["base_reduce_ms"] = Phase(repBase.PhaseMilliseconds, "solidify.reduce");
                r["base_tris"] = baseRes?.TriangleCount ?? 0;
                r["base_not_clean"] = baseRes != null ? MeshRobustRepair.NotCleanReason(baseRes, true) : "null";

                // Localized replay (default: UseLocalizedReplay = true)
                WindingContouring.UseLocalizedReplay = true;
                WindingContouring.LastReplayStats = null;
                sw.Restart();
                var repNew = new MeshRobustRepair(new DMesh3(input)) { SafeRounding = safeRounding };
                bool newOk = repNew.Apply();
                long newTotalMs = sw.ElapsedMilliseconds;
                replayRes = repNew.Mesh;
                r["replay_ok"] = newOk;
                r["replay_total_ms"] = newTotalMs;
                r["replay_used_solidify"] = repNew.UsedSolidify;
                r["replay_used_wrap"] = repNew.UsedAlphaWrap;
                r["replay_used_exact"] = repNew.UsedExactResolve;
                r["replay_result_reason"] = repNew.ResultReason;
                r["replay_solidify_reason"] = repNew.SolidifyReason;
                r["replay_solidify_ms"] = Phase(repNew.PhaseMilliseconds, "solidify");
                r["replay_reduce_ms"] = Phase(repNew.PhaseMilliseconds, "solidify.reduce");
                r["replay_tris"] = replayRes?.TriangleCount ?? 0;
                r["replay_not_clean"] = replayRes != null ? MeshRobustRepair.NotCleanReason(replayRes, true) : "null";
                AddReplayStats(WindingContouring.LastReplayStats, r);
            } finally {
                WindingContouring.UseLocalizedReplay = prev;
            }

            AddDeviation(baseRes, replayRes, MeshRepairMetrics.TriangleBounds(input).DiagonalLength, 0, r);
        }

        static void WarmupWrap()
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 16 }.Generate().MakeDMesh();
            var w = new MeshAlphaWrap(m) { RelativeAlpha = 30, RelativeOffset = 300 };
            w.Compute();
            if (w.Result == null || w.Result.TriangleCount == 0) return;
            bool prev = MeshRobustRepair.UseLocalizedReplay;
            try {
                MeshRobustRepair.UseLocalizedReplay = false;
                MeshRobustRepair.SimplifyWithin(w.Result, 0.5 * w.UsedOffset, 0.5 * w.UsedOffset, true, () => false, out _,
                    MeshRobustRepair.WrapSimplifyMinQuality, true, MeshRobustRepair.WrapSimplifySlabs, 0, null, m);
                MeshRobustRepair.UseLocalizedReplay = true;
                MeshRobustRepair.SimplifyWithin(w.Result, 0.5 * w.UsedOffset, 0.5 * w.UsedOffset, true, () => false, out _,
                    MeshRobustRepair.WrapSimplifyMinQuality, true, MeshRobustRepair.WrapSimplifySlabs, 0, null, m);
            } finally {
                MeshRobustRepair.UseLocalizedReplay = prev;
            }
        }

        static void RunWrapPipe(DMesh3 input, Dictionary<string, object> r)
        {
            var inv = CultureInfo.InvariantCulture;
            double relAlpha = double.Parse(Environment.GetEnvironmentVariable("BENCH_WRAP_ALPHA") ?? "300", inv);
            double relOffset = double.Parse(Environment.GetEnvironmentVariable("BENCH_WRAP_OFFSET") ?? "3000", inv);
            int threads = int.Parse(Environment.GetEnvironmentVariable("BENCH_WRAP_THREADS") ?? "0", inv);
            WarmupWrap();

            var sw = Stopwatch.StartNew();
            var wrap = new MeshAlphaWrap(input) { RelativeAlpha = relAlpha, RelativeOffset = relOffset };
            wrap.Compute();
            long wrapMs = sw.ElapsedMilliseconds;
            r["wrap_ms"] = wrapMs;
            r["wrap_status"] = wrap.Status.ToString();
            r["wrap_offset"] = wrap.UsedOffset;
            DMesh3 raw = wrap.Result;
            if (raw == null || raw.TriangleCount == 0) {
                r["raw_tris"] = 0;
                return;
            }
            r["raw_tris"] = raw.TriangleCount;

            bool prev = MeshRobustRepair.UseLocalizedReplay;
            DMesh3 baseRes = null, replayRes = null;
            try {
                // Baseline SimplifyWithin (legacy path: UseLocalizedReplay = false)
                MeshRobustRepair.UseLocalizedReplay = false;
                var bp = new Dictionary<string, long>();
                sw.Restart();
                DMesh3 b = MeshRobustRepair.SimplifyWithin(raw, 0.5 * wrap.UsedOffset, 0.5 * wrap.UsedOffset, true, () => false, out int bSub,
                    MeshRobustRepair.WrapSimplifyMinQuality, true, MeshRobustRepair.WrapSimplifySlabs, threads, bp, input);
                long baseSimpMs = sw.ElapsedMilliseconds;
                baseRes = b ?? raw;
                r["base_simplified"] = b != null;
                r["base_simplify_ms"] = baseSimpMs;
                r["base_pipe_ms"] = wrapMs + baseSimpMs;
                r["base_reduce_ms"] = Phase(bp, "reduce");
                r["base_check_ms"] = Phase(bp, "check");
                r["base_certify_ms"] = Phase(bp, "certify");
                r["base_phases"] = bp;
                r["base_tris"] = baseRes.TriangleCount;
                r["base_not_clean"] = MeshRobustRepair.NotCleanReason(baseRes, true);

                // Localized replay SimplifyWithin (default: UseLocalizedReplay = true)
                MeshRobustRepair.UseLocalizedReplay = true;
                MeshRobustRepair.LastWrapReplayStats = null;
                var rp = new Dictionary<string, long>();
                sw.Restart();
                DMesh3 n = MeshRobustRepair.SimplifyWithin(raw, 0.5 * wrap.UsedOffset, 0.5 * wrap.UsedOffset, true, () => false, out int rSub,
                    MeshRobustRepair.WrapSimplifyMinQuality, true, MeshRobustRepair.WrapSimplifySlabs, threads, rp, input);
                long newSimpMs = sw.ElapsedMilliseconds;
                replayRes = n ?? raw;
                r["replay_simplified"] = n != null;
                r["replay_simplify_ms"] = newSimpMs;
                r["replay_pipe_ms"] = wrapMs + newSimpMs;
                r["replay_reduce_ms"] = Phase(rp, "reduce");
                r["replay_check_ms"] = Phase(rp, "check");
                r["replay_certify_ms"] = Phase(rp, "certify");
                r["replay_phases"] = rp;
                r["replay_tris"] = replayRes.TriangleCount;
                r["replay_not_clean"] = MeshRobustRepair.NotCleanReason(replayRes, true);
                AddReplayStats(MeshRobustRepair.LastWrapReplayStats, r);
            } finally {
                MeshRobustRepair.UseLocalizedReplay = prev;
            }

            AddDeviation(baseRes, replayRes, MeshRepairMetrics.TriangleBounds(input).DiagonalLength, wrap.UsedOffset, r);
        }

        static long Phase(Dictionary<string, long> phases, string key)
        {
            if (phases == null) return -1;
            return phases.TryGetValue(key, out long v) ? v : -1;
        }

        static void AddReplayStats(Reducer.LocalizedReplayStats st, Dictionary<string, object> r)
        {
            if (st == null) return;
            r["replay_init_si"] = st.InitialSelfIntersections;
            r["replay_final_si"] = st.FinalSelfIntersections;
            r["replay_rounds"] = st.Rounds;
            r["replay_marked_verts"] = st.MarkedVertices;
            r["replay_total_verts"] = st.MarkedSiVertices != null ? st.MarkedSiVertices.Length : 0;
            r["replay_fallback"] = st.UsedFullFallback;
            r["replay_pass1_ms"] = st.Pass1Ms;
            r["replay_detect_ms"] = st.DetectMs;
            r["replay_replay_ms"] = st.ReplayMs;
        }

        static void AddDeviation(DMesh3 baseRes, DMesh3 replayRes, double diag, double wrapOffset, Dictionary<string, object> r)
        {
            if (baseRes == null || replayRes == null || baseRes.TriangleCount == 0 || replayRes.TriangleCount == 0 || !(diag > 0))
                return;
            var h = new MeshHausdorffDistance(replayRes, baseRes) {
                Symmetric = true, RelativeTolerance = 1e-5, MaxSubdivisions = 2000000
            };
            if (h.Compute()) {
                r["dev_lo"] = h.LowerBound;
                r["dev_hi"] = h.UpperBound;
                r["dev_lo_rel"] = h.LowerBound / diag;
                r["dev_hi_rel"] = h.UpperBound / diag;
                r["dev_converged"] = h.Converged;
                if (wrapOffset > 0)
                    r["dev_hi_off"] = h.UpperBound / wrapOffset;
            }
        }

        static void Emit(object o) => Console.WriteLine(JsonSerializer.Serialize(o, new JsonSerializerOptions {
            NumberHandling = System.Text.Json.Serialization.JsonNumberHandling.AllowNamedFloatingPointLiterals
        }));
    }
}
