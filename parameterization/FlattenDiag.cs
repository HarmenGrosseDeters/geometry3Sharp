// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// Throwaway diagnostic telemetry for bench-g4-flatten-diag (#4727). Never merge.
using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace g3
{
    public static class FlattenDiag
    {
        public static bool Enabled;

        [ThreadStatic] internal static RegionRec CurrentRegion;
        [ThreadStatic] internal static string CurrentCholTag;

        static readonly object gate = new object();
        static readonly double TickToMs = 1000.0 / Stopwatch.Frequency;

        internal static long Now() { return Stopwatch.GetTimestamp(); }
        internal static double ElapsedMs(long t0) { return (Stopwatch.GetTimestamp() - t0) * TickToMs; }
        internal static double ProcCpuMs()
        {
            try { return Process.GetCurrentProcess().TotalProcessorTime.TotalMilliseconds; }
            catch { return 0; }
        }

        // Current top-level phase state
        static long computeStartTick;
        static double computeStartCpuMs;
        static double computeTotalMs, computeTotalCpuMs;
        static double assembleMs, packMs, finalOverlapMs, finalDistortionMs;

        static readonly List<PassRec> passes = new List<PassRec>();
        static PassRec currentPass;
        static int currentCompIndex;
        static int currentCompTris;
        static int currentPassIndex;

        static readonly List<RegionRec> topRegions = new List<RegionRec>();

        // Aggregated step timings
        internal sealed class StepAgg
        {
            public long Calls;
            public double SumMs;
            public double InitSumMs;
            public double SplitCritMs;
            public double SplitOtherMs;
            public double SingleSumMs;
        }

        static readonly Dictionary<string, StepAgg> steps = new Dictionary<string, StepAgg>();

        internal sealed class CholStat
        {
            public int Calls;
            public int NdCount, MdCount;
            public int NumericParCount, NumericSerCount;
            public int SolveParCount, SolveSerCount;
            public long ParallelUpdateCalls, ParallelPanelCalls;
            public long SumN, MaxN;
            public long SumFnnz, MaxFnnz;
            public double SumFactorMs, SumSolveMs;
            public double SplitCritFactorMs, SplitCritSolveMs;
        }

        static readonly Dictionary<string, CholStat> cholStats = new Dictionary<string, CholStat>();

        // Chart size histogram buckets: <500, 500-2k, 2k-5k, 5k-20k, 20k-100k, >100k
        static readonly int[] bucketBounds = { 500, 2000, 5000, 20000, 100000, int.MaxValue };
        static readonly string[] bucketNames = { "<500", "500-2k", "2k-5k", "5k-20k", "20k-100k", ">100k" };
        static readonly int[] bucketCount = new int[6];
        static readonly double[] bucketSumMs = new double[6];
        static readonly double[] bucketSplitCritMs = new double[6];

        // SLIM outcome counters inside flattenAll
        static int slimCalls, slimSkipped, slimSucceededWithin, slimSucceededOver, slimFailed;
        static long slimTotalIters, slimTotalFactors;
        static int distanceSplits;

        // Active-region concurrency histogram (wall ms)
        static int activeRegions;
        static long lastActiveTick;
        static readonly double[] activeWallMs = new double[5]; // 0,1,2,3,>=4

        internal sealed class FlattenGroupAgg
        {
            public int Calls;
            public int TotalRegions;
            public double WallMs;
            public double ProcCpuMs;
            public double SumMaxRegionMs;
            public double SumMinRegionMs;
            public double SoloRegionWallMs;
            public long SumMaxTris;
            public long SumMinTris;
            public int Imbalanced10x;
        }

        internal sealed class PassRec
        {
            public int CompIndex;
            public int CompTris;
            public int PassIndex; // 0 or 1, -1 = cone/single
            public double ConeMs;
            public double GrowSegMs;
            public double SplitInTwoMs;
            public double SplitByDistMs;
            public double MakeInjMs;
            public FlattenGroupAgg Initial = new FlattenGroupAgg();
            public FlattenGroupAgg Split = new FlattenGroupAgg();
            public FlattenGroupAgg Single = new FlattenGroupAgg();
        }

        internal sealed class RegionRec
        {
            public int CompIndex;
            public int PassIndex;
            public string Kind; // "initial" | "split" | "single" | "cone" | "make_inj"
            public int Tris;
            public int Verts;
            public int OtherHalfTris;
            public double OtherHalfMs;
            public double TotalMs;
            public string Method;
            public bool Injective;
            public bool WithinLimits;
            public int SlimIters;
            public int SlimFactors;
            public bool IsSlim;
            public readonly Dictionary<string, (long Calls, double Ms)> Steps = new Dictionary<string, (long, double)>();
            public readonly Dictionary<string, CholLocal> Chols = new Dictionary<string, CholLocal>();

            public void AddStep(string name, double ms)
            {
                if (Steps.TryGetValue(name, out var prev))
                    Steps[name] = (prev.Calls + 1, prev.Ms + ms);
                else
                    Steps[name] = (1, ms);
            }

            public double GetStepMs(string name)
            {
                return Steps.TryGetValue(name, out var v) ? v.Ms : 0;
            }

            public CholLocal GetChol(string tag)
            {
                if (!Chols.TryGetValue(tag, out var c)) {
                    c = new CholLocal();
                    Chols[tag] = c;
                }
                return c;
            }
        }

        internal sealed class CholLocal
        {
            public int Calls;
            public int NdCount, MdCount;
            public int NumericParCount, NumericSerCount;
            public int SolveParCount, SolveSerCount;
            public long ParallelUpdateCalls, ParallelPanelCalls;
            public long SumN, MaxN;
            public long SumFnnz, MaxFnnz;
            public double SumFactorMs, SumSolveMs;
        }

        internal static void Reset()
        {
            lock (gate) {
                computeStartTick = Now();
                computeStartCpuMs = ProcCpuMs();
                computeTotalMs = computeTotalCpuMs = 0;
                assembleMs = packMs = finalOverlapMs = finalDistortionMs = 0;
                passes.Clear();
                currentPass = null;
                currentCompIndex = -1;
                currentCompTris = 0;
                currentPassIndex = 0;
                topRegions.Clear();
                steps.Clear();
                cholStats.Clear();
                Array.Clear(bucketCount, 0, bucketCount.Length);
                Array.Clear(bucketSumMs, 0, bucketSumMs.Length);
                Array.Clear(bucketSplitCritMs, 0, bucketSplitCritMs.Length);
                slimCalls = slimSkipped = slimSucceededWithin = slimSucceededOver = slimFailed = 0;
                slimTotalIters = slimTotalFactors = 0;
                distanceSplits = 0;
                activeRegions = 0;
                lastActiveTick = Now();
                Array.Clear(activeWallMs, 0, activeWallMs.Length);
            }
        }

        internal static void EndCompute()
        {
            if (!Enabled) return;
            lock (gate) {
                computeTotalMs = ElapsedMs(computeStartTick);
                computeTotalCpuMs = ProcCpuMs() - computeStartCpuMs;
            }
        }

        internal static void StartComponent(int ci, int tris)
        {
            if (!Enabled) return;
            currentCompIndex = ci;
            currentCompTris = tris;
            currentPassIndex = 0;
            currentPass = new PassRec { CompIndex = ci, CompTris = tris, PassIndex = 0 };
            lock (gate) passes.Add(currentPass);
        }

        internal static void StartPass(int passIndex)
        {
            if (!Enabled) return;
            currentPassIndex = passIndex;
            if (passIndex == 0 && currentPass != null && currentPass.PassIndex == 0 && currentPass.CompIndex == currentCompIndex)
                return;
            currentPass = new PassRec { CompIndex = currentCompIndex, CompTris = currentCompTris, PassIndex = passIndex };
            lock (gate) passes.Add(currentPass);
        }

        internal static void AddConeMs(double ms) { if (Enabled && currentPass != null) currentPass.ConeMs += ms; }
        internal static void AddGrowSegMs(double ms) { if (Enabled && currentPass != null) currentPass.GrowSegMs += ms; }
        internal static void AddSplitInTwoMs(double ms) { if (Enabled && currentPass != null) currentPass.SplitInTwoMs += ms; }
        internal static void AddSplitByDistMs(double ms) { if (Enabled && currentPass != null) { currentPass.SplitByDistMs += ms; distanceSplits++; } }
        internal static void AddMakeInjMs(double ms) { if (Enabled && currentPass != null) currentPass.MakeInjMs += ms; }
        internal static void AddAssembleMs(double ms) { if (Enabled) assembleMs += ms; }
        internal static void AddPackMs(double ms) { if (Enabled) packMs += ms; }
        internal static void AddFinalOverlapMs(double ms) { if (Enabled) finalOverlapMs += ms; }
        internal static void AddFinalDistortionMs(double ms) { if (Enabled) finalDistortionMs += ms; }
        internal static void AddSlimSkipped() { if (Enabled) System.Threading.Interlocked.Increment(ref slimSkipped); }

        internal static void RecordStep(string name, double ms)
        {
            if (!Enabled) return;
            RegionRec r = CurrentRegion;
            if (r != null) r.AddStep(name, ms);
        }

        internal static void RecordCholFactor(string tag, bool isNd, bool isPar, int n, int fnnz, long parUpd, long parPanel, double ms)
        {
            if (!Enabled) return;
            RegionRec r = CurrentRegion;
            if (r != null) {
                var c = r.GetChol(tag ?? "other");
                c.Calls++;
                if (isNd) c.NdCount++; else c.MdCount++;
                if (isPar) c.NumericParCount++; else c.NumericSerCount++;
                c.ParallelUpdateCalls += parUpd;
                c.ParallelPanelCalls += parPanel;
                c.SumN += n; if (n > c.MaxN) c.MaxN = n;
                c.SumFnnz += fnnz; if (fnnz > c.MaxFnnz) c.MaxFnnz = fnnz;
                c.SumFactorMs += ms;
            }
        }

        internal static void RecordCholSolve(string tag, bool isPar, double ms)
        {
            if (!Enabled) return;
            RegionRec r = CurrentRegion;
            if (r != null) {
                var c = r.GetChol(tag ?? "other");
                if (isPar) c.SolveParCount++; else c.SolveSerCount++;
                c.SumSolveMs += ms;
            }
        }

        internal static void RecordSlimOutcome(bool succeeded, bool withinLimits, int iters, int factors)
        {
            if (!Enabled) return;
            lock (gate) {
                slimCalls++;
                if (!succeeded) slimFailed++;
                else if (withinLimits) slimSucceededWithin++;
                else slimSucceededOver++;
                slimTotalIters += iters;
                slimTotalFactors += factors;
            }
        }

        internal static void EnterActiveRegion()
        {
            if (!Enabled) return;
            lock (gate) {
                long now = Now();
                int idx = activeRegions >= 4 ? 4 : activeRegions;
                activeWallMs[idx] += (now - lastActiveTick) * TickToMs;
                lastActiveTick = now;
                activeRegions++;
            }
        }

        internal static void ExitActiveRegion()
        {
            if (!Enabled) return;
            lock (gate) {
                long now = Now();
                int idx = activeRegions >= 4 ? 4 : activeRegions;
                activeWallMs[idx] += (now - lastActiveTick) * TickToMs;
                lastActiveTick = now;
                activeRegions--;
            }
        }

        internal static void ResetActiveClock()
        {
            if (!Enabled) return;
            lock (gate) {
                lastActiveTick = Now();
                activeRegions = 0;
            }
        }

        internal static void RecordFlattenAllBatch(int regionCount, double wallMs, double cpuMs, RegionRec[] recs)
        {
            if (!Enabled) return;
            lock (gate) {
                if (currentPass == null) {
                    currentPass = new PassRec { CompIndex = currentCompIndex, CompTris = currentCompTris, PassIndex = currentPassIndex };
                    passes.Add(currentPass);
                }
                FlattenGroupAgg grp = regionCount > 2 ? currentPass.Initial : (regionCount == 2 ? currentPass.Split : currentPass.Single);
                grp.Calls++;
                grp.TotalRegions += regionCount;
                grp.WallMs += wallMs;
                grp.ProcCpuMs += cpuMs;

                int critIdx = -1;
                if (regionCount == 2 && recs[0] != null && recs[1] != null) {
                    critIdx = recs[0].TotalMs >= recs[1].TotalMs ? 0 : 1;
                    int otherIdx = 1 - critIdx;
                    double tMax = recs[critIdx].TotalMs, tMin = recs[otherIdx].TotalMs;
                    grp.SumMaxRegionMs += tMax;
                    grp.SumMinRegionMs += tMin;
                    grp.SoloRegionWallMs += (tMax - tMin);
                    int nMax = Math.Max(recs[0].Tris, recs[1].Tris);
                    int nMin = Math.Min(recs[0].Tris, recs[1].Tris);
                    grp.SumMaxTris += nMax;
                    grp.SumMinTris += nMin;
                    if (nMin * 10L < nMax) grp.Imbalanced10x++;
                    recs[0].OtherHalfTris = recs[1].Tris; recs[0].OtherHalfMs = recs[1].TotalMs;
                    recs[1].OtherHalfTris = recs[0].Tris; recs[1].OtherHalfMs = recs[0].TotalMs;
                }

                for (int k = 0; k < regionCount; ++k) {
                    RegionRec r = recs[k];
                    if (r == null) continue;
                    bool isInit = regionCount > 2;
                    bool isSplitCrit = regionCount == 2 && k == critIdx;
                    bool isSplitOther = regionCount == 2 && k != critIdx;
                    bool isSingle = regionCount == 1;

                    // Size bucket
                    int bi = 0;
                    while (bi < bucketBounds.Length - 1 && r.Tris >= bucketBounds[bi]) bi++;
                    bucketCount[bi]++;
                    bucketSumMs[bi] += r.TotalMs;
                    if (isSplitCrit) bucketSplitCritMs[bi] += r.TotalMs;

                    // Merge steps
                    foreach (var kv in r.Steps) {
                        if (!steps.TryGetValue(kv.Key, out var agg)) {
                            agg = new StepAgg();
                            steps[kv.Key] = agg;
                        }
                        agg.Calls += kv.Value.Calls;
                        agg.SumMs += kv.Value.Ms;
                        if (isInit) agg.InitSumMs += kv.Value.Ms;
                        else if (isSplitCrit) agg.SplitCritMs += kv.Value.Ms;
                        else if (isSplitOther) agg.SplitOtherMs += kv.Value.Ms;
                        else if (isSingle) agg.SingleSumMs += kv.Value.Ms;
                    }

                    // Merge chol stats
                    foreach (var kv in r.Chols) {
                        if (!cholStats.TryGetValue(kv.Key, out var cs)) {
                            cs = new CholStat();
                            cholStats[kv.Key] = cs;
                        }
                        var lc = kv.Value;
                        cs.Calls += lc.Calls;
                        cs.NdCount += lc.NdCount;
                        cs.MdCount += lc.MdCount;
                        cs.NumericParCount += lc.NumericParCount;
                        cs.NumericSerCount += lc.NumericSerCount;
                        cs.SolveParCount += lc.SolveParCount;
                        cs.SolveSerCount += lc.SolveSerCount;
                        cs.ParallelUpdateCalls += lc.ParallelUpdateCalls;
                        cs.ParallelPanelCalls += lc.ParallelPanelCalls;
                        cs.SumN += lc.SumN; if (lc.MaxN > cs.MaxN) cs.MaxN = lc.MaxN;
                        cs.SumFnnz += lc.SumFnnz; if (lc.MaxFnnz > cs.MaxFnnz) cs.MaxFnnz = lc.MaxFnnz;
                        cs.SumFactorMs += lc.SumFactorMs;
                        cs.SumSolveMs += lc.SumSolveMs;
                        if (isSplitCrit) {
                            cs.SplitCritFactorMs += lc.SumFactorMs;
                            cs.SplitCritSolveMs += lc.SumSolveMs;
                        }
                    }

                    // Keep top 25 slowest
                    if (topRegions.Count < 25 || r.TotalMs > topRegions[topRegions.Count - 1].TotalMs) {
                        topRegions.Add(r);
                        topRegions.Sort((a, b) => b.TotalMs.CompareTo(a.TotalMs));
                        if (topRegions.Count > 25) topRegions.RemoveAt(25);
                    }
                }
            }
        }

        public static object Dump()
        {
            lock (gate) {
                var passList = new List<object>();
                double totalInitWall = 0, totalInitCpu = 0, totalSplitWall = 0, totalSplitCpu = 0, totalSingleWall = 0, totalSingleCpu = 0;
                double totalSoloWall = 0, totalSumMax = 0, totalSumMin = 0;
                int totalInitCalls = 0, totalSplitCalls = 0, totalSingleCalls = 0, totalImbal = 0;
                double totalCone = 0, totalGrow = 0, totalSplit2 = 0, totalSplitDist = 0, totalMakeInj = 0;
                foreach (var p in passes) {
                    totalCone += p.ConeMs; totalGrow += p.GrowSegMs; totalSplit2 += p.SplitInTwoMs; totalSplitDist += p.SplitByDistMs; totalMakeInj += p.MakeInjMs;
                    totalInitWall += p.Initial.WallMs; totalInitCpu += p.Initial.ProcCpuMs; totalInitCalls += p.Initial.Calls;
                    totalSplitWall += p.Split.WallMs; totalSplitCpu += p.Split.ProcCpuMs; totalSplitCalls += p.Split.Calls;
                    totalSingleWall += p.Single.WallMs; totalSingleCpu += p.Single.ProcCpuMs; totalSingleCalls += p.Single.Calls;
                    totalSoloWall += p.Split.SoloRegionWallMs; totalSumMax += p.Split.SumMaxRegionMs; totalSumMin += p.Split.SumMinRegionMs;
                    totalImbal += p.Split.Imbalanced10x;
                    if (p.Initial.WallMs + p.Split.WallMs + p.Single.WallMs + p.ConeMs + p.GrowSegMs + p.MakeInjMs < 50)
                        continue;
                    passList.Add(new {
                        comp = p.CompIndex, comp_tris = p.CompTris, pass = p.PassIndex,
                        cone_ms = Math.Round(p.ConeMs, 1),
                        grow_seg_ms = Math.Round(p.GrowSegMs, 1),
                        split_in_two_ms = Math.Round(p.SplitInTwoMs, 1),
                        split_by_dist_ms = Math.Round(p.SplitByDistMs, 1),
                        make_inj_ms = Math.Round(p.MakeInjMs, 1),
                        initial = DumpGroup(p.Initial),
                        split = DumpGroup(p.Split),
                        single = DumpGroup(p.Single)
                    });
                }

                var stepDict = new Dictionary<string, object>();
                foreach (var kv in steps) {
                    stepDict[kv.Key] = new {
                        calls = kv.Value.Calls,
                        sum_ms = Math.Round(kv.Value.SumMs, 2),
                        init_sum_ms = Math.Round(kv.Value.InitSumMs, 2),
                        split_crit_ms = Math.Round(kv.Value.SplitCritMs, 2),
                        split_other_ms = Math.Round(kv.Value.SplitOtherMs, 2),
                        single_sum_ms = Math.Round(kv.Value.SingleSumMs, 2)
                    };
                }

                var cholDict = new Dictionary<string, object>();
                foreach (var kv in cholStats) {
                    var c = kv.Value;
                    cholDict[kv.Key] = new {
                        calls = c.Calls,
                        nd = c.NdCount, md = c.MdCount,
                        num_par = c.NumericParCount, num_ser = c.NumericSerCount,
                        solve_par = c.SolveParCount, solve_ser = c.SolveSerCount,
                        par_upd_calls = c.ParallelUpdateCalls, par_panel_calls = c.ParallelPanelCalls,
                        sum_n = c.SumN, max_n = c.MaxN,
                        sum_fnnz = c.SumFnnz, max_fnnz = c.MaxFnnz,
                        sum_factor_ms = Math.Round(c.SumFactorMs, 2),
                        sum_solve_ms = Math.Round(c.SumSolveMs, 2),
                        split_crit_factor_ms = Math.Round(c.SplitCritFactorMs, 2),
                        split_crit_solve_ms = Math.Round(c.SplitCritSolveMs, 2)
                    };
                }

                var buckets = new List<object>();
                for (int i = 0; i < bucketNames.Length; ++i)
                    buckets.Add(new {
                        bucket = bucketNames[i],
                        count = bucketCount[i],
                        sum_ms = Math.Round(bucketSumMs[i], 1),
                        split_crit_ms = Math.Round(bucketSplitCritMs[i], 1)
                    });

                var topList = new List<object>();
                foreach (var r in topRegions) {
                    topList.Add(new {
                        comp = r.CompIndex, pass = r.PassIndex, kind = r.Kind,
                        tris = r.Tris, verts = r.Verts,
                        total_ms = Math.Round(r.TotalMs, 1),
                        other_half_tris = r.OtherHalfTris,
                        other_half_ms = Math.Round(r.OtherHalfMs, 1),
                        extract_ms = Math.Round(r.GetStepMs("extract"), 1),
                        disc_cut_ms = Math.Round(r.GetStepMs("disc_cut_total"), 1),
                        bff_ms = Math.Round(r.GetStepMs("bff_total"), 1),
                        bff_pm_ms = Math.Round(r.GetStepMs("bff_param_mesh"), 1),
                        bff_dir_ms = Math.Round(r.GetStepMs("bff_dir_factor"), 1),
                        bff_neu_ms = Math.Round(r.GetStepMs("bff_neu_factor"), 1),
                        bff_dtn_ms = Math.Round(r.GetStepMs("bff_dtn"), 1),
                        bff_ext_ms = Math.Round(r.GetStepMs("bff_ext_solve"), 1),
                        bff_dist_ms = Math.Round(r.GetStepMs("bff_make_result"), 1),
                        lscm_ms = Math.Round(r.GetStepMs("lscm_total"), 1),
                        eval_ov_ms = Math.Round(r.GetStepMs("eval_bff_uvoverlap"), 1),
                        slim_ms = Math.Round(r.GetStepMs("slim_total"), 1),
                        slim_iters = r.SlimIters, slim_factors = r.SlimFactors,
                        method = r.Method, injective = r.Injective, within_limits = r.WithinLimits
                    });
                }

                double flatWall = totalInitWall + totalSplitWall + totalSingleWall;
                double flatCpu = totalInitCpu + totalSplitCpu + totalSingleCpu;
                return new {
                    proc_count = Environment.ProcessorCount,
                    total_ms = Math.Round(computeTotalMs, 1),
                    total_proc_cpu_ms = Math.Round(computeTotalCpuMs, 1),
                    total_avg_cores = computeTotalMs > 0 ? Math.Round(computeTotalCpuMs / computeTotalMs, 2) : 0,
                    cone_ms = Math.Round(totalCone, 1),
                    grow_seg_ms = Math.Round(totalGrow, 1),
                    split_in_two_ms = Math.Round(totalSplit2, 1),
                    split_by_dist_ms = Math.Round(totalSplitDist, 1),
                    make_inj_ms = Math.Round(totalMakeInj, 1),
                    assemble_ms = Math.Round(assembleMs, 1),
                    pack_ms = Math.Round(packMs, 1),
                    final_overlap_ms = Math.Round(finalOverlapMs, 1),
                    final_distortion_ms = Math.Round(finalDistortionMs, 1),
                    flatten_all_summary = new {
                        wall_ms = Math.Round(flatWall, 1),
                        proc_cpu_ms = Math.Round(flatCpu, 1),
                        avg_cores = flatWall > 0 ? Math.Round(flatCpu / flatWall, 2) : 0,
                        initial = new {
                            calls = totalInitCalls,
                            wall_ms = Math.Round(totalInitWall, 1),
                            proc_cpu_ms = Math.Round(totalInitCpu, 1),
                            avg_cores = totalInitWall > 0 ? Math.Round(totalInitCpu / totalInitWall, 2) : 0
                        },
                        split = new {
                            calls = totalSplitCalls,
                            wall_ms = Math.Round(totalSplitWall, 1),
                            proc_cpu_ms = Math.Round(totalSplitCpu, 1),
                            avg_cores = totalSplitWall > 0 ? Math.Round(totalSplitCpu / totalSplitWall, 2) : 0,
                            sum_max_region_ms = Math.Round(totalSumMax, 1),
                            sum_min_region_ms = Math.Round(totalSumMin, 1),
                            solo_region_wall_ms = Math.Round(totalSoloWall, 1),
                            imbalanced_10x = totalImbal
                        },
                        single = new {
                            calls = totalSingleCalls,
                            wall_ms = Math.Round(totalSingleWall, 1),
                            proc_cpu_ms = Math.Round(totalSingleCpu, 1),
                            avg_cores = totalSingleWall > 0 ? Math.Round(totalSingleCpu / totalSingleWall, 2) : 0
                        },
                        active_region_wall_ms = new {
                            n0 = Math.Round(activeWallMs[0], 1),
                            n1 = Math.Round(activeWallMs[1], 1),
                            n2 = Math.Round(activeWallMs[2], 1),
                            n3 = Math.Round(activeWallMs[3], 1),
                            n4plus = Math.Round(activeWallMs[4], 1)
                        }
                    },
                    slim_summary = new {
                        calls = slimCalls,
                        skipped = slimSkipped,
                        succeeded_within = slimSucceededWithin,
                        succeeded_over = slimSucceededOver,
                        failed = slimFailed,
                        total_iters = slimTotalIters,
                        total_factors = slimTotalFactors,
                        distance_splits = distanceSplits
                    },
                    passes = passList,
                    steps = stepDict,
                    chol = cholDict,
                    chart_buckets = buckets,
                    top_regions = topList
                };
            }
        }

        static object DumpGroup(FlattenGroupAgg g)
        {
            return new {
                calls = g.Calls,
                regions = g.TotalRegions,
                wall_ms = Math.Round(g.WallMs, 1),
                proc_cpu_ms = Math.Round(g.ProcCpuMs, 1),
                avg_cores = g.WallMs > 0 ? Math.Round(g.ProcCpuMs / g.WallMs, 2) : 0,
                sum_max_ms = Math.Round(g.SumMaxRegionMs, 1),
                sum_min_ms = Math.Round(g.SumMinRegionMs, 1),
                solo_wall_ms = Math.Round(g.SoloRegionWallMs, 1),
                sum_max_tris = g.SumMaxTris,
                sum_min_tris = g.SumMinTris,
                imbalanced_10x = g.Imbalanced10x
            };
        }
    }
}
