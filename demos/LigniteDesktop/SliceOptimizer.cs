using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using G3Demos.Demos;

namespace LigniteDesktop
{
    public sealed class BenchCandidatePlan
    {
        public List<Vector2> BenchLine;
        public List<Station> Stations;
        public MiningOptions Options;
        public double CoalBankM3;
        public double OverburdenBankM3;
        public double Score;
    }

    public sealed class OptimizationResult
    {
        public List<BenchCandidatePlan> SelectedBenches { get; } = new List<BenchCandidatePlan>();
        public double CoalBankM3 { get; set; }
        public double OverburdenBankM3 { get; set; }
        /// <summary> P10/P50/P90 of a sensitivity study under an assumed uniform seam shift of +/- <see cref="SensitivityShiftM"/>; not a calibrated uncertainty </summary>
        public double SensitivityShiftM { get; set; } = DemoLabels.SensitivityShiftM;
        public double P10CoalM3 { get; set; }
        public double P50CoalM3 { get; set; }
        public double P90CoalM3 { get; set; }
        public int RolloutsEvaluated { get; set; }
        public string Summary { get; set; }
    }

    /// <summary>
    /// Combines seam-aligned slice height selection with Monte Carlo rollouts and
    /// geological-uncertainty sampling (P10/P50/P90) to maximize coal recovery and minimize dilution.
    /// </summary>
    public static class SliceOptimizer
    {
        public static OptimizationResult Optimize(
            DgmTileStore store,
            int excavatorCount,
            MiningOptions baseOpts,
            int rollouts = 80,
            IReadOnlyList<Vector2> excZone = null,
            int seed = 42)
        {
            var res = new OptimizationResult();
            if (store == null || store.Tiles == null) { res.Summary = "No terrain loaded."; return res; }

            excavatorCount = Math.Clamp(excavatorCount, 1, 4);
            bool hasExcZone = excZone != null && excZone.Count >= 3;

            // 1. Gather candidate bench seeds within the primary connected pit basin
            var pitMask = hasExcZone ? null : AutoMineCoordinator.BuildPrimaryPitMask(store);
            const float step = 120f;
            float margin = 350f;
            var seeds = new List<(Vector2 pos, float z, float coalProx, float slopeDeg)>();
            for (float y = margin; y <= store.HeightMetres - margin; y += step) {
                for (float x = margin; x <= store.WidthMetres - margin; x += step) {
                    var p = new Vector2(x, y);
                    if (hasExcZone && !AutoMineCoordinator.PointInPolygon(p, excZone)) continue;
                    if (!hasExcZone && !pitMask.ContainsOrNearRim(x, y)) continue;
                    float z = store.SampleHeight(x, y);
                    if (!hasExcZone && z >= store.ZRef - 8f) continue;
                    float slopeDeg = MathF.Atan(store.Gradient(x, y, 12.0)) * 180f / MathF.PI;
                    if (!hasExcZone && (slopeDeg < 16f || slopeDeg > 68f)) continue;
                    double depth = store.LocalHorizonZRef(x, y) - z;
                    // Proximity to Hauptfloez (assumed seam, DgmTileStore.SeamRoofDepthM..SeamBaseDepthM)
                    double seamMidDepth;
                    if (store.Geology == null) seamMidDepth = 0.5 * (DgmTileStore.SeamRoofDepthM + DgmTileStore.SeamBaseDepthM);
                    else { var sz = store.SeamZ(x, y); seamMidDepth = store.LocalHorizonZRef(x, y) - 0.5 * (sz.roofZ + sz.baseZ); }
                    float coalProx = MathF.Exp(-MathF.Pow(((float)depth - (float)seamMidDepth) / 140f, 2f));
                    seeds.Add((p, z, coalProx, slopeDeg));
                }
            }
            if (seeds.Count == 0) {
                var c = hasExcZone
                    ? new Vector2(excZone.Average(p => p.X), excZone.Average(p => p.Y))
                    : pitMask.PitFloor;
                seeds.Add((c, store.SampleHeight(c.X, c.Y), 0.5f, 25f));
            }

            // Keep top diverse seeds across the pit
            seeds.Sort((a, b) => (b.coalProx * 3f + b.slopeDeg * 0.05f).CompareTo(a.coalProx * 3f + a.slopeDeg * 0.05f));
            var pool = new List<BenchCandidatePlan>();
            var pickedPos = new List<Vector2>();
            CutKind[] sliceModes = { CutKind.High, CutKind.Deep, CutKind.HighDeep };

            foreach (var s in seeds) {
                if (pool.Count >= 18) break;
                if (pickedPos.Any(p => Vector2.Distance(p, s.pos) < (hasExcZone ? 140f : 420f))) continue;
                pickedPos.Add(s.pos);

                var line = AutoMineCoordinator.TraceContourLine(store, s.pos, hasExcZone ? 280f : 420f, 85f);
                if (hasExcZone) {
                    line = line.Where(pt => AutoMineCoordinator.PointInPolygon(pt, excZone)).ToList();
                    if (line.Count < 2) line = new List<Vector2> { s.pos, s.pos + new Vector2(160f, 0f) };
                }
                Vector2 dir = line[line.Count - 1] - line[0];
                Vector2 right = dir.LengthSquared() > 1f ? Vector2.Normalize(new Vector2(dir.Y, -dir.X)) : Vector2.UnitX;
                Vector2 mid = line[line.Count / 2];
                bool faceRight = store.SampleHeight(mid.X + right.X * 55f, mid.Y + right.Y * 55f)
                              >= store.SampleHeight(mid.X - right.X * 55f, mid.Y - right.Y * 55f);

                // Pick best seam-aligned slice configuration at this bench
                BenchCandidatePlan bestSlice = null;
                foreach (var kind in sliceModes) {
                    var opts = new MiningOptions {
                        Method = MiningMethod.FullBlockParallel,
                        Kind = kind,
                        FaceRight = faceRight,
                        Slices = 1,
                        Pendel = true,
                        SweepTotalDeg = 80f,
                        CutDepth = 6f,
                        HighWindow = kind == CutKind.Deep ? 0f : (float)Math.Min(28.0, baseOpts.Spec.MaxBench),
                        DeepWindow = kind == CutKind.High ? 0f : 12f,
                        BatterDeg = baseOpts.BatterDeg,
                        Terraces = 0,
                        TopDown = true,
                        BothDirections = true,
                        Spec = baseOpts.Spec
                    };
                    var passes = MiningPlan.Build(line, opts);
                    var stations = passes.SelectMany(p => p.Stations).ToList();
                    if (stations.Count == 0) continue;

                    double coal = 0, ob = 0;
                    double rIn = MiningPlan.InnerRadius(opts), rOut = MiningPlan.OuterRadius(opts);
                    double tanB = Math.Tan(opts.BatterDeg * Math.PI / 180.0);
                    double win = Math.Max(2.0, opts.HighWindow + opts.DeepWindow);
                    for (int k = 0; k < stations.Count; k += Math.Max(1, stations.Count / 4)) {
                        var st = stations[k];
                        double standZ = store.SampleHeight(st.Pivot.X, st.Pivot.Y);
                        double[] cls = store.EstimateSectorClasses(st.Pivot.X, st.Pivot.Y, st.Axis, st.Lo, st.Hi,
                            rIn, rOut, standZ - opts.DeepWindow, win, tanB, 0.0, stride: 6);
                        double scale = stations.Count / (double)Math.Max(1, (stations.Count + Math.Max(1, stations.Count / 4) - 1) / Math.Max(1, stations.Count / 4));
                        coal += cls[3] * scale;
                        ob += (cls[0] + cls[1] + cls[2] + cls[4]) * scale;
                    }
                    double score = coal - 0.12 * ob;
                    if (bestSlice == null || score > bestSlice.Score) {
                        bestSlice = new BenchCandidatePlan {
                            BenchLine = line,
                            Stations = stations,
                            Options = opts,
                            CoalBankM3 = coal,
                            OverburdenBankM3 = ob,
                            Score = score
                        };
                    }
                }
                if (bestSlice != null) pool.Add(bestSlice);
            }

            if (pool.Count == 0) { res.Summary = "No valid bench candidates found."; return res; }

            // 2. Monte Carlo rollouts over bench combinations (enforcing separation)
            var rng = new Random(seed);
            List<BenchCandidatePlan> bestCombo = null;
            double bestTotalScore = double.NegativeInfinity;
            int actualN = Math.Min(excavatorCount, pool.Count);

            for (int r = 0; r < rollouts; ++r) {
                var chosen = new List<BenchCandidatePlan>(actualN);
                // Biased random selection favoring high-coal benches
                for (int slot = 0; slot < actualN; ++slot) {
                    BenchCandidatePlan pick = null;
                    for (int tries = 0; tries < 12; ++tries) {
                        int idx = r == 0 ? slot : rng.Next(pool.Count);
                        var cand = pool[idx];
                        if (chosen.Any(c => Vector2.Distance(c.BenchLine[0], cand.BenchLine[0]) < (hasExcZone ? 120f : 420f))) continue;
                        if (pick == null || cand.Score > pick.Score || rng.NextDouble() < 0.35) pick = cand;
                    }
                    if (pick != null) chosen.Add(pick);
                }
                if (chosen.Count == 0) continue;
                double totalScore = chosen.Sum(c => c.Score);
                if (totalScore > bestTotalScore) {
                    bestTotalScore = totalScore;
                    bestCombo = chosen;
                }
            }

            if (bestCombo == null) bestCombo = pool.Take(actualN).ToList();
            res.SelectedBenches.AddRange(bestCombo);
            res.CoalBankM3 = bestCombo.Sum(c => c.CoalBankM3);
            res.OverburdenBankM3 = bestCombo.Sum(c => c.OverburdenBankM3);
            res.RolloutsEvaluated = rollouts;

            // 3. Sensitivity study: seam shifted by an assumed uniform +/- DemoLabels.SensitivityShiftM -> P10/P50/P90 of those draws (not a calibrated uncertainty)
            var mcCoal = new List<double>(25);
            for (int t = 0; t < 25; ++t) {
                double jitter = (rng.NextDouble() * 2.0 - 1.0) * DemoLabels.SensitivityShiftM;
                double coalSum = 0;
                foreach (var b in bestCombo) {
                    var st = b.Stations[b.Stations.Count / 2];
                    double standZ = store.SampleHeight(st.Pivot.X, st.Pivot.Y);
                    double win = Math.Max(2.0, b.Options.HighWindow + b.Options.DeepWindow);
                    double[] cls = store.EstimateSectorClasses(st.Pivot.X, st.Pivot.Y, st.Axis, st.Lo, st.Hi,
                        MiningPlan.InnerRadius(b.Options), MiningPlan.OuterRadius(b.Options),
                        standZ - b.Options.DeepWindow, win, Math.Tan(b.Options.BatterDeg * Math.PI / 180.0), jitter, stride: 6);
                    coalSum += cls[3] * b.Stations.Count;
                }
                mcCoal.Add(coalSum);
            }
            mcCoal.Sort();
            res.P10CoalM3 = mcCoal[Math.Max(0, (int)(mcCoal.Count * 0.10))];
            res.P50CoalM3 = mcCoal[mcCoal.Count / 2];
            res.P90CoalM3 = mcCoal[Math.Min(mcCoal.Count - 1, (int)(mcCoal.Count * 0.90))];

            double ratio = res.CoalBankM3 > 1.0 ? res.OverburdenBankM3 / res.CoalBankM3 : 0.0;
            res.Summary = $"Slice search (NON-CERTIFIED demo estimate, {rollouts} rollouts): coal {res.CoalBankM3:N0} m³; sensitivity study, assumed ±{DemoLabels.SensitivityShiftM:F0} m seam shift, not a calibrated uncertainty (P10–P90: {res.P10CoalM3:N0}–{res.P90CoalM3:N0} m³); OB:coal = {(res.CoalBankM3 > 1 ? $"{ratio:F1}:1" : "-")}";
            return res;
        }
    }
}
