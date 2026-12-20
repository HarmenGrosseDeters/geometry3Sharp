using System;
using System.IO;
using System.Linq;
using g3;
using LigniteDesktop;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    public class PushbackSchedulerTests
    {
        readonly ITestOutputHelper _out;
        public PushbackSchedulerTests(ITestOutputHelper o) { _out = o; }

        static BlockModel3D MakeSyntheticDeposit(int nx = 9, int ny = 9, int nz = 4)
        {
            Func<double, double, double> e0 = (x, y) => 80.0;
            Func<double, double, double, double, double> coal = (x, y, zTop, zBot) => {
                double r2 = (x - 0.5 * nx * 20.0) * (x - 0.5 * nx * 20.0) + (y - 0.5 * ny * 20.0) * (y - 0.5 * ny * 20.0);
                if (r2 > 60.0 * 60.0) return 0.0;
                return Math.Max(0.0, Math.Min(zTop, 40.0) - Math.Max(zBot, 0.0));
            };
            var econ = PitEconomics.FromBreakEvenStripRatio(5.0, wasteCostPerM3: 1.0);
            return BlockModel3D.FromCallbacks(e0, coal, (x, y) => 0.0, 0, 0, nx * 20.0, ny * 20.0,
                cellM: 20.0, benchHeightM: 20.0, econ, baseEpochName: "E0");
        }

        [Fact]
        public void Schedule_ProducesStrictlyNested_ClosureFeasible_VolumeCappedPhases()
        {
            var model = MakeSyntheticDeposit();
            var slope = PitSlopeRule.Uniform(45.0);
            double[] rfs = { 0.5, 0.75, 1.0 };
            double blockVol = 20.0 * 20.0 * 20.0; // 8,000 m3
            double budget = 8.0 * blockVol;       // 64,000 m3 per phase

            var res = PushbackScheduler.Schedule(model, slope, rfs, budget, maxConeLevels: 3, maxPhases: 50);
            Assert.True(res.AllPhasesFeasible);
            Assert.True(res.Phases.Count >= 2);
            Assert.Equal(0, res.MonotonicityClampedBlocks);

            // Verify strict monotonic cumulative nesting, non-overlapping phase masks, and budget compliance
            var seen = new bool[model.Nx * model.Ny * model.Nz];
            for (int p = 0; p < res.Phases.Count; ++p) {
                var ph = res.Phases[p];
                Assert.True(ph.ClosureFeasible, $"phase {p} not closure feasible");
                Assert.True(ph.PhaseBlocks >= 1);
                if (ph.PhaseBlocks > 1)
                    Assert.True(ph.PhaseCutVolumeM3 <= budget + 1e-6, $"phase {p} exceeded budget");
                for (int i = 0; i < seen.Length; ++i) {
                    if (ph.PhaseSelected[i]) {
                        Assert.False(seen[i], $"block {i} scheduled twice");
                        seen[i] = true;
                    }
                    Assert.Equal(seen[i], ph.CumulativeSelected[i]);
                }
                if (p > 0) {
                    Assert.True(ph.CumulativeCutVolumeM3 >= res.Phases[p - 1].CumulativeCutVolumeM3 - 1e-6);
                    for (int c = 0; c < ph.ShellZ.Length; ++c)
                        Assert.True(ph.ShellZ[c] <= res.Phases[p - 1].ShellZ[c] + 1e-9);
                }
                var ds = ph.ToDesignSurface(name: $"P{p}");
                Assert.Equal("E0", ds.Provenance.BaseEpochName);
                Assert.False(ds.Provenance.UsesFutureEpoch);
            }

            // Final cumulative phase covers every active block in the final shell
            var finalShell = res.Shells[res.Shells.Count - 1];
            double totalCut = res.Phases[res.Phases.Count - 1].CumulativeCutVolumeM3;
            Assert.InRange(totalCut / finalShell.CutVolumeM3, 1.0 - 1e-9, 1.0 + 1e-9);
        }

        [Fact]
        public void Determinism_SimilarityPow2_AndArgumentValidation()
        {
            var model = MakeSyntheticDeposit(nx: 7, ny: 7, nz: 3);
            var slope = PitSlopeRule.Uniform(45.0);
            double[] rfs = { 0.6, 1.0 };
            var r1 = PushbackScheduler.Schedule(model, slope, rfs, 40_000.0, maxConeLevels: 3);
            var r2 = PushbackScheduler.Schedule(model, slope, rfs, 40_000.0, maxConeLevels: 3);

            Assert.Equal(r1.Phases.Count, r2.Phases.Count);
            for (int p = 0; p < r1.Phases.Count; ++p) {
                Assert.Equal(r1.Phases[p].PhaseSelected, r2.Phases[p].PhaseSelected);
                Assert.Equal(r1.Phases[p].ShellZ, r2.Phases[p].ShellZ);
            }

            // Exact 2^k scale invariance on FromValues
            var w = new double[5 * 5 * 3];
            Array.Fill(w, -2.0);
            w[2 + 5 * (2 + 5 * 0)] = 40.0;
            var vm = BlockModel3D.FromValues(5, 5, 3, 10.0, 10.0, w);
            var vr = PushbackScheduler.Schedule(vm, slope, new[] { 1.0 }, 4000.0, maxConeLevels: 2);
            foreach (double sc in new[] { 1.0 / 1024.0, 1024.0 }) {
                var sm = BlockModel3D.FromValues(5, 5, 3, 10.0 * sc, 10.0 * sc, w);
                var sr = PushbackScheduler.Schedule(sm, slope, new[] { 1.0 }, 4000.0 * sc * sc * sc, maxConeLevels: 2);
                Assert.Equal(vr.Phases.Count, sr.Phases.Count);
                for (int p = 0; p < vr.Phases.Count; ++p) {
                    Assert.Equal(vr.Phases[p].PhaseSelected, sr.Phases[p].PhaseSelected);
                    for (int c = 0; c < vr.Phases[p].ShellZ.Length; ++c)
                        Assert.Equal(vr.Phases[p].ShellZ[c] * sc, sr.Phases[p].ShellZ[c]);
                }
            }

            // Truncated flag and single-block-over-budget progression
            var truncRes = PushbackScheduler.Schedule(model, slope, rfs, 100.0, maxConeLevels: 3, maxPhases: 1);
            Assert.True(truncRes.Truncated);
            Assert.Single(truncRes.Phases);
            Assert.Equal(1, truncRes.Phases[0].PhaseBlocks);

            // Validation guards
            Assert.Throws<ArgumentNullException>(() => PushbackScheduler.Schedule(null, slope, rfs, 10_000.0));
            Assert.Throws<ArgumentNullException>(() => PushbackScheduler.Schedule(model, null, rfs, 10_000.0));
            Assert.Throws<ArgumentException>(() => PushbackScheduler.Schedule(model, slope, Array.Empty<double>(), 10_000.0));
            Assert.Throws<ArgumentException>(() => PushbackScheduler.Schedule(model, slope, new[] { 1.0, 0.5 }, 10_000.0));
            Assert.Throws<ArgumentException>(() => PushbackScheduler.Schedule(model, slope, new[] { 1.0, 1.0 }, 10_000.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => PushbackScheduler.Schedule(model, slope, rfs, 0.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => PushbackScheduler.Schedule(model, slope, rfs, double.NaN));
            Assert.Throws<ArgumentOutOfRangeException>(() => PushbackScheduler.Schedule(model, slope, rfs, 10_000.0, maxPhases: 0));
            Assert.Throws<ArgumentOutOfRangeException>(() => PushbackScheduler.Schedule(model, slope, rfs, 10_000.0, maxPhases: PushbackScheduler.MaxPhasesLimit + 1));
            Assert.Throws<ArgumentException>(() => PushbackScheduler.ScheduleFromShells(model, r1.Shells, new[] { new ConeOffset(0, 0, 0) }, 10_000.0));
            var badModel = new BlockModel3D {
                Nx = 2, Ny = 2, Nz = 1, CellM = 10.0, BenchHeightM = 10.0,
                ExistingZ = new[] { 10.0 } // wrong length (1 != 4)
            };
            Assert.Throws<ArgumentException>(() => PushbackScheduler.ScheduleFromShells(badModel, r1.Shells, r1.Offsets, 10_000.0));

            // UTM / (X0, Y0, Z0) translation invariance
            double ox = 327_000.0, oy = 5_642_000.0, oz = -150.0;
            var shiftedModel = BlockModel3D.FromValues(5, 5, 3, 10.0, 10.0, w, x0: ox, y0: oy, z0: oz);
            var shiftedRes = PushbackScheduler.Schedule(shiftedModel, slope, new[] { 1.0 }, 4000.0, maxConeLevels: 2);
            Assert.Equal(vr.Phases.Count, shiftedRes.Phases.Count);
            for (int p = 0; p < vr.Phases.Count; ++p) {
                Assert.Equal(vr.Phases[p].PhaseSelected, shiftedRes.Phases[p].PhaseSelected);
                for (int c = 0; c < vr.Phases[p].ShellZ.Length; ++c)
                    Assert.Equal(vr.Phases[p].ShellZ[c] + oz, shiftedRes.Phases[p].ShellZ[c], 9);
            }
            var shDs = shiftedRes.Phases[shiftedRes.Phases.Count - 1].ToDesignSurface(name: "Shifted");
            Assert.Equal(shiftedRes.Phases[shiftedRes.Phases.Count - 1].ShellZ[12], shDs.TargetZ(ox + 25.0, oy + 25.0), 9);

            // ForbiddenColumn blocks downward cones (never treated as pass-through air)
            var forbCol = new bool[5 * 5];
            forbCol[2 + 5 * 2] = true; // protect center surface column
            var forbValues = new double[5 * 5 * 3];
            Array.Fill(forbValues, -1.0);
            forbValues[2 + 5 * (2 + 5 * 0)] = 100.0; // rich ore directly under forbidden column
            forbValues[1 + 5 * (2 + 5 * 0)] = 100.0; // adjacent ore whose 45-deg upward cone hits center column
            var forbModel = BlockModel3D.FromValues(5, 5, 3, 10.0, 10.0, forbValues, forbiddenColumn: forbCol);
            var forbRes = PushbackScheduler.Schedule(forbModel, slope, new[] { 1.0 }, 4000.0, maxConeLevels: 2);
            Assert.True(forbRes.AllPhasesFeasible);
            Assert.Empty(forbRes.Phases); // neither ore block can be mined because their cones touch forbidden column
            // Direct closure check: mining below a forbidden cell returns false
            var badMined = new bool[5 * 5 * 3];
            var badActive = new bool[5 * 5 * 3];
            var badForb = new bool[5 * 5 * 3];
            badMined[2 + 5 * (2 + 5 * 0)] = true;
            badForb[2 + 5 * (2 + 5 * 2)] = true;
            Assert.False(PushbackScheduler.CheckActiveClosure(5, 5, 3, badMined, badActive, badForb, new[] { new ConeOffset(0, 0, 1) }));
        }

        [Trait("Category", "Nightly")]
        [RealDataFact]
        public void Real_Hambach_Pushback_272M_vs_E2()
        {
            string dir = Environment.GetEnvironmentVariable("G3_EPOCH_DIR") ?? "";
            Assert.True(Directory.Exists(dir), "G3_EPOCH_DIR not set");
            int km = 10, cxKm = 327, cyKm = 5642, e0Km = cxKm - km / 2, n0Km = cyKm - km / 2;
            var e0 = DgmTileStore.DownloadHambach1mAsync(km, centreEastingKm: cxKm, centreNorthingKm: cyKm).GetAwaiter().GetResult();
            var tr = new LigniteEpochDig.TileRasters(dir, "bdom2025", e0Km, n0Km, km, km);
            Assert.True(tr.Loaded > 0, "no E2 tiles in " + dir);

            Func<double, double, double> e0Fn = (x, y) => e0.CellHeight((int)Math.Floor(x), (int)Math.Floor(y));
            Func<double, double, double> e2Fn = (x, y) => tr[(int)Math.Floor(x), (int)Math.Floor(y)];

            var econ = PitEconomics.FromBreakEvenStripRatio(2.5, wasteCostPerM3: 1.0);
            var model = BlockModel3D.FromStore(e0, cellM: 200.0, benchHeightM: 30.0, econ, baseEpochName: "E0");
            var slope = PitSlopeRule.Uniform(26.0);

            var sw = System.Diagnostics.Stopwatch.StartNew();
            var res = PushbackScheduler.Schedule(model, slope, new[] { 0.50, 0.75, 1.00 }, periodCutBudgetM3: 272_500_000.0, maxConeLevels: 6, maxPhases: 1);
            sw.Stop();

            Assert.True(res.AllPhasesFeasible);
            Assert.Single(res.Phases);
            var ph = res.Phases[0];
            var ds = ph.ToDesignSurface(e0Fn, name: "Pushback_P0_272M");
            var rep = DesignSurfaceEpochComparison.Compare(e0Fn, ds, e0Fn, e2Fn, 0.0, 0.0, e0.WidthMetres, e0.HeightMetres, cellM: 25.0);
            _out.WriteLine($"[{sw.ElapsedMilliseconds} ms] {ph.Summary()}");
            _out.WriteLine($"  -> IoU={rep.DesignCutIoU:F3} (raw {rep.DesignCutIoURaw:F3}), D-vs-E2 RMS={rep.DesignVsE2Dz.RmsM:F2} m (E0={rep.BaselineDz.RmsM:F2} m, gain {rep.DesignRmsImprovementOverE0 * 100.0:F1}%), verdict={rep.Verdict}");
        }
    }
}
