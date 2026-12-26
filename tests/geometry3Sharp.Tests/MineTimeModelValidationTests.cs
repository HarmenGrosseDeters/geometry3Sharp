using System;
using System.Linq;
using LigniteDesktop;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// V1 of docs/internal/design/LIGNITE_TIME_MODEL_VALIDATION.md: the default time model against the published annual totals of the Hambach mine.
    /// The tolerance is the one pre-registered there (factor 2 around the 2022 figure); the default option values were fixed in the code before this test existed.
    /// </summary>
    public class MineTimeModelValidationTests
    {
        const double Published2022OverburdenM3 = 80e6;     // Bezirksregierung, Monitoring Hambach 2022/2023, section 3
        const double Published2023OverburdenM3 = 65e6;
        const double NameplateBankPerDay = 240000.0;       // published, solid (bank) m3 a day, peak
        readonly ITestOutputHelper _out;
        public MineTimeModelValidationTests(ITestOutputHelper o) { _out = o; }

        static double Year(MineTimeModelOptions o, int machines, double bankM3PerHourNameplate, out double oee)
        {
            var m = new MineTimeModel(o);
            double effective = 0, wall = 0;
            for (int i = 0; i < machines; ++i) {
                var a = m.For($"Bagger_{i + 1}").Account(0, 365 * 86400.0);
                effective += a.EffectiveSeconds; wall += a.WallSeconds;
            }
            oee = effective / wall;
            return effective / 3600.0 * bankM3PerHourNameplate;
        }

        [Fact]
        public void Canary_WithoutTimeModel_ThreeMachinesMoveThreeTimesNameplate()
        {
            var o = new MineTimeModelOptions { PerformanceFactor = 1, ShiftChangeMinutes = 0, ServiceHours = 0, OverhaulDays = 0, MtbfHours = 0, MttrHours = 0, WeatherEventsPerYear = 0, RampUpMinutes = 0, ColdStart = false };
            double v = Year(o, 3, NameplateBankPerDay / 24.0, out double oee);
            Assert.Equal(1.0, oee, 12);
            Assert.Equal(3 * NameplateBankPerDay * 365.0, v, 0);   // 262.8 Mio m3: the figure of review defect D6
        }

        [Fact]
        public void H1_DefaultFleetYear_IsWithinFactorTwoOfThe2022Figure()
        {
            // the demo's own reading: the spec says 10,000 loose m3/h, bank = loose / swell; the published reading: 240,000 bank m3 a day
            double demoBankPerHour = G3Demos.Demos.ExcavatorSpec.Bagger288.CapacityLooseM3PerHour / SpreaderAgent.SwellFactor;
            double pubBankPerHour = NameplateBankPerDay / 24.0;
            foreach (var (name, cap) in new[] { ("demo reading (loose spec / swell)", demoBankPerHour), ("published reading (bank)", pubBankPerHour) }) {
                var v = new double[20]; double oeeSum = 0;
                for (int s = 0; s < v.Length; ++s) { v[s] = Year(new MineTimeModelOptions { Seed = s + 1 }, 3, cap, out double oee); oeeSum += oee; }
                double mean = v.Average(), sd = Math.Sqrt(v.Sum(x => (x - mean) * (x - mean)) / (v.Length - 1));
                _out.WriteLine($"{name}: 3 machines, 365 d, 20 seeds: mean {mean / 1e6:F1} Mio m3 (sd {sd / 1e6:F2}), OEE {oeeSum / v.Length:F3}; ratio to 2022 {mean / Published2022OverburdenM3:F2}, to 2023 {mean / Published2023OverburdenM3:F2}");
                Assert.InRange(mean / Published2022OverburdenM3, 0.5, 2.0);
            }
        }

        // ---- V1b and V1c: the real fleet (owner-supplied 2026-12-15): 6 x 240,000, 1 x 200,000, 1 x 100,000 bank m3 a day ----

        static readonly double[] HistoricFleetBankPerDay = { 240000, 240000, 240000, 240000, 240000, 240000, 200000, 100000 };
        const double CoalDensityTPerM3 = 1.3;   // assumed

        static double FleetYear(MineTimeModelOptions o, double[] bankPerDay, out double oee)
        {
            var m = new MineTimeModel(o);
            double volume = 0, eff = 0, wall = 0;
            for (int i = 0; i < bankPerDay.Length; ++i) {
                var a = m.For($"Bagger_{i + 1}").Account(0, 365 * 86400.0);
                volume += a.EffectiveSeconds / 3600.0 * bankPerDay[i] / 24.0; eff += a.EffectiveSeconds; wall += a.WallSeconds;
            }
            oee = eff / wall;
            return volume;
        }

        [Fact]
        public void V1b_V1c_RealFleet_CapabilityAgainst2022AndAFullDemandYear()
        {
            var v = new double[20]; double oeeSum = 0;
            for (int s = 0; s < v.Length; ++s) { v[s] = FleetYear(new MineTimeModelOptions { Seed = s + 1 }, HistoricFleetBankPerDay, out double oee); oeeSum += oee; }
            double mean = v.Average(), sd = Math.Sqrt(v.Sum(x => (x - mean) * (x - mean)) / (v.Length - 1));
            double total2022 = Published2022OverburdenM3 + 25e6 / CoalDensityTPerM3, total2023 = Published2023OverburdenM3 + 17e6 / CoalDensityTPerM3;
            double nameplateYear = HistoricFleetBankPerDay.Sum() * 365.0;
            _out.WriteLine($"historic fleet (8 machines, nameplate {nameplateYear / 1e6:F0} Mio m3/a): capability {mean / 1e6:F1} Mio m3/a (sd {sd / 1e6:F2}), OEE {oeeSum / v.Length:F3}");
            _out.WriteLine($"2022 total moved about {total2022 / 1e6:F0} Mio m3: ratio capability/2022 {mean / total2022:F2}; implied demand factor {total2022 / mean:F3}; per machine {total2022 / 8 / 1e6:F1} Mio m3/a = {total2022 / 8 / (nameplateYear / 8) * 100:F1} % of the mean nameplate");
            _out.WriteLine($"2023 total moved about {total2023 / 1e6:F0} Mio m3: ratio {mean / total2023:F2}; implied demand factor {total2023 / mean:F3}");
            _out.WriteLine($"full-demand year (about 300 Mio m3): ratio capability/300 {mean / 300e6:F2}");
            Assert.InRange(mean / 300e6, 0.5, 2.0);                              // H1c
            Assert.InRange(total2022 / mean, 0.0, 1.0);                           // H1b is not asserted (pre-registered prediction: it fails); the demand factor must be a share
        }

        // ---- H3: demand as an annual production plan (pre-registered, section 5b) ----

        [Fact]
        public void H3_TheHistoricFleetMeetsTheThreePlans_AtAPlausibleUtilisation_ThatFallsOverTheYears()
        {
            var o = new MineTimeModelOptions();
            var fits = new[] { ProductionPlan.Hambach2018(), ProductionPlan.Hambach2022(), ProductionPlan.Hambach2023() }.Select(p => (p, f: p.Fit(o, HistoricFleetBankPerDay))).ToArray();
            foreach (var (p, f) in fits)
                _out.WriteLine($"{p.Name}: required {f.RequiredBankM3PerYear / 1e6:F0} Mio m3 (coal {p.CoalBankM3PerYear / 1e6:F0}, overburden {p.OverburdenBankM3PerYear / 1e6:F0}) of capability {f.CapabilityBankM3PerYear / 1e6:F0}: utilisation {f.Utilisation:F3}, feasible {f.Feasible}");
            foreach (var (p, f) in fits) { Assert.True(f.Feasible, p.Name); Assert.InRange(f.Utilisation, 0.2, 0.8); }
            Assert.True(fits[0].f.Utilisation > fits[1].f.Utilisation && fits[1].f.Utilisation > fits[2].f.Utilisation);
        }

        [Fact]
        public void Plan_ArithmeticAndFit_HaveKnownResults()
        {
            var plan = new ProductionPlan { CoalMtPerYear = 13.0, CoalDensityTPerM3 = 1.3, OverburdenM3PerTonne = 2.0 };
            Assert.Equal(10e6, plan.CoalBankM3PerYear, 3);
            Assert.Equal(26e6, plan.OverburdenBankM3PerYear, 3);
            Assert.Equal(36e6, plan.TotalBankM3PerYear, 3);
            // one machine of 100,000 m3 a day without any loss: capability 36.5 Mio m3; 36 Mio asked: utilisation 36 / 36.5
            var bare = new MineTimeModelOptions { PerformanceFactor = 1, ShiftChangeMinutes = 0, ServiceHours = 0, OverhaulDays = 0, MtbfHours = 0, MttrHours = 0, WeatherEventsPerYear = 0, RampUpMinutes = 0, ColdStart = false };
            var r = plan.Fit(bare, new[] { 100000.0 }, seeds: 3);
            Assert.Equal(36.5e6, r.CapabilityBankM3PerYear, 3);
            Assert.Equal(36.0 / 36.5, r.Utilisation, 9);
            Assert.True(r.Feasible); Assert.Equal(0.0, r.ShortfallBankM3PerYear);
            // twice the coal: out of reach, shortfall known, demand factor capped at 1
            plan.CoalMtPerYear = 26.0;
            var r2 = plan.Fit(bare, new[] { 100000.0 }, seeds: 3);
            Assert.False(r2.Feasible); Assert.Equal(72e6 - 36.5e6, r2.ShortfallBankM3PerYear, 3); Assert.Equal(1.0, r2.DemandFactor);
        }

        [Fact]
        public void DemandFactorOfAFit_ReproducesThePlanInTheModel()
        {
            var o = new MineTimeModelOptions();
            var plan = ProductionPlan.Hambach2022();
            var fit = plan.Fit(o, HistoricFleetBankPerDay);
            double total = 0;
            for (int s = 1; s <= 20; ++s) {
                var oo = o.Clone(); oo.Seed = s; oo.DemandFactor = fit.DemandFactor;
                total += FleetYear(oo, HistoricFleetBankPerDay, out _);
            }
            Assert.InRange(total / 20 - plan.TotalBankM3PerYear, -1e4, 1e4);   // within 1e4 m3 of 99 Mio
        }
    }
}
