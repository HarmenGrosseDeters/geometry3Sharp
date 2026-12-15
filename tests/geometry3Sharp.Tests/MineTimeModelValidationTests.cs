using System;
using System.Linq;
using LigniteDesktop;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// V1 of docs/design/LIGNITE_TIME_MODEL_VALIDATION.md: the default time model against the published annual totals of the Hambach mine.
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
    }
}
