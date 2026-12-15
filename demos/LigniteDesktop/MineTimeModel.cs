using System;
using System.Collections.Generic;

namespace LigniteDesktop
{
    /// <summary> Why a machine does not produce, or produces less. Order is the priority when stops overlap (lowest value wins the attribution). </summary>
    public enum DowntimeReason
    {
        None = 0,
        Overhaul = 1,
        Failure = 2,
        Weather = 3,
        PlannedService = 4,
        ShiftChange = 5
    }

    /// <summary>
    /// Values of the time model. Every value is assumed unless <see cref="Sources"/> says otherwise; none is calibrated to a mine.
    /// A volume simulated with these values is an illustration, not a forecast and not certified.
    /// </summary>
    public sealed class MineTimeModelOptions
    {
        /// <summary> seed of every random schedule (failures, weather) </summary>
        public int Seed { get; set; } = 1;
        /// <summary> share of the nameplate capacity reached while running (cutting resistance, swing and positioning duty cycle) </summary>
        public double PerformanceFactor { get; set; } = 0.80;
        /// <summary> share of the running time that is asked for (1 = production is limited by the machines only; below 1 = demand, e.g. power plant load) </summary>
        public double DemandFactor { get; set; } = 1.0;
        /// <summary> length of a shift in hours (continuous three-shift operation) </summary>
        public double ShiftHours { get; set; } = 8.0;
        /// <summary> handover stop at every shift change </summary>
        public double ShiftChangeMinutes { get; set; } = 20.0;
        /// <summary> planned service stop: every this many days, this many hours; machines are staggered by one day each </summary>
        public double ServiceIntervalDays { get; set; } = 7.0;
        public double ServiceHours { get; set; } = 8.0;
        /// <summary> yearly overhaul of this many days; machine k starts (60 + 30 k) days after time zero, modulo the interval (so machine 11 and above wrap) </summary>
        public double OverhaulIntervalDays { get; set; } = 365.0;
        public double OverhaulDays { get; set; } = 21.0;
        /// <summary> failures: exponential time between failures and repair times, both in calendar hours </summary>
        public double MtbfHours { get; set; } = 60.0;
        public double MttrHours { get; set; } = 6.0;
        /// <summary> weather stops of the whole site (rain on the benches, frost, storm): events per year, mean duration, cap on one event; more events in winter </summary>
        public double WeatherEventsPerYear { get; set; } = 30.0;
        public double WeatherMeanHours { get; set; } = 5.0;
        public double WeatherMaxHours { get; set; } = 48.0;
        public double WeatherWinterAmplitude { get; set; } = 0.5;
        /// <summary> day of the year of simulated time zero (0 = 1 January); sets the season of the weather </summary>
        public double StartDayOfYear { get; set; } = 0.0;
        /// <summary> linear run-up from zero to full rate after every stop except a shift change, and after the cold start at time zero </summary>
        public double RampUpMinutes { get; set; } = 90.0;
        public bool ColdStart { get; set; } = true;

        public const string Sources = "assumed: all values (typical ranges for bucket-wheel excavators in continuous operation, not published for a given mine); published: 240,000 m3 a day peak per machine is in the machine spec, not here";

        public MineTimeModelOptions Clone() => (MineTimeModelOptions)MemberwiseClone();

        public void Validate()
        {
            if (!(PerformanceFactor > 0 && PerformanceFactor <= 1)) throw new ArgumentException("PerformanceFactor must be in (0,1]");
            if (!(DemandFactor > 0 && DemandFactor <= 1)) throw new ArgumentException("DemandFactor must be in (0,1]");
            if (!(ShiftHours > 0)) throw new ArgumentException("ShiftHours must be > 0");
            if (ShiftChangeMinutes < 0 || ShiftChangeMinutes >= ShiftHours * 60.0) throw new ArgumentException("ShiftChangeMinutes must be in [0, shift length)");
            if (ServiceHours < 0 || (ServiceHours > 0 && ServiceIntervalDays * 24.0 <= ServiceHours)) throw new ArgumentException("service stop must be shorter than its interval");
            if (OverhaulDays < 0 || (OverhaulDays > 0 && OverhaulIntervalDays <= OverhaulDays)) throw new ArgumentException("overhaul must be shorter than its interval");
            if (MtbfHours < 0 || MttrHours < 0) throw new ArgumentException("MtbfHours and MttrHours must be >= 0");
            if (WeatherEventsPerYear < 0 || WeatherMeanHours < 0 || WeatherMaxHours < 0) throw new ArgumentException("weather values must be >= 0");
            if (WeatherWinterAmplitude < 0 || WeatherWinterAmplitude > 1) throw new ArgumentException("WeatherWinterAmplitude must be in [0,1]");
            if (RampUpMinutes < 0) throw new ArgumentException("RampUpMinutes must be >= 0");
        }
    }

    /// <summary> Seconds of a time window by use. The parts add up to <see cref="WallSeconds"/>. </summary>
    public sealed class TimeAccount
    {
        public double WallSeconds;
        /// <summary> seconds lost to a stop, indexed by <see cref="DowntimeReason"/> (index 0 unused) </summary>
        public readonly double[] StopSeconds = new double[6];
        /// <summary> seconds lost to the run-up after a stop (area above the ramp) </summary>
        public double RampLossSeconds;
        /// <summary> seconds lost because less than the full running time is asked for (<see cref="MineTimeModelOptions.DemandFactor"/>) </summary>
        public double DemandLossSeconds;
        /// <summary> seconds lost to the performance factor </summary>
        public double PerformanceLossSeconds;
        /// <summary> nameplate-equivalent seconds: the time a machine at nameplate would need for the same volume </summary>
        public double EffectiveSeconds;

        public double TotalStopSeconds { get { double s = 0; for (int i = 1; i < StopSeconds.Length; ++i) s += StopSeconds[i]; return s; } }
        /// <summary> effective seconds over wall seconds: the product of availability, utilisation and performance (OEE) </summary>
        public double Oee => WallSeconds > 0 ? EffectiveSeconds / WallSeconds : 0.0;
        /// <summary> share of the wall time the machine is not stopped (technical availability incl. planned stops) </summary>
        public double Availability => WallSeconds > 0 ? 1.0 - TotalStopSeconds / WallSeconds : 0.0;

        public void Add(TimeAccount o)
        {
            WallSeconds += o.WallSeconds;
            for (int i = 0; i < StopSeconds.Length; ++i) StopSeconds[i] += o.StopSeconds[i];
            RampLossSeconds += o.RampLossSeconds;
            DemandLossSeconds += o.DemandLossSeconds;
            PerformanceLossSeconds += o.PerformanceLossSeconds;
            EffectiveSeconds += o.EffectiveSeconds;
        }
    }

    /// <summary>
    /// The time schedule of all machines of one mine: shared weather, a staggered service and overhaul plan, independent failures.
    /// Deterministic: the same options and the same machines requested in the same order give the same schedule, bit for bit, whatever the order of the time queries (the stagger of service and overhaul follows the order in which the machines are first requested).
    /// </summary>
    public sealed class MineTimeModel
    {
        public MineTimeModelOptions Options { get; }
        readonly Dictionary<string, MachineTimeline> _lines = new Dictionary<string, MachineTimeline>(StringComparer.Ordinal);
        readonly List<Stop> _weather = new List<Stop>();
        double _weatherCoveredTo;   // weather is generated day by day up to here (seconds)
        readonly Rng _weatherRng;

        public MineTimeModel(MineTimeModelOptions options)
        {
            Options = (options ?? new MineTimeModelOptions()).Clone();
            Options.Validate();
            _weatherRng = new Rng(Mix(Options.Seed, 0x57656174));
        }

        /// <summary> The timeline of a machine; the same id returns the same object. The first request of an id fixes its place in the stagger. </summary>
        public MachineTimeline For(string machineId)
        {
            if (machineId == null) throw new ArgumentNullException(nameof(machineId));
            if (!_lines.TryGetValue(machineId, out var line)) {
                int index = _lines.Count;
                line = new MachineTimeline(this, machineId, index);
                _lines[machineId] = line;
            }
            return line;
        }

        internal void EnsureWeather(double toSeconds)
        {
            var o = Options;
            while (_weatherCoveredTo < toSeconds) {
                double day = _weatherCoveredTo / 86400.0;
                double doy = (o.StartDayOfYear + day) % 365.0;
                // winter weight, mean 1 over the year: 1 + a cos(2 pi (doy - 15) / 365)
                double w = 1.0 + o.WeatherWinterAmplitude * Math.Cos(2.0 * Math.PI * (doy - 15.0) / 365.0);
                double lambda = o.WeatherEventsPerYear / 365.0 * w;
                // Poisson count by inversion (lambda is small)
                int n = 0;
                double L = Math.Exp(-lambda), p = _weatherRng.NextDouble();
                double cum = L, term = L;
                while (p > cum && n < 20) { ++n; term *= lambda / n; cum += term; }
                for (int k = 0; k < n; ++k) {
                    double start = _weatherCoveredTo + _weatherRng.NextDouble() * 86400.0;
                    double dur = Math.Min(o.WeatherMaxHours, -Math.Log(1.0 - _weatherRng.NextDouble()) * o.WeatherMeanHours) * 3600.0;
                    if (dur > 0) _weather.Add(new Stop(start, start + dur, DowntimeReason.Weather));
                }
                _weatherCoveredTo += 86400.0;
            }
        }

        internal List<Stop> WeatherStops => _weather;
        internal double WeatherCoveredTo => _weatherCoveredTo;

        internal static ulong Mix(int seed, int salt)
        {
            ulong z = ((ulong)(uint)seed << 32) ^ (uint)salt;
            z += 0x9E3779B97F4A7C15UL;
            z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
            z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
            return z ^ (z >> 31);
        }

        internal static int IdHash(string id)
        {
            uint h = 2166136261u;   // FNV-1a, stable across runtimes (string.GetHashCode is not)
            foreach (char c in id) { h ^= c; h *= 16777619u; }
            return (int)h;
        }

        internal readonly struct Stop
        {
            public readonly double Start, End;
            public readonly DowntimeReason Reason;
            public Stop(double s, double e, DowntimeReason r) { Start = s; End = e; Reason = r; }
        }

        /// <summary> SplitMix64: a fixed generator, so schedules do not depend on the runtime's System.Random. </summary>
        internal sealed class Rng
        {
            ulong _s;
            public Rng(ulong seed) { _s = seed; }
            public double NextDouble()
            {
                _s += 0x9E3779B97F4A7C15UL;
                ulong z = _s;
                z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
                z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
                z ^= z >> 31;
                return (z >> 11) * (1.0 / 9007199254740992.0);
            }
        }
    }

    /// <summary> The schedule of one machine: non-overlapping stops, each followed by a run-up. Times are simulated seconds from zero. </summary>
    public sealed class MachineTimeline
    {
        const double BlockSeconds = 30.0 * 86400.0;

        readonly MineTimeModel _model;
        readonly MineTimeModelOptions _o;
        readonly int _index;
        readonly MineTimeModel.Rng _rng;
        public string MachineId { get; }

        // generated so far: raw stops are produced block by block in order, merged stops are final up to _mergedTo
        readonly List<MineTimeModel.Stop> _stops = new List<MineTimeModel.Stop>();   // merged, sorted, non-overlapping
        // per stop: the time the current run-up counts from when the machine is running after this stop: the end of the last stop that is not a shift change
        // (a handover pauses the run-up, it does not restart it), or the cold start at time zero, or -infinity when there is none
        readonly List<double> _rampRef = new List<double>();
        double _generatedTo;     // raw stops of the machine are complete up to here
        double _failureClock;    // next failure starts here (random process state)
        double _failureEnd;      // end of the last generated failure
        bool _failureInit;

        internal MachineTimeline(MineTimeModel model, string id, int index)
        {
            _model = model; _o = model.Options; _index = index; MachineId = id;
            _rng = new MineTimeModel.Rng(MineTimeModel.Mix(_o.Seed, MineTimeModel.IdHash(id) ^ 0x4D616368));
        }

        double Ramp => _o.RampUpMinutes * 60.0;

        // ---- generation -------------------------------------------------------------------------------------------------

        void EnsureCovered(double t)
        {
            // every stop is generated whole when its block is generated, so covering the query time (plus a margin) is enough
            while (_generatedTo < t + Ramp + 2.0 * 86400.0) GenerateBlock();
        }

        void GenerateBlock()
        {
            double a = _generatedTo, b = a + BlockSeconds;
            var raw = new List<MineTimeModel.Stop>();
            var o = _o;

            // shift changes
            if (o.ShiftChangeMinutes > 0) {
                double shift = o.ShiftHours * 3600.0, len = o.ShiftChangeMinutes * 60.0;
                for (double s = Math.Ceiling(a / shift) * shift; s < b; s += shift) raw.Add(new MineTimeModel.Stop(s, s + len, DowntimeReason.ShiftChange));
            }
            // planned service: staggered by one day per machine
            if (o.ServiceHours > 0) {
                double iv = o.ServiceIntervalDays * 86400.0, off = (_index % Math.Max(1, (int)Math.Round(o.ServiceIntervalDays))) * 86400.0 + 10.0 * 3600.0;
                for (double s = off + Math.Ceiling((a - off) / iv) * iv; s < b; s += iv) raw.Add(new MineTimeModel.Stop(s, s + o.ServiceHours * 3600.0, DowntimeReason.PlannedService));
            }
            // overhaul: staggered by 30 days per machine, first one 60 days after the start
            if (o.OverhaulDays > 0) {
                double iv = o.OverhaulIntervalDays * 86400.0, off = ((60.0 + 30.0 * _index) % o.OverhaulIntervalDays) * 86400.0;   // fleets of 12 or more wrap around the interval
                for (double s = off + Math.Ceiling((a - off) / iv) * iv; s < b; s += iv) raw.Add(new MineTimeModel.Stop(s, s + o.OverhaulDays * 86400.0, DowntimeReason.Overhaul));
            }
            // failures: alternating renewal process in calendar time
            if (o.MtbfHours > 0 && o.MttrHours > 0) {
                if (!_failureInit) { _failureClock = -Math.Log(1.0 - _rng.NextDouble()) * o.MtbfHours * 3600.0; _failureInit = true; }
                while (_failureClock < b) {
                    double dur = -Math.Log(1.0 - _rng.NextDouble()) * o.MttrHours * 3600.0;
                    raw.Add(new MineTimeModel.Stop(_failureClock, _failureClock + dur, DowntimeReason.Failure));
                    _failureEnd = _failureClock + dur;
                    _failureClock = _failureEnd + -Math.Log(1.0 - _rng.NextDouble()) * o.MtbfHours * 3600.0;
                }
            }
            // weather: shared by the site; take every event that starts in this block or earlier and is not yet taken
            _model.EnsureWeather(b);
            foreach (var w in _model.WeatherStops) if (w.Start >= a && w.Start < b) raw.Add(w);

            _generatedTo = b;
            MergeInto(raw);
        }

        // Merge new raw stops into the final list. Stops of earlier blocks that straddle into this block are already in _stops.
        void MergeInto(List<MineTimeModel.Stop> raw)
        {
            raw.Sort((x, y) => { int c = x.Start.CompareTo(y.Start); return c != 0 ? c : ((int)x.Reason).CompareTo((int)y.Reason); });
            // Sweep: elementary pieces by priority. Build boundaries, then for each piece the highest priority reason covering it.
            var all = new List<MineTimeModel.Stop>(raw);
            // take over the tail of the old list that may overlap the new stops (last stop only can straddle forward)
            double from = _generatedTo - BlockSeconds;
            int keep = _stops.Count;
            while (keep > 0 && _stops[keep - 1].End > from) --keep;
            for (int i = keep; i < _stops.Count; ++i) all.Add(_stops[i]);
            _stops.RemoveRange(keep, _stops.Count - keep);

            var cuts = new List<double>(all.Count * 2);
            foreach (var s in all) { cuts.Add(s.Start); cuts.Add(s.End); }
            cuts.Sort();
            all.Sort((x, y) => x.Start.CompareTo(y.Start));
            int next = 0;
            var active = new List<MineTimeModel.Stop>();
            double prev = double.NaN;
            DowntimeReason curReason = DowntimeReason.None; double curStart = 0;
            for (int ci = 0; ci < cuts.Count; ++ci) {
                double c = cuts[ci];
                if (c == prev) continue;
                if (!double.IsNaN(prev)) {
                    // piece [prev, c): reason = best of active
                    DowntimeReason best = DowntimeReason.None;
                    foreach (var s in active) if (s.Start <= prev && s.End >= c) if (best == DowntimeReason.None || (int)s.Reason < (int)best) best = s.Reason;
                    if (best != curReason) {
                        if (curReason != DowntimeReason.None) _stops.Add(new MineTimeModel.Stop(curStart, prev, curReason));
                        curReason = best; curStart = prev;
                    }
                }
                while (next < all.Count && all[next].Start <= c) { active.Add(all[next]); ++next; }
                active.RemoveAll(s => s.End <= c);
                prev = c;
            }
            if (curReason != DowntimeReason.None) _stops.Add(new MineTimeModel.Stop(curStart, prev, curReason));
            // stops that touch stay separate pieces; the run-up reference is rebuilt for the pieces that were (re)merged
            if (_rampRef.Count > keep) _rampRef.RemoveRange(keep, _rampRef.Count - keep);
            for (int i = keep; i < _stops.Count; ++i) {
                double before = i == 0 ? InitialRampRef : _rampRef[i - 1];
                _rampRef.Add(_stops[i].Reason == DowntimeReason.ShiftChange ? before : _stops[i].End);
            }
        }

        double InitialRampRef => _o.ColdStart && Ramp > 0 ? 0.0 : double.NegativeInfinity;

        /// <summary> Run-up factor in [0,1] at time t for a running machine whose run-up counts from <paramref name="reference"/>. </summary>
        double RampFactor(double reference, double t) => Ramp <= 0 || double.IsNegativeInfinity(reference) ? 1.0 : Math.Min(1.0, Math.Max(0.0, (t - reference) / Ramp));

        // ---- queries ----------------------------------------------------------------------------------------------------

        /// <summary> Capacity factor at time t: 0 in a stop, then the run-up, then performance x demand. </summary>
        public double CapacityFactorAt(double t)
        {
            EnsureCovered(t);
            return Rate(t, out _);
        }

        public DowntimeReason ReasonAt(double t)
        {
            EnsureCovered(t);
            int i = StopIndexAtOrBefore(t);
            return i >= 0 && _stops[i].End > t ? _stops[i].Reason : DowntimeReason.None;
        }

        double Rate(double t, out double ramp)
        {
            int i = StopIndexAtOrBefore(t);
            ramp = 1.0;
            if (i >= 0 && _stops[i].End > t) { ramp = 0.0; return 0.0; }
            ramp = RampFactor(i >= 0 ? _rampRef[i] : InitialRampRef, t);
            return ramp * _o.PerformanceFactor * _o.DemandFactor;
        }

        int StopIndexAtOrBefore(double t)
        {
            int lo = 0, hi = _stops.Count - 1, r = -1;
            while (lo <= hi) { int m = (lo + hi) >> 1; if (_stops[m].Start <= t) { r = m; lo = m + 1; } else hi = m - 1; }
            return r;
        }

        /// <summary> Nameplate-equivalent seconds in [t0, t1]: the integral of the capacity factor. Multiply by the nameplate rate to get volume. </summary>
        public double EffectiveSeconds(double t0, double t1) => Account(t0, t1).EffectiveSeconds;

        /// <summary> Splits [t0, t1] into stops, run-up loss, demand loss, performance loss and effective time. </summary>
        public TimeAccount Account(double t0, double t1)
        {
            var a = new TimeAccount();
            if (!(t1 > t0)) return a;
            EnsureCovered(t1);
            a.WallSeconds = t1 - t0;
            double up = 0;   // seconds that are not stopped
            double rampLoss = 0;
            double t = t0;
            int i = StopIndexAtOrBefore(t0);
            while (t < t1) {
                double segEnd;
                bool inStop = i >= 0 && _stops[i].End > t;
                if (inStop) {
                    segEnd = Math.Min(t1, _stops[i].End);
                    a.StopSeconds[(int)_stops[i].Reason] += segEnd - t;
                    t = segEnd;
                    continue;
                }
                double nextStart = i + 1 < _stops.Count ? _stops[i + 1].Start : double.PositiveInfinity;
                segEnd = Math.Min(t1, nextStart);
                double reference = i >= 0 ? _rampRef[i] : InitialRampRef;
                up += segEnd - t;
                if (!double.IsNegativeInfinity(reference) && Ramp > 0 && t < reference + Ramp) {
                    double re = Math.Min(reference + Ramp, segEnd);
                    // loss = integral of (1 - (x - reference) / Ramp) over [t, re]
                    double u0 = t - reference, u1 = re - reference;
                    rampLoss += (re - t) - (u1 * u1 - u0 * u0) / (2.0 * Ramp);
                }
                t = segEnd;
                if (t >= nextStart) ++i;
            }
            double running = up - rampLoss;
            a.RampLossSeconds = rampLoss;
            a.DemandLossSeconds = running * (1.0 - _o.DemandFactor);
            a.PerformanceLossSeconds = running * _o.DemandFactor * (1.0 - _o.PerformanceFactor);
            a.EffectiveSeconds = running * _o.DemandFactor * _o.PerformanceFactor;
            return a;
        }

        /// <summary> The stops in [t0, t1] as (start, end, reason), for logs and the UI. </summary>
        public List<(double start, double end, DowntimeReason reason)> StopsIn(double t0, double t1)
        {
            EnsureCovered(t1);
            var r = new List<(double, double, DowntimeReason)>();
            foreach (var s in _stops) if (s.End > t0 && s.Start < t1) r.Add((s.Start, s.End, s.Reason));
            return r;
        }
    }

    /// <summary>
    /// What the mine is asked to produce in a year: coal in Mt, with the overburden following from a stripping ratio. Demand is an input, not a leftover:
    /// <see cref="Fit"/> says whether a fleet can meet the plan and at what utilisation, and gives the <see cref="MineTimeModelOptions.DemandFactor"/> that reproduces it.
    /// Every value is a plan input; the presets carry their sources and say what is estimated.
    /// </summary>
    public sealed class ProductionPlan
    {
        public string Name { get; set; } = "plan";
        public string Source { get; set; } = "assumed";
        /// <summary> coal to mine in a year, million tonnes </summary>
        public double CoalMtPerYear { get; set; }
        /// <summary> in-situ coal density, t per bank m3 (assumed 1.3, the demo's lignite class density) </summary>
        public double CoalDensityTPerM3 { get; set; } = 1.3;
        /// <summary> overburden per tonne of coal: the stripping ratio in bank m3 per tonne </summary>
        public double OverburdenM3PerTonne { get; set; } = 3.2;

        public double CoalBankM3PerYear => CoalMtPerYear * 1e6 / CoalDensityTPerM3;
        public double OverburdenBankM3PerYear => CoalMtPerYear * 1e6 * OverburdenM3PerTonne;
        /// <summary> everything the excavators must move in a year (the machines do not tell coal from overburden) </summary>
        public double TotalBankM3PerYear => CoalBankM3PerYear + OverburdenBankM3PerYear;

        public void Validate()
        {
            if (!(CoalMtPerYear >= 0) || !(CoalDensityTPerM3 > 0) || !(OverburdenM3PerTonne >= 0)) throw new ArgumentException("coal and ratio must be >= 0 and the density > 0");
        }

        /// <summary> Hambach 2018: coal 38.8 Mt (Bergbehoerden NRW, Jahresbericht 2018, p. 13). The 2018 overburden is not published in the sources read: it uses the 2022 ratio (estimated). </summary>
        public static ProductionPlan Hambach2018() => new ProductionPlan { Name = "Hambach 2018", CoalMtPerYear = 38.8, Source = "coal published (Jahresbericht 2018 der Bergbehoerden NRW, p. 13); overburden estimated with the 2022 ratio" };
        /// <summary> Hambach 2022: about 25 Mt coal and 80 Mio m3 overburden (Bezirksregierung, Monitoring Hambach 2022/2023, section 3); the ratio is 3.2 m3/t by construction. </summary>
        public static ProductionPlan Hambach2022() => new ProductionPlan { Name = "Hambach 2022", CoalMtPerYear = 25.0, OverburdenM3PerTonne = 80.0 / 25.0, Source = "published (Monitoring Hambach 2022/2023)" };
        /// <summary> Hambach 2023: about 17 Mt coal and 65 Mio m3 overburden (same report). </summary>
        public static ProductionPlan Hambach2023() => new ProductionPlan { Name = "Hambach 2023", CoalMtPerYear = 17.0, OverburdenM3PerTonne = 65.0 / 17.0, Source = "published (Monitoring Hambach 2022/2023)" };

        public sealed class FitResult
        {
            /// <summary> bank m3 a year the fleet reaches at full demand with the time model (mean over the seeds) </summary>
            public double CapabilityBankM3PerYear;
            public double RequiredBankM3PerYear;
            /// <summary> required over capability: the share of the available running time the plan needs </summary>
            public double Utilisation => CapabilityBankM3PerYear > 0 ? RequiredBankM3PerYear / CapabilityBankM3PerYear : double.PositiveInfinity;
            public bool Feasible => Utilisation <= 1.0;
            /// <summary> bank m3 a year the plan misses (0 when feasible) </summary>
            public double ShortfallBankM3PerYear => Math.Max(0.0, RequiredBankM3PerYear - CapabilityBankM3PerYear);
            /// <summary> the value of <see cref="MineTimeModelOptions.DemandFactor"/> that makes the fleet produce the plan (1 when the plan is out of reach) </summary>
            public double DemandFactor => Math.Min(1.0, Utilisation);
        }

        /// <summary>
        /// Can the fleet meet the plan? <paramref name="fleetBankM3PerDay"/> are the nameplate rates of the machines in bank m3 a day (the published 240,000 class is
        /// 240,000); the capability is the mean of one year over seeds 1..<paramref name="seeds"/> of the time model at full demand.
        /// </summary>
        public FitResult Fit(MineTimeModelOptions options, IReadOnlyList<double> fleetBankM3PerDay, int seeds = 20)
        {
            Validate();
            if (fleetBankM3PerDay == null || fleetBankM3PerDay.Count == 0) throw new ArgumentException("fleet is empty");
            if (seeds < 1) throw new ArgumentException("seeds must be >= 1");
            double sum = 0;
            for (int s = 1; s <= seeds; ++s) {
                var o = (options ?? new MineTimeModelOptions()).Clone();
                o.Seed = s; o.DemandFactor = 1.0;
                var m = new MineTimeModel(o);
                for (int i = 0; i < fleetBankM3PerDay.Count; ++i)
                    sum += m.For("Bagger_" + (i + 1)).Account(0, 365.0 * 86400.0).EffectiveSeconds / 86400.0 * fleetBankM3PerDay[i];
            }
            return new FitResult { CapabilityBankM3PerYear = sum / seeds, RequiredBankM3PerYear = TotalBankM3PerYear };
        }
    }
}

