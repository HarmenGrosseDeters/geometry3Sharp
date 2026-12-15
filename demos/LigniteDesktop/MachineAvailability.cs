using System;

namespace LigniteDesktop
{
    /// <summary>
    /// Deterministic up/down process of one machine: alternating exponential up times (mean <see cref="MtbfHours"/>) and repair or maintenance
    /// times (mean <see cref="MttrHours"/>), drawn from a seeded generator, so a run is reproducible and independent of the time step.
    /// Long-run technical availability = MTBF / (MTBF + MTTR). The defaults are ASSUMED values (published availability and downtime statistics
    /// of the Rhenish machines are not public in detail); the time-model package calibrates them on public annual totals. NON-CERTIFIED demo model.
    /// </summary>
    public sealed class MachineAvailability
    {
        /// <summary> assumed mean time between stops of a bucket-wheel excavator (h) </summary>
        public const double DefaultExcavatorMtbfH = 34.0;
        /// <summary> assumed mean stop duration of a bucket-wheel excavator (h); with the MTBF above the availability is 0.85 </summary>
        public const double DefaultExcavatorMttrH = 6.0;
        /// <summary> assumed mean time between stops of a spreader (h) </summary>
        public const double DefaultSpreaderMtbfH = 60.0;
        /// <summary> assumed mean stop duration of a spreader (h); availability 0.88 </summary>
        public const double DefaultSpreaderMttrH = 8.0;

        public double MtbfHours { get; }
        public double MttrHours { get; }
        public bool IsUp { get; private set; } = true;
        public double UpSeconds { get; private set; }
        public double DownSeconds { get; private set; }
        public int StopCount { get; private set; }
        public double LongRunAvailability => MtbfHours / (MtbfHours + MttrHours);

        ulong _state;
        double _remainingS;

        public MachineAvailability(double mtbfHours, double mttrHours, ulong seed)
        {
            MtbfHours = Math.Max(0.01, mtbfHours);
            MttrHours = Math.Max(0.0, mttrHours);
            _state = seed * 0x9E3779B97F4A7C15UL + 0x1234567UL;
            if (_state == 0) _state = 1;
            _remainingS = Draw(MtbfHours);
        }

        public static ulong SeedFromId(string id)
        {
            ulong h = 1469598103934665603UL;
            foreach (char c in id ?? "") { h ^= c; h *= 1099511628211UL; }
            return h;
        }

        double NextUnit()
        {
            _state ^= _state << 13; _state ^= _state >> 7; _state ^= _state << 17;
            return ((_state >> 11) + 0.5) / 9007199254740992.0;
        }

        double Draw(double meanHours) => meanHours <= 0 ? 0.0 : -Math.Log(NextUnit()) * meanHours * 3600.0;

        /// <summary> Moves the machine's own clock forward by <paramref name="simDt"/> seconds (any step size, state changes are exact) and returns whether it is up at the end </summary>
        public bool Advance(double simDt)
        {
            double left = double.IsFinite(simDt) ? Math.Max(0.0, simDt) : 0.0;
            if (MttrHours <= 0.0) { UpSeconds += left; return true; }
            while (left > 0) {
                double part = Math.Min(left, _remainingS);
                if (IsUp) UpSeconds += part; else DownSeconds += part;
                _remainingS -= part;
                left -= part;
                if (_remainingS <= 1e-9) {
                    IsUp = !IsUp;
                    if (!IsUp) ++StopCount;
                    _remainingS = Math.Max(1.0, Draw(IsUp ? MtbfHours : MttrHours));
                }
            }
            return IsUp;
        }
    }

    /// <summary>
    /// Settings of the material-flow model of the auto mine. All values are ASSUMED (see the comments) and labelled so; <see cref="Nameplate"/> switches the
    /// causal limits off again, for A/B runs and for tests that need the old unlimited behaviour. NON-CERTIFIED demo model.
    /// </summary>
    public sealed class FlowModelOptions
    {
        /// <summary> an excavator stops digging while the belt chain in front of it is full (its hopper queue holds the buffer) </summary>
        public bool Interlocks { get; set; } = true;
        /// <summary> excavators and spreaders follow a deterministic up/down process (<see cref="MachineAvailability"/>) </summary>
        public bool UseAvailability { get; set; } = true;
        /// <summary> share of the published peak capacity an excavator reaches while it is up and not blocked (cutting resistance, bench geometry, swing time); assumed </summary>
        public double ExcavatorPerformanceFactor { get; set; } = 0.85;
        public double ExcavatorMtbfHours { get; set; } = MachineAvailability.DefaultExcavatorMtbfH;
        public double ExcavatorMttrHours { get; set; } = MachineAvailability.DefaultExcavatorMttrH;
        public double SpreaderMtbfHours { get; set; } = MachineAvailability.DefaultSpreaderMtbfH;
        public double SpreaderMttrHours { get; set; } = MachineAvailability.DefaultSpreaderMttrH;
        /// <summary> seed offset so runs with different seeds give different stop patterns (same seed: identical) </summary>
        public ulong Seed { get; set; } = 1;

        /// <summary> published peak capacity, no stops, no interlock: the behaviour before the flow model </summary>
        public static FlowModelOptions Nameplate => new FlowModelOptions { Interlocks = false, UseAvailability = false, ExcavatorPerformanceFactor = 1.0 };
    }
}
