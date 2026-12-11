using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;

namespace g3
{
    // MEASUREMENT ONLY (B2 upper bound, #2409), never merged.
    internal static class B2Probe
    {
        public static readonly long[] Totals = new long[12];
        public static long Now() { return Stopwatch.GetTimestamp(); }
        public static void Flush(long[] ub) { for (int i = 0; i < 12; ++i) Interlocked.Add(ref Totals[i], ub[i]); }
        public static void Report(Dictionary<string, long> counts)
        {
            double tf = Stopwatch.Frequency / 1000.0;
            string[] nm = { "cc_ok", "cc_no", "cc_ok_replay", "cc_no_replay" };
            for (int i = 0; i < 4; ++i) { counts["ub_ms_" + nm[i]] = (long)(Totals[i] / tf); counts["ub_n_" + nm[i]] = Totals[4 + i]; }
            counts["ub_ms_carry_bound_ok"] = (long)(Totals[8] / tf);
        }
    }
}
