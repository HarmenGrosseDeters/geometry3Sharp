#if NET
using System;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Allocation of one call on the calling thread, for the checks that tell an allocation-free path (FixedArith) from one that
    /// allocates on every call (the BigInteger fallback). The runtime allocates on the thread during JIT work (tier-up, OSR, a
    /// call-counting stub; #2002, #2953), so the call runs <see cref="WarmUpCalls"/> times first and only then is measured:
    /// <see cref="MeasuredCalls"/> times, each on its own. A free path must show 0 bytes in EVERY measured call (<see cref="Max"/>),
    /// a path that allocates must show bytes in every one (<see cref="Min"/>).
    /// </summary>
    static class AllocationProbe
    {
        public const int WarmUpCalls = 50;
        public const int MeasuredCalls = 3;

        public static (long Min, long Max) Measure(Func<int> call, int warmUp = WarmUpCalls, int measured = MeasuredCalls)
        {
            Action action = () => call();
            return Measure(action, warmUp, measured);
        }

        /// <summary> the same for a unit of work (eg a pass over all cases): <paramref name="warmUp"/> runs, then <paramref name="measured"/> runs each on its own </summary>
        public static (long Min, long Max) Measure(Action call, int warmUp = WarmUpCalls, int measured = MeasuredCalls)
        {
            for (int k = 0; k < warmUp; ++k) call();
            long min = long.MaxValue, max = 0;
            for (int k = 0; k < measured; ++k) {
                long before = GC.GetAllocatedBytesForCurrentThread();
                call();
                long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
                min = Math.Min(min, bytes);
                max = Math.Max(max, bytes);
            }
            return (min, max);
        }
    }
}
#endif
