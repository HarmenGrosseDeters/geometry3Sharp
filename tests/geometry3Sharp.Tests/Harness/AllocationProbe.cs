#if NET
using System;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Allocation of one call on the calling thread, for the checks that tell an allocation-free path (FixedArith) from one that
    /// allocates on every call (the BigInteger fallback). The call runs <see cref="WarmUpCalls"/> times first and is then measured
    /// <see cref="MeasuredCalls"/> times, each on its own, on the SAME input. What the library allocates repeats on every call; what the
    /// runtime allocates on the thread by itself (2 to 7 KB in one call of a run, with the quick JIT off and after warm-up: #2953, PR 2981,
    /// master run 49929480842) does not. So an allocation-free path shows 0 bytes in its least call (<see cref="Min"/>), and a path that
    /// allocates shows bytes in every call (<see cref="Min"/> above 0). (Every call 0 was tried first and flaked twice in a day.)
    /// </summary>
    static class AllocationProbe
    {
        public const int WarmUpCalls = 50;
        public const int MeasuredCalls = 5;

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
