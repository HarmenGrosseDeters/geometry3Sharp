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
            // PROBE (#2953): what else the runtime did during each measured call, recorded without allocating, printed only when a call allocated
            var rec = new Record[measured];
            for (int k = 0; k < measured; ++k) {
                long jit0 = System.Runtime.JitInfo.GetCompiledMethodCount(true), jitAll0 = System.Runtime.JitInfo.GetCompiledMethodCount(false);
                long total0 = GC.GetTotalAllocatedBytes(false);
                int gc0 = GC.CollectionCount(0);
                long before = GC.GetAllocatedBytesForCurrentThread();
                call();
                long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
                rec[k] = new Record {
                    Thread = bytes, Global = GC.GetTotalAllocatedBytes(false) - total0, JitThread = System.Runtime.JitInfo.GetCompiledMethodCount(true) - jit0,
                    JitAll = System.Runtime.JitInfo.GetCompiledMethodCount(false) - jitAll0, Gen0 = GC.CollectionCount(0) - gc0,
                };
                min = Math.Min(min, bytes);
                max = Math.Max(max, bytes);
            }
            if (max > 0)
                for (int k = 0; k < measured; ++k)
                    Console.Error.WriteLine($"ALLOCPROBE thread {Environment.CurrentManagedThreadId} tieredSwitch {(AppContext.TryGetSwitch("System.Runtime.TieredCompilation", out bool tc) ? tc.ToString() : "unset")} call {k}: thread {rec[k].Thread} B, all threads {rec[k].Global} B, methods JIT-compiled on this thread {rec[k].JitThread} (all threads {rec[k].JitAll}), gen0 GCs {rec[k].Gen0}");
            return (min, max);
        }

        struct Record { public long Thread, Global, JitThread, JitAll; public int Gen0; }
    }
}
#endif
