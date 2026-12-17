#if NET8_0_OR_GREATER
using System;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// What a warmed call allocates on this thread: <paramref name="calls"/> warm-up calls, then three windows of at least 1000 calls
    /// on their own (<see cref="AllocationProbe"/>; the test project runs without the quick JIT, so no tier-up allocates on the thread).
    /// <see cref="Worst"/> is the bytes of the worst window: code that is allocation-free must show 0 in EVERY window.
    /// <see cref="Least"/> is the bytes of the best window: code that allocates at least once per call shows bytes in every window.
    /// </summary>
    internal static class Allocations
    {
        internal static long Worst(int calls, Action hot) => Windows(calls, hot).Max;

        internal static long Least(int calls, Action hot) => Windows(calls, hot).Min;

        static (long Min, long Max) Windows(int calls, Action hot)
        {
            int window = Math.Max(calls, 1000);
            Action pass = () => { for (int i = 0; i < window; ++i) hot(); };
            for (int i = 0; i < calls; ++i) hot();
            return AllocationProbe.Measure(pass, 0);
        }
    }
}
#endif
