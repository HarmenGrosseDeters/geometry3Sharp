#if NET8_0_OR_GREATER
using System;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// What a warmed call allocates on this thread: <paramref name="calls"/> warm-up calls, then five windows of at least 1000 identical
    /// calls on their own (<see cref="AllocationProbe"/>). The library allocates the same on every window; the runtime allocates now and
    /// then by itself (2 to 7 KB once in a window, seen with the quick JIT off and after warm-up: #2953), so <see cref="Least"/>, the
    /// bytes of the best window, is 0 for allocation-free code and above 0 for code that allocates at least once per window.
    /// </summary>
    internal static class Allocations
    {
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
