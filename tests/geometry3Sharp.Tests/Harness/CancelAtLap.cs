using System;
using System.Collections.Generic;
using System.Threading;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Cancels an operation at the end of one of its phases, on its own thread: the comparer of its dictionary PhaseMilliseconds (or PhaseNamesForTests),
    /// which is asked when the phase is written. So the cancellation is at the same place in every run. A second thread that waits for a sign of the
    /// phase, or a timer, misses it on a loaded machine (#3563).
    /// </summary>
    sealed class CancelAtLap : IEqualityComparer<string>
    {
        readonly string name;
        readonly CancellationTokenSource cts;
        readonly Action before;
        /// <summary>how often the phase was written or asked for</summary>
        public int Hits;

        /// <param name="before">called at the first hit, before the cancellation: what the operation has published by then</param>
        public CancelAtLap(string name, CancellationTokenSource cts, Action before = null) { this.name = name; this.cts = cts; this.before = before; }

        public bool Equals(string x, string y) => x == y;

        public int GetHashCode(string s)
        {
            if (s == name) {
                if (++Hits == 1)
                    before?.Invoke();
                cts.Cancel();
            }
            return s.GetHashCode();
        }
    }
}
