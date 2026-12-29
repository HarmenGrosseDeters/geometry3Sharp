using System;

namespace g3
{
    // A CancelF read through a latch for one call: true from the first time it was true, so that no later stage or fallback goes on after it, and
    // Seen says whether the call was cancelled. Polled from parallel loops too: the flag only ever goes from false to true
    internal sealed class CancelLatch
    {
        readonly Func<bool> user;
        volatile bool seen;
        internal CancelLatch(Func<bool> user) { this.user = user; }
        internal bool Seen { get { return seen; } }
        internal bool Cancelled()
        {
            if (seen == false && user())
                seen = true;
            return seen;
        }
    }
}
