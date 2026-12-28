using System;
using System.Threading;

namespace g3
{
    // Several repairs of the same mesh with other settings, of which the first clean one is wanted (#3697: the edit orders of the last run of a refused offset)
    public partial class MeshRoundingRepair
    {
        // a setting of this thread that a repair on another thread would not see (the check mode, the diagnostics and the switches of the stages): then the repairs run here.
        // Only the ones that tests use together with these repairs: the other settings of a thread (search for OnThisThread) are not seen by a repair on another one, so a test that
        // needs one here adds it to this list
        static bool settings_on_this_thread()
        {
            return CheckOnThisThread || DiagnosticsOnThisThread || NoFarPairsOnThisThread || NoMeasuredDriftOnThisThread || NoJointSampleOnThisThread || NoConflictSearchOnThisThread
                || NoJointSearchOnThisThread || NoCanonicalOrderOnThisThread || NoContactOrderOnThisThread || ContactOrderEvaluationsOnThisThread > 0;
        }

        /// <summary>
        /// Applies the repairs 0 to count - 1 that make returns, side by side (each on a mesh of its own), and returns the clean one with the smallest index, whichever ends
        /// first; null if none is clean. A repair after one that is clean already is not begun, nor is any once cancellation is requested. make is called on any thread
        /// </summary>
        internal static MeshRoundingRepair FirstClean(int count, Func<int, MeshRoundingRepair> make, CancellationToken cancellation, out int index)
        {
            var clean = new MeshRoundingRepair[count];
            int first = count;
            Action<int> run = (k) => {
                if (k > Volatile.Read(ref first) || cancellation.IsCancellationRequested)
                    return;
                MeshRoundingRepair r = make(k);
                r.Apply();
                if (r.IsClean == false)
                    return;
                clean[k] = r;
                for (int c = Volatile.Read(ref first); k < c; c = Volatile.Read(ref first))
                    Interlocked.CompareExchange(ref first, k, c);
            };
            if (settings_on_this_thread())
                for (int k = 0; k < count; ++k)
                    run(k);
            else
                gParallel.ForRange(count, run);
            index = first;
            return first < count ? clean[first] : null;
        }
    }
}
