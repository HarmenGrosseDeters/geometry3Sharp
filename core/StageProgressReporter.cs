// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable
using System;
using System.Threading;

namespace g3
{
    /// <summary>
    /// Internal stage-based progress throttle and serializer.
    /// Allocate only when a caller supplies a non-null <see cref="IProgress{T}"/> receiver
    /// via <see cref="Create"/> so the no-receiver path incurs zero allocations.
    /// </summary>
    internal sealed class StageProgressReporter
    {
        private const int MaxBuckets = 100;

        private readonly IProgress<OperationProgress> receiver;
        private readonly object gate = new object();

        private string? currentStage;
        private int lastBucket = -1;
        private double lastFraction = -1.0;
        private int indeterminateReports;
        private int indeterminateCalls;
        private int nextIndeterminateCall;
        private int lastIndeterminateCompleted;

        private StageProgressReporter(IProgress<OperationProgress> receiver)
        {
            this.receiver = receiver;
        }

        public static StageProgressReporter? Create(IProgress<OperationProgress>? receiver)
        {
            return receiver != null ? new StageProgressReporter(receiver) : null;
        }

        public void BeginStage(string stage, int totalUnits = 0)
        {
            lock (gate)
            {
                ResetStageLocked(stage);
                if (totalUnits > 0)
                {
                    lastBucket = 0;
                    lastFraction = 0.0;
                    receiver.Report(OperationProgress.FromUnits(0, totalUnits, stage));
                }
                else
                {
                    lastBucket = -1;
                    lastFraction = double.NaN;
                    indeterminateReports = 1;
                    indeterminateCalls = 0;
                    nextIndeterminateCall = 1;
                    lastIndeterminateCompleted = 0;
                    receiver.Report(OperationProgress.Indeterminate(stage));
                }
            }
        }

        public void ReportUnits(string stage, int completed, int total)
        {
            if (total <= 0)
            {
                ReportIndeterminate(stage, completed);
                return;
            }

            int clamped = completed < 0 ? 0 : (completed > total ? total : completed);
            int bucket = (int)((long)clamped * MaxBuckets / total);

            // Lock-free fast path when staying inside the same stage and same percentage bucket.
            if (ReferenceEquals(Volatile.Read(ref currentStage), stage) && bucket <= Volatile.Read(ref lastBucket))
                return;

            lock (gate)
            {
                if (!string.Equals(currentStage, stage, StringComparison.Ordinal))
                    ResetStageLocked(stage);

                if (bucket <= lastBucket)
                    return;

                double frac = (double)clamped / total;
                if (!double.IsNaN(lastFraction) && frac < lastFraction)
                    return;

                lastBucket = bucket;
                lastFraction = frac;
                receiver.Report(OperationProgress.FromUnits(clamped, total, stage));
            }
        }

        public void ReportIndeterminate(string stage, int completedUnits = 0)
        {
            int clamped = completedUnits < 0 ? 0 : completedUnits;
            lock (gate)
            {
                if (!string.Equals(currentStage, stage, StringComparison.Ordinal))
                    ResetStageLocked(stage);

                if (indeterminateReports >= MaxBuckets)
                    return;

                indeterminateCalls++;
                if (indeterminateReports == 0)
                {
                    indeterminateReports = 1;
                    nextIndeterminateCall = 2;
                    lastIndeterminateCompleted = clamped;
                    lastFraction = double.NaN;
                    receiver.Report(OperationProgress.FromUnits(clamped, 0, stage));
                    return;
                }

                if (indeterminateCalls < nextIndeterminateCall)
                    return;

                if (clamped < lastIndeterminateCompleted)
                    clamped = lastIndeterminateCompleted;

                indeterminateReports++;
                lastIndeterminateCompleted = clamped;
                lastFraction = double.NaN;

                // Responsive on early iterations (stride 1 for the first 16 ticks), then grows
                // smoothly so large loops stay well within MaxBuckets reports per stage.
                int stride;
                if (indeterminateReports <= 16)
                    stride = 1;
                else
                {
                    int shift = Math.Min(20, (indeterminateReports - 16) / 4);
                    stride = 1 << shift;
                }
                nextIndeterminateCall = indeterminateCalls + stride;

                receiver.Report(OperationProgress.FromUnits(clamped, 0, stage));
            }
        }

        public void CompleteStage(string stage, int totalUnits = 0)
        {
            if (totalUnits <= 0)
                return;

            lock (gate)
            {
                if (!string.Equals(currentStage, stage, StringComparison.Ordinal))
                    ResetStageLocked(stage);

                if (lastBucket >= MaxBuckets)
                    return;

                lastBucket = MaxBuckets;
                lastFraction = 1.0;
                receiver.Report(OperationProgress.FromUnits(totalUnits, totalUnits, stage));
            }
        }

        public void ReportParallelStep(string stage, ref int completedCounter, int total)
        {
            if (total <= 0)
                return;
            int done = Interlocked.Increment(ref completedCounter);
            if (total <= MaxBuckets || done >= total
                || ((long)done * MaxBuckets / total) > ((long)(done - 1) * MaxBuckets / total))
            {
                ReportUnits(stage, done, total);
            }
        }

        public void ReportParallelAdd(string stage, ref int completedCounter, int delta, int total)
        {
            if (total <= 0 || delta <= 0)
                return;
            int done = Interlocked.Add(ref completedCounter, delta);
            int prev = done - delta;
            if (total <= MaxBuckets || done >= total
                || ((long)done * MaxBuckets / total) > ((long)prev * MaxBuckets / total))
            {
                ReportUnits(stage, done, total);
            }
        }

        private void ResetStageLocked(string stage)
        {
            Volatile.Write(ref currentStage, stage);
            Volatile.Write(ref lastBucket, -1);
            lastFraction = -1.0;
            indeterminateReports = 0;
            indeterminateCalls = 0;
            nextIndeterminateCall = 0;
            lastIndeterminateCompleted = 0;
        }
    }
}
