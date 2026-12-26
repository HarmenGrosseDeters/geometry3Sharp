using System;
using System.Threading;

namespace g3
{
    /// <summary>
    /// interface that provides a cancel function
    /// </summary>
    public interface ICancelSource
    {
        bool Cancelled();
    }


    /// <summary>
    /// Just wraps a func&lt;bool&gt; as an ICancelSource
    /// </summary>
    public class CancelFunction : ICancelSource
    {
        public Func<bool> CancelF;
        public CancelFunction(Func<bool> cancelF) {
            CancelF = cancelF;
        }
        public bool Cancelled() { return CancelF(); }
    }


    /// <summary>
    /// Wraps a <see cref="CancellationToken"/> as an <see cref="ICancelSource"/>.
    /// </summary>
    public sealed class CancelTokenSource : ICancelSource
    {
        /// <summary>
        /// Underlying cancellation token.
        /// </summary>
        public CancellationToken Token { get; }

        /// <summary>
        /// Initializes a new <see cref="CancelTokenSource"/> wrapping <paramref name="token"/>.
        /// </summary>
        public CancelTokenSource(CancellationToken token)
        {
            Token = token;
        }

        /// <summary>
        /// Returns true if cancellation has been requested on <see cref="Token"/>.
        /// </summary>
        public bool Cancelled()
        {
            return Token.IsCancellationRequested;
        }
    }


    /// <summary>
    /// This class is intended to be passed to long-running computes to 
    ///  1) provide progress info back to caller via <see cref="Progress"/>
    ///  2) allow caller to cancel the computation
    /// </summary>
    public class ProgressCancel
    {
        public ICancelSource Source;

        /// <summary>
        /// Optional progress receiver notified by <see cref="Report(OperationProgress)"/>,
        /// <see cref="Report(double, string)"/>, and <see cref="ReportUnits"/>.
        /// </summary>
        public IProgress<OperationProgress> Progress { get; set; }

        bool WasCancelled = false;  // will be set to true if Source.Cancelled() ever returns true

        public ProgressCancel(ICancelSource source)
        {
            Source = source;
        }
        public ProgressCancel(Func<bool> cancelF)
        {
            Source = new CancelFunction(cancelF);
        }

        /// <summary>
        /// Initializes a <see cref="ProgressCancel"/> with an optional cancel source and progress receiver.
        /// </summary>
        public ProgressCancel(ICancelSource source, IProgress<OperationProgress> progress)
        {
            Source = source;
            Progress = progress;
        }

        /// <summary>
        /// Initializes a <see cref="ProgressCancel"/> with an optional cancel delegate and progress receiver.
        /// </summary>
        public ProgressCancel(Func<bool> cancelF, IProgress<OperationProgress> progress)
        {
            Source = (cancelF != null) ? new CancelFunction(cancelF) : null;
            Progress = progress;
        }

        /// <summary>
        /// Creates a <see cref="ProgressCancel"/> backed by a <see cref="CancellationToken"/> and optional progress receiver.
        /// </summary>
        public static ProgressCancel FromToken(CancellationToken token, IProgress<OperationProgress> progress = null)
        {
            return new ProgressCancel(new CancelTokenSource(token), progress);
        }

        /// <summary>
        /// Check if client would like to cancel
        /// </summary>
        public bool Cancelled()
        {
            if (Volatile.Read(ref WasCancelled))
                return true;
            ICancelSource source = Source;
            if (source != null && source.Cancelled())
            {
                Volatile.Write(ref WasCancelled, true);
                return true;
            }
            return Volatile.Read(ref WasCancelled);
        }

        /// <summary>
        /// Reports a progress snapshot to <see cref="Progress"/>, or no-ops when <see cref="Progress"/> is null.
        /// </summary>
        public void Report(OperationProgress progress)
        {
            IProgress<OperationProgress> receiver = Progress;
            if (receiver != null)
                receiver.Report(progress);
        }

        /// <summary>
        /// Reports a normalized completion fraction and optional stage to <see cref="Progress"/>,
        /// or no-ops without constructing a snapshot when <see cref="Progress"/> is null.
        /// </summary>
        public void Report(double fraction, string stage = null)
        {
            IProgress<OperationProgress> receiver = Progress;
            if (receiver != null)
                receiver.Report(new OperationProgress(fraction, stage));
        }

        /// <summary>
        /// Reports unit-based progress and optional stage to <see cref="Progress"/>,
        /// or no-ops without constructing a snapshot when <see cref="Progress"/> is null.
        /// </summary>
        public void ReportUnits(int completed, int total, string stage = null)
        {
            IProgress<OperationProgress> receiver = Progress;
            if (receiver != null)
                receiver.Report(OperationProgress.FromUnits(completed, total, stage));
        }
    }
}
