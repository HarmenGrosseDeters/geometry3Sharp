// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Threading;
using System.Threading.Tasks;
using g3;

namespace gs
{
    /// <summary>
    /// One piece of work on a thread of its own, beside the thread that started it. Neither may change what the other reads. The work gets a function that says whether it should stop; the caller's own cancel function
    /// is only asked by the caller, in Wait. Whoever starts it calls Stop in the end, whatever happened: afterwards the work reads nothing any more.
    /// </summary>
    internal sealed class SideWork<T> : ISideWork
    {
        readonly CancellationTokenSource stop = new CancellationTokenSource(); readonly Task<T> run;
        const int AskEveryMilliseconds = 20;

        public SideWork(Func<Func<bool>, T> work)
        {
            CancellationToken token = stop.Token;
            run = Task.Factory.StartNew(() => work(() => token.IsCancellationRequested), CancellationToken.None, TaskCreationOptions.LongRunning, TaskScheduler.Default);
        }

        /// <summary> the result once it is there; its exception is thrown here. false: cancel gave true (the work is told to stop) </summary>
        public bool Wait(Func<bool> cancel, out T result)
        {
            result = default(T);
            while (cancel != null && !((IAsyncResult)run).AsyncWaitHandle.WaitOne(AskEveryMilliseconds)) if (cancel()) { stop.Cancel(); return false; }
            result = run.GetAwaiter().GetResult(); return true;
        }

        public bool Ended { get { return run.IsCompleted; } }

        /// <summary> tells the work to stop and waits until it has. Never throws what the work threw </summary>
        public void Stop() { stop.Cancel(); ((IAsyncResult)run).AsyncWaitHandle.WaitOne(); if (run.IsFaulted) { Exception seen = run.Exception; } }
    }
    internal interface ISideWork { void Stop(); bool Ended { get; } }
}
