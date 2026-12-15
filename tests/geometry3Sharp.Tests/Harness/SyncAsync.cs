using System;
using System.Threading.Tasks;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Runs an async body to completion on the thread pool and blocks the test's own thread for it. An <c>async Task</c> test method hands its
    /// continuations (and its completion) to xunit's synchronization context, which has as many threads as cores and runs the synchronous tests
    /// of all other classes on them: under the full run the continuation queued behind the long tests, so a test that needs 0.5 s alone was
    /// measured at 270 to 680 s (#2752: the same body with its wait blocking took 0.5 s beside the same load, 26 s as <c>async Task</c>).
    /// A blocked wait on a pool task cannot deadlock here: the body runs on the pool, without a synchronization context.
    /// </summary>
    internal static class SyncAsync
    {
        public static T Run<T>(Func<Task<T>> body) => Task.Run(body).GetAwaiter().GetResult();
        public static void Run(Func<Task> body) => Task.Run(body).GetAwaiter().GetResult();
    }
}
