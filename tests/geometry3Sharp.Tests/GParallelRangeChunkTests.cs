using System;
using System.Threading;
using Xunit;
using g3;

namespace geometry3Sharp.Tests
{
    /// <summary> ForEach over a range of indices takes a few items at once when the range is short (issue 3919) </summary>
    [Collection("GParallelCallerFirst")]
    public class GParallelRangeChunkTests
    {
        [Fact]
        public void EachChunkLimit_ShortRange_IsAPartOfAShare()
        {
            int P = Environment.ProcessorCount;
            Assert.Equal(1, gParallel.EachChunkLimit(Interval1i.Range(1)));
            Assert.Equal(1, gParallel.EachChunkLimit(Interval1i.Range(16 * P)));
            Assert.Equal(4, gParallel.EachChunkLimit(Interval1i.Range(64 * P)));
            Assert.Equal(64, gParallel.EachChunkLimit(Interval1i.Range(1024 * P)));
            Assert.Equal(64, gParallel.EachChunkLimit(new Interval1i(int.MinValue, int.MaxValue)));
            Assert.Equal(64, gParallel.EachChunkLimit(new int[3]));
        }

        [Fact]
        public void ForEach_ShortRangeWithOneSlowItem_TheOthersDoNotWaitForIt()
        {
            if (Environment.ProcessorCount < 2)
                return;
            // whichever item is slow, no other item is held back behind it in its thread's chunk
            const int n = 24;
            for (int slow = 0; slow < n; ++slow) {
                using var others = new CountdownEvent(n - 1);
                bool all = false;
                gParallel.ForEach(Interval1i.Range(n), (i) => {
                    if (i == slow)
                        all = others.Wait(TimeSpan.FromSeconds(3));
                    else
                        others.Signal();
                });
                Assert.True(all, "items waited behind item " + slow);
            }
        }

        [Fact]
        public void ForRangeOneByOne_ItemsSideBySide_AreSharedByTheThreads()
        {
            if (Environment.ProcessorCount < 2)
                return;
            // item 0 waits until item 1 has run: with a chunk of several items one thread has both. (ForRange takes 1000 / (2 threads) here)
            const int n = 1000;
            using var next = new ManualResetEventSlim();
            bool shared = false;
            var runs = new int[n];
            gParallel.ForRangeOneByOne(n, (i) => {
                if (i == 0) shared = next.Wait(TimeSpan.FromSeconds(3));
                if (i == 1) next.Set();
                Interlocked.Increment(ref runs[i]);
            });
            Assert.True(shared, "item 1 waited behind item 0");
            Assert.All(runs, r => Assert.Equal(1, r));
            gParallel.ForRangeOneByOne(0, (i) => throw new InvalidOperationException());
        }

        // the switches of the tests hold here too: without them "parallel equals serial" would compare parallel with parallel
        [Fact]
        public void ForRangeOneByOne_SerialSwitches_OneThreadInTheGivenOrder()
        {
            var order = new System.Collections.Generic.List<int>();
            var threads = new System.Collections.Generic.HashSet<int>();
            Action<int> body = (i) => { lock (order) { order.Add(i); threads.Add(Environment.CurrentManagedThreadId); } System.Threading.Thread.Sleep(1); };
            Action<int[]> check = (expected) => {
                Assert.Equal(expected, order);
                Assert.Equal(new[] { Environment.CurrentManagedThreadId }, threads);
                order.Clear(); threads.Clear();
            };
            int[] forwards = System.Linq.Enumerable.ToArray(System.Linq.Enumerable.Range(0, 40)), backwards = (int[])forwards.Clone();
            Array.Reverse(backwards);
            try {
                gParallel.SerialOnThisThread = true;
                gParallel.ForRangeOneByOne(40, body);
                check(forwards);
                gParallel.SerialOrderOnThisThread = -1;
                gParallel.ForRangeOneByOne(40, body);
                check(backwards);
                gParallel.SerialOnThisThread = false;
                gParallel.SerialOrderOnThisThread = 0;
                gParallel.MaxThreadsOnThisThread = 1;
                gParallel.ForRangeOneByOne(40, body);
                check(forwards);
            } finally {
                gParallel.SerialOnThisThread = false;
                gParallel.SerialOrderOnThisThread = 0;
                gParallel.MaxThreadsOnThisThread = 0;
            }
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ForRangeOneByOne_AnExceptionComesAsItIs(bool serial)
        {
            gParallel.SerialOnThisThread = serial;
            try {
                var e = Assert.Throws<InvalidOperationException>(() => gParallel.ForRangeOneByOne(100, (i) => {
                    if (i == 7) throw new InvalidOperationException("seven");
                }));
                Assert.Equal("seven", e.Message);
            } finally { gParallel.SerialOnThisThread = false; }
        }
    }
}
