using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using Xunit;
using g3;

namespace geometry3Sharp.Tests
{
    /// <summary> items sorted by size, the largest first, are handed out one at a time, so the large ones spread over the threads (#4537) </summary>
    [Collection("GParallelCallerFirst")]
    public class GParallelLargestFirstTests
    {
        [Theory]
        [InlineData(24)]
        [InlineData(1500)]
        public void NoItemWaitsBehindALargeOne(int n)
        {
            if (Environment.ProcessorCount < 2)
                return;
            // (the first items are the large ones: whichever thread takes one, no other item may be held back in its block)
            foreach (int slow in new[] { 0, 1, n / 8, n - 1 }) {
                using var others = new CountdownEvent(n - 1);
                bool all = false;
                gParallel.ForRangeLargestFirst(n, (i) => {
                    if (i == slow)
                        all = others.Wait(TimeSpan.FromSeconds(3));
                    else
                        others.Signal();
                });
                Assert.True(all, "items waited behind item " + slow);
            }
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(5000)]
        public void EveryItemRunsOnce(int n)
        {
            var runs = new int[n];
            gParallel.ForRangeLargestFirst(n, (i) => Interlocked.Increment(ref runs[i]));
            Assert.All(runs, (c) => Assert.Equal(1, c));
        }

        [Fact]
        public void ExceptionOfOneItem_IsThrownAsItIs_LikeForRange()
        {
            var x = Assert.Throws<InvalidOperationException>(() => gParallel.ForRangeLargestFirst(200, (i) => {
                if (i == 7)
                    throw new InvalidOperationException("item 7");
            }));
            Assert.Equal("item 7", x.Message);
        }

        [Fact]
        public void SerialTestMode_RunsInTheOrderItAsksFor()
        {
            var order = new List<int>();
            int thread = Environment.CurrentManagedThreadId;
            bool same = true;
            gParallel.SerialOnThisThread = true;
            try {
                gParallel.SerialOrderOnThisThread = -1;
                gParallel.ForRangeLargestFirst(100, (i) => { order.Add(i); same &= Environment.CurrentManagedThreadId == thread; });
            } finally {
                gParallel.SerialOrderOnThisThread = 0;
                gParallel.SerialOnThisThread = false;
            }
            Assert.True(same);
            Assert.Equal(Enumerable.Range(0, 100).Reverse(), order);
        }
    }
}
