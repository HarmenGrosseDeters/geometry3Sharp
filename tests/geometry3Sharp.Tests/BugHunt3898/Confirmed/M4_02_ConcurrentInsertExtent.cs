using System;
using System.Diagnostics;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M4_02_ConcurrentInsertExtent
    {
        // InsertSegment: "This function is thread-safe, uses a SpinLock internally". So after two concurrent inserts a query must find
        // the long segment (0,0)-(20,0) at its end point, as after serial inserts. A race can only be shown by repetition: many
        // rounds of two inserts at the same moment, up to 0.4 s; one lost segment is a failure (a pass proves nothing).
        [Fact]
        public void LongAndShortSegmentInsertedAtTheSameTime_LongOneIsFound()
        {
            var longSeg = new Segment2d(new Vector2d(0, 0), new Vector2d(20, 0));
            var shortSeg = new Segment2d(new Vector2d(50, 0), new Vector2d(52, 0));
            var q = new Vector2d(20, 0);
            SegmentHashGrid2d<int> grid = null;
            int round = 0, done = 0, stop = 0;
            var other = new Thread(() => {
                for (int r = 1; ; ++r) {
                    while (Volatile.Read(ref round) != r)
                        if (Volatile.Read(ref stop) != 0) return;
                    grid.InsertSegment(2, shortSeg.Center, shortSeg.Extent);
                    Volatile.Write(ref done, r);
                }
            }) { IsBackground = true };
            other.Start();

            int lost = 0;
            var clock = Stopwatch.StartNew();
            for (int r = 1; lost == 0 && clock.ElapsedMilliseconds < 400; ++r) {
                grid = new SegmentHashGrid2d<int>(1.0, -1);
                Volatile.Write(ref round, r);
                Thread.SpinWait(r % 24);
                grid.InsertSegment(1, longSeg.Center, longSeg.Extent);
                while (Volatile.Read(ref done) != r) { }
                if (grid.FindNearestInRadius(q, 0.5, i => Math.Sqrt((i == 1 ? longSeg : shortSeg).DistanceSquared(q))).Key != 1)
                    lost = r;
            }
            Volatile.Write(ref stop, 1);
            other.Join();
            Assert.True(lost == 0, $"the long segment was not found in round {lost}");
        }
    }
}
