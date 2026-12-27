using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The other edit orders of the last run of a refused offset run side by side (#3697, MeshRoundingRepair.FirstClean, ExactMeshBoolean.RoundingLastOrders): the result is the one of
    /// running them one after the other, whichever ends first
    /// </summary>
    public class MeshRoundingRepairSideBySideTests
    {
        static DMesh3 Cube(double h, double x0 = 0)
        {
            var m = new DMesh3();
            for (int i = 0; i < 8; ++i) m.AppendVertex(new Vector3d(x0 + ((i & 1) == 0 ? -h : h), (i & 2) == 0 ? -h : h, (i & 4) == 0 ? -h : h));
            int[][] f = { new[]{0,2,1}, new[]{1,2,3}, new[]{4,5,6}, new[]{5,7,6}, new[]{0,1,4}, new[]{1,5,4}, new[]{2,6,3}, new[]{3,6,7}, new[]{0,4,2}, new[]{2,4,6}, new[]{1,3,5}, new[]{3,7,5} };
            foreach (var t in f) m.AppendTriangle(t[0], t[1], t[2]);
            return m;
        }

        // a cube with one vertex on its neighbour (one repair cleans it), and with MaxPasses 0 one that stays as it is
        static MeshRoundingRepair Repair(int index, bool clean)
        {
            DMesh3 m = Cube(1);
            m.SetVertex(1, m.GetVertex(0) + new Vector3d(1e-14, 0, 0));
            return new MeshRoundingRepair(m) { OrderVariant = index % 4, MaxPasses = clean ? 100 : 0 };
        }

        static T Exec<T>(bool serial, Func<T> f)
        {
            bool before = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = serial;
            try { return f(); }
            finally { gParallel.SerialOnThisThread = before; }
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void FirstClean_IsTheCleanOneWithTheSmallestIndex(bool serial)
        {
            for (int mask = 0; mask < 32; ++mask) {
                var made = new MeshRoundingRepair[5];
                int index = -1;
                MeshRoundingRepair r = Exec(serial, () => MeshRoundingRepair.FirstClean(5, k => made[k] = Repair(k, (mask >> k & 1) != 0), CancellationToken.None, out index));
                int first = Enumerable.Range(0, 5).FirstOrDefault(k => (mask >> k & 1) != 0);
                if (mask == 0) {
                    Assert.Null(r);
                    Assert.Equal(5, index);
                    Assert.All(made, Assert.NotNull);
                    continue;
                }
                Assert.Equal(first, index);
                Assert.Same(made[first], r);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, checkSelfIntersections: true));
                if (serial)
                    Assert.All(made.Skip(first + 1), Assert.Null);
            }
        }

        // a later one that is clean long before an earlier one: the earlier one is taken all the same
        [Fact]
        public void FirstClean_WaitsForAnEarlierOne()
        {
            using (var later = new ManualResetEventSlim()) {
                bool together = false;
                int index;
                MeshRoundingRepair r = MeshRoundingRepair.FirstClean(2, k => {
                    if (k == 0)
                        together = later.Wait(200);     // (one core: 1 begins after 0 or never, and 0 is taken too)
                    else
                        later.Set();
                    if (k == 0 && together)
                        Thread.Sleep(20);
                    return Repair(k, true);
                }, CancellationToken.None, out index);
                Assert.Equal(0, index);
                Assert.Equal(0, r.OrderVariant);
            }
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void FirstClean_Cancelled_BeginsNoOther(bool serial)
        {
            using (var stop = new CancellationTokenSource()) {
                int made = 0, index = -1;
                stop.Cancel();
                Assert.Null(Exec(serial, () => MeshRoundingRepair.FirstClean(4, k => { Interlocked.Increment(ref made); return Repair(k, true); }, stop.Token, out index)));
                Assert.Equal(0, made);
                Assert.Equal(4, index);
            }
            using (var stop = new CancellationTokenSource()) {
                int made = 0, index = -1;
                Exec(true, () => MeshRoundingRepair.FirstClean(4, k => { made++; stop.Cancel(); return Repair(k, false); }, stop.Token, out index));
                Assert.Equal(1, made);
            }
        }

        // the diagnostics of this thread are not seen on another: the repairs run here, one after the other
        [Fact]
        public void FirstClean_WithASettingOfThisThread_StaysOnIt()
        {
            var threads = new HashSet<int>();
            int index;
            MeshRoundingRepair.NoJointSampleOnThisThread = true;
            try {
                MeshRoundingRepair.FirstClean(4, k => { lock (threads) threads.Add(Environment.CurrentManagedThreadId); Thread.Sleep(100); return Repair(k, false); }, CancellationToken.None, out index);
            } finally {
                MeshRoundingRepair.NoJointSampleOnThisThread = false;
            }
            Assert.Equal(new[] { Environment.CurrentManagedThreadId }, threads);
        }

        // two cubes, the second turned a little: the union rounds into 5 flat triangles, which the first repair, without a pass, leaves
        static ExactMeshBoolean Union(int orders, Similarity by = null, int orderPasses = -1)
        {
            by = by ?? Similarity.Identity;
            DMesh3 a = Cube(1.0), b = Cube(0.9);
            var turn = Quaterniond.AxisAngleR(new Vector3d(0.3, 0.5, 0.8).Normalized, 2e-7);
            foreach (int v in b.VertexIndices().ToList())
                b.SetVertex(v, by.Apply(turn * b.GetVertex(v) + new Vector3d(0.1 + 1e-9, 0.0, 0.1)));
            foreach (int v in a.VertexIndices().ToList())
                a.SetVertex(v, by.Apply(a.GetVertex(v)));
            return new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) {
                SafeRounding = true, StrictRounding = true, RoundingLastOrders = orders, FirstRepairMaxPassesForTests = 0, RetryMaxPassesForTests = orderPasses
            };
        }

        [Fact]
        public void LastOrders_ParallelIsSerial_AndRepeats()
        {
            ExactMeshBoolean serial = Union(3);
            Assert.True(Exec(true, serial.Compute), serial.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(serial.Result, checkSelfIntersections: true));
            Assert.Equal(1, serial.Counts["rounding_retries"]);
            Assert.Equal(1, serial.Rounding.OrderVariant);
            Assert.False(serial.Result.HasVertexNormals);      // (#4360: a boolean result claims none)
            ExactMeshBoolean again = Union(3);
            for (int i = 0; i < 5; ++i) {
                Assert.True(again.Compute(), again.Error);
                Assert.Equal("", Invariance.Difference(serial.Result, again.Result));
                Assert.Equal(serial.Rounding.OrderVariant, again.Rounding.OrderVariant);
                Assert.Equal(serial.Rounding.InitialDegenerate, again.Rounding.InitialDegenerate);
                Assert.Equal(serial.Counts["rounding_retries"], again.Counts["rounding_retries"]);
            }
        }

        // every order has its own number: where the ones before it leave defects, order 2 or 3 is the result
        [Theory]
        [InlineData(1 << 1, 2, false)]
        [InlineData(1 << 1, 2, true)]
        [InlineData(1 << 1 | 1 << 2, 3, false)]
        [InlineData(1 << 1 | 1 << 2, 3, true)]
        [InlineData(1 << 2, 1, false)]
        public void LastOrders_ALaterOne_WhereTheOnesBeforeFail(int withoutPass, int wins, bool serial)
        {
            ExactMeshBoolean on = Union(3);
            on.LastOrdersWithoutPassForTests = withoutPass;
            Assert.True(Exec(serial, on.Compute), on.Error);
            Assert.Equal(wins, on.Rounding.OrderVariant);
            Assert.Equal(wins, on.Counts["rounding_retries"]);
            Assert.Equal(Enumerable.Range(1, wins), on.RetryOrdersForTests);
            Assert.Same(on.Rounding.Mesh, on.Result);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Result, checkSelfIntersections: true));
        }

        // none clean: the refusal and the repair of the first run stay
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void LastOrders_NoneClean_KeepsTheFirstRun(bool serial)
        {
            ExactMeshBoolean off = Union(0), on = Union(3, null, 0);
            Assert.False(Exec(serial, off.Compute));
            Assert.False(Exec(serial, on.Compute));
            Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, on.Status);
            Assert.Equal(off.Error, on.Error);
            Assert.Equal(new[] { 1, 2, 3 }, on.RetryOrdersForTests);
            Assert.Equal(0, on.Rounding.OrderVariant);
            Assert.False(on.Counts.ContainsKey("rounding_retries"));
        }

        [Fact]
        public void LastOrders_AreInvariant()
        {
            ExactMeshBoolean one = Union(3);
            Assert.True(one.Compute(), one.Error);
            foreach (Similarity by in Similarity.All()) {
                ExactMeshBoolean other = Union(3, by);
                if (by.Resolution(1) > 1e-7) {
                    // (the coordinates do not resolve the turn of the second cube: the same answer as one after the other)
                    ExactMeshBoolean serial = Union(3, by);
                    Assert.Equal(Exec(true, serial.Compute), other.Compute());
                    Assert.Equal(serial.Status, other.Status);
                    Assert.Equal(serial.Error, other.Error);
                    continue;
                }
                Assert.True(other.Compute(), by + ": " + other.Error);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(other.Result, checkSelfIntersections: true));
                if (by.IsExact == false)
                    continue;
                foreach (int v in other.Result.VertexIndices().ToList())
                    other.Result.SetVertex(v, by.Inverse(other.Result.GetVertex(v)));
                Assert.Equal("", Invariance.Difference(one.Result, other.Result));
            }
        }
    }
}
