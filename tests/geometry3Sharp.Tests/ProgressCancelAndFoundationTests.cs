using System;
using System.Collections.Generic;
using System.Diagnostics.CodeAnalysis;
using System.Globalization;
using System.Threading;
using System.Threading.Tasks;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class ProgressCancelAndFoundationTests
    {
        sealed class RecordingProgress : IProgress<OperationProgress>
        {
            public readonly List<OperationProgress> Items = new List<OperationProgress>();
            readonly object gate = new object();

            public void Report(OperationProgress value)
            {
                lock (gate)
                {
                    Items.Add(value);
                }
            }
        }

        sealed class FlakyCancelSource : ICancelSource
        {
            readonly Func<bool> fn;
            public int Calls;

            public FlakyCancelSource(Func<bool> fn)
            {
                this.fn = fn;
            }

            public bool Cancelled()
            {
                Interlocked.Increment(ref Calls);
                return fn();
            }
        }

        [Experimental("G3TEST001", UrlFormat = "https://example.com/{0}")]
        static class ExperimentalProbe
        {
            public static int Value() => 42;
        }

        [Fact]
        public void OperationProgress_ClampsFiniteAndNormalizesNonFinite()
        {
            var low = new OperationProgress(-0.5, "neg");
            Assert.Equal(0.0, low.Fraction);
            Assert.False(low.IsIndeterminate);
            Assert.Equal("neg", low.Stage);

            var negZero = new OperationProgress(-0.0);
            Assert.Equal(0.0, negZero.Fraction);
            Assert.Equal(0, BitConverter.DoubleToInt64Bits(negZero.Fraction));

            var high = new OperationProgress(1.75, "over");
            Assert.Equal(1.0, high.Fraction);
            Assert.False(high.IsIndeterminate);

            var mid = new OperationProgress(0.375, "mid", 3, 8);
            Assert.Equal(0.375, mid.Fraction);
            Assert.Equal(3, mid.CompletedUnits);
            Assert.Equal(8, mid.TotalUnits);
            Assert.False(mid.IsIndeterminate);

            foreach (double nonFinite in new[] { double.NaN, double.PositiveInfinity, double.NegativeInfinity })
            {
                var p = new OperationProgress(nonFinite, "nf");
                Assert.True(p.IsIndeterminate);
                Assert.True(double.IsNaN(p.Fraction));
            }

            var ind = OperationProgress.Indeterminate("waiting");
            Assert.True(ind.IsIndeterminate);
            Assert.True(double.IsNaN(ind.Fraction));
            Assert.Equal("waiting", ind.Stage);
        }

        [Fact]
        public void OperationProgress_FromUnits_HandlesEdgeCases()
        {
            var zeroTotal = OperationProgress.FromUnits(0, 0, "empty");
            Assert.True(zeroTotal.IsIndeterminate);
            Assert.Equal("empty", zeroTotal.Stage);
            Assert.Equal(0, zeroTotal.CompletedUnits);
            Assert.Equal(0, zeroTotal.TotalUnits);

            var negativeTotal = OperationProgress.FromUnits(3, -5, "bad");
            Assert.True(negativeTotal.IsIndeterminate);
            Assert.Equal(3, negativeTotal.CompletedUnits);
            Assert.Equal(-5, negativeTotal.TotalUnits);

            var negativeCompleted = OperationProgress.FromUnits(-2, 10, "under");
            Assert.False(negativeCompleted.IsIndeterminate);
            Assert.Equal(0.0, negativeCompleted.Fraction);
            Assert.Equal(-2, negativeCompleted.CompletedUnits);
            Assert.Equal(10, negativeCompleted.TotalUnits);

            var overCompleted = OperationProgress.FromUnits(15, 10, "over");
            Assert.False(overCompleted.IsIndeterminate);
            Assert.Equal(1.0, overCompleted.Fraction);
            Assert.Equal(15, overCompleted.CompletedUnits);
            Assert.Equal(10, overCompleted.TotalUnits);

            var normal = OperationProgress.FromUnits(1, 4, "step");
            Assert.Equal(0.25, normal.Fraction);
            Assert.Equal(1, normal.CompletedUnits);
            Assert.Equal(4, normal.TotalUnits);
            Assert.Equal("step", normal.Stage);
        }

        [Fact]
        public void OperationProgress_EqualityAndHashCode_AreConsistent()
        {
            var a = new OperationProgress(0.5, "mesh", 5, 10);
            var b = OperationProgress.FromUnits(5, 10, "mesh");
            var c = new OperationProgress(0.5, "other", 5, 10);
            var d = new OperationProgress(0.5, "mesh", 6, 10);
            var ind1 = OperationProgress.Indeterminate("wait");
            var ind2 = new OperationProgress(double.PositiveInfinity, "wait");

            Assert.True(a.Equals(b));
            Assert.True(a.Equals((object)b));
            Assert.True(a == b);
            Assert.False(a != b);
            Assert.Equal(a.GetHashCode(), b.GetHashCode());

            Assert.False(a.Equals(c));
            Assert.True(a != c);
            Assert.False(a.Equals(d));
            Assert.False(a.Equals(null));
            Assert.False(a.Equals("not progress"));

            Assert.True(ind1.Equals(ind2));
            Assert.True(ind1 == ind2);
            Assert.Equal(ind1.GetHashCode(), ind2.GetHashCode());
        }

        [Fact]
        public void OperationProgress_ToString_IsCultureInvariant()
        {
            CultureInfo previous = Thread.CurrentThread.CurrentCulture;
            try
            {
                Thread.CurrentThread.CurrentCulture = CultureInfo.GetCultureInfo("de-DE");

                var withUnits = OperationProgress.FromUnits(1, 4, "Remesh");
                Assert.Equal("Remesh: 25.0% (1/4)", withUnits.ToString());

                var fractionOnly = new OperationProgress(0.125);
                Assert.Equal("12.5%", fractionOnly.ToString());

                var indStage = OperationProgress.Indeterminate("Init");
                Assert.Equal("Init: indeterminate", indStage.ToString());

                var indNoStage = OperationProgress.Indeterminate();
                Assert.Equal("indeterminate", indNoStage.ToString());
            }
            finally
            {
                Thread.CurrentThread.CurrentCulture = previous;
            }
        }

        [Fact]
        public void CancelTokenSource_And_FromToken_TrackCancellation()
        {
            using (var cts = new CancellationTokenSource())
            {
                var tokenSource = new CancelTokenSource(cts.Token);
                Assert.Equal(cts.Token, tokenSource.Token);
                Assert.False(tokenSource.Cancelled());

                var recorder = new RecordingProgress();
                ProgressCancel pc = ProgressCancel.FromToken(cts.Token, recorder);
                Assert.False(pc.Cancelled());
                pc.Report(0.25, "start");
                pc.ReportUnits(2, 4, "middle");

                cts.Cancel();
                Assert.True(tokenSource.Cancelled());
                Assert.True(pc.Cancelled());
                Assert.True(pc.Cancelled());

                Assert.Equal(2, recorder.Items.Count);
                Assert.Equal(new OperationProgress(0.25, "start"), recorder.Items[0]);
                Assert.Equal(OperationProgress.FromUnits(2, 4, "middle"), recorder.Items[1]);
            }
        }

        [Fact]
        public void ProgressCancel_LegacyBehaviour_IsPreservedAndSticky()
        {
            bool cancel = false;
            var source = new FlakyCancelSource(() => cancel);
            var pc = new ProgressCancel(source);

            Assert.Same(source, pc.Source);
            Assert.Null(pc.Progress);
            Assert.False(pc.Cancelled());
            Assert.Equal(1, source.Calls);

            // null Progress must be a safe no-op
            pc.Report(new OperationProgress(0.5, "noop"));
            pc.Report(0.5, "noop");
            pc.ReportUnits(1, 2, "noop");

            cancel = true;
            Assert.True(pc.Cancelled());
            Assert.Equal(2, source.Calls);

            // Even if underlying source flips back to false, ProgressCancel stays cancelled without re-querying.
            cancel = false;
            Assert.True(pc.Cancelled());
            Assert.Equal(2, source.Calls);

            int fnCalls = 0;
            bool fnFlag = false;
            var fnCancel = new ProgressCancel(() => { fnCalls++; return fnFlag; });
            Assert.False(fnCancel.Cancelled());
            fnFlag = true;
            Assert.True(fnCancel.Cancelled());
            fnFlag = false;
            Assert.True(fnCancel.Cancelled());
            Assert.Equal(2, fnCalls);
        }

        [Fact]
        public void ProgressCancel_ConstructorsWithProgress_AndNullSource_WorkCleanly()
        {
            var recorder = new RecordingProgress();
            var nullSourcePc = new ProgressCancel((ICancelSource)null, recorder);
            Assert.False(nullSourcePc.Cancelled());
            nullSourcePc.Report(0.5, "phase");
            Assert.Single(recorder.Items);
            Assert.Equal(new OperationProgress(0.5, "phase"), recorder.Items[0]);

            var nullFuncPc = new ProgressCancel((Func<bool>)null, recorder);
            Assert.False(nullFuncPc.Cancelled());

            bool flag = false;
            var funcPc = new ProgressCancel(() => flag, recorder);
            Assert.False(funcPc.Cancelled());
            flag = true;
            Assert.True(funcPc.Cancelled());
        }

        [Fact]
        public async Task ProgressCancel_ConcurrentCancelledAndReport_AreThreadSafeAndSticky()
        {
            var recorder = new RecordingProgress();
            using (var cts = new CancellationTokenSource())
            {
                ProgressCancel pc = ProgressCancel.FromToken(cts.Token, recorder);
                const int workers = 4;
                const int iterations = 200;
                var startGate = new ManualResetEventSlim(false);
                int postCancelFalseObserved = 0;
                int cancelledAtEnd = 0;

                Task[] tasks = new Task[workers];
                for (int w = 0; w < workers; w++)
                {
                    int workerId = w;
                    tasks[w] = Task.Run(() =>
                    {
                        startGate.Wait();
                        bool seenCancel = false;
                        for (int i = 0; i < iterations; i++)
                        {
                            if (workerId == 0 && i == 50)
                                cts.Cancel();

                            pc.ReportUnits(i, iterations, "work");
                            bool nowCancelled = pc.Cancelled();
                            if (seenCancel && !nowCancelled)
                                Interlocked.Increment(ref postCancelFalseObserved);
                            if (nowCancelled)
                                seenCancel = true;
                        }
                        if (seenCancel)
                            Interlocked.Increment(ref cancelledAtEnd);
                    });
                }

                startGate.Set();
                await Task.WhenAll(tasks);

                Assert.Equal(0, postCancelFalseObserved);
                Assert.True(pc.Cancelled());
                Assert.Equal(workers, cancelledAtEnd);
                Assert.Equal(workers * iterations, recorder.Items.Count);
            }
        }

        [Fact]
        public void ExperimentalAttribute_IsUsableAndInspectableAcrossTargets()
        {
#pragma warning disable G3TEST001
            Assert.Equal(42, ExperimentalProbe.Value());
            object[] attrs = typeof(ExperimentalProbe).GetCustomAttributes(typeof(ExperimentalAttribute), false);
#pragma warning restore G3TEST001

            ExperimentalAttribute attr = Assert.IsType<ExperimentalAttribute>(Assert.Single(attrs));
            Assert.Equal("G3TEST001", attr.DiagnosticId);
            Assert.Equal("https://example.com/{0}", attr.UrlFormat);
        }
    }
}
