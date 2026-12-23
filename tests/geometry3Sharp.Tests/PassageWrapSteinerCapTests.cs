using System;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// PassageWrap refuses an estimate that cannot fit the wrap's Steiner cap (4 * MeshAlphaWrap.MaxSteinerPoints estimated triangles) with
    /// BudgetExceeded before wrapping, whatever MaxTriangles is. A tiny pin radius next to the unit cube makes alpha, and so the estimate, huge.
    /// Every run here has a CancelF that fires after a few checks: on code without the cap the wrap would start and run for minutes, this way
    /// it ends as Cancelled within a second and the assert on the status fails fast instead.
    /// </summary>
    public class PassageWrapSteinerCapTests
    {
        static DMesh3 Cube() => new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();

        static PassageWrap Run(DMesh3 mesh, double radius, Action<PassageWrap> setup = null)
        {
            int checks = 0;
            var w = new PassageWrap(mesh) { MaxThreads = 1, CancelF = () => ++checks > 400 };
            w.Pins.Add(new PassagePin(new System.Collections.Generic.List<Vector3d> { new Vector3d(1.002, 0, 0), new Vector3d(3, 0, 0), new Vector3d(3, 0, 1.5) }, radius));
            setup?.Invoke(w);
            w.Compute();
            return w;
        }

        static double Cap => 4.0 * new MeshAlphaWrap((DMesh3)null).MaxSteinerPoints;

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+PassageWrapSteinerCapTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class PassageWrapSteinerCapTests
            {
                [Fact]
                public void TinyPin_DefaultBudget_IsRefusedUpFront()
                {
                    var sw = Stopwatch.StartNew();
                    PassageWrap w = Run(Cube(), 1e-4);
                    sw.Stop();
                    Assert.Equal(PassageWrap.PassageStatus.BudgetExceeded, w.Status);
                    Assert.Null(w.Result);
                    Assert.Empty(w.WrapCounts);
                    Assert.True(w.EstimatedTriangles > Cap, w.EstimatedTriangles.ToString());
                    Assert.Contains("MaxSteinerPoints", w.Error);
                    Assert.True(sw.Elapsed.TotalSeconds < 5, sw.Elapsed.TotalSeconds.ToString());
                }
            }
        }

        [Fact]
        public void TinyPin_BudgetLargerThanTheCap_IsStillRefused()
        {
            PassageWrap w = Run(Cube(), 1e-4, x => x.MaxTriangles = int.MaxValue);
            Assert.Equal(PassageWrap.PassageStatus.BudgetExceeded, w.Status);
            Assert.Empty(w.WrapCounts);
            Assert.Contains("MaxSteinerPoints", w.Error);
        }

        [Fact]
        public void TinyPin_TighterBudget_KeepsItsOwnMessage()
        {
            PassageWrap w = Run(Cube(), 1e-4, x => x.MaxTriangles = 1000);
            Assert.Equal(PassageWrap.PassageStatus.BudgetExceeded, w.Status);
            Assert.Contains("budget 1000", w.Error);
        }

        // a pin that fits is not touched: it wraps, with the one-sided estimate as before, also with a user budget above the cap
        [Fact]
        public void FittingPin_RunsAndKeepsItsEstimate()
        {
            DMesh3 mesh = PassageWrapTests.Part("cross");
            foreach (int budget in new[] { 0, int.MaxValue }) {
                var w = new PassageWrap(mesh) { MaxThreads = 1, MaxTriangles = budget };
                w.Pins.Add(new PassagePin(PassageWrapTests.Axis("cross"), 1.5));
                w.Compute();
                Assert.Equal(PassageWrap.PassageStatus.Success, w.Status);
                Assert.True(w.EstimatedTriangles > 0 && w.EstimatedTriangles < Cap);
            }
        }

        // dimensionless: the refusal and its estimate are the same in every 2^k frame
        [Fact]
        public void Refusal_Invariance_OverSimilarityAll()
        {
            DMesh3 cube = Cube();
            PassageWrap w0 = Run(cube, 1e-4);
            Assert.Equal(PassageWrap.PassageStatus.BudgetExceeded, w0.Status);
            foreach (Similarity s in Similarity.All().Where(f => f.IsExact)) {
                var pts = new System.Collections.Generic.List<Vector3d> { new Vector3d(1.002, 0, 0), new Vector3d(3, 0, 0), new Vector3d(3, 0, 1.5) }.Select(p => s.Apply(p)).ToList();
                int checks = 0;
                var w = new PassageWrap(Invariance.Transformed(cube, s)) { MaxThreads = 1, CancelF = () => ++checks > 400 };
                w.Pins.Add(new PassagePin(pts, s.ApplyLength(1e-4)));
                w.Compute();
                Assert.True(w.Status == PassageWrap.PassageStatus.BudgetExceeded, s.Name + " " + w.Status);
                Assert.Equal(w0.EstimatedTriangles, w.EstimatedTriangles);
            }
        }

        // a closed cube plus a separate open sheet: the one-sided estimate (closed, each area once) is between half the cap and the cap, the
        // estimate with the open sheet counted twice is above it. EstimatedTriangles stays the one-sided one, as before.
        [Fact]
        public void OpenSheet_CountedTwice_PushesAnEstimateAboveTheCap()
        {
            DMesh3 mesh = Cube();
            double side = Math.Sqrt(72.0);   // area 72 = 3 * the cube's 24
            var sheet = new DMesh3();
            sheet.AppendVertex(new Vector3d(-20, 0, 0)); sheet.AppendVertex(new Vector3d(-20 - side, 0, 0));
            sheet.AppendVertex(new Vector3d(-20 - side, side, 0)); sheet.AppendVertex(new Vector3d(-20, side, 0));
            sheet.AppendTriangle(0, 1, 2); sheet.AppendTriangle(0, 2, 3);
            new MeshEditor(mesh).AppendMesh(sheet);
            double alpha = Math.Sqrt(3.0 * 96.0 / (0.75 * Cap));   // one-sided estimate = 0.75 cap, with the sheet twice 1.3125 cap
            int checks = 0;
            var w = new PassageWrap(mesh) { MaxThreads = 1, MaxAlphaLimit = alpha, CancelF = () => ++checks > 400 };
            w.Pins.Add(new PassagePin(new System.Collections.Generic.List<Vector3d> { new Vector3d(1.2, 0, -5), new Vector3d(1.2, 0, 5) }, 0.01));
            w.Compute();
            Assert.Equal(PassageWrap.PassageStatus.BudgetExceeded, w.Status);
            Assert.Empty(w.WrapCounts);
            Assert.InRange(w.EstimatedTriangles, 0.5 * Cap, Cap);
        }

        // one instance, computed three times: refused (a tiny MaxAlphaLimit makes the estimate huge), fits, refused again
        [Fact]
        public void Reuse_RefusalThenFitThenRefusal()
        {
            DMesh3 mesh = PassageWrapTests.Part("cross");
            int checks = 0;
            var w = new PassageWrap(mesh) { MaxThreads = 1, MaxAlphaLimit = 1e-3, CancelF = () => ++checks > 400 };
            w.Pins.Add(new PassagePin(PassageWrapTests.Axis("cross"), 1.5));
            w.Compute();
            Assert.Equal(PassageWrap.PassageStatus.BudgetExceeded, w.Status);
            Assert.Empty(w.WrapCounts);
            double est = w.EstimatedTriangles;
            Assert.True(est > Cap);
            w.MaxAlphaLimit = 0;
            checks = int.MinValue;
            w.Compute();
            Assert.Equal(PassageWrap.PassageStatus.Success, w.Status);
            Assert.NotNull(w.Result);
            w.MaxAlphaLimit = 1e-3;
            checks = 0;
            w.Compute();
            Assert.Equal(PassageWrap.PassageStatus.BudgetExceeded, w.Status);
            Assert.Null(w.Result);
            Assert.Empty(w.WrapCounts);
            Assert.Equal(est, w.EstimatedTriangles);
        }
    }
}
