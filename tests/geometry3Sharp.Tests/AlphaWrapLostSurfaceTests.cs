using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshAlphaWrap.LostSurfaceShare and LostSurface (#4466): the share of the visible surface that the wrap closed over is that of the walls of a closed slot, 0 where everything is there, hidden surface and the
    /// offset count for nothing, the wrap itself is the same as without the measure, and the value does not depend on threads, frame or triangle directions.
    /// </summary>
    public class AlphaWrapLostSurfaceTests
    {
        const double RelAlpha = 40, RelOffset = 400;

        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            var at = new[] { new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1) };
            return new TrivialBox3Generator() { Box = new Box3d(0.5 * (at[0] + at[1]), 0.5 * (at[1] - at[0])) }.Generate().MakeDMesh();
        }
        static DMesh3 Reversed(DMesh3 m) { var r = new DMesh3(m); r.ReverseOrientation(); return r; }
        static DMesh3 Together(params DMesh3[] parts)
        {
            var all = new DMesh3();
            foreach (DMesh3 p in parts) MeshEditor.Append(all, p);
            return all;
        }

        // a block of 40 x 20 x 20 with a slot from the top, width x 20 long and depth deep: the U profile, extruded
        static DMesh3 Slotted(double width, double depth = 10)
        {
            double a = 20 - width / 2, b = 20 + width / 2, f = 20 - depth;
            var p = new[] { new Vector2d(0, 0), new Vector2d(a, 0), new Vector2d(b, 0), new Vector2d(40, 0), new Vector2d(40, f), new Vector2d(40, 20),
                new Vector2d(b, 20), new Vector2d(b, f), new Vector2d(a, f), new Vector2d(a, 20), new Vector2d(0, 20), new Vector2d(0, f) };
            int[][] quads = { new[] { 0, 1, 8, 11 }, new[] { 1, 2, 7, 8 }, new[] { 2, 3, 4, 7 }, new[] { 11, 8, 9, 10 }, new[] { 7, 4, 5, 6 } };
            int n = p.Length;
            var m = new DMesh3();
            foreach (double z in new[] { 0.0, 20.0 })
                foreach (Vector2d q in p) m.AppendVertex(new Vector3d(q.x, q.y, z));
            foreach (int[] q in quads) {
                m.AppendTriangle(q[0], q[2], q[1]); m.AppendTriangle(q[0], q[3], q[2]);
                m.AppendTriangle(n + q[0], n + q[1], n + q[2]); m.AppendTriangle(n + q[0], n + q[2], n + q[3]);
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(i, j, n + j); m.AppendTriangle(i, n + j, n + i);
            }
            return m;
        }

        // by hand: the walls and the floor of the slot, without the strip of reach below the top and beside the two ends, over the whole surface
        static double SlotShare(double width, double reach, double depth = 10)
        {
            double lost = (2 * (depth - reach) + width) * (20 - 2 * reach);
            double all = 2 * (40 * 20 - width * depth) + 2 * 20 * 20 + 2 * 40 * 20 + 2 * depth * 20;
            return lost / all;
        }

        static MeshAlphaWrap Wrap(DMesh3 input, Action<MeshAlphaWrap> set = null)
        {
            var w = new MeshAlphaWrap(input) { RelativeAlpha = RelAlpha, RelativeOffset = RelOffset };
            set?.Invoke(w);
            Assert.True(w.Compute(), w.Error);
            return w;
        }

        static double Reach(MeshAlphaWrap w) { return w.UsedOffset + 0.005 * w.Mesh.GetBounds().DiagonalLength; }

        [Fact]
        public void SlotThatTheWrapCloses_IsItsShareOfTheSurface()
        {
            DMesh3 input = Slotted(0.5);
            Assert.True(input.IsClosed());
            MeshAlphaWrap w = Wrap(input);
            double expected = SlotShare(0.5, Reach(w));
            Assert.InRange(expected, 0.05, 0.1);
            Assert.InRange(w.LostSurfaceShare, 0.93 * expected, 1.07 * expected);
            Assert.True(w.LostSurface);
        }

        [Fact]
        public void SlotThatTheWrapEnters_LosesNothing()
        {
            MeshAlphaWrap w = Wrap(Slotted(8), x => { x.RelativeAlpha = 200; });
            Assert.Equal(0, w.LostSurfaceShare);
            Assert.False(w.LostSurface);
        }

        [Fact]
        public void HiddenSurface_CountsForNothing()
        {
            DMesh3 outer = Box(0, 0, 0, 20, 20, 20);
            // a closed hollow, a body in the hollow, and a cube without either
            foreach (DMesh3 input in new[] { outer, Together(outer, Reversed(Box(3, 3, 3, 17, 17, 17))), Together(outer, Reversed(Box(3, 3, 3, 17, 17, 17)), Box(6, 6, 6, 14, 14, 14)) }) {
                MeshAlphaWrap w = Wrap(input);
                Assert.Equal(0, w.LostSurfaceShare);
                Assert.False(w.LostSurface);
            }
        }

        [Fact]
        public void HiddenSurface_DoesNotDiluteTheShareOfWhatOneSees()
        {
            // most of the area is hidden: walls inside each half of the block. The samples that are asked stand for the others. Then two plates so close below the bottom that they are within reach of the wrap
            DMesh3 block = Slotted(0.5);
            MeshAlphaWrap plates = Wrap(Together(block, Box(1, 0.05, 1, 39, 0.1, 19), Box(1, 0.15, 1, 39, 0.2, 19)));
            Assert.InRange(plates.LostSurfaceShare, 0.85 * SlotShare(0.5, Reach(plates)), 1.15 * SlotShare(0.5, Reach(plates)));
            DMesh3 input = Together(new[] { block }.Concat(Enumerable.Range(0, 7).SelectMany(i => new[] { Box(2 + 2 * i, 2, 2, 3 + 2 * i, 18, 18), Box(24 + 2 * i, 2, 2, 25 + 2 * i, 18, 18) })).ToArray());
            Assert.True(MeshMeasurements.AreaT(input, input.TriangleIndices()) > 2.5 * MeshMeasurements.AreaT(block, block.TriangleIndices()));
            MeshAlphaWrap w = Wrap(input);
            double expected = SlotShare(0.5, Reach(w));
            Assert.InRange(w.LostSurfaceShare, 0.85 * expected, 1.15 * expected);
        }

        [Fact]
        public void OffsetAlone_IsNoLoss()
        {
            // the whole surface is 4 % of the diagonal below the wrap, and all of it is there
            MeshAlphaWrap w = Wrap(Box(0, 0, 0, 20, 20, 20), x => { x.RelativeAlpha = 20; x.RelativeOffset = 25; });
            Assert.True(w.UsedOffset > 4 * MeshAlphaWrap.LostSurfaceDepth * w.Mesh.GetBounds().DiagonalLength);
            Assert.Equal(0, w.LostSurfaceShare);
        }

        [Fact]
        public void FittedSurface_HasNoOffsetToExplainADepth()
        {
            // a groove that is less deep than the offset: how much of it is closed over does not change when the surface moves onto the input
            DMesh3 input = Slotted(0.5, 0.8);
            Action<MeshAlphaWrap> set = x => { x.RelativeAlpha = 20; x.RelativeOffset = 50; };
            MeshAlphaWrap plain = Wrap(input, set), fitted = Wrap(input, x => { set(x); x.FitToInput = true; });
            Assert.True(plain.UsedOffset > 0.8);
            Assert.False(fitted.FitReport.KeptPlainWrap);
            Assert.True(plain.LostSurfaceShare > 0.003, "" + plain.LostSurfaceShare);
            Assert.InRange(fitted.LostSurfaceShare, 0.7 * plain.LostSurfaceShare, 1.1 * plain.LostSurfaceShare);
        }

        [Theory]
        [InlineData(0.15, false)]
        [InlineData(0.35, true)]
        public void LostFromHalfAPercentOfTheDiagonalOn(double depth, bool lost)
        {
            // the diagonal is 49, so surface is lost from 0.245 on. The floor of the groove is 1.4 % of the surface
            MeshAlphaWrap w = Wrap(Slotted(4, depth), x => { x.RelativeAlpha = 5; x.RelativeOffset = 4000; });
            Assert.Equal(lost, w.LostSurface);
            Assert.InRange(w.LostSurfaceShare, lost ? 0.008 : 0, lost ? 0.016 : 0);
        }

        [Fact]
        public void WrapIsTheSameAsWithoutTheMeasure()
        {
            foreach (bool fit in new[] { false, true }) {
                MeshAlphaWrap with = Wrap(Slotted(0.5), x => x.FitToInput = fit), without = Wrap(Slotted(0.5), x => { x.FitToInput = fit; x.MeasureLostSurface = false; });
                Assert.Equal("", Invariance.Difference(without.Result, with.Result));
                Assert.True(double.IsNaN(without.LostSurfaceShare));
                Assert.False(without.LostSurface);
                Assert.Equal(without.ResultDistanceBound, with.ResultDistanceBound);
            }
        }

        [Fact]
        public void SameValueForAnyThreadsDirectionsOfTrianglesAndSecondRun()
        {
            var w = new MeshAlphaWrap(Slotted(0.5)) { RelativeAlpha = RelAlpha, RelativeOffset = RelOffset, MaxThreads = 1 };
            Assert.True(w.Compute());
            double first = w.LostSurfaceShare;
            Assert.True(first > 0);
            w.MaxThreads = 4;
            Assert.True(w.Compute());
            Assert.Equal(first, w.LostSurfaceShare);
            Assert.Equal(first, Wrap(Reversed(Slotted(0.5))).LostSurfaceShare, 3);
            // (another input on the same instance, and one that is refused: no value is left over)
            w.Mesh = Box(0, 0, 0, 20, 20, 20);
            Assert.True(w.Compute());
            Assert.Equal(0, w.LostSurfaceShare);
            w.Mesh = new DMesh3();
            Assert.False(w.Compute());
            Assert.True(double.IsNaN(w.LostSurfaceShare));
        }

        public static System.Collections.Generic.IEnumerable<object[]> Frames() { return Similarity.Names(); }

        [Theory]
        [MemberData(nameof(Frames))]
        public void SameShareInEveryFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            double here = Wrap(Slotted(0.5)).LostSurfaceShare, there = Wrap(Invariance.Transformed(Slotted(0.5), s)).LostSurfaceShare;
            if (s == Similarity.Pow2Small || s == Similarity.Pow2Large)
                Assert.Equal(here, there);
            else
                Assert.InRange(there, 0.97 * here, 1.03 * here);
            Assert.Equal(0, Wrap(Invariance.Transformed(Box(0, 0, 0, 20, 20, 20), s)).LostSurfaceShare);
        }

        [Theory]
        [InlineData(1)]
        [InlineData(4)]
        public void Cancel_EndsTheMeasureOnly_AlsoWhereCancelFIsTrueOnce(int threads)
        {
            DMesh3 input = Slotted(0.5);
            var plain = Wrap(input, x => { x.RelativeAlpha = 15; x.MaxThreads = threads; x.MeasureLostSurface = false; });
            int calls = 0, at = int.MaxValue;
            MeshAlphaWrap run() => new MeshAlphaWrap(input) { RelativeAlpha = 15, RelativeOffset = RelOffset, MaxThreads = threads,
                CancelF = () => System.Threading.Interlocked.Increment(ref calls) == at };
            var w = run();
            w.MeasureLostSurface = false;
            Assert.True(w.Compute());
            int before = calls;
            calls = 0;
            w = run();
            Assert.True(w.Compute());
            int all = calls;
            double value = w.LostSurfaceShare;
            Assert.True(value > 0 && all > before + 40);
            for (at = before + 1; at <= all; at += Math.Max(1, (all - before) / 25)) {
                calls = 0;
                w = run();
                Assert.True(w.Compute());
                Assert.True(double.IsNaN(w.LostSurfaceShare), at + " of " + all + ": " + w.LostSurfaceShare);
                Assert.Equal("", Invariance.Difference(plain.Result, w.Result));
            }
        }

        [Fact]
        public void NotMeasured_IsNaN()
        {
            var points = new MeshAlphaWrap(Box(0, 0, 0, 1, 1, 1).Vertices()) { RelativeAlpha = 5, RelativeOffset = 100 };
            Assert.True(points.Compute());
            Assert.True(double.IsNaN(points.LostSurfaceShare));
            // (a mesh whose only triangle has no area)
            var needle = new DMesh3();
            needle.AppendVertex(Vector3d.Zero); needle.AppendVertex(Vector3d.AxisX); needle.AppendVertex(0.5 * Vector3d.AxisX);
            needle.AppendTriangle(0, 1, 2);
            var line = new MeshAlphaWrap(needle) { RelativeAlpha = 5, RelativeOffset = 100 };
            Assert.True(line.Compute());
            Assert.True(double.IsNaN(line.LostSurfaceShare));
            Assert.False(line.LostSurface);
        }

        [Fact]
        public void WrapThatStoppedAtItsPointLimit_IsMeasuredToo()
        {
            var w = new MeshAlphaWrap(Slotted(8)) { RelativeAlpha = 100, RelativeOffset = 1000, MaxSteinerPoints = 60 };
            Assert.False(w.Compute());
            Assert.Equal(MeshAlphaWrap.WrapStatus.PointLimitReached, w.Status);
            Assert.True(w.LostSurface);
        }

        [Fact]
        public void WrapInsideAnotherOperation_IsNotMeasured()
        {
            var tets = new MeshTetrahedralization(Box(0, 0, 0, 20, 20, 20)) { RelativeAlpha = 10, RelativeOffset = 200, FidelityRetries = 0 };
            tets.Compute();
            Assert.Equal(MeshAlphaWrap.WrapStatus.Success, tets.Wrap.Status);
            Assert.True(double.IsNaN(tets.Wrap.LostSurfaceShare));
            Assert.False(tets.Wrap.PhaseMilliseconds.ContainsKey("lost_surface"));
        }
    }
}
