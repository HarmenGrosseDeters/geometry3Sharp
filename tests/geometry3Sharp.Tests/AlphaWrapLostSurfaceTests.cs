using System;
using System.Collections.Generic;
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
            var w = new MeshAlphaWrap(input) { SkipNearFacets = false, MeasureLostSurface = true, RelativeAlpha = RelAlpha, RelativeOffset = RelOffset };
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

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void SeamOfNoWidthAlongAnAxis_CannotBeSeen(int axis)
        {
            // two boxes side by side, 1e-9 apart (a file is rounded by more). A direction that lies exactly in the plane of the seam slides between them to the outside without a hit, although nothing can be seen there
            Vector3d a = new Vector3d(20, 20, 20), b = Vector3d.Zero;
            a[axis] = 10; b[axis] = 10 + 1e-9;
            MeshAlphaWrap w = Wrap(Together(Box(0, 0, 0, a.x, a.y, a.z), Box(b.x, b.y, b.z, 20, 20, 20)));
            Assert.Equal(0, w.LostSurfaceShare);
        }

        [Theory]
        [InlineData(0, 3e-4, 0)]
        [InlineData(1, 3e-4, 0)]
        [InlineData(2, 3e-4, 0)]
        [InlineData(0, 1e-4, 5)]
        [InlineData(1, 1e-4, 5)]
        [InlineData(2, 1e-4, 5)]
        [InlineData(0, 1e-4, 45)]
        [InlineData(1, 1e-4, 45)]
        [InlineData(2, 1e-4, 45)]
        public void SeamOfATinyGap_GetsNoMark(int axis, double gap, double degrees)
        {
            // at most 1e-5 of the diagonal apart: only directions within about 0.01 degrees of the seam's plane see far into it, so nearly nothing of it can be seen. Along the axes and turned about each axis
            Vector3d a = new Vector3d(20, 20, 20), b = Vector3d.Zero;
            a[axis] = 10; b[axis] = 10 + gap;
            DMesh3 input = Together(Box(0, 0, 0, a.x, a.y, a.z), Box(b.x, b.y, b.z, 20, 20, 20));
            foreach (Vector3d about in new[] { Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ }) {
                foreach (double way in new[] { degrees, -degrees }) {
                    var turned = new DMesh3(input);
                    MeshTransforms.Rotate(turned, Vector3d.Zero, Quaterniond.AxisAngleD(about, way));
                    MeshAlphaWrap w = Wrap(turned);
                    Assert.False(w.LostSurface, $"share {w.LostSurfaceShare}, turned about {about} by {way}");
                }
            }
        }

        [Fact]
        public void HiddenSurface_DoesNotDiluteTheShareOfWhatOneSees()
        {
            // most of the area is hidden: walls inside each half of the block. The samples that are asked stand for the others. Then two plates so close below the bottom that they are within reach of the wrap
            DMesh3 block = Slotted(0.5);
            MeshAlphaWrap plates = Wrap(Together(block, Box(1, 0.01, 1, 39, 0.02, 19), Box(1, 0.03, 1, 39, 0.04, 19)));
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
        [InlineData(0.22, false)]
        [InlineData(0.28, true)]
        public void LostFromHalfAPercentOfTheDiagonalOn(double depth, bool lost)
        {
            // the diagonal is 49, so surface is lost from 0.245 on. The floor of the groove is 2 % of the surface
            MeshAlphaWrap w = Wrap(Slotted(4, depth), x => { x.RelativeAlpha = 5; x.RelativeOffset = 4000; });
            Assert.Equal(lost, w.LostSurface);
            Assert.InRange(w.LostSurfaceShare, lost ? 0.018 : 0, lost ? 0.022 : 0);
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
        public void NotAskedFor_NothingIsMeasured()
        {
            int before = MeshAlphaWrap.LostSurfaceMeasuresOnThisThread;
            var w = new MeshAlphaWrap(Slotted(0.5)) { SkipNearFacets = false, RelativeAlpha = RelAlpha, RelativeOffset = RelOffset };
            Assert.True(w.Compute());
            Assert.True(double.IsNaN(w.LostSurfaceShare));
            Assert.False(w.LostSurface);
            Assert.False(w.PhaseMilliseconds.ContainsKey("lost_surface"));
            Assert.Equal(before, MeshAlphaWrap.LostSurfaceMeasuresOnThisThread);
        }

        [Fact]
        public void SwitchedOffAfterARunWithIt_NothingIsMeasuredAndNoOldValueStays()
        {
            MeshAlphaWrap w = Wrap(Slotted(0.5));
            double value = w.LostSurfaceShare;
            Assert.True(w.LostSurface);
            int before = MeshAlphaWrap.LostSurfaceMeasuresOnThisThread;
            w.MeasureLostSurface = false;
            Assert.True(w.Compute());
            Assert.True(double.IsNaN(w.LostSurfaceShare));
            Assert.False(w.LostSurface);
            Assert.Equal(before, MeshAlphaWrap.LostSurfaceMeasuresOnThisThread);
            w.MeasureLostSurface = true;
            Assert.True(w.Compute());
            Assert.Equal(value, w.LostSurfaceShare);
        }

        [Fact]
        public void SameValueForAnyThreadsDirectionsOfTrianglesAndSecondRun()
        {
            var w = new MeshAlphaWrap(Slotted(0.5)) { SkipNearFacets = false, MeasureLostSurface = true, RelativeAlpha = RelAlpha, RelativeOffset = RelOffset, MaxThreads = 1 };
            Assert.True(w.Compute());
            double first = w.LostSurfaceShare;
            Assert.True(first > 0);
            w.MaxThreads = 4;
            Assert.True(w.Compute());
            Assert.Equal(first, w.LostSurfaceShare);
            Assert.InRange(Wrap(Reversed(Slotted(0.5))).LostSurfaceShare, 0.97 * first, 1.03 * first);
            // (another input on the same instance, and one that is refused: no value is left over)
            w.Mesh = Box(0, 0, 0, 20, 20, 20);
            Assert.True(w.Compute());
            Assert.Equal(0, w.LostSurfaceShare);
            w.Mesh = new DMesh3();
            Assert.False(w.Compute());
            Assert.True(double.IsNaN(w.LostSurfaceShare));
        }

        public static IEnumerable<object[]> Frames() { return Similarity.Names(); }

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
            MeshAlphaWrap run() => new MeshAlphaWrap(input) { SkipNearFacets = false, MeasureLostSurface = true, RelativeAlpha = 15, RelativeOffset = RelOffset, MaxThreads = threads,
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
            var points = new MeshAlphaWrap(Box(0, 0, 0, 1, 1, 1).Vertices()) { SkipNearFacets = false, MeasureLostSurface = true, RelativeAlpha = 5, RelativeOffset = 100 };
            Assert.True(points.Compute());
            Assert.True(double.IsNaN(points.LostSurfaceShare));
            // (a mesh whose only triangle has no area)
            var needle = new DMesh3();
            needle.AppendVertex(Vector3d.Zero); needle.AppendVertex(Vector3d.AxisX); needle.AppendVertex(0.5 * Vector3d.AxisX);
            needle.AppendTriangle(0, 1, 2);
            var line = new MeshAlphaWrap(needle) { SkipNearFacets = false, MeasureLostSurface = true, RelativeAlpha = 5, RelativeOffset = 100 };
            Assert.True(line.Compute());
            Assert.True(double.IsNaN(line.LostSurfaceShare));
            Assert.False(line.LostSurface);
        }

        [Fact]
        public void WrapThatStoppedAtItsPointLimit_IsMeasuredToo()
        {
            var w = new MeshAlphaWrap(Slotted(8)) { SkipNearFacets = false, MeasureLostSurface = true, RelativeAlpha = 100, RelativeOffset = 1000, MaxSteinerPoints = 60 };
            Assert.False(w.Compute());
            Assert.Equal(MeshAlphaWrap.WrapStatus.PointLimitReached, w.Status);
            Assert.True(w.LostSurface);
        }

        [Theory]
        [InlineData("wrap", 1)]
        [InlineData("tets", 0)]
        [InlineData("repair", 0)]
        [InlineData("repair of a sheet", 0)]
        [InlineData("passage", 0)]
        public void WrapInsideAnotherOperation_IsNotMeasured(string which, int measures)
        {
            int before = MeshAlphaWrap.LostSurfaceMeasuresOnThisThread;
            if (which == "wrap")
                Wrap(Box(0, 0, 0, 20, 20, 20));
            else if (which == "tets") {
                var tets = new MeshTetrahedralization(Box(0, 0, 0, 20, 20, 20)) { RelativeAlpha = 10, RelativeOffset = 200, FidelityRetries = 0 };
                tets.Compute();
                Assert.Equal(MeshAlphaWrap.WrapStatus.Success, tets.Wrap.Status);
            } else if (which == "repair") {
                var r = new MeshRobustRepair(MeshRobustRepairTests.ThinPlates(4)) { RepairF = m => new DMesh3(m), ExactResolve = false, SolidifyResolution = 12, WrapRelativeAlpha = 30, WrapRelativeOffset = 300 };
                Assert.True(MeshRobustRepairTests.WithUnrepairedContour(() => r.Apply()));
                Assert.True(r.UsedAlphaWrap);
            } else if (which == "repair of a sheet") {
                DMesh3 sheet = Box(0, 0, 0, 20, 20, 0.5);
                foreach (int t in sheet.TriangleIndices().Where(t => sheet.GetTriCentroid(t).z < 0.4).ToList())
                    sheet.RemoveTriangle(t, true, false);
                var r = new MeshRobustRepair(sheet) { WrapInput = MeshRobustRepair.InputWraps.SurfaceFiles, SurfaceWrapAlpha = 1.0 / 40, SurfaceWrapOffset = 1.0 / 400 };
                r.Apply();
                Assert.Equal(MeshRobustRepair.InputWrapSurfaceFile, r.InputWrapReason);
            } else {
                var w = new PassageWrap(PassageWrapTests.Part("cross")) { MaxThreads = 1 };
                w.Pins.Add(new PassagePin(PassageWrapTests.Axis("cross"), 1.5));
                Assert.True(w.Compute(), w.Error);
            }
            Assert.Equal(before + measures, MeshAlphaWrap.LostSurfaceMeasuresOnThisThread);
        }

        // two plates of the thickness wall, 20 x 20, side by side with a gap
        static DMesh3 Plates(double wall, double gap) { return Together(Box(0, 0, 0, wall, 20, 20), Box(wall + gap, 0, 0, 2 * wall + gap, 20, 20)); }

        [Theory]
        [InlineData(0.05)]
        [InlineData(1)]
        public void GapBehindAThinWall_IsLost_ThoughTheWrapIsNearOnTheFarSide(double wall)
        {
            MeshAlphaWrap w = Wrap(Plates(wall, 0.5));
            double strip = Reach(w);
            Assert.True(strip > 0.1);
            double expected = 2 * (20 - 2 * strip) * (20 - 2 * strip) / (4 * 400 + 8 * 20 * wall);
            Assert.InRange(w.LostSurfaceShare, 0.95 * expected, 1.05 * expected);
            Assert.Equal(0, Wrap(Plates(wall, 8)).LostSurfaceShare);
        }

        [Fact]
        public void ThinBoxWithASmallHole_FilledByTheWrap_HasTheMark()
        {
            // a closed shell 0.1 thick, with a hole of 2 x 2 in the top. At diagonal / 20 the wrap closes the hole: the wrap is a full block
            var generator = new List<DMesh3> { Box(0, 0, 0, 20, 20, 0.1), Box(0, 0, 0.1, 0.1, 20, 19.9), Box(19.9, 0, 0.1, 20, 20, 19.9), Box(0.1, 0, 0.1, 19.9, 0.1, 19.9), Box(0.1, 19.9, 0.1, 19.9, 20, 19.9),
                Box(0, 0, 19.9, 9, 20, 20), Box(11, 0, 19.9, 20, 20, 20), Box(9, 0, 19.9, 11, 9, 20), Box(9, 11, 19.9, 11, 20, 20) };
            var w = new MeshAlphaWrap(Together(generator.ToArray())) { SkipNearFacets = false, RelativeAlpha = 20, RelativeOffset = 600, MeasureLostSurface = true };
            Assert.True(w.Compute());
            Assert.True(MeshMeasurements.VolumeArea(w.Result, w.Result.TriangleIndices(), w.Result.GetVertex).x > 8000);
            Assert.InRange(w.LostSurfaceShare, 0.05, 0.5);
        }

        [Fact]
        public void SpaceInsideASingleSheet_IsNotSeen_AKnownLimit()
        {
            // the same box without wall thickness is filled too, and reads 0: the wrap follows the outer side of the sheet (named in the docs of LostSurfaceShare)
            DMesh3 box = Together(Quad(0, 0, 9, 20, 20), Quad(11, 0, 20, 20, 20), Quad(9, 0, 11, 9, 20), Quad(9, 11, 11, 20, 20));
            DMesh3 rest = Box(0, 0, 0, 20, 20, 20);
            foreach (int t in rest.TriangleIndices().Where(t => rest.GetTriCentroid(t).z > 19.9).ToList())
                rest.RemoveTriangle(t, true, false);
            var w = new MeshAlphaWrap(Together(box, rest)) { SkipNearFacets = false, RelativeAlpha = 20, RelativeOffset = 600, MeasureLostSurface = true };
            Assert.True(w.Compute());
            Assert.True(MeshMeasurements.VolumeArea(w.Result, w.Result.TriangleIndices(), w.Result.GetVertex).x > 8000);
            Assert.Equal(0, w.LostSurfaceShare);
            Assert.False(w.LostSurface);
        }

        [Fact]
        public void SurfaceThatTheWrapReachesPastAnEdge_IsThere()
        {
            // a floor, a roof 0.05 above half of it, and a result 0.1 above the floor: nearest to the floor below the roof is the place straight above, behind the roof. Within the reach of 0.5 one gets there past the
            // edge of the roof too, from up to sqrt(0.5^2 - 0.1^2) / 2 inside of it
            DMesh3 input = Together(Quad(0, 0, 4, 4, 0), Quad(0, 0, 2, 4, 0.05));
            double inside = Math.Sqrt(0.24) / 2, expected = (2 - 2 * inside) * (4 - 2 * inside) / (16 + 8);
            double share = AlphaWrapLostSurface.Share(input, Quad(-9, -9, 13, 13, 0.1), 0.5, null, () => false);
            Assert.InRange(share, 0.9 * expected, 1.1 * expected);
        }

        [Theory]
        [InlineData(2, 0.02, 0.2)]
        [InlineData(0.35, 0.1, 0.1)]
        public void WallThatTheResultFollowsOnBothSides_IsThere(double gap, double outside, double inside)
        {
            // two plates 0.05 thick and a result around each, that is nearer to the inner side of a plate through the plate than straight, or that has the other plate right behind it. No way out of the gap is within reach
            DMesh3 result = Together(Box(-outside, -0.1, -0.1, 0.05 + inside, 20.1, 20.1), Box(0.05 + gap - inside, -0.1, -0.1, 0.1 + gap + outside, 20.1, 20.1));
            Assert.Equal(0, AlphaWrapLostSurface.Share(Plates(0.05, gap), result, 0.3, null, () => false));
        }

        static DMesh3 Quad(double x0, double y0, double x1, double y1, double z)
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(x0, y0, z)); m.AppendVertex(new Vector3d(x1, y0, z)); m.AppendVertex(new Vector3d(x1, y1, z)); m.AppendVertex(new Vector3d(x0, y1, z));
            m.AppendTriangle(0, 1, 2); m.AppendTriangle(0, 2, 3);
            return m;
        }

        [Theory]
        [InlineData(1250, 20)]
        [InlineData(1251, 20)]
        [InlineData(2500, 20)]
        [InlineData(1250, 1000)]
        public void ManyEqualParts_DoNotFallInStepWithThePoints(int parts, int gone)
        {
            // hollow cubes, the hidden inner shell first; some of them are not in the result
            var all = new List<DMesh3>();
            for (int i = 0; i < parts; ++i) {
                Vector3d at = 100 * new Vector3d(i % 12, i / 12 % 12, i / 144);
                all.Add(Reversed(Box(at.x + 0.5, at.y + 0.5, at.z + 0.5, at.x + 19.5, at.y + 19.5, at.z + 19.5)));
                all.Add(Box(at.x, at.y, at.z, at.x + 20, at.y + 20, at.z + 20));
            }
            DMesh3 input = Together(all.ToArray());
            Assert.Equal(0, AlphaWrapLostSurface.Share(input, input, 5, null, () => false));
            double truth = (double)gone / parts;
            Assert.InRange(AlphaWrapLostSurface.Share(input, Together(all.Skip(2 * gone).ToArray()), 5, null, () => false), 0.93 * truth, 1.07 * truth);
        }

        [Theory]
        [InlineData(3e10)]
        [InlineData(6e10)]
        public void FittedFarFromTheOrigin_IsMeasured(double shift)
        {
            // a fitted surface so far out that the place on it nearest to a point is rounded to the point itself, although their distance is not 0: that way has no direction
            DMesh3 box = Box(-1, -2, -3, 1, 2, 3);
            var turn = new Quaterniond(new Vector3d(1, 2, 3).Normalized, 1);
            foreach (int v in box.VertexIndices())
                box.SetVertex(v, turn * box.GetVertex(v) + new Vector3d(shift, 9 * shift, shift / 7));
            Assert.Equal(0, Wrap(box, x => { x.RelativeAlpha = 10; x.RelativeOffset = 100; x.FitToInput = true; }).LostSurfaceShare);
        }

        [Fact]
        public void LooseVertex_DoesNotMakeTheReachLarger()
        {
            DMesh3 input = Slotted(0.5), loose = new DMesh3(input);
            loose.AppendVertex(new Vector3d(300, 0, 0));
            double alpha = input.GetBounds().DiagonalLength / RelAlpha;
            Action<MeshAlphaWrap> set = x => { x.Alpha = alpha; x.Offset = alpha / 10; };
            double without = Wrap(input, set).LostSurfaceShare;
            Assert.InRange(Wrap(loose, set).LostSurfaceShare, 0.97 * without, 1.03 * without);
        }
    }
}
