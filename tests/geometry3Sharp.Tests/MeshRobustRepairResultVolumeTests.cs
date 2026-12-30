using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> #2429: MeshRobustRepair.ResultVolumeSamples gives the figures of MeshRepairMetrics.VolumeIoU of input and result, from the trees that the repair has built </summary>
    public class MeshRobustRepairResultVolumeTests
    {
        static DMesh3 Ball(Vector3d center, double radius, int n = 12)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = n }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, center);
            return new DMesh3(m, false, MeshComponents.None);
        }
        static DMesh3 With(DMesh3 m, params DMesh3[] others)
        {
            m = new DMesh3(m);
            foreach (DMesh3 o in others)
                MeshEditor.Append(m, o);
            return m;
        }
        static DMesh3 Turned(DMesh3 m) { m = new DMesh3(m); m.ReverseOrientation(false); return m; }
        static DMesh3 WithoutTriangles(DMesh3 m, Func<Vector3d, bool> gone)
        {
            m = new DMesh3(m);
            foreach (int t in m.TriangleIndices().ToArray())
                if (gone(m.GetTriCentroid(t)))
                    m.RemoveTriangle(t);
            return m;
        }

        static DMesh3 Scene(string name)
        {
            DMesh3 ball = Ball(Vector3d.Zero, 1);
            switch (name) {
                case "clean": return ball;
                case "hole": return WithoutTriangles(ball, c => c.z > 0.9);
                case "large hole": return WithoutTriangles(ball, c => c.z > 0.5);
                case "crossing": return With(ball, Ball(new Vector3d(1.1, 0.1, 0.05), 0.8));
                case "hollow": return With(ball, Turned(Ball(new Vector3d(0.1, 0, 0), 0.6)));
                case "inside out": return Turned(WithoutTriangles(ball, c => c.z > 0.9));
                case "two far apart": return With(WithoutTriangles(ball, c => c.z > 0.9), Ball(new Vector3d(50, 0, 0), 0.5));
            }
            throw new ArgumentException(name);
        }

        static MeshRobustRepair Repair(DMesh3 m, int samples)
        {
            return new MeshRobustRepair(new DMesh3(m)) { ResultVolumeSamples = samples, MeasureResultVolumeIoU = true, MarkLostSurface = true };
        }
        static long[] Figures(MeshRobustRepair r)
        {
            return new[] { r.MeasuredVolumeIoU, r.ResultVolumeMissing, r.ResultVolumeExtra }.Select(BitConverter.DoubleToInt64Bits).ToArray();
        }

        [Theory]
        [InlineData("clean")]
        [InlineData("hole")]
        [InlineData("large hole")]
        [InlineData("crossing")]
        [InlineData("hollow")]
        [InlineData("inside out")]
        [InlineData("two far apart")]
        public void FiguresAreThoseOfVolumeIoU(string name)
        {
            DMesh3 m = Scene(name);
            MeshRobustRepair r = Repair(m, 20000), off = Repair(m, 0);
            Assert.True(r.Apply());
            Assert.True(off.Apply());
            double iou = MeshRepairMetrics.VolumeIoU(m, r.Mesh, out double missing, out double extra, 20000, 1);
            Assert.Equal(new[] { iou, missing, extra }.Select(BitConverter.DoubleToInt64Bits), Figures(r));
            Assert.InRange(r.MeasuredVolumeIoU, 0.5, 1);
            // (nothing else changes)
            Assert.True(r.Mesh.IsSameMesh(off.Mesh, true, Epsilon: 0));
            Assert.Equal(off.ResultPath, r.ResultPath);
            Assert.Equal(off.ResultReason, r.ResultReason);
            Assert.Equal(BitConverter.DoubleToInt64Bits(off.ResultVolumeIoU), BitConverter.DoubleToInt64Bits(r.ResultVolumeIoU));
            Assert.All(new[] { off.MeasuredVolumeIoU, off.ResultVolumeMissing, off.ResultVolumeExtra }, v => Assert.True(double.IsNaN(v)));
            // (the figures alone, without ResultVolumeIoU)
            MeshRobustRepair alone = Repair(m, 20000);
            alone.MeasureResultVolumeIoU = false;
            Assert.True(alone.Apply());
            Assert.Equal(Figures(r), Figures(alone));
            Assert.True(double.IsNaN(alone.ResultVolumeIoU));
            Assert.True(alone.PhaseMilliseconds.ContainsKey("result_iou"));
            // (neither of the two: no time for it)
            alone.Mesh = new DMesh3(m);
            alone.ResultVolumeSamples = 0;
            Assert.True(alone.Apply());
            Assert.False(alone.PhaseMilliseconds.ContainsKey("result_iou"));
            // (the same instance again, then with the measure switched off)
            long[] first = Figures(r);
            r.Mesh = new DMesh3(m);
            Assert.True(r.Apply());
            Assert.Equal(first, Figures(r));
            r.Mesh = new DMesh3(m);
            r.ResultVolumeSamples = 0;
            Assert.True(r.Apply());
            Assert.True(double.IsNaN(r.MeasuredVolumeIoU) && double.IsNaN(r.ResultVolumeMissing) && double.IsNaN(r.ResultVolumeExtra));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void FiguresInEveryFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 m = Scene("crossing");
            MeshRobustRepair r = Repair(m, 20000), t = Repair(Invariance.Transformed(m, s), 20000);
            Assert.True(r.Apply());
            Assert.True(t.Apply());
            if (s.IsExact)
                Assert.Equal(Figures(r), Figures(t));
            Assert.Equal(r.MeasuredVolumeIoU, t.MeasuredVolumeIoU, 2);
            Assert.Equal(r.ResultVolumeMissing, t.ResultVolumeMissing, 2);
            Assert.Equal(r.ResultVolumeExtra, t.ResultVolumeExtra, 2);
        }

        // the repair works in a frame of its own size, so no input that it takes is too large or too small for the figures
        [Theory]
        [InlineData(-140)]
        [InlineData(380)]
        public void FiguresOfAVerySmallOrLargeInput(int exponent)
        {
            DMesh3 m = Scene("crossing");
            MeshRobustRepair r = Repair(m, 5000), t = Repair(Invariance.Transformed(m, new Similarity("2^" + exponent, Math.Pow(2, exponent), Matrix3d.Identity, Vector3d.Zero)), 5000);
            Assert.True(r.Apply());
            Assert.True(t.Apply(), t.ResultReason);
            Assert.Equal(Figures(r), Figures(t));
        }

        // (the comparison of two solids by itself takes any size, as VolumeIoU does: a repair without the frame hands them over as they are)
        [Theory]
        [InlineData(-400)]
        [InlineData(0)]
        [InlineData(400)]
        public void TwoSolidsOfAnySize(int exponent)
        {
            var s = new Similarity("2^" + exponent, Math.Pow(2, exponent), Matrix3d.Identity, Vector3d.Zero);
            DMesh3 a = Invariance.Transformed(Ball(Vector3d.Zero, 1), s), b = Invariance.Transformed(Ball(new Vector3d(0.3, 0, 0), 1), s);
            double expected = MeshRepairMetrics.VolumeIoU(a, b, out double missing, out double extra, 5000, 1);
            double iou = MeshRepairMetrics.VolumeIoU(new MeshRepairMetrics.SolidReference(a), MeshRepairMetrics.SolidReference.Unoriented(b), out double missingHere, out double extraHere, 5000, 1);
            Assert.InRange(iou, 0.5, 0.8);
            Assert.Equal((expected, missing, extra), (iou, missingHere, extraHere));
        }

        [Fact]
        public void WhatIsLostAndAddedShows()
        {
            // the volume IoU against the bodies as given: the grid path rounds the edges of a thin plate, the figures say how much
            DMesh3 m = With(Scene("hole"), Ball(new Vector3d(0.5, 0, 0), 1));
            var r = new MeshRobustRepair(m) { ResultVolumeSamples = 50000, ExactResolve = false, MinVolumeIoU = 0.5, SolidifyResolution = 24 };
            Assert.True(r.Apply());
            Assert.True(r.ResultVolumeMissing + r.ResultVolumeExtra > 0, r.ResultPath.ToString());
            Assert.True(double.IsNaN(r.ResultVolumeIoU));     // (not asked for)
            Assert.Equal((1 - r.ResultVolumeMissing) / (1 + r.ResultVolumeExtra), r.MeasuredVolumeIoU, 9);
        }

        // copies of a third of a box's triangles, loose and the other way round: the second reading of the file is taken, and its figures with it
        [Fact]
        public void TheSecondReadingBringsItsFigures()
        {
            DMesh3 box = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, 2 * Vector3d.One), EdgeVertices = 3, NoSharedVertices = false }.Generate().MakeDMesh(), m = new DMesh3(box);
            foreach (int tid in box.TriangleIndices().Where(t => t % 3 == 2)) {
                Index3i t = box.GetTriangle(tid);
                m.AppendTriangle(m.AppendVertex(box.GetVertex(t.a)), m.AppendVertex(box.GetVertex(t.c)), m.AppendVertex(box.GetVertex(t.b)));
            }
            MeshRobustRepair r = Repair(m, 5000);
            r.KeepRepeatsForTests = r.KeepCopiesForTests = true;       // (dropped, they leave nothing to read twice)
            Assert.True(r.Apply());
            Assert.True(r.UsedFullReading);
            Assert.InRange(r.MeasuredVolumeIoU, 0.99, 1);
            Assert.InRange(r.ResultVolumeMissing, 0, 0.01);
        }

        // the wrap of an open sheet: there is no solid to compare it with
        [Fact]
        public void NothingToMeasure_WhereASheetIsWrapped()
        {
            DMesh3 sheet = new GriddedRectGenerator { EdgeVertices = 12, Width = 10, Height = 10 }.Generate().MakeDMesh();
            foreach (int v in sheet.VertexIndices()) {
                Vector3d p = sheet.GetVertex(v);
                sheet.SetVertex(v, new Vector3d(p.x, p.y + p.z, Math.Sin(p.x) * Math.Cos(p.y + p.z)));
            }
            MeshRobustRepair r = Repair(sheet, 5000);
            r.WrapInput = MeshRobustRepair.InputWraps.GridFilledSpaces;
            Assert.True(r.Apply(), r.ResultReason);
            Assert.All(new[] { r.MeasuredVolumeIoU, r.ResultVolumeMissing, r.ResultVolumeExtra }, v => Assert.True(double.IsNaN(v), r.ResultPath + " " + v));
        }

        // (the same, by the last resort of the repair itself: measured, and none of the three is 0)
        [Fact]
        public void NoSolidInTheInput_NoneOfTheFiguresIsZero()
        {
            var sheet = new DMesh3();
            int a = sheet.AppendVertex(Vector3d.Zero), b = sheet.AppendVertex(new Vector3d(10, 0, 0)), c = sheet.AppendVertex(new Vector3d(10, 10, 0.001)), d = sheet.AppendVertex(new Vector3d(0, 10, 0.001));
            sheet.AppendTriangle(a, b, c);
            sheet.AppendTriangle(a, c, d);
            MeshRobustRepair r = Repair(sheet, 5000);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, r.ResultPath);
            Assert.True(r.PhaseMilliseconds.ContainsKey("result_iou"));
            Assert.All(new[] { r.MeasuredVolumeIoU, r.ResultVolumeMissing, r.ResultVolumeExtra }, v => Assert.True(double.IsNaN(v), v.ToString()));
        }

        // a thin plate and so few points that some seeds of the scene have none in it: then nothing was measured, and none of the three is a number
        [Theory]
        [InlineData(1)]
        [InlineData(20)]
        public void NoPointInTheSolid_IsNotMeasured(int samples)
        {
            int none = 0;
            for (int k = 0; k < 8; ++k) {
                DMesh3 plate = new GridBox3Generator { Box = new Box3d(new Vector3d(k, 0, 0), new Vector3d(3 + k, 2, 0.002)), EdgeVertices = 3 }.Generate().MakeDMesh();
                new MergeCoincidentEdges(plate).Apply();
                MeshTransforms.Rotate(plate, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 20 + 9 * k));
                plate = new DMesh3(plate, true);
                plate.RemoveTriangle(0);
                MeshRobustRepair r = Repair(plate, samples);
                Assert.True(r.Apply(), r.ResultReason);
                Assert.Equal(double.IsNaN(r.ResultVolumeMissing), double.IsNaN(r.MeasuredVolumeIoU));
                if (double.IsNaN(r.MeasuredVolumeIoU)) {
                    Assert.True(double.IsNaN(r.ResultVolumeExtra));
                    ++none;
                }
            }
            Assert.True(none > 0);
        }

        // (a cluster that is repaired by itself: the figures are those of the whole, no time goes into any of the cluster)
        [Fact]
        public void NotMeasuredForEachCluster()
        {
            MeshRobustRepair c = Repair(Scene("two far apart"), 20000).cluster_instance(Scene("hole"));
            Assert.True(c.Apply());
            Assert.False(c.PhaseMilliseconds.ContainsKey("result_iou"));
            Assert.True(double.IsNaN(c.MeasuredVolumeIoU));
        }

        [Fact]
        public void NotMeasured_WithoutASuccess()
        {
            DMesh3 sheet = new TrivialRectGenerator().Generate().MakeDMesh();
            var r = Repair(sheet, 1000);
            bool ok = r.Apply();
            Assert.True(ok == false || double.IsNaN(r.MeasuredVolumeIoU) == double.IsNaN(r.ResultVolumeIoU));
            var empty = Repair(new DMesh3(), 1000);
            Assert.False(empty.Apply());
            Assert.True(double.IsNaN(empty.MeasuredVolumeIoU));
        }
    }
}
