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

        [Fact]
        public void WhatIsLostAndAddedShows()
        {
            // the volume IoU against the bodies as given: the grid path rounds the edges of a thin plate, the figures say how much
            DMesh3 m = With(Scene("hole"), Ball(new Vector3d(0.5, 0, 0), 1));
            var r = new MeshRobustRepair(m) { ResultVolumeSamples = 50000, ExactResolve = false, MinVolumeIoU = 0.5, SolidifyResolution = 24 };
            Assert.True(r.Apply());
            Assert.True(r.ResultVolumeMissing + r.ResultVolumeExtra > 0, r.ResultPath.ToString());
            Assert.Equal((1 - r.ResultVolumeMissing) / (1 + r.ResultVolumeExtra), r.MeasuredVolumeIoU, 9);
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
