using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3132: MeshRepairMetrics.VolumeIoU and MeshFidelityMetrics.VolumeIoU / OuterVolumeIoU read a closed input whose
    /// triangles disagree in orientation as the solid the repair sees (welded, consistent per component), not through the
    /// raw winding number (which cancels inside the solid and gave 0.06 to 0.07 on a cube).
    /// </summary>
    public class VolumeIoUInconsistentOrientationTests
    {
        static DMesh3 Cube() => new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();

        static DMesh3 FlippedCube(int step)
        {
            DMesh3 m = Cube();
            for (int tid = 0; tid < m.TriangleCount; tid += step) {
                Index3i t = m.GetTriangle(tid);
                m.SetTriangle(tid, new Index3i(t.a, t.c, t.b));
            }
            return m;
        }

        [Theory]
        [InlineData(2)]
        [InlineData(3)]
        [InlineData(5)]
        public void VolumeIoU_OfAFlippedCube_AgainstTheCube_IsOne(int step)
        {
            DMesh3 input = FlippedCube(step);
            Assert.True(input.IsClosed());
            Assert.True(MeshRepairMetrics.InconsistentlyOrientedEdges(input) > 0);
            double iou = MeshRepairMetrics.VolumeIoU(input, Cube(), out double missing, out double extra, 20000, 1);
            Assert.True(iou > 0.99, $"iou {iou:F4} missing {missing:F4} extra {extra:F4}");
        }

        [Fact]
        public void FidelityMetrics_OfAFlippedCube_AreOne()
        {
            var fid = new MeshFidelityMetrics(FlippedCube(2), Cube()) { Curvature = false };
            Assert.True(fid.Compute());
            Assert.True(fid.VolumeIoU > 0.99, $"{fid.VolumeIoU:F4}");
            Assert.True(fid.OuterVolumeIoU > 0.99, $"{fid.OuterVolumeIoU:F4}");
        }

        [Fact]
        public void RepairResult_AgreesWithResultVolumeIoU()
        {
            DMesh3 input = FlippedCube(2);
            var repair = new MeshRobustRepair(new DMesh3(input)) { MeasureResultVolumeIoU = true };
            Assert.True(repair.Apply());
            double iou = MeshRepairMetrics.VolumeIoU(input, repair.Mesh, out _, out _, 20000, 1);
            Assert.True(Math.Abs(iou - repair.ResultVolumeIoU) < 0.01, $"{iou:F4} vs {repair.ResultVolumeIoU:F4}");
        }

        [Fact]
        public void ConsistentInput_IsReadAsBefore()
        {
            // a consistently oriented input takes the old path (OrientedForVolume is null): same value as before, bit for bit
            Assert.Null(MeshRepairMetrics.OrientedForVolume(Cube()));
            DMesh3 half = Cube();
            half.RemoveTriangle(0);   // open, consistent: still the old path
            Assert.Null(MeshRepairMetrics.OrientedForVolume(half));
        }

        [Fact]
        public void AWholeInsideOutCube_StillCountsAsItsSolid()
        {
            DMesh3 inside = Cube();
            inside.ReverseOrientation();
            double iou = MeshRepairMetrics.VolumeIoU(inside, Cube(), out _, out _, 20000, 1);
            Assert.True(iou > 0.99, $"{iou:F4}");
        }

        public static IEnumerable<object[]> Frames()
        {
            foreach (var s in Similarity.All()) yield return new object[] { s.Name };
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void FlippedCube_IsOneInEveryFrame(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            DMesh3 input = Invariance.Transformed(FlippedCube(2), sim);
            DMesh3 result = Invariance.Transformed(Cube(), sim);
            double iou = MeshRepairMetrics.VolumeIoU(input, result, out _, out _, 20000, 1);
            Assert.True(iou > 0.99, $"frame {frame}: {iou:F4}");
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void FlippedCube_ExactScales_GiveTheSameIoUBitForBit(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            if (!sim.IsExact)
                return;
            double iou0 = MeshRepairMetrics.VolumeIoU(FlippedCube(2), Cube(), out double m0, out double e0, 20000, 1);
            double iou = MeshRepairMetrics.VolumeIoU(Invariance.Transformed(FlippedCube(2), sim), Invariance.Transformed(Cube(), sim), out double m1, out double e1, 20000, 1);
            Assert.Equal(iou0, iou);
            Assert.Equal(m0, m1);
            Assert.Equal(e0, e1);
        }

        [Fact]
        public void InputIsNotChanged_AndASecondCallGivesTheSameValue()
        {
            DMesh3 input = FlippedCube(2);
            DMesh3 copy = new DMesh3(input);
            double a = MeshRepairMetrics.VolumeIoU(input, Cube(), out _, out _, 20000, 1);
            Assert.Equal("", Invariance.Difference(copy, input));
            double b = MeshRepairMetrics.VolumeIoU(input, Cube(), out _, out _, 20000, 1);
            Assert.Equal(a, b);
            var fid = new MeshFidelityMetrics(input, Cube()) { Curvature = false };
            Assert.True(fid.Compute());
            Assert.Equal("", Invariance.Difference(copy, input));
            Assert.True(fid.Compute());
            Assert.True(fid.VolumeIoU > 0.99);
        }

        [Fact]
        public void OpenFlippedCube_IsReadAsItsSolid()
        {
            DMesh3 input = FlippedCube(2);
            input.RemoveTriangle(11);
            double iou = MeshRepairMetrics.VolumeIoU(input, Cube(), out _, out _, 20000, 1);
            Assert.True(iou > 0.5, $"{iou:F4}");
        }
    }
}
