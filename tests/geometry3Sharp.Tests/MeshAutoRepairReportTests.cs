using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The reports of MeshAutoRepair (CheckSelfIntersections, ResultVolumeSamples; #3930): Apply() returns true also for a result that crosses itself or lost volume, so a caller has to be able to ask.
    /// They change neither the result nor the return value.
    /// </summary>
    public class MeshAutoRepairReportTests
    {
        static DMesh3 Box(Vector3d center, double half, int edgeVertices = 4)
        {
            DMesh3 m = new GridBox3Generator { Box = new Box3d(center, half * Vector3d.One), EdgeVertices = edgeVertices }.Generate().MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            return new DMesh3(new DMesh3(m, true), false, MeshComponents.None);
        }

        static DMesh3 Scene(string name)
        {
            DMesh3 m = Box(Vector3d.Zero, 1);
            switch (name) {
                case "hole":
                    m.RemoveTriangle(3);
                    break;
                case "crossing":
                    MeshEditor.Append(m, Box(new Vector3d(1.1, 0.9, 0.7), 0.6));
                    m.RemoveTriangle(3);
                    break;
                case "hollow": {
                    DMesh3 inner = Box(Vector3d.Zero, 0.5);
                    inner.ReverseOrientation();
                    MeshEditor.Append(m, inner);
                    break;
                }
                case "half open":
                    foreach (int t in m.TriangleIndices().ToArray())
                        if (m.GetTriCentroid(t).z > 0.999)
                            m.RemoveTriangle(t);
                    break;
                case "whole":
                    break;
                default:
                    throw new ArgumentException(name);
            }
            return new DMesh3(m, true);
        }

        static MeshAutoRepair Repair(DMesh3 m, int samples = 20000) => new MeshAutoRepair(new DMesh3(m)) { CheckSelfIntersections = true, ResultVolumeSamples = samples };

        [Theory]
        [InlineData("whole", false)]
        [InlineData("hole", false)]
        [InlineData("half open", false)]
        [InlineData("hollow", false)]
        [InlineData("crossing", true)]
        public void SaysWhetherTheResultCrossesItself(string name, bool crosses)
        {
            foreach (Similarity s in Similarity.All()) {
                MeshAutoRepair r = Repair(Invariance.Transformed(Scene(name), s), 0);
                Assert.True(r.Apply(), s.Name);
                Assert.True(r.Mesh.IsClosed(), s.Name);
                Assert.Equal(crosses, r.ResultSelfIntersects);
                Assert.Equal(crosses, MeshRepairMetrics.HasSelfIntersections(r.Mesh));
                Assert.True(double.IsNaN(r.MeasuredVolumeIoU) && double.IsNaN(r.ResultVolumeMissing) && double.IsNaN(r.ResultVolumeExtra));
            }
        }

        [Theory]
        [InlineData("whole", 0, 0)]
        [InlineData("hole", 0, 0)]
        [InlineData("hollow", 0, 0)]
        [InlineData("hollow", 0, 1 / 7.0, false)]      // (the space is filled: every part is turned outward)
        public void SaysHowMuchVolumeWasLostAndAdded(string name, double missing, double extra, bool keepHollowSpaces = true)
        {
            MeshAutoRepair unscaled = Repair(Scene(name));
            unscaled.KeepHollowSpaces = keepHollowSpaces;
            Assert.True(unscaled.Apply());
            foreach (Similarity s in Similarity.All()) {
                MeshAutoRepair r = Repair(Invariance.Transformed(Scene(name), s));
                r.KeepHollowSpaces = keepHollowSpaces;
                Assert.True(r.Apply(), s.Name);
                Assert.InRange(r.ResultVolumeMissing, missing - 0.01, missing + 0.01);
                Assert.InRange(r.ResultVolumeExtra, extra - 0.01, extra + 0.01);
                Assert.InRange(r.MeasuredVolumeIoU, (1 - missing) / (1 + extra) - 0.01, (1 - missing) / (1 + extra) + 0.01);
                if (s.IsExact) {
                    Assert.Equal(unscaled.MeasuredVolumeIoU, r.MeasuredVolumeIoU);
                    Assert.Equal(unscaled.ResultVolumeMissing, r.ResultVolumeMissing);
                    Assert.Equal(unscaled.ResultVolumeExtra, r.ResultVolumeExtra);
                }
            }
        }

        // the file as given counts, not what the repair made of it on the way
        [Theory]
        [InlineData("hole")]
        [InlineData("half open")]
        [InlineData("hollow")]
        [InlineData("crossing")]
        public void FiguresAreThoseOfVolumeIoU(string name)
        {
            DMesh3 given = Scene(name);
            MeshAutoRepair r = Repair(given);
            Assert.True(r.Apply());
            Assert.Equal(MeshRepairMetrics.VolumeIoU(given, r.Mesh, out double missing, out double extra, 20000, 1), r.MeasuredVolumeIoU);
            Assert.Equal(missing, r.ResultVolumeMissing);
            Assert.Equal(extra, r.ResultVolumeExtra);
        }

        // a body that gets lost on the way (here taken out after the first step) shows: the file as given is what counts
        [Fact]
        public void ALostBodyShows()
        {
            DMesh3 given = Box(Vector3d.Zero, 1);
            MeshEditor.Append(given, Box(new Vector3d(3, 0, 0), 0.5));
            MeshAutoRepair r = Repair(given);
            bool taken = false;
            r.OnStage = (stage, m) => {
                if (taken)
                    return;
                taken = true;
                foreach (int t in m.TriangleIndices().ToArray())
                    if (m.GetTriCentroid(t).x > 2)
                        m.RemoveTriangle(t);
            };
            Assert.True(r.Apply());
            Assert.True(taken && r.Mesh.IsClosed());
            Assert.InRange(r.ResultVolumeMissing, 1 / 9.0 - 0.01, 1 / 9.0 + 0.01);
            Assert.InRange(r.ResultVolumeExtra, 0, 0.001);
            Assert.InRange(r.MeasuredVolumeIoU, 8 / 9.0 - 0.01, 8 / 9.0 + 0.01);
        }

        // off by default, and the same mesh with and without
        [Theory]
        [InlineData("hole")]
        [InlineData("hollow")]
        [InlineData("crossing")]
        public void ChangeNoResult(string name)
        {
            var plain = new MeshAutoRepair(Scene(name)) { CheckSelfIntersections = false };
            Assert.True(plain.Apply());
            Assert.Null(plain.ResultSelfIntersects);
            Assert.True(double.IsNaN(plain.MeasuredVolumeIoU) && double.IsNaN(plain.ResultVolumeMissing) && double.IsNaN(plain.ResultVolumeExtra));
            MeshAutoRepair r = Repair(Scene(name));
            Assert.True(r.Apply());
            Assert.True(r.Mesh.IsSameMesh(plain.Mesh, true, bCheckNormals: true));
        }

        // nothing of an earlier run stays
        [Fact]
        public void Reuse_AndARunThatDoesNotFinish()
        {
            MeshAutoRepair r = Repair(Scene("crossing"));
            Assert.True(r.Apply());
            Assert.True(r.ResultSelfIntersects);
            r.Mesh = Scene("hollow");
            r.KeepHollowSpaces = false;
            Assert.True(r.Apply());
            Assert.False(r.ResultSelfIntersects);
            Assert.InRange(r.ResultVolumeExtra, 0.13, 0.16);
            r.Mesh = Scene("hole");
            r.Progress = new ProgressCancel(() => true);
            Assert.False(r.Apply());
            Assert.Null(r.ResultSelfIntersects);
            Assert.True(double.IsNaN(r.MeasuredVolumeIoU) && double.IsNaN(r.ResultVolumeMissing) && double.IsNaN(r.ResultVolumeExtra));
            r.Progress = null;
            r.Mesh = Scene("whole");
            r.CheckSelfIntersections = false;
            r.ResultVolumeSamples = 0;
            Assert.True(r.Apply());
            Assert.Null(r.ResultSelfIntersects);
            Assert.True(double.IsNaN(r.MeasuredVolumeIoU));
        }

        // thin plates and so few points that some have none in the solid: then nothing was measured, never 0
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
                MeshAutoRepair r = Repair(plate, samples);
                Assert.True(r.Apply());
                Assert.Equal(double.IsNaN(r.ResultVolumeMissing), double.IsNaN(r.MeasuredVolumeIoU));
                if (double.IsNaN(r.MeasuredVolumeIoU)) {
                    Assert.True(double.IsNaN(r.ResultVolumeExtra));
                    ++none;
                }
            }
            Assert.True(none > 0);
        }

        // corners of the input that are not finite: the repair drops them (#4579) and runs as without the reports. (The exact test throws for such a corner)
        [Theory]
        [InlineData(double.NaN, false)]
        [InlineData(double.PositiveInfinity, false)]
        [InlineData(double.NaN, true)]
        [InlineData(double.PositiveInfinity, true)]
        public void CornersThatAreNotFinite(double value, bool all)
        {
            foreach (string name in new[] { "whole", "hole", "crossing" }) {
                DMesh3 m = Scene(name);
                foreach (int v in m.VertexIndices().ToArray())
                    if (all || v == 5)
                        m.SetVertex(v, new Vector3d(value, 0, 0));
                var plain = new MeshAutoRepair(new DMesh3(m));
                MeshAutoRepair r = Repair(m);
                Assert.Equal(plain.Apply(), r.Apply());
                Assert.Equal(plain.Mesh.TriangleCount, r.Mesh.TriangleCount);
                // (#4579: such corners are dropped, so a result never has one)
                Assert.All(r.Mesh.VertexIndices(), v => Assert.True(r.Mesh.GetVertex(v).IsFinite));
                if (all)
                    Assert.True(double.IsNaN(r.MeasuredVolumeIoU) && double.IsNaN(r.ResultVolumeMissing) && double.IsNaN(r.ResultVolumeExtra));
            }
        }

        // a loose triangle that is not finite, which the repair removes: the rest is measured
        [Theory]
        [InlineData(double.NaN)]
        [InlineData(double.PositiveInfinity)]
        public void LooseTriangleThatIsNotFinite_LeavesTheRestMeasured(double value)
        {
            DMesh3 m = Scene("hole");
            m.AppendTriangle(m.AppendVertex(new Vector3d(value, 0, 0)), m.AppendVertex(new Vector3d(3, 0, 0)), m.AppendVertex(new Vector3d(3, 1, 0)));
            MeshAutoRepair r = Repair(m);
            Assert.True(r.Apply());
            Assert.True(r.Mesh.IsClosed());
            Assert.False(r.ResultSelfIntersects);
            Assert.InRange(r.MeasuredVolumeIoU, 0.99, 1);
        }

        [Fact]
        public void EmptyMesh()
        {
            MeshAutoRepair r = Repair(new DMesh3());
            Assert.True(r.Apply());
            Assert.False(r.ResultSelfIntersects);
            Assert.True(double.IsNaN(r.MeasuredVolumeIoU));
        }
    }
}
