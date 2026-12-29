using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> an input without triangles is the empty solid, not a thin one (#3930) </summary>
    public class SolidBooleanEmptyInputThinTests
    {
        static DMesh3 Box() => new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();
        static DMesh3 Plate() => new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1e-6)) }.Generate().MakeDMesh();

        static SolidBooleanPipeline Make(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations op, SolidBooleanPipeline.ThinInputModes mode)
            => new SolidBooleanPipeline(a, b, op) {
                MinThickness = 1e-3, ThinInputs = mode, Verification = SolidBooleanPipeline.VerificationModes.InputIntentGuard
            };

        [Theory]
        [InlineData(SolidBooleanPipeline.ThinInputModes.Keep)]
        [InlineData(SolidBooleanPipeline.ThinInputModes.TreatAsEmpty)]
        [InlineData(SolidBooleanPipeline.ThinInputModes.Refuse)]
        public void EmptyInput_IsNotThin(SolidBooleanPipeline.ThinInputModes mode)
        {
            foreach (var op in new[] { ExactMeshBoolean.Operations.Union, ExactMeshBoolean.Operations.Difference, ExactMeshBoolean.Operations.Intersection })
                foreach (int empty in new[] { 0, 1, 2 }) {     // (2: both)
                    var p = Make(empty != 1 ? new DMesh3() : Box(), empty != 0 ? new DMesh3() : Box(), op, mode);
                    Assert.True(p.Diagnose(), $"{op} {empty}: diagnose {p.Status} {p.Error}");
                    Assert.Empty(p.Report.ThinInputs);
                    Assert.True(p.Compute(), $"{op} {empty}: {p.Status} {p.Error}");
                    Assert.Empty(p.Report.ThinInputs);
                    bool keepsBox = empty != 2 && (op == ExactMeshBoolean.Operations.Union || (op == ExactMeshBoolean.Operations.Difference && empty == 1));
                    if (keepsBox) {
                        Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
                        Assert.Equal(8.0, MeshMeasurements.VolumeArea(p.Result, p.Result.TriangleIndices(), p.Result.GetVertex).x, 9);
                    } else {
                        Assert.Equal(0, p.Result.TriangleCount);
                        Assert.Equal(SolidBooleanResultKind.EmptyExact, p.Report.ResultKind);
                    }
                }
        }

        [Fact]
        public void EmptyInput_IsNotThin_InEveryFrame()
        {
            var box = Box();
            foreach (Similarity frame in Similarity.All()) {
                var moved = new DMesh3(box);
                foreach (int vid in moved.VertexIndices())
                    moved.SetVertex(vid, frame.Apply(moved.GetVertex(vid)));
                foreach (var op in new[] { ExactMeshBoolean.Operations.Union, ExactMeshBoolean.Operations.Intersection }) {
                    var p = Make(new DMesh3(), moved, op, SolidBooleanPipeline.ThinInputModes.Refuse);
                    p.MinThickness = frame.ApplyLength(1e-3);
                    Assert.True(p.Compute(), $"{frame.Name} {op}: {p.Status} {p.Error}");
                    Assert.Equal(op == ExactMeshBoolean.Operations.Union ? 12 : 0, p.Result.TriangleCount);
                }
            }
        }

        [Fact]
        public void ThinInputBesideAnEmptyOne_IsStillNamed()
        {
            var refuse = Make(new DMesh3(), Plate(), ExactMeshBoolean.Operations.Union, SolidBooleanPipeline.ThinInputModes.Refuse);
            Assert.False(refuse.Compute());
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.ThinInput, refuse.Status);
            Assert.Equal(1, Assert.Single(refuse.Report.ThinInputs).Index);

            var treat = Make(new DMesh3(), Plate(), ExactMeshBoolean.Operations.Union, SolidBooleanPipeline.ThinInputModes.TreatAsEmpty);
            treat.Verification = SolidBooleanPipeline.VerificationModes.None;
            Assert.True(treat.Compute(), treat.Error);
            Assert.Equal(1, Assert.Single(treat.Report.ThinInputs).Index);
            Assert.Equal(SolidBooleanResultKind.EmptyAfterRounding, treat.Report.ResultKind);
        }
    }
}
