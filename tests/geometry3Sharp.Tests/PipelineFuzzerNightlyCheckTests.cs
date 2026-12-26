using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Two verdicts of the fuzzer's steps that the nightly run turned red on without a silent fault (#4106, #4201). </summary>
    public class PipelineFuzzerNightlyCheckTests
    {
        const string Crossing = "output failed world-coordinate cleanliness verification: self-intersections (gs.MeshOffset is an alternative)";

        [Fact]
        public void RecordedChain_UncleanBeforeTheStlStep_Passes()
        {
            var chain = PipelineChain.Parse("box 1 0 | QuadRemesh 377906 | AlphaWrap 452285 | FarOffset 239404 | NearDegenerateSolidBoolean 90175 | SimilarityTransform 15733 | IoRoundTrip 865886");
            PipelineFailure f = PipelineFuzzer.Run(chain, new PipelineOptions { InvarianceRate = 0 });
            Assert.True(f == null, f?.ToString());
        }

        static FuzzStepResult Judge(MeshMiteredOffset.OffsetStatus status, bool ok, DMesh3 result = null, string error = null, bool roundingClean = true, int contacts = 0)
            => MiteredOffsetStep.Judge(MeshMiteredOffset.OffsetModes.Outward, true, status, ok, roundingClean, contacts, result, error);

        [Fact]
        public void MiteredOffset_OnlyTheReportedCrossingIsSkipped()
        {
            FuzzStepResult r = Judge(MeshMiteredOffset.OffsetStatus.Failed, false, error: Crossing);
            Assert.True(r.Skipped && r.Error == null);
            foreach (string other in new[] { null, "boolean failed",
                "output failed world-coordinate cleanliness verification: non-manifold edges",
                "output failed world-coordinate cleanliness verification: rounding repair left defects",
                "output failed cleanliness verification: self-intersections" })
                Assert.NotNull(Judge(MeshMiteredOffset.OffsetStatus.Failed, false, error: other).Error);
            Assert.NotNull(Judge(MeshMiteredOffset.OffsetStatus.Failed, true, error: Crossing).Error);       // (refused, but Compute() true)
        }

        [Fact]
        public void MiteredOffset_AWrongResultWithoutAMarkStaysRed()
        {
            DMesh3 box = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();
            DMesh3 crossing = new DMesh3(box);
            MeshEditor.Append(crossing, new TrivialBox3Generator() { Box = new Box3d(Vector3d.One, Vector3d.One) }.Generate().MakeDMesh());

            // Success that crosses itself: the step passes it on as a solid and the harness finds it
            FuzzStepResult r = Judge(MeshMiteredOffset.OffsetStatus.Success, true, crossing);
            Assert.Null(r.Error);
            Assert.StartsWith("clean:", PipelineFuzzer.ContractError(box, r, r.Mesh));

            // the same with a contact reported: no solid for the harness, so the step itself has to find it. Boxes that only touch pass
            Assert.NotNull(Judge(MeshMiteredOffset.OffsetStatus.Success, true, crossing, contacts: 1).Error);
            DMesh3 touching = new DMesh3(box);
            MeshEditor.Append(touching, new TrivialBox3Generator() { Box = new Box3d(new Vector3d(2, 2, 2), Vector3d.One) }.Generate().MakeDMesh());
            Assert.Null(Judge(MeshMiteredOffset.OffsetStatus.Success, true, touching, contacts: 1).Error);

            DMesh3 open = new DMesh3(box);
            open.RemoveTriangle(0);
            Assert.NotNull(Judge(MeshMiteredOffset.OffsetStatus.Success, true, open).Error);
            Assert.NotNull(Judge(MeshMiteredOffset.OffsetStatus.Success, true, box, roundingClean: false).Error);
        }
    }
}
