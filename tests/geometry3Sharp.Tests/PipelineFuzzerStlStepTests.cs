using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The fuzzer's write-and-read step on STL: a triangle with two corners at one point can not survive a format without
    /// indices (long chain seed 1049580 of the nightly run), every other triangle has to.
    /// </summary>
    public class PipelineFuzzerStlStepTests
    {
        [Fact]
        public void RecordedChain_WithCollapsedTriangles_Passes()
        {
            var chain = PipelineChain.Parse("profile 8 58 | QuadRemesh 478455 | NearDegenerateSolidBoolean 712687 | SimilarityTransform 59444 | SimilarityTransform 945339 | IoRoundTrip 859058");
            PipelineFailure f = PipelineFuzzer.Run(chain, new PipelineOptions { InvarianceRate = 0 });
            Assert.True(f == null, f?.ToString());
        }

        [Fact]
        public void CollapsedCount_CountsTwoCornersAtOnePointOnly()
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(1, 0, 0));
            int c = m.AppendVertex(new Vector3d(0, 1, 0)), a2 = m.AppendVertex(new Vector3d(0, 0, 0));
            int d = m.AppendVertex(new Vector3d(2, 0, 0)), near = m.AppendVertex(new Vector3d(1, 1e-12, 0));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, a2, d);     // two corners at one point
            m.AppendTriangle(d, b, near);   // thin, but three points
            Assert.Equal(1, IoRoundTripStep.CollapsedCount(m));
        }

        [Fact]
        public void TriangleLoss_AllowsNothingButTheCollapsedTriangles()
        {
            // a closed tetrahedron whose edge 0-1 has a second vertex at point 0, filled by two triangles of no size
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(1, 0, 0));
            int c = m.AppendVertex(new Vector3d(0, 1, 0)), d = m.AppendVertex(new Vector3d(0, 0, 1)), a2 = m.AppendVertex(new Vector3d(0, 0, 0));
            foreach (var t in new[] { new Index3i(a, c, b), new Index3i(a2, b, d), new Index3i(a, d, c), new Index3i(b, c, d), new Index3i(a, b, a2), new Index3i(a, a2, d) })
                Assert.True(m.AppendTriangle(t) >= 0);
            Assert.True(m.IsClosed());

            var tet = new DMesh3();
            foreach (Vector3d p in new[] { m.GetVertex(a), m.GetVertex(b), m.GetVertex(c), m.GetVertex(d) }) tet.AppendVertex(p);
            foreach (var t in new[] { new Index3i(0, 2, 1), new Index3i(0, 1, 3), new Index3i(0, 3, 2), new Index3i(1, 2, 3) }) tet.AppendTriangle(t);
            Assert.Null(IoRoundTripStep.TriangleLoss("stl", m, tet));
            Assert.NotNull(IoRoundTripStep.TriangleLoss("obj", m, tet));

            var lost = new DMesh3(tet);
            lost.RemoveTriangle(3);
            Assert.NotNull(IoRoundTripStep.TriangleLoss("stl", m, lost));

            var moved = new DMesh3(tet);
            moved.SetVertex(3, new Vector3d(0, 0, 1 + 1e-12));
            Assert.NotNull(IoRoundTripStep.TriangleLoss("stl", m, moved));

            // turned, and an open mesh with a moved corner
            var turned = new DMesh3(tet);
            turned.ReverseOrientation();
            Assert.NotNull(IoRoundTripStep.TriangleLoss("stl", m, turned));
            var movedOpen = new DMesh3(moved);
            movedOpen.RemoveTriangle(0);
            var open = new DMesh3(tet);
            open.RemoveTriangle(0);
            Assert.Null(IoRoundTripStep.TriangleLoss("stl", open, new DMesh3(open, true)));
            Assert.NotNull(IoRoundTripStep.TriangleLoss("stl", open, movedOpen));
        }
    }
}
