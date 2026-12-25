using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.OpenContract
{
    public class DCurveProjectionTargetOpenContractTests
    {
        // A 1-vertex open DCurve3 has VertexCount == 1 (Start == End == Curve[0]),
        // yet DCurveProjectionTarget.Project silently returns vPoint unchanged because
        // NStop = (Curve.Closed) ? N : N - 1 evaluates to 0.
        // Contrast: the identical 1-vertex curve with Closed = true (and a 2-vertex open
        // curve with duplicate vertices (P, P)) projects to P, while DCurve3.SegmentCount == 0
        // and DCurve3.DistanceSquared return no segments / double.MaxValue. No documentation on
        // DCurveProjectionTarget or IProjectionTarget settles whether a 1-vertex open curve
        // should project to Curve[0] or act as a no-op fallback.
        [Fact]
        public void Project_SingleVertexOpenCurve_SilentlyReturnsUnprojectedQueryInsteadOfSoleVertex()
        {
            Vector3d onlyVertex = new Vector3d(10.0, 20.0, 30.0);
            Vector3d query = new Vector3d(0.0, 0.0, 0.0);

            DCurve3 closedSingle = new DCurve3(new[] { onlyVertex }, true);
            Assert.Equal(onlyVertex, new DCurveProjectionTarget(closedSingle).Project(query));

            DCurve3 openDuplicate = new DCurve3(new[] { onlyVertex, onlyVertex }, false);
            Assert.Equal(onlyVertex, new DCurveProjectionTarget(openDuplicate).Project(query));

            DCurve3 openSingle = new DCurve3(new[] { onlyVertex }, false);
            Vector3d projected = new DCurveProjectionTarget(openSingle).Project(query);

            Assert.Equal(onlyVertex, projected);
        }
    }
}
