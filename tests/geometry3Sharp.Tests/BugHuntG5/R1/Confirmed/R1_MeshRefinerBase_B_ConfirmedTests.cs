using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.R1.Confirmed
{
    public class R1_MeshRefinerBase_B_ConfirmedTests
    {
        private sealed class ConstantXPlaneTarget : IProjectionTarget
        {
            private readonly double planeX;

            public ConstantXPlaneTarget(double x)
            {
                planeX = x;
            }

            public Vector3d Project(Vector3d vPoint, int identifier = -1)
            {
                return new Vector3d(planeX, vPoint.y, 0.0);
            }
        }

        [Fact]
        public void CanCollapseVtx_DoesNotCollapseNonFixedVerticesOnDifferentTargets()
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(0.5, 1.0, 0.0));
            int v3 = mesh.AppendVertex(new Vector3d(0.5, -1.0, 0.0));
            int v4 = mesh.AppendVertex(new Vector3d(-1.0, 0.0, 0.0));
            int v5 = mesh.AppendVertex(new Vector3d(2.0, 0.0, 0.0));

            mesh.AppendTriangle(v0, v1, v2);
            mesh.AppendTriangle(v1, v0, v3);
            mesh.AppendTriangle(v4, v0, v2);
            mesh.AppendTriangle(v0, v4, v3);
            mesh.AppendTriangle(v1, v5, v2);
            mesh.AppendTriangle(v5, v1, v3);

            MeshConstraints cons = new MeshConstraints();
            MeshConstraintUtil.FixAllBoundaryEdges(cons, mesh);

            IProjectionTarget targetA = new ConstantXPlaneTarget(0.0);
            IProjectionTarget targetB = new ConstantXPlaneTarget(1.0);
            cons.SetOrUpdateVertexConstraint(v0, new VertexConstraint { Target = targetA });
            cons.SetOrUpdateVertexConstraint(v1, new VertexConstraint { Target = targetB });

            Reducer reducer = new Reducer(mesh);
            reducer.SetExternalConstraints(cons);
            reducer.ReduceToTriangleCount(4);

            Assert.Equal(6, mesh.TriangleCount);
            Assert.True(mesh.IsVertex(v0));
            Assert.True(mesh.IsVertex(v1));
            Assert.Equal(targetA, cons.GetVertexConstraint(v0).Target);
            Assert.Equal(targetB, cons.GetVertexConstraint(v1).Target);
        }
    }
}
