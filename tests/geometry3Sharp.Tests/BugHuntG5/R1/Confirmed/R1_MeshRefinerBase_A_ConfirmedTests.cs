using Xunit;

namespace g3.Tests.BugHuntG5.R1.Confirmed
{
    public class R1_MeshRefinerBase_A_ConfirmedTests
    {
        [Fact]
        public void CanCollapseVtx_NonFixedVerticesOnDifferentTargets_AreNotCollapsed()
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(0.1, 0.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(0.05, 1.0, 0.0));
            int v3 = mesh.AppendVertex(new Vector3d(0.05, -1.0, 0.0));
            int v4 = mesh.AppendVertex(new Vector3d(-1.0, 0.0, 0.0));
            int v5 = mesh.AppendVertex(new Vector3d(1.1, 0.0, 0.0));

            mesh.AppendTriangle(v0, v1, v2);
            mesh.AppendTriangle(v1, v0, v3);
            mesh.AppendTriangle(v0, v2, v4);
            mesh.AppendTriangle(v0, v4, v3);
            mesh.AppendTriangle(v1, v5, v2);
            mesh.AppendTriangle(v1, v3, v5);

            MeshConstraints cons = new MeshConstraints();
            MeshConstraintUtil.FixAllBoundaryEdges(cons, mesh);

            IProjectionTarget target0 = new PlaneProjectionTarget { Origin = new Vector3d(0.0, 0.0, 0.0), Normal = Vector3d.AxisX };
            IProjectionTarget target1 = new PlaneProjectionTarget { Origin = new Vector3d(0.1, 0.0, 0.0), Normal = Vector3d.AxisX };

            cons.SetOrUpdateVertexConstraint(v0, new VertexConstraint { Target = target0 });
            cons.SetOrUpdateVertexConstraint(v1, new VertexConstraint { Target = target1 });

            Remesher remesher = new Remesher(mesh);
            remesher.SetExternalConstraints(cons);
            remesher.SetTargetEdgeLength(1.0);
            remesher.EnableSplits = false;
            remesher.EnableFlips = false;
            remesher.EnableSmoothing = false;
            remesher.BasicRemeshPass();

            Assert.Equal(6, mesh.TriangleCount);
            Assert.True(mesh.IsVertex(v0));
            Assert.True(mesh.IsVertex(v1));
        }
    }
}
