using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M5_07_ProjectionNormalNonUniformScale
    {
        // The normal of a surface is perpendicular to it. The target triangle lies in the plane x + z = 0; with the scale
        // (2,1,1) from source to target, that plane is 2x + z = 0 in source space, with the normal (2,0,1) / sqrt(5).
        [Fact]
        public void ProjectNormal_IsPerpendicularToTheSurfaceInSourceSpace()
        {
            var mesh = new DMesh3();
            mesh.AppendVertex(new Vector3d(-10, -10, 10));
            mesh.AppendVertex(new Vector3d(10, -10, -10));
            mesh.AppendVertex(new Vector3d(0, 10, 0));
            mesh.AppendTriangle(0, 1, 2);
            var target = new TransformedMeshProjectionTarget(mesh, new DMeshAABBTree3(mesh, true));
            var xform = new TransformSequence();
            xform.AppendScale(new Vector3d(2, 1, 1));
            target.SetTransform(xform);
            target.Project(new Vector3d(0.1, 0, 0.1), out Vector3d normal);
            Vector3d expected = new Vector3d(2, 0, 1).Normalized;
            Assert.True(Math.Abs(normal.Dot(expected)) > 0.99999, "normal " + normal + ", expected +-" + expected);
        }
    }
}
