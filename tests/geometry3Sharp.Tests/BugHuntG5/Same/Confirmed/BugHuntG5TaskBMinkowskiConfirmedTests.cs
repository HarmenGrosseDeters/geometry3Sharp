using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG5.Same
{
    public class BugHuntG5TaskBMinkowskiConfirmedTests
    {
        private static DMesh3 BuildOctahedron(double radius)
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(radius, 0.0, 0.0));
            int v1 = m.AppendVertex(new Vector3d(-radius, 0.0, 0.0));
            int v2 = m.AppendVertex(new Vector3d(0.0, radius, 0.0));
            int v3 = m.AppendVertex(new Vector3d(0.0, -radius, 0.0));
            int v4 = m.AppendVertex(new Vector3d(0.0, 0.0, radius));
            int v5 = m.AppendVertex(new Vector3d(0.0, 0.0, -radius));
            m.AppendTriangle(v0, v2, v4);
            m.AppendTriangle(v2, v1, v4);
            m.AppendTriangle(v1, v3, v4);
            m.AppendTriangle(v3, v0, v4);
            m.AppendTriangle(v2, v0, v5);
            m.AppendTriangle(v1, v2, v5);
            m.AppendTriangle(v3, v1, v5);
            m.AppendTriangle(v0, v3, v5);
            return m;
        }

        private static DMesh3 BuildHollowOctahedron()
        {
            DMesh3 outer = BuildOctahedron(3.0);
            DMesh3 inner = BuildOctahedron(1.5);
            inner.ReverseOrientation();
            var m = new DMesh3();
            MeshEditor.Append(m, outer);
            MeshEditor.Append(m, inner);
            return m;
        }

        private static DMesh3 BuildTetrahedron(double s)
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(s, s, s));
            int v1 = m.AppendVertex(new Vector3d(s, -s, -s));
            int v2 = m.AppendVertex(new Vector3d(-s, s, -s));
            int v3 = m.AppendVertex(new Vector3d(-s, -s, s));
            m.AppendTriangle(v0, v1, v2);
            m.AppendTriangle(v0, v3, v1);
            m.AppendTriangle(v0, v2, v3);
            m.AppendTriangle(v1, v3, v2);
            if (MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x <= 0.0)
                m.ReverseOrientation();
            return m;
        }

        private static DMesh3 RotateMesh(DMesh3 src, Quaterniond q)
        {
            var m = new DMesh3(src);
            foreach (int vid in m.VertexIndices())
                m.SetVertex(vid, q * m.GetVertex(vid));
            return m;
        }

        [Fact]
        public void ExactMeshMinkowskiSum_HollowOctahedronPlusTetrahedron_OddRotationMatchesBaseSuccess()
        {
            DMesh3 hollowOct = BuildHollowOctahedron();
            DMesh3 tet = BuildTetrahedron(0.22);

            var baseOp = new ExactMeshMinkowskiSum(hollowOct, tet) { StrictRounding = true };
            Assert.True(baseOp.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.Success, baseOp.Status);
            Assert.True(baseOp.RoundingClean);
            Assert.Equal(string.Empty, MeshRobustRepair.NotCleanReason(baseOp.Result, true));

            Quaterniond rot = Quaterniond.AxisAngleD(new Vector3d(1.0, 2.0, 3.0).Normalized, 71.9);
            DMesh3 rotHollowOct = RotateMesh(hollowOct, rot);
            DMesh3 rotTet = RotateMesh(tet, rot);

            var rotOp = new ExactMeshMinkowskiSum(rotHollowOct, rotTet) { StrictRounding = true };
            bool rotOk = rotOp.Compute();

            Assert.True(rotOk);
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.Success, rotOp.Status);
            Assert.True(rotOp.RoundingClean);
            Assert.Equal(string.Empty, MeshRobustRepair.NotCleanReason(rotOp.Result, true));
            double relVolDiff = Math.Abs(rotOp.RoundedVolume - baseOp.RoundedVolume) / baseOp.RoundedVolume;
            Assert.True(relVolDiff < 1e-4);
        }
    }
}
