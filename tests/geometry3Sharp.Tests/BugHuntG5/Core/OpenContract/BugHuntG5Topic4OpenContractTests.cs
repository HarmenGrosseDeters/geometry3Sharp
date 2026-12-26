using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG5.Core.OpenContract
{
    public class BugHuntG5Topic4OpenContractTests
    {
        private static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            DMesh3 m = new DMesh3();
            int v000 = m.AppendVertex(new Vector3d(x0, y0, z0));
            int v100 = m.AppendVertex(new Vector3d(x1, y0, z0));
            int v110 = m.AppendVertex(new Vector3d(x1, y1, z0));
            int v010 = m.AppendVertex(new Vector3d(x0, y1, z0));
            int v001 = m.AppendVertex(new Vector3d(x0, y0, z1));
            int v101 = m.AppendVertex(new Vector3d(x1, y0, z1));
            int v111 = m.AppendVertex(new Vector3d(x1, y1, z1));
            int v011 = m.AppendVertex(new Vector3d(x0, y1, z1));
            m.AppendTriangle(v000, v010, v110);
            m.AppendTriangle(v000, v110, v100);
            m.AppendTriangle(v001, v101, v111);
            m.AppendTriangle(v001, v111, v011);
            m.AppendTriangle(v000, v100, v101);
            m.AppendTriangle(v000, v101, v001);
            m.AppendTriangle(v010, v011, v111);
            m.AppendTriangle(v010, v111, v110);
            m.AppendTriangle(v000, v001, v011);
            m.AppendTriangle(v000, v011, v010);
            m.AppendTriangle(v100, v110, v111);
            m.AppendTriangle(v100, v111, v101);
            return m;
        }

        [Fact]
        public void MeshOffset_DisconnectedThinSurvivingComponent_DoesNotClaimBandCertifiedWhenDropped()
        {
            double d = -0.1;
            double h = 0.025;
            double sz = 2.0 * Math.Abs(d) + 0.015 * h;
            DMesh3 mesh = MakeBox(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
            MeshEditor.Append(mesh, MakeBox(2.0, 0.0, 0.0, 2.0 + sz, sz, sz));

            MeshOffset off = new MeshOffset(mesh, d);
            bool ok = off.Compute();
            Assert.True(ok);
            Assert.Equal(MeshOffset.Status.Success, off.ResultStatus);

            Vector3d survivingCenter = new Vector3d(2.0 + 0.5 * sz, 0.5 * sz, 0.5 * sz);
            DMeshAABBTree3 resTree = new DMeshAABBTree3(off.Result, true);
            double dsq;
            resTree.FindNearestTriangle(survivingCenter, out dsq);
            double distToResult = Math.Sqrt(dsq);

            if (off.BandCertified && off.SurfaceComplete)
            {
                Assert.True(distToResult <= off.MissingBound + 1e-6);
            }
        }
    }
}
