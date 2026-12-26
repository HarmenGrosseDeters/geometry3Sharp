using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG5.Core.OpenContract
{
    public class BugHuntG5Topic3OpenContractTests
    {
        private static DMesh3 MakeOpenFrustum(double rBot, double rTop, double zBot, double zTop, int slices)
        {
            DMesh3 m = new DMesh3();
            int botCenter = m.AppendVertex(new Vector3d(0.0, 0.0, zBot));
            int[] botRing = new int[slices];
            int[] topRing = new int[slices];
            for (int i = 0; i < slices; ++i)
            {
                double ang = 2.0 * Math.PI * i / slices;
                double c = Math.Cos(ang);
                double s = Math.Sin(ang);
                botRing[i] = m.AppendVertex(new Vector3d(rBot * c, rBot * s, zBot));
                topRing[i] = m.AppendVertex(new Vector3d(rTop * c, rTop * s, zTop));
            }
            for (int i = 0; i < slices; ++i)
            {
                int j = (i + 1) % slices;
                m.AppendTriangle(botCenter, botRing[j], botRing[i]);
                m.AppendTriangle(botRing[i], botRing[j], topRing[j]);
                m.AppendTriangle(botRing[i], topRing[j], topRing[i]);
            }
            return m;
        }

        private static double SignedVolume(DMesh3 m)
        {
            double vol = 0.0;
            foreach (int tid in m.TriangleIndices())
            {
                Index3i t = m.GetTriangle(tid);
                Vector3d a = m.GetVertex(t.a);
                Vector3d b = m.GetVertex(t.b);
                Vector3d c = m.GetVertex(t.c);
                vol += a.Dot(b.Cross(c));
            }
            return vol / 6.0;
        }

        [Fact]
        public void MeshLoopClosure_Close_OpenFrustumToPlaneBehindBase_MustNotReturnTrueInsideOut()
        {
            DMesh3 mesh = MakeOpenFrustum(2.0, 5.0, -5.0, 0.0, 24);
            MeshBoundaryLoops loops = new MeshBoundaryLoops(mesh);
            Assert.Equal(1, loops.Count);

            MeshLoopClosure closure = new MeshLoopClosure(mesh, loops[0]);
            closure.FlatClosePlane = new Frame3f(new Vector3f(0.0f, 0.0f, -6.0f), Vector3f.AxisZ, 1);
            bool ok = closure.Close();

            if (ok)
            {
                Assert.True(mesh.IsClosed());
                Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh));
                Assert.True(SignedVolume(mesh) > 0.0);
            }
        }
    }
}
