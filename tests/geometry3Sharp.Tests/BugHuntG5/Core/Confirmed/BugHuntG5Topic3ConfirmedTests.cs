using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG5.Core
{
    public class BugHuntG5Topic3ConfirmedTests
    {
        private static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            DMesh3 m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(x0, y0, z0));
            int v1 = m.AppendVertex(new Vector3d(x1, y0, z0));
            int v2 = m.AppendVertex(new Vector3d(x1, y1, z0));
            int v3 = m.AppendVertex(new Vector3d(x0, y1, z0));
            int v4 = m.AppendVertex(new Vector3d(x0, y0, z1));
            int v5 = m.AppendVertex(new Vector3d(x1, y0, z1));
            int v6 = m.AppendVertex(new Vector3d(x1, y1, z1));
            int v7 = m.AppendVertex(new Vector3d(x0, y1, z1));
            m.AppendTriangle(v0, v2, v1);
            m.AppendTriangle(v0, v3, v2);
            m.AppendTriangle(v4, v5, v6);
            m.AppendTriangle(v4, v6, v7);
            m.AppendTriangle(v0, v1, v5);
            m.AppendTriangle(v0, v5, v4);
            m.AppendTriangle(v2, v3, v7);
            m.AppendTriangle(v2, v7, v6);
            m.AppendTriangle(v0, v4, v7);
            m.AppendTriangle(v0, v7, v3);
            m.AppendTriangle(v1, v2, v6);
            m.AppendTriangle(v1, v6, v5);
            return m;
        }

        [Fact]
        public void PlanarHoleFiller_Fill_MergeFillBoundaryFalse_FlippedPlaneNormal_MustOrientLikeRim()
        {
            DMesh3 mesh = MakeBox(-5.0, -5.0, -5.0, 5.0, 5.0, 5.0);
            MeshPlaneCut cut = new MeshPlaneCut(mesh, Vector3d.Zero, Vector3d.AxisZ);
            Assert.True(cut.Cut());

            HashSet<int> before = new HashSet<int>(mesh.TriangleIndices());
            PlanarHoleFiller filler = new PlanarHoleFiller(cut);
            filler.MergeFillBoundary = false;
            filler.SetPlane(Vector3d.Zero, -Vector3d.AxisZ);
            bool ok = filler.Fill();

            Assert.True(ok);
            int addedCount = 0;
            foreach (int tid in mesh.TriangleIndices())
            {
                if (!before.Contains(tid))
                {
                    addedCount++;
                    Vector3d normal = mesh.GetTriNormal(tid);
                    Assert.True(normal.z > 0.99);
                }
            }
            Assert.True(addedCount > 0);
        }
    }
}
