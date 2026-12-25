using System;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntG5.R2
{
    public class R2_MeshWallThickness_A_Tests
    {
        static DMesh3 MakeBox(double x0, double x1, double y0, double y1, double z0, double z1)
        {
            var mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(x0, y0, z0));
            int v1 = mesh.AppendVertex(new Vector3d(x1, y0, z0));
            int v2 = mesh.AppendVertex(new Vector3d(x1, y1, z0));
            int v3 = mesh.AppendVertex(new Vector3d(x0, y1, z0));
            int v4 = mesh.AppendVertex(new Vector3d(x0, y0, z1));
            int v5 = mesh.AppendVertex(new Vector3d(x1, y0, z1));
            int v6 = mesh.AppendVertex(new Vector3d(x1, y1, z1));
            int v7 = mesh.AppendVertex(new Vector3d(x0, y1, z1));

            mesh.AppendTriangle(v0, v3, v2);
            mesh.AppendTriangle(v0, v2, v1);
            mesh.AppendTriangle(v4, v5, v6);
            mesh.AppendTriangle(v4, v6, v7);
            mesh.AppendTriangle(v0, v1, v5);
            mesh.AppendTriangle(v0, v5, v4);
            mesh.AppendTriangle(v2, v3, v7);
            mesh.AppendTriangle(v2, v7, v6);
            mesh.AppendTriangle(v3, v0, v4);
            mesh.AppendTriangle(v3, v4, v7);
            mesh.AppendTriangle(v1, v2, v6);
            mesh.AppendTriangle(v1, v6, v5);
            return mesh;
        }

        static DMesh3 MakeBoxWithBlindHole()
        {
            var mesh = new DMesh3();
            int[] o = new int[4];
            o[0] = mesh.AppendVertex(new Vector3d(-10.0, -10.0, 0.0));
            o[1] = mesh.AppendVertex(new Vector3d(-10.0, 10.0, 0.0));
            o[2] = mesh.AppendVertex(new Vector3d(10.0, 10.0, 0.0));
            o[3] = mesh.AppendVertex(new Vector3d(10.0, -10.0, 0.0));

            int[] t = new int[4];
            t[0] = mesh.AppendVertex(new Vector3d(-10.0, -10.0, 10.0));
            t[1] = mesh.AppendVertex(new Vector3d(-10.0, 10.0, 10.0));
            t[2] = mesh.AppendVertex(new Vector3d(10.0, 10.0, 10.0));
            t[3] = mesh.AppendVertex(new Vector3d(10.0, -10.0, 10.0));

            int[] h = new int[4];
            h[0] = mesh.AppendVertex(new Vector3d(0.1, -0.1, 0.0));
            h[1] = mesh.AppendVertex(new Vector3d(0.1, 0.1, 0.0));
            h[2] = mesh.AppendVertex(new Vector3d(0.3, 0.1, 0.0));
            h[3] = mesh.AppendVertex(new Vector3d(0.3, -0.1, 0.0));

            int[] c = new int[4];
            c[0] = mesh.AppendVertex(new Vector3d(0.1, -0.1, 4.0));
            c[1] = mesh.AppendVertex(new Vector3d(0.1, 0.1, 4.0));
            c[2] = mesh.AppendVertex(new Vector3d(0.3, 0.1, 4.0));
            c[3] = mesh.AppendVertex(new Vector3d(0.3, -0.1, 4.0));

            for (int k = 0; k < 4; ++k) {
                int kn = (k + 1) % 4;
                mesh.AppendTriangle(o[k], o[kn], h[kn]);
                mesh.AppendTriangle(o[k], h[kn], h[k]);
                mesh.AppendTriangle(o[kn], o[k], t[k]);
                mesh.AppendTriangle(o[kn], t[k], t[kn]);
                mesh.AppendTriangle(h[k], h[kn], c[kn]);
                mesh.AppendTriangle(h[k], c[kn], c[k]);
            }

            mesh.AppendTriangle(t[0], t[3], t[2]);
            mesh.AppendTriangle(t[0], t[2], t[1]);
            mesh.AppendTriangle(c[0], c[1], c[2]);
            mesh.AppendTriangle(c[0], c[2], c[3]);
            return mesh;
        }

        static DMesh3 MakeRightTriangularPrism()
        {
            var mesh = new DMesh3();
            int b0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int b1 = mesh.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int b2 = mesh.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            int t0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 1.0));
            int t1 = mesh.AppendVertex(new Vector3d(1.0, 0.0, 1.0));
            int t2 = mesh.AppendVertex(new Vector3d(0.0, 1.0, 1.0));

            mesh.AppendTriangle(b0, b2, b1);
            mesh.AppendTriangle(t0, t1, t2);
            mesh.AppendTriangle(b0, b1, t1);
            mesh.AppendTriangle(b0, t1, t0);
            mesh.AppendTriangle(b1, b2, t2);
            mesh.AppendTriangle(b1, t2, t1);
            mesh.AppendTriangle(b2, b0, t0);
            mesh.AppendTriangle(b2, t0, t2);
            return mesh;
        }

        [Fact]
        public void S1_InscribedSphere_BlindHoleInsideInitialCone_DoesNotOverestimateBy50x()
        {
            DMesh3 mesh = MakeBoxWithBlindHole();
            Assert.True(mesh.IsClosed());
            var wt = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.InscribedSphere };
            double d = wt.ThicknessAt(new Vector3d(0.0, 0.0, 0.0), new Vector3d(0.0, 0.0, -1.0));
            Assert.True(Math.Abs(d - 0.2) < 1e-3);
        }

        [Fact]
        public void S2_InscribedSphere_DegenerateTriangle_DoesNotCountAsWall()
        {
            DMesh3 mesh = MakeBox(0.0, 10.0, 0.0, 10.0, 0.0, 10.0);
            int d0 = mesh.AppendVertex(new Vector3d(4.0, 5.0, 6.0));
            int d1 = mesh.AppendVertex(new Vector3d(5.0, 5.0, 6.0));
            int d2 = mesh.AppendVertex(new Vector3d(6.0, 5.0, 6.0));
            mesh.AppendTriangle(d0, d1, d2);

            var wt = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.InscribedSphere };
            double d = wt.ThicknessAt(new Vector3d(5.0, 5.0, 0.0), new Vector3d(0.0, 0.0, -1.0));
            Assert.True(Math.Abs(d - 10.0) < 1e-6);
        }

        [Fact]
        public void S3_InscribedSphere_LargeMaxDistance_DoesNotCorruptThickness()
        {
            DMesh3 mesh = MakeBox(0.0, 1e-5, 0.0, 2e-6, 0.0, 1e-5);
            var wt = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.InscribedSphere, MaxDistance = 1e7 };
            double d = wt.ThicknessAt(new Vector3d(0.0, 1e-6, 5e-6), new Vector3d(-1.0, 0.0, 0.0));
            Assert.True(Math.Abs(d - 2e-6) < 1e-8);
        }


        [Fact]
        public void S5_MaxDistance_BelowEpsilonf_RejectsLongerRays()
        {
            DMesh3 mesh = MakeRightTriangularPrism();
            Assert.True(mesh.IsClosed());
            var wt = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.Ray, MaxDistance = 2e-8 };
            double d = wt.ThicknessAt(new Vector3d(1.0 - 5e-8, 0.0, 0.5), new Vector3d(0.0, -1.0, 0.0));
            Assert.True(double.IsNaN(d));
        }

        [Fact]
        public void S6_Reuse_NearToFarFromOrigin_DoesNotLeaveStaleSpatial()
        {
            DMesh3 mesh = MakeBox(0.0, 1.0, 0.0, 1.0, 0.0, 1.0);
            var wt = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.Ray };
            Assert.True(wt.Compute());
            Assert.NotNull(wt.Spatial);

            MeshTransforms.Translate(mesh, new Vector3d(1e5, 0.0, 0.0));
            Assert.True(MeshWallThickness.FarFromOrigin(mesh));
            Assert.True(wt.Compute());
            Assert.True(wt.Spatial == null || wt.Spatial.IsValid);
        }
    }
}
