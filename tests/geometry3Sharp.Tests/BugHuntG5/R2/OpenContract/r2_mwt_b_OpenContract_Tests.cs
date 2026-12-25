using System;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntG5.R2
{
    public class R2_MeshWallThickness_B_Tests_OpenContract
    {
        static void AppendBox(DMesh3 mesh, double ox, double oy, double oz, double sx, double sy, double sz)
        {
            int[] v = new int[8];
            int idx = 0;
            for (int dx = 0; dx < 2; ++dx)
                for (int dy = 0; dy < 2; ++dy)
                    for (int dz = 0; dz < 2; ++dz)
                        v[idx++] = mesh.AppendVertex(new Vector3d(ox + dx * sx, oy + dy * sy, oz + dz * sz));
            int[,] tris = new int[,] {
                { 0, 3, 2 }, { 0, 1, 3 },
                { 4, 7, 5 }, { 4, 6, 7 },
                { 0, 5, 1 }, { 0, 4, 5 },
                { 2, 7, 6 }, { 2, 3, 7 },
                { 0, 6, 4 }, { 0, 2, 6 },
                { 1, 7, 3 }, { 1, 5, 7 }
            };
            for (int i = 0; i < 12; ++i)
                mesh.AppendTriangle(v[tris[i, 0]], v[tris[i, 1]], v[tris[i, 2]]);
        }

        static DMesh3 BuildBox(double ox, double oy, double oz, double sx, double sy, double sz)
        {
            var mesh = new DMesh3();
            AppendBox(mesh, ox, oy, oz, sx, sy, sz);
            return mesh;
        }

        static DMesh3 BuildLBlock()
        {
            var mesh = new DMesh3();
            double[,] poly = new double[,] {
                { -10.0, 0.0 },
                { 1.0, 0.0 },
                { 1.0, 1.0 },
                { 10.0, 1.0 },
                { 10.0, 10.0 },
                { -10.0, 10.0 }
            };
            int n = 6;
            int[] front = new int[n];
            int[] back = new int[n];
            for (int i = 0; i < n; ++i) {
                front[i] = mesh.AppendVertex(new Vector3d(poly[i, 0], -10.0, poly[i, 1]));
                back[i] = mesh.AppendVertex(new Vector3d(poly[i, 0], 10.0, poly[i, 1]));
            }
            mesh.AppendTriangle(front[2], front[5], front[0]);
            mesh.AppendTriangle(front[2], front[0], front[1]);
            mesh.AppendTriangle(front[2], front[3], front[4]);
            mesh.AppendTriangle(front[2], front[4], front[5]);
            mesh.AppendTriangle(back[2], back[0], back[5]);
            mesh.AppendTriangle(back[2], back[1], back[0]);
            mesh.AppendTriangle(back[2], back[4], back[3]);
            mesh.AppendTriangle(back[2], back[5], back[4]);
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                mesh.AppendTriangle(front[j], front[i], back[i]);
                mesh.AppendTriangle(front[j], back[i], back[j]);
            }
            return mesh;
        }





        [Fact]
        public void ThicknessAt_ZeroNormal_ShapeDiameterReturnsNaN()
        {
            DMesh3 mesh = BuildBox(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
            var wt = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.ShapeDiameter };
            double t = wt.ThicknessAt(new Vector3d(0.0, 0.5, 0.5), Vector3d.Zero);
            Assert.True(double.IsNaN(t));
        }

    }
}
