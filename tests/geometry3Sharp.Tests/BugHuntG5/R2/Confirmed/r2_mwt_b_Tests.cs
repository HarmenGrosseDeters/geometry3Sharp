using System;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntG5.R2
{
    public class R2_MeshWallThickness_B_Tests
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
        public void InscribedSphere_ConcaveStep_DoesNotExceedTrueInscribedBall()
        {
            DMesh3 mesh = BuildLBlock();
            var wt = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.InscribedSphere };
            double t = wt.ThicknessAt(new Vector3d(0.0, 0.0, 0.0), new Vector3d(0.0, 0.0, -1.0));
            Assert.False(double.IsNaN(t));
            Assert.True(Math.Abs(t - 2.0) < 1e-6);
        }

        [Fact]
        public void InscribedSphere_DegenerateTriangleInsideSolid_DoesNotCountAsWall()
        {
            DMesh3 mesh = BuildBox(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
            int a = mesh.AppendVertex(new Vector3d(0.4, 0.5, 0.6));
            int b = mesh.AppendVertex(new Vector3d(0.6, 0.5, 0.6));
            int c = mesh.AppendVertex(new Vector3d(0.5, 0.5, 0.6));
            mesh.AppendTriangle(a, b, c);
            var wt = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.InscribedSphere };
            double t = wt.ThicknessAt(new Vector3d(0.5, 0.5, 0.0), new Vector3d(0.0, 0.0, -1.0));
            Assert.False(double.IsNaN(t));
            Assert.True(Math.Abs(t - 1.0) < 1e-6);
        }

        [Fact]
        public void InscribedSphere_LargeMaxDistance_DoesNotAbortShrinking()
        {
            DMesh3 mesh = BuildBox(0.0, 0.0, 0.0, 1e-6, 1e-5, 1e-5);
            var wt = new MeshWallThickness(mesh) {
                Method = MeshWallThickness.Methods.InscribedSphere,
                MaxDistance = 1e7
            };
            double t = wt.ThicknessAt(new Vector3d(5e-7, 5e-6, 0.0), new Vector3d(0.0, 0.0, -1.0));
            Assert.False(double.IsNaN(t));
            Assert.True(Math.Abs(t - 1e-6) < 1e-9);
        }

        [Fact]
        public void InvertedTriangles_TwoDistantOutwardSlabs_DoesNotFlipOrYieldNaN()
        {
            var mesh = new DMesh3();
            AppendBox(mesh, 0.2, 0.2, 0.2, 50.9, 50.9, 0.1);
            AppendBox(mesh, 9999900.3, 9999900.3, 9999900.3, 50.9, 50.9, 0.1);
            bool[] flip = MeshWallThickness.InvertedTriangles(mesh);
            Assert.Null(flip);
            var wt = new MeshWallThickness(mesh) {
                Method = MeshWallThickness.Methods.Ray,
                ComputeVertices = false
            };
            Assert.True(wt.Compute());
            Assert.Equal(8, wt.Statistics.Count);
            Assert.True(Math.Abs(wt.Statistics.Min - 0.1) < 1e-4);
            Assert.True(Math.Abs(wt.Statistics.Max - 0.1) < 1e-4);
        }


        [Fact]
        public void Compute_ReuseAfterMovingMeshFarFromOrigin_DoesNotLeaveStaleSpatial()
        {
            DMesh3 mesh = BuildBox(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
            var wt = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.Ray };
            Assert.True(wt.Compute());
            Assert.NotNull(wt.Spatial);
            Assert.True(wt.Spatial.IsValid);
            MeshTransforms.Translate(mesh, new Vector3d(1000.0, 0.0, 0.0));
            Assert.True(MeshWallThickness.FarFromOrigin(mesh));
            Assert.True(wt.Compute());
            Assert.True(wt.Spatial == null || wt.Spatial.IsValid);
        }
    }
}
