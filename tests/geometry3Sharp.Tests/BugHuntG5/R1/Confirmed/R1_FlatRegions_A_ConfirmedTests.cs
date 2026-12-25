using System;
using Xunit;

namespace g3.Tests.BugHuntG5.R1.Confirmed
{
    public class R1_FlatRegions_A_ConfirmedTests
    {
        [Fact]
        public void Covers_CollinearSeedTriangle_DoesNotAcceptTriangleFarOutsideMesh()
        {
            DMesh3 mesh = new DMesh3();
            int va = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int vb = mesh.AppendVertex(new Vector3d(0.008, 0.015625, 0.0056));
            int vc = mesh.AppendVertex(new Vector3d(0.024, 0.046875, 0.0168));
            int vp0 = mesh.AppendVertex(new Vector3d(-0.55, 0.0, 0.70));
            int vp1 = mesh.AppendVertex(new Vector3d(-0.25, 0.0, 0.80));
            int vp2 = mesh.AppendVertex(new Vector3d(0.50, 0.0, -0.70));

            mesh.AppendTriangle(va, vb, vc);
            mesh.AppendTriangle(vb, va, vp0);
            mesh.AppendTriangle(vc, vb, vp1);
            mesh.AppendTriangle(va, vc, vp2);
            mesh.AppendTriangle(vb, vp0, vp1);

            double step = 4.0;
            int[,] grid = new int[7, 7];
            for (int ix = 0; ix < 7; ++ix) {
                for (int iz = 0; iz < 7; ++iz) {
                    if (ix == 1 && iz == 3) {
                        grid[ix, iz] = -1;
                        continue;
                    }
                    grid[ix, iz] = mesh.AppendVertex(new Vector3d((ix - 1) * step, 0.0, (iz - 3) * step));
                }
            }

            for (int ix = 0; ix < 6; ++ix) {
                for (int iz = 0; iz < 6; ++iz) {
                    if (ix >= 0 && ix <= 1 && iz >= 2 && iz <= 3)
                        continue;
                    int v00 = grid[ix, iz];
                    int v10 = grid[ix + 1, iz];
                    int v11 = grid[ix + 1, iz + 1];
                    int v01 = grid[ix, iz + 1];
                    mesh.AppendTriangle(v00, v01, v10);
                    mesh.AppendTriangle(v10, v01, v11);
                }
            }

            int g02 = grid[0, 2];
            int g03 = grid[0, 3];
            int g04 = grid[0, 4];
            int g14 = grid[1, 4];
            int g24 = grid[2, 4];
            int g23 = grid[2, 3];
            int g22 = grid[2, 2];
            int g12 = grid[1, 2];

            mesh.AppendTriangle(vp0, va, g03);
            mesh.AppendTriangle(va, g02, g03);
            mesh.AppendTriangle(va, vp2, g02);
            mesh.AppendTriangle(vp2, g12, g02);
            mesh.AppendTriangle(vp2, g22, g12);
            mesh.AppendTriangle(vp2, g23, g22);
            mesh.AppendTriangle(vp2, vc, g23);
            mesh.AppendTriangle(vc, g24, g23);
            mesh.AppendTriangle(vc, vp1, g24);
            mesh.AppendTriangle(vp1, g14, g24);
            mesh.AppendTriangle(vp1, vp0, g14);
            mesh.AppendTriangle(vp0, g04, g14);
            mesh.AppendTriangle(vp0, g03, g04);

            double eps = 1.0;
            FlatRegions flat = FlatRegions.For(mesh, eps);
            DMeshAABBTree3 tree = new DMeshAABBTree3(mesh, true);

            Vector3d qa = new Vector3d(-5.10, 0.90, -12.75);
            Vector3d qb = new Vector3d(12.60, 0.90, 2.00);
            Vector3d qc = new Vector3d(12.00, 0.90, 6.25);
            Vector3d centroid = (qa + qb + qc) / 3.0;

            double centDistSqr;
            int near = tree.FindNearestTriangle(centroid, out centDistSqr);
            double qaDistSqr;
            tree.FindNearestTriangle(qa, out qaDistSqr);

            Assert.True(Math.Sqrt(centDistSqr) <= eps);
            Assert.True(Math.Sqrt(qaDistSqr) > 1.5 * eps);
            Assert.False(flat.Covers(qa, qb, qc, near, eps));
        }

        [Fact]
        public void Covers_CollinearBoundaryTriangle_DoesNotAcceptTriangleOutsideMesh()
        {
            DMesh3 mesh = new DMesh3();
            int[,] grid = new int[7, 7];
            for (int ix = 0; ix < 7; ++ix) {
                for (int iy = 0; iy < 7; ++iy) {
                    grid[ix, iy] = mesh.AppendVertex(new Vector3d(ix - 5, iy - 5, 0.0));
                }
            }

            mesh.AppendTriangle(grid[5, 5], grid[6, 5], grid[5, 6]);
            mesh.AppendTriangle(grid[6, 5], grid[6, 6], grid[5, 6]);
            for (int ix = 0; ix < 6; ++ix) {
                for (int iy = 0; iy < 6; ++iy) {
                    if (ix == 5 && iy == 5)
                        continue;
                    int v00 = grid[ix, iy];
                    int v10 = grid[ix + 1, iy];
                    int v11 = grid[ix + 1, iy + 1];
                    int v01 = grid[ix, iy + 1];
                    mesh.AppendTriangle(v00, v10, v11);
                    mesh.AppendTriangle(v00, v11, v01);
                }
            }

            int va = grid[6, 5];
            double dx = 1.2;
            double dy = 1.2;
            int vb = mesh.AppendVertex(new Vector3d(1.0 + dx, dy, 0.0));
            int vc = mesh.AppendVertex(new Vector3d(1.0 + 3.0 * dx, 3.0 * dy, 0.0));
            mesh.AppendTriangle(va, grid[6, 4], vb);
            int collinearTid = mesh.AppendTriangle(va, vb, vc);

            double eps = 1.0;
            FlatRegions flat = FlatRegions.For(mesh, eps);
            DMeshAABBTree3 tree = new DMeshAABBTree3(mesh, true);

            double px = 1.0 + 3.5 * dx;
            double py = 3.5 * dy;
            Vector3d qa = new Vector3d(px - 0.5, py - 0.5, 0.0);
            Vector3d qb = new Vector3d(px + 1.0, py, 0.0);
            Vector3d qc = new Vector3d(px - 0.5, py + 0.5, 0.0);
            Vector3d centroid = (qa + qb + qc) / 3.0;

            double centDistSqr;
            int near = tree.FindNearestTriangle(centroid, out centDistSqr);
            double qbDistSqr;
            tree.FindNearestTriangle(qb, out qbDistSqr);

            Assert.Equal(collinearTid, near);
            Assert.True(Math.Sqrt(centDistSqr) <= eps);
            Assert.True(Math.Sqrt(qbDistSqr) > 1.5 * eps);
            Assert.False(flat.Covers(qa, qb, qc, near, eps));
        }
    }
}
