using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.R2
{
    public class R2_PolyhedraWinding_Tests
    {
        static void AppendLPrism(DMesh3 mesh, double x0, double x1, double y0, double y1, double z0, double z1, bool notchHighX, double cosA = 1.0, double sinA = 0.0)
        {
            double xm = 0.5 * (x0 + x1);
            double ym = 0.5 * (y0 + y1);
            double[] px;
            double[] py;
            int[,] bot;
            if (notchHighX) {
                px = new double[] { x0, x1, x1, xm, xm, x0 };
                py = new double[] { y0, y0, ym, ym, y1, y1 };
                bot = new int[,] { { 0, 2, 1 }, { 0, 3, 2 }, { 0, 4, 3 }, { 0, 5, 4 } };
            } else {
                px = new double[] { x0, x1, x1, xm, xm, x0 };
                py = new double[] { y0, y0, y1, y1, ym, ym };
                bot = new int[,] { { 1, 0, 5 }, { 1, 5, 4 }, { 1, 4, 3 }, { 1, 3, 2 } };
            }

            int[] v = new int[12];
            for (int i = 0; i < 6; ++i) {
                double rx = cosA * px[i] - sinA * py[i];
                double ry = sinA * px[i] + cosA * py[i];
                v[i] = mesh.AppendVertex(new Vector3d(rx, ry, z0));
                v[i + 6] = mesh.AppendVertex(new Vector3d(rx, ry, z1));
            }

            for (int i = 0; i < 4; ++i) {
                mesh.AppendTriangle(v[bot[i, 0]], v[bot[i, 1]], v[bot[i, 2]]);
                mesh.AppendTriangle(v[bot[i, 0] + 6], v[bot[i, 2] + 6], v[bot[i, 1] + 6]);
            }

            for (int k = 0; k < 6; ++k) {
                int kn = (k + 1) % 6;
                mesh.AppendTriangle(v[k], v[kn], v[kn + 6]);
                mesh.AppendTriangle(v[k], v[kn + 6], v[k + 6]);
            }
        }

        static void AppendBox(DMesh3 mesh, double x0, double x1, double y0, double y1, double z0, double z1, bool invert)
        {
            int[] v = new int[] {
                mesh.AppendVertex(new Vector3d(x0, y0, z0)),
                mesh.AppendVertex(new Vector3d(x1, y0, z0)),
                mesh.AppendVertex(new Vector3d(x1, y1, z0)),
                mesh.AppendVertex(new Vector3d(x0, y1, z0)),
                mesh.AppendVertex(new Vector3d(x0, y0, z1)),
                mesh.AppendVertex(new Vector3d(x1, y0, z1)),
                mesh.AppendVertex(new Vector3d(x1, y1, z1)),
                mesh.AppendVertex(new Vector3d(x0, y1, z1))
            };
            int[,] tris = new int[,] {
                { 0, 2, 1 }, { 0, 3, 2 },
                { 4, 5, 6 }, { 4, 6, 7 },
                { 0, 1, 5 }, { 0, 5, 4 },
                { 2, 3, 7 }, { 2, 7, 6 },
                { 0, 4, 7 }, { 0, 7, 3 },
                { 1, 2, 6 }, { 1, 6, 5 }
            };
            for (int i = 0; i < 12; ++i) {
                if (invert)
                    mesh.AppendTriangle(v[tris[i, 0]], v[tris[i, 2]], v[tris[i, 1]]);
                else
                    mesh.AppendTriangle(v[tris[i, 0]], v[tris[i, 1]], v[tris[i, 2]]);
            }
        }

        [Fact]
        public void NonConvexPrismAtLargeCoordinates_NotchReportedInside()
        {
            var mesh = new DMesh3();
            double ox = 1e7 - 0.005;
            double s = 0.005;
            AppendLPrism(mesh, ox, 1e7, 0.0, s, 0.0, s, true);

            var pw = new PolyhedraWinding(mesh);
            Vector3d notchCenter = new Vector3d(ox + 0.75 * s, 0.75 * s, 0.5 * s);
            Assert.False(pw.Contains(notchCenter));
        }

        [Fact]
        public void ConvexTetrahedronAtLargeCoordinates_PointOutsideSlantedFaceReportedInside()
        {
            var mesh = new DMesh3();
            double ox = 1e7 - 1.0;
            int v0 = mesh.AppendVertex(new Vector3d(ox, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(1e7, 0.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(ox, 1.0, 0.0));
            int v3 = mesh.AppendVertex(new Vector3d(ox, 0.0, 1.0));
            mesh.AppendTriangle(v0, v2, v1);
            mesh.AppendTriangle(v0, v1, v3);
            mesh.AppendTriangle(v0, v3, v2);
            mesh.AppendTriangle(v1, v2, v3);

            var pw = new PolyhedraWinding(mesh);
            Vector3d outside = new Vector3d(ox + 0.34, 0.34, 0.34);
            Assert.False(pw.Contains(outside));
        }

        [Fact]
        public void CollapsedFlatTetrahedron_OutsidePointInPlaneReportedInside()
        {
            var mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(1.0, -1.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(0.0, 1.0, -1.0));
            int v3 = mesh.AppendVertex(new Vector3d(0.25, 0.0, -0.25));
            mesh.AppendTriangle(v0, v2, v1);
            mesh.AppendTriangle(v0, v1, v3);
            mesh.AppendTriangle(v1, v2, v3);
            mesh.AppendTriangle(v2, v0, v3);

            var pw = new PolyhedraWinding(mesh);
            Vector3d outsideInPlane = new Vector3d(0.875, -0.125, -0.75);
            Assert.False(pw.Contains(outsideInPlane));
        }

        [Fact]
        public void AdjacentNonConvexPolyhedra_SharedFaceInteriorPointReportedOutside()
        {
            var mesh = new DMesh3();
            double cosA = 0.6;
            double sinA = 0.8;
            AppendLPrism(mesh, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0, false, cosA, sinA);
            AppendLPrism(mesh, 1.0, 2.0, 0.0, 1.0, 0.0, 1.0, true, cosA, sinA);

            var pw = new PolyhedraWinding(mesh);
            Vector3d interiorOnSharedFace = new Vector3d(cosA * 1.0 - sinA * 0.4, sinA * 1.0 + cosA * 0.4, 0.65);
            Assert.True(pw.Contains(interiorOnSharedFace));
        }

        [Fact]
        public void OpenAndNonConvexPolyhedra_SharedFaceInteriorPointReportedOutside()
        {
            var mesh = new DMesh3();
            int[] a = new int[] {
                mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0)),
                mesh.AppendVertex(new Vector3d(1.0, 0.0, 0.0)),
                mesh.AppendVertex(new Vector3d(1.0, 1.0, 0.0)),
                mesh.AppendVertex(new Vector3d(0.0, 1.0, 0.0)),
                mesh.AppendVertex(new Vector3d(0.0, 0.0, 1.0)),
                mesh.AppendVertex(new Vector3d(1.0, 0.0, 1.0)),
                mesh.AppendVertex(new Vector3d(1.0, 1.0, 1.0)),
                mesh.AppendVertex(new Vector3d(0.0, 1.0, 1.0))
            };
            mesh.AppendTriangle(a[0], a[2], a[1]);
            mesh.AppendTriangle(a[0], a[3], a[2]);
            mesh.AppendTriangle(a[0], a[1], a[5]);
            mesh.AppendTriangle(a[0], a[5], a[4]);
            mesh.AppendTriangle(a[0], a[4], a[7]);
            mesh.AppendTriangle(a[0], a[7], a[3]);

            int[] b = new int[] {
                mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0)),
                mesh.AppendVertex(new Vector3d(1.0, 0.0, 0.0)),
                mesh.AppendVertex(new Vector3d(1.0, 1.0, 0.0)),
                mesh.AppendVertex(new Vector3d(0.0, 1.0, 0.0)),
                mesh.AppendVertex(new Vector3d(0.0, 0.0, 1.0)),
                mesh.AppendVertex(new Vector3d(1.0, 0.0, 1.0)),
                mesh.AppendVertex(new Vector3d(1.0, 1.0, 1.0)),
                mesh.AppendVertex(new Vector3d(0.0, 1.0, 1.0))
            };
            mesh.AppendTriangle(b[4], b[5], b[6]);
            mesh.AppendTriangle(b[4], b[6], b[7]);
            mesh.AppendTriangle(b[2], b[3], b[7]);
            mesh.AppendTriangle(b[2], b[7], b[6]);
            mesh.AppendTriangle(b[1], b[2], b[6]);
            mesh.AppendTriangle(b[1], b[6], b[5]);

            AppendLPrism(mesh, 1.0, 2.0, 0.0, 1.0, 0.0, 1.0, true);

            var pw = new PolyhedraWinding(mesh);
            Vector3d interiorOnSharedFace = new Vector3d(1.0, 0.5, 0.5);
            Assert.True(pw.Contains(interiorOnSharedFace));
        }

        [Fact]
        public void DoubleWrappedConvexBipyramidWithInvertedCube_NetPositiveWindingReportedOutside()
        {
            var mesh = new DMesh3();
            Vector3d p0 = new Vector3d(1.0, 0.0, 0.0);
            Vector3d p1 = new Vector3d(-0.5, 0.875, 0.0);
            Vector3d p2 = new Vector3d(-0.5, -0.875, 0.0);
            int vN = mesh.AppendVertex(new Vector3d(0.0, 0.0, 1.0));
            int vS = mesh.AppendVertex(new Vector3d(0.0, 0.0, -1.0));
            int[] eq = new int[] {
                mesh.AppendVertex(p0),
                mesh.AppendVertex(p1),
                mesh.AppendVertex(p2),
                mesh.AppendVertex(p0),
                mesh.AppendVertex(p1),
                mesh.AppendVertex(p2)
            };
            for (int k = 0; k < 6; ++k) {
                int kn = (k + 1) % 6;
                mesh.AppendTriangle(vN, eq[k], eq[kn]);
                mesh.AppendTriangle(vS, eq[kn], eq[k]);
            }

            AppendBox(mesh, -2.0, 2.0, -2.0, 2.0, -2.0, 2.0, true);

            var pw = new PolyhedraWinding(mesh);
            Assert.True(pw.Contains(Vector3d.Zero));
        }
    }
}
