using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG5.Core
{
    public class BugHuntG5Topic4ConfirmedTests
    {
        private static DMesh3 MakeOrdinaryBodyWithTabAndThinFlap(double scale, double tabLen, double tabThick, double gap, double flapThick)
        {
            double zTop = 0.6 * scale;
            double width = 2.0 * scale;
            int ny = 20;
            DMesh3 m = new DMesh3();
            Dictionary<string, int> vmap = new Dictionary<string, int>();
            Func<double, double, double, int> addV = delegate (double x, double y, double z)
            {
                long bx = BitConverter.DoubleToInt64Bits(x == 0.0 ? 0.0 : x);
                long by = BitConverter.DoubleToInt64Bits(y == 0.0 ? 0.0 : y);
                long bz = BitConverter.DoubleToInt64Bits(z == 0.0 ? 0.0 : z);
                string key = bx.ToString() + "," + by.ToString() + "," + bz.ToString();
                int id;
                if (!vmap.TryGetValue(key, out id))
                {
                    id = m.AppendVertex(new Vector3d(x, y, z));
                    vmap[key] = id;
                }
                return id;
            };
            Action<Vector3d, Vector3d, Vector3d, Vector3d> addQuad = delegate (Vector3d a, Vector3d b, Vector3d c, Vector3d d)
            {
                int ia = addV(a.x, a.y, a.z);
                int ib = addV(b.x, b.y, b.z);
                int ic = addV(c.x, c.y, c.z);
                int id = addV(d.x, d.y, d.z);
                m.AppendTriangle(ia, ib, ic);
                m.AppendTriangle(ia, ic, id);
            };
            Action<Vector3d, Vector3d, Vector3d> addTri = delegate (Vector3d a, Vector3d b, Vector3d c)
            {
                m.AppendTriangle(addV(a.x, a.y, a.z), addV(b.x, b.y, b.z), addV(c.x, c.y, c.z));
            };

            double[] ys = new double[ny + 1];
            for (int i = 0; i <= ny; ++i) ys[i] = (i * width) / ny;
            double[] xsA = new double[21];
            for (int i = 0; i <= 20; ++i) xsA[i] = (i * scale) / 20.0;
            double[] zsA = new double[]
            {
                0.0, tabThick,
                0.10 * scale, 0.15 * scale, 0.20 * scale, 0.25 * scale, 0.30 * scale,
                0.35 * scale, 0.40 * scale, 0.45 * scale, 0.50 * scale, 0.55 * scale, 0.60 * scale
            };
            double[] xsBot = new double[10];
            for (int i = 0; i < 10; ++i) xsBot[i] = xsA[1 + 2 * i];
            double[] xsTop = new double[19];
            for (int i = 0; i < 19; ++i) xsTop[i] = xsA[1 + i];
            double zFlapBot = zTop + gap;
            double zFlapTop = zTop + gap + flapThick;

            for (int side = 0; side < 2; ++side)
            {
                double y = side == 0 ? 0.0 : width;
                Action<Vector3d, Vector3d, Vector3d, Vector3d> q = delegate (Vector3d p00, Vector3d p10, Vector3d p11, Vector3d p01)
                {
                    if (side == 1) addQuad(p00, p01, p11, p10);
                    else addQuad(p00, p10, p11, p01);
                };
                Action<Vector3d, Vector3d, Vector3d> t = delegate (Vector3d p0, Vector3d p1, Vector3d p2)
                {
                    if (side == 1) addTri(p0, p2, p1);
                    else addTri(p0, p1, p2);
                };
                for (int ix = 0; ix < xsA.Length - 1; ++ix)
                {
                    for (int iz = 0; iz < zsA.Length - 1; ++iz)
                    {
                        q(new Vector3d(xsA[ix], y, zsA[iz]), new Vector3d(xsA[ix + 1], y, zsA[iz]),
                          new Vector3d(xsA[ix + 1], y, zsA[iz + 1]), new Vector3d(xsA[ix], y, zsA[iz + 1]));
                    }
                }
                q(new Vector3d(xsA[19], y, zTop), new Vector3d(xsA[20], y, zTop), new Vector3d(xsA[20], y, zFlapBot), new Vector3d(xsA[19], y, zFlapBot));
                q(new Vector3d(xsA[19], y, zFlapBot), new Vector3d(xsA[20], y, zFlapBot), new Vector3d(xsA[20], y, zFlapTop), new Vector3d(xsA[19], y, zFlapTop));
                for (int k = 0; k < xsBot.Length - 1; ++k)
                {
                    Vector3d b0 = new Vector3d(xsBot[k], y, zFlapBot);
                    Vector3d b1 = new Vector3d(xsBot[k + 1], y, zFlapBot);
                    Vector3d t0 = new Vector3d(xsTop[2 * k], y, zFlapTop);
                    Vector3d tm = new Vector3d(xsTop[2 * k + 1], y, zFlapTop);
                    Vector3d t1 = new Vector3d(xsTop[2 * k + 2], y, zFlapTop);
                    t(b0, b1, tm);
                    t(b0, tm, t0);
                    t(b1, t1, tm);
                }
            }

            Action<double, double, double, double, int> extrudeEdge = delegate (double x0, double z0, double x1, double z1, int skipIy)
            {
                for (int iy = 0; iy < ny; ++iy)
                {
                    if (iy == skipIy) continue;
                    addQuad(new Vector3d(x0, ys[iy], z0), new Vector3d(x0, ys[iy + 1], z0),
                            new Vector3d(x1, ys[iy + 1], z1), new Vector3d(x1, ys[iy], z1));
                }
            };

            for (int ix = 0; ix < xsA.Length - 1; ++ix) extrudeEdge(xsA[ix], 0.0, xsA[ix + 1], 0.0, -1);
            extrudeEdge(xsA[20], 0.0, xsA[20], tabThick, 10);
            for (int iz = 1; iz < zsA.Length - 1; ++iz) extrudeEdge(xsA[20], zsA[iz], xsA[20], zsA[iz + 1], -1);
            extrudeEdge(xsA[20], zTop, xsA[20], zFlapBot, -1);
            extrudeEdge(xsA[20], zFlapBot, xsA[20], zFlapTop, -1);
            extrudeEdge(xsA[20], zFlapTop, xsA[19], zFlapTop, -1);
            for (int k = xsTop.Length - 2; k >= 0; --k) extrudeEdge(xsTop[k + 1], zFlapTop, xsTop[k], zFlapTop, -1);
            extrudeEdge(xsA[1], zFlapTop, xsA[1], zFlapBot, -1);
            for (int k = 0; k < xsBot.Length - 1; ++k) extrudeEdge(xsBot[k], zFlapBot, xsBot[k + 1], zFlapBot, -1);
            extrudeEdge(xsA[19], zFlapBot, xsA[19], zTop, -1);
            for (int ix = xsA.Length - 2; ix > 0; --ix) extrudeEdge(xsA[ix], zTop, xsA[ix - 1], zTop, -1);
            for (int iz = zsA.Length - 1; iz > 0; --iz) extrudeEdge(0.0, zsA[iz], 0.0, zsA[iz - 1], -1);

            double x0t = xsA[20];
            double x1t = xsA[20] + tabLen;
            double y0t = ys[10];
            double y1t = ys[11];
            addQuad(new Vector3d(x1t, y0t, 0.0), new Vector3d(x1t, y1t, 0.0), new Vector3d(x1t, y1t, tabThick), new Vector3d(x1t, y0t, tabThick));
            addQuad(new Vector3d(x0t, y0t, 0.0), new Vector3d(x0t, y1t, 0.0), new Vector3d(x1t, y1t, 0.0), new Vector3d(x1t, y0t, 0.0));
            addQuad(new Vector3d(x0t, y0t, tabThick), new Vector3d(x1t, y0t, tabThick), new Vector3d(x1t, y1t, tabThick), new Vector3d(x0t, y1t, tabThick));
            addQuad(new Vector3d(x0t, y0t, 0.0), new Vector3d(x1t, y0t, 0.0), new Vector3d(x1t, y0t, tabThick), new Vector3d(x0t, y0t, tabThick));
            addQuad(new Vector3d(x0t, y1t, 0.0), new Vector3d(x0t, y1t, tabThick), new Vector3d(x1t, y1t, tabThick), new Vector3d(x1t, y1t, 0.0));
            return m;
        }

        [Fact]
        public void MeshOffset_MixedWindingWithThinFlap_DoesNotInvertAndSilentlyDropThickTab()
        {
            double scale = 128.0;
            double d = -2.56;
            double h = 0.64;
            double tabLen = 12.0;
            double tabThick = 2.0 * Math.Abs(d) + 0.5 * h;
            double gap = 2.304e-5;
            double flapThick = 2.304e-5;
            DMesh3 clean = MakeOrdinaryBodyWithTabAndThinFlap(scale, tabLen, tabThick, gap, flapThick);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(clean, true));

            DMesh3 mixed = new DMesh3(clean);
            int smallestTri = -1;
            double smallestArea = double.PositiveInfinity;
            foreach (int t in mixed.TriangleIndices())
            {
                double a = mixed.GetTriArea(t);
                if (a < smallestArea)
                {
                    smallestArea = a;
                    smallestTri = t;
                }
            }
            mixed.ReverseTriOrientation(smallestTri);

            MeshOffset off = new MeshOffset(mixed, d);
            bool ok = off.Compute();
            Assert.True(ok);
            Assert.Equal(MeshOffset.Status.Success, off.ResultStatus);

            Vector3d tabInterior = new Vector3d(scale + 0.7 * tabLen, 1.05 * scale, 0.5 * tabThick);
            DMeshAABBTree3 resTree = new DMeshAABBTree3(off.Result, true);
            double dsq;
            resTree.FindNearestTriangle(tabInterior, out dsq);
            double distToResult = Math.Sqrt(dsq);

            if (off.BandCertified && off.SurfaceComplete)
            {
                Assert.True(resTree.IsInside(tabInterior) || distToResult <= off.MissingBound + 1e-6);
            }
        }
    }
}
