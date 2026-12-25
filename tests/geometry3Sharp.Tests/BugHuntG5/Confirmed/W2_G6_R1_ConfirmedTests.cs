using System;
using System.Threading;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W2_G6_R1_ConfirmedTests
    {
        static DMesh3 MakeSingleTriangle(Vector3d v0, Vector3d v1, Vector3d v2)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(v0);
            int b = m.AppendVertex(v1);
            int c = m.AppendVertex(v2);
            m.AppendTriangle(a, b, c);
            return m;
        }

        static DMesh3 MakeBox(Vector3d min, Vector3d max)
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(min.x, min.y, min.z));
            int v1 = m.AppendVertex(new Vector3d(max.x, min.y, min.z));
            int v2 = m.AppendVertex(new Vector3d(max.x, max.y, min.z));
            int v3 = m.AppendVertex(new Vector3d(min.x, max.y, min.z));
            int v4 = m.AppendVertex(new Vector3d(min.x, min.y, max.z));
            int v5 = m.AppendVertex(new Vector3d(max.x, min.y, max.z));
            int v6 = m.AppendVertex(new Vector3d(max.x, max.y, max.z));
            int v7 = m.AppendVertex(new Vector3d(min.x, max.y, max.z));

            m.AppendTriangle(v0, v3, v2);
            m.AppendTriangle(v0, v2, v1);
            m.AppendTriangle(v4, v5, v6);
            m.AppendTriangle(v4, v6, v7);
            m.AppendTriangle(v0, v1, v5);
            m.AppendTriangle(v0, v5, v4);
            m.AppendTriangle(v3, v7, v6);
            m.AppendTriangle(v3, v6, v2);
            m.AppendTriangle(v0, v4, v7);
            m.AppendTriangle(v0, v7, v3);
            m.AppendTriangle(v1, v2, v6);
            m.AppendTriangle(v1, v6, v5);
            return m;
        }

        static DMesh3 MakeOctahedron()
        {
            var m = new DMesh3();
            int xp = m.AppendVertex(new Vector3d(1, 0, 0));
            int xm = m.AppendVertex(new Vector3d(-1, 0, 0));
            int yp = m.AppendVertex(new Vector3d(0, 1, 0));
            int ym = m.AppendVertex(new Vector3d(0, -1, 0));
            int zp = m.AppendVertex(new Vector3d(0, 0, 1));
            int zm = m.AppendVertex(new Vector3d(0, 0, -1));

            m.AppendTriangle(xp, yp, zp);
            m.AppendTriangle(yp, xm, zp);
            m.AppendTriangle(xm, ym, zp);
            m.AppendTriangle(ym, xp, zp);
            m.AppendTriangle(yp, xp, zm);
            m.AppendTriangle(xm, yp, zm);
            m.AppendTriangle(ym, xm, zm);
            m.AppendTriangle(xp, ym, zm);
            return m;
        }

        static DMesh3 MakeLPrism()
        {
            var m = new DMesh3();
            double[] px = { 0, 2, 2, 1, 1, 0 };
            double[] py = { 0, 0, 1, 1, 2, 2 };
            int[] b = new int[6];
            int[] t = new int[6];
            for (int i = 0; i < 6; ++i) {
                b[i] = m.AppendVertex(new Vector3d(px[i], py[i], 0));
                t[i] = m.AppendVertex(new Vector3d(px[i], py[i], 2));
            }
            m.AppendTriangle(t[0], t[1], t[2]);
            m.AppendTriangle(t[0], t[2], t[3]);
            m.AppendTriangle(t[0], t[3], t[4]);
            m.AppendTriangle(t[0], t[4], t[5]);

            m.AppendTriangle(b[0], b[2], b[1]);
            m.AppendTriangle(b[0], b[3], b[2]);
            m.AppendTriangle(b[0], b[4], b[3]);
            m.AppendTriangle(b[0], b[5], b[4]);

            for (int i = 0; i < 6; ++i) {
                int j = (i + 1) % 6;
                m.AppendTriangle(b[i], b[j], t[j]);
                m.AppendTriangle(b[i], t[j], t[i]);
            }
            return m;
        }

        static bool BruteForceRayTriangle(Vector3d o, Vector3d d, Vector3d a, Vector3d b, Vector3d c, out double t)
        {
            t = double.MaxValue;
            Vector3d e1 = b - a;
            Vector3d e2 = c - a;
            Vector3d pvec = d.Cross(e2);
            double det = e1.Dot(pvec);
            if (Math.Abs(det) < 1e-14)
                return false;
            double invDet = 1.0 / det;
            Vector3d tvec = o - a;
            double u = tvec.Dot(pvec) * invDet;
            if (u < 0.0 || u > 1.0)
                return false;
            Vector3d qvec = tvec.Cross(e1);
            double v = d.Dot(qvec) * invDet;
            if (v < 0.0 || u + v > 1.0)
                return false;
            double hitT = e2.Dot(qvec) * invDet;
            if (hitT < 0.0)
                return false;
            t = hitT;
            return true;
        }

        static Vector3d BruteForceClosestPointOnTriangle(Vector3d p, Vector3d a, Vector3d b, Vector3d c)
        {
            Vector3d ab = b - a;
            Vector3d ac = c - a;
            Vector3d ap = p - a;
            double d1 = ab.Dot(ap);
            double d2 = ac.Dot(ap);
            if (d1 <= 0.0 && d2 <= 0.0) return a;

            Vector3d bp = p - b;
            double d3 = ab.Dot(bp);
            double d4 = ac.Dot(bp);
            if (d3 >= 0.0 && d4 <= d3) return b;

            double vc = d1 * d4 - d3 * d2;
            if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
                double denom = d1 - d3;
                double v = denom > 0.0 ? d1 / denom : 0.0;
                return a + v * ab;
            }

            Vector3d cp = p - c;
            double d5 = ab.Dot(cp);
            double d6 = ac.Dot(cp);
            if (d6 >= 0.0 && d5 <= d6) return c;

            double vb = d5 * d2 - d1 * d6;
            if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
                double denom = d2 - d6;
                double w = denom > 0.0 ? d2 / denom : 0.0;
                return a + w * ac;
            }

            double va = d3 * d6 - d5 * d4;
            if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
                double denom = (d4 - d3) + (d5 - d6);
                double w = denom > 0.0 ? (d4 - d3) / denom : 0.0;
                return b + w * (c - b);
            }

            double sum = va + vb + vc;
            if (sum <= 0.0) {
                Vector3d best = a;
                double bestD2 = p.DistanceSquared(a);
                Vector3d[] ends = { a, b, c };
                for (int k = 0; k < 3; ++k) {
                    Vector3d s0 = ends[k], s1 = ends[(k + 1) % 3];
                    Vector3d seg = s1 - s0;
                    double l2 = seg.LengthSquared;
                    double frac = l2 > 0.0 ? (p - s0).Dot(seg) / l2 : 0.0;
                    if (frac < 0.0) frac = 0.0;
                    if (frac > 1.0) frac = 1.0;
                    Vector3d q = s0 + frac * seg;
                    double d2q = p.DistanceSquared(q);
                    if (d2q < bestD2) { bestD2 = d2q; best = q; }
                }
                return best;
            }
            double inv = 1.0 / sum;
            double v1 = vb * inv;
            double w1 = vc * inv;
            return a + ab * v1 + ac * w1;
        }

        [Fact]
        public void NearestPointBatch_LargeTriangle_DistanceMatchesClosestPointAndMaxDistance()
        {
            double side = 536870912.0;
            double q = 134217728.0;
            DMesh3 mesh = MakeSingleTriangle(new Vector3d(0, 0, 0), new Vector3d(side, 0, 0), new Vector3d(0, side, 0));
            var tree = new DMeshAABBTree3(mesh, autoBuild: true);

            Vector3d pNear = new Vector3d(q, q, 1.5);
            Vector3d pFar = new Vector3d(q, q, 2.1);
            Vector3d[] pts = { pNear, pFar };
            var res = new NearestPointResult[2];
            var st = new PointStatus[2];

            Assert.Equal(BatchStatus.Ok, MeshBatchQueries.NearestPointBatch(tree, pts, res, st));
            Assert.Equal(PointStatus.Ok, st[0]);
            Assert.Equal(PointStatus.Ok, st[1]);
            Assert.Equal(0, res[0].Triangle);
            Assert.Equal(0, res[1].Triangle);
            Assert.InRange(Math.Abs(res[0].Distance - 1.5), 0.0, 1e-6);
            Assert.InRange(Math.Abs(res[0].Distance - pNear.Distance(res[0].Point)), 0.0, 1e-6);
            Assert.InRange(Math.Abs(res[1].Distance - 2.1), 0.0, 1e-6);
            Assert.InRange(Math.Abs(res[1].Distance - pFar.Distance(res[1].Point)), 0.0, 1e-6);

            var bounded1 = new NearestPointResult[1];
            Assert.Equal(BatchStatus.Ok, MeshBatchQueries.NearestPointBatch(
                tree, new[] { pNear }, bounded1, null, new BatchOptions { MaxDistance = 1.0 }));
            Assert.Equal(DMesh3.InvalidID, bounded1[0].Triangle);
            Assert.Equal(double.MaxValue, bounded1[0].Distance);

            var bounded2 = new NearestPointResult[1];
            Assert.Equal(BatchStatus.Ok, MeshBatchQueries.NearestPointBatch(
                tree, new[] { pFar }, bounded2, null, new BatchOptions { MaxDistance = 2.5 }));
            Assert.Equal(0, bounded2[0].Triangle);
            Assert.InRange(Math.Abs(bounded2[0].Distance - 2.1), 0.0, 1e-6);
        }

        [Fact]
        public void NearestPointBatch_LargeParallelTriangles_SelectsTrueNearestTriangle()
        {
            double side = 536870912.0;
            double q = 134217728.0;
            var mesh = new DMesh3();
            int a0 = mesh.AppendVertex(new Vector3d(0, 0, 1.5));
            int b0 = mesh.AppendVertex(new Vector3d(side, 0, 1.5));
            int c0 = mesh.AppendVertex(new Vector3d(0, side, 1.5));
            mesh.AppendTriangle(a0, b0, c0);

            int a1 = mesh.AppendVertex(new Vector3d(0, 0, 0.0));
            int b1 = mesh.AppendVertex(new Vector3d(side, 0, 0.0));
            int c1 = mesh.AppendVertex(new Vector3d(0, side, 0.0));
            mesh.AppendTriangle(a1, b1, c1);

            var tree = new DMeshAABBTree3(mesh, autoBuild: true);
            Vector3d p = new Vector3d(q, q, 0.0);
            var res = new NearestPointResult[1];

            Assert.Equal(BatchStatus.Ok, MeshBatchQueries.NearestPointBatch(tree, new[] { p }, res));
            Assert.Equal(1, res[0].Triangle);
            Assert.InRange(res[0].Distance, 0.0, 1e-6);
            Assert.InRange(p.Distance(res[0].Point), 0.0, 1e-6);
        }

        [Fact]
        public void NearestPointBatch_UnitTriangle_PointOnSurfaceWithinTinyMaxDistance()
        {
            Vector3d v0 = new Vector3d(0, 0, 0);
            Vector3d v1 = new Vector3d(1, 0, 0);
            Vector3d v2 = new Vector3d(0.3, 1, 0);
            DMesh3 mesh = MakeSingleTriangle(v0, v1, v2);
            var tree = new DMeshAABBTree3(mesh, autoBuild: true);

            const int count = 20;
            var pts = new Vector3d[count];
            for (int k = 0; k < count; ++k) {
                double u = (k + 1) / 37.0;
                double v = (k + 2) / 53.0;
                pts[k] = (1.0 - u - v) * v0 + u * v1 + v * v2;
            }
            var res = new NearestPointResult[count];
            var st = new PointStatus[count];
            var opts = new BatchOptions { MaxDistance = 1e-9, Parallel = false, SortForCoherence = false };

            Assert.Equal(BatchStatus.Ok, MeshBatchQueries.NearestPointBatch(tree, pts, res, st, opts));
            for (int k = 0; k < count; ++k) {
                Assert.Equal(PointStatus.Ok, st[k]);
                Assert.Equal(0, res[k].Triangle);
                Assert.InRange(res[k].Distance, 0.0, 1e-9);
                Assert.InRange(pts[k].Distance(res[k].Point), 0.0, 1e-12);
            }
        }

        [Fact]
        public void NearestPointBatch_SkinnySliverTriangle_InteriorPointZeroDistance()
        {
            Vector3d v0 = new Vector3d(0, 0, 0);
            Vector3d v1 = new Vector3d(1e6, 0, 0);
            Vector3d v2 = new Vector3d(1e6, 0.5, 0);
            DMesh3 mesh = MakeSingleTriangle(v0, v1, v2);
            var tree = new DMeshAABBTree3(mesh, autoBuild: true);

            Vector3d p = 0.5 * v0 + 0.25 * v1 + 0.25 * v2;
            var res = new NearestPointResult[1];
            Assert.Equal(BatchStatus.Ok, MeshBatchQueries.NearestPointBatch(tree, new[] { p }, res));
            Assert.Equal(0, res[0].Triangle);
            Assert.InRange(res[0].Distance, 0.0, 1e-6);
            Assert.InRange(p.Distance(res[0].Point), 0.0, 1e-6);
            Assert.InRange(Math.Abs(res[0].Bary.z - 0.25), 0.0, 1e-6);

            var bounded = new NearestPointResult[1];
            Assert.Equal(BatchStatus.Ok, MeshBatchQueries.NearestPointBatch(
                tree, new[] { p }, bounded, null, new BatchOptions { MaxDistance = 0.05 }));
            Assert.Equal(0, bounded[0].Triangle);
        }
    }
}
