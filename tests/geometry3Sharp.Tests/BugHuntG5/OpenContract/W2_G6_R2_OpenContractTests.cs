using System;
using System.Threading;
using g3;
using Xunit;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class W2_G6_R2_OpenContractTests
    {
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

            m.AppendTriangle(v0, v2, v1);
            m.AppendTriangle(v0, v3, v2);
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

        static DMesh3 MakeUnweldedBox(Vector3d min, Vector3d max)
        {
            DMesh3 welded = MakeBox(min, max);
            var soup = new DMesh3();
            for (int t = 0; t < welded.MaxTriangleID; ++t) {
                if (!welded.IsTriangle(t)) continue;
                Index3i tv = welded.GetTriangle(t);
                int a = soup.AppendVertex(welded.GetVertex(tv.a));
                int b = soup.AppendVertex(welded.GetVertex(tv.b));
                int c = soup.AppendVertex(welded.GetVertex(tv.c));
                soup.AppendTriangle(a, b, c);
            }
            return soup;
        }

        static DMesh3 MakeSingleTriangle(Vector3d a, Vector3d b, Vector3d c)
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(a);
            int v1 = m.AppendVertex(b);
            int v2 = m.AppendVertex(c);
            m.AppendTriangle(v0, v1, v2);
            return m;
        }

        static DMesh3 MakeOpenCup(int segments)
        {
            var m = new DMesh3();
            int vc = m.AppendVertex(new Vector3d(0, 0, 0));
            int[] vb = new int[segments];
            int[] vt = new int[segments];
            for (int k = 0; k < segments; ++k) {
                double ang = (2.0 * Math.PI * k) / segments;
                double x = Math.Cos(ang);
                double y = Math.Sin(ang);
                vb[k] = m.AppendVertex(new Vector3d(x, y, 0.0));
                vt[k] = m.AppendVertex(new Vector3d(x, y, 1.0));
            }
            for (int k = 0; k < segments; ++k) {
                int kn = (k + 1) % segments;
                m.AppendTriangle(vc, vb[kn], vb[k]);
                m.AppendTriangle(vb[k], vb[kn], vt[kn]);
                m.AppendTriangle(vb[k], vt[kn], vt[k]);
            }
            return m;
        }

        static bool IsFiniteDouble(double v) => !double.IsNaN(v) && !double.IsInfinity(v);

        static bool RayBoxAnalytical(Ray3d ray, Vector3d min, Vector3d max, out double tHit)
        {
            double tMin = 0.0;
            double tMax = double.PositiveInfinity;
            for (int a = 0; a < 3; ++a) {
                double o = ray.Origin[a];
                double d = ray.Direction[a];
                if (d == 0.0) {
                    if (o < min[a] || o > max[a]) { tHit = double.MaxValue; return false; }
                } else {
                    double t1 = (min[a] - o) / d;
                    double t2 = (max[a] - o) / d;
                    if (t1 > t2) { double tmp = t1; t1 = t2; t2 = tmp; }
                    if (t1 > tMin) tMin = t1;
                    if (t2 < tMax) tMax = t2;
                    if (tMin > tMax) { tHit = double.MaxValue; return false; }
                }
            }
            tHit = tMin;
            return true;
        }

        [Fact]
        public void IsInsideBatch_TriangleFilterF_RespectedConsistentlyAcrossAllMethods()
        {
            DMesh3 cube = MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1));
            var tree = new DMeshAABBTree3(cube, autoBuild: true);
            tree.TriangleFilterF = tid => false;

            var points = new[] { new Vector3d(0.5, 0.5, 0.5) };
            var resCrossings = new InsideStatus[1];
            var resWinding = new InsideStatus[1];
            var resExact = new InsideStatus[1];

            Assert.Equal(BatchStatus.Ok, MeshBatchQueries.IsInsideBatch(tree, points, resCrossings, InsideMethod.Crossings));
            Assert.Equal(BatchStatus.Ok, MeshBatchQueries.IsInsideBatch(tree, points, resWinding, InsideMethod.WindingNumber));
            Assert.Equal(BatchStatus.Ok, MeshBatchQueries.IsInsideBatch(tree, points, resExact, InsideMethod.ExactWindingNumber));

            Assert.Equal(InsideStatus.Outside, resCrossings[0]);
            Assert.Equal(InsideStatus.Outside, resWinding[0]);
            Assert.Equal(InsideStatus.Outside, resExact[0]);
        }
    }
}
