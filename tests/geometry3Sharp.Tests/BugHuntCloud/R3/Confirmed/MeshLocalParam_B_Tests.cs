using System;
using System.Linq;
using g3;
using Xunit;

namespace g3.Tests.BugHuntCloud
{
    public class MeshLocalParam_B_Tests
    {
        static DMesh3 Plane(int cells, double h, Quaterniond q)
        {
            DMesh3 m = new DMesh3();
            for (int j = 0; j <= cells; ++j)
                for (int i = 0; i <= cells; ++i)
                    m.AppendVertex(q * new Vector3d((i - cells / 2) * h, (j - cells / 2) * h, 0));
            for (int j = 0; j < cells; ++j)
                for (int i = 0; i < cells; ++i) {
                    int a = j * (cells + 1) + i;
                    m.AppendTriangle(a, a + 1, a + cells + 2);
                    m.AppendTriangle(a, a + cells + 2, a + cells + 1);
                }
            return m;
        }

        static int Id(int cells, int i, int j)
        {
            return (j + cells / 2) * (cells + 1) + i + cells / 2;
        }

        static MeshLocalParam Param(DMesh3 m, Vector3f normal)
        {
            return new MeshLocalParam(m.MaxVertexID, v => (Vector3f)m.GetVertex(v), v => normal, v => m.VtxVerticesItr(v));
        }

        static void Run(MeshLocalParam p, DMesh3 m, int cells, Frame3f seed, float maxDist)
        {
            p.ComputeToMaxDistance(seed, new Index3i(Id(cells, 0, 0), Id(cells, 1, 0), Id(cells, 1, 1)), maxDist);
        }

        [Fact]
        public void MaxUVDistance_StoppedAtMaxGraphDistance_IsTheLargestUVLength()
        {
            const int cells = 16;
            DMesh3 m = Plane(cells, 0.125, Quaterniond.Identity);
            MeshLocalParam p = Param(m, Vector3f.AxisZ);
            Run(p, m, cells, new Frame3f(Vector3f.Zero, Vector3f.AxisZ), 0.5f);

            float largest = 0;
            p.ApplyUVs((v, uv) => { largest = Math.Max(largest, uv.Length); });
            Assert.InRange(largest, 0.49999f, 0.50001f);
            Assert.InRange(p.MaxUVDistance, 0.49999f, 0.50001f);
        }

        [Fact]
        public void MaxUVDistance_SameRunAfterReset_IsTheSame()
        {
            const int cells = 8;
            DMesh3 m = Plane(cells, 0.0625, Quaterniond.Identity);
            MeshLocalParam p = Param(m, Vector3f.AxisZ);
            Frame3f seed = new Frame3f(Vector3f.Zero, Vector3f.AxisZ);
            double exact = 0.25 * Math.Sqrt(2);

            Run(p, m, cells, seed, 100);
            Assert.InRange(p.MaxUVDistance, exact - 1e-5, exact + 1e-5);
            p.Reset();
            Run(p, m, cells, seed, 100);
            Assert.InRange(p.MaxUVDistance, exact - 1e-5, exact + 1e-5);
        }

        [Fact]
        public void GetUV_VertexBeyondMaxGraphDistance_IsInvalidUV()
        {
            const int cells = 16;
            DMesh3 m = Plane(cells, 0.125, Quaterniond.Identity);
            MeshLocalParam p = Param(m, Vector3f.AxisZ);
            Run(p, m, cells, new Frame3f(Vector3f.Zero, Vector3f.AxisZ), 0.5f);

            Assert.Equal(MeshLocalParam.InvalidUV, p.GetUV(Id(cells, 8, 8)));
            Assert.Equal(MeshLocalParam.InvalidUV, p.GetUV(Id(cells, 5, 0)));
        }

        [Theory]
        [InlineData(MeshLocalParam.UVModes.ExponentialMap)]
        [InlineData(MeshLocalParam.UVModes.ExponentialMap_UpwindAvg)]
        public void ExponentialMap_FlatMesh_IsThePlaneCoordinates(MeshLocalParam.UVModes mode)
        {
            const int cells = 40;
            string worst = "";
            double worstError = 0;
            for (int k = 1; k <= 8; ++k) {
                Quaterniond q = new Quaterniond(new Vector3d(1, 2, 3).Normalized, 10 * k);
                DMesh3 m = Plane(cells, 0.05, q);
                Vector3f n = (Vector3f)(q * Vector3d.AxisZ);
                Frame3f seed = new Frame3f(Vector3f.Zero, n);
                MeshLocalParam p = Param(m, n);
                p.UVMode = mode;
                Run(p, m, cells, seed, 100);
                Vector3d x = ((Vector3d)seed.X).Normalized, y = ((Vector3d)seed.Y).Normalized;
                foreach (int v in m.VertexIndices()) {
                    Vector3d d = m.GetVertex(v);
                    double e = (new Vector2d(d.Dot(x), d.Dot(y)) - (Vector2d)p.GetUV(v)).Length;
                    if (e > worstError) {
                        worstError = e;
                        worst = "plane turned by " + (10 * k) + " degrees, vertex " + v + ": error " + e;
                    }
                }
            }
            Assert.True(worstError < 2e-5, worst);
        }
    }
}
