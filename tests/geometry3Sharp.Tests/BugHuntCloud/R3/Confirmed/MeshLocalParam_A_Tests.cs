using System;
using g3;
using Xunit;

namespace g3.Tests.BugHuntCloud
{
    public class MeshLocalParam_A_Tests
    {
        static DMesh3 Grid(Vector3f x, Vector3f y)
        {
            var m = new DMesh3();
            for (int j = 0; j <= 10; ++j)
                for (int i = 0; i <= 10; ++i)
                    m.AppendVertex((Vector3d)(x * i + y * j));
            for (int j = 0; j < 10; ++j) {
                for (int i = 0; i < 10; ++i) {
                    int a = j * 11 + i;
                    m.AppendTriangle(a, a + 1, a + 12);
                    m.AppendTriangle(a, a + 12, a + 11);
                }
            }
            return m;
        }

        static MeshLocalParam Param(DMesh3 m, Vector3f normal)
        {
            return new MeshLocalParam(m.MaxVertexID, v => (Vector3f)m.GetVertex(v), v => normal, v => m.VtxVerticesItr(v));
        }

        [Fact]
        public void MaxUVDistance_WhenTheRadiusStopsTheSearch_IsTheLargestUVLength()
        {
            DMesh3 m = Grid(Vector3f.AxisX, Vector3f.AxisY);
            MeshLocalParam p = Param(m, Vector3f.AxisZ);
            p.ComputeToMaxDistance(new Frame3f(Vector3f.Zero, Vector3f.AxisZ), m.GetTriangle(0), 3.5f);
            Assert.InRange(p.MaxUVDistance, 3.1622f, 3.1624f);
        }

        [Fact]
        public void MaxUVDistance_AfterReset_BelongsToTheNewSeed()
        {
            DMesh3 m = Grid(0.05f * Vector3f.AxisX, 0.05f * Vector3f.AxisY);
            MeshLocalParam p = Param(m, Vector3f.AxisZ);
            p.ComputeToMaxDistance(new Frame3f(Vector3f.Zero, Vector3f.AxisZ), m.GetTriangle(0), 1000f);
            p.Reset();
            int center = 5 * 11 + 5;
            p.ComputeToMaxDistance(new Frame3f(new Vector3f(0.25f, 0.25f, 0), Vector3f.AxisZ), new Index3i(center, center + 1, center + 12), 1000f);
            Assert.InRange(p.MaxUVDistance, 0.3535f, 0.3536f);
        }

        [Fact]
        public void GetUV_OfAVertexBeyondTheRadius_IsInvalidUV()
        {
            DMesh3 m = Grid(Vector3f.AxisX, Vector3f.AxisY);
            MeshLocalParam p = Param(m, Vector3f.AxisZ);
            p.ComputeToMaxDistance(new Frame3f(Vector3f.Zero, Vector3f.AxisZ), m.GetTriangle(0), 3.5f);
            Assert.Equal(MeshLocalParam.InvalidUV, p.GetUV(10));
            Assert.Equal(MeshLocalParam.InvalidUV, p.GetUV(4));
        }

        [Fact]
        public void ExponentialMap_OfATiltedPlane_IsThePlaneItself()
        {
            Vector3f n = new Vector3f(1, 2, 3).Normalized;
            var frame = new Frame3f(Vector3f.Zero, n);
            DMesh3 m = Grid(frame.X, frame.Y);
            MeshLocalParam p = Param(m, n);
            p.UVMode = MeshLocalParam.UVModes.ExponentialMap;
            p.ComputeToMaxDistance(frame, m.GetTriangle(0), 1000f);
            double error = 0;
            foreach (int v in m.VertexIndices())
                error = Math.Max(error, p.GetUV(v).Distance(new Vector2f(v % 11, v / 11)));
            Assert.True(error < 1e-4, "error " + error);
        }
    }
}
