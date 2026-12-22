using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshRobustRepair.ResolveInputAsRead: thin boxes that share an edge are a solid with four triangles on that edge. The welded copy the
    /// repair otherwise reads leaves two of them out, so the exact path is refused and Solidify rebuilds the walls on a grid that does not resolve them.
    /// </summary>
    public class MeshRobustRepairInputAsReadTests
    {
        const double Thickness = 0.002;

        // a soup (every triangle its own vertices, as a file reader builds it where edges are not manifold)
        static void Box(DMesh3 m, Vector3d a, Vector3d b, bool insideOut = false)
        {
            var v = new Vector3d[8];
            for (int i = 0; i < 8; ++i)
                v[i] = new Vector3d((i & 1) != 0 ? b.x : a.x, (i & 2) != 0 ? b.y : a.y, (i & 4) != 0 ? b.z : a.z);
            int[] f = { 0,2,1, 1,2,3, 4,5,6, 5,7,6, 0,1,4, 1,5,4, 2,6,3, 3,6,7, 0,4,2, 2,4,6, 1,3,5, 3,7,5 };
            for (int k = 0; k < f.Length; k += 3)
                m.AppendTriangle(m.AppendVertex(v[f[k]]), m.AppendVertex(v[f[k + (insideOut ? 2 : 1)]]), m.AppendVertex(v[f[k + (insideOut ? 1 : 2)]]));
        }

        static DMesh3 Stair(int steps)
        {
            var m = new DMesh3();
            for (int i = 0; i < steps; ++i)
                Box(m, new Vector3d(i * 0.25, 0, i * Thickness), new Vector3d((i + 1) * 0.25, 1, (i + 1) * Thickness));
            return m;
        }

        static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

        [Theory]
        [InlineData(2)]
        [InlineData(4)]
        public void ThinWallsSharingAnEdgeAreResolvedExactly(int steps)
        {
            var repair = new MeshRobustRepair(Stair(steps)) { ResolveInputAsRead = true, MeasureResultVolumeIoU = true };
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.True(repair.UsedInputAsRead, repair.ExactResolveReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, repair.ResultPath);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
            double expected = steps * 0.25 * Thickness;
            Assert.InRange(Volume(repair.Mesh), 0.999 * expected, 1.001 * expected);
            Assert.True(repair.ResultVolumeIoU > 0.99, repair.ResultVolumeIoU.ToString());
        }

        // an open input (one triangle of the solid's surface a second time, so the winding number is not closed): its resolve is clean all the same
        [Fact]
        public void OpenInputWithACleanResolveIsAccepted()
        {
            var m = Stair(2);
            Index3i t = m.GetTriangle(0);
            m.AppendTriangle(m.AppendVertex(m.GetVertex(t.a)), m.AppendVertex(m.GetVertex(t.b)), m.AppendVertex(m.GetVertex(t.c)));
            Assert.False(ExactMeshBoolean.IsWindingClosed(m));
            var repair = new MeshRobustRepair(m) { ResolveInputAsRead = true };
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.True(repair.UsedInputAsRead, $"path={repair.ResultPath} exact={repair.ExactResolveReason}");
            Assert.InRange(Volume(repair.Mesh), 0.999 * 0.5 * Thickness, 1.001 * 0.5 * Thickness);
        }

        [Fact]
        public void OffByDefault()
        {
            var repair = new MeshRobustRepair(Stair(2));
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.False(repair.UsedInputAsRead);
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, repair.ResultPath);
        }

        // the resolve keeps where the winding number is positive: an inside-out part would be gone
        [Theory]
        [InlineData(0.5, 0.0, 0.004, 0.2)]     // shares an edge with the stair
        [InlineData(0.0, 0.0, 0.3, 0.2)]       // apart from it
        [InlineData(0.25, 1.0, 0.004, 0.002)]
        public void NotTriedWithAnInsideOutPart(double x, double y, double z, double height)
        {
            var m = Stair(2);
            Box(m, new Vector3d(x, y, z), new Vector3d(x + 0.25, y + 1, z + height), insideOut: true);
            var repair = new MeshRobustRepair(m) { ResolveInputAsRead = true };
            bool ok = repair.Apply();
            Assert.False(repair.UsedInputAsRead, $"ok={ok} path={repair.ResultPath} vol={Volume(repair.Mesh)} exact={repair.ExactResolveReason} why={repair.ResultReason}");
        }

        [Fact]
        public void InvariantUnderSimilarities()
        {
            MeshRobustRepair Run(Similarity s)
            {
                var m = Stair(2);
                foreach (int v in m.VertexIndices().ToArray())
                    m.SetVertex(v, s.Apply(m.GetVertex(v)));
                var repair = new MeshRobustRepair(m) { ResolveInputAsRead = true };
                Assert.True(repair.Apply(), s.Name + ": " + repair.ResultReason);
                Assert.True(repair.UsedInputAsRead, s.Name + ": " + repair.ExactResolveReason);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
                return repair;
            }
            DMesh3 first = Run(Similarity.Identity).Mesh;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 result = Run(s).Mesh;
                double volume = Volume(result) / (s.Scale * s.Scale * s.Scale);
                if (s.Translation == Vector3d.Zero)
                    Assert.InRange(volume, 0.999 * Volume(first), 1.001 * Volume(first));
                if (s.IsExact) {
                    Assert.Equal(first.TriangleCount, result.TriangleCount);
                    Assert.Equal(first.VertexIndices().Select(v => first.GetVertex(v)), result.VertexIndices().Select(v => s.Inverse(result.GetVertex(v))));
                }
            }
        }
    }
}
