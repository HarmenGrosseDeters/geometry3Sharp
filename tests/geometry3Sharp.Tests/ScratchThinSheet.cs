using System;
using System.Text;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    public class ScratchThinSheet
    {
        readonly ITestOutputHelper o;
        public ScratchThinSheet(ITestOutputHelper o) { this.o = o; }
        static double Volume(DMesh3 m)
        {
            double v = 0;
            foreach (int t in m.TriangleIndices()) { m.GetTriVertices(t, ref a, ref b, ref c); v += a.Dot(b.Cross(c)) / 6; }
            return v;
        }
        static Vector3d a, b, c;

        [Theory]
        [InlineData(0.8)]
        [InlineData(0.4)]
        [InlineData(0.2)]
        [InlineData(0.1)]
        public void ThinTube(double edge)
        {
            DMesh3 input = RemesherSafePresetTests.Tube(16, 4, 1, 0.05, 3);
            double v0 = Volume(input);
            var sb = new StringBuilder($"tube wall 0.05 edge {edge}: vol0 {v0:F4} ");
            foreach (bool tnc in new[] { false, true }) {
                DMesh3 m = new DMesh3(input);
                Remesher r = RemesherIssueCasesTests.Remesher(m, input, edge, minQuality: 0.2, targetNormal: tnc);
                int maxSI = 0, maxInv = 0;
                for (int k = 1; k <= 20; ++k) { r.BasicRemeshPass(); maxSI = Math.Max(maxSI, MeshRepairMetrics.SelfIntersections(m)); maxInv = Math.Max(maxInv, RemesherIssueCasesTests.InvertedTriangles(m, input)); }
                sb.Append($"| tnc {tnc}: SI final {MeshRepairMetrics.SelfIntersections(m)} max {maxSI}, inverted max {maxInv}, vol ratio {Volume(m) / v0:F3}, tris {m.TriangleCount}, notclean '{MeshRobustRepair.NotCleanReason(m, true)}' ");
            }
            o.WriteLine(sb.ToString());
        }

        [Theory]
        [InlineData(0.04, 0.1)]
        [InlineData(0.04, 0.05)]
        [InlineData(0.1, 0.1)]
        [InlineData(0.1, 0.2)]
        [InlineData(0.02, 0.1)]
        public void Sheet(double thick, double edge)
        {
            var gen = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 0.6, thick / 2)), EdgeVertices = 40 };
            gen.Generate();
            DMesh3 input = gen.MakeDMesh();
            double v0 = Volume(input);
            var sb = new StringBuilder($"sheet thick {thick} edge {edge}: vol0 {v0:F4} ");
            foreach (bool tnc in new[] { false, true }) {
                DMesh3 m = new DMesh3(input);
                Remesher r = RemesherIssueCasesTests.Remesher(m, input, edge, minQuality: 0.2, targetNormal: tnc);
                int maxSI = 0, maxInv = 0;
                for (int k = 1; k <= 20; ++k) { r.BasicRemeshPass(); maxSI = Math.Max(maxSI, MeshRepairMetrics.SelfIntersections(m)); maxInv = Math.Max(maxInv, RemesherIssueCasesTests.InvertedTriangles(m, input)); }
                sb.Append($"| tnc {tnc}: SI final {MeshRepairMetrics.SelfIntersections(m)} max {maxSI}, inverted max {maxInv}, vol ratio {Volume(m) / v0:F3}, tris {m.TriangleCount}, notclean '{MeshRobustRepair.NotCleanReason(m, true)}' ");
            }
            o.WriteLine(sb.ToString());
        }
    }
}
