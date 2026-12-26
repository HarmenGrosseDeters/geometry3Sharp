using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    // Repair of a surface that narrows to a neck of three vertices almost at one place: the needles beside it could not be collapsed (each edge of the neck
    // has three neighbours in common), and the repair refused the model for two triangles without an area to speak of
    public class MeshRobustRepairNeckTests
    {
        // triangular cross sections, joined to a tube: each (centre, direction out, up, radius)
        static DMesh3 Tube(IList<Vector3d> centres, IList<Vector3d> x, IList<Vector3d> y, double[] radius, bool loop)
        {
            var m = new DMesh3();
            for (int i = 0; i < radius.Length; ++i)
                for (int k = 0; k < 3; ++k)
                    m.AppendVertex(centres[i] + radius[i] * (Math.Cos(2 * Math.PI * k / 3 + 0.2) * x[i] + Math.Sin(2 * Math.PI * k / 3 + 0.2) * y[i]));
            for (int i = 0; i < (loop ? radius.Length : radius.Length - 1); ++i) {
                int j = (i + 1) % radius.Length;
                for (int k = 0; k < 3; ++k) {
                    int l = (k + 1) % 3;
                    m.AppendTriangle(3 * i + k, 3 * i + l, 3 * j + l);
                    m.AppendTriangle(3 * i + k, 3 * j + l, 3 * j + k);
                }
            }
            if (loop == false) {
                int e = 3 * (radius.Length - 1);
                m.AppendTriangle(2, 1, 0);
                m.AppendTriangle(e, e + 1, e + 2);
            }
            return m;
        }

        // two solids that hang together by a neck of the given radius
        internal static DMesh3 Hourglass(double neck)
        {
            double[] z = { -1, -1e-4, 0, 1e-4, 1 };
            return Tube(z.Select(h => new Vector3d(0, 0, h)).ToArray(), z.Select(h => Vector3d.AxisX).ToArray(), z.Select(h => Vector3d.AxisY).ToArray(), new[] { 1, 1e-4, neck, 1e-4, 1 }, false);
        }

        // a ring that is almost cut through at one place
        static DMesh3 Ring(double neck)
        {
            double[] angle = { 0, 1e-4, 1, 2, 3, 4, 5, 2 * Math.PI - 1e-4 };
            Vector3d[] radial = angle.Select(a => new Vector3d(Math.Cos(a), Math.Sin(a), 0)).ToArray();
            return Tube(radial, radial, radial.Select(r => -Vector3d.AxisZ).ToArray(), angle.Select(a => a == 0 ? neck : a == 1e-4 || a > 6 ? 1e-4 : 0.3).ToArray(), true);
        }

        static int Degenerate(DMesh3 m)
        {
            double d = MeshRepairMetrics.TriangleBounds(m).DiagonalLength;
            return m.TriangleIndices().Count(t => m.GetTriArea(t) < 1e-12 * d * d);
        }

        static int Euler(DMesh3 m) => m.VertexCount - m.EdgeCount + m.TriangleCount;

        [Fact]
        public void TheNeedlesBesideANeckAreCollapsed()
        {
            foreach (var (given, parts, euler) in new[] { (Hourglass(1e-9), 2, 4), (Ring(1e-9), 1, 2) }) {
                Assert.True(given.IsClosed());
                Assert.True(Degenerate(given) > 0);
                double volume = Invariance.Volume(given);
                Assert.True(volume > 0);
                int count = -1;
                foreach (Similarity s in Similarity.All()) {
                    DMesh3 m = Invariance.Transformed(given, s);
                    int n = MeshRobustRepair.CollapseSlivers(m);
                    Assert.True(n > 0, s.Name);
                    count = count < 0 ? n : count;
                    Assert.Equal(count, n);
                    Assert.Equal(0, Degenerate(m));
                    Assert.True(m.IsClosed(), s.Name);
                    Assert.True(m.CheckValidity(false, FailMode.ReturnOnly), s.Name);
                    Assert.Equal(euler, Euler(m));
                    var components = new MeshConnectedComponents(m);
                    components.FindConnectedT();
                    Assert.Equal(parts, components.Count);
                    Assert.Equal(1, Invariance.Volume(m) / Math.Pow(s.Scale, 3) / volume, 5);
                }
            }
        }

        [Fact]
        public void TheWholeRepairTakesIt()
        {
            foreach (DMesh3 given in new[] { Hourglass(1e-9), Ring(1e-9) }) {
                DMesh3 m = new DMesh3(given);
                var repair = new MeshRobustRepair(m) { CheckSelfIntersections = true };
                Assert.True(repair.Apply(), repair.ResultReason);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
                Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, repair.ResultPath);
                Assert.Equal(1, Invariance.Volume(repair.Mesh) / Invariance.Volume(given), 4);
            }
        }
    }
}
