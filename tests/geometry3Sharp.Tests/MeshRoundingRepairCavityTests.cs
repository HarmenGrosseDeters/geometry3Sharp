using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using g3.CoreMathPort;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The last stages of MeshRoundingRepair skip a closed component that is inside out. The inner surface of a hollow solid has a negative
    /// volume too, but it is as it should be: its defects are repaired as on the outer surface (#2641, two real models in MiteredOffset DoubleSided)
    /// </summary>
    public class MeshRoundingRepairCavityTests
    {
        static double Dome(double x, double y) { return Math.Sqrt(4 - (x - 0.5) * (x - 0.5) - (y - 0.5) * (y - 0.5)); }

        // a curved plate over the unit square: n by n cells, thickness t, turned by e about x and y
        static DMesh3 Plate(int n, double t, double e)
        {
            var m = new DMesh3();
            int N = n + 1;
            for (int s = 1; s >= -1; s -= 2)
                for (int i = 0; i < N; ++i)
                    for (int j = 0; j < N; ++j) {
                        double x = (double)i / n, y = (double)j / n, z = Dome(x, y) + s * t / 2;
                        double c = CoreMath.Cos(e), d = CoreMath.Sin(e), u = y - 0.5, v = c * u - d * z, w = d * u + c * z;
                        double c2 = CoreMath.Cos(0.3 * e), d2 = CoreMath.Sin(0.3 * e), q = x - 0.5;
                        m.AppendVertex(new Vector3d(c2 * q + d2 * w, v, -d2 * q + c2 * w));
                    }
            int low = N * N;
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    int a = i * N + j, b = a + N, c = b + 1, d = a + 1;
                    m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d);
                    m.AppendTriangle(low + a, low + c, low + b); m.AppendTriangle(low + a, low + d, low + c);
                }
            for (int k = 0; k < n; ++k) {
                int[,] sides = { { k * N, (k + 1) * N }, { (k + 1) * N + n, k * N + n }, { k + 1, k }, { n * N + k, n * N + k + 1 } };
                for (int s = 0; s < 4; ++s) {
                    int a = sides[s, 0], b = sides[s, 1];
                    m.AppendTriangle(low + a, low + b, b); m.AppendTriangle(low + a, b, a);
                }
            }
            return m;
        }

        // the rounded, not repaired difference of two nearly equal plates
        static DMesh3 Slivers(int n, int dn, double t, double e)
        {
            var op = new ExactMeshBoolean(Plate(n + dn, t, e), Plate(n, t, 0), ExactMeshBoolean.Operations.Difference) { SafeRounding = false };
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.Result.IsClosed());
            return op.Result;
        }

        // m as a cavity: turned around, in a box a little larger than it
        static DMesh3 InABox(DMesh3 m, bool otherSolidFirst = false)
        {
            AxisAlignedBox3d b = m.CachedBounds;
            b.Expand(0.01);
            var x = new DMesh3();
            var editor = new MeshEditor(x);
            if (otherSolidFirst)
                editor.AppendMesh(new TrivialBox3Generator { Box = new Box3d(new Vector3d(1.2, 0, b.Center.z), 0.1 * Vector3d.One) }.Generate().MakeDMesh());
            DMesh3 turned = new DMesh3(m);
            turned.ReverseOrientation();
            editor.AppendMesh(turned);
            editor.AppendMesh(new TrivialBox3Generator { Box = new Box3d(b) }.Generate().MakeDMesh());
            return x;
        }

        static MeshRoundingRepair Repair(DMesh3 m)
        {
            var r = new MeshRoundingRepair(m) { SharedPositionsTouch = true };
            r.Apply();
            return r;
        }

        [Theory]
        [InlineData(0.02, 1e-9, false)]
        [InlineData(0.02, 1.0538721459946722E-08, false)]
        [InlineData(0.02, 1.0538721459946722E-08, true)]
        [InlineData(0.2, 1e-9, false)]
        [InlineData(0.2, 4.1084003326878515E-09, true)]
        public void DefectOnAnInnerSurface_IsRepaired(double thickness, double turn, bool otherSolidFirst)
        {
            DMesh3 slivers = Slivers(2, 2, thickness, turn);
            // (the same surface as an outer one was always repaired)
            Assert.True(Repair(new DMesh3(slivers)).IsClean);
            DMesh3 hollow = InABox(slivers, otherSolidFirst);
            double volume = Invariance.Volume(hollow);
            MeshRoundingRepair r = Repair(hollow);
            Assert.Equal(0, r.RemainingDegenerate);
            Assert.True(r.IsClean);
            Assert.True(r.MaxDrift <= r.MaxLength);
            Assert.True(hollow.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(hollow, checkSelfIntersections: false));
            Assert.Equal(volume, Invariance.Volume(hollow), 7);
        }

        [Fact]
        public void DefectOnAnInnerSurface_PowerOfTwoScales_SameBits()
        {
            DMesh3 input = InABox(Slivers(2, 2, 0.02, 1.0538721459946722E-08)), one = new DMesh3(input);
            Assert.True(Repair(one).IsClean);
            foreach (double scale in new[] { 1.0 / 1024, 1 << 20 }) {
                DMesh3 m = new DMesh3(input);
                foreach (int v in m.VertexIndices().ToList())
                    m.SetVertex(v, scale * m.GetVertex(v));
                Assert.True(Repair(m).IsClean);
                Assert.Equal(one.TriangleIndices().Select(t => one.GetTriangle(t)), m.TriangleIndices().Select(t => m.GetTriangle(t)));
                Assert.Equal(one.VertexIndices().Select(v => scale * one.GetVertex(v)), m.VertexIndices().Select(v => m.GetVertex(v)));
            }
        }

        // a surface turned around beside a tetrahedron whose box holds its own, or holds it except on one side (axis 0 to 2, at its maximum or minimum)
        static DMesh3 BesideATetrahedron(DMesh3 surface, int axis, bool atMaximum)
        {
            DMesh3 m = new DMesh3(surface);
            m.ReverseOrientation();
            AxisAlignedBox3d b = m.CachedBounds;
            // (the corner is far away, so that the slanted face is not near the surface)
            Vector3d corner = atMaximum ? b.Min - 10 * Vector3d.One : b.Max + 10 * Vector3d.One, end = atMaximum ? b.Max : b.Min;
            for (int k = 0; k < 3; ++k)
                end[k] += (atMaximum ? 1 : -1) * (k == axis ? -0.01 : 0.01);
            int v = m.AppendVertex(corner);
            for (int k = 0; k < 3; ++k) {
                Vector3d p = corner;
                p[k] = end[k];
                m.AppendVertex(p);
            }
            foreach (Index3i t in new[] { new Index3i(0, 2, 1), new Index3i(0, 3, 2), new Index3i(0, 1, 3), new Index3i(1, 2, 3) })
                m.AppendTriangle(v + t.a, v + (atMaximum ? t.b : t.c), v + (atMaximum ? t.c : t.b));
            return m;
        }

        [Theory]
        [InlineData(0, true)]
        [InlineData(1, true)]
        [InlineData(2, true)]
        [InlineData(0, false)]
        [InlineData(1, false)]
        [InlineData(2, false)]
        public void InsideOutBesideAnotherSolid_IsNotSearched(int axis, bool atMaximum)
        {
            DMesh3 slivers = Slivers(2, 2, 0.02, 1.0538721459946722E-08);
            MeshRoundingRepair r = Repair(BesideATetrahedron(slivers, axis, atMaximum));
            Assert.True(r.RemainingDegenerate > 0);
            Assert.Equal(0, r.JointMoves);
            // (the box decides, not the solid: where it holds the surface on all sides, the surface is searched)
            r = Repair(BesideATetrahedron(slivers, -1, atMaximum));
            Assert.Equal(0, r.RemainingDegenerate);
            Assert.True(r.JointMoves > 0);
        }
    }
}
