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

        // the surface turned around beside a tetrahedron whose box holds its own: it is inside out, no cavity
        static DMesh3 BesideATetrahedron(DMesh3 surface)
        {
            DMesh3 m = new DMesh3(surface);
            m.ReverseOrientation();
            AxisAlignedBox3d b = m.CachedBounds;
            // (the corner is far away, so that the slanted face is not near the surface)
            Vector3d corner = b.Min - 10 * Vector3d.One, end = b.Max + 0.01 * Vector3d.One;
            int v = m.AppendVertex(corner);
            for (int k = 0; k < 3; ++k) {
                Vector3d p = corner;
                p[k] = end[k];
                m.AppendVertex(p);
            }
            foreach (Index3i t in new[] { new Index3i(0, 2, 1), new Index3i(0, 3, 2), new Index3i(0, 1, 3), new Index3i(1, 2, 3) })
                m.AppendTriangle(v + t.a, v + t.b, v + t.c);
            return m;
        }

        static void IsNotSearched(DMesh3 m)
        {
            MeshRoundingRepair r = Repair(m);
            Assert.True(r.RemainingDegenerate > 0);
            Assert.Equal(0, r.JointMoves);
        }

        [Fact]
        public void InsideOut_IsNotSearched()
        {
            DMesh3 slivers = Slivers(2, 2, 0.02, 1.0538721459946722E-08), alone = new DMesh3(slivers);
            alone.ReverseOrientation();
            IsNotSearched(alone);
            IsNotSearched(BesideATetrahedron(slivers));
        }

        // a box in the cavity of a box, and the surface in the empty room between them (winding number 0) or in a solid there (1)
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void InsideOutInACavity_IsSearchedOnlyInASolid(bool inASolid)
        {
            DMesh3 m = inASolid ? InABox(Slivers(2, 2, 0.02, 1.0538721459946722E-08)) : new DMesh3(Slivers(2, 2, 0.02, 1.0538721459946722E-08));
            if (!inASolid) m.ReverseOrientation();
            foreach (double size in new[] { 0.1, 0.2 }) {
                AxisAlignedBox3d b = m.CachedBounds;
                b.Expand(size);
                DMesh3 wall = new TrivialBox3Generator { Box = new Box3d(b) }.Generate().MakeDMesh();
                if (size == 0.1) wall.ReverseOrientation();
                new MeshEditor(m).AppendMesh(wall);
            }
            if (inASolid)
                Assert.True(Repair(m).IsClean);
            else
                IsNotSearched(m);
        }

        // everything is inside out: the surface lies in the box, but not in a solid (winding number -1)
        [Fact]
        public void InsideOutInABoxInsideOut_IsNotSearched()
        {
            DMesh3 m = InABox(Slivers(2, 2, 0.02, 1.0538721459946722E-08));
            for (int k = 0; k < 12; ++k)            // (the box comes last)
                m.ReverseTriOrientation(m.MaxTriangleID - 1 - k);
            IsNotSearched(m);
        }

        // a surface that crosses the wall of a solid at one vertex (the first one that is asked): the others decide
        [Fact]
        public void OneVertexThroughTheWall_DoesNotDecide()
        {
            DMesh3 slivers = Slivers(2, 2, 0.02, 1.0538721459946722E-08), m = InABox(slivers);
            m.SetVertex(0, m.GetVertex(0) - 0.2 * Vector3d.AxisZ);
            Assert.True(Repair(m).JointMoves > 0);

            m = new DMesh3(slivers);
            m.ReverseOrientation();
            new MeshEditor(m).AppendMesh(new TrivialBox3Generator { Box = new Box3d(m.GetVertex(0), 0.02 * Vector3d.One) }.Generate().MakeDMesh());
            IsNotSearched(m);
        }

        // the winding number of an open mesh is not defined: as before, a part of negative volume is not searched
        [Fact]
        public void OpenMesh_IsNotSearched()
        {
            DMesh3 m = InABox(Slivers(2, 2, 0.02, 1.0538721459946722E-08));
            m.RemoveTriangle(m.MaxTriangleID - 1);
            IsNotSearched(m);
        }
    }
}
