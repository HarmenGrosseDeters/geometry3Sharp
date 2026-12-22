using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3278: MeshMiteredOffset.DoubleSided put the polyhedra of both sides into one union. A corner tip that runs through the surface to the other side, where Outward absorbs it into the solid, then
    // stood out of the shell (up to MiterLimit d), and the result was a Success. For a closed solid the shell is now exactly the outward offset minus the inward one; at an open sheet, which has no
    // solid to absorb it, such a tip ends at the natural miter of its corner.
    public class MeshMiteredOffsetTwoSidedShellTests
    {
        const MeshMiteredOffset.OffsetModes Outward = MeshMiteredOffset.OffsetModes.Outward, Inward = MeshMiteredOffset.OffsetModes.Inward, DoubleSided = MeshMiteredOffset.OffsetModes.DoubleSided;

        // a fan of triangles around vertex 0 and, if closed, a second one around the last vertex below it. Vertex 0 lies on or a little off a straight ridge between two nearly opposite edges
        static DMesh3 Star(double[] xyz, bool closed)
        {
            var m = new DMesh3();
            int nv = xyz.Length / 3 - (closed ? 0 : 1), n = xyz.Length / 3 - 2;
            for (int i = 0; i < nv; ++i) m.AppendVertex(new Vector3d(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]));
            for (int k = 0; k < n; ++k) {
                m.AppendTriangle(0, 1 + k, 1 + (k + 1) % n);
                if (closed) m.AppendTriangle(n + 1, 1 + (k + 1) % n, 1 + k);
            }
            return m;
        }

        // before: largest distance 10.00 d (4.36 d in Outward and Inward), 2.04 d^3 too much
        static readonly double[] TipA = { 0, 0, 0, 1.3502, 0, 0, 0.5515, 0.5766, -0.0233, 0.2079, 0.5701, -0.0217, -0.6021, 1.1462, 0.177, -1.5852, 1.2534, 0.3752, -2.8271, -0.0002, 0, -0.1198, 0.2507, -2.3653 };
        // 4.47 d (4.32 d), 7.18 d^3 too much
        static readonly double[] TipB = { 0, 0, 0, 0.94058, 0, -0.00016, 1.62188, 1.67141, -0.44159, 0.92232, 2.25859, -0.59592, -0.66231, 1.69044, -0.44777, -0.61228, 0.34267, -0.09038, -1.79809, -0.00042, -0.00039, 0.12416, -2.06549, -2.30582 };
        // the largest distance is right, 1.05 d^3 too much
        static readonly double[] Saddle = { 0, 0, 0, 1.553, 0.148, 0.059, 0.671, 0.928, -0.017, -0.043, 1.334, -0.052, -0.561, 0.332, 0.014, -1.087, -0.537, 0.026, -0.519, -1.323, -0.043, 0.265, -0.608, -0.016, -0.02, 0.054, -2.167 };
        // 1.96 d (1.89 d), 0.30 d^3 too much; the bevel caps of MiterLimit 1.5 must stay whole
        static readonly double[] Ridge = { 0, 0, 0, 0.769, 0, 0.003, 1.208, 1.58, -0.027, -1.006, 1.742, -0.025, -1.315, 0, -0.008, -0.41, -0.679, -1.317, 0.438, -1.601, -3.104, 0.001, -0.01, -2.228 };

        // a corner that is cut back at the box (#2363): the planes that bound such a corner at an open sheet would take 0.013 d^3 away here
        static readonly double[] CutBack = { 0, 0, 0, 0.7092, 0, 0.0033, 2.0309, 1.1289, -0.6512, 0.9923, 1.1856, -0.6842, 0.1284, 1.0764, -0.6254, -0.3168, 1.2765, -0.7443, -0.9524, 1.4618, -0.8443,
            -0.9234, 0.561, -0.3253, -1.7781, -0.0166, 0.0032, -0.1466, 0.0827, -2.396 };

        static (double[] xyz, double d, double miterLimit) Case(string name) => name switch {
            "tipA" => (TipA, 0.051, 10), "tipB" => (TipB, 0.045, 4), "saddle" => (Saddle, 0.012, 4), "ridge" => (Ridge, 0.018, 1.5), "cutBack" => (CutBack, 0.012, 4), _ => throw new ArgumentException(name) };

        static MeshMiteredOffset Run(DMesh3 m, MeshMiteredOffset.OffsetModes mode, double d, double miterLimit)
        {
            var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = mode, Distance = d, MiterLimit = miterLimit };
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, mode + ": " + op.Status + " " + op.Error);
            Assert.True(op.Result.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            return op;
        }

        static double MaxDistance(MeshMiteredOffset op, DMesh3 input)
        {
            var tree = new DMeshAABBTree3(input, true);
            return op.Result.VertexIndices().Max(v => { tree.FindNearestTriangleByClosestPoint(op.Result.GetVertex(v), out double dist); return dist; }) / op.Distance;
        }

        static void AssertShellIsOutwardMinusInward(DMesh3 m, double d, double miterLimit)
        {
            MeshMiteredOffset shell = Run(m, DoubleSided, d, miterLimit), outward = Run(m, Outward, d, miterLimit), inward = Run(m, Inward, d, miterLimit);
            double d3 = d * d * d, excess = Invariance.Volume(shell.Result) - (Invariance.Volume(outward.Result) - Invariance.Volume(inward.Result));
            Assert.InRange(excess / d3, -0.005, 0.005);
            Assert.InRange(MaxDistance(shell, m), 1.0, Math.Max(MaxDistance(outward, m), MaxDistance(inward, m)) + 1e-3);
            MiteredOffsetOracle.ContainmentReport rep = MiteredOffsetOracle.CheckSampledContainment(m, shell.Result, DoubleSided, d, miterLimit);
            Assert.True(rep.Passed, rep.FailureSummary);
        }

        [Theory]
        [InlineData("tipA")]
        [InlineData("tipB")]
        [InlineData("saddle")]
        [InlineData("ridge")]
        [InlineData("cutBack")]
        public void ClosedSolid_TheShellIsOutwardMinusInward(string name)
        {
            var (xyz, d, miterLimit) = Case(name);
            AssertShellIsOutwardMinusInward(Star(xyz, closed: true), d, miterLimit);
        }

        [Fact]
        public void ClosedSolid_WithACavity()
        {
            DMesh3 m = Star(TipB, closed: true);
            m.ReverseOrientation();
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(5, 5, 5)) }.Generate().MakeDMesh();
            if (Invariance.Volume(box) < 0) box.ReverseOrientation();
            MeshEditor.Append(m, box);
            AssertShellIsOutwardMinusInward(m, 0.045, 4);
        }

        // the thickening has no preferred side: an inside-out solid gives the same shell
        [Fact]
        public void InsideOutSolid_GivesTheSameShell()
        {
            DMesh3 m = Star(TipA, closed: true), turned = new DMesh3(m);
            turned.ReverseOrientation();
            Assert.True(Invariance.Volume(m) > 0);
            MeshMiteredOffset a = Run(m, DoubleSided, 0.051, 10), b = Run(turned, DoubleSided, 0.051, 10);
            Assert.InRange((Invariance.Volume(a.Result) - Invariance.Volume(b.Result)) / Math.Pow(0.051, 3), -0.001, 0.001);
            Assert.Equal(MaxDistance(a, m), MaxDistance(b, m), 1e-6);
        }

        // a triangle folded back exactly by 180 degrees on its neighbour (slivers of this kind sit in real files, eg 92417), here a fin of no thickness that stands out over an edge of the box, or,
        // for the same box as a cavity, a slit that runs into the solid. Each side needs its own wedge at the fold edges: with one for both the slit was open down to the surface
        [Theory]
        [InlineData(false, 0.05)]
        [InlineData(false, 0.3)]
        [InlineData(true, 0.05)]
        [InlineData(true, 0.3)]
        public void ClosedSolid_WithATriangleFoldedBack(bool cavity, double d)
        {
            // the box [0,4]^3; the vertex (2,3,4) of the grid on its top is pulled in the plane of the top across the edge y = 4
            var gen = new GridBox3Generator { Box = new Box3d(new Vector3d(2, 2, 2), new Vector3d(2, 2, 2)), EdgeVertices = 5, NoSharedVertices = false };
            DMesh3 m = gen.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0) m.ReverseOrientation();
            int v = m.VertexIndices().Single(i => m.GetVertex(i).Distance(new Vector3d(2, 3, 4)) < 1e-9);
            m.SetVertex(v, new Vector3d(1.625, 4 + 0.002 * d, 4));   // (a fin that stands out farther is a thin blade (#2062), refused in every mode)
            Assert.Contains(m.TriangleIndices(), t => m.GetTriNormal(t).z < -0.5 && m.GetTriCentroid(t).z > 3.9);
            if (cavity) {
                m.ReverseOrientation();
                DMesh3 box = new TrivialBox3Generator { Box = new Box3d(new Vector3d(2, 2, 2), new Vector3d(5, 5, 5)) }.Generate().MakeDMesh();
                if (Invariance.Volume(box) < 0) box.ReverseOrientation();
                MeshEditor.Append(m, box);
            }
            AssertShellIsOutwardMinusInward(m, d, 4);
        }

        // overlapping solids have no single inside: both surfaces are thickened, also where one runs through the other solid
        [Fact]
        public void OverlappingSolids_KeepTheirInnerWalls()
        {
            DMesh3 Box(Vector3d c)
            {
                DMesh3 b = new TrivialBox3Generator { Box = new Box3d(c, new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
                if (Invariance.Volume(b) < 0) b.ReverseOrientation();
                return b;
            }
            DMesh3 m = Box(Vector3d.Zero);
            MeshEditor.Append(m, Box(new Vector3d(1.1, 0.3, 0.2)));
            var tree = new DMeshAABBTree3(Run(m, DoubleSided, 0.1, 4).Result, true);
            foreach (double off in new[] { -0.09, -0.01, 0.01, 0.09 })
                Assert.Equal(1.0, tree.WindingNumber(new Vector3d(1 + off, 0.31, 0.17)), 1e-6);   // the wall x = 1 of the first box, inside the second
            Assert.Equal(0.0, tree.WindingNumber(new Vector3d(1.3, 0.31, 0.17)), 1e-6);
        }

        [Fact]
        public void OpenSheet_TheTipEndsAtTheNaturalMiter()
        {
            // 3 triangles in a narrow strip, almost flat: before 4.004 d
            var strip = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(2.134867, 0.022589, -0.000209), new Vector3d(1.898664, 0.019955, -0.000178), new Vector3d(2.134416, 0.044714, 0.000047),
                new Vector3d(1.89842, 0.039893, 0.000043), new Vector3d(2.134096, 0.066918, -0.000073) })
                strip.AppendVertex(v);
            strip.AppendTriangle(1, 0, 2); strip.AppendTriangle(1, 2, 3); strip.AppendTriangle(3, 2, 4);
            Assert.InRange(MaxDistance(Run(strip, DoubleSided, 1, 4), strip), 1.0, 1.01);

            // the fan of tipA without the solid below it: before 10.00 d
            DMesh3 fan = Star(TipA, closed: false);
            MeshMiteredOffset op = Run(fan, DoubleSided, 0.051, 10);
            Assert.InRange(MaxDistance(op, fan), 1.0, 1.1);
            MiteredOffsetOracle.ContainmentReport rep = MiteredOffsetOracle.CheckSampledContainment(fan, op.Result, DoubleSided, 0.051, 10);
            Assert.True(rep.Passed, rep.FailureSummary);
        }

        // a sheet folded over at a knife edge: the bevelled miter of the fold stands 4.11 d out along the whole edge and at the vertex on it. It is right and must not be cut
        [Fact]
        public void OpenSheet_TheMiterOfAFoldStays()
        {
            const double d = 0.012669405839481921;
            DMesh3 m = Star(new[] { 0, 0, 0, 1.4458188287357827, 0.0020683139988866544, -0.00010390345062595417, 0.1466884225130543, 0.2179568814485805, -0.016317535185365523,
                -2.265441413639924, 0.4153314805768463, -0.04047862380228563, 0.7058048242355165, -1.2872385445312125E-06, -1.8829382497642655E-13, 0, 0, 0 }, closed: false);
            MeshMiteredOffset op = Run(m, DoubleSided, d, 4);
            var tree = new DMeshAABBTree3(m, true);
            double Reach(Func<double, bool> where) => op.Result.VertexIndices().Where(v => where(op.Result.GetVertex(v).Length / d)).Max(v => {
                tree.FindNearestTriangleByClosestPoint(op.Result.GetVertex(v), out double dist); return dist / d; });
            Assert.InRange(Reach(r => r > 50), 4.05, 4.15);
            Assert.InRange(Reach(r => r < 10), 4.05, 4.15);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SameInEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            foreach (bool closed in new[] { true, false }) {
                const double d = 0.051;
                DMesh3 m = Star(TipA, closed), t = Invariance.Transformed(m, s);
                MeshMiteredOffset a = Run(m, DoubleSided, d, 10), b = Run(t, DoubleSided, d * s.Scale, 10);
                DMesh3 back = Invariance.MappedBack(b.Result, s);
                if (s.IsExact)
                    Assert.Equal("", Invariance.Difference(a.Result, back) ?? "");
                Assert.InRange((Invariance.Volume(a.Result) - Invariance.Volume(back)) / (d * d * d), -0.05, 0.05);
                Assert.Equal(MaxDistance(a, m), MaxDistance(b, t), 1e-3);
            }
        }

        [Fact]
        public void Reuse_SameResultTwice()
        {
            var op = new MeshMiteredOffset { Mesh = Star(TipB, closed: true), Mode = DoubleSided, Distance = 0.045 };
            Assert.True(op.Compute(), op.Error);
            DMesh3 first = op.Result;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal("", Invariance.Difference(first, op.Result) ?? "");
        }
    }
}
