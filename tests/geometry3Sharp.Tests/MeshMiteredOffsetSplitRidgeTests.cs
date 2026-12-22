using System;
using g3;
using gs;
using Xunit;
namespace geometry3Sharp.Tests
{
    // (#2363) A ridge that splits into a narrow fan at a vertex (real model 120790): in DoubleSided the corner over that vertex was thrown away because its tip runs far out along the ridge.
    // A slit down to the vertex stayed open and the offset was refused ("result vertex distance (0*d) is below offset distance bound"). Public API only.
    public class MeshMiteredOffsetSplitRidgeTests
    {
        const double D = 0.1;

        // the vertex 0 at the origin. A flat face group above the ridge (y > 0), a slope below it. On one side the ridge is the edge to vertex 5, on the other it splits into the edges to 1, 2 and 3,
        // a few degrees apart. The edge to vertex 4 is slightly reflex. closed: walls and a bottom below it
        internal static DMesh3 SplitRidge(int seed, bool closed)
        {
            var r = new Random(seed * 7919 + 3);
            double Factor(double k) => Math.Pow(k, 2 * r.NextDouble() - 1);
            double tilt = .061 * Factor(3), split = .0133 * Factor(3), reflex = 1e-3 * Factor(5);
            double ridge = .7 * Factor(3), a1 = ridge * (1 + .03 * r.NextDouble()), a0 = ridge - .11 * Factor(2.5), a2 = a1 + 4.4 * Factor(2.5);     // (degrees)
            double size = 10 * D * Factor(2), far = size * (1 + 4 * r.NextDouble()), near = .78 * D * Factor(3);
            Vector3d P(double degrees, double length, double z) => new Vector3d(length * Math.Cos(degrees * Math.PI / 180), length * Math.Sin(degrees * Math.PI / 180), z);
            var m = new DMesh3();
            m.AppendVertex(Vector3d.Zero);
            m.AppendVertex(P(a0, far, -tilt * far * Math.Sin((ridge - a0) * Math.PI / 180)));
            m.AppendVertex(P(a1, size, -split * size * Math.Sin((a2 - a1) * Math.PI / 180)));
            m.AppendVertex(P(a2, size, 0));
            m.AppendVertex(P(88, near, -reflex * near * .5));
            m.AppendVertex(P(180 + ridge, size, 0));
            m.AppendVertex(P(a2 + 2, far + .3 * size, 0));
            m.AppendVertex(P(90, size, -.01 * size * r.NextDouble()));
            m.AppendVertex(P(270, size, -tilt * size));
            foreach (var t in new[] { (0, 1, 2), (0, 2, 3), (0, 3, 4), (0, 4, 5), (0, 5, 1), (1, 6, 2), (2, 6, 3), (3, 6, 7), (3, 7, 4), (4, 7, 5), (5, 8, 1) })
                m.AppendTriangle(t.Item1, t.Item2, t.Item3);
            if (closed)
            {
                int[] rim = { 1, 6, 7, 5, 8 };
                int n = rim.Length, q = m.VertexCount;
                foreach (int v in rim) { Vector3d p = m.GetVertex(v); m.AppendVertex(new Vector3d(p.x, p.y, -size)); }
                for (int i = 0; i < n; i++) { int k = (i + 1) % n; m.AppendTriangle(rim[i], q + i, q + k); m.AppendTriangle(rim[i], q + k, rim[k]); }
                for (int i = 1; i + 1 < n; i++) m.AppendTriangle(q, q + i + 1, q + i);
            }
            return m;
        }

        internal static DMesh3 Shell(DMesh3 m, double d, string label)
        {
            var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = MeshMiteredOffset.OffsetModes.DoubleSided, Distance = d };
            op.Compute();
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, label + ": " + op.Status + " " + op.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            var oracle = MiteredOffsetOracle.CheckSampledContainment(m, op.Result, MeshMiteredOffset.OffsetModes.DoubleSided, d, op.MiterLimit);
            Assert.True(oracle.Passed, label + ": " + oracle.FailureSummary);
            return op.Result;
        }

        // an open sheet that is almost flat: its shell is the area times 2 d, so a tip that stands out would show in the volume
        [Theory]
        [InlineData(6)]
        [InlineData(12)]
        [InlineData(27)]
        [InlineData(39)]
        public void OpenSheet_HasACornerOverTheSplit_AndNoTip(int seed)
        {
            DMesh3 m = SplitRidge(seed, closed: false);
            double volume = Invariance.Volume(Shell(m, D, "open " + seed)), area = MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).y;
            Assert.True(Math.Abs(volume - 2 * D * area) < 0.2 * D * D * D, "volume " + volume + " against " + 2 * D * area);
        }

        [Theory]
        [InlineData(4)]
        [InlineData(13)]
        [InlineData(20)]
        [InlineData(37)]
        [InlineData(49)]
        public void Solid_HasACornerOverTheSplit(int seed)
        {
            DMesh3 result = Shell(SplitRidge(seed, closed: true), D, "closed " + seed);
            // over the vertex at the origin the surface is d away, up and down
            foreach (int v in result.VertexIndices())
                Assert.True(result.GetVertex(v).Length > 0.999 * D, "a vertex at " + result.GetVertex(v).Length / D + " d from the split");
        }

        // an open star whose vertex 0 lies 0.0057 from the rim, behind a narrow flat strip (the shape of DoubleSided_UnboundedCornerIsRejectedBeforeItsTipsAreCut)
        static DMesh3 StarAtTheRim()
        {
            var m = new DMesh3();
            foreach (var v in new[] { Vector3d.Zero, new Vector3d(0.502476, 0, 0), new Vector3d(0.755228, 0.904594, -0.154712), new Vector3d(-0.761632, 1.086087, -0.185753), new Vector3d(-1.921363, -0.000277, 0), new Vector3d(-0.314366, -0.005684, 0) })
                m.AppendVertex(v);
            foreach (var t in new[] { new Index3i(0, 1, 2), new Index3i(0, 2, 3), new Index3i(0, 3, 4), new Index3i(0, 4, 1), new Index3i(1, 4, 5) })
                m.AppendTriangle(t);
            return m;
        }

        // the rim is farther away than the corner reaches (1.0036 d): the corner is there. It was refused before
        [Theory]
        [InlineData(0.0027)]
        [InlineData(0.0052)]
        public void RimBeyondTheCorner_Succeeds(double d) => Shell(StarAtTheRim(), d, "star " + d);

        // the rim is nearer: the sheet ends there, and no corner may stand out past it (without the rule 0.998 d; the wedges reach 0.17 d)
        [Theory]
        [InlineData(0.0075)]      // (the rim at about 0.75 d)
        [InlineData(0.02708)]
        [InlineData(0.1)]
        public void RimWithinTheCorner_NothingStandsOutPastTheSheet(double d)
        {
            DMesh3 result = Shell(StarAtTheRim(), d, "star " + d);
            foreach (int v in result.VertexIndices())
            {
                Vector3d p = result.GetVertex(v);
                if (p.Length < 6 * d) Assert.True(p.y > -0.0058 - 0.2 * d, "a vertex " + -p.y / d + " d beyond the ridge");
            }
        }

        [Fact]
        public void AllFrames_AndReuse_GiveTheSameShell()
        {
            DMesh3 m = SplitRidge(6, closed: false);
            DMesh3 first = Shell(m, D, "first");
            double v = Invariance.Volume(first);
            foreach (Similarity sim in Similarity.All())
            {
                DMesh3 back = Invariance.MappedBack(Shell(Invariance.Transformed(m, sim), sim.ApplyLength(D), sim.Name), sim);
                Assert.True(Math.Abs(Invariance.Volume(back) - v) < 1e-5 * v, sim.Name);
                if (sim.IsExact) Assert.Equal("", Invariance.Difference(first, back));
            }
            var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = MeshMiteredOffset.OffsetModes.DoubleSided, Distance = D };
            Assert.True(op.Compute() && op.Compute());
            Assert.Equal("", Invariance.Difference(first, op.Result));
        }
    }
}
