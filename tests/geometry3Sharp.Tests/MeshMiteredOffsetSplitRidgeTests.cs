using System;
using System.Linq;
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

        // an open star whose vertex 0 lies 0.0057 from the rim, behind a narrow flat strip (the shape of DoubleSided_UnboundedCornerNextToTheRimEndsFlush)
        static DMesh3 StarAtTheRim()
        {
            var m = new DMesh3();
            foreach (var v in new[] { Vector3d.Zero, new Vector3d(0.502476, 0, 0), new Vector3d(0.755228, 0.904594, -0.154712), new Vector3d(-0.761632, 1.086087, -0.185753), new Vector3d(-1.921363, -0.000277, 0), new Vector3d(-0.314366, -0.005684, 0) })
                m.AppendVertex(v);
            foreach (var t in new[] { new Index3i(0, 1, 2), new Index3i(0, 2, 3), new Index3i(0, 3, 4), new Index3i(0, 4, 1), new Index3i(1, 4, 5) })
                m.AppendTriangle(t);
            return m;
        }

        // the rim is farther away than the corner reaches (1.0036 d): the corner is there
        [Theory]
        [InlineData(0.0027)]
        [InlineData(0.0052)]
        public void RimBeyondTheCorner_Succeeds(double d) => Shell(StarAtTheRim(), d, "star " + d);

        // the rim is nearer: the sheet ends there, and no corner may stand out past the line of the rim edge behind the strip (without the flush planes up to 0.96 d; the wedges alone reach 0.17 d)
        [Theory]
        [InlineData(0.0065)]      // (the rim at about 0.54 d)
        [InlineData(0.0075)]
        [InlineData(0.02708)]
        [InlineData(0.1)]
        public void RimWithinTheCorner_NothingStandsOutPastTheSheet(double d)
        {
            DMesh3 m = StarAtTheRim(), result = Shell(m, d, "star " + d);
            Vector3d a = m.GetVertex(5), along = (m.GetVertex(1) - a).Normalized;
            double over = 0;
            foreach (int v in result.VertexIndices())
                over = Math.Max(over, along.Cross(result.GetVertex(v) - a).z * -1 / d);
            Assert.True(over < 0.2, "a vertex " + over + " d beyond the rim");
        }

        // the rim lies within the reach of the corner over vertex 0 (1.18 and 0.88 d away): the corner ends flush there. Without it a slit stayed open down to the sheet, and the offset was still
        // reported as a success, since the distance check leaves out what is near a rim
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        public void SplitRidgeNextToTheRim_LeavesNoSlit(int which)
        {
            var points = new[] {
                new[] { (0, 0, 0), (22.713, 0.4362, -0.0051), (5.0762, 0.1102, -0.0026), (5.07, 0.2737, 0), (0.0124, 0.3549, -0.0009), (-1.2539, -0.0271, 0), (24.1449, 2.1505, 0), (0, 1.1812, -0.0011), (0, -5.0774, -0.4683) },
                new[] { (0, 0, 0), (34.7613, 0.3962, -0.0067), (10.8917, 0.1514, -0.0018), (10.879, 0.5468, 0), (0.0132, 0.3779, 0), (-10.8917, -0.1476, 0), (37.8937, 3.2337, 0), (0, 0.8764, -0.0034), (0, -3.1737, -0.2828) } };
            DMesh3 m = FromPoints(points[which]);
            NoSlitOverTheOrigin(m, Shell(m, 1, "sheet " + which));
        }

        // a small separate triangle lies next to the corner: its rim is not the end of the sheet. Where it cut the corner or kept it out, a slit was reported as a success
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        public void SplitRidgeNextToASecondSheet_LeavesNoSlit(int which)
        {
            var points = new[] {
                new[] { (0, 0, 0), (38.5508, 0.3652, -0.0053), (9.5499, 0.1166, -0.0027), (9.5274, 0.6656, 0), (0.0159, 0.454, -0.0005), (-9.5499, -0.1162, 0), (41.1912, 4.3264, 0), (0, 9.5506, -0.0194), (0, -9.5506, -0.4887), (-2.7301, 1.5185, -0.4312), (-1.9231, 2.0307, -1.2009), (-0.3298, 0.1694, -0.4587) },
                new[] { (0, 0, 0), (67.1517, 1.9965, -0.0053), (19.9116, 0.6557, -0.0092), (19.8558, 1.6283, 0), (0.0133, 0.3803, -0.0004), (-19.9117, -0.6524, 0), (72.6603, 8.5203, 0), (0, 19.9224, -0.167), (0, -19.9224, -0.5221), (-0.9638, -0.8663, -0.0222), (-0.7365, -0.8799, -0.1338), (-0.7527, -0.5906, -0.0889) } };
            DMesh3 m = FromPoints(points[which]);
            m.AppendTriangle(9, 10, 11);
            NoSlitOverTheOrigin(m, Shell(m, 1, "two sheets " + which));
        }

        // a small hole beside the corner, less than d away: its far side faces the vertex and is not the end of the sheet
        [Theory]
        [InlineData(0.3)]
        [InlineData(0.6)]
        public void SplitRidgeNextToAHole_LeavesNoSlit(double away)
        {
            DMesh3 m = FromPoints(new[] { (0, 0, 0), (38.5508, 0.3652, -0.0053), (9.5499, 0.1166, -0.0027), (9.5274, 0.6656, 0), (0.0159, 0.454, -0.0005), (-9.5499, -0.1162, 0), (41.1912, 4.3264, 0), (0, 9.5506, -0.0194), (0, -9.5506, -0.4887) });
            int t = m.FindTriangle(5, 8, 1);
            Vector3d n = m.GetTriNormal(t), o = m.GetVertex(8);
            m.RemoveTriangle(t, bRemoveIsolatedVertices: false);
            int[] outer = { 5, 8, 1 }, hole = new int[3];
            var at = new[] { new Vector2d(-0.1, -away), new Vector2d(0, -away - 0.1), new Vector2d(0.1, -away) };
            for (int i = 0; i < 3; ++i)
                hole[i] = m.AppendVertex(new Vector3d(at[i].x, at[i].y, o.z - (n.x * (at[i].x - o.x) + n.y * (at[i].y - o.y)) / n.z));
            for (int i = 0; i < 3; ++i) {
                int k = (i + 1) % 3;
                m.AppendTriangle(outer[i], outer[k], hole[k]);
                m.AppendTriangle(outer[i], hole[k], hole[i]);
            }
            NoSlitOverTheOrigin(m, Shell(m, 1, "hole " + away));
        }

        // d = 1. The oracle leaves out what is near a rim, and a slit is thin: the points nearer than d over vertex 0 (the origin), between the normals of its faces, belong to the shell
        static void NoSlitOverTheOrigin(DMesh3 m, DMesh3 result)
        {
            var shell = new DMeshAABBTree3(result, true);
            Vector3d[] normals = m.VtxTrianglesItr(0).Select(t => m.GetTriNormal(t)).ToArray();
            var random = new Random(1);
            for (int i = 0; i < 1000; ++i) {
                Vector3d p = Vector3d.Zero;
                foreach (Vector3d f in normals)
                    p += random.NextDouble() * random.NextDouble() * f;
                p = (i % 2 == 0 ? 0.9 : -0.9) * random.NextDouble() * p.Normalized;
                Assert.True(shell.WindingNumber(p) > 0.5, "a slit at " + p);
            }
        }

        // the vertices of SplitRidge as numbers (and more vertices without triangles)
        static DMesh3 FromPoints((double x, double y, double z)[] points)
        {
            var m = new DMesh3();
            foreach (var (x, y, z) in points) m.AppendVertex(new Vector3d(x, y, z));
            foreach (var (a, b, c) in new[] { (0, 1, 2), (0, 2, 3), (0, 3, 4), (0, 4, 5), (0, 5, 1), (1, 6, 2), (2, 6, 3), (3, 6, 7), (3, 7, 4), (4, 7, 5), (5, 8, 1) })
                m.AppendTriangle(a, b, c);
            return m;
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
