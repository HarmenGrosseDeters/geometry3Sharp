using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;
namespace geometry3Sharp.Tests
{
    // (#2363) A vertex on a straight, nearly flat crease between two planes whose faces are planar only up to rounding (real model 42882): it has two convex edges, but no corner polyhedron, and a
    // hair-thin hole down to the vertex stayed between the wedges of the two edges. The offset was refused ("result vertex distance (0*d)"). Members of master only.
    public class MeshMiteredOffsetFlatCreaseTests
    {
        const double D = 0.1;

        // a prism whose top is a roof of 0.01 to 0.2 degrees with a straight crease through the vertex at the origin; one or two faces' edges on each side, heights with noise of 1e-7 to 1e-5 d.
        // valley: the heights with the other sign, so that Inward builds the crease
        static DMesh3 Roof(int seed, bool valley)
        {
            var r = new Random(seed * 7919 + 5);
            double L(double a, double b) => a * Math.Pow(b / a, r.NextDouble());
            double slope = L(2e-4, 4e-3), noise = L(3e-7, 1e-5) * D, turn = (r.NextDouble() - .5) * .02;
            var spokes = new List<(double angle, double length)> { (-Math.PI / 2 + turn, L(.15, 3) * D) };
            int right = 1 + r.Next(2);
            for (int i = 0; i < right; i++) spokes.Add((-Math.PI / 2 + turn + Math.PI * (i + .3 + .4 * r.NextDouble()) / right, L(1, 12) * D));
            spokes.Add((Math.PI / 2 + turn, L(.15, 3) * D));
            int left = 1 + r.Next(2);
            for (int i = 0; i < left; i++) spokes.Add((Math.PI / 2 + turn + Math.PI * (i + .3 + .4 * r.NextDouble()) / left, L(1, 12) * D));
            int n = spokes.Count;
            var m = new DMesh3();
            for (int i = 0; i < n; i++)
            {
                (double angle, double length) = spokes[i];
                double z = i == 0 || i == right + 1 ? 0 : -slope * Math.Max(0, -length * Math.Cos(angle - turn));
                m.AppendVertex(new Vector3d(length * Math.Cos(angle), length * Math.Sin(angle), (valley ? -1 : 1) * (z + noise * (r.NextDouble() - .5))));
            }
            for (int i = 0; i < n; i++) m.AppendVertex(new Vector3d(m.GetVertex(i).x, m.GetVertex(i).y, -.7));
            int bottom = m.AppendVertex(new Vector3d(0, 0, -.7)), top = m.AppendVertex(Vector3d.Zero);
            for (int i = 0; i < n; i++)
            {
                int j = (i + 1) % n;
                m.AppendTriangle(i, n + i, n + j);
                m.AppendTriangle(i, n + j, j);
                m.AppendTriangle(bottom, n + j, n + i);
                m.AppendTriangle(top, i, j);
            }
            return m;
        }

        static DMesh3 Offset(DMesh3 m, MeshMiteredOffset.OffsetModes mode, double d, string label)
        {
            var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = mode, Distance = d };
            op.Compute();
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, label + ": " + op.Status + " " + op.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            MeshMiteredOffsetThinBladeTests.AssertNoNotch(op.Result, m, d, label);
            var oracle = MiteredOffsetOracle.CheckSampledContainment(m, op.Result, mode, d, op.MiterLimit);
            Assert.True(oracle.Passed, label + ": " + oracle.FailureSummary);
            return op.Result;
        }

        // each was refused before
        [Theory]
        [InlineData(1063, false)]
        [InlineData(1097, false)]
        [InlineData(1097, true)]
        [InlineData(1130, false)]
        [InlineData(1178, false)]
        [InlineData(1200, false)]
        [InlineData(142, false)]
        [InlineData(1444, false)]
        [InlineData(1468, false)]
        [InlineData(1480, false)]
        [InlineData(1492, false)]
        [InlineData(226, false)]
        [InlineData(27, false)]
        [InlineData(282, false)]
        [InlineData(444, false)]
        [InlineData(492, true)]
        [InlineData(724, false)]
        [InlineData(807, false)]
        public void VertexOnAFlatCrease_Succeeds(int seed, bool valley)
        {
            DMesh3 m = Roof(seed, valley);
            foreach (var mode in new[] { valley ? MeshMiteredOffset.OffsetModes.Inward : MeshMiteredOffset.OffsetModes.Outward, MeshMiteredOffset.OffsetModes.DoubleSided })
                Offset(m, mode, D, seed + " " + mode);
        }

        // an open sheet ends flat at its rim, so a vertex on a crease with the rim nearer than d gets no cells (they would stick out by a sliver)
        [Theory]
        [InlineData(27)]
        [InlineData(142)]
        [InlineData(226)]
        [InlineData(282)]
        public void OpenSheet_RimNearTheCreaseVertex_GetsNoCells(int seed)
        {
            DMesh3 m = Roof(seed, false);
            int top = m.MaxVertexID - 1;
            foreach (int t in new List<int>(m.TriangleIndices()))
                if (m.GetTriangle(t).a != top) m.RemoveTriangle(t);
            var op = new MeshMiteredOffset { Mesh = m, Mode = MeshMiteredOffset.OffsetModes.DoubleSided, Distance = D };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(0.0, op.FlatVertexCellReach);
        }

        [Fact]
        public void FlatCrease_InvarianceAndReuse()
        {
            DMesh3 m = Roof(1097, false);
            const MeshMiteredOffset.OffsetModes mode = MeshMiteredOffset.OffsetModes.Outward;
            DMesh3 first = Offset(m, mode, D, "first");
            double v = Invariance.Volume(first);
            foreach (Similarity sim in Similarity.All())
            {
                DMesh3 back = Invariance.MappedBack(Offset(Invariance.Transformed(m, sim), mode, sim.ApplyLength(D), sim.Name), sim);
                Assert.True(Math.Abs(Invariance.Volume(back) - v) < 1e-5 * v, sim.Name);
                if (sim.IsExact) Assert.Equal("", Invariance.Difference(first, back));
            }
            var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = mode, Distance = D };
            Assert.True(op.Compute() && op.Compute());
            Assert.Equal("", Invariance.Difference(first, op.Result));
        }
    }
}
