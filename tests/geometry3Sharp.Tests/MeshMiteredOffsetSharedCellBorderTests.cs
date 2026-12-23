using System;
using System.Linq;
using g3;
using gs;
using Xunit;
namespace geometry3Sharp.Tests
{
    // (#2363) DoubleSided on closed solids covers smooth regions with cells that share their walls. Where such a region ends at a vertex with convex and concave edges, pieces of the offset were
    // missing: a slit or notch down to the vertex, and the offset was refused ("result vertex distance ... is below offset distance bound"). Public API only.
    public class MeshMiteredOffsetSharedCellBorderTests
    {
        // a barrel of rings x sides vertices with flat ends. ringNoise: each ring gets its own radius, else each column does. Every quad is split at random
        internal static DMesh3 Barrel(int seed, int sides, int rings, double noise, bool ringNoise)
        {
            var r = new Random(seed);
            var m = new DMesh3();
            double[] ring = Enumerable.Range(0, rings).Select(_ => r.NextDouble() - .5).ToArray(), column = Enumerable.Range(0, sides).Select(_ => r.NextDouble() - .5).ToArray();
            var id = new int[rings, sides];
            for (int i = 0; i < rings; i++)
                for (int j = 0; j < sides; j++)
                {
                    double a = 2 * Math.PI * j / sides, t = (double)i / (rings - 1);
                    double radius = 3 + .8 * Math.Sin(Math.PI * t) + noise * (ringNoise ? ring[i] : column[j]);
                    id[i, j] = m.AppendVertex(new Vector3d(radius * Math.Cos(a), radius * Math.Sin(a), 8 * t));
                }
            for (int i = 0; i + 1 < rings; i++)
                for (int j = 0; j < sides; j++)
                {
                    int k = (j + 1) % sides;
                    if (r.Next(2) == 0) { m.AppendTriangle(id[i, j], id[i, k], id[i + 1, k]); m.AppendTriangle(id[i, j], id[i + 1, k], id[i + 1, j]); }
                    else { m.AppendTriangle(id[i, j], id[i, k], id[i + 1, j]); m.AppendTriangle(id[i, k], id[i + 1, k], id[i + 1, j]); }
                }
            int bottom = m.AppendVertex(new Vector3d(0, 0, 0)), top = m.AppendVertex(new Vector3d(0, 0, 8));
            for (int j = 0; j < sides; j++)
            {
                int k = (j + 1) % sides;
                m.AppendTriangle(bottom, id[0, k], id[0, j]);
                m.AppendTriangle(top, id[rings - 1, j], id[rings - 1, k]);
            }
            return m;
        }

        // each was refused before: the first four with a vertex at 0.01 d from the input, the last two at 0.76 d and 0.85 d
        [Theory]
        [InlineData(14, 8, 13, 0.3, true, 0.2)]
        [InlineData(94, 16, 9, 0.1, true, 0.2)]
        [InlineData(190, 17, 10, 0.3, true, 0.05)]
        [InlineData(198, 9, 13, 0.02, true, 0.4)]
        [InlineData(51, 11, 12, 0.1, false, 0.1)]
        [InlineData(191, 13, 12, 0.1, false, 0.1)]
        public void Barrel_DoubleSided_HasNoHoleWhereTheSmoothRegionEnds(int seed, int sides, int rings, double noise, bool ringNoise, double d)
        {
            DMesh3 m = Barrel(seed, sides, rings, noise, ringNoise);
            var volume = new double[3];
            var modes = new[] { MeshMiteredOffset.OffsetModes.Outward, MeshMiteredOffset.OffsetModes.Inward, MeshMiteredOffset.OffsetModes.DoubleSided };
            for (int k = 0; k < 3; k++)
            {
                var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = modes[k], Distance = d };
                op.Compute();
                Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, modes[k] + ": " + op.Status + " " + op.Error);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
                var oracle = MiteredOffsetOracle.CheckSampledContainment(m, op.Result, modes[k], d, op.MiterLimit);
                Assert.True(oracle.Passed, modes[k] + ": " + oracle.FailureSummary);
                volume[k] = Invariance.Volume(op.Result);
            }
            // the shell is what the outward offset adds and the inward offset removes; both are built without the shared cells
            double shell = volume[0] - volume[1];
            Assert.True(Math.Abs(volume[2] - shell) < 1e-5 * shell, "shell " + volume[2] + " against " + shell);
        }
    }
}
