using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// (#2641) The rounding of a mitered offset left one degenerate triangle that no single move removes, and the offset was refused (RoundingNotClean). The last run, with the conflict search and
    /// its joint sample, was only made for crossings and contacts. Blocks with a gently waved top, turned and stored in single precision as in an STL file. Public API only.
    /// </summary>
    public class MeshMiteredOffsetDegenerateLeftTests
    {
        // the block of seed: n by n cells on the unit square
        internal static DMesh3 Block(int seed)
        {
            var r = new Random(seed * 7919 + 1);
            double U(double a, double b) => a + (b - a) * r.NextDouble();
            int n = r.Next(8, 20), N = n + 1, low = N * N;
            double height = Math.Pow(10, U(-3, -1)), k1 = U(1, 7), k2 = U(1, 7), phase = U(0, 6);
            var m = new DMesh3();
            for (int i = 0; i < low; i++) {
                double x = (double)(i / N) / n, y = (double)(i % N) / n;
                m.AppendVertex(new Vector3d(x, y, .3 + height * (Math.Sin(k1 * x + phase) + Math.Cos(k2 * y))));
            }
            for (int i = 0; i < low; i++)
                m.AppendVertex(new Vector3d((double)(i / N) / n, (double)(i % N) / n, 0));
            for (int i = 0; i < n; i++)
                for (int j = 0; j < n; j++) {
                    int a = i * N + j, b = a + N, c = b + 1, d = a + 1;
                    m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d);
                    m.AppendTriangle(low + a, low + c, low + b); m.AppendTriangle(low + a, low + d, low + c);
                }
            for (int k = 0; k < n; k++)
                foreach (var (a, b) in new[] { (k * N, (k + 1) * N), ((k + 1) * N + n, k * N + n), (k + 1, k), (n * N + k, n * N + k + 1) }) {
                    m.AppendTriangle(low + a, low + b, b); m.AppendTriangle(low + a, b, a);
                }
            var turn = new Quaterniond(new Vector3d(U(-1, 1), U(-1, 1), U(-1, 1)).Normalized, U(0, 360));
            MeshTransforms.Rotate(m, Vector3d.Zero, turn);
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                m.SetVertex(v, new Vector3d((float)p.x, (float)p.y, (float)p.z));
            }
            return m;
        }

        static DMesh3 Offset(MeshMiteredOffset op, string label)
        {
            op.Compute();
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, label + ": " + op.Status + " " + op.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            var oracle = MiteredOffsetOracle.CheckSampledContainment(op.Mesh, op.Result, op.Mode, op.Distance, op.MiterLimit);
            Assert.True(oracle.Passed, label + ": " + oracle.FailureSummary);
            return op.Result;
        }

        [Theory]
        [InlineData(22300, MeshMiteredOffset.OffsetModes.Inward, 0.005)]
        [InlineData(22324, MeshMiteredOffset.OffsetModes.Inward, 0.005)]
        [InlineData(76, MeshMiteredOffset.OffsetModes.Outward, 0.005)]
        [InlineData(11132, MeshMiteredOffset.OffsetModes.DoubleSided, 0.005)]
        [InlineData(22300, MeshMiteredOffset.OffsetModes.DoubleSided, 0.005)]
        public void DegenerateTriangleLeft_IsRepaired(int seed, MeshMiteredOffset.OffsetModes mode, double share)
        {
            DMesh3 m = Block(seed);
            Offset(new MeshMiteredOffset { Mesh = m, Mode = mode, Distance = share * m.CachedBounds.DiagonalLength }, seed + " " + mode);
        }

        // the runs before have tried the other edit orders already; the last run uses the joint sample instead of repeating them
        // the runs before have tried the other edit orders already; the last run uses the joint sample instead of repeating them
        // Slow: 4 to 6 s for one offset; none of 1,406 offsets of smaller blocks is refused with every order
        [Fact]
        [Trait("Category", "Slow")]
        public void WithRetryOrders_TheLastRunRepairsItToo()
        {
            DMesh3 m = Block(11132);
            Offset(new MeshMiteredOffset { Mesh = m, Mode = MeshMiteredOffset.OffsetModes.DoubleSided, Distance = 0.005 * m.CachedBounds.DiagonalLength, RepairRetryOrders = 3 }, "retry orders");
        }

        [Fact]
        public void Reuse_GivesTheSameBits()
        {
            DMesh3 m = Block(22300);
            var op = new MeshMiteredOffset { Mesh = m, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.005 * m.CachedBounds.DiagonalLength };
            DMesh3 first = Offset(op, "first");
            Assert.True(op.Compute());
            Assert.Equal("", Invariance.Difference(first, op.Result));
        }

        [Fact]
        public void PowerOfTwoScale_GivesTheSameBits()
        {
            DMesh3 m = Block(22300);
            var op = new MeshMiteredOffset { Mesh = m, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.005 * m.CachedBounds.DiagonalLength };
            Assert.True(op.Compute(), op.Error);
            DMesh3 large = new DMesh3(m);
            MeshTransforms.Scale(large, 1024);
            DMesh3 result = Offset(new MeshMiteredOffset { Mesh = large, Mode = op.Mode, Distance = 1024 * op.Distance }, "large");
            MeshTransforms.Scale(result, 1.0 / 1024);
            Assert.Equal("", Invariance.Difference(op.Result, result));
        }
    }
}
