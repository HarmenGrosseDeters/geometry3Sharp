using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3201: the proof on cubes that an inset is empty (MeshOffset.no_point_deeper_than), before finer grids are built for it
    public class MeshOffsetEmptyProofTests
    {
        static DMesh3 Box(double x, double y, double z) =>
            new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(x, y, z)) }.Generate().MakeDMesh();

        static DMesh3 Turned(DMesh3 m, int seed)
        {
            var r = new Random(seed);
            MeshTransforms.Rotate(m, Vector3d.Zero, new Quaterniond(new Vector3d(r.NextDouble() - .5, r.NextDouble() - .5, r.NextDouble() + .1).Normalized, 360 * r.NextDouble()));
            return m;
        }

        static bool Proof(DMesh3 m, double depth, out long evaluations, bool parallel = false, long max = MeshOffset.EmptyProofMaxEvaluations, Func<bool> cancel = null)
        {
            evaluations = 0;
            return MeshOffset.no_point_deeper_than(new DMeshAABBTree3(m, true), m.CachedBounds, depth, cancel ?? (() => false), max, parallel, ref evaluations);
        }

        // a plate of half thickness 0.05, inset by 0.2 % more: the grids need a cell of 0.0001 to exclude a part between their nodes
        [Fact]
        public void InsetJustBeyondHalfThePlate_IsEmpty_WithoutAFinerGrid()
        {
            DMesh3 plate = Turned(Box(0.5, 0.3, 0.05), 1);
            var op = new MeshOffset(plate, -0.0501) { RelativeCellSize = 0.5 };
            Assert.False(op.Compute());
            Assert.Equal(MeshOffset.Status.Empty, op.ResultStatus);
            Assert.True(op.EmptyByCubes);
            Assert.False(op.RetriedAtSuggestedCell);
            Assert.InRange(op.EmptyProofEvaluations, 1, 20000);

            MeshOffset.SkipCubeProofForTests = true;
            try {
                var before = new MeshOffset(plate, -0.0501) { RelativeCellSize = 0.5 };
                before.Compute();
                Assert.Equal(MeshOffset.Status.NotResolved, before.ResultStatus);
            } finally {
                MeshOffset.SkipCubeProofForTests = false;
            }
        }

        // the largest inscribed ball of these solids is known: never a proof at its radius or below, a proof a little above it
        public static IEnumerable<object[]> Solids()
        {
            for (int seed = 0; seed < 12; ++seed)
                yield return new object[] { seed };
        }

        static DMesh3 Solid(int seed, out double radius)
        {
            var r = new Random(seed);
            DMesh3 m;
            if (seed % 3 == 0) {
                double z = 0.1 + 0.4 * r.NextDouble();
                m = Box(1, 0.5 + r.NextDouble(), z);
                radius = z;      // (Box3d has half extents)
            } else if (seed % 3 == 1) {
                // a tetrahedron: 3 V / A
                m = new DMesh3();
                for (int i = 0; i < 4; ++i)
                    m.AppendVertex(new Vector3d(i == 1 ? 1 : 0, i == 2 ? 1 : 0, i == 3 ? 1 : 0) + 0.3 * new Vector3d(r.NextDouble(), r.NextDouble(), r.NextDouble()));
                m.AppendTriangle(0, 2, 1); m.AppendTriangle(0, 1, 3); m.AppendTriangle(1, 2, 3); m.AppendTriangle(2, 0, 3);
                Vector2d va = MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex);
                radius = 3 * Math.Abs(va.x) / va.y;
            } else {
                // a box with a box shaped cavity: the middle of the cavity is far from every face and does not count
                double wall = 0.1 + 0.1 * r.NextDouble();
                m = Box(1, 1, 1);
                DMesh3 inner = Box(1 - wall, 1 - wall, 1 - wall);
                inner.ReverseOrientation();
                MeshEditor.Append(m, inner);
                // (the ball in a corner of the wall touches the three outer faces and the cavity's corner: sqrt(3) (wall - r) = r)
                radius = wall * Math.Sqrt(3) / (1 + Math.Sqrt(3));
            }
            Turned(m, seed);
            return m;
        }

        [Theory]
        [MemberData(nameof(Solids))]
        public void ProvesOnlyAboveTheLargestInscribedBall(int seed)
        {
            DMesh3 m = Solid(seed, out double radius);
            foreach (double below in new[] { 1e-9, 1e-6, 1e-3, 0.1, 0.5 })
                Assert.False(Proof(m, radius * (1 - below), out _), "a proof at " + (1 - below) + " of the radius");
            foreach (double above in new[] { 0.004, 0.05, 0.5 })
                Assert.True(Proof(m, radius * (1 + above), out long n), "no proof at " + (1 + above) + " of the radius, " + n + " cubes");
        }

        // the octahedron |x| + |y| + |z| <= 1 with its centre at (0, 0, H / 2), and four small boxes that set the root cube to [-H, H]^3 and so the centres of the cubes
        static DMesh3 Octahedron(double H)
        {
            var m = new DMesh3();
            var o = new Vector3d(0, 0, 0.5 * H);
            foreach (Vector3d v in new[] { Vector3d.AxisX, Vector3d.AxisY, -Vector3d.AxisX, -Vector3d.AxisY, Vector3d.AxisZ, -Vector3d.AxisZ })
                m.AppendVertex(o + v);
            for (int i = 0; i < 4; ++i) {
                m.AppendTriangle(i, (i + 1) % 4, 4);
                m.AppendTriangle((i + 1) % 4, i, 5);
            }
            foreach (Vector3d c in new[] { new Vector3d(H - 0.05, 0, 0), new Vector3d(0.05 - H, 0, 0), new Vector3d(0, 0, H - 0.05), new Vector3d(0, 0, 0.05 - H) })
                MeshEditor.Append(m, new TrivialBox3Generator { Box = new Box3d(c, 0.05 * Vector3d.One) }.Generate().MakeDMesh());
            return m;
        }

        // its inscribed ball (radius 1 / sqrt(3)) is centred at the corner of the cubes, so the bounds are tight there: the smallest error of a bound gives a wrong proof
        [Theory]
        [InlineData(2.6666666289989993, 1.7e-8)]     // with the root of the squared distance: proven, wrongly
        [InlineData(2.664, 1e-4)]
        [InlineData(2.664, 0.02)]
        public void TightAtTheCornerOfTheCubes_NoWrongProof(double H, double below)
        {
            DMesh3 m = Octahedron(H);
            Assert.True(m.IsClosed());
            Assert.False(Proof(m, (1 - below) / Math.Sqrt(3), out _));
            Assert.True(Proof(m, 1.01 / Math.Sqrt(3), out _));
        }

        [Fact]
        public void TightAtTheCornerOfTheCubes_TheOffsetIsNotEmpty()
        {
            var op = new MeshOffset(Octahedron(2.6666666289989993), -0.5773502634161232) { RelativeCellSize = 0.5, MaxCellRefinements = 0, RetryAtSuggestedCell = false };
            op.Compute();
            Assert.Equal(MeshOffset.Status.NotResolved, op.ResultStatus);
            Assert.False(op.EmptyByCubes);
        }

        // the deepest places are at the two ends of the box of the input
        [Fact]
        public void DeepestAtTheEndsOfTheBox_AreInTheRootCube()
        {
            DMesh3 m = Box(0.9, 0.02, 0.02);
            foreach (double x in new[] { -0.96, 0.96 })
                MeshEditor.Append(m, new TrivialBox3Generator { Box = new Box3d(new Vector3d(x, 0, 0), 0.04 * Vector3d.One) }.Generate().MakeDMesh());
            Assert.False(Proof(m, 0.039, out _));
            Assert.True(Proof(m, 0.041, out _));
        }

        // the same cubes on one thread and on several, on repeated runs, and in every frame with a scale of 2^k
        [Fact]
        public void SameCubes_ParallelRepeatedAndScaled()
        {
            DMesh3 m = Solid(4, out double radius);
            Assert.True(Proof(m, 1.01 * radius, out long serial));
            Assert.True(serial > 64);
            for (int i = 0; i < 3; ++i) {
                Assert.True(Proof(m, 1.01 * radius, out long parallel, parallel: true));
                Assert.Equal(serial, parallel);
            }
            var unit = new MeshOffset(m, -1.01 * radius) { RelativeCellSize = 0.5 };
            unit.Compute();
            Assert.True(unit.EmptyByCubes);
            foreach (Similarity s in Similarity.All()) {
                var op = new MeshOffset(Invariance.Transformed(m, s), -1.01 * radius * s.Scale) { RelativeCellSize = 0.5 };
                op.Compute();
                Assert.True(op.ResultStatus == MeshOffset.Status.Empty, s.Name + ": " + op.ResultStatus);
                if (s.IsExact)
                    Assert.Equal(unit.EmptyProofEvaluations, op.EmptyProofEvaluations);
            }
        }

        // a part that is left: the search ends without a proof and the result is that of the grids, bit for bit
        [Theory]
        [InlineData(0.9)]
        [InlineData(0.97)]
        public void APartIsLeft_TheResultIsTheSame(double part)
        {
            DMesh3 m = Solid(1, out double radius);
            double inset = part * radius;
            var op = new MeshOffset(m, -inset) { RelativeCellSize = 0.5 };
            op.Compute();
            Assert.False(op.EmptyByCubes);
            MeshOffset before;
            MeshOffset.SkipCubeProofForTests = true;
            try {
                before = new MeshOffset(m, -inset) { RelativeCellSize = 0.5 };
                before.Compute();
            } finally {
                MeshOffset.SkipCubeProofForTests = false;
            }
            Assert.True(op.EmptyProofEvaluations > 0);
            Assert.Equal(before.ResultStatus, op.ResultStatus);
            Assert.Equal(before.UsedCellSize, op.UsedCellSize);
            if (before.Result != null)
                Assert.Equal("", Invariance.Difference(before.Result, op.Result));
        }

        [Fact]
        public void ReuseLimitsAndCancel()
        {
            DMesh3 m = Solid(3, out double radius);
            var op = new MeshOffset(m, -1.01 * radius) { RelativeCellSize = 0.5 };
            op.Compute();
            long n = op.EmptyProofEvaluations;
            Assert.True(op.EmptyByCubes && n > 0);
            op.Compute();
            Assert.True(op.EmptyByCubes);
            Assert.Equal(n, op.EmptyProofEvaluations);
            op.Distance = -0.5 * radius;
            Assert.True(op.Compute());
            Assert.False(op.EmptyByCubes);
            Assert.Equal(0, op.EmptyProofEvaluations);

            // the last level needs all its cubes
            Assert.True(Proof(m, 1.01 * radius, out long all));
            Assert.True(Proof(m, 1.01 * radius, out _, max: all));
            Assert.False(Proof(m, 1.01 * radius, out _, max: all - 1));

            foreach (bool parallel in new[] { false, true })
                Assert.False(Proof(m, 1.01 * radius, out _, parallel, cancel: () => true));
            bool stop = false;
            var cancelled = new MeshOffset(m, -1.01 * radius) { RelativeCellSize = 0.5, UseParallel = false };
            cancelled.CancelF = () => stop || (stop = cancelled.EmptyProofEvaluations > 0);
            cancelled.Compute();
            Assert.Equal(MeshOffset.Status.Cancelled, cancelled.ResultStatus);
        }
    }
}
