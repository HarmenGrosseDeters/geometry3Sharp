using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class QualityMesh2CoarseningFastPathTests
    {
        static double ReferenceTriMinSin2(Vector2d a, Vector2d b, Vector2d c)
        {
            double qx = b.x - a.x, qy = b.y - a.y, rx = c.x - a.x, ry = c.y - a.y;
            if (qx == 0 && qy == 0 && rx == 0 && ry == 0) return 0;
            int ex = QualityMesh2.Refiner.ScaleOf(qx, qy, rx, ry);
            var q0 = new Vector2d(ExactPoint3.ScaleB(qx, -ex), ExactPoint3.ScaleB(qy, -ex));
            var r0 = new Vector2d(ExactPoint3.ScaleB(rx, -ex), ExactPoint3.ScaleB(ry, -ex));
            double area2 = 2.0 * (0.5 * (q0.x * r0.y - q0.y * r0.x));
            if (!(area2 > 0)) return 0;
            Vector2d[] pts = { Vector2d.Zero, q0, r0 };
            double best = double.MaxValue;
            for (int j = 0; j < 3; ++j) {
                var p = pts[j]; var q = pts[(j + 1) % 3]; var r = pts[(j + 2) % 3];
                double l1 = (q - p).LengthSquared, l2 = (r - p).LengthSquared;
                double s2 = area2 * area2 / (l1 * l2);
                if (s2 < best) best = s2;
            }
            return best;
        }

        static bool ReferenceExceedsScaledArea(Vector2d a, Vector2d b, Vector2d c, double maxArea)
        {
            if (double.IsPositiveInfinity(maxArea)) return false;
            double qx = b.x - a.x, qy = b.y - a.y, rx = c.x - a.x, ry = c.y - a.y;
            if (qx == 0 && qy == 0 && rx == 0 && ry == 0) return false;
            int ex = QualityMesh2.Refiner.ScaleOf(qx, qy, rx, ry);
            qx = ExactPoint3.ScaleB(qx, -ex); qy = ExactPoint3.ScaleB(qy, -ex);
            rx = ExactPoint3.ScaleB(rx, -ex); ry = ExactPoint3.ScaleB(ry, -ex);
            double localArea = 0.5 * (qx * ry - qy * rx);
            double scaledBound = ExactPoint3.ScaleB(maxArea, -2 * ex);
            if (double.IsPositiveInfinity(scaledBound)) return false;
            return localArea > scaledBound * (1.0 - 1.0 / (1L << 40));
        }

        static void AssertValidMesh(ConstrainedMesh2 mesh, string label)
        {
            Assert.NotNull(mesh);
            Assert.True(mesh.TriangleCount > 0, $"{label}: empty mesh");
            Assert.Empty(mesh.BadTriangles);
            for (int i = 0; i < mesh.Vertices.Count; ++i) {
                var p = mesh.Vertices[i];
                Assert.True(!double.IsNaN(p.x) && !double.IsInfinity(p.x)
                    && !double.IsNaN(p.y) && !double.IsInfinity(p.y), $"{label}: non-finite vertex[{i}]");
            }
            for (int t = 0; t < mesh.Triangles.Count; ++t) {
                var tri = mesh.Triangles[t];
                Assert.True(ExactPredicates.Orient2d(mesh.Vertices[tri.a], mesh.Vertices[tri.b], mesh.Vertices[tri.c]) > 0,
                    $"{label}: non-CCW triangle[{t}]");
            }
        }

        static void AssertNoTriangleInsideBox(ConstrainedMesh2 mesh, double x0, double y0, double x1, double y1, string label)
        {
            for (int t = 0; t < mesh.Triangles.Count; ++t) {
                var tri = mesh.Triangles[t];
                double cx = (mesh.Vertices[tri.a].x + mesh.Vertices[tri.b].x + mesh.Vertices[tri.c].x) / 3.0;
                double cy = (mesh.Vertices[tri.a].y + mesh.Vertices[tri.b].y + mesh.Vertices[tri.c].y) / 3.0;
                Assert.False(cx > x0 && cx < x1 && cy > y0 && cy < y1,
                    $"{label}: triangle[{t}] centroid ({cx},{cy}) lies inside hole [{x0},{x1}]x[{y0},{y1}]");
            }
        }

        static void AssertBitIdentical(ConstrainedMesh2 a, ConstrainedMesh2 b, string label)
        {
            Assert.NotNull(a);
            Assert.NotNull(b);
            Assert.Equal(a.Vertices.Count, b.Vertices.Count);
            Assert.Equal(a.TriangleCount, b.TriangleCount);
            Assert.Equal(a.Subsegments.Count, b.Subsegments.Count);
            Assert.Equal(a.TriangleLabels.Count, b.TriangleLabels.Count);
            Assert.Equal(a.Neighbours.Count, b.Neighbours.Count);
            for (int i = 0; i < a.Vertices.Count; ++i) {
                Assert.True(
                    BitConverter.DoubleToInt64Bits(a.Vertices[i].x) == BitConverter.DoubleToInt64Bits(b.Vertices[i].x)
                    && BitConverter.DoubleToInt64Bits(a.Vertices[i].y) == BitConverter.DoubleToInt64Bits(b.Vertices[i].y),
                    $"{label}: vertex[{i}] bit mismatch");
            }
            for (int i = 0; i < a.Triangles.Count; ++i) {
                Assert.True(a.Triangles[i] == b.Triangles[i], $"{label}: triangle[{i}] mismatch");
                Assert.Equal(a.TriangleLabels[i], b.TriangleLabels[i]);
                Assert.True(a.Neighbours[i] == b.Neighbours[i], $"{label}: neighbours[{i}] mismatch");
            }
            for (int i = 0; i < a.Subsegments.Count; ++i) {
                Assert.Equal(a.Subsegments[i].A, b.Subsegments[i].A);
                Assert.Equal(a.Subsegments[i].B, b.Subsegments[i].B);
                Assert.Equal(a.Subsegments[i].Marker, b.Subsegments[i].Marker);
            }
        }

        static ConstrainedMesh2Input MakeSquareWithHoleAndInternalRegion()
        {
            var input = new ConstrainedMesh2Input();
            // Outer square [0, 1]^2
            input.Points.Add(new Vector2d(0, 0));
            input.Points.Add(new Vector2d(1, 0));
            input.Points.Add(new Vector2d(1, 1));
            input.Points.Add(new Vector2d(0, 1));
            // Inner square hole [0.35, 0.55]^2
            input.Points.Add(new Vector2d(0.35, 0.35));
            input.Points.Add(new Vector2d(0.55, 0.35));
            input.Points.Add(new Vector2d(0.55, 0.55));
            input.Points.Add(new Vector2d(0.35, 0.55));
            // Internal constrained divider segment splitting the domain into two region tags
            input.Points.Add(new Vector2d(0.75, 0));
            input.Points.Add(new Vector2d(0.75, 1));
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
            input.Rings.Add(new Mesh2Ring(new[] { 4, 5, 6, 7 }, hole: true));
            input.Segments.Add(new Mesh2Segment(8, 9, marker: 7));
            input.Regions.Add(Mesh2Region.BySeed(new Vector2d(0.15, 0.5), label: 1, maxArea: 1.0 / 1200.0));
            input.Regions.Add(Mesh2Region.BySeed(new Vector2d(0.88, 0.5), label: 2, maxArea: 1.0 / 1600.0));
            return input;
        }

        [Fact]
        public void ScaleBFast_And_Pow2OrZero_MatchExactPoint3ScaleB_BitForBit()
        {
            // Boundary and extreme-integer checks for Pow2OrZero normal exponent range [-1022, 1023]
            Assert.Equal(0.0, QualityMesh2.Refiner.Pow2OrZero(int.MinValue));
            Assert.Equal(0.0, QualityMesh2.Refiner.Pow2OrZero(int.MaxValue));
            Assert.Equal(0.0, QualityMesh2.Refiner.Pow2OrZero(-1023));
            Assert.NotEqual(0.0, QualityMesh2.Refiner.Pow2OrZero(-1022));
            Assert.NotEqual(0.0, QualityMesh2.Refiner.Pow2OrZero(1023));
            Assert.Equal(0.0, QualityMesh2.Refiner.Pow2OrZero(1024));

            var xs = new List<double> {
                0.0, -0.0, 1.0, -1.0, 1.5, -Math.PI,
                double.Epsilon, -double.Epsilon,
                BitConverter.Int64BitsToDouble(0x000FFFFFFFFFFFFFL),  // largest subnormal
                BitConverter.Int64BitsToDouble(0x0010000000000000L),  // smallest normal (2^-1022)
                double.MaxValue, -double.MaxValue,
                double.PositiveInfinity, double.NegativeInfinity, double.NaN
            };
            var rng = new Random(199001);
            for (int i = 0; i < 64; ++i) {
                int exp = rng.Next(-1074, 1024);
                double m = 1.0 + rng.NextDouble();
                double v = ExactPoint3.ScaleB(m, exp);
                xs.Add(v);
                xs.Add(-v);
            }
            int[] exponents = {
                int.MinValue, -2048, -1080, -1075, -1074, -1023, -1022, -1021, -500, -64, -1,
                0, 1, 64, 500, 1022, 1023, 1024, 2048, int.MaxValue
            };
            foreach (double x in xs) {
                foreach (int n in exponents) {
                    double expected = ExactPoint3.ScaleB(x, n);
                    double actual = QualityMesh2.Refiner.ScaleBFast(x, n);
                    if (double.IsNaN(expected)) {
                        Assert.True(double.IsNaN(actual), $"NaN mismatch at x={x}, n={n}");
                    } else {
                        Assert.Equal(
                            BitConverter.DoubleToInt64Bits(expected),
                            BitConverter.DoubleToInt64Bits(actual));
                    }
                }
            }
        }

        [Fact]
        public void TriMinSin2Local_And_ExceedsScaledAreaFromLocal_MatchReference_BitForBit()
        {
            var rng = new Random(199002);
            // Includes extreme scales (2^-1050, 2^-600, 2^600) where -ex or -2*ex falls outside Pow2OrZero's [-1022, 1023]
            double[] scales = {
                ExactPoint3.ScaleB(1.0, -1050), ExactPoint3.ScaleB(1.0, -600),
                ExactPoint3.ScaleB(1.0, -500), ExactPoint3.ScaleB(1.0, -50), 1.0,
                ExactPoint3.ScaleB(1.0, 50), ExactPoint3.ScaleB(1.0, 500), ExactPoint3.ScaleB(1.0, 600)
            };
            foreach (double sc in scales) {
                for (int i = 0; i < 80; ++i) {
                    var a = new Vector2d((rng.NextDouble() - 0.5) * sc, (rng.NextDouble() - 0.5) * sc);
                    var b = new Vector2d(a.x + (rng.NextDouble() - 0.5) * sc, a.y + (rng.NextDouble() - 0.5) * sc);
                    var c = new Vector2d(a.x + (rng.NextDouble() - 0.5) * sc, a.y + (rng.NextDouble() - 0.5) * sc);
                    double refS2 = ReferenceTriMinSin2(a, b, c);
                    double fastS2 = QualityMesh2.Refiner.TriMinSin2Local(a, b, c, out int ex, out double localArea);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(refS2), BitConverter.DoubleToInt64Bits(fastS2));

                    double triArea = ExactPoint3.ScaleB(Math.Max(double.Epsilon, Math.Abs(localArea)), 2 * ex);
                    foreach (double mult in new[] { 0.5, 0.999999999999, 1.0, 1.000000000001, 2.0, double.PositiveInfinity }) {
                        double maxA = double.IsPositiveInfinity(mult) || double.IsInfinity(triArea * mult)
                            ? double.PositiveInfinity : Math.Max(double.Epsilon, triArea * mult);
                        bool refEx = ReferenceExceedsScaledArea(a, b, c, maxA);
                        bool fastEx = QualityMesh2.Refiner.ExceedsScaledAreaFromLocal(localArea, ex, maxA);
                        Assert.Equal(refEx, fastEx);
                    }
                }
            }
            // Extreme sliver where one edge length squared underflows to 0
            var sa = new Vector2d(0, 0);
            var sb = new Vector2d(1, 0);
            var scSliver = new Vector2d(0, ExactPoint3.ScaleB(1.0, -600));
            Assert.Equal(
                BitConverter.DoubleToInt64Bits(ReferenceTriMinSin2(sa, sb, scSliver)),
                BitConverter.DoubleToInt64Bits(QualityMesh2.Refiner.TriMinSin2Local(sa, sb, scSliver, out _, out _)));

            // Degenerate zero-edge and collinear cases
            var z = new Vector2d(3.25, -7.5);
            Assert.Equal(0.0, QualityMesh2.Refiner.TriMinSin2Local(z, z, z, out int ex0, out double area0));
            Assert.False(QualityMesh2.Refiner.ExceedsScaledAreaFromLocal(area0, ex0, 1e-10));
            Assert.Equal(0.0, QualityMesh2.Refiner.TriMinSin2Local(new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(2, 0), out _, out _));
        }

        [Theory]
        [InlineData(false, true)]
        [InlineData(false, false)]
        [InlineData(true, true)]
        [InlineData(true, false)]
        public void CoarseningFastPath_BitIdenticalAcrossThreads_Reuse_And_MultiRegionHole(bool local, bool conforming)
        {
            var input = MakeSquareWithHoleAndInternalRegion();
            var q0 = new QualityMesh2 {
                MinAngle = 30, MaxAngle = 115, Conforming = conforming, CoarseningRounds = 0
            };
            var q1 = new QualityMesh2 {
                MinAngle = 30, MaxAngle = 115, Conforming = conforming,
                CoarseningRounds = 100, CoarseningLocalSmoothing = local, CoarseningMaxThreads = 1
            };
            var q2 = new QualityMesh2 {
                MinAngle = 30, MaxAngle = 115, Conforming = conforming,
                CoarseningRounds = 100, CoarseningLocalSmoothing = local, CoarseningMaxThreads = 2
            };
            var q4 = new QualityMesh2 {
                MinAngle = 30, MaxAngle = 115, Conforming = conforming,
                CoarseningRounds = 100, CoarseningLocalSmoothing = local, CoarseningMaxThreads = 4
            };

            int? prevMin = QualityMesh2.Refiner.SpecMinVerticesForTests;
            QualityMesh2.Refiner.SpecMinVerticesForTests = 200;
            try {
                QualityMesh2.Refiner.SiftMismatchForTests = 0;
                var r0 = q0.Compute(input);
                var r1 = q1.Compute(input);
                Array.Clear(QualityMesh2.Refiner.SpecCountsForTests, 0, 9);
                var r2 = q2.Compute(input);
                long specSiftEvaluated = QualityMesh2.Refiner.SpecCountsForTests[3];
                var r4 = q4.Compute(input);
                // Reuse: second Compute on same instance equals first bit-for-bit
                var r1Again = q1.Compute(input);
                var r2Again = q2.Compute(input);

                string tag = $"local={local} conf={conforming}";
                Assert.Equal(Triangulation2Status.Success, r1.Status);
                AssertValidMesh(r1.Mesh, tag);
                AssertNoTriangleInsideBox(r1.Mesh, 0.35, 0.35, 0.55, 0.55, tag);
                // Region labels 1 (x < 0.75) and 2 (x > 0.75) must both survive on their sides of the divider
                int leftCount = 0, rightCount = 0;
                for (int t = 0; t < r1.Mesh.Triangles.Count; ++t) {
                    var tri = r1.Mesh.Triangles[t];
                    double cx = (r1.Mesh.Vertices[tri.a].x + r1.Mesh.Vertices[tri.b].x + r1.Mesh.Vertices[tri.c].x) / 3.0;
                    if (cx < 0.75) { Assert.Equal(1, r1.Mesh.TriangleLabels[t]); ++leftCount; }
                    else { Assert.Equal(2, r1.Mesh.TriangleLabels[t]); ++rightCount; }
                }
                Assert.True(leftCount > 0 && rightCount > 0, $"{tag}: missing region triangles");
                Assert.True(r1.Mesh.Vertices.Count < r0.Mesh.Vertices.Count,
                    $"{tag}: expected coarsening to reduce vertices");
                Assert.True(specSiftEvaluated > 0,
                    $"{tag}: expected speculative parallel sift path to execute");
                Assert.Equal(0, QualityMesh2.Refiner.SiftMismatchForTests);
                AssertBitIdentical(r1.Mesh, r2.Mesh, $"{tag} 1T-vs-2T");
                AssertBitIdentical(r1.Mesh, r4.Mesh, $"{tag} 1T-vs-4T");
                AssertBitIdentical(r1.Mesh, r1Again.Mesh, $"{tag} reuse-1T");
                AssertBitIdentical(r1.Mesh, r2Again.Mesh, $"{tag} reuse-2T");
            } finally {
                QualityMesh2.Refiner.SpecMinVerticesForTests = prevMin;
                Array.Clear(QualityMesh2.Refiner.SpecCountsForTests, 0, 9);
            }
        }

        [Fact]
        public void CoarseningFastPath_Invariance_UnderPowerOfTwoScaling_And_SimilarityAll2D()
        {
            var baseInput = new ConstrainedMesh2Input();
            baseInput.Points.Add(new Vector2d(0, 0));
            baseInput.Points.Add(new Vector2d(1, 0));
            baseInput.Points.Add(new Vector2d(1, 1));
            baseInput.Points.Add(new Vector2d(0, 1));
            baseInput.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));

            var baseQmGlobal = new QualityMesh2 {
                MinAngle = 30, MaxArea = 1.0 / 600.0, Conforming = true,
                CoarseningRounds = 100, CoarseningLocalSmoothing = false, CoarseningMaxThreads = 2
            };
            var baseQmLocal = new QualityMesh2 {
                MinAngle = 30, MaxArea = 1.0 / 600.0, Conforming = true,
                CoarseningRounds = 100, CoarseningLocalSmoothing = true, CoarseningMaxThreads = 2
            };
            int? prevMin = QualityMesh2.Refiner.SpecMinVerticesForTests;
            QualityMesh2.Refiner.SpecMinVerticesForTests = 100;
            try {
                var rBaseGlobal = baseQmGlobal.Compute(baseInput);
                var rBaseLocal = baseQmLocal.Compute(baseInput);
                Assert.Equal(Triangulation2Status.Success, rBaseGlobal.Status);
                Assert.Equal(Triangulation2Status.Success, rBaseLocal.Status);
                AssertValidMesh(rBaseGlobal.Mesh, "base-global");
                AssertValidMesh(rBaseLocal.Mesh, "base-local");

                // Exact power-of-two scaling invariance (including large/small exponents exercising ScaleBFast and Pow2OrZero)
                foreach (int exp in new[] { -200, -20, 20, 200 }) {
                    double s = ExactPoint3.ScaleB(1.0, exp);
                    var scaledInput = new ConstrainedMesh2Input();
                    foreach (var p in baseInput.Points) scaledInput.Points.Add(new Vector2d(p.x * s, p.y * s));
                    scaledInput.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
                    var qm = new QualityMesh2 {
                        MinAngle = 30, MaxArea = ExactPoint3.ScaleB(1.0 / 600.0, 2 * exp), Conforming = true,
                        CoarseningRounds = 100, CoarseningLocalSmoothing = false, CoarseningMaxThreads = 2
                    };
                    var rScaled = qm.Compute(scaledInput);
                    Assert.Equal(Triangulation2Status.Success, rScaled.Status);
                    AssertValidMesh(rScaled.Mesh, $"pow2({exp})");
                    Assert.Equal(rBaseGlobal.Mesh.TriangleCount, rScaled.Mesh.TriangleCount);
                    Assert.Equal(rBaseGlobal.Mesh.Vertices.Count, rScaled.Mesh.Vertices.Count);
                    for (int i = 0; i < rBaseGlobal.Mesh.Vertices.Count; ++i)
                        Assert.Equal(rBaseGlobal.Mesh.Vertices[i] * s, rScaled.Mesh.Vertices[i]);
                    Assert.Equal(rBaseGlobal.Mesh.Triangles, rScaled.Mesh.Triangles);
                }

                // Similarity.All2D() invariance: every frame valid; exact frames match baseline bit-for-bit
                foreach (var sim in Similarity.All2D()) {
                    var txInput = new ConstrainedMesh2Input();
                    txInput.Points.AddRange(baseInput.Points.Select(sim.Apply2d));
                    txInput.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
                    var qm = new QualityMesh2 {
                        MinAngle = 30, MaxArea = (1.0 / 600.0) * sim.Scale * sim.Scale, Conforming = true,
                        CoarseningRounds = 100, CoarseningLocalSmoothing = true, CoarseningMaxThreads = 2
                    };
                    var rTx = qm.Compute(txInput);
                    Assert.Equal(Triangulation2Status.Success, rTx.Status);
                    AssertValidMesh(rTx.Mesh, sim.Name);
                    if (!sim.IsExact) continue;
                    Assert.Equal(rBaseLocal.Mesh.Vertices.Count, rTx.Mesh.Vertices.Count);
                    for (int i = 0; i < rBaseLocal.Mesh.Vertices.Count; ++i)
                        Assert.Equal(rBaseLocal.Mesh.Vertices[i] * sim.Scale, rTx.Mesh.Vertices[i]);
                    Assert.Equal(rBaseLocal.Mesh.Triangles, rTx.Mesh.Triangles);
                }
            } finally {
                QualityMesh2.Refiner.SpecMinVerticesForTests = prevMin;
                Array.Clear(QualityMesh2.Refiner.SpecCountsForTests, 0, 9);
            }
        }

        [Fact]
        public void CoarseningFastPath_SubnormalAndZeroMinAngle_And_PinchedCorridorCavity_StayValidAndBitIdentical()
        {
            var sq = new ConstrainedMesh2Input();
            sq.Points.Add(new Vector2d(0, 0));
            sq.Points.Add(new Vector2d(1, 0));
            sq.Points.Add(new Vector2d(1, 1));
            sq.Points.Add(new Vector2d(0, 1));
            sq.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));

            int? prevMin = QualityMesh2.Refiner.SpecMinVerticesForTests;
            QualityMesh2.Refiner.SpecMinVerticesForTests = 50;
            try {
                // 1) Subnormal sin2Min (MinAngle = 1e-160 => sin^2 ~ 3e-324 < 2^-1022) and MinAngle = 0:
                //    exercises the rhs < 1e-290 direct-division branch and the MinAngle == 0 path in EvalSiftFan.
                foreach (double minAng in new[] { 1e-160, 0.0 }) {
                    var rNoCoarse = new QualityMesh2 {
                        MinAngle = minAng, MaxArea = 1.0 / 400.0, Conforming = true, CoarseningRounds = 0
                    }.Compute(sq);
                    var rSub1 = new QualityMesh2 {
                        MinAngle = minAng, MaxArea = 1.0 / 400.0, Conforming = true,
                        CoarseningRounds = 20, CoarseningLocalSmoothing = true, CoarseningMaxThreads = 1
                    }.Compute(sq);
                    var rSub2 = new QualityMesh2 {
                        MinAngle = minAng, MaxArea = 1.0 / 400.0, Conforming = true,
                        CoarseningRounds = 20, CoarseningLocalSmoothing = true, CoarseningMaxThreads = 2
                    }.Compute(sq);
                    Assert.Equal(Triangulation2Status.Success, rSub1.Status);
                    AssertValidMesh(rSub1.Mesh, $"minAngle={minAng}");
                    Assert.True(rSub1.Mesh.Vertices.Count < rNoCoarse.Mesh.Vertices.Count,
                        $"minAngle={minAng}: expected coarsening to reduce vertices");
                    AssertBitIdentical(rSub1.Mesh, rSub2.Mesh, $"minAngle={minAng} 1T-vs-2T");
                }

                // 2) Pinched-corridor domain (two close holes creating narrow channels where the union of two
                //    adjacent interior stars can share a non-edge boundary vertex, exercising duplicate-vertex rejection
                //    in the direct star-walk cavity builder).
                var pinched = new ConstrainedMesh2Input();
                pinched.Points.Add(new Vector2d(0, 0));
                pinched.Points.Add(new Vector2d(1, 0));
                pinched.Points.Add(new Vector2d(1, 1));
                pinched.Points.Add(new Vector2d(0, 1));
                // Left hole [0.15, 0.48] x [0.25, 0.75]
                pinched.Points.Add(new Vector2d(0.15, 0.25));
                pinched.Points.Add(new Vector2d(0.48, 0.25));
                pinched.Points.Add(new Vector2d(0.48, 0.75));
                pinched.Points.Add(new Vector2d(0.15, 0.75));
                // Right hole [0.52, 0.85] x [0.25, 0.75] (0.04-wide vertical channel between holes)
                pinched.Points.Add(new Vector2d(0.52, 0.25));
                pinched.Points.Add(new Vector2d(0.85, 0.25));
                pinched.Points.Add(new Vector2d(0.85, 0.75));
                pinched.Points.Add(new Vector2d(0.52, 0.75));
                pinched.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
                pinched.Rings.Add(new Mesh2Ring(new[] { 4, 5, 6, 7 }, hole: true));
                pinched.Rings.Add(new Mesh2Ring(new[] { 8, 9, 10, 11 }, hole: true));

                var rPin0 = new QualityMesh2 {
                    MinAngle = 25, MaxArea = 1.0 / 1200.0, Conforming = true, CoarseningRounds = 0
                }.Compute(pinched);
                var rPin1 = new QualityMesh2 {
                    MinAngle = 25, MaxArea = 1.0 / 1200.0, Conforming = true,
                    CoarseningRounds = 50, CoarseningLocalSmoothing = false, CoarseningMaxThreads = 1
                }.Compute(pinched);
                var rPin2 = new QualityMesh2 {
                    MinAngle = 25, MaxArea = 1.0 / 1200.0, Conforming = true,
                    CoarseningRounds = 50, CoarseningLocalSmoothing = false, CoarseningMaxThreads = 2
                }.Compute(pinched);
                Assert.Equal(Triangulation2Status.Success, rPin1.Status);
                AssertValidMesh(rPin1.Mesh, "pinched-corridor");
                AssertNoTriangleInsideBox(rPin1.Mesh, 0.15, 0.25, 0.48, 0.75, "pinched-corridor-left-hole");
                AssertNoTriangleInsideBox(rPin1.Mesh, 0.52, 0.25, 0.85, 0.75, "pinched-corridor-right-hole");
                Assert.True(rPin1.Mesh.Vertices.Count < rPin0.Mesh.Vertices.Count,
                    "pinched-corridor: expected coarsening to reduce vertices");
                AssertBitIdentical(rPin1.Mesh, rPin2.Mesh, "pinched-corridor 1T-vs-2T");
            } finally {
                QualityMesh2.Refiner.SpecMinVerticesForTests = prevMin;
                Array.Clear(QualityMesh2.Refiner.SpecCountsForTests, 0, 9);
            }
        }

        static double StepUlps(double x, int ulps)
        {
            long bits = BitConverter.DoubleToInt64Bits(x);
            if (bits < 0) bits -= ulps; else bits += ulps;
            return bits < 0 ? 0.0 : BitConverter.Int64BitsToDouble(bits);
        }

        [Fact]
        public void FanAngleBelowMin_MatchesDirectDivision_OnAdversarialAndSubnormalInputs()
        {
            // Explicit subnormal rhs counterexample (kills M3: removing rhs >= 1e-290 makes rhs*(1-1e-13) round back to rhs):
            // 99*2^-1074 / 100.0 rounds to 2^-1074 == sin2Min (false), whereas a2sq < rhs is true.
            double minSub = BitConverter.Int64BitsToDouble(1);
            Assert.False(QualityMesh2.Refiner.FanAngleBelowMin(BitConverter.Int64BitsToDouble(99), 100.0, minSub));
            Assert.True(QualityMesh2.Refiner.FanAngleBelowMin(BitConverter.Int64BitsToDouble(49), 100.0, minSub));

            double[] maxProds = {
                0.25, 0.3, 1.0, 1.0 + BitConverter.Int64BitsToDouble(0x3CB0000000000000L),
                3.0, 7.0, 11.3, 100.0, 256.0
            };
            double[] sin2Mins = {
                minSub, BitConverter.Int64BitsToDouble(3), 1e-320,
                BitConverter.Int64BitsToDouble(0x000FFFFFFFFFFFFFL), // largest subnormal
                BitConverter.Int64BitsToDouble(0x0010000000000000L), // 2^-1022
                1e-292, 1e-290, 1e-288,
                1e-12, 1.0 / 7.0, 0.25, 1.0 / 3.0, 0.5, 0.75
            };

            var rng = new Random(199003);
            var extraPairs = new List<(double maxProd, double sin2Min)>();
            foreach (double mp in maxProds)
                foreach (double s2 in sin2Mins)
                    extraPairs.Add((mp, s2));
            for (int i = 0; i < 200; ++i) {
                double mp = 0.25 + rng.NextDouble() * 255.75;
                double s2 = rng.NextDouble() * 0.75;
                if (s2 > 0) extraPairs.Add((mp, s2));
            }
            // Boundary around rhs == 1e-290
            foreach (double mp in maxProds) {
                double s2Bound = 1e-290 / mp;
                for (int u = -4; u <= 4; ++u) extraPairs.Add((mp, StepUlps(s2Bound, u)));
            }

            int sawRoundUp = 0, sawRoundDown = 0;
            foreach (var (mp, s2) in extraPairs) {
                double rhs = s2 * mp;
                if (rhs >= 1e-290) {
                    // Check exact ulp neighbourhood around rhs (kills M8-lo / M8-hi when 1e-13 slack is dropped)
                    for (int u = -8; u <= 8; ++u) {
                        double a2 = StepUlps(rhs, u);
                        bool expected = a2 / mp < s2;
                        bool actual = QualityMesh2.Refiner.FanAngleBelowMin(a2, mp, s2);
                        Assert.Equal(expected, actual);
                        if (a2 < rhs && !expected) ++sawRoundUp;
                        if (a2 >= rhs && expected) ++sawRoundDown;
                    }
                    // Check boundaries of the 1e-13 lower guard band
                    for (int u = -4; u <= 4; ++u) {
                        double a2 = StepUlps(rhs * (1.0 - 1e-13), u);
                        Assert.Equal(a2 / mp < s2, QualityMesh2.Refiner.FanAngleBelowMin(a2, mp, s2));
                    }
                } else {
                    for (int u = -8; u <= 8; ++u) {
                        double a2 = StepUlps(rhs, u);
                        Assert.Equal(a2 / mp < s2, QualityMesh2.Refiner.FanAngleBelowMin(a2, mp, s2));
                    }
                }
            }
            Assert.True(sawRoundUp > 0 && sawRoundDown > 0, "Expected adversarial pairs exercising both rounding directions of sin2Min * maxProd.");
        }

        static ConstrainedMesh2Input MakeUnitPolygonFuzz(int seed, int interiorCount)
        {
            var rng = new Random(seed);
            var input = new ConstrainedMesh2Input();
            input.Points.Add(new Vector2d(0.0, 0.0));
            input.Points.Add(new Vector2d(1.0, 0.0));
            input.Points.Add(new Vector2d(1.0, 1.0));
            input.Points.Add(new Vector2d(0.0, 1.0));
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
            for (int i = 0; i < interiorCount; ++i) {
                double x = 0.05 + 0.90 * rng.NextDouble();
                double y = 0.05 + 0.90 * rng.NextDouble();
                input.Points.Add(new Vector2d(x, y));
            }
            return input;
        }

        static string HashCoarsenedMesh(ConstrainedMesh2 mesh)
        {
            using (var ms = new MemoryStream())
            using (var bw = new BinaryWriter(ms)) {
                bw.Write(mesh.Vertices.Count);
                for (int i = 0; i < mesh.Vertices.Count; ++i) {
                    bw.Write(BitConverter.DoubleToInt64Bits(mesh.Vertices[i].x));
                    bw.Write(BitConverter.DoubleToInt64Bits(mesh.Vertices[i].y));
                }
                bw.Write(mesh.Triangles.Count);
                for (int i = 0; i < mesh.Triangles.Count; ++i) {
                    var t = mesh.Triangles[i];
                    bw.Write(t.a); bw.Write(t.b); bw.Write(t.c);
                }
                bw.Write(mesh.TriangleLabels.Count);
                for (int i = 0; i < mesh.TriangleLabels.Count; ++i) bw.Write(mesh.TriangleLabels[i]);
                bw.Write(mesh.Neighbours.Count);
                for (int i = 0; i < mesh.Neighbours.Count; ++i) {
                    var nb = mesh.Neighbours[i];
                    bw.Write(nb.a); bw.Write(nb.b); bw.Write(nb.c);
                }
                bw.Write(mesh.Subsegments.Count);
                for (int i = 0; i < mesh.Subsegments.Count; ++i) {
                    var s = mesh.Subsegments[i];
                    bw.Write(s.A); bw.Write(s.B); bw.Write(s.Marker);
                }
                bw.Flush();
                using (var sha = SHA256.Create()) {
                    byte[] hash = sha.ComputeHash(ms.ToArray());
                    return BitConverter.ToString(hash).Replace("-", "");
                }
            }
        }

        // Exact full-mesh SHA-256 digests recorded on origin/master (0e84a277) for IEEE-exact unit-polygon fuzz cases
        // (30-200 interior points, no libm calls in the generator). Pins canonical Star(v)+Star(w) ODT summation order (kills M5a and M5b).
        [Theory]
        [InlineData(19901,  30,  0, 0.004,                 false, "35382DD844BB8E479597B4E1BAF77FB2965ADF7B909CC52E44E8CD137E0D437A")]
        [InlineData(19902,  60, 20, 0.004,                 false, "2D078CE680D97FB79A91B5837E8791412C4742B2C71F8C107E28C5160B080547")]
        [InlineData(19903, 100, 30, 0.0033333333333333335, false, "14E1E5D6BEB7ABEF959ADBCA085727E5F5718D45EE92A9ABACDE37BC5BFC83D8")]
        [InlineData(19904, 140,  0, 0.002857142857142857,  true,  "A4A88A78E85D0943F2CB91E256CB43BF35335C47BBA7B3172260DCE7DF19D6A1")]
        [InlineData(19905, 170, 20, 0.002857142857142857,  true,  "20A62B129761ABAA824143554A2513A3894D2F45E33B085F5413B397826B3516")]
        [InlineData(19906, 200, 30, 0.0025,                true,  "19B8ED48054AF635362FC824C1F2044E00DE8B7D59150969AB5EF30E2BAAA10C")]
        public void CoarseningFastPath_PinnedMasterSha256_PinsOdtSummationOrder(
            int seed, int interiorCount, double minAngle, double maxArea, bool local, string expectedMasterSha256)
        {
            var input = MakeUnitPolygonFuzz(seed, interiorCount);
            int? prevMin = QualityMesh2.Refiner.SpecMinVerticesForTests;
            QualityMesh2.Refiner.SpecMinVerticesForTests = 50;
            try {
                var r1 = new QualityMesh2 {
                    MinAngle = minAngle, MaxArea = maxArea, Conforming = true,
                    CoarseningRounds = 40, CoarseningLocalSmoothing = local, CoarseningMaxThreads = 1
                }.Compute(input);
                var r2 = new QualityMesh2 {
                    MinAngle = minAngle, MaxArea = maxArea, Conforming = true,
                    CoarseningRounds = 40, CoarseningLocalSmoothing = local, CoarseningMaxThreads = 2
                }.Compute(input);
                Assert.Equal(Triangulation2Status.Success, r1.Status);
                AssertValidMesh(r1.Mesh, $"pin-{seed}");
                Assert.Equal(expectedMasterSha256, HashCoarsenedMesh(r1.Mesh));
                Assert.Equal(expectedMasterSha256, HashCoarsenedMesh(r2.Mesh));
            } finally {
                QualityMesh2.Refiner.SpecMinVerticesForTests = prevMin;
                Array.Clear(QualityMesh2.Refiner.SpecCountsForTests, 0, 9);
            }
        }
    }
}
