using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Joining of coplanar patches to larger convex pieces (ExactMeshMinkowskiSum.JoinConvexPatches). The oracle is the sum with one
    /// hull per coplanar patch: with exact inputs and one arrangement both volumes are exact rationals and must be equal.
    /// </summary>
    public class ExactMeshMinkowskiConvexPatchTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1, bool inverted = false)
        {
            var gen = new TrivialBox3Generator {
                Box = new Box3d(new AxisAlignedBox3d(x0, y0, z0, x1, y1, z1)), NoSharedVertices = false
            };
            DMesh3 m = gen.Generate().MakeDMesh();
            double v = MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;
            if (v < 0 != inverted)
                m.ReverseOrientation();
            return m;
        }

        static DMesh3 Append(DMesh3 a, DMesh3 b)
        {
            MeshEditor.Append(a, b);
            return a;
        }

        static DMesh3 Boolean(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations operation)
        {
            var op = new ExactMeshBoolean(a, b, operation) { StrictRounding = true };
            Assert.True(op.Compute(), op.Error);
            return op.Result;
        }

        /// <summary> star-shaped solid with random radii: coordinates are multiples of 1/64, so all vertex sums are exact </summary>
        static DMesh3 Bumpy(int edgeVertices, double noise, int seed)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = edgeVertices }.Generate().MakeDMesh();
            if (MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x < 0)
                m.ReverseOrientation();
            var rnd = new Random(seed);
            foreach (int vid in m.VertexIndices()) {
                Vector3d p = m.GetVertex(vid) * (4.0 * (1.0 + noise * (rnd.NextDouble() - 0.5)));
                m.SetVertex(vid, new Vector3d(Math.Round(p.x * 64) / 64, Math.Round(p.y * 64) / 64, Math.Round(p.z * 64) / 64));
            }
            return m;
        }

        static DMesh3 Prism(int n, Func<int, double> radius, double height)
        {
            var m = new DMesh3();
            for (int k = 0; k < 2; ++k)
                for (int i = 0; i < n; ++i) {
                    double a = 2 * Math.PI * i / n, r = radius(i);
                    m.AppendVertex(new Vector3d(Math.Round(64 * r * Math.Cos(a)) / 64, Math.Round(64 * r * Math.Sin(a)) / 64, k * height));
                }
            int c0 = m.AppendVertex(Vector3d.Zero), c1 = m.AppendVertex(new Vector3d(0, 0, height));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(c0, j, i);
                m.AppendTriangle(c1, n + i, n + j);
                m.AppendTriangle(i, j, n + j);
                m.AppendTriangle(i, n + j, n + i);
            }
            return m;
        }

        public static IEnumerable<object[]> Solids()
        {
            foreach (string name in new[] { "slot", "tunnel", "cavity", "cavity with island", "star", "wheel", "bumpy 4", "bumpy 5", "bumpy 6",
                                            "overlapping boxes" })
                yield return new object[] { name };
        }

        static DMesh3 Solid(string name)
        {
            switch (name) {
                case "slot": return Boolean(Box(0, 0, 0, 4, 4, 4), Box(1.75, -1, 1, 2, 5, 5), ExactMeshBoolean.Operations.Difference);
                case "tunnel": return Boolean(Box(0, 0, 0, 4, 4, 4), Box(-1, 1, 1, 5, 3, 3), ExactMeshBoolean.Operations.Difference);
                case "cavity": return Append(Box(0, 0, 0, 4, 4, 4), Box(1, 1, 1, 3, 3, 3, inverted: true));
                case "cavity with island": return Append(Append(Box(0, 0, 0, 8, 8, 8), Box(1, 1, 1, 7, 7, 7, inverted: true)), Box(3, 3, 3, 5, 5, 5));
                case "star": return Prism(10, (i) => (i & 1) == 0 ? 4 : 2, 2);
                case "wheel": return Prism(24, (i) => i == 0 ? 2 : 4, 2);
                case "bumpy 4": return Bumpy(4, 0.3, 4);
                case "bumpy 5": return Bumpy(5, 0.15, 5);
                case "bumpy 6": return Bumpy(6, 0.05, 6);
                // (winding number 0 inside the small box: its six faces have a convex hull that is not solid)
                case "box in an inverted box": return Append(Append(Box(0, 0, 0, 6, 6, 6), Box(8, 0, 0, 12, 4, 4, inverted: true)), Box(9, 1, 1, 11, 3, 3));
                // (winding number -1 inside the small box)
                case "box in two inverted boxes": return Append(Append(Append(Box(0, 0, 0, 12, 12, 12), Box(14, 0, 0, 20, 6, 6, inverted: true)),
                    Box(15, 1, 1, 19, 5, 5, inverted: true)), Box(16, 2, 2, 18, 4, 4));
                // (the large faces of the inverted box are pieces already when the box that they cut is joined; its center is solid)
                case "box through an inverted box": return Append(Append(Box(0, 0, 0, 12, 12, 12), Box(14, 0, 0, 22, 8, 8, inverted: true)),
                    Box(20, 2, 2, 26, 4, 4));
                case "overlapping boxes": return Append(Box(0, 0, 0, 4, 4, 4), Box(2, 2, 2, 6, 6, 6));
                default: throw new ArgumentException(name);
            }
        }

        static DMesh3 Tool()
        {
            // (a skew tetrahedron: no face parallel to one of the solids)
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(-0.125, -0.0625, -0.125));
            m.AppendVertex(new Vector3d(0.25, 0.0625, -0.0625));
            m.AppendVertex(new Vector3d(-0.0625, 0.25, 0.0625));
            m.AppendVertex(new Vector3d(0.0625, -0.0625, 0.25));
            m.AppendTriangle(0, 2, 1); m.AppendTriangle(0, 1, 3); m.AppendTriangle(1, 2, 3); m.AppendTriangle(2, 0, 3);
            return m;
        }

        /// <summary> an inverted box with other bodies in it or through it: not clear what is solid. The sum had a hollow box there, right for no reading (#3930) </summary>
        [Theory]
        [InlineData("box in an inverted box")]
        [InlineData("box in two inverted boxes")]
        public void InvertedBoxes_AreRefused(string name)
        {
            foreach (bool join in new[] { false, true }) {
                var op = new ExactMeshMinkowskiSum(Solid(name), Tool()) { JoinConvexPatches = join };
                Assert.False(op.Compute());
                Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.InconsistentOrientation, op.Status);
                Assert.Equal(0, op.TurnedInputA.Parts);
                Assert.True(op.TurnedInputA.UnclearParts > 0);
            }
        }

        /// <summary> the same smaller than the tool: the swept walls fill it, so the sum is that of the inverted box as a solid, and no reason to refuse </summary>
        [Fact]
        public void SmallInvertedBoxes_AreFilledByTheTool_AndNotRefused()
        {
            DMesh3 small = Append(Append(Box(0, 0, 0, 6, 6, 6), Box(8, 0, 0, 8.125, 0.125, 0.125, inverted: true)), Box(8.03125, 0.03125, 0.03125, 8.09375, 0.09375, 0.09375));
            DMesh3 meant = Append(Box(0, 0, 0, 6, 6, 6), Box(8, 0, 0, 8.125, 0.125, 0.125));
            foreach (bool turn in new[] { false, true }) {
                var op = new ExactMeshMinkowskiSum(small, Tool()) { TurnInsideOutParts = turn };
                Assert.True(op.Compute(), op.Error);
                Assert.True(op.ExactVolumeRational.Equals(Run(meant, Tool(), true).ExactVolumeRational), $"{op.ExactVolume:R}");
                Assert.Equal(turn, op.TurnedInputA != null && op.TurnedInputA.UnclearParts > 0);
            }
        }

        /// <summary> an inverted box with another one through its wall is clear: it is turned, and the sum is that of the two solids (#3930) </summary>
        [Fact]
        public void AnInvertedBox_WithABoxThroughIt_IsTurned()
        {
            DMesh3 meant = Append(Append(Box(0, 0, 0, 12, 12, 12), Box(14, 0, 0, 22, 8, 8)), Box(20, 2, 2, 26, 4, 4));
            foreach (bool join in new[] { false, true }) {
                ExactMeshMinkowskiSum turned = Run(Solid("box through an inverted box"), Tool(), join), expected = Run(meant, Tool(), join);
                Assert.True(turned.ExactVolumeRational.Equals(expected.ExactVolumeRational), $"{turned.ExactVolume:R} and {expected.ExactVolume:R}");
                Assert.Equal((1, 0), (turned.TurnedInputA.Parts, turned.TurnedInputA.UnclearParts));
            }
        }

        static ExactMeshMinkowskiSum Run(DMesh3 solid, DMesh3 tool, bool join,
            ExactMeshMinkowskiSum.UnionModes mode = ExactMeshMinkowskiSum.UnionModes.SingleArrangement)
        {
            var op = new ExactMeshMinkowskiSum(solid, tool) { JoinConvexPatches = join, UnionMode = mode };
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.RoundingClean);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, true));
            return op;
        }

        [Theory]
        [MemberData(nameof(Solids))]
        public void JoinedPatches_GiveTheSameExactVolume(string name)
        {
            DMesh3 solid = Solid(name);
            var single = Run(solid, Tool(), join: false);
            var joined = Run(solid, Tool(), join: true);
            Assert.True(single.HasSingleExactVolume && joined.HasSingleExactVolume);
            Assert.True(single.ExactVolumeRational.Equals(joined.ExactVolumeRational), $"{single.ExactVolume:R} and {joined.ExactVolume:R}");
            Assert.Equal(single.Counts["patch_count"], single.Counts["coplanar_patch_count"]);
            Assert.Equal(single.Counts["patch_count"], joined.Counts["coplanar_patch_count"]);
            // (no two faces of the box around the cavity have a hull that misses the cavity, and its walls are concave to each other)
            bool joins = name != "cavity";
            Assert.True(joined.Counts["patch_count"] < single.Counts["patch_count"] == joins, $"{joined.Counts["patch_count"]} of {single.Counts["patch_count"]}");
        }

        [Fact]
        public void ConvexParts_BecomeOnePieceEach()
        {
            // two boxes and a tessellated ball: three convex parts, three hulls
            DMesh3 ball = ConvexHull3.Compute(Bumpy(4, 0, 1));
            var op = Run(Append(Append(Box(8, 0, 0, 9, 1, 1), Box(8, 4, 0, 9, 5, 1)), ball), Tool(), join: true);
            Assert.Equal(3L, op.Counts["patch_count"]);
        }

        [Fact]
        public void PieceWithoutADoubleInside_IsNotJoined()
        {
            // A plate of one unit in the last place: the mean of its vertices rounds onto a face, so the winding number inside cannot be
            // taken at a double. Its six faces stay single patches; the box beside it is one piece.
            DMesh3 plate = Box(4, 0, 1, 6, 1, 1 + ExactPoint3.ScaleB(1, -52));
            var single = Run(Append(Box(0, 0, 0, 1, 1, 1), plate), Tool(), join: false);
            var joined = Run(Append(Box(0, 0, 0, 1, 1, 1), plate), Tool(), join: true);
            Assert.Equal(12L, single.Counts["patch_count"]);
            Assert.Equal(7L, joined.Counts["patch_count"]);
            Assert.True(single.ExactVolumeRational.Equals(joined.ExactVolumeRational));
        }

        [Fact]
        public void SeparatingPlanes_AreFound()
        {
            // On an irregular surface the hull of a cluster and a triangle beside it are mostly separated only by a plane through an edge
            // of the hull and a vertex of the triangle. Every kind of plane lowers the number of pieces.
            var op = Run(Bumpy(6, 0.1, 11), Tool(), join: true);
            Assert.Equal(299L, op.Counts["coplanar_patch_count"]);
            Assert.Equal(44L, op.Counts["patch_count"]);

            // a ball close to the large slanted face of a tetrahedron: only the plane of that face separates them
            var tet = new DMesh3();
            tet.AppendVertex(new Vector3d(29, -10, -10)); tet.AppendVertex(new Vector3d(-10, 29, -10));
            tet.AppendVertex(new Vector3d(-10, -10, 29)); tet.AppendVertex(new Vector3d(20, 20, 20));
            tet.AppendTriangle(0, 2, 1); tet.AppendTriangle(0, 1, 3); tet.AppendTriangle(1, 2, 3); tet.AppendTriangle(2, 0, 3);
            Assert.Equal(2L, Pieces(Append(ConvexHull3.Compute(Bumpy(6, 0, 1)), tet), Tool()));
        }

        [Fact]
        public void JoinedPatches_InvariantUnderSimilarity_Order_Threads_AndReuse()
        {
            DMesh3 solid = Bumpy(5, 0.15, 5), tool = Tool();
            var tree = ExactMeshMinkowskiSum.UnionModes.HierarchicalTree;
            var reference = Run(solid, tool, true, tree);
            foreach (Similarity s in Similarity.All()) {
                var op = Run(Transformed(solid, s), Transformed(tool, s), true, tree);
                if (s.IsExact)
                    AssertSame(reference, op, s.Scale);
                double s3 = s.Scale * s.Scale * s.Scale;
                Assert.True(Math.Abs(op.RoundedVolume / s3 - reference.RoundedVolume) <= 1e-6 * reference.RoundedVolume, $"{s}: {op.RoundedVolume / s3:R}");
            }

            // vertices and triangles in another order
            var reversed = new DMesh3();
            for (int v = solid.MaxVertexID - 1; v >= 0; --v)
                reversed.AppendVertex(solid.GetVertex(v));
            for (int t = solid.MaxTriangleID - 1; t >= 0; --t) {
                Index3i f = solid.GetTriangle(t);
                int n = solid.MaxVertexID - 1;
                reversed.AppendTriangle(n - f.c, n - f.a, n - f.b);
            }
            AssertSame(reference, Run(reversed, tool, true, tree), 1);

            bool before = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = true;
            try {
                AssertSame(reference, Run(solid, tool, true, tree), 1);
            } finally {
                gParallel.SerialOnThisThread = before;
            }

            var twice = Run(solid, tool, true, tree);
            Assert.True(twice.Compute(), twice.Error);
            AssertSame(reference, twice, 1);
        }

        [Fact]
        public void Join_LimitsTheSizeOfOnePiece()
        {
            // A ball and a box, both convex, are two pieces unless a piece reaches a limit: 2^16 vertex sums with a tool of more than
            // 1000 vertices, or 512 patches.
            DMesh3 box = Box(8, 0, 0, 9, 1, 1), largeTool = ConvexHull3.Compute(Bumpy(20, 0, 3));
            MeshTransforms.Scale(largeTool, 1.0 / 64);
            Assert.True(largeTool.VertexCount > 1000);
            Assert.True(Pieces(Append(ConvexHull3.Compute(Bumpy(6, 0, 1)), box), Tool()) == 2);
            Assert.True(Pieces(Append(ConvexHull3.Compute(Bumpy(6, 0, 1)), box), largeTool) > 2);
            Assert.True(Pieces(Append(ConvexHull3.Compute(Bumpy(16, 0, 1)), box), Tool()) > 2);
        }

        [Fact]
        public void Join_EndsWhereTheSumIsRefused()
        {
            DMesh3 solid = Bumpy(6, 0.1, 11);
            Assert.Equal(44L, Pieces(solid, Tool()));
            var op = new ExactMeshMinkowskiSum(solid, Tool()) { MaxPatchHulls = 5 };
            Assert.False(op.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.BudgetExceeded, op.Status);
            Assert.Equal(6L, op.Counts["patch_count"]);
            op.MaxPatchHulls = 43;
            Assert.False(op.Compute());
            op.MaxPatchHulls = 44;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(44L, op.Counts["patch_count"]);
        }

        // two bumpy balls over each other, turned; seed 307: the joined pieces left a defect of the rounding before the repair of the last union could cure it
        static void RoundingCase(int seed, out DMesh3 solid, out DMesh3 tool)
        {
            var rnd = new Random(seed);
            solid = Bumpy(3 + rnd.Next(3), new[] { 0.3, 0.6, 0.05 }[rnd.Next(3)], seed);
            MeshEditor.Append(solid, Bumpy(3, 0.3, seed + 7));
            var axis = new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5).Normalized;
            MeshTransforms.Rotate(solid, Vector3d.Zero, Quaterniond.AxisAngleD(axis, 360 * rnd.NextDouble()));
            double h = new[] { 0.02, 0.1, 0.4 }[rnd.Next(3)];
            tool = Box(-h, -h, -h, h, h, h);
        }

        [Fact]
        public void RoundingDefect_IsRetriedWithSinglePatches()
        {
            RoundingCase(307, out DMesh3 solid, out DMesh3 tool);
            var tree = ExactMeshMinkowskiSum.UnionModes.Auto;
            var cured = Run(solid, tool, true, tree);
            Assert.DoesNotContain("single_patch_retry", cured.Counts.Keys);
            // (what the test says was lost is a reason for the second try)
            var op = new ExactMeshMinkowskiSum(solid, tool) { UnionMode = tree, LostInTreeForTests = true };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(1L, op.Counts["single_patch_retry"]);
            var single = new ExactMeshMinkowskiSum(solid, tool) { JoinConvexPatches = false, TreeGroupSize = 8 };
            Assert.True(single.Compute(), single.Error);
            AssertSame(single, op, 1);
            Assert.Equal(single.RoundedVolume, op.RoundedVolume);
            Assert.Equal(single.ExactVolume, op.ExactVolume);
            Assert.Equal(single.MaxRoundingDrift, op.MaxRoundingDrift);
            Assert.Equal(single.ResultExactVertices.Length, op.ResultExactVertices.Length);
            Assert.DoesNotContain("single_patch_retry", single.Counts.Keys);

            // strict: a success as well; again on the same instance: the same
            op.StrictRounding = true;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.Success, op.Status);
            AssertSame(single, op, 1);

            foreach (Similarity s in Similarity.All().Where(x => x.IsExact)) {
                var scaled = new ExactMeshMinkowskiSum(Transformed(solid, s), Transformed(tool, s)) { UnionMode = tree, LostInTreeForTests = true };
                Assert.True(scaled.Compute(), scaled.Error);
                Assert.Equal(1L, scaled.Counts["single_patch_retry"]);
                AssertSame(single, scaled, s.Scale);
            }
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void RoundingDefect_KeepsTheFirstResult_IfTheRetryIsNotCleanEither(bool strict)
        {
            RoundingCase(337, out DMesh3 solid, out DMesh3 tool);
            // (the repair may not move anything, and both have a defect)
            var op = new ExactMeshMinkowskiSum(solid, tool) { RoundingMaxDisplacement = 1e-300, StrictRounding = strict, LeftoverCureMaxPairTests = 1, UnionMode = strict ? ExactMeshMinkowskiSum.UnionModes.SingleArrangement : ExactMeshMinkowskiSum.UnionModes.Auto };
            Assert.Equal(!strict, op.Compute());
            Assert.False(op.RoundingClean);
            Assert.Equal(0L, op.Counts["single_patch_retry"]);
            if (strict) {
                Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.RoundingNotClean, op.Status);
                Assert.Null(op.Result);
                Assert.False(op.Counts.ContainsKey("leftover_cure"));      // (a bound that lets no point move: not tried)
            } else {
                Assert.True(op.Counts["patch_count"] < op.Counts["coplanar_patch_count"]);
                Assert.NotNull(op.Result);
                Assert.Equal(0L, op.Counts["leftover_cure"]);
                Assert.Equal(1, op.CuresForTests);         // (seconds each: not in the second try too)
            }
        }

        [Fact]
        public void RoundingDefect_WithoutSafeRounding_IsNotRetried()
        {
            RoundingCase(337, out DMesh3 solid, out DMesh3 tool);
            var op = new ExactMeshMinkowskiSum(solid, tool) { SafeRounding = false };
            Assert.True(op.Compute(), op.Error);
            Assert.DoesNotContain("single_patch_retry", op.Counts.Keys);
        }

        // the number of pieces; the budget of vertex sums stops the sum before the union
        static long Pieces(DMesh3 solid, DMesh3 tool)
        {
            var op = new ExactMeshMinkowskiSum(solid, tool) { MaxConvexPointPairs = 1 };
            Assert.False(op.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.BudgetExceeded, op.Status);
            return op.Counts["patch_count"];
        }

        static DMesh3 Transformed(DMesh3 mesh, Similarity s)
        {
            var m = new DMesh3(mesh);
            foreach (int vid in m.VertexIndices())
                m.SetVertex(vid, s.Apply(m.GetVertex(vid)));
            return m;
        }

        static void AssertSame(ExactMeshMinkowskiSum expected, ExactMeshMinkowskiSum actual, double scale)
        {
            Assert.Equal(expected.Counts["patch_count"], actual.Counts["patch_count"]);
            Assert.Equal(expected.Result.VertexCount, actual.Result.VertexCount);
            Assert.Equal(expected.Result.Triangles().ToArray(), actual.Result.Triangles().ToArray());
            foreach (int vid in expected.Result.VertexIndices()) {
                Vector3d a = expected.Result.GetVertex(vid) * scale, b = actual.Result.GetVertex(vid);
                Assert.True(a.x.Equals(b.x) && a.y.Equals(b.y) && a.z.Equals(b.z), $"vertex {vid}: {a} and {b}");
            }
        }

        // ---- the double filter of the exact-grid hull ----

        static BigInteger Det(ConvexHull3.ExactInt3 a, ConvexHull3.ExactInt3 b, ConvexHull3.ExactInt3 c, ConvexHull3.ExactInt3 d)
        {
            ConvexHull3.ExactInt3 u = b - a, v = c - a, w = d - a;
            return w.X * (u.Y * v.Z - u.Z * v.Y) + w.Y * (u.Z * v.X - u.X * v.Z) + w.Z * (u.X * v.Y - u.Y * v.X);
        }

        [Theory]
        [InlineData(20)]
        [InlineData(60)]
        [InlineData(75)]
        [InlineData(300)]
        public void ExactGridHull_IsConvex_ForPointsWithinRoundingOfAPlane(int bits)
        {
            // Points of a slanted plane with offsets of a few units in one coordinate: below the rounding of the filter for wide numbers.
            var rnd = new Random(bits);
            BigInteger unit = BigInteger.One << bits;
            for (int it = 0; it < 40; ++it) {
                var points = new List<ConvexHull3.ExactInt3>();
                for (int i = 0; i < 24; ++i) {
                    BigInteger x = unit * rnd.Next(-8, 9) + rnd.Next(-3, 4), y = unit * rnd.Next(-8, 9) + rnd.Next(-3, 4);
                    points.Add(new ConvexHull3.ExactInt3(x, y, 3 * x + 5 * y + rnd.Next(-2, 3)));
                }
                ConvexHull3.ExactGridHull h = ConvexHull3.ComputeExactGrid(points);
                Assert.Equal(ConvexHull3.HullStatus.Success, h.Status);
                BigInteger volume = BigInteger.Zero;
                foreach (Index3i f in h.Triangles) {
                    ConvexHull3.ExactInt3 a = h.LocalVertices[f.a], b = h.LocalVertices[f.b], c = h.LocalVertices[f.c];
                    foreach (ConvexHull3.ExactInt3 p in points)
                        Assert.True(Det(a, b, c, p).Sign <= 0, $"a point lies outside the hull ({it})");
                    volume -= Det(a, b, c, points[0]);
                }
                Assert.True(volume.Sign > 0);
                Assert.Equal(volume, h.Volume6);

                // the points moved far away and in units of 2^40: the same hull
                var shift = new ConvexHull3.ExactInt3(BigInteger.One << 90, -(BigInteger.One << 91), 12345);
                BigInteger scale = BigInteger.One << 40;
                ConvexHull3.ExactGridHull moved = ConvexHull3.ComputeExactGrid(
                    points.Select((p) => new ConvexHull3.ExactInt3(p.X * scale, p.Y * scale, p.Z * scale) + shift).ToList());
                Assert.Equal(h.Triangles, moved.Triangles);
                Assert.Equal(h.Orient3dCalls, moved.Orient3dCalls);
            }
        }

        [Fact]
        public void ExactGridHull_UsesTheFilterForWideNumbers()
        {
            var rnd = new Random(3);
            var points = new List<ConvexHull3.ExactInt3>();
            for (int i = 0; i < 400; ++i)
                points.Add(new ConvexHull3.ExactInt3((BigInteger)rnd.Next() << 50 | 1, (BigInteger)rnd.Next() << 50 | 1, (BigInteger)rnd.Next() << 50 | i));
            ConvexHull3.ExactGridHull h = ConvexHull3.ComputeExactGrid(points);
            Assert.Equal(ConvexHull3.HullStatus.Success, h.Status);
            Assert.True(20 * h.BigIntCalls < h.Orient3dCalls, $"{h.BigIntCalls} of {h.Orient3dCalls}");

            // also far from the origin: the numbers are taken relative to the first point
            var shift = new ConvexHull3.ExactInt3(BigInteger.One << 120, BigInteger.One << 121, 1);
            ConvexHull3.ExactGridHull moved = ConvexHull3.ComputeExactGrid(points.Select((p) => p + shift).ToList());
            Assert.Equal(h.BigIntCalls, moved.BigIntCalls);
            Assert.Equal(h.Triangles, moved.Triangles);
        }

        [Fact]
        public void ExactGridHull_ChoosesTheSameThirdStartPoint_NearALine()
        {
            // Points within a few units of a line: the squared distances from the line lie below the rounding of the filter, so the
            // farthest point has to be found exactly. Multiplied by a wide factor the numbers round differently, but the course of the
            // hull must stay the same.
            var rnd = new Random(8);
            foreach (int bits in new[] { 54, 60, 75, 160 }) {
                BigInteger factor = (BigInteger.One << bits) / 3;
                for (int it = 0; it < 40; ++it) {
                    var points = new List<ConvexHull3.ExactInt3>();
                    BigInteger x = (long)rnd.Next() << 18, y = (long)rnd.Next() << 18, z = (long)rnd.Next() << 18;
                    for (int i = 0; i < 24; ++i) {
                        int k = rnd.Next(-9, 10);
                        points.Add(new ConvexHull3.ExactInt3(k * x + rnd.Next(-2, 3), k * y + rnd.Next(-2, 3), k * z + rnd.Next(-2, 3)));
                    }
                    ConvexHull3.ExactGridHull small = ConvexHull3.ComputeExactGrid(points);
                    ConvexHull3.ExactGridHull wide = ConvexHull3.ComputeExactGrid(
                        points.Select((p) => new ConvexHull3.ExactInt3(p.X * factor, p.Y * factor, p.Z * factor)).ToList());
                    Assert.Equal(small.Triangles, wide.Triangles);
                    Assert.Equal(small.Orient3dCalls, wide.Orient3dCalls);
                }
            }
        }

        [Fact]
        public void ExactGridHull_ChoosesTheSamePoints_WhenRoundingBreaksTies()
        {
            // Small integers with many equal distances: every determinant is exact in double. Multiplied by 2^61 / 3 they round, but the
            // choice of the start tetrahedron and of each farthest point, and with it the course of the hull, must stay the same.
            var rnd = new Random(8);
            BigInteger factor = (BigInteger.One << 61) / 3;
            for (int it = 0; it < 60; ++it) {
                var points = new List<ConvexHull3.ExactInt3>();
                for (int i = 0; i < 40; ++i)
                    points.Add(new ConvexHull3.ExactInt3(rnd.Next(-6, 7), rnd.Next(-6, 7), rnd.Next(-6, 7)));
                ConvexHull3.ExactGridHull small = ConvexHull3.ComputeExactGrid(points);
                ConvexHull3.ExactGridHull wide = ConvexHull3.ComputeExactGrid(
                    points.Select((p) => new ConvexHull3.ExactInt3(p.X * factor, p.Y * factor, p.Z * factor)).ToList());
                Assert.Equal(small.Triangles, wide.Triangles);
                Assert.Equal(small.Orient3dCalls, wide.Orient3dCalls);
            }
        }
    }
}
