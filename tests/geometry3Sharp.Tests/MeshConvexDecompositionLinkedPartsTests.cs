using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3130: parts that enclose each other (chains) and thin-walled parts. Before, valid results were refused although most of MaxHulls was
    /// unused, or the search made far more hulls than needed. Each case fails when one rule of the search or the overlap step is taken out.
    /// </summary>
    public class MeshConvexDecompositionLinkedPartsTests
    {
        static DMesh3 Difference(DMesh3 a, DMesh3 b)
        {
            var cut = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Difference);
            Assert.True(cut.Compute() && cut.RoundingClean, cut.Error);
            return cut.Result;
        }

        static DMesh3 Moved(DMesh3 mesh, Matrix3d rot, Vector3d shift)
        {
            var m = new DMesh3(mesh);
            foreach (int vid in m.VertexIndices())
                m.SetVertex(vid, rot * m.GetVertex(vid) + shift);
            return m;
        }

        static readonly Matrix3d QuarterTurn = Matrix3d.AxisAngleD(Vector3d.AxisX, 90);

        // Rectangular frames along x, every second one turned by 90 degrees; four numbers per frame: length, width, bar width, height.
        internal static DMesh3 Chain(params double[] sizes)
        {
            var all = new DMesh3();
            for (int i = 0; 4 * i < sizes.Length; ++i) {
                double l = sizes[4 * i] / 2, w = sizes[4 * i + 1] / 2, t = sizes[4 * i + 2], h = sizes[4 * i + 3] / 2;
                DMesh3 frame = Difference(MeshConvexDecompositionTests.MakeBox(-l, -w, -h, l, w, h),
                    MeshConvexDecompositionTests.MakeBox(t - l, t - w, -h - 1, l - t, w - t, h + 1));
                MeshEditor.Append(all, Moved(frame, i % 2 == 1 ? QuarterTurn : Matrix3d.Identity, new Vector3d(1.9 * i, 0, 0)));
            }
            Assert.Equal("", MeshRobustRepair.NotCleanReason(all, true));
            return all;
        }

        static readonly double[][] Chains = {
            /* 0 */ new[] { 2.08, 1.56, 0.39, 0.25, 3.65, 1.42, 0.37, 0.56 },
            /* 1 */ new[] { 2.18, 1.32, 0.12, 0.57, 3.16, 1.27, 0.12, 0.45, 2.48, 1.81, 0.13, 0.45, 2.55, 1.76, 0.12, 0.45 },
            /* 2 */ new[] { 3.21, 1.24, 0.37, 0.53, 3.24, 1.84, 0.11, 0.17 },
            /* 3 */ new[] { 3.37, 1.60, 0.10, 0.50, 3.26, 1.22, 0.27, 0.22, 3.52, 1.36, 0.20, 0.43 },
            /* 4 */ new[] { 3.14, 1.17, 0.20, 0.44, 3.70, 1.25, 0.11, 0.44, 2.21, 1.33, 0.23, 0.11, 3.71, 1.22, 0.23, 0.56 },
            /* 5 */ new[] { 2.67, 1.70, 0.35, 0.60, 3.97, 1.85, 0.38, 0.39, 3.86, 1.40, 0.25, 0.23, 3.55, 1.92, 0.27, 0.58 },
            /* 6 */ new[] { 2.59, 1.94, 0.11, 0.12, 2.98, 1.66, 0.29, 0.50, 3.88, 1.41, 0.31, 0.39, 2.80, 1.73, 0.13, 0.13 },
            /* 7 */ new[] { 2.43, 1.43, 0.40, 0.38, 2.54, 1.77, 0.14, 0.53, 2.85, 1.88, 0.19, 0.48 },
            /* 8 */ new[] { 2.25, 1.27, 0.22, 0.23, 3.21, 1.02, 0.21, 0.55, 2.63, 1.40, 0.31, 0.41 },
        };

        static MeshConvexDecomposition Decompose(DMesh3 mesh, double threshold, int maxHulls = 64)
        {
            var d = new MeshConvexDecomposition(mesh) { ConcavityThreshold = threshold, MaxHulls = maxHulls, MctsIterations = 60 };
            Assert.True(d.Compute(), $"{d.Status} with {d.Hulls?.Count} hulls: {d.Error}");
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(mesh, d, threshold * d.ReferenceScale);
            return d;
        }

        [Theory]
        [InlineData(0, 0.1, 64, 9)]
        [InlineData(1, 0.1, 64, 11)]
        [InlineData(2, 0.05, 64, 9)]
        [InlineData(3, 0.05, 64, 12)]
        [InlineData(4, 0.1, 64, 1)]
        [InlineData(5, 0.1, 12, 1)]
        [InlineData(6, 0.05, 64, 15)]
        [InlineData(7, 0.1, 64, 12)]
        [InlineData(8, 0.05, 64, 12)]
        public void Chain_Succeeds(int chain, double threshold, int maxHulls, int mostHulls)
        {
            MeshConvexDecomposition d = Decompose(Chain(Chains[chain]), threshold, maxHulls);
            Assert.True(d.Hulls.Count <= mostHulls, $"{d.Hulls.Count} hulls");
        }

        // The walls are thinner than the threshold: the part is close to its hull everywhere, only the hull (its middle) is far from the part.
        [Theory]
        [InlineData(0.02, 0)]
        [InlineData(0.02, 37)]
        [InlineData(0.05, 0)]
        [InlineData(0.05, 37)]
        public void LongThinTube_ThreeHulls(double wall, double degrees)
        {
            DMesh3 tube = Difference(MeshConvexDecompositionTests.MakeBox(0, 0, 0, 8, 1, 1),
                MeshConvexDecompositionTests.MakeBox(-1, wall, wall, 9, 1 - wall, 1 - wall));
            MeshConvexDecomposition d = Decompose(MeshConvexDecompositionReliabilityTests.Rotated(tube, degrees), 0.05);
            Assert.True(d.Hulls.Count <= 3, $"{d.Hulls.Count} hulls");
        }

        static DMesh3 LinkedRings(int n, int k, double r, double x, double z)
        {
            DMesh3 ring = MeshConvexDecompositionTests.BuildTorus(n, k, 1, r);
            var m = new DMesh3(ring);
            MeshEditor.Append(m, Moved(ring, QuarterTurn, new Vector3d(x, 0, z)));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
            return m;
        }

        [Theory]
        [InlineData(24, 12, 0.10, 1.01, 0.10, 8)]
        [InlineData(20, 12, 0.177, 1.159, 0.158, 8)]
        [InlineData(22, 6, 0.19, 1.04, 0.03, 8)]
        public void LinkedRings_FewHulls(int n, int k, double r, double x, double z, int mostHulls)
        {
            MeshConvexDecomposition d = Decompose(LinkedRings(n, k, r, x, z), 0.1);
            Assert.True(d.Hulls.Count <= mostHulls, $"{d.Hulls.Count} hulls");
        }

        // A cut that frees only a sliver from the other hull must not be taken while another one is possible: on a curved hull the next facet frees
        // the next sliver, until MaxDepth.
        [Theory]
        [InlineData(1.99, false)]
        [InlineData(1.5, true)]
        public void OverlapStep_SkipsCutsThatFreeOnlyASliver(double cutAt, bool taken)
        {
            DMesh3 l = MeshConvexDecompositionTests.BuildLBracket();   // (0..2 in x, 0..2 in y)
            var hull = new ConvexHull3(l) { BuildMesh = true };
            Assert.True(hull.Compute());
            var other = new ConvexHull3(MeshConvexDecompositionTests.MakeBox(0.7, 0.4, 0.2, cutAt, 1.5, 0.8)) { BuildMesh = true };
            Assert.True(other.Compute());
            foreach (double share in new[] { MeshConvexDecomposition.MinSeparatedShare, 0.0 }) {
                var leaves = new List<MeshConvexDecomposition.WorkingPiece> { new MeshConvexDecomposition.WorkingPiece {
                    Part = l, HullObj = hull, HullMesh = hull.Result, HullVolume = hull.Volume, PartVolume = MeshConvexDecomposition.SignedVolume(l),
                    Bounds = l.CachedBounds } };
                var cut = new List<MeshConvexDecomposition.CuttingPlane> { new MeshConvexDecomposition.CuttingPlane(Vector3d.AxisX, cutAt, 0.0, false) };
                long attempts = 0;
                bool ok = new MeshConvexDecomposition(l).TryCommitOverlapSplit(leaves, 64, 0, other, cut, 2, 0.1, 2.8, 2.8e-9, share,
                    out bool hitBudget, out bool cancelled, ref attempts);
                Assert.False(hitBudget || cancelled);
                Assert.Equal(taken || share == 0.0, ok);
                Assert.Equal(ok ? 2 : 1, leaves.Count(p => p.Alive));
            }
        }

        static void AssertSameHulls(MeshConvexDecomposition expected, MeshConvexDecomposition actual, Func<DMesh3, DMesh3> back, string label)
        {
            Assert.True(expected.Hulls.Count == actual.Hulls.Count, $"{label}: {actual.Hulls.Count} hulls instead of {expected.Hulls.Count}");
            for (int i = 0; i < expected.Hulls.Count; ++i) {
                DMesh3 hull = back(actual.Hulls[i]);
                Assert.Equal(expected.Hulls[i].Vertices(), hull.Vertices());
                Assert.Equal(expected.Hulls[i].Triangles(), hull.Triangles());
            }
        }

        // The chain whose piece above the threshold is split again after the overlap step.
        static MeshConvexDecomposition ChainDecomposition(DMesh3 mesh, int threads)
        {
            var d = new MeshConvexDecomposition(mesh) { MctsIterations = 10, MaxThreads = threads };
            Assert.True(d.Compute(), d.Error);
            return d;
        }

        [Fact]
        public void Chain_SerialEqualsParallel_AndReuse()
        {
            DMesh3 chain = Chain(Chains[3]);
            MeshConvexDecomposition serial = ChainDecomposition(chain, 1), parallel = ChainDecomposition(chain, 8);
            for (int run = 0; run < 2; ++run) {
                AssertSameHulls(serial, parallel, h => h, "parallel, run " + run);
                Assert.Equal(serial.Counts.OrderBy(k => k.Key), parallel.Counts.OrderBy(k => k.Key));
                Assert.True(parallel.Compute(), parallel.Error);
            }
            AssertSameHulls(serial, parallel, h => h, "parallel, run 2");
        }

        public static IEnumerable<object[]> Frames => Similarity.All().Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(Frames))]
        public void Chain_SimilarityInvariance(string frame)
        {
            Similarity sim = Similarity.All().Single(s => s.Name == frame);
            DMesh3 chain = Chain(Chains[3]);
            DMesh3 m = Invariance.Transformed(chain, sim);
            MeshConvexDecomposition d = ChainDecomposition(m, 8);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(m, d, checkCertifiedConcavity: false);
            if (sim.IsExact)
                AssertSameHulls(ChainDecomposition(chain, 1), d, h => Invariance.MappedBack(h, sim), sim.Name);
        }
    }
}
