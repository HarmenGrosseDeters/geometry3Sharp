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
            var d = new MeshConvexDecomposition(mesh) { ConcavityThreshold = threshold, MaxHulls = maxHulls, MctsIterations = 20 };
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
            var leaves = new List<MeshConvexDecomposition.WorkingPiece> { new MeshConvexDecomposition.WorkingPiece {
                Part = l, HullObj = hull, HullMesh = hull.Result, HullVolume = hull.Volume, PartVolume = MeshConvexDecomposition.SignedVolume(l),
                Bounds = l.CachedBounds } };
            var cut = new List<MeshConvexDecomposition.CuttingPlane> { new MeshConvexDecomposition.CuttingPlane(Vector3d.AxisX, cutAt, 0.0, false) };
            long attempts = 0;
            bool ok = new MeshConvexDecomposition(l).TryCommitOverlapSplit(leaves, 64, 0, other, cut, 2, 0.1, 2.8, 2.8e-9,
                out bool hitBudget, out bool cancelled, ref attempts);
            Assert.False(hitBudget || cancelled);
            Assert.Equal(taken, ok);
            Assert.Equal(ok ? 2 : 1, leaves.Count(p => p.Alive));
        }

        // Links of a hinge chain along x: each a bar with a hole at the left end and a fork with a round pin at the right end; the pin of one link sits in
        // the hole of the next.
        internal static DMesh3 HingeChain(int links, int sides)
        {
            DMesh3 Cylinder(double x, double r, double z0, double z1)
            {
                var gen = new CappedCylinderGenerator { BaseRadius = (float)r, TopRadius = (float)r, Height = (float)(z1 - z0), Slices = sides };
                DMesh3 c = gen.Generate().MakeDMesh();
                var m = new DMesh3();
                MeshEditor.Append(m, Moved(c, Matrix3d.AxisAngleD(Vector3d.AxisX, 90), Vector3d.Zero));
                MeshTransforms.Translate(m, new Vector3d(x, 0, z0) - new Vector3d(0, 0, m.CachedBounds.Min.z));
                return m;
            }
            DMesh3 Union(DMesh3 a, DMesh3 b)
            {
                var u = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
                Assert.True(u.Compute() && u.RoundingClean, u.Error);
                return u.Result;
            }
            DMesh3 link = MeshConvexDecompositionTests.MakeBox(-1, -1, -1, 6, 1, 1);
            link = Difference(link, Cylinder(0, 0.6, -2, 2));
            link = Difference(link, MeshConvexDecompositionTests.MakeBox(-2, -2, 0.4, 1.4, 2, 2));
            link = Difference(link, MeshConvexDecompositionTests.MakeBox(-2, -2, -2, 1.4, 2, -0.4));
            link = Difference(link, MeshConvexDecompositionTests.MakeBox(3.7, -2, -0.5, 7, 2, 0.5));
            link = Union(link, Cylinder(5, 0.4, -0.7, 0.7));
            foreach (int vid in link.VertexIndices()) {     // (on a grid, so that the shifts below are exact)
                Vector3d v = link.GetVertex(vid) * (1 << 30);
                link.SetVertex(vid, new Vector3d(Math.Round(v.x), Math.Round(v.y), Math.Round(v.z)) / (1 << 30));
            }
            var all = new DMesh3();
            for (int i = 0; i < links; ++i)
                MeshEditor.Append(all, Moved(link, Matrix3d.Identity, new Vector3d(5 * i, 0, 0)));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(all, true));
            return all;
        }

        // Facets of a round pin shave the link around it many times. The overlap step then needs more than MaxHulls pieces; the second attempt cuts the
        // links at their own slots. The result is the same at another power of two, on all threads and in a second run.
        [Theory]
        [InlineData(1.0, 1)]
        [InlineData(0.0078125, 0)]
        public void HingeChain_SecondAttemptCutsAtTheSlots(double scale, int maxThreads)
        {
            DMesh3 chain = HingeChain(3, 6);
            MeshTransforms.Scale(chain, scale);
            var d = new MeshConvexDecomposition(chain) { MaxHulls = 8, MctsIterations = 0, SamplePointCount = 256, MaxThreads = maxThreads };
            Assert.True(d.Compute(), d.Error);
            Assert.Equal("", d.Error ?? "");
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(chain, d, checkCertifiedConcavity: false);
            Assert.Equal(8, d.Hulls.Count);
            if (maxThreads == 1) {
                double volume = d.TotalHullVolume;
                Assert.True(d.Compute(), d.Error);
                Assert.Equal(volume, d.TotalHullVolume);
            }
        }

        // The overlap step cuts its candidate planes side by side and judges them in their order: the choice and the attempt count are
        // those of the serial loop (a batch of one). The other hull lies in the notch of the L. The first plane misses, so a batch
        // follows; the next plane frees both arms and is taken, and the cuts behind it must neither be chosen nor counted.
        [Theory]
        [InlineData(0)]     // the plane x = 0.5 comes first
        [InlineData(1)]     // the plane y = 0.5 comes first
        public void OverlapStep_CutsSideBySide_GiveTheSerialResult(int firstAxis)
        {
            DMesh3 l = MeshConvexDecompositionTests.BuildLBracket();
            var hull = new ConvexHull3(l) { BuildMesh = true };
            Assert.True(hull.Compute());
            var other = new ConvexHull3(MeshConvexDecompositionTests.MakeBox(0.7, 0.7, 0.2, 1.2, 1.2, 0.8)) { BuildMesh = true };
            Assert.True(other.Compute());
            Vector3d a = firstAxis == 0 ? Vector3d.AxisX : Vector3d.AxisY, b = firstAxis == 0 ? Vector3d.AxisY : Vector3d.AxisX;
            var cuts = new List<MeshConvexDecomposition.CuttingPlane> {
                new MeshConvexDecomposition.CuttingPlane(a, 5.0, 0.0, false),   // misses
                new MeshConvexDecomposition.CuttingPlane(a, 0.5, 0.0, false),
                new MeshConvexDecomposition.CuttingPlane(b, 0.5, 0.0, false),
                new MeshConvexDecomposition.CuttingPlane(a, 0.3, 0.0, false) };
            (long attempts, List<DMesh3> parts) Run(int batch)
            {
                var leaves = new List<MeshConvexDecomposition.WorkingPiece> { new MeshConvexDecomposition.WorkingPiece {
                    Part = l, HullObj = hull, HullMesh = hull.Result, HullVolume = hull.Volume,
                    PartVolume = MeshConvexDecomposition.SignedVolume(l), Bounds = l.CachedBounds } };
                long attempts = 0;
                Assert.True(new MeshConvexDecomposition(l) { OverlapBatchForTests = batch }.TryCommitOverlapSplit(
                    leaves, 64, 0, other, cuts, 2, 10.0, 2.8, 2.8e-9, out bool hitBudget, out bool cancelled, ref attempts));
                Assert.False(hitBudget || cancelled);
                return (attempts, leaves.Where(p => p.Alive).Select(p => p.Part).ToList());
            }
            var serial = Run(1);
            var wide = Run(4);      // (more at once than a machine may have cores is deliberate)
            Assert.Equal(2L, serial.attempts);
            Assert.Equal(serial.attempts, wide.attempts);
            Assert.Equal(serial.parts.Count, wide.parts.Count);
            for (int i = 0; i < serial.parts.Count; ++i)
                MeshConvexDecompositionTests.AssertMeshesBitIdentical(serial.parts[i], wide.parts[i], $"part[{i}]");
        }

        // Where the second attempt fails too, the result of the run at the limit stays.
        [Theory]
        [InlineData(5)]
        [InlineData(7)]
        public void HingeChain_SecondAttemptFails_KeepsTheEarlierResult(int maxHulls)
        {
            var d = new MeshConvexDecomposition(HingeChain(3, 6)) { MaxHulls = maxHulls, MctsIterations = 0, SamplePointCount = 256, AllowOverlapFallback = false };
            Assert.False(d.Compute());
            Assert.Equal(ConvexDecompositionStatus.BudgetExceeded, d.Status);
            Assert.Equal(maxHulls, d.Hulls.Count);
        }

        // A piece whose certification failed in the overlap step has only a sampled estimate: it is certified again, never returned with it.
        [Theory]
        [InlineData(1)]
        [InlineData(4)]
        public void OverlapStep_FailedCertification_IsNeverASuccessWithoutOne(int chain)
        {
            var d = new MeshConvexDecomposition(Chain(Chains[chain])) { ConcavityThreshold = 0.1, MctsIterations = 60, OverlapCertifyFailsTestHook = true };
            if (d.Compute())
                Assert.All(d.Pieces, p => Assert.True(p.ConcavityCertified));
            Assert.True(d.Counts["overlap_splits"] > 0);
        }

        // A plane 1e-11 beside corners of the piece: without the rule that they count as on it, one half keeps a hair of that thickness.
        [Theory]
        [InlineData(1e-11)]
        [InlineData(-1e-11)]
        [InlineData(3e-12)]
        public void ExactPlaneCut_BesideCorners_LeavesNoHair(double beside)
        {
            DMesh3 l = MeshConvexDecompositionReliabilityTests.Rotated(MeshConvexDecompositionTests.BuildLBracket(), 37);
            Matrix3d rot = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37);
            // the plane of the inner face x = 0.5, turned by a tiny angle about a line in it
            Vector3d normal = (rot * new Vector3d(1, beside, 0)).Normalized;
            double offset = normal.Dot(rot * new Vector3d(0.5, 1.0, 0));
            foreach (double scale in new[] { 1.0, 1024.0 }) {
                DMesh3 m = new DMesh3(l);
                MeshTransforms.Scale(m, scale, scale, scale);
                Assert.True(MeshConvexDecomposition.ExactPlaneCut(m, normal, scale * offset, out DMesh3 neg, out DMesh3 pos, out _, out string error), error);
                foreach (DMesh3 half in new[] { neg, pos }) {
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(half, true));
                    foreach (int a in half.VertexIndices())
                        foreach (int b in half.VertexIndices())
                            Assert.True(a == b || half.GetVertex(a).Distance(half.GetVertex(b)) > 1e-6 * scale, "two corners at one place");
                }
                Assert.Equal(MeshConvexDecomposition.SignedVolume(m), MeshConvexDecomposition.SignedVolume(neg) + MeshConvexDecomposition.SignedVolume(pos), 1e-9 * scale * scale * scale);
            }
        }

        // The cut takes nothing but a hair off, or the whole piece is as thin as the rule's distance: nothing to split.
        [Fact]
        public void ExactPlaneCut_OnlyAHair_IsNoSplit()
        {
            DMesh3 box = MeshConvexDecompositionTests.MakeBox(0, 0, 0, 1, 1, 1);
            Assert.False(MeshConvexDecomposition.ExactPlaneCut(box, Vector3d.AxisX, 1e-11, out _, out _, out bool nonSplitting, out _));
            Assert.True(nonSplitting);
            DMesh3 foil = MeshConvexDecompositionTests.MakeBox(0, 0, 0, 1, 1, 5e-11);
            Assert.False(MeshConvexDecomposition.ExactPlaneCut(foil, Vector3d.AxisZ, 2e-11, out _, out _, out nonSplitting, out _));
            Assert.True(nonSplitting);
            Assert.True(MeshConvexDecomposition.ExactPlaneCut(foil, Vector3d.AxisX, 0.5, out DMesh3 neg, out DMesh3 pos, out _, out string error), error);
            Assert.Equal(2.5e-11, MeshConvexDecomposition.SignedVolume(neg), 1e-15);
            Assert.Equal(2.5e-11, MeshConvexDecomposition.SignedVolume(pos), 1e-15);
        }

        // The rule is for hairs only: a slab thicker than 1e-10 of the diagonal is cut off, at every size.
        [Theory]
        [InlineData(1.0)]
        [InlineData(1024.0)]
        public void ExactPlaneCut_ThinSlabAboveTheTolerance_IsSplit(double size)
        {
            DMesh3 box = MeshConvexDecompositionTests.MakeBox(0, 0, 0, size, size, size);
            double slab = 3e-10 * box.CachedBounds.DiagonalLength;
            Assert.True(MeshConvexDecomposition.ExactPlaneCut(box, Vector3d.AxisX, size - slab, out DMesh3 neg, out DMesh3 pos, out bool nonSplitting, out string error), error);
            Assert.False(nonSplitting);
            Assert.Equal(slab, pos.CachedBounds.Width, 1e-12 * size);
            Assert.Equal(size - slab, neg.CachedBounds.Width, 1e-12 * size);
        }

        // Chains whose cuts run almost through earlier faces: refused, or solved with hulls of a part below 1e-7 of the volume.
        // (seeds of a generator, see RandomChain)
        [Theory]
        [InlineData(41)]
        [InlineData(81)]
        [InlineData(45)]
        public void Chain_CutsBesideEarlierFaces_NoRefusalAndNoDust(int seed)
        {
            DMesh3 chain = RandomChain(seed);
            MeshConvexDecomposition d = new MeshConvexDecomposition(chain);
            Assert.True(d.Compute(), d.Error);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(chain, d, checkCertifiedConcavity: false);
            Assert.True(d.Pieces.Min(p => p.PartVolume) > 1e-7 * d.InputVolume, $"part of {d.Pieces.Min(p => p.PartVolume) / d.InputVolume:E1} of the volume");
        }

        static DMesh3 RandomChain(int seed)
        {
            var rnd = new Random(seed);
            var all = new DMesh3();
            int n = 2 + rnd.Next(3);
            double spacing = 1.7 + 0.5 * rnd.NextDouble();
            for (int i = 0; i < n; ++i) {
                double l = 1 + rnd.NextDouble(), w = 0.5 * (1 + rnd.NextDouble()), t = 0.1 + 0.3 * rnd.NextDouble(), h = 0.5 * (0.1 + 0.5 * rnd.NextDouble());
                DMesh3 frame = Moved(Difference(MeshConvexDecompositionTests.MakeBox(0, 0, 0, 2 * l, 2 * w, 2 * h),
                    MeshConvexDecompositionTests.MakeBox(t, t, -1, 2 * l - t, 2 * w - t, 2 * h + 1)), Matrix3d.Identity, new Vector3d(-l, -w, -h));
                if (seed % 2 == 1) {
                    double angle = 10 * rnd.NextDouble() - 5;
                    frame = Moved(frame, Matrix3d.AxisAngleD(new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble()).Normalized, angle), Vector3d.Zero);
                }
                MeshEditor.Append(all, Moved(frame, i % 2 == 1 ? QuarterTurn : Matrix3d.Identity, new Vector3d(i * spacing, 0, 0)));
            }
            Assert.Equal("", MeshRobustRepair.NotCleanReason(all, true));
            return all;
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


        // MaxThreads = 1 is a serial loop here too: no cut is evaluated that the choice does not need, and nothing runs side by side.
        [Fact]
        public void OverlapStep_MaxThreadsOne_CutsOneAfterTheOther()
        {
            DMesh3 l = MeshConvexDecompositionTests.BuildLBracket();
            var hull = new ConvexHull3(l) { BuildMesh = true };
            Assert.True(hull.Compute());
            var other = new ConvexHull3(MeshConvexDecompositionTests.MakeBox(0.7, 0.7, 0.2, 1.2, 1.2, 0.8)) { BuildMesh = true };
            Assert.True(other.Compute());
            var cuts = new List<MeshConvexDecomposition.CuttingPlane>();
            foreach (double x in new[] { 5.0, 0.5, 0.3, 0.2 })      // (the first misses, the second is taken)
                cuts.Add(new MeshConvexDecomposition.CuttingPlane(Vector3d.AxisX, x, 0.0, false));
            var leaves = new List<MeshConvexDecomposition.WorkingPiece> { new MeshConvexDecomposition.WorkingPiece {
                Part = l, HullObj = hull, HullMesh = hull.Result, HullVolume = hull.Volume,
                PartVolume = MeshConvexDecomposition.SignedVolume(l), Bounds = l.CachedBounds } };
            long attempts = 0;
            var d = new MeshConvexDecomposition(l) { MaxThreads = 1 };
            Assert.True(d.TryCommitOverlapSplit(leaves, 64, 0, other, cuts, 2, 10.0, 2.8, 2.8e-9, out _, out _, ref attempts));
            Assert.Equal(2L, attempts);
            Assert.Equal(2L, d.OverlapCutsEvaluatedForTests);
        }

        // What a batch notes is what the serial loop notes: a cut over the piece limit counts even if its parts are no use, and a film only if the loop
        // reaches its cut. (z = 0.5: both halves still meet the other hull; x = 1.99999: a film at the end of an arm)
        [Theory]
        [InlineData(2, 2, 0.5, false, true, false)]
        [InlineData(64, 0, 0.5, true, false, false)]
        [InlineData(64, 0, 1.99999, true, false, true)]
        public void OverlapStep_CutsSideBySide_NoteWhatTheSerialLoopNotes(int pieceLimit, int axis, double at, bool done, bool budget, bool film)
        {
            DMesh3 l = MeshConvexDecompositionTests.BuildLBracket();
            var hull = new ConvexHull3(l) { BuildMesh = true };
            Assert.True(hull.Compute());
            var other = new ConvexHull3(MeshConvexDecompositionTests.MakeBox(0.7, 0.7, 0.2, 1.2, 1.2, 0.8)) { BuildMesh = true };
            Assert.True(other.Compute());
            Vector3d n = axis == 0 ? Vector3d.AxisX : Vector3d.AxisZ;
            var cuts = new List<MeshConvexDecomposition.CuttingPlane> {
                new MeshConvexDecomposition.CuttingPlane(Vector3d.AxisX, 5.0, 0.0, false),      // misses
                new MeshConvexDecomposition.CuttingPlane(n, at, 0.0, false) };
            if (done) {
                cuts.Add(new MeshConvexDecomposition.CuttingPlane(Vector3d.AxisX, 0.5, 0.0, false));
                cuts.Add(new MeshConvexDecomposition.CuttingPlane(Vector3d.AxisX, 1.99999, 0.0, false));
            }
            foreach (int batch in new[] { 1, 4 }) {
                var leaves = new List<MeshConvexDecomposition.WorkingPiece> { new MeshConvexDecomposition.WorkingPiece {
                    Part = l, HullObj = hull, HullMesh = hull.Result, HullVolume = hull.Volume,
                    PartVolume = MeshConvexDecomposition.SignedVolume(l), Bounds = l.CachedBounds } };
                long attempts = 0;
                var d = new MeshConvexDecomposition(l) { OverlapBatchForTests = batch };
                Assert.Equal(done, d.TryCommitOverlapSplit(leaves, pieceLimit, 0, other, cuts, 2, 10.0, 2.8, 2.8e-9, out bool hitBudget, out _, ref attempts));
                Assert.Equal(budget, hitBudget);
                Assert.Equal(film, d.filmsCut);
            }
        }

        // An error of a cut is raised where the serial loop raises it, and not if the loop never reaches the cut.
        [Theory]
        [InlineData(1)]
        [InlineData(4)]
        public void OverlapStep_AnErrorOfACut_IsRaisedOnlyIfTheLoopReachesIt(int batch)
        {
            DMesh3 l = MeshConvexDecompositionTests.BuildLBracket();
            var hull = new ConvexHull3(l) { BuildMesh = true };
            Assert.True(hull.Compute());
            var other = new ConvexHull3(MeshConvexDecompositionTests.MakeBox(0.7, 0.7, 0.2, 1.2, 1.2, 0.8)) { BuildMesh = true };
            Assert.True(other.Compute());
            var miss = new MeshConvexDecomposition.CuttingPlane(Vector3d.AxisX, 5.0, 0.0, false);
            var good = new MeshConvexDecomposition.CuttingPlane(Vector3d.AxisX, 0.5, 0.0, false);
            var bad = new MeshConvexDecomposition.CuttingPlane(Vector3d.AxisX, 0.3, 0.0, false);
            bool Run(params MeshConvexDecomposition.CuttingPlane[] cuts)
            {
                var leaves = new List<MeshConvexDecomposition.WorkingPiece> { new MeshConvexDecomposition.WorkingPiece {
                    Part = l, HullObj = hull, HullMesh = hull.Result, HullVolume = hull.Volume,
                    PartVolume = MeshConvexDecomposition.SignedVolume(l), Bounds = l.CachedBounds } };
                long attempts = 0;
                return new MeshConvexDecomposition(l) {
                    OverlapBatchForTests = batch, OverlapCutTestHook = c => { if (c.Offset == 0.3) throw new InvalidOperationException("bad"); } }.TryCommitOverlapSplit(
                    leaves, 64, 0, other, cuts.ToList(), 2, 10.0, 2.8, 2.8e-9, out _, out _, ref attempts);
            }
            Assert.True(Run(miss, good, bad));
            Assert.Throws<InvalidOperationException>(() => Run(miss, bad, good));
        }
    }
}
