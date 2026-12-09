using System;
using System.Collections.Generic;
using System.Linq;
using System.Security.Cryptography;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression tests for DualContouring.stable_edge_key encoding the wall flag in its hidden-result cache key:
    /// when a fine interface edge flips from inside-inside (gap test) to outside-outside (wall test) or vice versa
    /// across SetRefinement grow rounds, hiddenResults must not reuse the stale test of the opposite kind.
    /// </summary>
    public class DualContouringHiddenCacheKeyTests
    {
        class LambdaImplicit : ImplicitFunction3d
        {
            public Func<Vector3d, double> F;
            public double Value(ref Vector3d pt) { return F(pt); }
        }

        static string MeshHash(DMesh3 mesh)
        {
            using (var sha = SHA256.Create()) {
                var buf = new List<byte>(mesh.VertexCount * 24 + mesh.TriangleCount * 12 + 16);
                buf.AddRange(BitConverter.GetBytes(mesh.VertexCount));
                buf.AddRange(BitConverter.GetBytes(mesh.TriangleCount));
                foreach (int vid in mesh.VertexIndices()) {
                    Vector3d v = mesh.GetVertex(vid);
                    buf.AddRange(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(v.x)));
                    buf.AddRange(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(v.y)));
                    buf.AddRange(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(v.z)));
                }
                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i t = mesh.GetTriangle(tid);
                    buf.AddRange(BitConverter.GetBytes(t.a));
                    buf.AddRange(BitConverter.GetBytes(t.b));
                    buf.AddRange(BitConverter.GetBytes(t.c));
                }
                return BitConverter.ToString(sha.ComputeHash(buf.ToArray())).Replace("-", "");
            }
        }

        static (List<Vector3i> candidates, AxisAlignedBox3d bounds, Func<Vector3d, double> field) SubCellBumpsScene(double cell, int seed)
        {
            var rnd = new Random(seed);
            var balls = new List<Vector3d>();
            for (int i = 0; i < 60; ++i) {
                Vector3d d = new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5).Normalized;
                balls.Add((1.0 + 0.12 * rnd.NextDouble()) * d);
            }
            Func<Vector3d, double> f = (q) => {
                double v = q.Length - 1.0;
                foreach (Vector3d b in balls)
                    v = Math.Min(v, q.Distance(b) - 0.06);
                return v;
            };
            double extent = 1.35;
            var bounds = new AxisAlignedBox3d(-extent * Vector3d.One, extent * Vector3d.One);
            int n = (int)Math.Ceiling(2 * extent / cell);
            var candidates = new List<Vector3i>();
            for (int k = 0; k < n; ++k)
                for (int j = 0; j < n; ++j)
                    for (int i = 0; i < n; ++i) {
                        Vector3d center = bounds.Min + cell * new Vector3d(i + 0.5, j + 0.5, k + 0.5);
                        if (Math.Abs(f(center)) < cell)
                            candidates.Add(new Vector3i(i, j, k));
                    }
            return (candidates, bounds, f);
        }

        static List<Vector3i> FineCandidatesFor(AxisAlignedBox3d bounds, double cell, int factor, IEnumerable<Vector3i> refinedCells, Func<Vector3d, double> f)
        {
            double hf = cell / factor;
            var fine = new List<Vector3i>();
            foreach (Vector3i c in refinedCells) {
                for (int fk = 0; fk < factor; ++fk)
                    for (int fj = 0; fj < factor; ++fj)
                        for (int fi = 0; fi < factor; ++fi) {
                            Vector3i fc = factor * c + new Vector3i(fi, fj, fk);
                            Vector3d center = bounds.Min + hf * new Vector3d(fc.x + 0.5, fc.y + 0.5, fc.z + 0.5);
                            if (Math.Abs(f(center)) < hf)
                                fine.Add(fc);
                        }
            }
            return fine;
        }

        // Minimal unit test (fails on master):
        // With F = 4, fine edge e = (4,4,5)-(4,4,6) has BOTH endpoints strictly interior to coarse Z-edge E=(1,1,1)
        // shared by refined block R=(1,1,1) and its 3 unrefined coarse neighbours.
        // - signFlipToInside = true: Round 0 imposes both endpoints of e to outside (+1, HiddenWallF => true, cached);
        //   Round 1 refines the other 3 blocks around E so both endpoints take trueSign (-1, HiddenGapF => false).
        //   Without the wall bit in stable_edge_key, Round 1 hits the cached wall result and reports HiddenGapEdges > 0.
        // - signFlipToInside = false: symmetric reverse (inside -> outside).
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void GrowRound_ImposedEdgeSignFlip_DoesNotCollideGapAndWallCache(bool signFlipToInside)
        {
            double imposedSign = signFlipToInside ? 1.0 : -1.0;
            double trueSign = -imposedSign;
            var bounds = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(8, 8, 8));
            Func<Vector3i, double> coarseVal = _ => imposedSign;
            // Strictly interior fine nodes (4,4,5) and (4,4,6) on coarse Z-edge E=(1,1,1) have trueSign
            Func<Vector3i, double> fineVal = n =>
                (n.x == 4 && n.y == 4 && (n.z == 5 || n.z == 6)) ? trueSign : imposedSign;
            var fineCands = new[] { new Vector3i(4, 4, 5) };
            // Exactly the round-0 test returns true; the round-1 opposite test returns false
            Func<Vector3d, Vector3d, bool> gapF = (_, __) => !signFlipToInside;
            Func<Vector3d, Vector3d, bool> wallF = (_, __) => signFlipToInside;

            var dcGrow = new DualContouring() {
                IsoValue = 0, InsideIsLess = true, CellSize = 1.0, Bounds = bounds,
                CandidateCells = new List<Vector3i>(), NodeValueF = coarseVal, ParallelCompute = false,
                HiddenGapF = gapF, HiddenWallF = wallF
            };
            dcGrow.SetRefinement(4, new[] { new Vector3i(1, 1, 1) }, fineCands, fineVal);
            dcGrow.FindCrossings();
            Assert.True((signFlipToInside ? dcGrow.HiddenWallEdges : dcGrow.HiddenGapEdges) > 0,
                "Round 0 must populate hiddenResults on edge (4,4,5)-(4,4,6)");

            // Grow so all 4 coarse blocks around edge E=(1,1,1) are refined -> edge (4,4,5)-(4,4,6) flips to trueSign
            var grown = new[] {
                new Vector3i(1, 1, 1), new Vector3i(0, 1, 1),
                new Vector3i(1, 0, 1), new Vector3i(0, 0, 1)
            };
            dcGrow.SetRefinement(4, grown, fineCands, fineVal);
            dcGrow.FindCrossings();

            var dcFresh = new DualContouring() {
                IsoValue = 0, InsideIsLess = true, CellSize = 1.0, Bounds = bounds,
                CandidateCells = new List<Vector3i>(), NodeValueF = coarseVal, ParallelCompute = false,
                HiddenGapF = gapF, HiddenWallF = wallF
            };
            dcFresh.SetRefinement(4, grown, fineCands, fineVal);
            dcFresh.FindCrossings();

            Assert.Equal(dcFresh.HiddenGapEdges, dcGrow.HiddenGapEdges);
            Assert.Equal(dcFresh.HiddenWallEdges, dcGrow.HiddenWallEdges);
            Assert.Equal(dcFresh.HiddenEdges.Count, dcGrow.HiddenEdges.Count);
            for (int i = 0; i < dcFresh.HiddenEdges.Count; ++i) {
                Assert.Equal(dcFresh.HiddenEdges[i].Wall, dcGrow.HiddenEdges[i].Wall);
                Assert.Equal(dcFresh.HiddenEdges[i].A, dcGrow.HiddenEdges[i].A);
                Assert.Equal(dcFresh.HiddenEdges[i].B, dcGrow.HiddenEdges[i].B);
            }
            if (signFlipToInside)
                Assert.Equal(0, dcGrow.HiddenGapEdges);
            else
                Assert.Equal(0, dcGrow.HiddenWallEdges);
        }

        // SubCellBumps seed 11, F = 4 grow rounds (fails on master: master reports 775 vs fresh 761)
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void GrowRound_SubCellBumpsS11F4_HiddenCountsEqualFreshSearch(bool parallel)
        {
            double cell = 0.26;
            int factor = 4;
            var (candidates, bounds, f) = SubCellBumpsScene(cell, seed: 11);
            double hf = cell / factor;
            Func<Vector3i, double> coarseVal = v => f(bounds.Min + cell * new Vector3d(v.x, v.y, v.z));
            Func<Vector3i, double> fineVal = v => f(bounds.Min + hf * new Vector3d(v.x, v.y, v.z));
            Func<Vector3d, Vector3d, bool> gapF = (a, b) => f(0.5 * (a + b)) > -0.02;
            Func<Vector3d, Vector3d, bool> wallF = (a, b) => f(0.5 * (a + b)) < 0.02;

            var region = new HashSet<Vector3i>(candidates.Where(LocalRefinementTests.RandomRegion(11, 0.35)));
            var dcGrow = new DualContouring() {
                Implicit = new LambdaImplicit() { F = f }, IsoValue = 0, InsideIsLess = true,
                CellSize = cell, Bounds = bounds, CandidateCells = candidates, NodeValueF = coarseVal,
                ParallelCompute = parallel, HiddenGapF = gapF, HiddenWallF = wallF
            };
            dcGrow.SetRefinement(factor, region, FineCandidatesFor(bounds, cell, factor, region, f), fineVal);
            dcGrow.FindCrossings();
            for (int grow = 0; grow < 2 && dcGrow.ImposedCells.Count > 0; ++grow) {
                foreach (Vector3i ic in dcGrow.ImposedCells)
                    for (int dz = -1; dz <= 1; ++dz)
                        for (int dy = -1; dy <= 1; ++dy)
                            for (int dx = -1; dx <= 1; ++dx)
                                region.Add(new Vector3i(ic.x + dx, ic.y + dy, ic.z + dz));
                dcGrow.SetRefinement(factor, region, FineCandidatesFor(bounds, cell, factor, region, f), fineVal);
                dcGrow.FindCrossings();
            }
            dcGrow.Generate();

            var dcFresh = new DualContouring() {
                Implicit = new LambdaImplicit() { F = f }, IsoValue = 0, InsideIsLess = true,
                CellSize = cell, Bounds = bounds, CandidateCells = candidates, NodeValueF = coarseVal,
                ParallelCompute = parallel, HiddenGapF = gapF, HiddenWallF = wallF
            };
            dcFresh.SetRefinement(factor, region, FineCandidatesFor(bounds, cell, factor, region, f), fineVal);
            dcFresh.FindCrossings();
            dcFresh.Generate();

            Assert.Equal("", MeshRobustRepair.NotCleanReason(dcGrow.Mesh, true));
            Assert.Equal(dcFresh.HiddenGapEdges, dcGrow.HiddenGapEdges);
            Assert.Equal(dcFresh.HiddenWallEdges, dcGrow.HiddenWallEdges);
            Assert.Equal(dcFresh.HiddenEdges.Count, dcGrow.HiddenEdges.Count);
            Assert.Equal(MeshHash(dcFresh.Mesh), MeshHash(dcGrow.Mesh));
        }

        // Reuse (re-running FindCrossings + Generate on the same instance) and Determinism (parallel == serial, repeated runs)
        [Fact]
        public void GrowRound_HiddenCacheKey_DeterministicAndReusable()
        {
            double cell = 0.30;
            int factor = 4;
            var (candidates, bounds, f) = SubCellBumpsScene(cell, seed: 11);
            double hf = cell / factor;
            Func<Vector3i, double> coarseVal = v => f(bounds.Min + cell * new Vector3d(v.x, v.y, v.z));
            Func<Vector3i, double> fineVal = v => f(bounds.Min + hf * new Vector3d(v.x, v.y, v.z));
            Func<Vector3d, Vector3d, bool> gapF = (a, b) => f(0.5 * (a + b)) > -0.02;
            Func<Vector3d, Vector3d, bool> wallF = (a, b) => f(0.5 * (a + b)) < 0.02;

            Func<bool, (int gap, int wall, string hash, DualContouring dc)> run = (parallel) => {
                var region = new HashSet<Vector3i>(candidates.Where(LocalRefinementTests.RandomRegion(11, 0.35)));
                var dc = new DualContouring() {
                    Implicit = new LambdaImplicit() { F = f }, IsoValue = 0, InsideIsLess = true,
                    CellSize = cell, Bounds = bounds, CandidateCells = candidates, NodeValueF = coarseVal,
                    ParallelCompute = parallel, HiddenGapF = gapF, HiddenWallF = wallF
                };
                dc.SetRefinement(factor, region, FineCandidatesFor(bounds, cell, factor, region, f), fineVal);
                dc.FindCrossings();
                foreach (Vector3i ic in dc.ImposedCells)
                    region.Add(ic);
                dc.SetRefinement(factor, region, FineCandidatesFor(bounds, cell, factor, region, f), fineVal);
                dc.FindCrossings();
                dc.Generate();
                return (dc.HiddenGapEdges, dc.HiddenWallEdges, MeshHash(dc.Mesh), dc);
            };

            var s = run(false);
            var p1 = run(true);
            var p2 = run(true);
            Assert.True(s.gap > 0 && s.wall > 0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(s.dc.Mesh, true));
            Assert.Equal(s.gap, p1.gap);
            Assert.Equal(s.wall, p1.wall);
            Assert.Equal(s.gap, p2.gap);
            Assert.Equal(s.wall, p2.wall);
            Assert.Equal(s.hash, p1.hash);
            Assert.Equal(s.hash, p2.hash);

            // Reuse same instance: explicitly re-run FindCrossings() + Generate() so hiddenResults and stable_edge_key run again
            p1.dc.FindCrossings();
            p1.dc.Generate();
            Assert.Equal(s.gap, p1.dc.HiddenGapEdges);
            Assert.Equal(s.wall, p1.dc.HiddenWallEdges);
            Assert.Equal(s.hash, MeshHash(p1.dc.Mesh));
        }

        // Similarity.All invariance across all axis-aligned frames (Identity, Utm, Pow2Small, Pow2Large, Millimetre, Kilometre):
        // every frame matches a fresh search and produces a clean mesh; exact 2^k scale frames are bit-identical to Identity
        [Fact]
        public void GrowRound_HiddenCacheKey_SimilarityAll_MatchesFresh()
        {
            double cell = 0.32;
            int factor = 4;
            var (candidates, bounds, f) = SubCellBumpsScene(cell, seed: 11);
            var r0 = new HashSet<Vector3i>(candidates.Where(LocalRefinementTests.RandomRegion(11, 0.35)));
            var r1 = new HashSet<Vector3i>(candidates.Where(LocalRefinementTests.RandomRegion(11, 0.60)));

            int idGap = -1, idWall = -1;
            DMesh3 idMesh = null;
            int testedFrames = 0;

            foreach (Similarity sim in Similarity.All()) {
                // Skip rotated frames (grid-aligned candidate indices require axis-aligned lattice)
                if (!sim.Rotation.EpsilonEqual(Matrix3d.Identity, 0))
                    continue;
                testedFrames++;
                double sc = sim.Scale;
                Func<Vector3d, double> xf = q => sc * f(sim.Inverse(q));
                Vector3d origin = sim.Apply(bounds.Min);
                double h = cell * sc;
                double hf = h / factor;
                AxisAlignedBox3d b = new AxisAlignedBox3d(origin, origin + (bounds.Max - bounds.Min) * sc);
                Func<Vector3i, double> cVal = v => xf(origin + h * new Vector3d(v.x, v.y, v.z));
                Func<Vector3i, double> fVal = v => xf(origin + hf * new Vector3d(v.x, v.y, v.z));
                Func<Vector3d, Vector3d, bool> gapF = (a, c) => xf(0.5 * (a + c)) > -0.02 * sc;
                Func<Vector3d, Vector3d, bool> wallF = (a, c) => xf(0.5 * (a + c)) < 0.02 * sc;
                var fine0 = FineCandidatesFor(b, h, factor, r0, xf);
                var fine1 = FineCandidatesFor(b, h, factor, r1, xf);

                var dcGrow = new DualContouring() {
                    Implicit = new LambdaImplicit() { F = xf }, IsoValue = 0, InsideIsLess = true,
                    CellSize = h, Bounds = b, CandidateCells = candidates, NodeValueF = cVal,
                    ParallelCompute = false, HiddenGapF = gapF, HiddenWallF = wallF
                };
                dcGrow.SetRefinement(factor, r0, fine0, fVal);
                dcGrow.FindCrossings();
                dcGrow.SetRefinement(factor, r1, fine1, fVal);
                dcGrow.FindCrossings();
                dcGrow.Generate();

                var dcFresh = new DualContouring() {
                    Implicit = new LambdaImplicit() { F = xf }, IsoValue = 0, InsideIsLess = true,
                    CellSize = h, Bounds = b, CandidateCells = candidates, NodeValueF = cVal,
                    ParallelCompute = false, HiddenGapF = gapF, HiddenWallF = wallF
                };
                dcFresh.SetRefinement(factor, r1, fine1, fVal);
                dcFresh.FindCrossings();

                Assert.True(dcGrow.HiddenGapEdges > 0 && dcGrow.HiddenWallEdges > 0, $"frame {sim.Name} must test hidden edges");
                Assert.Equal("", MeshRobustRepair.NotCleanReason(dcGrow.Mesh, true));
                Assert.Equal(dcFresh.HiddenGapEdges, dcGrow.HiddenGapEdges);
                Assert.Equal(dcFresh.HiddenWallEdges, dcGrow.HiddenWallEdges);
                Assert.Equal(dcFresh.HiddenEdges.Count, dcGrow.HiddenEdges.Count);

                if (sim.Name == Similarity.Identity.Name) {
                    idGap = dcGrow.HiddenGapEdges;
                    idWall = dcGrow.HiddenWallEdges;
                    idMesh = dcGrow.Mesh;
                } else if (sim.IsExact) {
                    Assert.Equal(idGap, dcGrow.HiddenGapEdges);
                    Assert.Equal(idWall, dcGrow.HiddenWallEdges);
                    Assert.Equal("", Invariance.Difference(idMesh, Invariance.MappedBack(dcGrow.Mesh, sim)));
                }
            }
            Assert.True(testedFrames >= 6, $"expected all 6 axis-aligned Similarity.All frames, got {testedFrames}");
        }
    }
}
