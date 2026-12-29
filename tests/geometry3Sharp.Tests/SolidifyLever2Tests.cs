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
    /// Tests for solidify Lever 2 (#2429, strictly bit-identical):
    /// - 2a: SkipFinalGapCheck skips the final-level hidden gap/wall edge check when maxLevels is reached;
    /// - 2b: tooLarge global fallback jumps directly from the coarse hidden-edge scan without repeating coarse;
    /// - 2c: incremental DualContouring.FindCrossings on monotone SetRefinement growth at the same factor F;
    /// - PostProcess skips the global contour self-intersection count when DC certified the contour SI-free.
    /// </summary>
    public class SolidifyLever2Tests
    {
        static readonly Quaterniond OffAxis = Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 27);

        static DMesh3 Box(Vector3d min, Vector3d max)
        {
            return new TrivialBox3Generator() { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)) }.Generate().MakeDMesh();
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

        // Procedural stand-in A (98925 pattern): large body + localized narrow gap (~0.35 cells) so local refinement stays < 50%
        static DMesh3 LocalGapStandIn(double cell)
        {
            DMesh3 m = Box(new Vector3d(-6, -3, -1.5), new Vector3d(6, 3, 1.5));
            MeshEditor.Append(m, Box(new Vector3d(7, -0.8, -0.8), new Vector3d(8.5, 0, 0.8)));
            MeshEditor.Append(m, Box(new Vector3d(7, 0.35 * cell, -0.8), new Vector3d(8.5, 0.8 + 0.35 * cell, 0.8)));
            MeshTransforms.Rotate(m, Vector3d.Zero, OffAxis);
            return m;
        }

        // Procedural stand-in B (47567 / 47564 / 53800 / 681062 / §3 pattern): parallel thin plates separated by 0.35 cells across the whole surface (triggers tooLarge)
        static DMesh3 WideThinPlatesStandIn(double cell)
        {
            DMesh3 m = Box(new Vector3d(-3, -2, -0.6), new Vector3d(3, 2, 0));
            MeshEditor.Append(m, Box(new Vector3d(-3, -2, 0.35 * cell), new Vector3d(3, 2, 0.6 + 0.35 * cell)));
            MeshTransforms.Rotate(m, Vector3d.Zero, OffAxis);
            return m;
        }

        // Procedural stand-in C: has both a fixable gap (0.35 cells, driving refinement to maxLevels = 2)
        // and a sub-final gap (0.08 cells < cell / 4) so hidden gap edges remain even at maxLevels = 2
        static DMesh3 UnfixableThinGapStandIn(double cell)
        {
            DMesh3 m = Box(new Vector3d(-2, -1.5, -0.6), new Vector3d(2, 1.5, 0));
            MeshEditor.Append(m, Box(new Vector3d(-2, -1.5, 0.35 * cell), new Vector3d(0, 1.5, 0.6 + 0.35 * cell)));
            MeshEditor.Append(m, Box(new Vector3d(0.2, -1.5, 0.08 * cell), new Vector3d(2, 1.5, 0.6 + 0.08 * cell)));
            MeshTransforms.Rotate(m, Vector3d.Zero, OffAxis);
            return m;
        }

        // Procedural stand-in D: closed manifold SI-free mesh (two concentric finely tessellated spheres separated by 0.03)
        // whose Pass-1 QEM reduce collapses outer-shell triangles across the inner shell, creating self-intersections
        static DMesh3 ReduceSelfIntersectingMesh()
        {
            DMesh3 outer = new Sphere3Generator_NormalizedCube() { Radius = 1.0, EdgeVertices = 10 }.Generate().MakeDMesh();
            DMesh3 inner = new Sphere3Generator_NormalizedCube() { Radius = 0.97, EdgeVertices = 10 }.Generate().MakeDMesh();
            inner.ReverseOrientation();
            MeshEditor.Append(outer, inner);
            return outer;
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

        class LambdaImplicit : ImplicitFunction3d
        {
            public Func<Vector3d, double> F;
            public double Value(ref Vector3d pt) { return F(pt); }
        }

        // --- 2a: SkipFinalGapCheck ---

        [Theory]
        [InlineData(0)] // local gap stand-in (98925 pattern)
        [InlineData(1)] // wide thin plates (tooLarge pattern)
        [InlineData(2)] // fixable + sub-final thin gap (hidden gaps remain at final level)
        [InlineData(3)] // pinned ThinPlates(1)
        [InlineData(4)] // pinned ThinPlates(2)
        public void SkipFinalGapCheck_ProducesBitIdenticalMesh(int sceneId)
        {
            DMesh3 input;
            double cell = 0;
            int res = 36;
            int maxLevels = 2;
            switch (sceneId) {
                case 0: cell = 0.5; input = LocalGapStandIn(cell); break;
                case 1: cell = 0.35; input = WideThinPlatesStandIn(cell); break;
                case 2: cell = 0.35; input = UnfixableThinGapStandIn(cell); break;
                case 3: input = MeshRobustRepairTests.ThinPlates(1); res = 24; break;
                default: input = MeshRobustRepairTests.ThinPlates(2); res = 24; break;
            }

            var withGaps = new MeshWindingNumberSolidify(input) {
                CellSize = cell, GridResolution = res, Adaptive = true, MaxRefineLevels = maxLevels, MinRefineEdges = 1,
                SkipFinalGapCheck = false
            };
            var skipGaps = new MeshWindingNumberSolidify(input) {
                CellSize = cell, GridResolution = res, Adaptive = true, MaxRefineLevels = maxLevels, MinRefineEdges = 1,
                SkipFinalGapCheck = true
            };
            Assert.True(withGaps.Compute());
            Assert.True(skipGaps.Compute());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(skipGaps.Result, true));
            Assert.Equal(MeshHash(withGaps.Result), MeshHash(skipGaps.Result));
            Assert.Equal("", Invariance.Difference(withGaps.Result, skipGaps.Result));
            Assert.Equal(withGaps.UsedCellSize, skipGaps.UsedCellSize);
            Assert.Equal(withGaps.RefinedCells, skipGaps.RefinedCells);
            Assert.Equal(withGaps.RefineFactor, skipGaps.RefineFactor);
            Assert.Equal(withGaps.WindingNodes, skipGaps.WindingNodes);
            if (sceneId == 2) {
                // proves the final-level gap check was actually skipped (kills mutation removing SkipFinalGapCheck)
                Assert.True(withGaps.HiddenGapEdges + withGaps.HiddenWallEdges > 0, "expected remaining hidden edges at maxLevels");
                Assert.Equal(0, skipGaps.HiddenGapEdges);
                Assert.Equal(0, skipGaps.HiddenWallEdges);
            }
        }

        [Fact]
        public void SkipFinalGapCheck_MaxLevelsZero_SkipsCoarseGapsBitIdentical()
        {
            double cell = 0.35;
            DMesh3 input = WideThinPlatesStandIn(cell);
            var withGaps = new MeshWindingNumberSolidify(input) { CellSize = cell, Adaptive = true, MaxRefineLevels = 0, SkipFinalGapCheck = false };
            var skipGaps = new MeshWindingNumberSolidify(input) { CellSize = cell, Adaptive = true, MaxRefineLevels = 0, SkipFinalGapCheck = true };
            Assert.True(withGaps.Compute());
            Assert.True(skipGaps.Compute());
            Assert.True(withGaps.HiddenGapEdges + withGaps.HiddenWallEdges > 0);
            Assert.Equal(0, skipGaps.HiddenGapEdges);
            Assert.Equal(0, skipGaps.HiddenWallEdges);
            Assert.Equal(MeshHash(withGaps.Result), MeshHash(skipGaps.Result));
            Assert.Equal("", Invariance.Difference(withGaps.Result, skipGaps.Result));
        }

        // --- 2b: No duplicate coarse pass on tooLarge ---

        [Theory]
        [InlineData(0.0)]  // immediate tooLarge on coarse pass
        [InlineData(0.5)]  // natural tooLarge on wide thin plates
        public void TooLarge_SkipsDuplicateCoarsePass_BitIdenticalToGlobal(double maxLocalFraction)
        {
            double cell = 0.4;
            DMesh3 input = WideThinPlatesStandIn(cell);

            var globalWc = new WindingContouring(new DMesh3[] { input }, null, 1.5, false) {
                LocalRefinement = false, OctreesForTests = new List<WindingNumberOctree>()
            };
            double cellGlobal = cell;
            DMesh3 globalMesh = globalWc.ContourRefined(ref cellGlobal, 2, 1);

            var localWc = new WindingContouring(new DMesh3[] { input }, null, 1.5, false) {
                LocalRefinement = true, MaxLocalFraction = maxLocalFraction, OctreesForTests = new List<WindingNumberOctree>()
            };
            double cellLocal = cell;
            DMesh3 localMesh = localWc.ContourRefined(ref cellLocal, 2, 1);

            Assert.NotNull(globalMesh);
            Assert.NotNull(localMesh);
            Assert.Equal(cellGlobal, cellLocal);
            Assert.True(cellLocal < cell, "must have refined");
            Assert.Equal(1, localWc.RefineFactor);   // fell back to global
            Assert.Equal(MeshHash(globalMesh), MeshHash(localMesh));
            Assert.Equal("", Invariance.Difference(globalMesh, localMesh));
            Assert.Equal(globalWc.GapEdgesPerLevel, localWc.GapEdgesPerLevel);
            // coarse octree from contour_local + refined global octree(s), never a duplicate coarse octree
            Assert.Equal(globalWc.OctreesForTests.Count, localWc.OctreesForTests.Count);
            Assert.Equal(localWc.OctreesForTests.Sum(o => (long)o.NodeCount), localWc.WindingNodes);
        }

        // --- 2c: Incremental FindCrossings ---

        [Theory]
        [InlineData(2, false, false)]
        [InlineData(2, true, false)]
        [InlineData(4, false, false)]
        [InlineData(4, true, false)]
        [InlineData(2, true, true)]
        public void IncrementalFindCrossings_GrowRounds_BitIdenticalToFresh(int factor, bool parallel, bool withHiddenCallbacks)
        {
            double cell = factor == 4 ? 0.26 : 0.22;
            var (candidates, bounds, f) = SubCellBumpsScene(cell, seed: 11);
            double hf = cell / factor;
            Func<Vector3i, double> coarseVal = (v) => f(bounds.Min + cell * new Vector3d(v.x, v.y, v.z));
            Func<Vector3i, double> fineVal = (v) => f(bounds.Min + hf * new Vector3d(v.x, v.y, v.z));
            // Deterministic cheap hidden-edge callbacks that depend only on edge endpoints
            Func<Vector3d, Vector3d, bool> gapF = withHiddenCallbacks
                ? (Func<Vector3d, Vector3d, bool>)((a, b) => f(0.5 * (a + b)) > -0.02) : null;
            Func<Vector3d, Vector3d, bool> wallF = withHiddenCallbacks
                ? (Func<Vector3d, Vector3d, bool>)((a, b) => f(0.5 * (a + b)) < 0.02) : null;

            var region = new HashSet<Vector3i>();
            Func<Vector3i, bool> pick = LocalRefinementTests.RandomRegion(11, 0.35);
            foreach (Vector3i c in candidates)
                if (pick(c)) region.Add(c);

            var dcInc = new DualContouring() {
                Implicit = new LambdaImplicit() { F = f }, IsoValue = 0, InsideIsLess = true, CellSize = cell, Bounds = bounds,
                CandidateCells = candidates, NodeValueF = coarseVal, ParallelCompute = parallel,
                HiddenGapF = gapF, HiddenWallF = wallF
            };

            // Round 0: full refined search
            var fine0 = FineCandidatesFor(bounds, cell, factor, region, f);
            dcInc.SetRefinement(factor, region, fine0, fineVal);
            dcInc.FindCrossings();
            Assert.False(dcInc.LastFindCrossingsIncremental);
            Assert.True(dcInc.ImposedCells.Count > 0, "expected imposed cells to drive grow rounds");

            // Rounds 1 and 2: monotone growth using ImposedCells (same pattern as WindingContouring.contour_local)
            for (int grow = 0; grow < 2 && dcInc.ImposedCells.Count > 0; ++grow) {
                foreach (Vector3i ic in dcInc.ImposedCells)
                    for (int dz = -1; dz <= 1; ++dz)
                        for (int dy = -1; dy <= 1; ++dy)
                            for (int dx = -1; dx <= 1; ++dx)
                                region.Add(new Vector3i(ic.x + dx, ic.y + dy, ic.z + dz));
                var fineG = FineCandidatesFor(bounds, cell, factor, region, f);
                dcInc.SetRefinement(factor, region, fineG, fineVal);
                dcInc.FindCrossings();
                Assert.True(dcInc.LastFindCrossingsIncremental, $"grow round {grow + 1} must use incremental path");
            }
            dcInc.Generate();

            // Reference on the exact same final region (with hidden callbacks, run the same grow rounds non-incrementally
            // via a factor bounce so hiddenResults matches master's stable_edge_key cache semantics)
            var finalFine = FineCandidatesFor(bounds, cell, factor, region, f);
            var dcFresh = new DualContouring() {
                Implicit = new LambdaImplicit() { F = f }, IsoValue = 0, InsideIsLess = true, CellSize = cell, Bounds = bounds,
                CandidateCells = candidates, NodeValueF = coarseVal, ParallelCompute = parallel,
                HiddenGapF = gapF, HiddenWallF = wallF
            };
            if (withHiddenCallbacks) {
                var rRef = new HashSet<Vector3i>();
                foreach (Vector3i c in candidates)
                    if (pick(c)) rRef.Add(c);
                dcFresh.SetRefinement(factor, rRef, FineCandidatesFor(bounds, cell, factor, rRef, f), fineVal);
                dcFresh.FindCrossings();
                for (int grow = 0; grow < 2 && dcFresh.ImposedCells.Count > 0; ++grow) {
                    foreach (Vector3i ic in dcFresh.ImposedCells)
                        for (int dz = -1; dz <= 1; ++dz)
                            for (int dy = -1; dy <= 1; ++dy)
                                for (int dx = -1; dx <= 1; ++dx)
                                    rRef.Add(new Vector3i(ic.x + dx, ic.y + dy, ic.z + dz));
                    // Bounce factor to force non-incremental full search while keeping hiddenResults cache
                    dcFresh.SetRefinement(factor * 2, new Vector3i[0], new Vector3i[0], fineVal);
                    dcFresh.FindCrossings();
                    dcFresh.SetRefinement(factor, rRef, FineCandidatesFor(bounds, cell, factor, rRef, f), fineVal);
                    dcFresh.FindCrossings();
                    Assert.False(dcFresh.LastFindCrossingsIncremental);
                }
            } else {
                dcFresh.SetRefinement(factor, region, finalFine, fineVal);
                dcFresh.FindCrossings();
            }
            dcFresh.Generate();

            Assert.Equal(dcFresh.ImposedEdges, dcInc.ImposedEdges);
            Assert.Equal(dcFresh.ImposedFaces, dcInc.ImposedFaces);
            Assert.Equal(dcFresh.ImposedCells, dcInc.ImposedCells);
            Assert.Equal(dcFresh.HiddenGapEdges, dcInc.HiddenGapEdges);
            Assert.Equal(dcFresh.HiddenWallEdges, dcInc.HiddenWallEdges);
            Assert.Equal(dcFresh.HiddenEdges.Count, dcInc.HiddenEdges.Count);
            Assert.Equal(MeshHash(dcFresh.Mesh), MeshHash(dcInc.Mesh));
            Assert.Equal("", Invariance.Difference(dcFresh.Mesh, dcInc.Mesh));
        }

        [Fact]
        public void IncrementalFindCrossings_EdgeCases_ShrinkFactorChangeEmptyDeltaAndCancel()
        {
            double cell = 0.25;
            var (candidates, bounds, f) = SubCellBumpsScene(cell, seed: 12);
            Func<Vector3i, double> coarseVal = (v) => f(bounds.Min + cell * new Vector3d(v.x, v.y, v.z));
            Func<Vector3i, double> fineVal2 = (v) => f(bounds.Min + (cell / 2) * new Vector3d(v.x, v.y, v.z));
            Func<Vector3i, double> fineVal4 = (v) => f(bounds.Min + (cell / 4) * new Vector3d(v.x, v.y, v.z));

            var rFull = new HashSet<Vector3i>(candidates.Where(LocalRefinementTests.RandomRegion(12, 0.4)));
            var rHalf = new HashSet<Vector3i>(rFull.Take(rFull.Count / 2));

            bool cancelled = true;
            var dc = new DualContouring() {
                Implicit = new LambdaImplicit() { F = f }, IsoValue = 0, InsideIsLess = true, CellSize = cell, Bounds = bounds,
                CandidateCells = candidates, NodeValueF = coarseVal, CancelF = () => cancelled
            };

            // 1) Cancelled run must not mark incremental state valid
            dc.SetRefinement(2, rHalf, FineCandidatesFor(bounds, cell, 2, rHalf, f), fineVal2);
            dc.FindCrossings();
            cancelled = false;
            dc.SetRefinement(2, rFull, FineCandidatesFor(bounds, cell, 2, rFull, f), fineVal2);
            dc.FindCrossings();
            Assert.False(dc.LastFindCrossingsIncremental);

            // 2) Empty delta (same region) uses incremental path
            dc.SetRefinement(2, rFull, FineCandidatesFor(bounds, cell, 2, rFull, f), fineVal2);
            dc.FindCrossings();
            Assert.True(dc.LastFindCrossingsIncremental);

            // 3) Shrinking region falls back to full search and matches fresh
            dc.SetRefinement(2, rHalf, FineCandidatesFor(bounds, cell, 2, rHalf, f), fineVal2);
            dc.FindCrossings();
            Assert.False(dc.LastFindCrossingsIncremental);
            dc.Generate();

            var freshHalf = new DualContouring() {
                Implicit = new LambdaImplicit() { F = f }, IsoValue = 0, InsideIsLess = true, CellSize = cell, Bounds = bounds,
                CandidateCells = candidates, NodeValueF = coarseVal
            };
            freshHalf.SetRefinement(2, rHalf, FineCandidatesFor(bounds, cell, 2, rHalf, f), fineVal2);
            freshHalf.Generate();
            Assert.Equal(MeshHash(freshHalf.Mesh), MeshHash(dc.Mesh));

            // 4) Changing factor F (2 -> 4) falls back to full search and matches fresh
            dc.SetRefinement(4, rHalf, FineCandidatesFor(bounds, cell, 4, rHalf, f), fineVal4);
            dc.FindCrossings();
            Assert.False(dc.LastFindCrossingsIncremental);
            dc.Generate();

            var freshF4 = new DualContouring() {
                Implicit = new LambdaImplicit() { F = f }, IsoValue = 0, InsideIsLess = true, CellSize = cell, Bounds = bounds,
                CandidateCells = candidates, NodeValueF = coarseVal
            };
            freshF4.SetRefinement(4, rHalf, FineCandidatesFor(bounds, cell, 4, rHalf, f), fineVal4);
            freshF4.Generate();
            Assert.Equal(MeshHash(freshF4.Mesh), MeshHash(dc.Mesh));
        }

        // --- Determinism (parallel == serial) ---

        [Fact]
        public void IncrementalFindCrossings_ParallelEqualsSerial_BitIdentical()
        {
            double cell = 0.22;
            var (candidates, bounds, f) = SubCellBumpsScene(cell, seed: 13);
            int factor = 2;
            double hf = cell / factor;
            Func<Vector3i, double> coarseVal = (v) => f(bounds.Min + cell * new Vector3d(v.x, v.y, v.z));
            Func<Vector3i, double> fineVal = (v) => f(bounds.Min + hf * new Vector3d(v.x, v.y, v.z));

            Func<bool, DualContouring> run = (parallel) => {
                var region = new HashSet<Vector3i>(candidates.Where(LocalRefinementTests.RandomRegion(13, 0.35)));
                var dc = new DualContouring() {
                    Implicit = new LambdaImplicit() { F = f }, IsoValue = 0, InsideIsLess = true, CellSize = cell, Bounds = bounds,
                    CandidateCells = candidates, NodeValueF = coarseVal, ParallelCompute = parallel
                };
                dc.SetRefinement(factor, region, FineCandidatesFor(bounds, cell, factor, region, f), fineVal);
                dc.FindCrossings();
                for (int grow = 0; grow < 2 && dc.ImposedCells.Count > 0; ++grow) {
                    foreach (Vector3i ic in dc.ImposedCells)
                        region.Add(ic);
                    dc.SetRefinement(factor, region, FineCandidatesFor(bounds, cell, factor, region, f), fineVal);
                    dc.FindCrossings();
                    Assert.True(dc.LastFindCrossingsIncremental);
                }
                dc.Generate();
                return dc;
            };

            DualContouring serial = run(false);
            DualContouring par1 = run(true);
            DualContouring par2 = run(true);

            Assert.Equal(serial.ImposedEdges, par1.ImposedEdges);
            Assert.Equal(serial.ImposedFaces, par1.ImposedFaces);
            Assert.Equal(serial.ImposedCells, par1.ImposedCells);
            Assert.Equal(MeshHash(serial.Mesh), MeshHash(par1.Mesh));
            Assert.Equal(MeshHash(serial.Mesh), MeshHash(par2.Mesh));
            Assert.Equal("", Invariance.Difference(serial.Mesh, par1.Mesh));
        }

        // --- PostProcess global SI skip ---

        [Fact]
        public void PostProcess_KnownFreeContour_SkipsGlobalContourSI_BitIdentical()
        {
            DMesh3 baseMesh = ReduceSelfIntersectingMesh();
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(baseMesh));

            // Confirm cleanup makes zero geometry edits on this clean sphere-with-indent
            var checkClean = new MeshPostRepairCleanup(new DMesh3(baseMesh)) { ModifiedTriangles = new HashSet<int>() };
            checkClean.Apply();
            Assert.Empty(checkClean.ModifiedTriangles);

            double cellSize = 0.5;
            double reduceTol = 0.6;
            DMesh3 rFull, rFast;
            int modeFull, modeFast;
            bool prevReplay = WindingContouring.UseLocalizedReplay;
            WindingContouring.UseLocalizedReplay = false;
            try {
                rFull = WindingContouring.PostProcess(new DMesh3(baseMesh), true, reduceTol, cellSize, () => false, _ => { }, contourSelfIntersectionFree: false);
                modeFull = WindingContouring.LastPostProcessContourSICheck;
                rFast = WindingContouring.PostProcess(new DMesh3(baseMesh), true, reduceTol, cellSize, () => false, _ => { }, contourSelfIntersectionFree: true);
                modeFast = WindingContouring.LastPostProcessContourSICheck;
            } finally {
                WindingContouring.UseLocalizedReplay = prevReplay;
            }

            Assert.Equal(3, modeFull);  // confirms Pass 1 actually created an SI and ran the contour SI check
            Assert.Equal(1, modeFast);  // confirms known-free path skipped the global contour SI count
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(rFast));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(rFast, true));
            Assert.Equal(MeshHash(rFull), MeshHash(rFast));
            Assert.Equal("", Invariance.Difference(rFull, rFast));
        }

        [Fact]
        public void PostProcess_KnownFreeContourWithCleanupEdits_ChecksModifiedSubsetOnly_BitIdentical()
        {
            DMesh3 baseMesh = ReduceSelfIntersectingMesh();
            // Split one edge very close to one endpoint to create a degenerate needle that MeshPostRepairCleanup collapses
            int splitEdge = baseMesh.EdgeIndices().First();
            DMesh3.EdgeSplitInfo splitInfo;
            Assert.Equal(MeshResult.Ok, baseMesh.SplitEdge(splitEdge, out splitInfo, 1e-6));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(baseMesh));

            double cellSize = 0.5;
            double reduceTol = 0.6;
            DMesh3 rFull, rFast;
            int modeFull, modeFast;
            bool prevReplay = WindingContouring.UseLocalizedReplay;
            WindingContouring.UseLocalizedReplay = false;
            try {
                rFull = WindingContouring.PostProcess(new DMesh3(baseMesh), true, reduceTol, cellSize, () => false, _ => { }, contourSelfIntersectionFree: false);
                modeFull = WindingContouring.LastPostProcessContourSICheck;
                rFast = WindingContouring.PostProcess(new DMesh3(baseMesh), true, reduceTol, cellSize, () => false, _ => { }, contourSelfIntersectionFree: true);
                modeFast = WindingContouring.LastPostProcessContourSICheck;
            } finally {
                WindingContouring.UseLocalizedReplay = prevReplay;
            }

            Assert.Equal(3, modeFull);
            Assert.Equal(2, modeFast);  // confirms cleanup recorded modified triangles and PostProcess checked only that subset
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(rFast));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(rFast, true));
            Assert.Equal(MeshHash(rFull), MeshHash(rFast));
            Assert.Equal("", Invariance.Difference(rFull, rFast));
        }

        [Fact]
        public void PostProcess_KnownFreeContourWithManyCleanupEdits_TreePath_BitIdentical()
        {
            DMesh3 baseMesh = ReduceSelfIntersectingMesh();
            // Create > 32 degenerate needles so cleanup modifies > 32 surviving triangles and exercises the AABB-tree branch
            var edges = baseMesh.EdgeIndices().Take(20).ToArray();
            foreach (int eid in edges) {
                if (!baseMesh.IsEdge(eid)) continue;
                DMesh3.EdgeSplitInfo splitInfo;
                baseMesh.SplitEdge(eid, out splitInfo, 1e-6);
            }
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(baseMesh));
            var probe = new MeshPostRepairCleanup(new DMesh3(baseMesh)) { ModifiedTriangles = new HashSet<int>() };
            probe.Apply();
            Assert.True(probe.ModifiedTriangles.Count > 32, $"expected > 32 modified triangles, got {probe.ModifiedTriangles.Count}");

            double cellSize = 0.5;
            double reduceTol = 0.6;
            DMesh3 rFull, rFast;
            int modeFull, modeFast;
            bool prevReplay = WindingContouring.UseLocalizedReplay;
            WindingContouring.UseLocalizedReplay = false;
            try {
                rFull = WindingContouring.PostProcess(new DMesh3(baseMesh), true, reduceTol, cellSize, () => false, _ => { }, contourSelfIntersectionFree: false);
                modeFull = WindingContouring.LastPostProcessContourSICheck;
                rFast = WindingContouring.PostProcess(new DMesh3(baseMesh), true, reduceTol, cellSize, () => false, _ => { }, contourSelfIntersectionFree: true);
                modeFast = WindingContouring.LastPostProcessContourSICheck;
            } finally {
                WindingContouring.UseLocalizedReplay = prevReplay;
            }

            Assert.Equal(3, modeFull);
            Assert.Equal(2, modeFast);
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(rFast));
            Assert.Equal(MeshHash(rFull), MeshHash(rFast));
            Assert.Equal("", Invariance.Difference(rFull, rFast));
        }

        [Fact]
        public void MeshRobustRepair_SolidifyPath_SetsSkipFinalGapCheck_BitIdentical()
        {
            DMesh3 input = WideThinPlatesStandIn(0.5);
            // Add an intersecting box so MeshRobustRepair (with ExactResolve = false) must take the Solidify path
            MeshEditor.Append(input, Box(new Vector3d(-0.5, -0.5, -0.8), new Vector3d(0.5, 0.5, 0.8)));
            var rr = new MeshRobustRepair(new DMesh3(input)) {
                ExactResolve = false, AlphaWrapFallback = false, SolidifyResolution = 16
            };
            rr.Apply();
            Assert.True(rr.UsedSolidify);
            Assert.NotNull(rr.Solidify);
            Assert.True(rr.Solidify.SkipFinalGapCheck);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(rr.Mesh, true));

            var refSol = new MeshWindingNumberSolidify(new DMesh3(rr.Solidify.Mesh)) {
                GridResolution = 16, Adaptive = true, NestingCheck = false, SkipFinalGapCheck = false
            };
            Assert.True(refSol.Compute());
            Assert.Equal(MeshHash(refSol.Result), MeshHash(rr.Mesh));
            Assert.Equal("", Invariance.Difference(refSol.Result, rr.Mesh));
        }

        // --- Reuse & Invariance ---

        [Fact]
        public void Solidify_ReuseTwice_WithSkipFinalGapCheck_BitIdentical()
        {
            double cell = 0.4;
            DMesh3 input = WideThinPlatesStandIn(cell);
            var sol = new MeshWindingNumberSolidify(input) {
                CellSize = cell, Adaptive = true, MaxRefineLevels = 2, MinRefineEdges = 1, SkipFinalGapCheck = true
            };
            Assert.True(sol.Compute());
            string hash1 = MeshHash(sol.Result);
            double cell1 = sol.UsedCellSize;
            long nodes1 = sol.WindingNodes;

            Assert.True(sol.Compute());
            Assert.Equal(hash1, MeshHash(sol.Result));
            Assert.Equal(cell1, sol.UsedCellSize);
            Assert.Equal(nodes1, sol.WindingNodes);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(sol.Result, true));
        }

        [Fact]
        public void Solidify_SkipFinalGapCheck_SimilarityInvariance()
        {
            double cell = 0.45;
            DMesh3 input = WideThinPlatesStandIn(cell);
            var s0 = new MeshWindingNumberSolidify(input) {
                CellSize = cell, Adaptive = true, MaxRefineLevels = 2, MinRefineEdges = 1, SkipFinalGapCheck = true
            };
            Assert.True(s0.Compute());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(s0.Result, true));

            foreach (Similarity sim in Similarity.All()) {
                if (!sim.IsExact) continue;
                var s = new MeshWindingNumberSolidify(Invariance.Transformed(input, sim)) {
                    CellSize = cell * sim.Scale, Adaptive = true, MaxRefineLevels = 2, MinRefineEdges = 1, SkipFinalGapCheck = true
                };
                Assert.True(s.Compute());
                Assert.Equal("", MeshRobustRepair.NotCleanReason(s.Result, true));
                Assert.Equal("", Invariance.Difference(s0.Result, Invariance.MappedBack(s.Result, sim)));
            }
        }

        // --- Review regression tests ---

        // Finding 1 & M2: growing delta must invalidate all 4 coarse faces incident to each of delta's 12 coarse edges
        // (slots 0..3 correspond to the 4 invalidateFace calls around E=(2,2,2), axis=2: (E,u), (E-ev,u), (E,v), (E-eu,v))
        [Theory]
        [InlineData(0)] // invalidateFace(E, u):      face ((2,2,2), X), R=(1,2,2), delta=(2,1,2)
        [InlineData(1)] // invalidateFace(E - ev, u): face ((2,1,2), X), R=(1,1,2), delta=(2,2,2)
        [InlineData(2)] // invalidateFace(E, v):      face ((2,2,2), Y), R=(2,1,2), delta=(1,2,2)
        [InlineData(3)] // invalidateFace(E - eu, v): face ((1,2,2), Y), R=(1,2,2), delta=(2,2,2)
        public void IncrementalFindCrossings_AdjacentInterfaceFace_RestoresEdgeDecision(int faceSlot)
        {
            var bounds = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(10, 10, 10));
            var candidates = new List<Vector3i>();
            Func<Vector3i, double> coarseVal = _ => 1.0;
            // Fine midpoint (4,4,5) of coarse Z-edge E=(2,2,2) is inside (-1) while coarse corners are outside (+1)
            Func<Vector3i, double> fineVal = n => (n.x == 4 && n.y == 4 && n.z == 5) ? -1.0 : 1.0;

            Vector3i refinedR, deltaBlock, fineCand;
            switch (faceSlot) {
                case 0: refinedR = new Vector3i(1, 2, 2); deltaBlock = new Vector3i(2, 1, 2); fineCand = new Vector3i(3, 5, 4); break;
                case 1: refinedR = new Vector3i(1, 1, 2); deltaBlock = new Vector3i(2, 2, 2); fineCand = new Vector3i(3, 2, 4); break;
                case 2: refinedR = new Vector3i(2, 1, 2); deltaBlock = new Vector3i(1, 2, 2); fineCand = new Vector3i(5, 3, 4); break;
                default: refinedR = new Vector3i(1, 2, 2); deltaBlock = new Vector3i(2, 2, 2); fineCand = new Vector3i(2, 4, 4); break;
            }
            var fineCands = new List<Vector3i> { fineCand };

            var dcInc = new DualContouring() {
                IsoValue = 0, InsideIsLess = true, CellSize = 1.0, Bounds = bounds,
                CandidateCells = candidates, NodeValueF = coarseVal
            };
            dcInc.SetRefinement(2, new[] { refinedR }, fineCands, fineVal);
            dcInc.FindCrossings();
            Assert.Equal(1, dcInc.ImposedEdges);

            var grownRegion = new[] { refinedR, deltaBlock };
            dcInc.SetRefinement(2, grownRegion, fineCands, fineVal);
            dcInc.FindCrossings();
            Assert.True(dcInc.LastFindCrossingsIncremental);

            var dcFresh = new DualContouring() {
                IsoValue = 0, InsideIsLess = true, CellSize = 1.0, Bounds = bounds,
                CandidateCells = candidates, NodeValueF = coarseVal
            };
            dcFresh.SetRefinement(2, grownRegion, fineCands, fineVal);
            dcFresh.FindCrossings();

            Assert.Equal(1, dcFresh.ImposedEdges);
            Assert.Equal(dcFresh.ImposedEdges, dcInc.ImposedEdges);
            Assert.Equal(dcFresh.ImposedFaces, dcInc.ImposedFaces);
            Assert.Equal(dcFresh.ImposedCells, dcInc.ImposedCells);
        }

        // Finding 2: dropping a previously-present fine candidate in a clean block must fall back to full search
        // instead of leaking stale edge/face decisions from the clean block
        [Fact]
        public void IncrementalFindCrossings_DroppedCleanFineCandidate_FallsBackAndMatchesFresh()
        {
            var bounds = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(12, 12, 12));
            var candidates = new List<Vector3i>();
            Func<Vector3i, double> coarseVal = _ => 1.0;
            // Midpoint of edge (1,1,1)-(1,1,2) in fine coords is (2,2,3) -> triggers an imposed edge on block (1,1,1)
            Func<Vector3i, double> fineVal = n => (n.x == 2 && n.y == 2 && n.z == 3) ? -1.0 : 1.0;
            var cleanFine = new Vector3i(2, 2, 2);

            var dcInc = new DualContouring() {
                IsoValue = 0, InsideIsLess = true, CellSize = 1.0, Bounds = bounds,
                CandidateCells = candidates, NodeValueF = coarseVal
            };
            dcInc.SetRefinement(2, new[] { new Vector3i(1, 1, 1), new Vector3i(7, 7, 7) }, new[] { cleanFine }, fineVal);
            dcInc.FindCrossings();
            Assert.Equal(1, dcInc.ImposedEdges);

            // Grow refined far away from (1,1,1) while dropping cleanFine
            var grownRegion = new[] { new Vector3i(1, 1, 1), new Vector3i(7, 7, 7), new Vector3i(8, 7, 7) };
            dcInc.SetRefinement(2, grownRegion, new Vector3i[0], fineVal);
            dcInc.FindCrossings();
            Assert.False(dcInc.LastFindCrossingsIncremental);
            Assert.Equal(0, dcInc.ImposedEdges);
            Assert.Empty(dcInc.ImposedCells);
        }

        // Finding 4A: one-shot CancelF that fires during the jumped global contour_adaptive must not retry
        [Fact]
        public void TooLarge_OneShotCancelAfterJump_ReturnsNullWithoutRetry()
        {
            double cell = 0.4;
            DMesh3 input = WideThinPlatesStandIn(cell);
            int cancelAtOctree = 2; // 1 = coarse in contour_local, 2 = jumped global refined octree
            bool fired = false;
            var octrees = new List<WindingNumberOctree>();
            var wc = new WindingContouring(new DMesh3[] { input }, null, 1.5, false) {
                LocalRefinement = true, MaxLocalFraction = 0.0, OctreesForTests = octrees
            };
            wc.CancelF = () => {
                // One-shot: returns true exactly once when the jumped refined octree starts building, then false afterwards
                if (!fired && octrees.Count >= cancelAtOctree - 1 && wc.WindingNodes > 0) {
                    fired = true;
                    return true;
                }
                return false;
            };
            double c = cell;
            DMesh3 res = wc.ContourRefined(ref c, 2, 1);
            Assert.True(fired, "one-shot cancel must have fired");
            Assert.Null(res);
            Assert.Equal(2, octrees.Count);
        }

        // Finding 4B: mid-run CancelF inside FineNodeValueF must keep incValid false so the next call does a full search
        [Fact]
        public void IncrementalFindCrossings_MidRunCancel_DoesNotReusePartialState()
        {
            double cell = 0.25;
            var (candidates, bounds, f) = SubCellBumpsScene(cell, seed: 14);
            var region = new HashSet<Vector3i>(candidates.Where(LocalRefinementTests.RandomRegion(14, 0.35)));
            var fine = FineCandidatesFor(bounds, cell, 2, region, f);
            bool cancelled = false;
            int fineCalls = 0;
            Func<Vector3i, double> coarseVal = v => f(bounds.Min + cell * new Vector3d(v.x, v.y, v.z));
            Func<Vector3i, double> fineVal = v => {
                if (System.Threading.Interlocked.Increment(ref fineCalls) == 5)
                    cancelled = true;
                return f(bounds.Min + (cell / 2) * new Vector3d(v.x, v.y, v.z));
            };

            var dc = new DualContouring() {
                Implicit = new LambdaImplicit() { F = f }, IsoValue = 0, InsideIsLess = true, CellSize = cell, Bounds = bounds,
                CandidateCells = candidates, NodeValueF = coarseVal, ParallelCompute = false, CancelF = () => cancelled
            };
            dc.SetRefinement(2, region, fine, fineVal);
            dc.FindCrossings();
            Assert.True(cancelled, "cancel must have triggered mid-run");

            // Reset cancel and run again with the same region: must NOT treat cancelled run as valid incremental state
            cancelled = false;
            fineCalls = 1000;
            dc.SetRefinement(2, region, fine, fineVal);
            dc.FindCrossings();
            Assert.False(dc.LastFindCrossingsIncremental);
            dc.Generate();

            var fresh = new DualContouring() {
                Implicit = new LambdaImplicit() { F = f }, IsoValue = 0, InsideIsLess = true, CellSize = cell, Bounds = bounds,
                CandidateCells = candidates, NodeValueF = coarseVal, ParallelCompute = false
            };
            fresh.SetRefinement(2, region, fine, v => f(bounds.Min + (cell / 2) * new Vector3d(v.x, v.y, v.z)));
            fresh.Generate();
            Assert.Equal(MeshHash(fresh.Mesh), MeshHash(dc.Mesh));
        }

        // Helper: two tetrahedra sharing a single bowtie vertex at `corner`. Before cleanup SelfIntersections == 0
        // (shared vertex id); DisconnectAllBowties splits the vertex into two distinct ids at the same point,
        // introducing modified-vs-modified intersecting triangle pairs (all 6 triangles at the bowtie are in ModifiedTriangles).
        static void AppendBowtieTetraPair(DMesh3 mesh, Vector3d corner, double s)
        {
            int c = mesh.AppendVertex(corner);
            int a1 = mesh.AppendVertex(corner + s * new Vector3d(1, 0, 0));
            int a2 = mesh.AppendVertex(corner + s * new Vector3d(0, 1, 0));
            int a3 = mesh.AppendVertex(corner + s * new Vector3d(0, 0, 1));
            mesh.AppendTriangle(c, a2, a1);
            mesh.AppendTriangle(c, a3, a2);
            mesh.AppendTriangle(c, a1, a3);
            mesh.AppendTriangle(a1, a2, a3);

            int b1 = mesh.AppendVertex(corner + s * new Vector3d(-1, 0, 0));
            int b2 = mesh.AppendVertex(corner + s * new Vector3d(0, -1, 0));
            int b3 = mesh.AppendVertex(corner + s * new Vector3d(0, 0, -1));
            mesh.AppendTriangle(c, b1, b2);
            mesh.AppendTriangle(c, b2, b3);
            mesh.AppendTriangle(c, b3, b1);
            mesh.AppendTriangle(b1, b3, b2);
        }

        // Finding 3: nonempty modified-vs-modified intersection hits on both <= 32 (linear) and > 32 (AABB-tree) paths,
        // covering both after <= before (stopAt hit, Pass 2 skipped) and after > before (Pass 2 runs).
        // (Dedup mutants M11/M12 are killed by PostProcess_ModifiedVsModifiedDedup_TriggersPass2WhenAfterExceedsTrueBefore.)
        [Theory]
        [InlineData(false, false)] // <= 32 modified, after == before (stopAt hit, Pass 2 skipped)
        [InlineData(false, true)]  // <= 32 modified, after > before (Pass 2 runs)
        [InlineData(true, false)]  // > 32 modified (tree path), after == before (stopAt hit)
        [InlineData(true, true)]   // > 32 modified (tree path), after > before (Pass 2 runs)
        public void PostProcess_CleanupIntroducesModifiedVsModifiedSI_MatchesFull(bool manyModified, bool addSphereReductionSI)
        {
            DMesh3 mesh = addSphereReductionSI ? ReduceSelfIntersectingMesh() : new DMesh3();
            // Place bowtie pair well clear of the concentric spheres so only the bowtie creates pre-reduce SIs (9 pairs: 3x3)
            AppendBowtieTetraPair(mesh, new Vector3d(5, 0, 0), 0.3);
            if (manyModified) {
                // Add extra bowtie pairs or degenerate needles so ModifiedTriangles.Count > 32 (exercises AABB-tree branch)
                for (int k = 1; k <= 5; ++k)
                    AppendBowtieTetraPair(mesh, new Vector3d(5 + 2 * k, 0, 0), 0.3);
            }
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(mesh));
            var probe = new MeshPostRepairCleanup(new DMesh3(mesh)) { ModifiedTriangles = new HashSet<int>() };
            probe.Apply();
            int beforeSI = MeshRepairMetrics.SelfIntersections(probe.Mesh);
            Assert.True(beforeSI > 0, "bowtie disconnection must introduce modified-vs-modified SIs");
            if (manyModified)
                Assert.True(probe.ModifiedTriangles.Count > 32, $"expected > 32 modified, got {probe.ModifiedTriangles.Count}");
            else
                Assert.InRange(probe.ModifiedTriangles.Count, 1, 32);

            double cellSize = 0.5;
            double reduceTol = 0.6;
            DMesh3 rFull, rFast;
            int modeFull, modeFast;
            bool prevReplay = WindingContouring.UseLocalizedReplay;
            WindingContouring.UseLocalizedReplay = false;
            try {
                rFull = WindingContouring.PostProcess(new DMesh3(mesh), true, reduceTol, cellSize, () => false, _ => { }, contourSelfIntersectionFree: false);
                modeFull = WindingContouring.LastPostProcessContourSICheck;
                rFast = WindingContouring.PostProcess(new DMesh3(mesh), true, reduceTol, cellSize, () => false, _ => { }, contourSelfIntersectionFree: true);
                modeFast = WindingContouring.LastPostProcessContourSICheck;
            } finally {
                WindingContouring.UseLocalizedReplay = prevReplay;
            }

            Assert.Equal(3, modeFull);
            Assert.Equal(2, modeFast);
            Assert.Equal(MeshHash(rFull), MeshHash(rFast));
            Assert.Equal("", Invariance.Difference(rFull, rFast));
        }

        // Suggestion 6: MeshWindingNumberBoolean passes wc.SelfIntersectionFree into PostProcess
        [Fact]
        public void WindingBoolean_Union_WithPostProcessCertifiedContour_Clean()
        {
            DMesh3 a = Box(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1));
            DMesh3 b = Box(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2));
            var op = new MeshWindingNumberBoolean(a, b, MeshWindingNumberBoolean.Operations.Union) {
                CellSize = 0.25, ReduceTolerance = 0.05
            };
            Assert.True(op.Compute());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, true));
        }

        // --- Coordinator review N2: Master-pinned values (recorded on origin/master d71149d5) ---

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void MasterPinned_ContourRefined_LocalWithGrowRounds(bool skipFinalGapCheck)
        {
            // Recorded on origin/master d71149d5: RefinedCells = 176 (vs 130 with MaxGrowRounds = 0),
            // RefineFactor = 4, GapEdgesPerLevel = [7, 0], UsedCellSize = 0.1.
            double cell = 0.4;
            DMesh3 input = Box(new Vector3d(-4, -2, -1.2), new Vector3d(4, 2, 1.2));
            MeshEditor.Append(input, Box(new Vector3d(4.8, -0.8, -0.8), new Vector3d(6.2, 0, 0.8)));
            MeshEditor.Append(input, Box(new Vector3d(4.8, 0.35 * cell, -0.8), new Vector3d(6.2, 0.8 + 0.35 * cell, 0.8)));
            MeshTransforms.Rotate(input, Vector3d.Zero, OffAxis);

            var wc = new WindingContouring(new DMesh3[] { input }, null, 1.5, false) {
                LocalRefinement = true,
                SkipFinalGapCheck = skipFinalGapCheck
            };
            double usedCell = cell;
            DMesh3 contour = wc.ContourRefined(ref usedCell, 2, 1);

            Assert.NotNull(contour);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(contour, true));
            Assert.Equal(0.1, usedCell, 12);
            Assert.Equal(176, wc.RefinedCells);
            Assert.Equal(4, wc.RefineFactor);
            Assert.Equal(new[] { 7, 0 }, wc.GapEdgesPerLevel);
            Assert.Equal("5DAD1ACDC1903E5CB3659EBBE226DB32311A380BCBA95DBAB2EFEAB1292D3028", MeshHash(contour));
        }

        // Pinned from origin/master d71149d5 (serial): kills M5 (ImposedFaces not counted on incremental round)
        // and verifies hidden counts match origin/master's stable_edge_key semantics in both serial and parallel modes.
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void MasterPinned_DualContouring_GrowSequence_ImposedAndHash(bool parallel)
        {
            double cell = 0.22;
            var (candidates, bounds, f) = SubCellBumpsScene(cell, seed: 11);
            Func<Vector3i, double> coarseVal = v => f(bounds.Min + cell * new Vector3d(v.x, v.y, v.z));
            Func<Vector3i, double> fineVal = v => f(bounds.Min + (cell / 2) * new Vector3d(v.x, v.y, v.z));
            var region0 = new HashSet<Vector3i>();
            var region1 = new HashSet<Vector3i>();
            foreach (Vector3i c in candidates) {
                uint h = (uint)(c.x * 73856093 ^ c.y * 19349663 ^ c.z * 83492791 ^ 11);
                if ((h % 100) < 35) region0.Add(c);
                if ((h % 100) < 55) region1.Add(c);
            }
            var dc = new DualContouring() {
                Implicit = new LambdaImplicit() { F = f }, IsoValue = 0, InsideIsLess = true,
                CellSize = cell, Bounds = bounds, CandidateCells = candidates, NodeValueF = coarseVal,
                ParallelCompute = parallel,
                HiddenGapF = (a, b) => f(0.5 * (a + b)) > 0,
                HiddenWallF = (a, b) => f(0.5 * (a + b)) < 0
            };
            dc.SetRefinement(2, region0, FineCandidatesFor(bounds, cell, 2, region0, f), fineVal);
            dc.FindCrossings();
            Assert.Equal(13, dc.ImposedEdges);
            Assert.Equal(1, dc.ImposedFaces);
            Assert.Equal(31, dc.ImposedCells.Count);

            dc.SetRefinement(2, region1, FineCandidatesFor(bounds, cell, 2, region1, f), fineVal);
            dc.FindCrossings();
            Assert.True(dc.LastFindCrossingsIncremental);
            Assert.Equal(13, dc.ImposedEdges);
            Assert.Equal(2, dc.ImposedFaces);
            Assert.Equal(22, dc.ImposedCells.Count);
            Assert.Equal(15, dc.HiddenGapEdges);
            Assert.Equal(46, dc.HiddenWallEdges);

            dc.Generate();
            Assert.Equal("14C4A985B60498E1BD0DCC3DB14A575451714321CBBC0BAAFC97B04148D4D6AC", MeshHash(dc.Mesh));
        }

        // Pinned from origin/master d71149d5 across 3 PostProcess regimes (0 cleanup edits, Pass-2 SI retry, modified-vs-modified cleanup SI)
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void MasterPinned_PostProcess_KnownFreeOnAndOff(bool knownFree)
        {
            DMesh3 sA = new Sphere3Generator_NormalizedCube() { Radius = 1.0, EdgeVertices = 6 }.Generate().MakeDMesh();
            DMesh3 outA = WindingContouring.PostProcess(sA, true, 0.05, 0.25, () => false, _ => { }, contourSelfIntersectionFree: knownFree);
            Assert.Equal("EBE1F451345693F077FDFB3D164377435BD300825B7B4C154EAAA1982F6A8B23", MeshHash(outA));

            // (crosses itself after the first reduction: the whole contour reduced again, as on master, and since #2429 only near the crossing)
            foreach (bool replayLog in new[] { false, true }) {
                bool before = WindingContouring.ReplayReductionLog;
                WindingContouring.ReplayReductionLog = replayLog;
                try {
                    DMesh3 outB = WindingContouring.PostProcess(ReduceSelfIntersectingMesh(), true, 0.5, 0.25, () => false, _ => { }, contourSelfIntersectionFree: knownFree);
                    Assert.Equal(replayLog ? "059E97EE4A21C8D3DDD37ED2641727F6ECA608F011E3D2B09AC0A44C4620FB71" : "0ECA584B7DC4F016F040583538B124473BA2BF7D26CC005699F8E62356528C77", MeshHash(outB));
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(outB));
                    Assert.False(MeshRepairMetrics.HasSelfIntersections(outB));
                } finally { WindingContouring.ReplayReductionLog = before; }
            }

            DMesh3 sC = new Sphere3Generator_NormalizedCube() { Radius = 1.0, EdgeVertices = 6 }.Generate().MakeDMesh();
            AppendBowtieTetraPair(sC, new Vector3d(5, 0, 0), 0.3);
            DMesh3 outC = WindingContouring.PostProcess(sC, true, 0.2, 0.25, () => false, _ => { }, contourSelfIntersectionFree: knownFree);
            Assert.Equal("25E9338F217FEB682B7CA8A586DB9D2F8C57C526599BD629550BDC2A3B713B65", MeshHash(outC));
        }

        // --- Coordinator review N3: Mutant-killing tests (M3/M6, M10, M11/M12, M13/M14) ---

        // Kills M3 (prevDirtyBoundary fallback check removed) and M6 (removing || !is_refined(nb) in dirty_cell_needs_visit_check):
        // F = 4: block R = (1,0,0) has fine cells x in [4..7], y in [0..3], z in [0..3].
        // All 8 coarse corners of R are inside (-1) while true fineVal is +1 everywhere.
        // - Round 0 (refined = { R }): all 6 faces of R are interface faces with all 4 coarse corners -1, so every fine
        //   node on R's boundary is imposed to -1. No boundary edge of R crosses, so ZERO coarse cells are visited!
        //   Fine candidate f1=(4,2,1) has x=4 face -1 (on F_RD) and x=5 face +1 (interior), so flood-fill visits the
        //   fine boundary shell of R, recording 6 ImposedFaces.
        // - Round 1 (delta = { (0,0,0), (2,0,0), (1,0,-1), (1,0,1) }): every one of the 18 face/edge neighbours of R now
        //   lies inside dirtyZone (so !dirtyZone.Contains(nbk) is FALSE for every neighbour of every fine cell of R!).
        //   The two surviving interface faces F_{R,+Y} with (1,1,0) and F_{R,-Y} with (1,-1,0) border unrefined, non-delta
        //   blocks inside dirtyZone. Because F_RD (x=4) dissolved, all 8 corners of f1=(4,2,1) take true fineVal (+1) ->
        //   ZERO crossings -> the other 55 fine boundary cells of R vanish. Only || !is_refined(nb) puts the vanished fine
        //   cells on y=0 and y=3 into prevDirtyBoundary; without it (M6), prevDirtyBoundary is empty and 2 stale
        //   ImposedFaces remain instead of falling back to 0.
        [Fact]
        public void IncrementalFindCrossings_DirtyBoundaryVanishedCell_TriggersFallback()
        {
            var bounds = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(10, 10, 10));
            var candidates = new List<Vector3i>();
            Func<Vector3i, double> coarseVal = v =>
                (v.x >= 1 && v.x <= 2 && v.y >= 0 && v.y <= 1 && v.z >= 0 && v.z <= 1) ? -1.0 : 1.0;
            Func<Vector3i, double> fineVal = _ => 1.0;
            var fineCands = new List<Vector3i> { new Vector3i(4, 2, 1) };

            var dcInc = new DualContouring() {
                IsoValue = 0, InsideIsLess = true, CellSize = 1.0, Bounds = bounds,
                CandidateCells = candidates, NodeValueF = coarseVal, ParallelCompute = false
            };
            dcInc.SetRefinement(4, new[] { new Vector3i(1, 0, 0) }, fineCands, fineVal);
            dcInc.FindCrossings();
            Assert.Equal(6, dcInc.ImposedFaces);

            // Adding all 4 X/Z face neighbours of R puts all 18 face/edge neighbours of R into dirtyZone while leaving
            // (1,1,0) and (1,-1,0) unrefined non-delta blocks inside dirtyZone
            var grownRegion = new[] {
                new Vector3i(1, 0, 0),
                new Vector3i(0, 0, 0), new Vector3i(2, 0, 0),
                new Vector3i(1, 0, -1), new Vector3i(1, 0, 1)
            };
            dcInc.SetRefinement(4, grownRegion, fineCands, fineVal);
            dcInc.FindCrossings();
            Assert.False(dcInc.LastFindCrossingsIncremental, "vanished dirty-boundary fine cell next to unrefined dirtyZone block must trigger fallback (kills M3/M6)");

            var dcFresh = new DualContouring() {
                IsoValue = 0, InsideIsLess = true, CellSize = 1.0, Bounds = bounds,
                CandidateCells = candidates, NodeValueF = coarseVal, ParallelCompute = false
            };
            dcFresh.SetRefinement(4, grownRegion, fineCands, fineVal);
            dcFresh.FindCrossings();

            Assert.Equal(0, dcFresh.ImposedFaces);
            Assert.Equal(dcFresh.ImposedEdges, dcInc.ImposedEdges);
            Assert.Equal(dcFresh.ImposedFaces, dcInc.ImposedFaces);
            Assert.Equal(dcFresh.ImposedCells, dcInc.ImposedCells);
        }

        // Kills M10 (flip triangles info.t0/info.t1 not recorded in MeshPostRepairCleanup.try_flip):
        // A 4-vertex folded quad is fixed strictly via fix_folds -> try_flip (zero collapses, zero bowties).
        // Flipping edge (a,b) -> (c,d) lifts the surface along y in [0.2, 1.0] into z > 0, piercing a standalone
        // triangle placed at z = 0.008 (0 SIs before flip, > 0 SIs after flip). Without recording t0/t1 in
        // ModifiedTriangles, PostProcess(..., contourSelfIntersectionFree: true) thinks the pre-reduce mesh is
        // SI-free (mode 1 instead of 2) and spuriously runs Pass 2.
        [Fact]
        public void PostProcess_CleanupEdgeFlipIntroducesSI_RecordsFlipTriangles()
        {
            var mesh = new DMesh3();
            // Folded ear sharing edge (a, b): t0 = (a, c, b) faces -Z at 177.1 deg (> FoldAngleDeg=175), t1 = (a, b, d) faces +Z
            int va = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int vb = mesh.AppendVertex(new Vector3d(1, 0, 0));
            int vc = mesh.AppendVertex(new Vector3d(0.5, 0.2, 0.01));
            int vd = mesh.AppendVertex(new Vector3d(0.5, 1.0, 0.0));
            mesh.AppendTriangle(va, vc, vb);
            mesh.AppendTriangle(va, vb, vd);
            // t0 goes on over (c, b), facing +Z again: the surface runs forth, back and forth, else (a, b) is the sharp edge of a wedge and stays
            mesh.AppendTriangle(vb, vc, mesh.AppendVertex(new Vector3d(0.7, -0.5, 0.06)));
            // Closed tetrahedron at y in [0.42, 0.72], z in [0.003, 0.50] (large enough to survive RemoveSplinters):
            // strictly above t1 (z=0) and past t0 (y <= 0.2) => SI == 0 before flip; pierced by flipped edge (c, d)
            // (which passes through (0.5, 0.5, 0.00625)) after flip!
            int p0 = mesh.AppendVertex(new Vector3d(0.35, 0.42, 0.003));
            int p1 = mesh.AppendVertex(new Vector3d(0.65, 0.42, 0.003));
            int p2 = mesh.AppendVertex(new Vector3d(0.50, 0.72, 0.003));
            int p3 = mesh.AppendVertex(new Vector3d(0.50, 0.52, 0.50));
            mesh.AppendTriangle(p0, p2, p1);
            mesh.AppendTriangle(p0, p1, p3);
            mesh.AppendTriangle(p1, p2, p3);
            mesh.AppendTriangle(p2, p0, p3);
            // Add a small separate sphere so Pass-1 reduction does real work (0 new SIs)
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { Radius = 0.5, EdgeVertices = 4 }.Generate().MakeDMesh();
            MeshTransforms.Translate(sphere, new Vector3d(4, 0, 0));
            MeshEditor.Append(mesh, sphere);

            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(mesh));
            var probe = new MeshPostRepairCleanup(new DMesh3(mesh)) { ModifiedTriangles = new HashSet<int>() };
            probe.Apply();
            Assert.Equal(1, probe.FixedFolds);
            Assert.Equal(0, probe.FixedDegenerate);
            Assert.Equal(0, probe.DisconnectedBowties);
            Assert.Equal(mesh.TriangleCount, probe.Mesh.TriangleCount); // flip only, no collapses
            Assert.Equal(2, probe.ModifiedTriangles.Count);
            Assert.True(MeshRepairMetrics.SelfIntersections(probe.Mesh) > 0, "flipped edge must pierce the target tetrahedron");

            double cellSize = 0.25, reduceTol = 0.2;
            DMesh3 rFull, rFast;
            int modeFull, modeFast;
            bool prevReplay = WindingContouring.UseLocalizedReplay;
            WindingContouring.UseLocalizedReplay = false;
            try {
                rFull = WindingContouring.PostProcess(new DMesh3(mesh), true, reduceTol, cellSize, () => false, _ => { }, contourSelfIntersectionFree: false);
                modeFull = WindingContouring.LastPostProcessContourSICheck;
                rFast = WindingContouring.PostProcess(new DMesh3(mesh), true, reduceTol, cellSize, () => false, _ => { }, contourSelfIntersectionFree: true);
                modeFast = WindingContouring.LastPostProcessContourSICheck;
            } finally {
                WindingContouring.UseLocalizedReplay = prevReplay;
            }

            Assert.Equal(3, modeFull);
            Assert.Equal(2, modeFast);
            Assert.Equal(MeshHash(rFull), MeshHash(rFast));
            Assert.Equal("", Invariance.Difference(rFull, rFast));
        }

        // Helper: closed sphere (EdgeVertices=5, +X vertex at (1,0,0)) with one separate interior tetrahedron at
        // x in [0.70, 0.965] (strictly inside before reduce, large enough to survive RemoveSplinters);
        // Pass-1 QEM reduction collapses outer sphere faces across p3, adding 3 new SI pairs (< 9).
        static void AppendFewReductionSISheets(DMesh3 mesh, Vector3d origin)
        {
            DMesh3 outer = new Sphere3Generator_NormalizedCube() { Radius = 1.0, EdgeVertices = 5 }.Generate().MakeDMesh();
            MeshTransforms.Translate(outer, origin);
            MeshEditor.Append(mesh, outer);
            Vector3d n = new Vector3d(1, 0, 0);
            Vector3d u = new Vector3d(0, 1, 0), v = new Vector3d(0, 0, 1);
            Vector3d baseC = origin + 0.70 * n;
            int p0 = mesh.AppendVertex(baseC + 0.15 * u - 0.12 * v);
            int p1 = mesh.AppendVertex(baseC - 0.15 * u - 0.12 * v);
            int p2 = mesh.AppendVertex(baseC + 0.15 * v);
            int p3 = mesh.AppendVertex(origin + 0.965 * n);
            mesh.AppendTriangle(p0, p2, p1);
            mesh.AppendTriangle(p0, p1, p3);
            mesh.AppendTriangle(p1, p2, p3);
            mesh.AppendTriangle(p2, p0, p3);
        }

        // Kills M11 (linear <= 32 dedup removed) and M12 (AABB-tree > 32 dedup removed):
        // Cleanup introduces B modified-vs-modified SI pairs (B = 9 for <= 32, B = 54 for > 32), while Pass-1 reduction
        // adds only delta = 1..8 new SI pairs (so B < after < 2*B). Without deduplication, count_intersections_involving
        // double-counts the B pairs (>= after), wrongly skips Pass 2, and leaves the extra reduction SIs unfixed.
        [Theory]
        [InlineData(false)] // <= 32 modified (kills M11 linear dedup)
        [InlineData(true)]  // > 32 modified (kills M12 AABB-tree dedup)
        public void PostProcess_ModifiedVsModifiedDedup_TriggersPass2WhenAfterExceedsTrueBefore(bool manyModified)
        {
            var mesh = new DMesh3();
            AppendFewReductionSISheets(mesh, Vector3d.Zero);
            int bowtieCount = manyModified ? 6 : 1;
            for (int k = 0; k < bowtieCount; ++k)
                AppendBowtieTetraPair(mesh, new Vector3d(5 + 2 * k, 0, 0), 0.3);

            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(mesh));
            var probe = new MeshPostRepairCleanup(new DMesh3(mesh)) { ModifiedTriangles = new HashSet<int>() };
            probe.Apply();
            int beforeSI = MeshRepairMetrics.SelfIntersections(probe.Mesh);
            Assert.Equal(9 * bowtieCount, beforeSI);
            if (manyModified)
                Assert.True(probe.ModifiedTriangles.Count > 32);
            else
                Assert.InRange(probe.ModifiedTriangles.Count, 1, 32);

            // Check Pass-1 alone produces strictly between beforeSI and 2*beforeSI self-intersections
            double cellSize = 0.5, reduceTol = 0.5;
            DMesh3 pass1Probe = new DMesh3(probe.Mesh);
            var red = new Reducer(pass1Probe) {
                CheckSelfIntersections = false,     // (the case needs the plain pass with its crossings)
                AreaWeightedQuadrics = false,
                EdgeFlipTolerance = Math.Cos(60 * MathUtil.Deg2Rad),
                MinCollapseTriangleQuality = 0.05
            };
            double tol = reduceTol * cellSize;
            red.ReduceToMaxQuadricError(tol * tol);
            int afterPass1 = MeshRepairMetrics.SelfIntersections(pass1Probe);
            Assert.True(afterPass1 > beforeSI && afterPass1 < 2 * beforeSI,
                $"need beforeSI ({beforeSI}) < afterPass1 ({afterPass1}) < 2*beforeSI ({2 * beforeSI}) to kill dedup mutants M11/M12");

            DMesh3 rFull, rFast;
            int modeFast;
            bool prevReplay = WindingContouring.UseLocalizedReplay;
            WindingContouring.UseLocalizedReplay = false;
            try {
                rFull = WindingContouring.PostProcess(new DMesh3(mesh), true, reduceTol, cellSize, () => false, _ => { }, contourSelfIntersectionFree: false);
                rFast = WindingContouring.PostProcess(new DMesh3(mesh), true, reduceTol, cellSize, () => false, _ => { }, contourSelfIntersectionFree: true);
                modeFast = WindingContouring.LastPostProcessContourSICheck;
            } finally {
                WindingContouring.UseLocalizedReplay = prevReplay;
            }

            Assert.Equal(2, modeFast);
            Assert.Equal(beforeSI, MeshRepairMetrics.SelfIntersections(rFast));
            Assert.Equal(MeshHash(rFull), MeshHash(rFast));
            Assert.Equal("", Invariance.Difference(rFull, rFast));
        }

        // Kills M13 (global ContourRefined skips gaps one level early) and M14 (contour_local skips gaps one level early):
        // A 45-deg bar (width 0.54 = 1.08*c) has coarse ambiguous-face diagonals of width > c, so the first refinement
        // takes k = 1 < maxLevels = 2 (used = 1, cell = 0.25). Two small 0.34x0.34x0.14 thin plates centered inside
        // coarse cells beside the bar are missed at level 0 but caught at level 1 on both global and local grids, driving
        // a second refinement to used = 2 (cell = 0.125).
        [Theory]
        [InlineData(false, 0.5)] // global path (kills M13 on loop)
        [InlineData(true, 0.0)]  // tooLarge jump path (kills M13 on jumped contour_adaptive)
        [InlineData(true, 0.5)]  // local path (kills M14 in contour_local)
        public void SkipFinalGapCheck_TwoLevelRefinement_FirstStepK1_DoesNotSkipIntermediateLevel(bool localRefinement, double maxLocalFraction)
        {
            double c = 0.5;
            DMesh3 input = Box(new Vector3d(-0.27, -2.0, -0.8), new Vector3d(0.27, 2.0, 0.8));
            MeshTransforms.Rotate(input, Vector3d.Zero, Quaterniond.AxisAngleD(Vector3d.AxisZ, 45));
            MeshEditor.Append(input, Box(new Vector3d(2.5, -1.2, -0.7), new Vector3d(6.5, 1.2, 0.7)));
            // Plate 1 at coarse cell (3,5,3) center (caught on global F=2); plate 2 shifted +0.125 in Z at (3,5,4) (caught on local F=2)
            Vector3d origin = input.CachedBounds.Min - new Vector3d(2.1371, 2.2713, 2.3891) * c;
            Vector3d p1 = origin + c * new Vector3d(3.5, 5.5, 3.5);
            Vector3d p2 = origin + c * new Vector3d(3.5, 5.5, 4.5) + new Vector3d(0, 0, 0.125);
            MeshEditor.Append(input, Box(p1 - new Vector3d(0.17, 0.17, 0.075), p1 + new Vector3d(0.17, 0.17, 0.075)));
            MeshEditor.Append(input, Box(p2 - new Vector3d(0.17, 0.17, 0.07), p2 + new Vector3d(0.17, 0.17, 0.07)));

            var wcRef = new WindingContouring(new DMesh3[] { input }, null, 1.5, false) {
                LocalRefinement = localRefinement, MaxLocalFraction = maxLocalFraction, SkipFinalGapCheck = false
            };
            double cellRef = c;
            DMesh3 mRef = wcRef.ContourRefined(ref cellRef, 2, 1);

            var wcSkip = new WindingContouring(new DMesh3[] { input }, null, 1.5, false) {
                LocalRefinement = localRefinement, MaxLocalFraction = maxLocalFraction, SkipFinalGapCheck = true
            };
            double cellSkip = c;
            DMesh3 mSkip = wcSkip.ContourRefined(ref cellSkip, 2, 1);

            // Must take TWO refinement levels: k=1 (cell 0.25) then k=1 (cell 0.125)
            Assert.Equal(3, wcRef.GapEdgesPerLevel.Count);
            Assert.True(wcRef.GapEdgesPerLevel[1] > 0, "intermediate level (used=1 < maxLevels=2) must detect hidden edges");
            Assert.Equal(0.125, cellRef, 12);
            Assert.Equal(cellRef, cellSkip);
            Assert.Equal(wcRef.RefineFactor, wcSkip.RefineFactor);
            if (localRefinement && maxLocalFraction > 0)
                Assert.Equal(4, wcSkip.RefineFactor);
            Assert.Equal(MeshHash(mRef), MeshHash(mSkip));
            Assert.Equal("", Invariance.Difference(mRef, mSkip));
        }

        // Kills forgetting to skip final-level gaps in ContourRefined's global while-loop (line 948: used <= maxLevels / true):
        // LocalRefinement = false reaches used == maxLevels inside the while loop on UnfixableThinGapStandIn (which still has
        // sub-final hidden gaps at maxLevels = 2).
        [Fact]
        public void SkipFinalGapCheck_GlobalLoop_SkipsFinalLevelGaps_BitIdentical()
        {
            double cell = 0.35;
            DMesh3 input = UnfixableThinGapStandIn(cell);
            var wcRef = new WindingContouring(new DMesh3[] { input }, null, 1.5, false) {
                LocalRefinement = false, SkipFinalGapCheck = false
            };
            double cellRef = cell;
            DMesh3 mRef = wcRef.ContourRefined(ref cellRef, 2, 1);

            var wcSkip = new WindingContouring(new DMesh3[] { input }, null, 1.5, false) {
                LocalRefinement = false, SkipFinalGapCheck = true
            };
            double cellSkip = cell;
            DMesh3 mSkip = wcSkip.ContourRefined(ref cellSkip, 2, 1);

            Assert.Equal(cell / 4.0, cellRef, 12);
            Assert.Equal(cellRef, cellSkip);
            Assert.True(wcRef.HiddenGapEdges + wcRef.HiddenWallEdges > 0, "expected sub-final hidden edges on global loop");
            Assert.Equal(0, wcSkip.HiddenGapEdges);
            Assert.Equal(0, wcSkip.HiddenWallEdges);
            Assert.Equal(MeshHash(mRef), MeshHash(mSkip));
            Assert.Equal("", Invariance.Difference(mRef, mSkip));
        }

        // --- Optional 6: Similarity.All through incremental FindCrossings (with grow rounds) and PostProcess known-free ---

        [Fact]
        public void IncrementalFindCrossings_SimilarityAll_GrowRounds_CleanAndBitIdentical()
        {
            double cell = 0.4;
            DMesh3 input = Box(new Vector3d(-4, -2, -1.2), new Vector3d(4, 2, 1.2));
            MeshEditor.Append(input, Box(new Vector3d(4.8, -0.8, -0.8), new Vector3d(6.2, 0, 0.8)));
            MeshEditor.Append(input, Box(new Vector3d(4.8, 0.35 * cell, -0.8), new Vector3d(6.2, 0.8 + 0.35 * cell, 0.8)));
            MeshTransforms.Rotate(input, Vector3d.Zero, OffAxis);

            foreach (Similarity sim in Similarity.All()) {
                DMesh3 xformed = Invariance.Transformed(input, sim);
                double cA = cell * sim.Scale, cB = cell * sim.Scale;
                var wcA = new WindingContouring(new DMesh3[] { xformed }, null, 1.5, false) {
                    LocalRefinement = true, SkipFinalGapCheck = false
                };
                var wcB = new WindingContouring(new DMesh3[] { xformed }, null, 1.5, false) {
                    LocalRefinement = true, SkipFinalGapCheck = true
                };
                DMesh3 mA = wcA.ContourRefined(ref cA, 2, 1);
                DMesh3 mB = wcB.ContourRefined(ref cB, 2, 1);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(mB, true));
                Assert.Equal(MeshHash(mA), MeshHash(mB));
                Assert.Equal(wcA.RefinedCells, wcB.RefinedCells);
            }
        }

        [Fact]
        public void PostProcess_KnownFreeWithCleanupEdits_SimilarityAll_MatchesFull()
        {
            DMesh3 baseMesh = new Sphere3Generator_NormalizedCube() { Radius = 1.0, EdgeVertices = 6 }.Generate().MakeDMesh();
            AppendBowtieTetraPair(baseMesh, new Vector3d(5, 0, 0), 0.3);

            bool prevReplay = WindingContouring.UseLocalizedReplay;
            WindingContouring.UseLocalizedReplay = false;
            try {
                foreach (Similarity sim in Similarity.All()) {
                    DMesh3 xformed = Invariance.Transformed(baseMesh, sim);
                    double cs = 0.25 * sim.Scale;
                    DMesh3 rFull = WindingContouring.PostProcess(new DMesh3(xformed), true, 0.2, cs, () => false, _ => { }, contourSelfIntersectionFree: false);
                    DMesh3 rFast = WindingContouring.PostProcess(new DMesh3(xformed), true, 0.2, cs, () => false, _ => { }, contourSelfIntersectionFree: true);
                    Assert.Equal(2, WindingContouring.LastPostProcessContourSICheck);
                    Assert.Equal(MeshHash(rFull), MeshHash(rFast));
                }
            } finally {
                WindingContouring.UseLocalizedReplay = prevReplay;
            }
        }
    }
}
