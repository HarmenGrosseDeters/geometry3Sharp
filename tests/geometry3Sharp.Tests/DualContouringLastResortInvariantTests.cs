// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Internal-invariant and hand-mutant-guard tests for #2135 (DualContouring Candidate 1):
    /// kept separate from DualContouringLastResortTests.cs so the public-API regression file compiles and fails
    /// cleanly against the base library under tools/new_tests_on_base.py.
    /// </summary>
    [Collection("DualContouringDiagnostics")]
    public class DualContouringLastResortInvariantTests
    {
        class Fn : ImplicitFunction3d
        {
            public Func<Vector3d, double> F;
            public double Value(ref Vector3d p) => F(p);
        }

        static void AssertAllCellVerticesInsideTheirCells(DualContouring dc)
        {
            Vector3d origin = dc.GridOriginForTests;
            double h = dc.FineCellSizeForTests;
            int cellVerts = 0;
            foreach (int vid in dc.Mesh.VertexIndices()) {
                int patches = dc.VertexPatchCountForTests(vid);
                if (patches < 1)
                    continue;
                cellVerts++;
                Vector3i cminIdx = dc.VertexCellMin(vid);
                double csize = h * dc.VertexCellSize(vid);
                Vector3d cmin = origin + new Vector3d(cminIdx.x * h, cminIdx.y * h, cminIdx.z * h);
                Vector3d lo = cmin + dc.QEFCellMargin * csize * Vector3d.One;
                Vector3d hi = cmin + (1.0 - dc.QEFCellMargin) * csize * Vector3d.One;
                double tol = 1e-9 * csize + 1e-12 * Math.Max(csize, Math.Max(Math.Abs(cmin.x), Math.Max(Math.Abs(cmin.y), Math.Abs(cmin.z))));

                Vector3d p = dc.Mesh.GetVertex(vid);
                Vector3d last = dc.VertexLastResortForTests(vid);
                Assert.True(p.IsFinite, $"vertex {vid} is not finite");
                Assert.True(last.IsFinite, $"lastResort {vid} is not finite");
                for (int c = 0; c < 3; ++c) {
                    Assert.True(p[c] >= lo[c] - tol && p[c] <= hi[c] + tol,
                        $"vertex {vid} coord {c}={p[c]} outside [{lo[c]}, {hi[c]}] (cell size {csize})");
                    Assert.True(last[c] >= lo[c] - tol && last[c] <= hi[c] + tol,
                        $"lastResort {vid} coord {c}={last[c]} outside [{lo[c]}, {hi[c]}] (cell size {csize})");
                }
            }
            Assert.True(cellVerts > 0);
        }

        [Fact]
        public void VertexLastResort_InvariantAndMutantGuards_UniformAndCoarseRefinedCells()
        {
            // Directly verifies invariants (i), (ii), (iii) with a HermiteF projecting crossings 2.8 cells outside:
            // - kills mutant (i) (remove cell clamping) on coarse F=2 single-patch cells;
            // - kills mutant (ii) (vc.Coarse instead of vc.Coarse && F > 1) on F=1 single-patch cells;
            // - kills mutant (iii) (hpoints instead of edgePoints) on multi-patch cells where HermiteF collapses both sheets.

            // 1. Uniform F=1 sphere with out-of-cell HermiteF: single-patch lastResort must be vcenter and stay in cell.
            {
                var dc = new DualContouring() {
                    Implicit = new Fn { F = p => p.Length - 0.6 },
                    InsideIsLess = true,
                    Bounds = new AxisAlignedBox3d(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1)),
                    CellSize = 0.25,
                    HermiteF = (Vector3d a, Vector3d b, Vector3d crossing, out Vector3d hp, out Vector3d hn) => {
                        hp = crossing + new Vector3d(0.7, 0.7, 0.7);
                        hn = crossing.Normalized;
                        return true;
                    }
                };
                dc.Generate();
                Assert.True(dc.SelfIntersectionFree);
                Assert.Equal(0, dc.SelfIntersectionsLeft);
                Assert.True(dc.Mesh.IsClosed());
                Assert.True(dc.Mesh.CheckValidity(false, FailMode.ReturnOnly));
                Assert.True(Invariance.AllFinite(dc.Mesh));
                AssertAllCellVerticesInsideTheirCells(dc);

                Vector3d origin = dc.GridOriginForTests;
                double h = dc.FineCellSizeForTests;
                int singleCount = 0;
                foreach (int v in dc.Mesh.VertexIndices()) {
                    if (dc.VertexPatchCountForTests(v) != 1) continue;
                    singleCount++;
                    Vector3i cm = dc.VertexCellMin(v);
                    double csize = h * dc.VertexCellSize(v);
                    Vector3d vcenter = origin + new Vector3d(cm.x * h, cm.y * h, cm.z * h) + 0.5 * csize * Vector3d.One;
                    Assert.Equal(vcenter, dc.VertexLastResortForTests(v));
                }
                Assert.True(singleCount > 20);
            }

            // 2. Sparse mode with local refinement F=2 and out-of-cell HermiteF: coarse single-patch cells
            //    (vc.Coarse && F > 1) must still have vertexLast clamped inside [cmin + margin, cmax - margin].
            {
                double cell = 0.25;
                Vector3d bmin = new Vector3d(-1, -1, -1);
                Vector3d bmax = new Vector3d(1, 1, 1);
                Func<Vector3d, double> field = p => p.Length - 0.6;
                var candidates = new List<Vector3i>();
                var refinedCells = new List<Vector3i>();
                var fineCandidates = new List<Vector3i>();
                for (int k = 0; k < 8; ++k)
                    for (int j = 0; j < 8; ++j)
                        for (int i = 0; i < 8; ++i) {
                            candidates.Add(new Vector3i(i, j, k));
                            if (i == 4 && j == 4 && k == 6) {
                                refinedCells.Add(new Vector3i(i, j, k));
                                for (int dk = 0; dk < 2; ++dk)
                                    for (int dj = 0; dj < 2; ++dj)
                                        for (int di = 0; di < 2; ++di)
                                            fineCandidates.Add(new Vector3i(2 * i + di, 2 * j + dj, 2 * k + dk));
                            }
                        }
                var dc = new DualContouring() {
                    Bounds = new AxisAlignedBox3d(bmin, bmax),
                    CellSize = cell,
                    InsideIsLess = true,
                    CandidateCells = candidates,
                    NodeValueF = idx => field(bmin + cell * new Vector3d(idx.x, idx.y, idx.z)),
                    HermiteF = (Vector3d a, Vector3d b, Vector3d crossing, out Vector3d hp, out Vector3d hn) => {
                        hp = crossing + new Vector3d(0.7, 0.7, 0.7);
                        hn = crossing.Normalized;
                        return true;
                    }
                };
                dc.SetRefinement(2, refinedCells, fineCandidates,
                    fidx => field(bmin + (0.5 * cell) * new Vector3d(fidx.x, fidx.y, fidx.z)));
                dc.Generate();
                Assert.True(dc.SelfIntersectionFree);
                Assert.Equal(0, dc.SelfIntersectionsLeft);
                Assert.True(dc.Mesh.IsClosed());
                Assert.True(dc.Mesh.CheckValidity(false, FailMode.ReturnOnly));
                Assert.True(Invariance.AllFinite(dc.Mesh));
                AssertAllCellVerticesInsideTheirCells(dc);

                // Coarse single-patch cells (vc.Coarse && F > 1) must use the (clamped) crossing centroid, not vcenter.
                Vector3d origin = dc.GridOriginForTests;
                double h = dc.FineCellSizeForTests;
                int coarseSingle = 0;
                int coarseUsesCentroidNotCenter = 0;
                foreach (int v in dc.Mesh.VertexIndices()) {
                    if (dc.VertexPatchCountForTests(v) != 1 || !dc.VertexCellIsCoarseForTests(v)) continue;
                    coarseSingle++;
                    Vector3i cm = dc.VertexCellMin(v);
                    double csize = h * dc.VertexCellSize(v);
                    Vector3d vcenter = origin + new Vector3d(cm.x * h, cm.y * h, cm.z * h) + 0.5 * csize * Vector3d.One;
                    if (dc.VertexLastResortForTests(v).Distance(vcenter) > 0.1 * csize)
                        coarseUsesCentroidNotCenter++;
                }
                Assert.True(coarseSingle > 20);
                Assert.Equal(coarseSingle, coarseUsesCentroidNotCenter);
            }

            // 3. Multi-patch cell with HermiteF collapsing both opposing sheets onto the midplane:
            //    in-cell grid-edge centroids keep opposing patches' lastResort targets distinct inside the cell.
            {
                Quaterniond rot = Quaterniond.AxisAngleD(new Vector3d(1, 1, 1).Normalized, 35);
                Func<Vector3d, double> thinSheet = p => {
                    Vector3d rp = rot.Inverse() * p;
                    double slab = Math.Abs(rp.z) - 0.04;
                    double box = Math.Max(Math.Abs(rp.x) - 0.6, Math.Abs(rp.y) - 0.6);
                    return Math.Max(slab, box);
                };
                var dc = new DualContouring() {
                    Implicit = new Fn { F = thinSheet },
                    InsideIsLess = true,
                    Bounds = new AxisAlignedBox3d(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1)),
                    CellSize = 0.25,
                    HermiteF = (Vector3d a, Vector3d b, Vector3d crossing, out Vector3d hp, out Vector3d hn) => {
                        Vector3d rp = rot.Inverse() * crossing;
                        hp = rot * new Vector3d(rp.x, rp.y, 0.0);
                        hn = rot * (rp.z >= 0 ? Vector3d.AxisZ : -Vector3d.AxisZ);
                        return true;
                    }
                };
                dc.Generate();
                Assert.True(dc.SelfIntersectionFree);
                Assert.Equal(0, dc.SelfIntersectionsLeft);
                Assert.True(dc.Mesh.IsClosed());
                Assert.True(dc.Mesh.CheckValidity(false, FailMode.ReturnOnly));
                Assert.True(Invariance.AllFinite(dc.Mesh));
                AssertAllCellVerticesInsideTheirCells(dc);

                var byCell = new Dictionary<Vector3i, List<int>>();
                foreach (int v in dc.Mesh.VertexIndices()) {
                    if (dc.VertexPatchCountForTests(v) < 2) continue;
                    Vector3i cm = dc.VertexCellMin(v);
                    if (!byCell.TryGetValue(cm, out var list)) byCell[cm] = list = new List<int>();
                    list.Add(v);
                }
                Assert.NotEmpty(byCell);
                Vector3d origin3 = dc.GridOriginForTests;
                double h3 = dc.FineCellSizeForTests;
                int separatedCells = 0;
                foreach (var kv in byCell) {
                    foreach (int vid in kv.Value) {
                        Vector3i cm = dc.VertexCellMin(vid);
                        double csize = h3 * dc.VertexCellSize(vid);
                        Vector3d vcenter = origin3 + new Vector3d(cm.x * h3, cm.y * h3, cm.z * h3) + 0.5 * csize * Vector3d.One;
                        Vector3d last = dc.VertexLastResortForTests(vid);
                        double halfTol = 1e-9 * csize;
                        for (int c = 0; c < 3; ++c)
                            Assert.True(Math.Abs(last[c] - vcenter[c]) <= 0.25 * csize + halfTol,
                                $"multi-patch lastResort {vid} coord {c} outside inner half-cell (0.5 lerp toward vcenter)");
                    }
                    if (kv.Value.Count < 2) continue;
                    // Check slab-normal separation (identically 0 under mutant (iii) hpoints, nonzero under edgePoints).
                    Vector3d diff = dc.VertexLastResortForTests(kv.Value[0]) - dc.VertexLastResortForTests(kv.Value[1]);
                    double normalSep = Math.Abs((rot.Inverse() * diff).z);
                    if (normalSep > 0.05 * dc.CellSize) separatedCells++;
                }
                Assert.True(separatedCells > 0, "multi-patch cells must separate opposing patches' lastResort along the slab normal");
            }

            // 4. Pin the exact 0.5 lerp weight in Vector3d.Lerp(cellGroupEdgeCentroid, vcenter, 0.5):
            //    45-degree diagonal slab |x + y - 0.25| <= 0.04 inside cells [0, 0.25] x [0, 0.25] x [z0, z0 + 0.25].
            //    Inside corners (0, 0.25, z) and (0.25, 0, z) are disconnected across the diagonal, creating 2-patch
            //    cells whose horizontal grid edges cross at (0, 0.21) & (0.04, 0.25) for patch A (edgeCentroid =
            //    (0.02, 0.23, vcenter.z)) and (0.21, 0) & (0.25, 0.04) for patch B (edgeCentroid = (0.23, 0.02, vcenter.z)).
            //    Even when HermiteF collapses both onto x + y = 0.25, Lerp(edgeCentroid, vcenter, 0.5) places last at
            //    |last.x - vcenter.x| = |last.y - vcenter.y| = 0.25 * (csize - slabHalf) = 0.0525 (vs 0.105 at weight 0.0).
            //    Kills any lerp-weight mutant (including 0.5 -> 0.0 and 0.5 -> 1.0) and mutant (iii).
            {
                const double slabHalf = 0.04;
                const double xySum = 0.25;
                Func<Vector3d, double> diagSlab = p => {
                    double slab = Math.Abs(p.x + p.y - xySum) - slabHalf;
                    double zBox = Math.Abs(p.z) - 0.6;
                    double tBox = Math.Abs(p.x - p.y) - 0.6;
                    return Math.Max(slab, Math.Max(zBox, tBox));
                };
                Vector3d nPos = new Vector3d(1, 1, 0).Normalized;
                var dc = new DualContouring() {
                    Implicit = new Fn { F = diagSlab },
                    InsideIsLess = true,
                    Bounds = new AxisAlignedBox3d(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1)),
                    CellSize = 0.25,
                    HermiteF = (Vector3d a, Vector3d b, Vector3d crossing, out Vector3d hp, out Vector3d hn) => {
                        double s = crossing.x + crossing.y - xySum;
                        hp = new Vector3d(crossing.x - 0.5 * s, crossing.y - 0.5 * s, crossing.z);
                        hn = s >= 0 ? nPos : -nPos;
                        return true;
                    }
                };
                dc.Generate();
                Assert.True(dc.SelfIntersectionFree);
                Assert.Equal(0, dc.SelfIntersectionsLeft);
                Assert.True(dc.Mesh.IsClosed());
                Assert.True(dc.Mesh.CheckValidity(false, FailMode.ReturnOnly));
                Assert.True(Invariance.AllFinite(dc.Mesh));
                AssertAllCellVerticesInsideTheirCells(dc);

                Vector3d origin4 = dc.GridOriginForTests;
                double h4 = dc.FineCellSizeForTests;
                int pinnedVerts = 0;
                foreach (int v in dc.Mesh.VertexIndices()) {
                    if (dc.VertexPatchCountForTests(v) != 2) continue;
                    Vector3i cm = dc.VertexCellMin(v);
                    double csize = h4 * dc.VertexCellSize(v);
                    Vector3d vcenter = origin4 + new Vector3d(cm.x * h4, cm.y * h4, cm.z * h4) + 0.5 * csize * Vector3d.One;
                    if (Math.Abs(vcenter.x - 0.125) > 1e-9 || Math.Abs(vcenter.y - 0.125) > 1e-9 || Math.Abs(vcenter.z) > 0.3)
                        continue;
                    pinnedVerts++;
                    Vector3d last = dc.VertexLastResortForTests(v);
                    // Exact expected offset from vcenter along x and y: 0.5 * (0.5 * csize - 0.5 * slabHalf) = 0.25 * (csize - slabHalf) = 0.0525
                    double expectedDelta = 0.25 * (csize - slabHalf);
                    Assert.Equal(expectedDelta, Math.Abs(last.x - vcenter.x), precision: 8);
                    Assert.Equal(expectedDelta, Math.Abs(last.y - vcenter.y), precision: 8);
                    Assert.Equal(vcenter.z, last.z, precision: 8);
                }
                Assert.True(pinnedVerts >= 4, $"expected >= 4 interior multi-patch vertices, got {pinnedVerts}");
            }
        }

        [Fact]
        public void RotatedOpenPatch_2135C_AllCellVerticesStayInsideCellAfterResolve()
        {
            var chain = PipelineChain.Parse("patch 6 43 | Remesh 455130 | SimilarityTransform 327548 | RobustRepair 26845");
            DMesh3 input = PipelineFuzzer.BuildInput(chain);
            var stepMap = PipelineFuzzer.AllSteps.ToDictionary(s => s.Name);
            foreach (var spec in chain.Steps) {
                if (spec.Name == "RobustRepair") break;
                var res = stepMap[spec.Name].Run(input, new Random(spec.Seed));
                if (res.Mesh != null) input = res.Mesh;
            }

            int dcCalls = 0;
            Action<DualContouring> prev = DualContouring.GenerateFinished;
            DualContouring.GenerateFinished = dc => {
                dcCalls++;
                Assert.Equal(0, dc.SelfIntersectionsLeft);
                AssertAllCellVerticesInsideTheirCells(dc);
            };
            try {
                var s = new MeshWindingNumberSolidify(input) {
                    GridResolution = 128,
                    Adaptive = true,
                    MinVolumeIoU = 0,
                    ReduceTolerance = 0,
                    CleanupResult = false
                };
                Assert.True(s.Compute());
                Assert.True(dcCalls > 0);
                Assert.True(s.Result.IsClosed());
                Assert.True(s.Result.CheckValidity(false, FailMode.ReturnOnly));
                Assert.True(Invariance.AllFinite(s.Result));
            } finally {
                DualContouring.GenerateFinished = prev;
            }
        }
    }
}
