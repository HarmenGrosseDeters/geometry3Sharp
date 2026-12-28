// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Public-API regression tests for #2135 (DualContouring Candidate 1: cell-constrained lastResort and
    /// per-patch in-cell separation). Uses only APIs present on base so new_tests_on_base verifies failure
    /// on the unpatched library.
    /// </summary>
    [Collection("DualContouringDiagnostics")]
    public class DualContouringLastResortTests
    {
        class Fn : ImplicitFunction3d
        {
            public Func<Vector3d, double> F;
            public double Value(ref Vector3d p) => F(p);
        }

        static DMesh3 RunChainUpToRepair(string chainText)
        {
            var chain = PipelineChain.Parse(chainText);
            DMesh3 m = PipelineFuzzer.BuildInput(chain);
            var stepMap = PipelineFuzzer.AllSteps.ToDictionary(s => s.Name);
            foreach (var spec in chain.Steps) {
                if (spec.Name == "RobustRepair") break;
                var res = stepMap[spec.Name].Run(m, new Random(spec.Seed));
                if (res.Mesh != null) m = res.Mesh;
            }
            return m;
        }

        static DMesh3 OpenBumpPatch(int n, double bump, double rotDeg)
        {
            var m = new DMesh3();
            int[,] v = new int[n + 1, n + 1];
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i) {
                    double x = -0.5 + (double)i / n;
                    double y = -0.5 + (double)j / n;
                    double z = bump * Math.Cos(Math.PI * x) * Math.Cos(Math.PI * y);
                    v[i, j] = m.AppendVertex(new Vector3d(x, y, z));
                }
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    m.AppendTriangle(v[i, j], v[i + 1, j], v[i + 1, j + 1]);
                    m.AppendTriangle(v[i, j], v[i + 1, j + 1], v[i, j + 1]);
                }
            if (rotDeg != 0)
                MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, rotDeg));
            return m;
        }

        [Theory]
        [InlineData("patch 6 43 | Remesh 455130 | SimilarityTransform 327548 | RobustRepair 26845")]
        [InlineData("patch 6 43 | Remesh 455130 | FarOffset 41387 | SimilarityTransform 327548 | RobustRepair 26845")]
        public void RotatedOpenPatch_2135C_And_D_ZeroSelfIntersectionsAndSolidifyWithinBudget(string chainText)
        {
            // Fails on master: DualContouring left 1,080 / 1,060 self-intersections and MeshRobustRepair fell back
            // to AlphaWrap (~16-21 s). Also kills mutant (iii) (hpoints instead of edgePoints on multi-patch cells).
            DMesh3 input = RunChainUpToRepair(chainText);

            int dcCalls = 0;
            int maxLeft = -1;
            Action<DualContouring> prev = DualContouring.GenerateFinished;
            DualContouring.GenerateFinished = dc => {
                dcCalls++;
                maxLeft = Math.Max(maxLeft, dc.SelfIntersectionsLeft);
                Assert.Equal(0, dc.SelfIntersectionsLeft);
                Assert.True(dc.SelfIntersectionFree);
                Assert.Equal(0, dc.NonManifoldTriangles);
                Assert.Equal(0, MeshRepairMetrics.SelfIntersections(dc.Mesh));
            };
            try {
                var sw = Stopwatch.StartNew();
                var rr = new MeshRobustRepair(input) { MaxLostSurfaceShare = 1, RefineLostPlaces = false };     // (an open patch: most of it is lost)
                bool ok = rr.Apply();
                sw.Stop();

                Assert.True(ok, $"MeshRobustRepair failed: {rr.ResultReason}");
                Assert.True(dcCalls > 0);
                Assert.Equal(0, maxLeft);
                Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, rr.ResultPath);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(rr.Mesh));
                Assert.True(rr.Mesh.IsClosed());
                Assert.True(rr.Mesh.CheckValidity(false, FailMode.ReturnOnly));
                Assert.True(Invariance.AllFinite(rr.Mesh));
                Assert.True(sw.ElapsedMilliseconds < 10000, $"MeshRobustRepair took {sw.ElapsedMilliseconds} ms");
            } finally {
                DualContouring.GenerateFinished = prev;
            }
        }

        [Fact]
        public void RotatedOpenPatch_SimilarityAll_ZeroSelfIntersectionsAndPowerOfTwoBitIdentical()
        {
            // Fails on master in the 'rotated' frame (left 24 self-intersections).
            DMesh3 basePatch = OpenBumpPatch(8, 0.15, 37);

            Action<DualContouring> prev = DualContouring.GenerateFinished;
            DualContouring.GenerateFinished = dc => {
                Assert.Equal(0, dc.SelfIntersectionsLeft);
                Assert.True(dc.SelfIntersectionFree);
                Assert.Equal(0, MeshRepairMetrics.SelfIntersections(dc.Mesh));
            };
            try {
                var sRef = new MeshWindingNumberSolidify(basePatch) {
                    GridResolution = 64,
                    Adaptive = true,
                    MinVolumeIoU = 0,
                    ReduceTolerance = 0,
                    CleanupResult = false
                };
                Assert.True(sRef.Compute());
                DMesh3 refMesh = sRef.Result;
                Assert.True(refMesh.IsClosed() && refMesh.CheckValidity(false, FailMode.ReturnOnly));
                Assert.True(Invariance.AllFinite(refMesh));
                Assert.Equal(0, MeshRepairMetrics.SelfIntersections(refMesh));

                foreach (Similarity sim in Similarity.All()) {
                    DMesh3 transformed = Invariance.Transformed(basePatch, sim);
                    var s = new MeshWindingNumberSolidify(transformed) {
                        GridResolution = 64,
                        Adaptive = true,
                        MinVolumeIoU = 0,
                        ReduceTolerance = 0,
                        CleanupResult = false
                    };
                    Assert.True(s.Compute(), sim.Name);
                    Assert.True(s.Result.IsClosed(), sim.Name);
                    Assert.True(s.Result.CheckValidity(false, FailMode.ReturnOnly), sim.Name);
                    Assert.True(Invariance.AllFinite(s.Result), sim.Name);
                    Assert.Equal(0, MeshRepairMetrics.SelfIntersections(s.Result));

                    if (sim.IsExact) {
                        Assert.Equal(refMesh.VertexCount, s.Result.VertexCount);
                        Assert.Equal(refMesh.TriangleCount, s.Result.TriangleCount);
                        Assert.Equal(
                            refMesh.TriangleIndices().Select(t => refMesh.GetTriangle(t)).ToArray(),
                            s.Result.TriangleIndices().Select(t => s.Result.GetTriangle(t)).ToArray());
                        foreach (int v in refMesh.VertexIndices())
                            Assert.Equal(refMesh.GetVertex(v), sim.Inverse(s.Result.GetVertex(v)));
                    }
                }
            } finally {
                DualContouring.GenerateFinished = prev;
            }
        }

        [Fact]
        public void SharpFeatures_RotatedBoxEdgesAndDihedralsPreserved()
        {
            DMesh3 box = new TrivialBox3Generator() {
                Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.35, 0.25)),
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            MeshTransforms.Rotate(box, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37));

            double cell = box.CachedBounds.DiagonalLength / 48.0;
            var s = new MeshWindingNumberSolidify(box) {
                Adaptive = true,
                CellSize = cell,
                MinVolumeIoU = 0,
                ReduceTolerance = 0,
                CleanupResult = false
            };
            Assert.True(s.Compute());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(s.Result));
            Assert.True(s.Result.IsClosed() && s.Result.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(s.Result));

            var tree = new DMeshAABBTree3(box, true);
            var dists = new List<double>(s.Result.VertexCount);
            double maxDist = 0;
            foreach (int v in s.Result.VertexIndices()) {
                Vector3d p = s.Result.GetVertex(v);
                int nearT = tree.FindNearestTriangle(p);
                double d = Math.Sqrt(MeshQueries.TriDistanceSqr(box, nearT, p));
                dists.Add(d);
                if (d > maxDist) maxDist = d;
            }
            dists.Sort();
            double p95 = dists[(int)(dists.Count * 0.95)];
            Assert.True(maxDist < 0.35 * cell, $"max distance to rotated box {maxDist / cell:F3} cells");
            Assert.True(p95 < 0.02 * cell, $"95th percentile distance to rotated box {p95 / cell:F4} cells");

            int sharpEdges = 0;
            foreach (int eid in s.Result.EdgeIndices()) {
                Index2i et = s.Result.GetEdgeT(eid);
                if (et.b == DMesh3.InvalidID) continue;
                double deg = Vector3d.AngleD(s.Result.GetTriNormal(et.a), s.Result.GetTriNormal(et.b));
                if (deg >= 85.0 && deg <= 95.0) sharpEdges++;
            }
            Assert.True(sharpEdges >= 40, $"expected >= 40 sharp ~90 deg edges on rotated box, got {sharpEdges}");
        }

        [Fact]
        public void ReuseAndDeterminism_BitIdenticalSerialParallelAndRepeated()
        {
            // Determinism (parallel vs serial and repeated runs) on #2135 C's winding field (reaches round 6+).
            DMesh3 input = RunChainUpToRepair("patch 6 43 | Remesh 455130 | SimilarityTransform 327548 | RobustRepair 26845");
            var tree = new DMeshAABBTree3(input, true);
            tree.WindingNumber(Vector3d.Zero);
            AxisAlignedBox3d b = input.CachedBounds;
            double cell = b.DiagonalLength / 96.0;
            AxisAlignedBox3d padded = new AxisAlignedBox3d(b.Min - 2 * cell * Vector3d.One, b.Max + 2 * cell * Vector3d.One);
            Func<Vector3d, double> fwn = p => tree.FastWindingNumber(p);
            DualContouring.HermiteFunc hermite = (Vector3d a, Vector3d bb, Vector3d crossing, out Vector3d hp, out Vector3d hn) => {
                int tid = tree.FindNearestTriangle(crossing);
                if (tid == DMesh3.InvalidID) { hp = crossing; hn = Vector3d.AxisZ; return false; }
                DistPoint3Triangle3 q = MeshQueries.TriangleDistance(input, tid, crossing);
                hp = q.TriangleClosest;
                hn = input.GetTriNormal(tid);
                return hn.LengthSquared > 0;
            };

            DualContouring MakeDC(bool parallel) => new DualContouring() {
                Implicit = new Fn { F = fwn },
                IsoValue = 0.5,
                InsideIsLess = false,
                Bounds = padded,
                CellSize = cell,
                HermiteF = hermite,
                ParallelCompute = parallel
            };

            var dcPar1 = MakeDC(true);
            dcPar1.Generate();
            Assert.Equal(0, dcPar1.SelfIntersectionsLeft);
            Assert.True(dcPar1.SelfIntersectionFree);
            Assert.True(dcPar1.Mesh.IsClosed());
            Assert.True(dcPar1.Mesh.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(dcPar1.Mesh));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(dcPar1.Mesh));

            var dcPar2 = MakeDC(true);
            dcPar2.Generate();

            var dcSer = MakeDC(false);
            dcSer.Generate();

            // Reuse one DualContouring instance on the generate_uniform() path across two distinct fields:
            // first run on a box (with Simplify = false so generate_uniform() executes), then reconfigure to #2135 C's
            // winding field + HermiteF, call FindCrossings() + Generate(), and compare bit-for-bit against fresh dcPar1.
            var dcReused = new DualContouring() {
                Implicit = new Fn { F = p => Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z))) - 0.5 },
                InsideIsLess = true,
                Bounds = new AxisAlignedBox3d(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1)),
                CellSize = 0.2,
                Simplify = false,
                ParallelCompute = true
            };
            dcReused.FindCrossings();
            dcReused.Generate();
            Assert.Equal(0, dcReused.SelfIntersectionsLeft);
            Assert.True(dcReused.SelfIntersectionFree);
            Assert.True(dcReused.Mesh.IsClosed());
            Assert.True(dcReused.Mesh.CheckValidity(false, FailMode.ReturnOnly));

            dcReused.Implicit = new Fn { F = fwn };
            dcReused.IsoValue = 0.5;
            dcReused.InsideIsLess = false;
            dcReused.Bounds = padded;
            dcReused.CellSize = cell;
            dcReused.HermiteF = hermite;
            dcReused.FindCrossings();
            dcReused.Generate();
            Assert.Equal(0, dcReused.SelfIntersectionsLeft);
            Assert.True(dcReused.SelfIntersectionFree);

            foreach (var other in new[] { dcPar2, dcSer, dcReused }) {
                Assert.Equal(dcPar1.Mesh.VertexCount, other.Mesh.VertexCount);
                Assert.Equal(dcPar1.Mesh.TriangleCount, other.Mesh.TriangleCount);
                Assert.Equal(
                    dcPar1.Mesh.TriangleIndices().Select(t => dcPar1.Mesh.GetTriangle(t)).ToArray(),
                    other.Mesh.TriangleIndices().Select(t => other.Mesh.GetTriangle(t)).ToArray());
                foreach (int v in dcPar1.Mesh.VertexIndices())
                    Assert.Equal(dcPar1.Mesh.GetVertex(v), other.Mesh.GetVertex(v));
            }
        }

        [Fact]
        public void RotatedOpenPatch_2135C_SimilarityAll_ZeroSI_ClosedManifold_AndPowerOfTwoBitIdentical()
        {
            // Exercises the changed lastResort path (#2135 C winding field with HermiteF) across all 8 Similarity.All()
            // frames at small resolution (64): requires 0 self-intersections, closed, manifold in every frame, and
            // bit-for-bit identical DC mesh (vertices scaled, identical triangles) at the exact 2^k scales.
            DMesh3 baseInput = RunChainUpToRepair("patch 6 43 | Remesh 455130 | SimilarityTransform 327548 | RobustRepair 26845");

            DMesh3 RunDC(DMesh3 mesh, double cellSize)
            {
                var tree = new DMeshAABBTree3(mesh, true);
                tree.WindingNumber(Vector3d.Zero);
                AxisAlignedBox3d b = mesh.CachedBounds;
                AxisAlignedBox3d padded = new AxisAlignedBox3d(b.Min - 2 * cellSize * Vector3d.One, b.Max + 2 * cellSize * Vector3d.One);
                var dc = new DualContouring() {
                    Implicit = new Fn { F = p => tree.FastWindingNumber(p) },
                    IsoValue = 0.5,
                    InsideIsLess = false,
                    Bounds = padded,
                    CellSize = cellSize,
                    HermiteF = (Vector3d a, Vector3d bb, Vector3d crossing, out Vector3d hp, out Vector3d hn) => {
                        int tid = tree.FindNearestTriangle(crossing);
                        if (tid == DMesh3.InvalidID) { hp = crossing; hn = Vector3d.AxisZ; return false; }
                        DistPoint3Triangle3 q = MeshQueries.TriangleDistance(mesh, tid, crossing);
                        hp = q.TriangleClosest;
                        hn = mesh.GetTriNormal(tid);
                        return hn.LengthSquared > 0;
                    }
                };
                dc.Generate();
                Assert.True(dc.SelfIntersectionsFound > 0, "expected initial self-intersections so lastResort path runs");
                Assert.Equal(0, dc.SelfIntersectionsLeft);
                Assert.True(dc.SelfIntersectionFree);
                Assert.Equal(0, dc.NonManifoldTriangles);
                Assert.True(dc.Mesh.IsClosed());
                Assert.True(dc.Mesh.CheckValidity(false, FailMode.ReturnOnly));
                Assert.True(Invariance.AllFinite(dc.Mesh));
                Assert.Equal(0, MeshRepairMetrics.SelfIntersections(dc.Mesh));
                return dc.Mesh;
            }

            double baseCell = baseInput.CachedBounds.MaxDim / 64.0;
            DMesh3 refMesh = RunDC(baseInput, baseCell);

            foreach (Similarity sim in Similarity.All()) {
                DMesh3 transformed = Invariance.Transformed(baseInput, sim);
                double cell = sim.IsExact ? baseCell * sim.Scale : transformed.CachedBounds.MaxDim / 64.0;
                DMesh3 m = RunDC(transformed, cell);

                if (sim.IsExact) {
                    Assert.Equal(refMesh.VertexCount, m.VertexCount);
                    Assert.Equal(refMesh.TriangleCount, m.TriangleCount);
                    Assert.Equal(
                        refMesh.TriangleIndices().Select(t => refMesh.GetTriangle(t)).ToArray(),
                        m.TriangleIndices().Select(t => m.GetTriangle(t)).ToArray());
                    foreach (int v in refMesh.VertexIndices())
                        Assert.Equal(refMesh.GetVertex(v), sim.Inverse(m.GetVertex(v)));
                }
            }
        }

        [Fact]
        public void CoarseRefinedOutOfCellHermite_ClampKeepsAllVerticesInsideBounds_PublicApi()
        {
            // Public-API guard that kills the clamp mutant (removing the [vlo, vhi] clamp on vertexLast):
            // in sparse mode with F=2 local refinement, a coarse single-patch cell uses cellGroupCentroid as lastResort.
            // A tilted HermiteF with crossings projected 2.0 units tangentially outside Bounds induces initial
            // self-intersections so resolve_self_intersections reaches round 6 (lastResort); with the clamp every
            // vertex stays inside Bounds and 0 SI remain, whereas without the clamp coarse vertices escape Bounds.
            double cell = 0.25;
            Vector3d bmin = new Vector3d(-1, -1, -1);
            Vector3d bmax = new Vector3d(1, 1, 1);
            Quaterniond rot = Quaterniond.AxisAngleD(new Vector3d(1, 1, 1).Normalized, 35);
            Vector3d slabAxis = rot * Vector3d.AxisZ;
            Vector3d slabTan = rot * Vector3d.AxisX;
            Func<Vector3d, double> field = p => {
                Vector3d rp = rot.Inverse() * p;
                double slab = Math.Abs(rp.z) - 0.14;
                double box = Math.Max(Math.Abs(rp.x) - 0.6, Math.Abs(rp.y) - 0.6);
                return Math.Max(slab, box);
            };
            var candidates = new List<Vector3i>();
            var refinedCells = new List<Vector3i>();
            var fineCandidates = new List<Vector3i>();
            for (int k = 0; k < 8; ++k)
                for (int j = 0; j < 8; ++j)
                    for (int i = 0; i < 8; ++i) {
                        candidates.Add(new Vector3i(i, j, k));
                        if (i == 4 && j == 4 && k == 4) {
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
                    Vector3d rp = rot.Inverse() * crossing;
                    double side = rp.z >= 0 ? 1.0 : -1.0;
                    // Push hp 2.0 units outward + tangentially (outside cell and outside Bounds), with a tilted normal
                    // so initial QEF vertices fold and resolve_self_intersections reaches round 6 (lastResort).
                    hp = crossing + 2.0 * slabTan + side * 0.5 * slabAxis;
                    hn = (side * slabAxis + 0.6 * slabTan).Normalized;
                    return true;
                }
            };
            dc.SetRefinement(2, refinedCells, fineCandidates,
                fidx => field(bmin + (0.5 * cell) * new Vector3d(fidx.x, fidx.y, fidx.z)));
            dc.Generate();

            Assert.True(dc.SelfIntersectionsFound > 0, "expected initial self-intersections so lastResort runs");
            Assert.Equal(0, dc.SelfIntersectionsLeft);
            Assert.True(dc.SelfIntersectionFree);
            Assert.True(dc.Mesh.IsClosed());
            Assert.True(dc.Mesh.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(dc.Mesh));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(dc.Mesh));
            foreach (int v in dc.Mesh.VertexIndices()) {
                Vector3d p = dc.Mesh.GetVertex(v);
                Assert.True(p.x >= bmin.x && p.x <= bmax.x
                         && p.y >= bmin.y && p.y <= bmax.y
                         && p.z >= bmin.z && p.z <= bmax.z,
                    $"vertex {v} at {p} escaped grid Bounds [{bmin}, {bmax}]");
            }
        }

        [Fact]
        public void OpenBowl_2135_ThroughDualContouring_Solidify_And_RobustRepair_CleanClosedZeroSI_AndParallelEqualsSerial()
        {
            // Fails on master: DualContouring leaves 14 self-intersections on Bowl(8, -0.2) at resolution 80,
            // MeshWindingNumberSolidify returns a self-intersecting mesh, and MeshRobustRepair fails Stage 1
            // (SolidifyReason = "self-intersections") and refuses via ThinShellWrap.
            DMesh3 bowl = RobustRepairHollowWrapTests.Bowl(8, -0.2);

            // 1. Direct DualContouring (via MeshWindingNumberSolidify adaptive contouring) + MeshWindingNumberSolidify.
            int dcCalls = 0;
            Action<DualContouring> prev = DualContouring.GenerateFinished;
            DualContouring.GenerateFinished = dc => {
                dcCalls++;
                Assert.True(dc.SelfIntersectionsFound > 0, "expected initial self-intersections so lastResort runs");
                Assert.Equal(0, dc.SelfIntersectionsLeft);
                Assert.True(dc.SelfIntersectionFree);
                Assert.Equal(0, dc.NonManifoldTriangles);
                Assert.True(dc.Mesh.IsClosed());
                Assert.Equal(0, MeshRepairMetrics.SelfIntersections(dc.Mesh));
            };
            DMesh3 solParallel;
            try {
                var sPar = new MeshWindingNumberSolidify(new DMesh3(bowl)) { GridResolution = 80, Adaptive = true };
                Assert.True(sPar.Compute());
                Assert.True(dcCalls > 0);
                solParallel = sPar.Result;
            } finally {
                DualContouring.GenerateFinished = prev;
            }
            Assert.Equal("", MeshRobustRepair.NotCleanReason(solParallel, true));
            Assert.True(solParallel.IsClosed());
            Assert.True(solParallel.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(solParallel));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(solParallel));
            double solVol = RepairSoups.Volume(solParallel);
            Assert.InRange(solVol, 0.09, 0.12);

            // 2. Parallel == serial bit-for-bit on the changed lastResort path.
            DMesh3 solSerial;
            try {
                gParallel.SerialOnThisThread = true;
                var sSer = new MeshWindingNumberSolidify(new DMesh3(bowl)) { GridResolution = 80, Adaptive = true };
                Assert.True(sSer.Compute());
                solSerial = sSer.Result;
            } finally {
                gParallel.SerialOnThisThread = false;
            }
            Assert.Equal(solParallel.VertexCount, solSerial.VertexCount);
            Assert.Equal(solParallel.TriangleCount, solSerial.TriangleCount);
            Assert.Equal(
                solParallel.TriangleIndices().Select(t => solParallel.GetTriangle(t)).ToArray(),
                solSerial.TriangleIndices().Select(t => solSerial.GetTriangle(t)).ToArray());
            foreach (int v in solParallel.VertexIndices())
                Assert.Equal(solParallel.GetVertex(v), solSerial.GetVertex(v));

            // 3. MeshRobustRepair: succeeds cleanly via Solidify (not AlphaWrap/ThinShellWrap).
            int rrDcCalls = 0;
            prev = DualContouring.GenerateFinished;
            DualContouring.GenerateFinished = dc => {
                rrDcCalls++;
                Assert.Equal(0, dc.SelfIntersectionsLeft);
                Assert.True(dc.SelfIntersectionFree);
            };
            var rr = new MeshRobustRepair(new DMesh3(bowl)) { SolidifyResolution = 80 };
            try {
                Assert.True(rr.Apply(), rr.ResultReason);
            } finally {
                DualContouring.GenerateFinished = prev;
            }
            Assert.True(rrDcCalls > 0, "expected Solidify / DualContouring to run in MeshRobustRepair");
            Assert.True(rr.UsedSolidify);
            Assert.NotNull(rr.Solidify);
            Assert.NotNull(rr.Solidify.Result);
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, rr.ResultPath);
            Assert.Equal("", rr.SolidifyReason);
            Assert.Equal("", rr.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(rr.Mesh, true));
            Assert.True(rr.Mesh.IsClosed());
            Assert.True(rr.Mesh.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(rr.Mesh));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(rr.Mesh));
            Assert.InRange(RepairSoups.Volume(rr.Mesh), 0.09, 0.12);
        }

        [Fact]
        public void OpenBowl_2135_SimilarityAll_RobustRepairSolidifiesCleanInEveryFrame()
        {
            // Fails on master in identity and 2^k/decimal scale frames (Solidify left 14 SI and fell back to ThinShellWrap).
            DMesh3 bowl = RobustRepairHollowWrapTests.Bowl(8, -0.2);
            var rrRef = new MeshRobustRepair(new DMesh3(bowl)) { SolidifyResolution = 80 };
            Assert.True(rrRef.Apply(), rrRef.ResultReason);
            Assert.True(rrRef.UsedSolidify);
            Assert.NotNull(rrRef.Solidify);
            Assert.NotNull(rrRef.Solidify.Result);
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, rrRef.ResultPath);
            double refVol = RepairSoups.Volume(rrRef.Mesh);
            Assert.InRange(refVol, 0.09, 0.12);

            foreach (Similarity sim in Similarity.All()) {
                var rr = new MeshRobustRepair(Invariance.Transformed(bowl, sim)) { SolidifyResolution = 80 };
                Assert.True(rr.Apply(), $"{sim.Name}: {rr.ResultReason}");
                Assert.True(rr.UsedSolidify, sim.Name);
                Assert.NotNull(rr.Solidify);
                Assert.NotNull(rr.Solidify.Result);
                Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, rr.ResultPath);
                Assert.Equal("", rr.SolidifyReason);
                Assert.Equal("", rr.ResultReason);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(rr.Mesh, true));
                Assert.True(rr.Mesh.IsClosed(), sim.Name);
                Assert.True(rr.Mesh.CheckValidity(false, FailMode.ReturnOnly), sim.Name);
                Assert.True(Invariance.AllFinite(rr.Mesh), sim.Name);
                Assert.Equal(0, MeshRepairMetrics.SelfIntersections(rr.Mesh));

                double vol = RepairSoups.Volume(rr.Mesh);
                double expectedVol = refVol * sim.Scale * sim.Scale * sim.Scale;
                Assert.True(Math.Abs(vol - expectedVol) <= 0.02 * expectedVol,
                    $"{sim.Name}: volume {vol} vs expected {expectedVol}");

                if (sim.IsExact) {
                    Assert.Equal(rrRef.Mesh.VertexCount, rr.Mesh.VertexCount);
                    Assert.Equal(rrRef.Mesh.TriangleCount, rr.Mesh.TriangleCount);
                    Assert.Equal(
                        rrRef.Mesh.TriangleIndices().Select(t => rrRef.Mesh.GetTriangle(t)).ToArray(),
                        rr.Mesh.TriangleIndices().Select(t => rr.Mesh.GetTriangle(t)).ToArray());
                    foreach (int v in rrRef.Mesh.VertexIndices())
                        Assert.Equal(rrRef.Mesh.GetVertex(v), sim.Inverse(rr.Mesh.GetVertex(v)));
                }
            }
        }
    }
}
